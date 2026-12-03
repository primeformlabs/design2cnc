//! Bounded straight OD knurls; no inference of helical or diamond patterns.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;
use std::path::PathBuf;
use std::sync::Arc;

use d2cnc_classifier::geometry_loader::load_step_geometry_from_bytes;
use d2cnc_classifier::models::{FaceFeature, StepGeometry};
use d2cnc_classifier::spin_test::KNURL_PITCH_RANGE_MM;
use sc_occ::gp::{gp_Ax2, gp_Dir, gp_Pnt};
use sc_occ::BRepAlgoAPI::{BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse};
use sc_occ::BRepPrimAPI::BRepPrimAPI_MakeCylinder;
use sc_occ::IFSelect::IFSelect_RetDone;
use sc_occ::STEPControl::{STEPControl_AsIs, STEPControl_Writer};
use sc_occ::ShapeUpgrade::ShapeUpgrade_UnifySameDomain;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{py_round, JsonMap, PyFloat, ScError, ScResult, Value};

use crate::material_regions::extract_section_loops;
use crate::milling_features::face_vertices;
use crate::section_boolean::{from_section, Edge};
use crate::section_target::{_fallback, knurl_band_proof, knurl_blank_loops, SectionTarget};

pub const STANDARD_PITCHES_MM: [f64; 6] = [0.5, 0.6, 0.8, 1.0, 1.2, 1.6];
// Commercial straight wheels outside DIN 82 that the tool catalogue sells (step-classifier#174).
pub const COMMERCIAL_PITCHES_MM: [f64; 2] = [1.5, 2.0];
// A drawing's circular pitch is measured at the tips, not at the rolling blank.
pub const STANDARD_PITCH_REL_TOLERANCE: f64 = 0.06;
pub const ANGULAR_PITCH_REL_TOLERANCE: f64 = 0.01;
pub const BLANK_DIAMETER_TOOTH_DEPTH_FRACTION: f64 = 0.5;
pub const BLANK_DIAMETER_SOURCE: &str = "Provisional half radial tooth-depth allowance; drawing-based approximation. ACCU-TRAK requires empirical diameter growth and first-part adjustment: https://accu-trak.com/blank-diameter-selection . This fraction is an engineering assumption, not a DIN 82 requirement.";

pub enum KnurlBlankTarget {
    Section(SectionTarget),
    Solid(StepGeometry),
}

struct TempDirGuard(PathBuf);
impl Drop for TempDirGuard {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn val_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

fn dist2(a: (f64, f64), b: (f64, f64)) -> f64 {
    sc_py::py_hypot(a.0 - b.0, a.1 - b.1)
}

fn dist3(a: (f64, f64, f64), b: (f64, f64, f64)) -> f64 {
    // Python math.dist (CPython vector_norm), not sqrt(dx*dx + dy*dy + dz*dz).
    sc_py::py_dist(&[a.0, a.1, a.2], &[b.0, b.1, b.2])
}

fn py_mod_2pi(x: f64) -> f64 {
    let tau = 2.0 * PI;
    let r = x % tau;
    if r < 0.0 {
        r + tau
    } else {
        r
    }
}

// py: lathe_cam/knurl_features.py::standard_pitch @ 27cce64e3ee1
pub fn standard_pitch(pitch_mm: f64) -> Option<f64> {
    let all: Vec<f64> = STANDARD_PITCHES_MM
        .iter()
        .chain(COMMERCIAL_PITCHES_MM.iter())
        .copied()
        .collect();
    let best = all
        .into_iter()
        .min_by(|a, b| (a - pitch_mm).abs().total_cmp(&(b - pitch_mm).abs()))?;
    if (best - pitch_mm).abs() <= best * STANDARD_PITCH_REL_TOLERANCE {
        Some(best)
    } else {
        None
    }
}

// py: lathe_cam/knurl_features.py::wheel_pitch @ 1a69a8372050
pub fn wheel_pitch(knurl: &JsonMap<String, Value>) -> Option<f64> {
    if let Some(std_p) = val_f64(knurl.get("standard_pitch_mm")) {
        return Some(std_p);
    }
    let pitch = val_f64(knurl.get("pitch_mm"))?;
    let (low, high) = KNURL_PITCH_RANGE_MM;
    if low <= pitch && pitch <= high {
        Some(pitch)
    } else {
        None
    }
}

struct FlankCandidate {
    root: (f64, f64, f64),
    tip: (f64, f64, f64),
    rr: f64,
    rt: f64,
    z0: f64,
    z1: f64,
}

#[derive(Clone)]
struct FlankPair {
    a: i64,
    b: i64,
    rr: f64,
    rt: f64,
    z0: f64,
    z1: f64,
    angle: f64,
}

// py: lathe_cam/knurl_features.py::recognize_knurls @ aa2b20568741
pub fn recognize_knurls(geometry: &StepGeometry, tolerance_mm: f64) -> Vec<JsonMap<String, Value>> {
    let mut faces: BTreeMap<i64, &FaceFeature> = BTreeMap::new();
    for f in &geometry.face_features {
        faces.insert(f.index, f);
    }
    let mut candidates: BTreeMap<i64, FlankCandidate> = BTreeMap::new();
    for (&idx, &f) in &faces {
        let Some(n) = f.oriented_normal else {
            continue;
        };
        if f.surface_type != "plane" || n.2.abs() > 1e-7 {
            continue;
        }
        let pts = face_vertices(geometry, idx);
        if pts.len() != 4 {
            continue;
        }
        let z0 = pts.iter().map(|p| p.2).fold(f64::INFINITY, f64::min);
        let z1 = pts.iter().map(|p| p.2).fold(f64::NEG_INFINITY, f64::max);
        if z1 - z0 <= tolerance_mm {
            continue;
        }
        let mut end0: Vec<(f64, f64, f64)> = pts
            .iter()
            .copied()
            .filter(|p| (p.2 - z0).abs() <= tolerance_mm)
            .collect();
        let end1: Vec<(f64, f64, f64)> = pts
            .iter()
            .copied()
            .filter(|p| (p.2 - z1).abs() <= tolerance_mm)
            .collect();
        if end0.len() != 2 || end1.len() != 2 {
            continue;
        }
        let aligned = end0.iter().all(|a| {
            end1.iter()
                .map(|b| dist2((a.0, a.1), (b.0, b.1)))
                .fold(f64::INFINITY, f64::min)
                <= tolerance_mm
        });
        if !aligned {
            continue;
        }
        end0.sort_by(|a, b| sc_py::py_hypot(a.0, a.1).total_cmp(&sc_py::py_hypot(b.0, b.1)));
        let root = end0[0];
        let tip = end0[1];
        let rr = sc_py::py_hypot(root.0, root.1);
        let rt = sc_py::py_hypot(tip.0, tip.1);
        if rt - rr <= tolerance_mm {
            continue;
        }
        candidates.insert(
            idx,
            FlankCandidate {
                root,
                tip,
                rr,
                rt,
                z0,
                z1,
            },
        );
    }

    let mut pairs: Vec<FlankPair> = Vec::new();
    for &(a, b) in &geometry.face_adjacency {
        let (Some(x), Some(y)) = (candidates.get(&a), candidates.get(&b)) else {
            continue;
        };
        if dist3(x.root, y.root) > tolerance_mm
            || (x.rr - y.rr).abs() > tolerance_mm
            || (x.rt - y.rt).abs() > tolerance_mm
            || (x.z0 - y.z0).abs() > tolerance_mm
            || (x.z1 - y.z1).abs() > tolerance_mm
        {
            continue;
        }
        let cross_x = x.root.0 * x.tip.1 - x.root.1 * x.tip.0;
        let cross_y = y.root.0 * y.tip.1 - y.root.1 * y.tip.0;
        if cross_x * cross_y >= 0.0 {
            continue;
        }
        pairs.push(FlankPair {
            a,
            b,
            rr: x.rr,
            rt: x.rt,
            z0: x.z0,
            z1: x.z1,
            angle: py_mod_2pi(x.root.1.atan2(x.root.0)),
        });
    }

    let mut groups: Vec<Vec<FlankPair>> = Vec::new();
    for pair in pairs {
        let found = groups.iter_mut().find(|g| {
            let g0 = &g[0];
            (g0.rr - pair.rr).abs() <= tolerance_mm
                && (g0.rt - pair.rt).abs() <= tolerance_mm
                && (g0.z0 - pair.z0).abs() <= tolerance_mm
                && (g0.z1 - pair.z1).abs() <= tolerance_mm
        });
        match found {
            Some(g) => g.push(pair),
            None => groups.push(vec![pair]),
        }
    }

    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    for mut group in groups {
        let teeth = group.len();
        if teeth < 12 {
            continue;
        }
        group.sort_by(|a, b| a.angle.total_cmp(&b.angle));
        let step = 2.0 * PI / (teeth as f64);
        let spacing_bad = (0..teeth).any(|i| {
            let a = &group[i];
            let b = &group[(i + 1) % teeth];
            (py_mod_2pi(b.angle - a.angle) - step).abs() > step * ANGULAR_PITCH_REL_TOLERANCE
        });
        if spacing_bad {
            continue;
        }
        let mut source_set = BTreeSet::new();
        for p in &group {
            source_set.insert(p.a);
            source_set.insert(p.b);
        }
        let source: Vec<i64> = source_set.iter().copied().collect();
        if source.len() != 2 * teeth {
            continue;
        }
        let first = group[0].clone();
        let mut signatures: Vec<Vec<(f64, f64)>> = Vec::with_capacity(teeth);
        let mut normals_ok = true;
        for p in &group {
            let (c, s) = (p.angle.cos(), p.angle.sin());
            let mut sig = Vec::with_capacity(2);
            for fid in [p.a, p.b] {
                let Some(n) = faces.get(&fid).and_then(|f| f.oriented_normal) else {
                    normals_ok = false;
                    break;
                };
                sig.push((
                    py_round(n.0 * c + n.1 * s, 6),
                    py_round(-n.0 * s + n.1 * c, 6),
                ));
            }
            if !normals_ok {
                break;
            }
            sig.sort_by(|x, y| x.0.total_cmp(&y.0).then_with(|| x.1.total_cmp(&y.1)));
            signatures.push(sig);
        }
        if !normals_ok {
            continue;
        }
        let sig_mismatch = signatures[1..].iter().any(|v| {
            signatures[0]
                .iter()
                .zip(v.iter())
                .any(|(&a, &b)| dist2(a, b) > 1e-4)
        });
        if sig_mismatch {
            continue;
        }

        let cylinders: Vec<&FaceFeature> = faces
            .values()
            .copied()
            .filter(|f| {
                f.surface_type == "cylinder"
                    && f.orientation != 1
                    && f.radius
                        .is_some_and(|r| (r - first.rt).abs() <= tolerance_mm)
                    && f.axis_direction.is_some_and(|d| d.2.abs() > 1.0 - 1e-7)
                    && f.axis_origin
                        .is_some_and(|o| sc_py::py_hypot(o.0, o.1) <= tolerance_mm)
            })
            .collect();
        let mut adjacent: BTreeSet<i64> = BTreeSet::new();
        for &(a, b) in &geometry.face_adjacency {
            if source_set.contains(&a) {
                adjacent.insert(b);
            } else if source_set.contains(&b) {
                adjacent.insert(a);
            }
        }
        if !cylinders.iter().any(|f| adjacent.contains(&f.index)) {
            continue;
        }

        let tip = 2.0 * first.rt;
        let root = 2.0 * first.rr;
        let pitch = PI * tip / (teeth as f64);
        let (mut z0, mut z1) = (first.z0, first.z1);

        let tips: Vec<&FaceFeature> = cylinders
            .iter()
            .copied()
            .filter(|f| adjacent.contains(&f.index))
            .collect();
        let lands: Vec<f64> = tips
            .iter()
            .flat_map(|f| face_vertices(geometry, f.index).into_iter().map(|p| p.2))
            .collect();
        if !lands.is_empty() {
            let min_l = lands.iter().copied().fold(f64::INFINITY, f64::min);
            let max_l = lands.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            if z0 - min_l > 0.0 && z0 - min_l <= pitch {
                z0 = min_l;
            }
            if max_l - z1 > 0.0 && max_l - z1 <= pitch {
                z1 = max_l;
            }
        }
        let blank = tip - BLANK_DIAMETER_TOOTH_DEPTH_FRACTION * (tip - root) / 2.0;

        let mut trim = [z0, z1];
        let tip_ids: BTreeSet<i64> = tips.iter().map(|f| f.index).collect();
        for &(a, b) in &geometry.face_adjacency {
            let a_in = tip_ids.contains(&a);
            let b_in = tip_ids.contains(&b);
            if !a_in && !b_in {
                continue;
            }
            let other_id = if a_in { b } else { a };
            let Some(&cone) = faces.get(&other_id) else {
                continue;
            };
            if cone.surface_type != "cone"
                || cone
                    .axis_direction
                    .map(|d| (d.2.abs() - 1.0).abs() > 1e-7)
                    .unwrap_or(true)
                || cone
                    .axis_origin
                    .map(|o| sc_py::py_hypot(o.0, o.1) > tolerance_mm)
                    .unwrap_or(true)
            {
                continue;
            }
            let mut end_set: BTreeSet<(PyFloat, PyFloat)> = BTreeSet::new();
            for p in face_vertices(geometry, cone.index) {
                end_set.insert((
                    PyFloat(py_round(p.2, 9)),
                    PyFloat(py_round(sc_py::py_hypot(p.0, p.1), 9)),
                ));
            }
            let ends: Vec<(f64, f64)> = end_set.into_iter().map(|(z, r)| (z.0, r.0)).collect();
            for (k, end) in [z0, z1].into_iter().enumerate() {
                let near_exists = ends.iter().any(|&(ez, er)| {
                    (ez - end).abs() <= tolerance_mm && (er - tip / 2.0).abs() <= tolerance_mm
                });
                let far = ends.iter().find(|&&(ez, er)| {
                    er < blank / 2.0 - tolerance_mm && if k == 1 { ez > end } else { ez < end }
                });
                if near_exists {
                    if let Some(&(fz, fr)) = far {
                        trim[k] = end + (fz - end) * (tip / 2.0 - blank / 2.0) / (tip / 2.0 - fr);
                    }
                }
            }
        }

        let mut row = JsonMap::new();
        row.insert(
            "feature_id".to_string(),
            Value::String(format!("knurl:{}", source[0])),
        );
        row.insert("kind".to_string(), Value::String("knurl".to_string()));
        row.insert("side".to_string(), Value::String("od".to_string()));
        row.insert(
            "capability".to_string(),
            Value::String("form_knurl".to_string()),
        );
        row.insert(
            "recognition".to_string(),
            Value::String("recognized".to_string()),
        );
        row.insert("pattern".to_string(), Value::String("straight".to_string()));
        row.insert(
            "standard".to_string(),
            Value::String("DIN 82 RAA".to_string()),
        );
        row.insert("teeth".to_string(), Value::from(teeth as i64));
        row.insert("pitch_mm".to_string(), Value::from(pitch));
        row.insert(
            "standard_pitch_mm".to_string(),
            standard_pitch(pitch)
                .map(Value::from)
                .unwrap_or(Value::Null),
        );
        row.insert("tip_diameter_mm".to_string(), Value::from(tip));
        row.insert("root_diameter_mm".to_string(), Value::from(root));
        row.insert("z0_mm".to_string(), Value::from(z0));
        row.insert("z1_mm".to_string(), Value::from(z1));
        row.insert("blank_diameter_mm".to_string(), Value::from(blank));
        row.insert("blank_z0_mm".to_string(), Value::from(trim[0]));
        row.insert("blank_z1_mm".to_string(), Value::from(trim[1]));
        row.insert(
            "blank_diameter_source".to_string(),
            Value::String(BLANK_DIAMETER_SOURCE.to_string()),
        );
        row.insert(
            "source_face_ids".to_string(),
            Value::Array(source.into_iter().map(Value::from).collect()),
        );
        rows.push(row);
    }
    rows
}

// py: lathe_cam/knurl_features.py::knurl_blank_shape @ e8af0796588b
pub fn knurl_blank_shape(
    shape: &TopoDS_Shape,
    knurls: &[JsonMap<String, Value>],
) -> ScResult<TopoDS_Shape> {
    let mut current = shape.clone();
    let z_dir =
        gp_Dir::new(0.0, 0.0, 1.0).map_err(|e| ScError::custom("OccError", e.to_string()))?;
    for k in knurls {
        let z0 = val_f64(k.get("z0_mm")).unwrap_or(0.0);
        let z1 = val_f64(k.get("z1_mm")).unwrap_or(0.0);
        let length = z1 - z0;
        let root_r = val_f64(k.get("root_diameter_mm")).unwrap_or(0.0) / 2.0;
        let tip_r = val_f64(k.get("tip_diameter_mm")).unwrap_or(0.0) / 2.0;
        let blank_r = val_f64(k.get("blank_diameter_mm")).unwrap_or(0.0) / 2.0;

        let p0 = gp_Pnt::new(0.0, 0.0, z0);
        let axis =
            gp_Ax2::new(&p0, &z_dir).map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let core = BRepPrimAPI_MakeCylinder::new(&axis, root_r, length)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?
            .Shape()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let outer = BRepPrimAPI_MakeCylinder::new(&axis, tip_r + 1.0, length)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?
            .Shape()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let blank = BRepPrimAPI_MakeCylinder::new(&axis, blank_r, length)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?
            .Shape()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let mut annulus = BRepAlgoAPI_Cut::new(&outer, &core)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?
            .Shape()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;

        let blank_z0 = val_f64(k.get("blank_z0_mm")).unwrap_or(z0);
        let blank_z1 = val_f64(k.get("blank_z1_mm")).unwrap_or(z1);
        for (lo, hi) in [(blank_z0, z0), (z1, blank_z1)] {
            if hi - lo > 1e-9 {
                let tp = gp_Pnt::new(0.0, 0.0, lo);
                let trim_axis = gp_Ax2::new(&tp, &z_dir)
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?;
                let ring_outer = BRepPrimAPI_MakeCylinder::new(&trim_axis, tip_r + 1.0, hi - lo)
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?
                    .Shape()
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?;
                let ring_inner = BRepPrimAPI_MakeCylinder::new(&trim_axis, blank_r, hi - lo)
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?
                    .Shape()
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?;
                let ring = BRepAlgoAPI_Cut::new(&ring_outer, &ring_inner)
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?
                    .Shape()
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?;
                annulus = BRepAlgoAPI_Fuse::new(&annulus, &ring)
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?
                    .Shape()
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            }
        }

        let add = BRepAlgoAPI_Cut::new(&blank, &core)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?
            .Shape()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let mut cut = BRepAlgoAPI_Cut::new(&current, &annulus)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        cut.Build()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        if !cut.IsDone() {
            return Err(ScError::ValueError(
                "knurl blank removal failed".to_string(),
            ));
        }
        let cut_shape = cut
            .Shape()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let mut fuse = BRepAlgoAPI_Fuse::new(&cut_shape, &add)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        fuse.Build()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        if !fuse.IsDone() {
            return Err(ScError::ValueError("knurl blank union failed".to_string()));
        }
        let fused_shape = fuse
            .Shape()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let mut unify = ShapeUpgrade_UnifySameDomain::new(&fused_shape, true, true, false)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        unify
            .Build()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        current = unify
            .Shape()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    }
    Ok(current)
}

// py: lathe_cam/knurl_features.py::knurl_blank_section @ 1a25b594f265
pub fn knurl_blank_section(
    geometry: &StepGeometry,
    knurls: &[JsonMap<String, Value>],
    section_target: Option<&SectionTarget>,
) -> ScResult<Vec<Vec<Edge>>> {
    if let Some(st) = section_target {
        return knurl_blank_loops(&st.edge_loops, knurls);
    }
    knurl_band_proof(geometry, knurls, 1e-4)?;
    let model = extract_section_loops(
        geometry,
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 1.0),
        Some((0.0, 1.0, 0.0)),
        None,
    )?;
    if !model.issues.is_empty() {
        return Err(ScError::custom(
            "Unsupported",
            "The knurled part section has an issue.".to_string(),
        ));
    }
    let loops = from_section(&model.loops)?;
    knurl_blank_loops(&loops, knurls)
}

// py: lathe_cam/knurl_features.py::knurl_blank_geometry @ 13d3ea2739b7
pub fn knurl_blank_geometry(
    geometry: &StepGeometry,
    knurls: &[JsonMap<String, Value>],
    section_target: Option<&SectionTarget>,
) -> ScResult<KnurlBlankTarget> {
    match knurl_blank_section(geometry, knurls, section_target) {
        Ok(loops) => {
            let geom_clone = geometry.clone();
            let knurls_clone = knurls.to_vec();
            let materialize = Arc::new(move || knurl_blank_geometry_3d(&geom_clone, &knurls_clone));
            let mut prov = JsonMap::new();
            prov.insert(
                "knurls".to_string(),
                Value::Array(
                    knurls
                        .iter()
                        .map(|k| k.get("feature_id").cloned().unwrap_or(Value::Null))
                        .collect(),
                ),
            );
            match SectionTarget::new(&loops, "knurl_blank", materialize, Some(prov)) {
                Ok(st) => Ok(KnurlBlankTarget::Section(st)),
                Err(ScError::Custom { kind, message: msg }) if kind == "Unsupported" => {
                    let short: String = msg.chars().take(60).collect();
                    _fallback("knurl_blank", &short);
                    Ok(KnurlBlankTarget::Solid(knurl_blank_geometry_3d(
                        geometry, knurls,
                    )?))
                }
                Err(err) => Err(err),
            }
        }
        Err(ScError::Custom { kind, message: msg }) if kind == "Unsupported" => {
            let short: String = msg.chars().take(60).collect();
            _fallback("knurl_blank", &short);
            Ok(KnurlBlankTarget::Solid(knurl_blank_geometry_3d(
                geometry, knurls,
            )?))
        }
        Err(err) => Err(err),
    }
}

// py: lathe_cam/knurl_features.py::knurl_blank_geometry_3d @ 5bd3ef5cebd9
pub fn knurl_blank_geometry_3d(
    geometry: &StepGeometry,
    knurls: &[JsonMap<String, Value>],
) -> ScResult<StepGeometry> {
    let shape = geometry
        .shape_ref()
        .ok_or_else(|| ScError::ValueError("geometry.shape is None".to_string()))?;
    let blank = knurl_blank_shape(shape, knurls)?;
    let mut writer = STEPControl_Writer::new();
    writer
        .Transfer(&blank, STEPControl_AsIs)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let bytes = writer
        .write_to_bytes("blank.step")
        .map_err(|_| ScError::ValueError("knurl blank export failed".to_string()))?;
    let target = load_step_geometry_from_bytes(&bytes, "blank.step", None)
        .map_err(|e| ScError::ValueError(format!("{e:?}")))?;
    if target.body_count != 1 {
        return Err(ScError::ValueError(
            "knurl blank is not one solid".to_string(),
        ));
    }
    Ok(target)
}
