//! A turning target built band by band along Z (step-classifier S4, d2o turning_geometry_unresolved).

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;

use d2cnc_classifier::models::StepGeometry;
use sc_occ::gp::{gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt};
use sc_occ::BRep::BRep_Tool;
use sc_occ::BRepAlgoAPI::{BRepAlgoAPI_Common, BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse};
use sc_occ::BRepBndLib::brepbndlib;
use sc_occ::BRepBuilderAPI::BRepBuilderAPI_MakeEdge;
use sc_occ::BRepExtrema::BRepExtrema_DistShapeShape;
use sc_occ::BRepPrimAPI::{BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeRevol};
use sc_occ::Bnd::Bnd_Box;
use sc_occ::ShapeUpgrade::ShapeUpgrade_UnifySameDomain;
use sc_occ::TopAbs::{TopAbs_FACE, TopAbs_SOLID, TopAbs_VERTEX};
use sc_occ::TopExp::{topexp, TopExp_Explorer};
use sc_occ::TopTools::TopTools_IndexedMapOfShape;
use sc_occ::TopoDS::{topods, TopoDS_Shape};
use sc_py::{py_round, py_sorted_by_key, JsonMap, PyFloat, ScError, ScResult, Value};

use crate::material_regions::{extract_section_loops, SectionModel};

// Two Z values or two radii closer than this are the same (mm).
pub const TOL_MM: f64 = 1e-6;

type Segment2d = ((f64, f64), (f64, f64));
type BandEdge = (BTreeSet<i64>, String, Vec<Segment2d>);

fn val_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

fn val_i64(v: Option<&Value>) -> Option<i64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_i64()
        .or_else(|| v.as_u64().and_then(|u| i64::try_from(u).ok()))
}

fn py_remainder(x: f64, y: f64) -> f64 {
    let n = (x / y).round_ties_even();
    x - n * y
}

// py: lathe_cam/banded_target.py::_clip @ 77ddf5de2e23
pub fn _clip(points: &[(f64, f64)], z0: f64, z1: f64) -> Vec<Segment2d> {
    // The parts of a polyline in (Z, R) inside the open band z0 < Z < z1, as segments.
    let lo = z0 + TOL_MM;
    let hi = z1 - TOL_MM;
    let mut out: Vec<Segment2d> = Vec::new();
    for w in points.windows(2) {
        let (za, ra) = w[0];
        let (zb, rb) = w[1];
        if (zb - za).abs() <= TOL_MM {
            // A radial segment: inside when its Z is strictly inside the band.
            if lo < za && za < hi && (rb - ra).abs() > TOL_MM {
                out.push(((za, ra), (zb, rb)));
            }
            continue;
        }
        let ta = (lo - za) / (zb - za);
        let tb = (hi - za) / (zb - za);
        let t0 = 0.0_f64.max(ta.min(tb));
        let t1 = 1.0_f64.min(ta.max(tb));
        if t1 - t0 <= 1e-12 {
            continue;
        }
        let point = |t: f64| (za + t * (zb - za), ra + t * (rb - ra));
        let a = point(t0);
        let b = point(t1);
        if sc_py::py_hypot(a.0 - b.0, a.1 - b.1) > TOL_MM {
            out.push((a, b));
        }
    }
    out
}

// py: lathe_cam/banded_target.py::_band_edges @ c06f3ebb9f55
pub fn _band_edges(section: &SectionModel, z0: f64, z1: f64) -> Vec<BandEdge> {
    // (face ids, kind, segments) of each section edge with a part inside the band.
    let mut out: Vec<BandEdge> = Vec::new();
    for lp in &section.loops {
        let Some(edges) = lp.get("edges").and_then(Value::as_array) else {
            continue;
        };
        for edge_val in edges {
            let Some(edge) = edge_val.as_object() else {
                continue;
            };
            let pts: Vec<(f64, f64)> = edge
                .get("points_zr")
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
                .filter_map(|p| {
                    let a = p.as_array()?;
                    Some((val_f64(a.first())?, val_f64(a.get(1))?))
                })
                .collect();
            let segments = _clip(&pts, z0, z1);
            if !segments.is_empty() {
                let face_ids: BTreeSet<i64> = edge
                    .get("face_ids")
                    .and_then(Value::as_array)
                    .into_iter()
                    .flatten()
                    .filter_map(|v| val_i64(Some(v)))
                    .collect();
                let kind = edge
                    .get("kind")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string();
                out.push((face_ids, kind, segments));
            }
        }
    }
    out
}

// py: lathe_cam/banded_target.py::_signature @ c483fd261e91
pub fn _signature(edges: &[BandEdge]) -> BTreeSet<(PyFloat, PyFloat, PyFloat, PyFloat)> {
    let mut sig = BTreeSet::new();
    for (_ids, _kind, segments) in edges {
        for &(a, b) in segments {
            sig.insert((
                PyFloat(py_round(a.0, 6)),
                PyFloat(py_round(a.1, 6)),
                PyFloat(py_round(b.0, 6)),
                PyFloat(py_round(b.1, 6)),
            ));
        }
    }
    sig
}

// py: lathe_cam/banded_target.py::candidate_angles @ fdf301272d31
pub fn candidate_angles(
    geometry: &StepGeometry,
    avoid: &BTreeSet<i64>,
    envelope_angles: &[f64],
) -> ScResult<Vec<f64>> {
    let shape = geometry
        .shape_ref()
        .ok_or_else(|| ScError::ValueError("geometry.shape is None".to_string()))?;
    let mut faces = TopTools_IndexedMapOfShape::new();
    topexp::MapShapes(shape, TopAbs_FACE, &mut faces)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;

    let mut angles: Vec<f64> = (0..16).map(|i| i as f64 * PI / 8.0).collect();
    angles.extend(envelope_angles.iter().copied());

    for &fid in avoid {
        if fid < 0 || fid >= faces.Size() as i64 {
            continue;
        }
        let face = faces
            .FindKey((fid + 1) as i32)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let mut vertices = TopTools_IndexedMapOfShape::new();
        topexp::MapShapes(&face, TopAbs_VERTEX, &mut vertices)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        for index in 1..=vertices.Size() {
            let vshape = vertices
                .FindKey(index)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let vert = topods::Vertex(&vshape).map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let point = BRep_Tool::Pnt(&vert).map_err(|e| ScError::RuntimeError(e.to_string()))?;
            if sc_py::py_hypot(point.X(), point.Y()) > TOL_MM {
                angles.push(point.Y().atan2(point.X()));
            }
        }
    }

    let mut out: Vec<f64> = Vec::new();
    for angle in angles {
        if out
            .iter()
            .all(|&other| py_remainder(angle - other, 2.0 * PI).abs() > 1e-9)
        {
            out.push(angle);
        }
    }
    Ok(out)
}

// py: lathe_cam/banded_target.py::_z_breaks @ bfe860782ec6
pub fn _z_breaks(geometry: &StepGeometry, avoid: &BTreeSet<i64>) -> ScResult<(Vec<f64>, f64)> {
    let shape = geometry
        .shape_ref()
        .ok_or_else(|| ScError::ValueError("geometry.shape is None".to_string()))?;
    let mut faces = TopTools_IndexedMapOfShape::new();
    topexp::MapShapes(shape, TopAbs_FACE, &mut faces)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;

    let mut bbox = Bnd_Box::new();
    brepbndlib::AddOptimal(shape, &mut bbox).map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let (x0, y0, low, x1, y1, high) = bbox
        .Get()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let outer = sc_py::py_hypot(x0.abs().max(x1.abs()), y0.abs().max(y1.abs()));

    let mut breaks = vec![low, high];
    for &fid in avoid {
        if fid >= 0 && fid < faces.Size() as i64 {
            let face = faces
                .FindKey((fid + 1) as i32)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let mut face_box = Bnd_Box::new();
            brepbndlib::AddOptimal(&face, &mut face_box)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let (_fx0, _fy0, z0, _fx1, _fy1, z1) = face_box
                .Get()
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            breaks.push(z0);
            breaks.push(z1);
        }
    }
    let sorted = py_sorted_by_key(breaks, |&z| PyFloat(z), false);
    let mut out: Vec<f64> = Vec::new();
    for z in sorted {
        if out.last().is_none_or(|&prev| z - prev > 1e-4) {
            out.push(z);
        }
    }
    Ok((out, outer))
}

// py: lathe_cam/banded_target.py::_slab @ 71cb9e2f10c0
pub fn _slab(radius: f64, z0: f64, z1: f64) -> ScResult<TopoDS_Shape> {
    let dir = gp_Dir::new(0.0, 0.0, 1.0).map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let ax2 = gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, z0), &dir)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let mut cyl = BRepPrimAPI_MakeCylinder::new(&ax2, radius, z1 - z0)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    cyl.Shape()
        .map_err(|e| ScError::RuntimeError(e.to_string()))
}

// py: lathe_cam/banded_target.py::_boolean @ 620d5d77e201
pub fn _boolean(kind: &str, a: &TopoDS_Shape, b: &TopoDS_Shape) -> Option<TopoDS_Shape> {
    match kind {
        "common" => {
            let op = BRepAlgoAPI_Common::new(a, b).ok()?;
            if !op.IsDone() || op.HasErrors() {
                return None;
            }
            op.Shape().ok()
        }
        "cut" => {
            let op = BRepAlgoAPI_Cut::new(a, b).ok()?;
            if !op.IsDone() || op.HasErrors() {
                return None;
            }
            op.Shape().ok()
        }
        "fuse" => {
            let op = BRepAlgoAPI_Fuse::new(a, b).ok()?;
            if !op.IsDone() || op.HasErrors() {
                return None;
            }
            op.Shape().ok()
        }
        _ => None,
    }
}

// py: lathe_cam/banded_target.py::_solids @ a2adf1b3d9f7
pub fn _solids(shape: &TopoDS_Shape) -> ScResult<Vec<TopoDS_Shape>> {
    let mut out = Vec::new();
    let mut explorer = TopExp_Explorer::new(shape, TopAbs_SOLID)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    while explorer.More() {
        let cur = explorer
            .Current()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let solid = topods::Solid(&cur).map_err(|e| ScError::RuntimeError(e.to_string()))?;
        out.push(solid);
        explorer.Next();
    }
    Ok(out)
}

// py: lathe_cam/banded_target.py::_touches_axis @ 6ada24b5419e
pub fn _touches_axis(solid: &TopoDS_Shape, z0: f64, z1: f64) -> ScResult<bool> {
    let mut mk_edge = BRepBuilderAPI_MakeEdge::from_pnts(
        &gp_Pnt::new(0.0, 0.0, z0 - 1.0),
        &gp_Pnt::new(0.0, 0.0, z1 + 1.0),
    )
    .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let axis = mk_edge
        .Edge()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let distance = BRepExtrema_DistShapeShape::new(solid, &axis)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    if !distance.IsDone() {
        return Ok(false);
    }
    let val = distance
        .Value()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    Ok(val <= TOL_MM)
}

// py: lathe_cam/banded_target.py::banded_target @ 5d5464731699
pub fn banded_target(
    geometry: &StepGeometry,
    avoid: &BTreeSet<i64>,
    envelope_angles: &[f64],
) -> ScResult<Option<(TopoDS_Shape, Vec<JsonMap<String, Value>>)>> {
    let mut sections: Vec<SectionModel> = Vec::new();
    let mut angles: Vec<f64> = Vec::new();
    for angle in candidate_angles(geometry, avoid, envelope_angles)? {
        let mut section = extract_section_loops(
            geometry,
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 1.0),
            Some((angle.cos(), angle.sin(), 0.0)),
            None,
        )?;
        if section.issues.is_empty() && !section.loops.is_empty() && section.faces().len() == 1 {
            sections.push(section);
            angles.push(angle);
        }
    }

    let (breaks, outer) = _z_breaks(geometry, avoid)?;
    if breaks.len() < 2 || sections.is_empty() {
        return Ok(None);
    }

    let z_dir = gp_Dir::new(0.0, 0.0, 1.0).map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let z_ax1 = gp_Ax1::new(&gp_Pnt::new(0.0, 0.0, 0.0), &z_dir);
    let mut revolutions: BTreeMap<usize, Option<TopoDS_Shape>> = BTreeMap::new();

    let mut plan: Vec<(f64, f64, Vec<usize>, Option<f64>)> = Vec::new();
    for w in breaks.windows(2) {
        let (z0, z1) = (w[0], w[1]);
        let edges: Vec<Vec<BandEdge>> = sections
            .iter()
            .map(|section| _band_edges(section, z0, z1))
            .collect();
        let reach: Vec<f64> = edges
            .iter()
            .map(|rows| {
                rows.iter()
                    .flat_map(|(_ids, _kind, segs)| segs.iter())
                    .flat_map(|&(a, b)| [a.1, b.1])
                    .fold(None::<f64>, |acc, r| Some(acc.map_or(r, |m| m.max(r))))
                    .unwrap_or(0.0)
            })
            .collect();
        let radius = reach.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let tol = TOL_MM.max(radius * 1e-9);

        let valid = |rows: &[BandEdge]| -> bool {
            // Each piece on a face to remove is a corner line at the largest radius of the band.
            rows.iter().all(|(ids, kind, segments)| {
                ids.is_disjoint(avoid)
                    || (kind == "line"
                        && segments.iter().all(|&(a, b)| {
                            (a.1 - radius).abs() <= tol && (b.1 - radius).abs() <= tol
                        }))
            })
        };

        let good: Vec<usize> = edges
            .iter()
            .enumerate()
            .filter(|(_, rows)| !rows.is_empty() && valid(rows))
            .map(|(i, _)| i)
            .collect();
        if good.is_empty() {
            return Ok(None);
        }
        let full: Vec<usize> = good
            .iter()
            .copied()
            .filter(|&i| reach[i] >= radius - tol)
            .collect();

        let source_indices = if full.is_empty() { &good } else { &full };
        let mut chosen: Vec<usize> = Vec::new();
        let mut seen: BTreeSet<BTreeSet<(PyFloat, PyFloat, PyFloat, PyFloat)>> = BTreeSet::new();
        for &i in source_indices {
            let key = _signature(&edges[i]);
            if seen.insert(key) {
                chosen.push(i);
            }
        }

        let fill = if full.is_empty() { Some(radius) } else { None };
        let merge_prev = plan
            .last()
            .is_some_and(|prev| prev.2 == chosen && prev.3 == fill);
        if merge_prev {
            if let Some(last) = plan.last_mut() {
                last.1 = z1;
            }
        } else {
            plan.push((z0, z1, chosen, fill));
        }
    }

    let big = outer + 10.0;
    let mut shape: Option<TopoDS_Shape> = None;
    for &(z0, z1, ref chosen, fill) in &plan {
        let mut band: Option<TopoDS_Shape> = None;
        for &i in chosen {
            let solid_opt = if let Some(cached) = revolutions.get(&i) {
                cached.clone()
            } else {
                let face = sections[i].faces()[0].clone();
                let mut maker = BRepPrimAPI_MakeRevol::new(&face, &z_ax1, 2.0 * PI, true)
                    .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                let built = if maker.IsDone() {
                    maker.Shape().ok()
                } else {
                    None
                };
                revolutions.insert(i, built.clone());
                built
            };
            let Some(solid) = solid_opt else {
                return Ok(None);
            };
            let slab = _slab(big, z0, z1)?;
            let Some(clipped) = _boolean("common", &solid, &slab) else {
                return Ok(None);
            };
            band = match band {
                None => Some(clipped),
                Some(prev) => match _boolean("fuse", &prev, &clipped) {
                    Some(fused) => Some(fused),
                    None => return Ok(None),
                },
            };
        }
        let mut band_shape = match band {
            Some(b) => b,
            None => return Ok(None),
        };
        if let Some(fill_r) = fill {
            let slab = _slab(fill_r, z0, z1)?;
            let Some(gap) = _boolean("cut", &slab, &band_shape) else {
                return Ok(None);
            };
            for void in _solids(&gap)? {
                if !_touches_axis(&void, z0, z1)? {
                    match _boolean("fuse", &band_shape, &void) {
                        Some(fused) => band_shape = fused,
                        None => return Ok(None),
                    }
                }
            }
        }
        shape = match shape {
            None => Some(band_shape),
            Some(prev) => match _boolean("fuse", &prev, &band_shape) {
                Some(fused) => Some(fused),
                None => return Ok(None),
            },
        };
    }

    let Some(shape) = shape else {
        return Ok(None);
    };
    let mut unify = ShapeUpgrade_UnifySameDomain::new(&shape, true, true, true)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    unify
        .Build()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let unified = unify
        .Shape()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let mut solids = _solids(&unified)?;
    if solids.len() != 1 {
        return Ok(None);
    }

    let bands: Vec<JsonMap<String, Value>> = plan
        .iter()
        .map(|(z0, z1, chosen, fill)| {
            let mut row = JsonMap::new();
            row.insert("z_from_mm".to_string(), Value::from(py_round(*z0, 6)));
            row.insert("z_to_mm".to_string(), Value::from(py_round(*z1, 6)));
            row.insert(
                "section_angles_rad".to_string(),
                Value::Array(
                    chosen
                        .iter()
                        .map(|&i| Value::from(py_round(angles[i], 9)))
                        .collect(),
                ),
            );
            row.insert(
                "turned_radius_mm".to_string(),
                match fill {
                    None => Value::Null,
                    Some(r) => Value::from(py_round(*r, 6)),
                },
            );
            row
        })
        .collect();

    Ok(Some((solids.remove(0), bands)))
}
