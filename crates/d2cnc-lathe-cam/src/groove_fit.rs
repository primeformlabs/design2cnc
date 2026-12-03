//! Groove width limits and analytic axial clearance before motion planning.

use std::collections::BTreeSet;
use std::f64::consts::PI;
use std::path::PathBuf;
use std::sync::OnceLock;

use d2cnc_classifier::geometry_loader::load_step_geometry_from_bytes;
use d2cnc_classifier::models::StepGeometry;
use sc_occ::gp::{gp_Ax2, gp_Dir, gp_Pnt};
use sc_occ::BRep::BRep_Builder;
use sc_occ::BRepBuilderAPI::{
    BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire,
};
use sc_occ::BRepPrimAPI::BRepPrimAPI_MakeCylinder;
use sc_occ::IFSelect::IFSelect_RetDone;
use sc_occ::STEPControl::{STEPControl_AsIs, STEPControl_Writer};
use sc_occ::ShapeUpgrade::ShapeUpgrade_UnifySameDomain;
use sc_occ::TopoDS::{TopoDS_Compound, TopoDS_Shape, TopoDS_Wire};
use sc_occ::GC::GC_MakeArcOfCircle;
use sc_py::{JsonMap, PyFloat, ScError, ScResult, Value};

use crate::cam_resources::finite;
use crate::geometry_service::compare_solids;
use crate::material_regions::{
    extract_section_loops, revolve_section, validate_region_reconstruction,
};
use crate::milling_sweep::boolean;

pub const GAP_CLEARANCE_MM: f64 = 0.01;
pub const ASSUMED_MESSAGE: &str =
    "No general tolerance was sent; the engine used ISO 2768-m for groove widths.";

const GROOVE_WIDTH_STANDARDS_JSON: &str =
    include_str!("../resources/groove_width_standards.json");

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

fn points_zr(feature: &JsonMap<String, Value>) -> Vec<(f64, f64)> {
    feature
        .get("points_zr")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(|p| {
                    let pair = p.as_array()?;
                    if pair.len() < 2 {
                        return None;
                    }
                    Some((val_f64(pair.first())?, val_f64(pair.get(1))?))
                })
                .collect()
        })
        .unwrap_or_default()
}

fn center_zr(feature: &JsonMap<String, Value>) -> ScResult<(f64, f64)> {
    let arr = feature
        .get("center_zr_mm")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("center_zr_mm".to_string()))?;
    if arr.len() < 2 {
        return Err(ScError::ValueError("invalid center_zr_mm".to_string()));
    }
    let z = val_f64(arr.first()).ok_or_else(|| ScError::ValueError("invalid z".to_string()))?;
    let r = val_f64(arr.get(1)).ok_or_else(|| ScError::ValueError("invalid r".to_string()))?;
    Ok((z, r))
}

fn dist2(a: (f64, f64), b: (f64, f64)) -> f64 {
    sc_py::py_hypot(a.0 - b.0, a.1 - b.1)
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

// py: lathe_cam/groove_fit.py::standards @ b5e589238b1c
pub fn standards() -> &'static JsonMap<String, Value> {
    static TABLE: OnceLock<JsonMap<String, Value>> = OnceLock::new();
    TABLE.get_or_init(|| {
        serde_json::from_str::<JsonMap<String, Value>>(GROOVE_WIDTH_STANDARDS_JSON)
            .expect("valid groove_width_standards.json")
    })
}

// py: lathe_cam/groove_fit.py::general_tolerance @ 87f4cef70189
pub fn general_tolerance(options: &Value) -> ScResult<String> {
    let Some(opts) = options.as_object() else {
        return Err(ScError::ValueError(
            "The options value must be an object.".to_string(),
        ));
    };
    let value = match opts.get("general_tolerance") {
        None => "m",
        Some(Value::String(s)) => s.as_str(),
        Some(_) => {
            return Err(ScError::ValueError(
                "The general_tolerance must be f, m, c, or v.".to_string(),
            ));
        }
    };
    if !matches!(value, "f" | "m" | "c" | "v") {
        return Err(ScError::ValueError(
            "The general_tolerance must be f, m, c, or v.".to_string(),
        ));
    }
    Ok(value.to_string())
}

// py: lathe_cam/groove_fit.py::width_tolerance @ 22182fc1079a
pub fn width_tolerance(
    feature: &JsonMap<String, Value>,
    options: Option<&Value>,
) -> ScResult<([f64; 2], String, bool)> {
    let empty_obj = Value::Object(JsonMap::new());
    let opts_val = options.unwrap_or(&empty_obj);
    let grade = general_tolerance(opts_val)?;
    let opts_map = opts_val.as_object().unwrap();
    let table = standards();
    let width_val = feature.get("width_mm");
    let width = match width_val {
        Some(v) if finite(v) => val_f64(Some(v)).unwrap_or(0.0),
        _ => {
            return Err(ScError::ValueError(
                "A groove needs a positive finite width.".to_string(),
            ));
        }
    };
    if width <= 0.0 {
        return Err(ScError::ValueError(
            "A groove needs a positive finite width.".to_string(),
        ));
    }
    let diameter_val = feature.get("entry_diameter_mm");
    let radius_val = feature.get("radius_mm");
    let standard = if feature.get("side").and_then(Value::as_str) == Some("od") {
        "DIN 471"
    } else {
        "DIN 472"
    };
    let epsilon = val_f64(table.get("dimension_match_mm")).unwrap_or(0.02);

    if let (Some(dv), Some(rv)) = (diameter_val, radius_val) {
        if finite(dv) && finite(rv) {
            let diameter = val_f64(Some(dv)).unwrap_or(0.0);
            let radius = val_f64(Some(rv)).unwrap_or(0.0);
            if let Some(rings) = table
                .get("retaining_rings")
                .and_then(Value::as_object)
                .and_then(|m| m.get(standard))
                .and_then(Value::as_array)
            {
                for row in rings {
                    let Some(arr) = row.as_array() else {
                        continue;
                    };
                    if arr.len() < 3 {
                        continue;
                    }
                    let (Some(d1), Some(d2), Some(m)) = (
                        val_f64(arr.first()),
                        val_f64(arr.get(1)),
                        val_f64(arr.get(2)),
                    ) else {
                        continue;
                    };
                    if (diameter - d1).abs() <= epsilon
                        && (2.0 * radius - d2).abs() <= epsilon
                        && (width - m).abs() <= 1e-6
                    {
                        if let Some(h13) = table.get("h13").and_then(Value::as_array) {
                            for hrow in h13 {
                                if let Some(harr) = hrow.as_array() {
                                    if harr.len() >= 2 {
                                        let lim = val_f64(harr.first()).unwrap_or(0.0);
                                        let val = val_f64(harr.get(1)).unwrap_or(0.0);
                                        if m <= lim {
                                            return Ok((
                                                [0.0, val],
                                                format!("{standard} H13"),
                                                false,
                                            ));
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    let grade_idx = match grade.as_str() {
        "f" => 0,
        "m" => 1,
        "c" => 2,
        _ => 3,
    };
    let defaulted = !opts_map.contains_key("general_tolerance");
    if let Some(linear) = table.get("linear").and_then(Value::as_array) {
        for row in linear {
            let Some(arr) = row.as_array() else {
                continue;
            };
            if arr.len() < 6 {
                continue;
            }
            let lower = val_f64(arr.first()).unwrap_or(0.0);
            let upper = val_f64(arr.get(1)).unwrap_or(0.0);
            if width >= lower - 1e-9 && width <= upper + 1e-9 {
                let deviation = val_f64(arr.get(2 + grade_idx));
                let limits = match deviation {
                    Some(d) => [-d, d],
                    None => [0.0, 0.0],
                };
                return Ok((limits, format!("ISO 2768-1 {grade}"), defaulted));
            }
        }
    }
    Ok(([0.0, 0.0], format!("ISO 2768-1 {grade}"), defaulted))
}

// py: lathe_cam/groove_fit.py::apply_width_tolerances @ 0aed4d253162
pub fn apply_width_tolerances(
    features: &mut [JsonMap<String, Value>],
    options: Option<&Value>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let mut warnings: Vec<JsonMap<String, Value>> = Vec::new();
    let mut assumed: Vec<Value> = Vec::new();
    for feature in features.iter_mut() {
        if feature.get("kind").and_then(Value::as_str) != Some("groove") {
            continue;
        }
        let (limits, source, defaulted) = width_tolerance(feature, options)?;
        feature.insert(
            "width_tolerance_mm".to_string(),
            Value::Array(vec![Value::from(limits[0]), Value::from(limits[1])]),
        );
        feature.insert("width_tolerance_source".to_string(), Value::String(source));
        if defaulted {
            if let Some(fid) = feature.get("feature_id").cloned() {
                assumed.push(fid);
            }
        }
    }
    if !assumed.is_empty() {
        let mut w = JsonMap::new();
        w.insert(
            "code".to_string(),
            Value::String("general_tolerance_assumed".to_string()),
        );
        w.insert("severity".to_string(), Value::String("warning".to_string()));
        w.insert(
            "message".to_string(),
            Value::String(ASSUMED_MESSAGE.to_string()),
        );
        w.insert("feature_ids".to_string(), Value::Array(assumed));
        warnings.push(w);
    }
    Ok(warnings)
}

// py: lathe_cam/groove_fit.py::plunge_count @ 13e19ec1ae85
pub fn plunge_count(nominal: f64, width: f64) -> i64 {
    let count = ((nominal - 1e-9) / width).ceil() as i64;
    count.max(1)
}

// py: lathe_cam/groove_fit.py::width_deviation @ 0d078ad74647
pub fn width_deviation(
    feature: &JsonMap<String, Value>,
    width: f64,
) -> Option<JsonMap<String, Value>> {
    let nominal = val_f64(feature.get("width_mm"))?;
    if width <= nominal + 1e-9 {
        return None;
    }
    let mut out = JsonMap::new();
    out.insert(
        "feature_id".to_string(),
        feature.get("feature_id").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "kind".to_string(),
        Value::String("groove_width".to_string()),
    );
    out.insert("nominal_width_mm".to_string(), Value::from(nominal));
    out.insert("produced_width_mm".to_string(), Value::from(width));
    out.insert(
        "width_tolerance_mm".to_string(),
        feature
            .get("width_tolerance_mm")
            .cloned()
            .unwrap_or(Value::Array(Vec::new())),
    );
    out.insert(
        "tolerance_source".to_string(),
        feature
            .get("width_tolerance_source")
            .cloned()
            .unwrap_or(Value::Null),
    );
    Some(out)
}

// py: lathe_cam/groove_fit.py::_at_radius @ 9526e6b66072
pub fn _at_radius(feature: &JsonMap<String, Value>, radius: f64) -> Vec<f64> {
    let points = points_zr(feature);
    if feature.get("profile_kind").and_then(Value::as_str) == Some("arc") {
        let Ok(center) = center_zr(feature) else {
            return Vec::new();
        };
        let Some(circle) = val_f64(feature.get("radius_mm")) else {
            return Vec::new();
        };
        let y = (radius - center.1) / circle;
        if y.abs() > 1.0 + 1e-10 {
            return Vec::new();
        }
        let angle = y.clamp(-1.0, 1.0).asin();
        if points.is_empty() {
            return Vec::new();
        }
        let start = (points[0].1 - center.1).atan2(points[0].0 - center.0);
        let sweep = val_f64(feature.get("sweep_rad")).unwrap_or(0.0);
        let mut result = Vec::new();
        for theta in [angle, PI - angle] {
            let diff = if sweep > 0.0 {
                theta - start
            } else {
                start - theta
            };
            let distance = py_mod_2pi(diff);
            if distance <= sweep.abs() + 1e-8 || (distance - 2.0 * PI).abs() < 1e-8 {
                result.push(center.0 + circle * theta.cos());
            }
        }
        return result;
    }
    let mut result = Vec::new();
    for pair in points.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        if (b.1 - a.1).abs() > 1e-10
            && a.1.min(b.1) - 1e-9 <= radius
            && radius <= a.1.max(b.1) + 1e-9
        {
            result.push(a.0 + (b.0 - a.0) * (radius - a.1) / (b.1 - a.1));
        }
    }
    result
}

// py: lathe_cam/groove_fit.py::radial_bounds @ 364de243714e
pub fn radial_bounds(feature: &JsonMap<String, Value>) -> (f64, f64) {
    let mut radii: Vec<f64> = points_zr(feature).into_iter().map(|p| p.1).collect();
    if feature.get("profile_kind").and_then(Value::as_str) == Some("arc") {
        if let (Ok(center), Some(radius)) = (center_zr(feature), val_f64(feature.get("radius_mm")))
        {
            for value in [center.1 - radius, center.1 + radius] {
                if !_at_radius(feature, value).is_empty() {
                    radii.push(value);
                }
            }
        }
    }
    let low = radii.iter().copied().fold(f64::INFINITY, f64::min);
    let high = radii.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    (low, high)
}

// py: lathe_cam/groove_fit.py::_radii_at_z @ 98fc57f68bbf
pub fn _radii_at_z(feature: &JsonMap<String, Value>, z: f64) -> Vec<f64> {
    if feature.get("profile_kind").and_then(Value::as_str) == Some("arc") {
        let Ok(center) = center_zr(feature) else {
            return Vec::new();
        };
        let Some(radius) = val_f64(feature.get("radius_mm")) else {
            return Vec::new();
        };
        let squared = radius * radius - (z - center.0) * (z - center.0);
        if squared < -1e-10 {
            return Vec::new();
        }
        let offset = squared.max(0.0).sqrt();
        let mut out = Vec::new();
        for r in [center.1 - offset, center.1 + offset] {
            if _at_radius(feature, r)
                .iter()
                .any(|&value| (value - z).abs() <= 1e-7)
            {
                out.push(r);
            }
        }
        return out;
    }
    let mut result = Vec::new();
    let points = points_zr(feature);
    for pair in points.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        if (b.0 - a.0).abs() > 1e-10 && a.0.min(b.0) <= z && z <= a.0.max(b.0) {
            result.push(a.1 + (b.1 - a.1) * (z - a.0) / (b.0 - a.0));
        }
    }
    result
}

// py: lathe_cam/groove_fit.py::free_gap_at_radius @ 399b1041a890
pub fn free_gap_at_radius(features: &[JsonMap<String, Value>], z: f64, mut radius: f64) -> f64 {
    let mut boundaries: Vec<f64> = Vec::new();
    for f in features {
        for p in points_zr(f) {
            boundaries.push(p.1);
        }
        if f.get("profile_kind").and_then(Value::as_str) == Some("arc") {
            if let (Ok(c), Some(r)) = (center_zr(f), val_f64(f.get("radius_mm"))) {
                boundaries.push(c.1 - r);
                boundaries.push(c.1 + r);
            }
        }
    }
    if boundaries.iter().any(|&val| (radius - val).abs() <= 1e-9) {
        radius += 1e-7;
    }
    let mut crossings: Vec<f64> = Vec::new();
    for f in features {
        let kind = f.get("kind").and_then(Value::as_str).unwrap_or("");
        if matches!(kind, "groove" | "bore") {
            continue;
        }
        crossings.extend(_at_radius(f, radius));
    }
    crossings.sort_by(|a, b| a.total_cmp(b));
    let mut unique: Vec<f64> = Vec::new();
    for value in crossings {
        if unique.is_empty() || value - *unique.last().unwrap() > 1e-7 {
            unique.push(value);
        }
    }
    let mut candidates: Vec<(f64, f64)> = Vec::new();
    let mut idx = 1usize;
    while idx + 1 < unique.len() {
        let a = unique[idx];
        let b = unique[idx + 1];
        if a - 1e-7 <= z && z <= b + 1e-7 {
            candidates.push((b - a, (a + b) / 2.0));
        }
        idx += 2;
    }
    if !candidates.is_empty() {
        candidates.sort_by(|x, y| x.0.total_cmp(&y.0).then_with(|| x.1.total_cmp(&y.1)));
        return candidates[0].0;
    }
    if unique.is_empty() || z <= unique[0] + 1e-7 || z >= *unique.last().unwrap() - 1e-7 {
        return f64::INFINITY;
    }
    0.0
}

// py: lathe_cam/groove_fit.py::_gap_radii @ f72200293c3e
pub fn _gap_radii(features: &[JsonMap<String, Value>], low: f64, high: f64) -> Vec<f64> {
    let mut radii: BTreeSet<PyFloat> = BTreeSet::new();
    radii.insert(PyFloat(low));
    radii.insert(PyFloat(high));
    let arcs: Vec<(usize, &JsonMap<String, Value>)> = features
        .iter()
        .enumerate()
        .filter(|(_, f)| f.get("profile_kind").and_then(Value::as_str) == Some("arc"))
        .collect();
    for other in features {
        for p in points_zr(other) {
            if low <= p.1 && p.1 <= high {
                radii.insert(PyFloat(p.1));
            }
        }
    }
    for (_, arc) in &arcs {
        if let (Ok(c), Some(r)) = (center_zr(arc), val_f64(arc.get("radius_mm"))) {
            for val in [c.1 - r, c.1 + r] {
                if low <= val && val <= high {
                    radii.insert(PyFloat(val));
                }
            }
            for other in features {
                if other.get("profile_kind").and_then(Value::as_str) == Some("arc") {
                    continue;
                }
                let pts = points_zr(other);
                for pair in pts.windows(2) {
                    let (a, b) = (pair[0], pair[1]);
                    if (b.1 - a.1).abs() <= 1e-9 {
                        continue;
                    }
                    let slope = (b.0 - a.0) / (b.1 - a.1);
                    let offset = slope.abs() * r / (1.0 + slope * slope).sqrt();
                    for val in [c.1 - offset, c.1 + offset] {
                        if low <= val && val <= high {
                            radii.insert(PyFloat(val));
                        }
                    }
                }
            }
        }
    }
    for (ia, a) in &arcs {
        for (ib, b) in &arcs {
            if ia == ib {
                continue;
            }
            if let (Ok(ca_p), Ok(cb_p), Some(ra), Some(rb)) = (
                center_zr(a),
                center_zr(b),
                val_f64(a.get("radius_mm")),
                val_f64(b.get("radius_mm")),
            ) {
                let (ca, cb) = (ca_p.1, cb_p.1);
                for (denom, numer) in [(rb - ra, rb * ca - ra * cb), (rb + ra, rb * ca + ra * cb)] {
                    if denom.abs() > 1e-9 {
                        let value = numer / denom;
                        if low <= value && value <= high {
                            radii.insert(PyFloat(value));
                        }
                    }
                }
            }
        }
    }
    let ordered: Vec<f64> = radii.iter().map(|p| p.0).collect();
    let mut probes: BTreeSet<PyFloat> = radii;
    for pair in ordered.windows(2) {
        probes.insert(PyFloat((pair[0] + pair[1]) / 2.0));
    }
    for &radius in &ordered {
        for val in [radius - 1e-7, radius + 1e-7] {
            if low <= val && val <= high {
                probes.insert(PyFloat(val));
            }
        }
    }
    probes.into_iter().map(|p| p.0).collect()
}

// py: lathe_cam/groove_fit.py::_floor_and_lip @ 24fe98b04851
pub fn _floor_and_lip(feature: &JsonMap<String, Value>) -> (f64, f64) {
    let radii: Vec<f64> = points_zr(feature).into_iter().map(|p| p.1).collect();
    let od = feature.get("side").and_then(Value::as_str).unwrap_or("od") == "od";
    let floor = match val_f64(feature.get("radius_mm")) {
        Some(r) => r,
        None => {
            if od {
                radii.iter().copied().fold(f64::INFINITY, f64::min)
            } else {
                radii.iter().copied().fold(f64::NEG_INFINITY, f64::max)
            }
        }
    };
    if let Some(entry_d) = val_f64(feature.get("entry_diameter_mm")) {
        return (floor, entry_d / 2.0);
    }
    let depth = val_f64(feature.get("depth_mm")).unwrap_or(0.0);
    let lip = if od { floor + depth } else { floor - depth };
    (floor, lip)
}

// py: lathe_cam/groove_fit.py::minimum_free_gap @ 8f71b1c1f925
pub fn minimum_free_gap(
    features: &[JsonMap<String, Value>],
    feature: &JsonMap<String, Value>,
) -> f64 {
    if feature.get("kind").and_then(Value::as_str) == Some("groove") {
        let width_tol_hi = feature
            .get("width_tolerance_mm")
            .and_then(Value::as_array)
            .and_then(|a| val_f64(a.get(1)))
            .unwrap_or(0.0);
        let mut gap = val_f64(feature.get("width_mm")).unwrap_or(0.0) + width_tol_hi;
        let has_profile_points = features.iter().any(|f| {
            let k = f.get("kind").and_then(Value::as_str).unwrap_or("");
            !matches!(k, "groove" | "bore") && !points_zr(f).is_empty()
        });
        if !has_profile_points {
            return gap;
        }
        let (floor, lip) = _floor_and_lip(feature);
        let mouth = groove_mouth_feature(features, feature);
        let (low, mut high) = if floor <= lip {
            (floor, lip)
        } else {
            (lip, floor)
        };
        let is_od = feature.get("side").and_then(Value::as_str).unwrap_or("od") == "od";
        if is_od {
            let max_r = features
                .iter()
                .filter(|f| !points_zr(f).is_empty())
                .map(|f| radial_bounds(f).1)
                .fold(f64::NEG_INFINITY, f64::max);
            high = max_r + 1e-7;
        }
        let z0 = val_f64(feature.get("z0_mm")).unwrap_or(0.0);
        let z1 = val_f64(feature.get("z1_mm")).unwrap_or(0.0);
        let z = (z0 + z1) / 2.0;
        let band_lo = floor.min(lip);
        let band_hi = floor.max(lip);
        let mouth_r = mouth.as_ref().and_then(|m| val_f64(m.get("radius_mm")));
        for radius in _gap_radii(features, low, high) {
            if band_lo - 1e-8 <= radius && radius <= band_hi + 1e-8 {
                continue;
            }
            let probe = if is_od { radius + 1e-7 } else { radius - 1e-7 };
            let mut entry_gap = free_gap_at_radius(features, z, probe);
            if let Some(mr) = mouth_r {
                if radius <= mr + 1e-8 {
                    entry_gap += width_tol_hi;
                }
            }
            gap = gap.min(entry_gap);
        }
        return gap;
    }

    let points = points_zr(feature);
    if points.is_empty() {
        return 0.0;
    }
    let (low, high) = radial_bounds(feature);
    let mut gap = f64::INFINITY;
    for radius in _gap_radii(features, low, high) {
        let mut zs = _at_radius(feature, radius);
        if zs.is_empty() && high - low < 1e-9 {
            zs = points.iter().map(|p| p.0).collect();
        }
        for z in zs {
            gap = gap.min(free_gap_at_radius(features, z, radius + 1e-7));
        }
    }
    let top = features
        .iter()
        .filter(|f| !points_zr(f).is_empty())
        .map(|f| radial_bounds(f).1)
        .fold(f64::NEG_INFINITY, f64::max);
    if top > high + 1e-8 {
        let mut entries: Vec<f64> = vec![points[0].0];
        let last_z = points[points.len() - 1].0;
        if (last_z - points[0].0).abs() > 0.0 {
            entries.push(last_z);
        }
        let mut radii_set: BTreeSet<PyFloat> = _gap_radii(features, high, top + 1e-7)
            .into_iter()
            .map(PyFloat)
            .collect();
        let mut crossings: Vec<f64> = Vec::new();
        for f in features {
            for &z in &entries {
                for r in _radii_at_z(f, z) {
                    if high < r && r <= top {
                        crossings.push(r);
                        radii_set.insert(PyFloat(r));
                    }
                }
            }
        }
        for r in crossings {
            for shift in [-1e-7, 1e-7] {
                let shifted = r + shift;
                if high < shifted && shifted <= top {
                    radii_set.insert(PyFloat(shifted));
                }
            }
        }
        let ordered: Vec<f64> = radii_set.iter().map(|p| p.0).collect();
        for pair in ordered.windows(2) {
            radii_set.insert(PyFloat((pair[0] + pair[1]) / 2.0));
        }
        for PyFloat(radius) in radii_set {
            if radius > high + 1e-8 {
                for &z in &entries {
                    gap = gap.min(free_gap_at_radius(features, z, radius));
                }
            }
        }
    }
    gap
}

// py: lathe_cam/groove_fit.py::blade_fits @ 8f476cdfa301
pub fn blade_fits(width: &Value, gap: f64, clearance_mm: f64) -> bool {
    if !finite(width) {
        return false;
    }
    let Some(w) = val_f64(Some(width)) else {
        return false;
    };
    w > 0.0 && w <= gap - clearance_mm + 1e-9
}

// py: lathe_cam/groove_fit.py::groove_mouth_feature @ 59205ac9617e
pub fn groove_mouth_feature(
    features: &[JsonMap<String, Value>],
    groove: &JsonMap<String, Value>,
) -> Option<JsonMap<String, Value>> {
    let source: BTreeSet<String> = groove
        .get("source_edges")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().map(|v| v.to_string()).collect())
        .unwrap_or_default();
    let walls: Vec<&JsonMap<String, Value>> = features
        .iter()
        .filter(|f| {
            f.get("side").and_then(Value::as_str) == Some("radial_wall")
                && f.get("source_edges")
                    .and_then(Value::as_array)
                    .is_some_and(|arr| arr.iter().any(|v| source.contains(&v.to_string())))
        })
        .collect();
    if walls.len() != 2 || groove.get("side").and_then(Value::as_str) != Some("od") {
        return None;
    }
    let mut lips: Vec<(f64, f64)> = Vec::with_capacity(2);
    for w in &walls {
        let pts = points_zr(w);
        let lip = sc_py::py_max_by_key(pts, |p| PyFloat(p.1))?;
        lips.push(lip);
    }
    let mut arcs: Vec<&JsonMap<String, Value>> = Vec::new();
    for lip in lips {
        let adjacent: Vec<&JsonMap<String, Value>> = features
            .iter()
            .filter(|f| {
                if f.get("profile_kind").and_then(Value::as_str) != Some("arc")
                    || f.get("side").and_then(Value::as_str) != Some("od")
                    || val_f64(f.get("sweep_rad")).unwrap_or(0.0) <= 0.0
                {
                    return false;
                }
                let pts = points_zr(f);
                if pts.is_empty() {
                    return false;
                }
                dist2(lip, pts[0]) < 1e-7 || dist2(lip, pts[pts.len() - 1]) < 1e-7
            })
            .collect();
        if adjacent.len() != 1 {
            return None;
        }
        arcs.push(adjacent[0]);
    }
    let mut ends: Vec<(f64, f64)> = Vec::with_capacity(2);
    for a in &arcs {
        let pts = points_zr(a);
        let end = sc_py::py_max_by_key(pts, |p| PyFloat(p.1))?;
        ends.push(end);
    }
    if (ends[0].1 - ends[1].1).abs() > 1e-7 {
        return None;
    }
    let (z0, z1) = if ends[0].0 <= ends[1].0 {
        (ends[0].0, ends[1].0)
    } else {
        (ends[1].0, ends[0].0)
    };
    let mut out = groove.clone();
    out.insert("z0_mm".to_string(), Value::from(z0));
    out.insert("z1_mm".to_string(), Value::from(z1));
    out.insert("width_mm".to_string(), Value::from(z1 - z0));
    out.insert("radius_mm".to_string(), Value::from(ends[0].1));
    out.insert("depth_mm".to_string(), Value::from(0.0));
    let mouth_ids: Vec<Value> = arcs
        .iter()
        .map(|f| f.get("feature_id").cloned().unwrap_or(Value::Null))
        .collect();
    out.insert(
        "mouth_source_feature_ids".to_string(),
        Value::Array(mouth_ids),
    );
    Some(out)
}

// py: lathe_cam/groove_fit.py::_revolved_width_target @ ea8403c6270f
pub fn _revolved_width_target(
    geometry: &StepGeometry,
    features: &[JsonMap<String, Value>],
    deviations: &[JsonMap<String, Value>],
) -> ScResult<Option<TopoDS_Compound>> {
    let mut section = extract_section_loops(
        geometry,
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 1.0),
        Some((0.0, 1.0, 0.0)),
        None,
    )?;
    let check = validate_region_reconstruction(&mut section, geometry)?;
    if !check.get("ok").and_then(Value::as_bool).unwrap_or(false) {
        return Ok(None);
    }
    let mut changes: Vec<(&JsonMap<String, Value>, f64)> = Vec::new();
    for d in deviations {
        let fid = d.get("feature_id").and_then(Value::as_str).unwrap_or("");
        let feat = features
            .iter()
            .find(|f| f.get("feature_id").and_then(Value::as_str) == Some(fid))
            .ok_or_else(|| ScError::StopIteration("deviation feature not found".to_string()))?;
        let produced = val_f64(d.get("produced_width_mm")).unwrap_or(0.0);
        let nominal = val_f64(d.get("nominal_width_mm")).unwrap_or(0.0);
        changes.push((feat, produced - nominal));
    }
    let point = |p: (f64, f64)| -> gp_Pnt {
        let (mut z, r) = p;
        for &(feature, extension) in &changes {
            let r_floor = val_f64(feature.get("radius_mm")).unwrap_or(0.0);
            let r_entry = val_f64(feature.get("entry_diameter_mm")).unwrap_or(0.0) / 2.0;
            let (low, high) = if r_floor <= r_entry {
                (r_floor, r_entry)
            } else {
                (r_entry, r_floor)
            };
            let z0 = val_f64(feature.get("z0_mm")).unwrap_or(0.0);
            if (z - z0).abs() < 1e-7 && low - 1e-7 <= r && r <= high + 1e-7 {
                z -= extension;
            }
        }
        gp_Pnt::new(z, r, 0.0)
    };

    let mut wires: Vec<(&JsonMap<String, Value>, TopoDS_Wire)> = Vec::new();
    for lp in &section.loops {
        let mut wire_builder = BRepBuilderAPI_MakeWire::new();
        let edges = lp
            .get("edges")
            .and_then(Value::as_array)
            .cloned()
            .unwrap_or_default();
        for edge_val in &edges {
            let Some(edge) = edge_val.as_object() else {
                continue;
            };
            let pts = points_zr(edge);
            let kind = edge.get("kind").and_then(Value::as_str).unwrap_or("");
            if kind == "arc" {
                let p0 = point(pts[0]);
                let pm = point(pts[pts.len() / 2]);
                let p1 = point(pts[pts.len() - 1]);
                let arc = GC_MakeArcOfCircle::from_3pnts(&p0, &pm, &p1)
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?;
                let curve = arc
                    .Value()
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?;
                let mut mk = BRepBuilderAPI_MakeEdge::from_curve(&curve)
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?;
                let e_shape = mk
                    .Edge()
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?;
                wire_builder
                    .Add(&e_shape)
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            } else if kind == "line" {
                let p0 = point(pts[0]);
                let p1 = point(pts[pts.len() - 1]);
                let mut mk = BRepBuilderAPI_MakeEdge::from_pnts(&p0, &p1)
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?;
                let e_shape = mk
                    .Edge()
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?;
                wire_builder
                    .Add(&e_shape)
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            } else {
                return Err(ScError::ValueError(
                    "The groove width target has an unsupported source curve.".to_string(),
                ));
            }
        }
        let built_wire = wire_builder
            .Wire()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        wires.push((lp, built_wire));
    }

    let builder = BRep_Builder::new();
    let mut compound = TopoDS_Compound::new();
    builder
        .MakeCompound(&mut compound)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    for (lp, wire) in &wires {
        if lp.get("hole").and_then(Value::as_bool).unwrap_or(false) {
            continue;
        }
        let region_idx = lp.get("region_index");
        let mut face_builder = BRepBuilderAPI_MakeFace::from_wire(wire, false)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        for (hole, hole_wire) in &wires {
            if hole.get("hole").and_then(Value::as_bool).unwrap_or(false)
                && hole.get("region_index") == region_idx
            {
                face_builder
                    .Add(hole_wire)
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            }
        }
        let face = face_builder
            .Face()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        builder
            .Add(&mut compound, &face)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    }
    let revolved = revolve_section(&compound, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, 1.0, 0.0))?;
    Ok(Some(revolved))
}

// py: lathe_cam/groove_fit.py::groove_width_target @ 451467bc3377
pub fn groove_width_target(
    geometry: &StepGeometry,
    features: &[JsonMap<String, Value>],
    deviations: &[JsonMap<String, Value>],
    options: Option<&Value>,
) -> ScResult<StepGeometry> {
    if deviations.is_empty() {
        return Ok(geometry.clone());
    }
    let mut by_id: indexmap::IndexMap<String, &JsonMap<String, Value>> = indexmap::IndexMap::new();
    for f in features {
        if let Some(fid) = f.get("feature_id").and_then(Value::as_str) {
            by_id.insert(fid.to_string(), f);
        }
    }
    // A SectionTarget forwards `shape` to its 3D geometry (SectionTarget.__getattr__).
    let geometry_3d = crate::section_target::geometry_3d(geometry)?;
    let mut shape: TopoDS_Shape = geometry_3d
        .shape_ref()
        .ok_or_else(|| ScError::ValueError("geometry.shape is None".to_string()))?
        .clone();

    for deviation in deviations {
        let fid = deviation
            .get("feature_id")
            .and_then(Value::as_str)
            .unwrap_or("");
        let Some(&feature) = by_id.get(fid) else {
            return Err(ScError::ValueError(
                "The groove width deviation has no source groove.".to_string(),
            ));
        };
        if feature.get("kind").and_then(Value::as_str) != Some("groove") {
            return Err(ScError::ValueError(
                "The groove width deviation has no source groove.".to_string(),
            ));
        }
        let (limits, source, _) = width_tolerance(feature, options)?;
        let nominal = val_f64(deviation.get("nominal_width_mm")).unwrap_or(0.0);
        let produced_val = deviation.get("produced_width_mm");
        let produced_ok = produced_val.is_some_and(finite);
        let produced = val_f64(produced_val).unwrap_or(0.0);
        let feat_width = val_f64(feature.get("width_mm")).unwrap_or(0.0);
        let dev_limits: Option<[f64; 2]> = deviation
            .get("width_tolerance_mm")
            .and_then(Value::as_array)
            .and_then(|a| {
                if a.len() == 2 {
                    Some([val_f64(a.first())?, val_f64(a.get(1))?])
                } else {
                    None
                }
            });
        let dev_source = deviation
            .get("tolerance_source")
            .and_then(Value::as_str)
            .unwrap_or("");
        if (nominal - feat_width).abs() > 1e-8
            || !produced_ok
            || !(nominal < produced && produced <= nominal + limits[1] + 1e-9)
            || dev_limits != Some(limits)
            || dev_source != source
        {
            return Err(ScError::ValueError(
                "The groove width deviation exceeds its source tolerance.".to_string(),
            ));
        }
        // Keep the front wall fixed. Enlarge towards negative Z only.
        let z1 = val_f64(feature.get("z1_mm")).unwrap_or(0.0);
        let z0 = z1 - produced;
        let pnt = gp_Pnt::new(0.0, 0.0, z0);
        let dir =
            gp_Dir::new(0.0, 0.0, 1.0).map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let axis =
            gp_Ax2::new(&pnt, &dir).map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let (floor, lip) = _floor_and_lip(feature);
        let (outer, inner) = if feature.get("side").and_then(Value::as_str).unwrap_or("od") == "od"
        {
            (lip, floor)
        } else {
            (floor, lip)
        };
        let mut c_out = BRepPrimAPI_MakeCylinder::new(&axis, outer, produced)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let s_out = c_out
            .Shape()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let mut c_in = BRepPrimAPI_MakeCylinder::new(&axis, inner, produced)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let s_in = c_in
            .Shape()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let ring = boolean("cut", &s_out, &s_in)?;
        shape = boolean("cut", &shape, &ring)?;
    }

    let mut unified = ShapeUpgrade_UnifySameDomain::new(&shape, true, true, false)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    unified
        .Build()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    shape = unified
        .Shape()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;

    if let Some(rebuilt) = _revolved_width_target(geometry, features, deviations)? {
        if compare_solids(Some(&shape), Some(&rebuilt), None).status != "ok" {
            return Err(ScError::ValueError(
                "The groove width target differs from its bounded source removal.".to_string(),
            ));
        }
        shape = rebuilt;
    }

    let mut writer = STEPControl_Writer::new();
    writer
        .Transfer(&shape, STEPControl_AsIs)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let bytes = writer
        .write_to_bytes("width-target.step")
        .map_err(|_| ScError::ValueError("The groove width target export failed.".to_string()))?;
    let target = load_step_geometry_from_bytes(&bytes, "width-target.step", None)
        .map_err(|e| ScError::ValueError(format!("{e:?}")))?;
    if target.body_count != 1 {
        return Err(ScError::ValueError(
            "The groove width change does not retain one solid.".to_string(),
        ));
    }
    Ok(target)
}
