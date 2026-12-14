//! Tailstock planning for Engine C (capability tailstock_v1, d2o#687-#690).
//! Ported 1:1 from `lathe_cam/tailstock.py`.

use std::collections::BTreeSet;
use std::sync::Arc;

use d2cnc_classifier::geometry_loader::load_step_geometry_from_bytes;
use d2cnc_classifier::models::StepGeometry;
use sc_occ::BRepAlgoAPI::{BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse};
use sc_occ::BRepCheck::BRepCheck_Analyzer;
use sc_occ::IFSelect::IFSelect_RetDone;
use sc_occ::STEPControl::{STEPControl_AsIs, STEPControl_Writer};
use sc_occ::ShapeUpgrade::ShapeUpgrade_UnifySameDomain;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{
    py_ceil, py_format, py_round, py_sorted_by_key, IndexMap, JsonMap, PyFormatValue, ScError,
    ScResult, Value,
};

use crate::axial_holes::centre_drill_polygon;
use crate::cam_resources::{MotionEvent, ToolContract};
use crate::material_regions::revolve_section;
use crate::meridian_replay::{_Doubt, _box, _empty, register};
use crate::region_replay::sweep_polygon;
use crate::section_target::{
    _fallback, attach_section_target, base_section, centre_hole_loops, extra_stock_loops,
    SectionTarget,
};
use crate::teaching_replay::face;
use crate::tooling::known;
use crate::turning_arcs::{
    circular_nose_radius, positive_radius_section, sweep_arc_polygon, sweep_cutting_tool,
};
use crate::turning_solid_replay::holder_section;
use crate::turning_strategies::cutting_polygon;

pub const CENTRE_TYPES: [&str; 2] = ["live", "dead"];
pub const CENTRE_HOLE_CHOICES: [&str; 2] = ["keep", "remove"];
pub const NUMBER_KEYS: [&str; 5] = [
    "max_slenderness_chuck_only",
    "max_slenderness_with_tailstock",
    "centre_body_diameter_mm",
    "centre_point_length_mm",
    "tailstock_stop_s",
];
pub const DECISION_KEYS: [&str; 1] = ["max_slenderness_chuck_only"];
pub const SUPPORT_KEYS: [&str; 1] = ["max_slenderness_with_tailstock"];
pub const PLAN_KEYS: [&str; 3] = [
    "centre_body_diameter_mm",
    "centre_point_length_mm",
    "tailstock_stop_s",
];
pub const CENTRE_HOLE_DESIGNATION: &str = "A2";
pub const CENTRE_HOLE_STANDARD: &str = "DIN 333 form A";
pub const CENTRE_HOLE_PILOT_DIAMETER_MM: f64 = 2.0;
pub const CENTRE_HOLE_COUNTERSINK_ANGLE_DEG: f64 = 60.0;
pub const CENTRE_HOLE_COUNTERSINK_DIAMETER_MM: f64 = 4.25;
pub const FORM_A_COUNTERSINK_MM: [(f64, f64); 4] =
    [(1.0, 2.12), (1.25, 2.65), (1.6, 3.35), (2.0, 4.25)];
pub const FACE_MARGIN_MM: f64 = 0.5;
pub const SMALL_FACE_MARGIN_MM: f64 = 0.25;
pub const EXTRA_STOCK_MIN_MM: f64 = 6.0;
pub const EXTRA_PREFIX: &str = "extra_stock:";

fn val_is_truthy(v: Option<&Value>) -> bool {
    match v {
        None | Some(Value::Null) => false,
        Some(Value::Bool(b)) => *b,
        Some(Value::Number(n)) => n.as_f64().is_some_and(|f| f != 0.0),
        Some(Value::String(s)) => !s.is_empty(),
        Some(Value::Array(a)) => !a.is_empty(),
        Some(Value::Object(m)) => !m.is_empty(),
    }
}

fn val_f64(v: Option<&Value>) -> ScResult<f64> {
    let Some(v) = v else {
        return Err(ScError::TypeError("float() argument cannot be None".into()));
    };
    match v {
        Value::Number(n) => n
            .as_f64()
            .ok_or_else(|| ScError::ValueError("invalid float".into())),
        Value::Bool(b) => Ok(if *b { 1.0 } else { 0.0 }),
        Value::String(s) => s
            .trim()
            .parse::<f64>()
            .map_err(|_| ScError::ValueError(format!("could not convert string to float: {s:?}"))),
        _ => Err(ScError::TypeError(format!("cannot convert {v} to float"))),
    }
}

fn opt_num_f64(v: Option<&Value>) -> Option<f64> {
    match v {
        Some(Value::Number(n)) => n.as_f64(),
        _ => None,
    }
}

fn points_zr(feature: &JsonMap<String, Value>) -> Vec<(f64, f64)> {
    let Some(arr) = feature.get("points_zr").and_then(Value::as_array) else {
        return Vec::new();
    };
    let mut out = Vec::with_capacity(arr.len());
    for item in arr {
        if let Some(pair) = item.as_array() {
            if let (Some(z), Some(r)) = (
                pair.first().and_then(Value::as_f64),
                pair.get(1).and_then(Value::as_f64),
            ) {
                out.push((z, r));
            }
        }
    }
    out
}

fn openings_vec(feature: &JsonMap<String, Value>) -> Vec<i64> {
    feature
        .get("openings")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(Value::as_i64).collect())
        .unwrap_or_default()
}

fn feature_id_str(feature: &JsonMap<String, Value>) -> String {
    feature
        .get("feature_id")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_string()
}

fn dist2(a: (f64, f64), b: (f64, f64)) -> f64 {
    sc_py::py_hypot(a.0 - b.0, a.1 - b.1)
}

fn parse_zr_polygon(v: &Value) -> Result<Vec<(f64, f64)>, _Doubt> {
    let arr = v
        .as_array()
        .ok_or_else(|| _Doubt("holder_zr_mm must be a sequence".to_string()))?;
    let mut out = Vec::with_capacity(arr.len());
    for item in arr {
        let pair = item
            .as_array()
            .ok_or_else(|| _Doubt("holder_zr_mm point must be a pair".to_string()))?;
        if pair.len() < 2 {
            return Err(_Doubt(
                "holder_zr_mm point must have 2 elements".to_string(),
            ));
        }
        let z = pair[0]
            .as_f64()
            .ok_or_else(|| _Doubt("holder_zr_mm Z must be numeric".to_string()))?;
        let r = pair[1]
            .as_f64()
            .ok_or_else(|| _Doubt("holder_zr_mm R must be numeric".to_string()))?;
        out.push((z, r));
    }
    Ok(out)
}

// py: lathe_cam/tailstock.py::fragment @ ed90c78c1a36
pub fn fragment(
    request: &JsonMap<String, Value>,
) -> ScResult<(JsonMap<String, Value>, &'static str)> {
    let machine = request.get("machine");
    let (raw_opt, path) = if val_is_truthy(machine) {
        (
            machine
                .and_then(Value::as_object)
                .and_then(|m| m.get("tailstock")),
            "machine.tailstock",
        )
    } else {
        (
            request
                .get("options")
                .and_then(Value::as_object)
                .and_then(|o| o.get("tailstock")),
            "options.tailstock",
        )
    };
    let raw = match raw_opt {
        None | Some(Value::Null) => JsonMap::new(),
        Some(Value::Object(m)) => m.clone(),
        Some(_) => return Err(ScError::ValueError(format!("{path} must be an object."))),
    };
    Ok((raw, path))
}

// py: lathe_cam/tailstock.py::settings @ 0cb81f1a154e
pub fn settings(
    request: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
) -> ScResult<JsonMap<String, Value>> {
    let (raw, path) = fragment(request)?;
    let profile = machine
        .get("tailstock")
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();
    let present = if raw.contains_key("present") {
        raw.get("present")
    } else {
        profile.get("present")
    };
    if let Some(v) = present.filter(|v| !v.is_null()) {
        if !v.is_boolean() {
            return Err(ScError::ValueError(format!(
                "{path}.present must be true or false."
            )));
        }
    }
    let taper = if raw.contains_key("taper") {
        raw.get("taper").cloned().unwrap_or(Value::Null)
    } else if profile.contains_key("taper") {
        profile.get("taper").cloned().unwrap_or(Value::Null)
    } else {
        profile.get("quill_taper").cloned().unwrap_or(Value::Null)
    };
    let mut out = JsonMap::new();
    out.insert("path".to_string(), Value::String(path.to_string()));
    out.insert(
        "present".to_string(),
        Value::Bool(present == Some(&Value::Bool(true))),
    );
    out.insert("taper".to_string(), taper);

    let centre_type_raw = raw.get("centre_type");
    let centre_type = if val_is_truthy(centre_type_raw) {
        let Some(ct) = centre_type_raw.and_then(Value::as_str) else {
            return Err(ScError::ValueError(format!(
                "{path}.centre_type must be live or dead."
            )));
        };
        if !CENTRE_TYPES.contains(&ct) {
            return Err(ScError::ValueError(format!(
                "{path}.centre_type must be live or dead."
            )));
        }
        ct.to_string()
    } else {
        "live".to_string()
    };
    out.insert("centre_type".to_string(), Value::String(centre_type));

    let adjustable = raw.get("quill_pressure_adjustable");
    if let Some(v) = adjustable.filter(|v| !v.is_null()) {
        if !v.is_boolean() {
            return Err(ScError::ValueError(format!(
                "{path}.quill_pressure_adjustable must be true, false or null."
            )));
        }
    }
    out.insert(
        "quill_pressure_adjustable".to_string(),
        adjustable.cloned().unwrap_or(Value::Null),
    );

    for name in NUMBER_KEYS {
        let value = raw.get(name);
        match value {
            None | Some(Value::Null) => {
                out.insert(name.to_string(), Value::Null);
            }
            Some(v) => {
                let num = if v.is_boolean() { None } else { v.as_f64() };
                let invalid = match num {
                    None => true,
                    Some(f) => {
                        !f.is_finite() || f < 0.0 || (f == 0.0 && name != "tailstock_stop_s")
                    }
                };
                if invalid {
                    let kind = if name == "tailstock_stop_s" {
                        "nonnegative"
                    } else {
                        "positive"
                    };
                    return Err(ScError::ValueError(format!(
                        "{path}.{name} must be a {kind} finite number."
                    )));
                }
                out.insert(name.to_string(), Value::from(num.unwrap()));
            }
        }
    }

    let chuck = opt_num_f64(out.get("max_slenderness_chuck_only"));
    let supported = opt_num_f64(out.get("max_slenderness_with_tailstock"));
    if let (Some(c), Some(s)) = (chuck, supported) {
        if s < c {
            return Err(ScError::ValueError(format!(
                "{path}.max_slenderness_with_tailstock must not be less than max_slenderness_chuck_only."
            )));
        }
    }
    Ok(out)
}

// py: lathe_cam/tailstock.py::missing @ 344a4730c385
pub fn missing(limits: &JsonMap<String, Value>, keys: &[&str]) -> Vec<String> {
    let path = limits.get("path").and_then(Value::as_str).unwrap_or("");
    keys.iter()
        .filter(|&&key| limits.get(key).is_none_or(Value::is_null))
        .map(|&key| format!("{path}.{key}"))
        .collect()
}

// py: lathe_cam/tailstock.py::centre_hole_choice @ 56d6c365338b
pub fn centre_hole_choice(request: &JsonMap<String, Value>) -> ScResult<String> {
    let value = request
        .get("options")
        .and_then(Value::as_object)
        .and_then(|o| o.get("centre_hole"));
    match value {
        None | Some(Value::Null) => Ok("keep".to_string()),
        Some(Value::String(s)) if CENTRE_HOLE_CHOICES.contains(&s.as_str()) => Ok(s.clone()),
        _ => Err(ScError::ValueError(
            "options.centre_hole must be keep or remove.".to_string(),
        )),
    }
}

// py: lathe_cam/tailstock.py::_ends @ 531b156bed4a
pub fn _ends(features: &[JsonMap<String, Value>]) -> ScResult<(f64, f64)> {
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    let mut any = false;
    for f in features {
        for (z, _) in points_zr(f) {
            if z < lo {
                lo = z;
            }
            if z > hi {
                hi = z;
            }
            any = true;
        }
    }
    if !any {
        return Err(ScError::ValueError("min() arg is an empty sequence".into()));
    }
    Ok((lo, hi))
}

// py: lathe_cam/tailstock.py::sections @ 5c3b92617e0a
/// Returns `(z_min, z_max, min_diameter, is_groove)` for each non-end-chamfer OD section.
fn section_spans(features: &[JsonMap<String, Value>]) -> ScResult<Vec<(f64, f64, f64, bool)>> {
    let (rear, front) = _ends(features)?;
    let boss_ids = crate::axial_holes::central_boss_feature_ids(features);
    let mut out: Vec<(f64, f64, f64, bool)> = Vec::new();
    for feature in features {
        if feature.get("side").and_then(Value::as_str) != Some("od") {
            continue;
        }
        if boss_ids.contains(&feature_id_str(feature)) {
            continue;
        }
        if feature.get("kind").and_then(Value::as_str) == Some("groove") {
            if feature.get("radius_mm").is_some_and(|v| !v.is_null())
                && feature.get("z0_mm").is_some_and(|v| !v.is_null())
            {
                let z0 = val_f64(feature.get("z0_mm"))?;
                let z1 = val_f64(feature.get("z1_mm"))?;
                let r = val_f64(feature.get("radius_mm"))?;
                out.push((z0.min(z1), z0.max(z1), 2.0 * r, true));
            }
            continue;
        }
        let points = points_zr(feature);
        if points.is_empty() {
            continue;
        }
        if feature.get("kind").and_then(Value::as_str) == Some("chamfer")
            && points
                .iter()
                .any(|p| (p.0 - front).abs() < 1e-6 || (p.0 - rear).abs() < 1e-6)
        {
            continue;
        }
        let min_z = points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
        let max_z = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
        let min_r = points.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
        // A front-end cone/taper narrowing toward `front` carries zero bending moment at its
        // small tip: along `r(u) = r_tip + k*u` (`u = front - z >= 0`), the cantilever ratio
        // `u / (2*r(u))` is strictly increasing in `u` and peaks at the cone base `z = min_z`.
        // Evaluating the full jaw cantilever on the tip diameter (e.g. a Ø4 cone pin tapering
        // to Ø0.5 or Ø0) would wildly inflate slenderness or zero out `min_d`.
        let r_at_min_z = points
            .iter()
            .filter(|p| (p.0 - min_z).abs() < 1e-6)
            .map(|p| p.1)
            .fold(f64::INFINITY, f64::min);
        let r_at_max_z = points
            .iter()
            .filter(|p| (p.0 - max_z).abs() < 1e-6)
            .map(|p| p.1)
            .fold(f64::INFINITY, f64::min);
        let governing_r = if (max_z - front).abs() < 1e-6
            && r_at_min_z.is_finite()
            && r_at_max_z.is_finite()
            && r_at_max_z < r_at_min_z - 1e-6
        {
            r_at_min_z
        } else {
            min_r
        };
        out.push((min_z, max_z, 2.0 * governing_r, false));
    }
    Ok(out)
}

pub fn sections(features: &[JsonMap<String, Value>]) -> ScResult<Vec<(f64, f64)>> {
    Ok(section_spans(features)?
        .into_iter()
        .map(|(min_z, _, d, _)| (min_z, d))
        .collect())
}

// py: lathe_cam/tailstock.py::smallest_od @ 833b3a15a2c2
pub fn smallest_od(features: &[JsonMap<String, Value>]) -> ScResult<Option<f64>> {
    let found = sections(features)?;
    Ok(found.iter().map(|&(_, d)| d).reduce(f64::min))
}

// py: lathe_cam/tailstock.py::slenderness @ ea175c14a2fc
pub fn slenderness(
    features: &[JsonMap<String, Value>],
    stock: &JsonMap<String, Value>,
) -> ScResult<Option<JsonMap<String, Value>>> {
    if !features.iter().any(|f| !points_zr(f).is_empty()) {
        return Ok(None);
    }
    let found = section_spans(features)?;
    let Some(min_d) = found.iter().map(|&(_, _, d, _)| d).reduce(f64::min) else {
        return Ok(None);
    };
    if min_d <= 1e-9 {
        return Ok(None);
    }
    let (_, front) = _ends(features)?;
    let stick_out = val_f64(stock.get("length_mm"))? - val_f64(stock.get("grip_mm"))?;
    let chuck_side = found
        .iter()
        .map(|&(z_min, _, _, _)| z_min)
        .fold(f64::INFINITY, f64::min);
    let ratios: Vec<(f64, f64)> = found
        .iter()
        .map(|&(z_min, z_max, d, is_groove)| {
            // For exposed turned OD sections, evaluate BOTH cantilever overhang from the chuck
            // jaw face to the front of this section (`stick_out - (front - z_max)`) AND bending
            // arm from the free end to a rear neck (`front - z_min`).
            // For recessed grooves/undercuts (either `kind == "groove"` or a local floor with a
            // strictly larger OD section in front of it, such as a poppet-valve keeper groove
            // near the stem tip), only the outboard arm `front - z_min` bends the recessed neck;
            // the full jaw cantilever is carried by the surrounding shaft OD, not the groove floor.
            let is_recessed = is_groove
                || found
                    .iter()
                    .any(|&(oz_min, _, od, _)| oz_min >= z_max - 1e-4 && od > d + 1e-3);
            let overhang = if (z_min - chuck_side).abs() < 1e-6 {
                stick_out
            } else {
                let from_front = (front - z_min).max(0.0);
                if is_recessed {
                    from_front
                } else {
                    let from_jaws = (stick_out - (front - z_max)).max(0.0);
                    from_front.max(from_jaws)
                }
            };
            (overhang, d)
        })
        .collect();
    let mut best = ratios[0];
    let mut best_key = (best.0 / best.1, best.0);
    for &item in &ratios[1..] {
        let key = (item.0 / item.1, item.0);
        if key > best_key {
            best = item;
            best_key = key;
        }
    }
    let (overhang, diameter) = best;
    let smallest = smallest_od(features)?.unwrap_or(min_d);
    let mut out = JsonMap::new();
    out.insert(
        "slenderness".to_string(),
        Value::from(py_round(overhang / diameter, 6)),
    );
    out.insert(
        "stick_out_mm".to_string(),
        Value::from(py_round(stick_out, 6)),
    );
    out.insert(
        "smallest_od_mm".to_string(),
        Value::from(py_round(smallest, 6)),
    );
    out.insert(
        "governing_diameter_mm".to_string(),
        Value::from(py_round(diameter, 6)),
    );
    out.insert(
        "governing_overhang_mm".to_string(),
        Value::from(py_round(overhang, 6)),
    );
    Ok(Some(out))
}

// py: lathe_cam/tailstock.py::free_end_holes @ 699cdac57cd5
pub fn free_end_holes(
    features: &[JsonMap<String, Value>],
) -> (Option<JsonMap<String, Value>>, Vec<JsonMap<String, Value>>) {
    let holes: Vec<&JsonMap<String, Value>> = features
        .iter()
        .filter(|f| {
            matches!(
                f.get("kind").and_then(Value::as_str),
                Some("bore" | "centre_hole")
            ) && openings_vec(f).contains(&1)
        })
        .collect();
    let mut usable: Vec<JsonMap<String, Value>> = Vec::new();
    let mut blocking: Vec<JsonMap<String, Value>> = Vec::new();
    for f in holes {
        if f.get("kind").and_then(Value::as_str) == Some("centre_hole") && openings_vec(f) == [1] {
            usable.push(f.clone());
        } else {
            blocking.push(f.clone());
        }
    }
    if !blocking.is_empty() || usable.len() > 1 {
        if usable.len() > 1 {
            blocking.extend(usable.into_iter().skip(1));
        }
        return (None, blocking);
    }
    (usable.into_iter().next(), Vec::new())
}

/// Standard DIN 333 Form A plunge depth (mm) for a given pilot diameter.
pub fn form_a_plunge_mm(pilot_mm: f64) -> f64 {
    let cs = countersink_mm(pilot_mm);
    let pilot_len = if (pilot_mm - 2.0).abs() < 1e-6 {
        2.5
    } else {
        py_round(1.24 * pilot_mm, 2)
    };
    pilot_len
        + (cs - pilot_mm) / 2.0 / (CENTRE_HOLE_COUNTERSINK_ANGLE_DEG / 2.0).to_radians().tan()
}

/// Returns true when a tool row is a DIN 333 Form A (60°) centre drill matching `pilot_mm`
/// and (when provided) compatible with `material`.
pub fn centre_drill_row_matches(
    row: &JsonMap<String, Value>,
    pilot_mm: f64,
    material: Option<&Value>,
) -> bool {
    if row.get("tool_kind").and_then(Value::as_str) != Some("centre_drill") {
        return false;
    }
    let std_str = row.get("standard").and_then(Value::as_str).unwrap_or("");
    if std_str.contains("form B") || std_str.contains("form R") {
        return false;
    }
    if !opt_num_f64(row.get("drill_dia_mm")).is_some_and(|d| (d - pilot_mm).abs() < 1e-12) {
        return false;
    }
    if !opt_num_f64(row.get("countersink_angle_deg")).is_some_and(|a| (a - 60.0).abs() < 1e-12) {
        return false;
    }
    if let Some(mat) = material.filter(|v| !v.is_null()) {
        if !crate::material_classes::materials_match(row, mat) {
            return false;
        }
    }
    true
}

/// Minimum inner radius of a bore polyline at axial coordinate `z`.
fn bore_radius_at_z(points: &[(f64, f64)], z: f64) -> Option<f64> {
    let mut best: Option<f64> = None;
    for pair in points.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let z_lo = a.0.min(b.0);
        let z_hi = a.0.max(b.0);
        if z < z_lo - 1e-7 || z > z_hi + 1e-7 {
            continue;
        }
        let r = if (b.0 - a.0).abs() < 1e-9 {
            a.1.min(b.1)
        } else {
            let t = ((z - a.0) / (b.0 - a.0)).clamp(0.0, 1.0);
            a.1 + t * (b.1 - a.1)
        };
        best = Some(best.map_or(r, |cur| cur.min(r)));
    }
    best
}

/// Returns true if a Form A centre hole of `pilot_mm` drilled into solid bar at the bore's
/// front mouth is strictly enclosed (both radially and axially) by `bore`, so machining the
/// final bore completely obliterates the centre hole without leaving any witness scar.
pub fn bore_encloses_form_a(bore: &JsonMap<String, Value>, pilot_mm: f64) -> bool {
    let cs_r = countersink_mm(pilot_mm) / 2.0;
    let pilot_r = pilot_mm / 2.0;
    let tan30 = (CENTRE_HOLE_COUNTERSINK_ANGLE_DEG / 2.0).to_radians().tan();
    let cs_depth = (cs_r - pilot_r) / tan30;
    let plunge = form_a_plunge_mm(pilot_mm);
    let point_h = pilot_r / (59.0_f64).to_radians().tan();
    let centre_r_at_depth = |d: f64| -> f64 {
        if d <= 0.0 {
            cs_r
        } else if d <= cs_depth {
            cs_r - d * tan30
        } else if d <= plunge - point_h {
            pilot_r
        } else if d < plunge {
            pilot_r * (plunge - d) / point_h
        } else {
            0.0
        }
    };

    let pts = points_zr(bore);
    if pts.len() >= 2 {
        let z_top = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
        let z_bot = pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
        if z_top - z_bot < plunge + 1e-6 {
            return false;
        }
        let mut depths = vec![0.0, cs_depth, (plunge - point_h).max(0.0), plunge - 1e-4];
        for &(z, _) in &pts {
            let d = z_top - z;
            if d > 1e-6 && d < plunge - 1e-6 {
                depths.push(d);
            }
        }
        for d in depths {
            let z = z_top - d;
            let Some(br) = bore_radius_at_z(&pts, z) else {
                return false;
            };
            if br <= centre_r_at_depth(d) + 1e-6 {
                return false;
            }
        }
        return true;
    }

    // Fallback for minimal bore features without `points_zr` (e.g. unit-test stubs).
    let cyl = crate::turning_features::drill_cylinder(bore);
    let min_dia = if val_is_truthy(cyl.get("diameter_min_mm")) {
        val_f64(cyl.get("diameter_min_mm")).unwrap_or(0.0)
    } else {
        0.0
    };
    if min_dia <= countersink_mm(pilot_mm) + 1e-6 {
        return false;
    }
    if let (Some(z0), Some(z1)) = (opt_num_f64(bore.get("z0_mm")), opt_num_f64(bore.get("z1_mm"))) {
        if (z1 - z0).abs() < plunge + 1e-6 {
            return false;
        }
    }
    true
}

/// Largest DIN 333 Form A pilot diameter (mm) completely enclosed by all `blocking_holes`.
pub fn centre_in_bore_pilot(blocking_holes: &[JsonMap<String, Value>]) -> Option<f64> {
    if blocking_holes.is_empty()
        || blocking_holes
            .iter()
            .any(|f| f.get("kind").and_then(Value::as_str) != Some("bore"))
    {
        return None;
    }
    let mut sizes = FORM_A_COUNTERSINK_MM.to_vec();
    sizes.sort_by(|a, b| b.0.total_cmp(&a.0));
    for (pilot, _) in sizes {
        if blocking_holes.iter().all(|f| bore_encloses_form_a(f, pilot)) {
            return Some(pilot);
        }
    }
    None
}

/// Largest DIN 333 Form A pilot diameter (mm) enclosed by all `blocking_holes` that also has
/// a material-compatible Form A centre drill in `rows`, falling back to `centre_in_bore_pilot`.
pub fn centre_in_bore_pilot_for_rows(
    blocking_holes: &[JsonMap<String, Value>],
    rows: &[JsonMap<String, Value>],
    material: Option<&Value>,
) -> Option<f64> {
    if blocking_holes.is_empty()
        || blocking_holes
            .iter()
            .any(|f| f.get("kind").and_then(Value::as_str) != Some("bore"))
    {
        return None;
    }
    let mut sizes = FORM_A_COUNTERSINK_MM.to_vec();
    sizes.sort_by(|a, b| b.0.total_cmp(&a.0));
    for (pilot, _) in &sizes {
        if blocking_holes.iter().all(|f| bore_encloses_form_a(f, *pilot))
            && rows
                .iter()
                .any(|r| centre_drill_row_matches(r, *pilot, material))
        {
            return Some(*pilot);
        }
    }
    centre_in_bore_pilot(blocking_holes)
}

// py: lathe_cam/tailstock.py::centre_in_bore @ 7781531da458
pub fn centre_in_bore(blocking_holes: &[JsonMap<String, Value>]) -> Option<JsonMap<String, Value>> {
    centre_in_bore_pilot(blocking_holes)?;
    let mut best = &blocking_holes[0];
    let mut best_z1 = if val_is_truthy(best.get("z1_mm")) {
        val_f64(best.get("z1_mm")).unwrap_or(0.0)
    } else {
        0.0
    };
    for f in &blocking_holes[1..] {
        let z1 = if val_is_truthy(f.get("z1_mm")) {
            val_f64(f.get("z1_mm")).unwrap_or(0.0)
        } else {
            0.0
        };
        if z1 > best_z1 {
            best = f;
            best_z1 = z1;
        }
    }
    Some(best.clone())
}

// py: lathe_cam/tailstock.py::in_bore_centre @ 86fce2058f3b
pub fn in_bore_centre(
    row: &JsonMap<String, Value>,
    front_z: f64,
    bore: &JsonMap<String, Value>,
) -> ScResult<JsonMap<String, Value>> {
    let plunge = drill_plunge(row)?;
    let pilot = opt_num_f64(row.get("drill_dia_mm")).unwrap_or(CENTRE_HOLE_PILOT_DIAMETER_MM);
    let cs = countersink_mm(pilot);
    let mut out = JsonMap::new();
    out.insert(
        "feature_id".to_string(),
        bore.get("feature_id").cloned().unwrap_or(Value::Null),
    );
    out.insert("kind".to_string(), Value::String("centre_hole".to_string()));
    out.insert("openings".to_string(), Value::Array(vec![Value::from(1)]));
    out.insert("centre_form".to_string(), Value::String("A".to_string()));
    out.insert("pilot_diameter_mm".to_string(), Value::from(pilot));
    out.insert("diameter_max_mm".to_string(), Value::from(cs));
    out.insert("z0_mm".to_string(), Value::from(front_z - plunge));
    out.insert("z1_mm".to_string(), Value::from(front_z));
    Ok(out)
}

// py: lathe_cam/tailstock.py::decide @ e6a79ffd7008
pub fn decide(
    measured: &JsonMap<String, Value>,
    limits: &JsonMap<String, Value>,
    blocking_holes: &[JsonMap<String, Value>],
) -> ScResult<JsonMap<String, Value>> {
    let value = val_f64(measured.get("slenderness"))?;
    let chuck = val_f64(limits.get("max_slenderness_chuck_only"))?;
    let supported_opt = limits
        .get("max_slenderness_with_tailstock")
        .filter(|v| !v.is_null())
        .map(|v| val_f64(Some(v)))
        .transpose()?;

    let mut reason = JsonMap::new();
    reason.insert("slenderness".to_string(), Value::from(value));
    reason.insert("limit_chuck_only".to_string(), Value::from(chuck));
    reason.insert(
        "limit_with_tailstock".to_string(),
        supported_opt.map(Value::from).unwrap_or(Value::Null),
    );
    reason.insert(
        "governing_diameter_mm".to_string(),
        measured
            .get("governing_diameter_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );
    reason.insert(
        "governing_overhang_mm".to_string(),
        measured
            .get("governing_overhang_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );

    let mut values = reason.clone();
    values.insert(
        "stick_out_mm".to_string(),
        measured.get("stick_out_mm").cloned().unwrap_or(Value::Null),
    );
    values.insert(
        "smallest_od_mm".to_string(),
        measured
            .get("smallest_od_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );

    let make_out = |use_flag: bool, reason_map: JsonMap<String, Value>, blocker: Value| {
        let mut out = JsonMap::new();
        out.insert("use".to_string(), Value::Bool(use_flag));
        out.insert("reason".to_string(), Value::Object(reason_map));
        out.insert("blocker".to_string(), blocker);
        out
    };

    if value <= chuck + 1e-9 {
        return Ok(make_out(false, reason, Value::Null));
    }
    let chuck_g = py_format("g", PyFormatValue::Float(chuck))?;
    if !val_is_truthy(limits.get("present")) {
        let msg = format!(
            "The part is too slender for the chuck alone: slenderness {value:.2} is more than \
             the limit {chuck_g}. The machine has no tailstock."
        );
        let blocker = Value::Array(vec![
            Value::String("too_slender".to_string()),
            Value::String(msg),
            Value::Object(values),
            Value::Array(Vec::new()),
        ]);
        return Ok(make_out(false, reason, blocker));
    }
    let supported = supported_opt.ok_or_else(|| {
        ScError::TypeError("'>' not supported between instances of 'float' and 'NoneType'".into())
    })?;
    if value > supported + 1e-9 {
        let supp_g = py_format("g", PyFormatValue::Float(supported))?;
        let msg = format!(
            "The part is too slender: slenderness {value:.2} is more than the tailstock limit \
             {supp_g}. The part needs a steady rest."
        );
        let blocker = Value::Array(vec![
            Value::String("too_slender".to_string()),
            Value::String(msg),
            Value::Object(values),
            Value::Array(Vec::new()),
        ]);
        return Ok(make_out(false, reason, blocker));
    }
    if !blocking_holes.is_empty() {
        let msg = format!(
            "The part needs the tailstock (slenderness {value:.2} is more than {chuck_g}), but an axial \
             hole at the free end prevents the live centre."
        );
        let fids: Vec<Value> = blocking_holes
            .iter()
            .map(|f| f.get("feature_id").cloned().unwrap_or(Value::Null))
            .collect();
        let blocker = Value::Array(vec![
            Value::String("tailstock_free_end_hole".to_string()),
            Value::String(msg),
            Value::Object(values),
            Value::Array(fids),
        ]);
        return Ok(make_out(false, reason, blocker));
    }
    Ok(make_out(true, reason, Value::Null))
}

// py: lathe_cam/tailstock.py::extra_stock_mm @ 308a010e2579
pub fn extra_stock_mm(depth_mm: f64) -> f64 {
    let steps = py_ceil((depth_mm + 1.0) / 0.5 - 1e-9)
        .map(|v| v as f64)
        .unwrap_or_else(|_| ((depth_mm + 1.0) / 0.5 - 1e-9).ceil());
    EXTRA_STOCK_MIN_MM.max(steps * 0.5)
}

// py: lathe_cam/tailstock.py::countersink_mm @ 52fdf2cd2388
pub fn countersink_mm(pilot_mm: f64) -> f64 {
    let key = py_round(pilot_mm, 3);
    for &(p, cs) in &FORM_A_COUNTERSINK_MM {
        if p == key {
            return cs;
        }
    }
    CENTRE_HOLE_COUNTERSINK_DIAMETER_MM
}

// py: lathe_cam/tailstock.py::centre_pilot @ a290b6c9ed90
pub fn centre_pilot(features: &[JsonMap<String, Value>]) -> ScResult<Option<f64>> {
    let Some(radius) = front_face_radius(features)? else {
        return Ok(None);
    };
    let mut sizes = FORM_A_COUNTERSINK_MM.to_vec();
    sizes.sort_by(|a, b| b.0.total_cmp(&a.0));
    for (pilot, cs) in &sizes {
        if radius >= cs / 2.0 + FACE_MARGIN_MM - 1e-9 {
            return Ok(Some(*pilot));
        }
    }
    // Small chamfered pins (e.g. Ø4 pin with a 0.5 mm end chamfer -> Ø3.0 mm flat face)
    // still retain >= 0.25 mm radial land around an A1.0 countersink (Ø2.12 mm).
    let (smallest_pilot, smallest_cs) = FORM_A_COUNTERSINK_MM[0];
    if radius >= smallest_cs / 2.0 + SMALL_FACE_MARGIN_MM - 1e-9 {
        return Ok(Some(smallest_pilot));
    }
    Ok(None)
}

/// Largest DIN 333 Form A pilot diameter (mm) fitting the free-end face that also has a
/// material-compatible Form A centre drill in `rows`, falling back to `centre_pilot`.
/// When `for_remove` is true (`options.centre_hole == "remove"`), also requires room for the
/// sacrificial extra-stock step (`extra_stock_radius`).
pub fn centre_pilot_for_rows(
    features: &[JsonMap<String, Value>],
    rows: &[JsonMap<String, Value>],
    material: Option<&Value>,
    for_remove: bool,
) -> ScResult<Option<f64>> {
    let Some(radius) = front_face_radius(features)? else {
        return Ok(None);
    };
    let fits = |pilot: f64, cs: f64, margin: f64| -> bool {
        if radius < cs / 2.0 + margin - 1e-9 {
            return false;
        }
        if for_remove && extra_stock_radius(features, Some(pilot)).is_err() {
            return false;
        }
        true
    };
    let mut sizes = FORM_A_COUNTERSINK_MM.to_vec();
    sizes.sort_by(|a, b| b.0.total_cmp(&a.0));
    for (pilot, cs) in &sizes {
        if fits(*pilot, *cs, FACE_MARGIN_MM)
            && rows
                .iter()
                .any(|r| centre_drill_row_matches(r, *pilot, material))
        {
            return Ok(Some(*pilot));
        }
    }
    let (smallest_pilot, smallest_cs) = FORM_A_COUNTERSINK_MM[0];
    if fits(smallest_pilot, smallest_cs, SMALL_FACE_MARGIN_MM)
        && rows
            .iter()
            .any(|r| centre_drill_row_matches(r, smallest_pilot, material))
    {
        return Ok(Some(smallest_pilot));
    }
    if for_remove {
        for (pilot, cs) in &sizes {
            if fits(*pilot, *cs, FACE_MARGIN_MM) {
                return Ok(Some(*pilot));
            }
        }
    }
    centre_pilot(features)
}

// py: lathe_cam/tailstock.py::drill_plunge @ 6ff8824eaba7
pub fn drill_plunge(row: &JsonMap<String, Value>) -> ScResult<f64> {
    let drill_dia = val_f64(row.get("drill_dia_mm"))?;
    let pilot_len = val_f64(row.get("pilot_length_mm"))?;
    let cs_angle = val_f64(row.get("countersink_angle_deg"))?;
    let radius = drill_dia / 2.0;
    let rim = countersink_mm(drill_dia) / 2.0;
    Ok(pilot_len + (rim - radius) / (cs_angle / 2.0).to_radians().tan())
}

// py: lathe_cam/tailstock.py::hole_record @ df596b444d89
pub fn hole_record(
    feature: &JsonMap<String, Value>,
    kept: bool,
) -> ScResult<JsonMap<String, Value>> {
    let pilot = if val_is_truthy(feature.get("pilot_diameter_mm")) {
        val_f64(feature.get("pilot_diameter_mm"))?
    } else {
        0.0
    };
    let form = feature
        .get("centre_form")
        .filter(|v| val_is_truthy(Some(v)))
        .and_then(Value::as_str)
        .unwrap_or("A");
    let designation = if form == "A" && (pilot - 2.0).abs() < 1e-6 {
        CENTRE_HOLE_DESIGNATION.to_string()
    } else {
        let prefix = if form == "A" {
            "A".to_string()
        } else if form != "cone" {
            form.to_uppercase()
        } else {
            "cone".to_string()
        };
        let suffix = if pilot != 0.0 {
            py_format("g", PyFormatValue::Float(pilot))?
        } else {
            String::new()
        };
        format!("{prefix}{suffix}")
    };
    let z1 = val_f64(feature.get("z1_mm"))?;
    let z0 = val_f64(feature.get("z0_mm"))?;
    let mut out = JsonMap::new();
    out.insert("end".to_string(), Value::String("free".to_string()));
    out.insert("designation".to_string(), Value::String(designation));
    out.insert(
        "pilot_diameter_mm".to_string(),
        Value::from(py_round(pilot, 6)),
    );
    out.insert("depth_mm".to_string(), Value::from(py_round(z1 - z0, 6)));
    out.insert("kept".to_string(), Value::Bool(kept));
    Ok(out)
}

// py: lathe_cam/tailstock.py::apex_z @ 37ba9414d4b4
pub fn apex_z(feature: &JsonMap<String, Value>) -> ScResult<f64> {
    if feature
        .get("countersink_diameter_mm")
        .is_some_and(|v| !v.is_null())
    {
        let seat_end = val_f64(feature.get("seat_end_z_mm"))?;
        let cs_dia = val_f64(feature.get("countersink_diameter_mm"))?;
        return Ok(seat_end - cs_dia / 2.0 * 3.0_f64.sqrt());
    }
    let z1 = val_f64(feature.get("z1_mm"))?;
    let dmax = val_f64(feature.get("diameter_max_mm"))?;
    Ok(z1 - dmax / 2.0 * 3.0_f64.sqrt())
}

// py: lathe_cam/tailstock.py::live_centre_section @ e1c1d5346e8f
pub fn live_centre_section(
    apex: f64,
    limits: &JsonMap<String, Value>,
    z_end: f64,
) -> ScResult<Vec<(f64, f64)>> {
    let body = val_f64(limits.get("centre_body_diameter_mm"))? / 2.0;
    let length = val_f64(limits.get("centre_point_length_mm"))?;
    let tip_radius = length * (30.0_f64).to_radians().tan();
    let points = if tip_radius >= body {
        let cone_end = apex + body / (30.0_f64).to_radians().tan();
        vec![(apex, 0.0), (cone_end, body), (z_end, body), (z_end, 0.0)]
    } else {
        vec![
            (apex, 0.0),
            (apex + length, tip_radius),
            (apex + length, body),
            (z_end, body),
            (z_end, 0.0),
        ]
    };
    if z_end <= points[points.len() - 3].0 + 1e-6 {
        return Err(ScError::ValueError(
            "The live centre body has no length inside the Z travel.".to_string(),
        ));
    }
    Ok(points)
}

// py: lathe_cam/tailstock.py::live_centre_shape @ 74e48a908e1f
pub fn live_centre_shape(
    apex: f64,
    limits: &JsonMap<String, Value>,
    z_end: f64,
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
    radial: (f64, f64, f64),
) -> ScResult<TopoDS_Shape> {
    let section = face(&live_centre_section(apex, limits, z_end)?)?;
    let shape = revolve_section(&section, origin, axis, radial)?;
    register(&shape, &section, origin, axis, "fixture");
    Ok(shape)
}

// py: lathe_cam/tailstock.py::_reload @ 7a0d9c2e3869
pub fn _reload(shape: &TopoDS_Shape) -> ScResult<StepGeometry> {
    let mut writer = STEPControl_Writer::new();
    writer
        .Transfer(shape, STEPControl_AsIs)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let bytes = writer
        .write_to_bytes("tailstock-target.step")
        .map_err(|_| ScError::ValueError("tailstock target export failed".to_string()))?;
    let target = load_step_geometry_from_bytes(&bytes, "tailstock-target.step", None)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    if target.body_count != 1 {
        return Err(ScError::ValueError(
            "The tailstock target is not one solid.".to_string(),
        ));
    }
    Ok(target)
}

// py: lathe_cam/tailstock.py::_revolved @ 5cb2d5a518a2
pub fn _revolved(points: &[(f64, f64)]) -> ScResult<TopoDS_Shape> {
    revolve_section(
        &face(points)?,
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 1.0),
        (0.0, 1.0, 0.0),
    )
}

// py: lathe_cam/tailstock.py::_boolean @ 62ec0ad32126
pub fn _boolean(kind: &str, a: &TopoDS_Shape, b: &TopoDS_Shape) -> ScResult<TopoDS_Shape> {
    let op_shape = if kind == "cut" {
        let op =
            BRepAlgoAPI_Cut::new(a, b).map_err(|e| ScError::custom("OccError", e.to_string()))?;
        if !op.IsDone() {
            return Err(ScError::ValueError(format!(
                "The tailstock target {kind} failed."
            )));
        }
        op.Shape()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?
    } else {
        let op =
            BRepAlgoAPI_Fuse::new(a, b).map_err(|e| ScError::custom("OccError", e.to_string()))?;
        if !op.IsDone() {
            return Err(ScError::ValueError(format!(
                "The tailstock target {kind} failed."
            )));
        }
        op.Shape()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?
    };
    let mut unified = ShapeUpgrade_UnifySameDomain::new(&op_shape, true, true, false)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    unified
        .Build()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let shape = unified
        .Shape()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let analyzer =
        BRepCheck_Analyzer::new(&shape).map_err(|e| ScError::custom("OccError", e.to_string()))?;
    if !analyzer.IsValid() {
        return Err(ScError::ValueError(format!(
            "The tailstock target {kind} is not valid."
        )));
    }
    Ok(shape)
}

// py: lathe_cam/tailstock.py::_drill_points @ 01269939483d
pub fn _drill_points(row: &JsonMap<String, Value>, face_z: f64) -> ScResult<Vec<(f64, f64)>> {
    let tip = face_z - drill_plunge(row)?;
    let poly = centre_drill_polygon(row)?;
    Ok(poly.into_iter().map(|p| (tip + p.0, p.1)).collect())
}

// py: lathe_cam/tailstock.py::with_centre_hole @ 14cbd47e50e9
pub fn with_centre_hole(
    geometry: &StepGeometry,
    row: &JsonMap<String, Value>,
    face_z: f64,
) -> ScResult<StepGeometry> {
    let attempt = (|| -> ScResult<StepGeometry> {
        let loops = centre_hole_loops(
            &base_section(geometry)?,
            &_drill_points(row, face_z)?,
            face_z,
        )?;
        let geom_clone = geometry.clone();
        let row_clone = row.clone();
        let mut prov = JsonMap::new();
        prov.insert("face_z_mm".to_string(), Value::from(face_z));
        prov.insert(
            "centre_drill".to_string(),
            row.get("assembly_id").cloned().unwrap_or(Value::Null),
        );
        let target = SectionTarget::new(
            &loops,
            "tailstock_centre_hole",
            Arc::new(move || with_centre_hole_3d(&geom_clone, &row_clone, face_z)),
            Some(prov),
        )?;
        Ok(attach_section_target(Arc::new(target)))
    })();
    match attempt {
        Ok(geom) => Ok(geom),
        Err(ScError::Custom { kind, message: msg }) if kind == "Unsupported" => {
            let short: String = msg.chars().take(60).collect();
            _fallback("tailstock_centre_hole", &format!("Unsupported:{short}"));
            with_centre_hole_3d(geometry, row, face_z)
        }
        Err(other) => Err(other),
    }
}

// py: lathe_cam/tailstock.py::with_centre_hole_3d @ 220d377c3309
pub fn with_centre_hole_3d(
    geometry: &StepGeometry,
    row: &JsonMap<String, Value>,
    face_z: f64,
) -> ScResult<StepGeometry> {
    // A SectionTarget forwards `shape` to its 3D geometry (SectionTarget.__getattr__).
    let geometry = crate::section_target::geometry_3d(geometry)?;
    let shape = geometry
        .shape_ref()
        .ok_or_else(|| ScError::ValueError("geometry.shape is None".to_string()))?;
    _reload(&_boolean(
        "cut",
        shape,
        &_revolved(&_drill_points(row, face_z)?)?,
    )?)
}

// py: lathe_cam/tailstock.py::with_extra_stock @ 2cba0c7afb4f
pub fn with_extra_stock(
    geometry: &StepGeometry,
    face_z: f64,
    radius: f64,
    length: f64,
) -> ScResult<StepGeometry> {
    let attempt = (|| -> ScResult<StepGeometry> {
        let loops = extra_stock_loops(&base_section(geometry)?, face_z, radius, length)?;
        let geom_clone = geometry.clone();
        let mut prov = JsonMap::new();
        prov.insert("face_z_mm".to_string(), Value::from(face_z));
        prov.insert("radius_mm".to_string(), Value::from(radius));
        prov.insert("length_mm".to_string(), Value::from(length));
        let target = SectionTarget::new(
            &loops,
            "tailstock_extra_stock",
            Arc::new(move || with_extra_stock_3d(&geom_clone, face_z, radius, length)),
            Some(prov),
        )?;
        Ok(attach_section_target(Arc::new(target)))
    })();
    match attempt {
        Ok(geom) => Ok(geom),
        Err(ScError::Custom { kind, message: msg }) if kind == "Unsupported" => {
            let short: String = msg.chars().take(60).collect();
            _fallback("tailstock_extra_stock", &format!("Unsupported:{short}"));
            with_extra_stock_3d(geometry, face_z, radius, length)
        }
        Err(other) => Err(other),
    }
}

/// Returns `Some(info)` when `blocking` is a single shallow blind free-end bore that cannot hold
/// an inline `centre_in_bore` (e.g. Ø3.6 × 1.0 mm on PT-009473), yet the free end has enough
/// solid OD wall to carry a sacrificial extra-stock centre stub (`with_extra_stock_covering_bore`).
/// After tailstock retract, the stub is faced off to Z=0 and the blind hole is drilled safely.
/// Through-holes and thin-walled hollow tubes are strictly rejected.
pub fn shallow_blind_bore_for_extra_stock(
    features: &[JsonMap<String, Value>],
    blocking: &[JsonMap<String, Value>],
) -> ScResult<Option<JsonMap<String, Value>>> {
    if blocking.len() != 1 {
        return Ok(None);
    }
    let bore = &blocking[0];
    if bore.get("kind").and_then(Value::as_str) != Some("bore")
        || bore.get("topology").and_then(Value::as_str) != Some("blind")
        || openings_vec(bore) != [1]
    {
        return Ok(None);
    }
    let run_feats = crate::axial_holes::_run_features(features, bore);
    let mut bore_z_min = f64::INFINITY;
    let mut bore_z_max = f64::NEG_INFINITY;
    let mut bore_r = 0.0_f64;
    for rf in &run_feats {
        for (z, r) in points_zr(rf) {
            bore_z_min = bore_z_min.min(z);
            bore_z_max = bore_z_max.max(z);
            bore_r = bore_r.max(r);
        }
    }
    if !bore_z_min.is_finite() {
        return Ok(None);
    }
    let (rear, front) = _ends(features)?;
    if (bore_z_max - front).abs() > 1e-4 || bore_r <= 1e-6 || bore_z_min <= rear + 1.0 {
        return Ok(None);
    }
    // Only shallow blind holes with a rigid drill diameter (>= 2.5 mm, depth <= 2D) may be drilled
    // unsupported after facing off a sacrificial centre stub; fragile micro-holes (e.g. Ø1.8x10)
    // stay blocked.
    let bore_dia = 2.0 * bore_r;
    let bore_depth = front - bore_z_min;
    if bore_dia < 2.5 - 1e-9 || bore_depth > 2.0 * bore_dia + 1e-9 {
        return Ok(None);
    }
    // Verify a solid OD wall surrounds the entire blind bore span and the front face has room
    // for a sacrificial extra-stock stub.
    let Some(front_r) = front_face_radius(features)? else {
        return Ok(None);
    };
    if front_r - bore_r < 1.5 - 1e-9 {
        return Ok(None);
    }
    // Check smallest OD along the blind bore span so the bore plug stays strictly inside solid material.
    let mut min_od_r = front_r;
    for f in features {
        if f.get("side").and_then(Value::as_str) != Some("od") {
            continue;
        }
        for &(z, r) in &points_zr(f) {
            if z >= bore_z_min - 0.5 && z <= front + 1e-4 {
                min_od_r = min_od_r.min(r);
            }
        }
    }
    if min_od_r - bore_r < 1.5 - 1e-9 {
        return Ok(None);
    }
    // Require at least the smallest Form A pilot (1.0 mm) to fit on a sacrificial stub.
    if extra_stock_radius(features, Some(FORM_A_COUNTERSINK_MM[0].0)).is_err() {
        return Ok(None);
    }
    let mut out = JsonMap::new();
    out.insert(
        "feature_id".to_string(),
        bore.get("feature_id").cloned().unwrap_or(Value::Null),
    );
    out.insert("z_min_mm".to_string(), Value::from(py_round(bore_z_min, 6)));
    out.insert("front_z_mm".to_string(), Value::from(py_round(front, 6)));
    out.insert("max_radius_mm".to_string(), Value::from(py_round(bore_r, 6)));
    Ok(Some(out))
}

/// Fuse a sacrificial extra-stock stub AND fill a shallow free-end blind bore so the planning
/// geometry has a solid stub at `Z = face_z + length` ready for a standard DIN 333 Form A centre
/// hole. After tailstock retract, `_face_off_tasks` faces the stub to `face_z` and the shallow
/// blind bore is drilled.
pub fn with_extra_stock_covering_bore(
    geometry: &StepGeometry,
    face_z: f64,
    radius: f64,
    length: f64,
    bore_z_min: f64,
    _bore_r: f64,
) -> ScResult<StepGeometry> {
    // A single cylinder from slightly below the blind bore apex to `face_z + length` of radius
    // `radius` (strictly inside the front OD wall) both fills the shallow blind cavity without
    // slivers and creates the sacrificial centre-hole stub.
    let base_z = bore_z_min - 0.5;
    let poly_pts = [
        (base_z, 0.0),
        (face_z + length, 0.0),
        (face_z + length, radius),
        (base_z, radius),
    ];
    let poly_3d = [
        (base_z, 0.0),
        (base_z, radius),
        (face_z + length, radius),
        (face_z + length, 0.0),
    ];
    let attempt = (|| -> ScResult<StepGeometry> {
        let base = base_section(geometry)?;
        let stub = crate::section_boolean::polygon(&poly_pts, &[]);
        let loops = crate::section_boolean::boolean("fuse", &base, &stub)?;
        let geom_clone = geometry.clone();
        let mut prov = JsonMap::new();
        prov.insert("face_z_mm".to_string(), Value::from(face_z));
        prov.insert("radius_mm".to_string(), Value::from(radius));
        prov.insert("length_mm".to_string(), Value::from(length));
        prov.insert("bore_z_min_mm".to_string(), Value::from(bore_z_min));
        let target = SectionTarget::new(
            &loops,
            "tailstock_extra_stock_over_bore",
            Arc::new(move || {
                let g3d = crate::section_target::geometry_3d(&geom_clone)?;
                let shape = g3d
                    .shape_ref()
                    .ok_or_else(|| ScError::ValueError("geometry.shape is None".to_string()))?;
                _reload(&_boolean("fuse", shape, &_revolved(&poly_3d)?)?)
            }),
            Some(prov),
        )?;
        Ok(attach_section_target(Arc::new(target)))
    })();
    match attempt {
        Ok(geom) => Ok(geom),
        Err(ScError::Custom { kind, message: msg }) if kind == "Unsupported" => {
            let short: String = msg.chars().take(60).collect();
            _fallback("tailstock_extra_stock_over_bore", &format!("Unsupported:{short}"));
            let g3d = crate::section_target::geometry_3d(geometry)?;
            let shape = g3d
                .shape_ref()
                .ok_or_else(|| ScError::ValueError("geometry.shape is None".to_string()))?;
            _reload(&_boolean("fuse", shape, &_revolved(&poly_3d)?)?)
        }
        Err(other) => Err(other),
    }
}

// py: lathe_cam/tailstock.py::with_extra_stock_3d @ a6d4d1f32a93
pub fn with_extra_stock_3d(
    geometry: &StepGeometry,
    face_z: f64,
    radius: f64,
    length: f64,
) -> ScResult<StepGeometry> {
    // A SectionTarget forwards `shape` to its 3D geometry (SectionTarget.__getattr__).
    let geometry = crate::section_target::geometry_3d(geometry)?;
    let shape = geometry
        .shape_ref()
        .ok_or_else(|| ScError::ValueError("geometry.shape is None".to_string()))?;
    let points = [
        (face_z - 1e-3, 0.0),
        (face_z - 1e-3, radius),
        (face_z + length, radius),
        (face_z + length, 0.0),
    ];
    _reload(&_boolean("fuse", shape, &_revolved(&points)?)?)
}

// py: lathe_cam/tailstock.py::extra_stock_radius @ 3fdc4b04ee1e
pub fn extra_stock_radius(
    features: &[JsonMap<String, Value>],
    pilot_mm: Option<f64>,
) -> ScResult<f64> {
    let radius = front_face_radius(features)?;
    let pilot = pilot_mm.unwrap_or(CENTRE_HOLE_PILOT_DIAMETER_MM);
    let minimum = countersink_mm(pilot) / 2.0 + FACE_MARGIN_MM;
    match radius {
        Some(r) if r - 1.0 >= minimum - 1e-9 => Ok(r - 1.0),
        Some(r) if r - 0.2 >= minimum - 1e-9 => Ok(py_round(r - 0.2, 6)),
        _ => Err(ScError::ValueError(
            "The free end face is too small for the extra stock of the centre hole option remove."
                .to_string(),
        )),
    }
}

// py: lathe_cam/tailstock.py::in_extra_stock @ 567d38682c6e
pub fn in_extra_stock(item: &JsonMap<String, Value>) -> bool {
    if item
        .get("feature_id")
        .and_then(Value::as_str)
        .is_some_and(|s| s.starts_with(EXTRA_PREFIX))
    {
        return true;
    }
    item.get("source_feature_ids")
        .and_then(Value::as_array)
        .is_some_and(|arr| {
            arr.iter()
                .any(|v| v.as_str().is_some_and(|s| s.starts_with(EXTRA_PREFIX)))
        })
}

// py: lathe_cam/tailstock.py::front_face_radius @ 04806a08a4c0
pub fn front_face_radius(features: &[JsonMap<String, Value>]) -> ScResult<Option<f64>> {
    let (_, front) = _ends(features)?;
    let mut best: Option<f64> = None;
    for f in features {
        if f.get("side").and_then(Value::as_str) != Some("radial_wall") {
            continue;
        }
        for (z, r) in points_zr(f) {
            if (z - front).abs() < 1e-6 {
                best = Some(best.map_or(r, |b| b.max(r)));
            }
        }
    }
    Ok(best)
}

// py: lathe_cam/tailstock.py::_on_polyline @ e090e62017ba
pub fn _on_polyline(point: (f64, f64), polyline: &[(f64, f64)], tol: f64) -> bool {
    for pair in polyline.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let dz = b.0 - a.0;
        let dr = b.1 - a.1;
        let length2 = dz * dz + dr * dr;
        let t = if length2 < 1e-18 {
            0.0
        } else {
            (((point.0 - a.0) * dz + (point.1 - a.1) * dr) / length2).clamp(0.0, 1.0)
        };
        if dist2(point, (a.0 + t * dz, a.1 + t * dr)) <= tol {
            return true;
        }
    }
    false
}

// py: lathe_cam/tailstock.py::_same_face_groove @ a4803a642f99
pub fn _same_face_groove(
    planning: &JsonMap<String, Value>,
    final_feat: &JsonMap<String, Value>,
) -> bool {
    let keys = ["r_in_mm", "r_out_mm", "z0_mm", "z1_mm"];
    if planning.get("kind").and_then(Value::as_str) != Some("face_groove")
        || final_feat.get("kind").and_then(Value::as_str) != Some("face_groove")
    {
        return false;
    }
    keys.iter().all(
        |&k| match (opt_num_f64(planning.get(k)), opt_num_f64(final_feat.get(k))) {
            (Some(a), Some(b)) => (a - b).abs() < 1e-6,
            _ => false,
        },
    )
}

fn _same_groove(
    planning: &JsonMap<String, Value>,
    final_feat: &JsonMap<String, Value>,
) -> bool {
    if planning.get("kind").and_then(Value::as_str) != Some("groove")
        || final_feat.get("kind").and_then(Value::as_str) != Some("groove")
        || planning.get("side") != final_feat.get("side")
    {
        return false;
    }
    ["z0_mm", "z1_mm", "radius_mm"].iter().all(|&k| {
        match (opt_num_f64(planning.get(k)), opt_num_f64(final_feat.get(k))) {
            (Some(a), Some(b)) => (a - b).abs() < 1e-6,
            _ => false,
        }
    })
}

// py: lathe_cam/tailstock.py::_contains @ ac5c41cb4e28
pub fn _contains(planning: &JsonMap<String, Value>, final_feat: &JsonMap<String, Value>) -> bool {
    if planning.get("side") != final_feat.get("side") {
        return false;
    }
    let a = points_zr(planning);
    let b = points_zr(final_feat);
    if a.is_empty() || b.is_empty() {
        return false;
    }
    if planning.get("profile_kind").and_then(Value::as_str) == Some("arc")
        || final_feat.get("profile_kind").and_then(Value::as_str) == Some("arc")
        || planning.get("kind").and_then(Value::as_str) == Some("groove")
    {
        return a.len() == b.len()
            && planning.get("kind") == final_feat.get("kind")
            && a.iter().zip(b.iter()).all(|(&p, &q)| dist2(p, q) < 1e-6);
    }
    b.iter().all(|&p| _on_polyline(p, &a, 1e-6))
}

// py: lathe_cam/tailstock.py::align_features @ ff9661a81047
pub fn align_features(
    planning: &[JsonMap<String, Value>],
    final_feats: &[JsonMap<String, Value>],
) -> (Vec<JsonMap<String, Value>>, Vec<JsonMap<String, Value>>) {
    let mut names: IndexMap<String, String> = IndexMap::new();
    let mut used: BTreeSet<String> = BTreeSet::new();
    let kept: BTreeSet<String> = planning
        .iter()
        .filter(|f| {
            matches!(
                f.get("kind").and_then(Value::as_str),
                Some("bore" | "centre_hole")
            )
        })
        .map(feature_id_str)
        .collect();
    let candidates: Vec<&JsonMap<String, Value>> = py_sorted_by_key(
        final_feats
            .iter()
            .filter(|f| !kept.contains(&feature_id_str(f))),
        |f| feature_id_str(f),
        false,
    );
    let sorted_planning: Vec<&JsonMap<String, Value>> =
        py_sorted_by_key(planning.iter(), |f| feature_id_str(f), false);
    for feature in sorted_planning {
        let fid = feature_id_str(feature);
        if matches!(
            feature.get("kind").and_then(Value::as_str),
            Some("bore" | "centre_hole")
        ) {
            let conflicts_with_final = final_feats
                .iter()
                .find(|f| feature_id_str(f) == fid)
                .is_some_and(|f| !_contains(feature, f));
            if conflicts_with_final {
                names.insert(fid.clone(), format!("{EXTRA_PREFIX}{fid}"));
            } else {
                names.insert(fid.clone(), fid);
            }
            continue;
        }
        let matched = candidates.iter().copied().find(|f| {
            let cfid = feature_id_str(f);
            !used.contains(&cfid)
                && (_contains(feature, f) || _same_face_groove(feature, f) || _same_groove(feature, f))
        });
        if let Some(m) = matched {
            let mfid = feature_id_str(m);
            used.insert(mfid.clone());
            names.insert(fid, mfid);
        } else {
            names.insert(fid.clone(), format!("{EXTRA_PREFIX}{fid}"));
        }
    }
    let aligned: Vec<JsonMap<String, Value>> = planning
        .iter()
        .map(|feature| {
            let mut copy = feature.clone();
            let fid = feature_id_str(feature);
            if let Some(new_id) = names.get(&fid) {
                copy.insert("feature_id".to_string(), Value::String(new_id.clone()));
            }
            copy
        })
        .collect();
    let taken: BTreeSet<String> = names.values().cloned().collect();
    let mut missing_feats: Vec<JsonMap<String, Value>> = final_feats
        .iter()
        .filter(|f| {
            let fid = feature_id_str(f);
            !used.contains(&fid) && !taken.contains(&fid)
        })
        .cloned()
        .collect();
    // When a sacrificial extra-stock stub covered a shallow blind front bore, the recovered
    // front radial wall stops at the bore's mouth radius. Extend that face-off wall to R = 0
    // so facing off the stub clears the entire solid stub before drilling the bore.
    let covers_front_bore = missing_feats.iter().any(|f| {
        f.get("kind").and_then(Value::as_str) == Some("bore")
            && f.get("openings")
                .and_then(Value::as_array)
                .is_some_and(|a| a.len() == 1 && a[0].as_i64() == Some(1))
    });
    if covers_front_bore {
        let final_front = final_feats
            .iter()
            .flat_map(points_zr)
            .map(|p| p.0)
            .fold(f64::NEG_INFINITY, f64::max);
        for feat in &mut missing_feats {
            if feat.get("side").and_then(Value::as_str) != Some("radial_wall") {
                continue;
            }
            let mut pts = points_zr(feat);
            if pts.is_empty() || pts.iter().any(|p| (p.0 - final_front).abs() > 1e-6) {
                continue;
            }
            if let Some((low_idx, _)) = pts.iter().enumerate().min_by(|a, b| {
                a.1 .1
                    .partial_cmp(&b.1 .1)
                    .unwrap_or(std::cmp::Ordering::Equal)
            }) {
                if pts[low_idx].1 > 1e-6 {
                    pts[low_idx] = (pts[low_idx].0, 0.0);
                    feat.insert(
                        "points_zr".to_string(),
                        Value::Array(
                            pts.iter()
                                .map(|(z, r)| serde_json::json!([*z, *r]))
                                .collect(),
                        ),
                    );
                }
            }
        }
    }
    (aligned, missing_feats)
}

// py: lathe_cam/tailstock.py::is_front_face @ d5360cb284fc
pub fn is_front_face(
    task: &JsonMap<String, Value>,
    feature: &JsonMap<String, Value>,
    front: f64,
) -> bool {
    if task.get("strategy").and_then(Value::as_str) != Some("profile")
        || feature.get("side").and_then(Value::as_str) != Some("radial_wall")
    {
        return false;
    }
    let pts = points_zr(feature);
    if !pts.iter().all(|p| (p.0 - front).abs() < 1e-6) {
        return false;
    }
    match task.get("profile_feature_ids") {
        None | Some(Value::Null) => true,
        Some(Value::Array(arr)) => {
            arr.len() == 1 && task.get("feature_id").is_some_and(|fid| &arr[0] == fid)
        }
        _ => false,
    }
}

// py: lathe_cam/tailstock.py::inside_task @ 897aa2aa6b1f
pub fn inside_task(task: &JsonMap<String, Value>, feature: &JsonMap<String, Value>) -> bool {
    let strategy = task.get("strategy").and_then(Value::as_str);
    let op_kind = task.get("operation_kind").and_then(Value::as_str).unwrap_or("");
    (matches!(strategy, Some("pilot_drilling" | "tapping"))
        && !val_is_truthy(task.get("centre_hole")))
        || matches!(strategy, Some("boring" | "face_groove"))
        || op_kind.starts_with("id_")
        || feature.get("side").and_then(Value::as_str) == Some("id")
}

/// Returns true when an internal operation planned after tailstock retract (in `centre_in_bore`
/// mode) is safe without live-centre support.
///
/// - Axial drilling (`pilot_drilling`: spot drill, twist drill, flat-bottom drill, reamer) and
///   rigid `tapping` produce balanced radial loads and are always safe.
/// - Entry chamfers (`kind == "chamfer"` or axial length <= 3 mm) exert negligible radial force.
/// - Light/blind internal boring, profiling (counterbores, step faces), and single-point
///   internal threading (`g76`) are safe when the shaft retains adequate wall thickness
///   (`wall >= 1.5 mm` and `bore_dia <= 0.75 * shaft_od`) and is not a deep unsupported
///   through-bore (`!(is_through && depth > 2.5 * shaft_od)`).
/// - Thin-walled hollow tubes, deep unsupported through-bores, and internal grooving remain
///   blocked.
pub fn safe_inside_task_after_retract(
    task: &JsonMap<String, Value>,
    feature: &JsonMap<String, Value>,
    tail: &JsonMap<String, Value>,
) -> bool {
    let strategy = task.get("strategy").and_then(Value::as_str).unwrap_or("");
    let measured = tail.get("measured").and_then(Value::as_object);
    let shaft_od = measured
        .and_then(|m| opt_num_f64(m.get("governing_diameter_mm")))
        .or_else(|| measured.and_then(|m| opt_num_f64(m.get("smallest_od_mm"))))
        .unwrap_or(0.0);
    let pts = points_zr(feature);
    let (z0, z1, min_r, max_r) = if !pts.is_empty() {
        let min_pos_r = pts
            .iter()
            .map(|p| p.1)
            .filter(|&r| r > 1e-6)
            .fold(f64::INFINITY, f64::min);
        let mr = pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
        (
            pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min),
            pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max),
            if min_pos_r.is_finite() { min_pos_r } else { mr },
            mr,
        )
    } else {
        let mr = opt_num_f64(feature.get("diameter_max_mm")).unwrap_or(0.0) / 2.0;
        let mnr = opt_num_f64(feature.get("diameter_min_mm"))
            .filter(|&d| d > 1e-6)
            .map(|d| d / 2.0)
            .unwrap_or(mr);
        (
            opt_num_f64(feature.get("z0_mm")).unwrap_or(0.0),
            opt_num_f64(feature.get("z1_mm")).unwrap_or(0.0),
            mnr,
            mr,
        )
    };
    let bore_dia = 2.0 * max_r;
    let through_dia = 2.0 * min_r;
    let is_through = feature.get("topology").and_then(Value::as_str) == Some("through")
        || openings_vec(feature).len() >= 2
        || tail
            .get("in_bore")
            .and_then(Value::as_object)
            .is_some_and(|ib| {
                let ib_through = ib.get("topology").and_then(Value::as_str) == Some("through")
                    || openings_vec(ib).len() >= 2;
                let ib_z0 = opt_num_f64(ib.get("z0_mm")).unwrap_or(z0);
                ib_through && (z0 - ib_z0).abs() <= 1.0
            });
    // Thin-walled hollow tubes (> 75% continuous through-bore-to-OD ratio or < 1.5 mm radial wall
    // all the way through on a slender shaft) remain unsafe to machine unsupported after tailstock
    // retract. For stepped through-bores drilled axially (e.g. Ø7 through with shallow Ø8/Ø9
    // counterbores on PT-009808), evaluate the continuous through-bore diameter (`through_dia`)
    // rather than the shallow front counterbore mouth.
    if is_through && shaft_od > 1e-6 && through_dia > 0.0 {
        let check_dia = if matches!(strategy, "pilot_drilling" | "tapping") {
            through_dia
        } else {
            bore_dia
        };
        let wall_mm = (shaft_od - check_dia) / 2.0;
        if check_dia > 0.75 * shaft_od + 1e-6 || wall_mm < 1.5 - 1e-6 {
            return false;
        }
    }
    if matches!(strategy, "pilot_drilling" | "tapping") {
        return true;
    }
    if !matches!(strategy, "boring" | "profile" | "g76" | "face_groove") {
        return false;
    }
    if feature.get("kind").and_then(Value::as_str) == Some("chamfer") {
        return true;
    }
    let cut_depth = (z1 - z0).abs();
    if cut_depth > 0.0 && cut_depth <= 3.0 + 1e-6 {
        return true;
    }
    if shaft_od <= 1e-6 {
        return false;
    }
    let wall_mm = (shaft_od - bore_dia) / 2.0;
    if bore_dia > 0.75 * shaft_od + 1e-6 || wall_mm < 1.5 - 1e-6 {
        return false;
    }
    if is_through && cut_depth > 2.5 * shaft_od + 1e-6 {
        return false;
    }
    true
}

// py: lathe_cam/tailstock.py::order_operations @ 8fd172e83a43
pub fn order_operations(
    operations: &[JsonMap<String, Value>],
    features: &[JsonMap<String, Value>],
    face_off: &[JsonMap<String, Value>],
    inside_after_retract: bool,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let mut by_id: IndexMap<String, &JsonMap<String, Value>> = IndexMap::new();
    for f in features {
        by_id.insert(feature_id_str(f), f);
    }
    let (_, front) = _ends(features)?;
    let empty_feat = JsonMap::new();
    let mut head: Vec<JsonMap<String, Value>> = Vec::new();
    let mut centre: Vec<JsonMap<String, Value>> = Vec::new();
    let mut rest: Vec<JsonMap<String, Value>> = Vec::new();
    let mut inside: Vec<JsonMap<String, Value>> = Vec::new();
    let mut parting: Vec<JsonMap<String, Value>> = Vec::new();

    for task in operations {
        let fid = task.get("feature_id").and_then(Value::as_str).unwrap_or("");
        let feature = by_id.get(fid).copied().unwrap_or(&empty_feat);
        let strategy = task.get("strategy").and_then(Value::as_str).unwrap_or("");
        if strategy == "parting" {
            parting.push(task.clone());
        } else if strategy == "pilot_drilling" && val_is_truthy(task.get("centre_hole")) {
            centre.push(task.clone());
        } else if is_front_face(task, feature, front) {
            head.push(task.clone());
        } else if inside_after_retract && inside_task(task, feature) {
            inside.push(task.clone());
        } else {
            rest.push(task.clone());
        }
    }
    if centre.is_empty() || rest.is_empty() {
        return Err(ScError::ValueError(
            "The tailstock plan needs a centre drilling operation and outside operations."
                .to_string(),
        ));
    }

    let clear_before = |tasks: &mut [JsonMap<String, Value>]| {
        for t in tasks {
            t.shift_remove("tailstock_before");
        }
    };
    clear_before(&mut head);
    clear_before(&mut centre);
    clear_before(&mut rest);
    clear_before(&mut inside);
    let mut face_off_vec: Vec<JsonMap<String, Value>> = face_off.to_vec();
    clear_before(&mut face_off_vec);
    clear_before(&mut parting);

    rest[0].insert(
        "tailstock_before".to_string(),
        Value::String("engage".to_string()),
    );
    let mut after: Vec<JsonMap<String, Value>> = Vec::new();
    after.extend(face_off_vec);
    after.extend(inside);
    after.extend(parting);
    if !after.is_empty() {
        after[0].insert(
            "tailstock_before".to_string(),
            Value::String("retract".to_string()),
        );
    }

    let mut ordered: Vec<JsonMap<String, Value>> = Vec::new();
    ordered.extend(head);
    ordered.extend(centre);
    ordered.extend(rest);
    ordered.extend(after);
    Ok(ordered)
}

// py: lathe_cam/tailstock.py::engaged @ bfbe40f95f39
pub fn engaged(operations: &[JsonMap<String, Value>]) -> Vec<bool> {
    let mut state = false;
    let mut out = Vec::with_capacity(operations.len());
    for task in operations {
        match task.get("tailstock_before").and_then(Value::as_str) {
            Some("engage") => state = true,
            Some("retract") => state = false,
            _ => {}
        }
        out.push(state);
    }
    out
}

// py: lathe_cam/tailstock.py::centre_issues @ 3901f05b9da4
pub fn centre_issues(
    events: &[MotionEvent],
    tools: &IndexMap<String, ToolContract>,
    apex: f64,
    limits: &JsonMap<String, Value>,
    z_end: f64,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let centre = face(&live_centre_section(apex, limits, z_end)?)?;
    let box_centre = _box(&centre).map_err(|e| ScError::RuntimeError(e.0))?;
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    for event in events {
        let (Some(start), Some(end)) = (event.start.as_ref(), event.end.as_ref()) else {
            continue;
        };
        let Some(tool_id) = event.tool_id.as_deref() else {
            continue;
        };
        let Some(tool) = tools.get(tool_id) else {
            continue;
        };
        let start_zr = start.linear_mm.len() == 2
            && start.linear_mm.contains_key("Z")
            && start.linear_mm.contains_key("R");
        let end_zr = end.linear_mm.len() == 2
            && end.linear_mm.contains_key("Z")
            && end.linear_mm.contains_key("R");
        if !start_zr || !end_zr {
            continue;
        }
        let a = (start.linear_mm["Z"], start.linear_mm["R"]);
        let b = (end.linear_mm["Z"], end.linear_mm["R"]);
        let check = (|| -> Result<(), String> {
            let a = (
                a.0.ok_or_else(|| "missing Z coordinate".to_string())?,
                a.1.ok_or_else(|| "missing R coordinate".to_string())?,
            );
            let b = (
                b.0.ok_or_else(|| "missing Z coordinate".to_string())?,
                b.1.ok_or_else(|| "missing R coordinate".to_string())?,
            );
            let holder = tool.noncutting.parameters.get("holder_zr_mm");
            if !known(holder) {
                return Err("turning holder unknown".to_string());
            }
            let holder_pts = parse_zr_polygon(&holder.unwrap().value).map_err(|e| e.0)?;
            let arc = matches!(event.kind.as_str(), "arc_cw" | "arc_ccw");
            let cutter = if circular_nose_radius(tool)
                .map_err(|e| e.message().to_string())?
                .is_some()
            {
                let swept = sweep_cutting_tool(tool, event).map_err(|e| e.message().to_string())?;
                positive_radius_section(&swept, true).map_err(|e| e.message().to_string())?
            } else if arc {
                let poly = cutting_polygon(tool).map_err(|e| e.message().to_string())?;
                let swept = sweep_arc_polygon(&poly, event).map_err(|e| e.message().to_string())?;
                positive_radius_section(&swept, true).map_err(|e| e.message().to_string())?
            } else {
                let poly = cutting_polygon(tool).map_err(|e| e.message().to_string())?;
                sweep_polygon(&poly, a, b, Some(tool)).map_err(|e| e.message().to_string())?
            };
            let housing = if arc {
                let swept =
                    sweep_arc_polygon(&holder_pts, event).map_err(|e| e.message().to_string())?;
                positive_radius_section(&swept, true).map_err(|e| e.message().to_string())?
            } else {
                holder_section(&holder_pts, a, b).map_err(|e| e.message().to_string())?
            };
            _empty(&housing, &centre, Some(&box_centre)).map_err(|e| e.0)?;
            _empty(&cutter, &centre, Some(&box_centre)).map_err(|e| e.0)?;
            Ok(())
        })();
        if let Err(detail) = check {
            let mut iss = JsonMap::new();
            iss.insert(
                "code".to_string(),
                Value::String("tailstock_collision".to_string()),
            );
            iss.insert(
                "event_id".to_string(),
                Value::String(event.event_id.clone()),
            );
            iss.insert("tool_id".to_string(), Value::String(tool_id.to_string()));
            iss.insert(
                "detail".to_string(),
                Value::String(if detail.is_empty() {
                    "The tool enters the live centre.".to_string()
                } else {
                    detail
                }),
            );
            issues.push(iss);
        }
    }
    Ok(issues)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_od_line(z0: f64, r0: f64, z1: f64, r1: f64, kind: &str) -> JsonMap<String, Value> {
        let mut m = JsonMap::new();
        m.insert("side".to_string(), Value::String("od".to_string()));
        m.insert("kind".to_string(), Value::String(kind.to_string()));
        m.insert(
            "points_zr".to_string(),
            serde_json::json!([[z0, r0], [z1, r1]]),
        );
        m
    }

    #[test]
    fn slenderness_detects_front_stepped_cantilever_overhang_from_chuck_jaws() {
        // Mirrors F_taper_2grooves_simple_bore.step: Ø22 front journal at Z=-1.5..-16,
        // stepping up to Ø48 at chuck end Z=-64..-78, stick_out = 85mm (length 107, grip 22).
        let features = vec![
            make_od_line(0.0, 9.5, -1.5, 11.0, "chamfer"),
            make_od_line(-1.5, 11.0, -16.0, 11.0, "cylinder"),
            make_od_line(-16.0, 15.0, -34.0, 15.0, "cylinder"),
            make_od_line(-34.0, 15.0, -44.0, 20.0, "taper"),
            make_od_line(-44.0, 20.0, -64.0, 20.0, "cylinder"),
            make_od_line(-64.0, 24.0, -78.0, 24.0, "cylinder"),
        ];
        let mut stock = JsonMap::new();
        stock.insert("length_mm".to_string(), Value::from(107.0));
        stock.insert("grip_mm".to_string(), Value::from(22.0));

        let res = slenderness(&features, &stock).unwrap().unwrap();
        let ld = val_f64(res.get("slenderness")).unwrap();
        let gov_d = val_f64(res.get("governing_diameter_mm")).unwrap();
        let gov_l = val_f64(res.get("governing_overhang_mm")).unwrap();
        // Ø22 journal starts at Z=-1.5 -> 83.5mm from chuck jaws -> L/D = 3.7955 > 3.5.
        assert!((gov_d - 22.0).abs() < 1e-6, "expected Ø22 governing dia, got {gov_d}");
        assert!((gov_l - 83.5).abs() < 1e-6, "expected 83.5mm overhang, got {gov_l}");
        assert!(ld > 3.5, "expected slenderness > 3.5, got {ld}");
    }

    #[test]
    fn slenderness_keeps_stubby_shaft_under_limit() {
        let features = vec![make_od_line(0.0, 15.0, -40.0, 15.0, "cylinder")];
        let mut stock = JsonMap::new();
        stock.insert("length_mm".to_string(), Value::from(69.0));
        stock.insert("grip_mm".to_string(), Value::from(22.0));

        let res = slenderness(&features, &stock).unwrap().unwrap();
        let ld = val_f64(res.get("slenderness")).unwrap();
        assert!((ld - 47.0 / 30.0).abs() < 1e-4, "got {ld}");
        assert!(ld <= 3.5);
    }

    #[test]
    fn slenderness_does_not_treat_local_tip_groove_as_full_jaw_cantilever() {
        // Mirrors 11_poppet_valve.step: Ø32 head at chuck end, Ø9 stem, and a narrow Ø6.8
        // keeper groove 16.6mm from the stem tip. The groove floor carries only the 18.8mm
        // outboard arm (`from_front`), not the full 116.4mm cantilever from the chuck jaws.
        let mut groove = JsonMap::new();
        groove.insert("side".to_string(), Value::String("od".to_string()));
        groove.insert("kind".to_string(), Value::String("groove".to_string()));
        groove.insert("z0_mm".to_string(), Value::from(78.0));
        groove.insert("z1_mm".to_string(), Value::from(80.2));
        groove.insert("radius_mm".to_string(), Value::from(3.4));
        let features = vec![
            make_od_line(0.0, 16.0, 6.0, 16.0, "cylinder"),
            make_od_line(6.0, 4.5, 78.0, 4.5, "cylinder"),
            make_od_line(78.0, 3.4, 80.2, 3.4, "cylinder"),
            groove,
            make_od_line(80.2, 4.5, 95.6, 4.5, "cylinder"),
            make_od_line(95.6, 4.5, 96.8, 3.3, "chamfer"),
        ];
        let mut stock = JsonMap::new();
        stock.insert("length_mm".to_string(), Value::from(155.0));
        stock.insert("grip_mm".to_string(), Value::from(22.0));

        let res = slenderness(&features, &stock).unwrap().unwrap();
        let ld = val_f64(res.get("slenderness")).unwrap();
        let gov_d = val_f64(res.get("governing_diameter_mm")).unwrap();
        assert!((gov_d - 9.0).abs() < 1e-6, "expected Ø9 stem to govern, got Ø{gov_d} (L/D={ld})");
        assert!(ld <= 15.0, "expected poppet valve to remain within tailstock limit 15.0, got {ld}");
    }

    fn make_bore_poly(pts: &[(f64, f64)], topology: &str, openings: &[i64]) -> JsonMap<String, Value> {
        let z0 = pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
        let z1 = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
        let min_r = pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
        let max_r = pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
        let mut m = JsonMap::new();
        m.insert("feature_id".to_string(), Value::String("bore:test".to_string()));
        m.insert("kind".to_string(), Value::String("bore".to_string()));
        m.insert("side".to_string(), Value::String("id".to_string()));
        m.insert("topology".to_string(), Value::String(topology.to_string()));
        m.insert(
            "openings".to_string(),
            Value::Array(openings.iter().map(|&o| Value::from(o)).collect()),
        );
        m.insert("z0_mm".to_string(), Value::from(z0));
        m.insert("z1_mm".to_string(), Value::from(z1));
        m.insert("diameter_min_mm".to_string(), Value::from(2.0 * min_r));
        m.insert("diameter_max_mm".to_string(), Value::from(2.0 * max_r));
        m.insert(
            "points_zr".to_string(),
            Value::Array(
                pts.iter()
                    .map(|&(z, r)| serde_json::json!([z, r]))
                    .collect(),
            ),
        );
        m
    }

    #[test]
    fn centre_in_bore_selects_fitting_form_a_sizes_and_rejects_unsafe_holes() {
        // M8 blind hole (Ø6.8 x 16 + 45° entry chamfer to Ø8.5 + 118° drill point) -> Form A2.0
        let m8 = make_bore_poly(
            &[(-18.04, 0.0), (-16.0, 3.4), (-0.85, 3.4), (0.0, 4.25)],
            "blind",
            &[1],
        );
        assert_eq!(centre_in_bore_pilot(&[m8.clone()]), Some(2.0));
        assert!(centre_in_bore(&[m8]).is_some());

        // M5 blind hole (Ø4.2 x 12) -> Form A1.6 (cs 3.35 < 4.2)
        let m5 = make_bore_poly(&[(-13.26, 0.0), (-12.0, 2.1), (0.0, 2.1)], "blind", &[1]);
        assert_eq!(centre_in_bore_pilot(&[m5]), Some(1.6));

        // M4 blind hole (Ø3.3 x 10) -> Form A1.25 (cs 2.65 < 3.3)
        let m4 = make_bore_poly(&[(-11.0, 0.0), (-10.0, 1.65), (0.0, 1.65)], "blind", &[1]);
        assert_eq!(centre_in_bore_pilot(&[m4]), Some(1.25));

        // M3 blind hole (Ø2.5 x 8) -> Form A1.0 (cs 2.12 < 2.5)
        let m3 = make_bore_poly(&[(-8.75, 0.0), (-8.0, 1.25), (0.0, 1.25)], "blind", &[1]);
        assert_eq!(centre_in_bore_pilot(&[m3]), Some(1.0));

        // Stepped counterbore (Ø16 x 6 + Ø10 x 20 + drill point to R=0) -> Form A2.0
        let stepped = make_bore_poly(
            &[
                (-23.0, 0.0),
                (-20.0, 5.0),
                (-6.0, 5.0),
                (-6.0, 8.0),
                (0.0, 8.0),
            ],
            "blind",
            &[1],
        );
        assert_eq!(centre_in_bore_pilot(&[stepped.clone()]), Some(2.0));
        assert!(centre_in_bore(&[stepped]).is_some());

        // Tiny Ø2.0 x 10 hole -> A1.0 countersink Ø2.12 would mar finished hole -> None
        let tiny = make_bore_poly(&[(-10.6, 0.0), (-10.0, 1.0), (0.0, 1.0)], "blind", &[1]);
        assert_eq!(centre_in_bore_pilot(&[tiny.clone()]), None);
        assert!(centre_in_bore(&[tiny]).is_none());

        // Shallow Ø10 x 2.0 recess -> A1.0 plunge 2.21 mm would poke past floor -> None
        let shallow = make_bore_poly(&[(-2.0, 0.0), (-2.0, 5.0), (0.0, 5.0)], "blind", &[1]);
        assert_eq!(centre_in_bore_pilot(&[shallow.clone()]), None);
        assert!(centre_in_bore(&[shallow]).is_none());
    }

    #[test]
    fn in_bore_centre_uses_selected_form_a_row_dimensions() {
        let mut row = JsonMap::new();
        row.insert("drill_dia_mm".to_string(), Value::from(1.25));
        row.insert("pilot_length_mm".to_string(), Value::from(1.55));
        row.insert("countersink_angle_deg".to_string(), Value::from(60.0));
        let bore = make_bore_poly(&[(-10.0, 1.65), (0.0, 1.65)], "blind", &[1]);
        let cf = in_bore_centre(&row, 0.0, &bore).unwrap();
        assert_eq!(val_f64(cf.get("pilot_diameter_mm")).unwrap(), 1.25);
        assert_eq!(val_f64(cf.get("diameter_max_mm")).unwrap(), 2.65);
        let rec = hole_record(&cf, false).unwrap();
        assert_eq!(rec.get("designation").and_then(Value::as_str), Some("A1.25"));
    }

    #[test]
    fn safe_inside_task_after_retract_allows_end_bores_but_blocks_thin_hollow_tubes() {
        let mut tail = JsonMap::new();
        tail.insert(
            "measured".to_string(),
            serde_json::json!({
                "governing_diameter_mm": 28.0,
                "smallest_od_mm": 28.0,
                "slenderness": 3.96
            }),
        );
        // Blind Ø16 x 20 bore on Ø28 punch -> safe (wall 6 mm, ratio 0.57)
        let punch_bore = make_bore_poly(&[(-20.0, 8.0), (0.0, 8.0)], "blind", &[1]);
        let mut boring_op = JsonMap::new();
        boring_op.insert("strategy".to_string(), Value::String("boring".to_string()));
        assert!(safe_inside_task_after_retract(&boring_op, &punch_bore, &tail));

        // Entry chamfer on M8 hole -> safe
        let mut chamfer_feat = JsonMap::new();
        chamfer_feat.insert("kind".to_string(), Value::String("chamfer".to_string()));
        chamfer_feat.insert("side".to_string(), Value::String("id".to_string()));
        chamfer_feat.insert(
            "points_zr".to_string(),
            serde_json::json!([[-0.85, 3.4], [0.0, 4.25]]),
        );
        let mut prof_op = JsonMap::new();
        prof_op.insert("strategy".to_string(), Value::String("profile".to_string()));
        assert!(safe_inside_task_after_retract(&prof_op, &chamfer_feat, &tail));

        // Thin-walled Ø20 OD x Ø16 ID x 100 mm hollow tube -> BLOCKED
        let mut tube_tail = JsonMap::new();
        tube_tail.insert(
            "measured".to_string(),
            serde_json::json!({
                "governing_diameter_mm": 20.0,
                "smallest_od_mm": 20.0,
                "slenderness": 5.3
            }),
        );
        let thin_tube = make_bore_poly(&[(-100.0, 8.0), (0.0, 8.0)], "through", &[-1, 1]);
        assert!(!safe_inside_task_after_retract(&boring_op, &thin_tube, &tube_tail));

        // Deep Ø20 OD x Ø12 ID x 100 mm through-bore -> BLOCKED (depth 100 > 2.5 * 20)
        let deep_through = make_bore_poly(&[(-100.0, 6.0), (0.0, 6.0)], "through", &[-1, 1]);
        assert!(!safe_inside_task_after_retract(&boring_op, &deep_through, &tube_tail));

        // Internal grooving after retract -> BLOCKED
        let mut groove_op = JsonMap::new();
        groove_op.insert("strategy".to_string(), Value::String("groove".to_string()));
        assert!(!safe_inside_task_after_retract(&groove_op, &punch_bore, &tail));
    }

    #[test]
    fn slenderness_and_centre_pilot_handle_4mm_cone_pin() {
        // Stubby Ø4 x 10 cone-tip pin (taper from Ø4 to Ø0.5 at front): must evaluate at Ø4 base.
        let stubby_pin = vec![
            make_od_line(-10.0, 2.0, -2.5, 2.0, "cylinder"),
            make_od_line(-2.5, 2.0, 0.0, 0.25, "taper"),
        ];
        let mut stock = JsonMap::new();
        stock.insert("length_mm".to_string(), Value::from(34.0));
        stock.insert("grip_mm".to_string(), Value::from(22.0));
        let res = slenderness(&stubby_pin, &stock).unwrap().unwrap();
        let gov_d = val_f64(res.get("governing_diameter_mm")).unwrap();
        let ld = val_f64(res.get("slenderness")).unwrap();
        assert!((gov_d - 4.0).abs() < 1e-6, "expected Ø4 base, got Ø{gov_d}");
        assert!(ld <= 3.5, "expected stubby cone pin under chuck-only limit, got L/D={ld}");

        // Flat Ø4 face -> A1.25 pilot, and extra_stock_radius works with A1.0.
        let mut flat_wall = JsonMap::new();
        flat_wall.insert("side".to_string(), Value::String("radial_wall".to_string()));
        flat_wall.insert("kind".to_string(), Value::String("face".to_string()));
        flat_wall.insert("points_zr".to_string(), serde_json::json!([[0.0, 0.0], [0.0, 2.0]]));
        let pin_feats = vec![make_od_line(-24.0, 2.0, 0.0, 2.0, "cylinder"), flat_wall];
        assert_eq!(centre_pilot(&pin_feats).unwrap(), Some(1.25));
        assert_eq!(centre_pilot_for_rows(&pin_feats, &[], None, true).unwrap(), Some(1.0));
        assert!((extra_stock_radius(&pin_feats, Some(1.0)).unwrap() - 1.8).abs() < 1e-6);

        // Chamfered Ø4 pin with Ø3.0 flat end (r=1.5) -> A1.0 fits with small-face margin.
        let mut small_wall = JsonMap::new();
        small_wall.insert("side".to_string(), Value::String("radial_wall".to_string()));
        small_wall.insert("kind".to_string(), Value::String("face".to_string()));
        small_wall.insert("points_zr".to_string(), serde_json::json!([[0.0, 0.0], [0.0, 1.5]]));
        let chamfered_pin = vec![make_od_line(-24.0, 2.0, -0.5, 2.0, "cylinder"), small_wall];
        assert_eq!(centre_pilot(&chamfered_pin).unwrap(), Some(1.0));
    }

    fn run_e2e_lathe_profile(
        name: &str,
        profile_zr: &[(f64, f64)],
        material_grade: &str,
        iso_group: &str,
    ) -> JsonMap<String, Value> {
        crate::init_runtime_hooks();
        let shape = _revolved(profile_zr).expect("revolve profile");
        let mut writer = STEPControl_Writer::new();
        writer
            .Transfer(&shape, STEPControl_AsIs)
            .expect("transfer shape");
        let bytes = writer
            .write_to_bytes(&format!("{name}.step"))
            .expect("write STEP bytes");
        let tmp = std::env::temp_dir().join(format!("d2cnc_ts_{name}_{}.step", std::process::id()));
        std::fs::write(&tmp, &bytes).expect("write temp STEP");
        let req_val = serde_json::json!({
            "client_ref": { "purpose": "quote" },
            "routing": { "family": "turn_mill" },
            "material": {
                "family": if iso_group == "M" { "stainless_steel" } else { "steel" },
                "grade": material_grade,
                "name": material_grade,
                "iso_group": iso_group
            },
            "machine": {
                "controller": "syntec_22ta",
                "nc_dialect": "syntec_22ta_lathe",
                "max_spindle_rpm": 3500,
                "turret": { "insert_change_s": 120.0 },
                "chuck": {
                    "clamp_force_kn": 35.0,
                    "min_grip_length_mm": 10.0,
                    "jaw_count": 3,
                    "reclamp_s": 45.0,
                    "work_zero_s": 30.0,
                    "jaw_sets": ["hard", "soft"],
                    "soft_jaw_blank": {
                        "height_mm": 40.0,
                        "length_mm": 80.0,
                        "material": "mild_steel"
                    },
                    "grip_ranges": [
                        { "kind": "hard", "min_diameter_mm": 6.0, "max_diameter_mm": 160.0 },
                        { "kind": "soft_s", "min_diameter_mm": 6.0, "max_diameter_mm": 80.0 },
                        { "kind": "soft_l", "min_diameter_mm": 60.0, "max_diameter_mm": 160.0 }
                    ]
                },
                "tailstock": {
                    "present": true,
                    "max_slenderness_chuck_only": 3.5,
                    "max_slenderness_with_tailstock": 15.0,
                    "centre_body_diameter_mm": 40.0,
                    "centre_point_length_mm": 28.0,
                    "tailstock_stop_s": 30.0,
                    "centre_type": "live"
                }
            },
            "options": {
                "plan_only": false,
                "optimize": { "enabled": false },
                "procurable_tools": true,
                "standard_thread_profiles": true
            }
        });
        let req = req_val.as_object().unwrap().clone();
        let res = crate::v1_engine::run_v1_job(
            tmp.to_str().unwrap(),
            &req,
            None,
            None,
            None,
            None,
        );
        let _ = std::fs::remove_file(&tmp);
        res
    }

    #[test]
    fn e2e_pt009047_pillar_shaft_m8_and_m4_end_holes_plan_centre_in_bore() {
        // 1) PT-009047/PT-009048: Ø16 x 80 SS 304 pillar with M8 blind core hole (Ø6.8 x 16, 118° point)
        let tip_m8 = -16.0 - 3.4 / (59.0_f64).to_radians().tan();
        let profile_m8 = [
            (-80.0, 0.0),
            (-80.0, 8.0),
            (0.0, 8.0),
            (0.0, 3.4),
            (-16.0, 3.4),
            (tip_m8, 0.0),
        ];
        let res_m8 = run_e2e_lathe_profile("pt009047_pillar_m8", &profile_m8, "304", "M");
        let verdict_m8 = res_m8.get("verdict").and_then(Value::as_str).unwrap_or("");
        assert_eq!(
            verdict_m8,
            "verified",
            "PT-009047 pillar with M8 end hole should verify, blockers={:?}",
            res_m8.get("blockers")
        );
        let ch_m8 = res_m8
            .get("centre_hole")
            .and_then(Value::as_object)
            .expect("expected tailstock centre_hole record for M8 pillar");
        assert_eq!(ch_m8.get("kept").and_then(Value::as_bool), Some(false));
        assert_eq!(ch_m8.get("designation").and_then(Value::as_str), Some("A2"));

        // Verify complete operation order: centre drill -> engage + OD turning -> retract + end-hole drill
        let ops = res_m8
            .get("operations")
            .and_then(Value::as_array)
            .expect("expected operations array");
        let centre_idx = ops
            .iter()
            .position(|o| o.get("kind").and_then(Value::as_str) == Some("center_drill"))
            .expect("expected center_drill operation");
        let engage_idx = ops
            .iter()
            .position(|o| o.get("tailstock_before").and_then(Value::as_str) == Some("engage"))
            .expect("expected tailstock engage");
        let retract_idx = ops
            .iter()
            .position(|o| o.get("tailstock_before").and_then(Value::as_str) == Some("retract"))
            .expect("expected tailstock retract");
        let drill_idx = ops
            .iter()
            .position(|o| o.get("kind").and_then(Value::as_str) == Some("drill"))
            .expect("expected end-hole drill after retract");
        assert!(
            centre_idx < engage_idx && engage_idx < retract_idx && retract_idx <= drill_idx,
            "unexpected op order: centre={centre_idx}, engage={engage_idx}, retract={retract_idx}, drill={drill_idx}"
        );

        // 2) Smaller M4 blind core hole (Ø3.3 x 12, 135° HSS-Co drill point) in Ø16 x 80 SS 304
        //    shaft: previously failed because centre_in_bore hardcoded A2.0 (Ø4.25); must now pick
        //    Form A1.25 (Ø2.65) and verify cleanly.
        let tip_m4 = -12.0 - 1.65 / (67.5_f64).to_radians().tan();
        let profile_m4 = [
            (-80.0, 0.0),
            (-80.0, 8.0),
            (0.0, 8.0),
            (0.0, 1.65),
            (-12.0, 1.65),
            (tip_m4, 0.0),
        ];
        let res_m4 = run_e2e_lathe_profile("pt009047_pillar_m4", &profile_m4, "304", "M");
        let verdict_m4 = res_m4.get("verdict").and_then(Value::as_str).unwrap_or("");
        assert_eq!(
            verdict_m4,
            "verified",
            "pillar with M4 end hole should verify via Form A1.25 centre-in-bore, blockers={:?}",
            res_m4.get("blockers")
        );
        let ch_m4 = res_m4
            .get("centre_hole")
            .and_then(Value::as_object)
            .expect("expected tailstock centre_hole record for M4 pillar");
        assert_eq!(ch_m4.get("kept").and_then(Value::as_bool), Some(false));
        assert_eq!(ch_m4.get("designation").and_then(Value::as_str), Some("A1.25"));
    }

    #[test]
    fn e2e_pt009053_punch_stepped_end_bore_with_chamfer_plans_cleanly() {
        // Ø28 x 105 SS 420 punch with blind stepped end bore + 45° entry chamfer
        // (Ø16 x 6 counterbore with 1x45° chamfer to Ø18 + Ø12 x 20 bore + 118° point)
        let tip_z = -20.0 - 6.0 / (59.0_f64).to_radians().tan();
        let profile = [
            (-105.0, 0.0),
            (-105.0, 14.0),
            (0.0, 14.0),
            (0.0, 9.0),
            (-1.0, 8.0),
            (-6.0, 8.0),
            (-6.0, 6.0),
            (-20.0, 6.0),
            (tip_z, 0.0),
        ];
        let res = run_e2e_lathe_profile("pt009053_punch_bore", &profile, "420", "M");
        let verdict = res.get("verdict").and_then(Value::as_str).unwrap_or("");
        assert_eq!(
            verdict,
            "verified",
            "PT-009053 punch with stepped chamfered end bore should verify, blockers={:?}",
            res.get("blockers")
        );
        let ch = res
            .get("centre_hole")
            .and_then(Value::as_object)
            .expect("expected tailstock centre_hole record");
        assert_eq!(ch.get("kept").and_then(Value::as_bool), Some(false));
        let ops = res
            .get("operations")
            .and_then(Value::as_array)
            .expect("expected operations array");
        let retract_idx = ops
            .iter()
            .position(|o| o.get("tailstock_before").and_then(Value::as_str) == Some("retract"))
            .expect("expected tailstock retract");
        let has_id_finish_after_retract = ops[retract_idx..]
            .iter()
            .any(|o| o.get("kind").and_then(Value::as_str) == Some("id_finish"));
        assert!(
            has_id_finish_after_retract,
            "expected ID finish/chamfering operation after tailstock retract"
        );
    }

    #[test]
    fn e2e_pt008990_ss420_4mm_cone_pin_plans_cleanly() {
        // 1) Slender Ø4 x 24 SS 420 pin with Ø4 flat free end (previously failed with
        //    centre_hole_not_standard because A1.25 lacked ISO M stainless support).
        let slender_pin = [
            (-24.0, 0.0),
            (-24.0, 2.0),
            (0.0, 2.0),
            (0.0, 0.0),
        ];
        let res = run_e2e_lathe_profile("pt008990_slender_4mm", &slender_pin, "420", "M");
        let verdict = res.get("verdict").and_then(Value::as_str).unwrap_or("");
        assert_eq!(
            verdict,
            "verified",
            "PT-008990 slender Ø4 SS 420 pin should verify, blockers={:?}",
            res.get("blockers")
        );
        let ch = res
            .get("centre_hole")
            .and_then(Value::as_object)
            .expect("expected A1.25 centre_hole record");
        assert_eq!(ch.get("designation").and_then(Value::as_str), Some("A1.25"));

        // 2) Slender Ø4 x 24 SS 420 pin with 0.5 mm end chamfer (Ø3.0 flat end -> Form A1.0).
        let chamfered_pin = [
            (-24.0, 0.0),
            (-24.0, 2.0),
            (-0.5, 2.0),
            (0.0, 1.5),
            (0.0, 0.0),
        ];
        let res_ch = run_e2e_lathe_profile("pt008990_chamfered_4mm", &chamfered_pin, "420", "M");
        let verdict_ch = res_ch.get("verdict").and_then(Value::as_str).unwrap_or("");
        assert_eq!(
            verdict_ch,
            "verified",
            "PT-008990 chamfered Ø4 SS 420 pin should verify via A1.0, blockers={:?}",
            res_ch.get("blockers")
        );
        let ch_small = res_ch
            .get("centre_hole")
            .and_then(Value::as_object)
            .expect("expected A1 centre_hole record");
        assert_eq!(ch_small.get("designation").and_then(Value::as_str), Some("A1"));

        // 3) Short Ø4 x 7 SS 420 cone-tip pin (cone from Ø4 to Ø0.5 at free end; stick_out=14mm,
        //    L/D = 14/4 = 3.5 <= 3.5): previously blew up to L/D = 28.0 on the Ø0.5 cone tip;
        //    must now verify chuck-only cleanly without tailstock.
        let cone_pin = [
            (-7.0, 0.0),
            (-7.0, 2.0),
            (-2.0, 2.0),
            (0.0, 0.25),
            (0.0, 0.0),
        ];
        let res2 = run_e2e_lathe_profile("pt008990_cone_4mm", &cone_pin, "420", "M");
        let verdict2 = res2.get("verdict").and_then(Value::as_str).unwrap_or("");
        assert_eq!(
            verdict2,
            "verified",
            "PT-008990 Ø4 cone-tip pin should verify chuck-only, blockers={:?}",
            res2.get("blockers")
        );
    }

    #[test]
    fn e2e_unsafe_tiny_end_hole_and_thin_hollow_tube_stay_blocked() {
        // 1) Ø16 x 80 SS 304 shaft with tiny Ø1.8 x 10 blind end hole (smaller than A1.0 cs Ø2.12).
        let tip_z = -10.0 - 0.9 / (59.0_f64).to_radians().tan();
        let profile = [
            (-80.0, 0.0),
            (-80.0, 8.0),
            (0.0, 8.0),
            (0.0, 0.9),
            (-10.0, 0.9),
            (tip_z, 0.0),
        ];
        let res = run_e2e_lathe_profile("unsafe_tiny_hole", &profile, "304", "M");
        let verdict = res.get("verdict").and_then(Value::as_str).unwrap_or("");
        assert_ne!(verdict, "verified", "tiny end hole smaller than A1.0 must remain blocked");
        let codes: Vec<&str> = res
            .get("blockers")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(|b| b.get("code").and_then(Value::as_str))
            .collect();
        assert!(
            codes.contains(&"tailstock_free_end_hole"),
            "expected tailstock_free_end_hole blocker, got {codes:?}"
        );

        // 2) Thin-walled hollow tube (Ø20 OD x Ø16 ID x 100 mm through-bore requiring unsupported boring).
        let tube = [
            (-100.0, 8.0),
            (-100.0, 10.0),
            (0.0, 10.0),
            (0.0, 8.0),
        ];
        let res_tube = run_e2e_lathe_profile("unsafe_hollow_tube", &tube, "304", "M");
        let verdict_tube = res_tube.get("verdict").and_then(Value::as_str).unwrap_or("");
        assert_ne!(
            verdict_tube, "verified",
            "thin-walled hollow tube requiring unsupported boring must remain blocked"
        );
        let tube_codes: Vec<&str> = res_tube
            .get("blockers")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(|b| b.get("code").and_then(Value::as_str))
            .collect();
        assert!(
            tube_codes.contains(&"tailstock_free_end_hole"),
            "expected tailstock_free_end_hole blocker on hollow tube, got {tube_codes:?}"
        );
    }

    #[test]
    fn stepped_through_bore_pilot_drilling_allowed_after_retract_while_thin_tube_blocked() {
        // Reproduces PT-009808 (17-4PH, governing OD 11.4 mm): continuous through-bore Ø7.0 with
        // shallow front counterbores Ø8.0/Ø9.0 — axial pilot_drilling is balanced and safe, while
        // unsupported boring (strategy="profile") and thin-walled tubes remain blocked.
        let mut tail = JsonMap::new();
        tail.insert(
            "measured".to_string(),
            serde_json::json!({
                "governing_diameter_mm": 11.4,
                "smallest_od_mm": 11.0,
            }),
        );
        let stepped_bore: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "feature_id": "bore:section:0:2",
            "kind": "bore",
            "side": "id",
            "topology": "through",
            "points_zr": [
                [-57.2, 3.5],
                [-10.8, 3.5],
                [-10.8, 4.0],
                [-5.4, 4.0],
                [-5.4, 4.5],
                [0.0, 4.5],
            ]
        }))
        .unwrap();
        let drill_task: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "strategy": "pilot_drilling",
            "feature_id": "bore:section:0:2"
        }))
        .unwrap();
        let bore_task: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "strategy": "profile",
            "feature_id": "bore:section:0:2"
        }))
        .unwrap();
        assert!(safe_inside_task_after_retract(&drill_task, &stepped_bore, &tail));
        assert!(!safe_inside_task_after_retract(&bore_task, &stepped_bore, &tail));

        // Thin-walled hollow tube (Ø9.5 continuous through-bore in Ø11.4 OD -> 0.95 mm wall) stays blocked.
        let thin_tube: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "feature_id": "bore:section:0:2",
            "kind": "bore",
            "side": "id",
            "topology": "through",
            "points_zr": [[-57.2, 4.75], [0.0, 4.75]]
        }))
        .unwrap();
        assert!(!safe_inside_task_after_retract(&drill_task, &thin_tube, &tail));
    }

    #[test]
    fn order_operations_faces_off_sacrificial_stub_before_drilling_inside_bore() {
        let feats: Vec<JsonMap<String, Value>> = vec![
            serde_json::from_value(serde_json::json!({
                "feature_id": "stub_front",
                "side": "radial_wall",
                "points_zr": [[7.5, 0.0], [7.5, 4.5]]
            }))
            .unwrap(),
            serde_json::from_value(serde_json::json!({
                "feature_id": "od_cyl",
                "side": "od",
                "points_zr": [[0.0, 5.5], [-80.0, 5.5]]
            }))
            .unwrap(),
            serde_json::from_value(serde_json::json!({
                "feature_id": "bore_shallow",
                "kind": "bore",
                "side": "id",
                "points_zr": [[-1.0, 1.8], [0.0, 1.8]]
            }))
            .unwrap(),
        ];
        let ops: Vec<JsonMap<String, Value>> = vec![
            serde_json::from_value(serde_json::json!({"op": "face_stub", "strategy": "profile", "feature_id": "stub_front"})).unwrap(),
            serde_json::from_value(serde_json::json!({"op": "centre", "strategy": "pilot_drilling", "centre_hole": true, "feature_id": "stub_front"})).unwrap(),
            serde_json::from_value(serde_json::json!({"op": "turn_od", "strategy": "profile", "feature_id": "od_cyl"})).unwrap(),
            serde_json::from_value(serde_json::json!({"op": "drill_bore", "strategy": "pilot_drilling", "feature_id": "bore_shallow"})).unwrap(),
            serde_json::from_value(serde_json::json!({"op": "part", "strategy": "parting", "feature_id": "od_cyl"})).unwrap(),
        ];
        let face_off: Vec<JsonMap<String, Value>> = vec![
            serde_json::from_value(serde_json::json!({"op": "face_off_stub", "strategy": "profile", "feature_id": "final_front"})).unwrap(),
        ];
        let ordered = order_operations(&ops, &feats, &face_off, true).unwrap();
        let names: Vec<&str> = ordered.iter().map(|o| o["op"].as_str().unwrap()).collect();
        assert_eq!(
            names,
            vec!["face_stub", "centre", "turn_od", "face_off_stub", "drill_bore", "part"]
        );
        assert_eq!(ordered[2]["tailstock_before"].as_str(), Some("engage"));
        assert_eq!(ordered[3]["tailstock_before"].as_str(), Some("retract"));
    }

    #[test]
    fn e2e_slender_shaft_with_shallow_blind_free_end_bore_verifies_via_sacrificial_extra_stock() {
        // Reproduces PT-009473's tailstock regime: Ø11.0 x 88 mm slender stainless shaft (L/D > 8)
        // with a shallow Ø3.6 x 1.0 mm blind free-end dimple too shallow for Form A1.0 in-bore.
        let tip_z = -1.0 - 1.8 / (67.5_f64).to_radians().tan();
        let profile = [
            (-88.0, 0.0),
            (-88.0, 12.0),
            (-80.0, 12.0),
            (-80.0, 5.5),
            (0.0, 5.5),
            (0.0, 1.8),
            (-1.0, 1.8),
            (tip_z, 0.0),
        ];
        let res = run_e2e_lathe_profile("pt009473_shallow_blind_bore", &profile, "304", "M");
        let verdict = res.get("verdict").and_then(Value::as_str).unwrap_or("");
        assert_eq!(
            verdict,
            "verified",
            "slender shaft with shallow Ø3.6x1.0 blind bore must verify via sacrificial extra stock, blockers={:?}",
            res.get("blockers")
        );
        let ops = res
            .get("operations")
            .and_then(Value::as_array)
            .expect("expected operations array");
        let retract_idx = ops
            .iter()
            .position(|o| o.get("tailstock_before").and_then(Value::as_str) == Some("retract"))
            .expect("expected tailstock retract");
        let drill_idx = ops
            .iter()
            .position(|o| o.get("kind").and_then(Value::as_str) == Some("drill"))
            .expect("expected shallow blind bore drill after stub face-off");
        assert!(
            retract_idx < drill_idx,
            "sacrificial stub face-off (retract at {retract_idx}) must run before shallow bore drill ({drill_idx})"
        );
    }
}
