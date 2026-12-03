//! 1:1 Rust port of `backend/app/services/milling_surface_plan.py` (112 lines, 2 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! w2 notes: a `MachiningPlanOperation` is its `to_dict()` value (`milling_contour_plan::plan_op`). A Python
//! ValueError raised after a partial update keeps the params made before it, as in Python.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_contour_plan::{dim_center, get_or, in_set, plan_op};
use crate::shared::prelude::*;

fn face_axes(selector: &Value) -> ScResult<(String, String, String, i64)> {
    crate::milling_setup_frame::face_axes(&py_str(selector))
}

fn profile_coordinates(point: &IndexMap<String, f64>, selector: &Value) -> ScResult<(f64, f64, f64)> {
    crate::milling_setup_frame::profile_coordinates(point, &py_str(selector))
}

// py: backend/app/services/milling_surface_plan.py::_finite @ 196a2bcf7942
pub fn _finite(value: &Value, name: &str, positive: bool) -> ScResult<f64> {
    let ok = is_number_not_bool(value) && {
        let x = py_float(value)?;
        x.is_finite() && !(positive && x <= 0.0)
    };
    if !ok {
        let extra = if positive { "positive and " } else { "" };
        return Err(ScError::value_error(format!("The surface {name} must be {extra}finite.")));
    }
    py_float(value)
}

// py: backend/app/services/milling_surface_plan.py::milling_surface_operations @ 84d4c181f4e9
pub fn milling_surface_operations(features: &Value, dims: &Value) -> ScResult<Vec<Value>> {
    let mut operations = Vec::new();
    let features: Vec<Value> = if is_list(features) {
        as_list(features).to_vec()
    } else if !features.is_null() {
        vec![json!({})]
    } else {
        vec![]
    };
    let total = features.len();
    for (index0, original) in features.iter().enumerate() {
        let index = index0 + 1;
        let mut reasons: Vec<String> = Vec::new();
        let mut params = JsonMap::new();
        let feature = if is_dict(original) { original.clone() } else { json!({}) };
        let kind: Option<String> = match get(&feature, "type") {
            Value::String(text) => Some(text.clone()),
            _ => None,
        };
        let feature_id = {
            let id = get(&feature, "id");
            if truthy(id) {
                py_str(id)
            } else {
                format!("surface-{index}")
            }
        };
        let is_loft = kind.as_deref() == Some("loft");
        let attempt: ScResult<()> = (|| {
            if truthy(get(&feature, "unavailable_reason")) {
                return Err(ScError::value_error(py_str(get(&feature, "unavailable_reason"))));
            }
            let extents: &[&str] = if is_loft { &["whole_top", "whole_face"] } else { &["whole_top"] };
            if get(&feature, "schema_version") != &json!("milling_surface/v1") || !in_set(get(&feature, "extent"), extents)? {
                return Err(ScError::value_error(
                    "The surface requires explicit geometry and its complete machining region.",
                ));
            }
            let frame = get(&feature, "coordinate_system");
            if !in_set(frame, &["cad_mm", "part_centered_mm"])? {
                return Err(ScError::value_error(
                    "The surface datum is missing. Supply CAD or centered part coordinates in millimetres.",
                ));
            }
            let selector = get(&feature, "face_selector").clone();
            if !is_loft && selector != json!(">Z") {
                return Err(ScError::value_error(
                    "The current surface simulation requires the positive Z setup. This setup needs engineering review.",
                ));
            }
            face_axes(&selector)?;
            if selector != json!(">Z") && get(&feature, "extent") != &json!("whole_face") {
                return Err(ScError::value_error("The side or bottom loft requires its complete machining face region."));
            }
            // This is a preview sampling input. It does not grant a part tolerance.
            let tolerance = _finite(&get_or(&feature, "tolerance_mm", json!(0.1)), "tolerance", true)?;
            params = JsonMap::new();
            params.insert("tolerance_mm".into(), num_f(tolerance));
            params.insert("face_selector".into(), selector.clone());
            let cad = frame == &json!("cad_mm");
            let mut shift: IndexMap<String, f64> = IndexMap::new();
            for axis in ["x", "y", "z"] {
                shift.insert(axis.into(), if cad { dim_center(dims, axis)? } else { 0.0 });
            }
            match kind.as_deref() {
                Some("plane") => {
                    let height = _finite(get(&feature, "height_mm"), "height", false)? - shift["z"];
                    params.insert("height_mm".into(), num_f(height));
                }
                Some("dome") => {
                    let radius = _finite(get(&feature, "radius_mm"), "base radius", true)?;
                    let height = _finite(get(&feature, "height_mm"), "dome height", true)?;
                    let apex = _finite(get(&feature, "apex_z_mm"), "apex height", false)? - shift["z"];
                    let cx = _finite(get(&feature, "cx_mm"), "X position", false)? - shift["x"];
                    let cy = _finite(get(&feature, "cy_mm"), "Y position", false)? - shift["y"];
                    params.insert("radius".into(), num_f(radius));
                    params.insert("height".into(), num_f(height));
                    params.insert("apex_z_mm".into(), num_f(apex));
                    params.insert("cx".into(), num_f(cx));
                    params.insert("cy".into(), num_f(cy));
                }
                Some("loft") => {
                    let profiles = get(&feature, "profiles");
                    if !is_list(profiles) || !(2 <= as_list(profiles).len() && as_list(profiles).len() <= 50) {
                        return Err(ScError::value_error(
                            "The loft requires 2–50 explicit section profiles with Z positions.",
                        ));
                    }
                    let mut sections: Vec<JsonMap<String, Value>> = Vec::new();
                    for item in as_list(profiles) {
                        let item_type = get(item, "type");
                        let typed = matches!(item_type, Value::String(t) if t == "circle" || t == "rectangle");
                        if !is_dict(item) || !typed {
                            return Err(ScError::value_error(
                                "The loft requires circle or rectangle sections. Other sections need another machining plan.",
                            ));
                        }
                        let item_type = py_str(item_type);
                        let keys: &[&str] = if item_type == "circle" { &["diameter"] } else { &["length", "width"] };
                        let map = as_dict(item).unwrap();
                        let spatial_center = map.contains_key("center_mm");
                        let mut allowed: Vec<String> = vec!["type".into()];
                        allowed.extend(keys.iter().map(|key| format!("{key}_mm")));
                        if spatial_center {
                            allowed.push("center_mm".into());
                        } else {
                            allowed.extend(["z_mm", "cx_mm", "cy_mm"].iter().map(|s| s.to_string()));
                        }
                        if map.keys().any(|key| !allowed.contains(key)) {
                            return Err(ScError::value_error(
                                "The loft section has unsupported geometry fields. Supply explicit axis-aligned dimensions and coordinates.",
                            ));
                        }
                        let (cx, cy, z) = if spatial_center {
                            let center = &map["center_mm"];
                            let exact = as_dict(center).is_some_and(|c| {
                                c.len() == 3 && ["x", "y", "z"].iter().all(|axis| c.contains_key(*axis))
                            });
                            if !exact {
                                return Err(ScError::value_error(
                                    "The loft section requires an explicit three-dimensional center in millimetres.",
                                ));
                            }
                            let mut point: IndexMap<String, f64> = IndexMap::new();
                            for axis in ["x", "y", "z"] {
                                let value = _finite(get(center, axis), &format!("section {}", axis.to_uppercase()), false)?;
                                point.insert(axis.into(), value - shift[axis]);
                            }
                            profile_coordinates(&point, &selector)?
                        } else {
                            if selector != json!(">Z") {
                                return Err(ScError::value_error(
                                    "The side or bottom loft requires explicit three-dimensional section centers.",
                                ));
                            }
                            let cx = _finite(get(item, "cx_mm"), "section X", false)? - shift["x"];
                            let cy = _finite(get(item, "cy_mm"), "section Y", false)? - shift["y"];
                            let z = _finite(get(item, "z_mm"), "section Z", false)? - shift["z"];
                            (cx, cy, z)
                        };
                        let mut section = JsonMap::new();
                        section.insert("type".into(), json!(item_type));
                        section.insert("z_mm".into(), num_f(z));
                        section.insert("cx".into(), num_f(cx));
                        section.insert("cy".into(), num_f(cy));
                        let mut sizes = Vec::new();
                        for key in keys {
                            sizes.push((key.to_string(), _finite(get(item, &format!("{key}_mm")), &format!("section {key}"), true)?));
                        }
                        for (key, value) in sizes {
                            section.insert(key, num_f(value));
                        }
                        sections.push(section);
                    }
                    let f = |s: &JsonMap<String, Value>, key: &str| s.get(key).and_then(|v| v.as_f64()).unwrap_or(f64::NAN);
                    for pair in sections.windows(2) {
                        let (low, high) = (&pair[0], &pair[1]);
                        let keys: &[&str] = if low["type"] == json!("circle") { &["diameter"] } else { &["length", "width"] };
                        if f(high, "z_mm") <= f(low, "z_mm") {
                            return Err(ScError::value_error("Loft section Z positions must increase from the base to the top."));
                        }
                        if high["type"] != low["type"] || f(high, "cx") != f(low, "cx") || f(high, "cy") != f(low, "cy") {
                            return Err(ScError::value_error("The current loft plan requires concentric sections of one type."));
                        }
                        // A rectangle after a circle has no "length" (KeyError in Python, after the type check above).
                        if keys.iter().any(|key| f(high, key) > f(low, key)) {
                            return Err(ScError::value_error(
                                "The loft has an overhang. The selected setup cutter cannot reach that wall.",
                            ));
                        }
                    }
                    let apex = sections.last().map(|s| s["z_mm"].clone()).unwrap_or(Value::Null);
                    let stepdown = _finite(&get_or(&feature, "stepdown_mm", json!(1)), "stepdown", true)?;
                    let chord = _finite(&get_or(&feature, "chord_error_mm", json!(0.01)), "chord error", true)?;
                    params.insert("profiles".into(), Value::Array(sections.into_iter().map(Value::Object).collect()));
                    params.insert("apex_plane_mm".into(), apex.clone());
                    params.insert("stepdown".into(), num_f(stepdown));
                    params.insert("chord_error".into(), num_f(chord));
                    if selector == json!(">Z") {
                        params.insert("apex_z_mm".into(), apex);
                    }
                    let finishing = get_or(&feature, "finish_walls", json!(true));
                    if !finishing.is_boolean() {
                        return Err(ScError::value_error("The loft wall-finishing selection must be true or false."));
                    }
                    params.insert("finish_walls".into(), finishing);
                }
                _ => {
                    return Err(ScError::value_error(
                        "The surface type has no available material-removal simulation. Engineering review is required.",
                    ))
                }
            }
            if total != 1 {
                return Err(ScError::value_error(
                    "Multiple surfaces require separate machining regions. The current whole-top simulation needs engineering review.",
                ));
            }
            Ok(())
        })();
        match attempt {
            Ok(()) => {}
            Err(error) if error.is_value_error() => reasons.push(error.message().to_string()),
            Err(error) => return Err(error),
        }
        if is_dict(get(&feature, "axis_reference")) {
            // The route plan reads it: a surface on the turning axis is turned, not milled (machining_route_plan).
            params.insert("axis_reference".into(), get(&feature, "axis_reference").clone());
        }
        let (operation_type, label) = match kind.as_deref() {
            Some("plane") => ("surface_mill", "Mill plane surface"),
            Some("dome") => ("dome_mill", "Mill dome surface"),
            Some("loft") => ("loft_mill", "Mill ruled loft"),
            _ => ("surface_unavailable", "Review surface machining"),
        };
        let confidence = get(&feature, "confidence");
        let source = get(&feature, "source");
        let note = reasons.join(" ");
        operations.push(plan_op(
            format!("op22_surface_{index:02}"),
            22 + index as i64,
            operation_type,
            label.into(),
            "Review the cutter passes and the material after each pass.".into(),
            Value::Object(params),
            vec![json!(feature_id)],
            if reasons.is_empty() { "ready" } else { "unavailable" },
            if truthy(confidence) { py_str(confidence) } else { "inferred".into() },
            "approximate",
            if truthy(source) { py_str(source) } else { "explicit_surface_parameters".into() },
            if note.is_empty() { None } else { Some(note) },
            "not_verified",
        ));
    }
    Ok(operations)
}
