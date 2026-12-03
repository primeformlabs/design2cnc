//! 1:1 Rust port of `backend/app/services/milling_contour_plan.py` (83 lines, 2 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! w2 notes: a `MachiningPlanOperation` is its `to_dict()` value (`plan_op`), until machining_plan has the struct
//! (requests-w2). The small helpers `get_or`, `in_set` and `dim_center` are shared by the plan modules of w2.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;

/// `MachiningPlanOperation(...).to_dict()` with every field (no sub_operations).
pub fn plan_op(
    id: String,
    sequence: i64,
    operation_type: &str,
    label: String,
    description: String,
    params: Value,
    feature_ids: Vec<Value>,
    status: &str,
    confidence: String,
    preview_mode: &str,
    geometry_source: String,
    coverage_note: Option<String>,
    validation_status: &str,
) -> Value {
    let mut payload = JsonMap::new();
    payload.insert("id".into(), Value::String(id));
    payload.insert("sequence".into(), num_i(sequence));
    payload.insert("route_step_id".into(), json!("cnc_milling_route_summary"));
    payload.insert("label".into(), Value::String(label));
    payload.insert("description".into(), Value::String(description));
    payload.insert("operation_type".into(), json!(operation_type));
    payload.insert("status".into(), json!(status));
    payload.insert("confidence".into(), Value::String(confidence));
    payload.insert("preview_mode".into(), json!(preview_mode));
    payload.insert("geometry_source".into(), Value::String(geometry_source));
    payload.insert("can_affect_final_shape".into(), json!(true));
    payload.insert("validation_status".into(), json!(validation_status));
    payload.insert("feature_ids".into(), Value::Array(feature_ids));
    payload.insert("params".into(), params);
    if let Some(note) = coverage_note.filter(|note| !note.is_empty()) {
        payload.insert("coverage_note".into(), Value::String(note));
    }
    Value::Object(payload)
}

/// `d.get(key, default)` of a dict: the default only when the key is missing.
pub fn get_or(d: &Value, key: &str, default: Value) -> Value {
    match as_dict(d).and_then(|m| m.get(key)) {
        Some(value) => value.clone(),
        None => default,
    }
}

/// `value in {..strings..}`: a list or a dict is unhashable (TypeError).
pub fn in_set(value: &Value, items: &[&str]) -> ScResult<bool> {
    match value {
        Value::Array(_) => Err(ScError::type_error("unhashable type: 'list'")),
        Value::Object(_) => Err(ScError::type_error("unhashable type: 'dict'")),
        Value::String(text) => Ok(items.contains(&text.as_str())),
        _ => Ok(false),
    }
}

/// `dims[f"{axis}_center"]` as a float (KeyError when missing).
pub fn dim_center(dims: &Value, axis: &str) -> ScResult<f64> {
    let key = format!("{axis}_center");
    match as_dict(dims).and_then(|m| m.get(&key)) {
        Some(value) => py_float(value),
        None => Err(ScError::key_error(format!("'{key}'"))),
    }
}

/// `isinstance(error, (ValueError, KeyError))`.
pub fn value_or_key_error(error: &ScError) -> bool {
    error.is_value_error() || matches!(error, ScError::KeyError(_))
}

// py: backend/app/services/milling_contour_plan.py::_number @ a96e863dfabb
pub fn _number(value: &Value, name: &str, positive: bool) -> ScResult<f64> {
    let ok = is_number_not_bool(value) && {
        let x = py_float(value)?;
        x.is_finite() && !(positive && x <= 0.0)
    };
    if !ok {
        let extra = if positive { "positive and " } else { "" };
        return Err(ScError::value_error(format!("The contour {name} must be {extra}finite.")));
    }
    py_float(value)
}

// py: backend/app/services/milling_contour_plan.py::milling_contour_operations @ ddec0435d0b1
pub fn milling_contour_operations(features: &Value, dims: &Value) -> ScResult<Vec<Value>> {
    if features.is_null() {
        return Ok(vec![]);
    }
    let features: Vec<Value> = if is_list(features) { as_list(features).to_vec() } else { vec![json!({})] };
    let mut operations = Vec::new();
    for (index0, original) in features.iter().enumerate() {
        let index = index0 + 1;
        let feature = if is_dict(original) { original.clone() } else { json!({}) };
        let mut params = json!({});
        let mut reason: Option<String> = None;
        let attempt: ScResult<Value> = (|| {
            if get(&feature, "schema_version") != &json!("milling_contour/v1") {
                return Err(ScError::value_error(
                    "The contour requires an explicit closed boundary and the milling_contour/v1 schema.",
                ));
            }
            let frame = get(&feature, "coordinate_system");
            if !in_set(frame, &["cad_mm", "part_centered_mm"])? {
                return Err(ScError::value_error(
                    "The contour datum is missing. Supply CAD or centered part coordinates in millimetres.",
                ));
            }
            let face = get(&feature, "face_selector");
            if !in_set(face, &[">X", "<X", ">Y", "<Y", ">Z", "<Z"])? {
                return Err(ScError::value_error("The contour requires one of the six cardinal setup faces."));
            }
            let face = py_str(face);
            let side = get(&feature, "side");
            if !in_set(side, &["inside", "outside"])? {
                return Err(ScError::value_error("The contour side must be inside or outside."));
            }
            let profile = get(&feature, "profile");
            if !is_dict(profile) {
                return Err(ScError::value_error("The contour profile boundary is missing."));
            }
            let profile = profile.clone();
            let kind = get(&profile, "type");
            if !in_set(kind, &["circle", "rectangle", "slot", "polygon"])? {
                return Err(ScError::value_error("The contour profile type has no available plan mapping."));
            }
            let kind = py_str(kind);
            let axes: [&str; 2] = if face.ends_with('X') {
                ["y", "z"]
            } else if face.ends_with('Y') {
                ["x", "z"]
            } else {
                ["x", "y"]
            };
            let cad = frame == &json!("cad_mm");
            let mut shift = [0.0; 2];
            for (k, axis) in axes.iter().enumerate() {
                shift[k] = if cad { dim_center(dims, axis)? } else { 0.0 };
            }
            let profile = if kind == "polygon" {
                let points = get(&profile, "points");
                if !is_list(points) || as_list(points).len() < 3 || as_list(points).len() > 2000 {
                    return Err(ScError::value_error("The contour requires a closed boundary with 3 to 2000 points."));
                }
                let mut mapped = Vec::new();
                for point in as_list(points) {
                    if !is_list(point) || as_list(point).len() != 2 {
                        return Err(ScError::value_error(
                            "The contour boundary requires two coordinates for each point.",
                        ));
                    }
                    let first = _number(&as_list(point)[0], "first profile coordinate", false)? - shift[0];
                    let second = _number(&as_list(point)[1], "second profile coordinate", false)? - shift[1];
                    mapped.push(json!([num_f(first), num_f(second)]));
                }
                json!({"type": "polygon", "points": mapped})
            } else {
                let cx = _number(&get_or(&profile, "cx", json!(0)), "first center coordinate", false)? - shift[0];
                let cy = _number(&get_or(&profile, "cy", json!(0)), "second center coordinate", false)? - shift[1];
                let mut out = JsonMap::new();
                out.insert("type".into(), json!(kind));
                out.insert("cx".into(), num_f(cx));
                out.insert("cy".into(), num_f(cy));
                let source = as_dict(&feature)
                    .and_then(|m| m.get("profile"))
                    .ok_or_else(|| ScError::key_error("'profile'"))?;
                if kind == "circle" {
                    out.insert("diameter".into(), num_f(_number(get(source, "diameter"), "profile diameter", true)?));
                } else {
                    for dimension in ["width", "length"] {
                        let value = _number(get(source, dimension), &format!("profile {dimension}"), true)?;
                        out.insert(dimension.into(), num_f(value));
                    }
                    out.insert("angle".into(), num_f(_number(&get_or(source, "angle", json!(0)), "profile rotation", false)?));
                    if kind == "rectangle" {
                        let radius = _number(&get_or(source, "corner_radius", json!(0)), "profile corner radius", false)?;
                        out.insert("corner_radius".into(), num_f(radius));
                    }
                }
                Value::Object(out)
            };
            let allowance = _number(&get_or(&feature, "finish_allowance_mm", json!(0.1)), "finish allowance", false)?;
            if allowance < 0.0 {
                return Err(ScError::value_error("The contour finish allowance must be non-negative."));
            }
            let depth = _number(get(&feature, "depth_mm"), "depth", true)?;
            let stepdown = _number(&get_or(&feature, "stepdown_mm", json!(1)), "stepdown", true)?;
            let chord = _number(&get_or(&feature, "chord_error_mm", json!(0.01)), "chord error", true)?;
            Ok(json!({"profile": profile, "side": side.clone(), "face_selector": face, "depth": num_f(depth),
                      "stepdown": num_f(stepdown), "finish_allowance": num_f(allowance), "chord_error": num_f(chord)}))
        })();
        match attempt {
            Ok(found) => params = found,
            Err(error) if value_or_key_error(&error) => reason = Some(error.message().to_string()),
            Err(error) => return Err(error),
        }
        let side = get(&feature, "side");
        let side_text = if truthy(side) { py_str(side) } else { "profile".to_string() };
        let id = get(&feature, "id");
        let confidence = get(&feature, "confidence");
        operations.push(plan_op(
            format!("op25_contour_{index:04}"),
            25,
            "profile_contour",
            format!("Mill {side_text} contour"),
            "Review the cutter channel, retained material, and each roughing and finishing pass.".into(),
            params,
            vec![json!(if truthy(id) { py_str(id) } else { format!("contour-{index}") })],
            if reason.as_ref().is_some_and(|r| !r.is_empty()) { "unavailable" } else { "ready" },
            if truthy(confidence) { py_str(confidence) } else { "inferred".into() },
            "approximate",
            "explicit_contour_parameters".into(),
            reason,
            "not_verified",
        ));
    }
    Ok(operations)
}
