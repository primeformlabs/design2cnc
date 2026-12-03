//! 1:1 Rust port of `backend/app/services/milling_hole_finishing_plan.py` (178 lines, 4 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! w2 notes: a `MachiningPlanOperation` is its `to_dict()` value (`milling_contour_plan::plan_op`). Python first tries
//! the Rust bridge (`_rust_milling_math().bind_hole_geometry` / `.apply_hole_finishing`) and falls back to the Python
//! code; this port is the Python code (the port replaces the bridge). // py-suspect-ok
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_contour_plan::{dim_center, get_or, in_set, plan_op};
use crate::shared::prelude::*;

/// `tolerance_capability.MILLING` (`models.tolerance_capability.TOLERANCE_PROCESSES[3]`).
const MILLING: &str = "cnc_milling";

fn feature_snapshot(feature: &Value) -> ScResult<Value> {
    Ok(crate::feature_tolerance_binding::feature_snapshot(feature))
}
fn active_answers(config: &Value, block: &Value) -> ScResult<Value> {
    Ok(Value::Object(crate::feature_tolerances::active_answers(config, block)))
}
fn block_for_node(geometry: &Value, node_id: &str) -> ScResult<Value> {
    crate::feature_tolerances::block_for_node(geometry, node_id)
}
fn features_by_id(block: &Value) -> ScResult<Value> {
    Ok(Value::Object(crate::feature_tolerances::features_by_id(block)))
}
fn size_after_coating(entry: &Value) -> ScResult<Value> {
    Ok(Value::Bool(crate::feature_tolerances::size_after_coating(entry)))
}
fn _all_holes(geometry: &Value) -> ScResult<Vec<Value>> {
    Ok(crate::machining_plan::_all_holes(geometry))
}
fn _hole_key(hole: &Value, index: i64) -> ScResult<String> {
    Ok(crate::machining_plan::_hole_key(hole, index as usize))
}

/// `value.get(key)` where Python raises AttributeError when `value` is no dict.
fn dict_get<'a>(value: &'a Value, key: &str) -> ScResult<&'a Value> {
    if is_dict(value) {
        Ok(get(value, key))
    } else {
        Err(ScError::AttributeError(format!("'{}' object has no attribute 'get'", py_type_name(value))))
    }
}

fn py_type_name(value: &Value) -> &'static str {
    match value {
        Value::Null => "NoneType",
        Value::Bool(_) => "bool",
        Value::Number(n) if n.is_f64() => "float",
        Value::Number(_) => "int",
        Value::String(_) => "str",
        Value::Array(_) => "list",
        Value::Object(_) => "dict",
    }
}

/// `x or {}`.
fn or_empty(value: &Value) -> Value {
    if truthy(value) {
        value.clone()
    } else {
        json!({})
    }
}

/// The items of `for item in value` (a list, the characters of a str, the keys of a dict), else TypeError.
fn py_iter(value: &Value) -> ScResult<Vec<Value>> {
    match value {
        Value::Array(items) => Ok(items.clone()),
        Value::String(text) => Ok(text.chars().map(|c| json!(c.to_string())).collect()),
        Value::Object(map) => Ok(map.keys().map(|k| json!(k)).collect()),
        other => Err(ScError::type_error(format!("'{}' object is not iterable", py_type_name(other)))),
    }
}

// py: backend/app/services/milling_hole_finishing_plan.py::_number @ 60b6b6278884
pub fn _number(value: &Value, name: &str, positive: bool) -> ScResult<f64> {
    let ok = is_number_not_bool(value) && {
        let x = py_float(value)?;
        x.is_finite() && !(positive && x <= 0.0)
    };
    if !ok {
        return Err(ScError::value_error(format!("Hole finishing requires a finite recorded {name}.")));
    }
    py_float(value)
}

// py: backend/app/services/milling_hole_finishing_plan.py::_vector @ 9f5896558255
pub fn _vector(value: &Value, name: &str) -> ScResult<Vec<f64>> {
    if !is_list(value) || as_list(value).len() != 3 {
        return Err(ScError::value_error(format!("Hole finishing requires a recorded three-dimensional {name}.")));
    }
    as_list(value).iter().map(|item| _number(item, name, false)).collect()
}

// py: backend/app/services/milling_hole_finishing_plan.py::_geometry @ cd712d850a2c
pub fn _geometry(feature: &Value, holes: &[Value], dims: &Value) -> ScResult<(Value, String)> {
    let nominal = or_empty(dict_get(feature, "nominal")?);
    let signature = or_empty(dict_get(feature, "signature")?);
    let diameter = _number(dict_get(&nominal, "diameter_mm")?, "diameter", true)?;
    let fallback = dict_get(&signature, "axis_point")?.clone();
    let point = _vector(&get_or(&signature, "centroid", fallback), "hole position")?;
    let axis = _vector(dict_get(&signature, "axis_direction")?, "hole axis")?;
    let axial = axis.iter().position(|item| (item.abs() - 1.0).abs() < 1e-8);
    let axial = match axial {
        Some(axial) if !axis.iter().enumerate().any(|(index, item)| index != axial && item.abs() > 1e-8) => axial,
        _ => {
            return Err(ScError::value_error(
                "The finishing hole requires a cardinal axis. An inclined hole needs another setup and cutter model.",
            ))
        }
    };
    let transverse: Vec<usize> = (0..3).filter(|index| *index != axial).collect();
    let mut candidates: Vec<Value> = Vec::new();
    for hole in holes {
        if !is_dict(hole) {
            continue;
        }
        let attempt: ScResult<bool> = (|| {
            let centre_of = or_empty(get(hole, "center"));
            let mut center = Vec::new();
            for key in ["x", "y", "z"] {
                center.push(_number(dict_get(&centre_of, key)?, "source hole position", false)?);
            }
            let axis_of = or_empty(get(hole, "axis"));
            let mut direction = Vec::new();
            for key in ["x", "y", "z"] {
                direction.push(_number(dict_get(&axis_of, key)?, "source hole axis", false)?);
            }
            Ok((_number(get(hole, "diameter"), "source diameter", false)? - diameter).abs() <= 1e-5
                && (direction[axial].abs() - 1.0).abs() <= 1e-8
                && transverse
                    .iter()
                    .all(|index| direction[*index].abs() <= 1e-8 && (center[*index] - point[*index]).abs() <= 1e-5))
        })();
        match attempt {
            Ok(true) => candidates.push(hole.clone()),
            Ok(false) => {}
            Err(error) if error.is_value_error() => continue,
            Err(error) => return Err(error),
        }
    }
    let feature_text = py_str(dict_get(feature, "id")?);
    let identified: Vec<Value> = candidates
        .iter()
        .filter(|hole| {
            let id = or(or(get(hole, "id"), get(hole, "face_id")), &Value::Null);
            let text = if truthy(id) { py_str(id) } else { String::new() };
            text == feature_text
        })
        .cloned()
        .collect();
    if identified.len() == 1 {
        candidates = identified;
    } else {
        let face_ids = dict_get(feature, "face_ids")?;
        let faces: IndexSet<String> =
            if truthy(face_ids) { py_iter(face_ids)?.iter().map(py_str).collect() } else { IndexSet::new() };
        let bound: Vec<Value> =
            candidates.iter().filter(|hole| faces.contains(&py_str(get(hole, "face_id")))).cloned().collect();
        if bound.len() == 1 {
            candidates = bound;
        }
    }
    if candidates.len() != 1 {
        return Err(ScError::value_error(
            "The finishing feature does not bind to one source hole by identity, diameter, position, and axis.",
        ));
    }
    let hole = candidates[0].clone();
    let kind_value = dict_get(feature, "kind")?;
    let kind = if truthy(kind_value) { py_str(kind_value) } else { String::new() };
    let through = if kind == "hole_through" {
        json!(true)
    } else if kind == "hole_blind" {
        json!(false)
    } else {
        get(&hole, "through").clone()
    };
    let through = match through {
        Value::Bool(b) => b,
        _ => return Err(ScError::value_error("The finishing hole has no explicit through or blind geometry.")),
    };
    let letters = ["X", "Y", "Z"];
    let axes = ["x", "y", "z"];
    let mut face = json!(format!("{}{}", if axis[axial] > 0.0 { ">" } else { "<" }, letters[axial]));
    let depth = if through { json!(0) } else { num_f(_number(dict_get(&nominal, "depth_mm")?, "blind depth", true)?) };
    let mut entry: Option<f64> = None;
    if !through {
        face = or(get(&signature, "face_selector"), get(&hole, "face_selector")).clone();
        let wrong_axis = match &face {
            Value::String(text) => !text.ends_with(letters[axial]),
            _ => true,
        };
        if !in_set(&face, &[">X", "<X", ">Y", "<Y", ">Z", "<Z"])? || wrong_axis {
            return Err(ScError::value_error(
                "Blind hole finishing requires a recorded access face. The cylinder axis does not prove its entry side.",
            ));
        }
        let entry_point = _vector(get(&signature, "entry_point"), "blind hole entry point")?;
        if transverse.iter().any(|index| (entry_point[*index] - point[*index]).abs() > 1e-5) {
            return Err(ScError::value_error("The recorded blind hole entry point does not lie on its axis."));
        }
        let sign = if py_str(&face).starts_with('>') { 1.0 } else { -1.0 };
        entry = Some((entry_point[axial] - dim_center(dims, axes[axial])?) * sign);
    }
    let mut params = JsonMap::new();
    params.insert("diameter".into(), num_f(diameter));
    params.insert("depth".into(), depth);
    params.insert("through".into(), json!(through));
    params.insert("face_selector".into(), face);
    params.insert("cx".into(), num_f(point[transverse[0]] - dim_center(dims, axes[transverse[0]])?));
    params.insert("cy".into(), num_f(point[transverse[1]] - dim_center(dims, axes[transverse[1]])?));
    if let Some(entry) = entry {
        params.insert("entry_plane_mm".into(), num_f(entry));
    }
    let position = holes.iter().position(|item| py_eq(item, &hole)).unwrap_or(0);
    Ok((Value::Object(params), _hole_key(&hole, position as i64 + 1)?))
}

// py: backend/app/services/milling_hole_finishing_plan.py::apply_hole_finishing @ 9978c3c8a1f1
pub fn apply_hole_finishing(
    operations: &[Value],
    geometry: &Value,
    config: &Value,
    dims: &Value,
    node_id: Option<&str>,
) -> ScResult<Vec<Value>> {
    let block = block_for_node(geometry, node_id.filter(|n| !n.is_empty()).unwrap_or("__body__"))?;
    let features = features_by_id(&block)?;
    let mut finish: Vec<Value> = Vec::new();
    let mut replaced: IndexSet<String> = IndexSet::new();
    let answers = active_answers(config, &block)?;
    let mut items: Vec<(String, Value)> =
        as_dict(&answers).map(|m| m.iter().map(|(k, v)| (k.clone(), v.clone())).collect()).unwrap_or_default();
    items.sort_by(|a, b| a.0.cmp(&b.0));
    for (index0, (question_id, entry)) in items.iter().enumerate() {
        let index = index0 + 1;
        let capability = or_empty(dict_get(entry, "capability")?);
        if !is_dict(&capability) {
            continue;
        }
        let method = get(&capability, "method").clone();
        let process = or(get(&capability, "extra_process"), get(&capability, "process"));
        if get(entry, "aspect") != &json!("diameter") || !in_set(&method, &["ream", "fine_bore"])? || process != &json!(MILLING) {
            continue;
        }
        let feature_value = get(entry, "feature_id");
        let feature_id = if truthy(feature_value) { py_str(feature_value) } else { String::new() };
        let feature = get_or(&features, &feature_id, json!({}));
        let mut params = JsonMap::new();
        let mut source_id: Option<String> = None;
        let mut reason: Option<String> = None;
        let attempt: ScResult<()> = (|| {
            if !in_set(get(&capability, "status"), &["supported", "extra_operation"])? {
                return Err(ScError::value_error(
                    "The hole finishing capability does not permit a supported local operation.",
                ));
            }
            let (found, source) = _geometry(&feature, &_all_holes(geometry)?, dims)?;
            params = as_dict(&found).cloned().unwrap_or_default();
            source_id = Some(source);
            let snapshot = feature_snapshot(&feature)?;
            let key = as_dict(&snapshot)
                .and_then(|m| m.get("signature_key"))
                .ok_or_else(|| ScError::key_error("'signature_key'"))?;
            if !py_eq(get(entry, "signature_key"), key) {
                return Err(ScError::value_error(
                    "The finishing answer no longer binds to the current hole geometry. Confirm the feature requirement again.",
                ));
            }
            if truthy(&size_after_coating(entry)?) {
                return Err(ScError::value_error(
                    "This hole must finish after coating. Assign its operation to a later Milling occurrence before generating its result.",
                ));
            }
            if method == json!("fine_bore") {
                return Err(ScError::value_error(
                    "Fine boring requires a qualified boring head and cutter model. Circular Milling does not prove this required fit.",
                ));
            }
            Ok(())
        })();
        match attempt {
            Ok(()) => {}
            Err(error) if error.is_value_error() => reason = Some(error.message().to_string()),
            Err(ScError::TypeError(_)) | Err(ScError::AttributeError(_)) => {
                reason = Some("The finishing feature has invalid geometry or capability data.".into())
            }
            Err(error) => return Err(error),
        }
        if let Some(source) = source_id.as_ref().filter(|s| !s.is_empty()) {
            replaced.insert(source.clone());
        }
        let mut requirement = JsonMap::new();
        requirement.insert("question_id".into(), json!(question_id));
        requirement.insert("feature_id".into(), json!(feature_id));
        requirement.insert("method".into(), method.clone());
        requirement.insert("spec".into(), get(entry, "spec").clone());
        requirement.insert("required".into(), get(&capability, "required").clone());
        requirement.insert("tolerance_verified".into(), json!(false));
        params.insert("tolerance_requirement".into(), Value::Object(requirement));
        let spec = or_empty(get(entry, "spec"));
        let fit_default = json!("the requested tolerance");
        let fit = py_str(or(or(dict_get(&spec, "fit")?, get(&capability, "required")), &fit_default));
        let diameter = params.get("diameter").cloned().unwrap_or(Value::Null);
        let target = if truthy(&diameter) {
            format!("D{} mm hole", sc_py::py_format("g", py_float(&diameter)?)?)
        } else {
            feature_id.clone()
        };
        let ream = method == json!("ream");
        let mut feature_ids: Vec<Value> = vec![json!(feature_id)];
        if let Some(source) = source_id.as_ref().filter(|s| !s.is_empty()) {
            if *source != feature_id {
                feature_ids.push(json!(source));
            }
        }
        let failed = reason.as_ref().is_some_and(|r| !r.is_empty());
        finish.push(plan_op(
            format!("op29_hole_finish_{index:04}"),
            29,
            if ream { "ream_hole" } else { "fine_bore" },
            format!("{} {target} to {fit}", if ream { "Ream" } else { "Fine-bore" }),
            format!(
                "Finish the recorded hole to {fit}. The tool, finishing allowance, inspection method, and requested tolerance require qualification."
            ),
            Value::Object(params),
            feature_ids,
            if failed { "unavailable" } else { "ready" },
            "exact".into(),
            "approximate",
            "bound_feature_tolerance".into(),
            reason,
            "not_verified",
        ));
    }
    let mut retained = Vec::new();
    for original in operations {
        let mut operation = original.clone();
        let operation_type = py_str(get(&operation, "operation_type"));
        if ["drill", "side_drill", "mill_cross_hole"].contains(&operation_type.as_str()) {
            let holes = get(get(&operation, "params"), "holes").clone();
            if is_list(&holes) {
                let mut kept = Vec::new();
                for hole in as_list(&holes) {
                    if !replaced.contains(&py_str(dict_get(hole, "id")?)) {
                        kept.push(hole.clone());
                    }
                }
                let count = kept.len();
                let map = operation.as_object_mut().unwrap();
                map.get_mut("params").and_then(|p| p.as_object_mut()).map(|p| p.insert("holes".into(), Value::Array(kept)));
                if count == 0 {
                    continue;
                }
                let ids: Vec<Value> = as_list(map.get("feature_ids").unwrap_or(&Value::Null))
                    .iter()
                    .filter(|key| !replaced.contains(&py_str(key)))
                    .cloned()
                    .collect();
                map.insert("feature_ids".into(), Value::Array(ids));
                if count != as_list(&holes).len() {
                    let plural = if count != 1 { "s" } else { "" };
                    map.insert("label".into(), json!(format!("Drill {count} remaining source hole{plural}")));
                    map.insert(
                        "description".into(),
                        json!("Drill the remaining source holes. Toleranced holes use their separate finishing operations."),
                    );
                }
            }
        }
        if operation_type.starts_with("side_bore")
            && as_list(get(&operation, "feature_ids")).iter().any(|key| replaced.contains(&py_str(key)))
        {
            continue;
        }
        retained.push(operation);
    }
    retained.extend(finish);
    Ok(retained)
}
