//! 1:1 Rust port of `backend/app/services/milling_slot_plan.py` (47 lines, 1 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! w2 notes: a `MachiningPlanOperation` is its `to_dict()` value (`milling_contour_plan::plan_op`).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_contour_plan::{_number, get_or, milling_contour_operations, plan_op, value_or_key_error};
use crate::shared::prelude::*;

// py: backend/app/services/milling_slot_plan.py::milling_slot_operations @ 8014bc9e7c48
pub fn milling_slot_operations(features: &Value, dims: &Value) -> ScResult<Vec<Value>> {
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
            if get(&feature, "schema_version") != &json!("milling_slot/v1") {
                return Err(ScError::value_error(
                    "The slot requires the milling_slot/v1 schema and an explicit obround profile.",
                ));
            }
            let profile = get(&feature, "profile");
            if !is_dict(profile) || get(profile, "type") != &json!("slot") {
                return Err(ScError::value_error(
                    "The slot requires an explicit obround profile. A bounding box cannot prove rounded slot ends.",
                ));
            }
            let length = _number(get(profile, "length"), "length", true)?;
            let width = _number(get(profile, "width"), "width", true)?;
            if length < width {
                return Err(ScError::value_error("The slot length must be at least equal to its width."));
            }
            for key in ["cx", "cy"] {
                _number(get(profile, key), &format!("{key} position"), false)?;
            }
            let through = get_or(&feature, "through", json!(false));
            if !through.is_boolean() {
                return Err(ScError::value_error("The slot through setting must be true or false."));
            }
            let mut copy = as_dict(&feature).cloned().unwrap_or_default();
            copy.insert("schema_version".into(), json!("milling_contour/v1"));
            copy.insert("side".into(), json!("inside"));
            copy.insert("finish_allowance_mm".into(), get_or(&feature, "finish_allowance_mm", json!(0)));
            let mapped = milling_contour_operations(&json!([Value::Object(copy)]), dims)?.remove(0);
            if get(&mapped, "status") != &json!("ready") {
                let note = get(&mapped, "coverage_note");
                return Err(ScError::value_error(if note.is_null() { "None".to_string() } else { py_str(note) }));
            }
            let mut out = as_dict(get(&mapped, "params")).cloned().unwrap_or_default();
            out.insert("through".into(), through);
            out.shift_remove("side").ok_or_else(|| ScError::key_error("'side'"))?;
            Ok(Value::Object(out))
        })();
        match attempt {
            Ok(found) => params = found,
            Err(error) if value_or_key_error(&error) => reason = Some(error.message().replace("contour", "slot")),
            Err(error) => return Err(error),
        }
        let id = get(&feature, "id");
        let confidence = get(&feature, "confidence");
        let failed = reason.as_ref().is_some_and(|r| !r.is_empty());
        operations.push(plan_op(
            format!("op19_slot_{index:04}"),
            19,
            "slot_mill",
            format!("Mill slot {index}"),
            "Review the selected cutter, retained slot passes, and remaining material.".into(),
            params,
            vec![json!(if truthy(id) { py_str(id) } else { format!("milling_slots-{index}") })],
            if failed { "unavailable" } else { "ready" },
            if truthy(confidence) { py_str(confidence) } else { "inferred".into() },
            "approximate",
            "explicit_slot_parameters".into(),
            reason,
            "not_verified",
        ));
    }
    Ok(operations)
}
