//! B1 partial 1:1 Rust port of `backend/app/services/production_operation_classification.py`: only the functions
//! that the milling engine calls (`is_milling_execution_operation` and its helpers). Keep the Python function names
//! and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! `operation`: the `ProductionOperation` row as its column dict (`readiness`, `operation_type`).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;

/// `_LATHE_WORK_CENTERS`
pub const _LATHE_WORK_CENTERS: &[&str] = &["cnc_lathe", "lathe", "cnc_turning", "turning"];
/// `_MILLING_WORK_CENTERS`
pub const _MILLING_WORK_CENTERS: &[&str] = &["cnc_mill", "cnc_milling", "milling", "vmc"];
/// `_MILLING_EXECUTION_CODES`
pub const _MILLING_EXECUTION_CODES: &[&str] =
    &["cnc_milling", "milling", "vmc", "cnc_machine_setup", "cnc_roughing", "cnc_finishing_pass"];

// py: backend/app/services/production_operation_classification.py::_readiness @ bec1b15c724a
pub fn _readiness(operation: &Value) -> Value {
    // py-suspect-ok
    let raw = get(operation, "readiness");
    if is_dict(raw) { raw.clone() } else { json!({}) }
}

// py: backend/app/services/production_operation_classification.py::_normalize_token @ feb828eb4dfa
pub fn _normalize_token(value: &Value) -> String {
    // py-suspect-ok
    let text = if truthy(value) { py_str(value) } else { String::new() };
    text.trim().to_lowercase().replace(' ', "_").replace('-', "_")
}

// py: backend/app/services/production_operation_classification.py::_operation_code @ d415664007c1
pub fn _operation_code(operation: &Value) -> String {
    // py-suspect-ok
    let readiness = _readiness(operation);
    let code = get(&readiness, "operation_code");
    _normalize_token(if truthy(code) { code } else { get(operation, "operation_type") })
}

// py: backend/app/services/production_operation_classification.py::_work_center @ c372ed7b6983
pub fn _work_center(operation: &Value) -> String {
    // py-suspect-ok
    _normalize_token(get(&_readiness(operation), "work_center_type"))
}

// py: backend/app/services/production_operation_classification.py::is_lathe_execution_operation @ 7b212d69d229
/// Identify physical lathe setup/machining, independently of route family.
pub fn is_lathe_execution_operation(operation: &Value) -> bool {
    let (code, work_center) = (_operation_code(operation), _work_center(operation));
    // Support codes remain support steps even with an incorrect lathe role.
    if ["turning_cut_blank", "material_preparation", "packing_shipping"].contains(&code.as_str())
        || [
            "review", "stock_selection", "material_selection", "programming", "tooling_setup", "tooling_selection",
            "deburr", "cleaning", "inspection", "surface_finish", "surface_treatment", "packing", "shipping",
        ]
        .iter()
        .any(|token| code.contains(token))
    {
        return false;
    }
    // The quote route plan names the work centre by its process (process_planning: "cnc_turning"), as for milling.
    if !work_center.is_empty() && !_LATHE_WORK_CENTERS.contains(&work_center.as_str()) {
        return false;
    }
    if [
        "cnc_turning", "turning", "lathe", "turning_machine_setup", "turning_rough_turning", "turning_finish_turning",
        "turning_threading_grooving",
    ]
    .contains(&code.as_str())
    {
        return true;
    }
    _LATHE_WORK_CENTERS.contains(&work_center.as_str())
}

// py: backend/app/services/production_operation_classification.py::is_milling_execution_operation @ 70084ccf81f1
/// Identify the physical VMC setup and cutting of a milled part (the release program, #826).
pub fn is_milling_execution_operation(operation: &Value) -> bool {
    if is_lathe_execution_operation(operation) {
        return false;
    }
    let (code, work_center) = (_operation_code(operation), _work_center(operation));
    if [
        "review", "stock_selection", "stock_cutting", "material", "programming", "tooling_setup", "tooling_selection",
        "deburr", "cleaning", "inspection", "surface_finish", "packing", "shipping",
    ]
    .iter()
    .any(|token| code.contains(token))
    {
        return false;
    }
    if !work_center.is_empty() && !_MILLING_WORK_CENTERS.contains(&work_center.as_str()) {
        return false;
    }
    _MILLING_EXECUTION_CODES.contains(&code.as_str()) || _MILLING_WORK_CENTERS.contains(&work_center.as_str())
}
