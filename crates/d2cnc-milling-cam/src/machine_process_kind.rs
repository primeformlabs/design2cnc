//! 1:1 Rust port of `backend/app/services/lathe_machine_profile.py` (238 lines, 2 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;

// py: backend/app/services/lathe_machine_profile.py::_get @ 12dbba06ed14
/// `machine.get(key)` of a dict; Rust has no attribute objects, so a machine row is a dict.
pub fn _get<'a>(machine: &'a Value, key: &str) -> &'a Value {
    // py-suspect-ok
    get(machine, key)
}

// py: backend/app/services/lathe_machine_profile.py::cnc_machine_process @ a4fb5ff791f4
/// Physical type is authoritative; a conflicting configuration is unusable.
///
/// Custom/legacy types can identify their CNC process through the configuration.
/// Broad process_capabilities lists never make a lathe into a mill or vice versa.
pub fn cnc_machine_process(machine: &Value) -> Option<String> {
    let machine_type = _get(machine, "machine_type");
    let configuration = _get(machine, "process_configuration");
    let configured = if is_dict(configuration) { get(configuration, "process_type") } else { &NONE };
    let physical = match machine_type.as_str() {
        Some("cnc_lathe") => Some("cnc_turning"),
        Some("cnc_mill") => Some("cnc_milling"),
        _ => None,
    };
    if let Some(physical) = physical {
        return if configured.is_null() || configured.as_str() == Some(physical) { Some(physical.to_string()) } else { None };
    }
    if truthy(machine_type) && !py_str(machine_type).starts_with("process_specific:") {
        return None;
    }
    if str_in(configured, &["cnc_turning", "cnc_milling"]) {
        configured.as_str().map(str::to_string)
    } else {
        None
    }
}
