//! Required capabilities never imply available machine capabilities.
//! Ported 1:1 from `lathe_cam/machine_capabilities.py`.

use sc_py::{JsonMap, Value};

use crate::cam_resources::MachineContract;
use crate::tooling::known;

// py: lathe_cam/machine_capabilities.py::required_capabilities @ d15e7d123cb9
pub fn required_capabilities(strategy: &str) -> Vec<String> {
    match strategy {
        "turning" => vec!["turning".to_string()],
        "threading" => vec!["turning".to_string(), "spindle_synchronization".to_string()],
        "indexed_milling" => vec![
            "live_tool_spindle".to_string(),
            "indexed_c_axis".to_string(),
        ],
        "cartesian_milling" => vec!["live_tool_spindle".to_string(), "y_axis".to_string()],
        "rotary_milling" => vec![
            "live_tool_spindle".to_string(),
            "continuous_c_axis".to_string(),
        ],
        other => vec![other.to_string()],
    }
}

// py: lathe_cam/machine_capabilities.py::evaluate_machine_support @ 3ee91ccb612a
pub fn evaluate_machine_support(
    machine: Option<&MachineContract>,
    required: &[String],
) -> JsonMap<String, Value> {
    let mut rows: Vec<JsonMap<String, Value>> = Vec::with_capacity(required.len());
    for key in required {
        let declaration = machine.and_then(|m| m.capabilities.get(key));
        let state = if known(declaration)
            && declaration.is_some_and(|d| d.value == Value::Bool(true))
        {
            "supported"
        } else if known(declaration) && declaration.is_some_and(|d| d.value == Value::Bool(false)) {
            "unsupported"
        } else {
            "unknown"
        };
        let mut row = JsonMap::new();
        row.insert("capability".to_string(), Value::String(key.clone()));
        row.insert("status".to_string(), Value::String(state.to_string()));
        rows.push(row);
    }
    let ok = rows
        .iter()
        .all(|r| r.get("status").and_then(Value::as_str) == Some("supported"));
    let secondary_machine_required = rows
        .iter()
        .any(|r| r.get("status").and_then(Value::as_str) != Some("supported"));
    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(ok));
    out.insert(
        "requirements".to_string(),
        Value::Array(rows.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "secondary_machine_required".to_string(),
        Value::Bool(secondary_machine_required),
    );
    out.insert("physical_machine_ready".to_string(), Value::Bool(false));
    out
}
