//! Reproducible development inputs, never saved verification or inventory approval.

use sc_py::{JsonMap, ScError, ScResult, Value};

use crate::thread_motion::synthetic_tool;

pub const CHOICES: [(&str, &str); 3] = [
    ("custom", "Custom declarations / no candidate selected"),
    (
        "access_probe",
        "Compact external + high-end internal — synthetic rough probes",
    ),
    (
        "access_finish",
        "Compact external + high-end internal — rough then zero-allowance trials",
    ),
];

// py: lathe_cam/development_candidates.py::tooling @ bd6b0c3a2e72
pub fn tooling(
    parameters: &JsonMap<String, Value>,
    selection: &str,
) -> ScResult<JsonMap<String, Value>> {
    if !CHOICES.iter().any(|&(k, _)| k == selection) || selection == "custom" {
        return Err(ScError::ValueError(
            "Unknown development tooling candidate".to_string(),
        ));
    }
    let mut tool = synthetic_tool(parameters, None, None)?; // sampling-shrunk diagnostic baseline
    if parameters.get("side").and_then(Value::as_str) == Some("external") {
        let height = tool
            .get("profile_zr_mm")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(|p| p.as_array().and_then(|a| a.get(1)).and_then(Value::as_f64))
            .fold(f64::NEG_INFINITY, f64::max);
        tool.insert(
            "holder_zr_mm".to_string(),
            serde_json::json!([
                [-0.1, height + 0.1],
                [0.1, height + 0.1],
                [0.1, height + 0.5],
                [-0.1, height + 0.5]
            ]),
        );
        tool.insert(
            "entry_strategy".to_string(),
            Value::String("interior_ramp".to_string()),
        );
    } else {
        tool.insert(
            "entry_strategy".to_string(),
            Value::String("high_end_interior_pullout".to_string()),
        );
    }
    tool.insert("radial_step_mm".to_string(), serde_json::json!(1.5));
    tool.insert("radial_allowance_mm".to_string(), serde_json::json!(0.15));
    tool.insert("physical_evidence".to_string(), Value::Bool(false));
    tool.insert("inventory_approved".to_string(), Value::Bool(false));
    tool.insert(
        "insert_label_establishes_geometry".to_string(),
        Value::Bool(false),
    );
    tool.insert(
        "scope".to_string(),
        Value::String(
            "Synthetic access candidate; sampling-shrunk diagnostic baseline; \
             one deep development pass, 0.15 mm allowance; no installed-tool \
             or cutting-data approval"
                .to_string(),
        ),
    );
    if selection == "access_finish" {
        tool.insert(
            "finishing".to_string(),
            serde_json::json!({
                "strategy": "diagnostic_zero_allowance_trial",
                "angular_step_deg": 2.0
            }),
        );
    }
    Ok(tool)
}
