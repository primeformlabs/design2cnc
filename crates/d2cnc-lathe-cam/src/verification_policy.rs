//! One identity for existing policy values; no new relaxed acceptance limits.

use sc_py::{JsonMap, Value};

use crate::cam_resources::identity;
use crate::geometry_service::acceptance_budgets;
use crate::intermediate::EMPTY_MM3;
use crate::machining_compare::machining_compare_budgets;

// py: lathe_cam/verification_policy.py::load_existing_policy @ 62ba47d0ca2a
pub fn load_existing_policy() -> JsonMap<String, Value> {
    let mut geometry = JsonMap::new();
    for (k, v) in acceptance_budgets() {
        geometry.insert(k, Value::from(v));
    }
    let mut machining = JsonMap::new();
    for (k, v) in machining_compare_budgets() {
        machining.insert(k, Value::from(v));
    }
    let mut out = JsonMap::new();
    out.insert("geometry".to_string(), Value::Object(geometry));
    out.insert("machining".to_string(), Value::Object(machining));
    out.insert(
        "thread_empty_volume_mm3".to_string(),
        Value::from(EMPTY_MM3),
    );
    out.insert(
        "stock_construction_policy".to_string(),
        Value::String("volume_check.CONSTRUCTION_HARMLESS_ALERTS".to_string()),
    );
    out.insert(
        "protected_volume_policy".to_string(),
        Value::String("volume_check.HARMLESS_ALERTS".to_string()),
    );
    out
}

// py: lathe_cam/verification_policy.py::bind_policy_identity @ 81dc7a88de49
pub fn bind_policy_identity() -> JsonMap<String, Value> {
    let policy = load_existing_policy();
    let sha = identity(&Value::Object(policy.clone()));
    let mut out = JsonMap::new();
    out.insert("policy".to_string(), Value::Object(policy));
    out.insert("identity_sha256".to_string(), Value::String(sha));
    out
}
