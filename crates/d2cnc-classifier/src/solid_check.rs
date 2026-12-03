//! Body-count blocker shared by classification and uploaded turning.

use sc_py::{JsonMap, Value};

use crate::models::StepGeometry;

// py: classifier/solid_check.py::single_solid_blocker @ 4323b120bade
pub fn single_solid_blocker(geometry: &StepGeometry) -> Option<JsonMap<String, Value>> {
    let count = geometry.body_count;
    if count == 1 {
        return None;
    }
    let mut out = JsonMap::new();
    out.insert(
        "code".to_string(),
        Value::String("single_solid_required".to_string()),
    );
    out.insert(
        "message".to_string(),
        Value::String(format!(
            "The file has {count} solids. Exactly one solid must be supplied."
        )),
    );
    Some(out)
}
