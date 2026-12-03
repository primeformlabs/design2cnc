use std::sync::LazyLock;

use sc_py::{py_strip, ScError, ScResult};

pub const DEFAULT_BEND_SKIN_TOLERANCE_MM: f64 = 0.1;

// py: classifier/sheet_tolerances.py::_configured_bend_skin_tolerance_mm @ 3b069546b980
pub fn _configured_bend_skin_tolerance_mm() -> ScResult<f64> {
    let raw_env = std::env::var("STEP_CLASSIFIER_BEND_SKIN_TOLERANCE_MM").unwrap_or_default();
    let raw = py_strip(&raw_env, None);
    if raw.is_empty() {
        return Ok(DEFAULT_BEND_SKIN_TOLERANCE_MM);
    }
    let value: f64 = raw
        .parse()
        .map_err(|_| ScError::ValueError(format!("could not convert string to float: '{raw}'")))?;
    if !(0.0 <= value && value <= 1.0) {
        return Err(ScError::ValueError(
            "STEP_CLASSIFIER_BEND_SKIN_TOLERANCE_MM must be between 0 and 1 mm".to_string(),
        ));
    }
    Ok(value)
}

pub static BEND_SKIN_TOLERANCE_MM: LazyLock<f64> = LazyLock::new(|| {
    _configured_bend_skin_tolerance_mm().expect("invalid STEP_CLASSIFIER_BEND_SKIN_TOLERANCE_MM")
});
