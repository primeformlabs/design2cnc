//! Wall-clock limits controlled by the service, never increased by clients.
//! Ported 1:1 from `lathe_cam/budgets.py`.

use std::env;

use sc_py::{JsonMap, ScError, ScResult, Value};

use crate::plan_optimizer::optimize_settings;

pub const OPTIMIZE_MARGIN_S: f64 = 300.0;

fn parse_float_str(raw: &str) -> ScResult<f64> {
    raw.trim()
        .parse::<f64>()
        .map_err(|_| ScError::ValueError(format!("could not convert string to float: '{raw}'")))
}

// py: lathe_cam/budgets.py::job_timeout @ f5e582bdad5b
pub fn job_timeout(client_timeout: Option<&Value>) -> ScResult<f64> {
    let raw_ceiling = env::var("LATHE_CAM_JOB_TIMEOUT_S").unwrap_or_else(|_| "900".to_string());
    let ceiling = parse_float_str(&raw_ceiling)?;
    if !ceiling.is_finite() || ceiling <= 0.0 {
        return Err(ScError::ValueError(
            "LATHE_CAM_JOB_TIMEOUT_S must be a positive finite number".to_string(),
        ));
    }
    let Some(ct) = client_timeout else {
        return Ok(ceiling);
    };
    if ct.is_null() {
        return Ok(ceiling);
    }
    if ct.is_boolean() {
        return Err(ScError::ValueError(
            "timeout_s must be a positive finite number".to_string(),
        ));
    }
    let value = match ct {
        Value::Number(n) => n.as_f64().ok_or_else(|| {
            ScError::ValueError("timeout_s must be a positive finite number".to_string())
        })?,
        Value::String(s) => parse_float_str(s)?,
        _ => {
            return Err(ScError::TypeError(
                "float() argument must be a string or a real number".to_string(),
            ))
        }
    };
    if !value.is_finite() || value <= 0.0 {
        return Err(ScError::ValueError(
            "timeout_s must be a positive finite number".to_string(),
        ));
    }
    Ok(ceiling.min(value))
}

// py: lathe_cam/budgets.py::optimize_timeout_ceiling @ e334ae96b40d
pub fn optimize_timeout_ceiling() -> ScResult<f64> {
    let raw_ceiling =
        env::var("LATHE_CAM_OPTIMIZE_TIMEOUT_S").unwrap_or_else(|_| "2100".to_string());
    let ceiling = parse_float_str(&raw_ceiling)?;
    if !ceiling.is_finite() || ceiling <= OPTIMIZE_MARGIN_S {
        return Err(ScError::ValueError(
            "LATHE_CAM_OPTIMIZE_TIMEOUT_S must be a finite number above 300".to_string(),
        ));
    }
    Ok(ceiling)
}

// py: lathe_cam/budgets.py::request_timeout @ 8ded13c670d9
pub fn request_timeout(request: Option<&JsonMap<String, Value>>) -> ScResult<f64> {
    let empty = JsonMap::new();
    let options = request
        .and_then(|r| r.get("options"))
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let settings = optimize_settings(request)?;
    let Some(settings) = settings else {
        return job_timeout(options.get("timeout_s"));
    };
    let budget = settings
        .get("time_budget_s")
        .and_then(Value::as_f64)
        .ok_or_else(|| ScError::KeyError("time_budget_s".to_string()))?;
    Ok(optimize_timeout_ceiling()?.min(budget + OPTIMIZE_MARGIN_S))
}
