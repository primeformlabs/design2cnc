use std::f64::consts::PI;
use std::sync::OnceLock;

use sc_py::{py_round, py_strip, JsonMap, ScError, ScResult, Value};

const DEFAULT_FEEDS_JSON: &[u8] =
    include_bytes!("../resources/feeds/default_feeds.json");

pub const DEFAULT_MATERIAL: &str = "mild_steel";
pub const DEFAULT_MATERIAL_REASON: &str =
    "Configurable regular-material fallback (low-carbon mild steel)";

static CACHED_FEEDS: OnceLock<JsonMap<String, Value>> = OnceLock::new();

// py: lathe_cam/feeds.py::load_feeds @ a7ec28df1629
pub fn load_feeds() -> ScResult<JsonMap<String, Value>> {
    if let Some(cached) = CACHED_FEEDS.get() {
        return Ok(cached.clone());
    }
    let parsed: Value = serde_json::from_slice(DEFAULT_FEEDS_JSON)?;
    let map = match parsed {
        Value::Object(m) => m,
        _ => {
            return Err(ScError::ValueError(
                "default_feeds.json is not a JSON object".to_string(),
            ))
        }
    };
    let _ = CACHED_FEEDS.set(map.clone());
    Ok(map)
}

// py: lathe_cam/feeds.py::resolve_material @ 37a3162f9477
pub fn resolve_material(material: Option<&str>) -> ScResult<JsonMap<String, Value>> {
    let feeds = load_feeds()?;
    let empty = JsonMap::new();
    let materials = feeds
        .get("materials")
        .and_then(|v| v.as_object())
        .unwrap_or(&empty);
    let cleaned = py_strip(material.unwrap_or(""), None)
        .to_lowercase()
        .replace(' ', "_");
    let requested = if cleaned.is_empty() {
        None
    } else {
        Some(cleaned)
    };

    if let Some(ref req) = requested {
        if materials.contains_key(req.as_str()) {
            let mut out = JsonMap::new();
            out.insert("material_key".to_string(), Value::String(req.clone()));
            out.insert("requested".to_string(), Value::String(req.clone()));
            out.insert("assumed".to_string(), Value::Bool(false));
            out.insert("reason".to_string(), Value::Null);
            return Ok(out);
        }
    }

    let reason = match requested {
        None => DEFAULT_MATERIAL_REASON.to_string(),
        Some(ref req) => {
            format!("Unknown material '{req}'; falling back to {DEFAULT_MATERIAL}")
        }
    };
    let mut out = JsonMap::new();
    out.insert(
        "material_key".to_string(),
        Value::String(DEFAULT_MATERIAL.to_string()),
    );
    out.insert(
        "requested".to_string(),
        match requested {
            Some(r) => Value::String(r),
            None => Value::Null,
        },
    );
    out.insert("assumed".to_string(), Value::Bool(true));
    out.insert("reason".to_string(), Value::String(reason));
    Ok(out)
}

// py: lathe_cam/feeds.py::cutting_params @ 3e6cb7cf7ea3
pub fn cutting_params(
    material: &str,
    operation_role: &str,
    diameter_mm: f64,
    max_spindle_rpm: f64,
) -> ScResult<JsonMap<String, Value>> {
    let feeds = load_feeds()?;
    let resolved = resolve_material(Some(material))?;
    let material_key = resolved
        .get("material_key")
        .and_then(|v| v.as_str())
        .unwrap_or(DEFAULT_MATERIAL)
        .to_string();
    let table = feeds
        .get("materials")
        .and_then(|v| v.as_object())
        .and_then(|m| m.get(&material_key))
        .and_then(|v| v.as_object())
        .ok_or_else(|| ScError::KeyError(format!("missing material '{material_key}'")))?;
    let role = if table.contains_key(operation_role) {
        operation_role
    } else {
        "od_rough"
    };
    let row = table
        .get(role)
        .and_then(|v| v.as_object())
        .ok_or_else(|| ScError::KeyError(format!("missing role '{role}'")))?;
    let vc = row
        .get("vc_m_min")
        .and_then(|v| v.as_f64())
        .ok_or_else(|| ScError::KeyError("missing vc_m_min".to_string()))?;
    let feed = row
        .get("feed_mm_rev")
        .and_then(|v| v.as_f64())
        .ok_or_else(|| ScError::KeyError("missing feed_mm_rev".to_string()))?;
    let doc = row
        .get("doc_mm")
        .and_then(|v| v.as_f64())
        .ok_or_else(|| ScError::KeyError("missing doc_mm".to_string()))?;
    let dia = if diameter_mm >= 1.0 { diameter_mm } else { 1.0 };
    let mut rpm = (1000.0 * vc) / (PI * dia);
    let default_max_rpm = feeds
        .get("max_spindle_rpm_default")
        .and_then(|v| v.as_f64())
        .filter(|&v| v != 0.0)
        .unwrap_or(max_spindle_rpm);
    rpm = rpm.min(default_max_rpm).min(max_spindle_rpm);
    let feed_mm_min = feed * rpm;

    let finish_allowance_mm = feeds
        .get("finish_allowance_mm")
        .and_then(|v| v.as_f64())
        .filter(|&v| v != 0.0)
        .unwrap_or(0.3);
    let clearance_x_mm = feeds
        .get("clearance_x_mm")
        .and_then(|v| v.as_f64())
        .filter(|&v| v != 0.0)
        .unwrap_or(2.0);
    let clearance_z_mm = feeds
        .get("clearance_z_mm")
        .and_then(|v| v.as_f64())
        .filter(|&v| v != 0.0)
        .unwrap_or(2.0);

    let mut out = JsonMap::new();
    out.insert("vc_m_min".to_string(), Value::from(vc));
    out.insert("feed_mm_rev".to_string(), Value::from(feed));
    out.insert("doc_mm".to_string(), Value::from(doc));
    out.insert("spindle_rpm".to_string(), Value::from(py_round(rpm, 1)));
    out.insert(
        "feed_mm_min".to_string(),
        Value::from(py_round(feed_mm_min, 2)),
    );
    out.insert(
        "finish_allowance_mm".to_string(),
        Value::from(finish_allowance_mm),
    );
    out.insert("clearance_x_mm".to_string(), Value::from(clearance_x_mm));
    out.insert("clearance_z_mm".to_string(), Value::from(clearance_z_mm));
    out.insert("material_key".to_string(), Value::String(material_key));
    out.insert(
        "material_assumed".to_string(),
        Value::Bool(
            resolved
                .get("assumed")
                .and_then(|v| v.as_bool())
                .unwrap_or(false),
        ),
    );
    out.insert(
        "material_assumption_reason".to_string(),
        resolved.get("reason").cloned().unwrap_or(Value::Null),
    );
    Ok(out)
}
