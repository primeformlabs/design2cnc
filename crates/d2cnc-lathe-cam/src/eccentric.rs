//! The offset disc of an eccentric shaft (step-classifier#216).
//!
//! A 2-axis lathe without a C axis turns the coaxial body. Two methods make a disc whose axis is
//! offset from the spindle axis:
//!
//! - offset turning: a second lathe setup that holds the part on the disc axis (offset soft jaws
//!   or an offset fixture made for the job), then turns the disc;
//! - contour milling: the VMC holds the shaft with its axis vertical and mills the disc outline
//!   by circular interpolation.
//!
//! Both methods start from the turned envelope: the coaxial cylinder through the disc point that
//! is farthest from the spindle axis (diameter = disc diameter + 2 x offset). The lathe turns that
//! envelope; the chosen method makes the disc from it.

use d2cnc_classifier::models::StepGeometry;
use sc_py::{py_round, JsonMap, ScError, ScResult, Value};

use crate::hex_section::_z_range;

pub const VERSION: &str = "eccentric_disc_v1";

fn value_to_f64(v: &Value) -> Option<f64> {
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

fn value_to_i64(v: &Value) -> Option<i64> {
    v.as_i64()
        .or_else(|| v.as_u64().and_then(|u| i64::try_from(u).ok()))
}

fn get_f64_vec(map: &JsonMap<String, Value>, key: &str) -> Option<Vec<f64>> {
    match map.get(key) {
        Some(Value::Array(arr)) if !arr.is_empty() => arr.iter().map(value_to_f64).collect(),
        _ => None,
    }
}

fn value_truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => {
            if let Some(i) = n.as_i64() {
                i != 0
            } else if let Some(u) = n.as_u64() {
                u != 0
            } else if let Some(f) = n.as_f64() {
                f != 0.0
            } else {
                false
            }
        }
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    }
}

fn py_str_opt(v: Option<&Value>) -> Option<String> {
    match v {
        Some(val) if value_truthy(val) => match val {
            Value::String(s) => Some(s.clone()),
            other => Some(other.to_string()),
        },
        _ => None,
    }
}

// py: lathe_cam/eccentric.py::disc_feature @ 3636a95c6960
pub fn disc_feature(
    disc: &JsonMap<String, Value>,
    geometry: &StepGeometry,
) -> ScResult<Option<JsonMap<String, Value>>> {
    let axis = disc.get("axis").and_then(Value::as_object);
    let direction = axis.and_then(|a| get_f64_vec(a, "direction"));
    let origin = axis.and_then(|a| get_f64_vec(a, "origin"));
    let (Some(direction), Some(origin)) = (direction, origin) else {
        return Ok(None);
    };
    if direction.len() < 3 || origin.len() < 3 || (direction[2].abs() - 1.0).abs() > 1e-7 {
        return Ok(None);
    }
    // The offset direction: the disc axis point in the plane Z = 0.
    let x = origin[0] - origin[2] * direction[0] / direction[2];
    let y = origin[1] - origin[2] * direction[1] / direction[2];
    let offset = sc_py::py_hypot(x, y);
    let offset_mm = disc
        .get("offset_mm")
        .and_then(value_to_f64)
        .ok_or_else(|| ScError::KeyError("offset_mm".to_string()))?;
    if (offset - offset_mm).abs() > 1e-4 {
        return Ok(None);
    }
    let face_ids: Vec<i64> = disc
        .get("face_ids")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("face_ids".to_string()))?
        .iter()
        .filter_map(value_to_i64)
        .collect();
    let (low, high) = _z_range(geometry, &face_ids)?;
    let diameter_mm = disc
        .get("diameter_mm")
        .and_then(value_to_f64)
        .ok_or_else(|| ScError::KeyError("diameter_mm".to_string()))?;
    let envelope = diameter_mm + 2.0 * offset;
    let min_face_id = face_ids
        .iter()
        .copied()
        .min()
        .ok_or_else(|| ScError::ValueError("min() iterable argument is empty".to_string()))?;
    let mut axis_out = JsonMap::new();
    axis_out.insert(
        "origin".to_string(),
        Value::Array(vec![Value::from(x), Value::from(y), Value::from(0.0)]),
    );
    axis_out.insert(
        "direction".to_string(),
        Value::Array(vec![Value::from(0.0), Value::from(0.0), Value::from(1.0)]),
    );
    let mut out = JsonMap::new();
    out.insert(
        "feature_id".to_string(),
        Value::from(format!("eccentric:{min_face_id}")),
    );
    out.insert("kind".to_string(), Value::from("eccentric_disc"));
    out.insert(
        "source_face_ids".to_string(),
        Value::Array(face_ids.into_iter().map(Value::from).collect()),
    );
    out.insert("route_to".to_string(), Value::from("cnc_milling"));
    out.insert("diameter_mm".to_string(), Value::from(diameter_mm));
    out.insert("offset_mm".to_string(), Value::from(offset_mm));
    out.insert(
        "length_mm".to_string(),
        Value::from(py_round(high - low, 6)),
    );
    out.insert("z0_mm".to_string(), Value::from(py_round(low, 6)));
    out.insert("z1_mm".to_string(), Value::from(py_round(high, 6)));
    out.insert(
        "turned_diameter_mm".to_string(),
        Value::from(py_round(envelope, 6)),
    );
    out.insert("envelope_angle_rad".to_string(), Value::from(y.atan2(x)));
    out.insert("axis".to_string(), Value::Object(axis_out));
    Ok(Some(out))
}

// py: lathe_cam/eccentric.py::choose_method @ 95eb42bca053
pub fn choose_method(
    feature: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    milling_feature_ids: &[String],
) -> ScResult<JsonMap<String, Value>> {
    let empty_map = JsonMap::new();
    let capabilities = machine
        .get("capabilities")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let envelope = machine
        .get("envelope")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let chuck = machine
        .get("chuck")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let chuck_type = py_str_opt(envelope.get("chuck_type"))
        .or_else(|| py_str_opt(chuck.get("type")))
        .unwrap_or_default();
    let offset_holding = chuck_type.contains("four_jaw")
        || chuck_type.contains("independent")
        || chuck_type.contains("eccentric")
        || capabilities
            .get("c_axis")
            .map(value_truthy)
            .unwrap_or(false);
    // The turned part swings about the disc axis: the envelope moves out by the offset.
    let turned_diameter_mm = feature
        .get("turned_diameter_mm")
        .and_then(value_to_f64)
        .ok_or_else(|| ScError::KeyError("turned_diameter_mm".to_string()))?;
    let offset_mm = feature
        .get("offset_mm")
        .and_then(value_to_f64)
        .ok_or_else(|| ScError::KeyError("offset_mm".to_string()))?;
    let diameter_mm = feature
        .get("diameter_mm")
        .and_then(value_to_f64)
        .ok_or_else(|| ScError::KeyError("diameter_mm".to_string()))?;
    let swing = turned_diameter_mm + 2.0 * offset_mm;
    let max_turning = if envelope.contains_key("max_turning_diameter_mm") {
        envelope.get("max_turning_diameter_mm")
    } else {
        envelope.get("max_turning_dia_mm")
    };
    let within_machine = match max_turning {
        None | Some(Value::Null) => true,
        Some(v) => {
            let max_val = value_to_f64(v)
                .or_else(|| v.as_str().and_then(|s| s.trim().parse::<f64>().ok()))
                .ok_or_else(|| ScError::ValueError(format!("invalid float: {v}")))?;
            swing <= max_val
        }
    };
    let mut offset_turning = JsonMap::new();
    offset_turning.insert("method".to_string(), Value::from("offset_turning"));
    offset_turning.insert("machine".to_string(), Value::from("lathe"));
    offset_turning.insert("extra_setups".to_string(), Value::from(1));
    offset_turning.insert(
        "holding".to_string(),
        Value::from(if offset_holding {
            "existing offset holding"
        } else {
            "offset soft jaws or an offset fixture made for the job"
        }),
    );
    offset_turning.insert(
        "job_fixture_required".to_string(),
        Value::from(!offset_holding),
    );
    offset_turning.insert(
        "swing_diameter_mm".to_string(),
        Value::from(py_round(swing, 6)),
    );
    offset_turning.insert("within_machine".to_string(), Value::from(within_machine));
    offset_turning.insert(
        "balance_limit".to_string(),
        Value::from("not in the machine data; prove-out sets the spindle speed"),
    );

    let mut shares_vmc = milling_feature_ids.to_vec();
    shares_vmc.sort();
    let mut contour_milling = JsonMap::new();
    contour_milling.insert("method".to_string(), Value::from("contour_milling"));
    contour_milling.insert("machine".to_string(), Value::from("vmc"));
    contour_milling.insert("extra_setups".to_string(), Value::from(1));
    contour_milling.insert(
        "holding".to_string(),
        Value::from("shaft axis vertical, held on a journal"),
    );
    contour_milling.insert("job_fixture_required".to_string(), Value::from(false));
    contour_milling.insert(
        "operation".to_string(),
        Value::from("circular interpolation of the disc outline from the turned envelope"),
    );
    contour_milling.insert(
        "radial_stock_max_mm".to_string(),
        Value::from(py_round(
            (turned_diameter_mm - diameter_mm) / 2.0 + offset_mm,
            6,
        )),
    );
    contour_milling.insert(
        "shares_vmc_with".to_string(),
        Value::Array(shares_vmc.into_iter().map(Value::from).collect()),
    );

    // The engine plans offset turning only as the other method: with a job fixture it costs more.
    let basis = if offset_holding {
        "The engine does not plan offset turning yet; contour milling makes the disc.".to_string()
    } else if !milling_feature_ids.is_empty() {
        "Contour milling needs no fixture made for the job and the part already goes to the VMC for its other milling features.".to_string()
    } else {
        "Contour milling needs no fixture made for the job; offset turning needs one, with the same number of setups.".to_string()
    };

    let mut out = JsonMap::new();
    out.insert("method".to_string(), Value::from("contour_milling"));
    out.insert("method_basis".to_string(), Value::from(basis));
    out.insert("version".to_string(), Value::from(VERSION));
    out.insert(
        "methods".to_string(),
        Value::Array(vec![
            Value::Object(contour_milling),
            Value::Object(offset_turning),
        ]),
    );
    Ok(out)
}
