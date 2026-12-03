//! Job configuration of a catalogue tool, and the one cutter that configuration builds.
//!
//! The catalogue row stays what the tool is. This module reads the physical-setup
//! overlay and builds the polygon planning, replay, and NC already share.
//! Ported 1:1 from `lathe_cam/tool_configuration.py`.

use std::f64::consts::PI;

use sc_py::{JsonMap, ScError, ScResult, Value};

pub use crate::physical_setup::configure_tool;
use crate::physical_setup::load_configuration;
use crate::thread_tools::resolve_profile;
use crate::tooling::assess_tool_suitability;

fn value_is_truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().is_some_and(|x| x != 0.0),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    }
}

fn to_f64(v: &Value) -> ScResult<f64> {
    match v {
        Value::Number(n) => n
            .as_f64()
            .ok_or_else(|| ScError::ValueError("invalid float".to_string())),
        Value::Bool(b) => Ok(if *b { 1.0 } else { 0.0 }),
        Value::String(s) => s
            .trim()
            .parse::<f64>()
            .map_err(|_| ScError::ValueError(format!("could not convert string to float: '{s}'"))),
        _ => Err(ScError::TypeError(
            "float() argument must be a string or a real number".to_string(),
        )),
    }
}

// py: lathe_cam/tool_configuration.py::job_configuration @ b1023da130c6
pub fn job_configuration(
    machine: Option<&JsonMap<String, Value>>,
) -> ScResult<JsonMap<String, Value>> {
    load_configuration(machine)
}

// py: lathe_cam/tool_configuration.py::flat_tip_polygon @ 26fc20a48d2c
pub fn flat_tip_polygon(
    flat_mm: f64,
    angle_deg: f64,
    height_mm: f64,
    side: &str,
) -> ScResult<Vec<[f64; 2]>> {
    let flat = flat_mm;
    let height = height_mm;
    let angle = (angle_deg / 2.0).to_radians();
    if ![flat, height, angle].iter().all(|v| v.is_finite())
        || flat <= 0.0
        || height <= 0.0
        || !(0.0 < angle && angle < PI / 2.0)
    {
        return Err(ScError::ValueError(
            "explicit flat tip requires a positive flat, height, and included angle".to_string(),
        ));
    }
    let sign = if side == "external" { 1.0 } else { -1.0 };
    let width = flat / 2.0 + height * angle.tan();
    Ok(vec![
        [-flat / 2.0, 0.0],
        [flat / 2.0, 0.0],
        [width, sign * height],
        [-width, sign * height],
    ])
}

// py: lathe_cam/tool_configuration.py::_stated @ 273a8b389c4a
pub fn _stated(
    config: &JsonMap<String, Value>,
    assembly_id: &str,
    name: &str,
) -> (Option<Value>, Option<String>) {
    let field = config
        .get("tools")
        .and_then(Value::as_object)
        .and_then(|t| t.get(assembly_id))
        .and_then(Value::as_object)
        .and_then(|t| t.get("fields"))
        .and_then(Value::as_object)
        .and_then(|f| f.get(name))
        .and_then(Value::as_object);
    let Some(field) = field else {
        return (None, None);
    };
    let state = field.get("state").and_then(Value::as_str);
    let value = field.get("value");
    if matches!(state, Some("assumed" | "measured" | "verified"))
        && value.is_some_and(|v| !v.is_null())
    {
        return (value.cloned(), state.map(ToString::to_string));
    }
    (None, None)
}

// py: lathe_cam/tool_configuration.py::_value @ b5bee82e7fae
pub fn _value(config: &JsonMap<String, Value>, assembly_id: &str, name: &str) -> Option<Value> {
    let (value, _state) = _stated(config, assembly_id, name);
    value
}

// py: lathe_cam/tool_configuration.py::configured_thread_tool @ 8e8ac938dd3f
pub fn configured_thread_tool(
    config: &JsonMap<String, Value>,
    machine: Option<&JsonMap<String, Value>>,
    side: &str,
    parameters: &JsonMap<String, Value>,
    material: Option<&str>,
) -> ScResult<JsonMap<String, Value>> {
    let role = format!("thread_{side}");
    let rows: Vec<&JsonMap<String, Value>> = machine
        .and_then(|m| m.get("assemblies"))
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(Value::as_object)
                .filter(|row| row.get("role").and_then(Value::as_str) == Some(role.as_str()))
                .collect()
        })
        .unwrap_or_default();

    let mut operation = JsonMap::new();
    operation.insert("role".to_string(), Value::from(role));
    operation.insert(
        "material".to_string(),
        material.map(Value::from).unwrap_or(Value::Null),
    );
    operation.insert(
        "flank_angle_deg".to_string(),
        parameters
            .get("flank_angle_deg")
            .cloned()
            .unwrap_or(Value::Null),
    );
    operation.insert(
        "pitch_mm".to_string(),
        parameters.get("pitch_mm").cloned().unwrap_or(Value::Null),
    );
    operation.insert(
        "entry_diameter_mm".to_string(),
        if side == "internal" {
            parameters
                .get("minor_diameter_mm")
                .cloned()
                .unwrap_or(Value::Null)
        } else {
            Value::Null
        },
    );
    operation.insert("holder_clearance".to_string(), Value::Bool(true));

    let ranked: Vec<(JsonMap<String, Value>, &JsonMap<String, Value>)> = rows
        .into_iter()
        .map(|row| {
            let suit =
                assess_tool_suitability(&operation, Some(row), Some(config), machine, "cam", None);
            (suit, row)
        })
        .collect();

    let chosen_pair = ranked
        .iter()
        .find(|(item, _)| item.get("cam_usable").is_some_and(value_is_truthy))
        .or_else(|| {
            ranked.iter().find(|(item, _)| {
                item.get("status").and_then(Value::as_str) == Some("compatible_after_configuration")
            })
        })
        .or_else(|| ranked.first());

    let Some((chosen_ref, row)) = chosen_pair else {
        let mut req = JsonMap::new();
        req.insert("field".to_string(), Value::from("catalogue_tool"));
        req.insert(
            "reason".to_string(),
            Value::from("no inventory threading tool has this role"),
        );
        let mut explanation = JsonMap::new();
        explanation.insert("required_capability".to_string(), Value::Object(operation));
        explanation.insert("candidate".to_string(), Value::Null);
        explanation.insert(
            "missing_configuration".to_string(),
            Value::Array(vec![Value::from("catalogue_tool")]),
        );
        explanation.insert(
            "required_configuration".to_string(),
            Value::Array(vec![Value::Object(req)]),
        );
        explanation.insert("status".to_string(), Value::from("missing_configuration"));
        let mut out = JsonMap::new();
        out.insert("tool".to_string(), Value::Null);
        out.insert("suitability".to_string(), Value::Null);
        out.insert("explanation".to_string(), Value::Object(explanation));
        return Ok(out);
    };

    let chosen = chosen_ref.clone();
    let row = *row;
    let mut explanation = JsonMap::new();
    explanation.insert("required_capability".to_string(), Value::Object(operation));
    explanation.insert(
        "candidate".to_string(),
        row.get("assembly_id").cloned().unwrap_or(Value::Null),
    );
    explanation.insert(
        "status".to_string(),
        chosen.get("status").cloned().unwrap_or(Value::Null),
    );
    explanation.insert(
        "missing_configuration".to_string(),
        chosen
            .get("missing_configuration")
            .cloned()
            .unwrap_or(Value::Null),
    );
    explanation.insert(
        "incompatibility".to_string(),
        chosen
            .get("incompatibility")
            .cloned()
            .unwrap_or(Value::Null),
    );
    explanation.insert(
        "required_configuration".to_string(),
        chosen
            .get("required_configuration")
            .cloned()
            .unwrap_or(Value::Null),
    );
    explanation.insert(
        "station_assignment".to_string(),
        chosen
            .get("station_assignment")
            .cloned()
            .unwrap_or(Value::Null),
    );
    explanation.insert("physical_machine_ready".to_string(), Value::Bool(false));

    if !chosen.get("cam_usable").is_some_and(value_is_truthy) {
        let mut out = JsonMap::new();
        out.insert("tool".to_string(), Value::Null);
        out.insert("suitability".to_string(), Value::Object(chosen));
        out.insert("explanation".to_string(), Value::Object(explanation));
        return Ok(out);
    }

    let assembly_id = row
        .get("assembly_id")
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("assembly_id".to_string()))?;
    let angle_val = match row.get("thread_angle_deg").filter(|v| !v.is_null()) {
        Some(v) => v.clone(),
        None => _value(config, assembly_id, "angle_deg").unwrap_or(Value::Null),
    };
    let angle = to_f64(&angle_val)?;
    let height = to_f64(&_value(config, assembly_id, "profile_height_mm").unwrap_or(Value::Null))?;
    let kind_val = _value(config, assembly_id, "profile_kind").unwrap_or(Value::Null);
    let kind = kind_val.as_str();

    let (profile, error): (Value, f64) = if kind == Some("round_tip") {
        let mut req = JsonMap::new();
        req.insert("profile_kind".to_string(), Value::from("round_tip"));
        req.insert("side".to_string(), Value::from(side));
        req.insert(
            "tip_radius_mm".to_string(),
            _value(config, assembly_id, "tip_radius_mm").unwrap_or(Value::Null),
        );
        req.insert("angle_deg".to_string(), Value::from(angle));
        req.insert("profile_height_mm".to_string(), Value::from(height));
        let tool = resolve_profile(&Value::Object(req))?;
        let tool_obj = tool
            .as_object()
            .ok_or_else(|| ScError::TypeError("resolved tool must be object".to_string()))?;
        let prof = tool_obj
            .get("profile_zr_mm")
            .cloned()
            .ok_or_else(|| ScError::KeyError("profile_zr_mm".to_string()))?;
        let err = tool_obj
            .get("profile_error_mm")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        (prof, err)
    } else {
        let flat = to_f64(&_value(config, assembly_id, "tip_flat_mm").unwrap_or(Value::Null))?;
        let poly = flat_tip_polygon(flat, angle, height, side)?;
        let prof = Value::Array(
            poly.into_iter()
                .map(|[z, r]| Value::Array(vec![Value::from(z), Value::from(r)]))
                .collect(),
        );
        (prof, 0.0)
    };

    let holder = _value(config, assembly_id, "holder_clearance_envelope");
    if !holder.as_ref().is_some_and(value_is_truthy) {
        let mut missing_list = explanation
            .get("missing_configuration")
            .and_then(Value::as_array)
            .cloned()
            .unwrap_or_default();
        missing_list.push(Value::from("holder_clearance_envelope"));
        explanation.insert(
            "missing_configuration".to_string(),
            Value::Array(missing_list),
        );
        explanation.insert("status".to_string(), Value::from("missing_configuration"));
        let mut out = JsonMap::new();
        out.insert("tool".to_string(), Value::Null);
        out.insert("suitability".to_string(), Value::Object(chosen));
        out.insert("explanation".to_string(), Value::Object(explanation));
        return Ok(out);
    }
    let holder = holder.unwrap();

    let min_bore = match row.get("min_bore_mm").filter(|v| !v.is_null()) {
        Some(v) => to_f64(v)?,
        None => match _value(config, assembly_id, "min_bore_mm").filter(value_is_truthy) {
            Some(v) => to_f64(&v)?,
            None => 0.0,
        },
    };
    let (station, station_state) = _stated(config, assembly_id, "turret_station");
    let (code, code_state) = _stated(config, assembly_id, "t_code");
    let pitch_min = to_f64(&_value(config, assembly_id, "pitch_min_mm").unwrap_or(Value::Null))?;
    let pitch_max = to_f64(&_value(config, assembly_id, "pitch_max_mm").unwrap_or(Value::Null))?;

    let mut cutter = JsonMap::new();
    cutter.insert("assembly_id".to_string(), Value::from(assembly_id));
    cutter.insert(
        "basis".to_string(),
        Value::from("declared_inventory_envelope"),
    );
    cutter.insert(
        "construction".to_string(),
        Value::from("configured_explicit_tip"),
    );
    cutter.insert("side".to_string(), Value::from(side));
    cutter.insert("angle_deg".to_string(), Value::from(angle));
    cutter.insert(
        "pitch_range_mm".to_string(),
        Value::Array(vec![Value::from(pitch_min), Value::from(pitch_max)]),
    );
    cutter.insert("min_bore_mm".to_string(), Value::from(min_bore));
    cutter.insert("profile_zr_mm".to_string(), profile);
    cutter.insert("holder_zr_mm".to_string(), holder);
    cutter.insert("profile_error_mm".to_string(), Value::from(error));
    cutter.insert("profile_kind".to_string(), kind_val);
    cutter.insert("physical_evidence".to_string(), Value::Bool(false));
    cutter.insert("inventory_approved".to_string(), Value::Bool(false));
    cutter.insert(
        "insert_label_establishes_geometry".to_string(),
        Value::Bool(false),
    );
    cutter.insert("turret_station".to_string(), station.unwrap_or(Value::Null));
    cutter.insert(
        "turret_station_state".to_string(),
        station_state.map(Value::from).unwrap_or(Value::Null),
    );
    cutter.insert("t_code".to_string(), code.unwrap_or(Value::Null));
    cutter.insert(
        "t_code_state".to_string(),
        code_state.map(Value::from).unwrap_or(Value::Null),
    );

    let mut out = JsonMap::new();
    out.insert("tool".to_string(), Value::Object(cutter));
    out.insert("suitability".to_string(), Value::Object(chosen));
    out.insert("explanation".to_string(), Value::Object(explanation));
    Ok(out)
}
