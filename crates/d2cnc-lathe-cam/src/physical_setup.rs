//! Configurable TL460 tool and setup geometry.
//!
//! Catalogue rows identify holders and inserts. This layer stores the dimensions
//! collision and reach checks actually read. A number is usable only when this
//! record says assumed, measured, or verified. Unknown stays unknown: validation
//! does not look back at the catalogue and fill the gap.

use sc_py::{py_json_dumps, py_sha256_hex, py_sum_f64, JsonMap, ScError, ScResult, Value};

use crate::cam_resources::{finite, ToolContract};
use crate::machine::load_machine;
use crate::tooling::evaluate_tool_requirements;

pub const SCHEMA: &str = "tl460-physical-setup/v1";
pub const STATES: &[&str] = &["unknown", "assumed", "measured", "verified"];
pub const USABLE: &[&str] = &["assumed", "measured", "verified"];
pub const HANDS: &[&str] = &["right_hand", "left_hand"];

pub const _TOOL_UNITS: &[(&str, Option<&str>)] = &[
    ("shank_width_mm", Some("mm")),
    ("shank_height_mm", Some("mm")),
    ("shank_diameter_mm", Some("mm")),
    ("projection_mm", Some("mm")),
    ("reach_mm", Some("mm")),
    ("centre_height_mm", Some("mm")),
    ("reference_point", None),
    ("nose_radius_mm", Some("mm")),
    ("hand", None),
    ("holder_clearance_envelope", Some("mm")),
    ("holder_id", None),
    ("holder_orientation", None),
    ("tool_to_holder_mm", Some("mm")),
    ("turret_station", None),
    ("t_code", None),
    ("cutting_width_mm", Some("mm")),
    ("approach", None),
    ("tip_flat_mm", Some("mm")),
    ("tip_radius_mm", Some("mm")),
    ("profile_kind", None),
    ("profile_height_mm", Some("mm")),
    ("pitch_min_mm", Some("mm")),
    ("pitch_max_mm", Some("mm")),
    ("angle_deg", Some("deg")),
    ("cutting_polygon", Some("mm")),
    ("work_offset", None),
    ("material_suitability", None),
    ("min_bore_mm", Some("mm")),
    ("max_depth_mm", Some("mm")),
];
pub const _PROFILE_KINDS: &[&str] = &["flat_tip", "round_tip"];
pub const _MACHINE_UNITS: &[(&str, Option<&str>)] = &[
    ("x_travel_mm", Some("mm")),
    ("z_travel_mm", Some("mm")),
    ("swing_over_bed_mm", Some("mm")),
    ("max_turning_dia_mm", Some("mm")),
    ("max_turning_length_mm", Some("mm")),
    ("external_shank_width_mm", Some("mm")),
    ("external_shank_height_mm", Some("mm")),
    ("max_boring_bar_od_mm", Some("mm")),
    ("chuck_size_mm", Some("mm")),
];
pub const _SETUP_UNITS: &[(&str, Option<&str>)] =
    &[("x_offset_mm", Some("mm")), ("z_offset_mm", Some("mm"))];
pub const _ASSUMED_ENVELOPE: &[&str] = &[
    "x_travel_mm",
    "z_travel_mm",
    "swing_over_bed_mm",
    "max_turning_dia_mm",
    "max_turning_length_mm",
];
pub const _COLLISION_FIELDS: &[&str] = &[
    "projection_mm",
    "reach_mm",
    "centre_height_mm",
    "reference_point",
    "nose_radius_mm",
    "hand",
    "holder_clearance_envelope",
    "x_offset_mm",
    "z_offset_mm",
    "x_travel_mm",
    "z_travel_mm",
];
pub const _ASSUMPTION_SOURCES: &[&str] = &[
    "",
    "job configuration assumption",
    "provisional TL460 development configuration; not a shop measurement",
];

pub enum ToolRef<'a> {
    Dict(&'a JsonMap<String, Value>),
    Contract(&'a ToolContract),
}

fn lookup_unit(table: &[(&str, Option<&'static str>)], name: &str) -> Option<Option<&'static str>> {
    table.iter().find(|&&(k, _)| k == name).map(|&(_, u)| u)
}

fn has_key(table: &[(&str, Option<&str>)], name: &str) -> bool {
    table.iter().any(|&(k, _)| k == name)
}

fn value_truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().is_some_and(|x| x != 0.0),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    }
}

fn as_f64_strict(v: &Value) -> ScResult<f64> {
    match v {
        Value::Number(n) => n
            .as_f64()
            .ok_or_else(|| ScError::ValueError("invalid float".to_string())),
        _ => Err(ScError::TypeError(format!("expected float, got {v}"))),
    }
}

fn value_to_polygon_pts(v: &Value) -> ScResult<Vec<(f64, f64)>> {
    let arr = v
        .as_array()
        .ok_or_else(|| ScError::TypeError("polygon must be list".to_string()))?;
    let mut out = Vec::with_capacity(arr.len());
    for pt_val in arr {
        let pt = pt_val
            .as_array()
            .ok_or_else(|| ScError::TypeError("polygon point must be list".to_string()))?;
        if pt.len() != 2 {
            return Err(ScError::ValueError(
                "polygon point must have length 2".to_string(),
            ));
        }
        out.push((as_f64_strict(&pt[0])?, as_f64_strict(&pt[1])?));
    }
    Ok(out)
}

// py: lathe_cam/physical_setup.py::_unknown @ 04e20843cc15
pub fn _unknown(unit: Option<&str>) -> JsonMap<String, Value> {
    let mut m = JsonMap::new();
    m.insert("value".to_string(), Value::Null);
    m.insert(
        "unit".to_string(),
        unit.map(Value::from).unwrap_or(Value::Null),
    );
    m.insert("state".to_string(), Value::from("unknown"));
    m.insert("basis".to_string(), Value::from("unavailable"));
    m.insert("source".to_string(), Value::from(""));
    m
}

// py: lathe_cam/physical_setup.py::_stated @ 1e01ad13a4bc
pub fn _stated(
    value: Value,
    state: &str,
    unit: Option<&str>,
    basis: &str,
    source: &str,
) -> JsonMap<String, Value> {
    let mut m = JsonMap::new();
    m.insert("value".to_string(), value);
    m.insert(
        "unit".to_string(),
        unit.map(Value::from).unwrap_or(Value::Null),
    );
    m.insert("state".to_string(), Value::from(state));
    m.insert("basis".to_string(), Value::from(basis));
    m.insert("source".to_string(), Value::from(source));
    m
}

// py: lathe_cam/physical_setup.py::_square_shank_mm @ b467980ff90b
pub fn _square_shank_mm(row: &JsonMap<String, Value>) -> Option<f64> {
    let sku = row
        .get("holder_sku")
        .filter(|v| value_truthy(v))
        .and_then(Value::as_str)
        .unwrap_or("");
    let station = row
        .get("station_hint")
        .filter(|v| value_truthy(v))
        .and_then(Value::as_str)
        .unwrap_or("");
    if sku.contains("2525") || station == "external_25x25" {
        return Some(25.0);
    }
    None
}

// py: lathe_cam/physical_setup.py::_tool_record @ 4a9694c629d4
pub fn _tool_record(row: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    let mut fields = JsonMap::new();
    for &(name, unit) in _TOOL_UNITS {
        fields.insert(name.to_string(), Value::Object(_unknown(unit)));
    }
    let aid_str = match row.get("assembly_id") {
        Some(Value::String(s)) => s.clone(),
        Some(Value::Null) | None => "None".to_string(),
        Some(other) => other.to_string(),
    };
    let source = format!("machine.assemblies.{aid_str}");
    let shank = _square_shank_mm(row);
    let diameter = row.get("bar_od_mm");
    if let (Some(shank_val), None | Some(Value::Null)) = (shank, diameter) {
        let cited = format!("{source}.holder_sku");
        fields.insert(
            "shank_width_mm".to_string(),
            Value::Object(_stated(
                Value::from(shank_val),
                "assumed",
                Some("mm"),
                "catalogue_shank_designation",
                &cited,
            )),
        );
        fields.insert(
            "shank_height_mm".to_string(),
            Value::Object(_stated(
                Value::from(shank_val),
                "assumed",
                Some("mm"),
                "catalogue_shank_designation",
                &cited,
            )),
        );
    } else if let Some(dia_val) = diameter.filter(|v| finite(v)) {
        fields.insert(
            "shank_diameter_mm".to_string(),
            Value::Object(_stated(
                Value::from(dia_val.as_f64().unwrap()),
                "assumed",
                Some("mm"),
                "catalogue_bar_diameter",
                &format!("{source}.bar_od_mm"),
            )),
        );
    }
    if let Some(nose_val) = row.get("nose_radius_mm").filter(|v| finite(v)) {
        fields.insert(
            "nose_radius_mm".to_string(),
            Value::Object(_stated(
                Value::from(nose_val.as_f64().unwrap()),
                "assumed",
                Some("mm"),
                "catalogue_insert_designation",
                &format!("{source}.nose_radius_mm"),
            )),
        );
    }
    if let Some(hand) = row
        .get("orientation")
        .and_then(Value::as_str)
        .filter(|h| HANDS.contains(h))
    {
        fields.insert(
            "hand".to_string(),
            Value::Object(_stated(
                Value::from(hand),
                "assumed",
                None,
                "catalogue_hand",
                &format!("{source}.orientation"),
            )),
        );
    }
    let mut out = JsonMap::new();
    out.insert(
        "assembly_id".to_string(),
        row.get("assembly_id").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "role".to_string(),
        row.get("role").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "insert_code".to_string(),
        row.get("insert_code").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "holder_sku".to_string(),
        row.get("holder_sku").cloned().unwrap_or(Value::Null),
    );
    out.insert("fields".to_string(), Value::Object(fields));
    out
}

// py: lathe_cam/physical_setup.py::_machine_fields @ 0295c3623866
pub fn _machine_fields(machine: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    let mut fields = JsonMap::new();
    for &(name, unit) in _MACHINE_UNITS {
        fields.insert(name.to_string(), Value::Object(_unknown(unit)));
    }
    let empty_map = JsonMap::new();
    let envelope = machine
        .get("envelope")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let verification = envelope
        .get("field_verification")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    for &name in _ASSUMED_ENVELOPE {
        if verification.get(name).and_then(Value::as_str) == Some("assumed") {
            if let Some(val) = envelope.get(name).filter(|v| finite(v)) {
                fields.insert(
                    name.to_string(),
                    Value::Object(_stated(
                        Value::from(val.as_f64().unwrap()),
                        "assumed",
                        Some("mm"),
                        "published_machine_specification",
                        &format!("machine.envelope.{name}"),
                    )),
                );
            }
        }
    }
    let turret = machine
        .get("turret")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    if turret.get("verification_state").and_then(Value::as_str) == Some("verified") {
        if let Some(shank) = turret.get("external_shank_mm").and_then(Value::as_array) {
            if shank.len() == 2 && shank.iter().all(finite) {
                fields.insert(
                    "external_shank_width_mm".to_string(),
                    Value::Object(_stated(
                        Value::from(shank[0].as_f64().unwrap()),
                        "verified",
                        Some("mm"),
                        "turret_record",
                        "machine.turret.external_shank_mm",
                    )),
                );
                fields.insert(
                    "external_shank_height_mm".to_string(),
                    Value::Object(_stated(
                        Value::from(shank[1].as_f64().unwrap()),
                        "verified",
                        Some("mm"),
                        "turret_record",
                        "machine.turret.external_shank_mm",
                    )),
                );
            }
        }
        if let Some(max_bar) = turret.get("max_boring_bar_od_mm").filter(|v| finite(v)) {
            fields.insert(
                "max_boring_bar_od_mm".to_string(),
                Value::Object(_stated(
                    Value::from(max_bar.as_f64().unwrap()),
                    "verified",
                    Some("mm"),
                    "turret_record",
                    "machine.turret.max_boring_bar_od_mm",
                )),
            );
        }
    }
    fields
}

// py: lathe_cam/physical_setup.py::load_configuration @ 0ebad7033a4c
pub fn load_configuration(
    machine: Option<&JsonMap<String, Value>>,
) -> ScResult<JsonMap<String, Value>> {
    let loaded;
    let machine = match machine.filter(|m| !m.is_empty()) {
        Some(m) => m,
        None => {
            loaded = load_machine(&crate::machine::default_machine_id())?;
            &loaded
        }
    };
    let mut tools = JsonMap::new();
    if let Some(assemblies) = machine.get("assemblies").and_then(Value::as_array) {
        for row_val in assemblies {
            let Some(row) = row_val.as_object() else {
                continue;
            };
            if let Some(aid) = row
                .get("assembly_id")
                .filter(|v| value_truthy(v))
                .and_then(Value::as_str)
            {
                tools.insert(aid.to_string(), Value::Object(_tool_record(row)));
            }
        }
    }
    let mut setup = JsonMap::new();
    for &(name, unit) in _SETUP_UNITS {
        setup.insert(name.to_string(), Value::Object(_unknown(unit)));
    }
    let mut out = JsonMap::new();
    out.insert("schema_version".to_string(), Value::from(SCHEMA));
    out.insert(
        "machine_id".to_string(),
        machine.get("machine_id").cloned().unwrap_or(Value::Null),
    );
    out.insert("tools".to_string(), Value::Object(tools));
    out.insert(
        "machine".to_string(),
        Value::Object(_machine_fields(machine)),
    );
    out.insert("setup".to_string(), Value::Object(setup));
    out.insert("qualifications".to_string(), Value::Object(JsonMap::new()));
    out.insert("revision".to_string(), Value::from(0_i64));
    Ok(out)
}

// py: lathe_cam/physical_setup.py::_split @ 98f89db3cf3c
pub fn _split(path: &str) -> ScResult<(String, String, String)> {
    let (group, name) = match path.split_once('.') {
        Some((g, n)) => (g, n),
        None => (path, ""),
    };
    if group == "machine" && has_key(_MACHINE_UNITS, name) {
        return Ok((group.to_string(), String::new(), name.to_string()));
    }
    if group == "setup" && has_key(_SETUP_UNITS, name) {
        return Ok((group.to_string(), String::new(), name.to_string()));
    }
    if group == "tools" {
        if let Some((assembly_id, field)) = name.split_once('.') {
            if has_key(_TOOL_UNITS, field) {
                return Ok((
                    group.to_string(),
                    assembly_id.to_string(),
                    field.to_string(),
                ));
            }
        }
    }
    Err(ScError::ValueError(format!(
        "unknown physical-setup field {path}"
    )))
}

// py: lathe_cam/physical_setup.py::_bucket @ 0b31ec1d735f
pub fn _bucket<'a>(
    config: &'a JsonMap<String, Value>,
    path: &str,
) -> ScResult<&'a JsonMap<String, Value>> {
    let (group, assembly_id, _name) = _split(path)?;
    if group == "tools" {
        let tool = config
            .get("tools")
            .and_then(Value::as_object)
            .and_then(|t| t.get(&assembly_id))
            .and_then(Value::as_object)
            .ok_or_else(|| ScError::ValueError(format!("no physical tool {assembly_id}")))?;
        return tool
            .get("fields")
            .and_then(Value::as_object)
            .ok_or_else(|| ScError::KeyError("fields".to_string()));
    }
    config
        .get(&group)
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError(group))
}

fn bucket_mut<'a>(
    config: &'a mut JsonMap<String, Value>,
    path: &str,
) -> ScResult<&'a mut JsonMap<String, Value>> {
    let (group, assembly_id, _name) = _split(path)?;
    if group == "tools" {
        let tool = config
            .get_mut("tools")
            .and_then(Value::as_object_mut)
            .and_then(|t| t.get_mut(&assembly_id))
            .and_then(Value::as_object_mut)
            .ok_or_else(|| ScError::ValueError(format!("no physical tool {assembly_id}")))?;
        return tool
            .get_mut("fields")
            .and_then(Value::as_object_mut)
            .ok_or_else(|| ScError::KeyError("fields".to_string()));
    }
    config
        .get_mut(&group)
        .and_then(Value::as_object_mut)
        .ok_or_else(|| ScError::KeyError(group))
}

// py: lathe_cam/physical_setup.py::get_quantity @ f581c6e02aff
pub fn get_quantity(
    config: &JsonMap<String, Value>,
    path: &str,
) -> ScResult<JsonMap<String, Value>> {
    let (_group, _assembly, name) = _split(path)?;
    let bucket = _bucket(config, path)?;
    bucket
        .get(&name)
        .and_then(Value::as_object)
        .cloned()
        .ok_or_else(|| ScError::KeyError(name))
}

// py: lathe_cam/physical_setup.py::_polygon_ok @ a3f1980b86c3
pub fn _polygon_ok(points: &Value) -> bool {
    let Some(arr) = points.as_array() else {
        return false;
    };
    if arr.len() < 3 {
        return false;
    }
    let mut parsed: Vec<(f64, f64)> = Vec::with_capacity(arr.len());
    for point in arr {
        let Some(p) = point.as_array() else {
            return false;
        };
        if p.len() != 2 || !p.iter().all(finite) {
            return false;
        }
        parsed.push((p[0].as_f64().unwrap(), p[1].as_f64().unwrap()));
    }
    let n = parsed.len();
    let area = py_sum_f64(
        (0..n).map(|i| {
            let a = parsed[i];
            let b = parsed[(i + 1) % n];
            a.0 * b.1 - a.1 * b.0
        }),
        0.0,
    )
    .abs()
        / 2.0;
    area > 1e-10
}

// py: lathe_cam/physical_setup.py::_store_value @ 4e8163edfebb
pub fn _store_value(name: &str, value: &Value) -> ScResult<Value> {
    if matches!(name, "holder_clearance_envelope" | "cutting_polygon") {
        if !_polygon_ok(value) {
            return Err(ScError::ValueError(format!(
                "{name} must be a finite polygon"
            )));
        }
        let pts: Vec<Value> = value
            .as_array()
            .unwrap()
            .iter()
            .map(|pt| {
                let p = pt.as_array().unwrap();
                Value::Array(vec![
                    Value::from(p[0].as_f64().unwrap()),
                    Value::from(p[1].as_f64().unwrap()),
                ])
            })
            .collect();
        return Ok(Value::Array(pts));
    }
    if matches!(
        name,
        "reference_point"
            | "hand"
            | "t_code"
            | "approach"
            | "profile_kind"
            | "work_offset"
            | "material_suitability"
            | "holder_id"
            | "holder_orientation"
    ) {
        let Some(s) = value.as_str().filter(|s| !s.is_empty()) else {
            return Err(ScError::ValueError(format!("{name} must be named")));
        };
        if name == "hand" && !HANDS.contains(&s) {
            return Err(ScError::ValueError(
                "hand must be right_hand or left_hand".to_string(),
            ));
        }
        if name == "profile_kind" && !_PROFILE_KINDS.contains(&s) {
            return Err(ScError::ValueError(
                "profile_kind must be flat_tip or round_tip".to_string(),
            ));
        }
        return Ok(Value::from(s));
    }
    if name == "turret_station" {
        let Some(f) = (match value {
            Value::Number(n) => n.as_f64(),
            _ => None,
        }) else {
            return Err(ScError::ValueError(
                "turret_station must be an integer".to_string(),
            ));
        };
        if !f.is_finite() || f.fract() != 0.0 {
            return Err(ScError::ValueError(
                "turret_station must be an integer".to_string(),
            ));
        }
        return Ok(Value::from(f as i64));
    }
    if !finite(value) {
        return Err(ScError::ValueError(format!(
            "{name} must be a finite number"
        )));
    }
    Ok(Value::from(value.as_f64().unwrap()))
}

// py: lathe_cam/physical_setup.py::_invalidate @ 1a7c4677d7a2
pub fn _invalidate(config: &mut JsonMap<String, Value>, path: &str) {
    if let Some(quals) = config
        .get_mut("qualifications")
        .and_then(Value::as_object_mut)
    {
        for record_val in quals.values_mut() {
            if let Some(record) = record_val.as_object_mut() {
                let consumed = record
                    .get("consumed_paths")
                    .and_then(Value::as_array)
                    .is_some_and(|arr| arr.iter().any(|p| p.as_str() == Some(path)));
                if consumed {
                    record.insert("valid".to_string(), Value::from(false));
                    record.insert("revalidation_required".to_string(), Value::from(true));
                    record.insert("physical_machine_ready".to_string(), Value::from(false));
                }
            }
        }
    }
}

// py: lathe_cam/physical_setup.py::_copy_path @ e66e2c547f76
pub fn _copy_path(config: &JsonMap<String, Value>, path: &str) -> ScResult<JsonMap<String, Value>> {
    _copy_path_owned(config.clone(), path)
}

/// `_copy_path` for a caller that replaces its configuration with the result (all callers in Python do:
/// `config = set_quantity(config, ...)`). Python shares every unchanged part with the old configuration and
/// copies only the containers on `path`; the old one is not read again, so a change in place gives the same
/// result without the deep copy of the 1500+ tool catalogue (step-classifier#172).
pub fn _copy_path_owned(
    config: JsonMap<String, Value>,
    path: &str,
) -> ScResult<JsonMap<String, Value>> {
    let (group, assembly_id, _name) = _split(path)?;
    if group == "tools" {
        let has_tool = config
            .get("tools")
            .and_then(Value::as_object)
            .is_some_and(|t| t.contains_key(&assembly_id));
        if !has_tool {
            return Err(ScError::ValueError(format!(
                "no physical tool {assembly_id}"
            )));
        }
    }
    let mut updated = config;
    if !updated.get("qualifications").is_some_and(Value::is_object) {
        updated.insert("qualifications".to_string(), Value::Object(JsonMap::new()));
    }
    Ok(updated)
}

// py: lathe_cam/physical_setup.py::set_quantity @ 07fca264322c
pub fn set_quantity(
    config: &JsonMap<String, Value>,
    path: &str,
    value: &Value,
    state: &str,
    source: &str,
    basis: Option<&str>,
) -> ScResult<JsonMap<String, Value>> {
    set_quantity_owned(config.clone(), path, value, state, source, basis)
}

/// `set_quantity` for a caller that replaces its configuration with the result (see `_copy_path_owned`).
pub fn set_quantity_owned(
    config: JsonMap<String, Value>,
    path: &str,
    value: &Value,
    state: &str,
    source: &str,
    basis: Option<&str>,
) -> ScResult<JsonMap<String, Value>> {
    if !USABLE.contains(&state) {
        return Err(ScError::ValueError(
            "a configured value must be assumed, measured, or verified".to_string(),
        ));
    }
    if source.is_empty() {
        return Err(ScError::ValueError(
            "configuration source required".to_string(),
        ));
    }
    let (group, _assembly, name) = _split(path)?;
    let unit = match group.as_str() {
        "tools" => lookup_unit(_TOOL_UNITS, &name).flatten(),
        "machine" => lookup_unit(_MACHINE_UNITS, &name).flatten(),
        "setup" => lookup_unit(_SETUP_UNITS, &name).flatten(),
        _ => None,
    };
    let stored = _store_value(&name, value)?;
    let default_basis = match state {
        "assumed" => "configured_assumption",
        "measured" => "operator_measurement",
        "verified" => "independent_verification",
        _ => "configured_assumption",
    };
    let effective_basis = basis.filter(|s| !s.is_empty()).unwrap_or(default_basis);
    let mut updated = _copy_path_owned(config, path)?;
    bucket_mut(&mut updated, path)?.insert(
        name,
        Value::Object(_stated(stored, state, unit, effective_basis, source)),
    );
    let rev = updated.get("revision").and_then(Value::as_i64).unwrap_or(0) + 1;
    updated.insert("revision".to_string(), Value::from(rev));
    _invalidate(&mut updated, path);
    Ok(updated)
}

// py: lathe_cam/physical_setup.py::clear_quantity @ 3c6e444c2a69
pub fn clear_quantity(
    config: &JsonMap<String, Value>,
    path: &str,
) -> ScResult<JsonMap<String, Value>> {
    let (group, _assembly, name) = _split(path)?;
    let unit = match group.as_str() {
        "tools" => lookup_unit(_TOOL_UNITS, &name).flatten(),
        "machine" => lookup_unit(_MACHINE_UNITS, &name).flatten(),
        "setup" => lookup_unit(_SETUP_UNITS, &name).flatten(),
        _ => None,
    };
    let mut updated = config.clone();
    bucket_mut(&mut updated, path)?.insert(name, Value::Object(_unknown(unit)));
    let rev = updated.get("revision").and_then(Value::as_i64).unwrap_or(0) + 1;
    updated.insert("revision".to_string(), Value::from(rev));
    _invalidate(&mut updated, path);
    Ok(updated)
}

// py: lathe_cam/physical_setup.py::_usable @ 933e66e10eb6
pub fn _usable(field: Option<&JsonMap<String, Value>>) -> bool {
    let Some(f) = field else {
        return false;
    };
    !f.is_empty()
        && f.get("state")
            .and_then(Value::as_str)
            .is_some_and(|s| USABLE.contains(&s))
        && f.get("value").is_some_and(|v| !v.is_null())
}

// py: lathe_cam/physical_setup.py::_read @ 58879dcd6ace
pub fn _read<'a>(
    config: &'a JsonMap<String, Value>,
    path: &str,
) -> ScResult<&'a JsonMap<String, Value>> {
    let (_group, _assembly, name) = _split(path)?;
    let bucket = _bucket(config, path)?;
    bucket
        .get(&name)
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError(name))
}

// py: lathe_cam/physical_setup.py::binding_sha256 @ d315c8b789d2
pub fn binding_sha256(config: &JsonMap<String, Value>, paths: &[String]) -> ScResult<String> {
    let mut payload = JsonMap::new();
    for path in paths {
        payload.insert(path.clone(), Value::Object(_read(config, path)?.clone()));
    }
    let dumped = py_json_dumps(&Value::Object(payload), true, None, true);
    Ok(py_sha256_hex(dumped.as_bytes()))
}

// py: lathe_cam/physical_setup.py::_cross @ 77c49f605b33
pub fn _cross(a: (f64, f64), b: (f64, f64), c: (f64, f64)) -> f64 {
    (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
}

// py: lathe_cam/physical_setup.py::_segments_hit @ dd192aeb5b6e
pub fn _segments_hit(a: (f64, f64), b: (f64, f64), c: (f64, f64), d: (f64, f64)) -> bool {
    let left = _cross(c, d, a);
    let right = _cross(c, d, b);
    let near = _cross(a, b, c);
    let far = _cross(a, b, d);
    left * right < 0.0 && near * far < 0.0
}

// py: lathe_cam/physical_setup.py::_inside @ 7016d07d01e3
pub fn _inside(point: (f64, f64), polygon: &[(f64, f64)]) -> bool {
    let mut hit = false;
    let (x, y) = point;
    let n = polygon.len();
    for i in 0..n {
        let start = polygon[i];
        let end = polygon[(i + 1) % n];
        if (start.1 > y) != (end.1 > y) {
            let crossing = (end.0 - start.0) * (y - start.1) / (end.1 - start.1) + start.0;
            if x < crossing {
                hit = !hit;
            }
        }
    }
    hit
}

// py: lathe_cam/physical_setup.py::_overlaps @ df8872222548
pub fn _overlaps(left: &[(f64, f64)], right: &[(f64, f64)]) -> bool {
    let nl = left.len();
    let nr = right.len();
    for i in 0..nl {
        let a = left[i];
        let b = left[(i + 1) % nl];
        for j in 0..nr {
            let c = right[j];
            let d = right[(j + 1) % nr];
            if _segments_hit(a, b, c, d) {
                return true;
            }
        }
    }
    left.iter().any(|&p| _inside(p, right)) || right.iter().any(|&p| _inside(p, left))
}

// py: lathe_cam/physical_setup.py::_point_segment_distance @ f092eefb73c3
pub fn _point_segment_distance(point: (f64, f64), start: (f64, f64), end: (f64, f64)) -> f64 {
    let vx = end.0 - start.0;
    let vy = end.1 - start.1;
    let length = vx * vx + vy * vy;
    if length <= 1e-18 {
        return sc_py::py_hypot(point.0 - start.0, point.1 - start.1);
    }
    let scale = (((point.0 - start.0) * vx + (point.1 - start.1) * vy) / length)
        .min(1.0)
        .max(0.0);
    sc_py::py_hypot(
        point.0 - (start.0 + scale * vx),
        point.1 - (start.1 + scale * vy),
    )
}

// py: lathe_cam/physical_setup.py::_distance_to_polygon @ 2aaf07faa9d5
pub fn _distance_to_polygon(point: (f64, f64), polygon: &[(f64, f64)]) -> f64 {
    if _inside(point, polygon) {
        return 0.0;
    }
    let n = polygon.len();
    (0..n)
        .map(|i| _point_segment_distance(point, polygon[i], polygon[(i + 1) % n]))
        .fold(f64::INFINITY, f64::min)
}

// py: lathe_cam/physical_setup.py::_shank_paths @ abd2eb7c0cac
pub fn _shank_paths(tool: &JsonMap<String, Value>) -> Vec<&'static str> {
    let fields = tool.get("fields").and_then(Value::as_object);
    let shank_dia = fields
        .and_then(|f| f.get("shank_diameter_mm"))
        .and_then(Value::as_object);
    if _usable(shank_dia) {
        vec!["shank_diameter_mm", "max_boring_bar_od_mm"]
    } else {
        vec![
            "shank_width_mm",
            "shank_height_mm",
            "external_shank_width_mm",
            "external_shank_height_mm",
        ]
    }
}

// py: lathe_cam/physical_setup.py::_tool_path @ 7c51fec745aa
pub fn _tool_path(assembly_id: &str, name: &str) -> String {
    format!("tools.{assembly_id}.{name}")
}

// py: lathe_cam/physical_setup.py::_place_holder @ b0e21ca8975a
pub fn _place_holder(
    local: &[(f64, f64)],
    tip: (f64, f64),
    projection: f64,
    centre_height: f64,
    hand: &str,
    x_offset: f64,
    z_offset: f64,
) -> Vec<(f64, f64)> {
    let sign = if hand == "left_hand" { -1.0 } else { 1.0 };
    local
        .iter()
        .map(|&(local_z, local_r)| {
            (
                tip.0 + z_offset - projection + sign * local_z,
                tip.1 + x_offset / 2.0 + local_r - centre_height.abs(),
            )
        })
        .collect()
}

// py: lathe_cam/physical_setup.py::_shank_polygon @ 7480b4d5eb3f
pub fn _shank_polygon(
    tool_fields: &JsonMap<String, Value>,
    tip: (f64, f64),
    projection: f64,
    centre_height: f64,
    hand: &str,
    x_offset: f64,
    z_offset: f64,
) -> ScResult<Vec<(f64, f64)>> {
    let sign = if hand == "left_hand" { -1.0 } else { 1.0 };
    let origin_z = tip.0 + z_offset - projection;
    let origin_r = tip.1 + x_offset / 2.0 - centre_height.abs();
    let diameter = tool_fields
        .get("shank_diameter_mm")
        .and_then(Value::as_object);
    if _usable(diameter) {
        let dia_val = diameter
            .unwrap()
            .get("value")
            .ok_or_else(|| ScError::KeyError("value".to_string()))?;
        let radius = as_f64_strict(dia_val)? / 2.0;
        return Ok(vec![
            (origin_z, origin_r - radius),
            (origin_z - sign * radius, origin_r - radius),
            (origin_z - sign * radius, origin_r + radius),
            (origin_z, origin_r + radius),
        ]);
    }
    let width = as_f64_strict(
        tool_fields
            .get("shank_width_mm")
            .and_then(Value::as_object)
            .and_then(|m| m.get("value"))
            .ok_or_else(|| ScError::KeyError("shank_width_mm".to_string()))?,
    )?;
    let height = as_f64_strict(
        tool_fields
            .get("shank_height_mm")
            .and_then(Value::as_object)
            .and_then(|m| m.get("value"))
            .ok_or_else(|| ScError::KeyError("shank_height_mm".to_string()))?,
    )?;
    Ok(vec![
        (origin_z, origin_r),
        (origin_z - sign * width, origin_r),
        (origin_z - sign * width, origin_r + height),
        (origin_z, origin_r + height),
    ])
}

// py: lathe_cam/physical_setup.py::_qualification_claim @ ecadab53d697
pub fn _qualification_claim(floor: &str) -> &'static str {
    if floor == "assumed" {
        return "forbidden";
    }
    if floor == "measured" {
        return "pending";
    }
    if floor == "verified" {
        return "eligible";
    }
    "blocked"
}

// py: lathe_cam/physical_setup.py::validate_collision_reach @ bd30d97b74d1
pub fn validate_collision_reach(
    config: &JsonMap<String, Value>,
    demand: &JsonMap<String, Value>,
    gates: Option<&JsonMap<String, Value>>,
) -> ScResult<JsonMap<String, Value>> {
    let assembly_id = demand.get("assembly_id").and_then(Value::as_str);
    let tool = assembly_id.and_then(|aid| {
        config
            .get("tools")
            .and_then(Value::as_object)
            .and_then(|t| t.get(aid))
            .and_then(Value::as_object)
    });
    let stock = demand.get("stock_polygon");
    let tip = demand.get("tip_zr").and_then(Value::as_array);
    let required = demand.get("required_reach_mm");
    let demand_ok = tool.is_some()
        && stock.is_some_and(_polygon_ok)
        && tip.is_some_and(|t| t.len() == 2 && t.iter().all(finite))
        && required.is_some_and(finite);
    if !demand_ok {
        return Ok(_blocked(
            "collision_reach_demand_incomplete",
            &[],
            "blocked",
            None,
        ));
    }
    let assembly_id = assembly_id.unwrap();
    let tool = tool.unwrap();
    let tip_arr = tip.unwrap();
    let tip_point = (tip_arr[0].as_f64().unwrap(), tip_arr[1].as_f64().unwrap());
    let stock_polygon = value_to_polygon_pts(stock.unwrap())?;
    let required_f = required.unwrap().as_f64().unwrap();

    let mut paths: Vec<String> = Vec::new();
    for &name in _COLLISION_FIELDS {
        if has_key(_SETUP_UNITS, name) {
            paths.push(format!("setup.{name}"));
        } else if has_key(_MACHINE_UNITS, name) {
            paths.push(format!("machine.{name}"));
        } else {
            paths.push(_tool_path(assembly_id, name));
        }
    }
    for name in _shank_paths(tool) {
        if has_key(_TOOL_UNITS, name) {
            paths.push(_tool_path(assembly_id, name));
        } else {
            paths.push(format!("machine.{name}"));
        }
    }
    let mut unknown: Vec<String> = Vec::new();
    for path in &paths {
        if !_usable(Some(_read(config, path)?)) {
            unknown.push(path.clone());
        }
    }
    if !unknown.is_empty() {
        return Ok(_blocked(
            "required_geometry_unknown",
            &paths,
            "blocked",
            Some(&unknown),
        ));
    }

    let fields = tool
        .get("fields")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("fields".to_string()))?;
    let mut values: JsonMap<String, Value> = JsonMap::new();
    for &name in _COLLISION_FIELDS {
        if has_key(_TOOL_UNITS, name) {
            let v = _read(config, &_tool_path(assembly_id, name))?
                .get("value")
                .cloned()
                .unwrap_or(Value::Null);
            values.insert(name.to_string(), v);
        }
    }
    values.insert(
        "x_offset_mm".to_string(),
        _read(config, "setup.x_offset_mm")?
            .get("value")
            .cloned()
            .unwrap_or(Value::Null),
    );
    values.insert(
        "z_offset_mm".to_string(),
        _read(config, "setup.z_offset_mm")?
            .get("value")
            .cloned()
            .unwrap_or(Value::Null),
    );

    let floor = _evidence_floor(config, &paths)?;
    let mut issues: Vec<Value> = Vec::new();
    let reach_mm = as_f64_strict(&values["reach_mm"])?;
    if reach_mm + 1e-9 < required_f {
        let mut iss = JsonMap::new();
        iss.insert("code".to_string(), Value::from("reach_insufficient"));
        iss.insert("reach_mm".to_string(), values["reach_mm"].clone());
        iss.insert("required_reach_mm".to_string(), Value::from(required_f));
        issues.push(Value::Object(iss));
    }
    let holder_local = value_to_polygon_pts(&values["holder_clearance_envelope"])?;
    let projection = as_f64_strict(&values["projection_mm"])?;
    let centre_height = as_f64_strict(&values["centre_height_mm"])?;
    let hand = values["hand"].as_str().unwrap_or("");
    let x_offset = as_f64_strict(&values["x_offset_mm"])?;
    let z_offset = as_f64_strict(&values["z_offset_mm"])?;

    let holder = _place_holder(
        &holder_local,
        tip_point,
        projection,
        centre_height,
        hand,
        x_offset,
        z_offset,
    );
    let shank = _shank_polygon(
        fields,
        tip_point,
        projection,
        centre_height,
        hand,
        x_offset,
        z_offset,
    )?;
    if _overlaps(&holder, &stock_polygon) {
        let mut iss = JsonMap::new();
        iss.insert("code".to_string(), Value::from("holder_collision"));
        issues.push(Value::Object(iss));
    }
    if _overlaps(&shank, &stock_polygon) {
        let mut iss = JsonMap::new();
        iss.insert("code".to_string(), Value::from("shank_collision"));
        issues.push(Value::Object(iss));
    }
    let nose_radius = as_f64_strict(&values["nose_radius_mm"])?;
    if values.get("reference_point").and_then(Value::as_str) == Some("nose_centre")
        && _distance_to_polygon(tip_point, &stock_polygon) + 1e-9 < nose_radius
    {
        let mut iss = JsonMap::new();
        iss.insert("code".to_string(), Value::from("nose_collision"));
        iss.insert(
            "nose_radius_mm".to_string(),
            values["nose_radius_mm"].clone(),
        );
        issues.push(Value::Object(iss));
    }
    let shank_dia_field = fields.get("shank_diameter_mm").and_then(Value::as_object);
    if _usable(shank_dia_field) {
        let pocket = as_f64_strict(
            _read(config, "machine.max_boring_bar_od_mm")?
                .get("value")
                .ok_or_else(|| ScError::KeyError("value".to_string()))?,
        )?;
        let dia_v = as_f64_strict(
            shank_dia_field
                .unwrap()
                .get("value")
                .ok_or_else(|| ScError::KeyError("value".to_string()))?,
        )?;
        if dia_v > pocket + 1e-9 {
            let mut iss = JsonMap::new();
            iss.insert("code".to_string(), Value::from("shank_exceeds_turret_bore"));
            issues.push(Value::Object(iss));
        }
    } else {
        let width = as_f64_strict(
            fields
                .get("shank_width_mm")
                .and_then(Value::as_object)
                .and_then(|m| m.get("value"))
                .ok_or_else(|| ScError::KeyError("shank_width_mm".to_string()))?,
        )?;
        let height = as_f64_strict(
            fields
                .get("shank_height_mm")
                .and_then(Value::as_object)
                .and_then(|m| m.get("value"))
                .ok_or_else(|| ScError::KeyError("shank_height_mm".to_string()))?,
        )?;
        let pocket_w = as_f64_strict(
            _read(config, "machine.external_shank_width_mm")?
                .get("value")
                .ok_or_else(|| ScError::KeyError("value".to_string()))?,
        )?;
        let pocket_h = as_f64_strict(
            _read(config, "machine.external_shank_height_mm")?
                .get("value")
                .ok_or_else(|| ScError::KeyError("value".to_string()))?,
        )?;
        if width > pocket_w + 1e-9 || height > pocket_h + 1e-9 {
            let mut iss = JsonMap::new();
            iss.insert(
                "code".to_string(),
                Value::from("shank_exceeds_turret_pocket"),
            );
            issues.push(Value::Object(iss));
        }
    }
    let placed_r = tip_point.1 + x_offset / 2.0;
    let placed_z = tip_point.0 + z_offset;
    let x_travel = as_f64_strict(
        _read(config, "machine.x_travel_mm")?
            .get("value")
            .ok_or_else(|| ScError::KeyError("value".to_string()))?,
    )?;
    let z_travel = as_f64_strict(
        _read(config, "machine.z_travel_mm")?
            .get("value")
            .ok_or_else(|| ScError::KeyError("value".to_string()))?,
    )?;
    if placed_r < -1e-9
        || placed_r > x_travel + 1e-9
        || placed_z < -1e-9
        || placed_z > z_travel + 1e-9
    {
        let mut iss = JsonMap::new();
        iss.insert("code".to_string(), Value::from("setup_outside_travel"));
        iss.insert(
            "placed_zr".to_string(),
            Value::Array(vec![Value::from(placed_z), Value::from(placed_r)]),
        );
        issues.push(Value::Object(iss));
    }

    let gates_passed =
        gates.is_some_and(|g| g.get("physical_machine_ready") == Some(&Value::Bool(true)));
    let floor_usable = USABLE.contains(&floor.as_str());
    let ready = gates_passed && floor_usable && issues.is_empty();
    let mut consumed = JsonMap::new();
    for path in &paths {
        consumed.insert(
            path.clone(),
            _read(config, path)?
                .get("value")
                .cloned()
                .unwrap_or(Value::Null),
        );
    }
    let sha = binding_sha256(config, &paths)?;
    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::from(issues.is_empty()));
    out.insert(
        "status".to_string(),
        Value::from(if issues.is_empty() {
            "passed"
        } else {
            "failed"
        }),
    );
    out.insert("issues".to_string(), Value::Array(issues));
    out.insert(
        "consumed_paths".to_string(),
        Value::Array(paths.into_iter().map(Value::from).collect()),
    );
    out.insert("consumed".to_string(), Value::Object(consumed));
    out.insert("evidence_floor".to_string(), Value::from(floor.as_str()));
    out.insert(
        "physical_qualification".to_string(),
        Value::from(_qualification_claim(&floor)),
    );
    out.insert("physical_machine_ready".to_string(), Value::from(ready));
    out.insert("simulation_allowed".to_string(), Value::from(floor_usable));
    out.insert("configuration_sha256".to_string(), Value::from(sha));
    out.insert("revalidation_required".to_string(), Value::from(false));
    out.insert("valid".to_string(), Value::from(true));
    Ok(out)
}

// py: lathe_cam/physical_setup.py::_blocked @ f651ee7ae0f4
pub fn _blocked(
    code: &str,
    paths: &[String],
    claim: &str,
    unknown: Option<&[String]>,
) -> JsonMap<String, Value> {
    let mut iss = JsonMap::new();
    iss.insert("code".to_string(), Value::from(code));
    iss.insert(
        "unknown".to_string(),
        Value::Array(
            unknown
                .unwrap_or(&[])
                .iter()
                .cloned()
                .map(Value::from)
                .collect(),
        ),
    );
    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::from(false));
    out.insert("status".to_string(), Value::from("unresolved"));
    out.insert("issues".to_string(), Value::Array(vec![Value::Object(iss)]));
    out.insert(
        "consumed_paths".to_string(),
        Value::Array(paths.iter().cloned().map(Value::from).collect()),
    );
    out.insert("consumed".to_string(), Value::Object(JsonMap::new()));
    out.insert("evidence_floor".to_string(), Value::from("unknown"));
    out.insert("physical_qualification".to_string(), Value::from(claim));
    out.insert("physical_machine_ready".to_string(), Value::from(false));
    out.insert("simulation_allowed".to_string(), Value::from(false));
    out.insert("configuration_sha256".to_string(), Value::Null);
    out.insert("revalidation_required".to_string(), Value::from(false));
    out.insert("valid".to_string(), Value::from(false));
    out
}

// py: lathe_cam/physical_setup.py::_evidence_floor @ 7c8938d36828
pub fn _evidence_floor(config: &JsonMap<String, Value>, paths: &[String]) -> ScResult<String> {
    let rank = |s: Option<&str>| -> i32 {
        match s {
            Some("unknown") => 0,
            Some("assumed") => 1,
            Some("measured") => 2,
            Some("verified") => 3,
            _ => 0,
        }
    };
    let mut floor = "verified".to_string();
    for path in paths {
        let state = _read(config, path)?.get("state").and_then(Value::as_str);
        if rank(state) < rank(Some(&floor)) {
            floor = state.unwrap_or("unknown").to_string();
        }
    }
    Ok(floor)
}

// py: lathe_cam/physical_setup.py::remember_qualification @ b490889754c4
pub fn remember_qualification(
    config: &JsonMap<String, Value>,
    result: &JsonMap<String, Value>,
) -> ScResult<JsonMap<String, Value>> {
    let Some(sha) = result
        .get("configuration_sha256")
        .filter(|v| value_truthy(v))
        .and_then(Value::as_str)
    else {
        return Err(ScError::ValueError(
            "only a completed collision/reach check can be remembered".to_string(),
        ));
    };
    let mut updated = config.clone();
    let mut rec = JsonMap::new();
    rec.insert("configuration_sha256".to_string(), Value::from(sha));
    rec.insert(
        "consumed_paths".to_string(),
        result
            .get("consumed_paths")
            .cloned()
            .unwrap_or_else(|| Value::Array(Vec::new())),
    );
    rec.insert(
        "ok".to_string(),
        result.get("ok").cloned().unwrap_or(Value::Null),
    );
    rec.insert(
        "status".to_string(),
        result.get("status").cloned().unwrap_or(Value::Null),
    );
    rec.insert(
        "evidence_floor".to_string(),
        result.get("evidence_floor").cloned().unwrap_or(Value::Null),
    );
    rec.insert(
        "physical_qualification".to_string(),
        result
            .get("physical_qualification")
            .cloned()
            .unwrap_or(Value::Null),
    );
    rec.insert(
        "physical_machine_ready".to_string(),
        result
            .get("physical_machine_ready")
            .cloned()
            .unwrap_or(Value::Null),
    );
    rec.insert("valid".to_string(), Value::from(true));
    rec.insert("revalidation_required".to_string(), Value::from(false));
    let quals = updated
        .entry("qualifications".to_string())
        .or_insert_with(|| Value::Object(JsonMap::new()));
    if let Some(qmap) = quals.as_object_mut() {
        qmap.insert(sha.to_string(), Value::Object(rec));
    }
    Ok(updated)
}

// py: lathe_cam/physical_setup.py::qualification_status @ b37d9df7dab2
pub fn qualification_status(
    config: &JsonMap<String, Value>,
    sha: &str,
) -> ScResult<JsonMap<String, Value>> {
    let record = config
        .get("qualifications")
        .and_then(Value::as_object)
        .and_then(|q| q.get(sha))
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError(sha.to_string()))?;
    let consumed_paths: Vec<String> = record
        .get("consumed_paths")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("consumed_paths".to_string()))?
        .iter()
        .filter_map(|v| v.as_str().map(ToString::to_string))
        .collect();
    let current = binding_sha256(config, &consumed_paths)?;
    let stored_sha = record.get("configuration_sha256").and_then(Value::as_str);
    let reval = record
        .get("revalidation_required")
        .map(value_truthy)
        .unwrap_or(false);
    if stored_sha != Some(current.as_str()) || reval {
        let mut stale = record.clone();
        stale.insert("valid".to_string(), Value::from(false));
        stale.insert("revalidation_required".to_string(), Value::from(true));
        stale.insert("physical_machine_ready".to_string(), Value::from(false));
        return Ok(stale);
    }
    Ok(record.clone())
}

// py: lathe_cam/physical_setup.py::synthetic_tool_qualification @ 46876370ae94
pub fn synthetic_tool_qualification(
    tool: &ToolContract,
    requirements: &JsonMap<String, Value>,
) -> ScResult<JsonMap<String, Value>> {
    if !_synthetic(&ToolRef::Contract(tool)) {
        return Err(ScError::ValueError(
            "synthetic qualification does not accept a physical TL460 tool".to_string(),
        ));
    }
    let mut result = evaluate_tool_requirements(tool, requirements);
    result.insert("physical_machine_ready".to_string(), Value::from(false));
    Ok(result)
}

// py: lathe_cam/physical_setup.py::configure_tool @ 42d4113b2d3b
pub fn configure_tool(
    config: &JsonMap<String, Value>,
    assembly_id: &str,
    values: &JsonMap<String, Value>,
    state: &str,
    source: Option<&str>,
    basis: Option<&str>,
) -> ScResult<JsonMap<String, Value>> {
    let has_tool = config
        .get("tools")
        .and_then(Value::as_object)
        .is_some_and(|t| t.contains_key(assembly_id));
    if !has_tool {
        return Err(ScError::ValueError(format!(
            "no catalogue tool {assembly_id}"
        )));
    }
    if !USABLE.contains(&state) {
        return Err(ScError::ValueError(
            "a configured value must be assumed, measured, or verified".to_string(),
        ));
    }
    if matches!(state, "measured" | "verified")
        && source.is_none_or(|s| s.is_empty() || _ASSUMPTION_SOURCES.contains(&s))
    {
        return Err(ScError::ValueError(
            "measured or verified configuration requires a measurement source".to_string(),
        ));
    }
    let origin = source
        .filter(|s| !s.is_empty())
        .unwrap_or("job configuration assumption");
    let mut updated = config.clone();
    for (name, value) in values {
        if !has_key(_TOOL_UNITS, name) {
            return Err(ScError::ValueError(format!(
                "unknown configurable field {name}"
            )));
        }
        updated = set_quantity_owned(
            updated,
            &format!("tools.{assembly_id}.{name}"),
            value,
            state,
            origin,
            basis,
        )?;
    }
    Ok(updated)
}

// py: lathe_cam/physical_setup.py::_synthetic @ 27008a49ce57
pub fn _synthetic(tool: &ToolRef<'_>) -> bool {
    match tool {
        ToolRef::Dict(map) => matches!(
            map.get("basis").and_then(Value::as_str),
            Some("synthetic" | "synthetic_geometry_tool" | "development" | "diagnostic")
        ),
        ToolRef::Contract(contract) => {
            let text = contract.source.path.as_str();
            text.starts_with("independent_test_declaration") || text.contains("synthetic")
        }
    }
}
