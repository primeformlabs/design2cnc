//! Wire EDM and sinker EDM: the machine input and the fit checks (step-classifier#89, d2o#797).

use std::collections::BTreeSet;

use sc_py::{py_round, py_sorted_by_key, IndexMap, JsonMap, PyFloat, Value};

use crate::boundary_extent::boundary_interval;
use crate::models::StepGeometry;
use crate::profile_geometry::{cross, dot, sub, transverse_frame, unit};

pub const CAPABILITY: &str = "edm_v1";
pub const EDM_VERSION: &str = "edm_fit_checks/v1";
pub const MACHINES_SCHEMA: &str = "d2o/classifier-edm-machines/v1";
pub const WIRE_EDM: &str = "wire_edm";
pub const SINKER_EDM: &str = "sinker_edm";
pub const MACHINE_TYPES: &[&str] = &[WIRE_EDM, SINKER_EDM];
const _FIT_TOLERANCE_MM: f64 = 1e-6;

pub const REQUIRED_WIRE_VALUES: &[&str] = &["travels.x", "travels.y", "max_workpiece_height"];
pub const REQUIRED_SINKER_VALUES: &[&str] = &[
    "travels.z",
    "tank_size.length",
    "tank_size.width",
    "tank_size.height",
];
pub const OPTIONAL_WIRE_VALUES: &[&str] = &[
    "travels.z",
    "max_workpiece_weight",
    "table_size.length",
    "table_size.width",
    "max_taper_angle",
];
pub const OPTIONAL_SINKER_VALUES: &[&str] = &[
    "travels.x",
    "travels.y",
    "table_size.length",
    "table_size.width",
    "max_workpiece_weight",
    "max_electrode_weight",
];

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct EdmMachineInputError(pub String);

impl std::fmt::Display for EdmMachineInputError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for EdmMachineInputError {}

// py: classifier/edm.py::_positive @ 32b8992f4c90
pub fn _positive(value: Option<&Value>) -> Option<f64> {
    let v = value?;
    if v.is_boolean() {
        return None;
    }
    let number = match v {
        Value::Number(n) => n.as_f64()?,
        Value::String(s) => s.trim().parse::<f64>().ok()?,
        _ => return None,
    };
    if number.is_finite() && number > 0.0 {
        Some(number)
    } else {
        None
    }
}

// py: classifier/edm.py::_value @ 0cdac6f6f593
pub fn _value(values: &JsonMap<String, Value>, path: &str) -> Option<f64> {
    let mut parts = path.split('.');
    let first = parts.next()?;
    let mut current: &Value = values.get(first)?;
    for key in parts {
        let obj = current.as_object()?;
        current = obj.get(key)?;
    }
    _positive(Some(current))
}

// py: classifier/edm.py::parse_edm_machines @ 9d796d893632
pub fn parse_edm_machines(
    raw: Option<&Value>,
) -> Result<Option<IndexMap<String, Vec<JsonMap<String, Value>>>>, EdmMachineInputError> {
    let Some(raw_val) = raw else {
        return Ok(None);
    };
    if raw_val.is_null() || raw_val.as_str() == Some("") {
        return Ok(None);
    }
    let parsed_storage: Value;
    let obj_val: &Value = if let Some(s) = raw_val.as_str() {
        parsed_storage = serde_json::from_str(s)
            .map_err(|_| EdmMachineInputError("machines must be a JSON object".to_string()))?;
        &parsed_storage
    } else {
        raw_val
    };
    let Some(map) = obj_val.as_object() else {
        return Err(EdmMachineInputError(
            "machines must be a JSON object".to_string(),
        ));
    };
    let mut parsed: IndexMap<String, Vec<JsonMap<String, Value>>> = IndexMap::new();
    for &machine_type in MACHINE_TYPES {
        let Some(rows_val) = map.get(machine_type) else {
            continue;
        };
        let Some(rows) = rows_val.as_array() else {
            return Err(EdmMachineInputError(format!(
                "machines.{machine_type} must be a list"
            )));
        };
        let mut machines = Vec::with_capacity(rows.len());
        for (index, row) in rows.iter().enumerate() {
            machines.push(_machine(machine_type, index, row)?);
        }
        parsed.insert(machine_type.to_string(), machines);
    }
    Ok(Some(parsed))
}

// py: classifier/edm.py::_machine @ 79936328312c
pub fn _machine(
    machine_type: &str,
    index: usize,
    row: &Value,
) -> Result<JsonMap<String, Value>, EdmMachineInputError> {
    let where_str = format!("machines.{machine_type}[{index}]");
    let Some(row_obj) = row.as_object() else {
        return Err(EdmMachineInputError(format!(
            "{where_str} must be an object"
        )));
    };
    let id_str = match row_obj.get("id") {
        Some(Value::String(s)) if !s.trim().is_empty() => s.clone(),
        Some(Value::Number(n)) => {
            if let Some(i) = n.as_i64() {
                i.to_string()
            } else if let Some(u) = n.as_u64() {
                u.to_string()
            } else {
                return Err(EdmMachineInputError(format!("{where_str}.id is required")));
            }
        }
        _ => return Err(EdmMachineInputError(format!("{where_str}.id is required"))),
    };
    let empty_vals = JsonMap::new();
    let values = match row_obj.get("values") {
        None => &empty_vals,
        Some(v) => v
            .as_object()
            .ok_or_else(|| EdmMachineInputError(format!("{where_str}.values must be an object")))?,
    };
    let (required, optional) = if machine_type == WIRE_EDM {
        (REQUIRED_WIRE_VALUES, OPTIONAL_WIRE_VALUES)
    } else {
        (REQUIRED_SINKER_VALUES, OPTIONAL_SINKER_VALUES)
    };
    let mut read_vals = JsonMap::new();
    let mut missing: Vec<Value> = Vec::new();
    for &path in required {
        if let Some(val) = _value(values, path) {
            read_vals.insert(path.to_string(), serde_json::json!(val));
        } else {
            missing.push(Value::String(path.to_string()));
        }
    }
    for &path in optional {
        if let Some(val) = _value(values, path) {
            read_vals.insert(path.to_string(), serde_json::json!(val));
        }
    }
    if machine_type == WIRE_EDM {
        if let Some(diameters) = values.get("wire_diameters").and_then(|v| v.as_array()) {
            let mut set: BTreeSet<PyFloat> = BTreeSet::new();
            for item in diameters {
                if let Some(d) = _positive(Some(item)) {
                    set.insert(PyFloat(d));
                }
            }
            let sorted_d: Vec<f64> = set.into_iter().map(|v| v.0).collect();
            read_vals.insert("wire_diameters".to_string(), serde_json::json!(sorted_d));
        }
    }
    let code_val = match row_obj.get("code") {
        Some(Value::String(s)) => Value::String(s.clone()),
        _ => Value::Null,
    };
    let mut machine = JsonMap::new();
    machine.insert("id".to_string(), Value::String(id_str));
    machine.insert("code".to_string(), code_val);
    machine.insert("values".to_string(), Value::Object(read_vals));
    machine.insert("missing".to_string(), Value::Array(missing));
    Ok(machine)
}

// py: classifier/edm.py::_fits_across @ b4972c50c7a6
pub fn _fits_across(across: &[f64], first: f64, second: f64) -> bool {
    let mut sorted_across = across.to_vec();
    sorted_across.sort_by(|a, b| PyFloat(*b).cmp(&PyFloat(*a)));
    let long_side = sorted_across[0];
    let short_side = sorted_across[1];
    let (room_long, room_short) = if first >= second {
        (first, second)
    } else {
        (second, first)
    };
    long_side <= room_long + _FIT_TOLERANCE_MM && short_side <= room_short + _FIT_TOLERANCE_MM
}

// py: classifier/edm.py::_wire_limits @ 89fdcb290dd7
pub fn _wire_limits(
    machine: &JsonMap<String, Value>,
    height: f64,
    across: &[f64],
    _depth: Option<f64>,
) -> Vec<String> {
    let values = machine["values"].as_object().unwrap();
    let tx = values["travels.x"].as_f64().unwrap();
    let ty = values["travels.y"].as_f64().unwrap();
    let max_h = values["max_workpiece_height"].as_f64().unwrap();
    let mut limits = Vec::new();
    if !_fits_across(across, tx, ty) {
        limits.push("travels.xy".to_string());
    }
    if height > max_h + _FIT_TOLERANCE_MM {
        limits.push("max_workpiece_height".to_string());
    }
    limits
}

// py: classifier/edm.py::_sinker_limits @ bdaa290dc5ef
pub fn _sinker_limits(
    machine: &JsonMap<String, Value>,
    height: f64,
    across: &[f64],
    depth: Option<f64>,
) -> Vec<String> {
    let values = machine["values"].as_object().unwrap();
    let tl = values["tank_size.length"].as_f64().unwrap();
    let tw = values["tank_size.width"].as_f64().unwrap();
    let th = values["tank_size.height"].as_f64().unwrap();
    let tz = values["travels.z"].as_f64().unwrap();
    let mut limits = Vec::new();
    if !_fits_across(across, tl, tw) {
        limits.push("tank_size.length_width".to_string());
    }
    if height > th + _FIT_TOLERANCE_MM {
        limits.push("tank_size.height".to_string());
    }
    match depth {
        None => limits.push("feature_depth_unknown".to_string()),
        Some(d) if d > tz + _FIT_TOLERANCE_MM => limits.push("travels.z".to_string()),
        _ => {}
    }
    limits
}

// py: classifier/edm.py::machine_fit @ c63fd694d470
pub fn machine_fit(
    machine_type: &str,
    machines: &[JsonMap<String, Value>],
    height: f64,
    across: &[f64],
    depth: Option<f64>,
) -> JsonMap<String, Value> {
    let mut checked: Vec<JsonMap<String, Value>> = Vec::new();
    let mut not_available: Vec<JsonMap<String, Value>> = Vec::new();
    let mut machine_ids: Vec<Value> = Vec::new();
    for machine in machines {
        let missing = machine
            .get("missing")
            .and_then(|v| v.as_array())
            .cloned()
            .unwrap_or_default();
        if !missing.is_empty() {
            let mut row = JsonMap::new();
            row.insert(
                "id".to_string(),
                machine.get("id").cloned().unwrap_or(Value::Null),
            );
            row.insert(
                "code".to_string(),
                machine.get("code").cloned().unwrap_or(Value::Null),
            );
            row.insert("missing".to_string(), Value::Array(missing));
            not_available.push(row);
            continue;
        }
        let limits = if machine_type == WIRE_EDM {
            _wire_limits(machine, height, across, depth)
        } else {
            _sinker_limits(machine, height, across, depth)
        };
        let fits = limits.is_empty();
        if fits {
            machine_ids.push(machine.get("id").cloned().unwrap_or(Value::Null));
        }
        let mut row = JsonMap::new();
        row.insert(
            "id".to_string(),
            machine.get("id").cloned().unwrap_or(Value::Null),
        );
        row.insert(
            "code".to_string(),
            machine.get("code").cloned().unwrap_or(Value::Null),
        );
        row.insert("fits".to_string(), Value::Bool(fits));
        row.insert("limits".to_string(), serde_json::json!(limits));
        checked.push(row);
    }
    let mut out = JsonMap::new();
    out.insert("machine_ids".to_string(), Value::Array(machine_ids));
    out.insert("machines".to_string(), serde_json::json!(checked));
    out.insert(
        "not_available".to_string(),
        serde_json::json!(not_available),
    );
    out
}

// py: classifier/edm.py::part_extent @ bf7013da5e29
pub fn part_extent(
    geometry: &StepGeometry,
    axis: Option<(f64, f64, f64)>,
) -> Option<JsonMap<String, Value>> {
    let axis = axis.and_then(unit)?;
    let along = boundary_interval(geometry, axis, None)?;
    let (f0, f1) = _edge_frame(geometry, axis).unwrap_or_else(|| transverse_frame(axis));
    let s0 = boundary_interval(geometry, f0, None)?;
    let s1 = boundary_interval(geometry, f1, None)?;
    let mut across = vec![py_round(s0.1 - s0.0, 6), py_round(s1.1 - s1.0, 6)];
    across.sort_by(|a, b| PyFloat(*b).cmp(&PyFloat(*a)));
    if across.iter().copied().fold(f64::INFINITY, f64::min) <= 0.0 {
        return None;
    }
    let mut out = JsonMap::new();
    out.insert(
        "along_axis".to_string(),
        serde_json::json!(py_round(along.1 - along.0, 6)),
    );
    out.insert("across".to_string(), serde_json::json!(across));
    out.insert(
        "axis".to_string(),
        serde_json::json!([
            py_round(axis.0, 9),
            py_round(axis.1, 9),
            py_round(axis.2, 9),
        ]),
    );
    Some(out)
}

// py: classifier/edm.py::_edge_frame @ db1a997f6bfc
pub fn _edge_frame(
    geometry: &StepGeometry,
    axis: (f64, f64, f64),
) -> Option<((f64, f64, f64), (f64, f64, f64))> {
    let sorted_edges = py_sorted_by_key(
        geometry.edge_features.iter().collect::<Vec<_>>(),
        |item| PyFloat(item.length),
        true,
    );
    for edge in sorted_edges {
        if edge.curve_type != "line" || edge.vertex_ids.len() != 2 {
            continue;
        }
        let Some(&v0) = geometry.vertex_points.get(&edge.vertex_ids[0]) else {
            continue;
        };
        let Some(&v1) = geometry.vertex_points.get(&edge.vertex_ids[1]) else {
            continue;
        };
        if let Some(direction) = unit(sub(v1, v0)) {
            if dot(direction, axis).abs() <= 1e-6 {
                return Some((direction, cross(axis, direction)));
            }
        }
    }
    None
}

// py: classifier/edm.py::flat_blank_size @ 2d4a821a34b0
pub fn flat_blank_size(
    geometry: &StepGeometry,
    unfold_details: Option<&JsonMap<String, Value>>,
) -> Option<JsonMap<String, Value>> {
    let thickness = _positive(unfold_details.and_then(|d| d.get("dominant_thickness")))?;
    let planes = py_sorted_by_key(
        geometry
            .face_features
            .iter()
            .filter(|face| face.surface_type == "plane" && face.normal.is_some())
            .collect::<Vec<_>>(),
        |face| PyFloat(face.area),
        true,
    );
    let extent = planes.first().and_then(|p| part_extent(geometry, p.normal));
    let (outline, source) = if let Some(ext) = extent {
        let arr: Vec<f64> = ext
            .get("across")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|x| x.as_f64()).collect())
            .unwrap_or_default();
        (arr, "plate_frame")
    } else if let (Some(bmin), Some(bmax)) = (geometry.bounds_min, geometry.bounds_max) {
        let mut sides = vec![bmax.0 - bmin.0, bmax.1 - bmin.1, bmax.2 - bmin.2];
        sides.sort_by(|a, b| PyFloat(*b).cmp(&PyFloat(*a)));
        (
            vec![py_round(sides[0], 6), py_round(sides[1], 6)],
            "bounding_box",
        )
    } else {
        return None;
    };
    let vol_val = match geometry.volume.filter(|&v| v.is_finite() && v > 0.0) {
        Some(v) => serde_json::json!(py_round(v, 3)),
        None => Value::Null,
    };
    let mut out = JsonMap::new();
    out.insert(
        "thickness_mm".to_string(),
        serde_json::json!(py_round(thickness, 6)),
    );
    out.insert("outline_mm".to_string(), serde_json::json!(outline));
    out.insert(
        "outline_source".to_string(),
        Value::String(source.to_string()),
    );
    out.insert("volume_mm3".to_string(), vol_val);
    Some(out)
}

// py: classifier/edm.py::with_wire_edm_fallback @ 44862ce8f924
pub fn with_wire_edm_fallback(
    fallback: &JsonMap<String, Value>,
    wire_machines: &[JsonMap<String, Value>],
    blank_confidence: Option<f64>,
) -> JsonMap<String, Value> {
    let blank_opt = fallback.get("blank").and_then(|v| v.as_object());
    let valid_blank = blank_opt.and_then(|blank| {
        let thickness = blank.get("thickness_mm").and_then(|v| v.as_f64())?;
        if thickness == 0.0 {
            return None;
        }
        let outline_arr = blank.get("outline_mm").and_then(|v| v.as_array())?;
        if outline_arr.is_empty() {
            return None;
        }
        let across: Option<Vec<f64>> = outline_arr.iter().map(|v| v.as_f64()).collect();
        Some((blank, thickness, across?))
    });
    let Some((blank, thickness, across)) = valid_blank else {
        let mut out = fallback.clone();
        let mut wire_edm = JsonMap::new();
        wire_edm.insert("machine_ids".to_string(), Value::Array(Vec::new()));
        wire_edm.insert("machines".to_string(), Value::Array(Vec::new()));
        wire_edm.insert("not_available".to_string(), Value::Array(Vec::new()));
        wire_edm.insert(
            "reason".to_string(),
            Value::String("blank_size_unknown".to_string()),
        );
        out.insert("wire_edm".to_string(), Value::Object(wire_edm));
        return out;
    };
    let fit = machine_fit(WIRE_EDM, wire_machines, thickness, &across, None);
    let has_fit = fit
        .get("machine_ids")
        .and_then(|v| v.as_array())
        .is_some_and(|a| !a.is_empty());
    if !has_fit {
        let mut out = fallback.clone();
        out.insert("wire_edm".to_string(), Value::Object(fit));
        return out;
    }
    let mut next_obj = JsonMap::new();
    for key in ["family", "status", "confidence", "evidence"] {
        next_obj.insert(
            key.to_string(),
            fallback.get(key).cloned().unwrap_or(Value::Null),
        );
    }
    let mut out = JsonMap::new();
    out.insert("family".to_string(), Value::String(WIRE_EDM.to_string()));
    out.insert(
        "status".to_string(),
        Value::String("classified".to_string()),
    );
    out.insert(
        "confidence".to_string(),
        match blank_confidence {
            Some(c) => serde_json::json!(c),
            None => Value::Null,
        },
    );
    out.insert(
        "evidence".to_string(),
        Value::String("flat_cut_only_blank_fits_wire_edm".to_string()),
    );
    out.insert("blank".to_string(), Value::Object(blank.clone()));
    out.insert("wire_edm".to_string(), Value::Object(fit));
    out.insert("next".to_string(), Value::Object(next_obj));
    out
}

// py: classifier/edm.py::edm_features @ 53bb3c79191b
pub fn edm_features(
    manufacturing_plan: Option<&JsonMap<String, Value>>,
    machines: Option<&IndexMap<String, Vec<JsonMap<String, Value>>>>,
) -> Vec<JsonMap<String, Value>> {
    let mut rows: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    if let Some(issues) = manufacturing_plan
        .and_then(|p| p.get("issues"))
        .and_then(|v| v.as_array())
    {
        for issue_val in issues {
            let Some(issue) = issue_val.as_object() else {
                continue;
            };
            if issue.get("code").and_then(|v| v.as_str()) != Some("sharp_internal_corner") {
                continue;
            }
            let Some(feature_id) = issue
                .get("feature_id")
                .and_then(|v| v.as_str())
                .filter(|s| !s.is_empty())
            else {
                continue;
            };
            let Some(method) = issue
                .get("method")
                .and_then(|v| v.as_str())
                .filter(|s| !s.is_empty())
            else {
                continue;
            };
            let row = rows.entry(feature_id.to_string()).or_insert_with(|| {
                let mut m = JsonMap::new();
                m.insert(
                    "feature_id".to_string(),
                    Value::String(feature_id.to_string()),
                );
                m.insert(
                    "kind".to_string(),
                    issue.get("kind").cloned().unwrap_or(Value::Null),
                );
                m.insert("method".to_string(), Value::String(method.to_string()));
                m.insert(
                    "depth_mm".to_string(),
                    issue.get("depth_mm").cloned().unwrap_or(Value::Null),
                );
                m.insert(
                    "corner_radius_mm".to_string(),
                    issue
                        .get("corner_radius_mm")
                        .cloned()
                        .unwrap_or(Value::Null),
                );
                m.insert("corner_count".to_string(), Value::from(0));
                m.insert("edge_length_mm".to_string(), serde_json::json!(0.0));
                m.insert("issue_ids".to_string(), Value::Array(Vec::new()));
                m.insert("edge_ids".to_string(), Value::Array(Vec::new()));
                m.insert(
                    "part_extent_mm".to_string(),
                    issue.get("part_extent_mm").cloned().unwrap_or(Value::Null),
                );
                m
            });
            let prev_count = row
                .get("corner_count")
                .and_then(|v| v.as_i64())
                .unwrap_or(0);
            row.insert("corner_count".to_string(), Value::from(prev_count + 1));
            let prev_len = row
                .get("edge_length_mm")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0);
            let add_len = issue
                .get("edge_length_mm")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0);
            row.insert(
                "edge_length_mm".to_string(),
                serde_json::json!(py_round(prev_len + add_len, 6)),
            );
            if let Some(Value::Array(arr)) = row.get_mut("issue_ids") {
                arr.push(issue.get("id").cloned().unwrap_or(Value::Null));
            }
            if let Some(edge_ids) = issue.get("edge_ids").and_then(|v| v.as_array()) {
                if let Some(Value::Array(arr)) = row.get_mut("edge_ids") {
                    arr.extend(edge_ids.iter().cloned());
                }
            }
        }
    }

    for row in rows.values_mut() {
        let Some(machines_map) = machines else {
            continue;
        };
        let method = row
            .get("method")
            .and_then(|v| v.as_str())
            .unwrap_or("")
            .to_string();
        let Some(m_list) = machines_map.get(&method) else {
            continue;
        };
        let extent_opt = row
            .get("part_extent_mm")
            .and_then(|v| v.as_object())
            .filter(|m| !m.is_empty());
        let Some(extent) = extent_opt else {
            let mut fit = JsonMap::new();
            fit.insert("machine_ids".to_string(), Value::Array(Vec::new()));
            fit.insert("machines".to_string(), Value::Array(Vec::new()));
            fit.insert("not_available".to_string(), Value::Array(Vec::new()));
            fit.insert(
                "reason".to_string(),
                Value::String("part_size_unknown".to_string()),
            );
            row.insert("machine_fit".to_string(), Value::Object(fit));
            continue;
        };
        let height = extent
            .get("along_axis")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let across: Vec<f64> = extent
            .get("across")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|v| v.as_f64()).collect())
            .unwrap_or_default();
        let depth = row.get("depth_mm").and_then(|v| v.as_f64());
        let fit = machine_fit(&method, m_list, height, &across, depth);
        row.insert("machine_fit".to_string(), Value::Object(fit));
    }

    rows.into_values().collect()
}
