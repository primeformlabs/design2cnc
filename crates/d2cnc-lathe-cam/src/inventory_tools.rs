//! Owned solid tools from `tooling.inventory.tools` (step-classifier#152, dynamic_tool_assemblies_v1).
//! Ported 1:1 from `lathe_cam/inventory_tools.py`.

use std::collections::BTreeSet;
use std::sync::OnceLock;

use regex::Regex;
use sc_py::{py_format, JsonMap, PyFormatValue, ScError, ScResult, Value};
use d2cnc_toolcat::catalogue;

pub const SPOT_MAX_POINT_ANGLE_DEG: f64 = 90.0;
pub const SOURCE: &str = "d2o_inventory";
pub const FLAT_POINT_MIN_DEG: f64 = 175.0;
pub const ITEM_LENGTHS: [(&str, &str); 4] = [
    ("length_of_cut_mm", "flute_length_mm"),
    ("overall_length_mm", "overall_length_mm"),
    ("shank_diameter_mm", "actual_shank_mm"),
    ("max_depth_mm", "max_depth_mm"),
];

pub fn solid_categories(cat: &str) -> Option<&'static [&'static str]> {
    match cat {
        "drill_bit" => Some(&["drill", "pilot_drill"]),
        "reamer" => Some(&["ream"]),
        "tap" => Some(&["tap"]),
        "spot_drill" | "centre_drill" => Some(&["center_drill"]),
        _ => None,
    }
}

fn length_standard(class: &str) -> Option<&'static str> {
    match class {
        "jobber" => Some("DIN338"),
        "long series" => Some("DIN340"),
        "extra long" => Some("DIN1869/1"),
        _ => None,
    }
}

fn tap_hole_type(tap_type: &str) -> Option<&'static str> {
    match tap_type {
        "spiral point" => Some("through"),
        "spiral flute" => Some("blind"),
        _ => None,
    }
}

fn norm_regex() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"[^0-9A-Z]").expect("valid norm regex"))
}

fn taper_regex() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"\b(MT\d|JT\d+|B\d{2})\b").expect("valid taper regex"))
}

fn span_regex() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"(\d+(?:\.\d+)?)\s*-\s*(\d+(?:\.\d+)?)").expect("valid span re"))
}

fn thread_regex() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| {
        Regex::new(r"^M(\d+(?:\.\d+)?)(?:X(\d+(?:\.\d+)?))?$").expect("valid thread regex")
    })
}

fn val_str(v: Option<&Value>) -> String {
    match v {
        None | Some(Value::Null) => String::new(),
        Some(Value::String(s)) => s.clone(),
        Some(Value::Bool(b)) => {
            if *b {
                "True".to_string()
            } else {
                "False".to_string()
            }
        }
        Some(other) => other.to_string(),
    }
}

fn val_truthy(v: Option<&Value>) -> bool {
    match v {
        None | Some(Value::Null) => false,
        Some(Value::Bool(b)) => *b,
        Some(Value::Number(n)) => n.as_f64().is_some_and(|x| x != 0.0),
        Some(Value::String(s)) => !s.is_empty(),
        Some(Value::Array(a)) => !a.is_empty(),
        Some(Value::Object(m)) => !m.is_empty(),
    }
}

fn format_g(value: f64) -> String {
    py_format("g", PyFormatValue::Float(value)).unwrap_or_else(|_| format!("{value}"))
}

// py: lathe_cam/inventory_tools.py::parse_tools @ 7a30a2985ae6
pub fn parse_tools(tooling: Option<&Value>) -> ScResult<Vec<JsonMap<String, Value>>> {
    // The checked solid tool items, or [] when the request has none.
    let Some(inventory) = tooling
        .and_then(Value::as_object)
        .and_then(|t| t.get("inventory"))
        .and_then(Value::as_object)
    else {
        return Ok(Vec::new());
    };
    let Some(items_val) = inventory.get("tools") else {
        return Ok(Vec::new());
    };
    if items_val.is_null() {
        return Ok(Vec::new());
    }
    let Some(items) = items_val.as_array() else {
        return Err(ScError::ValueError(
            "tooling.inventory.tools must be a list of objects.".to_string(),
        ));
    };
    if items.iter().any(|item| !item.is_object()) {
        return Err(ScError::ValueError(
            "tooling.inventory.tools must be a list of objects.".to_string(),
        ));
    }
    let mut out: Vec<JsonMap<String, Value>> = Vec::new();
    let mut seen: BTreeSet<String> = BTreeSet::new();
    for item_val in items {
        let item = item_val.as_object().unwrap();
        let Some(item_id) = item
            .get("item_id")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
        else {
            return Err(ScError::ValueError(
                "tooling.inventory.tools needs a unique item_id for each item.".to_string(),
            ));
        };
        if seen.contains(item_id) {
            return Err(ScError::ValueError(
                "tooling.inventory.tools needs a unique item_id for each item.".to_string(),
            ));
        }
        seen.insert(item_id.to_string());
        let qty = match item.get("quantity") {
            Some(Value::Number(n)) if n.is_i64() => n.as_i64(),
            _ => None,
        };
        let Some(qty) = qty.filter(|&q| q >= 0) else {
            return Err(ScError::ValueError(format!(
                "tooling.inventory.tools quantity of {item_id} must be an integer of 0 or more."
            )));
        };
        let Some(category) = item.get("category").and_then(Value::as_str) else {
            continue;
        };
        if solid_categories(category).is_none() {
            // Left out with a warning (tool_inventory.ignored_items), not a refused request.
            continue;
        }
        let mut specs = _catalogue_specs(item.get("catalogue_id").and_then(Value::as_str));
        if let Some(item_specs) = item.get("specs").and_then(Value::as_object) {
            for (k, v) in item_specs {
                specs.insert(k.clone(), v.clone());
            }
        }
        let mut entry = JsonMap::new();
        entry.insert("item_id".to_string(), Value::String(item_id.to_string()));
        entry.insert("category".to_string(), Value::String(category.to_string()));
        entry.insert("quantity".to_string(), Value::from(qty));
        entry.insert("specs".to_string(), Value::Object(specs));
        out.push(entry);
    }
    Ok(out)
}

// py: lathe_cam/inventory_tools.py::_catalogue_specs @ f59067f8ca42
pub fn _catalogue_specs(catalogue_id: Option<&str>) -> JsonMap<String, Value> {
    // The numbers of a tool catalogue row in the D2O inventory spec names (tool_catalogue).
    let Some(catalogue_id) = catalogue_id else {
        return JsonMap::new();
    };
    let rows = catalogue()
        .get("rows")
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[]);
    let found = rows.iter().find(|r| {
        r.as_object()
            .and_then(|m| m.get("id"))
            .and_then(Value::as_str)
            == Some(catalogue_id)
    });
    found
        .and_then(|r| r.as_object())
        .and_then(|m| m.get("specs"))
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default()
}

// py: lathe_cam/inventory_tools.py::_number @ f76d7b6b0a2f
pub fn _number(value: Option<&Value>) -> Option<f64> {
    match value? {
        Value::Bool(_) | Value::Null => None,
        Value::Number(n) => n.as_f64(),
        Value::String(s) => s.trim().parse::<f64>().ok(),
        other => other.to_string().trim().parse::<f64>().ok(),
    }
}

// py: lathe_cam/inventory_tools.py::_material_class @ daac6b70ed0e
pub fn _material_class(text: Option<&Value>) -> Option<&'static str> {
    let s = val_str(text).trim().to_lowercase();
    if s.contains("carbide") {
        Some("carbide")
    } else if s.starts_with("hss") {
        Some("hss")
    } else {
        None
    }
}

// py: lathe_cam/inventory_tools.py::_code @ 6c9ea318e5a8
pub fn _code(item: &JsonMap<String, Value>) -> String {
    if val_truthy(item.get("iso_code")) {
        return val_str(item.get("iso_code"));
    }
    let from_specs = item
        .get("specs")
        .and_then(Value::as_object)
        .and_then(|s| s.get("iso_code"));
    if val_truthy(from_specs) {
        return val_str(from_specs);
    }
    String::new()
}

// py: lathe_cam/inventory_tools.py::_norm @ 587abac2e6da
pub fn _norm(text: Option<&str>) -> String {
    let upper = text.unwrap_or("").to_uppercase();
    norm_regex().replace_all(&upper, "").into_owned()
}

// py: lathe_cam/inventory_tools.py::_tapers @ 6d1a2da44aed
pub fn _tapers(item: &JsonMap<String, Value>) -> BTreeSet<String> {
    let taper_spec = item
        .get("specs")
        .and_then(Value::as_object)
        .and_then(|s| s.get("taper"));
    let text = format!("{} {}", _code(item), val_str(taper_spec))
        .to_uppercase()
        .replace(['-', '/'], " ");
    taper_regex()
        .captures_iter(&text)
        .map(|cap| cap[1].to_string())
        .collect()
}

// py: lathe_cam/inventory_tools.py::chuck_chains @ f009ad40e544
pub fn chuck_chains(
    holders: &[JsonMap<String, Value>],
    machine: &JsonMap<String, Value>,
) -> Vec<JsonMap<String, Value>> {
    // Owned drill chuck chains: (clamping range, holder codes, turret socket id).
    let owned: Vec<&JsonMap<String, Value>> = holders
        .iter()
        .filter(|h| h.get("quantity").and_then(Value::as_f64).unwrap_or(0.0) > 0.0)
        .collect();
    let empty_sockets = JsonMap::new();
    let sockets = machine
        .get("sockets")
        .and_then(Value::as_object)
        .unwrap_or(&empty_sockets);
    let mut chains: Vec<JsonMap<String, Value>> = Vec::new();
    for (c_idx, &chuck) in owned.iter().enumerate() {
        let code = _code(chuck);
        if !code.to_uppercase().contains("CHUCK") {
            continue;
        }
        let empty_specs = JsonMap::new();
        let specs = chuck
            .get("specs")
            .and_then(Value::as_object)
            .unwrap_or(&empty_specs);
        let span_opt: Option<[f64; 2]> =
            if let Some(arr) = specs.get("clamping_range_mm").and_then(Value::as_array) {
                if arr.len() == 2 {
                    match (_number(Some(&arr[0])), _number(Some(&arr[1]))) {
                        (Some(a), Some(b)) => Some([a, b]),
                        _ => None,
                    }
                } else {
                    None
                }
            } else {
                span_regex().captures(&code).and_then(|cap| {
                    let a = cap[1].parse::<f64>().ok()?;
                    let b = cap[2].parse::<f64>().ok()?;
                    Some([a, b])
                })
            };
        let tapers: BTreeSet<String> = _tapers(chuck)
            .into_iter()
            .filter(|t| !t.starts_with("MT"))
            .collect();
        let Some(span) = span_opt else {
            continue;
        };
        if span[0] >= span[1] || tapers.is_empty() {
            continue;
        }
        for (a_idx, &arbor) in owned.iter().enumerate() {
            let arbor_tapers = _tapers(arbor);
            if a_idx == c_idx || arbor_tapers.is_disjoint(&tapers) {
                continue;
            }
            let morses: Vec<String> = arbor_tapers
                .iter()
                .filter(|t| t.starts_with("MT"))
                .cloned()
                .collect();
            for morse in morses {
                for (s_idx, &socket) in owned.iter().enumerate() {
                    let sid = sockets.keys().find(|sid| {
                        let up = sid.to_uppercase();
                        up.replace('-', " ")
                            .split_whitespace()
                            .any(|tok| tok == morse)
                            || up.ends_with(&morse)
                    });
                    let Some(sid) = sid else {
                        continue;
                    };
                    if s_idx == a_idx || _norm(Some(&_code(socket))) != _norm(Some(sid)) {
                        continue;
                    }
                    let mut entry = JsonMap::new();
                    entry.insert(
                        "range".to_string(),
                        Value::Array(vec![Value::from(span[0]), Value::from(span[1])]),
                    );
                    entry.insert(
                        "codes".to_string(),
                        Value::Array(vec![
                            Value::String(code.clone()),
                            Value::String(_code(arbor)),
                            Value::String(_code(socket)),
                        ]),
                    );
                    entry.insert("socket".to_string(), Value::String(sid.clone()));
                    chains.push(entry);
                }
            }
        }
    }
    chains
}

// py: lathe_cam/inventory_tools.py::_owned_socket @ 1919fdfe2b31
pub fn _owned_socket(
    row: &JsonMap<String, Value>,
    holders: &[JsonMap<String, Value>],
    machine: &JsonMap<String, Value>,
) -> bool {
    // The row's own turret socket is owned and holds the shank without a reduction sleeve.
    let row_socket = row.get("socket").and_then(Value::as_str);
    let socket = row_socket.and_then(|sid| {
        machine
            .get("sockets")
            .and_then(Value::as_object)
            .and_then(|m| m.get(sid))
            .and_then(Value::as_object)
    });
    let bore = socket.and_then(|s| _number(s.get("bore_mm")));
    let shank = _number(row.get("actual_shank_mm"));
    let (Some(bore), Some(shank)) = (bore, shank) else {
        return false;
    };
    if (bore - shank).abs() >= 1e-7 {
        return false;
    }
    let target_norm = _norm(row_socket);
    holders.iter().any(|h| {
        h.get("quantity").and_then(Value::as_f64).unwrap_or(0.0) > 0.0
            && _norm(Some(&_code(h))) == target_norm
    })
}

// py: lathe_cam/inventory_tools.py::_is_spot @ b5e9c75c8cbc
pub fn _is_spot(item: &JsonMap<String, Value>) -> bool {
    let angle = item
        .get("specs")
        .and_then(Value::as_object)
        .and_then(|s| _number(s.get("point_angle_deg")));
    let cat = item.get("category").and_then(Value::as_str).unwrap_or("");
    cat == "spot_drill"
        || (cat == "drill_bit" && angle.is_some_and(|a| a <= SPOT_MAX_POINT_ANGLE_DEG + 1e-9))
}

// py: lathe_cam/inventory_tools.py::_centre_matches @ dd776b921282
pub fn _centre_matches(specs: &JsonMap<String, Value>, row: &JsonMap<String, Value>) -> bool {
    // A DIN 333 centre drill item (category `centre_drill`) is the centre drill row of its numbers, never a
    // twist drill: the pilot and body diameters, the form and, when given, the countersink angle and material.
    let pilot = _number(specs.get("pilot_diameter_mm"));
    let body = _number(specs.get("body_diameter_mm"));
    let form_raw = val_str(specs.get("form"));
    let form = if form_raw.trim().is_empty() {
        "A".to_string()
    } else {
        form_raw.trim().to_uppercase()
    };
    let angle = _number(specs.get("countersink_angle_deg"));
    let material = _material_class(specs.get("tool_material"));
    let (Some(pilot), Some(body)) = (pilot, body) else {
        return false;
    };
    let row_dia = row
        .get("drill_dia_mm")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    let row_shank = row
        .get("actual_shank_mm")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    let row_angle = row
        .get("countersink_angle_deg")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    let std_upper = val_str(row.get("standard")).to_uppercase();
    row.get("role").and_then(Value::as_str) == Some("center_drill")
        && row.get("tool_kind").and_then(Value::as_str) == Some("centre_drill")
        && (pilot - row_dia).abs() < 1e-6
        && (body - row_shank).abs() < 1e-6
        && std_upper.contains(&format!("FORM {form}"))
        && angle.is_none_or(|a| (a - row_angle).abs() < 1e-6)
        && material.is_none_or(|m| Some(m) == _material_class(row.get("substrate")))
}

// py: lathe_cam/inventory_tools.py::tool_kind @ a93e7b508ffc
pub fn tool_kind(item: &JsonMap<String, Value>) -> Option<String> {
    // The tool kind of a solid tool item: the kind of its linked catalogue row or of its specs, a flat-bottom drill for
    // a drill_bit with a flat point, else None (a twist drill, a reamer, a tap of the standard rows).
    let specs = item.get("specs").and_then(Value::as_object)?;
    if let Some(kind) = specs
        .get("tool_kind")
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
    {
        return Some(kind.to_string());
    }
    let angle = _number(specs.get("point_angle_deg"));
    if item.get("category").and_then(Value::as_str) == Some("drill_bit")
        && angle.is_some_and(|a| a >= FLAT_POINT_MIN_DEG)
    {
        return Some("flat_bottom_drill".to_string());
    }
    None
}

// py: lathe_cam/inventory_tools.py::_kind_matches @ 17f8479018ce
pub fn _kind_matches(
    item: &JsonMap<String, Value>,
    row: &JsonMap<String, Value>,
    kind: &str,
) -> bool {
    // A row of the tool kind (a flat-bottom drill, a step drill): its role, the diameter and the material class.
    let Some(specs) = item.get("specs").and_then(Value::as_object) else {
        return false;
    };
    let Some(diameter) = _number(specs.get("diameter_mm")) else {
        return false;
    };
    let Some(material) = _material_class(specs.get("tool_material")) else {
        return false;
    };
    let Some(roles) = item
        .get("category")
        .and_then(Value::as_str)
        .and_then(solid_categories)
    else {
        return false;
    };
    let row_dia = row
        .get("drill_dia_mm")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    row.get("tool_kind").and_then(Value::as_str) == Some(kind)
        && row
            .get("role")
            .and_then(Value::as_str)
            .is_some_and(|r| roles.contains(&r))
        && (diameter - row_dia).abs() < 1e-6
        && Some(material) == _material_class(row.get("substrate"))
}

// py: lathe_cam/inventory_tools.py::_matches @ ac4f5bcb1bcd
pub fn _matches(item: &JsonMap<String, Value>, row: &JsonMap<String, Value>) -> bool {
    let Some(specs) = item.get("specs").and_then(Value::as_object) else {
        return false;
    };
    let cat = item.get("category").and_then(Value::as_str).unwrap_or("");
    if cat == "centre_drill" {
        return _centre_matches(specs, row);
    }
    if let Some(kind) = tool_kind(item) {
        if kind != "centre_drill" {
            return _kind_matches(item, row, &kind);
        }
    }
    let roles: &[&str] = if _is_spot(item) {
        &["center_drill"]
    } else {
        match solid_categories(cat) {
            Some(r) => r,
            None => return false,
        }
    };
    if !row
        .get("role")
        .and_then(Value::as_str)
        .is_some_and(|r| roles.contains(&r))
        || val_truthy(row.get("tool_kind"))
    {
        return false;
    }
    if _is_spot(item) {
        let diameter = _number(specs.get("diameter_mm"));
        let angle = _number(specs.get("point_angle_deg"));
        let row_dia = row
            .get("drill_dia_mm")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        let row_ang = row
            .get("point_angle_deg")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        return diameter.is_some_and(|d| (d - row_dia).abs() < 1e-6)
            && angle.is_some_and(|a| (a - row_ang).abs() < 1e-6)
            && _material_class(specs.get("tool_material"))
                == _material_class(row.get("substrate"));
    }
    if cat == "tap" {
        let thread = val_str(specs.get("thread")).to_uppercase().replace(' ', "");
        let Some(cap) = thread_regex().captures(&thread) else {
            return false;
        };
        let pitch = _number(specs.get("pitch_mm"))
            .filter(|&v| v != 0.0)
            .or_else(|| cap.get(2).and_then(|m| m.as_str().parse::<f64>().ok()));
        let hole = tap_hole_type(
            val_str(specs.get("tap_type"))
                .trim()
                .to_lowercase()
                .as_str(),
        );
        let Some(hole) = hole else {
            return false;
        };
        let nominal = cap[1].parse::<f64>().unwrap_or(0.0);
        let row_tdia = row
            .get("thread_diameter_mm")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        let row_pitch = row.get("pitch_mm").and_then(Value::as_f64).unwrap_or(0.0);
        return (nominal - row_tdia).abs() < 1e-6
            && pitch.is_none_or(|p| (p - row_pitch).abs() < 1e-6)
            && row.get("hole_type").and_then(Value::as_str) == Some(hole);
    }
    let Some(diameter) = _number(specs.get("diameter_mm")) else {
        return false;
    };
    let row_dia = row
        .get("drill_dia_mm")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    if (diameter - row_dia).abs() > 1e-6 {
        return false;
    }
    let Some(material) = _material_class(specs.get("tool_material")) else {
        return false;
    };
    if Some(material) != _material_class(row.get("substrate")) {
        return false;
    }
    if cat == "reamer" {
        let tolerance = val_str(specs.get("tolerance")).trim().to_uppercase();
        return !tolerance.is_empty()
            && tolerance == val_str(row.get("tolerance_class")).to_uppercase();
    }
    let standard = length_standard(
        val_str(specs.get("length_class"))
            .trim()
            .to_lowercase()
            .as_str(),
    );
    standard.is_some_and(|s| val_str(row.get("standard")).to_uppercase().replace(' ', "") == s)
}

// py: lathe_cam/inventory_tools.py::_spot_row @ 0dbdab118218
pub fn _spot_row(
    item: &JsonMap<String, Value>,
    catalogue: &[JsonMap<String, Value>],
) -> Option<JsonMap<String, Value>> {
    // A spot drill row from the item's own numbers, or None when a number is missing.
    let specs = item.get("specs").and_then(Value::as_object)?;
    let diameter = _number(specs.get("diameter_mm"))?;
    let angle = _number(specs.get("point_angle_deg"))?;
    let overall = _number(specs.get("overall_length_mm"))?;
    let cut = _number(specs.get("length_of_cut_mm"))
        .filter(|&v| v != 0.0)
        .or_else(|| _number(specs.get("max_depth_mm")))?;
    let material = _material_class(specs.get("tool_material"))?;
    if !(0.0 < angle && angle < 180.0) || !(0.0 < cut && cut < overall) {
        return None;
    }
    let shank = _number(specs.get("shank_diameter_mm"))
        .filter(|&v| v != 0.0)
        .unwrap_or(diameter);
    let template = catalogue.iter().find(|r| {
        r.get("role").and_then(Value::as_str) == Some("center_drill")
            && !val_truthy(r.get("tool_kind"))
            && _material_class(r.get("substrate")) == Some(material)
    });
    let materials = template
        .and_then(|t| t.get("materials"))
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    let mut out = JsonMap::new();
    out.insert(
        "assembly_id".to_string(),
        Value::String(format!(
            "spot_drill_{}_d{}_{material}",
            format_g(angle),
            format_g(diameter)
        )),
    );
    out.insert(
        "role".to_string(),
        Value::String("center_drill".to_string()),
    );
    out.insert("source".to_string(), Value::String(SOURCE.to_string()));
    out.insert("drill_dia_mm".to_string(), Value::from(diameter));
    out.insert("bar_od_mm".to_string(), Value::from(shank));
    out.insert("actual_shank_mm".to_string(), Value::from(shank));
    out.insert("point_angle_deg".to_string(), Value::from(angle));
    out.insert(
        "substrate".to_string(),
        Value::String(val_str(specs.get("tool_material")).trim().to_string()),
    );
    out.insert("overall_length_mm".to_string(), Value::from(overall));
    out.insert("flute_length_mm".to_string(), Value::from(cut));
    out.insert("max_depth_mm".to_string(), Value::from(cut));
    out.insert("reach_mm".to_string(), Value::from(cut));
    out.insert(
        "orientation".to_string(),
        Value::String("axial".to_string()),
    );
    out.insert("materials".to_string(), Value::Array(materials));
    out.insert(
        "dimension_basis".to_string(),
        Value::String("D2O inventory item numbers (step-classifier#152).".to_string()),
    );
    Some(out)
}

// py: lathe_cam/inventory_tools.py::owned_tool_rows @ b49e435961c7
pub fn owned_tool_rows(
    machine: &JsonMap<String, Value>,
    tooling: Option<&Value>,
    catalogue: &[JsonMap<String, Value>],
) -> ScResult<(Vec<JsonMap<String, Value>>, Vec<String>)> {
    // (new rows, unmatched item ids) for the owned solid tools of the request.
    let items = parse_tools(tooling)?;
    if items.is_empty() {
        return Ok((Vec::new(), Vec::new()));
    }
    let empty_map = JsonMap::new();
    let inventory = tooling
        .and_then(Value::as_object)
        .and_then(|t| t.get("inventory"))
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let holders: Vec<JsonMap<String, Value>> = inventory
        .get("holders")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(Value::as_object)
                .map(|h| {
                    let mut m = h.clone();
                    if !m.contains_key("quantity") {
                        m.insert("quantity".to_string(), Value::from(0_i64));
                    }
                    m
                })
                .collect()
        })
        .unwrap_or_default();
    let chains = chuck_chains(&holders, machine);
    let mut by_id: JsonMap<String, Value> = JsonMap::new();
    for r in catalogue {
        if let Some(aid) = r.get("assembly_id").and_then(Value::as_str) {
            by_id.insert(aid.to_string(), Value::Object(r.clone()));
        }
    }
    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    let mut unmatched: Vec<String> = Vec::new();
    let mut taken: BTreeSet<String> = BTreeSet::new();

    for item in &items {
        let qty = item.get("quantity").and_then(Value::as_i64).unwrap_or(0);
        if qty <= 0 {
            continue;
        }
        let item_id = item
            .get("item_id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        let cat = item.get("category").and_then(Value::as_str).unwrap_or("");
        let mut found = false;
        let mut bases: Vec<JsonMap<String, Value>> = catalogue
            .iter()
            .filter(|r| _matches(item, r))
            .cloned()
            .collect();
        if cat != "tap" {
            // One row for one owned tool (#173): the engine-table row; else a spot drill takes the row of its own
            // numbers; else the catalogue planner row (`*_cat_*`) of its numbers, whose lengths fill the item's
            // missing ones (D2O's Ø6 spot drill has no length recorded). The tool stays owned.
            let mut table: Vec<JsonMap<String, Value>> = bases
                .iter()
                .filter(|r| {
                    !r.get("assembly_id")
                        .and_then(Value::as_str)
                        .unwrap_or("")
                        .contains("_cat_")
                })
                .cloned()
                .collect();
            if table.is_empty() && _is_spot(item) {
                if let Some(built) = _spot_row(item, catalogue) {
                    table.push(built);
                }
            }
            if !table.is_empty() {
                bases = table;
            }
            bases.truncate(1);
        }
        let specs = item
            .get("specs")
            .and_then(Value::as_object)
            .unwrap_or(&empty_map);
        for base in bases {
            let mut row = base.clone();
            row.insert("stocked".to_string(), Value::Bool(true));
            row.insert("source".to_string(), Value::String(SOURCE.to_string()));
            row.insert(
                "inventory_tool_item_id".to_string(),
                Value::String(item_id.clone()),
            );
            if _material_class(specs.get("tool_material")) == Some("hss")
                && val_truthy(specs.get("tool_material"))
            {
                row.insert(
                    "substrate".to_string(),
                    Value::String(val_str(specs.get("tool_material")).trim().to_string()),
                );
            }
            if let Some(ang) = _number(specs.get("point_angle_deg")).filter(|&v| v != 0.0) {
                row.insert("point_angle_deg".to_string(), Value::from(ang));
            }
            let tk = tool_kind(item);
            if tk.as_deref().is_some_and(|k| k != "centre_drill") {
                // A tool of its own kind (no length class): the numbers of the item are the tool in the shop.
                for (name, key) in ITEM_LENGTHS {
                    if let Some(v) = _number(specs.get(name)).filter(|&v| v != 0.0) {
                        row.insert(key.to_string(), Value::from(v));
                    }
                }
                if let Some(md) = _number(specs.get("max_depth_mm")).filter(|&v| v != 0.0) {
                    row.insert("reach_mm".to_string(), Value::from(md));
                }
            }
            if cat == "tap" {
                let holder_id = base.get("holder_id").and_then(Value::as_str);
                let holder = holder_id
                    .and_then(|hid| by_id.get(hid))
                    .and_then(Value::as_object);
                let Some(holder) = holder else {
                    continue;
                };
                let codes: Vec<String> = ["holder_sku", "holder_iso", "designation"]
                    .iter()
                    .filter_map(|k| holder.get(*k).filter(|v| val_truthy(Some(v))))
                    .map(|v| val_str(Some(v)))
                    .collect();
                let owned_holder = holders.iter().any(|h| {
                    h.get("quantity").and_then(Value::as_f64).unwrap_or(0.0) > 0.0
                        && codes.iter().any(|c| {
                            let hc = _norm(Some(&_code(h)));
                            !hc.is_empty() && hc == _norm(Some(c))
                        })
                });
                if !owned_holder {
                    continue;
                }
                let hid = holder_id.unwrap().to_string();
                if !taken.contains(&hid) {
                    let mut hrow = holder.clone();
                    hrow.insert("stocked".to_string(), Value::Bool(true));
                    hrow.insert("source".to_string(), Value::String(SOURCE.to_string()));
                    rows.push(hrow);
                    taken.insert(hid);
                }
            } else if _owned_socket(&row, &holders, machine) {
                // Directly owned socket; no chuck chain needed.
            } else {
                // The shank of the item when D2O gives it (ITEM_LENGTHS), else the catalogue shank.
                let shank = _number(row.get("actual_shank_mm"));
                let chain = chains.iter().find(|c| {
                    let Some(s) = shank else {
                        return false;
                    };
                    let Some(rng) = c.get("range").and_then(Value::as_array) else {
                        return false;
                    };
                    let lo = rng[0].as_f64().unwrap_or(0.0);
                    let hi = rng[1].as_f64().unwrap_or(0.0);
                    lo - 1e-7 <= s && s <= hi + 1e-7
                });
                let Some(chain) = chain else {
                    continue;
                };
                let base_aid = base
                    .get("assembly_id")
                    .and_then(Value::as_str)
                    .unwrap_or("");
                row.insert(
                    "assembly_id".to_string(),
                    Value::String(format!("{base_aid}_chuck")),
                );
                row.insert("socket".to_string(), chain["socket"].clone());
                let joined_codes: String = chain
                    .get("codes")
                    .and_then(Value::as_array)
                    .map(|arr| {
                        arr.iter()
                            .filter_map(Value::as_str)
                            .collect::<Vec<_>>()
                            .join(" + ")
                    })
                    .unwrap_or_default();
                row.insert("holder_sku".to_string(), Value::String(joined_codes));
                row.insert("drill_chuck_range_mm".to_string(), chain["range"].clone());
                for key in [
                    "reduction_sleeve",
                    "shank_mm",
                    "drill_socket_compatible",
                    "drill_depth_basis",
                    "catalogue_reach_mm",
                ] {
                    row.shift_remove(key);
                }
            }
            let aid = row
                .get("assembly_id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            if taken.contains(&aid) {
                continue;
            }
            taken.insert(aid);
            rows.push(row);
            found = true;
        }
        if !found {
            unmatched.push(item_id);
        }
    }
    Ok((rows, unmatched))
}
