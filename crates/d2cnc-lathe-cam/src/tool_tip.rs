//! The imaginary tip of a turning or boring insert (step-classifier#365, d2o#1940).
//! Ported 1:1 from `lathe_cam/tool_tip.py`.

use std::sync::OnceLock;

use regex::Regex;
use sc_py::{JsonMap, Value};

use crate::cam_resources::{MotionPoint, ToolContract};
use crate::iso_tooling::nominal_tool_geometry;

pub const PROGRAMMED_POINT: &str = "imaginary_tip";
pub const TOOL_SIDES: [&str; 2] = ["x_positive", "x_negative"];
pub const TIP_ROLES: [&str; 5] = ["face", "od_rough", "od_finish", "od_profile", "bore"];

pub fn tip_vector(direction: i64) -> Option<(i64, i64)> {
    match direction {
        1 => Some((1, 1)),
        2 => Some((1, -1)),
        3 => Some((-1, -1)),
        4 => Some((-1, 1)),
        5 => Some((0, 1)),
        6 => Some((1, 0)),
        7 => Some((0, -1)),
        8 => Some((-1, 0)),
        _ => None,
    }
}

pub fn tip_family(role: &str) -> Option<(i64, i64)> {
    match role {
        "face" | "od_rough" | "od_finish" | "od_profile" => Some((3, 4)),
        "bore" => Some((2, 1)),
        _ => None,
    }
}

fn non_alnum_regex() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"[^0-9A-Z]").expect("valid alnum regex"))
}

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

fn val_to_str(v: &Value) -> String {
    match v {
        Value::String(s) => s.clone(),
        Value::Bool(b) => {
            if *b {
                "True".to_string()
            } else {
                "False".to_string()
            }
        }
        Value::Null => "None".to_string(),
        other => other.to_string(),
    }
}

// py: lathe_cam/tool_tip.py::physical_key @ 3f1cf1bc5f2b
pub fn physical_key(row: &JsonMap<String, Value>) -> Option<(String, String)> {
    let role = row.get("role").and_then(Value::as_str)?;
    if !TIP_ROLES.contains(&role) {
        return None;
    }
    let holder = ["holder_iso", "holder_sku", "holder_code"]
        .iter()
        .find_map(|k| row.get(*k).filter(|v| value_is_truthy(v)))?;
    let insert = ["insert_iso", "insert_code"]
        .iter()
        .find_map(|k| row.get(*k).filter(|v| value_is_truthy(v)))?;
    let re = non_alnum_regex();
    let norm = |text: &str| re.replace_all(&text.to_uppercase(), "").into_owned();
    let holder_norm = norm(&val_to_str(holder));
    let insert_str = val_to_str(insert);
    let insert_prefix = insert_str.split('-').next().unwrap_or("");
    let insert_norm: String = norm(insert_prefix).chars().take(10).collect();
    Some((holder_norm, insert_norm))
}

// py: lathe_cam/tool_tip.py::holder_hand @ e496ab4e24f0
pub fn holder_hand(row: &JsonMap<String, Value>) -> Option<String> {
    let nominal = nominal_tool_geometry(row);
    if nominal.get("tip_direction").is_none_or(Value::is_null) {
        // No ISO hand, or the row orientation contradicts the holder code (the shop boring bars).
        return None;
    }
    nominal
        .get("holder")
        .and_then(Value::as_object)
        .and_then(|h| h.get("hand"))
        .and_then(Value::as_str)
        .map(ToString::to_string)
}

// py: lathe_cam/tool_tip.py::tool_tip @ 2a33755b5f45
pub fn tool_tip(row: &JsonMap<String, Value>) -> (Option<i64>, Option<&'static str>) {
    let Some(role) = row.get("role").and_then(Value::as_str) else {
        return (None, None);
    };
    let Some(family) = tip_family(role) else {
        return (None, None);
    };
    if let Some(d2o) = row.get("d2o_tip_direction").and_then(Value::as_i64) {
        if d2o == family.0 || d2o == family.1 {
            return (Some(d2o), Some("d2o_tooling"));
        }
    }
    if let Some((dir, basis)) = hand_rule_tip(row) {
        return (Some(dir), Some(basis));
    }
    (Some(family.0), Some("role_default"))
}

// py: lathe_cam/tool_tip.py::hand_rule_tip @ f69256c25d3a
pub fn hand_rule_tip(row: &JsonMap<String, Value>) -> Option<(i64, &'static str)> {
    let role = row.get("role").and_then(Value::as_str)?;
    let family = tip_family(role)?;
    let code = row.get("layout_code").and_then(Value::as_str);
    let side = row.get("tool_side").and_then(Value::as_str);
    let has_code = matches!(code, Some("M03" | "M04"));
    let has_side = side.is_some_and(|s| TOOL_SIDES.contains(&s));
    if !has_code && !has_side {
        return None;
    }
    let hand = holder_hand(row)?;
    if hand != "R" && hand != "L" {
        return None;
    }
    if let Some(c) = code.filter(|c| matches!(*c, "M03" | "M04")) {
        let toward_chuck = (hand == "R") == (c == "M03");
        let dir = if toward_chuck { family.0 } else { family.1 };
        return Some((dir, "holder_hand_and_layout"));
    }
    let idx = match (side.unwrap(), hand.as_str()) {
        ("x_negative", "R") => 0,
        ("x_negative", "L") => 1,
        ("x_positive", "L") => 0,
        ("x_positive", "R") => 1,
        _ => return None,
    };
    let dir = if idx == 0 { family.0 } else { family.1 };
    Some((dir, "holder_hand_and_tool_side"))
}

// py: lathe_cam/tool_tip.py::_nose_radius @ 991fb384c4b0
pub fn _nose_radius(tool: &ToolContract) -> Option<f64> {
    let val = &tool.cutting.parameters.get("nose_radius_mm")?.value;
    if val.is_boolean() {
        return None;
    }
    let num = val.as_f64()?;
    if !(num > 0.0) {
        return None;
    }
    Some(num)
}

// py: lathe_cam/tool_tip.py::_row @ 4718d4d3f34f
pub fn _row(tool: &ToolContract) -> JsonMap<String, Value> {
    let Ok(source) = tool.source.restore() else {
        return JsonMap::new();
    };
    let Some(src_map) = source.as_object() else {
        return JsonMap::new();
    };
    let mut row = match src_map.get("iso_assembly").and_then(Value::as_object) {
        Some(iso) => iso.clone(),
        None => src_map.clone(),
    };
    // The contract role is the planning role (pilot drills are drills).
    let role_val = tool
        .role
        .as_deref()
        .filter(|r| !r.is_empty())
        .map(|r| Value::String(r.to_string()))
        .or_else(|| row.get("role").cloned())
        .unwrap_or(Value::Null);
    row.insert("role".to_string(), role_val);
    row
}

// py: lathe_cam/tool_tip.py::tip_offset @ 8c73dc0b364f
pub fn tip_offset(tool: Option<&ToolContract>) -> Option<(f64, f64)> {
    let tool = tool?;
    if tool.reference_point.value.as_str() != Some("nose_centre") {
        return None;
    }
    let role = tool.role.as_deref()?;
    if !TIP_ROLES.contains(&role) {
        return None;
    }
    let radius = _nose_radius(tool)?;
    let (direction, _basis) = tool_tip(&_row(tool));
    let dir = direction?;
    let (dr, dz) = tip_vector(dir)?;
    Some((radius * (dr as f64), radius * (dz as f64)))
}

// py: lathe_cam/tool_tip.py::shifted @ 8030a1c681d0
pub fn shifted(
    point: Option<&MotionPoint>,
    offset: Option<(f64, f64)>,
    sign: f64,
) -> Option<MotionPoint> {
    let point = point?;
    let Some(offset) = offset else {
        return Some(point.clone());
    };
    let mut linear = point.linear_mm.clone();
    if linear.len() != 2 || !linear.contains_key("R") || !linear.contains_key("Z") {
        return Some(point.clone());
    }
    if let (Some(Some(r)), Some(Some(z))) = (linear.get("R").copied(), linear.get("Z").copied()) {
        linear.insert("R".to_string(), Some(r + sign * offset.0));
        linear.insert("Z".to_string(), Some(z + sign * offset.1));
    }
    let mut out = point.clone();
    out.linear_mm = linear;
    Some(out)
}
