//! Finite twist-drill reach and explicit chip-evacuation motion policy.
//! Ported 1:1 from `lathe_cam/drill_cycles.py`.

use std::sync::OnceLock;

use regex::Regex;
use sc_py::{JsonMap, ScError, ScResult, Value};

use crate::cam_resources::{finite, finite_f64};

// L7 engineering assumptions, not DIN requirements or measured socket dimensions.
pub const DRILL_CHIP_CLEARANCE_DIAMETERS: f64 = 1.0;
pub const ASSUMED_SOCKET_GRIP_MM: f64 = 32.0;
pub const ASSUMED_SOCKET_BODY_DIAMETER_MM: f64 = 40.0; // LML-40 designation; outer envelope remains unmeasured.
pub const ASSUMED_SOCKET_BODY_LENGTH_MM: f64 = 32.0; // Existing TL460 development holder-length assumption.
pub const DRILL_DEPTH_RULE_SOURCE: &str =
    "L7 engineering policy: 1D flute clearance; unknown socket grip assumes 32 mm";

// Haas G83 documents decreasing pecks, a minimum peck, and full R-plane returns.
// These numeric settings are the L7 external-coolant engineering policy.
pub const PECK_CYCLE_SOURCE: &str =
    "https://www.haascnc.com/service/codes-settings.type%3Dgcode.machine%3Dmill.value%3DG83.html";
pub const DEEP_HOLE_DIAMETERS: f64 = 3.0;
pub const FIRST_PECK_DIAMETERS: f64 = 2.5;
pub const PECK_REDUCTION_FACTOR: f64 = 0.8;
pub const MIN_PECK_DIAMETERS: f64 = 0.5;
pub const CHIP_BREAK_RETRACT_MM: f64 = 0.5;
pub const PECK_REENTRY_CLEARANCE_MM: f64 = 0.5;
pub const CHIP_BREAK_MATERIALS: [&str; 8] = [
    "mild_steel",
    "steel",
    "carbon_steel",
    "stainless_steel",
    "aluminium",
    "P",
    "M",
    "N",
];

fn mt_end_regex() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"MT(\d)$").expect("valid MT end regex"))
}

fn mt_full_regex() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"^MT\d$").expect("valid MT full regex"))
}

fn val_str_or_empty(v: Option<&Value>) -> String {
    match v {
        None | Some(Value::Null) => String::new(),
        Some(Value::String(s)) => s.clone(),
        Some(Value::Bool(b)) => {
            if *b {
                "True".to_string()
            } else {
                String::new()
            }
        }
        Some(other) => other.to_string(),
    }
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

// py: lathe_cam/drill_cycles.py::hss_twist_drill @ 967cf8239ea6
pub fn hss_twist_drill(row: &JsonMap<String, Value>) -> bool {
    let standard = val_str_or_empty(row.get("standard"))
        .to_uppercase()
        .replace(' ', "");
    let substrate = val_str_or_empty(row.get("substrate")).to_uppercase();
    let role_ok = matches!(
        row.get("role").and_then(Value::as_str),
        Some("drill" | "pilot_drill")
    );
    let std_ok = ["DIN338", "DIN340", "DIN345", "DIN1869", "IS7822"]
        .iter()
        .any(|prefix| standard.starts_with(prefix));
    let sub_ok = matches!(substrate.as_str(), "HSS" | "HSS-CO" | "HSS/CO" | "HSS-E");
    role_ok && std_ok && sub_ok
}

// py: lathe_cam/drill_cycles.py::morse_fit @ 399da305e4f5
pub fn morse_fit(
    row: &JsonMap<String, Value>,
    socket: Option<&JsonMap<String, Value>>,
) -> Option<&'static str> {
    let Some(sock) = socket.filter(|m| !m.is_empty()) else {
        return Some("socket");
    };
    let sock_raw = sock
        .get("taper")
        .filter(|v| value_is_truthy(v))
        .or_else(|| sock.get("id").filter(|v| value_is_truthy(v)));
    let sock_text = val_str_or_empty(sock_raw).to_uppercase();
    let Some(caps) = mt_end_regex().captures(&sock_text) else {
        return Some("morse taper socket");
    };
    let sock_num_str = &caps[1];
    let socket_taper = format!("MT{sock_num_str}");
    let taper = val_str_or_empty(row.get("morse_taper")).to_uppercase();
    let sock_num: i64 = sock_num_str.parse().unwrap_or(0);
    if !mt_full_regex().is_match(&taper) {
        return Some("morse taper");
    }
    let taper_num: i64 = taper[2..3].parse().unwrap_or(i64::MAX);
    if taper_num > sock_num {
        return Some("morse taper");
    }
    let expected_sleeve = format!("{socket_taper}-{taper}");
    if taper != socket_taper
        && row.get("morse_sleeve").and_then(Value::as_str) != Some(expected_sleeve.as_str())
    {
        return Some("morse reducing sleeve");
    }
    None
}

// py: lathe_cam/drill_cycles.py::drill_usable_depth @ e8a2a4395dca
pub fn drill_usable_depth(
    row: &JsonMap<String, Value>,
    socket: Option<&JsonMap<String, Value>>,
) -> ScResult<Option<f64>> {
    if !hss_twist_drill(row) {
        return Ok(row.get("max_depth_mm").and_then(Value::as_f64));
    }
    let dims = drill_dimensions(row, socket)?;
    Ok(dims.get("usable_depth_mm").and_then(Value::as_f64))
}

// py: lathe_cam/drill_cycles.py::drill_dimensions @ aad191f71a32
pub fn drill_dimensions(
    row: &JsonMap<String, Value>,
    socket: Option<&JsonMap<String, Value>>,
) -> ScResult<JsonMap<String, Value>> {
    let empty = JsonMap::new();
    let sock = socket.unwrap_or(&empty);
    let grip_keys = [
        "gripped_length_mm",
        "grip_length_mm",
        "collet_grip_length_mm",
    ];
    let mut grip_val: Option<&Value> = None;
    let mut grip_present = false;
    for source in [row, sock] {
        for key in grip_keys {
            if let Some(v) = source.get(key) {
                if !grip_present {
                    grip_val = Some(v);
                    grip_present = true;
                }
            }
        }
    }
    let grip_default = Value::from(ASSUMED_SOCKET_GRIP_MM);
    let grip_ref = grip_val.unwrap_or(&grip_default);

    let d_ref = row.get("drill_dia_mm");
    let angle_ref = row.get("point_angle_deg");
    let flute_ref = row.get("flute_length_mm");
    let overall_ref = row.get("overall_length_mm");

    let all_ok = [d_ref, angle_ref, flute_ref, overall_ref, Some(grip_ref)]
        .iter()
        .all(|opt| opt.is_some_and(|v| finite(v) && v.as_f64().is_some_and(|x| x > 0.0)));
    let aid_display = match row.get("assembly_id") {
        None | Some(Value::Null) => "None".to_string(),
        Some(Value::String(s)) => s.clone(),
        Some(other) => other.to_string(),
    };
    if !all_ok {
        return Err(ScError::ValueError(format!(
            "Invalid twist-drill dimensions: {aid_display}"
        )));
    }
    let d = d_ref.unwrap().as_f64().unwrap();
    let angle = angle_ref.unwrap().as_f64().unwrap();
    let flute = flute_ref.unwrap().as_f64().unwrap();
    let overall = overall_ref.unwrap().as_f64().unwrap();
    let grip = grip_ref.as_f64().unwrap();
    if angle >= 180.0 || flute >= overall || grip >= overall {
        return Err(ScError::ValueError(format!(
            "Invalid twist-drill dimensions: {aid_display}"
        )));
    }
    let point = d / 2.0 / (angle / 2.0).to_radians().tan();
    let margin = DRILL_CHIP_CLEARANCE_DIAMETERS * d;
    // A drill chuck chain declares its own body (step-classifier#189); a bar socket keeps the LML-40 envelope.
    let chuck = row.get("socket_body_diameter_mm").is_some_and(finite)
        && row.get("socket_body_length_mm").is_some_and(finite);
    let socket_body_diameter_mm = if chuck {
        row["socket_body_diameter_mm"].clone()
    } else {
        Value::from(ASSUMED_SOCKET_BODY_DIAMETER_MM)
    };
    let socket_body_length_mm = if chuck {
        row["socket_body_length_mm"].clone()
    } else {
        Value::from(ASSUMED_SOCKET_BODY_LENGTH_MM)
    };
    let socket_body_basis = if chuck {
        "Drill chuck body of the catalogue row (typical; confirm)"
    } else {
        "Provisional LML-40 outer envelope: 40 mm diameter and 32 mm body length"
    };
    let exposed = overall - grip;
    let usable = (flute - point - margin).min(exposed).max(0.0);

    let mut out = JsonMap::new();
    out.insert("point_length_mm".to_string(), Value::from(point));
    out.insert("chip_clearance_mm".to_string(), Value::from(margin));
    out.insert("gripped_length_mm".to_string(), Value::from(grip));
    out.insert(
        "socket_body_diameter_mm".to_string(),
        socket_body_diameter_mm,
    );
    out.insert("socket_body_length_mm".to_string(), socket_body_length_mm);
    out.insert(
        "socket_body_basis".to_string(),
        Value::String(socket_body_basis.to_string()),
    );
    out.insert("grip_assumed".to_string(), Value::Bool(!grip_present));
    out.insert("exposed_length_mm".to_string(), Value::from(exposed));
    out.insert("usable_depth_mm".to_string(), Value::from(usable));
    out.insert(
        "source".to_string(),
        Value::String(DRILL_DEPTH_RULE_SOURCE.to_string()),
    );
    Ok(out)
}

// py: lathe_cam/drill_cycles.py::prepare_drill_row @ a4733c318f8d
pub fn prepare_drill_row(
    row: &JsonMap<String, Value>,
    sockets: Option<&JsonMap<String, Value>>,
) -> ScResult<JsonMap<String, Value>> {
    if !hss_twist_drill(row) {
        return Ok(row.clone());
    }
    let sock_key = row.get("socket").and_then(Value::as_str);
    let sock_map = sockets
        .and_then(|s| sock_key.and_then(|k| s.get(k)))
        .and_then(Value::as_object);
    let dimensions = drill_dimensions(row, sock_map)?;
    let exposed = dimensions["exposed_length_mm"].as_f64().unwrap();
    let usable = dimensions["usable_depth_mm"].as_f64().unwrap();
    let catalogue_reach = row
        .get("catalogue_reach_mm")
        .or_else(|| row.get("reach_mm"))
        .cloned()
        .unwrap_or(Value::Null);
    let reach_mm = match catalogue_reach.as_f64() {
        Some(cr) => cr.min(exposed),
        None => exposed,
    };

    let mut prepared = row.clone();
    prepared.insert("max_depth_mm".to_string(), Value::from(usable));
    prepared.insert("catalogue_reach_mm".to_string(), catalogue_reach);
    prepared.insert("reach_mm".to_string(), Value::from(reach_mm));
    prepared.insert("projection_mm".to_string(), Value::from(exposed));
    prepared.insert("drill_depth_basis".to_string(), Value::Object(dimensions));

    if let Some(sockets_map) = sockets {
        let empty = JsonMap::new();
        let socket = sock_key
            .and_then(|k| sockets_map.get(k))
            .and_then(Value::as_object)
            .unwrap_or(&empty);
        let bore = socket.get("bore_mm");
        let shank = row.get("actual_shank_mm");
        let span = row.get("drill_chuck_range_mm");
        if let Some(span_val) = span.filter(|v| !v.is_null()) {
            if bore.is_none_or(Value::is_null) {
                let compat = span_val
                    .as_array()
                    .filter(|arr| arr.len() == 2 && arr.iter().all(finite))
                    .zip(shank.filter(|s| finite(s)).and_then(Value::as_f64))
                    .is_some_and(|(arr, sh)| {
                        let lo = arr[0].as_f64().unwrap();
                        let hi = arr[1].as_f64().unwrap();
                        lo - 1e-7 <= sh && sh <= hi + 1e-7
                    });
                prepared.insert("drill_socket_compatible".to_string(), Value::Bool(compat));
                return Ok(prepared);
            }
        }
        if row.get("morse_taper").is_some_and(value_is_truthy) {
            let compat = morse_fit(row, Some(socket)).is_none();
            prepared.insert("drill_socket_compatible".to_string(), Value::Bool(compat));
            return Ok(prepared);
        }
        let compat = bore.is_some_and(finite) && shank.is_some_and(finite) && {
            let b = bore.unwrap().as_f64().unwrap();
            let s = shank.unwrap().as_f64().unwrap();
            s > 0.0
                && s <= b
                && row.get("shank_mm").and_then(Value::as_f64) == Some(b)
                && (s == b || row.get("reduction_sleeve").is_some_and(value_is_truthy))
        };
        prepared.insert("drill_socket_compatible".to_string(), Value::Bool(compat));
    }
    Ok(prepared)
}

// py: lathe_cam/drill_cycles.py::peck_schedule @ a3f7be5c0dcf
pub fn peck_schedule(
    depth_mm: f64,
    diameter_mm: f64,
    material_class: Option<&str>,
    peck_mm: Option<f64>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    if !(finite_f64(depth_mm) && depth_mm > 0.0 && finite_f64(diameter_mm) && diameter_mm > 0.0) {
        return Err(ScError::ValueError(
            "Positive finite peck depth and diameter required".to_string(),
        ));
    }
    if let Some(p) = peck_mm {
        if !finite_f64(p) || p <= 0.0 {
            return Err(ScError::ValueError(
                "Positive finite peck increment required".to_string(),
            ));
        }
    }
    let deep = depth_mm > DEEP_HOLE_DIAMETERS * diameter_mm;
    let mut increment = if deep {
        FIRST_PECK_DIAMETERS * diameter_mm
    } else {
        peck_mm.unwrap_or(depth_mm)
    };
    let mut result = Vec::new();
    let mut depth = 0.0_f64;
    let chip_break_mat = material_class.is_some_and(|m| CHIP_BREAK_MATERIALS.contains(&m));
    while depth < depth_mm - 1e-9 {
        let advance = increment.min(depth_mm - depth);
        depth = depth_mm.min(depth + advance);
        let mut item = JsonMap::new();
        item.insert("increment_mm".to_string(), Value::from(advance));
        item.insert("end_depth_mm".to_string(), Value::from(depth));
        item.insert("full_retract".to_string(), Value::Bool(true));
        item.insert(
            "chip_break_retract_mm".to_string(),
            Value::from(if deep && chip_break_mat {
                CHIP_BREAK_RETRACT_MM
            } else {
                0.0
            }),
        );
        result.push(item);
        if deep {
            increment = (MIN_PECK_DIAMETERS * diameter_mm).max(increment * PECK_REDUCTION_FACTOR);
        }
    }
    Ok(result)
}
