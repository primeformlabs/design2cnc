//! Shared numeric, formatting, material-group, and tool-identity helpers.

use serde_json::Value;

pub const CARBIDE_TO_HSS_SPEED: f64 = 3.0;
pub const DEFAULT_MILLING_GROUP: &str = "CN-ST";

/// Parse a finite number from a JSON value, rejecting booleans (matching Python's `_number`).
pub fn fin_num(value: Option<&Value>) -> Option<f64> {
    let v = value?;
    match v {
        Value::Bool(_) | Value::Null | Value::Array(_) | Value::Object(_) => None,
        Value::Number(n) => {
            let f = n.as_f64()?;
            if f.is_finite() {
                Some(f)
            } else {
                None
            }
        }
        Value::String(s) => {
            let f: f64 = s.trim().parse().ok()?;
            if f.is_finite() {
                Some(f)
            } else {
                None
            }
        }
    }
}

/// Parse a strictly positive finite number from a JSON value, rejecting booleans.
pub fn pos_num(value: Option<&Value>) -> Option<f64> {
    fin_num(value).filter(|&v| v > 0.0)
}

/// Parse a positive finite f64 from an Option<f64>.
pub fn pos_f64(value: Option<f64>) -> Option<f64> {
    value.filter(|&v| v.is_finite() && v > 0.0)
}

/// Parse a finite f64 from an Option<f64>.
pub fn fin_f64(value: Option<f64>) -> Option<f64> {
    value.filter(|&v| v.is_finite())
}

/// Round to `dp` decimal places using IEEE round-half-to-even (matching Python's `round(x, dp)`).
pub fn round_dp(x: f64, dp: i32) -> f64 {
    if !x.is_finite() {
        return x;
    }
    // Python's round(x, n): the double rounded at its exact decimal value, ties to even (CPython dtoa mode 3),
    // also for a negative n (sc_py::py_round). The scaled product (x * 10^n).round() is not exact: 199.795 * 100
    // is 19979.5 and gave 199.8 (Python: 199.79). The sign of zero stays: round(-0.0004, 3) is -0.0.
    sc_py::py_round(x, dp)
}

/// Format a floating-point number similarly to Python's `{x:g}` (6 significant digits,
/// stripping trailing zeros and decimal point, using scientific notation for `< 1e-4` or `>= 1e6`).
pub fn fmt_g(x: f64) -> String {
    if !x.is_finite() {
        return format!("{x}");
    }
    if x == 0.0 {
        return "0".to_string();
    }
    // The exponent after the rounding to 6 significant digits (999999.5 is 1e+06), as Python decides it.
    let sci = format!("{x:.5e}");
    let exp: i32 = sci.split_once('e').and_then(|(_, e)| e.parse().ok()).unwrap_or(0);
    if exp < -4 || exp >= 6 {
        let s = format!("{x:.5e}");
        if let Some((mantissa, exponent)) = s.split_once('e') {
            let trimmed = mantissa.trim_end_matches('0').trim_end_matches('.');
            let exp_val: i32 = exponent.parse().unwrap_or(0);
            let sign = if exp_val < 0 { '-' } else { '+' };
            return format!("{trimmed}e{sign}{:02}", exp_val.abs());
        }
        return s;
    }
    let decimals = (5 - exp).max(0) as usize;
    let formatted = format!("{x:.decimals$}");
    if formatted.contains('.') {
        let trimmed = formatted.trim_end_matches('0').trim_end_matches('.');
        if trimmed == "-0" {
            "0".to_string()
        } else {
            trimmed.to_string()
        }
    } else if formatted == "-0" {
        "0".to_string()
    } else {
        formatted
    }
}

/// Deduplicate strings preserving first-seen order (like Python's `dict.fromkeys`).
pub fn dedup_preserve(items: Vec<String>) -> Vec<String> {
    if items.len() <= 16 {
        let mut out = Vec::with_capacity(items.len());
        for item in items {
            if !out.contains(&item) {
                out.push(item);
            }
        }
        return out;
    }
    let mut seen = std::collections::HashSet::with_capacity(items.len());
    let mut out = Vec::with_capacity(items.len());
    for item in items {
        if seen.insert(item.clone()) {
            out.push(item);
        }
    }
    out
}

/// Normalize a material family token identically to `cost_pricing._family_token`.
pub fn family_token_cost(family: Option<&str>) -> String {
    family
        .unwrap_or("")
        .trim()
        .to_lowercase()
        .replace(' ', "_")
        .replace('-', "")
}

/// Normalize a material token identically to `setup_catalog.material_token`.
pub fn material_token(value: Option<&str>) -> String {
    let normalized = value
        .unwrap_or("")
        .trim()
        .to_lowercase()
        .replace('+', " plus ");
    let mut out = String::with_capacity(normalized.len());
    let mut prev_us = false;
    for ch in normalized.chars() {
        if ch.is_ascii_alphanumeric() {
            out.push(ch);
            prev_us = false;
        } else if !prev_us && !out.is_empty() {
            out.push('_');
            prev_us = true;
        }
    }
    out.trim_matches('_').to_string()
}

/// The CNC cutting data group of a material family (`cost_pricing.milling_cutting_group`).
pub fn milling_cutting_group(material_family: Option<&str>) -> &'static str {
    let tok = family_token_cost(material_family);
    match tok.as_str() {
        "steel" | "gi" => "CN-ST",
        "stainless" => "CN-SS",
        "aluminum" | "magnesium" => "CN-AL",
        "brass" | "copper" => "CN-CU",
        "tool_steel" | "titanium" => "CN-HD",
        "fr4" | "bakelite" => "CN-GF",
        "abs" | "hips" | "nylon" | "pbt" | "pe" | "peek" | "pei" | "pet" | "petg" | "pla"
        | "pmma" | "polycarbonate" | "pc" | "pom" | "pp" | "pps" | "ps" | "ptfe" | "pvc"
        | "tpu" | "resin" | "acetal" | "acrylic" | "hdpe" | "uhmw" => "CN-PL",
        _ => DEFAULT_MILLING_GROUP,
    }
}

/// The ISO material group of a family (`lathe_cam_runs.ISO_GROUPS` / `tool_wear.iso_group`),
/// with plastics mapped to `"N"` for catalogue tool lookup (`milling_catalogue.catalogue_tool_group`).
pub fn catalogue_tool_group(family: Option<&str>) -> Option<&'static str> {
    let tok = material_token(family);
    match tok.as_str() {
        "steel" | "gi" | "tool_steel" | "mild_steel" | "carbon_steel" | "alloy_steel" => Some("P"),
        "stainless" | "stainless_steel" => Some("M"),
        "cast_iron" => Some("K"),
        "aluminum" | "aluminium" | "brass" | "copper" | "magnesium" => Some("N"),
        "titanium" | "nickel" | "superalloy" => Some("S"),
        "hardened_steel" => Some("H"),
        "abs" | "bakelite" | "nylon" | "pe" | "peek" | "pet" | "petg" | "pla" | "pmma"
        | "polycarbonate" | "pc" | "pom" | "pp" | "pps" | "ptfe" | "pvc" | "acetal" | "acrylic"
        | "hdpe" | "uhmw" => Some("N"),
        _ => None,
    }
}

/// `"hss"` or `"carbide"` from the tool record (`cost_pricing.cutter_material`).
pub fn cutter_material(tool: Option<&Value>) -> Option<&'static str> {
    let t = tool?;
    let tm = t
        .get("tool_material")
        .and_then(Value::as_str)
        .unwrap_or("");
    let name = t.get("name").and_then(Value::as_str).unwrap_or("");
    let text = format!("{tm} {name}").to_lowercase();
    if text.contains("hss") || text.contains("high speed") {
        return Some("hss");
    }
    if text.contains("carbide") {
        Some("carbide")
    } else {
        None
    }
}

/// The surface speed of the cutting data (`kind`: `"drill"` or `"end_mill"`) for this tool's material
/// (`cost_pricing.tool_speed`).
pub fn tool_speed(speed: Option<f64>, kind: &str, tool: Option<&Value>) -> Option<f64> {
    let s = speed?;
    if s == 0.0 {
        return Some(s);
    }
    let mat = cutter_material(tool);
    if kind == "drill" && mat == Some("carbide") {
        return Some(s * CARBIDE_TO_HSS_SPEED);
    }
    if kind == "end_mill" && mat == Some("hss") {
        return Some(s / CARBIDE_TO_HSS_SPEED);
    }
    Some(s)
}

/// The store item id of an owned cutter record (`milling_plan_match.owned_cutter_id`).
pub fn owned_cutter_id(tool: &Value) -> Option<String> {
    if tool.get("source").and_then(Value::as_str) == Some("catalogue") {
        return None;
    }
    let id_val = tool.get("id")?;
    if id_val.is_null() {
        return None;
    }
    let identifier = match id_val {
        Value::String(s) if !s.is_empty() => s.clone(),
        Value::String(_) => return None,
        other => other.to_string(),
    };
    let asm_id = tool
        .get("assembly_id")
        .and_then(|v| match v {
            Value::String(s) => Some(s.clone()),
            Value::Null => None,
            other => Some(other.to_string()),
        })
        .unwrap_or_default();
    if identifier.starts_with("CAT-") || asm_id.starts_with("CAT-") {
        return None;
    }
    if identifier == asm_id {
        None
    } else {
        Some(identifier)
    }
}

/// Helper to read string representation of a JSON value (matching Python `str(v or "")`).
pub fn val_str(v: Option<&Value>) -> String {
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

#[cfg(test)]
mod round_tests {
    use super::*;

    /// Parity case: CPython round(-0.0004, 3) is -0.0; the old helper gave 0.0.
    #[test]
    fn round_dp_keeps_the_python_sign_of_zero() {
        assert!(round_dp(-0.0004, 3).is_sign_negative());
        assert_eq!(round_dp(1.0005, 3), 1.0);
    }
}
