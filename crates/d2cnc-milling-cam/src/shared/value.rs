//! Python value semantics on `serde_json::Value`.
//!
//! The Python engine passes dicts and lists, and its outputs are dicts that the price and the pages read. The port
//! keeps them as `Value` (serde_json with `preserve_order`, so the key order is the Python insertion order, and
//! `float_roundtrip`, so a parsed float equals the Python float). Python `int` stays an integer `Value` and Python
//! `float` a float `Value` (json.dumps writes `1` and `1.0`; so does serde_json).
//!
//! Rules for the porter:
//! - `d.get("k")` is `get(d, "k")` (None when `d` has no key `k`). Python raises when `d` is no dict; where the
//!   Python code can meet a non-dict, it checks `isinstance` first, so port that check too.
//! - `x or y` is `or(x, y)`; `bool(x)` is `truthy(x)`; `float(x)` is `py_float(x)?`; `int(x)` is `py_int_of(x)?`;
//!   `str(x)` is `py_str(x)`; `repr(x)` is `py_repr(x)`; `a == b` on values is `py_eq(a, b)`.
//! - A Python exception is an `ScError` of the same class (`sc_py::ScError`), so a caller that catches
//!   `(TypeError, ValueError)` matches the same cases.
//! - NaN and infinity have no JSON form: serde_json stores them as null. Python code that keeps `float("inf")` in a
//!   local is ported with an `f64` local, never a `Value`.

use sc_py::{py_float_repr, JsonMap, ScError, ScResult, Value};

pub type Dict = JsonMap<String, Value>;

/// Python `None`.
pub static NONE: Value = Value::Null;

/// `d.get(key)`: the value, or None when `d` is no dict or has no `key`.
pub fn get<'a>(d: &'a Value, key: &str) -> &'a Value {
    match d {
        Value::Object(map) => map.get(key).unwrap_or(&NONE),
        _ => &NONE,
    }
}

/// `d.get(a, {}).get(b, {})...`: None as soon as a level is missing or no dict.
pub fn get_path<'a>(d: &'a Value, keys: &[&str]) -> &'a Value {
    keys.iter().fold(d, |cur, key| get(cur, key))
}

/// Python `bool(x)`.
pub fn truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => {
            if let Some(i) = n.as_i64() {
                i != 0
            } else if let Some(u) = n.as_u64() {
                u != 0
            } else {
                n.as_f64().map(|f| f != 0.0).unwrap_or(false)
            }
        }
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(o) => !o.is_empty(),
    }
}

/// Python `a or b`.
pub fn or<'a>(a: &'a Value, b: &'a Value) -> &'a Value {
    if truthy(a) {
        a
    } else {
        b
    }
}

pub fn is_dict(v: &Value) -> bool {
    matches!(v, Value::Object(_))
}

pub fn is_list(v: &Value) -> bool {
    matches!(v, Value::Array(_))
}

pub fn is_str(v: &Value) -> bool {
    matches!(v, Value::String(_))
}

/// `isinstance(v, (int, float))`: true for a bool too, as in Python (bool is an int).
pub fn is_number(v: &Value) -> bool {
    matches!(v, Value::Number(_) | Value::Bool(_))
}

/// `isinstance(v, (int, float)) and not isinstance(v, bool)`.
pub fn is_number_not_bool(v: &Value) -> bool {
    matches!(v, Value::Number(_))
}

/// `isinstance(v, int)` for a JSON integer (not a bool: check `is_number` for that).
pub fn is_int(v: &Value) -> bool {
    matches!(v, Value::Number(n) if n.is_i64() || n.is_u64())
}

/// `list(v or [])` read-only: the items, or none for null and the other scalars. A JSON object stops the run:
/// Python `list(dict)` gives the keys, which no port site wants. A type-checked read uses `items_if_list`.
#[track_caller]
pub fn as_list(v: &Value) -> &[Value] {
    match v {
        Value::Array(a) => a.as_slice(),
        Value::Object(map) => {
            let keys: Vec<&str> = map.keys().take(5).map(String::as_str).collect();
            panic!("as_list: a JSON object, not a list, at {} (keys {:?})", std::panic::Location::caller(), keys)
        }
        _ => &[],
    }
}

/// `v if isinstance(v, list) else []`: the items of a list, and none for any other value, also a dict. Use it where
/// the Python code checks the type first, or iterates and then drops each item that is no dict (a dict gives only
/// key strings there, so nothing stays). Elsewhere use `as_list`, which stops on a dict.
pub fn items_if_list(v: &Value) -> &[Value] {
    match v {
        Value::Array(a) => a.as_slice(),
        _ => &[],
    }
}

/// `v if isinstance(v, dict) else None`.
pub fn as_dict(v: &Value) -> Option<&Dict> {
    match v {
        Value::Object(map) => Some(map),
        _ => None,
    }
}

/// A Python float as a `Value` (None for NaN or infinity: they have no JSON form).
pub fn num_f(x: f64) -> Value {
    serde_json::Number::from_f64(x).map(Value::Number).unwrap_or(Value::Null)
}

/// A Python int as a `Value`.
pub fn num_i(x: i64) -> Value {
    Value::from(x)
}

fn type_name(v: &Value) -> &'static str {
    match v {
        Value::Null => "NoneType",
        Value::Bool(_) => "bool",
        Value::Number(n) if n.is_f64() => "float",
        Value::Number(_) => "int",
        Value::String(_) => "str",
        Value::Array(_) => "list",
        Value::Object(_) => "dict",
    }
}

/// Python numeric text: strip the white space, remove underscores between digits (else None).
fn numeric_text(s: &str) -> Option<String> {
    let t = s.trim();
    if t.is_empty() {
        return None;
    }
    if !t.contains('_') {
        return Some(t.to_string());
    }
    let chars: Vec<char> = t.chars().collect();
    for (i, c) in chars.iter().enumerate() {
        if *c == '_' {
            let before = i > 0 && chars[i - 1].is_ascii_digit();
            let after = i + 1 < chars.len() && chars[i + 1].is_ascii_digit();
            if !(before && after) {
                return None;
            }
        }
    }
    Some(t.replace('_', ""))
}

fn parse_py_float(s: &str) -> Option<f64> {
    let t = numeric_text(s)?;
    let lower = t.to_ascii_lowercase();
    let (sign, body) = match lower.strip_prefix('-') {
        Some(rest) => (-1.0, rest),
        None => (1.0, lower.strip_prefix('+').unwrap_or(&lower)),
    };
    match body {
        "inf" | "infinity" => return Some(sign * f64::INFINITY),
        "nan" => return Some(f64::NAN),
        _ => {}
    }
    // Python takes only digits, one point and an exponent; Rust's parser takes the same forms for these.
    if !body.chars().all(|c| c.is_ascii_digit() || matches!(c, '.' | 'e' | '+' | '-')) || body.starts_with('e') {
        return None;
    }
    t.parse::<f64>().ok()
}

/// Python `float(v)`.
pub fn py_float(v: &Value) -> ScResult<f64> {
    match v {
        Value::Number(n) => Ok(n.as_f64().unwrap_or(0.0)),
        Value::Bool(b) => Ok(if *b { 1.0 } else { 0.0 }),
        Value::String(s) => parse_py_float(s)
            .ok_or_else(|| ScError::value_error(format!("could not convert string to float: {}", py_repr(v)))),
        _ => Err(ScError::type_error(format!(
            "float() argument must be a string or a real number, not '{}'",
            type_name(v)
        ))),
    }
}

/// Python `int(v)` (a float truncates toward zero; a string must be an integer).
pub fn py_int_of(v: &Value) -> ScResult<i64> {
    match v {
        Value::Number(n) => {
            if let Some(i) = n.as_i64() {
                return Ok(i);
            }
            if let Some(u) = n.as_u64() {
                return i64::try_from(u).map_err(|_| ScError::OverflowError("int too large".into()));
            }
            let f = n.as_f64().unwrap_or(0.0);
            sc_py::py_int(f)
        }
        Value::Bool(b) => Ok(i64::from(*b)),
        Value::String(s) => numeric_text(s).and_then(|t| t.parse::<i64>().ok()).ok_or_else(|| {
            ScError::value_error(format!("invalid literal for int() with base 10: {}", py_repr(v)))
        }),
        _ => Err(ScError::type_error(format!(
            "int() argument must be a string, a bytes-like object or a real number, not '{}'",
            type_name(v)
        ))),
    }
}

fn py_str_repr(s: &str) -> String {
    let quote = if s.contains('\'') && !s.contains('"') { '"' } else { '\'' };
    let mut out = String::with_capacity(s.len() + 2);
    out.push(quote);
    for c in s.chars() {
        match c {
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if c == quote => {
                out.push('\\');
                out.push(c);
            }
            c if (c as u32) < 0x20 || c as u32 == 0x7f => out.push_str(&format!("\\x{:02x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push(quote);
    out
}

fn number_text(n: &serde_json::Number) -> String {
    if let Some(i) = n.as_i64() {
        i.to_string()
    } else if let Some(u) = n.as_u64() {
        u.to_string()
    } else {
        py_float_repr(n.as_f64().unwrap_or(0.0))
    }
}

/// Python `repr(v)`.
pub fn py_repr(v: &Value) -> String {
    match v {
        Value::Null => "None".into(),
        Value::Bool(true) => "True".into(),
        Value::Bool(false) => "False".into(),
        Value::Number(n) => number_text(n),
        Value::String(s) => py_str_repr(s),
        Value::Array(a) => format!("[{}]", a.iter().map(py_repr).collect::<Vec<_>>().join(", ")),
        Value::Object(o) => format!(
            "{{{}}}",
            o.iter().map(|(k, v)| format!("{}: {}", py_str_repr(k), py_repr(v))).collect::<Vec<_>>().join(", ")
        ),
    }
}

/// Python `str(v)`.
pub fn py_str(v: &Value) -> String {
    match v {
        Value::String(s) => s.clone(),
        other => py_repr(other),
    }
}

fn as_py_number(v: &Value) -> Option<f64> {
    match v {
        Value::Bool(b) => Some(if *b { 1.0 } else { 0.0 }),
        Value::Number(n) => n.as_f64(),
        _ => None,
    }
}

/// Python `a == b` (1 == 1.0 == True; dicts by keys and values, in any order; lists in order).
pub fn py_eq(a: &Value, b: &Value) -> bool {
    match (a, b) {
        (Value::Number(x), Value::Number(y)) => match (x.as_i64(), y.as_i64()) {
            (Some(i), Some(j)) => i == j,
            _ => x.as_f64() == y.as_f64(),
        },
        (Value::Array(x), Value::Array(y)) => x.len() == y.len() && x.iter().zip(y).all(|(p, q)| py_eq(p, q)),
        (Value::Object(x), Value::Object(y)) => {
            x.len() == y.len() && x.iter().all(|(k, v)| y.get(k).map(|w| py_eq(v, w)).unwrap_or(false))
        }
        (Value::Bool(_), Value::Number(_)) | (Value::Number(_), Value::Bool(_)) => as_py_number(a) == as_py_number(b),
        _ => a == b,
    }
}

/// `d.get(key)` when it is a str (else None): `cutter.get("category") == "end_mill"` is
/// `get_str(cutter, "category") == Some("end_mill")`.
pub fn get_str<'a>(d: &'a Value, key: &str) -> Option<&'a str> {
    get(d, key).as_str()
}

/// `v in {"a", "b"}` for a set of strings: false when `v` is no str.
pub fn str_in(v: &Value, set: &[&str]) -> bool {
    v.as_str().map(|s| set.contains(&s)).unwrap_or(false)
}

/// Python `bool(x)` for an optional number: None, 0 and 0.0 are false; NaN is true.
pub fn num_truthy(x: Option<f64>) -> bool {
    matches!(x, Some(v) if v != 0.0 || v.is_nan())
}

/// Python `a or b` on optional numbers (`_number(x) or _number(y)`).
pub fn or_num(a: Option<f64>, b: Option<f64>) -> Option<f64> {
    if num_truthy(a) {
        a
    } else {
        b
    }
}

/// Python `min(a, b)` on two floats: `b` only when `b < a` (so NaN and -0.0 behave as in Python).
pub fn py_min2(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

/// Python `max(a, b)` on two floats: `b` only when `b > a`.
pub fn py_max2(a: f64, b: f64) -> f64 {
    if b > a {
        b
    } else {
        a
    }
}

/// Python `f"{x:g}"`.
pub fn fmt_g(x: f64) -> String {
    sc_py::py_format("g", x).unwrap_or_else(|_| py_float_repr(x))
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn python_semantics() {
        assert!(!truthy(&json!(0.0)) && truthy(&json!("0")) && !truthy(&json!({})));
        assert_eq!(py_float(&json!(" 1_000.5 ")).unwrap(), 1000.5);
        assert!(py_float(&json!("1__0")).is_err() && py_float(&Value::Null).is_err());
        assert_eq!(py_int_of(&json!(-2.9)).unwrap(), -2);
        assert!(py_int_of(&json!("1.5")).is_err());
        assert!(py_eq(&json!({"a": [1, true]}), &json!({"a": [1.0, 1]})));
        assert_eq!(py_repr(&json!({"a": [1, 2.0, null, "it's"]})), "{'a': [1, 2.0, None, \"it's\"]}");
        assert_eq!(get_path(&json!({"a": {"b": 3}}), &["a", "b"]), &json!(3));
        assert_eq!(get(&json!([1]), "a"), &Value::Null);
        assert_eq!(or_num(Some(0.0), Some(2.0)), Some(2.0));
        assert_eq!((fmt_g(12.5), fmt_g(3.0), fmt_g(0.1 + 0.2), fmt_g(1e-5)), ("12.5".into(), "3".into(), "0.3".into(), "1e-05".into()));
    }
}
