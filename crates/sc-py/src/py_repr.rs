//! CPython 3.11 `repr()` / `str()` of a decoded JSON value (dict, list, str, int, float,
//! bool, None). Python messages often interpolate a list or dict with an f-string
//! (`f"... {items}"`), which gives the Python repr, not JSON.

use crate::json_fmt::py_float_repr;
use serde_json::Value;
use std::fmt::Write as _;

/// `repr(value)` for the Python object that `json.loads` gives for `value`.
///
/// - dict: `{'k': v, ...}` in insertion order (serde_json `preserve_order`)
/// - list: `[a, b]`
/// - str: CPython `unicode_repr` rules
/// - int: decimal, float: `repr(float)`, bool: `True`/`False`, null: `None`
pub fn py_repr(value: &Value) -> String {
    let mut out = String::new();
    write_repr(value, &mut out);
    out
}

/// `str(value)`: the same as `py_repr`, except a top-level str gives its text unchanged.
pub fn py_str_value(value: &Value) -> String {
    match value {
        Value::String(s) => s.clone(),
        other => py_repr(other),
    }
}

/// CPython `repr(str)`.
pub fn py_repr_str(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    write_str_repr(s, &mut out);
    out
}

fn write_repr(value: &Value, out: &mut String) {
    match value {
        Value::Null => out.push_str("None"),
        Value::Bool(true) => out.push_str("True"),
        Value::Bool(false) => out.push_str("False"),
        Value::Number(n) => {
            if let Some(i) = n.as_i64() {
                let _ = write!(out, "{i}");
            } else if let Some(u) = n.as_u64() {
                let _ = write!(out, "{u}");
            } else if let Some(f) = n.as_f64() {
                out.push_str(&py_float_repr(f));
            } else {
                out.push_str(&n.to_string());
            }
        }
        Value::String(s) => write_str_repr(s, out),
        Value::Array(items) => {
            out.push('[');
            for (i, item) in items.iter().enumerate() {
                if i > 0 {
                    out.push_str(", ");
                }
                write_repr(item, out);
            }
            out.push(']');
        }
        Value::Object(map) => {
            out.push('{');
            for (i, (k, v)) in map.iter().enumerate() {
                if i > 0 {
                    out.push_str(", ");
                }
                write_str_repr(k, out);
                out.push_str(": ");
                write_repr(v, out);
            }
            out.push('}');
        }
    }
}

fn write_str_repr(s: &str, out: &mut String) {
    // CPython: use ' unless the text has ' and no ".
    let quote = if s.contains('\'') && !s.contains('"') {
        '"'
    } else {
        '\''
    };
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
            c if (c as u32) < 0x20 || c as u32 == 0x7f => {
                let _ = write!(out, "\\x{:02x}", c as u32);
            }
            c if (c as u32) < 0x7f => out.push(c),
            c if is_printable(c) => out.push(c),
            c => {
                let cp = c as u32;
                if cp <= 0xff {
                    let _ = write!(out, "\\x{cp:02x}");
                } else if cp <= 0xffff {
                    let _ = write!(out, "\\u{cp:04x}");
                } else {
                    let _ = write!(out, "\\U{cp:08x}");
                }
            }
        }
    }
    out.push(quote);
}

/// Approximation of CPython `str.isprintable()` for non-ASCII characters.
///
/// Not printable: Cc, Zl, Zp, Zs (other than ASCII space), the common Cf characters,
/// private use (Co) and noncharacters. Unassigned code points (Cn) are not detected
/// (no Unicode tables here); they are rare in part data.
fn is_printable(c: char) -> bool {
    let cp = c as u32;
    if c.is_control() {
        return false;
    }
    !matches!(cp,
        // Zs
        0x00A0 | 0x1680 | 0x2000..=0x200A | 0x202F | 0x205F | 0x3000
        // Zl, Zp
        | 0x2028 | 0x2029
        // Cf
        | 0x00AD | 0x0600..=0x0605 | 0x061C | 0x06DD | 0x070F | 0x0890..=0x0891 | 0x08E2
        | 0x180E | 0x200B..=0x200F | 0x202A..=0x202E | 0x2060..=0x2064 | 0x2066..=0x206F
        | 0xFEFF | 0xFFF9..=0xFFFB | 0x110BD | 0x110CD | 0x13430..=0x1343F
        | 0x1BCA0..=0x1BCA3 | 0x1D173..=0x1D17A | 0xE0001 | 0xE0020..=0xE007F
        // Co
        | 0xE000..=0xF8FF | 0xF0000..=0xFFFFD | 0x100000..=0x10FFFD
        // noncharacters
        | 0xFDD0..=0xFDEF)
        && (cp & 0xFFFE) != 0xFFFE
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn scalars() {
        assert_eq!(py_repr(&json!(null)), "None");
        assert_eq!(py_repr(&json!(true)), "True");
        assert_eq!(py_repr(&json!(false)), "False");
        assert_eq!(py_repr(&json!(3)), "3");
        assert_eq!(py_repr(&json!(-7)), "-7");
        assert_eq!(py_repr(&json!(1.0)), "1.0");
        assert_eq!(py_repr(&json!(0.1)), "0.1");
        assert_eq!(py_repr(&json!(1e16)), "1e+16");
        assert_eq!(py_repr(&json!(1.5e-5)), "1.5e-05");
        assert_eq!(py_repr(&json!(u64::MAX)), "18446744073709551615");
    }

    #[test]
    fn strings() {
        assert_eq!(py_repr_str("abc"), "'abc'");
        assert_eq!(py_repr_str("it's"), "\"it's\"");
        assert_eq!(py_repr_str("it's \"x\""), "'it\\'s \"x\"'");
        assert_eq!(py_repr_str("say \"hi\""), "'say \"hi\"'");
        assert_eq!(py_repr_str("a\\b"), "'a\\\\b'");
        assert_eq!(py_repr_str("a\nb\r\tc"), "'a\\nb\\r\\tc'");
        assert_eq!(py_repr_str("\x00\x1f\x7f"), "'\\x00\\x1f\\x7f'");
        assert_eq!(py_repr_str("\u{85}\u{a0}"), "'\\x85\\xa0'");
        assert_eq!(
            py_repr_str("\u{e9}\u{2205}\u{1F600}"),
            "'\u{e9}\u{2205}\u{1F600}'"
        );
        assert_eq!(py_repr_str("\u{200b}\u{2028}"), "'\\u200b\\u2028'");
        assert_eq!(py_repr_str("\u{e0001}"), "'\\U000e0001'");
        assert_eq!(py_str_value(&json!("x'y")), "x'y");
    }

    #[test]
    fn containers() {
        assert_eq!(py_repr(&json!([])), "[]");
        assert_eq!(py_repr(&json!({})), "{}");
        let v = json!([{
            "code": "solid_turning_replay_blocked",
            "detail": "turning collision",
            "event_id": "common:4:profile:9",
            "check": "cutter against source part"
        }]);
        assert_eq!(
            py_repr(&v),
            "[{'code': 'solid_turning_replay_blocked', 'detail': 'turning collision', \
             'event_id': 'common:4:profile:9', 'check': 'cutter against source part'}]"
        );
        let inner = py_repr(&json!([{"code": "axis_travel_exceeded", "axis": "X"}]));
        let outer = json!([{"code": "common_route_unresolved", "detail": inner}]);
        assert_eq!(
            py_repr(&outer),
            "[{'code': 'common_route_unresolved', \
             'detail': \"[{'code': 'axis_travel_exceeded', 'axis': 'X'}]\"}]"
        );
        assert_eq!(
            py_repr(&json!({"a": [1, 2.5, null, true], "b": {"c": "d"}})),
            "{'a': [1, 2.5, None, True], 'b': {'c': 'd'}}"
        );
    }
}
