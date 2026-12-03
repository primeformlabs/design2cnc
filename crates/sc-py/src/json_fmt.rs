//! Exact Python `repr(float)`, `format()` / f-string mini-language, and `json.dumps`
//! (see rust/PLAN.md section 8).

use crate::error::{ScError, ScResult};
use serde_json::Value;
use std::fmt::Write as _;

/// Exact CPython `repr(float)` / `str(float)` formatting.
///
/// Follows CPython's `PyOS_double_to_string(x, 'r', 0, Py_DTSF_ADD_DOT_0)`:
/// - `nan` -> `"nan"`, `+inf` -> `"inf"`, `-inf` -> `"-inf"`
/// - `0.0` -> `"0.0"`, `-0.0` -> `"-0.0"`
/// - Fixed-point for `1e-4 <= |x| < 1e16` (always including `.0` for whole numbers)
/// - Scientific notation for `|x| < 1e-4` or `|x| >= 1e16`, with explicit `+`/`-`
///   and at least 2 exponent digits (`1e-05`, `1e+16`).
pub fn py_float_repr(x: f64) -> String {
    if x.is_nan() {
        return "nan".to_string();
    }
    if x.is_infinite() {
        return if x.is_sign_negative() {
            "-inf".to_string()
        } else {
            "inf".to_string()
        };
    }
    if x == 0.0 {
        return if x.is_sign_negative() {
            "-0.0".to_string()
        } else {
            "0.0".to_string()
        };
    }

    let neg = x.is_sign_negative();
    let abs_x = x.abs();
    // Rust's `{:e}` formats shortest exact round-trip decimal digits (Dragonbox).
    let sci = format!("{abs_x:e}");
    let (mant, exp_str) = sci.split_once('e').unwrap_or((&sci, "0"));
    let exp: i32 = exp_str.parse().unwrap_or(0);
    let digits: String = mant.chars().filter(|c| c.is_ascii_digit()).collect();
    let ndigits = digits.len() as i32;

    let mut out = String::with_capacity(digits.len() + 10);
    if neg {
        out.push('-');
    }

    if (-4..16).contains(&exp) {
        if exp < 0 {
            out.push_str("0.");
            for _ in 0..(-exp - 1) {
                out.push('0');
            }
            out.push_str(&digits);
        } else {
            let int_len = (exp + 1) as usize;
            if int_len >= digits.len() {
                out.push_str(&digits);
                for _ in 0..(int_len - digits.len()) {
                    out.push('0');
                }
                out.push_str(".0");
            } else {
                out.push_str(&digits[..int_len]);
                out.push('.');
                out.push_str(&digits[int_len..]);
            }
        }
    } else {
        let _ = ndigits;
        let mut chars = digits.chars();
        if let Some(first) = chars.next() {
            out.push(first);
        }
        let rest: String = chars.collect();
        if !rest.is_empty() {
            out.push('.');
            out.push_str(&rest);
        }
        if exp >= 0 {
            let _ = write!(out, "e+{exp:02}");
        } else {
            let _ = write!(out, "e-{:02}", -exp);
        }
    }
    out
}

/// Exact CPython `json.dumps(obj, sort_keys=..., separators=..., ensure_ascii=...)`.
///
/// Matches CPython byte-for-byte for hashing/fingerprinting (`hashlib`):
/// - Default separators: `(", ", ": ")`
/// - Floats formatted via `py_float_repr` (with JSON `NaN`/`Infinity`/`-Infinity`)
/// - Non-ASCII escaped as lowercase `\uXXXX` (including UTF-16 surrogate pairs) when `ensure_ascii=true`
/// - Keys sorted by Unicode scalar order when `sort_keys=true`
pub fn py_json_dumps(
    value: &Value,
    sort_keys: bool,
    separators: Option<(&str, &str)>,
    ensure_ascii: bool,
) -> String {
    let (item_sep, key_sep) = separators.unwrap_or((", ", ": "));
    let mut out = String::new();
    write_json_value(value, sort_keys, item_sep, key_sep, ensure_ascii, &mut out);
    out
}

/// Compact canonical `json.dumps(obj, sort_keys=True, separators=(",", ":"), ensure_ascii=True)`.
pub fn py_json_dumps_canonical(value: &Value) -> String {
    py_json_dumps(value, true, Some((",", ":")), true)
}

fn write_json_string(s: &str, ensure_ascii: bool, out: &mut String) {
    out.push('"');
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\x08' => out.push_str("\\b"),
            '\x0c' => out.push_str("\\f"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c if ensure_ascii && (c as u32) >= 0x80 => {
                let mut buf = [0u16; 2];
                for unit in c.encode_utf16(&mut buf) {
                    let _ = write!(out, "\\u{:04x}", unit);
                }
            }
            c => out.push(c),
        }
    }
    out.push('"');
}

fn write_json_number(n: &serde_json::Number, out: &mut String) {
    if let Some(i) = n.as_i64() {
        let _ = write!(out, "{i}");
    } else if let Some(u) = n.as_u64() {
        let _ = write!(out, "{u}");
    } else if let Some(f) = n.as_f64() {
        if f.is_nan() {
            out.push_str("NaN");
        } else if f.is_infinite() {
            if f.is_sign_negative() {
                out.push_str("-Infinity");
            } else {
                out.push_str("Infinity");
            }
        } else {
            out.push_str(&py_float_repr(f));
        }
    } else {
        out.push_str(&n.to_string());
    }
}

fn write_json_value(
    value: &Value,
    sort_keys: bool,
    item_sep: &str,
    key_sep: &str,
    ensure_ascii: bool,
    out: &mut String,
) {
    match value {
        Value::Null => out.push_str("null"),
        Value::Bool(b) => out.push_str(if *b { "true" } else { "false" }),
        Value::Number(n) => write_json_number(n, out),
        Value::String(s) => write_json_string(s, ensure_ascii, out),
        Value::Array(arr) => {
            out.push('[');
            for (idx, elem) in arr.iter().enumerate() {
                if idx > 0 {
                    out.push_str(item_sep);
                }
                write_json_value(elem, sort_keys, item_sep, key_sep, ensure_ascii, out);
            }
            out.push(']');
        }
        Value::Object(map) => {
            out.push('{');
            if sort_keys {
                let mut entries: Vec<(&String, &Value)> = map.iter().collect();
                entries.sort_by(|a, b| a.0.cmp(b.0));
                for (idx, (k, v)) in entries.into_iter().enumerate() {
                    if idx > 0 {
                        out.push_str(item_sep);
                    }
                    write_json_string(k, ensure_ascii, out);
                    out.push_str(key_sep);
                    write_json_value(v, sort_keys, item_sep, key_sep, ensure_ascii, out);
                }
            } else {
                for (idx, (k, v)) in map.iter().enumerate() {
                    if idx > 0 {
                        out.push_str(item_sep);
                    }
                    write_json_string(k, ensure_ascii, out);
                    out.push_str(key_sep);
                    write_json_value(v, sort_keys, item_sep, key_sep, ensure_ascii, out);
                }
            }
            out.push('}');
        }
    }
}

// ---------------------------------------------------------------------------
// Python `format(value, spec)` / f-string format mini-language
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
pub enum PyFormatValue<'a> {
    Float(f64),
    Int(i64),
    Str(&'a str),
}

impl From<f64> for PyFormatValue<'static> {
    fn from(v: f64) -> Self {
        Self::Float(v)
    }
}

impl From<i64> for PyFormatValue<'static> {
    fn from(v: i64) -> Self {
        Self::Int(v)
    }
}

impl From<i32> for PyFormatValue<'static> {
    fn from(v: i32) -> Self {
        Self::Int(v as i64)
    }
}

impl From<usize> for PyFormatValue<'static> {
    fn from(v: usize) -> Self {
        Self::Int(v as i64)
    }
}

impl<'a> From<&'a str> for PyFormatValue<'a> {
    fn from(v: &'a str) -> Self {
        Self::Str(v)
    }
}

struct FormatSpec {
    fill: char,
    align: Option<char>,
    sign: Option<char>,
    alt: bool,
    zero: bool,
    width: usize,
    grouping: Option<char>,
    precision: Option<usize>,
    ty: Option<char>,
}

fn parse_format_spec(spec: &str) -> ScResult<FormatSpec> {
    let chars: Vec<char> = spec.chars().collect();
    let mut i = 0;
    let n = chars.len();

    let mut fill = ' ';
    let mut align = None;
    if i + 1 < n && matches!(chars[i + 1], '<' | '>' | '^' | '=') {
        fill = chars[i];
        align = Some(chars[i + 1]);
        i += 2;
    } else if i < n && matches!(chars[i], '<' | '>' | '^' | '=') {
        align = Some(chars[i]);
        i += 1;
    }

    let mut sign = None;
    if i < n && matches!(chars[i], '+' | '-' | ' ') {
        sign = Some(chars[i]);
        i += 1;
    }

    let mut alt = false;
    if i < n && chars[i] == '#' {
        alt = true;
        i += 1;
    }

    let mut zero = false;
    if i < n && chars[i] == '0' {
        zero = true;
        i += 1;
    }

    let mut width = 0usize;
    while i < n && chars[i].is_ascii_digit() {
        width = width * 10 + (chars[i] as usize - '0' as usize);
        i += 1;
    }

    let mut grouping = None;
    if i < n && matches!(chars[i], ',' | '_') {
        grouping = Some(chars[i]);
        i += 1;
    }

    let mut precision = None;
    if i < n && chars[i] == '.' {
        i += 1;
        let start = i;
        let mut p = 0usize;
        while i < n && chars[i].is_ascii_digit() {
            p = p * 10 + (chars[i] as usize - '0' as usize);
            i += 1;
        }
        if i == start {
            return Err(ScError::ValueError(format!(
                "Format specifier missing precision: {spec}"
            )));
        }
        precision = Some(p);
    }

    let mut ty = None;
    if i < n {
        ty = Some(chars[i]);
        i += 1;
    }
    if i != n {
        return Err(ScError::ValueError(format!(
            "Invalid format specifier: {spec}"
        )));
    }

    Ok(FormatSpec {
        fill,
        align,
        sign,
        alt,
        zero,
        width,
        grouping,
        precision,
        ty,
    })
}

fn apply_alignment(prefix: &str, body: &str, spec: &FormatSpec, default_align: char) -> String {
    let total_chars = prefix.chars().count() + body.chars().count();
    if total_chars >= spec.width {
        return format!("{prefix}{body}");
    }
    let pad_len = spec.width - total_chars;
    let (align, fill) = if spec.align.is_none() && spec.zero {
        ('=', '0')
    } else {
        (spec.align.unwrap_or(default_align), spec.fill)
    };
    match align {
        '<' => {
            let mut s = format!("{prefix}{body}");
            for _ in 0..pad_len {
                s.push(fill);
            }
            s
        }
        '>' => {
            let mut s = String::with_capacity(spec.width);
            for _ in 0..pad_len {
                s.push(fill);
            }
            s.push_str(prefix);
            s.push_str(body);
            s
        }
        '=' => {
            let mut s = String::with_capacity(spec.width);
            s.push_str(prefix);
            for _ in 0..pad_len {
                s.push(fill);
            }
            s.push_str(body);
            s
        }
        '^' => {
            let left = pad_len / 2;
            let right = pad_len - left;
            let mut s = String::with_capacity(spec.width);
            for _ in 0..left {
                s.push(fill);
            }
            s.push_str(prefix);
            s.push_str(body);
            for _ in 0..right {
                s.push(fill);
            }
            s
        }
        _ => format!("{prefix}{body}"),
    }
}

fn insert_grouping(int_part: &str, sep: char) -> String {
    let bytes = int_part.as_bytes();
    if bytes.len() <= 3 {
        return int_part.to_string();
    }
    let mut out = String::with_capacity(bytes.len() + bytes.len() / 3);
    let rem = bytes.len() % 3;
    if rem > 0 {
        out.push_str(&int_part[..rem]);
        if rem < bytes.len() {
            out.push(sep);
        }
    }
    let mut idx = rem;
    while idx < bytes.len() {
        out.push_str(&int_part[idx..idx + 3]);
        idx += 3;
        if idx < bytes.len() {
            out.push(sep);
        }
    }
    out
}

fn format_sci(abs_x: f64, prec: usize, upper: bool, alt: bool) -> String {
    let raw = format!("{abs_x:.prec$e}");
    let (mant, exp_str) = raw.split_once('e').unwrap_or((&raw, "0"));
    let exp: i32 = exp_str.parse().unwrap_or(0);
    let mant_out = if prec == 0 && alt && !mant.contains('.') {
        format!("{mant}.")
    } else {
        mant.to_string()
    };
    let e_ch = if upper { 'E' } else { 'e' };
    if exp >= 0 {
        format!("{mant_out}{e_ch}+{exp:02}")
    } else {
        format!("{mant_out}{e_ch}-{:02}", -exp)
    }
}

fn format_general(abs_x: f64, prec: usize, upper: bool, alt: bool) -> String {
    let p = prec.max(1);
    let sci = format!("{:.*e}", p - 1, abs_x);
    let (mant, exp_str) = sci.split_once('e').unwrap_or((&sci, "0"));
    let exp: i32 = exp_str.parse().unwrap_or(0);
    if exp >= -4 && exp < (p as i32) {
        let frac_prec = ((p as i32) - 1 - exp).max(0) as usize;
        let mut s = format!("{abs_x:.frac_prec$}");
        if !alt && s.contains('.') {
            while s.ends_with('0') {
                s.pop();
            }
            if s.ends_with('.') {
                s.pop();
            }
        } else if alt && !s.contains('.') {
            s.push('.');
        }
        s
    } else {
        let mut m = mant.to_string();
        if !alt && m.contains('.') {
            while m.ends_with('0') {
                m.pop();
            }
            if m.ends_with('.') {
                m.pop();
            }
        } else if alt && !m.contains('.') {
            m.push('.');
        }
        let e_ch = if upper { 'E' } else { 'e' };
        if exp >= 0 {
            format!("{m}{e_ch}+{exp:02}")
        } else {
            format!("{m}{e_ch}-{:02}", -exp)
        }
    }
}

/// Format a value using Python's format specification mini-language (`format(val, spec)`).
pub fn py_format<'a>(spec: &str, value: impl Into<PyFormatValue<'a>>) -> ScResult<String> {
    let parsed = parse_format_spec(spec)?;
    let val = value.into();

    match val {
        PyFormatValue::Str(s) => {
            if let Some(t) = parsed.ty {
                if t != 's' {
                    return Err(ScError::ValueError(format!(
                        "Unknown format code '{t}' for object of type 'str'"
                    )));
                }
            }
            let body: String = match parsed.precision {
                Some(p) => s.chars().take(p).collect(),
                None => s.to_string(),
            };
            Ok(apply_alignment("", &body, &parsed, '<'))
        }
        PyFormatValue::Int(n) => {
            if matches!(parsed.ty, Some('f' | 'F' | 'e' | 'E' | 'g' | 'G' | '%')) {
                return py_format(spec, PyFormatValue::Float(n as f64));
            }
            let sign_prefix = if n < 0 {
                "-"
            } else {
                match parsed.sign {
                    Some('+') => "+",
                    Some(' ') => " ",
                    _ => "",
                }
            };
            let mag: u128 = (n as i128).unsigned_abs();
            let (base_prefix, mut body) = match parsed.ty.unwrap_or('d') {
                'd' | 'n' => ("", format!("{mag}")),
                'x' => (if parsed.alt { "0x" } else { "" }, format!("{mag:x}")),
                'X' => (if parsed.alt { "0X" } else { "" }, format!("{mag:X}")),
                'o' => (if parsed.alt { "0o" } else { "" }, format!("{mag:o}")),
                'b' => (if parsed.alt { "0b" } else { "" }, format!("{mag:b}")),
                'c' => {
                    let ch = char::from_u32(mag as u32)
                        .ok_or_else(|| ScError::OverflowError("%c arg not in range".into()))?;
                    ("", ch.to_string())
                }
                other => {
                    return Err(ScError::ValueError(format!(
                        "Unknown format code '{other}' for object of type 'int'"
                    )))
                }
            };
            if let Some(sep) = parsed.grouping {
                if matches!(parsed.ty, None | Some('d')) {
                    body = insert_grouping(&body, sep);
                }
            }
            let prefix = format!("{sign_prefix}{base_prefix}");
            Ok(apply_alignment(&prefix, &body, &parsed, '>'))
        }
        PyFormatValue::Float(x) => {
            if x.is_nan() || x.is_infinite() {
                let upper = matches!(parsed.ty, Some('F' | 'E' | 'G'));
                let sign_prefix = if x.is_nan() {
                    match parsed.sign {
                        Some('+') => "+",
                        Some(' ') => " ",
                        _ => "",
                    }
                } else if x.is_sign_negative() {
                    "-"
                } else {
                    match parsed.sign {
                        Some('+') => "+",
                        Some(' ') => " ",
                        _ => "",
                    }
                };
                let word = if x.is_nan() {
                    if upper {
                        "NAN"
                    } else {
                        "nan"
                    }
                } else if upper {
                    "INF"
                } else {
                    "inf"
                };
                return Ok(apply_alignment(sign_prefix, word, &parsed, '>'));
            }

            let sign_prefix = if x.is_sign_negative() {
                "-"
            } else {
                match parsed.sign {
                    Some('+') => "+",
                    Some(' ') => " ",
                    _ => "",
                }
            };
            let abs_x = x.abs();
            let mut body = match parsed.ty {
                None => match parsed.precision {
                    None => py_float_repr(abs_x),
                    Some(p) => format_general(abs_x, p, false, parsed.alt),
                },
                Some('f' | 'F') => {
                    let p = parsed.precision.unwrap_or(6);
                    let mut s = format!("{abs_x:.p$}");
                    if parsed.alt && p == 0 && !s.contains('.') {
                        s.push('.');
                    }
                    s
                }
                Some('e') => format_sci(abs_x, parsed.precision.unwrap_or(6), false, parsed.alt),
                Some('E') => format_sci(abs_x, parsed.precision.unwrap_or(6), true, parsed.alt),
                Some('g') => {
                    format_general(abs_x, parsed.precision.unwrap_or(6), false, parsed.alt)
                }
                Some('G') => format_general(abs_x, parsed.precision.unwrap_or(6), true, parsed.alt),
                Some('%') => {
                    let p = parsed.precision.unwrap_or(6);
                    let scaled = abs_x * 100.0;
                    let mut s = format!("{scaled:.p$}");
                    if parsed.alt && p == 0 && !s.contains('.') {
                        s.push('.');
                    }
                    s.push('%');
                    s
                }
                Some(other) => {
                    return Err(ScError::ValueError(format!(
                        "Unknown format code '{other}' for object of type 'float'"
                    )))
                }
            };

            if let Some(sep) = parsed.grouping {
                if let Some((int_p, frac_p)) = body.split_once('.') {
                    body = format!("{}.{frac_p}", insert_grouping(int_p, sep));
                } else if let Some((int_p, pct)) = body.strip_suffix('%').map(|s| (s, "%")) {
                    body = format!("{}{pct}", insert_grouping(int_p, sep));
                } else {
                    body = insert_grouping(&body, sep);
                }
            }

            Ok(apply_alignment(sign_prefix, &body, &parsed, '>'))
        }
    }
}
