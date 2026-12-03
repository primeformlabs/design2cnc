//! Python 3.11 standard library calls that the port needs bit for bit: `math.hypot`, `math.dist`, `uuid.uuid5`,
//! `str.casefold`, and the FastAPI `HTTPException`.

use sc_py::{py_json_dumps, ScError, Value};
use serde_json::json;
use sha1::{Digest, Sha1};

/// `math.hypot(*values)` of CPython 3.11: the shared sc-py port of `vector_norm` (not the C library `hypot`).
pub use sc_py::{py_hypot, py_hypot_n};

/// `math.dist(p, q)` (the same length; Python raises ValueError otherwise).
pub fn py_dist(p: &[f64], q: &[f64]) -> Result<f64, ScError> {
    if p.len() != q.len() {
        return Err(ScError::ValueError("both points must have the same number of dimensions".into()));
    }
    let diffs: Vec<f64> = p.iter().zip(q).map(|(a, b)| a - b).collect();
    Ok(py_hypot_n(&diffs))
}

/// `math.dist` of two 2D points.
pub fn py_dist2(p: (f64, f64), q: (f64, f64)) -> f64 {
    py_hypot_n(&[p.0 - q.0, p.1 - q.1])
}

/// `math.dist` of two 3D points.
pub fn py_dist3(p: (f64, f64, f64), q: (f64, f64, f64)) -> f64 {
    py_hypot_n(&[p.0 - q.0, p.1 - q.1, p.2 - q.2])
}

/// The namespaces of the `uuid` module, as their 16 bytes.
pub const NAMESPACE_DNS: [u8; 16] = *b"\x6b\xa7\xb8\x10\x9d\xad\x11\xd1\x80\xb4\x00\xc0\x4f\xd4\x30\xc8";
pub const NAMESPACE_URL: [u8; 16] = *b"\x6b\xa7\xb8\x11\x9d\xad\x11\xd1\x80\xb4\x00\xc0\x4f\xd4\x30\xc8";
pub const NAMESPACE_OID: [u8; 16] = *b"\x6b\xa7\xb8\x12\x9d\xad\x11\xd1\x80\xb4\x00\xc0\x4f\xd4\x30\xc8";
pub const NAMESPACE_X500: [u8; 16] = *b"\x6b\xa7\xb8\x14\x9d\xad\x11\xd1\x80\xb4\x00\xc0\x4f\xd4\x30\xc8";

/// The 16 bytes of a UUID text (`uuid.UUID(text).bytes`): hex digits with or without hyphens, braces or `urn:uuid:`.
pub fn uuid_bytes(text: &str) -> Result<[u8; 16], ScError> {
    let t = text.trim_start_matches("urn:").trim_start_matches("uuid:");
    let hex_digits: String = t.chars().filter(|c| !matches!(c, '{' | '}' | '-')).collect();
    let raw = hex::decode(&hex_digits)
        .ok()
        .filter(|raw| raw.len() == 16)
        .ok_or_else(|| ScError::ValueError("badly formed hexadecimal UUID string".into()))?;
    let mut out = [0u8; 16];
    out.copy_from_slice(&raw);
    Ok(out)
}

/// `str(uuid.uuid5(namespace, name))`: SHA-1 of the namespace bytes and the UTF-8 name, version 5, RFC 4122 variant.
pub fn py_uuid5(namespace: &[u8; 16], name: &str) -> String {
    let mut hasher = Sha1::new();
    hasher.update(namespace);
    hasher.update(name.as_bytes());
    let digest = hasher.finalize();
    let mut b = [0u8; 16];
    b.copy_from_slice(&digest[..16]);
    b[6] = (b[6] & 0x0f) | 0x50;
    b[8] = (b[8] & 0x3f) | 0x80;
    let h = hex::encode(b);
    format!("{}-{}-{}-{}-{}", &h[0..8], &h[8..12], &h[12..16], &h[16..20], &h[20..32])
}

/// `text.casefold()`. The full case folds that differ from `str.lower()` for the text D2O meets (German sharp s,
/// long s, the Latin ligatures, Greek final sigma and the others of Unicode CaseFolding.txt status F and the common S
/// entries); every other character is `str.lower()` (`char::to_lowercase`).
pub fn py_casefold(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    for c in text.chars() {
        match c {
            'ß' | 'ẞ' => out.push_str("ss"),
            'ſ' => out.push('s'),
            'ς' => out.push('σ'),
            'ﬀ' => out.push_str("ff"),
            'ﬁ' => out.push_str("fi"),
            'ﬂ' => out.push_str("fl"),
            'ﬃ' => out.push_str("ffi"),
            'ﬄ' => out.push_str("ffl"),
            'ﬅ' | 'ﬆ' => out.push_str("st"),
            'ŉ' => out.push_str("ʼn"),
            'ǰ' => out.push_str("ǰ"),
            'ΐ' => out.push_str("ΐ"),
            'ΰ' => out.push_str("ΰ"),
            'և' => out.push_str("եւ"),
            'ϐ' => out.push('β'),
            'ϑ' => out.push('θ'),
            'ϕ' => out.push('φ'),
            'ϖ' => out.push('π'),
            'ϰ' => out.push('κ'),
            'ϱ' => out.push('ρ'),
            'ϵ' => out.push('ε'),
            'ẛ' => out.push('ṡ'),
            'µ' => out.push('μ'),
            'İ' => out.push_str("i̇"),
            _ => out.extend(c.to_lowercase()),
        }
    }
    out
}

/// FastAPI `HTTPException(status_code, detail)`: `ScError::Custom` of the kind "HTTPException" whose message is the
/// JSON `{"status_code": ..., "detail": ...}` (`http_exception_parts` reads it back).
pub fn http_exception(status_code: i64, detail: Value) -> ScError {
    ScError::Custom {
        kind: "HTTPException".into(),
        message: py_json_dumps(&json!({"status_code": status_code, "detail": detail}), false, None, true),
    }
}

/// `(status_code, detail)` of an `http_exception` error; None for any other error.
pub fn http_exception_parts(error: &ScError) -> Option<(i64, Value)> {
    match error {
        ScError::Custom { kind, message } if kind == "HTTPException" => {
            let value: Value = serde_json::from_str(message).ok()?;
            Some((value.get("status_code")?.as_i64()?, value.get("detail").cloned().unwrap_or(Value::Null)))
        }
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn python_values() {
        assert_eq!(py_hypot(3.0, 4.0), 5.0);
        // uuid.uuid5(uuid.NAMESPACE_DNS, "python.org")
        assert_eq!(py_uuid5(&NAMESPACE_DNS, "python.org"), "886313e1-3b8a-5372-9b90-0c9aee199e5d");
        assert_eq!(uuid_bytes("6ba7b810-9dad-11d1-80b4-00c04fd430c8").unwrap(), NAMESPACE_DNS);
        assert_eq!(py_casefold("Straße"), "strasse");
        let err = http_exception(409, json!({"code": "x"}));
        assert_eq!(http_exception_parts(&err), Some((409, json!({"code": "x"}))));
    }
}
