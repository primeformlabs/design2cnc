//! B1 partial 1:1 Rust port of `backend/app/services/feature_tolerance_binding.py`: only the functions that the
//! milling engine calls (`feature_snapshot` and its helpers). Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;
use sha2::{Digest, Sha256};

/// `SIGNATURE_DECIMALS`
pub const SIGNATURE_DECIMALS: i32 = 3;

// py: backend/app/services/feature_tolerance_binding.py::_rounded @ e157bb443856
/// Every float rounded to `SIGNATURE_DECIMALS` (a JSON value has no non-finite float; an int stays an int).
pub fn _rounded(value: &Value) -> Value {
    match value {
        Value::Number(n) if n.is_f64() => {
            let rounded = py_round(n.as_f64().unwrap_or(0.0), SIGNATURE_DECIMALS);
            num_f(if rounded == 0.0 { 0.0 } else { rounded })
        }
        Value::Object(map) => Value::Object(map.iter().map(|(key, item)| (key.clone(), _rounded(item))).collect()),
        Value::Array(items) => Value::Array(items.iter().map(_rounded).collect()),
        other => other.clone(),
    }
}

// py: backend/app/services/feature_tolerance_binding.py::signature_key @ f062bc7d8439
/// SHA-256 of the signature with every number rounded to SIGNATURE_DECIMALS.
pub fn signature_key(signature: &Value) -> String {
    // py-suspect-ok
    let empty = json!({});
    let encoded = py_json_dumps(&_rounded(if is_dict(signature) { signature } else { &empty }), true, Some((",", ":")), false);
    hex::encode(Sha256::digest(encoded.as_bytes()))
}

// py: backend/app/services/feature_tolerance_binding.py::feature_snapshot @ bafaadb849ce
/// The copy of the feature that an answer keeps for a later rebind.
pub fn feature_snapshot(feature: &Value) -> Value {
    let empty = json!({});
    let signature = if is_dict(get(feature, "signature")) { get(feature, "signature") } else { &empty };
    let id = get(feature, "id");
    let nominal = get(feature, "nominal");
    json!({
        "feature_id": if truthy(id) { py_str(id) } else { String::new() },
        "signature_key": signature_key(signature),
        "feature_kind": get(feature, "kind").clone(),
        "feature_nominal": if is_dict(nominal) { nominal.clone() } else { json!({}) },
        "signature": signature.clone(),
    })
}
