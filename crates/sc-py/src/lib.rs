//! Python standard-library compatibility helpers (rounding, formatting, JSON, collections, errors).
//!
//! Strictly safe Rust (`unsafe` is forbidden in `sc-py`).

#![forbid(unsafe_code)]
#![allow(dead_code)]

pub mod clock;
pub mod collections;
pub mod error;
pub mod geos;
pub mod json_fmt;
pub mod numbers;
pub mod py_repr;
pub mod trace;

pub use clock::{MonotonicDeadline, MonotonicTimer};

pub use collections::{
    py_casefold, py_get, py_get_mut, py_idx, py_lower, py_lstrip, py_max_by_key,
    py_max_by_key_or_err, py_min_by_key, py_min_by_key_or_err, py_range, py_rstrip, py_slice,
    py_sort_by_key, py_sorted, py_sorted_by_key, py_split, py_strip, py_upper, PyFloat,
};
pub use error::{ScError, ScResult};
pub use json_fmt::{
    py_float_repr, py_format, py_json_dumps, py_json_dumps_canonical, PyFormatValue,
};
pub use numbers::{
    py_ceil, py_dist, py_divmod_f64, py_divmod_i64, py_floor, py_floordiv, py_floordiv_f64,
    py_floordiv_i64, py_fsum, py_hypot, py_hypot_n, py_int, py_isclose, py_isclose_default, py_mod,
    py_mod_f64, py_mod_i64, py_round, py_round0, py_sum_f64, py_sum_i64, PyDivMod,
};
pub use py_repr::{py_repr, py_repr_str, py_str_value};
pub use trace::{sc_trace_emit, sc_trace_enabled};

// Re-export ordered collections and preserve_order JSON types (see section 8 & D7).
pub use indexmap::{IndexMap, IndexSet};
pub use serde_json::{self, Map as JsonMap, Value};
pub use std::collections::BTreeSet;

use sha1::{Digest as _, Sha1};
use sha2::Sha256;

/// `hashlib.sha1(data).hexdigest()`
pub fn py_sha1_hex(data: &[u8]) -> String {
    let mut h = Sha1::new();
    h.update(data);
    hex::encode(h.finalize())
}

/// `hashlib.sha256(data).hexdigest()`
pub fn py_sha256_hex(data: &[u8]) -> String {
    let mut h = Sha256::new();
    h.update(data);
    hex::encode(h.finalize())
}
