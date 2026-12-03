//! 1:1 Rust port of `backend/app/services/part_holes.py` (140 lines, 4 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! `guessed_thread` is a private copy (no scope line): `model_threads` and `model_ledger` call it.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;

pub const SOURCE: &str = "step_classifier";
pub const BLOCK_VERSION: i64 = 1;
pub const COUNTERSINK_FIELDS: [&str; 3] = ["countersink_count", "countersink_angle", "countersink_list"];

// py: backend/app/services/part_holes.py::classifier_owns_countersinks @ 0cb5c769b0c3
pub fn classifier_owns_countersinks(cfg: &Value) -> bool {
    get_str(cfg, "countersink_source") == Some(SOURCE)
}

// py: backend/app/services/part_holes.py::part_countersinks @ 8c00c9544e9c
pub fn part_countersinks(cfg: &Value, fallbacks: &[&Value]) -> Vec<Value> {
    if classifier_owns_countersinks(cfg) {
        return as_list(get(cfg, "countersink_list")).to_vec();
    }
    for candidate in fallbacks {
        if truthy(candidate) {
            return as_list(candidate).to_vec();
        }
    }
    Vec::new()
}

// py: backend/app/services/part_holes.py::model_threads @ c6ba53d7a7da
pub fn model_threads(threads: &Value) -> Vec<Value> {
    items_if_list(threads).iter().filter(|thread| is_dict(thread) && !guessed_thread(thread)).cloned().collect()
}

/// `guessed_thread(item)`: a parser size guess (`source: geometry`, or an id `T-geo-N`).
fn guessed_thread(item: &Value) -> bool {
    let id = or(or(get(item, "thread_id"), get(item, "id")), &Value::Null);
    let text = if truthy(id) { py_str(id) } else { String::new() };
    get_str(item, "source") == Some("geometry") || text.starts_with("T-geo-")
}

// py: backend/app/services/part_holes.py::model_ledger @ e9224eafba3c
pub fn model_ledger(ledger: &Value) -> Vec<Value> {
    items_if_list(ledger)
        .iter()
        .filter(|item| is_dict(item) && !(get_str(item, "source_bucket") == Some("threads") && guessed_thread(item)))
        .cloned()
        .collect()
}
