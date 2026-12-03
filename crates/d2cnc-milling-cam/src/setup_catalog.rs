//! 1:1 Rust port of `backend/app/services/setup_catalog.py` (703 lines, 1 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;

// py: backend/app/services/setup_catalog.py::material_token @ a7ccca31196b
/// Same normalisation as PricingEngine._normalize_material_token.
pub fn material_token(value: &Value) -> String {
    static NON_WORD: std::sync::OnceLock<regex::Regex> = std::sync::OnceLock::new();
    let re = NON_WORD.get_or_init(|| regex::Regex::new(r"[^a-z0-9]+").unwrap());
    let text = if truthy(value) { py_str(value) } else { String::new() };
    let normalized = sc_py::py_lower(text.trim()).replace('+', " plus ");
    re.replace_all(&normalized, "_").trim_matches('_').to_string()
}
