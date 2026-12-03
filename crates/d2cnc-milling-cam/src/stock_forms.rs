//! 1:1 Rust port of `backend/app/services/stock_forms.py` (67 lines, 2 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;

/// Old names of flat stock; D2O stores all of them as "sheet".
pub const FLAT_STOCK_ALIASES: &[&str] = &["plate", "block"];
/// Labels call flat stock of this thickness or more a "plate".
pub const PLATE_FROM_MM: f64 = 6.0;
/// Labels call flat stock of this thickness or more a "block".
pub const BLOCK_FROM_MM: f64 = 25.0;
pub const CUT_MILLING_BLANK_SOURCE: &str = "quoted_material_plan";

// py: backend/app/services/stock_forms.py::flat_stock_word @ 233ab5ddf3fe
/// The word for flat stock on a label: "block" for a cut milling blank or from BLOCK_FROM_MM, "plate" from
/// PLATE_FROM_MM, else "sheet". Python default: `cut_blank=False`.
pub fn flat_stock_word(thickness_mm: &Value, cut_blank: bool) -> &'static str {
    if cut_blank {
        return "block";
    }
    let thickness = match py_float(thickness_mm) {
        Ok(t) => t,
        Err(_) => return "sheet",
    };
    if thickness >= BLOCK_FROM_MM {
        return "block";
    }
    if thickness >= PLATE_FROM_MM {
        "plate"
    } else {
        "sheet"
    }
}

// py: backend/app/services/stock_forms.py::stock_form_word
/// The word for a stock form on a label; flat stock follows the thickness. Python defaults: `thickness_mm=None`,
/// `cut_blank=False`.
pub fn stock_form_word(form: &Value, thickness_mm: &Value, cut_blank: bool) -> String {
    let normalized = normalized_stock_form(form);
    if normalized == "sheet" {
        flat_stock_word(thickness_mm, cut_blank).to_string()
    } else {
        normalized
    }
}

// py: backend/app/services/stock_forms.py::normalized_stock_form @ b62799097341
/// The stock form D2O stores and compares: "plate" and "block" are "sheet" (Rajesh, 2026-10-19).
pub fn normalized_stock_form(value: &Value) -> String {
    // py-suspect-ok
    let form = py_str(or(value, &json!(""))).trim().to_lowercase();
    if FLAT_STOCK_ALIASES.contains(&form.as_str()) { "sheet".to_string() } else { form }
}
