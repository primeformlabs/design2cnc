//! 1:1 Rust port of `backend/app/services/standard_stock_sizes.py` (58 lines, 3 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;

/// Metric round bar (bright bar, aluminium and brass rod, plastic rod), diameters in mm.
pub const ROUND_BAR_DIAMETERS_MM: &[f64] = &[
    3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 22.0, 25.0, 28.0, 30.0, 32.0, 35.0, 38.0, 40.0, 42.0,
    45.0, 48.0, 50.0, 55.0, 60.0, 65.0, 70.0, 75.0, 80.0, 85.0, 90.0, 95.0, 100.0, 105.0, 110.0, 115.0, 120.0, 125.0,
    130.0, 140.0, 150.0, 160.0, 170.0, 180.0, 190.0, 200.0, 210.0, 220.0, 230.0, 250.0, 260.0, 280.0, 300.0, 320.0,
    350.0, 380.0, 400.0, 450.0, 500.0,
];
/// Plate and block thicknesses in mm (aluminium and steel plate, plastic sheet and block).
pub const PLATE_THICKNESSES_MM: &[f64] = &[
    1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 15.0, 16.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 55.0,
    60.0, 65.0, 70.0, 75.0, 80.0, 90.0, 100.0, 110.0, 120.0, 130.0, 140.0, 150.0, 160.0, 180.0, 200.0, 220.0, 250.0,
    280.0, 300.0,
];
pub const BEYOND_SERIES_STEP_MM: f64 = 50.0;
pub const BAR_FORMS: &[&str] = &["bar", "round_bar"];
pub const PLATE_FORMS: &[&str] = &["plate", "block"];

// py: backend/app/services/standard_stock_sizes.py::effective_sizes @ a1165e1af0ac
/// Sizes D2O can buy: the row's own sizes, then the market series above the largest of them.
pub fn effective_sizes(configured: &[f64], form: &Value) -> Vec<f64> {
    let mut own: Vec<f64> = vec![];
    for size in configured {
        let rounded = py_round(*size, 3);
        if !own.contains(&rounded) {
            own.push(rounded);
        }
    }
    let largest = own.iter().copied().reduce(py_max2).unwrap_or(0.0);
    let mut sizes = own;
    for size in standard_sizes(form) {
        if *size > largest + 1e-6 && !sizes.contains(size) {
            sizes.push(*size);
        }
    }
    sizes.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    sizes
}

// py: backend/app/services/standard_stock_sizes.py::next_size @ a7e0c510675e
/// The smallest size that holds `size_mm`; above the series, the next 50 mm step. None for a form without a series
/// and no configured sizes.
pub fn next_size(size_mm: f64, configured: &[f64], form: &Value) -> Option<f64> {
    let sizes = effective_sizes(configured, form);
    if sizes.is_empty() {
        return None;
    }
    if let Some(fitting) = sizes.iter().find(|size| **size >= size_mm - 1e-6) {
        return Some(*fitting);
    }
    Some(BEYOND_SERIES_STEP_MM * ((size_mm - 1e-6) / BEYOND_SERIES_STEP_MM).ceil())
}

// py: backend/app/services/standard_stock_sizes.py::standard_sizes @ 7b4eb19a2125
/// The market series for a stock form; empty for forms without one (sheet, tube, powder…).
pub fn standard_sizes(form: &Value) -> &'static [f64] {
    let form = py_str(or(form, &json!(""))).trim().to_lowercase();
    if BAR_FORMS.contains(&form.as_str()) {
        return ROUND_BAR_DIAMETERS_MM;
    }
    if PLATE_FORMS.contains(&form.as_str()) {
        return PLATE_THICKNESSES_MM;
    }
    &[]
}
