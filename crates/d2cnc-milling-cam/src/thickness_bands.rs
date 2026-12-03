//! 1:1 Rust port of `backend/app/services/thickness_bands.py` (177 lines, 3 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;

pub const EXACT: &str = "exact";
pub const NEXT_THICKER: &str = "next_thicker_band";

/// `d.get(key, default)`: the value when the dict has the key (also None), else `default`.
fn get_default<'a>(d: &'a Value, key: &str, default: &'a Value) -> &'a Value {
    match d {
        Value::Object(map) => map.get(key).unwrap_or(default),
        _ => default,
    }
}

fn none_or_empty(v: &Value) -> bool {
    v.is_null() || v.as_str() == Some("")
}

// py: backend/app/services/thickness_bands.py::_number @ eca405923ba3
pub fn _number(value: &Value) -> Option<f64> {
    if value.is_boolean() || none_or_empty(value) {
        return None;
    }
    py_float(value).ok().filter(|v| v.is_finite())
}

// py: backend/app/services/thickness_bands.py::band_limits @ e60861c7b40b
/// (min, max) of one band; `min_mm` / `max_mm` are the legacy names. Open ends stay open.
pub fn band_limits(band: &Value) -> Option<(f64, f64)> {
    let raw_low = get_default(band, "thickness_min_mm", get(band, "min_mm"));
    let raw_high = get_default(band, "thickness_max_mm", get(band, "max_mm"));
    let (low, high) = (_number(raw_low), _number(raw_high));
    if (low.is_none() && !none_or_empty(raw_low)) || (high.is_none() && !none_or_empty(raw_high)) {
        return None; // unreadable limit: skip the band rather than guess
    }
    let low = or_num(low, Some(0.0)).unwrap();
    let high = if !num_truthy(high) { f64::INFINITY } else { high.unwrap() };
    if high < low {
        return None;
    }
    Some((low, high))
}

// py: backend/app/services/thickness_bands.py::select_thickness_band @ c259e5196adc
/// The band that prices `thickness_mm` and how it was chosen (`exact` / `next_thicker_band`).
/// Python default: `limits=band_limits`.
pub fn select_thickness_band(
    bands: &Value,
    thickness_mm: &Value,
    limits: Option<&dyn Fn(&Value) -> Option<(f64, f64)>>,
) -> (Option<Value>, Option<&'static str>) {
    let limits: &dyn Fn(&Value) -> Option<(f64, f64)> = limits.unwrap_or(&band_limits);
    let thickness = match _number(thickness_mm) {
        Some(t) => t,
        None => return (None, None),
    };
    let mut usable: Vec<(f64, f64, usize, &Value)> = vec![];
    for (index, band) in items_if_list(bands).iter().enumerate() {
        if !is_dict(band) {
            continue;
        }
        if let Some(bounds) = limits(band) {
            usable.push((bounds.0, bounds.1, index, band));
        }
    }
    for (low, high, _, band) in &usable {
        if *low <= thickness && thickness <= *high {
            return (Some((*band).clone()), Some(EXACT));
        }
    }
    if !usable.iter().any(|(_, high, _, _)| *high < thickness) {
        return (None, None); // thinner than every band
    }
    let thicker: Vec<&(f64, f64, usize, &Value)> = usable.iter().filter(|entry| entry.0 > thickness).collect();
    if thicker.is_empty() {
        return (None, None); // thicker than every band
    }
    let best = py_min_by_key(thicker, |entry| (PyFloat(entry.0), entry.2)).unwrap();
    (Some(best.3.clone()), Some(NEXT_THICKER))
}
