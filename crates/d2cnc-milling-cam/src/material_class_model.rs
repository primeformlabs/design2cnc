//! B1 partial 1:1 Rust port of `backend/app/services/inventory_valuation.py`: only the functions that the milling
//! engine calls (`material_class` and its helper). The valuation reads stay Python. Keep the Python function names
//! and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;

/// `FERROUS_FAMILIES`
pub const FERROUS_FAMILIES: &[&str] = &[
    "steel", "mild_steel", "carbon_steel", "alloy_steel", "gi", "galvanized", "galvanized_steel",
    "stainless", "stainless_steel", "tool_steel", "spring_steel", "cast_iron",
];
/// `NON_FERROUS_FAMILIES`
pub const NON_FERROUS_FAMILIES: &[&str] =
    &["aluminum", "aluminium", "brass", "copper", "bronze", "titanium", "magnesium", "zinc", "nickel"];
/// `PLASTIC_FAMILIES`
pub const PLASTIC_FAMILIES: &[&str] = &[
    "nylon", "abs", "pla", "petg", "polycarbonate", "peek", "pei", "resin", "tpu", "pp", "pom", "pmma",
    "ptfe", "bakelite", "fr4", "pps", "pe", "hips", "pbt", "pet", "ps", "pvc", "acrylic", "delrin",
];

// py: backend/app/services/inventory_valuation.py::_key @ b01503147824
pub fn _key(value: Option<&str>) -> String {
    // py-suspect-ok
    value.unwrap_or("").trim().to_lowercase().replace('-', "_").replace(' ', "_")
}

// py: backend/app/services/inventory_valuation.py::material_class @ 6e8ec3e72b67
pub fn material_class(family: Option<&str>) -> String {
    let key = _key(family);
    if FERROUS_FAMILIES.contains(&key.as_str()) {
        return "ferrous".to_string();
    }
    if NON_FERROUS_FAMILIES.contains(&key.as_str()) {
        return "non_ferrous".to_string();
    }
    if PLASTIC_FAMILIES.contains(&key.as_str()) {
        return "plastics".to_string();
    }
    "other".to_string()
}
