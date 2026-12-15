//! Family fingerprints (`family_fingerprints_v1`).

use std::collections::{BTreeMap, BTreeSet};

use indexmap::IndexMap;
use sc_py::{py_json_dumps, py_sha256_hex, JsonMap, Value};

use crate::classifier::ALGORITHM_CONFIG;

pub const CAPABILITY: &str = "family_fingerprints_v1";
pub const FAMILIES: [&str; 5] = ["section", "sheet_metal", "turning", "turn_mill", "milling"];

// Bump a revision when a code change changes the results of that family and no ALGORITHM_CONFIG value
// changes with it (see the module text).
pub fn default_family_revisions() -> BTreeMap<String, i64> {
    let mut rev = BTreeMap::new();
    rev.insert("shared".to_string(), 1);
    rev.insert("section".to_string(), 2);
    rev.insert("sheet_metal".to_string(), 3);
    rev.insert("turning".to_string(), 2);
    rev.insert("turn_mill".to_string(), 1);
    rev.insert("milling".to_string(), 4);
    rev
}

// Every family: the loader and its geometry checks, the first step of the chain (section) and the
// blocks that every classified result has.
pub const SHARED_KEYS: [&str; 10] = [
    "implementation_revision",
    "geometry_checks",
    "metadata_hints",
    "section_profile",
    "manufacturing_analysis",
    "feature_register",
    "pmi",
    "tolerances",
    "edm",
    // The process_routes block of every classified result (step-classifier#36).
    "process_routes",
];

// Steps 2 to 7: every family except section (a section part returns at step 1).
pub const CHAIN_KEYS: [&str; 24] = [
    "rolled_shell",
    "sheet_metal_unfold",
    "sheet_coverage_threshold",
    "sheet_refold_threshold",
    "bend_skin_tolerance_mm",
    "machined_plate",
    "bar_stock_routing",
    "shaft_routing",
    "eccentric_turning",
    "cross_hole_routing",
    "spin_method",
    "spin_prefilter",
    "spin_angles",
    "spin_budget_seconds",
    "spin_max_axis_candidates",
    "spin_min_coaxial_curve_fraction",
    "spin_timeout_routing",
    "periodic_pattern_routing",
    "turning_threshold",
    "turn_mill_threshold",
    "thin_plate",
    "flat_blank",
    // A section has no EDM measures (classifier._edm_geometry); every other family can have them.
    "edm_features",
    "rest_material",
];

fn family_specific_keys(family: &str) -> &'static [&'static str] {
    match family {
        "section" => &[],
        "sheet_metal" => &[
            "sheet_metal_analysis",
            "closure_seams",
            "flat_pattern_contour_sources",
            "bend_solid_check",
            // The flat cut-only fallback runs the chain to the milling step.
            "flat_cut_fallback",
            "milling_threshold",
        ],
        "turning" => &["lathe_meridian_section"],
        "turn_mill" => &["lathe_meridian_section"],
        "milling" => &["milling_threshold", "through_profile"],
        _ => &[],
    }
}

// py: classifier/family_fingerprints.py::family_keys @ cc72d788793e
pub fn family_keys(family: &str) -> Vec<&'static str> {
    let mut keys: Vec<&'static str> = Vec::new();
    keys.extend_from_slice(&SHARED_KEYS);
    if family != "section" {
        keys.extend_from_slice(&CHAIN_KEYS);
    }
    keys.extend_from_slice(family_specific_keys(family));
    keys
}

// py: classifier/family_fingerprints.py::family_fingerprints @ 8ae105ac5ca6
pub fn family_fingerprints(
    config: Option<&JsonMap<String, Value>>,
    revisions: Option<&BTreeMap<String, i64>>,
) -> IndexMap<String, String> {
    let cfg = config.unwrap_or(&*ALGORITHM_CONFIG);
    let owned_revs;
    let revs = match revisions {
        Some(r) => r,
        None => {
            owned_revs = default_family_revisions();
            &owned_revs
        }
    };
    let mut fingerprints: IndexMap<String, String> = IndexMap::new();
    for family in FAMILIES {
        let mut cfg_slice = JsonMap::new();
        for key in family_keys(family) {
            if let Some(val) = cfg.get(key) {
                cfg_slice.insert(key.to_string(), val.clone());
            }
        }
        let mut rev_slice = JsonMap::new();
        rev_slice.insert(
            "shared".to_string(),
            Value::from(revs.get("shared").copied().unwrap_or(0)),
        );
        rev_slice.insert(
            family.to_string(),
            Value::from(revs.get(family).copied().unwrap_or(0)),
        );
        let mut inputs = JsonMap::new();
        inputs.insert("family".to_string(), Value::String(family.to_string()));
        inputs.insert("config".to_string(), Value::Object(cfg_slice));
        inputs.insert("revisions".to_string(), Value::Object(rev_slice));
        let dumped = py_json_dumps(&Value::Object(inputs), true, None, true);
        let digest = py_sha256_hex(dumped.as_bytes());
        fingerprints.insert(family.to_string(), digest[..16].to_string());
    }
    fingerprints
}

// py: classifier/family_fingerprints.py::unmapped_keys @ f3a2e5835f92
pub fn unmapped_keys(config: Option<&JsonMap<String, Value>>) -> BTreeSet<String> {
    let cfg = config.unwrap_or(&*ALGORITHM_CONFIG);
    let mut mapped: BTreeSet<&str> = BTreeSet::new();
    for k in SHARED_KEYS {
        mapped.insert(k);
    }
    for k in CHAIN_KEYS {
        mapped.insert(k);
    }
    for family in FAMILIES {
        for k in family_specific_keys(family) {
            mapped.insert(k);
        }
    }
    cfg.keys()
        .filter(|k| !mapped.contains(k.as_str()))
        .cloned()
        .collect()
}

// py: classifier/family_fingerprints.py::result_fingerprint @ 3a73de14af41
pub fn result_fingerprint(
    classification: &JsonMap<String, Value>,
    fingerprints: &IndexMap<String, String>,
) -> Option<String> {
    if classification.get("status").and_then(Value::as_str) != Some("classified") {
        return None;
    }
    let family = classification.get("family").and_then(Value::as_str)?;
    fingerprints.get(family).cloned()
}
