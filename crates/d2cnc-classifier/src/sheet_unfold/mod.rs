//! Geometric sheet-metal unfold for flat-pattern preview.
//!
//! Implements a panel-graph / unfolding-tree approach (Analysis Situs / See Toh):
//! pick a datum flange, BFS through bend edges, pave each planar flange into the
//! datum plane, and insert a K-factor bend-allowance strip between flanges.
//!
//! Production DXF release remains gated elsewhere; this module only builds preview
//! geometry (`outer_contour`, `internal_contours`, `bend_lines`).

use sc_py::{JsonMap, Value};

pub const SHEET_UNFOLD_VERSION: &str = "panel_graph_k_factor_unfold/v42";
pub const DEFAULT_K_FACTOR: f64 = 0.33;

pub const UNFOLD_FAILURE_MESSAGES: &[(&str, &str)] = &[
    (
        "no_panel_linked_bends",
        "No bends could be linked to distinct fixed/moving panels for unfold.",
    ),
    (
        "disconnected_bend_graph",
        "Bend panels do not form a connected graph for unfolding.",
    ),
    (
        "no_unfold_root",
        "Could not choose a datum root panel for the unfold tree.",
    ),
    (
        "disconnected_unfold_tree",
        "Bend tree is disconnected; not all panels can be reached from the root.",
    ),
    (
        "invalid_root_contour",
        "The datum panel does not have a valid contour for unfold.",
    ),
    ("no_flange_polygons", "Unfold produced no flange polygons."),
    (
        "invalid_outer_contour",
        "Outline union failed to produce a valid outer contour.",
    ),
    (
        "flange_inside_out",
        "One or more flanges could not be placed on the correct side of the parent wall.",
    ),
    (
        "flange_laid_backward",
        "The flange contour overlaps the parent panel or the bend strip in both placements.",
    ),
];

pub fn unfold_failure_message(code: &str) -> &str {
    UNFOLD_FAILURE_MESSAGES
        .iter()
        .find(|(k, _)| *k == code)
        .map(|(_, v)| *v)
        .unwrap_or(code)
}

#[derive(Debug, Clone, PartialEq)]
pub struct _PanelPlacement {
    pub origin: (f64, f64, f64),
    pub u_axis: (f64, f64, f64),
    pub v_axis: (f64, f64, f64),
    pub flat_origin: (f64, f64),
    pub flat_u: (f64, f64),
    pub flat_v: (f64, f64),
}

pub(crate) fn val_to_i64(val: &Value) -> Option<i64> {
    if let Some(i) = val.as_i64() {
        Some(i)
    } else if let Some(u) = val.as_u64() {
        i64::try_from(u).ok()
    } else if let Some(f) = val.as_f64() {
        if f.is_finite() {
            Some(f as i64)
        } else {
            None
        }
    } else if let Some(s) = val.as_str() {
        s.trim().parse::<i64>().ok()
    } else {
        None
    }
}

pub(crate) fn val_to_f64(val: &Value) -> Option<f64> {
    if let Some(f) = val.as_f64() {
        Some(f)
    } else if let Some(i) = val.as_i64() {
        Some(i as f64)
    } else if let Some(u) = val.as_u64() {
        Some(u as f64)
    } else if let Some(s) = val.as_str() {
        s.trim().parse::<f64>().ok()
    } else {
        None
    }
}

pub(crate) fn map_i64(map: &JsonMap<String, Value>, key: &str) -> Option<i64> {
    map.get(key).and_then(val_to_i64)
}

pub(crate) fn map_f64(map: &JsonMap<String, Value>, key: &str) -> Option<f64> {
    map.get(key).and_then(val_to_f64)
}

pub(crate) fn map_str(map: &JsonMap<String, Value>, key: &str) -> Option<String> {
    match map.get(key) {
        Some(Value::String(s)) => Some(s.clone()),
        Some(Value::Null) | None => None,
        Some(other) => Some(other.to_string()),
    }
}

pub(crate) fn val_pt3(val: &Value) -> Option<(f64, f64, f64)> {
    let arr = val.as_array()?;
    if arr.len() != 3 {
        return None;
    }
    Some((
        val_to_f64(&arr[0])?,
        val_to_f64(&arr[1])?,
        val_to_f64(&arr[2])?,
    ))
}

pub(crate) fn val_pt2(val: &Value) -> Option<[f64; 2]> {
    let arr = val.as_array()?;
    if arr.len() < 2 {
        return None;
    }
    Some([val_to_f64(&arr[0])?, val_to_f64(&arr[1])?])
}

pub(crate) fn val_vec_i64(val: &Value) -> Vec<i64> {
    val.as_array()
        .map(|arr| arr.iter().filter_map(val_to_i64).collect())
        .unwrap_or_default()
}

pub(crate) fn val_poly(val: &Value) -> Vec<[f64; 2]> {
    val.as_array()
        .map(|arr| arr.iter().filter_map(val_pt2).collect())
        .unwrap_or_default()
}

pub(crate) fn poly_to_value(poly: &[[f64; 2]]) -> Value {
    Value::Array(
        poly.iter()
            .map(|p| serde_json::json!([p[0], p[1]]))
            .collect(),
    )
}

pub mod part_01;
pub mod part_02;
pub mod part_03;
pub mod part_04;
pub mod part_05;

pub use part_01::*;
pub use part_02::*;
pub use part_03::*;
pub use part_04::*;
pub use part_05::*;
