//! 1:1 Rust port of `backend/app/services/step_sorter_parts.py` (1377 lines, 5 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! Port notes:
//! - Private copies (their modules are not in the scope): `assembly_order.piece_count`,
//!   `manufacturing_process_authority.distinct_node_configs`,
//!   `assumed_material.shadowing_assumption_key` and `_assumption_only`.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::manufacturing_process_authority::{distinct_node_configs, node_order_role};
use crate::shared::prelude::*;

pub const SINGLE_PART_NODE_IDS: &[&str] = &["__body__", "0", "0.0", ""];

/// `assumed_material._assumption_only` (a private copy).
fn assumption_only(config: &Value) -> bool {
    if !is_dict(config) {
        return false;
    }
    let assumed = get(config, "material_assumed");
    let text = |v: &Value| py_str(or(v, &json!("")));
    is_dict(assumed)
        && *get(config, "material_auto") != Value::Bool(false)
        && text(get(config, "material_family")) == text(get(assumed, "family"))
        && text(get(config, "material_grade")) == text(get(assumed, "grade"))
}

/// `assumed_material.shadowing_assumption_key` (a private copy).
pub fn shadowing_assumption_key(node_configs: &Value) -> Option<String> {
    let map = as_dict(node_configs)?;
    let body = get(node_configs, "__body__");
    if !is_dict(body)
        || *get(body, "material_auto") != Value::Bool(false)
        || !truthy(get(body, "material_family"))
        || assumption_only(body)
    {
        return None;
    }
    let others: Vec<&String> = map.iter().filter(|(key, config)| *key != "__body__" && is_dict(config)).map(|(k, _)| k).collect();
    if others.len() != 1 || !assumption_only(&map[others[0].as_str()]) {
        return None;
    }
    Some(others[0].clone())
}

/// `assembly_order.piece_count` (a copy; `feature_tolerances::part_size_mm` also reads it).
pub fn piece_count(geometry: &Value) -> usize {
    distinct_node_configs(get(geometry, "node_configs"), true).len()
}

// py: backend/app/services/step_sorter_parts.py::per_part_inventory @ c8824612a930
/// The parts of this inventory are classified and stored one by one: several parts, or one part next to meshes
/// that are not parts (a loose shell or loose faces, #507). The classifier then gets only the part's solid, never
/// the whole file.
pub fn per_part_inventory(inventory: &Value) -> bool {
    if !is_dict(inventory) {
        return false;
    }
    let node_ids = as_list(or(get(inventory, "node_ids"), &NONE));
    if node_ids.len() > 1 {
        return true;
    }
    let tree = get(inventory, "tree");

    fn meshes(node: &Value) -> usize {
        let children = as_list(or(get(node, "children"), &NONE));
        if !children.is_empty() {
            children.iter().map(meshes).sum()
        } else {
            as_list(or(get(node, "meshIndices"), &NONE)).len()
        }
    }

    is_dict(tree) && meshes(tree) > node_ids.len()
}

// py: backend/app/services/step_sorter_parts.py::is_multi_part @ 69c72df0fb09
/// Use the stored server walk, including synthetic mesh children.
pub fn is_multi_part(geometry: &Value) -> bool {
    let inventory = get(geometry, "step_part_nodes");
    if is_dict(inventory)
        && get_str(inventory, "status") == Some("ready")
        && py_eq(get(inventory, "source_step_sha256"), get(geometry, "step_sha256"))
    {
        return per_part_inventory(inventory);
    }
    // Older bodies can have server walk evidence before inventory discovery.
    let parts = or(get(geometry, "step_sorter_parts"), &NONE);
    let evidence = or(get(geometry, "powder_geometry"), &NONE);
    let count = |v: &Value| match v {
        Value::Object(map) => map.len(),
        Value::Array(items) => items.len(),
        Value::String(s) => s.chars().count(),
        _ => 0,
    };
    as_list(or(get(or(inventory, &NONE), "node_ids"), &NONE)).len() > 1
        || count(or(get(parts, "nodes"), &NONE)) > 1
        || count(or(get(evidence, "nodes"), &NONE)) > 1
}

// py: backend/app/services/step_sorter_parts.py::one_part_id @ eb5becf92c93
/// The server's part ID of a one-part file (`step_part_nodes.node_ids`, #507), such as "0.0.0"; None when the file
/// has several parts or no part tree. The page saves the part's choices under this ID (#1357).
pub fn one_part_id(geometry: &Value) -> Option<String> {
    // py-suspect-ok
    let ids: Vec<String> = as_list(or(get(or(get(geometry, "step_part_nodes"), &NONE), "node_ids"), &NONE))
        .iter()
        .map(py_str)
        .collect();
    if ids.len() == 1 && !is_multi_part(geometry) {
        Some(ids[0].clone())
    } else {
        None
    }
}

// py: backend/app/services/step_sorter_parts.py::has_current_part_inventory @ 0ab870eeec90
pub fn has_current_part_inventory(geometry: &Value) -> bool {
    // py-suspect-ok
    let inventory = get(geometry, "step_part_nodes");
    is_dict(inventory)
        && get_str(inventory, "status") == Some("ready")
        && truthy(get(geometry, "step_sha256"))
        && py_eq(get(inventory, "source_step_sha256"), get(geometry, "step_sha256"))
}

// py: backend/app/services/step_sorter_parts.py::file_result_blocked @ ec5eb56378cd
/// A whole-file result cannot describe one part of a body with several configured parts. Legacy assemblies and
/// bodies whose part walk failed keep their whole-file record, so configured parts (or persisted assembly part
/// nodes) decide until a current walk exists. `part_node_ids`: Python default None.
pub fn file_result_blocked(geometry: &Value, part_node_ids: Option<&[Value]>) -> bool {
    if has_current_part_inventory(geometry) {
        return false;
    }
    piece_count(geometry) > 1 || part_node_ids.unwrap_or(&[]).len() > 1
}

// py: backend/app/services/step_sorter_parts.py::step_sorter_for_node @ 8ff0c3eb7273
/// The one read point for a part's classifier result; None means pending. `part_node_ids`: Python default None.
pub fn step_sorter_for_node<'a>(geometry: &'a Value, node_id: &str, part_node_ids: Option<&[Value]>) -> Option<&'a Value> {
    let value = if !is_multi_part(geometry) {
        if file_result_blocked(geometry, part_node_ids) {
            return None;
        }
        get(geometry, "step_sorter")
    } else {
        let parts = or(get(geometry, "step_sorter_parts"), &NONE);
        if !truthy(get(geometry, "step_sha256")) || !py_eq(get(parts, "source_step_sha256"), get(geometry, "step_sha256")) {
            return None;
        }
        get(or(get(parts, "nodes"), &NONE), node_id)
    };
    if is_dict(value) {
        Some(value)
    } else {
        None
    }
}

// py: backend/app/services/step_sorter_parts.py::stored_part_ids @ 9d7493b71938
/// The stored part ids of the file (`step_part_nodes.node_ids` of this STEP revision), or None.
///
/// Every reader that cuts a stored part by its id passes them, so the walk gives the stored ids
/// (`powder_geometry_nodes.walk_for`): a nested file stored before b98c98899 keeps its ids.
/// `geometry`: None is `Value::Null`.
pub fn stored_part_ids(geometry: &Value) -> Option<Vec<String>> {
    let inventory = get(geometry, "step_part_nodes");
    if !is_dict(inventory) || get_str(inventory, "status") != Some("ready") {
        return None;
    }
    if !py_eq(get(inventory, "source_step_sha256"), get(geometry, "step_sha256")) {
        return None;
    }
    match get(inventory, "node_ids") {
        Value::Array(ids) if !ids.is_empty() => Some(ids.iter().map(py_str).collect()),
        _ => None,
    }
}
