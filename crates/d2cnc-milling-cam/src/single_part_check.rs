//! B1 partial 1:1 Rust port of `backend/app/services/lathe_cam_runs.py`: only the pure functions that the milling
//! engine calls (`single_part`, `part_nodes`). The runs, the engine calls and the database stay Python. Keep the
//! Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! `body`: the Body row as Python gives it (its `geometry_data` under the key "geometry_data").
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;

/// `manufacturing_process_authority.distinct_node_configs(configs, include_non_make=True)`: the node ids.
fn distinct_node_ids(configs: &Value) -> Vec<String> {
    // py: lathe_cam_runs.part_nodes: `distinct_node_configs(configs, include_non_make=True)`, the node ids (Port E fix).
    crate::manufacturing_process_authority::distinct_node_configs(configs, true)
        .into_iter()
        .map(|(node, _)| node)
        .collect()
}

// py: backend/app/services/lathe_cam_runs.py::part_nodes @ efe5e59043da
pub fn part_nodes(body: &Value, part_node_ids: Option<&[String]>) -> Vec<String> {
    part_nodes_for_geometry(get(body, "geometry_data"), part_node_ids)
}

/// Read the part identities without copying the body's geometry document.
pub fn part_nodes_for_geometry(geometry: &Value, part_node_ids: Option<&[String]>) -> Vec<String> {
    let empty = json!({});
    let inventory = or(get(geometry, "step_part_nodes"), &empty);
    if get(inventory, "status") == &json!("ready") && py_eq(get(inventory, "source_step_sha256"), get(geometry, "step_sha256")) {
        return as_list(get(inventory, "node_ids")).iter().map(py_str).collect();
    }
    if let Some(ids) = part_node_ids.filter(|ids| !ids.is_empty()) {
        return ids.to_vec();
    }
    let configs = or(get(geometry, "node_configs"), &empty);
    // Use D2O's manufacturing identities, retaining unconfigured leaves as evidence that the file contains more than
    // the one currently configured part.
    let keys: Vec<String> = as_dict(configs).map(|m| m.keys().cloned().collect()).unwrap_or_default();
    distinct_node_ids(configs)
        .into_iter()
        .filter(|node| node != "__body__" && !keys.iter().any(|other| other.starts_with(&format!("{node}."))))
        .collect()
}

// py: backend/app/services/lathe_cam_runs.py::single_part @ 9c7d8ac9b55d
pub fn single_part(body: &Value, part_node_ids: Option<&[String]>) -> bool {
    single_part_for_geometry(get(body, "geometry_data"), part_node_ids)
}

/// Decide the alias of a single part from a borrowed document.
pub fn single_part_for_geometry(geometry: &Value, part_node_ids: Option<&[String]>) -> bool {
    if crate::step_sorter_parts::is_multi_part(geometry) {
        return false;
    }
    let empty = json!({});
    let inventory = or(get(geometry, "step_part_nodes"), &empty);
    if get(inventory, "status") == &json!("ready") && py_eq(get(inventory, "source_step_sha256"), get(geometry, "step_sha256")) {
        return as_list(get(inventory, "node_ids")).len() == 1;
    }
    let leaves = part_nodes_for_geometry(geometry, part_node_ids);
    // `geometry.get("solid_count") or (geometry.get("powder_geometry") or {}).get("solid_count")`
    let first = get(geometry, "solid_count");
    let count = if truthy(first) { first } else { get(or(get(geometry, "powder_geometry"), &empty), "solid_count") };
    // `isinstance(count, int)`: a JSON integer (a bool is an int in Python too).
    let count_int: Option<i64> = match count {
        Value::Bool(b) => Some(*b as i64),
        Value::Number(n) if n.is_i64() || n.is_u64() => n.as_i64(),
        _ => None,
    };
    if leaves.len() > 1 || count_int.is_some_and(|c| c > 1) {
        return false;
    }
    // One configured leaf alone does not prove the file has no other unconfigured parts. Whole-file submission
    // requires the parser or saved complete structure.
    py_eq(count, &json!(1)) || part_node_ids.is_some_and(|ids| ids.len() == 1)
}
