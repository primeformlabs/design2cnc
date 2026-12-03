//! 1:1 Rust port of `backend/app/services/manufacturing_process_authority.py` (2 functions in the scope: partial
//! lines). Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;

pub const ORDER_ROLES: &[&str] = &["make", "buy", "customer_supplies", "not_needed"];

// py: backend/app/services/manufacturing_process_authority.py::node_order_role @ d5654b776e10
/// The order role of a part config: a known role, else "make". `config`: a value that is no dict has no role.
pub fn node_order_role(config: &Value) -> &str {
    // py-suspect-ok
    match get(config, "order_role").as_str() {
        Some(role) if ORDER_ROLES.contains(&role) => role,
        _ => "make",
    }
}

// py: backend/app/services/manufacturing_process_authority.py::distinct_node_configs @ 7ebec8dd7638
/// The distinct part configs, without `__body__` when a configured real node exists (d2o#2070: a stored assumption
/// config that shadows a named grade on `__body__` is no part). `include_non_make`: Python default False.
pub fn distinct_node_configs(node_configs: &Value, include_non_make: bool) -> Vec<(String, &Value)> {
    let map = match as_dict(node_configs) {
        Some(map) => map,
        None => return Vec::new(),
    };
    let shadow = if map.contains_key("__body__") { crate::step_sorter_parts::shadowing_assumption_key(node_configs) } else { None };
    let mut configured: Vec<(String, &Value)> = map
        .iter()
        .filter(|(node_id, config)| is_dict(config) && Some(node_id.as_str()) != shadow.as_deref())
        .map(|(node_id, config)| (node_id.clone(), config))
        .collect();
    let manufactured_config = |config: &Value| {
        node_order_role(config) != "make"
            || ["material_family", "material_grade", "process"].iter().any(|field| truthy(get(config, field)))
    };
    if configured.iter().any(|(node_id, config)| node_id != "__body__" && manufactured_config(config)) {
        configured.retain(|(node_id, _)| node_id != "__body__");
    }
    let manufactured: Vec<&String> =
        configured.iter().filter(|(_, config)| manufactured_config(config)).map(|(node_id, _)| node_id).collect();
    let mut parents: std::collections::HashSet<String> = std::collections::HashSet::new();
    for node_id in &manufactured {
        for (index, ch) in node_id.char_indices() {
            if ch == '.' {
                parents.insert(node_id[..index].to_string());
            }
        }
    }
    configured
        .iter()
        .filter(|(node_id, config)| {
            !parents.contains(node_id) && (include_non_make || node_order_role(config) == "make")
        })
        .map(|(node_id, config)| (node_id.clone(), *config))
        .collect()
}
