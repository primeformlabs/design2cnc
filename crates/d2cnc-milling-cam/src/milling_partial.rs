//! B1 partial 1:1 Rust port of `backend/app/services/milling_partial.py`: only the pure functions that the milling
//! release calls (`map_not_needed` and its helpers). The review gates, the starts and the database reads stay Python.
//! Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! A Python `set[str]` is a sorted `Vec<String>` here (one order for every run).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;
use std::collections::{BTreeSet, HashMap, HashSet};

// py: backend/app/services/milling_partial.py::_with_plan_ids @ 833d8b951915
/// A route of turning, then milling names each step "{process instance id}__{plan step id}"
/// (`machining_route_plan`); the milling plan of the price and of the release names it by the plan step id.
pub fn _with_plan_ids(steps: &BTreeSet<String>) -> BTreeSet<String> {
    // py-suspect-ok
    let mut out = steps.clone();
    for step in steps {
        if let Some((head, tail)) = step.split_once("__") {
            // `len(...)` counts characters.
            if head.chars().count() == 36 {
                out.insert(tail.to_string());
            }
        }
    }
    out
}

// py: backend/app/services/milling_partial.py::_plan_id @ 836f7d788c47
pub fn _plan_id(identifier: &str) -> String {
    // py-suspect-ok
    match identifier.split_once("__") {
        Some((head, tail)) if !tail.is_empty() && head.chars().count() == 36 => tail.to_string(),
        _ => identifier.to_string(),
    }
}

// py: backend/app/services/milling_partial.py::map_not_needed @ 5a8bf1a55c99
/// The frozen "Not needed" steps of the quote (`freeze_not_needed`) in a review that changed after the order (the
/// review of the release, `machining_math_review.build_math_review`): `(steps to skip, new refused steps)`.
///
/// A step of the review is a frozen step when it has the same kind and its faces are faces of the frozen steps of that
/// kind; a step with no faces (or a kind whose frozen steps have none) maps by its id. A frozen step that the review no
/// longer has needs no skip. `new refused steps`: the steps that the review does not make and that are no frozen
/// step; the release stops on them (a real new fault), and the condition names them.
pub fn map_not_needed(entry: Option<&Value>, review: Option<&Value>) -> ScResult<(Vec<String>, Vec<Value>)> {
    use crate::milling_plan_match::_skipped;
    use crate::hooks::operation_face_ids as _operation_face_ids;
    let empty = json!({});
    let entry = entry.unwrap_or(&empty);
    let frozen: Vec<&Value> =
        items_if_list(get(entry, "steps")).iter().filter(|step| is_dict(step) && truthy(get(step, "id"))).collect();
    let mut by_id: HashMap<String, &Value> = HashMap::new();
    for step in &frozen {
        by_id.insert(_plan_id(&py_str(get(step, "id"))), step);
    }
    let mut faces: HashMap<String, HashSet<i64>> = HashMap::new();
    for step in &frozen {
        let set = faces.entry(py_str(get(step, "operation_type"))).or_default();
        for face in as_list(get(step, "face_ids")) {
            set.insert(crate::shared::prelude::py_int_of(face)?);
        }
    }
    let mut skip: BTreeSet<String> = BTreeSet::new();
    let mut new: Vec<Value> = Vec::new();
    for operation in items_if_list(get(review.unwrap_or(&empty), "operations")) {
        if !is_dict(operation) || !truthy(get(operation, "id")) {
            continue;
        }
        let identifier = py_str(get(operation, "id"));
        let kind_value = get(operation, "operation_type");
        let kind = if truthy(kind_value) { py_str(kind_value) } else { String::new() };
        if _skipped(&kind) {
            continue;
        }
        let own: HashSet<i64> = _operation_face_ids(operation).into_iter().collect();
        let same = by_id.get(&_plan_id(&identifier));
        let hit = match faces.get(&kind) {
            Some(kind_faces) if !own.is_empty() && !kind_faces.is_empty() => own.is_subset(kind_faces),
            _ => same.is_some_and(|same| py_str(get(same, "operation_type")) == kind),
        };
        if hit {
            skip.insert(identifier);
        } else if get(operation, "status") != &json!("ready") {
            let label = get(operation, "label");
            new.push(json!({"id": identifier, "label": if truthy(label) { label.clone() } else { json!(identifier) }}));
        }
    }
    Ok((_with_plan_ids(&skip).into_iter().collect(), new))
}
