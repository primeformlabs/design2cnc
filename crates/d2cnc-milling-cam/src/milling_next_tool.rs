//! 1:1 Rust port of `backend/app/services/milling_next_tool.py` (183 lines, 9 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! A Python `set[str]` of assembly ids is an `IndexSet<String>`. Python iterates a set of strings in the hash order
//! of the run; where the order decides a tie (``max(wanted, ...)`` in ``alternatives``), the port takes the order of
//! the given set.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_math_program::{native_kind, MILL_TYPES};
use crate::shared::prelude::*;
use std::sync::LazyLock;

/// The most tools that one refused step tries after its planned tools.
pub const MAX_TRIES: usize = 6;
/// The most next-tool tries of one program, all steps together.
pub const MAX_PROGRAM_TRIES: i64 = 8;
/// The program reasons whose fault a longer or larger tool can remove (reach, cutting length).
pub const LENGTH_REFUSALS: [&str; 1] = ["diameter, cutting length and reach"];
/// The program reasons of material that a large cutter leaves.
pub const REST_REFUSALS: [&str; 2] = ["cannot enter the roughing region", "Material check:"];
/// The part check reasons of a shank or a holder that meets the part.
pub const CLEARANCE_REFUSALS: [&str; 3] = ["the neck of", "the shank of", "the holder of"];

pub type Rows = IndexMap<String, Value>;

fn text(value: &Value) -> String {
    if truthy(value) {
        py_str(value)
    } else {
        String::new()
    }
}

// py: backend/app/services/milling_next_tool.py::_number @ 05063935e5ca
pub fn _number(value: &Value) -> Option<f64> {
    let number = py_float(value).ok()?;
    if number == number {
        Some(number)
    } else {
        None
    }
}

/// `_number(value) or default`
fn number_or(value: &Value, default: f64) -> f64 {
    match _number(value) {
        Some(n) if n != 0.0 => n,
        _ => default,
    }
}

// py: backend/app/services/milling_next_tool.py::_kind @ 34bc490601cf
pub fn _kind(row: &Value) -> String {
    let kind = text(get(row, "tool_type"));
    py_str(&native_kind(&json!(kind)))
}

// py: backend/app/services/milling_next_tool.py::family @ 4db832871cc0
pub fn family(row: &Value) -> IndexSet<String> {
    let mills: IndexSet<String> = MILL_TYPES.iter().map(|item| py_str(&native_kind(&json!(item)))).collect();
    let kind = _kind(row);
    if mills.contains(&kind) {
        mills
    } else {
        [kind].into_iter().collect()
    }
}

// py: backend/app/services/milling_next_tool.py::is_catalogue @ 31765329b4e6
pub fn is_catalogue(row: &Value, cutter: Option<&Value>) -> bool {
    text(get(row, "assembly_id")).starts_with("CAT-")
        || cutter.map_or(false, |c| text(get(c, "source")) == "catalogue")
}

static NAMED: LazyLock<regex::Regex> =
    LazyLock::new(|| regex::Regex::new(r"\b((?:JOB|CAT)-[0-9A-Za-z]+|[0-9a-f]{8}-[0-9a-f-]{27})\b").unwrap());

// py: backend/app/services/milling_next_tool.py::named_tools @ 3efb82c4028a
pub fn named_tools(reason: &str, rows: &Rows) -> Vec<String> {
    let mut found: IndexSet<String> = IndexSet::new();
    for capture in NAMED.captures_iter(reason) {
        found.insert(capture[1].to_string());
    }
    found.into_iter().filter(|key| rows.contains_key(key)).collect()
}

// py: backend/app/services/milling_next_tool.py::reference @ e01ac1bf5aa0
pub fn reference(wanted: Option<&IndexSet<String>>, reason: &str, rows: &Rows) -> Option<String> {
    let wanted = wanted.filter(|w| !w.is_empty());
    let named: Vec<String> =
        named_tools(reason, rows).into_iter().filter(|key| wanted.map_or(true, |w| w.contains(key))).collect();
    if let Some(first) = named.into_iter().next() {
        return Some(first);
    }
    let planned: Vec<String> = wanted.map(|w| w.iter().filter(|key| rows.contains_key(*key)).cloned().collect()).unwrap_or_default();
    if planned.is_empty() {
        return None;
    }
    py_max_by_key(planned.into_iter(), |key| (PyFloat(number_or(get(&rows[key], "diameter_mm"), 0.0)), key.clone()))
}

/// The sort key of one next tool: `(is_catalogue, *tier, key)`.
type OrderKey = (bool, i64, Vec<PyFloat>, String);

// py: backend/app/services/milling_next_tool.py::ordered @ 44514a60e2b7
pub fn ordered(
    reference_row: &Value,
    rows: &Rows,
    cutters: &Rows,
    tried: &IndexSet<String>,
    larger: bool,
    reach_first: Option<bool>,
    largest: Option<f64>,
) -> Vec<String> {
    let reach_first = reach_first.unwrap_or(false);
    let kinds = family(reference_row);
    let size = number_or(get(reference_row, "diameter_mm"), 0.0);
    let reach = number_or(get(reference_row, "reach_mm"), number_or(get(reference_row, "stickout_mm"), 0.0));
    let empty = json!({});
    let mut found: Vec<(OrderKey, String)> = vec![];
    for (key, row) in rows {
        if tried.contains(key) || !kinds.contains(&_kind(row)) {
            continue;
        }
        let availability = get(row, "availability");
        if row.get("active") == Some(&json!(false)) || !(availability.is_null() || py_eq(availability, &json!("available"))) {
            continue;
        }
        if row.get("eligible_for_current_material") == Some(&json!(false)) {
            continue;
        }
        let diameter = match _number(get(row, "diameter_mm")) {
            Some(d) if d > 0.0 => d,
            _ => continue,
        };
        let cutter = match cutters.get(key) {
            Some(c) if truthy(c) => c,
            _ => &empty,
        };
        let price = number_or(get(cutter, "price_inr"), 0.0);
        let length = number_or(get(row, "reach_mm"), number_or(get(row, "stickout_mm"), 0.0));
        let tier: (i64, Vec<PyFloat>) = if (diameter - size).abs() <= 0.01 {
            if length <= reach + 1e-6 {
                continue;
            }
            (0, vec![PyFloat(length), PyFloat(price)])
        } else if diameter < size {
            (1, vec![PyFloat(-diameter), PyFloat(price)])
        } else if largest.map_or(false, |l| diameter > l + 0.01) {
            continue;
        } else if larger && reach_first {
            (2, vec![PyFloat(diameter), PyFloat(-length), PyFloat(price)])
        } else if larger {
            (2, vec![PyFloat(diameter), PyFloat(price)])
        } else {
            continue;
        };
        found.push(((is_catalogue(row, Some(cutter)), tier.0, tier.1, key.clone()), key.clone()));
    }
    found.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
    found.into_iter().map(|(_, key)| key).collect()
}

// py: backend/app/services/milling_next_tool.py::alternatives @ 928ac8778024
pub fn alternatives(
    wanted: Option<&IndexSet<String>>,
    reason: &str,
    rows: &Rows,
    cutters: &Rows,
    largest: Option<f64>,
) -> Vec<(IndexSet<String>, Value)> {
    let wanted: IndexSet<String> =
        wanted.map(|w| w.iter().filter(|key| rows.contains_key(*key)).cloned().collect()).unwrap_or_default();
    let key = match reference(Some(&wanted), reason, rows) {
        Some(key) => key,
        None => return vec![],
    };
    let mut found: Vec<(IndexSet<String>, Value)> = vec![];
    let diameter = |item: &String| number_or(get(&rows[item], "diameter_mm"), 0.0);
    if !wanted.is_empty() && REST_REFUSALS.iter().any(|words| reason.contains(words)) {
        // One smaller end mill more: the rest step after the large cutter.
        let biggest = py_max_by_key(wanted.iter().cloned(), |item| PyFloat(diameter(item))).unwrap();
        let smallest = wanted.iter().map(|item| diameter(item)).fold(None, |best: Option<f64>, d| match best {
            Some(b) if !(d < b) => Some(b),
            _ => Some(d),
        });
        let smallest = smallest.unwrap();
        for item in ordered(&rows[&biggest], rows, cutters, &wanted, false, None, None) {
            if found.len() >= MAX_TRIES / 2 {
                break;
            }
            if diameter(&item) < smallest - 0.01 {
                let mut set = wanted.clone();
                set.insert(item.clone());
                found.push((set, json!({"from": null, "to": item})));
            }
        }
    }
    let clearance = CLEARANCE_REFUSALS.iter().any(|words| reason.contains(words));
    let length = LENGTH_REFUSALS.iter().any(|words| reason.contains(words));
    let larger = clearance || length;
    // The plan names an owned cutter item: each scope assembly of that item is the same tool, so all of them go.
    let item_id = text(get(&rows[&key], "cutter_tool_item_id"));
    let same: IndexSet<String> = wanted
        .iter()
        .filter(|other| {
            **other == key || (!item_id.is_empty() && text(get(&rows[*other], "cutter_tool_item_id")) == item_id)
        })
        .cloned()
        .collect();
    let mut tried = wanted.clone();
    tried.insert(key.clone());
    for item in ordered(&rows[&key], rows, cutters, &tried, larger, Some(clearance && !length), largest) {
        if found.len() >= MAX_TRIES {
            break;
        }
        let mut set: IndexSet<String> = wanted.iter().filter(|w| !same.contains(*w)).cloned().collect();
        set.insert(item.clone());
        let mut excluded: Vec<String> = same.iter().cloned().collect();
        if !item_id.is_empty() && !excluded.contains(&item_id) {
            excluded.push(item_id.clone());
        }
        excluded.sort();
        found.push((set, json!({"from": key, "to": item, "excluded": excluded})));
    }
    found
}

// py: backend/app/services/milling_next_tool.py::plan_tool @ a6658ea71b27
pub fn plan_tool(row: &Value, cutter: Option<&Value>) -> ScResult<Value> {
    let empty = json!({});
    let cutter = match cutter {
        Some(c) if truthy(c) => c,
        _ => &empty,
    };
    let bought = is_catalogue(row, Some(cutter));
    let assembly = row.get("assembly_id").ok_or_else(|| ScError::key_error("'assembly_id'"))?;
    let label = if truthy(get(cutter, "name")) {
        py_str(get(cutter, "name"))
    } else if truthy(get(row, "name")) {
        py_str(get(row, "name"))
    } else {
        py_str(assembly)
    };
    let mut tool = json!({"catalog_id": py_str(assembly),
        "tool_type": or(get(cutter, "category"), get(row, "tool_type")),
        "diameter_mm": _number(get(row, "diameter_mm")), "label": label,
        "source": if bought { "catalogue" } else { "owned" }});
    if let Some(reach) = _number(get(row, "reach_mm")).filter(|r| *r != 0.0) {
        tool["reach_mm"] = num_f(reach);
    }
    if !bought && truthy(get(row, "cutter_tool_item_id")) {
        tool["cutter_id"] = json!(py_str(get(row, "cutter_tool_item_id")));
    }
    if truthy(get(cutter, "catalogue_id")) {
        tool["catalogue_id"] = json!(py_str(get(cutter, "catalogue_id")));
    }
    Ok(tool)
}
