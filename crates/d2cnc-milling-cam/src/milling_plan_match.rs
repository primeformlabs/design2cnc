//! 1:1 Rust port of `backend/app/services/milling_plan_match.py` (360 lines, 20 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//! A Python set of ids is an `IndexSet<String>` (the order of a Python set is not part of any result: each reader
//! sorts it or tests membership).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;

/// Steps that the milling program does not cut: the lathe and the final part shape.
pub const SKIPPED: &[&str] = &["turn_"];
pub const SKIPPED_TYPES: &[&str] = &["final_step_geometry"];
pub const WORDS: &[(&str, &str)] = &[
    ("end_mill", "end mill"),
    ("flat_endmill", "end mill"),
    ("drill", "drill"),
    ("chamfer_mill", "chamfer mill"),
    ("roughing_end_mill", "roughing end mill"),
    ("indexable_end_mill", "indexable end mill"),
    ("face_mill", "face mill"),
    ("high_feed_mill", "high-feed mill"),
    ("shoulder_mill", "shoulder mill"),
    ("corner_rounding_mill", "corner-rounding mill"),
    ("corner_round", "corner-rounding mill"),
    ("ball_end_mill", "ball end mill"),
    ("ball_endmill", "ball end mill"),
    ("corner_radius_end_mill", "corner-radius end mill"),
    ("bull_nose", "corner-radius end mill"),
    ("tap", "machine tap"),
];

/// A refusal of `refused_tools_reason`: (assembly ids, rule, reason).
pub type Refusal = (Option<IndexSet<String>>, Option<String>, String);

fn str_or_empty(v: &Value) -> String {
    py_str(or(v, &json!("")))
}

/// A Python dict key of a step id (an id is a str; another value keeps its repr, so None and "None" differ).
fn id_key(v: &Value) -> String {
    match v {
        Value::String(s) => s.clone(),
        other => py_repr(other),
    }
}

fn sorted_strings(items: impl IntoIterator<Item = String>) -> Vec<String> {
    py_sorted(items, false)
}

// py: backend/app/services/milling_plan_match.py::_skipped @ a06c2edbf51b
pub fn _skipped(operation_type: &str) -> bool {
    // py-suspect-ok
    SKIPPED_TYPES.contains(&operation_type) || SKIPPED.iter().any(|prefix| operation_type.starts_with(prefix))
}

// py: backend/app/services/milling_plan_match.py::_rank @ 4445628a575e
pub fn _rank(value: &Value) -> Option<i64> {
    // py-suspect-ok
    py_int_of(value).ok()
}

// py: backend/app/services/milling_plan_match.py::plan_steps @ d51dc20aba90
/// The milling steps of a review: id, label, setup rank, status, reason and tools (one entry per tool).
pub fn plan_steps(review: &Value) -> Vec<Value> {
    let mut steps = vec![];
    for operation in as_list(get(review, "operations")) {
        let kind = str_or_empty(get(operation, "operation_type"));
        if _skipped(&kind) {
            continue;
        }
        let mut tools: IndexMap<String, Value> = IndexMap::new();
        for native in as_list(get(operation, "native_operations")) {
            let tool = or(get(native, "tool"), &NONE);
            if truthy(get(tool, "catalog_id")) {
                tools.entry(py_str(get(tool, "catalog_id"))).or_insert_with(|| tool.clone());
            }
        }
        let rank = _rank(get(or(get(operation, "params"), &NONE), "setup_rank"));
        steps.push(json!({
            "id": get(operation, "id").clone(), "label": get(operation, "label").clone(), "operation_type": kind,
            "setup_rank": rank.map(Value::from).unwrap_or(Value::Null),
            "status": get(operation, "status").clone(), "reason": get(operation, "coverage_note").clone(),
            "tools": tools.into_values().collect::<Vec<_>>(),
        }));
    }
    steps
}

// py: backend/app/services/milling_plan_match.py::owned_cutter_id @ eed43fa7e434
/// The store item id of an owned cutter record of the planner (`id`), None for a catalogue tool.
pub fn owned_cutter_id(tool: &Value) -> Option<String> {
    if get_str(tool, "source") == Some("catalogue") || !truthy(get(tool, "id")) {
        return None;
    }
    let identifier = py_str(get(tool, "id"));
    let assembly = str_or_empty(get(tool, "assembly_id"));
    if identifier.starts_with("CAT-") || assembly.starts_with("CAT-") {
        return None;
    }
    if identifier == assembly {
        None
    } else {
        Some(identifier)
    }
}

// py: backend/app/services/milling_plan_match.py::tool_keys @ 8da08c3f3f66
/// The keys of a plan or program tool: the cutter item (`cutter_id`) of an owned cutter, else the assembly id.
pub fn tool_keys(tool: &Value) -> IndexSet<String> {
    // py-suspect-ok
    let mut keys = IndexSet::new();
    if truthy(get(tool, "cutter_id")) {
        keys.insert(py_str(get(tool, "cutter_id")));
    } else if truthy(get(tool, "catalog_id")) {
        keys.insert(py_str(get(tool, "catalog_id")));
    }
    keys
}

// py: backend/app/services/milling_plan_match.py::scope_assemblies @ 91411f7718ea
/// The assembly ids of the tool scope that may cut a step with its planned tools, and the planned tools with no
/// assembly.
pub fn scope_assemblies(planned: &[Value], scope_rows: &[Value]) -> (IndexSet<String>, Vec<Value>) {
    let mut by_cutter: IndexMap<String, IndexSet<String>> = IndexMap::new();
    let mut ids = IndexSet::new();
    for row in scope_rows {
        if !truthy(get(row, "assembly_id")) {
            continue;
        }
        let assembly = py_str(get(row, "assembly_id"));
        ids.insert(assembly.clone());
        if truthy(get(row, "cutter_tool_item_id")) {
            by_cutter.entry(py_str(get(row, "cutter_tool_item_id"))).or_default().insert(assembly);
        }
    }
    let (mut allowed, mut missing) = (IndexSet::new(), vec![]);
    for tool in planned {
        let found: IndexSet<String> = if truthy(get(tool, "cutter_id")) {
            by_cutter.get(&py_str(get(tool, "cutter_id"))).cloned().unwrap_or_default()
        } else if truthy(get(tool, "catalog_id")) {
            let id = py_str(get(tool, "catalog_id"));
            if ids.contains(&id) {
                [id].into_iter().collect()
            } else {
                IndexSet::new()
            }
        } else {
            IndexSet::new()
        };
        if !found.is_empty() {
            allowed.extend(found);
        } else {
            missing.push(tool.clone());
        }
    }
    (allowed, missing)
}

// py: backend/app/services/milling_plan_match.py::_kind @ 5875a08f2ccf
pub fn _kind(value: &Value) -> String {
    // py-suspect-ok
    let kind = str_or_empty(value);
    match kind.as_str() {
        "flat_endmill" => "end_mill".into(),
        "ball_endmill" => "ball_end_mill".into(),
        "bull_nose" => "corner_radius_end_mill".into(),
        "corner_round" => "corner_rounding_mill".into(),
        "drill_bit" => "drill".into(),
        _ => kind,
    }
}

// py: backend/app/services/milling_plan_match.py::_size @ 8ada99067cab
pub fn _size(value: &Value) -> Option<f64> {
    // py-suspect-ok
    py_float(value).ok().map(|v| py_round(v, 2))
}

// py: backend/app/services/milling_plan_match.py::received_items @ 57d2d33c91ac
/// `{market row: {owned cutter item ids}}`: the owned cutters that keep their catalogue row (#1157).
pub fn received_items(cutters: &[Value]) -> IndexMap<String, IndexSet<String>> {
    let mut found: IndexMap<String, IndexSet<String>> = IndexMap::new();
    for cutter in cutters {
        if !is_dict(cutter) || !truthy(get(cutter, "catalogue_id")) {
            continue;
        }
        if let Some(item) = owned_cutter_id(cutter).filter(|i| !i.is_empty()) {
            found.entry(py_str(get(cutter, "catalogue_id"))).or_default().insert(item);
        }
    }
    found
}

// py: backend/app/services/milling_plan_match.py::replacement_tools @ aa4d61ce6e54
/// The next tools of a step of a frozen plan whose planned owned tool is gone or does not pass the generator's check
/// now: `[(assembly ids, rule)]` in order (`same_item`, `same_row`, `same_size`, `next_owned`).
/// Python defaults: `tried=None`, `received=None`.
pub fn replacement_tools(
    planned: &[Value],
    scope_rows: &[Value],
    tried: Option<&IndexSet<String>>,
    received: Option<&IndexMap<String, IndexSet<String>>>,
) -> Vec<(IndexSet<String>, &'static str)> {
    let mut tried: IndexSet<String> = tried.cloned().unwrap_or_default();
    let rows: Vec<&Value> = scope_rows
        .iter()
        .filter(|row| {
            let active = as_dict(row).and_then(|m| m.get("active")).cloned().unwrap_or(Value::Bool(true));
            truthy(get(row, "assembly_id"))
                && active != Value::Bool(false)
                && (get(row, "availability").is_null() || get_str(row, "availability") == Some("available"))
        })
        .collect();
    let mut found: Vec<(IndexSet<String>, &'static str)> = vec![];
    let mut add = |ids: IndexSet<String>, rule: &'static str, found: &mut Vec<(IndexSet<String>, &'static str)>| {
        let ids: IndexSet<String> = ids.into_iter().filter(|id| !tried.contains(id)).collect();
        if !ids.is_empty() {
            tried.extend(ids.iter().cloned());
            found.push((ids, rule));
        }
    };
    let assembly = |row: &&Value| py_str(get(row, "assembly_id"));
    for tool in planned {
        let build = str_or_empty(get(tool, "catalog_id"));
        if build.starts_with("JOB-") && !truthy(get(tool, "cutter_id")) {
            let prefix: String = build.chars().skip(4).collect::<String>().to_lowercase();
            if !prefix.is_empty() {
                let ids = rows
                    .iter()
                    .filter(|row| str_or_empty(get(row, "cutter_tool_item_id")).to_lowercase().starts_with(&prefix))
                    .map(assembly)
                    .collect();
                add(ids, "same_item", &mut found);
            }
        }
    }
    for tool in planned {
        if owned_tool(tool) {
            continue;
        }
        let items = received.and_then(|r| r.get(&str_or_empty(get(tool, "catalogue_id"))));
        if let Some(items) = items.filter(|i| !i.is_empty()) {
            let ids = rows
                .iter()
                .filter(|row| items.contains(&str_or_empty(get(row, "cutter_tool_item_id"))))
                .map(assembly)
                .collect();
            add(ids, "same_row", &mut found);
        }
    }
    for tool in planned {
        let (kind, size) = (_kind(get(tool, "tool_type")), _size(get(tool, "diameter_mm")));
        if !kind.is_empty() && size.is_some() {
            let ids = rows
                .iter()
                .filter(|row| _kind(get(row, "tool_type")) == kind && _size(get(row, "diameter_mm")) == size)
                .map(assembly)
                .collect();
            add(ids, "same_size", &mut found);
        }
    }
    for tool in planned {
        let kind = _kind(get(tool, "tool_type"));
        if owned_tool(tool) && !kind.is_empty() {
            let ids = rows.iter().filter(|row| _kind(get(row, "tool_type")) == kind).map(assembly).collect();
            add(ids, "next_owned", &mut found);
        }
    }
    found
}

// py: backend/app/services/milling_plan_match.py::owned_tool @ 0c1e19d61b23
/// A plan tool of an owned cutter (not a catalogue tool to buy).
pub fn owned_tool(tool: &Value) -> bool {
    // py-suspect-ok
    get_str(tool, "source") != Some("catalogue") && !str_or_empty(get(tool, "catalog_id")).starts_with("CAT-")
}

// py: backend/app/services/milling_plan_match.py::tool_to_buy_reason @ d73a37c57e08
/// The reason of a step of a frozen plan that no owned tool cuts now: the planned tool (or one like it) is bought.
/// `need`: the reach and flute length of the step (`step_need`). Python default: `need=None`.
pub fn tool_to_buy_reason(tool: &Value, need: Option<&Value>) -> ScResult<String> {
    let need = match need {
        None => return Ok(format!("Tool to buy: {}. The production milling plan uses owned tools only.", tool_words(tool))),
        Some(n) => n,
    };
    let key = |k: &str| -> ScResult<f64> {
        let v = as_dict(need).and_then(|m| m.get(k)).ok_or_else(|| ScError::key_error(format!("'{k}'")))?;
        py_float(v)
    };
    Ok(format!(
        "Tool to buy: {} that reaches {} mm with {} mm of flute. No tool on the market list meets this.",
        tool_words(tool),
        fmt_g(key("reach_mm")?),
        fmt_g(key("flute_mm")?)
    ))
}

// py: backend/app/services/milling_plan_match.py::refused_tools_reason @ fb9f34cd0e73
/// The real refusal of the owned or received tools that the generator tried for a step (d2o#2128 follow-up).
/// `refusals`: `(assembly ids, rule, reason)` in the order of the attempts.
pub fn refused_tools_reason(refusals: &[Refusal], scope_rows: &[Value]) -> String {
    let mut rows: IndexMap<String, &Value> = IndexMap::new();
    for row in scope_rows {
        if truthy(get(row, "assembly_id")) {
            rows.insert(py_str(get(row, "assembly_id")), row);
        }
    }
    let (mut parts, mut seen): (Vec<String>, IndexSet<String>) = (vec![], IndexSet::new());
    for (ids, rule, reason) in refusals {
        let keys = sorted_strings(ids.clone().unwrap_or_default());
        let row = match keys.iter().find_map(|key| rows.get(key)) {
            Some(row) => *row,
            None => continue,
        };
        let name = py_str(or(or(get(row, "name"), get(row, "cutter_name")), &json!(""))).trim().to_string();
        let words = tool_words(row);
        let label = if !name.is_empty() { format!("{words} ({name})") } else { words };
        let word = if rule.as_deref() == Some("same_row") { "received" } else { "owned" };
        let shown = match label.strip_prefix("the ") {
            Some(rest) => rest.to_string(),
            None => label.clone(),
        };
        let text = format!("The {word} {shown} cannot cut this step: {}.", reason.trim_end_matches('.'));
        if seen.insert(text.clone()) {
            parts.push(text);
        }
    }
    parts.join(" ")
}

// py: backend/app/services/milling_plan_match.py::_length @ 87b1e2ac2376
pub fn _length(value: &Value) -> f64 {
    // py-suspect-ok
    match py_float(value) {
        Ok(number) if number == number && 0.0 < number && number != f64::INFINITY => number,
        _ => 0.0,
    }
}

// py: backend/app/services/milling_plan_match.py::step_needs @ 3cebdf94eaa1
/// The reach and flute length that each ready step of a review needs (d2o#2118): `{step id: [{"diameter_mm",
/// "flute_mm", "reach_mm"}]}`, one entry for each tool size of the step (`diameter_mm` None: any size).
pub fn step_needs(review: &Value) -> Value {
    use crate::machining_math_review::{_stock_depth, END_MILL_TYPES, HOLE_TYPES};
    use crate::milling_end_mill_rule::{flute, reach};
    let empty = json!({});
    let stock = or(get(review, "stock"), &empty);
    let mut needs = Dict::new();
    for operation in items_if_list(get(review, "operations")) {
        if !is_dict(operation) || get_str(operation, "status") != Some("ready") || !truthy(get(operation, "id")) {
            continue;
        }
        let kind = str_or_empty(get(operation, "operation_type"));
        let params = if is_dict(get(operation, "params")) { get(operation, "params") } else { &empty };
        let mut rows: Vec<Value> = vec![];
        let add = |rows: &mut Vec<Value>, diameter: &Value, length: f64, deepest: f64| {
            if length > 0.0 || deepest > 0.0 {
                rows.push(json!({
                    "diameter_mm": _size(diameter).map(num_f).unwrap_or(Value::Null),
                    "flute_mm": py_round(length, 3),
                    "reach_mm": py_round(py_max2(deepest, length), 3),
                }));
            }
        };
        let tool_lengths = |rows: &mut Vec<Value>, tool: &Value| {
            if is_dict(tool) {
                add(
                    rows,
                    get(tool, "diameter_mm"),
                    flute(tool).unwrap_or(0.0),
                    reach(tool).unwrap_or(0.0),
                );
            }
        };
        if _skipped(&kind) || kind == "final_step_geometry" {
            continue;
        }
        if HOLE_TYPES.contains(&kind.as_str()) {
            let own = vec![params.clone()];
            let items: &[Value] =
                if ["drill", "side_drill", "bore"].contains(&kind.as_str()) { items_if_list(get(params, "holes")) } else { &own };
            for item in items {
                if !is_dict(item) {
                    continue;
                }
                let tool = or(get(item, "tool"), get(params, "tool"));
                let cut = get(item, "cut");
                if is_dict(cut) && (truthy(get(cut, "flute_mm")) || truthy(get(cut, "reach_mm"))) {
                    add(&mut rows, get(or(tool, &NONE), "diameter_mm"), _length(get(cut, "flute_mm")), _length(get(cut, "reach_mm")));
                    let floor = get(item, "floor_tool");
                    if is_dict(floor) {
                        // The end mill that flattens the floor: its tip goes to the hole floor.
                        add(&mut rows, get(floor, "diameter_mm"), 0.0, _length(get(cut, "reach_mm")));
                    }
                } else {
                    tool_lengths(&mut rows, tool);
                    tool_lengths(&mut rows, get(item, "floor_tool"));
                }
            }
        } else if END_MILL_TYPES.contains(&kind.as_str()) && !(kind == "turned_profile" && truthy(get(params, "gap_step"))) {
            let selector = py_str(or(get(params, "face_selector"), &json!(">Z")));
            let depth = if kind == "finish_envelope" && !truthy(get(params, "two_sided")) {
                _stock_depth(stock, &selector)
            } else {
                let max_depth = _length(get(params, "max_depth"));
                if max_depth != 0.0 {
                    max_depth
                } else {
                    _length(get(params, "depth"))
                }
            };
            let wall = if kind == "face_mill" || kind == "level_rough" { 0.0 } else { depth };
            add(&mut rows, &NONE, wall, py_max2(depth, _length(get(params, "reach_floor_depth"))));
        } else {
            tool_lengths(&mut rows, get(params, "tool"));
        }
        if !rows.is_empty() {
            needs.insert(py_str(get(operation, "id")), Value::Array(rows));
        }
    }
    Value::Object(needs)
}

// py: backend/app/services/milling_plan_match.py::step_need @ bb8223b12663
/// The reach and flute length that a tool of one step needs (`step_needs`): the largest of the step's entries for
/// the tool's size (or for any size). None: the step has no known need.
pub fn step_need(needs: &Value, step: &Value, tool: &Value) -> ScResult<Option<Value>> {
    let size = _size(get(tool, "diameter_mm"));
    let all: Vec<&Value> = items_if_list(get(needs, &py_str(step))).iter().filter(|row| is_dict(row)).collect();
    let mut sized = vec![];
    for row in &all {
        let keep = match (get(row, "diameter_mm"), size) {
            (Value::Null, _) | (_, None) => true,
            (diameter, Some(size)) => (py_float(diameter)? - size).abs() <= 0.05,
        };
        if keep {
            sized.push(*row);
        }
    }
    let rows = if !sized.is_empty() { sized } else { all };
    if rows.is_empty() {
        return Ok(None);
    }
    let flute = rows.iter().map(|row| _length(get(row, "flute_mm"))).reduce(py_max2).unwrap();
    let reach = rows.iter().map(|row| _length(get(row, "reach_mm"))).reduce(py_max2).unwrap();
    Ok(Some(json!({"flute_mm": flute, "reach_mm": reach})))
}

// py: backend/app/services/milling_plan_match.py::plan_tools @ e7bd64c4b503
/// `{step id: [tool]}` of the ready steps of a ready review; None when the review is not ready.
pub fn plan_tools(review: &Value) -> Option<Value> {
    // py-suspect-ok
    if get_str(review, "status") != Some("ready") {
        return None;
    }
    let mut out = Dict::new();
    for step in plan_steps(review) {
        if get_str(&step, "status") == Some("ready") && truthy(get(&step, "tools")) {
            out.insert(id_key(get(&step, "id")), get(&step, "tools").clone());
        }
    }
    Some(Value::Object(out))
}

// py: backend/app/services/milling_plan_match.py::tool_words @ a82ecb85f1e2
pub fn tool_words(tool: &Value) -> String {
    let diameter = get(tool, "diameter_mm");
    let size = if is_number(diameter) {
        format!("Ø{} mm ", fmt_g(py_float(diameter).unwrap_or(0.0)))
    } else {
        String::new()
    };
    let kind = py_str(or(or(get(tool, "tool_type"), get(tool, "category")), &json!("")));
    let word = match WORDS.iter().find(|(k, _)| *k == kind) {
        Some((_, w)) => w.to_string(),
        None => {
            if kind.contains("drill") {
                "drill".into()
            } else if kind.contains("end") && kind.contains("mill") {
                "end mill".into()
            } else {
                "cutter".into()
            }
        }
    };
    format!("the {size}{word}")
}

// py: backend/app/services/milling_plan_match.py::missing_tool_reason @ feba2ab8d7cb
/// Why the program cannot cut with a tool of the plan.
pub fn missing_tool_reason(tool: &Value) -> String {
    // py-suspect-ok
    if str_or_empty(get(tool, "catalog_id")).starts_with("CAT-") {
        return format!("Tool to buy: {}. The production milling plan uses owned tools only.", tool_words(tool));
    }
    let words = tool_words(tool);
    let mut chars = words.chars();
    let first: String = chars.next().map(|c| c.to_uppercase().collect()).unwrap_or_default();
    format!("{first}{} is not a milling tool assembly of this machine for this material.", chars.as_str())
}

// py: backend/app/services/milling_plan_match.py::plan_match @ 30e748ce8b3c
/// The release check `plan_match`: the program cuts the steps of the review, in their setups, with their tools.
/// `not_needed`: the steps that the customer accepted as "Not needed" (a list of step ids; the Python set).
/// Python default: `not_needed=frozenset()` (pass `[]`).
pub fn plan_match(review: &Value, program: &Value, not_needed: &Value) -> Value {
    let review_v = review;
    if get_str(review_v, "status") != Some("ready") {
        let reason = or(get(review_v, "message"), &json!("The machining review of the part is not ready.")).clone();
        return json!({"result": "fail", "reason": reason});
    }
    let is_skipped = |id: &Value| as_list(not_needed).iter().any(|item| py_eq(item, id));
    let all_steps = plan_steps(review);
    let mut steps: IndexMap<String, Value> = IndexMap::new();
    for step in &all_steps {
        if !is_skipped(get(step, "id")) {
            steps.insert(id_key(get(step, "id")), step.clone());
        }
    }
    let skipped = sorted_strings(all_steps.iter().filter(|s| is_skipped(get(s, "id"))).map(|s| py_str(get(s, "id"))));
    let mut program_steps: IndexMap<String, (Value, Value)> = IndexMap::new();
    for item in as_list(get(program, "operations")) {
        program_steps.insert(id_key(get(item, "id")), (get(item, "id").clone(), item.clone()));
    }
    let (mut differences, mut replaced): (Vec<Value>, Vec<Value>) = (vec![], vec![]);
    for step in steps.values() {
        let (id, label) = (get(step, "id").clone(), get(step, "label").clone());
        if get_str(step, "status") != Some("ready") {
            let reason = py_str(or(get(step, "reason"), &json!("no tool")));
            differences.push(json!({"step": id, "label": label, "reason": format!("The plan cannot make this step: {reason}")}));
            continue;
        }
        let made = match program_steps.get(&id_key(&id)) {
            Some((_, made)) => made,
            None => {
                differences.push(json!({"step": id, "label": label, "reason": "The production milling plan has no such step."}));
                continue;
            }
        };
        let step_rank = get(step, "setup_rank").as_i64();
        if _rank(get(made, "setup_rank")) != step_rank {
            differences.push(json!({
                "step": id.clone(), "label": label.clone(),
                "reason": format!(
                    "The production plan cuts it in setup {}, the review plan in setup {}.",
                    py_str(get(made, "setup_rank")),
                    py_str(get(step, "setup_rank"))
                ),
            }));
        }
        if get_str(made, "status") == Some("ready") && truthy(get(made, "replaced_tools")) {
            // The planned tool is gone or no longer passes the check: the next tool cut the step (d2o#2118).
            let mut entry = Dict::new();
            entry.insert("step".into(), id.clone());
            if let Some(map) = as_dict(get(made, "replaced_tools")) {
                for (k, v) in map {
                    entry.insert(k.clone(), v.clone());
                }
            }
            replaced.push(Value::Object(entry));
        } else if get_str(made, "status") == Some("ready") {
            // The plan names the cutter item; the release may cut it in any assembly of that cutter.
            let mut planned: IndexSet<String> = IndexSet::new();
            for tool in as_list(get(step, "tools")) {
                planned.extend(tool_keys(tool));
            }
            let other = sorted_strings(
                as_list(get(made, "tools_used"))
                    .iter()
                    .filter(|item| {
                        if !truthy(get(item, "assembly_id")) {
                            return false;
                        }
                        let mut keys = tool_keys(item);
                        keys.insert(py_str(get(item, "assembly_id")));
                        !keys.iter().any(|k| planned.contains(k))
                    })
                    .map(|item| py_str(get(item, "assembly_id"))),
            );
            if !planned.is_empty() && !other.is_empty() {
                let planned_sorted = sorted_strings(planned.iter().cloned());
                differences.push(json!({
                    "step": id, "label": label,
                    "reason": format!(
                        "The production plan uses {}, the review plan {}.",
                        py_repr(&json!(other)),
                        py_repr(&json!(planned_sorted))
                    ),
                }));
            }
        }
    }
    for (key, (identifier, made)) in &program_steps {
        if !steps.contains_key(key) {
            differences.push(json!({"step": identifier.clone(), "label": get(made, "label").clone(), "reason": "The plan has no such step."}));
        }
    }
    if !differences.is_empty() {
        let first = &differences[0];
        let reason = format!("{}: {}", py_str(or(get(first, "label"), get(first, "step"))), py_str(get(first, "reason")));
        differences.truncate(30);
        return json!({"result": "fail", "reason": reason, "differences": differences});
    }
    let mut out = json!({"result": "pass", "steps": steps.len()});
    let map = match &mut out {
        Value::Object(map) => map,
        _ => unreachable!(),
    };
    if !skipped.is_empty() {
        map.insert("not_needed".into(), json!(skipped));
    }
    if !replaced.is_empty() {
        map.insert("replaced_tools".into(), Value::Array(replaced));
    }
    out
}
