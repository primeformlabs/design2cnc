//! 1:1 Rust port of `backend/app/services/milling_holder_limit.py` (13 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//! A step row of `fit_holders` is a dict; its `_timed` is a list of `[tool, seconds]` and its `_chosen` is
//! `[tool, seconds]` (Python: tuples).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;

/// The reasons of `plan_job_tools` that say a holder, a collet or a pull stud is taken by another tool of the job.
pub const HOLDER_TAKEN: &[&str] = &["is free in this job", "carries a cutter that this job keeps"];

/// The cutter category and end type of a catalogue tool by its program tool type (`milling_catalogue` snapshot).
fn _catalogue_kinds(tool_type: &str) -> Option<(&'static str, Option<&'static str>)> {
    Some(match tool_type {
        "flat_endmill" => ("end_mill", Some("Flat")),
        "ball_endmill" => ("ball_end_mill", Some("Ball")),
        "bull_nose" => ("corner_radius_end_mill", Some("Corner radius")),
        "drill" => ("drill_bit", None),
        "chamfer" => ("chamfer_mill", None),
        "corner_round" => ("corner_rounding_mill", None),
        "tap" => ("tap", None),
        _ => return None,
    })
}

fn sort_by_partial<T>(items: &mut Vec<T>, mut key: impl FnMut(&T) -> (f64, f64, String)) {
    items.sort_by(|a, b| key(a).partial_cmp(&key(b)).unwrap_or(std::cmp::Ordering::Equal));
}

// py: backend/app/services/milling_holder_limit.py::holding_values @ a657e01727fb
/// The part of the planning store that the holder count reads (the cutter context `holding`).
pub fn holding_values(store: &Value) -> Value {
    let mut out = Dict::new();
    for key in ["cutters", "holders", "couplings", "studs", "grip_assemblies"] {
        out.insert(key.to_string(), Value::Array(as_list(or(get(store, key), &NONE)).to_vec()));
    }
    Value::Object(out)
}

// py: backend/app/services/milling_holder_limit.py::holder_rows @ 0a7d288ea231
/// The catalogue ER collet chucks and collets (`ToolCatalogueItem` rows as dicts) as plain values: the holder that a
/// step buys when no owned holder is free.
pub fn holder_rows(rows: &[Value]) -> ScResult<Vec<Value>> {
    use crate::milling_catalogue::purchase_record;
    let mut result = Vec::new();
    for row in rows {
        let params = or(get(row, "params"), &NONE);
        let category = get(row, "category_key").as_str();
        if category == Some("tool_holder") && get(params, "type").as_str() == Some("er_chuck") {
            result.push(json!({"kind": "chuck", "id": py_str(get(row, "id")),
                "size": crate::milling_cutting_data::text_or_empty(get(params, "size")),
                "range": [get(params, "range_min_mm"), get(params, "range_max_mm")],
                "price_inr": py_float(or(get(row, "price_inr"), &json!(0)))?, "purchase": purchase_record(row)?}));
        } else if category == Some("collet") {
            result.push(json!({"kind": "collet", "id": py_str(get(row, "id")),
                "er_size": crate::milling_cutting_data::text_or_empty(get(params, "er_size")),
                "nominal_mm": get(params, "nominal_mm"), "purchase": purchase_record(row)?}));
        }
    }
    result.sort_by(|a, b| py_str(get(a, "id")).cmp(&py_str(get(b, "id"))));
    Ok(result)
}

// py: backend/app/services/milling_holder_limit.py::_number @ 58c99216873d
pub fn _number(value: &Value) -> Option<f64> {
    py_float(value).ok() // py-suspect-ok: float(value), None on a TypeError or ValueError
}

// py: backend/app/services/milling_holder_limit.py::holder_purchase @ b0df509e52d5
/// The holder and collet to buy for a shank: the ER collet chuck of the smallest ER size that takes it (then the
/// lowest price) with its collet whose 1 mm ER clamping range `(nominal - 1, nominal]` holds the shank. Empty: no
/// catalogue pair. `need`: the condition of the job build rule. Python defaults: `interface="BT40"`, `need=None`.
pub fn holder_purchase(rows: &[Value], shank: f64, interface: &str, need: Option<&Value>) -> ScResult<Vec<Value>> {
    if shank <= 0.0 {
        return Ok(vec![]);
    }
    let text = |v: &Value| crate::milling_cutting_data::text_or_empty(v);

    fn er_size(text: &str) -> i64 {
        let digits: String = text.chars().filter(|c| c.is_ascii_digit()).collect();
        if digits.is_empty() { 999 } else { digits.parse().unwrap_or(999) }
    }

    let matching_collet = |er: &str| -> ScResult<Option<&Value>> {
        let target = sc_py::py_upper(er);
        let mut matches: Vec<((f64, f64, String), &Value)> = Vec::new();
        for row in rows {
            if get(row, "kind").as_str() != Some("collet") || sc_py::py_upper(&text(get(row, "er_size"))) != target {
                continue;
            }
            let nominal = _number(get(row, "nominal_mm"));
            if let Some(nominal) = nominal {
                if nominal > 0.0 && nominal - 1.0 - 1e-6 < shank && shank <= nominal + 1e-6 {
                    let price = py_float(or(get(or(get(row, "purchase"), &NONE), "price_inr"), &json!(0.0)))?;
                    matches.push(((nominal, price, py_str(get(row, "id"))), row));
                }
            }
        }
        let mut best: Option<((f64, f64, String), &Value)> = None;
        for item in matches {
            match &best {
                Some((key, _)) if !(item.0 < *key) => {}
                _ => best = Some(item),
            }
        }
        Ok(best.map(|(_, row)| row))
    };

    let mut chucks: Vec<&Value> = Vec::new();
    for row in rows {
        if get(row, "kind").as_str() != Some("chuck")
            || !sc_py::py_upper(&py_str(get(row, "id"))).starts_with(&sc_py::py_upper(interface))
        {
            continue;
        }
        let range = get(row, "range");
        let low = _number(as_list(range).get(0).unwrap_or(&NONE)).filter(|v| *v != 0.0).unwrap_or(0.0);
        let high = _number(as_list(range).get(1).unwrap_or(&NONE)).filter(|v| *v != 0.0).unwrap_or(0.0);
        if low - 1e-6 <= shank && shank <= high + 1e-6 {
            chucks.push(row);
        }
    }
    let need = need.unwrap_or(&NONE);
    let part = text(get(need, "buy"));
    let system = sc_py::py_upper(&text(get(need, "er_system")));
    if part == "collet" && !system.is_empty() {
        if let Some(collet) = matching_collet(&system)? {
            return Ok(vec![get(collet, "purchase").clone()]);
        }
    }
    let price_of = |row: &Value| get(row, "price_inr").as_f64().unwrap_or(0.0);
    if part == "holder" && !system.is_empty() {
        let mut sorted = chucks.clone();
        sort_by_partial(&mut sorted, |row| (price_of(row), 0.0, py_str(get(row, "id"))));
        if let Some(chuck) = sorted.into_iter().find(|row| sc_py::py_upper(&py_str(get(row, "size"))) == system) {
            return Ok(vec![get(chuck, "purchase").clone()]);
        }
    }
    let mut sorted = chucks.clone();
    sort_by_partial(&mut sorted, |row| (er_size(&py_str(get(row, "size"))) as f64, price_of(row), py_str(get(row, "id"))));
    for chuck in sorted {
        if let Some(collet) = matching_collet(&text(get(chuck, "size")))? {
            return Ok(vec![get(chuck, "purchase").clone(), get(collet, "purchase").clone()]);
        }
    }
    Ok(vec![])
}

// py: backend/app/services/milling_holder_limit.py::tool_key @ d9e321569a10
pub fn tool_key(tool: &Value) -> String {
    crate::milling_cutting_data::text_or_empty(or(get(tool, "id"), get(tool, "assembly_id")))
}

// py: backend/app/services/milling_holder_limit.py::_record @ 367a4c379276
/// The store cutter of a planning tool for the job build rule, None when the tool needs no owned holder (a catalogue
/// tool that buys its holder) or is not known.
pub fn _record(tool: &Value, cutters: &IndexMap<String, Value>, holders: &IndexSet<String>) -> Option<Value> {
    if get(tool, "source").as_str() != Some("catalogue") {
        return cutters.get(&py_str(get(tool, "id"))).cloned();
    }
    let snapshot = or(get(tool, "snapshot"), &NONE);
    let holder = or(get(or(get(snapshot, "components"), &NONE), "holder"), get(snapshot, "holder_tool_item_id"));
    if !truthy(holder) || !holders.contains(&py_str(holder)) {
        return None;
    }
    let (category, end) = _catalogue_kinds(&py_str(get(snapshot, "tool_type")))?;
    if !num_truthy(_number(get(snapshot, "shank_diameter_mm"))) || !num_truthy(_number(get(snapshot, "overall_length_mm"))) {
        return None;
    }
    let opt = |v: Option<f64>| v.map(num_f).unwrap_or(Value::Null);
    let mut out = Dict::new();
    out.insert("id".into(), json!(tool_key(tool)));
    out.insert("category".into(), json!(category));
    if let Some(end) = end {
        out.insert("end_type".into(), json!(end));
    }
    out.insert("name".into(), or(get(snapshot, "name"), get(tool, "name")).clone());
    out.insert("diameter_mm".into(), opt(_number(get(snapshot, "diameter_mm"))));
    out.insert("shank_diameter_mm".into(), opt(_number(get(snapshot, "shank_diameter_mm"))));
    out.insert("overall_length_mm".into(), opt(_number(get(snapshot, "overall_length_mm"))));
    out.insert("length_of_cut_mm".into(), opt(_number(get(snapshot, "flute_length_mm"))));
    if truthy(get(snapshot, "tip_angle_deg")) {
        out.insert("point_angle_deg".into(), get(snapshot, "tip_angle_deg").clone());
    }
    if truthy(get(snapshot, "tap_specs")) {
        out.insert("tap".into(), get(snapshot, "tap_specs").clone());
    }
    out.insert("quantity".into(), json!(1));
    Some(Value::Object(out))
}

// py: backend/app/services/milling_holder_limit.py::unheld @ daaececf120a
/// `{tool key: condition}` of the tools (in their order of use) that get no holder, collet or pull stud because
/// an earlier tool of the job takes it.
pub fn unheld(holding: Option<&Value>, tools: &[Value]) -> ScResult<IndexMap<String, Value>> {
    let mut out = IndexMap::new();
    for (key, item) in job_conditions(holding, tools, false)? {
        let reason = crate::milling_cutting_data::text_or_empty(get(&item, "reason"));
        if HOLDER_TAKEN.iter().any(|words| reason.contains(words)) {
            out.insert(key, item);
        }
    }
    Ok(out)
}

// py: backend/app/services/milling_holder_limit.py::job_conditions @ a9223bcc4683
/// `{tool key: condition}` of every tool (in their order of use) that the job build rule cannot hold with the
/// owned holders, collets and pull studs. `alone`: also a part with one such tool. Python default: `alone=True`.
pub fn job_conditions(holding: Option<&Value>, tools: &[Value], alone: bool) -> ScResult<IndexMap<String, Value>> {
    let holding = match holding.filter(|h| truthy(h)) {
        Some(h) if !tools.is_empty() => h,
        _ => return Ok(IndexMap::new()),
    };
    use crate::milling_job_tooling::plan_job_tools;
    let mut cutters: IndexMap<String, Value> = IndexMap::new();
    for item in as_list(get(holding, "cutters")) {
        cutters.insert(py_str(get(item, "id")), item.clone());
    }
    let holders: IndexSet<String> = as_list(get(holding, "holders")).iter().map(|item| py_str(get(item, "id"))).collect();
    let mut records: IndexMap<String, Value> = IndexMap::new();
    let mut wanted: Vec<String> = Vec::new();
    for tool in tools {
        let record = match _record(tool, &cutters, &holders) {
            Some(r) => r,
            None => continue,
        };
        let key = py_str(get(&record, "id"));
        if !records.contains_key(&key) {
            records.insert(key.clone(), record);
            wanted.push(key);
        }
    }
    if wanted.len() < if alone { 1 } else { 2 } {
        return Ok(IndexMap::new());
    }
    let list = |key: &str| Value::Array(as_list(or(get(holding, key), &NONE)).to_vec());
    let store = json!({"cutters": records.values().cloned().collect::<Vec<_>>(), "holders": list("holders"),
                       "couplings": list("couplings"), "studs": list("studs"), "assemblies": [], "planned": [],
                       "reserved": [], "grip_assemblies": list("grip_assemblies"), "planning": true});
    let plan = plan_job_tools(&store, &wanted, None, None)?;
    let mut out = IndexMap::new();
    for item in as_list(get(&plan, "conditions")) {
        out.insert(py_str(get(item, "cutter_id")), item.clone());
    }
    Ok(out)
}

/// `(tool, seconds)` of a `[tool, seconds]` list (a Python tuple); seconds None is NaN.
fn pair(item: &Value) -> (Value, Option<f64>) {
    let list = as_list(item);
    (list.get(0).cloned().unwrap_or(Value::Null), list.get(1).and_then(Value::as_f64))
}

// py: backend/app/services/milling_holder_limit.py::fit_holders @ ce6aa42dc216
/// Move the steps of each tool that gets no holder to another tool that can cut them and that the holders carry.
/// `rows`: the steps in their order of use (`_timed`, `_chosen`). `tools_of(row)`: the full planning tools of a step.
/// `choose`: the purchase rule over candidates. `assign(row, (tool, seconds))`: give the step that tool. Returns the
/// tools that still get no holder (`unheld`).
pub fn fit_holders(
    rows: &mut Vec<Value>,
    tools_of: &dyn Fn(&Value) -> Vec<Value>,
    holding: Option<&Value>,
    choose: &dyn Fn(&[(Value, f64)]) -> Option<(Value, f64)>,
    assign: &dyn Fn(&mut Value, &(Value, f64)),
) -> ScResult<IndexMap<String, Value>> {
    if !holding.map_or(false, truthy) {
        return Ok(IndexMap::new());
    }
    let used = |rows: &Vec<Value>| -> Vec<Value> {
        rows.iter().filter(|row| !truthy(get(row, "reason"))).flat_map(|row| tools_of(row)).collect()
    };
    let mut missing = unheld(holding, &used(rows))?;
    for _ in 0..rows.len() + 1 {
        if missing.is_empty() {
            break;
        }
        let mut moved = false;
        for index in 0..rows.len() {
            let tools = tools_of(&rows[index]);
            {
                let row = &rows[index];
                let has = |key: &str| as_dict(row).map_or(false, |d| d.contains_key(key));
                if truthy(get(row, "reason"))
                    || !has("_timed")
                    || !has("_chosen")
                    || tools.len() != 1
                    || !missing.contains_key(&tool_key(&tools[0]))
                {
                    continue;
                }
            }
            let current = tool_key(&tools[0]);
            let in_use: IndexSet<String> = used(rows).iter().map(tool_key).collect();
            let candidates: Vec<(Value, f64)> = as_list(get(&rows[index], "_timed"))
                .iter()
                .map(pair)
                .filter_map(|(tool, seconds)| seconds.map(|s| (tool, s)))
                .filter(|(tool, _)| tool_key(tool) != current && !missing.contains_key(&tool_key(tool)))
                .collect();
            // A tool that the job already carries first: it needs no other holder (one D25 for both steps).
            let groups = [
                candidates.iter().filter(|(tool, _)| in_use.contains(&tool_key(tool))).cloned().collect::<Vec<_>>(),
                candidates.iter().filter(|(tool, _)| !in_use.contains(&tool_key(tool))).cloned().collect::<Vec<_>>(),
            ];
            for mut group in groups {
                while !group.is_empty() {
                    let chosen = match choose(&group) {
                        Some(c) => c,
                        None => break,
                    };
                    let (keep_tool, keep_seconds) = pair(get(&rows[index], "_chosen"));
                    let keep = (keep_tool, keep_seconds.unwrap_or(f64::NAN));
                    assign(&mut rows[index], &chosen);
                    let after = unheld(holding, &used(rows))?;
                    if !after.contains_key(&tool_key(&chosen.0)) && after.keys().all(|key| missing.contains_key(key)) {
                        missing = after;
                        moved = true;
                        break;
                    }
                    assign(&mut rows[index], &keep);
                    group.retain(|(tool, _)| tool_key(tool) != tool_key(&chosen.0));
                }
                if moved {
                    break;
                }
            }
            if moved {
                break;
            }
        }
        if !moved {
            break;
        }
    }
    Ok(missing)
}

// py: backend/app/services/milling_holder_limit.py::_planned_cutter @ 43336ded2c3f
/// The store cutter item of a planned tool of a review step: its `cutter_id`, else the item of its job build
/// `JOB-<first 8 characters of the item>`. A catalogue tool to buy of the plan is the owned item of its market row
/// that the order received (`received`, d2o#2128); None when it is not received. Python default: `received=None`.
pub fn _planned_cutter(
    tool: &Value,
    cutters: &IndexMap<String, Value>,
    received: Option<&IndexMap<String, IndexSet<String>>>,
) -> Option<String> {
    let text = |v: &Value| crate::milling_cutting_data::text_or_empty(v);
    if get(tool, "source").as_str() == Some("catalogue") || text(get(tool, "catalog_id")).starts_with("CAT-") {
        let mut items: Vec<String> = received
            .and_then(|r| r.get(&text(get(tool, "catalogue_id"))))
            .map(|set| set.iter().filter(|item| cutters.contains_key(*item)).cloned().collect())
            .unwrap_or_default();
        items.sort();
        return items.into_iter().next();
    }
    if truthy(get(tool, "cutter_id")) && cutters.contains_key(&py_str(get(tool, "cutter_id"))) {
        return Some(py_str(get(tool, "cutter_id")));
    }
    let build = text(get(tool, "catalog_id"));
    if build.starts_with("JOB-") {
        let prefix = sc_py::py_lower(&build.chars().skip(4).collect::<String>());
        return cutters.keys().find(|key| sc_py::py_lower(key).starts_with(&prefix)).cloned();
    }
    None
}

/// The plans that the release of one job tries at most (each one builds the programs of the job again).
pub const FROZEN_PLAN_LIMIT: usize = 4;

// py: backend/app/services/milling_holder_limit.py::frozen_holder_plans @ 6c81d8d2f0b1
/// The tool choices that the release of a frozen plan tries, in order, when the planned tools of the job do not all
/// get an owned holder (d2o#2119). `steps`: `(step id, planned tools)` of every part of the job in their order of use.
/// Each choice is `{step id: [tool]}`.
pub fn frozen_holder_plans(steps: &[(String, Vec<Value>)], holding: Option<&Value>) -> ScResult<Vec<IndexMap<String, Vec<Value>>>> {
    use crate::milling_plan_match::{_kind, _size, received_items};
    let holding = match holding.filter(|h| truthy(h)) {
        Some(h) => h,
        None => return Ok(vec![]),
    };
    let mut cutters: IndexMap<String, Value> = IndexMap::new();
    for item in as_list(get(holding, "cutters")) {
        cutters.insert(py_str(get(item, "id")), item.clone());
    }
    let received = received_items(as_list(get(holding, "cutters")));
    let mut order: Vec<String> = Vec::new();
    let mut by_key: IndexMap<String, Value> = IndexMap::new();
    for (_, tools) in steps {
        for tool in tools {
            if let Some(key) = _planned_cutter(tool, &cutters, Some(&received)).filter(|k| !k.is_empty()) {
                if !order.contains(&key) {
                    order.push(key.clone());
                    by_key.insert(key, tool.clone());
                }
            }
        }
    }
    let owned = |keys: &[String]| -> Vec<Value> { keys.iter().map(|key| json!({"id": key, "source": "owned"})).collect() };
    let missing = unheld(Some(holding), &owned(&order))?;
    if missing.is_empty() {
        return Ok(vec![]);
    }
    let kinds: IndexSet<String> = missing.keys().map(|key| _kind(get(&by_key[key], "tool_type"))).collect();

    let choice = |left_out: &IndexSet<String>| -> IndexMap<String, Vec<Value>> {
        let kept: Vec<&String> = order.iter().filter(|key| !left_out.contains(*key)).collect();
        let mut result: IndexMap<String, Vec<Value>> = IndexMap::new();
        for (step, tools) in steps {
            let keys: Vec<Option<String>> = tools.iter().map(|tool| _planned_cutter(tool, &cutters, Some(&received))).collect();
            if tools.len() != 1 || !keys[0].as_ref().map_or(false, |k| left_out.contains(k)) {
                continue;
            }
            let kind = _kind(get(&tools[0], "tool_type"));
            let size = _size(get(&tools[0], "diameter_mm")).filter(|v| *v != 0.0).unwrap_or(0.0);
            let mut options: Vec<Value> =
                kept.iter().map(|key| &by_key[*key]).filter(|tool| _kind(get(tool, "tool_type")) == kind).cloned().collect();
            let rank = |tool: &Value| -> (i64, f64) {
                let d = _size(get(tool, "diameter_mm")).filter(|v| *v != 0.0).unwrap_or(0.0);
                (if d == size { 0 } else if d > size { 1 } else { 2 }, (d - size).abs())
            };
            options.sort_by(|a, b| rank(a).partial_cmp(&rank(b)).unwrap_or(std::cmp::Ordering::Equal));
            if !options.is_empty() {
                let listed = options
                    .iter()
                    .map(|tool| {
                        let mut next = as_dict(tool).cloned().unwrap_or_default();
                        next.insert(
                            "cutter_id".into(),
                            _planned_cutter(tool, &cutters, Some(&received)).map(Value::String).unwrap_or(Value::Null),
                        );
                        Value::Object(next)
                    })
                    .collect();
                result.insert(step.clone(), listed);
            }
        }
        result
    };

    let mut plans = Vec::new();
    let first = choice(&missing.keys().cloned().collect());
    if !first.is_empty() {
        plans.push(first);
    }
    for key in order.iter().rev() {
        if plans.len() >= FROZEN_PLAN_LIMIT {
            break;
        }
        if missing.contains_key(key) || !kinds.contains(&_kind(get(&by_key[key], "tool_type"))) {
            continue;
        }
        // Leaving this tool out must give a tool that gets no holder one, and take no holder from another tool; the
        // tools that still get none are left out too (their steps take the other tools, as in the first choice).
        let rest: Vec<String> = order.iter().filter(|item| *item != key).cloned().collect();
        let after: IndexSet<String> = unheld(Some(holding), &owned(&rest))?.keys().cloned().collect();
        let proper_subset = after.len() < missing.len() && after.iter().all(|k| missing.contains_key(k));
        if !proper_subset {
            continue;
        }
        let mut left_out: IndexSet<String> = IndexSet::new();
        left_out.insert(key.clone());
        left_out.extend(after);
        let found = choice(&left_out);
        if !found.is_empty() {
            plans.push(found);
        }
    }
    Ok(plans)
}

// py: backend/app/services/milling_holder_limit.py::frozen_holder_tools @ 278ab2984342
/// The first choice of `frozen_holder_plans` (`{}`: every planned tool has a holder).
pub fn frozen_holder_tools(steps: &[(String, Vec<Value>)], holding: Option<&Value>) -> ScResult<IndexMap<String, Vec<Value>>> {
    Ok(frozen_holder_plans(steps, holding)?.into_iter().next().unwrap_or_default()) // py-suspect-ok
}

// py: backend/app/services/milling_holder_limit.py::program_holder_purchases @ 0e410e8c9914
/// The holders and collets that the price program of a reviewed plan buys (d2o#2119): the planned tools of the part,
/// in their order of use, that get no owned holder, collet or pull stud while the earlier tools are in the magazine
/// (`unheld`). `cutters`: the planning cutters of the review, with their context (`holding`, `holder_rows`).
pub fn program_holder_purchases(program: Option<&Value>, cutters: Option<&crate::milling_hole_methods::OwnedCutters>) -> ScResult<Vec<Value>> {
    let context = cutters.and_then(|c| c.context.clone()).filter(|c| truthy(c)).unwrap_or(Value::Object(Dict::new()));
    let holding = if is_dict(&context) { get(&context, "holding").clone() } else { Value::Null };
    let program = match program.filter(|p| truthy(p)) {
        Some(p) if truthy(&holding) => p,
        _ => return Ok(vec![]),
    };
    let mut by_assembly: IndexMap<String, &Value> = IndexMap::new();
    for cutter in cutters.map(|c| c.items.as_slice()).unwrap_or(&[]) {
        if is_dict(cutter) && truthy(get(cutter, "assembly_id")) {
            by_assembly.insert(py_str(get(cutter, "assembly_id")), cutter);
        }
    }
    let mut tools: Vec<Value> = Vec::new();
    for operation in as_list(get(program, "operations")) {
        if get(operation, "status").as_str() != Some("ready") {
            continue;
        }
        for assembly in as_list(get(operation, "assemblies")) {
            if let Some(tool) = by_assembly.get(&py_str(assembly)) {
                tools.push((*tool).clone());
            }
        }
    }
    let mut lines: IndexMap<String, Value> = IndexMap::new();
    let rows = as_list(get(&context, "holder_rows")).to_vec();
    for condition in unheld(Some(&holding), &tools)?.values() {
        let shank = match _number(get(condition, "shank_mm")).filter(|v| *v != 0.0) {
            Some(s) => s,
            None => continue,
        };
        let interface = if truthy(get(condition, "interface")) { py_str(get(condition, "interface")) } else { "BT40".to_string() };
        for line in holder_purchase(&rows, shank, &interface, Some(condition))? {
            let entry = lines.entry(py_str(get(&line, "catalogue_id"))).or_insert_with(|| {
                let mut next = as_dict(&line).cloned().unwrap_or_default();
                next.insert("quantity".into(), json!(0));
                Value::Object(next)
            });
            let quantity = get(entry, "quantity").as_i64().unwrap_or(0) + 1;
            if let Value::Object(map) = entry {
                map.insert("quantity".into(), json!(quantity));
            }
        }
    }
    Ok(lines.into_values().collect())
}
