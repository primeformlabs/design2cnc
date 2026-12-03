//! 1:1 Rust port of `backend/app/services/milling_magazine_plan.py` (392 lines, 10 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! w4 notes: the async functions (`check_job_assemblies`, `_free_inserts`, `record_job_assemblies`) stay Python.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_holding_solids::w4::*;
use crate::shared::prelude::*;

pub const NUMBER_FIELDS: [&str; 3] = ["tool_number", "length_offset_number", "diameter_offset_number"];
// The values of a tool that the job builds: its components and the cutter values of its assembly record.
pub const BUILD_FIELDS: [&str; 15] = [
    "cutter_id",
    "holder_id",
    "coupling_id",
    "stud_id",
    "tool_type",
    "diameter_mm",
    "flutes",
    "shank_diameter_mm",
    "length_of_cut_mm",
    "overall_length_mm",
    "stickout_mm",
    "reach_mm",
    "point_angle_deg",
    "from_assemblies",
    "component_donors",
];

fn s(text: &str) -> Value {
    Value::String(text.to_string())
}

fn empty() -> Value {
    Value::Object(JsonMap::new())
}

/// `tool_catalog.plain_tool_name(name)`.
fn plain_tool_name_call(name: &Value) -> String {
    crate::tool_catalog::plain_tool_name(name)
}

// py: backend/app/services/milling_magazine_plan.py::_number @ 59ffeca82def
pub fn _number(value: &Value) -> Option<f64> {
    let number = py_float(value).ok()?;
    if number > 0.0 {
        Some(number)
    } else {
        None
    }
}

fn contains_v(items: &[Value], x: &Value) -> bool {
    items.iter().any(|i| py_eq(i, x))
}

// py: backend/app/services/milling_magazine_plan.py::plan_magazine @ 6d30b5d08fe1
/// ``mounts``, ``job_tools``, ``elsewhere``, ``names``: dict values (Null is None); ``changer``: the Python value (the
/// default is ``Some("umbrella")``).
pub fn plan_magazine(used: &[Value], mounts: &Value, capacity: Option<i64>, job_tools: &Value, elsewhere: &Value, names: &Value,
                     changer: Option<&str>) -> ScResult<Value> {
    let e = empty();
    let job_tools = or(job_tools, &e);
    let elsewhere = or(elsewhere, &e);
    let names = or(names, &e);
    let mounts_m = as_dict(mounts).cloned().unwrap_or_default();
    let used: Vec<String> = fromkeys(used.iter().filter(|item| truthy(item)).map(py_str));
    let Some(capacity) = capacity.filter(|c| *c != 0) else {
        return Ok(json!({"tools": [], "unload": [], "conditions": ["tool_magazine:capacity_not_recorded"]}));
    };
    if !matches!(changer, Some("arm") | Some("umbrella")) {
        return Ok(json!({"tools": [], "unload": [], "conditions": ["tool_magazine:tool_changer_not_recorded"]}));
    }
    let changer = changer.unwrap();
    let random_pockets = changer == "arm";
    if used.len() as i64 > capacity {
        return Ok(json!({"tools": [], "unload": [],
                         "conditions": [format!("tool_magazine:capacity:{} tools, {capacity} pockets", used.len())]}));
    }
    let mut occupant: IndexMap<i64, String> = IndexMap::new();
    for (assembly, row) in &mounts_m {
        if truthy(get(row, "pocket")) {
            occupant.insert(py_int_of(idx(row, "pocket")?)?, assembly.clone());
        }
    }
    let mut unload: Vec<Value> = vec![];
    let mut tools: Vec<Value> = vec![];
    let new: Vec<&String> = used.iter().filter(|assembly| !mounts_m.contains_key(*assembly)).collect();
    let mut donors: Vec<String> = vec![];
    if let Some(m) = as_dict(job_tools) {
        for plan in m.values() {
            for donor in as_list(get(plan, "from_assemblies")) {
                donors.push(py_str(donor));
            }
        }
    }
    let mut sorted_occupant: Vec<(i64, String)> = occupant.iter().map(|(p, a)| (*p, a.clone())).collect();
    sorted_occupant.sort_by_key(|(p, _)| *p);
    for (pocket, assembly) in &sorted_occupant {
        if donors.contains(assembly) && !used.contains(assembly) {
            unload.push(obj(vec![
                ("assembly_id", s(assembly)),
                ("name", get(names, assembly).clone()),
                ("pocket", json!(pocket)),
                ("taken_apart", json!(true)),
            ]));
        }
    }
    let gone: Vec<i64> = unload.iter().filter_map(|item| item["pocket"].as_i64()).collect();
    let mut free: Vec<i64> = (1..=capacity).filter(|pocket| !occupant.contains_key(pocket) || gone.contains(pocket)).collect();
    free.sort();
    let mut spare: Vec<i64> = occupant
        .iter()
        .filter(|(pocket, assembly)| !used.contains(assembly) && **pocket <= capacity && !gone.contains(pocket))
        .map(|(pocket, _)| *pocket)
        .collect();
    spare.sort();
    let mut pockets: IndexMap<String, Option<i64>> = IndexMap::new();
    for assembly in &new {
        if random_pockets && !free.is_empty() {
            free.remove(0);
            pockets.insert((*assembly).clone(), None);
        } else if !free.is_empty() {
            pockets.insert((*assembly).clone(), Some(free.remove(0)));
        } else if !spare.is_empty() {
            let pocket = spare.remove(0);
            pockets.insert((*assembly).clone(), if random_pockets { None } else { Some(pocket) });
            let who = occupant[&pocket].clone();
            unload.push(obj(vec![("assembly_id", s(&who)), ("name", get(names, &who).clone()), ("pocket", json!(pocket))]));
        } else {
            return Ok(json!({"tools": [], "unload": [], "conditions": [format!("tool_magazine:no_free_pocket:{assembly}")]}));
        }
    }
    let unloaded: Vec<String> = unload.iter().map(|item| py_str(&item["assembly_id"])).collect();
    let remaining: Vec<(&String, &Value)> = mounts_m.iter().filter(|(assembly, _)| !unloaded.contains(assembly)).collect();
    let mut taken: Vec<Vec<Value>> = vec![];
    for field in NUMBER_FIELDS {
        let mut values: Vec<Value> = vec![];
        for (_, row) in &remaining {
            let v = get(row, field);
            if truthy(v) && !contains_v(&values, v) {
                values.push(v.clone());
            }
        }
        taken.push(values);
    }
    for assembly in &used {
        let plan = or(get(job_tools, assembly), &e);
        let name = or(get(names, assembly), get(plan, "name")).clone();
        let entry = obj(vec![
            ("assembly_id", s(assembly)),
            ("name", name),
            ("kind", or(get(plan, "kind"), &s("kept")).clone()),
            ("tool_type", get(plan, "tool_type").clone()),
            ("diameter_mm", get(plan, "diameter_mm").clone()),
        ]);
        if let Some(row) = mounts_m.get(assembly) {
            let mut pairs = vec![
                ("action", s("keep")),
                ("pocket", if random_pockets { Value::Null } else { json!(py_int_of(idx(row, "pocket")?)?) }),
            ];
            for field in NUMBER_FIELDS {
                pairs.push((field, get(row, field).clone()));
            }
            pairs.push(("measured_length_mm", get(row, "measured_length_mm").clone()));
            tools.push(merge(&[&entry, &obj(pairs)]));
            continue;
        }
        let pocket = pockets[assembly];
        let mut numbers = vec![];
        for (index, field) in NUMBER_FIELDS.iter().enumerate() {
            let number = match pocket {
                Some(p) if !contains_v(&taken[index], &json!(p)) => p,
                _ => (1..10000).find(|n| !contains_v(&taken[index], &json!(n))).ok_or_else(|| ScError::runtime_error("StopIteration"))?,
            };
            taken[index].push(json!(number));
            numbers.push((*field, json!(number)));
        }
        let kind = get(plan, "kind");
        let build = py_eq(kind, &s("built")) || py_eq(kind, &s("rebuilt"));
        let mut pairs = vec![("action", s(if build { "build_and_load" } else { "load" })), ("pocket", pocket.map(|p| json!(p)).unwrap_or(Value::Null))];
        pairs.extend(numbers);
        pairs.push(("measured_length_mm", Value::Null));
        if let Some(found) = as_dict(elsewhere).and_then(|m| m.get(assembly.as_str())) {
            pairs.push(("from_machine", found.clone()));
        }
        if build {
            pairs.push(("build", obj(BUILD_FIELDS.iter().map(|key| (*key, get(plan, key).clone())).collect())));
        }
        tools.push(merge(&[&entry, &obj(pairs)]));
    }
    Ok(obj(vec![
        ("tools", Value::Array(tools)),
        ("unload", Value::Array(unload)),
        ("conditions", json!([])),
        ("tool_changer", s(changer)),
        ("capacity", json!(capacity)),
    ]))
}

// py: backend/app/services/milling_magazine_plan.py::planned_mounts @ d397ecbcdfc3
/// ``plan``: Null is None.
pub fn planned_mounts(plan: &Value) -> ScResult<Value> {
    let e = empty();
    let mut m = JsonMap::new();
    for tool in as_list(get(or(plan, &e), "tools")) {
        let mut pairs = vec![("pocket", idx(tool, "pocket")?.clone())];
        for field in NUMBER_FIELDS {
            pairs.push((field, idx(tool, field)?.clone()));
        }
        m.insert(py_str(idx(tool, "assembly_id")?), obj(pairs));
    }
    Ok(Value::Object(m))
}

// py: backend/app/services/milling_magazine_plan.py::_plain @ 6f4ce763e4b8
pub fn _plain(value: &Value) -> String {
    let text = py_str(or(value, &s(""))).replace('_', " ");
    let text = sc_py::py_strip(&text, None).to_string();
    let mut chars = text.chars();
    match chars.next() {
        Some(first) => format!("{}{}", first.to_uppercase(), chars.as_str()),
        None => String::new(),
    }
}

// py: backend/app/services/milling_magazine_plan.py::tool_label @ 5525ee565428
pub fn tool_label(tool: &Value) -> ScResult<String> {
    let name = plain_tool_name_call(get(tool, "name"));
    if !name.is_empty() && !py_eq(&s(&name), get(tool, "assembly_id")) {
        return Ok(name);
    }
    let plain = _plain(get(tool, "tool_type"));
    let kind = if plain.is_empty() { "Tool".to_string() } else { plain };
    if let Some(diameter) = _number(get(tool, "diameter_mm")) {
        return Ok(format!("{kind} Ø{} mm", gf(diameter)));
    }
    if truthy(get(tool, "tool_number")) {
        return Ok(format!("{kind} T{}", py_str(&tool["tool_number"])));
    }
    if truthy(get(tool, "pocket")) {
        return Ok(format!("the tool in pocket {}", py_str(&tool["pocket"])));
    }
    Ok(if kind == "Tool" { "the tool".to_string() } else { kind })
}

// py: backend/app/services/milling_magazine_plan.py::build_parts @ 827e1f1a61ff
/// ``items``: ``{kind: {item_id: item}}``; ``pockets``: ``{assembly_id: pocket}``.
pub fn build_parts(build: &Value, items: &Value, pockets: &Value) -> ScResult<Vec<Value>> {
    let e = empty();
    let donors = or(get(build, "component_donors"), &e);
    let mut found = vec![];
    for (role, key, field, donor) in [
        ("cutter", "cutters", "cutter_id", None),
        ("coupling", "couplings", "coupling_id", Some("coupling")),
        ("holder", "holders", "holder_id", Some("holder")),
        ("pull_stud", "studs", "stud_id", Some("stud")),
    ] {
        let item_id = get(build, field);
        if !truthy(item_id) {
            continue;
        }
        let item = or(get(idx(items, key)?, &py_str(item_id)), &e);
        let text = plain_tool_name_call(get(item, "name"));
        let source = match donor {
            Some(d) => get(donors, d).clone(),
            None => Value::Null,
        };
        let from_pocket = if truthy(&source) { get(pockets, &py_str(&source)).clone() } else { Value::Null };
        let role_name = if role == "coupling" && py_eq(get(item, "category"), &s("collet")) { "collet" } else { role };
        let name = if !text.is_empty() && !py_eq(&s(&text), item_id) { s(&text) } else { s(&role.replace('_', " ")) };
        found.push(obj(vec![
            ("role", s(role_name)),
            ("item_id", item_id.clone()),
            ("name", name),
            ("from_assembly_id", source),
            ("from_pocket", from_pocket),
        ]));
    }
    Ok(found)
}

// py: backend/app/services/milling_magazine_plan.py::load_list @ cc104f05ef19
/// ``store``: Null is None.
pub fn load_list(plan: &Value, store: &Value) -> ScResult<Vec<Value>> {
    let e = empty();
    let mut items = JsonMap::new();
    for key in ["holders", "couplings", "studs", "cutters"] {
        let mut m = JsonMap::new();
        for item in as_list(get(or(store, &e), key)) {
            m.insert(py_str(idx(item, "id")?), item.clone());
        }
        items.insert(key.to_string(), Value::Object(m));
    }
    let items = Value::Object(items);
    let singular = |kind: &str| match kind {
        "holders" => "holder",
        "couplings" => "collet",
        "studs" => "pull stud",
        _ => "cutter",
    };
    let name = |kind: &str, item_id: &Value| -> String {
        let item = or(get(&items[kind], &py_str(item_id)), &e);
        let text = plain_tool_name_call(get(item, "name"));
        if !text.is_empty() && !py_eq(&s(&text), item_id) {
            text
        } else {
            format!("the {}", singular(kind))
        }
    };
    let mut labels: IndexMap<String, String> = IndexMap::new();
    let mut pockets = JsonMap::new();
    for item in as_list(get(plan, "unload")) {
        labels.insert(py_str(idx(item, "assembly_id")?), tool_label(item)?);
    }
    for item in as_list(get(plan, "unload")) {
        pockets.insert(py_str(idx(item, "assembly_id")?), get(item, "pocket").clone());
    }
    let pockets = Value::Object(pockets);
    for tool in as_list(get(plan, "tools")) {
        labels.insert(py_str(idx(tool, "assembly_id")?), tool_label(tool)?);
    }
    let mut steps = vec![];
    for item in as_list(get(plan, "unload")) {
        let assembly = py_str(idx(item, "assembly_id")?);
        let label = labels.get(&assembly).cloned().ok_or_else(|| ScError::key_error(format!("'{assembly}'")))?;
        let pocket = py_str(idx(item, "pocket")?);
        let mut text = if label != format!("the tool in pocket {pocket}") {
            format!("Take {label} out of pocket {pocket}.")
        } else {
            format!("Take the tool out of pocket {pocket}.")
        };
        if truthy(get(item, "taken_apart")) {
            text.push_str(" Take it apart: a new tool uses its components.");
        }
        steps.push(obj(vec![
            ("action", s("unload")),
            ("assembly_id", item["assembly_id"].clone()),
            ("name", s(&label)),
            ("pocket", item["pocket"].clone()),
            ("text", s(&text)),
        ]));
    }
    for tool in as_list(get(plan, "tools")) {
        let assembly = py_str(idx(tool, "assembly_id")?);
        let label = labels[&assembly].clone();
        let numbers = format!(
            "T{} H{} D{}",
            py_str(idx(tool, "tool_number")?),
            py_str(idx(tool, "length_offset_number")?),
            py_str(idx(tool, "diameter_offset_number")?)
        );
        let action = idx(tool, "action")?;
        if py_eq(action, &s("keep")) {
            continue;
        }
        if py_eq(action, &s("build_and_load")) {
            let build = idx(tool, "build")?;
            let mut parts = vec![name("cutters", idx(build, "cutter_id")?), name("holders", idx(build, "holder_id")?)];
            if truthy(get(build, "coupling_id")) {
                parts.insert(1, name("couplings", &build["coupling_id"]));
            }
            parts.push(name("studs", idx(build, "stud_id")?));
            let donors: Vec<String> = as_list(get(build, "from_assemblies"))
                .iter()
                .map(|donor| labels.get(&py_str(donor)).filter(|l| !l.is_empty()).cloned().unwrap_or_else(|| "the tool that has them".to_string()))
                .collect();
            let source = if !donors.is_empty() { format!(" Take them from {} first.", fromkeys(donors).join(", ")) } else { String::new() };
            steps.push(obj(vec![
                ("action", s("build")),
                ("assembly_id", tool["assembly_id"].clone()),
                ("name", s(&label)),
                ("components", vstrs(&parts)),
                ("projection_mm", get(build, "stickout_mm").clone()),
                ("from_assemblies", Value::Array(as_list(get(build, "from_assemblies")).to_vec())),
                ("parts", Value::Array(build_parts(build, &items, &pockets)?)),
                ("text", s(&format!("Build {label}: {}, projection {} mm.{source}", parts.join(" + "), py_str(get(build, "stickout_mm"))))),
            ]));
        }
        let moved = get(tool, "from_machine");
        let where_ = if truthy(moved) {
            format!(" Take it out of {} pocket {} first.", py_str(get(moved, "machine")), py_str(get(moved, "pocket")))
        } else {
            String::new()
        };
        let pocket = idx(tool, "pocket")?;
        let place = if !pocket.is_null() {
            format!("Load it in pocket {} as {numbers}.", py_str(pocket))
        } else {
            format!("Load it in a free pocket and enter it in the controller's pocket table as {numbers}.")
        };
        let mut pairs = vec![("action", s("load")), ("assembly_id", tool["assembly_id"].clone()), ("name", s(&label)), ("pocket", pocket.clone())];
        for field in NUMBER_FIELDS {
            pairs.push((field, idx(tool, field)?.clone()));
        }
        pairs.push(("text", s(&format!("Measure the length of {label}. {place}{where_}"))));
        steps.push(obj(pairs));
    }
    Ok(steps)
}

// py: backend/app/services/milling_magazine_plan.py::magazine_conflicts @ c2cf90807888
/// ``plan``: Null is None.
pub fn magazine_conflicts(plan: &Value, mounts: &Value) -> ScResult<Vec<String>> {
    if !truthy(plan) || !truthy(get(plan, "tools")) {
        return Ok(vec![]);
    }
    let changed = || Ok(vec!["tool_magazine:changed".to_string()]);
    let mut planned: IndexMap<String, &Value> = IndexMap::new();
    for tool in as_list(&plan["tools"]) {
        planned.insert(py_str(idx(tool, "assembly_id")?), tool);
    }
    let mut unloaded: Vec<String> = vec![];
    for item in as_list(get(plan, "unload")) {
        unloaded.push(py_str(idx(item, "assembly_id")?));
    }
    let mounts_m = as_dict(mounts).cloned().unwrap_or_default();
    let mut by_pocket: IndexMap<i64, String> = IndexMap::new();
    for (assembly, row) in &mounts_m {
        if truthy(get(row, "pocket")) {
            by_pocket.insert(py_int_of(idx(row, "pocket")?)?, assembly.clone());
        }
    }
    let zero = json!(0);
    for (assembly, tool) in &planned {
        let tool_pocket = idx(tool, "pocket")?;
        if let Some(row) = mounts_m.get(assembly) {
            if !row.is_null() {
                let pocket_differs = !tool_pocket.is_null() && !py_eq(&json!(py_int_of(or(get(row, "pocket"), &zero))?), tool_pocket);
                let mut numbers_differ = false;
                if !pocket_differs {
                    for field in NUMBER_FIELDS {
                        if !py_eq(get(row, field), idx(tool, field)?) {
                            numbers_differ = true;
                            break;
                        }
                    }
                }
                if pocket_differs || numbers_differ {
                    return changed();
                }
                continue;
            }
        }
        let occupant = if !tool_pocket.is_null() {
            match tool_pocket {
                Value::Number(_) | Value::Bool(_) => py_int_of(tool_pocket).ok().filter(|p| py_eq(&json!(p), tool_pocket)).and_then(|p| by_pocket.get(&p)),
                _ => None,
            }
        } else {
            None
        };
        if let Some(occupant) = occupant {
            if !unloaded.contains(occupant) {
                return changed();
            }
        }
    }
    let others: Vec<&Value> = mounts_m.iter().filter(|(assembly, _)| !planned.contains_key(*assembly) && !unloaded.contains(assembly)).map(|(_, row)| row).collect();
    if truthy(get(plan, "capacity")) && (others.len() + planned.len()) as i64 > py_int_of(&plan["capacity"])? {
        return changed();
    }
    for field in NUMBER_FIELDS {
        let used: Vec<Value> = others.iter().map(|row| get(row, field)).filter(|v| truthy(v)).cloned().collect();
        for tool in planned.values() {
            if contains_v(&used, idx(tool, field)?) {
                return changed();
            }
        }
    }
    Ok(vec![])
}

// py: backend/app/services/milling_magazine_plan.py::tool_length @ ff01ba0686a7
/// The length of a tool assembly from the spindle nose: measured, else the holder length plus the projection.
pub fn tool_length(tool: &Value) -> Option<f64> {
    let mut length = _number(get(tool, "measured_length_mm"));
    if length.is_none() {
        if let (Some(holder), Some(stickout)) = (_number(get(tool, "holder_length_mm")), _number(get(tool, "stickout_mm"))) {
            length = Some(holder + stickout);
        }
    }
    length
}

// py: backend/app/services/milling_magazine_plan.py::reach_check @ 5e6d2b3f6cbd
/// ``depths``: ``{assembly: depth}`` in order; ``tools``: dict; ``limits``: Null is None.
pub fn reach_check(depths: &IndexMap<String, f64>, tools: &Value, z_travel: Option<f64>, limits: &Value) -> ScResult<Value> {
    let e = empty();
    let limits = or(limits, &e);
    let (max_length, max_diameter) = (_number(get(limits, "max_tool_length_mm")), _number(get(limits, "max_tool_diameter_mm")));
    let (mut short, mut long_tools, mut unknown): (Vec<String>, Vec<String>, Vec<String>) = (vec![], vec![], vec![]);
    let z_travel = z_travel.filter(|z| *z != 0.0);
    for (assembly, depth) in depths {
        let tool = or(get(tools, assembly), &e);
        let mut reach = _number(get(tool, "reach_mm"));
        if reach.is_none() {
            let values: Vec<f64> = ["flute_length_mm", "stickout_mm"].iter().filter_map(|key| _number(get(tool, key))).collect();
            reach = values.iter().copied().fold(None, |acc: Option<f64>, v| Some(match acc {
                None => v,
                Some(a) => if v < a { v } else { a },
            }));
        }
        match reach {
            None => unknown.push(assembly.clone()),
            Some(reach) => {
                if *depth > reach + 0.01 {
                    short.push(format!("{assembly}: depth {} mm > reach {} mm", gf(*depth), gf(reach)));
                }
            }
        }
        let length = tool_length(tool);
        if let (Some(z), Some(l)) = (z_travel, length) {
            if l > z {
                long_tools.push(format!("{assembly}: length {} mm > Z travel {} mm", gf(l), gf(z)));
            }
        }
        if let (Some(m), Some(l)) = (max_length, length) {
            if l > m {
                long_tools.push(format!("{assembly}: length {} mm > tool changer maximum {} mm", gf(l), gf(m)));
            }
        }
        let diameter = _number(get(tool, "diameter_mm"));
        if let (Some(m), Some(d)) = (max_diameter, diameter) {
            if d > m {
                long_tools.push(format!("{assembly}: diameter {} mm > tool changer maximum {} mm", gf(d), gf(m)));
            }
        }
    }
    if !short.is_empty() || !long_tools.is_empty() {
        let first = short.iter().chain(long_tools.iter()).next().unwrap().clone();
        return Ok(obj(vec![("result", s("fail")), ("reason", s(&first)), ("short", vstrs(&short)), ("too_long", vstrs(&long_tools))]));
    }
    if !unknown.is_empty() {
        return Ok(obj(vec![("result", s("not_checked")), ("reason", s(&format!("No reach is recorded for {}.", unknown.join(", "))))]));
    }
    let mut d = JsonMap::new();
    for (assembly, depth) in depths {
        d.insert(assembly.clone(), vf(*depth));
    }
    Ok(obj(vec![("result", s("pass")), ("depths_mm", Value::Object(d))]))
}
