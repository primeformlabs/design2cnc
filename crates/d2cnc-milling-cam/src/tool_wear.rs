//! 1:1 Rust port of `backend/app/services/tool_wear.py` (460 lines, 7 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;

/// The piece price and the cutting edges of the tools, by owned item, tool type and catalogue row.
#[derive(Clone, Debug, Default)]
pub struct ToolPrices {
    pub items: IndexMap<String, Value>,
    pub types: IndexMap<String, Value>,
    pub catalogue: IndexMap<String, Value>,
    pub _by_code: IndexMap<String, String>,
}

impl ToolPrices {
    // py: backend/app/services/tool_wear.py::ToolPrices.__init__ @ 2dd08709c7df
    /// `items`, `types`, `catalogue`: dicts of dicts (Python `Mapping`); None is empty.
    pub fn __init__(items: Option<&Value>, types: Option<&Value>, catalogue: Option<&Value>) -> Self {
        let copy = |m: Option<&Value>| -> IndexMap<String, Value> {
            as_dict(m.unwrap_or(&NONE)).map(|d| d.iter().map(|(k, v)| (k.clone(), v.clone())).collect()).unwrap_or_default()
        };
        let mut prices = ToolPrices { items: copy(items), types: copy(types), catalogue: copy(catalogue), _by_code: IndexMap::new() };
        for (key, row) in &prices.catalogue {
            for code in as_list(or(get(row, "codes"), &NONE)) {
                prices._by_code.entry(_code(code)).or_insert_with(|| key.clone());
            }
        }
        prices
    }

    // py: backend/app/services/tool_wear.py::ToolPrices.resolve @ 159a57b7b480
    /// {"price", "source", "edges", "catalogue_id"} of one tool of a plan.
    pub fn resolve(&self, reference: &Value) -> Value {
        let empty = Value::Object(Dict::new());
        let item_key = crate::milling_cutting_data::text_or_empty(get(reference, "item_id"));
        let item = self.items.get(&item_key).filter(|v| truthy(v)).unwrap_or(&empty);
        let type_id = crate::milling_cutting_data::text_or_empty(or(get(reference, "type_id"), get(item, "type_id")));
        let tool_type = self.types.get(&type_id).filter(|v| truthy(v)).unwrap_or(&empty);
        let mut catalogue_id = or(get(item, "catalogue_id"), get(reference, "catalogue_id")).clone();
        let mut row = self.catalogue.get(&crate::milling_cutting_data::text_or_empty(&catalogue_id));
        if row.is_none() {
            for code in as_list(or(get(reference, "codes"), &NONE)) {
                let c = _code(code);
                if !c.is_empty() {
                    if let Some(found) = self._by_code.get(&c).filter(|f| !f.is_empty()) {
                        catalogue_id = json!(found);
                        row = self.catalogue.get(found);
                        break;
                    }
                }
            }
        }
        let row_v = row.filter(|r| truthy(r)).unwrap_or(&empty);
        let engine = if is_dict(get(reference, "engine")) { get(reference, "engine") } else { &empty };
        let mut engine_price = _positive(get(engine, "price_inr"));
        if let Some(p) = engine_price {
            engine_price = Some(p / _positive(get(engine, "pack_qty")).unwrap_or(1.0));
        }
        let edges = _positive(get(item, "edges"))
            .or_else(|| _positive(get(tool_type, "edges")))
            .or_else(|| _positive(get(row_v, "edges")))
            .or_else(|| _edges(engine));
        let edges_v = edges.map(num_f).unwrap_or(Value::Null);
        for (price, source) in [
            (_positive(get(item, "price")), "owned_item"),
            (_positive(get(tool_type, "price")), "owned_tool_type"),
            (_positive(get(row_v, "price")), "catalogue"),
            (engine_price, "engine"),
        ] {
            if let Some(price) = price {
                return json!({"price": num_f(price), "source": source, "edges": edges_v,
                              "catalogue_id": if source == "catalogue" { catalogue_id } else { Value::Null }});
            }
        }
        json!({"price": null, "source": null, "edges": edges_v, "catalogue_id": null})
    }
}

// py: backend/app/services/tool_wear.py::_code @ 2bbed8b3d37d
pub fn _code(value: &Value) -> String {
    let text = crate::milling_cutting_data::text_or_empty(value);
    sc_py::py_upper(&text).chars().filter(|c| c.is_alphanumeric()).collect()
}

// py: backend/app/services/tool_wear.py::_edges @ a9d61c4b110e
pub fn _edges(specs: &Value) -> Option<f64> {
    if !is_dict(specs) {
        return None;
    }
    _positive(get(specs, "cutting_edges")).or_else(|| _positive(get(specs, "edges")))
}

// py: backend/app/services/tool_wear.py::_number @ cefcfbe00691
pub fn _number(value: &Value) -> Option<f64> {
    if value.is_null() || value.is_boolean() {
        return None;
    }
    py_float(value).ok().filter(|v| v.is_finite())
}

// py: backend/app/services/tool_wear.py::_positive @ 6e35e855c48f
pub fn _positive(value: &Value) -> Option<f64> {
    _number(value).filter(|v| *v > 0.0)
}

/// `cost_inputs.TOOL_LIFE_GROUPS`.
pub const TOOL_LIFE_GROUPS: &[&str] = &["P", "M", "K", "N", "S", "H"];

/// `lathe_cam_runs.ISO_GROUPS.get(token)` (that module is not in the crate; the table is copied here).
pub fn iso_groups(token: &str) -> Option<&'static str> {
    const PLASTICS: &[&str] = &[
        "abs", "bakelite", "nylon", "pe", "peek", "pet", "petg", "pla", "pmma", "polycarbonate", "pc", "pom", "pp",
        "pps", "ptfe", "pvc", "acetal", "acrylic", "hdpe", "uhmw",
    ];
    Some(match token {
        "steel" | "gi" | "tool_steel" => "P",
        "stainless" => "M",
        "cast_iron" => "K",
        "aluminum" | "aluminium" | "brass" | "copper" | "magnesium" => "N",
        "titanium" | "nickel" | "superalloy" => "S",
        "hardened_steel" => "H",
        t if PLASTICS.contains(&t) => "O",
        _ => return None,
    })
}

// py: backend/app/services/tool_wear.py::iso_group @ dfadf84c04a1
/// The ISO material group (P, M, K, N, S, H) of the part: the CAM's own group, else the material family.
pub fn iso_group(cfg: &Value, figures: Option<&Value>) -> Option<String> {
    let figures = figures.unwrap_or(&NONE);
    let cycle = get(figures, "cycle_time");
    let sanity = if is_dict(cycle) { get(cycle, "sanity_check") } else { &NONE };
    let mut group: Option<String> = if is_dict(sanity) { get_str(sanity, "iso_group").map(str::to_string) } else { None };
    if !group.as_deref().map_or(false, |g| TOOL_LIFE_GROUPS.contains(&g)) {
        group = iso_groups(&crate::setup_catalog::material_token(get(cfg, "material_family"))).map(str::to_string);
    }
    group.filter(|g| TOOL_LIFE_GROUPS.contains(&g.as_str()))
}

// py: backend/app/services/tool_wear.py::lathe_kind
fn lathe_kind(operations: &[String], has_insert: bool, tool_key: &str) -> Option<&'static str> {
    if !has_insert && tool_key.to_ascii_lowercase().contains("spot") {
        return Some("spot_drill");
    }
    for operation in operations {
        let kind = operation.to_ascii_lowercase();
        let starts = |prefixes: &[&str]| prefixes.iter().any(|&prefix| kind.starts_with(prefix));
        if starts(&["center_drill", "centre_drill"]) { return Some("centre_drill"); }
        if starts(&["spot"]) { return Some("spot_drill"); }
        if starts(&["groove", "part"]) { return Some("grooving_insert"); }
        if starts(&["thread"]) { return Some("threading_insert"); }
        if starts(&["knurl"]) { return Some("knurling_tool"); }
        if starts(&["ream"]) { return Some("reamer"); }
        if starts(&["tap"]) { return Some("tap"); }
        if starts(&["drill", "peck"]) {
            return Some(if has_insert { "drill_insert" } else { "twist_drill" });
        }
        if starts(&["od_", "id_", "face", "bore", "turn", "profile", "chamfer", "contour"]) {
            return has_insert.then_some("turning_insert");
        }
    }
    None
}

/// Both the tool price loader and the wear calculator require named operation times.
pub fn has_lathe_tool_times(figures: &Value) -> bool {
    _positive(&figures["cycle_time"]["cutting_s"]).is_some()
        && as_list(&figures["operations"])
            .iter().any(|op| _positive(&op["cycle_time_s"]).is_some())
}

// py: backend/app/services/tool_wear.py::lathe_tools and wear_plan
/// Apply the purchase price and edge life to the tools of the selected lathe program.
pub fn lathe_wear_cost(
    cfg: &Value,
    figures: &Value,
    prices: &ToolPrices,
    life: &d2cnc_milling_math::DerivedToolLife,
    fallback_rate: f64,
) -> Option<Value> {
    let cutting = _positive(&figures["cycle_time"]["cutting_s"])?;
    let times: Vec<_> = as_list(&figures["operations"]).iter().filter(|op| op.is_object())
        .map(|op| (op, _positive(&op["cycle_time_s"]).unwrap_or_default())).collect();
    let total: f64 = times.iter().map(|(_, seconds)| seconds).sum();
    if total <= 0.0 { return None; }
    let text = |value: &Value| crate::milling_cutting_data::text_or_empty(value);
    let defined: IndexMap<_, _> = as_list(&figures["tools"]).iter().filter(|tool| truthy(&tool["tool_key"]))
        .map(|tool| (text(&tool["tool_key"]), tool)).collect();
    let procurement: IndexMap<_, _> = as_list(&figures["tools_to_procure"]).iter()
        .map(|item| (text(or(&item["tool"], &item["tool_key"])), item))
        .filter(|(key, _)| !key.is_empty()).collect();
    let mut minutes_by_tool: IndexMap<String, (f64, Vec<String>)> = IndexMap::new();
    let mut untooled_minutes = 0.0;
    for (operation, seconds) in times {
        let minutes = cutting * seconds / total / 60.0;
        let key = text(&operation["tool_key"]);
        if key.is_empty() {
            untooled_minutes += minutes;
        } else {
            let (duration, kinds) = minutes_by_tool.entry(key).or_default();
            *duration += minutes;
            kinds.push(text(&operation["kind"]));
        }
    }
    let tools: Vec<_> = minutes_by_tool.into_iter().map(|(key, (minutes, kinds))| {
        let tool = defined.get(&key).copied().unwrap_or(&NONE);
        let spec = procurement.get(&key).map_or(&NONE, |item| &item["spec"]);
        let insert = or(&tool["insert_iso"], &spec["insert_code"]);
        let has_insert = truthy(&tool["insert_item_id"]) || truthy(&tool["insert_type_id"])
            || (truthy(insert) && !sc_py::py_upper(&text(insert)).starts_with("HSS"));
        let codes: Vec<_> = [insert, &spec["insert_code"], &spec["holder_sku"]]
            .into_iter().filter(|code| truthy(code)).collect();
        let engine: Dict = ["price_inr", "pack_qty", "cutting_edges"]
            .into_iter()
            .map(|field| (field.to_owned(), tool.get(field).unwrap_or(&spec[field]).clone()))
            .collect();
        let reference = json!({
            "item_id": or(&tool["insert_item_id"], &tool["tool_item_id"]),
            "type_id": or(&tool["insert_type_id"], &tool["tool_type_id"]),
            "catalogue_id": or(&tool["catalogue_id"], &spec["catalogue_id"]),
            "codes": codes,
            "engine": engine,
        });
        json!({"tool": text(or(insert, &json!(key))), "tool_key": key,
            "kind": lathe_kind(&kinds, has_insert, &key), "minutes": minutes, "price": prices.resolve(&reference)})
    }).collect();
    let inputs = json!({"tools": tools, "iso_group": iso_group(cfg, Some(figures)), "untooled_minutes": untooled_minutes});
    resolved_wear_cost(&inputs, life, fallback_rate, "lathe_cam")
}

// py: backend/app/services/tool_wear.py::milling_kind
fn milling_kind(tool: &Value) -> Option<&'static str> {
    Some(match tool.as_str()?.to_ascii_lowercase().as_str() {
        "flat_endmill" | "ball_endmill" | "bull_endmill" | "bull_nose" | "endmill" | "end_mill"
        | "chamfer_mill" | "roughing_end_mill" | "corner_rounding_mill" | "corner_round"
        | "corner_radius_end_mill" | "ball_end_mill" => "end_mill",
        "drill" | "drill_bit" => "twist_drill",
        "spot_drill" => "spot_drill",
        "center_drill" | "centre_drill" => "centre_drill",
        "face_mill" | "indexable_end_mill" | "high_feed_mill" => "milling_insert",
        "reamer" => "reamer",
        "tap" => "tap",
        "thread_mill" => "thread_mill",
        _ => return None,
    })
}

// py: backend/app/services/tool_wear.py::program_tools
/// Named tools from a complete program, with the current purchased piece prices.
pub fn resolve_program_tools(
    program: &Value,
    cutters: &[Value],
    group: Option<&str>,
    prices: &ToolPrices,
) -> Option<Value> {
    if program["status"] != "complete" {
        return None;
    }
    let mut by_assembly = std::collections::HashMap::new();
    let mut by_id = std::collections::HashMap::new();
    let mut by_seat = std::collections::HashMap::new();
    for cutter in cutters {
        if let Some(id) = cutter["assembly_id"].as_str().filter(|id| !id.is_empty()) {
            by_assembly.insert(id, cutter);
        }
        if let Some(id) = cutter["id"].as_str().filter(|id| !id.is_empty()) {
            by_id.insert(id, cutter);
        }
        if let Some(seat) = cutter["insert_seat"].as_str().filter(|seat| !seat.is_empty()) {
            if cutter["inserts"].is_object() {
                by_seat.insert(seat, &cutter["inserts"]);
            }
        }
    }
    let mut tools = Vec::new();
    for tool in as_list(&program["tools"]) {
        let Some(seconds) = _positive(&tool["cutting_seconds"]) else {
            continue;
        };
        let assembly = tool["assembly_id"].as_str().unwrap_or_default();
        let cutter = by_assembly
            .get(assembly)
            .or_else(|| tool["cutter_id"].as_str().and_then(|id| by_id.get(id)))
            .copied()
            .unwrap_or(&Value::Null);
        let cutter_kind = milling_kind(&cutter["category"]);
        let mut kind = milling_kind(&tool["tool_type"]).or(cutter_kind);
        if kind == Some("end_mill")
            && (cutter_kind == Some("milling_insert") || cutter["inserts"].is_object())
        {
            kind = Some("milling_insert");
        }
        let finishing = truthy(&tool["finishing"]) && kind == Some("end_mill");
        if finishing {
            kind = Some("end_mill_finishing");
        }
        let diameter = _positive(or(&tool["diameter_mm"], &cutter["diameter_mm"]));
        let label = if truthy(&tool["label"]) {
            py_str(&tool["label"])
        } else if let Some(diameter) = diameter {
            let name = match kind {
                Some("end_mill_finishing") => "end mill, finishing pass".into(),
                Some(kind) => kind.replace('_', " "),
                None => "tool".into(),
            };
            format!("Ø{diameter} {name}")
        } else {
            py_str(&tool["assembly_id"])
        };
        let mut edges_in_cut = 1.0;
        let reference = if kind == Some("milling_insert") {
            let mut inserts = cutter["inserts"].as_object();
            if inserts.is_none_or(|items| items.is_empty()) {
                let seat = cutter["insert_seat"]
                    .as_str()
                    .filter(|seat| !seat.is_empty())
                    .map(str::to_owned)
                    .or_else(|| crate::milling_roughing::_seat(cutter));
                inserts = seat
                    .as_deref()
                    .and_then(|seat| by_seat.get(seat))
                    .and_then(|inserts| inserts.as_object());
            }
            if let Some(insert) = group.and_then(|group| inserts?.get(group)).filter(|insert| insert.is_object()) {
                edges_in_cut = [&cutter["pockets"], &cutter["flutes"], &tool["pockets"], &tool["flutes"]]
                    .into_iter().find_map(_positive).unwrap_or(1.0);
                json!({"item_id": insert["item_id"], "type_id": insert["type_id"],
                    "catalogue_id": insert["catalogue_id"], "codes": insert["codes"],
                    "engine": {"price_inr": insert["price_inr"], "pack_qty": insert["pack_qty"],
                        "cutting_edges": insert["cutting_edges"]}})
            } else {
                Value::Null
            }
        } else {
            json!({"item_id": or(&cutter["id"], &tool["cutter_id"]),
                "catalogue_id": or(&cutter["catalogue_id"], &tool["catalogue_id"])})
        };
        tools.push(json!({
            "tool": label,
            "tool_key": format!("{}{}", py_str(&tool["assembly_id"]), if finishing { ":finishing" } else { "" }),
            "kind": kind, "minutes": seconds / 60.0, "edges_in_cut": edges_in_cut,
            "price": prices.resolve(&reference),
        }));
    }
    if tools.is_empty() {
        return None;
    }
    let untooled = _number(&program["untooled_cutting_seconds"]).unwrap_or_default() / 60.0;
    Some(json!({"tools": tools, "iso_group": group, "untooled_minutes": untooled}))
}

// py: backend/app/services/tool_wear.py::wear_plan (complete milling program)
/// Price the resolved cutters at current tool life. Use the machine rate for unknown wear inputs.
pub fn program_wear_cost(
    inputs: &Value,
    life: &d2cnc_milling_math::DerivedToolLife,
    fallback_rate: f64,
) -> Option<Value> {
    resolved_wear_cost(inputs, life, fallback_rate, "milling_program")
}

fn resolved_wear_cost(
    inputs: &Value,
    life: &d2cnc_milling_math::DerivedToolLife,
    fallback_rate: f64,
    basis: &str,
) -> Option<Value> {
    let tools = inputs["tools"].as_array()?;
    if tools.is_empty() && basis != "lathe_cam" { return None; }
    let group = inputs["iso_group"].as_str();
    let untooled = _number(&inputs["untooled_minutes"]).unwrap_or_default().max(0.0);
    let hourly = fallback_rate.max(0.0);
    let mut fallback = untooled;
    let mut cutting_minutes = untooled;
    let mut named = 0.0;
    let mut unnamed = 0.0;
    let mut lines = Vec::with_capacity(tools.len());
    for tool in tools {
        let minutes = _number(&tool["minutes"]).unwrap_or_default().max(0.0);
        let rounded_minutes = sc_py::py_round(minutes, 4);
        cutting_minutes += rounded_minutes;
        let kind = tool["kind"].as_str();
        let price = &tool["price"];
        let edge = kind.is_some_and(|kind| kind.ends_with("_insert"));
        let mut field = kind.zip(group).map(|(kind, group)| format!("{kind}:{group}"));
        let life_minutes = |field: Option<&str>| {
            life.minutes.get(field?).and_then(|minutes| _positive(&json!(minutes)))
        };
        let mut minutes_per_tool = life_minutes(field.as_deref());
        if minutes_per_tool.is_none() && kind == Some("end_mill_finishing") {
            field = group.map(|group| format!("end_mill:{group}"));
            minutes_per_tool = life_minutes(field.as_deref());
        }
        // Python uses the handbook tap life when the active book gives no value.
        let assumed_life = if minutes_per_tool.is_none() && kind == Some("tap") {
            group.and_then(|group| crate::milling_roughing::assumed_tool_life("tap", group))
        } else {
            None
        };
        minutes_per_tool = minutes_per_tool.or(assumed_life);
        let mut line = json!({
            "tool": tool["tool"], "tool_key": tool["tool_key"], "kind": tool["kind"],
            "minutes": rounded_minutes,
        });
        let status = if kind.is_none() {
            "no_tool_kind"
        } else if price["price"].is_null() {
            "no_tool_price"
        } else if edge && price["edges"].is_null() {
            "no_edge_count"
        } else if group.is_none() {
            "no_material_group"
        } else if minutes_per_tool.is_none() {
            "no_tool_life"
        } else {
            "priced"
        };
        if status == "priced" {
            let piece = _positive(&price["price"])?;
            let edge_price = if edge { piece / _positive(&price["edges"])? } else { piece };
            let pockets = _positive(&tool["edges_in_cut"]).unwrap_or(1.0);
            let per_minute = edge_price * pockets / minutes_per_tool?;
            let amount = sc_py::py_round(minutes * per_minute, 4);
            named += amount;
            line["amount"] = json!(amount);
            line["price_source"] = price["source"].clone();
            line["piece_price"] = json!(sc_py::py_round(piece, 4));
            line["edges"] = if edge { price["edges"].clone() } else { Value::Null };
            line["edge_price"] = json!(sc_py::py_round(edge_price, 4));
            if pockets != 1.0 {
                line["edges_in_cut"] = json!(pockets);
            }
            line["life_minutes"] = json!(minutes_per_tool);
            line["life_per"] = json!(if edge { "edge" } else { "tool" });
            line["life_typical"] = json!(field.is_some_and(|field| life.typical.contains(&field)));
            if assumed_life.is_some() {
                line["life_assumed"] = json!(true);
            }
            line["per_minute"] = json!(sc_py::py_round(per_minute, 6));
            if truthy(&price["catalogue_id"]) {
                line["catalogue_id"] = price["catalogue_id"].clone();
            }
        } else {
            fallback += minutes;
            let amount = sc_py::py_round(minutes * hourly / 60.0, 4);
            unnamed += amount;
            line["amount"] = json!(amount);
            line["per_minute"] = json!(sc_py::py_round(hourly / 60.0, 6));
            line["at_machine_rate"] = json!(true);
        }
        line["status"] = json!(status);
        lines.push(line);
    }
    let total = named + unnamed + untooled * hourly / 60.0;
    Some(json!({
        "version": "tool-wear/v1", "basis": basis, "iso_group": group,
        "tools": lines, "named_amount": sc_py::py_round(named, 4),
        "untooled_minutes": sc_py::py_round(untooled, 4),
        "machine_rate_minutes": sc_py::py_round(fallback, 4), "machine_rate_per_hour": hourly,
        "cutting_minutes": sc_py::py_round(cutting_minutes, 4), "per_part": sc_py::py_round(total, 4),
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use d2cnc_milling_math::DerivedToolLife;

    #[test]
    fn turning_wear_uses_the_insert_edge_and_the_untimed_tool_rate() {
        let figures = json!({"cycle_time": {"cutting_s": 120, "sanity_check": {"iso_group": "P"}},
            "operations": [
                {"kind": "od_rough", "tool_key": "T1", "cycle_time_s": 30},
                {"kind": "clear", "cycle_time_s": 90}
            ],
            "tools": [{"tool_key": "T1", "insert_item_id": "owned-T1", "insert_iso": "CNMG"}],
        });
        let prices = ToolPrices::__init__(Some(&json!({"owned-T1": {"price": 1200, "edges": 4}})), None, None);
        let life = DerivedToolLife {
            minutes: [("turning_insert:P".into(), 10.into())].into(), typical: vec![], saved: true,
        };
        let wear = lathe_wear_cost(&json!({"material_family": "steel"}), &figures, &prices, &life, 120.0).unwrap();
        assert_eq!(wear["basis"], "lathe_cam");
        assert_eq!(wear["tools"][0]["price_source"], "owned_item");
        assert_eq!(wear["tools"][0]["life_per"], "edge");
        assert_eq!(wear["tools"][0]["amount"], 15.0);
        assert_eq!(wear["untooled_minutes"], 1.5);
        assert_eq!(wear["per_part"], 18.0);
    }

    #[test]
    fn prices_the_named_tools_of_a_verified_milling_program() {
        let program = json!({"status": "complete", "tools": [
            {"assembly_id": "spot", "tool_type": "chamfer", "cutting_seconds": 2.827},
            {"assembly_id": "twist", "tool_type": "drill", "cutting_seconds": 23.82},
            {"assembly_id": "mill", "tool_type": "flat_endmill", "cutting_seconds": 14.525},
        ]});
        let cutters = [
            json!({"id": "spot-item", "assembly_id": "spot", "category": "chamfer_mill"}),
            json!({"id": "twist-item", "assembly_id": "twist"}),
            json!({"id": "mill-item", "assembly_id": "mill"}),
        ];
        let prices = ToolPrices::__init__(
            Some(&json!({
                "spot-item": {"price": 1725.0},
                "twist-item": {"price": 158.10},
                "mill-item": {"price": 572.50},
            })),
            None,
            None,
        );
        let life = DerivedToolLife {
            minutes: [
                ("twist_drill:P".into(), 30.into()),
                ("end_mill:P".into(), 60.into()),
            ].into(),
            typical: vec!["twist_drill:P".into(), "end_mill:P".into()],
            saved: true,
        };
        let tools = resolve_program_tools(&program, &cutters, Some("P"), &prices).unwrap();
        let wear = program_wear_cost(&tools, &life, 150.0).unwrap();
        assert_eq!(wear["per_part"], 5.7567);
        assert_eq!(wear["named_amount"], 5.7567);
        assert_eq!(wear["tools"][0]["amount"], 1.3546);
        assert_eq!(wear["tools"][1]["amount"], 2.0922);
        assert_eq!(wear["tools"][2]["amount"], 2.3099);
        assert_eq!(wear["machine_rate_minutes"], 0.0);
    }
}
