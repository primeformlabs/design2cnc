//! 1:1 Rust port of `backend/app/services/milling_roughing.py` (368 lines, 22 functions in the scope): the roughing
//! and facing cutter of a milling step, by time and cost (#1404).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! The Python functions first try the compiled `d2o_native.milling_math` module; this port is the Python fallback path.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_cutting_data::{empty_dict, text_or_empty, with_key, Feeds, ResolveArgs};
use crate::shared::prelude::*;
use std::sync::OnceLock;

/// `INSERT_CUTTING_SEED`: handbook values for coated carbide inserts (assumed until Setup has them).
pub fn insert_cutting_seed(group: &str) -> Option<Value> {
    let (vc, fz, hf) = match group {
        "CN-ST" => (json!(180), json!(0.12), json!(0.6)),
        "CN-SS" => (json!(140), json!(0.10), json!(0.5)),
        "CN-AL" => (json!(450), json!(0.12), json!(0.6)),
        "CN-CU" => (json!(250), json!(0.10), json!(0.5)),
        "CN-HD" => (json!(90), json!(0.08), json!(0.4)),
        "CN-PL" => (json!(300), json!(0.10), json!(0.4)),
        "CN-GF" => (json!(120), json!(0.06), json!(0.3)),
        _ => return None,
    };
    Some(json!({"indexable": {"vc_m_min": vc.clone(), "fz_mm": fz}, "high_feed": {"vc_m_min": vc, "fz_mm": hf}}))
}

/// `SPECIFIC_CUTTING_FORCE.get(group)` (N/mm²).
pub fn specific_cutting_force(group: &str) -> Option<f64> {
    match group {
        "CN-ST" => Some(2000.0),
        "CN-SS" => Some(2300.0),
        "CN-AL" => Some(800.0),
        "CN-CU" => Some(1300.0),
        "CN-HD" => Some(3000.0),
        "CN-PL" => Some(300.0),
        "CN-GF" => Some(600.0),
        _ => None,
    }
}

pub const ASSUMED_SPINDLE_KW: f64 = 7.5;
pub const SPINDLE_EFFICIENCY: f64 = 0.8;

/// `ENGAGEMENT.get(kind)`: (ae ÷ D for roughing, ae ÷ D for facing).
pub fn engagement(kind: &Value) -> Option<(Option<f64>, Option<f64>)> {
    match kind.as_str()? {
        "end_mill" | "corner_radius_end_mill" => Some((Some(0.5), Some(0.7))),
        "roughing_end_mill" => Some((Some(0.3), Some(0.5))),
        "indexable_end_mill" => Some((Some(0.5), Some(0.7))),
        "face_mill" => Some((None, Some(0.75))),
        "high_feed_mill" => Some((Some(0.6), Some(0.6))),
        _ => None,
    }
}

pub const ROUGHING_END_MILL_DEPTH_RATIO: f64 = 1.5;
pub const ROUGHING_KINDS: &[&str] = &["end_mill", "roughing_end_mill", "indexable_end_mill"];
pub const FACING_KINDS: &[&str] = &["end_mill", "indexable_end_mill", "face_mill", "high_feed_mill"];
pub const INSERT_KINDS: &[&str] = &["indexable_end_mill", "face_mill", "high_feed_mill"];

/// `ASSUMED_TOOL_LIFE[kind].get(iso)` (cutting minutes of one edge).
pub fn assumed_tool_life(kind: &str, iso: &str) -> Option<f64> {
    let row: [f64; 6] = match kind {
        "end_mill" => [60.0, 45.0, 60.0, 240.0, 30.0, 30.0],
        "milling_insert" => [15.0, 15.0, 15.0, 30.0, 10.0, 10.0],
        "tap" => [60.0, 30.0, 90.0, 240.0, 20.0, 10.0],
        _ => return None,
    };
    let index = ["P", "M", "K", "N", "S", "H"].iter().position(|g| *g == iso)?;
    Some(row[index])
}

// py: backend/app/services/milling_roughing.py::_number @ d4d9fe37d859
pub fn _number(value: &Value) -> Option<f64> {
    let number = py_float(value).ok()?;
    if number.is_finite() {
        Some(number)
    } else {
        None
    }
}

/// `_number(x) or default` (0.0 is false).
fn num_or(value: &Value, default: f64) -> f64 {
    _number(value).filter(|v| *v != 0.0).unwrap_or(default)
}

// py: backend/app/services/milling_roughing.py::cutting_for_group @ cacf776defe8
/// The cutting data of a CNC group with the insert kinds; the kinds taken from the seed are listed (assumed).
pub fn cutting_for_group(cutting: Option<&Value>, group: Option<&str>) -> (Value, Vec<String>) {
    let mut data = match cutting {
        Some(Value::Object(map)) if !map.is_empty() => map.clone(),
        _ => Dict::new(),
    };
    let mut assumed = Vec::new();
    if let Some(Value::Object(seed)) = insert_cutting_seed(group.unwrap_or("")) {
        for (kind, values) in seed {
            let current = data.get(&kind).cloned().unwrap_or(Value::Null);
            let complete = is_dict(&current)
                && as_dict(&values).unwrap().keys().all(|key| _number(get(&current, key)).map_or(false, |v| v != 0.0));
            if !complete {
                data.insert(kind.clone(), values.clone());
                assumed.push(kind);
            }
        }
    }
    (Value::Object(data), assumed)
}

// py: backend/app/services/milling_roughing.py::power_limit @ 1021ce9d4c4d
/// (the largest removal rate in mm³/min that the spindle can drive, the power is assumed).
pub fn power_limit(machine_values: Option<&Value>, group: Option<&str>) -> (Option<f64>, bool) {
    let kc = match specific_cutting_force(group.unwrap_or("")) {
        Some(kc) if kc != 0.0 => kc,
        _ => return (None, false),
    };
    let values = match machine_values {
        Some(v) if truthy(v) => v,
        _ => empty_dict(),
    };
    let power = _number(get(values, "spindle_power_kw")).filter(|v| *v != 0.0);
    let assumed = power.is_none();
    (Some(power.unwrap_or(ASSUMED_SPINDLE_KW) * SPINDLE_EFFICIENCY * 60_000_000.0 / kc), assumed)
}

// py: backend/app/services/milling_roughing.py::_seat @ 4d34f2d2508e
/// The insert seat of a cutter from its name (APMT1604 → AP16, SEKT1204 → SE12, LNMU0303 → LN03).
pub fn _seat(tool: &Value) -> Option<String> {
    static SEAT: OnceLock<regex::Regex> = OnceLock::new();
    let re = SEAT.get_or_init(|| regex::Regex::new(r"\b(AP|SE|LN)[A-Z]{2}(\d{2})").unwrap());
    let name = sc_py::py_upper(&text_or_empty(get(tool, "name")));
    re.captures(&name).map(|found| format!("{}{}", &found[1], &found[2]))
}

// py: backend/app/services/milling_roughing.py::kind @ 865627fbe7cd
/// The cutter kind for roughing (the record's category value; None as `Value::Null`).
pub fn kind(tool: &Value) -> Value {
    let category = get(tool, "category");
    if category.as_str() == Some("end_mill") && get_str(tool, "source") != Some("catalogue") {
        let assembly = get(tool, "assembly");
        let assembly_name = if is_dict(assembly) {
            // `(tool.get('assembly') or {}).get('name')`: None prints as "None".
            py_str(get(assembly, "name"))
        } else {
            String::new()
        };
        let name = sc_py::py_lower(&format!("{} {}", text_or_empty(get(tool, "name")), assembly_name));
        if name.contains("indexable") || name.contains("insert") {
            return json!("indexable_end_mill");
        }
    }
    category.clone()
}

// py: backend/app/services/milling_roughing.py::is_solid_end_mill @ ff0556adf4c8
pub fn is_solid_end_mill(tool: &Value) -> bool {
    kind(tool).as_str() == Some("end_mill") // py-suspect-ok
}

fn item_f(tool: &Value, key: &str) -> ScResult<f64> {
    match tool {
        Value::Object(map) => match map.get(key) {
            Some(v) => py_float(v),
            None => Err(ScError::key_error(format!("'{}'", key))),
        },
        _ => Err(ScError::type_error("object is not subscriptable")),
    }
}

/// The roughing and facing cutters of a part and how fast each one cuts.
#[derive(Clone, Debug)]
pub struct Cutters {
    pub cutting: Value,
    pub rates: Value,
    pub machine: Value,
    pub group: Option<String>,
    pub removal_limit: Option<f64>,
    pub assumed: IndexSet<String>,
    /// (cutter, cut) of each cut over the deflection limit.
    pub unheld: Vec<(Value, Feeds)>,
    pub relaxed: bool,
    pub items: Vec<Value>,
}

impl Cutters {
    // py: backend/app/services/milling_roughing.py::Cutters.__init__ @ 8c7c69b28c12
    /// `machine`: the mill values (Setup → Machines); `group`: the CNC group, for the spindle power limit.
    pub fn __init__(cutters: Option<&[Value]>, cutting: &Value, rates: &Value, machine: Option<&Value>, group: Option<&str>) -> Self {
        let machine = crate::milling_cutting_data::machine_values(machine).clone();
        let removal_limit = power_limit(Some(&machine), group).0;
        let mut items: Vec<Value> = Vec::new();
        for tool in cutters.unwrap_or(&[]) {
            let k = kind(tool);
            if engagement(&k).is_none() {
                continue;
            }
            if !(_number(get(tool, "diameter_mm")).filter(|v| *v != 0.0).unwrap_or(0.0) > 0.0) {
                continue;
            }
            let teeth = _number(get(tool, "flutes")).filter(|v| *v != 0.0).or(_number(get(tool, "pockets")).filter(|v| *v != 0.0));
            if !(teeth.unwrap_or(0.0) > 0.0) {
                continue;
            }
            items.push(with_key(tool, "category", k));
        }
        // An owned insert cutter wears the inserts of its seat: the insert rows of a catalogue cutter of that seat.
        let mut seats: IndexMap<String, Value> = IndexMap::new();
        for tool in &items {
            if truthy(get(tool, "inserts")) && truthy(get(tool, "insert_seat")) {
                if let Some(seat) = get_str(tool, "insert_seat") {
                    seats.insert(seat.to_string(), get(tool, "inserts").clone());
                }
            }
        }
        for tool in items.iter_mut() {
            if str_in(get(tool, "category"), INSERT_KINDS) && !truthy(get(tool, "inserts")) {
                if let Some(found) = _seat(tool).and_then(|seat| seats.get(&seat)).filter(|v| truthy(v)).cloned() {
                    if let Value::Object(map) = tool {
                        map.insert("inserts".into(), found);
                    }
                }
            }
        }
        Cutters {
            cutting: cutting.clone(),
            rates: rates.clone(),
            machine,
            group: group.map(str::to_string),
            removal_limit,
            assumed: IndexSet::new(),
            unheld: Vec::new(),
            relaxed: false,
            items,
        }
    }

    // py: backend/app/services/milling_roughing.py::Cutters.resolved @ 416000b4ff49
    /// The cutting data of the cutter for a cut ae wide and ap deep, within the deflection limit at a stickout that
    /// covers `reach`. A cut over the limit is kept in `unheld`.
    pub fn resolved(&mut self, tool: &Value, ae: Option<f64>, ap: Option<f64>, reach: Option<f64>) -> ScResult<Option<Feeds>> {
        let found = crate::milling_cutting_data::resolve(
            Some(tool),
            Some(&self.cutting),
            ResolveArgs {
                operation: "mill",
                machine: Some(&self.machine),
                group: self.group.as_deref(),
                ae_mm: ae,
                ap_mm: ap,
                deflection_limit_mm: _number(get(&self.rates, "deflection_limit_mm")),
                reach_mm: reach,
                ..Default::default()
            },
        )?;
        if let Some(found) = &found {
            self.assumed.extend(found.assumed.iter().cloned());
            if !found.held {
                self.unheld.push((tool.clone(), found.clone()));
            }
        }
        Ok(found)
    }

    // py: backend/app/services/milling_roughing.py::Cutters.ok @ c2ce55acdd87
    pub fn ok(&self, found: Option<&Feeds>) -> bool {
        matches!(found, Some(f) if f.held || self.relaxed) // py-suspect-ok
    }

    // py: backend/app/services/milling_roughing.py::Cutters.feed @ 5966d9a3a52c
    /// mm/min of the cutter: fz × z × rpm, within the mill feed and, with ae and ap, the spindle power.
    pub fn feed(&mut self, tool: &Value, ae: Option<f64>, ap: Option<f64>) -> ScResult<Option<f64>> {
        Ok(self.resolved(tool, ae, ap, None)?.map(|found| found.feed_mm_min)) // py-suspect-ok
    }

    // py: backend/app/services/milling_roughing.py::Cutters.spindle @ 5402fbf270e8
    /// (rpm, fz in mm, vc in m/min) of the cutter; None without cutting data.
    pub fn spindle(&mut self, tool: &Value) -> ScResult<Option<(f64, f64, f64)>> {
        Ok(self.resolved(tool, None, None, None)?.map(|f| (f.rpm, f.tooth_mm, f.vc_m_min))) // py-suspect-ok
    }

    // py: backend/app/services/milling_roughing.py::Cutters.depth @ 21ae60f28caa
    /// The depth of one pass (ap).
    pub fn depth(&self, tool: &Value) -> ScResult<f64> {
        let diameter = item_f(tool, "diameter_mm")?;
        let flute = _number(get(tool, "max_depth_mm"))
            .filter(|v| *v != 0.0)
            .or(_number(get(tool, "flute_mm")).filter(|v| *v != 0.0))
            .or(_number(get(tool, "reach_mm")).filter(|v| *v != 0.0))
            .unwrap_or(diameter);
        let kind = get_str(tool, "category");
        if matches!(kind, Some("end_mill") | Some("corner_radius_end_mill")) {
            let ratio = num_or(get(&self.rates, "roughing_depth_ratio"), 1.0);
            return Ok(py_max2(py_min2(ratio * diameter, flute), 0.1));
        }
        if kind == Some("roughing_end_mill") {
            return Ok(py_max2(py_min2(ROUGHING_END_MILL_DEPTH_RATIO * diameter, flute), 0.1));
        }
        Ok(py_max2(flute, 0.1))
    }

    // py: backend/app/services/milling_roughing.py::Cutters.width @ 17a8f7120539
    /// Python default: `facing=False`.
    pub fn width(&self, tool: &Value, facing: bool) -> ScResult<f64> {
        let category = get(tool, "category");
        let (roughing, face) =
            engagement(category).ok_or_else(|| ScError::key_error(py_repr(category)))?;
        let mut ratio = if facing { face } else { roughing };
        if category.as_str() == Some("end_mill") && !facing {
            ratio = _number(get(&self.rates, "roughing_width_ratio")).filter(|v| *v != 0.0).or(ratio);
        }
        Ok(ratio.filter(|v| *v != 0.0).unwrap_or(0.0) * item_f(tool, "diameter_mm")?)
    }

    // py: backend/app/services/milling_roughing.py::Cutters.rate @ 46f2479c0120
    /// (the removal rate in mm³/min at most the spindle power and the deflection limit, the pass depth that they
    /// permit); (None, 0) when the cutter cannot hold the deflection limit at `reach`. Python defaults: `depth=None`,
    /// `facing=False`, `reach=None`.
    pub fn rate(&mut self, tool: &Value, depth: Option<f64>, facing: bool, reach: Option<f64>) -> ScResult<(Option<f64>, f64)> {
        let ap = if num_truthy(depth) { py_min2(self.depth(tool)?, depth.unwrap()) } else { self.depth(tool)? };
        let width = self.width(tool, facing)?;
        let found = self.resolved(tool, Some(width), Some(ap), if reach.is_some() { reach } else { depth })?;
        if !self.ok(found.as_ref()) {
            return Ok((None, 0.0));
        }
        let found = found.unwrap();
        let ap = found.ap_mm.filter(|v| *v != 0.0).unwrap_or(ap);
        let width = found.ae_mm.filter(|v| *v != 0.0).unwrap_or(width);
        let mut rate = width * ap * found.feed_mm_min;
        if let Some(limit) = self.removal_limit.filter(|v| *v != 0.0) {
            if rate > limit {
                rate = limit;
            }
        }
        Ok((Some(rate), ap))
    }

    // py: backend/app/services/milling_roughing.py::Cutters.of @ 7d6b618ca938
    /// The cutters of these kinds that fit a region `width` wide, reach `reach` deep and cut a `wall` high wall.
    pub fn of(&self, kinds: &[&str], width: Option<f64>, reach: Option<f64>, wall: Option<f64>) -> ScResult<Vec<Value>> {
        let mut result = Vec::new();
        for tool in &self.items {
            if !str_in(get(tool, "category"), kinds) {
                continue;
            }
            if let Some(width) = width {
                if item_f(tool, "diameter_mm")? > width + 1e-6 {
                    continue;
                }
            }
            let tool_reach = _number(get(tool, "reach_mm"));
            if let (Some(reach), Some(tool_reach)) = (reach, tool_reach) {
                if tool_reach + 1e-6 < reach {
                    continue;
                }
            }
            if let Some(wall) = wall.filter(|w| *w != 0.0) {
                if crate::milling_end_mill_rule::wall_reach(tool) + 0.05 < wall {
                    continue;
                }
            }
            result.push(tool.clone());
        }
        Ok(result)
    }
}

// py: backend/app/services/milling_roughing.py::wear_per_minute @ b2027055bad5
/// The tool share of one cutting minute; None without a price or a life.
pub fn wear_per_minute(tool: &Value, context: Option<&Value>, iso: Option<&str>) -> Option<f64> {
    let context = context.unwrap_or(&NONE);
    let life = or(get(or(get(context, "life"), empty_dict()), "minutes"), empty_dict());
    let inserts = get(tool, "inserts");
    let insert = if is_dict(inserts) { Some(get(inserts, iso.unwrap_or(""))) } else { None };
    let life_kind = if str_in(get(tool, "category"), INSERT_KINDS) { "milling_insert" } else { "end_mill" };
    let iso_text = iso.unwrap_or("None");
    let minutes = _number(get(life, &format!("{}:{}", life_kind, iso_text)))
        .filter(|v| *v != 0.0)
        .or_else(|| assumed_tool_life(life_kind, iso.unwrap_or("")))?;
    if minutes == 0.0 {
        return None;
    }
    if let Some(insert) = insert.filter(|i| truthy(i)) {
        let price = _number(get(insert, "price_inr")).filter(|v| *v != 0.0)?;
        let edge = price / py_max2(num_or(get(insert, "pack_qty"), 1.0), 1.0)
            / py_max2(num_or(get(insert, "cutting_edges"), 1.0), 1.0);
        let teeth = _number(get(tool, "pockets")).filter(|v| *v != 0.0).or(_number(get(tool, "flutes")).filter(|v| *v != 0.0)).unwrap_or(1.0);
        return Some(edge * teeth / minutes);
    }
    let price = _number(get(tool, "price_inr")).filter(|v| *v != 0.0)?;
    Some(price / py_max2(num_or(get(tool, "pack_qty"), 1.0), 1.0) / minutes)
}

// py: backend/app/services/milling_roughing.py::_match_timed_pair @ 342b4b401dc5
/// The (tool, seconds) of `timed` that a JSON pair `[tool, seconds]` names (the bridge reply of the compiled module).
pub fn _match_timed_pair(pair: Option<&Value>, timed: &[(Value, f64)]) -> ScResult<Option<(Value, f64)>> {
    let pair = match pair {
        Some(Value::Array(items)) if items.len() == 2 => items,
        _ => return Ok(None),
    };
    let (target_tool, target_sec) = (&pair[0], py_float(&pair[1])?);
    let (tid, tasm) = (get(target_tool, "id"), get(target_tool, "assembly_id"));
    for (orig_tool, orig_sec) in timed {
        if py_eq(get(orig_tool, "id"), tid) && py_eq(get(orig_tool, "assembly_id"), tasm) && (orig_sec - target_sec).abs() <= 1e-9 {
            return Ok(Some((orig_tool.clone(), *orig_sec)));
        }
    }
    Ok(Some((target_tool.clone(), target_sec)))
}

/// The result of `compare`: the best owned and the best catalogue (tool, seconds) and the saving of the catalogue one.
#[derive(Clone, Debug)]
pub struct Compared {
    pub owned: Option<(Value, f64)>,
    pub bought: Option<(Value, f64)>,
    pub saving: Option<f64>,
}

// py: backend/app/services/milling_roughing.py::compare @ 7c2f14b13bae
/// The best owned and the best catalogue cutter of a step and the cost that the catalogue one saves on one part.
pub fn compare(timed: &[(Value, f64)], context: Option<&Value>, iso: Option<&str>) -> Compared {
    let rates = or(get(context.unwrap_or(&NONE), "rates"), empty_dict());
    let hourly = _number(get(rates, "rate_per_hour")).filter(|v| *v != 0.0).unwrap_or(0.0)
        + _number(get(rates, "labor_rate_per_hour")).filter(|v| *v != 0.0).unwrap_or(0.0);
    let cost = |item: &(Value, f64), wear: bool| -> f64 {
        let w = if wear { wear_per_minute(&item.0, context, iso).filter(|v| *v != 0.0).unwrap_or(0.0) } else { 0.0 };
        item.1 / 60.0 * (hourly / 60.0 + w)
    };
    let key = |item: &&(Value, f64)| {
        (PyFloat(if hourly != 0.0 { cost(item, true) } else { item.1 }), py_str(get(&item.0, "id")))
    };
    let owned: Vec<&(Value, f64)> = timed.iter().filter(|item| get_str(&item.0, "source") != Some("catalogue")).collect();
    let bought: Vec<&(Value, f64)> = timed.iter().filter(|item| get_str(&item.0, "source") == Some("catalogue")).collect();
    let best_owned = py_min_by_key(owned.into_iter(), |item| key(item)).cloned();
    let best_bought = py_min_by_key(bought.into_iter(), |item| key(item)).cloned();
    let mut saving = None;
    if let (Some(o), Some(b)) = (&best_owned, &best_bought) {
        if hourly != 0.0 {
            // The tool wear counts only when both cutters have a price and a life: else the time alone compares them.
            let wear = wear_per_minute(&o.0, context, iso).is_some() && wear_per_minute(&b.0, context, iso).is_some();
            saving = Some(cost(o, wear) - cost(b, wear));
        }
    }
    Compared { owned: best_owned, bought: best_bought, saving }
}

// py: backend/app/services/milling_roughing.py::purchase_price @ 75c4f9b605b9
pub fn purchase_price(tool: &Value, iso: Option<&str>) -> f64 {
    py_sum_f64(
        purchases(tool, iso).into_iter().map(|line| crate::milling_catalogue::tool_purchase_price(&json!({"purchase_tools": [line]}))),
        0.0,
    ) // py-suspect-ok
}

// py: backend/app/services/milling_roughing.py::choose @ a92739dbb786
/// The cutter and its seconds by the purchase rule, from (cutter, seconds for one part) pairs. Python default:
/// `quantity=1`.
pub fn choose(timed: &[(Value, f64)], context: Option<&Value>, iso: Option<&str>, quantity: i64) -> Option<(Value, f64)> {
    use crate::milling_catalogue::{purchase_rule, LOWEST_PRICE, WHEN_NEEDED};
    if timed.is_empty() {
        return None;
    }
    let found = compare(timed, context, iso);
    let (best_owned, best_bought, saving) = (found.owned, found.bought, found.saving);
    let (best_owned, best_bought) = match (best_owned, best_bought) {
        (Some(o), Some(b)) => (o, b),
        (o, b) => return o.or(b),
    };
    let rule = purchase_rule(context);
    let saving = match saving {
        Some(s) if rule != WHEN_NEEDED => s,
        _ => return Some(best_owned),
    };
    if rule == LOWEST_PRICE {
        return Some(if saving > 1e-9 { best_bought } else { best_owned });
    }
    if saving > 1e-9 && saving * std::cmp::max(quantity, 1) as f64 >= purchase_price(&best_bought.0, iso) {
        Some(best_bought)
    } else {
        Some(best_owned)
    }
}

// py: backend/app/services/milling_roughing.py::purchases @ 27a8836bccd8
/// The purchase lines of a chosen catalogue cutter: the cutter, its holder parts and the insert pack of the material.
pub fn purchases(tool: &Value, iso: Option<&str>) -> Vec<Value> {
    if get_str(tool, "source") != Some("catalogue") {
        return Vec::new();
    }
    let mut lines: Vec<Value> = items_if_list(or(get(tool, "purchase_tools"), &NONE)).to_vec();
    let inserts = get(tool, "inserts");
    let insert = if is_dict(inserts) { get(inserts, iso.unwrap_or("")) } else { &NONE };
    if truthy(insert) && truthy(get(insert, "purchase")) {
        lines.push(get(insert, "purchase").clone());
    }
    lines
}
