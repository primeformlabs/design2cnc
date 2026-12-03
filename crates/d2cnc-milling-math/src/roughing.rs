//! Roughing and facing cutter selection by time, spindle power, deflection, and purchase rule
//! (`milling_roughing.py` + `milling_catalogue` purchase rules).

use std::collections::{HashMap, HashSet};
use std::sync::OnceLock;

use regex::Regex;
use serde_json::{json, Map, Value};

use crate::cutting_data::{machine_values, resolve, Feeds, ResolveOptions};
use crate::end_mill_rule::wall_reach;
use crate::util::{fin_num, pos_num, round_dp, val_str};

pub const ASSUMED_SPINDLE_KW: f64 = 7.5;
pub const SPINDLE_EFFICIENCY: f64 = 0.8;
pub const ROUGHING_END_MILL_DEPTH_RATIO: f64 = 1.5;

pub const ROUGHING_KINDS: &[&str] = &["end_mill", "roughing_end_mill", "indexable_end_mill"];
pub const FACING_KINDS: &[&str] = &[
    "end_mill",
    "indexable_end_mill",
    "face_mill",
    "high_feed_mill",
];

pub const PAYBACK: &str = "payback";
pub const LOWEST_PRICE: &str = "lowest_price";
pub const WHEN_NEEDED: &str = "when_needed";
pub const DEFAULT_PURCHASE_RULE: &str = LOWEST_PRICE;

pub fn is_insert_roughing_kind(category: Option<&str>) -> bool {
    matches!(
        category,
        Some("indexable_end_mill" | "face_mill" | "high_feed_mill")
    )
}

/// Specific cutting force kc (N/mm²) by CNC group (`milling_roughing.SPECIFIC_CUTTING_FORCE`).
pub fn specific_cutting_force(group: Option<&str>) -> Option<f64> {
    match group? {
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

/// Engagement `(ae / D for roughing, ae / D for facing)` by cutter kind (`milling_roughing.ENGAGEMENT`).
pub fn engagement(category: &str) -> Option<(Option<f64>, f64)> {
    match category {
        "end_mill" | "corner_radius_end_mill" => Some((Some(0.5), 0.7)),
        "roughing_end_mill" => Some((Some(0.3), 0.5)),
        "indexable_end_mill" => Some((Some(0.5), 0.7)),
        "face_mill" => Some((None, 0.75)),
        "high_feed_mill" => Some((Some(0.6), 0.6)),
        _ => None,
    }
}

/// Seed insert cutting data (`milling_roughing.INSERT_CUTTING_SEED`).
pub fn insert_cutting_seed(group: &str) -> Option<(&'static str, f64, f64, &'static str, f64, f64)> {
    match group {
        "CN-ST" => Some(("indexable", 180.0, 0.12, "high_feed", 180.0, 0.6)),
        "CN-SS" => Some(("indexable", 140.0, 0.10, "high_feed", 140.0, 0.5)),
        "CN-AL" => Some(("indexable", 450.0, 0.12, "high_feed", 450.0, 0.6)),
        "CN-CU" => Some(("indexable", 250.0, 0.10, "high_feed", 250.0, 0.5)),
        "CN-HD" => Some(("indexable", 90.0, 0.08, "high_feed", 90.0, 0.4)),
        "CN-PL" => Some(("indexable", 300.0, 0.10, "high_feed", 300.0, 0.4)),
        "CN-GF" => Some(("indexable", 120.0, 0.06, "high_feed", 120.0, 0.3)),
        _ => None,
    }
}

/// Assumed tool life in cutting minutes (`milling_roughing.ASSUMED_TOOL_LIFE`).
pub fn assumed_tool_life(life_kind: &str, iso: Option<&str>) -> Option<f64> {
    let iso = iso?;
    match (life_kind, iso) {
        ("end_mill", "P") => Some(60.0),
        ("end_mill", "M") => Some(45.0),
        ("end_mill", "K") => Some(60.0),
        ("end_mill", "N") => Some(240.0),
        ("end_mill", "S") => Some(30.0),
        ("end_mill", "H") => Some(30.0),
        ("milling_insert", "P") => Some(15.0),
        ("milling_insert", "M") => Some(15.0),
        ("milling_insert", "K") => Some(15.0),
        ("milling_insert", "N") => Some(30.0),
        ("milling_insert", "S") => Some(10.0),
        ("milling_insert", "H") => Some(10.0),
        ("tap", "P") => Some(60.0),
        ("tap", "M") => Some(30.0),
        ("tap", "K") => Some(90.0),
        ("tap", "N") => Some(240.0),
        ("tap", "S") => Some(20.0),
        ("tap", "H") => Some(10.0),
        _ => None,
    }
}

/// The cutting data of a CNC group with the insert kinds filled from the seed when missing
/// (`milling_roughing.cutting_for_group`).
pub fn cutting_for_group(cutting: Option<&Value>, group: Option<&str>) -> (Value, Vec<String>) {
    let mut data = match cutting.and_then(Value::as_object) {
        Some(m) => m.clone(),
        None => Map::new(),
    };
    let mut assumed = Vec::new();
    if let Some((k1, vc1, fz1, k2, vc2, fz2)) = group.and_then(insert_cutting_seed) {
        for (k, vc, fz) in [(k1, vc1, fz1), (k2, vc2, fz2)] {
            let present = data
                .get(k)
                .and_then(Value::as_object)
                .map(|m| {
                    fin_num(m.get("vc_m_min")).map_or(false, |v| v != 0.0)
                        && fin_num(m.get("fz_mm")).map_or(false, |v| v != 0.0)
                })
                .unwrap_or(false);
            if !present {
                data.insert(k.to_string(), json!({"vc_m_min": vc, "fz_mm": fz}));
                assumed.push(k.to_string());
            }
        }
    }
    (Value::Object(data), assumed)
}

/// `(the largest removal rate in mm³/min that the spindle can drive, the power is assumed)`
/// (`milling_roughing.power_limit`).
pub fn power_limit(machine_vals: Option<&Value>, group: Option<&str>) -> (Option<f64>, bool) {
    power_limit_map(machine_vals.and_then(Value::as_object), group)
}

/// Zero-clone map-backed helper for `power_limit`.
pub(crate) fn power_limit_map(
    machine_vals: Option<&Map<String, Value>>,
    group: Option<&str>,
) -> (Option<f64>, bool) {
    let Some(kc) = specific_cutting_force(group) else {
        return (None, false);
    };
    let power = machine_vals.and_then(|v| fin_num(v.get("spindle_power_kw")));
    let effective = power.filter(|&p| p != 0.0);
    let assumed = effective.is_none();
    let kw = effective.unwrap_or(ASSUMED_SPINDLE_KW);
    (Some(kw * SPINDLE_EFFICIENCY * 60_000_000.0 / kc), assumed)
}

/// Extract insert seat from cutter name (e.g. `APMT1604` -> `AP16`, `SEKT1204` -> `SE12`, `LNMU0303` -> `LN03`).
pub fn seat(tool: &Value) -> Option<String> {
    static RE: OnceLock<Regex> = OnceLock::new();
    let re = RE.get_or_init(|| Regex::new(r"\b(AP|SE|LN)[A-Z]{2}(\d{2})").unwrap());
    let name = tool
        .get("name")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_uppercase();
    let caps = re.captures(&name)?;
    Some(format!("{}{}", &caps[1], &caps[2]))
}

/// The cutter kind for roughing (`milling_roughing.kind`).
pub fn kind(tool: &Value) -> Option<String> {
    let category = tool.get("category").and_then(Value::as_str)?;
    if category == "end_mill" && tool.get("source").and_then(Value::as_str) != Some("catalogue") {
        let name = tool.get("name").and_then(Value::as_str).unwrap_or("");
        let asm_name = tool
            .get("assembly")
            .and_then(Value::as_object)
            .and_then(|a| a.get("name"))
            .and_then(Value::as_str)
            .unwrap_or("");
        let combined = format!("{name} {asm_name}").to_lowercase();
        if combined.contains("indexable") || combined.contains("insert") {
            return Some("indexable_end_mill".to_string());
        }
    }
    Some(category.to_string())
}

/// A solid flat end mill (`milling_roughing.is_solid_end_mill`).
pub fn is_solid_end_mill(tool: &Value) -> bool {
    kind(tool).as_deref() == Some("end_mill")
}

/// The Order rule `"tool_purchase_rule"` (`milling_catalogue.purchase_rule`).
pub fn purchase_rule(context: Option<&Value>) -> &'static str {
    match context
        .and_then(|c| c.get("purchase_rule"))
        .and_then(Value::as_str)
    {
        Some(PAYBACK) => PAYBACK,
        Some(LOWEST_PRICE) => LOWEST_PRICE,
        Some(WHEN_NEEDED) => WHEN_NEEDED,
        _ => DEFAULT_PURCHASE_RULE,
    }
}

/// What D2O pays to have a catalogue tool (`milling_catalogue.tool_purchase_price`).
pub fn tool_purchase_price(tool: &Value) -> f64 {
    let fallback_line = json!({
        "price_inr": tool.get("price_inr").cloned().unwrap_or(Value::Null),
        "pack_qty": tool.get("pack_qty").cloned().unwrap_or(Value::Null),
        "quantity": 1,
    });
    let lines: Vec<&Value> = match tool.get("purchase_tools").and_then(Value::as_array) {
        Some(arr) if !arr.is_empty() => arr.iter().collect(),
        _ => vec![&fallback_line],
    };
    let mut total = 0.0;
    for line in lines {
        let price = pos_num(line.get("price_inr")).unwrap_or(0.0);
        let pack = pos_num(line.get("pack_qty")).unwrap_or(1.0).max(1.0);
        let qty = pos_num(line.get("quantity")).unwrap_or(1.0).max(1.0);
        total += price * (qty / pack).ceil();
    }
    total
}

/// The purchase lines of a chosen catalogue cutter (`milling_roughing.purchases`).
pub fn purchases(tool: &Value, iso: Option<&str>) -> Vec<Value> {
    if tool.get("source").and_then(Value::as_str) != Some("catalogue") {
        return Vec::new();
    }
    let mut lines = tool
        .get("purchase_tools")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    if let Some(insert) = tool
        .get("inserts")
        .and_then(Value::as_object)
        .and_then(|m| m.get(iso.unwrap_or("")))
        .and_then(Value::as_object)
    {
        if let Some(p) = insert.get("purchase") {
            if !p.is_null() && !matches!(p, Value::Bool(false)) {
                lines.push(p.clone());
            }
        }
    }
    lines
}

/// Total purchase price of a roughing catalogue cutter including inserts (`milling_roughing.purchase_price`).
pub fn purchase_price(tool: &Value, iso: Option<&str>) -> f64 {
    purchases(tool, iso)
        .into_iter()
        .map(|line| tool_purchase_price(&json!({"purchase_tools": [line]})))
        .sum()
}

/// The tool wear share of one cutting minute (`milling_roughing.wear_per_minute`).
pub fn wear_per_minute(tool: &Value, context: Option<&Value>, iso: Option<&str>) -> Option<f64> {
    let life_map = context
        .and_then(|c| c.get("life"))
        .and_then(|l| l.get("minutes"))
        .and_then(Value::as_object);
    let insert = tool
        .get("inserts")
        .and_then(Value::as_object)
        .and_then(|m| m.get(iso.unwrap_or("")))
        .and_then(Value::as_object);
    let life_kind = if is_insert_roughing_kind(tool.get("category").and_then(Value::as_str)) {
        "milling_insert"
    } else {
        "end_mill"
    };
    let life_key = format!("{life_kind}:{}", iso.unwrap_or(""));
    let minutes = life_map
        .and_then(|m| fin_num(m.get(&life_key)))
        .filter(|&v| v != 0.0)
        .or_else(|| assumed_tool_life(life_kind, iso))?;
    if minutes == 0.0 {
        return None;
    }
    if let Some(ins) = insert {
        let price = fin_num(ins.get("price_inr")).filter(|&v| v != 0.0)?;
        let pack = fin_num(ins.get("pack_qty")).unwrap_or(1.0).max(1.0);
        let edges = fin_num(ins.get("cutting_edges")).unwrap_or(1.0).max(1.0);
        let edge = price / pack / edges;
        let teeth = fin_num(tool.get("pockets"))
            .filter(|&v| v != 0.0)
            .or_else(|| fin_num(tool.get("flutes")).filter(|&v| v != 0.0))
            .unwrap_or(1.0);
        return Some(edge * teeth / minutes);
    }
    let price = fin_num(tool.get("price_inr")).filter(|&v| v != 0.0)?;
    let pack = fin_num(tool.get("pack_qty")).unwrap_or(1.0).max(1.0);
    Some(price / pack / minutes)
}

#[derive(Debug, Clone)]
pub struct CompareResult {
    pub owned: Option<(Value, f64)>,
    pub bought: Option<(Value, f64)>,
    pub saving: Option<f64>,
}

/// Compare owned and catalogue candidates for a step (`milling_roughing.compare`).
pub fn compare(
    timed: &[(Value, f64)],
    context: Option<&Value>,
    iso: Option<&str>,
) -> CompareResult {
    let rates = context.and_then(|c| c.get("rates"));
    let hourly = rates
        .and_then(|r| fin_num(r.get("rate_per_hour")))
        .unwrap_or(0.0)
        + rates
            .and_then(|r| fin_num(r.get("labor_rate_per_hour")))
            .unwrap_or(0.0);

    let item_cost = |item: &(Value, f64), wear: bool| -> f64 {
        let w = if wear {
            wear_per_minute(&item.0, context, iso).unwrap_or(0.0)
        } else {
            0.0
        };
        item.1 / 60.0 * (hourly / 60.0 + w)
    };

    let best_of = |items: Vec<&(Value, f64)>| -> Option<(Value, f64)> {
        let mut best: Option<(f64, String, &(Value, f64))> = None;
        for item in items {
            let cost = if hourly != 0.0 {
                item_cost(item, true)
            } else {
                item.1
            };
            let id = val_str(item.0.get("id"));
            let replace = match &best {
                None => true,
                Some((bc, bid, _)) => {
                    cost.total_cmp(bc).then_with(|| id.cmp(bid)) == std::cmp::Ordering::Less
                }
            };
            if replace {
                best = Some((cost, id, item));
            }
        }
        best.map(|(_, _, item)| item.clone())
    };

    let owned_items: Vec<&(Value, f64)> = timed
        .iter()
        .filter(|(t, _)| t.get("source").and_then(Value::as_str) != Some("catalogue"))
        .collect();
    let bought_items: Vec<&(Value, f64)> = timed
        .iter()
        .filter(|(t, _)| t.get("source").and_then(Value::as_str) == Some("catalogue"))
        .collect();

    let best_owned = best_of(owned_items);
    let best_bought = best_of(bought_items);
    let saving = match (&best_owned, &best_bought) {
        (Some(o), Some(b)) if hourly != 0.0 => {
            let wear = wear_per_minute(&o.0, context, iso).is_some()
                && wear_per_minute(&b.0, context, iso).is_some();
            Some(item_cost(o, wear) - item_cost(b, wear))
        }
        _ => None,
    };

    CompareResult {
        owned: best_owned,
        bought: best_bought,
        saving,
    }
}

/// Choose the cutter and its seconds by the purchase rule (`milling_roughing.choose`).
pub fn choose(
    timed: &[(Value, f64)],
    context: Option<&Value>,
    iso: Option<&str>,
    quantity: i64,
) -> Option<(Value, f64)> {
    if timed.is_empty() {
        return None;
    }
    let found = compare(timed, context, iso);
    match (found.owned, found.bought) {
        (None, b) => b,
        (o, None) => o,
        (Some(best_owned), Some(best_bought)) => {
            let rule = purchase_rule(context);
            let Some(saving) = found.saving else {
                return Some(best_owned);
            };
            if rule == WHEN_NEEDED {
                return Some(best_owned);
            }
            if rule == LOWEST_PRICE {
                return if saving > 1e-9 {
                    Some(best_bought)
                } else {
                    Some(best_owned)
                };
            }
            if saving > 1e-9
                && saving * (quantity.max(1) as f64) >= purchase_price(&best_bought.0, iso)
            {
                Some(best_bought)
            } else {
                Some(best_owned)
            }
        }
    }
}

/// The roughing and facing cutters of a part and how fast each one cuts (`milling_roughing.Cutters`).
#[derive(Debug, Clone)]
pub struct Cutters {
    pub cutting: Value,
    pub rates: Value,
    pub machine: Value,
    pub group: Option<String>,
    pub removal_limit: Option<f64>,
    pub assumed: HashSet<String>,
    pub unheld: Vec<(Value, Feeds)>,
    pub relaxed: bool,
    pub items: Vec<Value>,
}

impl Cutters {
    pub fn new(
        cutters: Option<&[Value]>,
        cutting: Value,
        rates: Value,
        machine: Option<&Value>,
        group: Option<&str>,
    ) -> Self {
        let machine_vals = machine_values(machine);
        let removal_limit = power_limit(Some(&machine_vals), group).0;
        let mut items: Vec<Value> = Vec::new();
        if let Some(list) = cutters {
            for tool in list {
                let Some(k) = kind(tool) else {
                    continue;
                };
                if engagement(&k).is_none() {
                    continue;
                }
                if fin_num(tool.get("diameter_mm")).unwrap_or(0.0) <= 0.0 {
                    continue;
                }
                let teeth = fin_num(tool.get("flutes"))
                    .filter(|&v| v > 0.0)
                    .or_else(|| fin_num(tool.get("pockets")).filter(|&v| v > 0.0))
                    .unwrap_or(0.0);
                if teeth <= 0.0 {
                    continue;
                }
                let mut cloned = tool.clone();
                if let Some(obj) = cloned.as_object_mut() {
                    obj.insert("category".to_string(), Value::String(k));
                }
                items.push(cloned);
            }
        }
        // Owned insert cutters inherit inserts of catalogue cutters with the same insert_seat.
        let mut seats: HashMap<String, Value> = HashMap::new();
        for tool in &items {
            if let (Some(seat_name), Some(ins)) = (
                tool.get("insert_seat").and_then(Value::as_str),
                tool.get("inserts").filter(|v| {
                    v.as_object().map_or(false, |o| !o.is_empty())
                }),
            ) {
                seats.insert(seat_name.to_string(), ins.clone());
            }
        }
        for tool in &mut items {
            let cat = tool.get("category").and_then(Value::as_str);
            let has_inserts = tool
                .get("inserts")
                .and_then(Value::as_object)
                .map_or(false, |o| !o.is_empty());
            if is_insert_roughing_kind(cat) && !has_inserts {
                if let Some(s) = seat(tool) {
                    if let Some(ins) = seats.get(&s) {
                        if let Some(obj) = tool.as_object_mut() {
                            obj.insert("inserts".to_string(), ins.clone());
                        }
                    }
                }
            }
        }

        Self {
            cutting,
            rates,
            machine: machine_vals,
            group: group.map(str::to_string),
            removal_limit,
            assumed: HashSet::new(),
            unheld: Vec::new(),
            relaxed: false,
            items,
        }
    }

    pub fn resolved(
        &mut self,
        tool: &Value,
        ae: Option<f64>,
        ap: Option<f64>,
        reach: Option<f64>,
    ) -> Option<Feeds> {
        let opts = ResolveOptions {
            operation: "mill",
            machine: Some(&self.machine),
            group: self.group.as_deref(),
            ae_mm: ae,
            ap_mm: ap,
            section_mm2: None,
            deflection_limit_mm: fin_num(self.rates.get("deflection_limit_mm")),
            tolerance_mm: None,
            reach_mm: reach,
            chip_thinning: true,
            finishing: false,
        };
        let found = resolve(Some(tool), Some(&self.cutting), &opts);
        if let Some(ref f) = found {
            for a in &f.assumed {
                self.assumed.insert(a.clone());
            }
            if !f.held {
                self.unheld.push((tool.clone(), f.clone()));
            }
        }
        found
    }

    pub fn ok(&self, found: Option<&Feeds>) -> bool {
        found.map_or(false, |f| f.held || self.relaxed)
    }

    pub fn feed(&mut self, tool: &Value, ae: Option<f64>, ap: Option<f64>) -> Option<f64> {
        self.resolved(tool, ae, ap, None).map(|f| f.feed_mm_min)
    }

    pub fn spindle(&mut self, tool: &Value) -> Option<(f64, f64, f64)> {
        self.resolved(tool, None, None, None)
            .map(|f| (f.rpm, f.tooth_mm, f.vc_m_min))
    }

    pub fn depth(&self, tool: &Value) -> f64 {
        let diameter = fin_num(tool.get("diameter_mm")).unwrap_or(0.0);
        let flute = fin_num(tool.get("max_depth_mm"))
            .filter(|&v| v != 0.0)
            .or_else(|| fin_num(tool.get("flute_mm")).filter(|&v| v != 0.0))
            .or_else(|| fin_num(tool.get("reach_mm")).filter(|&v| v != 0.0))
            .unwrap_or(diameter);
        match tool.get("category").and_then(Value::as_str) {
            Some("end_mill") | Some("corner_radius_end_mill") => {
                let ratio = fin_num(self.rates.get("roughing_depth_ratio"))
                    .filter(|&v| v != 0.0)
                    .unwrap_or(1.0);
                (ratio * diameter).min(flute).max(0.1)
            }
            Some("roughing_end_mill") => (ROUGHING_END_MILL_DEPTH_RATIO * diameter)
                .min(flute)
                .max(0.1),
            _ => flute.max(0.1),
        }
    }

    pub fn width(&self, tool: &Value, facing: bool) -> f64 {
        let cat = tool.get("category").and_then(Value::as_str).unwrap_or("");
        let (rough_r, face_r) = engagement(cat).unwrap_or((None, 0.0));
        let mut ratio = if facing {
            Some(face_r)
        } else {
            rough_r
        };
        if cat == "end_mill" && !facing {
            if let Some(r) = fin_num(self.rates.get("roughing_width_ratio")).filter(|&v| v != 0.0) {
                ratio = Some(r);
            }
        }
        ratio.unwrap_or(0.0) * fin_num(tool.get("diameter_mm")).unwrap_or(0.0)
    }

    pub fn rate(
        &mut self,
        tool: &Value,
        depth: Option<f64>,
        facing: bool,
        reach: Option<f64>,
    ) -> (Option<f64>, f64) {
        let base_ap = self.depth(tool);
        let ap = match depth.filter(|&d| d != 0.0) {
            Some(d) => base_ap.min(d),
            None => base_ap,
        };
        let width = self.width(tool, facing);
        let eff_reach = reach.or(depth);
        let found = self.resolved(tool, Some(width), Some(ap), eff_reach);
        if !self.ok(found.as_ref()) {
            return (None, 0.0);
        }
        let f = found.unwrap();
        let eff_ap = f.ap_mm.filter(|&v| v != 0.0).unwrap_or(ap);
        let eff_w = f.ae_mm.filter(|&v| v != 0.0).unwrap_or(width);
        let mut rate = eff_w * eff_ap * f.feed_mm_min;
        if let Some(rem) = self.removal_limit {
            if rate > rem {
                rate = rem;
            }
        }
        (Some(rate), eff_ap)
    }

    pub fn of(
        &self,
        kinds: &[&str],
        width: Option<f64>,
        reach: Option<f64>,
        wall: Option<f64>,
    ) -> Vec<Value> {
        let mut result = Vec::new();
        for tool in &self.items {
            let cat = tool.get("category").and_then(Value::as_str).unwrap_or("");
            if !kinds.contains(&cat) {
                continue;
            }
            if let Some(w) = width {
                if fin_num(tool.get("diameter_mm")).unwrap_or(0.0) > w + 1e-6 {
                    continue;
                }
            }
            let tool_reach = fin_num(tool.get("reach_mm"));
            if let (Some(r), Some(tr)) = (reach, tool_reach) {
                if tr + 1e-6 < r {
                    continue;
                }
            }
            if let Some(w_h) = wall.filter(|&v| v != 0.0) {
                if wall_reach(tool) + 0.05 < w_h {
                    continue;
                }
            }
            result.push(tool.clone());
        }
        result
    }
}

/// Bulk estimate roughing rate (`cost_pricing.milling_roughing_rate`).
pub fn milling_roughing_rate(
    cutters: Option<&[Value]>,
    cutting: Option<&Value>,
    rates: &Value,
    machine: Option<&Value>,
    group: Option<&str>,
) -> Option<Value> {
    let data = cutting?.get("end_mill")?.as_object()?;
    let _speed = pos_num(data.get("vc_m_min"))?;
    let _feed_ratio = pos_num(data.get("feed_per_tooth_ratio"))?;
    let mills: Vec<&Value> = cutters?
        .iter()
        .filter(|c| {
            c.get("category").and_then(Value::as_str) == Some("end_mill")
                && c.get("source").and_then(Value::as_str) != Some("catalogue")
                && fin_num(c.get("diameter_mm")).unwrap_or(0.0) > 0.0
                && fin_num(c.get("flutes")).unwrap_or(0.0) > 0.0
        })
        .collect();
    let mut best_tool: Option<&Value> = None;
    let mut best_diam = f64::NEG_INFINITY;
    for &c in &mills {
        let d = fin_num(c.get("diameter_mm")).unwrap_or(0.0);
        if best_tool.is_none() || d > best_diam {
            best_tool = Some(c);
            best_diam = d;
        }
    }
    let tool = best_tool?;
    let diameter = fin_num(tool.get("diameter_mm")).unwrap();
    let flutes = fin_num(tool.get("flutes")).unwrap() as i64;
    let w_ratio = fin_num(rates.get("roughing_width_ratio"))
        .filter(|&v| v != 0.0)
        .unwrap_or(0.5);
    let d_ratio = fin_num(rates.get("roughing_depth_ratio"))
        .filter(|&v| v != 0.0)
        .unwrap_or(1.0);
    let reach = fin_num(tool.get("length_of_cut_mm"))
        .filter(|&v| v != 0.0)
        .or_else(|| fin_num(tool.get("flute_mm")).filter(|&v| v != 0.0))
        .or_else(|| fin_num(tool.get("reach_mm")).filter(|&v| v != 0.0));
    let width = w_ratio * diameter;
    let depth = match reach {
        Some(r) => (d_ratio * diameter).min(r),
        None => d_ratio * diameter,
    };
    let opts = ResolveOptions {
        operation: "mill",
        machine,
        group,
        ae_mm: Some(width),
        ap_mm: Some(depth),
        section_mm2: None,
        deflection_limit_mm: fin_num(rates.get("deflection_limit_mm")),
        tolerance_mm: None,
        reach_mm: None,
        chip_thinning: true,
        finishing: false,
    };
    let found = resolve(Some(tool), cutting, &opts)?;
    let feed = found.feed_mm_min;
    let eff_d = found.ap_mm.filter(|&v| v != 0.0).unwrap_or(depth);
    let eff_w = found.ae_mm.filter(|&v| v != 0.0).unwrap_or(width);
    Some(json!({
        "rate_cm3_per_hour": round_dp(feed * eff_w * eff_d * 60.0 / 1000.0, 1),
        "tool_id": tool.get("id").cloned().unwrap_or(Value::Null),
        "diameter_mm": diameter,
        "flutes": flutes,
        "width_mm": round_dp(eff_w, 2),
        "depth_mm": round_dp(eff_d, 2),
        "feed_mm_min": round_dp(feed, 1),
    }))
}
