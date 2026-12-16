//! Hole machining methods, cutter records, reach checks, floor flattening, cost comparison,
//! and hole timing (`milling_hole_methods.py`, `cost_pricing.milling_hole_seconds`, and
//! `milling_catalogue` hole costing).

use std::collections::{BTreeMap, HashMap};
use std::f64::consts::PI;

use serde_json::{json, Map, Value};

use crate::cutting_data::{power_seconds, resolve, Feeds, ResolveOptions};
use crate::end_mill_rule::hole_floor_fits;
use crate::roughing::{
    assumed_tool_life, purchase_rule, tool_purchase_price, LOWEST_PRICE, WHEN_NEEDED,
};
use crate::tapping::tap_cost;
use crate::util::{
    catalogue_tool_group, fin_num, fmt_g, milling_cutting_group, pos_num, round_dp, val_str,
};

pub const DRILL: &str = "drill";
pub const INTERPOLATION: &str = "circular_interpolation";
pub const MISSING: &str = "missing_tool";
pub const DRILL_MATCH_MM: f64 = 0.01;
pub const INTERPOLATION_MAX_TOOL_RATIO: f64 = 0.8;
pub const INTERPOLATION_TIGHT_MAX_TOOL_RATIO: f64 = 0.93;
pub const INTERPOLATION_MIN_DIAMETRAL_CLEARANCE_MM: f64 = 0.35;
pub const HOLDER_CLEARANCE_MM: f64 = 2.0;

pub const FLOOR_ALLOWANCE_MM: f64 = 0.2;
pub const ASSUMED_DRILL_POINT_DEG: f64 = 118.0;
pub const SHANK_CLEARANCE_MM: f64 = 1.0;

pub const DRILL_POINT_RATIO: f64 = 0.3;
pub const PECK_DEPTH_RATIO: f64 = 3.0;
pub const MAX_RADIAL_STEP_RATIO: f64 = 0.4;

pub const ASSUMED_HOLDERS_MM: &[(f64, f64)] = &[
    (7.0, 19.0),
    (10.0, 28.0),
    (13.0, 34.0),
    (16.0, 42.0),
    (20.0, 50.0),
];

pub const TAP_FIELDS: &[&str] = &[
    "thread",
    "pitch_mm",
    "tap_type",
    "hand",
    "tap_drill_mm",
    "lead_length_mm",
    "tolerance",
    "assumed",
];

const TOOL_SUMMARY_KEYS: &[&str] = &[
    "id",
    "category",
    "name",
    "diameter_mm",
    "flute_mm",
    "reach_mm",
    "flutes",
    "tip_angle_deg",
    "tip_diameter_mm",
    "radius_mm",
    "assembly_id",
    "catalogue_id",
    "source",
    "owned",
    "tier",
    "purchase_tools",
    "tool_material",
    "path",
    "spot_drill",
    // The projection, holder and shank of the tool as the job build rule makes it (main 7e603a610, d2o#2277).
    "stickout_mm",
    "holder_diameter_mm",
    "shank_diameter_mm",
    "thread",
    "pitch_mm",
    "tap_type",
    "hand",
    "tap_drill_mm",
    "lead_length_mm",
    "tolerance",
    "assumed",
];

pub fn is_catalogue(tool: &Value) -> bool {
    tool.get("source").and_then(Value::as_str) == Some("catalogue")
        || tool.get("owned").and_then(Value::as_bool) == Some(false)
}

/// The holder diameter of a cutter with no recorded holder (`milling_hole_methods.assumed_holder_diameter`).
pub fn assumed_holder_diameter(cutter_diameter: f64) -> f64 {
    let holder = ASSUMED_HOLDERS_MM
        .iter()
        .find(|&&(shank, _)| cutter_diameter <= shank + 1e-9)
        .map(|&(_, size)| size)
        .unwrap_or(63.0);
    holder.max(cutter_diameter)
}

/// Build one owned cutter record for hole methods (`milling_hole_methods.cutter_record`).
pub fn cutter_record(
    item_id: &str,
    category: &str,
    name: Option<&str>,
    specs: &Value,
    tool_type_name: Option<&str>,
) -> Option<Value> {
    let diameter = pos_num(specs.get("diameter_mm"))?;
    if !matches!(category, "drill_bit" | "end_mill" | "indexable_end_mill") {
        return None;
    }
    let words = format!(
        "{} {}",
        name.unwrap_or(""),
        tool_type_name.unwrap_or("")
    )
    .to_lowercase();
    if category == "drill_bit"
        && (words.contains("centre") || words.contains("center") || words.contains("spot"))
    {
        return None;
    }
    if category == "end_mill"
        && specs
            .get("end_type")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_lowercase()
            != "flat"
    {
        return None;
    }
    let flute_raw = ["length_of_cut_mm", "flute_length_mm", "reach_mm", "max_depth_mm"]
        .iter()
        .find_map(|k| pos_num(specs.get(*k)));
    let projection = ["stickout_mm", "projection_mm"]
        .iter()
        .find_map(|k| pos_num(specs.get(*k)));
    let flute = match (flute_raw, projection) {
        (Some(f), Some(p)) => Some(f.min(p)),
        (f, _) => f,
    };
    let reach = match projection {
        Some(p) => Some(p.max(flute.unwrap_or(0.0))),
        None => flute,
    };
    let flutes = pos_num(specs.get("flutes"))
        .or_else(|| pos_num(specs.get("num_flutes")))
        .or_else(|| pos_num(specs.get("insert_pockets")));
    let out_cat = if category == "indexable_end_mill" {
        "end_mill"
    } else {
        category
    };
    let holder = pos_num(specs.get("holder_diameter_mm"));
    let display_name = name
        .filter(|s| !s.is_empty())
        .or_else(|| tool_type_name.filter(|s| !s.is_empty()))
        .unwrap_or(out_cat);

    let mut map = Map::new();
    map.insert("id".to_string(), json!(item_id));
    map.insert("category".to_string(), json!(out_cat));
    map.insert("name".to_string(), json!(display_name));
    map.insert("diameter_mm".to_string(), json!(round_dp(diameter, 4)));
    map.insert(
        "flute_mm".to_string(),
        flute.map(|v| json!(v)).unwrap_or(Value::Null),
    );
    map.insert(
        "reach_mm".to_string(),
        reach.map(|v| json!(v)).unwrap_or(Value::Null),
    );
    map.insert(
        "flutes".to_string(),
        flutes.map(|v| json!(v as i64)).unwrap_or(Value::Null),
    );
    if let Some(p) = projection {
        map.insert("stickout_mm".to_string(), json!(p));
    }
    if let Some(h) = holder {
        map.insert("holder_diameter_mm".to_string(), json!(h));
    }
    Some(Value::Object(map))
}

/// The engine material key of a part (`milling_hole_methods.material_key`).
pub fn material_key(family: Option<&str>, grade: Option<&str>) -> Option<String> {
    let f = family.unwrap_or("").replace(' ', "_").to_lowercase();
    let g = grade.unwrap_or("").replace(' ', "_").to_lowercase();
    if !f.is_empty() && !g.is_empty() {
        let prefix = format!("{f}_");
        if g.starts_with(&prefix) {
            Some(g)
        } else {
            Some(format!("{f}_{g}"))
        }
    } else if !g.is_empty() {
        Some(g)
    } else {
        None
    }
}

/// Filter cutters whose assembly supports `key` (`milling_hole_methods.cutters_for_material`).
pub fn cutters_for_material(
    cutters: &[Value],
    key: Option<&str>,
    context: Option<&Value>,
) -> Vec<Value> {
    let Some(key) = key.filter(|s| !s.is_empty()) else {
        return cutters.to_vec();
    };
    let mut kept = Vec::new();
    for cutter in cutters {
        let allowed = match cutter.get("materials") {
            None => true,
            Some(Value::Array(arr)) => arr.iter().any(|v| v.as_str() == Some(key)),
            Some(_) => false,
        };
        if !allowed {
            continue;
        }
        if cutter.get("source").and_then(Value::as_str) == Some("catalogue") {
            let mut c = cutter.clone();
            if let Some(obj) = c.as_object_mut() {
                obj.insert("selected_material".to_string(), json!(key));
                if let Some(ctx) = context {
                    if !ctx.is_null() {
                        obj.insert("cost_context".to_string(), ctx.clone());
                    }
                }
            }
            kept.push(c);
        } else {
            kept.push(cutter.clone());
        }
    }
    kept
}

/// Hole length from axial range or depth (`milling_hole_methods.hole_length`).
pub fn hole_length(hole: &Value, axial_range: Option<&[f64]>) -> Option<f64> {
    if let Some(r) = axial_range {
        if r.len() == 2 {
            return Some((r[1] - r[0]).abs());
        }
    }
    pos_num(hole.get("depth"))
}

/// Local reach region radius around hole axis (`milling_hole_methods.local_reach_region`).
pub fn local_reach_region(cutter: &Value, hole_diameter: f64) -> f64 {
    let diameter = pos_num(cutter.get("diameter_mm")).unwrap_or(0.0);
    let holder = pos_num(cutter.get("holder_diameter_mm"))
        .unwrap_or_else(|| assumed_holder_diameter(diameter))
        .max(diameter)
        / 2.0;
    if cutter.get("category").and_then(Value::as_str) == Some("end_mill") {
        (hole_diameter / 2.0 - diameter / 2.0).max(0.0) + holder + HOLDER_CLEARANCE_MM
    } else {
        (hole_diameter / 2.0).max(holder) + HOLDER_CLEARANCE_MM
    }
}

/// The material height that the flutes of a cutter cut (`milling_hole_methods.cutter_flute`).
pub fn cutter_flute(cutter: &Value) -> Option<f64> {
    pos_num(cutter.get("flute_mm")).or_else(|| pos_num(cutter.get("reach_mm")))
}

/// Reach parameter: either absent, a constant depth, or pre-evaluated per-cutter reach map.
#[derive(Debug, Clone, Default)]
pub enum ReachInput {
    #[default]
    None,
    Fixed(f64),
    PerCutter {
        /// Map from `(id, assembly_id)` or fallback index to reach depth.
        by_cutter_key: Vec<(String, String, Option<f64>)>,
        /// Reach for the hypothetical drill probe `{"category": "drill_bit", "diameter_mm": diameter}`.
        drill_probe: Option<f64>,
    },
}

impl ReachInput {
    pub fn resolve_for(&self, cutter: &Value) -> Option<f64> {
        match self {
            ReachInput::None => None,
            ReachInput::Fixed(v) => Some(*v),
            ReachInput::PerCutter { by_cutter_key, .. } => {
                let id = val_str(cutter.get("id"));
                let asm = val_str(cutter.get("assembly_id"));
                by_cutter_key
                    .iter()
                    .find(|(cid, casm, _)| *cid == id && *casm == asm)
                    .and_then(|(_, _, r)| *r)
            }
        }
    }

    pub fn resolve_drill_probe(&self) -> Option<f64> {
        match self {
            ReachInput::None => None,
            ReachInput::Fixed(v) => Some(*v),
            ReachInput::PerCutter { drill_probe, .. } => *drill_probe,
        }
    }

    fn fast_lookup(&self) -> ReachLookup<'_> {
        match self {
            ReachInput::PerCutter { by_cutter_key, .. } if by_cutter_key.len() > 8 => {
                let mut map: HashMap<(&str, &str), Option<f64>> =
                    HashMap::with_capacity(by_cutter_key.len());
                // Preserve first-match semantics of `iter().find(...)`
                for (cid, casm, r) in by_cutter_key {
                    map.entry((cid.as_str(), casm.as_str())).or_insert(*r);
                }
                ReachLookup::Indexed(map)
            }
            _ => ReachLookup::Direct(self),
        }
    }
}

enum ReachLookup<'a> {
    Direct(&'a ReachInput),
    Indexed(HashMap<(&'a str, &'a str), Option<f64>>),
}

impl<'a> ReachLookup<'a> {
    #[inline]
    fn resolve_for(&self, cutter: &Value) -> Option<f64> {
        match self {
            ReachLookup::Direct(input) => input.resolve_for(cutter),
            ReachLookup::Indexed(map) => {
                let id_opt = cutter.get("id");
                let asm_opt = cutter.get("assembly_id");
                if let (Some(id_s), Some(asm_s)) = (
                    match id_opt {
                        None | Some(Value::Null) => Some(""),
                        Some(Value::String(s)) => Some(s.as_str()),
                        _ => None,
                    },
                    match asm_opt {
                        None | Some(Value::Null) => Some(""),
                        Some(Value::String(s)) => Some(s.as_str()),
                        _ => None,
                    },
                ) {
                    map.get(&(id_s, asm_s)).copied().flatten()
                } else {
                    let id = val_str(id_opt);
                    let asm = val_str(asm_opt);
                    map.get(&(id.as_str(), asm.as_str())).copied().flatten()
                }
            }
        }
    }
}

pub fn reach_status(cutter: &Value, length: Option<f64>, reach: Option<f64>) -> &'static str {
    let (Some(flute), Some(len)) = (cutter_flute(cutter), length) else {
        return "not_recorded";
    };
    let deepest = reach.filter(|&r| r != 0.0).unwrap_or(len).max(len);
    let c_reach = pos_num(cutter.get("reach_mm")).unwrap_or(flute);
    if flute >= len - 1e-6 && c_reach >= deepest - 1e-6 {
        "ok"
    } else {
        "short"
    }
}

pub fn cut_of(length: Option<f64>, reach: Option<f64>) -> Option<Value> {
    let len = length?;
    let deepest = reach.filter(|&r| r != 0.0).unwrap_or(len).max(len);
    Some(json!({
        "flute_mm": round_dp(len, 4),
        "reach_mm": round_dp(deepest, 4),
    }))
}

pub fn summarize_tool(cutter: &Value) -> Value {
    let mut map = Map::new();
    if let Some(obj) = cutter.as_object() {
        for &key in TOOL_SUMMARY_KEYS {
            if let Some(val) = obj.get(key) {
                map.insert(key.to_string(), val.clone());
            }
        }
    }
    Value::Object(map)
}

/// Height of the cutting cone of a chamfer mill (`milling_catalogue.chamfer_height`).
pub fn chamfer_height(cutter: &Value, angle: f64) -> f64 {
    if !(angle > 0.0 && angle < 180.0) {
        return 0.0;
    }
    let diameter = fin_num(cutter.get("diameter_mm")).unwrap_or(0.0);
    let tip = fin_num(cutter.get("tip_diameter_mm")).unwrap_or(0.0);
    ((diameter - tip) / 2.0 / (angle / 2.0).to_radians().tan()).max(0.0)
}

fn cut_volume(hole: &Value) -> f64 {
    let diameter = fin_num(hole.get("diameter")).unwrap_or(0.0);
    let depth = fin_num(hole.get("depth")).unwrap_or(0.0);
    if hole.get("method").and_then(Value::as_str) != Some("countersink") {
        return PI / 4.0 * diameter * diameter * depth;
    }
    let big = diameter / 2.0;
    let small = fin_num(hole.get("hole_diameter")).unwrap_or(0.0) / 2.0;
    (PI * depth / 3.0 * (big * big + big * small + small * small) - PI * small * small * depth)
        .max(0.0)
}

/// Machine seconds of one planned hole (`cost_pricing.milling_hole_seconds`).
pub fn milling_hole_seconds(
    hole: &Value,
    cutting: Option<&Value>,
    rates: &Value,
    machine: Option<&Value>,
    group: Option<&str>,
) -> Value {
    let diameter = fin_num(hole.get("diameter")).unwrap_or(0.0);
    let depth = fin_num(hole.get("depth")).unwrap_or(0.0);
    let method = hole.get("method").and_then(Value::as_str);
    let tool = hole
        .get("tool")
        .filter(|v| v.is_object())
        .cloned()
        .unwrap_or_else(|| Value::Object(Map::new()));

    if diameter <= 0.0 || depth <= 0.0 {
        return json!({"seconds": null, "reason": "The hole has no recorded diameter or depth."});
    }
    let Some(cutting_obj) = cutting.and_then(Value::as_object) else {
        return json!({"seconds": null, "reason": "The material has no CNC cutting data."});
    };
    let position = fin_num(rates.get("hole_position_seconds"))
        .unwrap_or(0.0)
        .max(0.0);

    let build_result = |cutting_s: f64,
                        found: &Feeds,
                        retract: f64,
                        extra_assumed: &[&str],
                        extra_fields: Vec<(&str, Value)>|
     -> Value {
        let mut assumed_set: Vec<String> = found.assumed.clone();
        for &a in extra_assumed {
            if !assumed_set.iter().any(|x| x == a) {
                assumed_set.push(a.to_string());
            }
        }
        assumed_set.sort();
        let mut map = Map::new();
        map.insert(
            "seconds".to_string(),
            json!(round_dp(cutting_s + retract + position, 3)),
        );
        map.insert("cutting_seconds".to_string(), json!(round_dp(cutting_s, 3)));
        map.insert("rpm".to_string(), json!(found.rpm.round_ties_even() as i64));
        map.insert(
            "feed_mm_min".to_string(),
            json!(round_dp(found.feed_mm_min, 1)),
        );
        for (k, v) in extra_fields {
            map.insert(k.to_string(), v);
        }
        map.insert(
            "method".to_string(),
            method.map(|s| json!(s)).unwrap_or(Value::Null),
        );
        if !found.limits.is_empty() {
            map.insert("limits".to_string(), json!(found.limits));
        }
        if !assumed_set.is_empty() {
            map.insert("assumed".to_string(), json!(assumed_set));
        }
        Value::Object(map)
    };

    match method {
        Some("drill" | "missing_tool") => {
            let drill = fin_num(tool.get("diameter_mm"))
                .filter(|&v| v != 0.0)
                .unwrap_or(diameter);
            let mut drill_tool = tool.clone();
            if let Some(obj) = drill_tool.as_object_mut() {
                obj.insert("category".to_string(), json!("drill_bit"));
                obj.insert("diameter_mm".to_string(), json!(drill));
            }
            let opts = ResolveOptions {
                operation: "drill",
                machine,
                group,
                ae_mm: None,
                ap_mm: None,
                section_mm2: Some(PI / 4.0 * drill * drill),
                deflection_limit_mm: None,
                tolerance_mm: None,
                reach_mm: None,
                chip_thinning: true,
                finishing: false,
            };
            let Some(found) = resolve(Some(&drill_tool), cutting, &opts) else {
                return json!({"seconds": null, "reason": "The material has no drill cutting data."});
            };
            let length = depth + DRILL_POINT_RATIO * drill;
            let cutting_s = length / found.feed_mm_min * 60.0;
            let pecks = if depth > PECK_DEPTH_RATIO * drill {
                (depth / drill).ceil() as i64
            } else {
                0
            };
            let retract = (pecks as f64)
                * fin_num(rates.get("peck_retract_seconds"))
                    .unwrap_or(0.0)
                    .max(0.0);
            build_result(cutting_s, &found, retract, &[], vec![("pecks", json!(pecks))])
        }
        Some("circular_interpolation") => {
            let data = cutting_obj.get("end_mill").and_then(Value::as_object);
            let pitch_ratio = data.and_then(|d| pos_num(d.get("helix_pitch_ratio")));
            let mill = fin_num(tool.get("diameter_mm"));
            let flutes = fin_num(tool.get("flutes"));
            let mut mill_tool = tool.clone();
            if let Some(obj) = mill_tool.as_object_mut() {
                if obj
                    .get("category")
                    .and_then(Value::as_str)
                    .map_or(true, |s| s.is_empty())
                {
                    obj.insert("category".to_string(), json!("end_mill"));
                }
            }
            let opts = ResolveOptions {
                operation: "mill",
                machine,
                group,
                ae_mm: None,
                ap_mm: None,
                section_mm2: None,
                deflection_limit_mm: None,
                tolerance_mm: None,
                reach_mm: None,
                chip_thinning: true,
                finishing: false,
            };
            let found = resolve(Some(&mill_tool), cutting, &opts);
            let has_vc = data.and_then(|d| pos_num(d.get("vc_m_min"))).is_some();
            let has_fpt = data
                .and_then(|d| pos_num(d.get("feed_per_tooth_ratio")))
                .is_some();
            if !has_vc || !has_fpt || pitch_ratio.is_none() {
                return json!({"seconds": null, "reason": "The material has no end mill cutting data."});
            }
            let (Some(mill), Some(flutes)) = (mill, flutes) else {
                return json!({"seconds": null, "reason": "The end mill has no recorded diameter or number of flutes."});
            };
            if mill <= 0.0 || flutes <= 0.0 {
                return json!({"seconds": null, "reason": "The end mill has no recorded diameter or number of flutes."});
            }
            if mill >= diameter {
                return json!({"seconds": null, "reason": "The end mill diameter is not smaller than the hole diameter."});
            }
            let Some(found) = found else {
                return json!({"seconds": null, "reason": "The end mill has no recorded diameter or number of flutes."});
            };
            let through = hole
                .get("through")
                .and_then(Value::as_bool)
                .unwrap_or(false);
            let length = depth + if through { DRILL_POINT_RATIO * mill } else { 0.0 };
            let turns = (length / (pitch_ratio.unwrap() * mill)).ceil() as i64 + 1;
            let passes = (((diameter - mill) / 2.0) / (MAX_RADIAL_STEP_RATIO * mill))
                .ceil()
                .max(1.0) as i64;
            let mut path = 0.0;
            for index in 1..=passes {
                let circle_d =
                    mill + (diameter - mill) * (index as f64) / (passes as f64) - mill;
                path += (turns as f64) * PI * circle_d;
            }
            let (least, p_assumed) =
                power_seconds(PI / 4.0 * diameter * diameter * depth, machine, group);
            let cutting_s = path / found.feed_mm_min * 60.0;
            if least > cutting_s {
                let extra_a: &[&str] = if p_assumed {
                    &["spindle_power_kw"]
                } else {
                    &[]
                };
                build_result(
                    least,
                    &found,
                    0.0,
                    extra_a,
                    vec![
                        ("passes", json!(passes)),
                        ("turns", json!(turns)),
                        ("power_limited", json!(true)),
                    ],
                )
            } else {
                build_result(
                    cutting_s,
                    &found,
                    0.0,
                    &[],
                    vec![("passes", json!(passes)), ("turns", json!(turns))],
                )
            }
        }
        Some("countersink") => {
            let data = cutting_obj.get("end_mill").and_then(Value::as_object);
            let has_vc = data.and_then(|d| pos_num(d.get("vc_m_min"))).is_some();
            let has_fpt = data
                .and_then(|d| pos_num(d.get("feed_per_tooth_ratio")))
                .is_some();
            if !has_vc || !has_fpt {
                return json!({"seconds": null, "reason": "The material has no end mill cutting data."});
            }
            let mill = fin_num(tool.get("diameter_mm"));
            let raw_flutes = fin_num(tool.get("flutes")).or_else(|| fin_num(tool.get("num_flutes")));
            let mut cs_tool = tool.clone();
            if let Some(obj) = cs_tool.as_object_mut() {
                if obj
                    .get("category")
                    .and_then(Value::as_str)
                    .map_or(true, |s| s.is_empty())
                {
                    obj.insert("category".to_string(), json!("chamfer_mill"));
                }
                if !raw_flutes.is_some_and(|f| f > 0.0) {
                    obj.insert("flutes".to_string(), json!(2));
                }
            }
            let flutes = raw_flutes.filter(|&f| f > 0.0).or(Some(2.0));
            let opts = ResolveOptions {
                operation: "mill",
                machine,
                group,
                ae_mm: None,
                ap_mm: None,
                section_mm2: None,
                deflection_limit_mm: None,
                tolerance_mm: None,
                reach_mm: None,
                chip_thinning: true,
                finishing: false,
            };
            let found = resolve(Some(&cs_tool), cutting, &opts);
            let (Some(mill), Some(flutes), Some(found)) = (mill, flutes, found) else {
                return json!({"seconds": null, "reason": "The chamfer mill has no recorded diameter or number of flutes."});
            };
            if mill <= 0.0 || flutes <= 0.0 {
                return json!({"seconds": null, "reason": "The chamfer mill has no recorded diameter or number of flutes."});
            }
            let mut cutting_s = depth / found.feed_mm_min * 60.0;
            if tool.get("path").and_then(Value::as_str) == Some("circular") {
                let angle = fin_num(tool.get("tip_angle_deg"))
                    .filter(|&v| v != 0.0)
                    .unwrap_or(90.0);
                let ch = chamfer_height(&tool, angle).max(0.1);
                let levels = (depth / ch).ceil().max(1.0);
                cutting_s += levels * PI * diameter / found.feed_mm_min * 60.0;
            }
            let vol = cut_volume(&json!({
                "method": "countersink",
                "diameter": diameter,
                "depth": depth,
                "hole_diameter": hole.get("hole_diameter").cloned().unwrap_or(Value::Null),
            }));
            let (least, p_assumed) = power_seconds(vol, machine, group);
            if least > cutting_s {
                let extra_a: &[&str] = if p_assumed {
                    &["spindle_power_kw"]
                } else {
                    &[]
                };
                build_result(
                    least,
                    &found,
                    0.0,
                    extra_a,
                    vec![("power_limited", json!(true))],
                )
            } else {
                build_result(cutting_s, &found, 0.0, &[], vec![])
            }
        }
        _ => json!({"seconds": null, "reason": "The hole has no milling method."}),
    }
}

/// Time of all planned holes of a part (`cost_pricing.milling_holes_time`).
pub fn milling_holes_time(
    holes: &[Value],
    rates: &Value,
    group: Option<&str>,
    machine: Option<&Value>,
) -> Option<Value> {
    let planned: Vec<&Value> = holes.iter().filter(|h| h.is_object()).collect();
    if planned.is_empty() {
        return None;
    }
    let cutting = group.and_then(|g| {
        rates
            .get("cutting_data")
            .and_then(|cd| cd.get("groups"))
            .and_then(|gr| gr.get(g))
    });
    let mut timed: Vec<Value> = Vec::new();
    let mut untimed: Vec<Value> = Vec::new();
    let mut removed = 0.0;

    for hole in planned {
        let mut result = milling_hole_seconds(hole, cutting, rates, machine, group);
        let floor = hole.get("floor_tool").filter(|v| v.is_object());
        if let (Some(floor_tool), Some(sec), Some(floor_mm)) = (
            floor,
            fin_num(result.get("seconds")),
            fin_num(hole.get("floor_mm")).filter(|&v| v != 0.0),
        ) {
            let mut floor_hole = hole.clone();
            if let Some(obj) = floor_hole.as_object_mut() {
                obj.insert("method".to_string(), json!("circular_interpolation"));
                obj.insert("tool".to_string(), floor_tool.clone());
                obj.insert("depth".to_string(), json!(floor_mm));
                obj.insert("through".to_string(), json!(false));
            }
            let extra = milling_hole_seconds(&floor_hole, cutting, rates, machine, group);
            if let Some(extra_s) = fin_num(extra.get("seconds")) {
                if let Some(obj) = result.as_object_mut() {
                    obj.insert("seconds".to_string(), json!(round_dp(sec + extra_s, 3)));
                    obj.insert("floor_seconds".to_string(), json!(extra_s));
                }
            }
        }
        let mut row = Map::new();
        row.insert("id".to_string(), hole.get("id").cloned().unwrap_or(Value::Null));
        row.insert(
            "diameter".to_string(),
            hole.get("diameter").cloned().unwrap_or(Value::Null),
        );
        row.insert(
            "depth".to_string(),
            hole.get("depth").cloned().unwrap_or(Value::Null),
        );
        if let Some(res_obj) = result.as_object() {
            for (k, v) in res_obj {
                row.insert(k.clone(), v.clone());
            }
        }
        let has_sec = fin_num(result.get("seconds")).is_some();
        if has_sec {
            if let Some(tool) = hole.get("tool").and_then(Value::as_object) {
                if let Some(tid) = tool.get("id").filter(|v| !v.is_null()) {
                    row.insert("tool_id".to_string(), tid.clone());
                    row.insert(
                        "tool_category".to_string(),
                        tool.get("category").cloned().unwrap_or(Value::Null),
                    );
                    row.insert(
                        "tool_diameter_mm".to_string(),
                        tool.get("diameter_mm").cloned().unwrap_or(Value::Null),
                    );
                    if let Some(cid) = tool.get("catalogue_id").filter(|v| !v.is_null()) {
                        row.insert("catalogue_id".to_string(), cid.clone());
                    }
                }
            }
            removed += cut_volume(hole);
            timed.push(Value::Object(row));
        } else {
            untimed.push(Value::Object(row));
        }
    }
    let total_sec: f64 = timed
        .iter()
        .filter_map(|r| fin_num(r.get("seconds")))
        .sum();
    let untimed_reason = if group.is_none() {
        Some("The material family has no CNC cutting group.".to_string())
    } else {
        untimed
            .first()
            .and_then(|r| r.get("reason"))
            .and_then(Value::as_str)
            .map(str::to_string)
    };
    Some(json!({
        "group": group,
        "seconds": round_dp(total_sec, 3),
        "timed": timed,
        "untimed": untimed,
        "removed_volume_mm3": round_dp(removed, 3),
        "untimed_reason": untimed_reason,
    }))
}

/// Machining cost plus consumed tool share (`milling_catalogue.cutter_cost`).
pub fn cutter_cost(
    tool: &Value,
    material: Option<&str>,
    depth: f64,
    hole_diameter: Option<f64>,
    context: Option<&Value>,
    timed_only: bool,
) -> Option<f64> {
    let ctx = tool
        .get("cost_context")
        .filter(|v| v.is_object())
        .or(context);
    let family = ctx
        .and_then(|c| c.get("materials"))
        .and_then(Value::as_array)
        .and_then(|grades| {
            grades.iter().find_map(|g| {
                if g.get("engine_material_key").and_then(Value::as_str) == material {
                    g.get("family").and_then(Value::as_str)
                } else {
                    None
                }
            })
        });
    let empty_rates = Value::Object(Map::new());
    let rates = ctx.and_then(|c| c.get("rates")).unwrap_or(&empty_rates);
    let group = milling_cutting_group(family);
    let cutting = rates
        .get("cutting_data")
        .and_then(|cd| cd.get("groups"))
        .and_then(|gr| gr.get(group));
    let machine = ctx.and_then(|c| c.get("machine"));

    if tool.get("category").and_then(Value::as_str) == Some("tap") {
        return tap_cost(tool, cutting, rates, ctx, family, Some(group), depth, timed_only);
    }

    let kind = if tool.get("category").and_then(Value::as_str) == Some("drill_bit") {
        "drill"
    } else {
        "end_mill"
    };
    let seconds = if let Some(hd) = hole_diameter.filter(|&v| v > 0.0) {
        let timing = milling_hole_seconds(
            &json!({
                "diameter": hd,
                "depth": depth.max(0.001),
                "method": if kind == "drill" { DRILL } else { INTERPOLATION },
                "tool": tool,
            }),
            cutting,
            rates,
            machine,
            Some(group),
        );
        fin_num(timing.get("seconds"))
    } else if kind != "drill" {
        let diameter = fin_num(tool.get("diameter_mm")).unwrap_or(0.0);
        let ap = depth.max(0.001).min(diameter / 2.0);
        let opts = ResolveOptions {
            operation: "mill",
            machine,
            group: Some(group),
            ae_mm: Some(diameter),
            ap_mm: Some(ap),
            section_mm2: None,
            deflection_limit_mm: pos_num(rates.get("deflection_limit_mm")),
            tolerance_mm: None,
            reach_mm: Some(depth),
            chip_thinning: true,
            finishing: false,
        };
        let found = resolve(Some(tool), cutting, &opts);
        found.and_then(|f| {
            let rate = f.ae_mm.filter(|&v| v != 0.0).unwrap_or(diameter)
                * f.ap_mm.filter(|&v| v != 0.0).unwrap_or(ap)
                * f.feed_mm_min;
            if rate > 0.0 {
                Some(60.0 / rate)
            } else {
                None
            }
        })
    } else {
        None
    };

    let unit_price = fin_num(tool.get("price_inr")).unwrap_or(0.0)
        / fin_num(tool.get("pack_qty")).unwrap_or(1.0).max(1.0);
    let iso = catalogue_tool_group(family).unwrap_or("");
    let life_key = format!(
        "{}:{}",
        if kind == "drill" {
            "twist_drill"
        } else {
            "end_mill"
        },
        iso
    );
    let minutes = ctx
        .and_then(|c| c.get("life"))
        .and_then(|l| l.get("minutes"))
        .and_then(|m| fin_num(m.get(&life_key)))
        .filter(|&v| v > 0.0);

    match (seconds, minutes) {
        (Some(sec), Some(min)) => {
            let hourly = fin_num(rates.get("rate_per_hour")).unwrap_or(0.0)
                + fin_num(rates.get("labor_rate_per_hour")).unwrap_or(0.0);
            Some(sec / 60.0 * (hourly / 60.0 + unit_price / min))
        }
        _ => {
            if timed_only {
                None
            } else {
                Some(unit_price)
            }
        }
    }
}

/// Cost of one hole with this tool (`milling_catalogue.hole_cost`).
pub fn hole_cost(
    tool: &Value,
    diameter: f64,
    depth: f64,
    method: &str,
    material: Option<&str>,
    context: Option<&Value>,
    through: bool,
    detail: Option<&mut Map<String, Value>>,
) -> Option<f64> {
    let ctx = tool
        .get("cost_context")
        .filter(|v| v.is_object())
        .or(context);
    let family = ctx
        .and_then(|c| c.get("materials"))
        .and_then(Value::as_array)
        .and_then(|grades| {
            grades.iter().find_map(|g| {
                if g.get("engine_material_key").and_then(Value::as_str) == material {
                    g.get("family").and_then(Value::as_str)
                } else {
                    None
                }
            })
        });
    let empty_rates = Value::Object(Map::new());
    let rates = ctx.and_then(|c| c.get("rates")).unwrap_or(&empty_rates);
    let group = milling_cutting_group(family);
    let cutting = rates
        .get("cutting_data")
        .and_then(|cd| cd.get("groups"))
        .and_then(|gr| gr.get(group));
    let timing = milling_hole_seconds(
        &json!({
            "diameter": diameter,
            "depth": depth.max(0.001),
            "method": method,
            "tool": tool,
            "through": through,
        }),
        cutting,
        rates,
        ctx.and_then(|c| c.get("machine")),
        Some(group),
    );
    let seconds = fin_num(timing.get("seconds"))?;
    let iso = catalogue_tool_group(family);
    let kind = if tool.get("category").and_then(Value::as_str) == Some("drill_bit") {
        "twist_drill"
    } else {
        "end_mill"
    };
    let life_key = format!("{kind}:{}", iso.unwrap_or(""));
    let life = ctx
        .and_then(|c| c.get("life"))
        .and_then(|l| l.get("minutes"))
        .and_then(|m| pos_num(m.get(&life_key)))
        .or_else(|| assumed_tool_life("end_mill", iso))
        .unwrap_or(60.0);
    let unit_price = fin_num(tool.get("price_inr")).unwrap_or(0.0)
        / fin_num(tool.get("pack_qty")).unwrap_or(1.0).max(1.0);
    let hourly = fin_num(rates.get("rate_per_hour")).unwrap_or(0.0)
        + fin_num(rates.get("labor_rate_per_hour")).unwrap_or(0.0);
    let cutting_s = fin_num(timing.get("cutting_seconds"))
        .filter(|&v| v != 0.0)
        .unwrap_or(seconds);
    let wear = cutting_s / 60.0 * unit_price / life;
    if let Some(d) = detail {
        d.insert("seconds".to_string(), json!(round_dp(seconds, 3)));
        d.insert("wear_inr".to_string(), json!(round_dp(wear, 4)));
    }
    Some(seconds / 3600.0 * hourly + wear)
}

/// Owned or catalogue tool by the purchase rule (`milling_catalogue.choose_purchase`).
pub fn choose_purchase<'a>(
    owned_choice: Option<&'a Value>,
    bought_choice: Option<&'a Value>,
    context: Option<&Value>,
    material: Option<&str>,
    depth: f64,
    hole_diameter: Option<f64>,
    units: f64,
) -> Option<&'a Value> {
    let (Some(o), Some(b)) = (owned_choice, bought_choice) else {
        return owned_choice.or(bought_choice);
    };
    let rule = purchase_rule(context);
    if rule == WHEN_NEEDED {
        return Some(o);
    }
    let oc = cutter_cost(o, material, depth, hole_diameter, context, true);
    let bc = cutter_cost(b, material, depth, hole_diameter, context, true);
    let (Some(oc), Some(bc)) = (oc, bc) else {
        return Some(o);
    };
    let saving = oc - bc;
    if rule == LOWEST_PRICE {
        return Some(if saving > 1e-9 { b } else { o });
    }
    if saving > 1e-9 && saving * units.max(1.0) >= tool_purchase_price(b) {
        Some(b)
    } else {
        Some(o)
    }
}

/// Select best cutter from candidates (`milling_catalogue.best_cutter`).
pub fn best_cutter<'a>(
    cutters: &'a [Value],
    material: Option<&str>,
    depth: f64,
    hole_diameter: Option<f64>,
    prefer_largest: bool,
    units: f64,
    rule_override: Option<&str>,
) -> Option<&'a Value> {
    let owned: Vec<&Value> = cutters.iter().filter(|t| !is_catalogue(t)).collect();
    let market: Vec<&Value> = cutters.iter().filter(|t| is_catalogue(t)).collect();
    let owned_choice = if owned.is_empty() {
        None
    } else if prefer_largest {
        owned.into_iter().max_by(|a, b| {
            fin_num(a.get("diameter_mm"))
                .unwrap_or(0.0)
                .total_cmp(&fin_num(b.get("diameter_mm")).unwrap_or(0.0))
        })
    } else {
        owned.into_iter().min_by(|a, b| {
            fin_num(a.get("diameter_mm"))
                .unwrap_or(0.0)
                .total_cmp(&fin_num(b.get("diameter_mm")).unwrap_or(0.0))
        })
    };
    let mut bought_best: Option<(f64, String, &'a Value)> = None;
    for &t in &market {
        let c = cutter_cost(t, material, depth, hole_diameter, None, false)
            .unwrap_or(f64::INFINITY);
        let id = val_str(t.get("id"));
        let replace = match &bought_best {
            None => true,
            Some((bc, bid, _)) => {
                c.total_cmp(bc).then_with(|| id.cmp(bid)) == std::cmp::Ordering::Less
            }
        };
        if replace {
            bought_best = Some((c, id, t));
        }
    }
    let bought_choice = bought_best.map(|(_, _, t)| t);
    let base_ctx = market
        .iter()
        .find_map(|t| t.get("cost_context").filter(|v| v.is_object()));
    let overridden_ctx = rule_override.map(|r| {
        let mut m = base_ctx
            .and_then(Value::as_object)
            .cloned()
            .unwrap_or_default();
        m.insert("purchase_rule".to_string(), json!(r));
        Value::Object(m)
    });
    let eff_ctx = overridden_ctx.as_ref().or(base_ctx);
    choose_purchase(
        owned_choice,
        bought_choice,
        eff_ctx,
        material,
        depth,
        hole_diameter,
        units,
    )
}

/// The method, cutter, and reach check of one hole (`milling_hole_methods.hole_method`).
pub fn hole_method(
    diameter: f64,
    length: Option<f64>,
    cutters: &[Value],
    context: Option<&Value>,
    not_assembled: &[Value],
    reach: &ReachInput,
    mill_first: bool,
) -> Value {
    let owned: Vec<Value> = cutters.iter().filter(|c| !is_catalogue(c)).cloned().collect();
    let market: Vec<Value> = cutters.iter().filter(|c| is_catalogue(c)).cloned().collect();

    if !market.is_empty() {
        let method = hole_method(
            diameter,
            length,
            &owned,
            context,
            not_assembled,
            reach,
            mill_first,
        );
        if method.get("method").and_then(Value::as_str) != Some(MISSING)
            && purchase_rule(context) == WHEN_NEEDED
        {
            return method;
        }
        let routes = if mill_first {
            [("end_mill", INTERPOLATION), ("drill_bit", DRILL)]
        } else {
            [("drill_bit", DRILL), ("end_mill", INTERPOLATION)]
        };
        let reach_lookup = reach.fast_lookup();
        let sel_mat = market[0].get("selected_material").and_then(Value::as_str);
        let mut bought: Option<(Value, Value)> = None;
        for (category, route) in routes {
            let fitting: Vec<Value> = market
                .iter()
                .filter(|c| {
                    if c.get("category").and_then(Value::as_str) != Some(category) {
                        return false;
                    }
                    let cd = fin_num(c.get("diameter_mm")).unwrap_or(0.0);
                    let size_ok = if category == "drill_bit" {
                        (cd - diameter).abs() <= DRILL_MATCH_MM
                    } else {
                        cd <= diameter * INTERPOLATION_MAX_TOOL_RATIO + 1e-9
                    };
                    size_ok && reach_status(c, length, reach_lookup.resolve_for(c)) == "ok"
                })
                .cloned()
                .collect();
            if let Some(chosen) = best_cutter(
                &fitting,
                sel_mat,
                length.filter(|&v| v != 0.0).unwrap_or(1.0),
                Some(diameter),
                true,
                1.0,
                None,
            ) {
                let mut m = Map::new();
                m.insert("method".to_string(), json!(route));
                m.insert("tool".to_string(), summarize_tool(chosen));
                m.insert("reach".to_string(), json!("ok"));
                if let Some(cut) = cut_of(length, reach_lookup.resolve_for(chosen)) {
                    m.insert("cut".to_string(), cut);
                }
                bought = Some((Value::Object(m), chosen.clone()));
                break;
            }
        }
        if method.get("method").and_then(Value::as_str) == Some(MISSING) {
            return bought.map(|(m, _)| m).unwrap_or(method);
        }
        let Some((bought_result, bought_cutter)) = bought else {
            return method;
        };
        let method_tool_id = method.get("tool").and_then(|t| t.get("id"));
        let owned_tool = owned.iter().find(|c| c.get("id") == method_tool_id);
        let eff_ctx = context.or_else(|| bought_cutter.get("cost_context"));
        let chosen = owned_tool.and_then(|ot| {
            choose_purchase(
                Some(ot),
                Some(&bought_cutter),
                eff_ctx,
                sel_mat,
                length.filter(|&v| v != 0.0).unwrap_or(1.0),
                Some(diameter),
                1.0,
            )
        });
        if chosen.map_or(false, |c| std::ptr::eq(c, &bought_cutter)) {
            return bought_result;
        }
        return method;
    }

    let reach_lookup = reach.fast_lookup();

    let mut drills: Vec<(&Value, Option<f64>, bool, f64)> = cutters
        .iter()
        .filter(|c| {
            c.get("category").and_then(Value::as_str) == Some("drill_bit")
                && (fin_num(c.get("diameter_mm")).unwrap_or(0.0) - diameter).abs()
                    <= DRILL_MATCH_MM
        })
        .map(|c| {
            let r = reach_lookup.resolve_for(c);
            let is_short = reach_status(c, length, r) == "short";
            let reach_mm = fin_num(c.get("reach_mm")).unwrap_or(0.0);
            (c, r, is_short, reach_mm)
        })
        .collect();
    drills.sort_by(|a, b| a.2.cmp(&b.2).then_with(|| (-a.3).total_cmp(&(-b.3))));

    let tight_max_dia = (diameter * INTERPOLATION_TIGHT_MAX_TOOL_RATIO)
        .min(diameter - INTERPOLATION_MIN_DIAMETRAL_CLEARANCE_MM);
    let mut mills: Vec<&Value> = Vec::new();
    let mut tight_mills: Vec<&Value> = Vec::new();
    for c in cutters {
        if c.get("category").and_then(Value::as_str) != Some("end_mill") {
            continue;
        }
        let cd = fin_num(c.get("diameter_mm")).unwrap_or(0.0);
        if cd <= diameter * INTERPOLATION_MAX_TOOL_RATIO + 1e-9 {
            mills.push(c);
        } else if cd > 0.0 && cd <= tight_max_dia + 1e-9 {
            tight_mills.push(c);
        }
    }
    mills.sort_by(|a, b| {
        let da = fin_num(a.get("diameter_mm")).unwrap_or(0.0);
        let db = fin_num(b.get("diameter_mm")).unwrap_or(0.0);
        (-da).total_cmp(&(-db))
    });
    tight_mills.sort_by(|a, b| {
        let da = fin_num(a.get("diameter_mm")).unwrap_or(0.0);
        let db = fin_num(b.get("diameter_mm")).unwrap_or(0.0);
        (-da).total_cmp(&(-db))
    });

    let mut short: Vec<&Value> = Vec::new();
    let order = if mill_first {
        ["mill", "drill"]
    } else {
        ["drill", "mill"]
    };
    for kind in order {
        if kind == "drill" && !drills.is_empty() {
            let (d0, r, _, _) = drills[0];
            let status = reach_status(d0, length, r);
            if status != "short" {
                let mut m = Map::new();
                m.insert("method".to_string(), json!(DRILL));
                m.insert("tool".to_string(), summarize_tool(d0));
                m.insert("reach".to_string(), json!(status));
                if let Some(cut) = cut_of(length, r) {
                    m.insert("cut".to_string(), cut);
                }
                return Value::Object(m);
            }
            short.push(d0);
        }
        if kind == "mill" {
            for &mill in &mills {
                let r = reach_lookup.resolve_for(mill);
                let status = reach_status(mill, length, r);
                if status != "short" {
                    let mut m = Map::new();
                    m.insert("method".to_string(), json!(INTERPOLATION));
                    m.insert("tool".to_string(), summarize_tool(mill));
                    m.insert("reach".to_string(), json!(status));
                    if let Some(cut) = cut_of(length, r) {
                        m.insert("cut".to_string(), cut);
                    }
                    return Value::Object(m);
                }
                short.push(mill);
            }
        }
    }
    for &mill in &tight_mills {
        let r = reach_lookup.resolve_for(mill);
        let status = reach_status(mill, length, r);
        if status != "short" {
            let mut m = Map::new();
            m.insert("method".to_string(), json!(INTERPOLATION));
            m.insert("tool".to_string(), summarize_tool(mill));
            m.insert("reach".to_string(), json!(status));
            if let Some(cut) = cut_of(length, r) {
                m.insert("cut".to_string(), cut);
            }
            return Value::Object(m);
        }
        short.push(mill);
    }

    let probe_reach = reach.resolve_drill_probe();
    let deepest_raw = probe_reach.unwrap_or(0.0).max(length.unwrap_or(0.0));
    let deepest = if deepest_raw > 0.0 {
        Some(deepest_raw)
    } else {
        None
    };
    let mut needed = Map::new();
    needed.insert("category".to_string(), json!("drill_bit"));
    needed.insert("diameter_mm".to_string(), json!(round_dp(diameter, 4)));
    needed.insert(
        "reach_mm".to_string(),
        deepest.map(|v| json!(round_dp(v, 3))).unwrap_or(Value::Null),
    );
    if let (Some(len), Some(dep)) = (length, deepest) {
        if len > 0.0 && dep > len + 1e-6 {
            needed.insert("flute_mm".to_string(), json!(round_dp(len, 3)));
        }
    }
    let catalogue_checked = context.map_or(false, |c| {
        c.as_object().map_or(false, |o| !o.is_empty())
    });
    if let Some(ctx) = context.filter(|_| catalogue_checked) {
        needed.insert("catalogue_checked".to_string(), json!(true));
        needed.insert(
            "profile_incomplete".to_string(),
            json!(ctx
                .get("profile_incomplete")
                .and_then(Value::as_bool)
                .unwrap_or(false)),
        );
    }

    let stored = not_assembled.iter().find(|item| {
        item.get("category").and_then(Value::as_str) == Some("drill_bit")
            && (fin_num(item.get("diameter_mm")).unwrap_or(0.0) - diameter).abs() <= DRILL_MATCH_MM
    });
    let source = if catalogue_checked {
        "that we have or can buy"
    } else {
        "that we have"
    };
    let reason = if !short.is_empty()
        && length.map_or(false, |l| l > 0.0)
        && deepest.map_or(false, |d| d > length.unwrap() + 1e-6)
    {
        format!(
            "The hole floor is {} mm below the material above it. No Ø{} mm drill or end mill {} reaches it with {} mm of flute.",
            fmt_g(deepest.unwrap()),
            fmt_g(diameter),
            source,
            fmt_g(length.unwrap())
        )
    } else if !short.is_empty() && length.map_or(false, |l| l > 0.0) {
        format!(
            "No Ø{} mm drill or end mill {} is as long as the hole ({} mm).",
            fmt_g(diameter),
            source,
            fmt_g(length.unwrap())
        )
    } else if let Some(st) = stored {
        format!(
            "We have a Ø{} mm drill in the store, but cannot use it now: {}",
            fmt_g(diameter),
            val_str(st.get("reason"))
        )
    } else {
        format!(
            "We do not have a Ø{} mm drill or a flat end mill of Ø{} mm or less.",
            fmt_g(diameter),
            fmt_g(diameter * INTERPOLATION_MAX_TOOL_RATIO)
        )
    };

    json!({
        "method": MISSING,
        "tool": null,
        "needed_tool": Value::Object(needed),
        "reach": if !short.is_empty() { json!("short") } else { Value::Null },
        "reason": reason,
    })
}

/// Height of the cone that a drill point leaves at a flat floor (`milling_hole_methods.floor_cone_mm`).
pub fn floor_cone_mm(diameter: f64, drill: Option<&Value>) -> f64 {
    let point = drill
        .and_then(|d| {
            pos_num(d.get("tip_angle_deg")).or_else(|| pos_num(d.get("point_angle_deg")))
        })
        .filter(|&p| p < 180.0)
        .unwrap_or(ASSUMED_DRILL_POINT_DEG);
    diameter / 2.0 / (point / 2.0).to_radians().tan()
}

fn in_hole(cutter: &Value, diameter: f64) -> Value {
    let shank = pos_num(cutter.get("shank_diameter_mm"));
    let projection = pos_num(cutter.get("stickout_mm"));
    if let (Some(sh), Some(pr)) = (shank, projection) {
        if sh <= diameter - SHANK_CLEARANCE_MM + 1e-9
            && pr > pos_num(cutter.get("reach_mm")).unwrap_or(0.0)
        {
            let mut c = cutter.clone();
            if let Some(obj) = c.as_object_mut() {
                obj.insert("reach_mm".to_string(), json!(pr));
            }
            return c;
        }
    }
    cutter.clone()
}

/// The end mill that flattens the floor of a drilled hole (`milling_hole_methods.floor_method`).
pub fn floor_method(
    diameter: f64,
    depth: Option<f64>,
    drill: Option<&Value>,
    cutters: &[Value],
    context: Option<&Value>,
    not_assembled: &[Value],
    reach: &ReachInput,
) -> Option<Value> {
    let cone = round_dp(floor_cone_mm(diameter, drill) + FLOOR_ALLOWANCE_MM, 3);
    let mills: Vec<Value> = cutters
        .iter()
        .filter(|c| {
            c.get("category").and_then(Value::as_str) == Some("end_mill")
                && hole_floor_fits(c, diameter, depth)
        })
        .map(|c| in_hole(c, diameter))
        .collect();
    if mills.is_empty() {
        return None;
    }
    let eff_reach = match reach {
        ReachInput::None => match depth {
            Some(d) => ReachInput::Fixed(d),
            None => ReachInput::None,
        },
        other => other.clone(),
    };
    let mut found = hole_method(
        diameter,
        Some(cone),
        &mills,
        context,
        not_assembled,
        &eff_reach,
        true,
    );
    if found.get("method").and_then(Value::as_str) == Some(INTERPOLATION) {
        if let Some(obj) = found.as_object_mut() {
            obj.insert("floor_mm".to_string(), json!(cone));
        }
        Some(found)
    } else {
        None
    }
}

fn find_record<'a>(found: Option<&Value>, cutters: &'a [Value]) -> Option<Value> {
    let tool = found?.get("tool").filter(|v| v.is_object())?;
    let tid = tool.get("id");
    let tasm = tool.get("assembly_id");
    cutters
        .iter()
        .find(|c| c.get("id") == tid && c.get("assembly_id") == tasm)
        .cloned()
        .or_else(|| Some(tool.clone()))
}

/// Choose between drilling and circular interpolation by lower total cost (`milling_hole_methods.cheaper_hole_method`).
#[allow(clippy::too_many_arguments)]
pub fn cheaper_hole_method(
    diameter: f64,
    length: Option<f64>,
    cutters: &[Value],
    context: Option<&Value>,
    not_assembled: &[Value],
    reach: &ReachInput,
    floor: bool,
    floor_mills: Option<&[Value]>,
    through: bool,
    material: Option<&str>,
) -> Value {
    let drills: Vec<Value> = cutters
        .iter()
        .filter(|c| c.get("category").and_then(Value::as_str) == Some("drill_bit"))
        .cloned()
        .collect();
    let mills: Vec<Value> = cutters
        .iter()
        .filter(|c| c.get("category").and_then(Value::as_str) == Some("end_mill"))
        .cloned()
        .collect();

    let drill_res = hole_method(
        diameter,
        length,
        &drills,
        context,
        not_assembled,
        reach,
        false,
    );
    let mut drill = if drill_res.get("method").and_then(Value::as_str) == Some(MISSING) {
        None
    } else {
        Some(drill_res)
    };
    if let Some(ref mut d) = drill {
        if floor {
            let fm_slice = floor_mills.unwrap_or(&mills);
            let found = floor_method(
                diameter,
                length,
                d.get("tool"),
                fm_slice,
                context,
                not_assembled,
                reach,
            );
            if let Some(obj) = d.as_object_mut() {
                if let Some(f) = found {
                    obj.insert("floor_tool".to_string(), f["tool"].clone());
                    obj.insert("floor_mm".to_string(), f["floor_mm"].clone());
                } else {
                    obj.insert("drill_point".to_string(), json!(true));
                }
            }
        }
    }

    let mill_res = hole_method(
        diameter,
        length,
        &mills,
        context,
        not_assembled,
        reach,
        true,
    );
    let mill = if mill_res.get("method").and_then(Value::as_str) == Some(MISSING) {
        None
    } else {
        Some(mill_res)
    };

    if drill
        .as_ref()
        .and_then(|d| d.get("drill_point"))
        .and_then(Value::as_bool)
        .unwrap_or(false)
        && mill.is_some()
    {
        drill = None;
    }

    let (drill, mill) = match (drill, mill) {
        (None, None) => {
            return hole_method(
                diameter,
                length,
                cutters,
                context,
                not_assembled,
                reach,
                false,
            );
        }
        (Some(d), None) => return d,
        (None, Some(m)) => return m,
        (Some(d), Some(m)) => (d, m),
    };

    let eff_material = material.or_else(|| {
        cutters
            .iter()
            .find_map(|c| c.get("selected_material").and_then(Value::as_str))
    });
    let depth = length.filter(|&v| v != 0.0).unwrap_or(1.0);
    let mut details: Map<String, Value> = Map::new();

    let mut compute_cost = |found: &Value, method_name: &str, label: &str| -> Option<f64> {
        let record = find_record(Some(found), cutters);
        let mut detail_map = Map::new();
        detail_map.insert(
            "tool".to_string(),
            found
                .get("tool")
                .and_then(|t| t.get("name"))
                .cloned()
                .unwrap_or(Value::Null),
        );
        let mut val = record.as_ref().and_then(|rec| {
            hole_cost(
                rec,
                diameter,
                depth,
                method_name,
                eff_material,
                context,
                through,
                Some(&mut detail_map),
            )
        });
        if let (Some(v), Some(floor_tool)) = (val, found.get("floor_tool").filter(|v| v.is_object()))
        {
            let floor_wrap = json!({"tool": floor_tool});
            let floor_record = find_record(Some(&floor_wrap), cutters);
            let mut extra_detail = Map::new();
            let floor_depth = fin_num(found.get("floor_mm")).unwrap_or(0.5).max(0.1);
            let extra = floor_record.as_ref().and_then(|rec| {
                hole_cost(
                    rec,
                    diameter,
                    floor_depth,
                    INTERPOLATION,
                    eff_material,
                    context,
                    false,
                    Some(&mut extra_detail),
                )
            });
            val = extra.map(|e| v + e);
            if extra.is_some() {
                detail_map.insert(
                    "floor_tool".to_string(),
                    floor_tool.get("name").cloned().unwrap_or(Value::Null),
                );
                detail_map.insert(
                    "floor_seconds".to_string(),
                    extra_detail
                        .get("seconds")
                        .cloned()
                        .unwrap_or(Value::Null),
                );
                detail_map.insert(
                    "floor_wear_inr".to_string(),
                    extra_detail
                        .get("wear_inr")
                        .cloned()
                        .unwrap_or(Value::Null),
                );
            }
        }
        if let Some(v) = val {
            detail_map.insert("inr".to_string(), json!(round_dp(v, 4)));
        }
        details.insert(label.to_string(), Value::Object(detail_map));
        val
    };

    let drill_cost = compute_cost(&drill, DRILL, "drill");
    let mill_cost = compute_cost(&mill, INTERPOLATION, "circular");
    let (Some(dc), Some(mc)) = (drill_cost, mill_cost) else {
        return if floor { mill } else { drill };
    };

    let buys = |found: &Value| -> bool {
        let main_buys = find_record(Some(found), cutters).map_or(false, |r| is_catalogue(&r));
        let floor_buys = found
            .get("floor_tool")
            .and_then(|ft| find_record(Some(&json!({"tool": ft})), cutters))
            .map_or(false, |r| is_catalogue(&r));
        main_buys || floor_buys
    };
    let buy_drill = buys(&drill);
    let buy_mill = buys(&mill);

    let (mut cheaper_key, other_key) = if dc <= mc {
        ("drill", "circular")
    } else {
        ("circular", "drill")
    };
    let buy_cheaper = if cheaper_key == "drill" {
        buy_drill
    } else {
        buy_mill
    };
    let buy_other = if other_key == "drill" {
        buy_drill
    } else {
        buy_mill
    };
    let cost_cheaper = if cheaper_key == "drill" { dc } else { mc };
    let cost_other = if other_key == "drill" { dc } else { mc };

    let rule = purchase_rule(context);
    if buy_cheaper && !buy_other && rule != LOWEST_PRICE {
        let cheaper_choice = if cheaper_key == "drill" {
            &drill
        } else {
            &mill
        };
        let price = find_record(Some(cheaper_choice), cutters)
            .map(|r| tool_purchase_price(&r))
            .unwrap_or(0.0);
        if rule == WHEN_NEEDED || (cost_other - cost_cheaper) < price {
            cheaper_key = other_key;
        }
    }

    for (name, found, is_bought) in [
        ("drill", &drill, buy_drill),
        ("circular", &mill, buy_mill),
    ] {
        if is_bought {
            let price = find_record(Some(found), cutters)
                .map(|r| tool_purchase_price(&r))
                .unwrap_or(0.0);
            if let Some(d_obj) = details.get_mut(name).and_then(Value::as_object_mut) {
                d_obj.insert("buy_inr".to_string(), json!(round_dp(price, 2)));
            }
        }
    }

    let mut chosen = if cheaper_key == "drill" { drill } else { mill };
    if let Some(obj) = chosen.as_object_mut() {
        obj.insert("costs".to_string(), Value::Object(details));
    }
    chosen
}

/// Group missing drills by `(category, diameter, reach, flute)` (`milling_hole_methods.missing_tool_summary`).
pub fn missing_tool_summary(methods: &[Value]) -> Vec<Value> {
    // Use BTreeMap with stringified key to preserve deterministic grouping, then sort as Python does.
    let mut rows: BTreeMap<String, Value> = BTreeMap::new();
    for item in methods {
        if item.get("method").and_then(Value::as_str) != Some(MISSING) {
            continue;
        }
        let Some(needed) = item.get("needed_tool").and_then(Value::as_object) else {
            continue;
        };
        let cat = val_str(needed.get("category"));
        let diam = fin_num(needed.get("diameter_mm")).unwrap_or(0.0);
        let reach = fin_num(needed.get("reach_mm"));
        let flute = fin_num(needed.get("flute_mm"));
        let key = format!(
            "{cat}|{:.6}|{}|{}",
            diam,
            reach.map(|v| format!("{v:.6}")).unwrap_or_default(),
            flute.map(|v| format!("{v:.6}")).unwrap_or_default()
        );
        let entry = rows.entry(key).or_insert_with(|| {
            let mut m = needed.clone();
            m.insert("hole_ids".to_string(), json!([]));
            m.insert(
                "reason".to_string(),
                item.get("reason").cloned().unwrap_or(Value::Null),
            );
            Value::Object(m)
        });
        if let Some(arr) = entry.get_mut("hole_ids").and_then(Value::as_array_mut) {
            arr.push(item.get("hole_id").cloned().unwrap_or(Value::Null));
        }
    }
    let mut out: Vec<Value> = rows.into_values().collect();
    out.sort_by(|a, b| {
        let da = fin_num(a.get("diameter_mm")).unwrap_or(0.0);
        let db = fin_num(b.get("diameter_mm")).unwrap_or(0.0);
        let ra = fin_num(a.get("reach_mm")).unwrap_or(0.0);
        let rb = fin_num(b.get("reach_mm")).unwrap_or(0.0);
        da.total_cmp(&db).then_with(|| ra.total_cmp(&rb))
    });
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn indexed_reach_lookup_matches_linear_resolve_for_many_cutters() {
        let mut by_cutter_key = Vec::new();
        for i in 0..32 {
            by_cutter_key.push((
                format!("C-{i}"),
                format!("A-{i}"),
                Some(10.0 + (i as f64)),
            ));
        }
        // Duplicate key should preserve first-match semantics
        by_cutter_key.push(("C-3".to_string(), "A-3".to_string(), Some(999.0)));
        let reach = ReachInput::PerCutter {
            by_cutter_key,
            drill_probe: Some(25.0),
        };
        let lookup = reach.fast_lookup();
        for i in 0..35 {
            let cutter = json!({"id": format!("C-{i}"), "assembly_id": format!("A-{i}")});
            assert_eq!(reach.resolve_for(&cutter), lookup.resolve_for(&cutter));
        }
    }
}
