//! 1:1 Rust port of `backend/app/services/cost_pricing.py` (1500 lines, 8 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_cutting_data::{self, ResolveArgs};
use crate::shared::prelude::*;

/// `MILLING_FAMILY_GROUPS`.
pub const MILLING_FAMILY_GROUPS: &[(&str, &str)] = &[
    ("steel", "CN-ST"),
    ("stainless", "CN-SS"),
    ("aluminum", "CN-AL"),
    ("magnesium", "CN-AL"),
    ("brass", "CN-CU"),
    ("copper", "CN-CU"),
    ("tool_steel", "CN-HD"),
    ("titanium", "CN-HD"),
    ("gi", "CN-ST"),
];
/// `ASSUMED_CUTTING_GROUPS`.
pub const ASSUMED_CUTTING_GROUPS: &[(&str, &str)] = &[("CN-PL", "thermoplastics"), ("CN-GF", "glass fibre laminates")];
/// The families of `ASSUMED_FAMILY_GROUPS` that take "CN-PL" (the others: "fr4" and "bakelite" take "CN-GF").
const PLASTIC_FAMILIES: &[&str] = &[
    "abs", "hips", "nylon", "pbt", "pe", "peek", "pei", "pet", "petg", "pla", "pmma", "polycarbonate", "pc", "pom",
    "pp", "pps", "ps", "ptfe", "pvc", "tpu", "resin", "acetal", "acrylic", "hdpe", "uhmw",
];
pub const DEFAULT_MILLING_GROUP: &str = "CN-ST";
pub const DRILL_POINT_RATIO: f64 = 0.3;
pub const PECK_DEPTH_RATIO: f64 = 3.0;
pub const MAX_RADIAL_STEP_RATIO: f64 = 0.4;
pub const CARBIDE_TO_HSS_SPEED: f64 = 3.0;
pub const COBALT_TO_HSS_SPEED: f64 = 1.8;
/// `CUTTING_DATA_FIELDS`.
pub const CUTTING_DATA_FIELDS: &[(&str, &[&str])] = &[
    ("drill", &["vc_m_min", "feed_per_rev_ratio"]),
    ("end_mill", &["vc_m_min", "feed_per_tooth_ratio", "helix_pitch_ratio"]),
];

fn lookup(table: &[(&'static str, &'static str)], key: &str) -> Option<&'static str> {
    table.iter().find(|(k, _)| *k == key).map(|(_, v)| *v)
}

/// `ASSUMED_FAMILY_GROUPS.get(family)`.
pub fn assumed_family_group(family: &str) -> Option<&'static str> {
    if family == "fr4" || family == "bakelite" {
        return Some("CN-GF");
    }
    if PLASTIC_FAMILIES.contains(&family) {
        return Some("CN-PL");
    }
    None
}

/// `MILLING_CUTTING_DATA_SEED`.
pub fn milling_cutting_data_seed() -> Value {
    json!({"groups": {
        "CN-ST": {"drill": {"vc_m_min": 25, "feed_per_rev_ratio": 0.015},
                  "end_mill": {"vc_m_min": 120, "feed_per_tooth_ratio": 0.005, "helix_pitch_ratio": 0.10}},
        "CN-SS": {"drill": {"vc_m_min": 12, "feed_per_rev_ratio": 0.012},
                  "end_mill": {"vc_m_min": 70, "feed_per_tooth_ratio": 0.004, "helix_pitch_ratio": 0.08}},
        "CN-AL": {"drill": {"vc_m_min": 80, "feed_per_rev_ratio": 0.020},
                  "end_mill": {"vc_m_min": 300, "feed_per_tooth_ratio": 0.008, "helix_pitch_ratio": 0.20}},
        "CN-CU": {"drill": {"vc_m_min": 50, "feed_per_rev_ratio": 0.020},
                  "end_mill": {"vc_m_min": 180, "feed_per_tooth_ratio": 0.006, "helix_pitch_ratio": 0.15}},
        "CN-HD": {"drill": {"vc_m_min": 8, "feed_per_rev_ratio": 0.008},
                  "end_mill": {"vc_m_min": 40, "feed_per_tooth_ratio": 0.003, "helix_pitch_ratio": 0.05}},
        "CN-PL": {"drill": {"vc_m_min": 35, "feed_per_rev_ratio": 0.015},
                  "end_mill": {"vc_m_min": 200, "feed_per_tooth_ratio": 0.008, "helix_pitch_ratio": 0.15}},
        "CN-GF": {"drill": {"vc_m_min": 20, "feed_per_rev_ratio": 0.010},
                  "end_mill": {"vc_m_min": 120, "feed_per_tooth_ratio": 0.004, "helix_pitch_ratio": 0.08}}
    }})
}

// py: backend/app/services/cost_pricing.py::_family_token @ 1898b99147a7
pub fn _family_token(cfg: Option<&Value>) -> String {
    let family = or(get(cfg.unwrap_or(&NONE), "material_family"), &NONE);
    let text = if truthy(family) { py_str(family) } else { String::new() };
    sc_py::py_lower(text.trim()).replace(' ', "_").replace('-', "")
}

// py: backend/app/services/cost_pricing.py::_positive @ 2896d3b851df
pub fn _positive(data: &Value, key: &str) -> Option<f64> {
    let value = number(get(data, key), None);
    match value {
        Some(v) if v > 0.0 => Some(v),
        _ => None,
    }
}

// py: backend/app/services/cost_pricing.py::assumed_cutting_text @ 7d8622401096
pub fn assumed_cutting_text(cfg: Option<&Value>, cutting: Option<&Value>) -> Option<String> {
    let family = _family_token(cfg);
    if lookup(MILLING_FAMILY_GROUPS, &family).is_none() && assumed_family_group(&family).is_none() {
        let raw = get(cfg.unwrap_or(&NONE), "material_family");
        let raw = if truthy(raw) { py_str(raw) } else { String::new() };
        let trimmed = raw.trim();
        let name = if trimmed.is_empty() { "the material".to_string() } else { trimmed.to_string() };
        return Some(format!(
            "Assumed cutting data: we have no cutting data for {}, so we use the data of steel ({}).",
            name, DEFAULT_MILLING_GROUP
        ));
    }
    let group = assumed_family_group(&family)?;
    let seed_all = milling_cutting_data_seed();
    let seed = get_path(&seed_all, &["groups", group]);
    let empty = json!({});
    let data = match cutting {
        Some(c) if truthy(c) => c,
        _ => &empty,
    };
    let all_seed = CUTTING_DATA_FIELDS.iter().all(|(kind, fields)| {
        fields.iter().all(|field| {
            let mine = or(get(data, kind), &empty);
            number(get(mine, field), None) == number(get(get(seed, kind), field), None)
        })
    });
    if all_seed {
        return Some(format!(
            "Assumed cutting data: handbook values for {} ({}), until Setup → Processes → CNC milling has values for this group.",
            lookup(ASSUMED_CUTTING_GROUPS, group).unwrap_or(""),
            group
        ));
    }
    None
}

// py: backend/app/services/cost_pricing.py::cutter_material @ 650f3664cc3b
pub fn cutter_material(tool: Option<&Value>) -> Option<&'static str> {
    let tool = tool.unwrap_or(&NONE);
    let part = |key: &str| {
        let v = get(tool, key);
        if truthy(v) {
            py_str(v)
        } else {
            String::new()
        }
    };
    let text = sc_py::py_lower(&format!("{} {}", part("tool_material"), part("name")));
    if text.contains("hss_co")
        || text.contains("hss-co")
        || text.contains("hssco")
        || text.contains("cobalt")
        || text.contains("m35")
        || text.contains("m42")
    {
        return Some("hss_co");
    }
    if text.contains("hss") || text.contains("high speed") {
        return Some("hss");
    }
    if text.contains("carbide") || text.contains("indexable") {
        Some("carbide")
    } else {
        None
    }
}

// py: backend/app/services/cost_pricing.py::milling_cutting_group @ f4412cedd281
pub fn milling_cutting_group(cfg: &Value) -> &'static str {
    let family = _family_token(Some(cfg));
    lookup(MILLING_FAMILY_GROUPS, &family).or_else(|| assumed_family_group(&family)).unwrap_or(DEFAULT_MILLING_GROUP)
}

/// `_cut_volume` (cost_pricing.py; not in the scope file yet: the private helper of `milling_hole_seconds`).
pub fn _cut_volume(hole: &Value) -> ScResult<f64> {
    let item = |key: &str| -> ScResult<f64> {
        match hole {
            Value::Object(map) => match map.get(key) {
                Some(v) => py_float(v),
                None => Err(ScError::key_error(format!("'{}'", key))),
            },
            _ => Err(ScError::type_error("'NoneType' object is not subscriptable")),
        }
    };
    let (diameter, depth) = (item("diameter")?, item("depth")?);
    if get_str(hole, "method") != Some("countersink") {
        return Ok(std::f64::consts::PI / 4.0 * diameter.powf(2.0) * depth);
    }
    let big = diameter / 2.0;
    let small = number(get(hole, "hole_diameter"), None).filter(|v| *v != 0.0).unwrap_or(0.0) / 2.0;
    let pi = std::f64::consts::PI;
    Ok(py_max2(pi * depth / 3.0 * (big.powf(2.0) + big * small + small.powf(2.0)) - pi * small.powf(2.0) * depth, 0.0))
}

fn round3(x: f64) -> Value {
    num_f(py_round(x, 3))
}

// py: backend/app/services/cost_pricing.py::milling_hole_seconds @ b8eb86b8c77a
/// Python defaults: `machine=None`, `group=None`.
pub fn milling_hole_seconds(
    hole: &Value,
    cutting: Option<&Value>,
    rates: &Value,
    machine: Option<&Value>,
    group: Option<&str>,
) -> ScResult<Value> {
    let pi = std::f64::consts::PI;
    let diameter = number(get(hole, "diameter"), None).filter(|v| *v != 0.0).unwrap_or(0.0);
    let depth = number(get(hole, "depth"), None).filter(|v| *v != 0.0).unwrap_or(0.0);
    let method = get(hole, "method").clone();
    let empty = json!({});
    let tool = if is_dict(get(hole, "tool")) { get(hole, "tool") } else { &empty };
    if diameter <= 0.0 || depth <= 0.0 {
        return Ok(json!({"seconds": null, "reason": "The hole has no recorded diameter or depth."}));
    }
    let cutting = match cutting {
        Some(c) if is_dict(c) => c,
        _ => return Ok(json!({"seconds": null, "reason": "The material has no CNC cutting data."})),
    };
    let position = py_max2(number(get(rates, "hole_position_seconds"), Some(0.0)).filter(|v| *v != 0.0).unwrap_or(0.0), 0.0);

    // `result(cutting_s, found, **extra)`: `extra` in its order; `retract` and `assumed` are popped.
    let result = |cutting_s: f64,
                  found: &milling_cutting_data::Feeds,
                  retract: f64,
                  extra: Vec<(&str, Value)>,
                  extra_assumed: Vec<String>|
     -> ScResult<Value> {
        let mut assumed: Vec<String> = found.assumed.clone();
        assumed.extend(extra_assumed);
        let assumed: Vec<String> = py_sorted(assumed.into_iter().collect::<IndexSet<String>>(), false);
        let mut out = Dict::new();
        out.insert("seconds".into(), round3(cutting_s + retract + position));
        out.insert("cutting_seconds".into(), round3(cutting_s));
        out.insert("rpm".into(), num_i(py_round0(found.rpm)?));
        out.insert("feed_mm_min".into(), num_f(py_round(found.feed_mm_min, 1)));
        for (key, value) in extra {
            out.insert(key.into(), value);
        }
        out.insert("method".into(), method.clone());
        if !found.limits.is_empty() {
            out.insert("limits".into(), json!(found.limits));
        }
        if !assumed.is_empty() {
            out.insert("assumed".into(), json!(assumed));
        }
        Ok(Value::Object(out))
    };
    // `{**tool, key: value}` for the cutting data rule, which reads no cost context.
    let mut with = |base: &Value, key: &str, value: Value| -> Value {
        let mut merged = milling_cutting_data::without_cost_context(base);
        if let Value::Object(map) = &mut merged {
            map.insert(key.into(), value);
        }
        merged
    };
    if str_in(&method, &["drill", "missing_tool"]) {
        let drill = number(get(tool, "diameter_mm"), None).filter(|v| *v != 0.0).unwrap_or(diameter);
        let mut record = with(tool, "category", json!("drill_bit"));
        if let Value::Object(map) = &mut record {
            map.insert("diameter_mm".into(), num_f(drill));
        }
        let found = milling_cutting_data::resolve(
            Some(&record),
            Some(cutting),
            ResolveArgs {
                operation: "drill",
                machine,
                group,
                section_mm2: Some(pi / 4.0 * drill.powf(2.0)),
                ..Default::default()
            },
        )?;
        let found = match found {
            Some(f) => f,
            None => return Ok(json!({"seconds": null, "reason": "The material has no drill cutting data."})),
        };
        let length = depth + DRILL_POINT_RATIO * drill;
        let cutting_s = length / found.feed_mm_min * 60.0;
        let pecks = if depth > PECK_DEPTH_RATIO * drill { py_ceil(depth / drill)? } else { 0 };
        let retract = pecks as f64
            * py_max2(number(get(rates, "peck_retract_seconds"), Some(0.0)).filter(|v| *v != 0.0).unwrap_or(0.0), 0.0);
        return result(cutting_s, &found, retract, vec![("pecks", num_i(pecks))], vec![]);
    }
    if method.as_str() == Some("circular_interpolation") {
        let data = if is_dict(get(cutting, "end_mill")) { get(cutting, "end_mill") } else { &empty };
        let pitch_ratio = _positive(data, "helix_pitch_ratio");
        let (mill, flutes) = (number(get(tool, "diameter_mm"), None), number(get(tool, "flutes"), None));
        let category = or(get(tool, "category"), &Value::Null);
        let record = with(tool, "category", if truthy(category) { category.clone() } else { json!("end_mill") });
        let found = milling_cutting_data::resolve(
            Some(&record),
            Some(cutting),
            ResolveArgs { operation: "mill", machine, group, ..Default::default() },
        )?;
        if _positive(data, "vc_m_min").is_none() || _positive(data, "feed_per_tooth_ratio").is_none() || pitch_ratio.is_none()
        {
            return Ok(json!({"seconds": null, "reason": "The material has no end mill cutting data."}));
        }
        let pitch_ratio = pitch_ratio.unwrap();
        let mill = match (mill, flutes) {
            (Some(m), Some(f)) if m > 0.0 && f > 0.0 => m,
            _ => return Ok(json!({"seconds": null, "reason": "The end mill has no recorded diameter or number of flutes."})),
        };
        if mill >= diameter {
            return Ok(json!({"seconds": null, "reason": "The end mill diameter is not smaller than the hole diameter."}));
        }
        let found = match found {
            Some(found) => found,
            None => return Ok(json!({"seconds": null, "reason": "The end mill has no recorded diameter or number of flutes."})),
        };
        let length = depth + if truthy(get(hole, "through")) { DRILL_POINT_RATIO * mill } else { 0.0 };
        let turns = py_ceil(length / (pitch_ratio * mill))? + 1;
        let passes = std::cmp::max(py_ceil((diameter - mill) / 2.0 / (MAX_RADIAL_STEP_RATIO * mill))?, 1);
        let mut path = 0.0;
        for index in 1..=passes {
            path += turns as f64 * pi * (mill + (diameter - mill) * index as f64 / passes as f64 - mill);
        }
        let (least, assumed) = milling_cutting_data::power_seconds(pi / 4.0 * diameter.powf(2.0) * depth, machine, group);
        let cutting_s = path / found.feed_mm_min * 60.0;
        if least > cutting_s {
            return result(
                least,
                &found,
                0.0,
                vec![("passes", num_i(passes)), ("turns", num_i(turns)), ("power_limited", json!(true))],
                if assumed { vec!["spindle_power_kw".into()] } else { vec![] },
            );
        }
        return result(cutting_s, &found, 0.0, vec![("passes", num_i(passes)), ("turns", num_i(turns))], vec![]);
    }
    if method.as_str() == Some("countersink") {
        let data = if is_dict(get(cutting, "end_mill")) { get(cutting, "end_mill") } else { &empty };
        let mill = number(get(tool, "diameter_mm"), None);
        let raw_flutes = number(get(tool, "flutes"), None).or_else(|| number(get(tool, "num_flutes"), None));
        if _positive(data, "vc_m_min").is_none() || _positive(data, "feed_per_tooth_ratio").is_none() {
            return Ok(json!({"seconds": null, "reason": "The material has no end mill cutting data."}));
        }
        let category = get(tool, "category");
        let mut record = with(tool, "category", if truthy(category) { category.clone() } else { json!("chamfer_mill") });
        // A spot drill or chamfer mill with no recorded flutes cuts with two (matching milling_catalogue.rs & milling_program.rs #878).
        let (flutes, flutes_assumed) = match raw_flutes {
            Some(f) if f > 0.0 => (Some(f), false),
            _ => {
                record = with(&record, "flutes", json!(2));
                (Some(2.0), true)
            }
        };
        let found = milling_cutting_data::resolve(
            Some(&record),
            Some(cutting),
            ResolveArgs { operation: "mill", machine, group, ..Default::default() },
        )?;
        let found = match (mill, flutes, found) {
            (Some(m), Some(f), Some(found)) if m != 0.0 && f != 0.0 => found,
            _ => {
                return Ok(json!({"seconds": null, "reason": "The chamfer mill has no recorded diameter or number of flutes."}))
            }
        };
        let mut cutting_s = depth / found.feed_mm_min * 60.0;
        if get_str(tool, "path") == Some("circular") {
            let angle = number(get(tool, "tip_angle_deg"), None).filter(|v| *v != 0.0).unwrap_or(90.0);
            let levels =
                std::cmp::max(py_ceil(depth / py_max2(crate::milling_catalogue::chamfer_height(tool, angle)?, 0.1))?, 1);
            cutting_s = levels as f64 * pi * diameter / found.feed_mm_min * 60.0 + cutting_s;
        }
        let volume = _cut_volume(&json!({"method": "countersink", "diameter": num_f(diameter), "depth": num_f(depth),
                                         "hole_diameter": get(hole, "hole_diameter").clone()}))?;
        let (least, assumed) = milling_cutting_data::power_seconds(volume, machine, group);
        let mut extra_assumed: Vec<String> = Vec::new();
        if flutes_assumed {
            extra_assumed.push("flutes".into());
        }
        if least > cutting_s {
            if assumed {
                extra_assumed.push("spindle_power_kw".into());
            }
            return result(
                least,
                &found,
                0.0,
                vec![("power_limited", json!(true))],
                extra_assumed,
            );
        }
        return result(cutting_s, &found, 0.0, vec![], extra_assumed);
    }
    if method.as_str() == Some("ball_end_mill") {
        // Transverse ball-nose slotting of an open semi-cylindrical groove from its open face (d2o#2321).
        let data = if is_dict(get(cutting, "end_mill")) { get(cutting, "end_mill") } else { &empty };
        let mill = number(get(tool, "diameter_mm"), None);
        let raw_flutes = number(get(tool, "flutes"), None).or_else(|| number(get(tool, "num_flutes"), None));
        if _positive(data, "vc_m_min").is_none() || _positive(data, "feed_per_tooth_ratio").is_none() {
            return Ok(json!({"seconds": null, "reason": "The material has no end mill cutting data."}));
        }
        let category = get(tool, "category");
        let mut record = with(tool, "category", if truthy(category) { category.clone() } else { json!("ball_end_mill") });
        let (flutes, flutes_assumed) = match raw_flutes {
            Some(f) if f > 0.0 => (Some(f), false),
            _ => {
                record = with(&record, "flutes", json!(2));
                (Some(2.0), true)
            }
        };
        let found = milling_cutting_data::resolve(
            Some(&record),
            Some(cutting),
            ResolveArgs { operation: "mill", machine, group, ..Default::default() },
        )?;
        let (mill, found) = match (mill, flutes, found) {
            (Some(m), Some(f), Some(found)) if m != 0.0 && f != 0.0 => (m, found),
            _ => {
                return Ok(json!({"seconds": null, "reason": "The ball end mill has no recorded diameter or number of flutes."}))
            }
        };
        let groove_len = number(get(hole, "groove_length"), None)
            .or_else(|| number(get(hole, "length"), None))
            .filter(|v| *v > 0.0)
            .unwrap_or(diameter);
        let levels = std::cmp::max(py_ceil(depth / py_max2(0.35 * mill, 0.2))?, 1);
        let side_passes = if mill >= diameter - 1e-6 {
            1
        } else {
            std::cmp::max(py_ceil((diameter - mill) / py_max2(0.25 * mill, 0.1))? + 1, 2)
        };
        let path = groove_len * levels as f64 * side_passes as f64;
        let cutting_s = path / found.feed_mm_min * 60.0;
        let volume = pi / 8.0 * diameter.powf(2.0) * groove_len;
        let (least, assumed) = milling_cutting_data::power_seconds(volume, machine, group);
        let mut extra_assumed: Vec<String> = Vec::new();
        if flutes_assumed {
            extra_assumed.push("flutes".into());
        }
        if least > cutting_s {
            if assumed {
                extra_assumed.push("spindle_power_kw".into());
            }
            return result(
                least,
                &found,
                0.0,
                vec![("passes", num_i(levels * side_passes)), ("power_limited", json!(true))],
                extra_assumed,
            );
        }
        return result(cutting_s, &found, 0.0, vec![("passes", num_i(levels * side_passes))], extra_assumed);
    }
    Ok(json!({"seconds": null, "reason": "The hole has no milling method."}))
}

// py: backend/app/services/cost_pricing.py::number @ 5f982eb535ea
/// Python default: `default=None`.
pub fn number(value: &Value, default: Option<f64>) -> Option<f64> {
    if value.is_null() || value.as_str() == Some("") || value.is_boolean() {
        return default;
    }
    match py_float(value) {
        Ok(parsed) if parsed.is_finite() => Some(parsed),
        _ => default,
    }
}

// py: backend/app/services/cost_pricing.py::tool_speed @ 6cd6e95624c9
pub fn tool_speed(speed: Option<f64>, kind: &str, tool: Option<&Value>) -> Option<f64> {
    if !num_truthy(speed) {
        return speed;
    }
    let speed = speed.unwrap();
    let material = cutter_material(tool);
    if kind == "drill" {
        if material == Some("carbide") {
            return Some(speed * CARBIDE_TO_HSS_SPEED);
        }
        if material == Some("hss_co") {
            return Some(speed * COBALT_TO_HSS_SPEED);
        }
    }
    if kind == "end_mill" {
        if material == Some("hss") {
            return Some(speed / CARBIDE_TO_HSS_SPEED);
        }
        if material == Some("hss_co") {
            return Some(speed / 2.0);
        }
    }
    Some(speed)
}

// py: backend/app/services/cost_pricing.py::server_piece_box @ b4426d72ee59
/// The piece's own box, measured by the server on its solid in the piece's own frame (powder_geometry node record
/// or `part_sizes.parts[node_id]` of the current STEP); None when no per-node size exists.
/// Allows non-zero `powder_geometry.nodes[node_id].bounding_box` for blank/stock sizing even when `exact == false`
/// (exact volume/surface-area for powder coating stays strictly gated in `server_piece_volume`, d2o#2323).
/// `geometry`: None is `Value::Null`; `node_id`: Python `str(node_id)`.
pub fn server_piece_box(geometry: &Value, node_id: &str) -> Option<Value> {
    let geometry = if is_dict(geometry) { geometry } else { &NONE };
    let step_sha = get(geometry, "step_sha256");
    let has_sha = truthy(step_sha);
    let evidence = get(geometry, "powder_geometry");
    let evidence = if is_dict(evidence) { evidence } else { &NONE };
    if has_sha && py_eq(get(evidence, "source_step_sha256"), step_sha) {
        let nodes = get(evidence, "nodes");
        let record = get(if is_dict(nodes) { nodes } else { &NONE }, node_id);
        let record = if is_dict(record) { record } else { &NONE };
        let measured = get(record, "bounding_box");
        if is_dict(measured) {
            let mut sides = JsonMap::new();
            let mut valid = true;
            for key in ["width", "height", "depth"] {
                // `number(box.get(key), 0) or 0`: a value of 0 stops the box below.
                let value = number(get(measured, key), Some(0.0)).unwrap_or(0.0);
                if !(value.is_finite() && value > 0.0) {
                    valid = false;
                    break;
                }
                sides.insert(key.into(), num_f(value));
            }
            if valid {
                let frame = get(record, "stock_frame");
                if is_dict(frame) {
                    sides.insert("stock_frame".into(), frame.clone());
                }
                return Some(Value::Object(sides));
            }
        }
    }
    let part_sizes = get(geometry, "part_sizes");
    let part_sizes = if is_dict(part_sizes) { part_sizes } else { &NONE };
    let size_sha = get(part_sizes, "source_sha256");
    let sha_matches = if has_sha {
        py_eq(size_sha, step_sha) || !truthy(size_sha)
    } else {
        !truthy(size_sha)
    };
    if sha_matches {
        let parts = get(part_sizes, "parts");
        let entry = get(if is_dict(parts) { parts } else { &NONE }, node_id);
        if let Some(arr) = entry.as_array() {
            if arr.len() == 3 {
                let vals: Vec<f64> = arr
                    .iter()
                    .map(|v| number(v, Some(0.0)).unwrap_or(0.0))
                    .collect();
                if vals.iter().all(|v| v.is_finite() && *v > 0.0) {
                    return Some(json!({
                        "width": num_f(vals[0]),
                        "height": num_f(vals[1]),
                        "depth": num_f(vals[2]),
                    }));
                }
            }
        } else if is_dict(entry) {
            let mut sides = JsonMap::new();
            let mut valid = true;
            for key in ["width", "height", "depth"] {
                let value = number(get(entry, key), Some(0.0)).unwrap_or(0.0);
                if !(value.is_finite() && value > 0.0) {
                    valid = false;
                    break;
                }
                sides.insert(key.into(), num_f(value));
            }
            if valid {
                return Some(Value::Object(sides));
            }
        }
    }
    None
}

// py: backend/app/services/cost_pricing.py::server_piece_volume @ a33195ca8e74
/// The piece's exact solid volume in mm3, measured by the server on the current STEP (powder_geometry node record);
/// None when not measured (#403). `geometry`: None is `Value::Null`; `node_id`: Python `str(node_id)`.
pub fn server_piece_volume(geometry: &Value, node_id: &str) -> Option<f64> {
    let geometry = if is_dict(geometry) { geometry } else { &NONE };
    let evidence = get(geometry, "powder_geometry");
    let evidence = if is_dict(evidence) { evidence } else { &NONE };
    if !truthy(get(geometry, "step_sha256")) || !py_eq(get(evidence, "source_step_sha256"), get(geometry, "step_sha256")) {
        return None;
    }
    let nodes = get(evidence, "nodes");
    let record = get(if is_dict(nodes) { nodes } else { &NONE }, node_id);
    let record = if is_dict(record) { record } else { &NONE };
    // `number(record.get("volume_mm3"), 0) or 0 if record.get("exact") is True else 0`.
    let volume = if *get(record, "exact") == Value::Bool(true) {
        number(get(record, "volume_mm3"), Some(0.0)).unwrap_or(0.0)
    } else {
        0.0
    };
    if volume > 0.0 {
        Some(volume)
    } else {
        None
    }
}

// py: backend/app/services/cost_pricing.py::piece_bounding_box (the measured box)
pub fn piece_bounding_box(
    config: &Value, body_box: &Value, geometry: &Value, node_id: &str, piece_count: usize, process: &str,
) -> (Value, Option<String>) {
    let machining_box = (process == "cnc_milling")
        .then(|| crate::machining_frame::machining_box(geometry, Some(&json!(node_id))).ok().flatten())
        .flatten();
    let measured_box = (process == "cnc_milling" || piece_count > 1)
        .then(|| server_piece_box(geometry, node_id))
        .flatten();
    let (piece_box, _, review) = resolved_piece_bounding_box(
        config, body_box, measured_box.as_ref(), machining_box.as_ref(), piece_count, process,
    );
    (piece_box, review)
}

// py: backend/app/services/cost_pricing.py::piece_bounding_box (with the source for a frozen operation)
pub fn resolved_piece_bounding_box(
    config: &Value,
    body_box: &Value,
    measured_box: Option<&Value>,
    machining_box: Option<&Value>,
    piece_count: usize,
    process: &str,
) -> (Value, &'static str, Option<String>) {
    let valid_box = |box_mm: &Value| {
        ["width", "height", "depth"].iter().all(|side| number(get(box_mm, side), None).is_some_and(|v| v > 0.0))
    };
    let measured_box = measured_box.filter(|box_mm| valid_box(box_mm));
    if process == "cnc_milling" {
        if let Some(box_mm) = machining_box.filter(|box_mm| valid_box(box_mm)) {
            return (box_mm.clone(), "part_machining_frame", None);
        }
        if let Some(box_mm) = measured_box {
            return (box_mm.clone(), "piece_server_box", None);
        }
    }
    if piece_count <= 1 {
        return (body_box.clone(), "body", None);
    }
    if !matches!(process, "laser_cutting" | "sheet_metal" | "bending" | "plasma" | "waterjet") {
        return match measured_box {
            Some(box_mm) => (box_mm.clone(), "piece_server_box", None),
            None => (body_box.clone(), "assembly_bounding_box", Some(format!(
                "This piece is one of {piece_count} in an assembly and its own size is not measured yet; its size cannot be taken from the assembly."
            ))),
        };
    }
    let blank = &config["flat_blank"];
    let positive = |value: &Value| number(value, None).filter(|v| *v > 0.0);
    match (positive(&blank["length_mm"]), positive(&blank["width_mm"])) {
        (Some(length), Some(width)) => (json!({"width": length, "height": width, "depth": positive(&blank["thickness_mm"])
            .or_else(|| positive(&config["thickness"])).or_else(|| positive(&body_box["depth"])).unwrap_or_default()}), "piece_flat_blank", None),
        _ => (body_box.clone(), "assembly_bounding_box", Some(format!(
            "This piece is one of {piece_count} in an assembly and has no flat blank of its own; its size cannot be taken from the assembly."
        ))),
    }
}

#[cfg(test)]
mod piece_size_tests {
    use super::*;

    #[test]
    fn assembly_pieces_require_their_own_size() {
        let body = json!({"width": 140, "height": 70, "depth": 14});
        let (single, review) = piece_bounding_box(&Value::Null, &body, &Value::Null, "__body__", 1, "cnc_milling");
        assert_eq!(single, body);
        assert!(review.is_none());
        let (_, review) = piece_bounding_box(&Value::Null, &body, &Value::Null, "1.1", 2, "cnc_milling");
        assert!(review.unwrap().contains("its own size is not measured"));
        let (_, review) = piece_bounding_box(&Value::Null, &body, &Value::Null, "1.1", 2, "laser_cutting");
        assert!(review.unwrap().contains("no flat blank of its own"));
        let config = json!({"flat_blank": {"length_mm": 63.0, "width_mm": 27.0, "thickness_mm": 1.5}});
        let (piece, review) = piece_bounding_box(&config, &body, &Value::Null, "1.1", 2, "laser_cutting");
        assert!(review.is_none());
        assert_eq!(piece, json!({"width": 63.0, "height": 27.0, "depth": 1.5}));
    }

    #[test]
    fn spot_drill_with_unrecorded_flutes_succeeds_in_hole_timing_and_fast_quote() {
        // Reproduces PT-004767 op19_spot_drill_posY: owned Ø6 mm spot drill has no flutes field in Setup.
        let spot_tool = json!({
            "id": "spot-6mm",
            "assembly_id": "JOB-SPOT6",
            "category": "chamfer_mill",
            "name": "NC Spot Drill Ø6 × 90°",
            "diameter_mm": 6.0,
            "flute_mm": 20.0,
            "reach_mm": 35.0,
            "flutes": null,
            "tip_angle_deg": 90.0,
            "tip_diameter_mm": 0.0,
            "spot_drill": true,
            "source": "owned",
            "tool_material": "Solid carbide",
        });
        let cutting = json!({
            "end_mill": {
                "vc_m_min": 120.0,
                "feed_per_tooth_ratio": 0.006,
            }
        });
        let rates = json!({});
        let machine = json!({
            "maximum_spindle_speed_rpm": 10000.0,
            "max_cutting_feed_mm_min": 5000.0,
            "rapid_rate_mm_min": 24000.0,
            "spindle_power_kw": 7.5,
            "tool_change_seconds": 6.0,
        });
        let timed = milling_hole_seconds(
            &json!({
                "method": "countersink",
                "diameter": 6.0,
                "depth": 3.0,
                "hole_diameter": 0.0,
                "tool": spot_tool,
            }),
            Some(&cutting),
            &rates,
            Some(&machine),
            Some("mild_steel"),
        )
        .unwrap();
        let secs = timed["seconds"].as_f64().expect("spot drill must return positive cutting seconds");
        assert!(secs > 0.0, "expected positive seconds, got {timed}");
        assert!(timed["reason"].is_null());

        // Also verify full op19_spot_drill_posY operation in formula_program_for_fast_quote.
        let plan = json!({
            "stock": {"length": 324.0, "width": 324.0, "height": 29.0, "material": "mild_steel"},
            "finished_envelope": {"length": 320.0, "width": 320.0, "height": 25.0},
            "operations": [{
                "id": "op19_spot_drill_posY",
                "operation_type": "countersink",
                "status": "ready",
                "label": "Spot drill 6 holes with the Ø6 mm spot drill",
                "params": {
                    "face_selector": ">Z",
                    "spot_drill": true,
                    "tool": spot_tool,
                    "countersinks": (0..6).map(|i| json!({
                        "id": format!("spot-H{i}->Z"),
                        "hole_id": format!("H{i}"),
                        "spot": true,
                        "countersink_diameter": 6.0,
                        "countersink_angle": 90.0,
                        "depth": 3.0,
                        "diameter": 11.0,
                        "cx": (i as f64) * 30.0,
                        "cy": 0.0,
                        "face_selector": ">Z",
                    })).collect::<Vec<_>>(),
                }
            }]
        });
        let program = crate::milling_time::formula_program_for_fast_quote(
            &plan,
            &json!({}),
            None,
            Some(&cutting),
            &rates,
            Some(&machine),
            Some(1000.0),
            None,
            Some("mild_steel"),
            Some("P"),
            1,
            None,
        )
        .unwrap();
        let ops = program["operations"].as_array().expect("operations array");
        let spot_op = ops.iter().find(|o| o["id"] == "op19_spot_drill_posY").expect("spot op row");
        assert_eq!(spot_op["status"], json!("ready"), "spot drill op failed: {spot_op}");
        assert!(spot_op["cutting_seconds"].as_f64().unwrap_or(0.0) > 0.0);
    }
}
