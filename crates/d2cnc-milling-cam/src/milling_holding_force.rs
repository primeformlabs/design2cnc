//! 1:1 Rust port of `backend/app/services/milling_holding_force.py` (699 lines, 32 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_holding_solids::w4::*;
use crate::milling_holding_solids::{py_max2, py_min2};
use crate::shared::prelude::*;
use crate::shared::shapely::Geometry;
use std::sync::LazyLock;

pub const EPS: f64 = 1e-9;
pub const PEAK_FACTOR: f64 = 1.1;
pub const ASSUMED_HELIX_DEG: f64 = 30.0;
pub const POWER_EFFICIENCY: f64 = 0.8;
pub const ASSUMED_TEETH: i64 = 2;
pub const ASSUMED_RADIAL_RATIO: f64 = 0.5;
pub const ASSUMED_DEPTH_RATIO: f64 = 0.5;
pub const NUT_FACTOR: f64 = 0.2;
pub const STRAP_LEVER_SHARE: f64 = 0.5;
pub const ASSUMED_STUD_MM: f64 = 16.0;
pub const ASSUMED_STRAP_FORCE_N: f64 = 10_000.0;
pub const VISE_KN_PER_NM: f64 = 0.3;
pub const YOUNGS_MODULUS_MPA: [(&str, f64); 23] = [
    ("steel", 200_000.0), ("mild_steel", 200_000.0), ("carbon_steel", 200_000.0), ("alloy_steel", 205_000.0),
    ("tool_steel", 205_000.0), ("spring_steel", 205_000.0), ("stainless", 193_000.0),
    ("stainless_steel", 193_000.0), ("cast_iron", 110_000.0), ("aluminum", 69_000.0), ("aluminium", 69_000.0),
    ("brass", 100_000.0), ("bronze", 110_000.0), ("copper", 117_000.0), ("titanium", 114_000.0),
    ("magnesium", 45_000.0), ("zinc", 100_000.0), ("nickel", 200_000.0), ("fr4", 20_000.0),
    ("g10", 20_000.0), ("composite", 18_000.0), ("ptfe", 500.0), ("plastic", 3_000.0),
];
pub const DEFAULT_YOUNGS_MPA: f64 = 69_000.0;
pub const GRAVITY: f64 = 9.81;
pub const ASSUMED_DEFLECTION_LIMIT_MM: f64 = 0.05;
pub const FLAT_TOLERANCE_MM: f64 = 0.05;
pub static FLAT_ANGLE_RAD: LazyLock<f64> = LazyLock::new(|| 0.5f64.to_radians());
pub const DRILL_TYPES: [&str; 5] = ["drill", "spot_drill", "reamer", "tap", "machine_tap"];
pub const MIN_LIGHTER_DEPTH_MM: f64 = 0.1;
use crate::milling_cutting_data::{MIN_CHIP_MM, MIN_DEPTH_RATIO, MIN_RADIAL_RATIO};
use crate::milling_roughing::ASSUMED_SPINDLE_KW;

// py: backend/app/services/milling_holding_force.py::_number @ 17b3ea4d0015
pub fn _number(value: &Value) -> Option<f64> {
    if matches!(value, Value::Bool(_)) {
        return None;
    }
    let number = py_float(value).ok()?;
    if number.is_finite() && number > 0.0 {
        Some(number)
    } else {
        None
    }
}

fn material_class_call(key: &str) -> ScResult<String> {
    Ok(crate::material_class_model::material_class(Some(key)))
}

// py: backend/app/services/milling_holding_force.py::youngs_modulus @ 73adbbdfcf4f
pub fn youngs_modulus(family: &Value) -> Option<f64> {
    let text = py_str(or(family, &Value::String(String::new())));
    let key = text.trim().replace(' ', "_").to_lowercase();
    if key.is_empty() {
        return None;
    }
    if let Some((_, v)) = YOUNGS_MODULUS_MPA.iter().find(|(name, _)| *name == key) {
        return Some(*v);
    }
    let found = YOUNGS_MODULUS_MPA.iter().find(|(name, _)| key.starts_with(name)).map(|(_, v)| *v);
    if found.is_none() {
        return match material_class_call(&key) {
            Ok(class) if class == "plastics" => Some(3_000.0),
            _ => None,
        };
    }
    found
}

/// The forces of one milling cut (``edge_force``).
#[derive(Clone, Copy, Debug)]
pub struct EdgeForce {
    pub side_n: f64,
    pub tangential_n: f64,
    pub lift_n: f64,
    pub chip_mm: f64,
    pub power_capped: f64,
    pub uncapped_side_n: f64,
}

// py: backend/app/services/milling_holding_force.py::edge_force @ 92ee7c0de019
pub fn edge_force(kc: f64, diameter: f64, teeth: i64, fz: f64, ae: f64, ap: f64, helix_deg: Option<f64>,
                  vc_m_min: Option<f64>, power_kw: Option<f64>) -> EdgeForce {
    let ae = py_min2(py_max2(ae, 0.0), diameter);
    let phi = py_max2(-1.0, py_min2(1.0, 1.0 - 2.0 * ae / diameter)).acos();
    let mut chip = fz * if phi < std::f64::consts::PI / 2.0 { phi.sin() } else { 1.0 };
    let mut side = PEAK_FACTOR * kc * ap * chip * py_max2(1.0, teeth as f64 * phi / (2.0 * std::f64::consts::PI));
    let mut tangential = kc * ae * ap * fz * teeth as f64 / (std::f64::consts::PI * diameter);
    let (mut capped, raw_side) = (0.0, side);
    if let (Some(power), Some(vc)) = (power_kw, vc_m_min) {
        if power != 0.0 && vc != 0.0 && tangential > 0.0 {
            let cap = POWER_EFFICIENCY * power * 60_000.0 / vc;
            if tangential > cap {
                let ratio = cap / tangential;
                side *= ratio;
                tangential = cap;
                chip *= ratio;
                capped = 1.0;
            }
        }
    }
    let lift = tangential * helix_deg.unwrap_or(ASSUMED_HELIX_DEG).to_radians().tan();
    EdgeForce { side_n: side, tangential_n: tangential, lift_n: lift, chip_mm: chip, power_capped: capped, uncapped_side_n: raw_side }
}

// py: backend/app/services/milling_holding_force.py::slot_mask @ fc49d1702a48
pub fn slot_mask(path: &Value) -> ScResult<Option<Vec<u8>>> {
    let empty = json!({});
    let engagement = or(get(or(get(path, "metadata"), &empty), "engagement"), &empty);
    let runs = get(engagement, "slot_moves");
    if !truthy(runs) || _number(get(engagement, "slot_ae_mm")).is_none() {
        return Ok(None);
    }
    let mut mask = vec![0u8; as_list(get(path, "moves")).len()];
    for run in as_list(runs) {
        let items = as_list(run);
        if items.len() != 2 {
            return Err(ScError::value_error("not enough values to unpack"));
        }
        let first = std::cmp::max(0, py_int_of(&items[0])?);
        let end = std::cmp::min(mask.len() as i64, py_int_of(&items[1])?);
        if end > first {
            for i in first..end {
                mask[i as usize] = 1;
            }
        }
    }
    Ok(Some(mask))
}

// py: backend/app/services/milling_holding_force.py::toolpath_force @ 9ef292cc544f
pub fn toolpath_force(native: &Value, kc: Option<f64>, machine: &Value) -> ScResult<Option<Value>> {
    let empty = json!({});
    let path = or(get(native, "toolpath"), &empty);
    let mask = slot_mask(path)?;
    let Some(mask) = mask else {
        return _kind_force(native, kc, machine, None, None, None);
    };
    let engagement = or(get(or(get(path, "metadata"), &empty), "engagement"), &empty);
    let mut rows: Vec<(&str, Value)> = vec![];
    for (kind, flag, ae, ap) in [
        ("slot", 1u8, _number(get(engagement, "slot_ae_mm")), _number(get(engagement, "slot_ap_mm"))),
        ("step", 0u8, None, None),
    ] {
        let test = |index: usize| mask[index] == flag;
        if let Some(found) = _kind_force(native, kc, machine, ae, Some(&test), ap)? {
            rows.push((kind, found));
        }
    }
    if rows.is_empty() {
        return Ok(None);
    }
    let mut heaviest = &rows[0].1;
    for (_, force) in &rows[1..] {
        if py_float(&force["side_n"])? > py_float(&heaviest["side_n"])? {
            heaviest = force;
        }
    }
    let mut row_map = JsonMap::new();
    for (kind, force) in &rows {
        let mut f = force.clone();
        pop(&mut f, "assumed");
        row_map.insert(kind.to_string(), f);
    }
    Ok(Some(merge(&[heaviest, &obj(vec![("rows", Value::Object(row_map))])])))
}

// py: backend/app/services/milling_holding_force.py::_kind_force @ 93556f80ba21
pub fn _kind_force(native: &Value, kc: Option<f64>, machine: &Value, radial: Option<f64>, kind: Option<&dyn Fn(usize) -> bool>,
                   depth: Option<f64>) -> ScResult<Option<Value>> {
    let empty = json!({});
    let tool = or(get(native, "tool"), &empty);
    let path = or(get(native, "toolpath"), &empty);
    let tool_type = py_str(or(get(tool, "tool_type"), &Value::String(String::new())));
    let kc = match kc {
        Some(k) if k != 0.0 => k,
        _ => return Ok(None),
    };
    if DRILL_TYPES.contains(&tool_type.as_str()) || truthy(get(path, "tapping")) {
        return Ok(None);
    }
    let diameter = _number(get(tool, "diameter_mm"));
    let rpm = _number(get(path, "spindle_rpm"));
    let mut feeds: Vec<Option<f64>> = vec![];
    for (index, mv) in as_list(get(path, "moves")).iter().enumerate() {
        let t = get(mv, "type");
        if (py_eq(t, &json!("feed")) || py_eq(t, &json!("arc"))) && kind.map(|k| k(index)).unwrap_or(true) {
            feeds.push(_number(get(mv, "feed_mm_min")));
        }
    }
    if kind.is_some() && feeds.is_empty() {
        return Ok(None);
    }
    let present: Vec<f64> = feeds.iter().filter_map(|f| *f).collect();
    let candidates = if present.is_empty() { vec![_number(get(path, "feed_mm_min")).unwrap_or(0.0)] } else { present };
    let feed = candidates.iter().copied().fold(candidates[0], py_max2);
    let (Some(diameter), Some(rpm)) = (diameter, rpm) else {
        return Ok(None);
    };
    if feed == 0.0 {
        return Ok(None);
    }
    let mut assumed: Vec<String> = vec![];
    let mut teeth = match _number(get(tool, "num_flutes")) {
        Some(n) => py_int(n)?,
        None => 0,
    };
    if teeth == 0 {
        teeth = ASSUMED_TEETH;
        assumed.push("cutter flutes".into());
    }
    let engagement = or(get(or(get(path, "metadata"), &empty), "engagement"), &empty);
    let (mut ae, mut ap) = (_number(get(engagement, "ae_mm")), _number(get(engagement, "ap_mm")));
    if let Some(r) = radial {
        if r != 0.0 {
            ae = Some(r);
        }
    }
    if let (Some(d), Some(a)) = (depth, ap) {
        if d != 0.0 {
            ap = Some(py_min2(a, d));
        }
    }
    let (ae, ap) = match (ae, ap) {
        (Some(e), Some(p)) if e != 0.0 && p != 0.0 => (e, p),
        _ => {
            let flute = _number(get(tool, "flute_length_mm")).unwrap_or(diameter);
            assumed.push("engagement of the path".into());
            (ASSUMED_RADIAL_RATIO * diameter, py_min2(ASSUMED_DEPTH_RATIO * diameter, flute))
        }
    };
    let fz = feed / (teeth as f64 * rpm);
    let power = match _number(get(machine, "spindle_power_kw")) {
        Some(p) => p,
        None => {
            assumed.push("spindle power".into());
            ASSUMED_SPINDLE_KW
        }
    };
    let vc = std::f64::consts::PI * diameter * rpm / 1000.0;
    let found = edge_force(kc, diameter, teeth, fz, ae, ap, _number(get(tool, "helix_deg")), Some(vc), Some(power));
    let least = if found.chip_mm > 0.0 { found.side_n * py_min2(1.0, MIN_CHIP_MM / found.chip_mm) } else { found.side_n };
    let mut pairs = vec![
        ("side_n", vf(py_round(found.side_n, 1))),
        ("lift_n", vf(py_round(found.lift_n, 1))),
        ("min_side_n", vf(py_round(least, 1))),
        ("ae_mm", vf(py_round(ae, 3))),
        ("ap_mm", vf(py_round(ap, 3))),
        ("tool_mm", vf(py_round(diameter, 3))),
        ("teeth", json!(teeth)),
        ("fz_mm", vf(py_round(fz, 5))),
        ("feed_mm_min", vf(py_round(feed, 1))),
        ("chip_mm", vf(py_round(found.chip_mm, 5))),
    ];
    if found.power_capped != 0.0 {
        pairs.push(("power_capped", json!(true)));
        pairs.push(("uncapped_side_n", vf(py_round(found.uncapped_side_n, 1))));
    }
    if !assumed.is_empty() {
        pairs.push(("assumed", vstrs(&assumed)));
    }
    Ok(Some(obj(pairs)))
}

fn side_of(v: &Value) -> ScResult<f64> {
    py_float(idx(v, "side_n")?)
}

// py: backend/app/services/milling_holding_force.py::operation_force @ 5f01f893fc67
pub fn operation_force(natives: &[Value], kc: Option<f64>, machine: &Value) -> ScResult<Option<Value>> {
    let mut best: Option<(f64, Value)> = None;
    for native in natives {
        if let Some(force) = toolpath_force(native, kc, machine)? {
            if !truthy(&force) {
                continue;
            }
            let s = side_of(&force)?;
            if best.as_ref().map(|(b, _)| s > *b).unwrap_or(true) {
                best = Some((s, force));
            }
        }
    }
    Ok(best.map(|(_, f)| f))
}

fn is_int_like(v: &Value) -> bool {
    is_int(v) || matches!(v, Value::Bool(_))
}

// py: backend/app/services/milling_holding_force.py::setup_forces @ 324c0ad23bb3
pub fn setup_forces(operations: &[Value]) -> ScResult<IndexMap<i64, Value>> {
    let mut result: IndexMap<i64, Value> = IndexMap::new();
    let mut largest: IndexMap<i64, f64> = IndexMap::new();
    for operation in operations {
        let rank = get(operation, "setup_rank");
        if py_eq(get(operation, "status"), &json!("ready")) && is_int_like(rank) {
            let rank = py_int_of(rank)?;
            for tool in items_if_list(get(operation, "tools_used")) {
                if is_dict(tool) && is_number(get(tool, "diameter_mm")) {
                    let d = py_float(&tool["diameter_mm"])?;
                    let old = largest.get(&rank).copied().unwrap_or(0.0);
                    largest.insert(rank, py_max2(old, d));
                }
            }
        }
    }
    for operation in operations {
        let (force, rank) = (get(operation, "force"), get(operation, "setup_rank"));
        if !py_eq(get(operation, "status"), &json!("ready")) || !is_dict(force) || !is_int_like(rank) {
            continue;
        }
        let rank = py_int_of(rank)?;
        let entry = result.entry(rank).or_insert_with(|| {
            json!({"side_n": 0.0, "lift_n": 0.0, "min_side_n": 0.0, "ap_mm": 0.0, "step": null,
                   "assumed": [], "source": "program"})
        });
        if py_float(idx(force, "side_n")?)? > py_float(&entry["side_n"])? {
            set(entry, "side_n", vf(py_float(&force["side_n"])?));
            set(entry, "ap_mm", vf(fg(force, "ap_mm", 0.0)?));
            set(entry, "step", get(operation, "id").clone());
        }
        let lift = py_max2(py_float(&entry["lift_n"])?, fg(force, "lift_n", 0.0)?);
        set(entry, "lift_n", vf(lift));
        let least = py_max2(py_float(&entry["min_side_n"])?, fg(force, "min_side_n", 0.0)?);
        set(entry, "min_side_n", vf(least));
        let mut items: Vec<Value> = as_list(&entry["assumed"]).to_vec();
        items.extend(as_list(get(force, "assumed")).iter().cloned());
        set(entry, "assumed", Value::Array(fromkeys_v(items)));
        if truthy(get(force, "limited_from_n")) {
            let v = py_max2(fg(entry, "limited_from_n", 0.0)?, py_float(&force["limited_from_n"])?);
            set(entry, "limited_from_n", vf(v));
        }
    }
    for (rank, entry) in result.iter_mut() {
        for key in ["side_n", "lift_n", "min_side_n", "ap_mm"] {
            let v = py_round(py_float(&entry[key])?, 1);
            set(entry, key, vf(v));
        }
        if let Some(l) = largest.get(rank) {
            if *l != 0.0 {
                set(entry, "tool_mm", vf(py_round(*l, 3)));
            }
        }
        if !truthy(&entry["assumed"]) {
            pop(entry, "assumed");
        }
    }
    Ok(result)
}

// py: backend/app/services/milling_holding_force.py::scale_feed @ aa4485c0587c
pub fn scale_feed(native: &mut Value, factor: f64) -> ScResult<()> {
    let Some(path) = native.get_mut("toolpath") else { return Ok(()) };
    if !truthy(path) {
        return Ok(());
    }
    if let Some(Value::Array(moves)) = path.get_mut("moves") {
        for mv in moves.iter_mut() {
            if truthy(get(mv, "feed_mm_min")) {
                let v = py_round(py_float(&mv["feed_mm_min"])? * factor, 1);
                set(mv, "feed_mm_min", vf(v));
            }
        }
    }
    if truthy(get(path, "feed_mm_min")) {
        let v = py_round(py_float(&path["feed_mm_min"])? * factor, 1);
        set(path, "feed_mm_min", vf(v));
    }
    Ok(())
}

// py: backend/app/services/milling_holding_force.py::scale_kind_feed @ 6919f195273f
pub fn scale_kind_feed(native: &mut Value, factor: f64, mask: &[u8], flag: u8) -> ScResult<()> {
    let Some(path) = native.get_mut("toolpath") else { return Ok(()) };
    if !truthy(path) {
        return Ok(());
    }
    if let Some(Value::Array(moves)) = path.get_mut("moves") {
        for (index, mv) in moves.iter_mut().enumerate() {
            if index < mask.len() && mask[index] == flag && truthy(get(mv, "feed_mm_min")) {
                let v = py_round(py_float(&mv["feed_mm_min"])? * factor, 1);
                set(mv, "feed_mm_min", vf(v));
            }
        }
    }
    if flag == 0 && truthy(get(path, "feed_mm_min")) {
        let v = py_round(py_float(&path["feed_mm_min"])? * factor, 1);
        set(path, "feed_mm_min", vf(v));
    }
    Ok(())
}

// py: backend/app/services/milling_holding_force.py::_factor @ 27b0a8e6ec0d
pub fn _factor(force: &Value, limit_n: f64) -> ScResult<f64> {
    let side = py_float(idx(force, "side_n")?)?;
    let first = py_float(or(get(force, "uncapped_side_n"), &force["side_n"]))?;
    let base = py_max2(first, side);
    let floor = if base > 0.0 { py_float(idx(force, "min_side_n")?)? / base } else { 1.0 };
    Ok(if base > 0.0 { py_max2(limit_n / base, floor) } else { 1.0 })
}

// py: backend/app/services/milling_holding_force.py::limit_paths @ 4428e2a780ce
pub fn limit_paths(natives: &mut [Value], limit_n: f64, kc: Option<f64>, machine: &Value) -> ScResult<Option<Value>> {
    let (mut from_n, mut factor_used, mut row_factor) = (0.0f64, 1.0f64, 1.0f64);
    for native in natives.iter_mut() {
        let Some(force) = toolpath_force(native, kc, machine)? else { continue };
        if !truthy(&force) || side_of(&force)? <= limit_n + EPS {
            continue;
        }
        let rows = get(&force, "rows").clone();
        let mask = if truthy(&rows) {
            let empty = json!({});
            slot_mask(or(get(native, "toolpath"), &empty))?
        } else {
            None
        };
        let Some(mask) = mask else {
            let factor = _factor(&force, limit_n)?;
            if factor >= 1.0 - 1e-6 {
                continue;
            }
            scale_feed(native, factor)?;
            from_n = py_max2(from_n, side_of(&force)?);
            factor_used = py_min2(factor_used, factor);
            continue;
        };
        for (kind, flag) in [("slot", 1u8), ("step", 0u8)] {
            let found = get(&rows, kind);
            if !truthy(found) || side_of(found)? <= limit_n + EPS {
                continue;
            }
            let factor = _factor(found, limit_n)?;
            if factor >= 1.0 - 1e-6 {
                continue;
            }
            scale_kind_feed(native, factor, &mask, flag)?;
            from_n = py_max2(from_n, side_of(&force)?);
            factor_used = py_min2(factor_used, factor);
            if flag == 0 {
                row_factor = py_min2(row_factor, factor);
            }
        }
    }
    if from_n == 0.0 {
        return Ok(None);
    }
    let mut pairs = vec![("limited_from_n", vf(py_round(from_n, 1))), ("feed_factor", vf(py_round(factor_used, 4)))];
    if row_factor < 1.0 {
        pairs.push(("row_feed_factor", vf(py_round(row_factor, 4))));
    }
    Ok(Some(obj(pairs)))
}

// py: backend/app/services/milling_holding_force.py::_holds @ d263896cabe7
pub fn _holds(natives: &[Value], limit_n: f64, kc: Option<f64>, machine: &Value) -> ScResult<bool> {
    let found = operation_force(natives, kc, machine)?;
    Ok(match found {
        None => true,
        Some(f) => side_of(&f)? <= limit_n * (1.0 + 1e-4) + 0.5,
    })
}

// py: backend/app/services/milling_holding_force.py::_radial_for @ 2f0462494f16
pub fn _radial_for(force: &Value, kc: f64, limit_n: f64) -> ScResult<Option<f64>> {
    let (diameter, ae, ap) = (ff(force, "tool_mm")?, ff(force, "ae_mm")?, ff(force, "ap_mm")?);
    let (teeth, fz) = (py_int_of(idx(force, "teeth")?)?, ff(force, "fz_mm")?);
    if ae >= diameter - 1e-6 {
        return Ok(None);
    }
    let side = |width: f64| edge_force(kc, diameter, teeth, fz, width, ap, None, None, None).side_n;
    let mut low = MIN_RADIAL_RATIO * diameter;
    if ae <= low + 1e-6 {
        return Ok(None);
    }
    if side(low) > limit_n {
        return Ok(Some(low));
    }
    let mut high = ae;
    for _ in 0..40 {
        let middle = (low + high) / 2.0;
        if side(middle) <= limit_n {
            low = middle;
        } else {
            high = middle;
        }
    }
    Ok(if low < ae - 1e-3 { Some(low) } else { None })
}

// py: backend/app/services/milling_holding_force.py::_engagements @ 81ce614639b3
pub fn _engagements(paths: &[Value]) -> Vec<(Value, Value, usize)> {
    let empty = json!({});
    paths
        .iter()
        .map(|native| {
            let path = or(get(native, "toolpath"), &empty);
            let engagement = or(get(or(get(path, "metadata"), &empty), "engagement"), &empty);
            (get(engagement, "ae_mm").clone(), get(engagement, "ap_mm").clone(), as_list(get(path, "moves")).len())
        })
        .collect()
}

fn same_engagements(a: &[(Value, Value, usize)], b: &[(Value, Value, usize)]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(x, y)| py_eq(&x.0, &y.0) && py_eq(&x.1, &y.1) && x.2 == y.2)
}

// py: backend/app/services/milling_holding_force.py::lighter_paths @ 2ca4ae4fc817
/// ``natives`` is changed in place (its feeds), as in Python. ``build(lighter)``: (the paths, a token); an Err is a set
/// that the generator refuses. Returns (the paths, the force record of the step, the token of the chosen build).
pub fn lighter_paths<T: Clone>(natives: &mut Vec<Value>, limit_n: f64, kc: Option<f64>, machine: &Value,
                               build: &dyn Fn(&Value) -> ScResult<(Vec<Value>, T)>,
                               seconds: &dyn Fn(&[Value]) -> ScResult<f64>) -> ScResult<(Vec<Value>, Option<Value>, Option<T>)> {
    let mut forces: Vec<(usize, Value)> = vec![];
    for (i, native) in natives.iter().enumerate() {
        if let Some(force) = toolpath_force(native, kc, machine)? {
            if truthy(&force) {
                forces.push((i, force));
            }
        }
    }
    let mut heavy: Vec<(usize, Value)> = vec![];
    for (i, f) in &forces {
        if side_of(f)? > limit_n + EPS {
            heavy.push((*i, f.clone()));
        }
    }
    let kc_value = match kc {
        Some(k) if k != 0.0 && !heavy.is_empty() => k,
        _ => {
            let held = limit_paths(natives, limit_n, kc, machine)?;
            return Ok((natives.clone(), held, None));
        }
    };
    let mut force = heavy[0].1.clone();
    for (_, f) in &heavy[1..] {
        if side_of(f)? > side_of(&force)? {
            force = f.clone();
        }
    }
    let heavy_side = side_of(&force)?;
    let mut rows = get(&force, "rows").clone();
    if !truthy(&rows) {
        rows = json!({});
    }
    let mut slot_depth: Option<f64> = None;
    let ratio;
    if truthy(get(&rows, "step")) && truthy(get(&rows, "slot")) {
        let (step, slot) = (rows["step"].clone(), rows["slot"].clone());
        let base = py_max2(py_float(or(get(&step, "uncapped_side_n"), &step["side_n"]))?, side_of(&step)?);
        ratio = py_min2(1.0, if base > 0.0 { limit_n / base } else { 1.0 });
        if truthy(get(&slot, "min_side_n")) && py_float(&slot["min_side_n"])? > limit_n {
            let slot_ap = fg(&slot, "ap_mm", 0.0)?;
            let d = py_max2(
                py_max2(slot_ap * limit_n / py_float(&slot["min_side_n"])?, MIN_DEPTH_RATIO * ff(&slot, "tool_mm")?),
                MIN_LIGHTER_DEPTH_MM,
            );
            slot_depth = if d < slot_ap - 1e-3 { Some(d) } else { None };
        }
        let mut picked = vec![];
        for key in ["ae_mm", "fz_mm", "ap_mm", "teeth", "tool_mm"] {
            if let Some(v) = step.get(key) {
                picked.push((key, v.clone()));
            }
        }
        force = merge(&[&force, &obj(picked)]);
    } else {
        rows = json!({});
        let base = py_max2(py_float(or(get(&force, "uncapped_side_n"), &force["side_n"]))?, side_of(&force)?);
        ratio = if base > 0.0 { limit_n / base } else { 1.0 };
    }
    let (diameter, ap, ae) = (ff(&force, "tool_mm")?, ff(&force, "ap_mm")?, ff(&force, "ae_mm")?);
    let mut sets: Vec<(&str, Value)> = vec![];
    let depth = py_max2(py_max2(ap * ratio, MIN_DEPTH_RATIO * diameter), MIN_LIGHTER_DEPTH_MM);
    let mut lighter_cut = vec![];
    if depth < ap - 1e-3 {
        lighter_cut.push(("ap", vf(py_round(depth, 4))));
    }
    if let Some(d) = slot_depth {
        if d != 0.0 {
            lighter_cut.push(("slot_ap", vf(py_round(d, 4))));
        }
    }
    if !lighter_cut.is_empty() {
        sets.push(("depth", obj(lighter_cut)));
    }
    let has_rows = truthy(&rows);
    let radial = if !has_rows || side_of(&rows["step"])? > limit_n + EPS { _radial_for(&force, kc_value, limit_n)? } else { None };
    if let Some(r) = radial {
        sets.push(("stepover", json!({"ae": vf(py_round(r, 4))})));
    }
    // (seconds, rule, lighter, paths, held, token)
    let mut options: Vec<(f64, &str, Value, Vec<Value>, Option<Value>, Option<T>)> = vec![];
    let base_engagements = _engagements(natives);
    for (rule, lighter) in sets {
        let Ok((mut built, token)) = build(&lighter) else { continue };
        if built.is_empty() || same_engagements(&_engagements(&built), &base_engagements) {
            continue;
        }
        let held = limit_paths(&mut built, limit_n, kc, machine)?;
        options.push((seconds(&built)?, rule, lighter, built, held, Some(token)));
    }
    let held = limit_paths(natives, limit_n, kc, machine)?;
    options.push((seconds(natives)?, "feed", json!({}), natives.clone(), held, None));
    if has_rows {
        let mut holding = vec![];
        for (i, option) in options.iter().enumerate() {
            if _holds(&option.3, limit_n, kc, machine)? {
                holding.push(i);
            }
        }
        if !holding.is_empty() {
            let mut kept = vec![];
            for (i, option) in options.into_iter().enumerate() {
                if holding.contains(&i) {
                    kept.push(option);
                }
            }
            options = kept;
        }
    }
    let mut best = 0usize;
    for i in 1..options.len() {
        if options[i].0 < options[best].0 - 1e-6 {
            best = i;
        }
    }
    let option_rows: Vec<Value> = options
        .iter()
        .map(|item| merge(&[&json!({"rule": item.1, "seconds": vf(py_round(item.0, 1))}), &item.2]))
        .collect();
    let (_time_s, rule, _lighter, built, held, token) = options.swap_remove(best);
    let chosen = operation_force(&built, kc, machine)?.unwrap_or_else(|| json!({}));
    let empty = json!({});
    let held_v = held.clone().unwrap_or_else(|| json!({}));
    let mut pairs = vec![
        ("limited_from_n", vf(py_round(heavy_side, 1))),
        ("rule", json!(rule)),
        ("feed_factor", vf(py_round(fo(get(&held_v, "feed_factor"), 1.0)?, 4))),
    ];
    if truthy(get(&held_v, "row_feed_factor")) {
        pairs.push(("row_feed_factor", held_v["row_feed_factor"].clone()));
    }
    pairs.extend([
        ("ap_mm", get(&chosen, "ap_mm").clone()),
        ("ae_mm", get(&chosen, "ae_mm").clone()),
        ("full_ap_mm", vf(py_round(ap, 3))),
        ("full_ae_mm", vf(py_round(ae, 3))),
        ("options", Value::Array(option_rows)),
    ]);
    let _ = empty;
    Ok((built, Some(obj(pairs)), token))
}

fn thread_re() -> &'static regex::Regex {
    static RE: LazyLock<regex::Regex> = LazyLock::new(|| regex::Regex::new(r"(?i)M\s*(\d+(?:\.\d+)?)").unwrap());
    &RE
}

// py: backend/app/services/milling_holding_force.py::stud_diameter @ b7d425ee72e7
pub fn stud_diameter(thread: &Value) -> ScResult<Option<f64>> {
    let text = py_str(or(thread, &Value::String(String::new())));
    match thread_re().captures(&text) {
        Some(found) => Ok(Some(py_float(&Value::String(found[1].to_string()))?)),
        None => Ok(None),
    }
}

// py: backend/app/services/milling_holding_force.py::strap_force @ 40ea226699b7
pub fn strap_force(specs: &[Value]) -> ScResult<(f64, Vec<String>, Value)> {
    let (mut forces, mut torques, mut studs) = (vec![], vec![], vec![]);
    for spec in specs {
        let force = machine_value(spec, &["strap_force_kn"]);
        let torque = machine_value(spec, &["stud_torque_nm"]);
        if let Some(f) = force {
            forces.push(f * 1000.0);
        }
        if let Some(t) = torque {
            torques.push(t);
            studs.push(stud_diameter(get(spec, "stud_thread"))?);
        }
    }
    if !forces.is_empty() {
        let least = forces.iter().copied().fold(forces[0], py_min2);
        return Ok((least, vec![], json!({"strap_force_kn": vf(py_round(least / 1000.0, 2))})));
    }
    if !torques.is_empty() {
        let torque = torques.iter().copied().fold(torques[0], py_min2);
        let stud = studs.iter().find_map(|v| v.filter(|x| *x != 0.0));
        let mut assumed: Vec<String> = if stud.is_some() { vec![] } else { vec!["stud thread".into()] };
        let preload = torque * 1000.0 / (NUT_FACTOR * stud.unwrap_or(ASSUMED_STUD_MM));
        assumed.push("strap lever".into());
        return Ok((preload * STRAP_LEVER_SHARE, assumed, json!({"stud_torque_nm": vf(torque)})));
    }
    Ok((ASSUMED_STRAP_FORCE_N, vec!["strap clamp force".into()], json!({})))
}

// py: backend/app/services/milling_holding_force.py::vise_force @ 1eb4c04c30f6
pub fn vise_force(specs: &Value) -> ScResult<(Option<f64>, Vec<String>, Value)> {
    let force = machine_value(specs, &["clamp_force_kn"]);
    let torque = machine_value(specs, &["handle_torque_nm"]);
    let setting = py_str(or(get(specs, "hydraulic_setting"), &Value::String(String::new()))).trim().to_string();
    let mut station = vec![];
    if let Some(t) = torque {
        station.push(("handle_torque_nm", vf(t)));
    }
    if !setting.is_empty() {
        station.push(("hydraulic_setting", json!(setting)));
    }
    let station = obj(station);
    if let Some(f) = force {
        return Ok((Some(f * 1000.0), vec![], station));
    }
    if let Some(t) = torque {
        return Ok((Some(t * VISE_KN_PER_NM * 1000.0), vec!["vise force per handle torque".into()], station));
    }
    Ok((None, vec![], station))
}

// py: backend/app/services/milling_holding_force.py::_check @ cf7c0abd1f88
pub fn _check(name: &str, need: f64, hold: f64, unit: &str) -> Value {
    let digits = if unit == "mm" { 3 } else { 1 };
    obj(vec![
        ("check", json!(name)),
        ("need", vf(py_round(need, digits))),
        ("hold", vf(py_round(hold, digits))),
        ("unit", json!(unit)),
        ("margin", if need > EPS { vf(py_round(hold / need, 2)) } else { Value::Null }),
        ("ok", json!(need <= hold + 1e-6)),
    ])
}

// py: backend/app/services/milling_holding_force.py::_allowed @ 398dc19c3e0a
pub fn _allowed(force: f64, checks: &[Value]) -> ScResult<f64> {
    let mut found = vec![];
    for check in checks {
        let need = ff(check, "need")?;
        if need > EPS {
            found.push(force * ff(check, "hold")? / need);
        }
    }
    let least = if found.is_empty() { f64::INFINITY } else { found.iter().copied().fold(found[0], py_min2) };
    Ok(py_round(least, 1))
}

// py: backend/app/services/milling_holding_force.py::_record @ 992c6861f078
pub fn _record(force: &Value, checks: Vec<Value>, values: &Value, assumed: &[String], extra: Vec<(&str, Value)>) -> ScResult<Value> {
    let failed: Vec<Value> = checks.iter().filter(|c| !truthy(&c["ok"])).map(|c| c["check"].clone()).collect();
    let side = ff(force, "side_n")?;
    let allowed = _allowed(side, &checks)?;
    let mut pairs = vec![
        ("side_n", vf(py_round(side, 1))),
        ("lift_n", vf(py_round(fg(force, "lift_n", 0.0)?, 1))),
        ("source", or(get(force, "source"), &json!("program")).clone()),
        ("safety_factor", idx(values, "holding_safety_factor")?.clone()),
        ("ok", json!(failed.is_empty())),
        ("checks", Value::Array(checks)),
    ];
    // Python order: side_n, lift_n, source, safety_factor, checks, ok.
    let ok = pairs.remove(4);
    pairs.push(ok);
    if !failed.is_empty() {
        pairs.push(("failed", Value::Array(failed)));
    }
    if allowed != f64::INFINITY {
        pairs.push(("allowed_side_n", vf(allowed)));
    }
    if truthy(get(force, "min_side_n")) {
        pairs.push(("min_side_n", force["min_side_n"].clone()));
    }
    if truthy(get(force, "step")) {
        pairs.push(("step", force["step"].clone()));
    }
    if truthy(get(force, "limited_from_n")) {
        pairs.push(("limited_from_n", force["limited_from_n"].clone()));
    }
    pairs.extend(extra);
    let mut names: Vec<Value> = as_list(get(force, "assumed")).to_vec();
    names.extend(assumed.iter().map(|s| json!(s)));
    pairs.push(("assumed", Value::Array(fromkeys_v(names))));
    Ok(obj(pairs))
}

// py: backend/app/services/milling_holding_force.py::default_force @ f68b396d58e0
pub fn default_force(values: &Value) -> ScResult<Value> {
    Ok(json!({"side_n": vf(ff(values, "holding_side_force_n")?), "lift_n": vf(ff(values, "holding_lift_force_n")?),
              "ap_mm": 0.0, "source": "assumed", "assumed": ["cutting force"]}))
}

// py: backend/app/services/milling_holding_force.py::holding_values @ d2d5b4077fc4
pub fn holding_values(values: &Value) -> ScResult<(f64, f64, Vec<String>)> {
    let assumed: Vec<String> = as_list(get(values, "assumed_keys"))
        .iter()
        .filter(|n| py_eq(n, &json!("holding_safety_factor")) || py_eq(n, &json!("holding_friction")))
        .map(py_str)
        .collect();
    Ok((ff(values, "holding_safety_factor")?, ff(values, "holding_friction")?, assumed))
}

// py: backend/app/services/milling_holding_force.py::_arm @ 5ce314f4f61b
pub fn _arm(height: f64, below: f64, force: &Value) -> ScResult<f64> {
    Ok(py_max2(height - below - fg(force, "ap_mm", 0.0)? / 2.0, 0.0))
}

// py: backend/app/services/milling_holding_force.py::vise_checks @ 283e01dabbf9
pub fn vise_checks(force: &Value, size: (f64, f64), height: f64, held: f64, clamp_n: f64, jaw_friction: f64, values: &Value,
                   density: f64, modulus: Option<f64>, contact: Option<f64>, form_fit: bool, assumed: &[String]) -> ScResult<Value> {
    let (factor, friction, names) = holding_values(values)?;
    let (side, lift) = (ff(force, "side_n")?, fg(force, "lift_n", 0.0)?);
    let length = match contact {
        Some(c) if c != 0.0 => c,
        _ => size.0,
    };
    let mass = density * size.0 * size.1 * height * 1e-6;
    let mut checks = vec![];
    if !form_fit {
        checks.push(_check("sliding", factor * side, 2.0 * jaw_friction * clamp_n, "N"));
    }
    let arm = _arm(height, held, force)?;
    let across = clamp_n * (held / 2.0 + friction * size.1);
    let along = friction * clamp_n * py_hypot(length, held);
    checks.push(_check("tipping", factor * side * arm / 1000.0, py_min2(across, along) / 1000.0, "N·m"));
    checks.push(_check("pull_out", factor * lift, 2.0 * jaw_friction * clamp_n + mass * GRAVITY, "N"));
    let mut extra: Vec<(&str, Value)> = vec![];
    let stick = height - held;
    let mut deflection_assumed: Vec<String> = vec![];
    let mut stick_extra = None;
    if stick > EPS {
        let mut limit = _number(get(values, "deflection_limit_mm"));
        let keyed = contains(as_list(get(values, "assumed_keys")), &json!("deflection_limit_mm"));
        if limit.is_none() || keyed {
            limit = Some(limit.unwrap_or(ASSUMED_DEFLECTION_LIMIT_MM));
            deflection_assumed.push("deflection_limit_mm".into());
        }
        let modulus = match modulus {
            Some(m) if m != 0.0 => m,
            _ => {
                deflection_assumed.push("Young's modulus of the material".into());
                DEFAULT_YOUNGS_MPA
            }
        };
        let (thick, wide) = if size.1 < length { (size.1, length) } else { (length, size.1) };
        let inertia = wide * thick.powf(3.0) / 12.0;
        let bend = side * stick.powf(3.0) / (3.0 * modulus * inertia);
        checks.push(_check("deflection", bend, limit.unwrap(), "mm"));
        stick_extra = Some(vf(py_round(stick, 1)));
    }
    extra.push(("grip_mm", vf(py_round(held, 1))));
    extra.push(("clamp_force_kn", vf(py_round(clamp_n / 1000.0, 2))));
    extra.push(("friction", vf(jaw_friction)));
    if let Some(s) = stick_extra {
        extra.push(("stick_out_mm", s));
    }
    let mut all: Vec<String> = names;
    all.extend(assumed.iter().cloned());
    all.extend(deflection_assumed);
    _record(force, checks, values, &all, extra)
}

// py: backend/app/services/milling_holding_force.py::strap_checks @ 2da5be3c19f0
pub fn strap_checks(force: &Value, size: (f64, f64), height: f64, straps: i64, strap_n: f64, values: &Value, density: f64,
                    assumed: &[String]) -> ScResult<Value> {
    let (factor, friction, names) = holding_values(values)?;
    let (side, lift) = (ff(force, "side_n")?, fg(force, "lift_n", 0.0)?);
    let total = straps as f64 * strap_n;
    let base = py_min2(size.0, size.1);
    let mass = density * size.0 * size.1 * height * 1e-6;
    let checks = vec![
        _check("sliding", factor * side, 2.0 * friction * total, "N"),
        _check("tipping", factor * side * _arm(height, 0.0, force)? / 1000.0,
               (total / 2.0 * base + mass * GRAVITY * base / 2.0) / 1000.0, "N·m"),
        _check("pull_out", factor * lift, total + mass * GRAVITY, "N"),
    ];
    let mut all = names;
    all.extend(assumed.iter().cloned());
    _record(force, checks, values, &all, vec![("straps", json!(straps)), ("strap_force_kn", vf(py_round(strap_n / 1000.0, 2)))])
}

/// The strap check with the real pad positions of every clamp stage. Not in the Python source.
///
/// `stages`: the pads of each stage, `cut`: `[x0, x1, y0, y1]` of the cuts, both from the middle of
/// the workpiece. On top of [`strap_checks`] (count and force only) the worst stage gives
/// - `twisting`: the side force at the cut corner furthest from the middle of the clamps, with the
///   spindle torque, against the friction moment of the pads;
/// - `tipping`: about each bottom edge, with every clamp at its own distance from that edge.
pub fn strap_plan_checks(force: &Value, size: (f64, f64), height: f64, stages: &[Vec<[f64; 2]>], cut: [f64; 4], strap_n: f64,
                         values: &Value, density: f64, assumed: &[String]) -> ScResult<Value> {
    let least = stages.iter().map(Vec::len).min().unwrap_or(0) as i64;
    let lumped = strap_checks(force, size, height, least, strap_n, values, density, assumed)?;
    if least == 0 {
        return Ok(lumped);
    }
    let (factor, friction, names) = holding_values(values)?;
    let side = ff(force, "side_n")?;
    let (hx, hy) = (size.0 / 2.0, size.1 / 2.0);
    let weight = density * size.0 * size.1 * height * 1e-6 * GRAVITY;
    let over = factor * side * _arm(height, 0.0, force)? / 1000.0;
    let spin = side * _number(get(force, "tool_mm")).unwrap_or(0.0) / 2.0;
    let cut = [cut[0].max(-hx), cut[1].min(hx), cut[2].max(-hy), cut[3].min(hy)];
    let (mut twist, mut tip): (Option<Value>, Option<Value>) = (None, None);
    let worse = |old: &Option<Value>, new: &Value| -> bool {
        let share = |v: &Value| get(v, "hold").as_f64().unwrap_or(0.0) / get(v, "need").as_f64().unwrap_or(0.0).max(EPS);
        old.as_ref().map_or(true, |o| share(new) < share(o))
    };
    for (index, pads) in stages.iter().enumerate() {
        let n = pads.len() as f64;
        let (cx, cy) = (pads.iter().map(|p| p[0]).sum::<f64>() / n, pads.iter().map(|p| p[1]).sum::<f64>() / n);
        let slide = 2.0 * friction * n * strap_n;
        // pads close together still turn against the pressure spread over the part
        let spread = py_hypot(size.0, size.1) / 6.0;
        let turn = 2.0 * friction * strap_n * pads.iter().map(|p| py_hypot(p[0] - cx, p[1] - cy).max(spread)).sum::<f64>();
        let arm = [(cut[0], cut[2]), (cut[0], cut[3]), (cut[1], cut[2]), (cut[1], cut[3])]
            .iter()
            .map(|c| py_hypot(c.0 - cx, c.1 - cy))
            .fold(0.0, f64::max);
        // side force and moment together (elliptic limit), written as one side force
        let moment = side * arm + spin;
        let need = factor * py_hypot(side, if turn > 0.0 { moment * slide / turn } else { f64::INFINITY });
        let stage = json!(index + 1);
        let row = merge(&[&_check("twisting", need, slide, "N"), &obj(vec![("stage", stage.clone())])]);
        if worse(&twist, &row) {
            twist = Some(row);
        }
        for (pad_arm, half) in [
            (pads.iter().map(|p| hx - p[0]).sum::<f64>(), hx),
            (pads.iter().map(|p| hx + p[0]).sum::<f64>(), hx),
            (pads.iter().map(|p| hy - p[1]).sum::<f64>(), hy),
            (pads.iter().map(|p| hy + p[1]).sum::<f64>(), hy),
        ] {
            let row = merge(&[
                &_check("tipping", over, (strap_n * pad_arm + weight * half) / 1000.0, "N·m"),
                &obj(vec![("stage", stage.clone())]),
            ]);
            if worse(&tip, &row) {
                tip = Some(row);
            }
        }
    }
    let mut checks = vec![];
    for check in as_list(get(&lumped, "checks")) {
        if py_eq(get(check, "check"), &json!("tipping")) {
            checks.extend(twist.take());
            checks.extend(tip.take());
        } else {
            checks.push(check.clone());
        }
    }
    let mut all = names;
    all.extend(assumed.iter().cloned());
    _record(force, checks, values, &all, vec![("straps", json!(least)), ("strap_force_kn", vf(py_round(strap_n / 1000.0, 2)))])
}

// py: backend/app/services/milling_holding_force.py::edge_checks @ 4f9b152e245a
pub fn edge_checks(force: &Value, size: (f64, f64), height: f64, clamp_n: f64, values: &Value, density: f64,
                   assumed: &[String]) -> ScResult<Value> {
    let (factor, friction, names) = holding_values(values)?;
    let side = ff(force, "side_n")?;
    let base = py_min2(size.0, size.1);
    let mass = density * size.0 * size.1 * height * 1e-6;
    let checks = vec![
        _check("sliding", factor * side, 2.0 * friction * clamp_n + friction * mass * GRAVITY, "N"),
        _check("tipping", factor * side * _arm(height, 0.0, force)? / 1000.0,
               (mass * GRAVITY * base / 2.0 + friction * clamp_n * base) / 1000.0, "N·m"),
    ];
    let mut all = names;
    all.extend(assumed.iter().cloned());
    _record(force, checks, values, &all, vec![("clamp_force_kn", vf(py_round(clamp_n / 1000.0, 2)))])
}

// py: backend/app/services/milling_holding_force.py::free_checks @ 35aceecf4be1
/// ``hold_nm``: None is 0.0.
pub fn free_checks(force: &Value, size: (f64, f64), height: f64, values: &Value, density: f64, hold_nm: Option<f64>,
                   lift_hold_n: Option<f64>, base: Option<f64>, assumed: &[String]) -> ScResult<Value> {
    let hold_nm = hold_nm.unwrap_or(0.0);
    let (factor, _friction, names) = holding_values(values)?;
    let (side, lift) = (ff(force, "side_n")?, fg(force, "lift_n", 0.0)?);
    let base = match base {
        Some(b) if b != 0.0 => b,
        _ => py_min2(size.0, size.1),
    };
    let mass = density * size.0 * size.1 * height * 1e-6;
    let mut checks = vec![_check("tipping", factor * side * _arm(height, 0.0, force)? / 1000.0,
                                 mass * GRAVITY * base / 2000.0 + hold_nm, "N·m")];
    if let Some(l) = lift_hold_n {
        checks.push(_check("pull_out", factor * lift, l + mass * GRAVITY, "N"));
    }
    let mut all = names;
    all.extend(assumed.iter().cloned());
    _record(force, checks, values, &all, vec![])
}

pub const CHECK_WORDS: [(&str, &str); 5] = [
    ("sliding", "moves it sideways"),
    ("twisting", "turns it on the table"),
    ("tipping", "tips it"),
    ("pull_out", "lifts it (the upward pull of the cut)"),
    ("deflection", "bends it more than the limit"),
];

// py: backend/app/services/milling_holding_force.py::failure_text @ 5bda85cadd80
pub fn failure_text(record: &Value, holding: &str) -> ScResult<String> {
    let mut words = vec![];
    for check in as_list(get(record, "checks")) {
        if truthy(idx(check, "ok")?) {
            continue;
        }
        let name = py_str(idx(check, "check")?);
        let word = CHECK_WORDS.iter().find(|(k, _)| *k == name).map(|(_, w)| w.to_string()).unwrap_or(name.clone());
        let unit = py_str(idx(check, "unit")?);
        words.push(format!(
            "{} ({} {} needed{}, {} {} held)",
            word,
            gv(idx(check, "need")?)?,
            unit,
            if unit != "mm" { " with the safety factor" } else { "" },
            gv(idx(check, "hold")?)?,
            unit
        ));
    }
    let source = if py_eq(get(record, "source"), &json!("program")) {
        "the cutting force of the setup"
    } else {
        "the assumed cutting force"
    };
    Ok(format!("In the {holding}, {source} of {} N: {}.", gv(idx(record, "side_n")?)?, words.join("; ")))
}

/// `section.bounds`.
pub fn bounds(section: &Geometry) -> ScResult<(f64, f64, f64, f64)> {
    section.bounds()
}

// py: backend/app/services/milling_holding_force.py::jaw_contacts @ 97a001f6d39f
pub fn jaw_contacts(section: &Geometry, jaw_width: f64) -> ScResult<(f64, f64)> {
    let ring = section.exterior_coords()?;
    let b = bounds(section)?;
    let (v_low, v_high) = (b.1, b.3);
    let half = jaw_width / 2.0;
    let span = |line: f64| -> f64 {
        let (mut lows, mut highs) = (vec![], vec![]);
        for w in ring.windows(2) {
            let ((u0, v0), (u1, v1)) = (w[0], w[1]);
            if (v0 - line).abs() > FLAT_TOLERANCE_MM || (v1 - line).abs() > FLAT_TOLERANCE_MM {
                continue;
            }
            let length = py_hypot(u1 - u0, v1 - v0);
            if length <= EPS || (v1 - v0).abs() > length * FLAT_ANGLE_RAD.sin() + 1e-6 {
                continue;
            }
            let (low, high) = (py_max2(py_min2(u0, u1), -half), py_min2(py_max2(u0, u1), half));
            if high > low {
                lows.push(low);
                highs.push(high);
            }
        }
        if lows.is_empty() {
            0.0
        } else {
            highs.iter().copied().fold(highs[0], py_max2) - lows.iter().copied().fold(lows[0], py_min2)
        }
    };
    Ok((span(v_low), span(v_high)))
}

// py: backend/app/services/milling_holding_force.py::grip_face_reason @ 7685a8982a24
pub fn grip_face_reason(section: &Geometry, jaw_width: f64, contact_min: f64) -> ScResult<(Option<String>, f64)> {
    let (front, back) = jaw_contacts(section, jaw_width)?;
    let b = bounds(section)?;
    let width = py_min2(b.2 - b.0, jaw_width);
    let need = py_min2(contact_min, 0.9 * width);
    let short: Vec<&str> = [("front", front), ("back", back)].iter().filter(|(_, v)| v + 1e-6 < need).map(|(n, _)| *n).collect();
    if short.is_empty() {
        return Ok((None, py_min2(front, back)));
    }
    let named = [("front", front), ("back", back)]
        .iter()
        .filter(|(n, _)| short.contains(n))
        .map(|(n, v)| format!("the {n} jaw {} mm", ff_spec(".1f", *v)))
        .collect::<Vec<_>>()
        .join(" and ");
    Ok((
        Some(format!(
            "The vise jaws need a flat face of the part on each side ({} mm at least): {named}. A curve against a jaw touches it at one point and the part can turn.",
            gf(need)
        )),
        py_min2(front, back),
    ))
}
