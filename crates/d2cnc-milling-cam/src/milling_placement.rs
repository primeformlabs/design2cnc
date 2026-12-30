//! 1:1 Rust port of `backend/app/services/milling_placement.py` (2619 lines, 87 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_holding_force as holding_force;
use crate::milling_holding_solids::w4::*;
use crate::milling_holding_solids::{
    clamp_footprint, hardware_values, holding_solids, py_max2, py_min2, HARDWARE_DEFAULTS, RETRACT_CLEARANCE_MM, TOOL_DEFAULTS,
};
use crate::milling_math_program::shp::Geom;
use crate::shared::prelude::*;
use std::cell::RefCell;
use std::collections::HashMap;
use std::sync::LazyLock;

/// `machine_reach._number` (the placement imports it from there).
fn _number(value: &Value) -> Option<f64> {
    mr_number(value)
}

/// A box (x0, x1, y0, y1).
pub type Bx = [f64; 4];
/// The vise zero check of a turn at the vise station (``milling_datum_plan.station_turn_check``).
pub type TurnCheck = Box<dyn Fn(&Value) -> ScResult<Option<String>>>;
/// The section of the workpiece that the jaws grip at a depth (``section`` of ``place_setup``).
pub type SectionFn<'a> = &'a dyn Fn(f64) -> ScResult<Option<Geom>>;

pub const EPS: f64 = 1e-6;
/// ``PLACEMENT_DEFAULTS`` in its order.
pub const PLACEMENT_DEFAULTS: [(&str, f64); 13] = [
    ("clamp_clearance_mm", 10.0),
    ("clamp_spacing_mm", 300.0),
    ("vise_grip_mm", 5.0),
    ("jaw_clearance_mm", 1.0),
    ("holder_diameter_mm", 50.0),
    ("retract_clearance_mm", RETRACT_CLEARANCE_MM),
    ("holding_side_force_n", 1500.0),
    ("holding_safety_factor", 2.5),
    ("holding_friction", 0.15),
    ("holding_lift_force_n", 500.0),
    ("serrated_jaw_friction", 0.3),
    ("vise_contact_min_mm", 5.0),
    ("deflection_limit_mm", 0.05),
];

fn placement_defaults() -> impl Iterator<Item = (&'static str, f64)> {
    PLACEMENT_DEFAULTS.iter().copied().filter(|(k, _)| !k.is_empty())
}

/// ``PLACEMENT_DEFAULTS[key]``.
pub fn placement_default(key: &str) -> f64 {
    placement_defaults().find(|(k, _)| *k == key).map(|(_, v)| v).unwrap_or(0.0)
}

/// ``{**PLACEMENT_DEFAULTS, **values}``.
fn with_defaults(values: &Value) -> Value {
    let mut pairs: Vec<(&str, Value)> = placement_defaults().map(|(k, v)| (k, vf(v))).collect();
    let base = obj(std::mem::take(&mut pairs));
    merge(&[&base, values])
}

pub const HOLDING_KEYS: [&str; 5] =
    ["holding_safety_factor", "holding_friction", "serrated_jaw_friction", "vise_contact_min_mm", "deflection_limit_mm"];
pub const TABLE_SLOT_WIDTH_MM: f64 = 18.0;
pub const TABLE_SLOT_PITCH_MM: f64 = 100.0;
pub const VISE_CLAMP_FORCE_N: f64 = 20000.0;
pub static STRAP_DEFAULTS: LazyLock<Value> =
    LazyLock::new(|| json!({"count": 6, "length": 150.0, "width": 30.0, "capacity": 100.0}));
pub const STRAP_REACH_EPS: f64 = 0.15;
pub static EDGE_DEFAULTS: LazyLock<Value> = LazyLock::new(|| {
    json!({"clamps": 2, "stops": 2, "length": 60.0, "width": 40.0, "height": 30.0, "force_kn": 10.0})
});
pub const DEFAULT_DENSITY_G_CM3: f64 = 2.7;
pub static ANGLE_DEFAULTS: LazyLock<Value> = LazyLock::new(|| {
    json!({"count": 2, "length": 300.0, "height": 250.0, "base": 200.0, "wall": 25.0, "load_kg": 500.0,
           "clamp_force_kn": 5.0})
});
pub const SUBPLATE_THICKNESS: f64 = 25.0;
pub const SUBPLATE_MARGIN: f64 = 40.0;
pub const SUBPLATE_SPOIL: f64 = 2.0;
pub const SUBPLATE_DOWEL_MM: f64 = 6.0;
pub const SUBPLATE_ENGAGEMENT_MM: f64 = 10.0;
pub const SOFT_JAW_THICKNESS: f64 = 25.0;
pub const SOFT_JAW_FLOOR: f64 = 5.0;
pub const SOFT_JAW_DENSITY_G_CM3: f64 = 2.7;
pub const SOFT_JAW_MATERIAL: &str = "aluminium";
pub const NO_RELEASE_RULE: [(&str, &str); 1] = [("soft_jaws", "We have no plan yet to cut the soft jaw pocket for this setup.")];
pub const OPPOSITE_FACES: [(&str, &str); 6] = [(">Z", "<Z"), ("<Z", ">Z"), (">X", "<X"), ("<X", ">X"), (">Y", "<Y"), ("<Y", ">Y")];
pub const ANGLE_CLAMP_JAW: f64 = 40.0;
pub const ANGLE_CLAMP_FRAME: f64 = 60.0;
pub const ANGLE_CLAMP_REACH: f64 = 40.0;
pub const ANGLE_CLAMP_HEIGHT: f64 = 60.0;
pub const SEARCH_STEP_MM: f64 = 2.0;
pub const PAD_STEP_MM: f64 = 5.0;
pub const MAX_CANDIDATES: f64 = 150.0;
use crate::milling_nc_post::QUARTER_TURNS;

fn lookup<'a>(table: &[(&'a str, &'a str)], key: &str) -> Option<&'a str> {
    table.iter().find(|(k, _)| *k == key).map(|(_, v)| *v)
}

fn s(text: &str) -> Value {
    Value::String(text.to_string())
}

fn empty() -> Value {
    json!({})
}

/// `x or default` of an optional number (None and 0.0 are falsy).
fn or_f(x: Option<f64>, default: f64) -> f64 {
    match x {
        Some(v) if v != 0.0 => v,
        _ => default,
    }
}

fn t(x: Option<f64>) -> bool {
    matches!(x, Some(v) if v != 0.0)
}

fn opt_v(x: Option<f64>) -> Value {
    x.map(vf).unwrap_or(Value::Null)
}

/// `float(d.get(k, default))` (the key present wins, also with a falsy value).
fn fget(d: &Value, k: &str, default: f64) -> ScResult<f64> {
    match d.get(k) {
        Some(v) => py_float(v),
        None => Ok(default),
    }
}

/// `int(v or default)`.
fn int_or(v: &Value, default: i64) -> ScResult<i64> {
    if truthy(v) {
        py_int_of(v)
    } else {
        Ok(default)
    }
}

fn first_min_by(values: &[f64], key: impl Fn(f64) -> f64) -> Option<f64> {
    let mut best: Option<(f64, f64)> = None;
    for &v in values {
        let k = key(v);
        if best.map(|(bk, _)| k < bk).unwrap_or(true) {
            best = Some((k, v));
        }
    }
    best.map(|(_, v)| v)
}

fn fmax(values: &[f64]) -> Option<f64> {
    let mut it = values.iter().copied();
    let first = it.next()?;
    Some(it.fold(first, py_max2))
}

fn fmin(values: &[f64]) -> Option<f64> {
    let mut it = values.iter().copied();
    let first = it.next()?;
    Some(it.fold(first, py_min2))
}

fn sorted_f(values: &[f64], reverse: bool) -> Vec<f64> {
    let mut out = values.to_vec();
    if reverse {
        out.sort_by(|a, b| b.partial_cmp(a).unwrap_or(std::cmp::Ordering::Equal));
    } else {
        out.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    }
    out
}

/// `sorted(values, key=lambda v: abs(v - preferred))` (stable).
fn sorted_near(values: &[f64], preferred: f64) -> Vec<f64> {
    let mut out = values.to_vec();
    out.sort_by(|a, b| (a - preferred).abs().partial_cmp(&(b - preferred).abs()).unwrap_or(std::cmp::Ordering::Equal));
    out
}

fn bx_of(v: &Value) -> ScResult<Bx> {
    let items = floats(v)?;
    if items.len() != 4 {
        return Err(ScError::value_error(format!("expected 4 values to unpack (got {})", items.len())));
    }
    Ok([items[0], items[1], items[2], items[3]])
}

fn index_of(slots: &[f64], value: f64) -> ScResult<i64> {
    slots
        .iter()
        .position(|s| *s == value)
        .map(|i| i as i64)
        .ok_or_else(|| ScError::value_error(format!("{} is not in list", py_float_repr(value))))
}

/// The table of ``table_layout`` as numbers.
#[derive(Clone, Debug)]
pub struct Lay {
    pub length: f64,
    pub width: f64,
    pub slot_width: f64,
    pub slots: Vec<f64>,
    pub reach: [f64; 4],
    pub overhang: f64,
}

pub fn lay(layout: &Value) -> ScResult<Lay> {
    Ok(Lay {
        length: ff(layout, "length")?,
        width: ff(layout, "width")?,
        slot_width: ff(layout, "slot_width")?,
        slots: floats(idx(layout, "slots")?)?,
        reach: bx_of(idx(layout, "reach")?)?,
        overhang: fg(layout, "overhang", 0.0)?,
    })
}

// py: backend/app/services/milling_placement.py::placement_values @ 3aadedd799a8
pub fn placement_values(rates: &Value) -> ScResult<Value> {
    let rates = if truthy(rates) { rates.clone() } else { empty() };
    let mut values = JsonMap::new();
    let mut assumed: Vec<String> = vec![];
    for (key, default) in placement_defaults() {
        let value = py_float(get(&rates, key)).unwrap_or(default);
        let v = if value.is_finite() && value > 0.0 { value } else { default };
        values.insert(key.to_string(), vf(v));
        if HOLDING_KEYS.contains(&key) && v == default && !_given(get(&rates, key)) {
            assumed.push(key.to_string());
        }
    }
    values.insert("assumed_keys".into(), vstrs(&assumed));
    Ok(Value::Object(values))
}

// py: backend/app/services/milling_placement.py::_given @ 9835af660280
pub fn _given(value: &Value) -> bool {
    match py_float(value) {
        Ok(number) => number.is_finite() && number > 0.0,
        Err(_) => false,
    }
}

// py: backend/app/services/milling_placement.py::table_layout @ 38f2b663ae47
pub fn table_layout(values: &Value) -> ScResult<Option<Value>> {
    let mut assumed: Vec<String> = vec![];
    let mut travel = [machine_value(values, &["travels", "x"]), machine_value(values, &["travels", "y"])];
    let (mut length, mut width) = (machine_value(values, &["table_size", "length"]), machine_value(values, &["table_size", "width"]));
    if !(t(length) && t(width)) {
        if !(t(travel[0]) && t(travel[1])) {
            return Ok(None);
        }
        length = Some(or_f(length, travel[0].unwrap()));
        width = Some(or_f(width, travel[1].unwrap()));
        assumed.push("table size".into());
    }
    let (length, width) = (length.unwrap(), width.unwrap());
    if !(t(travel[0]) && t(travel[1])) {
        travel = [Some(or_f(travel[0], length)), Some(or_f(travel[1], width))];
        assumed.push("travels".into());
    }
    let travel = [travel[0].unwrap(), travel[1].unwrap()];
    let count = machine_value(values, &["t_slots", "count"]);
    let (slot, pitch) = (machine_value(values, &["t_slots", "width"]), machine_value(values, &["t_slots", "pitch"]));
    let first = machine_value(values, &["t_slots", "first_offset"]);
    let slot = if !t(slot) {
        assumed.push("T-slot size".into());
        TABLE_SLOT_WIDTH_MM
    } else {
        slot.unwrap()
    };
    let pitch = if !t(pitch) {
        let p = if t(count) { py_round(width / (py_int(count.unwrap())? + 1) as f64, 1) } else { TABLE_SLOT_PITCH_MM };
        assumed.push("distance between slots".into());
        p
    } else {
        pitch.unwrap()
    };
    let count: i64 = if !t(count) {
        let c = std::cmp::max(1, py_int(py_floordiv(width, pitch)?)? - 1);
        assumed.push("T-slots".into());
        c
    } else {
        py_int(count.unwrap())?
    };
    let first = if !t(first) {
        let f = or_f(Some(py_round(py_max2(width - (count - 1) as f64 * pitch, 0.0) / 2.0, 1)), pitch);
        assumed.push("first slot from the front edge".into());
        f
    } else {
        first.unwrap()
    };
    let mut origin = [_signed(values, &["reach_origin", "x"]), _signed(values, &["reach_origin", "y"])];
    if origin.iter().any(|o| o.is_none()) {
        origin = [
            Some(origin[0].unwrap_or_else(|| py_round((length - travel[0]) / 2.0, 1))),
            Some(origin[1].unwrap_or_else(|| py_round((width - travel[1]) / 2.0, 1))),
        ];
        assumed.push("spindle position".into());
    }
    let origin = [origin[0].unwrap(), origin[1].unwrap()];
    let slots: Vec<f64> = (0..count)
        .filter(|index| first + *index as f64 * pitch <= width + EPS)
        .map(|index| py_round(first + index as f64 * pitch, 3))
        .collect();
    Ok(Some(obj(vec![
        ("length", vf(length)),
        ("width", vf(width)),
        ("slot_width", vf(slot)),
        ("slots", vfl(&slots)),
        ("reach", vfl(&[origin[0], origin[0] + travel[0], origin[1], origin[1] + travel[1]])),
        ("overhang", vf(or_f(machine_value(values, &["max_overhang"]), 0.0))),
        ("assumed", vstrs(&assumed)),
    ])))
}

// py: backend/app/services/milling_placement.py::_signed @ 1847b1ff438e
pub fn _signed(values: &Value, path: &[&str]) -> Option<f64> {
    let mut item: &Value = values;
    for key in path {
        item = if is_dict(item) { get(item, key) } else { &NONE };
    }
    if is_dict(item) {
        item = get(item, "value");
    }
    if matches!(item, Value::Bool(_)) {
        return None;
    }
    let number = py_float(item).ok()?;
    if number.is_finite() {
        Some(number)
    } else {
        None
    }
}

// py: backend/app/services/milling_placement.py::_spec @ 97d2e6f003c1
pub fn _spec(item: &Value, key: &str) -> Option<f64> {
    let e = empty();
    machine_value(or(get(item, "specs"), &e), &[key])
}

fn numbers_re() -> &'static regex::Regex {
    static RE: LazyLock<regex::Regex> = LazyLock::new(|| regex::Regex::new(r"\d+(?:\.\d+)?").unwrap());
    &RE
}

fn split_re() -> &'static regex::Regex {
    static RE: LazyLock<regex::Regex> = LazyLock::new(|| regex::Regex::new(r"[,;\n]+").unwrap());
    &RE
}

/// `d.get(a, d.get(b))`.
fn get2<'a>(d: &'a Value, a: &str, b: &str) -> &'a Value {
    match d.get(a) {
        Some(v) => v,
        None => get(d, b),
    }
}

fn size_v(count: i64, length: f64, width: f64) -> Value {
    obj(vec![("count", json!(count)), ("length", vf(length)), ("width", vf(width))])
}

// py: backend/app/services/milling_placement.py::strap_sizes_of @ 781e8a2c1fb4
pub fn strap_sizes_of(specs: &Value) -> ScResult<Vec<Value>> {
    let raw = get(specs, "strap_sizes");
    let mut rows: Vec<(Value, Value, Value)> = vec![];
    if let Value::String(text) = raw {
        for part in split_re().split(text) {
            let numbers: Vec<&str> = numbers_re().find_iter(part).map(|m| m.as_str()).collect();
            if numbers.len() == 3 {
                rows.push((s(numbers[0]), s(numbers[1]), s(numbers[2])));
            }
        }
    } else if let Value::Array(items) = raw {
        for row in items {
            if is_dict(row) {
                rows.push((get(row, "count").clone(), get2(row, "length_mm", "length").clone(), get2(row, "width_mm", "width").clone()));
            }
        }
    }
    let mut sizes = vec![];
    for (count, length, width) in &rows {
        let (count, length, width) = (_number(count), _number(length), _number(width));
        if let (Some(c), Some(l), Some(w)) = (count, length, width) {
            if c != 0.0 && l != 0.0 && w != 0.0 && c > 0.0 && l > 0.0 && w > 0.0 {
                sizes.push(size_v(py_int(c)?, l, w));
            }
        }
    }
    if !sizes.is_empty() {
        return Ok(sizes);
    }
    let (count, length, width) =
        (machine_value(specs, &["strap_count"]), machine_value(specs, &["strap_length_mm"]), machine_value(specs, &["strap_width_mm"]));
    if t(count) && t(length) && t(width) {
        Ok(vec![size_v(py_int(count.unwrap())?, length.unwrap(), width.unwrap())])
    } else {
        Ok(vec![])
    }
}

// py: backend/app/services/milling_placement.py::strap_sizes @ 07a669f0325f
pub fn strap_sizes(straps: &Value) -> ScResult<Vec<Value>> {
    let sizes: Vec<Value> = if truthy(get(straps, "sizes")) {
        as_list(&straps["sizes"]).to_vec()
    } else {
        vec![obj(vec![
            ("count", idx(straps, "count")?.clone()),
            ("length", idx(straps, "length")?.clone()),
            ("width", idx(straps, "width")?.clone()),
        ])]
    };
    let mut keyed: Vec<((f64, f64), Value)> = vec![];
    for size in sizes {
        keyed.push(((-ff(&size, "length")?, -ff(&size, "width")?), size));
    }
    keyed.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    Ok(keyed.into_iter().map(|(_, v)| v).collect())
}

/// A strap clamp of a clamping (the Python dict: edge, pad_mm, stud_mm, slot, local, footprint).
#[derive(Clone, Debug, PartialEq)]
pub struct Clamp {
    pub edge: &'static str,
    pub pad_mm: [f64; 2],
    pub stud_mm: [f64; 2],
    pub slot: i64,
    pub local: [f64; 2],
    pub footprint: Vec<Bx>,
}

// py: backend/app/services/milling_placement.py::strap_choice @ 824d7f5933e8
pub fn strap_choice(clamps: &[Clamp], straps: &Value) -> ScResult<Option<Vec<Value>>> {
    if clamps.len() as i64 > py_int_of(idx(straps, "count")?)? {
        return Ok(None);
    }
    let mut left: Vec<(f64, f64, f64)> = vec![];
    for size in strap_sizes(straps)? {
        left.push((ff(&size, "length")?, ff(&size, "width")?, ff(&size, "count")?));
    }
    left.sort_by(|a, b| (a.0, a.1).partial_cmp(&(b.0, b.1)).unwrap_or(std::cmp::Ordering::Equal));
    let mut order: Vec<usize> = (0..clamps.len()).collect();
    order.sort_by(|a, b| (-_strap_reach(&clamps[*a])).partial_cmp(&(-_strap_reach(&clamps[*b]))).unwrap_or(std::cmp::Ordering::Equal));
    let mut chosen: HashMap<usize, Value> = HashMap::new();
    for index in order {
        let need = _strap_reach(&clamps[index]);
        let Some(size) = left.iter_mut().find(|size| size.2 > 0.0 && size.0 / 2.0 + STRAP_REACH_EPS >= need) else {
            return Ok(None);
        };
        size.2 -= 1.0;
        chosen.insert(index, obj(vec![("length_mm", vf(size.0)), ("width_mm", vf(size.1))]));
    }
    Ok(Some((0..clamps.len()).map(|i| chosen.remove(&i).unwrap()).collect()))
}

// py: backend/app/services/milling_placement.py::_strap_reach @ d6e28d627e20
pub fn _strap_reach(clamp: &Clamp) -> f64 {
    let ([px, py], [sx, sy]) = (clamp.pad_mm, clamp.stud_mm);
    py_hypot(px - sx, py - sy)
}

// py: backend/app/services/milling_placement.py::_straps_fit @ 9de17f153641
pub fn _straps_fit(clamps: &[Clamp], straps: &Value, min_clamps: i64) -> ScResult<bool> {
    let n = clamps.len() as f64;
    Ok(min_clamps as f64 <= n && n <= ff(straps, "count")? && strap_choice(clamps, straps)?.is_some())
}

fn strap_force_call(specs: &[Value]) -> ScResult<(f64, Vec<String>, Value)> {
    holding_force::strap_force(specs)
}

// py: backend/app/services/milling_placement.py::holding_kit @ 79cbb2274007
pub fn holding_kit(items: &[Value], slot_width: Option<f64>) -> ScResult<Value> {
    let mut vises: Vec<Value> = vec![];
    let (mut s_count, mut s_length, mut s_width) = (0i64, 0.0f64, 0.0f64);
    let mut s_capacity: Option<f64> = None;
    let mut s_item_ids: Vec<Value> = vec![];
    // (length, width, count) of each strap size, in order of the first.
    let mut s_sizes: Vec<(f64, f64, i64)> = vec![];
    let (mut parallels, mut stops): (Vec<Value>, Vec<Value>) = (vec![], vec![]);
    let (mut e_clamps, mut e_stops) = (0i64, 0i64);
    let mut e_sizes = [0.0f64; 4]; // length, width, height, force_kn
    let mut e_item_ids: Vec<Value> = vec![];
    let mut a_count = 0i64;
    let mut a_sizes = [0.0f64; 5]; // length, height, base, wall, load_kg
    let mut a_item_ids: Vec<Value> = vec![];
    let mut specs: Vec<Value> = vec![];
    let e = empty();
    for item in items {
        let status = get(item, "status");
        let ok_status = status.is_null() || py_eq(status, &s("available")) || py_eq(status, &s("in_use"));
        if !ok_status || fo(get(item, "quantity"), 0.0)? <= 0.0 {
            continue;
        }
        let key = _spec(item, "slot_width_mm");
        if let (Some(sw), Some(k)) = (slot_width, key) {
            if sw != 0.0 && k != 0.0 && (k - sw).abs() > 0.5 {
                continue;
            }
        }
        let category = get(item, "category");
        let item_specs = or(get(item, "specs"), &e);
        let clamp_type = py_str(or(get(item_specs, "clamp_type"), &s("")));
        if py_eq(category, &s("machine_vise")) {
            let (jaw, opening) = (_spec(item, "jaw_width_mm"), _spec(item, "max_opening_mm"));
            if t(jaw) && t(opening) {
                let (force, force_assumed, station) = holding_force::vise_force(item_specs)?;
                let jaw_type = py_str(or(get(item_specs, "jaw_type"), &s(""))).trim().to_lowercase();
                let mut assumed = force_assumed.clone();
                if !t(force) {
                    assumed.push("vise clamping force".into());
                }
                let mut pairs = vec![
                    ("id", get(item, "id").clone()),
                    ("jaw_width", opt_v(jaw)),
                    ("opening", opt_v(opening)),
                    ("body_length", opt_v(_spec(item, "body_length_mm"))),
                    ("body_width", opt_v(_spec(item, "body_width_mm"))),
                    ("jaw_height", opt_v(_spec(item, "jaw_height_mm"))),
                    ("height", opt_v(_spec(item, "height_mm"))),
                    ("clamp_force_n", vf(or_f(force, VISE_CLAMP_FORCE_N))),
                ];
                if truthy(get(item_specs, "fixed_jaw")) {
                    pairs.push(("fixed_jaw", s(&lower(&item_specs["fixed_jaw"]))));
                }
                if jaw_type == "smooth" || jaw_type == "serrated" {
                    pairs.push(("jaw_type", s(&jaw_type)));
                } else {
                    pairs.push(("holding_assumed", json!(["vise jaw type"])));
                }
                let mut vise = obj(pairs);
                vise = merge(&[&vise, &station]);
                if !assumed.is_empty() {
                    set(&mut vise, "assumed", vstrs(&assumed));
                }
                vises.push(vise);
            }
        } else if py_eq(category, &s("parallels")) {
            let height = _spec(item, "height_mm");
            if t(height) {
                parallels.push(obj(vec![
                    ("item_id", get(item, "id").clone()),
                    ("height_mm", opt_v(height)),
                    ("pair_tolerance_mm", opt_v(_spec(item, "pair_tolerance_mm"))),
                ]));
            }
        } else if py_eq(category, &s("vise_stop")) {
            let side = lower(or(get(item_specs, "side"), &s("")));
            stops.push(obj(vec![
                ("item_id", get(item, "id").clone()),
                ("side", if side.is_empty() { Value::Null } else { s(&side) }),
                ("contact_height_mm", opt_v(_spec(item, "contact_height_mm"))),
            ]));
        } else if py_eq(category, &s("angle_plate")) {
            let (length, face) = (_spec(item, "face_length_mm"), _spec(item, "face_height_mm"));
            if t(length) && t(face) {
                a_count += int_or(get(item, "quantity"), 1)?;
                for (i, spec) in ["face_length_mm", "face_height_mm", "base_depth_mm", "wall_mm", "max_load_kg"].iter().enumerate() {
                    a_sizes[i] = py_max2(a_sizes[i], or_f(_spec(item, spec), 0.0));
                }
                a_item_ids.push(get(item, "id").clone());
            }
        } else if py_eq(category, &s("clamp")) && (clamp_type == "Edge clamp" || clamp_type == "Fixed stop") {
            let quantity = int_or(get(item, "quantity"), 1)?;
            if py_eq(get(item_specs, "clamp_type"), &s("Edge clamp")) {
                e_clamps += quantity;
            } else {
                e_stops += quantity;
            }
            for (i, spec) in ["body_length_mm", "body_width_mm", "height_mm", "force_kn"].iter().enumerate() {
                e_sizes[i] = py_max2(e_sizes[i], or_f(_spec(item, spec), 0.0));
            }
            e_item_ids.push(get(item, "id").clone());
        } else if py_eq(category, &s("clamp")) {
            let sizes = strap_sizes_of(item_specs)?;
            if !sizes.is_empty() {
                for size in &sizes {
                    let count = py_int_of(&size["count"])? * int_or(get(item, "quantity"), 1)?;
                    let (length, width) = (ff(size, "length")?, ff(size, "width")?);
                    if let Some(same) = s_sizes.iter_mut().find(|row| row.0 == length && row.1 == width) {
                        same.2 += count;
                    } else {
                        s_sizes.push((length, width, count));
                    }
                    s_count += count;
                    s_length = py_max2(s_length, length);
                    s_width = py_max2(s_width, width);
                }
                let capacity = _spec(item, "capacity_mm");
                if t(capacity) {
                    s_capacity = Some(py_max2(s_capacity.unwrap_or(0.0), capacity.unwrap()));
                }
                s_item_ids.push(get(item, "id").clone());
                specs.push(item_specs.clone());
            }
        }
    }
    let mut owned_edges = Value::Null;
    if e_clamps != 0 && e_stops != 0 {
        let d = &*EDGE_DEFAULTS;
        owned_edges = obj(vec![
            ("clamps", json!(e_clamps)),
            ("stops", json!(e_stops)),
            ("length", vf(or_f(Some(e_sizes[0]), ff(d, "length")?))),
            ("width", vf(or_f(Some(e_sizes[1]), ff(d, "width")?))),
            ("height", vf(or_f(Some(e_sizes[2]), ff(d, "height")?))),
            ("force_kn", vf(or_f(Some(e_sizes[3]), ff(d, "force_kn")?))),
            ("item_ids", Value::Array(e_item_ids)),
        ]);
    }
    let mut owned_angles = Value::Null;
    if a_count != 0 {
        let d = &*ANGLE_DEFAULTS;
        owned_angles = obj(vec![
            ("count", json!(a_count)),
            ("length", vf(a_sizes[0])),
            ("height", vf(a_sizes[1])),
            ("base", vf(or_f(Some(a_sizes[2]), ff(d, "base")?))),
            ("wall", vf(or_f(Some(a_sizes[3]), ff(d, "wall")?))),
            ("load_kg", vf(or_f(Some(a_sizes[4]), ff(d, "load_kg")?))),
            ("item_ids", Value::Array(a_item_ids)),
            ("clamp_force_kn", vf(ff(d, "clamp_force_kn")?)),
        ]);
    }
    let mut station_items: Vec<(&str, Value)> = vec![];
    if !parallels.is_empty() {
        station_items.push(("parallels", Value::Array(parallels)));
    }
    if !stops.is_empty() {
        station_items.push(("vise_stops", Value::Array(stops)));
    }
    let size_rows: Vec<Value> = s_sizes.iter().map(|(l, w, c)| size_v(*c, *l, *w)).collect();
    let mut straps = obj(vec![
        ("count", json!(s_count)),
        ("length", vf(s_length)),
        ("width", vf(s_width)),
        ("capacity", opt_v(s_capacity)),
        ("item_ids", Value::Array(s_item_ids)),
        ("sizes", Value::Array(size_rows)),
    ]);
    let sorted = strap_sizes(&straps)?;
    set(&mut straps, "sizes", Value::Array(sorted));
    let mut out = vec![("vises", Value::Array(vises))];
    if s_count == 0 {
        out.push(("straps", Value::Null));
        out.push(("edges", owned_edges));
        out.push(("angles", owned_angles));
        out.extend(station_items);
        return Ok(obj(out));
    }
    let (hardware, hardware_assumed) = hardware_values(&specs)?;
    set(&mut straps, "hardware", hardware);
    set(&mut straps, "hardware_assumed", vstrs(&hardware_assumed));
    let (force_n, force_assumed, station) = strap_force_call(&specs)?;
    set(&mut straps, "force_n", vf(force_n));
    set(&mut straps, "force_assumed", vstrs(&force_assumed));
    set(&mut straps, "station", station);
    out.push(("straps", straps));
    out.push(("edges", owned_edges));
    out.push(("angles", owned_angles));
    out.extend(station_items);
    Ok(obj(out))
}

// py: backend/app/services/milling_placement.py::fitting_vises @ 0c30f28af67a
pub fn fitting_vises(items: &[Value], mills: &[Value]) -> ScResult<Vec<Value>> {
    let mut layouts = vec![];
    for values in mills {
        let e = empty();
        if let Some(layout) = table_layout(or(values, &e))? {
            layouts.push(layout);
        }
    }
    if layouts.is_empty() {
        return Ok(as_list(&holding_kit(items, None)?["vises"]).to_vec());
    }
    let mut found: IndexMap<String, Value> = IndexMap::new();
    for layout in &layouts {
        let kit = holding_kit(items, Some(ff(layout, "slot_width")?))?;
        for vise in as_list(&kit["vises"]) {
            found.entry(key_of(get(vise, "id"))).or_insert_with(|| vise.clone());
        }
    }
    Ok(found.into_values().collect())
}

// py: backend/app/services/milling_placement.py::_rotate @ d9f0251ea295
pub fn _rotate(bx: Bx, rotation: i64) -> ScResult<Bx> {
    let [mut u0, mut u1, mut v0, mut v1] = bx;
    let turns = py_floordiv(py_mod(rotation, 360)?, 90)?;
    for _ in 0..turns {
        let (a, b, c, d) = (-v1, -v0, u0, u1);
        u0 = a;
        u1 = b;
        v0 = c;
        v1 = d;
    }
    Ok([u0, u1, v0, v1])
}

// py: backend/app/services/milling_placement.py::_turned_size @ ab2b465d7599
pub fn _turned_size(size: (f64, f64), rotation: i64) -> ScResult<(f64, f64)> {
    Ok(if py_mod(py_floordiv(rotation, 90)?, 2)? == 0 { size } else { (size.1, size.0) })
}

// py: backend/app/services/milling_placement.py::_overlaps @ bad3bc8493bc
pub fn _overlaps(a: &Bx, b: &Bx, margin: f64) -> bool {
    a[0] < b[1] + margin - EPS && b[0] < a[1] + margin - EPS && a[2] < b[3] + margin - EPS && b[2] < a[3] + margin - EPS
}

/// ``_Regions`` (cut regions with a grid index and a cache of the pad checks), or a plain list of boxes
/// (``indexed`` false: ``isinstance(regions, _Regions)`` is False).
#[derive(Debug, Default)]
pub struct Regions {
    pub boxes: Vec<Bx>,
    pub high: Option<Box<Regions>>,
    pub indexed: bool,
    checked: RefCell<HashMap<(Vec<u64>, u64), bool>>,
    grid: HashMap<(i64, i64), Vec<usize>>,
}

pub const CELL_MM: f64 = 50.0;

/// A float as a hash key with Python equality (-0.0 == 0.0).
fn key_bits(x: f64) -> u64 {
    if x == 0.0 {
        0.0f64.to_bits()
    } else {
        x.to_bits()
    }
}

/// The Python class name of ``Regions``.
pub type _Regions = Regions;

impl Regions {
    /// A plain list of boxes.
    pub fn plain(boxes: Vec<Bx>) -> Regions {
        Regions { boxes, ..Default::default() }
    }
}

impl _Regions {
    // py: backend/app/services/milling_placement.py::_Regions.__init__ @ c631d7adba46
    pub fn __init__(boxes: Vec<Bx>, high: Option<Vec<Bx>>) -> Regions {
        let mut regions = Regions {
            boxes,
            high: high.map(|h| Box::new(Regions::__init__(h, None))),
            indexed: true,
            checked: RefCell::new(HashMap::new()),
            grid: HashMap::new(),
        };
        let mut grid: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
        for (index, bx) in regions.boxes.iter().enumerate() {
            for cell in regions._cells(bx, 0.0) {
                grid.entry(cell).or_default().push(index);
            }
        }
        regions.grid = grid;
        regions
    }

    // py: backend/app/services/milling_placement.py::_Regions._cells @ 5697380f62c2
    pub fn _cells(&self, bx: &Bx, margin: f64) -> Vec<(i64, i64)> {
        let size = CELL_MM;
        let mut out = vec![];
        let (i0, i1) = (((bx[0] - margin) / size).floor() as i64, ((bx[1] + margin) / size).floor() as i64);
        let (j0, j1) = (((bx[2] - margin) / size).floor() as i64, ((bx[3] + margin) / size).floor() as i64);
        for i in i0..i1 + 1 {
            for j in j0..j1 + 1 {
                out.push((i, j));
            }
        }
        out
    }

    // py: backend/app/services/milling_placement.py::_Regions.near @ 55f8ed74ec22
    pub fn near(&self, bx: &Bx, margin: f64) -> Vec<Bx> {
        let mut found: Vec<usize> = vec![];
        for cell in self._cells(bx, margin) {
            if let Some(indices) = self.grid.get(&cell) {
                for index in indices {
                    if !found.contains(index) {
                        found.push(*index);
                    }
                }
            }
        }
        found.into_iter().map(|index| self.boxes[index]).collect()
    }

    pub fn len(&self) -> usize {
        self.boxes.len()
    }

    pub fn is_empty(&self) -> bool {
        self.boxes.is_empty()
    }
}

// py: backend/app/services/milling_placement.py::_free @ 05b69918cdba
pub fn _free(boxes: &[Bx], regions: &Regions, clearance: f64) -> bool {
    if let Some(high) = &regions.high {
        let split = boxes.len().min(1);
        return _free_of(&boxes[..split], regions, clearance) && _free_of(&boxes[split..], high, clearance);
    }
    _free_of(boxes, regions, clearance)
}

// py: backend/app/services/milling_placement.py::_free_of @ 3dd11339548d
pub fn _free_of(boxes: &[Bx], regions: &Regions, clearance: f64) -> bool {
    if regions.is_empty() || boxes.is_empty() {
        return true;
    }
    if !regions.indexed || regions.len() <= 16 {
        return !boxes.iter().any(|bx| regions.boxes.iter().any(|region| _overlaps(bx, region, clearance)));
    }
    let key: Vec<u64> = boxes.iter().flat_map(|bx| bx.iter().map(|v| key_bits(py_round(*v, 3)))).collect();
    let key = (key, key_bits(clearance));
    if let Some(found) = regions.checked.borrow().get(&key) {
        return *found;
    }
    let found = !boxes.iter().any(|bx| regions.near(bx, clearance).iter().any(|region| _overlaps(bx, region, clearance)));
    regions.checked.borrow_mut().insert(key, found);
    found
}

fn washer_of(straps: &Value) -> ScResult<f64> {
    let hardware = if truthy(get(straps, "hardware")) { &straps["hardware"] } else { &*HARDWARE_DEFAULTS };
    ff(hardware, "washer_diameter_mm")
}

// py: backend/app/services/milling_placement.py::_footprint @ 5c9015d64b24
pub fn _footprint(pad: (f64, f64), stud: (f64, f64), straps: &Value) -> ScResult<Vec<Bx>> {
    let washer = washer_of(straps)?;
    Ok(clamp_footprint(pad, stud, ff(straps, "width")?, Some(washer)))
}

// py: backend/app/services/milling_placement.py::_spread @ bdea7e76dee1
pub fn _spread(candidates: &[f64], count: i64, low: f64, high: f64, width: f64) -> Option<Vec<f64>> {
    let mut chosen: Vec<f64> = vec![];
    for index in 0..count {
        let target = low + (index as f64 + 0.5) * (high - low) / count as f64;
        let options: Vec<f64> =
            candidates.iter().copied().filter(|value| chosen.iter().all(|other| (value - other).abs() >= width - EPS)).collect();
        if options.is_empty() {
            return None;
        }
        chosen.push(first_min_by(&options, |value| (value - target).abs()).unwrap());
    }
    Some(sorted_f(&chosen, false))
}

// py: backend/app/services/milling_placement.py::_pick @ 627562af3200
pub fn _pick(candidates: &[f64], count: i64, low: f64, high: f64, sep: f64, align: &str) -> Option<Vec<f64>> {
    if align == "even" {
        return _spread(candidates, count, low, high, sep);
    }
    if align == "ends" {
        let ordered = sorted_f(candidates, false);
        if ordered.is_empty() {
            return None;
        }
        let mut chosen: Vec<f64> = vec![];
        let mut lo = 0usize;
        let mut hi = ordered.len();
        let mut take_low = true;
        while lo < hi && (chosen.len() as i64) < count {
            let value = if take_low {
                let v = ordered[lo];
                lo += 1;
                v
            } else {
                hi -= 1;
                ordered[hi]
            };
            if chosen.iter().all(|other| (value - other).abs() >= sep - EPS) {
                chosen.push(value);
                take_low = !take_low;
            }
        }
        return if chosen.len() as i64 == count {
            Some(sorted_f(&chosen, false))
        } else {
            None
        };
    }
    let ordered = sorted_f(candidates, align == "high");
    let mut chosen: Vec<f64> = vec![];
    for value in ordered {
        if chosen.iter().all(|other| (value - other).abs() >= sep - EPS) {
            chosen.push(value);
            if chosen.len() as i64 == count {
                return Some(sorted_f(&chosen, false));
            }
        }
    }
    None
}

// py: backend/app/services/milling_placement.py::_insets @ 5f6d867f6c26
pub fn _insets(width: f64, room: f64, half: f64) -> ScResult<Vec<f64>> {
    let (first, last) = (width / 2.0 + 1.0, py_min2(room, half - width / 2.0));
    if last < first - EPS {
        return Ok(vec![]);
    }
    let steps = py_int((last - first) / PAD_STEP_MM)? + 1;
    Ok((0..steps).map(|step| first + step as f64 * PAD_STEP_MM).collect())
}

fn edge_name(edge: &str) -> &'static str {
    match edge {
        "front" => "front",
        "back" => "back",
        "left" => "left",
        _ => "right",
    }
}

/// Minimum solid bearing area fraction required under a Stage 2 strap-clamp part bite
/// (keeps >= 60% solid bearing — rejecting > 40% cavity loss and giving a 10% margin above
/// ClearNC's 50% `CNC-M23` error floor).
pub const STAGE2_MIN_SOLID_BEARING_FRAC: f64 = 0.60;

/// Exact 2D union area of axis-aligned rectangles `[x0, x1, y0, y1]`.
fn rect_union_area(rects: &[Bx]) -> f64 {
    if rects.is_empty() {
        return 0.0;
    }
    let mut xs: Vec<f64> = Vec::with_capacity(rects.len() * 2);
    for r in rects {
        if r[1] > r[0] + EPS && r[3] > r[2] + EPS {
            xs.push(r[0]);
            xs.push(r[1]);
        }
    }
    if xs.len() < 2 {
        return 0.0;
    }
    xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    xs.dedup_by(|a, b| (*a - *b).abs() <= 1e-9);
    let mut total = 0.0f64;
    for w in xs.windows(2) {
        let (x0, x1) = (w[0], w[1]);
        let dx = x1 - x0;
        if dx <= EPS {
            continue;
        }
        let xm = 0.5 * (x0 + x1);
        let mut ys: Vec<(f64, f64)> = rects
            .iter()
            .filter(|r| r[0] <= xm && xm <= r[1] && r[3] > r[2] + EPS)
            .map(|r| (r[2], r[3]))
            .collect();
        if ys.is_empty() {
            continue;
        }
        ys.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        let mut cur_y0 = ys[0].0;
        let mut cur_y1 = ys[0].1;
        let mut y_len = 0.0f64;
        for &(y0, y1) in ys.iter().skip(1) {
            if y0 <= cur_y1 + EPS {
                cur_y1 = py_max2(cur_y1, y1);
            } else {
                y_len += cur_y1 - cur_y0;
                cur_y0 = y0;
                cur_y1 = y1;
            }
        }
        y_len += cur_y1 - cur_y0;
        total += dx * y_len;
    }
    total
}

/// Compute `(solid_bearing_fraction, center_in_cavity)` for a clamp's part-bite footprint
/// (`footprint[0]` clipped to the workpiece box `[-size.0/2, size.0/2, -size.1/2, size.1/2]`)
/// against machined cavities in setup-local coordinates.
pub fn clamp_cavity_bearing(footprint: &[Bx], size: (f64, f64), cavities: &[Bx]) -> (f64, bool) {
    if cavities.is_empty() || footprint.is_empty() {
        return (1.0, false);
    }
    let strap = footprint[0];
    let bx0 = py_max2(strap[0], -size.0 / 2.0);
    let bx1 = py_min2(strap[1], size.0 / 2.0);
    let by0 = py_max2(strap[2], -size.1 / 2.0);
    let by1 = py_min2(strap[3], size.1 / 2.0);
    if bx1 <= bx0 + EPS || by1 <= by0 + EPS {
        return (1.0, false);
    }
    let bite_area = (bx1 - bx0) * (by1 - by0);
    let cx = 0.5 * (bx0 + bx1);
    let cy = 0.5 * (by0 + by1);
    let mut center_in_cavity = false;
    let mut clipped: Vec<Bx> = Vec::new();
    for cav in cavities {
        if cx >= cav[0] - EPS && cx <= cav[1] + EPS && cy >= cav[2] - EPS && cy <= cav[3] + EPS {
            center_in_cavity = true;
        }
        let ix0 = py_max2(bx0, cav[0]);
        let ix1 = py_min2(bx1, cav[1]);
        let iy0 = py_max2(by0, cav[2]);
        let iy1 = py_min2(by1, cav[3]);
        if ix1 > ix0 + EPS && iy1 > iy0 + EPS {
            clipped.push([ix0, ix1, iy0, iy1]);
        }
    }
    if clipped.is_empty() {
        return (1.0, center_in_cavity);
    }
    let cav_area = rect_union_area(&clipped);
    let solid = ((bite_area - cav_area) / bite_area).clamp(0.0, 1.0);
    (solid, center_in_cavity)
}

/// True when a Stage 2 clamp pad has acceptable solid bearing (`>= STAGE2_MIN_SOLID_BEARING_FRAC`
/// and its part-bite center does not land inside a machined cavity).
fn stage2_footprint_solid(footprint: &[Bx], size: (f64, f64), cavities: &[Bx]) -> bool {
    if cavities.is_empty() {
        return true;
    }
    let (solid, center_in_cav) = clamp_cavity_bearing(footprint, size, cavities);
    !center_in_cav && solid >= STAGE2_MIN_SOLID_BEARING_FRAC - EPS
}

/// Count Stage 2 clamps violating solid bearing and return `(violations, min_solid_bearing_frac)`.
fn stage2_cavity_score(second: &[Clamp], size: (f64, f64), cavities: &[Bx]) -> (i64, f64) {
    if cavities.is_empty() {
        return (0, 1.0);
    }
    let mut violations = 0i64;
    let mut min_solid = 1.0f64;
    for clamp in second {
        let (solid, center_in_cav) = clamp_cavity_bearing(&clamp.footprint, size, cavities);
        if center_in_cav || solid < STAGE2_MIN_SOLID_BEARING_FRAC - EPS {
            violations += 1;
        }
        if solid < min_solid {
            min_solid = solid;
        }
    }
    (violations, min_solid)
}

// py: backend/app/services/milling_placement.py::_edge_clamps @ b4418a66706e
/// ``min_count``: None is 1; ``align``: None is "even".
pub fn _edge_clamps(edge: &str, centre: (f64, f64), size: (f64, f64), layout: &Lay, straps: &Value, regions: &Regions,
                    clearance: f64, spacing: f64, min_count: Option<i64>, align: Option<&str>) -> ScResult<Option<Vec<Clamp>>> {
    _edge_clamps_with_cavities(edge, centre, size, layout, straps, regions, clearance, spacing, min_count, align, &[])
}

pub fn _edge_clamps_with_cavities(
    edge: &str,
    centre: (f64, f64),
    size: (f64, f64),
    layout: &Lay,
    straps: &Value,
    regions: &Regions,
    clearance: f64,
    spacing: f64,
    min_count: Option<i64>,
    align: Option<&str>,
    cavities: &[Bx],
) -> ScResult<Option<Vec<Clamp>>> {
    let (min_count, align) = (min_count.unwrap_or(1), align.unwrap_or("even"));
    let ((cx, cy), (a, b)) = (centre, size);
    let (width, reach) = (ff(straps, "width")?, ff(straps, "length")? / 2.0);
    let washer = washer_of(straps)?;
    let stud_clear = width / 2.0 + clearance / 2.0;
    let name = edge_name(edge);
    if edge == "front" || edge == "back" {
        let sign = if edge == "front" { -1.0 } else { 1.0 };
        let edge_y = cy + sign * b / 2.0;
        let outside: Vec<f64> = layout.slots.iter().copied().filter(|y| sign * (y - edge_y) >= stud_clear - EPS).collect();
        if outside.is_empty() {
            return Ok(None);
        }
        let stud_y = first_min_by(&outside, |y| (y - edge_y).abs()).unwrap();
        let count = std::cmp::max(std::cmp::max(1, py_ceil(a / spacing)?), min_count);
        let sep = if count > 1 { py_max2(width, washer) } else { width };
        let (low, high) = (-a / 2.0 + width / 2.0, a / 2.0 - width / 2.0);
        if count > 1 && high - low < (count - 1) as f64 * sep - EPS {
            return Ok(None);
        }
        let steps = py_int(py_max2(high - low, 0.0) / PAD_STEP_MM)? + 1;
        let mut u_grid: Vec<f64> = (0..steps).map(|step| low + step as f64 * PAD_STEP_MM).collect();
        u_grid.push(high);
        for inset in _insets(width, reach - (stud_y - edge_y).abs(), b / 2.0)? {
            let pad_v = sign * (b / 2.0 - inset);
            let candidates: Vec<f64> = if regions.is_empty() && cavities.is_empty() {
                u_grid.clone()
            } else {
                let mut kept = vec![];
                for &u in &u_grid {
                    let fp = _footprint((u, pad_v), (u, stud_y - cy), straps)?;
                    if (regions.is_empty() || _free(&fp, regions, clearance))
                        && stage2_footprint_solid(&fp, size, cavities)
                    {
                        kept.push(u);
                    }
                }
                kept
            };
            if let Some(chosen) = _pick(&candidates, count, low, high, sep, align) {
                let slot = index_of(&layout.slots, stud_y)? + 1;
                let mut out = vec![];
                for u in chosen {
                    out.push(Clamp {
                        edge: name,
                        pad_mm: [py_round(cx + u, 1), py_round(cy + pad_v, 1)],
                        stud_mm: [py_round(cx + u, 1), stud_y],
                        slot,
                        local: [u, pad_v],
                        footprint: _footprint((u, pad_v), (u, stud_y - cy), straps)?,
                    });
                }
                return Ok(Some(out));
            }
        }
        return Ok(None);
    }
    let sign = if edge == "left" { -1.0 } else { 1.0 };
    let stud_x = cx + sign * (a / 2.0 + stud_clear);
    if !(width / 2.0 - EPS <= stud_x && stud_x <= layout.length - width / 2.0 + EPS) {
        return Ok(None);
    }
    let mut rows: Vec<(f64, i64)> = vec![];
    for (index, y) in layout.slots.iter().enumerate() {
        let d = y - cy;
        if -b / 2.0 + width / 2.0 - EPS <= d && d <= b / 2.0 - width / 2.0 + EPS {
            if let Some(row) = rows.iter_mut().find(|row| row.0 == d) {
                row.1 = index as i64 + 1;
            } else {
                rows.push((d, index as i64 + 1));
            }
        }
    }
    let count = std::cmp::max(std::cmp::max(1, py_ceil(b / spacing)?), min_count);
    if (rows.len() as i64) < count {
        return Ok(None);
    }
    let sep = if count > 1 { py_max2(width, washer) } else { width };
    for inset in _insets(width, reach - stud_clear, a / 2.0)? {
        let pad_u = sign * (a / 2.0 - inset);
        let free: Vec<f64> = if regions.is_empty() && cavities.is_empty() {
            rows.iter().map(|r| r.0).collect()
        } else {
            let mut kept = vec![];
            for (v, _) in &rows {
                let fp = _footprint((pad_u, *v), (stud_x - cx, *v), straps)?;
                if (regions.is_empty() || _free(&fp, regions, clearance))
                    && stage2_footprint_solid(&fp, size, cavities)
                {
                    kept.push(*v);
                }
            }
            kept
        };
        if let Some(chosen) = _pick(&free, count, -b / 2.0, b / 2.0, sep, align) {
            let mut out = vec![];
            for v in chosen {
                let slot = rows.iter().find(|r| r.0 == v).map(|r| r.1).ok_or_else(|| ScError::key_error(py_float_repr(v)))?;
                out.push(Clamp {
                    edge: name,
                    pad_mm: [py_round(cx + pad_u, 1), py_round(cy + v, 1)],
                    stud_mm: [py_round(stud_x, 1), py_round(cy + v, 1)],
                    slot,
                    local: [pad_u, v],
                    footprint: _footprint((pad_u, v), (stud_x - cx, v), straps)?,
                });
            }
            return Ok(Some(out));
        }
    }
    Ok(None)
}

fn concat(a: &[Clamp], b: &[Clamp]) -> Vec<Clamp> {
    let mut out = a.to_vec();
    out.extend(b.iter().cloned());
    out
}

// py: backend/app/services/milling_placement.py::_clamping_sets @ ec19bd9c3070
/// ``min_clamps``: None is 2.
pub fn _clamping_sets(centre: (f64, f64), size: (f64, f64), layout: &Lay, straps: &Value, regions: &Regions, clearance: f64,
                      spacing: f64, min_clamps: Option<i64>) -> ScResult<Vec<Vec<Clamp>>> {
    _clamping_sets_with_cavities(centre, size, layout, straps, regions, clearance, spacing, min_clamps, &[])
}

pub fn _clamping_sets_with_cavities(
    centre: (f64, f64),
    size: (f64, f64),
    layout: &Lay,
    straps: &Value,
    regions: &Regions,
    clearance: f64,
    spacing: f64,
    min_clamps: Option<i64>,
    cavities: &[Bx],
) -> ScResult<Vec<Vec<Clamp>>> {
    let min_clamps = min_clamps.unwrap_or(2);
    let mut sets: Vec<Vec<Clamp>> = vec![];
    let per_edge = std::cmp::max(1, py_ceil(min_clamps as f64 / 2.0)?);
    let mut full_by_pair: Vec<(usize, Vec<Clamp>)> = vec![];
    let mut base_by_pair: Vec<(usize, Vec<Clamp>)> = vec![];
    let pairs = [(["front", "back"], size.0), (["left", "right"], size.1)];
    for (p, (pair, edge_len)) in pairs.iter().enumerate() {
        let base_need = std::cmp::max(1, py_ceil(edge_len / spacing)?);
        if min_clamps > 2 && per_edge > base_need {
            let b0 = _edge_clamps_with_cavities(pair[0], centre, size, layout, straps, regions, clearance, spacing, Some(1), None, cavities)?;
            let b1 = _edge_clamps_with_cavities(pair[1], centre, size, layout, straps, regions, clearance, spacing, Some(1), None, cavities)?;
            let (Some(b0), Some(b1)) = (b0, b1) else { continue };
            if b0.is_empty() || b1.is_empty() {
                continue;
            }
            base_by_pair.push((p, concat(&b0, &b1)));
        }
        let c0 = _edge_clamps_with_cavities(pair[0], centre, size, layout, straps, regions, clearance, spacing, Some(per_edge), None, cavities)?;
        let c1 = _edge_clamps_with_cavities(pair[1], centre, size, layout, straps, regions, clearance, spacing, Some(per_edge), None, cavities)?;
        if let (Some(c0), Some(c1)) = (c0, c1) {
            if !c0.is_empty() && !c1.is_empty() {
                let found = concat(&c0, &c1);
                full_by_pair.push((p, found.clone()));
                if _straps_fit(&found, straps, min_clamps)? {
                    sets.push(found.clone());
                }
                if min_clamps > 2 && !base_by_pair.iter().any(|(k, _)| *k == p) {
                    base_by_pair.push((p, found));
                }
            }
        }
    }
    if min_clamps > 2 {
        let by = |list: &Vec<(usize, Vec<Clamp>)>, p: usize| list.iter().find(|(k, _)| *k == p).map(|(_, v)| v.clone());
        let (fb_base, lr_base) = (by(&base_by_pair, 0), by(&base_by_pair, 1));
        let (fb_full, lr_full) = (by(&full_by_pair, 0), by(&full_by_pair, 1));
        let mut combos = vec![(fb_base.clone(), lr_base.clone())];
        if min_clamps > 4 {
            combos.push((fb_full, lr_base.clone()));
            combos.push((fb_base, lr_full));
        }
        for (fb, lr) in combos {
            if let (Some(fb), Some(lr)) = (fb, lr) {
                if !fb.is_empty() && !lr.is_empty() && _straps_fit(&concat(&fb, &lr), straps, min_clamps)? && _disjoint(&fb, &lr, 0.0) {
                    sets.push(concat(&fb, &lr));
                }
            }
        }
    }
    Ok(sets)
}

// py: backend/app/services/milling_placement.py::_disjoint @ 0b37e9c87c93
pub fn _disjoint(first: &[Clamp], second: &[Clamp], margin: f64) -> bool {
    !first.iter().any(|one| {
        second.iter().any(|two| one.footprint.iter().any(|a| two.footprint.iter().any(|b| _overlaps(a, b, margin))))
    })
}

// py: backend/app/services/milling_placement.py::_blocked_regions @ 117404e734e5
pub fn _blocked_regions(fixed: &Regions, clamps: &[Clamp], grow: f64) -> Regions {
    let pads: Vec<Bx> = clamps
        .iter()
        .flat_map(|clamp| clamp.footprint.iter().map(|bx| [bx[0] - grow, bx[1] + grow, bx[2] - grow, bx[3] + grow]))
        .collect();
    let mut boxes = fixed.boxes.clone();
    boxes.extend(pads.iter().copied());
    if let Some(high) = &fixed.high {
        let mut high_boxes = high.boxes.clone();
        high_boxes.extend(pads.iter().copied());
        return Regions::__init__(boxes, Some(high_boxes));
    }
    if boxes.len() > 16 {
        Regions::__init__(boxes, None)
    } else {
        Regions::plain(boxes)
    }
}

type Accept<'a> = &'a dyn Fn(&[Clamp], &[Clamp]) -> bool;

/// Score how unbalanced / cantilevered a single clamping stage is across the workpiece `(sx, sy)`.
/// Returns `(one_sided_flags, imbalance_mm)` — lower is better.
/// `one_sided_flags > 0` indicates all clamps along a >200 mm axis sit on one half of center,
/// leaving >50% of the plate cantilevered off the opposite end.
fn stage_imbalance(clamps: &[Clamp], size: (f64, f64)) -> (i64, f64) {
    let (half_x, half_y) = (size.0 / 2.0, size.1 / 2.0);
    let mut one_sided = 0i64;
    let mut score = 0.0f64;

    let fb_xs: Vec<f64> = clamps
        .iter()
        .filter(|c| c.edge == "front" || c.edge == "back")
        .map(|c| c.local[0])
        .collect();
    if !fb_xs.is_empty() {
        let mut s_xs = sorted_f(&fb_xs, false);
        let min_u = s_xs[0];
        let max_u = *s_xs.last().unwrap();
        let left_ov = py_max2(min_u + half_x, 0.0);
        let right_ov = py_max2(half_x - max_u, 0.0);
        let mean_u = s_xs.iter().sum::<f64>() / s_xs.len() as f64;
        let mut max_gap = 0.0f64;
        s_xs.dedup_by(|a, b| (*a - *b).abs() < 1.0);
        for w in s_xs.windows(2) {
            max_gap = py_max2(max_gap, w[1] - w[0]);
        }
        if size.0 > 200.0 && (min_u > -0.10 * size.0 || max_u < 0.10 * size.0) {
            one_sided += 1;
        }
        score += py_max2(left_ov, right_ov) + 0.5 * max_gap + mean_u.abs();

        // Penalize diagonal edge skew (e.g. all front clamps on -X and all back clamps on +X).
        for edge_name in ["front", "back"] {
            let exs: Vec<f64> = clamps.iter().filter(|c| c.edge == edge_name).map(|c| c.local[0]).collect();
            if !exs.is_empty() && size.0 > 200.0 {
                let emin = fmin(&exs).unwrap();
                let emax = fmax(&exs).unwrap();
                if emin > -0.10 * size.0 || emax < 0.10 * size.0 {
                    score += 0.4 * size.0;
                }
            }
        }
    }

    let lr_ys: Vec<f64> = clamps
        .iter()
        .filter(|c| c.edge == "left" || c.edge == "right")
        .map(|c| c.local[1])
        .collect();
    if !lr_ys.is_empty() {
        let mut s_ys = sorted_f(&lr_ys, false);
        let min_v = s_ys[0];
        let max_v = *s_ys.last().unwrap();
        let front_ov = py_max2(min_v + half_y, 0.0);
        let back_ov = py_max2(half_y - max_v, 0.0);
        let mean_v = s_ys.iter().sum::<f64>() / s_ys.len() as f64;
        let mut max_gap = 0.0f64;
        s_ys.dedup_by(|a, b| (*a - *b).abs() < 1.0);
        for w in s_ys.windows(2) {
            max_gap = py_max2(max_gap, w[1] - w[0]);
        }
        if size.1 > 200.0 && (min_v > -0.10 * size.1 || max_v < 0.10 * size.1) {
            one_sided += 1;
        }
        score += py_max2(front_ov, back_ov) + 0.5 * max_gap + mean_v.abs();
    }

    (one_sided, score)
}

fn two_clamping_imbalance(first: &[Clamp], second: &[Clamp], size: (f64, f64)) -> (i64, f64) {
    let (os1, s1) = stage_imbalance(first, size);
    let (os2, s2) = stage_imbalance(second, size);
    (os1 + os2, s1 + s2)
}

fn better_two_clamping(cand: (i64, f64), best: (i64, f64)) -> bool {
    cand.0 < best.0 || (cand.0 == best.0 && cand.1 < best.1 - 1e-4)
}

/// Combined 2-stage score: `(stage2_cavity_violations, one_sided_flags, -min_solid_bearing_pct, imbalance_mm)`
/// — lower is strictly better so cavity-clean Stage 2 clamping (`CNC-M23` prevention) takes priority.
fn two_clamping_score(first: &[Clamp], second: &[Clamp], size: (f64, f64), cavities: &[Bx]) -> (i64, i64, f64, f64) {
    let (cav_viol, min_solid) = stage2_cavity_score(second, size, cavities);
    let (os, imb) = two_clamping_imbalance(first, second, size);
    (cav_viol, os, -min_solid, imb)
}

fn better_two_clamping_score(cand: (i64, i64, f64, f64), best: (i64, i64, f64, f64)) -> bool {
    if cand.0 != best.0 {
        return cand.0 < best.0;
    }
    // When both still have violations, prefer higher minimum solid bearing fraction.
    if cand.0 > 0 && (cand.2 - best.2).abs() > 1e-4 {
        return cand.2 < best.2;
    }
    cand.1 < best.1 || (cand.1 == best.1 && cand.3 < best.3 - 1e-4)
}

// py: backend/app/services/milling_placement.py::_clamp_plan @ 9a86876a54a2
/// ``tool``: None is 0.0; ``min_clamps``: None is 2; ``cuts``: None or the fixed cuts.
pub fn _clamp_plan(centre: (f64, f64), size: (f64, f64), layout: &Lay, straps: &Value, whole: &Regions, fixed: &Regions,
                   clearance: f64, spacing: f64, tool: Option<f64>, min_clamps: Option<i64>, whole_covered: bool,
                   cuts: Option<&[Regions]>) -> ScResult<Option<Vec<Vec<Clamp>>>> {
    _clamp_plan_with_cavities(centre, size, layout, straps, whole, fixed, clearance, spacing, tool, min_clamps, whole_covered, cuts, &[])
}

pub fn _clamp_plan_with_cavities(
    centre: (f64, f64),
    size: (f64, f64),
    layout: &Lay,
    straps: &Value,
    whole: &Regions,
    fixed: &Regions,
    clearance: f64,
    spacing: f64,
    tool: Option<f64>,
    min_clamps: Option<i64>,
    whole_covered: bool,
    cuts: Option<&[Regions]>,
    stage2_cavities: &[Bx],
) -> ScResult<Option<Vec<Vec<Clamp>>>> {
    let (tool, min_clamps) = (tool.unwrap_or(0.0), min_clamps.unwrap_or(2));
    if !whole_covered {
        let single = _clamping_sets(centre, size, layout, straps, whole, clearance, spacing, Some(min_clamps))?;
        if !single.is_empty() {
            let mut best = 0;
            for i in 1..single.len() {
                if single[i].len() < single[best].len() {
                    best = i;
                }
            }
            return Ok(Some(vec![single[best].clone()]));
        }
    }
    let found_fixed = _two_clampings_with_cavities(centre, size, layout, straps, fixed, clearance, spacing, tool, min_clamps, None, stage2_cavities)?;
    let cuts = match cuts {
        Some(c) if !c.is_empty() => c,
        _ => return Ok(found_fixed),
    };
    if let Some(plan) = &found_fixed {
        let (cav_viol, one_sided, _, _) = two_clamping_score(&plan[0], &plan[1], size, stage2_cavities);
        if cav_viol == 0 && one_sided == 0 {
            return Ok(found_fixed);
        }
    }
    let empty_regions = Regions::__init__(vec![], Some(vec![]));
    let clear = |clamps: &[Clamp], cut: &Regions| clamps.iter().all(|clamp| _free(&clamp.footprint, cut, clearance));
    let accept_op = |first: &[Clamp], second: &[Clamp]| cuts.iter().all(|cut| clear(first, cut) || clear(second, cut));
    if let Some(plan) = _two_clampings_with_cavities(centre, size, layout, straps, &empty_regions, clearance, spacing, tool, min_clamps, Some(&accept_op), stage2_cavities)? {
        let cand_score = two_clamping_score(&plan[0], &plan[1], size, stage2_cavities);
        if found_fixed.as_ref().map_or(true, |f| better_two_clamping_score(cand_score, two_clamping_score(&f[0], &f[1], size, stage2_cavities))) {
            return Ok(Some(plan));
        }
    }
    // Tier 4: per-individual-box coverage (handles multi-feature ops whose combined bbox spans both stages).
    let per_box_cuts: Vec<Regions> = cuts
        .iter()
        .flat_map(|cut| {
            let highs = cut.high.as_ref().map(|h| &h.boxes);
            cut.boxes.iter().enumerate().map(move |(idx, bx)| {
                let hi = highs.and_then(|hb| hb.get(idx).copied()).map(|h| vec![h]);
                Regions::__init__(vec![*bx], hi)
            })
        })
        .collect();
    let accept_box = |first: &[Clamp], second: &[Clamp]| {
        per_box_cuts.iter().all(|cut| clear(first, cut) || clear(second, cut))
    };
    if let Some(plan) = _two_clampings_with_cavities(centre, size, layout, straps, &empty_regions, clearance, spacing, tool, min_clamps, Some(&accept_box), stage2_cavities)? {
        let cand_score = two_clamping_score(&plan[0], &plan[1], size, stage2_cavities);
        if found_fixed.as_ref().map_or(true, |f| better_two_clamping_score(cand_score, two_clamping_score(&f[0], &f[1], size, stage2_cavities))) {
            return Ok(Some(plan));
        }
    }
    if found_fixed.is_some() {
        return Ok(found_fixed);
    }
    // Tier 5: strictly disjoint 2-stage fallback when multi-feature op bounding boxes span both ends
    // and edges simultaneously. `_two_clampings` enforces `_disjoint(first, second, 2*clearance + tool)`,
    // which guarantees zero overlap between Stage 1 and Stage 2 expanded clamp zones so every cut point
    // is accessible in at least one stage.
    _two_clampings_with_cavities(centre, size, layout, straps, &empty_regions, clearance, spacing, tool, min_clamps, None, stage2_cavities)
}

// py: backend/app/services/milling_placement.py::_two_clampings @ a666ae0291df
pub fn _two_clampings(centre: (f64, f64), size: (f64, f64), layout: &Lay, straps: &Value, fixed: &Regions, clearance: f64,
                      spacing: f64, tool: f64, min_clamps: i64, accept: Option<Accept>) -> ScResult<Option<Vec<Vec<Clamp>>>> {
    _two_clampings_with_cavities(centre, size, layout, straps, fixed, clearance, spacing, tool, min_clamps, accept, &[])
}

pub fn _two_clampings_with_cavities(
    centre: (f64, f64),
    size: (f64, f64),
    layout: &Lay,
    straps: &Value,
    fixed: &Regions,
    clearance: f64,
    spacing: f64,
    tool: f64,
    min_clamps: i64,
    accept: Option<Accept>,
    stage2_cavities: &[Bx],
) -> ScResult<Option<Vec<Vec<Clamp>>>> {
    let options = _clamping_sets(centre, size, layout, straps, fixed, clearance, spacing, Some(min_clamps))?;
    let margin = 2.0 * clearance + tool;
    let grow = margin - clearance;
    let ok = |first: &[Clamp], second: &[Clamp]| accept.map(|f| f(first, second)).unwrap_or(true);
    let mut best: Option<((i64, i64, f64, f64), Vec<Vec<Clamp>>)> = None;
    let mut consider_order = |first: &[Clamp], second: &[Clamp]| {
        if !_disjoint(first, second, margin) || !ok(first, second) {
            return;
        }
        let sc = two_clamping_score(first, second, size, stage2_cavities);
        if best.as_ref().map_or(true, |(b, _)| better_two_clamping_score(sc, *b)) {
            best = Some((sc, vec![first.to_vec(), second.to_vec()]));
        }
    };
    let mut consider = |first: &[Clamp], second: &[Clamp]| {
        consider_order(first, second);
        if !stage2_cavities.is_empty() {
            // Also evaluate swapping Stage 1 and Stage 2: Stage 1 clamps onto solid unmachined stock,
            // so moving cavity-overlapping clamps into Stage 1 eliminates `CNC-M23` on Stage 2 while
            // keeping both stages balanced across the workpiece.
            consider_order(second, first);
        }
    };
    for (i, first) in options.iter().enumerate() {
        let blocked = _blocked_regions(fixed, first, grow);
        let moved = _clamping_sets(centre, size, layout, straps, &blocked, clearance, spacing, Some(min_clamps))?;
        let moved_cav = if !stage2_cavities.is_empty() {
            _clamping_sets_with_cavities(
                centre,
                size,
                layout,
                straps,
                &blocked,
                clearance,
                spacing,
                Some(min_clamps),
                stage2_cavities,
            )?
        } else {
            vec![]
        };
        for (j, second) in options.iter().chain(moved.iter()).chain(moved_cav.iter()).enumerate() {
            if j != i {
                consider(first, second);
            }
        }
    }
    let per_edge = std::cmp::max(1, py_ceil(min_clamps as f64 / 2.0)?);
    // General-purpose ends-vs-middle 2-stage strap clamping for long narrow plates:
    // Stage 1 clamps both outer ends on an opposing edge pair; Stage 2 moves clamps into the free middle
    // (or vice versa via Stage 1/2 swap when middle clamps sit over Stage-2 cavities).
    let ends_per_edge = std::cmp::max(2, per_edge);
    for pair in [["front", "back"], ["left", "right"]] {
        let f0 = _edge_clamps(pair[0], centre, size, layout, straps, fixed, clearance, spacing, Some(ends_per_edge), Some("ends"))?;
        let f1 = _edge_clamps(pair[1], centre, size, layout, straps, fixed, clearance, spacing, Some(ends_per_edge), Some("ends"))?;
        let (Some(f0), Some(f1)) = (f0, f1) else { continue };
        if f0.is_empty() || f1.is_empty() {
            continue;
        }
        let first = concat(&f0, &f1);
        if !_straps_fit(&first, straps, min_clamps)? {
            continue;
        }
        let blocked = _blocked_regions(fixed, &first, grow);
        let mut candidates = _clamping_sets(centre, size, layout, straps, &blocked, clearance, spacing, Some(min_clamps))?;
        if !stage2_cavities.is_empty() {
            candidates.extend(_clamping_sets_with_cavities(
                centre,
                size,
                layout,
                straps,
                &blocked,
                clearance,
                spacing,
                Some(min_clamps),
                stage2_cavities,
            )?);
        }
        for second in candidates {
            if _straps_fit(&second, straps, min_clamps)? {
                consider(&first, &second);
            }
        }
    }
    for pair in [["front", "back"], ["left", "right"]] {
        let f0 = _edge_clamps(pair[0], centre, size, layout, straps, fixed, clearance, spacing, Some(per_edge), Some("low"))?;
        let f1 = _edge_clamps(pair[1], centre, size, layout, straps, fixed, clearance, spacing, Some(per_edge), Some("high"))?;
        let (Some(f0), Some(f1)) = (f0, f1) else { continue };
        if f0.is_empty() || f1.is_empty() {
            continue;
        }
        let first = concat(&f0, &f1);
        if !_straps_fit(&first, straps, min_clamps)? {
            continue;
        }
        let blocked = _blocked_regions(fixed, &first, grow);
        let s0 = _edge_clamps(pair[0], centre, size, layout, straps, &blocked, clearance, spacing, Some(per_edge), Some("high"))?;
        let s1 = _edge_clamps(pair[1], centre, size, layout, straps, &blocked, clearance, spacing, Some(per_edge), Some("low"))?;
        let mut candidates = vec![];
        if let (Some(s0), Some(s1)) = (s0, s1) {
            if !s0.is_empty() && !s1.is_empty() {
                candidates.push(concat(&s0, &s1));
            }
        }
        candidates.extend(_clamping_sets(centre, size, layout, straps, &blocked, clearance, spacing, Some(min_clamps))?);
        if !stage2_cavities.is_empty() {
            let cs0 = _edge_clamps_with_cavities(pair[0], centre, size, layout, straps, &blocked, clearance, spacing, Some(per_edge), Some("high"), stage2_cavities)?;
            let cs1 = _edge_clamps_with_cavities(pair[1], centre, size, layout, straps, &blocked, clearance, spacing, Some(per_edge), Some("low"), stage2_cavities)?;
            if let (Some(cs0), Some(cs1)) = (cs0, cs1) {
                if !cs0.is_empty() && !cs1.is_empty() {
                    candidates.push(concat(&cs0, &cs1));
                }
            }
            candidates.extend(_clamping_sets_with_cavities(
                centre,
                size,
                layout,
                straps,
                &blocked,
                clearance,
                spacing,
                Some(min_clamps),
                stage2_cavities,
            )?);
        }
        for second in candidates {
            if _straps_fit(&second, straps, min_clamps)? {
                consider(&first, &second);
            }
        }
    }
    Ok(best.map(|(_, plan)| plan))
}

// py: backend/app/services/milling_placement.py::_ranges @ b862f86eedec
pub fn _ranges(cut: &Bx, layout: &Lay) -> Option<(f64, f64, f64, f64)> {
    let [rx0, rx1, ry0, ry1] = layout.reach;
    let (xlo, xhi) = (py_max2(rx0 - cut[0], 0.0), py_min2(rx1 - cut[1], layout.length));
    let (ylo, yhi) = (py_max2(ry0 - cut[2], 0.0), py_min2(ry1 - cut[3], layout.width));
    if xlo <= xhi + EPS && ylo <= yhi + EPS {
        Some((xlo, xhi, ylo, yhi))
    } else {
        None
    }
}
// py: backend/app/services/milling_placement.py::vise_tipping_reason @ d8b23486eb58
pub fn vise_tipping_reason(size: (f64, f64), height: f64, held: f64, clamp_force_n: f64, values: &Value) -> ScResult<Option<String>> {
    let lever = py_max2(height - held, 0.0) / 1000.0;
    let friction = ff(values, "holding_friction")?;
    let across = clamp_force_n * (held / 2.0 + friction * size.1) / 1000.0;
    let along = friction * clamp_force_n * py_hypot(size.0, held) / 1000.0;
    let holding = py_min2(across, along);
    let tipping = ff(values, "holding_safety_factor")? * ff(values, "holding_side_force_n")? * lever;
    if tipping <= holding + EPS {
        return Ok(None);
    }
    Ok(Some(format!(
        "The vise jaws grip {} mm of the {} mm high workpiece: a side force of {} N at its top tips it in the jaws ({} N·m with the safety factor {}; the jaws hold {} N·m).",
        gf(held),
        gf(height),
        gv(idx(values, "holding_side_force_n")?)?,
        ff_spec(".0f", tipping),
        gv(idx(values, "holding_safety_factor")?)?,
        ff_spec(".0f", holding)
    )))
}

pub const VISE_JAW_HEIGHT_MM: f64 = 50.0;
/// Maximum workpiece length parallel to vise jaws (`along`) as a multiple of `jaw_width` for a single vise.
/// Beyond `2.2 * jaw_width` (e.g. >330 mm in a 150 mm vise, >90 mm unsupported cantilever per side),
/// a single vise risks chatter, bending, and tipping, so placement routes automatically to strap clamps.
pub const MAX_VISE_OVERHANG_RATIO: f64 = 2.2;

/// Reject a single machine vise when the workpiece length parallel to the jaws (`along`) creates
/// excessive unsupported cantilever overhang beyond `jaw_width`.
pub fn vise_cantilever_reason(along: f64, jaw_width: f64) -> Option<String> {
    if jaw_width <= EPS {
        return None;
    }
    let max_along = MAX_VISE_OVERHANG_RATIO * jaw_width;
    if along > max_along + EPS {
        let overhang = py_round((along - jaw_width) / 2.0, 1);
        return Some(format!(
            "The workpiece is {} mm long along the {} mm vise jaws ({} mm unsupported overhang per side, exceeding the single-vise limit of {} mm).",
            gf(along),
            gf(jaw_width),
            gf(overhang),
            gf(py_round(max_along, 1))
        ));
    }
    None
}

/// Build setup-local 3D parallel/riser support blocks beneath every strap-clamp pad across all
/// stages, plus evenly spaced span-support risers whenever an unsupported span exceeds `3 * height`,
/// so through-cuts have table clearance, every clamp pad has direct under-support (`CNC-M23`),
/// and long plates stay free of cantilever chatter (`CNC-M24`) without encroaching on the outer
/// perimeter cut or localized interior fixed features.
fn strap_parallels_for_placement(
    plan: &[Vec<Clamp>],
    size: (f64, f64),
    height: f64,
    straps: &Value,
    kit: &Value,
    fixed: &Regions,
) -> ScResult<Option<(f64, Vec<Value>)>> {
    let available: Vec<f64> = as_list(get(kit, "parallels"))
        .iter()
        .filter_map(|item| _number(get(item, "height_mm")))
        .filter(|&h| h >= 5.0)
        .collect();
    if available.is_empty() {
        return Ok(None);
    }
    let capacity = _number(get(straps, "capacity"));
    let fitting: Vec<f64> = available
        .into_iter()
        .filter(|&h| capacity.map_or(true, |cap| height + h <= cap + EPS))
        .collect();
    if fitting.is_empty() {
        return Ok(None);
    }
    // Prefer a standard 20 mm riser (>= 15 mm for drill breakthrough clearance), else closest available.
    let preferred_pool: Vec<f64> = fitting.iter().copied().filter(|&h| h >= 15.0 - EPS).collect();
    let pool = if preferred_pool.is_empty() { &fitting } else { &preferred_pool };
    let Some(par_h) = first_min_by(pool, |h| (h - 20.0).abs()) else {
        return Ok(None);
    };
    let par_h = py_round(par_h, 3);
    let strap_w = ff(straps, "width")?;
    let half_w = strap_w / 2.0;
    let (half_x, half_y) = (size.0 / 2.0, size.1 / 2.0);
    // Keep parallels strictly inside the outer perimeter cut zone (typically 2 mm stock allowance/side).
    let edge_inset = (py_min2(size.0, size.1) * 0.08).clamp(2.5, 5.0);
    let (lim_x0, lim_x1) = (-half_x + edge_inset, half_x - edge_inset);
    let (lim_y0, lim_y1) = (-half_y + edge_inset, half_y - edge_inset);
    if lim_x1 - lim_x0 < 10.0 || lim_y1 - lim_y0 < 10.0 {
        return Ok(None);
    }
    let mut boxes: Vec<Bx> = vec![];
    let mut parallels: Vec<Value> = vec![];
    fn push_block(
        boxes: &mut Vec<Bx>,
        parallels: &mut Vec<Value>,
        height: f64,
        par_h: f64,
        name: String,
        raw_bx: Bx,
    ) -> bool {
        let (sx, sy) = (raw_bx[1] - raw_bx[0], raw_bx[3] - raw_bx[2]);
        if sx < 6.0 || sy < 6.0 {
            return false;
        }
        if boxes.iter().any(|b| _overlaps(b, &raw_bx, 0.0)) {
            return false;
        }
        boxes.push(raw_bx);
        let cx = py_round((raw_bx[0] + raw_bx[1]) / 2.0, 3);
        let cy = py_round((raw_bx[2] + raw_bx[3]) / 2.0, 3);
        parallels.push(obj(vec![
            ("name", s(&name)),
            ("x_mm", vf(cx)),
            ("y_mm", vf(cy)),
            ("size_mm", vfl(&[py_round(sx, 3), py_round(sy, 3)])),
            ("z_top_mm", vf(py_round(-height, 3))),
            ("height_mm", vf(par_h)),
        ]));
        true
    }
    for (stage_idx, stage) in plan.iter().enumerate() {
        for (ci, clamp) in stage.iter().enumerate() {
            let [pu, pv] = clamp.local;
            let raw_bx = match clamp.edge {
                "front" => [
                    py_max2(lim_x0, pu - half_w),
                    py_min2(lim_x1, pu + half_w),
                    lim_y0,
                    py_min2(lim_y1, pv + half_w),
                ],
                "back" => [
                    py_max2(lim_x0, pu - half_w),
                    py_min2(lim_x1, pu + half_w),
                    py_max2(lim_y0, pv - half_w),
                    lim_y1,
                ],
                "left" => [
                    lim_x0,
                    py_min2(lim_x1, pu + half_w),
                    py_max2(lim_y0, pv - half_w),
                    py_min2(lim_y1, pv + half_w),
                ],
                _ => [
                    py_max2(lim_x0, pu - half_w),
                    lim_x1,
                    py_max2(lim_y0, pv - half_w),
                    py_min2(lim_y1, pv + half_w),
                ],
            };
            push_block(&mut boxes, &mut parallels, height, par_h, format!("parallel_s{}_{}_{}", stage_idx + 1, clamp.edge, ci + 1), raw_bx);
        }
    }

    // Add intermediate span-support risers whenever an unsupported span along X (or Y) exceeds
    // `3 * height`, avoiding localized fixed features (<= 60 mm wide/deep) and perimeter edges.
    let local_fixed: Vec<Bx> = fixed
        .boxes
        .iter()
        .copied()
        .filter(|b| (b[1] - b[0]) <= 60.0 + EPS && (b[3] - b[2]) <= 60.0 + EPS)
        .collect();
    let clear_of_local_fixed = |bx: &Bx| -> bool {
        !local_fixed.iter().any(|fb| _overlaps(bx, fb, 3.0))
    };
    let max_span = (3.0 * height).clamp(45.0, 120.0);
    let mut span_idx = 0usize;

    // 1. Subdivide unsupported X gaps across `[lim_x0, lim_x1]`.
    if lim_x1 - lim_x0 > max_span {
        let mut x_intervals: Vec<(f64, f64)> = boxes.iter().map(|b| (b[0], b[1])).collect();
        x_intervals.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        let mut merged: Vec<(f64, f64)> = vec![];
        for (a, b) in x_intervals {
            if let Some(last) = merged.last_mut() {
                if a <= last.1 + EPS {
                    last.1 = py_max2(last.1, b);
                    continue;
                }
            }
            merged.push((a, b));
        }
        let mut x_gaps: Vec<(f64, f64)> = vec![];
        let mut cursor = lim_x0;
        for (a, b) in &merged {
            if *a - cursor > max_span + EPS {
                x_gaps.push((cursor, *a));
            }
            cursor = py_max2(cursor, *b);
        }
        if lim_x1 - cursor > max_span + EPS {
            x_gaps.push((cursor, lim_x1));
        }

        let bd = py_min2(24.0, (lim_y1 - lim_y0) * 0.28).max(12.0);
        let y_span = lim_y1 - lim_y0;
        for (g0, g1) in x_gaps {
            let gap = g1 - g0;
            let n_inserts = ((gap / max_span).ceil() as usize).saturating_sub(1).max(1);
            let step = gap / (n_inserts as f64 + 1.0);
            let bw = py_min2(strap_w, py_max2(16.0, step * 0.45)).min(gap - 4.0);
            if bw < 10.0 {
                continue;
            }
            for k in 1..=n_inserts {
                let ux = g0 + step * (k as f64);
                let bx0 = py_max2(lim_x0, ux - bw / 2.0);
                let bx1 = py_min2(lim_x1, ux + bw / 2.0);
                let front_bx = [bx0, bx1, lim_y0, py_min2(lim_y1, lim_y0 + bd)];
                let back_bx = [bx0, bx1, py_max2(lim_y0, lim_y1 - bd), lim_y1];
                let center_bx = [bx0, bx1, -bd / 2.0, bd / 2.0];
                if y_span >= 2.5 * bd && clear_of_local_fixed(&front_bx) && clear_of_local_fixed(&back_bx) {
                    span_idx += 1;
                    push_block(&mut boxes, &mut parallels, height, par_h, format!("parallel_span_x_{span_idx}a"), front_bx);
                    push_block(&mut boxes, &mut parallels, height, par_h, format!("parallel_span_x_{span_idx}b"), back_bx);
                } else if clear_of_local_fixed(&center_bx) {
                    span_idx += 1;
                    push_block(&mut boxes, &mut parallels, height, par_h, format!("parallel_span_x_{span_idx}c"), center_bx);
                } else {
                    for (tag, cand) in [("a", front_bx), ("b", back_bx), ("c", center_bx)] {
                        if clear_of_local_fixed(&cand) {
                            span_idx += 1;
                            if push_block(&mut boxes, &mut parallels, height, par_h, format!("parallel_span_x_{span_idx}{tag}"), cand) {
                                break;
                            }
                        }
                    }
                }
            }
        }
    }

    // 2. Subdivide unsupported Y gaps across `[lim_y0, lim_y1]` for wide plates (e.g. > 200 mm).
    if lim_y1 - lim_y0 > max_span + 40.0 {
        let mut y_intervals: Vec<(f64, f64)> = boxes.iter().map(|b| (b[2], b[3])).collect();
        y_intervals.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        let mut merged: Vec<(f64, f64)> = vec![];
        for (a, b) in y_intervals {
            if let Some(last) = merged.last_mut() {
                if a <= last.1 + EPS {
                    last.1 = py_max2(last.1, b);
                    continue;
                }
            }
            merged.push((a, b));
        }
        let mut y_gaps: Vec<(f64, f64)> = vec![];
        let mut cursor = lim_y0;
        for (a, b) in &merged {
            if *a - cursor > max_span + EPS {
                y_gaps.push((cursor, *a));
            }
            cursor = py_max2(cursor, *b);
        }
        if lim_y1 - cursor > max_span + EPS {
            y_gaps.push((cursor, lim_y1));
        }
        let bw = py_min2(24.0, (lim_x1 - lim_x0) * 0.28).max(12.0);
        for (g0, g1) in y_gaps {
            let gap = g1 - g0;
            let n_inserts = ((gap / max_span).ceil() as usize).saturating_sub(1).max(1);
            let step = gap / (n_inserts as f64 + 1.0);
            let bd = py_min2(strap_w, py_max2(16.0, step * 0.45)).min(gap - 4.0);
            if bd < 10.0 {
                continue;
            }
            for k in 1..=n_inserts {
                let uy = g0 + step * (k as f64);
                let by0 = py_max2(lim_y0, uy - bd / 2.0);
                let by1 = py_min2(lim_y1, uy + bd / 2.0);
                let left_bx = [lim_x0, py_min2(lim_x1, lim_x0 + bw), by0, by1];
                let right_bx = [py_max2(lim_x0, lim_x1 - bw), lim_x1, by0, by1];
                let center_bx = [-bw / 2.0, bw / 2.0, by0, by1];
                if (lim_x1 - lim_x0) >= 2.5 * bw && clear_of_local_fixed(&left_bx) && clear_of_local_fixed(&right_bx) {
                    span_idx += 1;
                    push_block(&mut boxes, &mut parallels, height, par_h, format!("parallel_span_y_{span_idx}a"), left_bx);
                    push_block(&mut boxes, &mut parallels, height, par_h, format!("parallel_span_y_{span_idx}b"), right_bx);
                } else if clear_of_local_fixed(&center_bx) {
                    span_idx += 1;
                    push_block(&mut boxes, &mut parallels, height, par_h, format!("parallel_span_y_{span_idx}c"), center_bx);
                }
            }
        }
    }

    if parallels.is_empty() {
        return Ok(None);
    }
    Ok(Some((par_h, parallels)))
}

// py: backend/app/services/milling_placement.py::least_vise_grip @ 26f0115c65e2
pub fn least_vise_grip(contact: (f64, f64), height: f64, clamp_force_n: f64, values: &Value, deepest: f64) -> ScResult<Option<f64>> {
    let base = ff(values, "vise_grip_mm")?;
    for step in 0..py_int(deepest)? + 1 {
        let depth = base + step as f64;
        if depth <= deepest + EPS && vise_tipping_reason(contact, height, depth, clamp_force_n, values)?.is_none() {
            return Ok(Some(depth));
        }
    }
    Ok(None)
}

// py: backend/app/services/milling_placement.py::vise_grip_band @ 39ce7b81ca70
pub fn vise_grip_band(size: (f64, f64), height: f64, vises: &[Value], rates: &Value) -> ScResult<f64> {
    let values = with_defaults(&placement_values(rates)?);
    let mut found = vec![];
    for vise in vises {
        let jaw = fg(vise, "jaw_height", VISE_JAW_HEIGHT_MM)?;
        let force = fg(vise, "clamp_force_n", VISE_CLAMP_FORCE_N)?;
        for (along, across) in [(size.0, size.1), (size.1, size.0)] {
            if across > ff(vise, "opening")? + EPS {
                continue;
            }
            if vise_cantilever_reason(along, ff(vise, "jaw_width")?).is_some() {
                continue;
            }
            let grip = least_vise_grip((py_min2(along, ff(vise, "jaw_width")?), across), height, force, &values, py_min2(jaw, height))?;
            if let Some(g) = grip {
                found.push(g);
            }
        }
    }
    let least = fmin(&found).unwrap_or(ff(&values, "vise_grip_mm")?);
    Ok(least + fget(&values, "jaw_clearance_mm", 0.0)?)
}

// py: backend/app/services/milling_placement.py::jaw_friction @ f99ec1736618
pub fn jaw_friction(vise: &Value, values: &Value) -> ScResult<f64> {
    if py_eq(get(vise, "jaw_type"), &s("serrated")) {
        return fg(values, "serrated_jaw_friction", placement_default("serrated_jaw_friction"));
    }
    ff(values, "holding_friction")
}

// py: backend/app/services/milling_placement.py::vise_force_checks @ 072067386f28
pub fn vise_force_checks(vise: &Value, force: &Value, size: (f64, f64), height: f64, held: f64, values: &Value, density: f64,
                         modulus: Option<f64>, contact: Option<f64>, form_fit: bool) -> ScResult<Value> {
    let jaw_width = ff(vise, "jaw_width")?;
    let mut assumed = strs(get(vise, "assumed"));
    assumed.extend(strs(get(vise, "holding_assumed")));
    let third = if py_eq(get(vise, "jaw_type"), &s("serrated")) { "serrated_jaw_friction" } else { "holding_friction" };
    assumed.extend(setup_assumed(values, &["holding_safety_factor", "vise_contact_min_mm", third]));
    holding_force::vise_checks(
        force,
        (py_min2(size.0, jaw_width), size.1),
        height,
        held,
        fg(vise, "clamp_force_n", VISE_CLAMP_FORCE_N)?,
        jaw_friction(vise, values)?,
        values,
        density,
        modulus,
        if t(contact) { Some(py_min2(contact.unwrap(), jaw_width)) } else { None },
        form_fit,
        &assumed,
    )
}

// py: backend/app/services/milling_placement.py::setup_assumed @ 62bfa766cc13
pub fn setup_assumed(values: &Value, keys: &[&str]) -> Vec<String> {
    let missing = strs(get(values, "assumed_keys"));
    keys.iter().filter(|key| missing.iter().any(|m| m == *key)).map(|key| key.replace('_', " ")).collect()
}

// py: backend/app/services/milling_placement.py::least_force_grip @ 666f7dfbc19c
pub fn least_force_grip(vise: &Value, force: &Value, size: (f64, f64), height: f64, values: &Value, deepest: f64, density: f64,
                        modulus: Option<f64>, form_fit: bool) -> ScResult<Option<f64>> {
    let base = ff(values, "vise_grip_mm")?;
    for step in 0..py_int(deepest)? + 1 {
        let depth = base + step as f64;
        if depth > deepest + EPS {
            break;
        }
        if truthy(idx(&vise_force_checks(vise, force, size, height, depth, values, density, modulus, None, form_fit)?, "ok")?) {
            return Ok(Some(depth));
        }
    }
    Ok(None)
}

pub const MIN_THIN_VISE_GRIP_MM: f64 = 3.0;
pub const THIN_VISE_GRIP_SHARE: f64 = 0.4;
/// Minimum step-jaw vise grip height (mm) for thin plates (<= `THIN_PLATE_MAX_HEIGHT_MM`).
pub const STEP_JAW_MIN_GRIP_MM: f64 = 1.5;
/// Maximum workpiece thickness (mm) treated as a thin plate for step-jaw / sacrificial-carrier vise
/// gripping and custom-fixture fallback when standard vise/clamp holding is impossible.
pub const THIN_PLATE_MAX_HEIGHT_MM: f64 = 6.0;
/// Sacrificial carrier base height (mm) gripped in the vise below a Setup 1 part whose outside
/// profile cuts full depth through the raw stock (e.g. thin plates and curved ring halves).
pub const SACRIFICIAL_CARRIER_GRIP_MM: f64 = 5.0;

// py: backend/app/services/milling_placement.py::_min_vise_grip @ 63f283bc7062
pub fn _min_vise_grip(height: f64, values: &Value) -> ScResult<f64> {
    let grip = ff(values, "vise_grip_mm")?;
    if grip > placement_default("vise_grip_mm") + EPS {
        return Ok(grip);
    }
    let floor = if height <= THIN_PLATE_MAX_HEIGHT_MM + EPS {
        STEP_JAW_MIN_GRIP_MM
    } else {
        MIN_THIN_VISE_GRIP_MM
    };
    Ok(py_min2(grip, py_max2(floor, py_round(THIN_VISE_GRIP_SHARE * height, 3))))
}

/// True when `setup` is Setup 1 (`rank == 1`) gripping unmachined rectangular raw stock in the vise
/// (no earlier setups have machined away the flat outer stock walls, and the blank is not explicitly
/// a pre-cut non-rectangular laser/gas blank or turned part).
pub fn is_setup1_raw_stock(setup: &Value) -> bool {
    if rank_of(setup).unwrap_or(0) != 1 {
        return false;
    }
    if truthy(get(setup, "turned_part")) || truthy(get(setup, "precut_blank")) {
        return false;
    }
    for key in ["stock_source", "blank_kind"] {
        let src = lower(get(setup, key));
        if matches!(src.as_str(), "laser_blank" | "gas_cut" | "gas_cut_blank" | "precut_blank") {
            return false;
        }
    }
    true
}

/// True when a single non-perimeter jaw-adjacent cut region on a non-thin block sweeps past BOTH
/// opposing jaw walls simultaneously (e.g. an oversized Ø63 mm face mill sweeping across a 32 mm
/// wide block into both vise jaws, `pt000264`). Outside-profile perimeter cuts (`perimeter_cut: true`,
/// `operation_type: "finish_envelope"`, or cut regions at the exact depth of an outside-profile
/// entry in `outlines`) run around the outside above the sacrificial carrier stock / fixture
/// rather than sweeping a solid face across the jaw zone, so they must not trigger false jaw
/// collisions (`PT-009467`, `PT-009468`, d2o#2307).
fn has_oversized_jaw_sweep(
    boxes: &[Bx],
    depths: &[f64],
    regions: &[Value],
    outline_depths: &[f64],
    half_jaw: f64,
    half_v: f64,
    height: f64,
) -> bool {
    if height <= THIN_PLATE_MAX_HEIGHT_MM + EPS {
        return false;
    }
    boxes.iter().zip(depths).enumerate().any(|(idx, (bx, &depth))| {
        let is_perimeter = regions.get(idx).is_some_and(|r| {
            truthy(get(r, "perimeter_cut"))
                || get_str(r, "operation_type") == Some("finish_envelope")
        }) || outline_depths.iter().any(|&od| (od - depth).abs() <= 0.5);
        if is_perimeter {
            return false;
        }
        bx[0] < half_jaw - EPS
            && bx[1] > -half_jaw + EPS
            && bx[2] < -half_v - 0.5
            && bx[3] > half_v + 0.5
            && depth > 0.5 * height
    })
}

/// The cut depths at the jaws (``at_jaws`` of ``_vise_grip`` and ``_soft_jaw_holding``).
fn at_jaws_of(boxes: &[Bx], depths: &[f64], half_jaw: f64, half_v: f64) -> Vec<f64> {
    boxes
        .iter()
        .zip(depths)
        .filter(|(bx, _)| bx[0] < half_jaw - EPS && bx[1] > -half_jaw + EPS && (bx[2] <= -half_v + EPS || bx[3] >= half_v - EPS))
        .map(|(_, d)| *d)
        .collect()
}

// py: backend/app/services/milling_placement.py::_vise_grip @ 7451888a2133
/// ``force``: None is the Setup side force; ``density``: None is ``DEFAULT_DENSITY_G_CM3``.
pub fn _vise_grip(vise: &Value, size: (f64, f64), height: f64, boxes: &[Bx], depths: &[f64], values: &Value, force: Option<&Value>,
                  density: Option<f64>, modulus: Option<f64>, section: Option<SectionFn>, form_fit: bool)
                  -> ScResult<(Option<f64>, Option<String>, Option<Value>)> {
    _vise_grip_with_options(vise, size, height, boxes, depths, &[], &[], values, force, density, modulus, section, form_fit, false)
}

fn _vise_grip_with_options(
    vise: &Value,
    size: (f64, f64),
    height: f64,
    boxes: &[Bx],
    depths: &[f64],
    regions: &[Value],
    outline_depths: &[f64],
    values: &Value,
    force: Option<&Value>,
    density: Option<f64>,
    modulus: Option<f64>,
    section: Option<SectionFn>,
    form_fit: bool,
    allow_carrier_stock: bool,
) -> ScResult<(Option<f64>, Option<String>, Option<Value>)> {
    let density = density.unwrap_or(DEFAULT_DENSITY_G_CM3);
    let mut size = size;
    let (grip, clearance) = (_min_vise_grip(height, values)?, fget(values, "jaw_clearance_mm", 0.0)?);
    let jaw = fg(vise, "jaw_height", VISE_JAW_HEIGHT_MM)?;
    let (half_jaw, half_v) = (ff(vise, "jaw_width")? / 2.0, size.1 / 2.0);
    let at_jaws = at_jaws_of(boxes, depths, half_jaw, half_v);
    let deepest = fmax(&at_jaws).unwrap_or(0.0);
    let gap = if !at_jaws.is_empty() { clearance } else { 0.0 };
    let mut held = py_min2(jaw, height - deepest - gap);
    let mut effective_height = height;
    let mut carrier_mm: Option<f64> = None;
    let mut using_step_jaws = false;

    if held < grip - EPS {
        let can_use_carrier = allow_carrier_stock
            && !form_fit
            && !has_oversized_jaw_sweep(boxes, depths, regions, outline_depths, half_jaw, half_v, height);
        if can_use_carrier {
            let carrier_grip = py_min2(jaw, py_max2(grip, SACRIFICIAL_CARRIER_GRIP_MM));
            let carrier_gap = py_max2(gap, clearance);
            if carrier_grip >= grip - EPS {
                held = carrier_grip;
                effective_height = py_max2(height, deepest + carrier_gap + carrier_grip);
                carrier_mm = Some(carrier_grip);
            }
        }
    }

    if held < grip - EPS {
        return Ok((
            None,
            Some(format!(
                "The cuts at the vise jaws are {} mm deep in the {} mm workpiece. The jaws must grip at least {} mm, {} mm below them.",
                gf(deepest),
                gf(height),
                gf(grip),
                gf(gap)
            )),
            None,
        ));
    }

    if carrier_mm.is_none() && held < MIN_THIN_VISE_GRIP_MM - EPS {
        using_step_jaws = true;
    }

    let mut record: Option<Value> = None;
    match force {
        None => {
            let reason = vise_tipping_reason((py_min2(size.0, ff(vise, "jaw_width")?), size.1), effective_height, held,
                                             fg(vise, "clamp_force_n", VISE_CLAMP_FORCE_N)?, values)?;
            if let Some(r) = reason {
                if !r.is_empty() {
                    return Ok((None, Some(r), None));
                }
            }
        }
        Some(force) => {
            let mut contact: Option<f64> = None;
            let shape = match section {
                Some(f) if !form_fit && carrier_mm.is_none() => f(held)?,
                _ => None,
            };
            let mut grip_box: Option<Vec<f64>> = None;
            if let Some(shape) = &shape {
                let (why, c) = holding_force::grip_face_reason(shape, ff(vise, "jaw_width")?, ff(values, "vise_contact_min_mm")?)?;
                contact = Some(c);
                if let Some(w) = why {
                    if !w.is_empty() {
                        return Ok((None, Some(w), None));
                    }
                }
                let (x0, y0, x1, y1) = holding_force::bounds(shape)?;
                if x1 - x0 < size.0 - 0.01 || y1 - y0 < size.1 - 0.01 {
                    grip_box = Some(vec![py_round(x0, 3), py_round(x1, 3), py_round(y0, 3), py_round(y1, 3)]);
                    size = (py_min2(size.0, x1 - x0), y1 - y0);
                }
            }
            let mut rec = vise_force_checks(vise, force, size, effective_height, held, values, density, modulus, contact, form_fit)?;
            set(&mut rec, "jaw_opening_mm", vf(py_round(size.1, 3)));
            if let Some(g) = &grip_box {
                if !g.is_empty() {
                    set(&mut rec, "grip_box_mm", vfl(g));
                }
            }
            if let Some(carrier) = carrier_mm {
                set(&mut rec, "sacrificial_carrier_mm", vf(py_round(carrier, 1)));
                set(&mut rec, "carrier_stock_height_mm", vf(py_round(effective_height, 1)));
            }
            if using_step_jaws {
                set(&mut rec, "step_jaws", json!(true));
            }
            if !truthy(idx(&rec, "ok")?) {
                let text = holding_force::failure_text(&rec, if form_fit { "soft jaws" } else { "vise" })?;
                return Ok((None, Some(text), Some(rec)));
            }
            record = Some(rec);
        }
    }
    if !truthy(get(vise, "jaw_height")) {
        return Ok((None, None, record));
    }
    let parallels_needed = if carrier_mm.is_some() {
        py_round(py_max2(0.0, jaw - held), 1)
    } else {
        py_round(py_max2(0.0, jaw - (height - deepest - gap)), 1)
    };
    Ok((Some(parallels_needed), None, record))
}

// py: backend/app/services/milling_placement.py::_vise_on_table @ 42ed68458feb
pub fn _vise_on_table(vise: &Value, x: f64, y: f64, layout: &Lay) -> ScResult<bool> {
    let (length, width) = (get(vise, "body_length"), get(vise, "body_width"));
    if !(truthy(length) && truthy(width)) {
        return Ok(true);
    }
    let (length, width) = (py_float(length)?, py_float(width)?);
    let room = layout.overhang;
    Ok(x - width / 2.0 >= -room - EPS
        && x + width / 2.0 <= layout.length + room + EPS
        && y - length / 2.0 >= -room - EPS
        && y + length / 2.0 <= layout.width + room + EPS)
}

// py: backend/app/services/milling_placement.py::_positions @ 121b700c4af2
pub fn _positions(low: f64, high: f64, preferred: f64) -> ScResult<Vec<f64>> {
    let step = py_max2(SEARCH_STEP_MM, (high - low) / MAX_CANDIDATES);
    let count = py_int((high - low) / step)? + 1;
    let mut values: Vec<f64> = (0..count).map(|index| low + index as f64 * step).collect();
    values.push(high);
    Ok(sorted_near(&values, preferred))
}

/// An edge clamp or a fixed stop of ``_edge_plan``.
#[derive(Clone, Debug)]
pub struct EdgeBody {
    pub kind: &'static str,
    pub edge: &'static str,
    pub slot: i64,
    pub local: Bx,
}

// py: backend/app/services/milling_placement.py::_edge_plan @ d789fe8e1ed5
pub fn _edge_plan(centre: (f64, f64), size: (f64, f64), height: f64, layout: &Lay, edges: &Value, cuts: &[(Bx, f64)],
                  clearance: f64, spacing: f64) -> ScResult<Option<Vec<EdgeBody>>> {
    let ((cx, cy), (a, b)) = (centre, size);
    let (length, width, top) = (ff(edges, "length")?, ff(edges, "width")?, ff(edges, "height")?);
    let free = |bx: Bx| !cuts.iter().any(|(keep, depth)| _overlaps(&bx, keep, clearance) && *depth > height - top - clearance);
    let pieces = std::cmp::min(py_int_of(idx(edges, "clamps")?)?, py_int_of(idx(edges, "stops")?)?);
    if cx - a / 2.0 - length >= -EPS && cx + a / 2.0 + length <= layout.length + EPS {
        let mut rows: Vec<(f64, i64)> = vec![];
        for (index, y) in layout.slots.iter().enumerate() {
            let d = y - cy;
            if -b / 2.0 + width / 2.0 - EPS <= d && d <= b / 2.0 - width / 2.0 + EPS {
                if let Some(row) = rows.iter_mut().find(|row| row.0 == d) {
                    row.1 = index as i64 + 1;
                } else {
                    rows.push((d, index as i64 + 1));
                }
            }
        }
        let count = if b > 2.0 * width { 2 } else { 1 };
        let good: Vec<f64> = rows
            .iter()
            .map(|r| r.0)
            .filter(|v| {
                free([-a / 2.0 - length, -a / 2.0, v - width / 2.0, v + width / 2.0])
                    && free([a / 2.0, a / 2.0 + length, v - width / 2.0, v + width / 2.0])
            })
            .collect();
        let chosen = if count <= pieces { _spread(&good, count, -b / 2.0, b / 2.0, width) } else { None };
        if let Some(chosen) = chosen.filter(|c| !c.is_empty()) {
            let mut out = vec![];
            for v in chosen {
                let slot = rows.iter().find(|r| r.0 == v).map(|r| r.1).unwrap();
                for (kind, edge, x0) in [("stop", "left", -a / 2.0 - length), ("clamp", "right", a / 2.0)] {
                    out.push(EdgeBody { kind, edge, slot, local: [x0, x0 + length, v - width / 2.0, v + width / 2.0] });
                }
            }
            return Ok(Some(out));
        }
    }
    let slots = &layout.slots;
    let front: Vec<f64> = slots.iter().copied().filter(|y| cy - b / 2.0 - length < *y && *y < cy - b / 2.0).collect();
    let back: Vec<f64> = slots.iter().copied().filter(|y| cy + b / 2.0 < *y && *y < cy + b / 2.0 + length).collect();
    if !front.is_empty() && !back.is_empty() && cy - b / 2.0 - length >= -EPS && cy + b / 2.0 + length <= layout.width + EPS {
        let count = if a > 2.0 * width { 2 } else { 1 };
        let (low, high) = (-a / 2.0 + width / 2.0, a / 2.0 - width / 2.0);
        let steps = py_int(py_max2(high - low, 0.0) / PAD_STEP_MM)? + 1;
        let mut grid: Vec<f64> = (0..steps).map(|step| low + step as f64 * PAD_STEP_MM).collect();
        grid.push(high);
        let good: Vec<f64> = grid
            .into_iter()
            .filter(|u| {
                free([u - width / 2.0, u + width / 2.0, -b / 2.0 - length, -b / 2.0])
                    && free([u - width / 2.0, u + width / 2.0, b / 2.0, b / 2.0 + length])
            })
            .collect();
        let chosen = if count <= pieces { _spread(&good, count, -a / 2.0, a / 2.0, width) } else { None };
        if let Some(chosen) = chosen.filter(|c| !c.is_empty()) {
            let (near_front, near_back) = (fmax(&front).unwrap(), fmin(&back).unwrap());
            let mut out = vec![];
            for u in chosen {
                for (kind, edge, y0) in [("stop", "front", -b / 2.0 - length), ("clamp", "back", b / 2.0)] {
                    let nearest = if edge == "front" { near_front } else { near_back };
                    out.push(EdgeBody {
                        kind,
                        edge,
                        slot: index_of(slots, nearest)? + 1,
                        local: [u - width / 2.0, u + width / 2.0, y0, y0 + length],
                    });
                }
            }
            return Ok(Some(out));
        }
    }
    Ok(None)
}

// py: backend/app/services/milling_placement.py::tipping_reason @ 6797e8f03f5c
pub fn tipping_reason(size: (f64, f64), height: f64, density: f64, clamp_force_n: f64, values: &Value) -> ScResult<Option<String>> {
    let least = py_min2(size.0, size.1);
    let base = least / 1000.0;
    let mass = density * size.0 * size.1 * height * 1e-6;
    let holding = mass * 9.81 * base / 2.0 + ff(values, "holding_friction")? * clamp_force_n * base;
    let tipping = ff(values, "holding_safety_factor")? * ff(values, "holding_side_force_n")? * height / 1000.0;
    if tipping <= holding + EPS {
        return Ok(None);
    }
    Ok(Some(format!(
        "The workpiece is {} mm high on a {} mm base: a side force of {} N at its top tips it ({} N·m with the safety factor {}; the weight and the side clamps hold {} N·m).",
        gf(height),
        gf(least),
        gv(idx(values, "holding_side_force_n")?)?,
        ff_spec(".0f", tipping),
        gv(idx(values, "holding_safety_factor")?)?,
        ff_spec(".0f", holding)
    )))
}

// py: backend/app/services/milling_placement.py::_tool_envelope @ 28c06546ab28
pub fn _tool_envelope(bx: &Bx, region: &Value, size: (f64, f64), holder: f64, top: Option<f64>) -> ScResult<Bx> {
    let divisible = truthy(get(region, "divisible"));
    let tool = if top.is_some() && !divisible { get(region, "tool") } else { &NONE };
    if is_dict(tool) && _number(get(tool, "diameter_mm")).is_some() {
        let grow = _tool_grow(tool, fg(region, "depth_mm", 0.0)?, top.unwrap())?;
        return Ok([bx[0] - grow, bx[1] + grow, bx[2] - grow, bx[3] + grow]);
    }
    let mut cutter = if divisible { fg(region, "tool_diameter_mm", 0.0)? } else { 0.0 };
    if cutter == 0.0 {
        cutter = py_max2(py_min2(bx[1] - bx[0], bx[3] - bx[2]), 0.0);
    }
    let grow = py_max2(0.0, (holder - cutter) / 2.0);
    let run = if divisible { cutter / 2.0 } else { 0.0 };
    let (half_u, half_v) = (size.0 / 2.0, size.1 / 2.0);
    Ok([
        bx[0] - grow - if bx[0] <= -half_u + EPS { run } else { 0.0 },
        bx[1] + grow + if bx[1] >= half_u - EPS { run } else { 0.0 },
        bx[2] - grow - if bx[2] <= -half_v + EPS { run } else { 0.0 },
        bx[3] + grow + if bx[3] >= half_v - EPS { run } else { 0.0 },
    ])
}

// py: backend/app/services/milling_placement.py::_tool_grow @ 6c179fb9ff24
pub fn _tool_grow(tool: &Value, depth: f64, top: f64) -> ScResult<f64> {
    let diameter = ff(tool, "diameter_mm")?;
    let mut record = vec![];
    for key in ["stickout_mm", "holder_diameter_mm", "shank_diameter_mm"] {
        if truthy(get(tool, key)) {
            record.push((key, idx(tool, key)?.clone()));
        }
    }
    let (parts, _) = crate::milling_holding_solids::tool_stack(
        &obj(vec![("diameter_mm", vf(diameter)), ("flute_length_mm", get(tool, "flute_mm").clone())]),
        &obj(record),
    )?;
    let mut radius = diameter / 2.0;
    for part in &parts {
        if part.0 - depth < top {
            radius = py_max2(radius, part.2);
        }
    }
    Ok(py_max2(0.0, radius - diameter / 2.0))
}

// py: backend/app/services/milling_placement.py::clamp_tops @ 7b287889daf4
pub fn clamp_tops(straps: &Value) -> ScResult<(f64, f64)> {
    let mut hardware = HARDWARE_DEFAULTS.clone();
    if let Some(given) = as_dict(get(straps, "hardware")) {
        for (key, value) in given {
            if truthy(value) {
                set(&mut hardware, key, value.clone());
            }
        }
    }
    let strap = ff(&hardware, "strap_thickness_mm")?;
    Ok((strap, strap + ff(&hardware, "nut_height_mm")? + ff(&hardware, "stud_projection_mm")?))
}

fn grip_section_call(size: (f64, f64), outlines: &Value, depth: f64, height: f64, rotation: i64) -> ScResult<Geom> {
    let outlines = if outlines.is_null() { None } else { Some(as_list(outlines)) };
    crate::milling_soft_jaws::grip_section(size, outlines, depth, height, rotation)
}

fn pocket_plan_call(section: &Geom, depth: f64, jaw_width: f64, jaw_height: f64, thickness: f64, floor: f64,
                    tools: &Value) -> ScResult<(Value, Value)> {
    let tools = if tools.is_null() { None } else { Some(tools) };
    let (plan, toolpath) = crate::milling_soft_jaws::pocket_plan(section, depth, jaw_width, jaw_height, thickness, floor, tools)?;
    Ok((plan, toolpath.unwrap_or(Value::Null)))
}

/// ``cutters``: the planning cutters as the caller gives them (an `OwnedCutters` keeps its context); ``rates``,
/// ``values``: Null is None.
fn jaw_tools_call(cutters: Option<crate::milling_hole_methods::CutterList<'_>>, rates: &Value, values: &Value) -> ScResult<Value> {
    let rates = if rates.is_null() { None } else { Some(rates) };
    let values = if values.is_null() { None } else { Some(values) };
    Ok(crate::milling_soft_jaws::jaw_tools(cutters, rates, values)?.unwrap_or(Value::Null))
}

/// A holding of one rotation, or the reason that there is none (``dict | str``).
pub enum Held {
    Placed(Value),
    Reason(String),
}

fn clamp_value(clamp: &Clamp, strap: &Value) -> Value {
    obj(vec![
        ("edge", s(clamp.edge)),
        ("pad_mm", vfl(&clamp.pad_mm)),
        ("stud_mm", vfl(&clamp.stud_mm)),
        ("slot", json!(clamp.slot)),
        ("strap", strap.clone()),
    ])
}

fn bbox(boxes: &[Bx]) -> Bx {
    [
        fmin(&boxes.iter().map(|b| b[0]).collect::<Vec<_>>()).unwrap(),
        fmax(&boxes.iter().map(|b| b[1]).collect::<Vec<_>>()).unwrap(),
        fmin(&boxes.iter().map(|b| b[2]).collect::<Vec<_>>()).unwrap(),
        fmax(&boxes.iter().map(|b| b[3]).collect::<Vec<_>>()).unwrap(),
    ]
}

fn kinds_has(kinds: &[&str], kind: &str) -> bool {
    kinds.contains(&kind)
}

fn add_kind(kinds: &mut Vec<&'static str>, kind: &'static str) {
    if !kinds.contains(&kind) {
        kinds.push(kind);
    }
}

// py: backend/app/services/milling_placement.py::place_setup @ 806c57f7d252
/// ``jaw_tools``: Null is None; ``force``: None or {} is the Setup side force; ``fallback``: None is True.
pub fn place_setup(setup: &Value, layout: &Value, kit: &Value, values: &Value, jaw_tools: &Value, force: Option<&Value>,
                   fallback: Option<bool>, turn_check: Option<&dyn Fn(&Value) -> ScResult<Option<String>>>) -> ScResult<Value> {
    let fallback = fallback.unwrap_or(true);
    let e = empty();
    let workpiece = or(get(setup, "workpiece_mm"), &e);
    let (u, v, height) = (fg(workpiece, "length", 0.0)?, fg(workpiece, "width", 0.0)?, fg(workpiece, "height", 0.0)?);
    let raw_wp = or(get(setup, "raw_workpiece_mm"), workpiece);
    let (raw_u, raw_v) = (fg(raw_wp, "length", u)?, fg(raw_wp, "width", v)?);
    let regions: Vec<Value> = items_if_list(get(setup, "cut_regions")).iter().filter(|item| is_dict(item)).cloned().collect();
    if !(u != 0.0 && v != 0.0) || regions.is_empty() {
        return Ok(json!({"status": "not_checked", "reason": "no_cut_regions"}));
    }
    let lay_ = lay(layout)?;
    let (clearance, spacing) = (ff(values, "clamp_clearance_mm")?, ff(values, "clamp_spacing_mm")?);
    let straps = get(kit, "straps");
    let vises: Vec<Value> = as_list(get(kit, "vises")).to_vec();
    let values = with_defaults(values);
    let edges = if truthy(get(kit, "edges")) {
        kit["edges"].clone()
    } else {
        merge(&[&*EDGE_DEFAULTS, &json!({"item_ids": [], "to_make": true})])
    };
    let angles = if truthy(get(kit, "angles")) {
        kit["angles"].clone()
    } else {
        merge(&[&*ANGLE_DEFAULTS, &json!({"item_ids": [], "to_buy": true})])
    };
    let density = or_f(Some(fg(setup, "density_g_cm3", 0.0)?), DEFAULT_DENSITY_G_CM3);
    let force: Value = match force {
        Some(f) if truthy(f) => f.clone(),
        _ => holding_force::default_force(&values)?,
    };
    let modulus = {
        let m = fg(setup, "youngs_modulus_mpa", 0.0)?;
        if m != 0.0 { Some(m) } else { None }
    };
    let raw_stock_setup1 = is_setup1_raw_stock(setup);
    let setup_outline_depths: Vec<f64> = as_list(get(setup, "outlines"))
        .iter()
        .filter_map(|o| _number(get(o, "depth_mm")))
        .collect();
    let mut outline_items: Vec<Value> = if raw_stock_setup1 {
        vec![]
    } else {
        as_list(get(setup, "grip_outlines")).to_vec()
    };
    if truthy(get(setup, "workpiece_outline")) && !raw_stock_setup1 {
        outline_items.push(obj(vec![("points", setup["workpiece_outline"].clone()), ("depth_mm", vf(height)), ("from", s("same"))]));
    }
    let outlines = Value::Array(outline_items);
    let mut kinds: Vec<&'static str> = vec![];
    let mut centre_0: Option<[f64; 2]> = None;
    let mut reasons: Vec<String> = vec![];
    let mut found: Vec<(f64, Value)> = vec![];
    let holder = fg(&values, "holder_diameter_mm", placement_default("holder_diameter_mm"))?;
    let mut station_reason: Option<Value> = None;
    if py_eq(get(setup, "holding"), &s("vise")) && truthy(get(kit, "station")) {
        let at_station = _station_vise_with_options(
            &kit["station"], kit, layout, &values, &regions, &setup_outline_depths, (u, v, height), &outlines, &force, density,
            modulus, turn_check, raw_stock_setup1,
        )?;
        if py_eq(get(&at_station, "status"), &s("placed")) {
            return Ok(at_station);
        }
        station_reason = Some(idx(&at_station, "reason")?.clone());
    }
    for rotation in [0i64, 90] {
        let mut boxes = vec![];
        for region in &regions {
            boxes.push(_rotate(bx_of(idx(region, "box")?)?, rotation)?);
        }
        let size = if rotation == 0 { (u, v) } else { (v, u) };
        let mut keep = vec![];
        for (bx, region) in boxes.iter().zip(&regions) {
            keep.push(_tool_envelope(bx, region, size, holder, None)?);
        }
        let (strap_top, stud_top) = if truthy(straps) {
            let (a, b) = clamp_tops(straps)?;
            (Some(a), Some(b))
        } else {
            (None, None)
        };
        let (mut low_env, mut high_env) = (vec![], vec![]);
        for (bx, region) in boxes.iter().zip(&regions) {
            low_env.push(_tool_envelope(bx, region, size, holder, strap_top)?);
        }
        for (bx, region) in boxes.iter().zip(&regions) {
            high_env.push(_tool_envelope(bx, region, size, holder, stud_top)?);
        }
        let whole = Regions::__init__(low_env.clone(), Some(high_env.clone()));
        let fixed_low: Vec<Bx> = low_env.iter().zip(&regions).filter(|(_, r)| !truthy(get(r, "divisible"))).map(|(b, _)| *b).collect();
        let fixed_high: Vec<Bx> = high_env.iter().zip(&regions).filter(|(_, r)| !truthy(get(r, "divisible"))).map(|(b, _)| *b).collect();
        let fixed = Regions::__init__(fixed_low, Some(fixed_high));
        let wp_area = size.0 * size.1;
        let stage2_cavities: Vec<Bx> = boxes
            .iter()
            .zip(&regions)
            .filter(|(bx, r)| {
                if truthy(get(r, "perimeter_cut")) {
                    return false;
                }
                let op_type = get_str(r, "operation_type").unwrap_or("");
                if matches!(op_type, "face_mill" | "edge_break" | "finish_envelope") {
                    return false;
                }
                let bx_area = py_max2(bx[1] - bx[0], 0.0) * py_max2(bx[3] - bx[2], 0.0);
                if bx_area <= EPS || (wp_area > EPS && bx_area >= 0.95 * wp_area) {
                    return false;
                }
                truthy(get(r, "cavity"))
                    || matches!(
                        op_type,
                        "pocket"
                            | "profile_pocket"
                            | "profile_pocket_exact"
                            | "slot"
                            | "slot_mill"
                            | "semi_cylindrical_groove"
                            | "level_rough"
                            | "bore"
                            | "drill"
                    )
                    || !truthy(get(r, "divisible"))
            })
            .map(|(bx, _)| *bx)
            .collect();
        let cuts: Vec<Regions> = low_env
            .iter()
            .zip(&high_env)
            .zip(&regions)
            .filter(|(_, r)| !truthy(get(r, "divisible")))
            .map(|((lo, hi), _)| Regions::__init__(vec![*lo], Some(vec![*hi])))
            .collect();
        let mut tool_list = vec![];
        for region in &regions {
            if truthy(get(region, "divisible")) {
                tool_list.push(fg(region, "tool_diameter_mm", 0.0)?);
            }
        }
        let mut tool = fmax(&tool_list).unwrap_or(0.0);
        tool = py_max2(tool, holder);
        if _number(get(&force, "tool_mm")).is_some() {
            tool = py_max2(tool, ff(&force, "tool_mm")?);
        }
        let cut = bbox(&boxes);
        let Some((xlo, xhi, ylo, yhi)) = _ranges(&cut, &lay_) else {
            reasons.push("The cuts do not fit in the area that the spindle reaches with the workpiece on the table.".into());
            add_kind(&mut kinds, "reach");
            continue;
        };
        let [rx0, rx1, ry0, ry1] = lay_.reach;
        let x_mid = (rx0 + rx1) / 2.0 - (cut[0] + cut[1]) / 2.0;
        let mut x = py_min2(py_max2(x_mid, xlo), xhi);
        if centre_0.is_none() {
            centre_0 = Some([py_round(x, 1), py_round(py_min2(py_max2((ry0 + ry1) / 2.0 - (cut[2] + cut[3]) / 2.0, ylo), yhi), 1)]);
        }
        let section_fn = |depth: f64| -> ScResult<Option<Geom>> {
            if as_list(&outlines).is_empty() {
                return Ok(None);
            }
            grip_section_call((u, v), &outlines, depth, height, rotation).map(Some)
        };
        if truthy(straps) {
            let mut room = ff(straps, "width")? / 2.0 + clearance / 2.0;
            room += ff(straps, "width")? / 2.0;
            let (low, high) = (py_max2(xlo, size.0 / 2.0 + room), py_min2(xhi, lay_.length - size.0 / 2.0 - room));
            if low <= high + EPS {
                x = py_min2(py_max2(x, low), high);
            }
        }
        let y_mid = (ry0 + ry1) / 2.0 - (cut[2] + cut[3]) / 2.0;
        if py_eq(get(setup, "holding"), &s("vise")) {
            let mut depths = vec![];
            for region in &regions {
                depths.push(fg(region, "depth_mm", height)?);
            }
            let vx = py_min2(py_max2(x_mid, xlo), xhi);
            for vise in &vises {
                if size.1 > ff(vise, "opening")? + EPS {
                    reasons.push(format!("The workpiece is {} mm wide: the vise opens {} mm.", gf(size.1), gv(&vise["opening"])?));
                    continue;
                }
                if let Some(cantilever_why) = vise_cantilever_reason(size.0, ff(vise, "jaw_width")?) {
                    reasons.push(cantilever_why);
                    continue;
                }
                let in_reach: Vec<f64> = lay_.slots.iter().copied().filter(|s| ylo - EPS <= *s && *s <= yhi + EPS).collect();
                let mut valid_slots = vec![];
                for y in sorted_near(&in_reach, y_mid) {
                    if _vise_on_table(vise, vx, y, &lay_)? {
                        valid_slots.push(y);
                    }
                }
                if valid_slots.is_empty() {
                    reasons.push("The vise body does not fit on the table on a T-slot line where the spindle reaches the cuts.".into());
                    continue;
                }
                let raw_half_v = if rotation == 0 { raw_v / 2.0 } else { raw_u / 2.0 };
                let (parallels, reason, record) = _vise_grip_with_options(
                    vise, size, height, &boxes, &depths, &regions, &setup_outline_depths, &values, Some(&force), Some(density), modulus, Some(&section_fn), false, raw_stock_setup1,
                )?;
                if let Some(reason) = reason.filter(|r| !r.is_empty()) {
                    add_kind(&mut kinds, if record.is_some() {
                        "force"
                    } else if reason.starts_with(GRIP_FACE_WORDS) {
                        "grip_faces"
                    } else if reason.starts_with("The cuts at the vise jaws are ") {
                        if has_oversized_jaw_sweep(&boxes, &depths, &regions, &setup_outline_depths, ff(vise, "jaw_width")? / 2.0, py_max2(size.1 / 2.0, raw_half_v), height) {
                            "jaw_collision"
                        } else {
                            "grip_depth"
                        }
                    } else {
                        "other"
                    });
                    reasons.push(reason);
                    continue;
                }
                let y = valid_slots[0];
                let effective_height = record
                    .as_ref()
                    .and_then(|r| _number(get(r, "carrier_stock_height_mm")))
                    .unwrap_or(height);
                let top = if truthy(get(vise, "height")) && truthy(get(vise, "jaw_height")) {
                    Some(ff(vise, "height")? - ff(vise, "jaw_height")? + parallels.unwrap_or(0.0) + effective_height)
                } else {
                    None
                };
                let mut assumed = strs(get(vise, "assumed"));
                if !truthy(get(vise, "jaw_height")) {
                    assumed.push("vise jaw height".into());
                }
                let mut placed = obj(vec![
                    ("status", s("placed")),
                    ("holding", s("vise")),
                    ("item_ids", json!([get(vise, "id").clone()])),
                    ("rotation_deg", json!(rotation)),
                    ("center_mm", vfl(&[py_round(vx, 1), py_round(y, 1)])),
                    ("slot", json!(index_of(&lay_.slots, y)? + 1)),
                    ("clampings", json!([])),
                    ("parallels_mm", opt_v(parallels)),
                    ("stock_top_mm", opt_v(top.map(|t| py_round(t, 1)))),
                ]);
                placed = merge(&[&placed, &_vise_station(vise, record.as_ref())?]);
                if let Some(rec) = record.as_ref() {
                    if let Some(carrier) = _number(get(rec, "sacrificial_carrier_mm")) {
                        set(&mut placed, "sacrificial_carrier_mm", vf(py_round(carrier, 1)));
                        set(&mut placed, "carrier_stock_height_mm", vf(py_round(effective_height, 1)));
                        assumed.push("sacrificial carrier stock in vise".into());
                    }
                    if truthy(get(rec, "step_jaws")) {
                        set(&mut placed, "step_jaws", json!(true));
                    }
                }
                if !assumed.is_empty() {
                    set(&mut placed, "assumed", vstrs(&fromkeys(assumed)));
                }
                if let Some(reason) = station_reason.as_ref().filter(|r| truthy(r)) {
                    set(&mut placed, "vise_station", json!(false));
                    set(&mut placed, "station_reason", reason.clone());
                }
                return Ok(placed);
            }
        }
        if !truthy(straps) {
            reasons.push("We have no clamp kit with strap sizes, and no vise that holds the workpiece.".into());
        } else if truthy(get(straps, "capacity")) && height > ff(straps, "capacity")? + EPS {
            reasons.push(format!("The workpiece is {} mm high. The clamps hold at most {} mm.", gf(height), gv(&straps["capacity"])?));
        } else {
            let strap_n = fg(straps, "force_n", holding_force::ASSUMED_STRAP_FORCE_N)?;
            let strap_assumed: Vec<String> =
                if truthy(get(straps, "force_n")) { strs(get(straps, "force_assumed")) } else { vec!["strap clamp force".into()] };
            let mut needed_straps: Option<i64> = None;
            for n in 2..py_int_of(idx(straps, "count")?)? + 1 {
                if truthy(idx(&holding_force::strap_checks(&force, size, height, n, strap_n, &values, density, &strap_assumed)?, "ok")?) {
                    needed_straps = Some(n);
                    break;
                }
            }
            let min_clamps = needed_straps.filter(|n| *n != 0).unwrap_or(2);
            let whole_covered = whole.boxes.iter().any(|bx| {
                bx[0] <= -size.0 / 2.0 + EPS && bx[1] >= size.0 / 2.0 - EPS && bx[2] <= -size.1 / 2.0 + EPS && bx[3] >= size.1 / 2.0 - EPS
            });
            let y_positions = _positions(ylo, yhi, y_mid)?;
            let mut strap_force_reason: Option<String> = None;
            let mut strap_placed: Option<(f64, Value)> = None;
            for &y in &y_positions {
                let plan = _clamp_plan_with_cavities((x, y), size, &lay_, straps, &whole, &fixed, clearance, spacing, Some(tool), Some(min_clamps),
                                       whole_covered, Some(&cuts), &stage2_cavities)?;
                let Some(mut plan) = plan.filter(|p| !p.is_empty()) else { continue };
                // the count alone holds the force: check it with the pads where they really are
                let placed_record = |plan: &[Vec<Clamp>]| {
                    let pads: Vec<Vec<[f64; 2]>> = plan.iter().map(|stage| stage.iter().map(|c| c.local).collect()).collect();
                    holding_force::strap_plan_checks(&force, size, height, &pads, cut, strap_n, &values, density, &strap_assumed)
                };
                let mut record = placed_record(&plan)?;
                if !truthy(idx(&record, "ok")?) && needed_straps.is_some() {
                    for n in min_clamps + 1..py_int_of(idx(straps, "count")?)? + 1 {
                        let more = _clamp_plan_with_cavities((x, y), size, &lay_, straps, &whole, &fixed, clearance, spacing, Some(tool),
                                                             Some(n), whole_covered, Some(&cuts), &stage2_cavities)?;
                        let Some(more) = more.filter(|p| !p.is_empty()) else { break };
                        let next = placed_record(&more)?;
                        if truthy(idx(&next, "ok")?) {
                            (plan, record) = (more, next);
                            break;
                        }
                    }
                }
                // an assumed cutting force is no reason to refuse a holding: keep the placed checks in
                // the record and let the count decide, as before
                if !truthy(idx(&record, "ok")?) && py_eq(get(&force, "source"), &s("assumed")) {
                    let least = plan.iter().map(|c| c.len()).min().unwrap() as i64;
                    let counted = holding_force::strap_checks(&force, size, height, least, strap_n, &values, density, &strap_assumed)?;
                    if truthy(idx(&counted, "ok")?) {
                        record = merge(&[&counted, &obj(vec![("placed_checks", record["checks"].clone())])]);
                    }
                }
                if !truthy(idx(&record, "ok")?) {
                    if strap_force_reason.is_none() {
                        strap_force_reason = Some(holding_force::failure_text(&record, "strap clamps")?);
                    }
                    if needed_straps.is_none() {
                        break;
                    }
                    continue;
                }
                let rank = if plan.len() == 1 { 0.0 } else { 2.0 };
                let mut clampings = vec![];
                for clamping in &plan {
                    let chosen = strap_choice(clamping, straps)?.unwrap_or_else(|| vec![json!({}); clamping.len()]);
                    clampings.push(Value::Array(clamping.iter().zip(&chosen).map(|(c, st)| clamp_value(c, st)).collect()));
                }
                let strap_parallels = strap_parallels_for_placement(&plan, size, height, straps, kit, &fixed)?;
                let (parallels_mm, stock_top_mm) = match &strap_parallels {
                    Some((par_h, _)) => (Some(*par_h), height + *par_h),
                    None => (None, height),
                };
                let mut entry = obj(vec![
                    ("status", s("placed")),
                    ("holding", s("clamps")),
                    ("item_ids", Value::Array(as_list(idx(straps, "item_ids")?).to_vec())),
                    ("rotation_deg", json!(rotation)),
                    ("center_mm", vfl(&[py_round(x, 1), py_round(y, 1)])),
                    ("stock_top_mm", vf(py_round(stock_top_mm, 1))),
                    ("clampings", Value::Array(clampings)),
                    ("holding_force", record),
                ]);
                if let Some((par_h, parallels)) = strap_parallels {
                    set(&mut entry, "parallels_mm", vf(par_h));
                    set(&mut entry, "parallels", Value::Array(parallels));
                }
                let _ = parallels_mm;
                entry = merge(&[&entry, or(get(straps, "station"), &e)]);
                if rank == 0.0 {
                    return Ok(entry);
                }
                strap_placed = Some((rank, entry));
                break;
            }
            if strap_placed.is_none() && strap_force_reason.is_none() && min_clamps > 2 {
                for &y in &y_positions {
                    let plan = _clamp_plan_with_cavities((x, y), size, &lay_, straps, &whole, &fixed, clearance, spacing, Some(tool), Some(2),
                                           whole_covered, Some(&cuts), &stage2_cavities)?;
                    let Some(plan) = plan.filter(|p| !p.is_empty()) else { continue };
                    let least = plan.iter().map(|c| c.len()).min().unwrap() as i64;
                    let record = holding_force::strap_checks(&force, size, height, least, strap_n, &values, density, &strap_assumed)?;
                    if !truthy(idx(&record, "ok")?) {
                        strap_force_reason = Some(holding_force::failure_text(&record, "strap clamps")?);
                        break;
                    }
                }
                if strap_force_reason.as_ref().map(|r| !r.is_empty()).unwrap_or(false) && strap_sizes(straps)?.len() > 1 {
                    let longest = merge(&[
                        straps,
                        &obj(vec![(
                            "sizes",
                            Value::Array(vec![obj(vec![
                                ("count", idx(straps, "count")?.clone()),
                                ("length", idx(straps, "length")?.clone()),
                                ("width", idx(straps, "width")?.clone()),
                            ])]),
                        )]),
                    ]);
                    let mut any = false;
                    for &y in &y_positions {
                        let plan = _clamp_plan_with_cavities((x, y), size, &lay_, &longest, &whole, &fixed, clearance, spacing, Some(tool),
                                               Some(min_clamps), whole_covered, Some(&cuts), &stage2_cavities)?;
                        if plan.map(|p| !p.is_empty()).unwrap_or(false) {
                            any = true;
                            break;
                        }
                    }
                    if any {
                        let text = strap_force_reason.take().unwrap();
                        strap_force_reason = Some(format!(
                            "{text} {min_clamps} straps of {} mm hold it; the shorter straps of our kit do not reach from the T-slots to the pads.",
                            gv(&straps["length"])?
                        ));
                    }
                }
            }
            if let Some(placed) = strap_placed {
                found.push(placed);
            } else if let Some(reason) = strap_force_reason {
                reasons.push(reason);
                add_kind(&mut kinds, "force");
            } else {
                let mut no_cuts = false;
                for y in _positions(ylo, yhi, y_mid)? {
                    if !_clamping_sets((x, y), size, &lay_, straps, &Regions::plain(vec![]), clearance, spacing, None)?.is_empty() {
                        no_cuts = true;
                        break;
                    }
                }
                reasons.push(if no_cuts {
                    "No clamp places on the T-slots keep clear of the cuts.".into()
                } else {
                    "The workpiece covers the T-slots that a clamp can reach, or needs more clamps than we have.".into()
                });
            }
        }
        let jaws = _soft_jaw_holding(size, height, &lay_, &vises, &boxes, &regions, ylo, yhi, y_mid, py_min2(py_max2(x_mid, xlo), xhi),
                                     rotation, &values, setup, jaw_tools, Some(&force), Some(density), modulus)?;
        match jaws {
            Held::Reason(text) => {
                add_kind(&mut kinds, if text.contains("cutting force") { "force" } else { "other" });
                reasons.push(text);
            }
            Held::Placed(placed) => found.push((2.5, placed)),
        }
        let edge = _edge_holding(rotation, size, height, &lay_, &edges, &keep, &regions, xlo, xhi, ylo, yhi, y_mid, x_mid, clearance,
                                 spacing, density, &values, Some(&force))?;
        match edge {
            Held::Reason(text) => {
                add_kind(&mut kinds, if text.contains("cutting force") { "force" } else { "other" });
                reasons.push(text);
            }
            Held::Placed(placed) => {
                let rank = if truthy(get(&placed, "needs")) { 3.0 } else { 1.0 };
                found.push((rank, placed));
            }
        }
        if found.iter().any(|(rank, _)| *rank <= 1.0) {
            continue;
        }
        let angle = _angle_holding(rotation, size, height, &lay_, &angles, &keep, &regions, xlo, xhi, ylo, yhi, y_mid, x_mid, clearance,
                                   density, &values, Some(&force))?;
        match angle {
            Held::Reason(text) => {
                add_kind(&mut kinds, if text.contains("cutting force") { "force" } else { "other" });
                reasons.push(text);
            }
            Held::Placed(placed) => {
                let rank = if truthy(get(&placed, "needs")) { 4.0 } else { 1.5 };
                found.push((rank, placed));
            }
        }
        if found.iter().any(|(rank, _)| *rank <= 3.0) {
            continue;
        }
        let sub = _subplate_holding(setup, rotation, size, height, &lay_, &regions, xlo, xhi, ylo, yhi, y_mid, x_mid, density, &values,
                                    Some(&force))?;
        match sub {
            Held::Reason(text) => {
                add_kind(&mut kinds, if text.contains("cutting force") { "force" } else { "other" });
                reasons.push(text);
            }
            Held::Placed(placed) => found.push((3.5, placed)),
        }
    }
    let mut unreleasable_best: Option<Value> = None;
    if !found.is_empty() {
        found.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        if let Some(pos) = found.iter().position(|(_, p)| release_rule_reason(p).is_none()) {
            return Ok(found.remove(pos).1);
        }
        let candidate = found.remove(0).1;
        if let Some(rule_why) = release_rule_reason(&candidate) {
            reasons.push(rule_why);
        }
        unreleasable_best = Some(candidate);
    }
    let reach = "The cuts do not fit in the area that the spindle reaches with the workpiece on the table.";
    let holding: Vec<String> = fromkeys(reasons.iter().filter(|item| item.as_str() != reach).cloned());
    let reason = if !holding.is_empty() {
        holding.join(" ")
    } else if !reasons.is_empty() {
        reasons[0].clone()
    } else {
        "No placement.".to_string()
    };
    let is_turned_part = truthy(get(setup, "turned_part"));
    let setup_needs_fixture = py_eq(get(setup, "holding"), &s("needs_fixture"));
    if py_eq(get(&force, "source"), &s("assumed")) && kinds_has(&kinds, "force") && !is_turned_part && !setup_needs_fixture {
        let free = place_setup(setup, layout, kit, &values, jaw_tools, Some(&*NO_FORCE), Some(false), turn_check)?;
        if py_eq(get(&free, "status"), &s("placed")) {
            return with_assumed_force(&free, &force, &reason);
        }
    }
    let is_thin_plate = height <= THIN_PLATE_MAX_HEIGHT_MM + EPS;
    let has_jaw_collision = kinds_has(&kinds, "jaw_collision");
    let vise_genuinely_unholdable = is_turned_part
        || setup_needs_fixture
        || kinds_has(&kinds, "grip_faces")
        || kinds_has(&kinds, "force")
        || (kinds_has(&kinds, "grip_depth") && !has_jaw_collision)
        || is_thin_plate;
    if fallback && vise_genuinely_unholdable && !holding.is_empty() {
        if let Some(centre) = centre_0 {
            let item_label = if is_turned_part {
                "fixture for the turned part"
            } else {
                "custom fixture for this setup"
            };
            let record = merge(&[&holding_force::_record(&force, vec![], &values, &[], vec![])?, &json!({"fixture": true})]);
            return Ok(obj(vec![
                ("status", s("placed")),
                ("holding", s("fixture")),
                ("item_ids", json!([])),
                ("rotation_deg", json!(0)),
                ("center_mm", vfl(&centre)),
                ("clampings", json!([])),
                ("stock_top_mm", vf(py_round(height, 1))),
                ("fixture_reason", s(&reason)),
                ("custom_fixture_review", json!(true)),
                ("needs", json!([{"item": item_label, "count": 1, "action": "make"}])),
                ("holding_force", record),
                ("assumed", json!([item_label])),
            ]));
        }
    }
    if py_eq(get(&force, "source"), &s("assumed")) && kinds_has(&kinds, "force") {
        let free = place_setup(setup, layout, kit, &values, jaw_tools, Some(&*NO_FORCE), Some(false), turn_check)?;
        if py_eq(get(&free, "status"), &s("placed")) {
            return with_assumed_force(&free, &force, &reason);
        }
    }
    if let Some(candidate) = unreleasable_best {
        return Ok(candidate);
    }
    let customer_kinds: Vec<&str> = if !holding.is_empty() { kinds.iter().copied().filter(|k| *k != "reach").collect() } else { vec!["reach"] };
    Ok(obj(vec![("status", s("no_placement")), ("reason", s(&reason)), ("customer_reason", s(customer_reason(&customer_kinds)))]))
}

pub static NO_FORCE: LazyLock<Value> = LazyLock::new(|| json!({"side_n": 0.0, "lift_n": 0.0, "ap_mm": 0.0, "source": "none"}));

// py: backend/app/services/milling_placement.py::with_assumed_force @ f3d47492b6df
pub fn with_assumed_force(placed: &Value, force: &Value, reason: &str) -> ScResult<Value> {
    let e = empty();
    let mut record = JsonMap::new();
    if let Some(m) = as_dict(or(get(placed, "holding_force"), &e)) {
        for (key, value) in m {
            if !["checks", "ok", "failed", "allowed_side_n"].contains(&key.as_str()) {
                record.insert(key.clone(), value.clone());
            }
        }
    }
    let mut names: Vec<Value> = if truthy(get(force, "assumed")) { as_list(&force["assumed"]).to_vec() } else { vec![s("cutting force")] };
    names.extend(as_list(record.get("assumed").unwrap_or(&NONE)).iter().cloned());
    record.insert("side_n".into(), vf(py_round(ff(force, "side_n")?, 1)));
    record.insert("lift_n".into(), vf(py_round(fg(force, "lift_n", 0.0)?, 1)));
    record.insert("source".into(), s("assumed"));
    record.insert("checks".into(), json!([]));
    record.insert("ok".into(), json!(true));
    record.insert("assumed_not_held".into(), s(reason));
    record.insert("assumed".into(), Value::Array(fromkeys_v(names)));
    let mut assumed: Vec<Value> = as_list(get(placed, "assumed")).to_vec();
    assumed.push(s("cutting force"));
    Ok(merge(&[placed, &obj(vec![("holding_force", Value::Object(record)), ("assumed", Value::Array(fromkeys_v(assumed)))])]))
}

pub const STATION_CONTACT_SHARE: f64 = 0.15;

fn choose_parallels_call(needed: f64, parallels: &Value) -> ScResult<Option<Value>> {
    // Python `choose_parallels(needed, parallels)`: the sets are a list (None is no list).
    Ok(crate::vise_calibration::choose_parallels(Some(needed), if parallels.is_null() { None } else { Some(as_list(parallels)) }))
}

// py: backend/app/services/milling_placement.py::_station_vise @ dcca998f6e6f
pub fn _station_vise(station: &Value, kit: &Value, layout: &Value, values: &Value, regions: &[Value], dims: (f64, f64, f64),
                     outlines: &Value, force: &Value, density: f64, modulus: Option<f64>,
                     turn_check: Option<&dyn Fn(&Value) -> ScResult<Option<String>>>) -> ScResult<Value> {
    _station_vise_with_options(station, kit, layout, values, regions, &[], dims, outlines, force, density, modulus, turn_check, false)
}

fn _station_vise_with_options(
    station: &Value,
    kit: &Value,
    layout: &Value,
    values: &Value,
    regions: &[Value],
    outline_depths: &[f64],
    dims: (f64, f64, f64),
    outlines: &Value,
    force: &Value,
    density: f64,
    modulus: Option<f64>,
    turn_check: Option<&dyn Fn(&Value) -> ScResult<Option<String>>>,
    allow_carrier_stock: bool,
) -> ScResult<Value> {
    let (u, v, height) = dims;
    let lay_ = lay(layout)?;
    let vises: Vec<Value> = as_list(get(kit, "vises")).to_vec();
    let vise = if truthy(get(station, "vise_item_id")) {
        let want = py_str(&station["vise_item_id"]);
        vises.iter().find(|item| py_str(get(item, "id")) == want).cloned()
    } else if vises.len() == 1 {
        Some(vises[0].clone())
    } else {
        None
    };
    let Some(vise) = vise else {
        return Ok(json!({"status": "no_placement", "reason": "The vise of the vise station is not a usable vise of Inventory for this table (Setup → the mill → Vise station)."}));
    };
    let (slot, x) = (get(station, "slot"), _number(get(station, "x_mm")));
    if !truthy(slot) || py_float(slot)? > lay_.slots.len() as f64 || x.is_none() {
        return Ok(json!({"status": "no_placement", "reason": "The vise station has no T-slot of this table or no vise position along the slot (Setup → the mill → Vise station)."}));
    }
    let x = x.unwrap();
    let y = *sc_py::py_get(&lay_.slots, (py_int_of(slot)? - 1) as isize)?;
    if !_vise_on_table(&vise, x, y, &lay_)? {
        return Ok(json!({"status": "no_placement", "reason": "The vise body of the vise station is not on the table."}));
    }
    let jaw = get(&vise, "jaw_height").clone();
    let share0 = _number(get(station, "min_jaw_contact_share"));
    let share_assumed = !t(share0);
    let share = or_f(share0, STATION_CONTACT_SHARE);
    let mut reasons: Vec<String> = vec![];
    let mut first: Option<Value> = None;
    let jaw_width = ff(&vise, "jaw_width")?;
    for &rotation in QUARTER_TURNS {
        let mut boxes = vec![];
        for region in regions {
            boxes.push(_rotate(bx_of(idx(region, "box")?)?, rotation)?);
        }
        let size = _turned_size((u, v), rotation)?;
        if size.1 > ff(&vise, "opening")? + EPS {
            reasons.push(format!("The part is wider than the vise opens ({} mm).", gv(&vise["opening"])?));
            continue;
        }
        if let Some(cantilever_why) = vise_cantilever_reason(size.0, jaw_width) {
            reasons.push(cantilever_why);
            continue;
        }
        let cut = bbox(&boxes);
        let ranges = _ranges(&cut, &lay_);
        let Some(ranges) = ranges.filter(|r| r.2 - EPS <= y && y <= r.3 + EPS) else {
            reasons.push("At the vise station the spindle does not reach the cuts.".into());
            continue;
        };
        let section_fn = |depth: f64| -> ScResult<Option<Geom>> {
            if as_list(outlines).is_empty() {
                return Ok(None);
            }
            grip_section_call((u, v), outlines, depth, height, rotation).map(Some)
        };
        let mut depths = vec![];
        for region in regions {
            depths.push(fg(region, "depth_mm", height)?);
        }
        let (needed, reason, record) = _vise_grip_with_options(
            &vise, size, height, &boxes, &depths, regions, outline_depths, values, Some(force), Some(density), modulus, Some(&section_fn), false, allow_carrier_stock,
        )?;
        if let Some(reason) = reason.filter(|r| !r.is_empty()) {
            reasons.push(reason);
            continue;
        }
        let (Some(needed), true) = (needed, truthy(&jaw)) else {
            reasons.push("The vise has no jaw height: the parallels height is not known.".into());
            continue;
        };
        let jaw_f = py_float(&jaw)?;
        let Some(pair) = choose_parallels_call(needed, get(kit, "parallels"))? else {
            reasons.push(format!("No pair of parallels lifts the part {} mm.", gf(needed)));
            continue;
        };
        let lift = ff(&pair, "height_mm")?;
        let min_grip = _min_vise_grip(height, values)?;
        if lift > 0.0 && jaw_f - lift < min_grip - EPS {
            reasons.push(format!("Over the {} mm parallels the jaws grip less than {} mm.", gf(lift), gf(min_grip)));
            continue;
        }
        let stop_side = if truthy(get(station, "stop_side")) { station["stop_side"].clone() } else { s("none") };
        let has_stop = !py_eq(&stop_side, &s("none"));
        let (mut stop_height, mut stop_assumed) = (_number(get(station, "stop_height_mm")), false);
        if has_stop && stop_height.is_none() {
            let item = as_list(get(kit, "vise_stops")).iter().find(|stop| {
                let side = get(stop, "side");
                side.is_null() || py_eq(side, &stop_side)
            });
            let h = item.map(|i| get(i, "contact_height_mm")).unwrap_or(&NONE);
            stop_height = if h.is_null() { None } else { Some(py_float(h)?) };
            stop_assumed = stop_height.is_none();
        }
        let stop_used = has_stop
            && (stop_assumed || {
                let sh = stop_height.unwrap();
                lift - EPS <= sh && sh <= lift + height + EPS
            });
        let (mut part_x, mut stop_offset, mut offset_assumed) = (x, None, false);
        if stop_used {
            stop_offset = _number(get(station, "stop_offset_mm"));
            if stop_offset.is_none() {
                stop_offset = Some(jaw_width / 2.0);
                offset_assumed = true;
            }
            let off = stop_offset.unwrap();
            part_x = if py_eq(&stop_side, &s("left")) { x - off + size.0 / 2.0 } else { x + off - size.0 / 2.0 };
        }
        if !(ranges.0 - EPS <= part_x && part_x <= ranges.1 + EPS) {
            reasons.push(format!(
                "At the vise station the spindle does not reach the cuts.{}",
                if part_x != x { " The part end is on the work stop." } else { "" }
            ));
            continue;
        }
        let grip_box = record.as_ref().map(|r| get(r, "grip_box_mm").clone()).unwrap_or(Value::Null);
        let gb = if truthy(&grip_box) { Some(floats(&grip_box)?) } else { None };
        let along = match &gb {
            Some(g) => g[1] - g[0],
            None => size.0,
        };
        let touching = if (part_x - x).abs() < 1e-9 {
            py_min2(along, jaw_width)
        } else {
            let (low, high) = match &gb {
                Some(g) => (g[0], g[1]),
                None => (-size.0 / 2.0, size.0 / 2.0),
            };
            py_min2(part_x + high, x + jaw_width / 2.0) - py_max2(part_x + low, x - jaw_width / 2.0)
        };
        if touching < share * jaw_width - EPS {
            reasons.push(format!(
                "The part touches less than {}{} of the fixed jaw width.",
                ff_spec(".0%", share),
                if share_assumed { " (assumed)" } else { "" }
            ));
            continue;
        }
        let effective_height = record
            .as_ref()
            .and_then(|r| _number(get(r, "carrier_stock_height_mm")))
            .unwrap_or(height);
        let top = if truthy(get(&vise, "height")) { Some(ff(&vise, "height")? - jaw_f + lift + effective_height) } else { None };
        let mut assumed = strs(get(&vise, "assumed"));
        assumed.extend(strs(get(station, "assumed")));
        if let Some(rec) = record.as_ref() {
            if _number(get(rec, "sacrificial_carrier_mm")).is_some() {
                assumed.push("sacrificial carrier stock in vise".into());
            }
        }
        if truthy(get(&pair, "assumed")) {
            assumed.push("parallels heights".into());
        }
        if truthy(get(&pair, "tall")) {
            assumed.push("tall parallels".into());
        }
        if stop_assumed && stop_used {
            assumed.push("vise stop contact height".into());
        }
        if offset_assumed {
            assumed.push("vise stop position".into());
        }
        if share_assumed {
            assumed.push("minimum jaw contact".into());
        }
        let mut free_axes: Vec<String> = vec![];
        for (name, index, length) in [("x", 0usize, size.0), ("y", 2usize, size.1)] {
            if !boxes.is_empty() && boxes.iter().all(|bx| bx[index] <= -length / 2.0 + 0.5 && bx[index + 1] >= length / 2.0 - 0.5) {
                free_axes.push(name.into());
            }
        }
        let mut pairs = vec![
            ("status", s("placed")),
            ("holding", s("vise")),
            ("item_ids", json!([get(&vise, "id").clone()])),
            ("rotation_deg", json!(rotation)),
            ("center_mm", vfl(&[py_round(part_x, 1), py_round(y, 1)])),
            ("slot", json!(py_int_of(slot)?)),
            ("clampings", json!([])),
        ];
        if (part_x - x).abs() > 1e-9 {
            pairs.push(("vise_center_mm", vfl(&[py_round(x, 1), py_round(y, 1)])));
        }
        pairs.push(("parallels_mm", vf(py_round(lift, 3))));
        pairs.push(("stock_top_mm", opt_v(top.map(|t| py_round(t, 1)))));
        let mut placed = obj(pairs);
        placed = merge(&[&placed, &_vise_station(&vise, record.as_ref())?]);
        if let Some(rec) = record.as_ref() {
            if let Some(carrier) = _number(get(rec, "sacrificial_carrier_mm")) {
                set(&mut placed, "sacrificial_carrier_mm", vf(py_round(carrier, 1)));
                set(&mut placed, "carrier_stock_height_mm", vf(py_round(effective_height, 1)));
            }
            if truthy(get(rec, "step_jaws")) {
                set(&mut placed, "step_jaws", json!(true));
            }
        }
        if !assumed.is_empty() {
            set(&mut placed, "assumed", vstrs(&fromkeys(assumed)));
        }
        set(&mut placed, "vise_station", json!(true));
        let mut parallels = vec![
            ("height_mm", vf(py_round(lift, 3))),
            ("item_id", get(&pair, "item_id").clone()),
            ("assumed", json!(truthy(get(&pair, "assumed")))),
        ];
        if truthy(get(&pair, "tall")) {
            parallels.push(("tall", json!(true)));
        }
        parallels.push(("pair_tolerance_mm", get(&pair, "pair_tolerance_mm").clone()));
        let mut st = vec![
            ("fixed_jaw_side", or(get(station, "fixed_jaw_side"), &s("back")).clone()),
            ("stop_side", stop_side.clone()),
            ("stop_used", json!(stop_used)),
            ("stop_height_mm", opt_v(stop_height)),
            ("work_offset", or(get(station, "work_offset"), &s("G54")).clone()),
            ("station_key", get(station, "station_key").clone()),
            ("parallels", obj(parallels)),
        ];
        if let Some(off) = stop_offset {
            st.push(("stop_offset_mm", vf(py_round(off, 3))));
            st.push(("stop_offset_assumed", json!(offset_assumed)));
        }
        if !free_axes.is_empty() {
            st.push(("free_axes", vstrs(&free_axes)));
        }
        if has_stop && !stop_used {
            st.push(("stop_reason", s("The end face of the part does not reach the stop contact height.")));
        }
        set(&mut placed, "station", obj(st));
        let Some(check) = turn_check else {
            return Ok(placed);
        };
        let why = check(&placed)?;
        match why {
            None => {
                if let Some(first) = &first {
                    let turned_from = obj(vec![
                        ("rotation_deg", get(first, "rotation_deg").clone()),
                        ("reason", get(get(first, "station"), "turn_reason").clone()),
                    ]);
                    if let Some(st) = placed.get_mut("station") {
                        set(st, "turned_from", turned_from);
                    }
                }
                return Ok(placed);
            }
            Some(why) => {
                if first.is_none() {
                    if let Some(st) = placed.get_mut("station") {
                        set(st, "turn_reason", s(&why));
                    }
                    first = Some(placed);
                }
            }
        }
    }
    if let Some(first) = first {
        return Ok(first);
    }
    let words = if reasons.is_empty() { vec!["no place.".to_string()] } else { reasons };
    Ok(obj(vec![("status", s("no_placement")), ("reason", s(&format!("Vise station: {}", fromkeys(words).join(" "))))]))
}

pub const GRIP_FACE_WORDS: &str = "The vise jaws need a flat face";
pub const CUSTOMER_REASONS: [(&str, &str); 4] = [
    ("force", "We cannot hold this part firmly enough to cut it."),
    ("grip_faces", "The part has no flat faces that we can grip to cut it, and no other holding fits it."),
    ("reach", "The cuts do not fit in the area that the machine reaches."),
    ("other", "We have no way to hold this part on the machine to cut it."),
];

// py: backend/app/services/milling_placement.py::customer_reason @ 83c3b7696d40
pub fn customer_reason(kinds: &[&str]) -> &'static str {
    for kind in ["force", "grip_faces", "reach"] {
        if kinds.contains(&kind) {
            return lookup(&CUSTOMER_REASONS, kind).unwrap();
        }
    }
    lookup(&CUSTOMER_REASONS, "other").unwrap()
}

// py: backend/app/services/milling_placement.py::_vise_station @ ff4d0e35aec2
pub fn _vise_station(vise: &Value, record: Option<&Value>) -> ScResult<Value> {
    let mut pairs: Vec<(&str, Value)> = vec![];
    let record = record.filter(|r| truthy(r));
    if let Some(r) = record {
        pairs.push(("holding_force", r.clone()));
        pairs.push(("grip_mm", get(r, "grip_mm").clone()));
        pairs.push(("clamp_force_kn", get(r, "clamp_force_kn").clone()));
    }
    let e = empty();
    let rec = record.unwrap_or(&e);
    if truthy(get(rec, "jaw_opening_mm")) {
        pairs.push(("jaw_opening_mm", rec["jaw_opening_mm"].clone()));
    }
    if truthy(get(rec, "grip_box_mm")) {
        pairs.push(("grip_box_mm", rec["grip_box_mm"].clone()));
    }
    for key in ["jaw_type", "handle_torque_nm", "hydraulic_setting"] {
        if truthy(get(vise, key)) {
            pairs.push((key, vise[key].clone()));
        }
    }
    Ok(obj(pairs))
}
// py: backend/app/services/milling_placement.py::_edge_holding @ 824e3904fc5c
pub fn _edge_holding(rotation: i64, size: (f64, f64), height: f64, layout: &Lay, edges: &Value, keep: &[Bx], regions: &[Value],
                     xlo: f64, xhi: f64, ylo: f64, yhi: f64, y_mid: f64, x_mid: f64, clearance: f64, spacing: f64, density: f64,
                     values: &Value, force: Option<&Value>) -> ScResult<Held> {
    let edge_height = ff(edges, "height")?;
    if height < edge_height - EPS {
        return Ok(Held::Reason(format!(
            "The workpiece is {} mm high, less than the edge clamps ({} mm).",
            gf(height),
            gv(&edges["height"])?
        )));
    }
    let mut cuts = vec![];
    for (bx, region) in keep.iter().zip(regions) {
        cuts.push((*bx, fg(region, "depth_mm", height)?));
    }
    let length = ff(edges, "length")?;
    let (low, high) = (py_max2(xlo, size.0 / 2.0 + length), py_min2(xhi, layout.length - size.0 / 2.0 - length));
    let xs = if low <= high + EPS { vec![py_min2(py_max2(x_mid, low), high)] } else { vec![py_min2(py_max2(x_mid, xlo), xhi)] };
    let mut force_reason: Option<String> = None;
    let to_make = truthy(get(edges, "to_make"));
    for &x in &xs {
        for y in _positions(ylo, yhi, y_mid)? {
            let Some(bodies) = _edge_plan((x, y), size, height, layout, edges, &cuts, clearance, spacing)?.filter(|b| !b.is_empty()) else {
                continue;
            };
            let pieces = bodies.iter().filter(|body| body.kind == "clamp").count() as i64;
            let mut record: Option<Value> = None;
            let clamp_n = ff(edges, "force_kn")? * 1000.0 * pieces as f64;
            match force {
                None => {
                    if let Some(reason) = tipping_reason(size, height, density, clamp_n, values)? {
                        if force_reason.is_none() {
                            force_reason = Some(reason);
                        }
                        continue;
                    }
                }
                Some(force) => {
                    let assumed: Vec<String> = if to_make { vec!["edge clamp force".into()] } else { vec![] };
                    let rec = holding_force::edge_checks(force, size, height, clamp_n, values, density, &assumed)?;
                    if !truthy(idx(&rec, "ok")?) {
                        if force_reason.is_none() {
                            force_reason = Some(holding_force::failure_text(&rec, "edge clamps")?);
                        }
                        continue;
                    }
                    record = Some(rec);
                }
            }
            let bodies_v: Vec<Value> = bodies
                .iter()
                .map(|body| {
                    obj(vec![
                        ("kind", s(body.kind)),
                        ("edge", s(body.edge)),
                        ("slot", json!(body.slot)),
                        ("box_mm", vfl(&[
                            py_round(x + body.local[0], 1),
                            py_round(x + body.local[1], 1),
                            py_round(y + body.local[2], 1),
                            py_round(y + body.local[3], 1),
                        ])),
                    ])
                })
                .collect();
            let mut result = obj(vec![
                ("status", s("placed")),
                ("holding", s("edge_clamps")),
                ("item_ids", Value::Array(as_list(get(edges, "item_ids")).to_vec())),
                ("rotation_deg", json!(rotation)),
                ("center_mm", vfl(&[py_round(x, 1), py_round(y, 1)])),
                ("stock_top_mm", vf(py_round(height, 1))),
                ("clampings", json!([])),
                ("edge_height_mm", edges["height"].clone()),
                ("edge_clamps", Value::Array(bodies_v)),
            ]);
            if let Some(r) = record.filter(|r| truthy(r)) {
                set(&mut result, "holding_force", r);
            }
            if to_make {
                set(&mut result, "needs", json!([
                    {"item": "edge clamp", "count": pieces, "action": "make"},
                    {"item": "fixed stop", "count": pieces, "action": "make"}
                ]));
            }
            return Ok(Held::Placed(result));
        }
    }
    Ok(Held::Reason(force_reason.unwrap_or_else(|| "No edge clamp and stop places on the T-slots keep clear of the cuts.".into())))
}

/// A plate or a clamp of ``_angle_bodies``.
#[derive(Clone, Debug)]
pub struct AngleBody {
    pub bx: Bx,
    pub top: f64,
    pub z: Option<[f64; 2]>,
}

// py: backend/app/services/milling_placement.py::_angle_bodies @ 0997496b447c
pub fn _angle_bodies(size: (f64, f64), height: f64, angles: &Value, side: i64) -> ScResult<(Vec<AngleBody>, Vec<AngleBody>)> {
    let (a, b) = size;
    let (length, face, base, wall) = (ff(angles, "length")?, ff(angles, "height")?, ff(angles, "base")?, ff(angles, "wall")?);
    let side = side as f64;
    let near = side * b / 2.0;
    let span = sorted_f(&[near, near + side * base], false);
    let starts = if length >= a - EPS { vec![-length / 2.0] } else { vec![-a / 2.0, a / 2.0 - length] };
    let plates = starts.iter().map(|x0| AngleBody { bx: [*x0, x0 + length, span[0], span[1]], top: face, z: None }).collect();
    let reach = sorted_f(&[-near - side * ANGLE_CLAMP_REACH, near + side * (wall + ANGLE_CLAMP_REACH)], false);
    let top = py_min2(face, height);
    let clamps = [(-a / 2.0, -1.0), (a / 2.0, 1.0)]
        .iter()
        .map(|(end, sign)| AngleBody {
            bx: [
                py_min2(*end, end + sign * ANGLE_CLAMP_FRAME) - if *sign > 0.0 { ANGLE_CLAMP_JAW } else { 0.0 },
                py_max2(*end, end + sign * ANGLE_CLAMP_FRAME) + if *sign < 0.0 { ANGLE_CLAMP_JAW } else { 0.0 },
                reach[0],
                reach[1],
            ],
            top,
            z: Some([top - ANGLE_CLAMP_HEIGHT, top]),
        })
        .collect();
    Ok((plates, clamps))
}

// py: backend/app/services/milling_placement.py::_angle_holding @ 65797d27ef66
pub fn _angle_holding(rotation: i64, size: (f64, f64), height: f64, layout: &Lay, angles: &Value, keep: &[Bx], regions: &[Value],
                      xlo: f64, xhi: f64, ylo: f64, yhi: f64, y_mid: f64, x_mid: f64, clearance: f64, density: f64, values: &Value,
                      force: Option<&Value>) -> ScResult<Held> {
    let (a, b) = size;
    let face = ff(angles, "height")?;
    if face < height / 2.0 - EPS {
        return Ok(Held::Reason(format!(
            "The angle plate face is {} mm high: it must reach half the {} mm workpiece (its centre of mass).",
            gv(&angles["height"])?,
            gf(height)
        )));
    }
    let min_height = ANGLE_CLAMP_HEIGHT / 2.0;
    if height <= min_height + EPS {
        return Ok(Held::Reason(format!(
            "The workpiece is {} mm high: too thin for angle plate clamps (more than {} mm needed).",
            gf(height),
            gf(min_height)
        )));
    }
    if face <= min_height + EPS {
        return Ok(Held::Reason(format!(
            "The angle plate face is {} mm high: too low for angle plate clamps (more than {} mm needed).",
            gv(&angles["height"])?,
            gf(min_height)
        )));
    }
    let length = ff(angles, "length")?;
    let plates_needed: i64 = if length >= a - EPS { 1 } else { 2 };
    if plates_needed > py_int_of(idx(angles, "count")?)? {
        return Ok(Held::Reason(format!(
            "The workpiece is {} mm long: it needs {plates_needed} angle plates of {} mm.",
            gf(a),
            gv(&angles["length"])?
        )));
    }
    let mass = density * a * b * height * 1e-6;
    let load = ff(angles, "load_kg")?;
    if mass > load * plates_needed as f64 + EPS {
        return Ok(Held::Reason(format!(
            "The workpiece is {} kg: the angle plates carry {} kg.",
            ff_spec(".0f", mass),
            gf(load * plates_needed as f64)
        )));
    }
    let mut cuts = vec![];
    for (bx, region) in keep.iter().zip(regions) {
        cuts.push((*bx, fg(region, "depth_mm", height)?));
    }
    let free = |bx: &Bx, top: f64| !cuts.iter().any(|(cut, depth)| _overlaps(bx, cut, clearance) && *depth > height - top - clearance);
    let room = ANGLE_CLAMP_FRAME + ANGLE_CLAMP_JAW;
    let (low, high) = (py_max2(xlo, a / 2.0 + room), py_min2(xhi, layout.length - a / 2.0 - room));
    let xs = if low <= high + EPS { vec![py_min2(py_max2(x_mid, low), high)] } else { vec![] };
    let mut placed_geom: Option<(i64, f64, f64, Vec<AngleBody>, Vec<AngleBody>, Vec<i64>)> = None;
    'sides: for side in [1i64, -1] {
        let (plates, clamps) = _angle_bodies(size, height, angles, side)?;
        if !plates.iter().chain(clamps.iter()).all(|body| free(&body.bx, body.top)) {
            continue;
        }
        for &x in &xs {
            for y in _positions(ylo, yhi, y_mid)? {
                let bases: Vec<[f64; 2]> = plates.iter().map(|body| [y + body.bx[2], y + body.bx[3]]).collect();
                if !bases.iter().all(|span| 0.0 <= span[0] && span[1] <= layout.width) {
                    continue;
                }
                let slots: Vec<Option<i64>> = bases
                    .iter()
                    .map(|span| {
                        layout
                            .slots
                            .iter()
                            .enumerate()
                            .find(|(_, slot)| span[0] + layout.slot_width / 2.0 <= **slot && **slot <= span[1] - layout.slot_width / 2.0)
                            .map(|(index, _)| index as i64 + 1)
                    })
                    .collect();
                if slots.iter().any(|s| s.is_none()) {
                    continue;
                }
                placed_geom = Some((side, x, y, plates.clone(), clamps.clone(), slots.into_iter().map(|s| s.unwrap()).collect()));
                break 'sides;
            }
        }
    }
    let Some((side, x, y, plates, clamps, slots)) = placed_geom else {
        return Ok(Held::Reason("No angle plate place keeps clear of the cuts with its base on a T-slot.".into()));
    };
    let clamp_height = py_min2(face, height) - min_height;
    let clamp_kn = ff(angles, "clamp_force_kn")?;
    let mut record: Option<Value> = None;
    match force {
        None => {
            let holding = mass * 9.81 * b / 2000.0 + 2.0 * clamp_kn * 1000.0 * clamp_height / 1000.0;
            let tipping = ff(values, "holding_safety_factor")? * ff(values, "holding_side_force_n")? * height / 1000.0;
            if tipping > holding + EPS {
                return Ok(Held::Reason(format!(
                    "The workpiece is {} mm high: a side force of {} N at its top tips it off the angle plate ({} N·m; the weight and the clamps hold {} N·m).",
                    gf(height),
                    gv(idx(values, "holding_side_force_n")?)?,
                    ff_spec(".0f", tipping),
                    ff_spec(".0f", holding)
                )));
            }
        }
        Some(force) => {
            let assumed: Vec<String> = if truthy(get(angles, "to_buy")) { vec!["angle plate clamp force".into()] } else { vec![] };
            let rec = holding_force::free_checks(force, size, height, values, density, Some(2.0 * clamp_kn * 1000.0 * clamp_height / 1000.0),
                                                 None, Some(b), &assumed)?;
            if !truthy(idx(&rec, "ok")?) {
                return Ok(Held::Reason(holding_force::failure_text(&rec, "angle plate")?));
            }
            record = Some(rec);
        }
    }
    let table = |bx: &Bx| vfl(&[py_round(x + bx[0], 1), py_round(x + bx[1], 1), py_round(y + bx[2], 1), py_round(y + bx[3], 1)]);
    let plates_v: Vec<Value> = plates
        .iter()
        .zip(&slots)
        .map(|(body, slot)| obj(vec![("box_mm", table(&body.bx)), ("height_mm", vf(body.top)), ("slot", json!(slot))]))
        .collect();
    let clamps_v: Vec<Value> = clamps
        .iter()
        .map(|body| {
            let z = body.z.unwrap();
            obj(vec![("box_mm", table(&body.bx)), ("z_mm", vfl(&[py_round(z[0], 1), py_round(z[1], 1)]))])
        })
        .collect();
    let mut result = obj(vec![
        ("status", s("placed")),
        ("holding", s("angle_plate")),
        ("item_ids", Value::Array(as_list(get(angles, "item_ids")).to_vec())),
        ("rotation_deg", json!(rotation)),
        ("center_mm", vfl(&[py_round(x, 1), py_round(y, 1)])),
        ("stock_top_mm", vf(py_round(height, 1))),
        ("clampings", json!([])),
        ("angle_side", s(if side > 0 { "back" } else { "front" })),
        ("angle_plates", Value::Array(plates_v)),
        ("angle_clamps", Value::Array(clamps_v)),
    ]);
    if let Some(r) = record.filter(|r| truthy(r)) {
        set(&mut result, "holding_force", r);
    }
    if truthy(get(angles, "to_buy")) {
        set(&mut result, "needs", json!([
            {"item": format!("angle plate {} × {} mm", gv(&angles["length"])?, gv(&angles["height"])?), "count": plates.len(), "action": "buy"},
            {"item": "clamp for the angle plate", "count": clamps.len(), "action": "buy"}
        ]));
    }
    Ok(Held::Placed(result))
}

pub const FACE_PART_AXES: [(&str, [&str; 3]); 3] = [("z", ["x", "y", "z"]), ("x", ["y", "z", "x"]), ("y", ["x", "z", "y"])];

fn face_axes(axis: &str) -> Option<[&'static str; 3]> {
    FACE_PART_AXES.iter().find(|(k, _)| *k == axis).map(|(_, v)| *v)
}

/// `str(face)[1:].lower()`.
fn face_axis(face: &str) -> String {
    face.chars().skip(1).collect::<String>().to_lowercase()
}

fn rank_of(item: &Value) -> ScResult<i64> {
    int_or(get(item, "rank"), 0)
}

// py: backend/app/services/milling_placement.py::part_state_box @ cdeab993669d
pub fn part_state_box(setup: &Value, setups: &[Value]) -> ScResult<Option<Value>> {
    let face = py_str(or(get(setup, "face"), &s("")));
    let axis = face_axis(&face);
    let e = empty();
    let workpiece = or(or(get(setup, "raw_workpiece_mm"), get(setup, "workpiece_mm")), &e);
    let Some(names) = face_axes(&axis) else { return Ok(None) };
    for key in ["length", "width", "height"] {
        if !(fg(workpiece, key, 0.0)? > 0.0) {
            return Ok(None);
        }
    }
    let mut size: HashMap<&str, f64> = HashMap::new();
    for (name, key) in names.iter().zip(["length", "width", "height"]) {
        size.insert(name, ff(workpiece, key)?);
    }
    let mut bx: IndexMap<String, f64> = IndexMap::new();
    for name in ["x", "y", "z"] {
        for end in ["min", "max"] {
            let half = size[name] / 2.0;
            bx.insert(format!("{name}_{end}"), if end == "max" { half } else { -size[name] / 2.0 });
        }
    }
    let raw = bx.clone();
    let rank = rank_of(setup)?;
    let mut earlier: Vec<(i64, &Value)> = vec![];
    for item in setups {
        if is_dict(item) {
            let r = rank_of(item)?;
            if r < rank {
                earlier.push((r, item));
            }
        }
    }
    earlier.sort_by_key(|(r, _)| *r);
    let mut reach: IndexMap<String, (f64, f64)> = IndexMap::new();
    let mut outline_boxes: HashMap<String, [f64; 4]> = HashMap::new();
    for (_, item) in earlier {
        let item_face = py_str(or(get(item, "face"), &s("")));
        let item_axis = face_axis(&item_face);
        let Some([_u_name, _v_name, depth_name]) = face_axes(&item_axis) else { continue };
        let top = item_face.starts_with('>');
        let faced = fg(item, "faced_mm", 0.0)?;
        if faced > EPS {
            let key = format!("{depth_name}_{}", if top { "max" } else { "min" });
            let old = bx[&key];
            bx.insert(key, if top { old - faced } else { old + faced });
        }
        for outline in as_list(get(item, "outlines")) {
            let points: Vec<&Value> = as_list(get(outline, "points")).iter().filter(|p| is_list(p) && as_list(p).len() >= 2).collect();
            let depth = fg(outline, "depth_mm", 0.0)?;
            if points.len() < 3 || depth <= EPS {
                continue;
            }
            let mut p0 = vec![];
            let mut p1 = vec![];
            for p in &points {
                p0.push(py_float(&as_list(p)[0])?);
                p1.push(py_float(&as_list(p)[1])?);
            }
            let bounds = [fmin(&p0).unwrap(), fmax(&p0).unwrap(), fmin(&p1).unwrap(), fmax(&p1).unwrap()];
            let next = match outline_boxes.get(&item_axis) {
                None => bounds,
                Some(known) => [py_max2(known[0], bounds[0]), py_min2(known[1], bounds[1]), py_max2(known[2], bounds[2]), py_min2(known[3], bounds[3])],
            };
            outline_boxes.insert(item_axis.clone(), next);
            let side = reach.entry(item_axis.clone()).or_insert((0.0, 0.0));
            if top {
                side.0 = py_max2(side.0, depth);
            } else {
                side.1 = py_max2(side.1, depth);
            }
        }
    }
    for (item_axis, (top, bottom)) in &reach {
        let [u_name, v_name, depth_name] = face_axes(item_axis).unwrap();
        let extent = raw[&format!("{depth_name}_max")] - raw[&format!("{depth_name}_min")];
        if top + bottom < extent - 0.01 {
            continue;
        }
        let [u0, u1, v0, v1] = outline_boxes[item_axis];
        let (kmin, kmax) = (format!("{u_name}_min"), format!("{u_name}_max"));
        let (a, b) = (py_max2(bx[&kmin], u0), py_min2(bx[&kmax], u1));
        bx.insert(kmin, a);
        bx.insert(kmax, b);
        let (kmin, kmax) = (format!("{v_name}_min"), format!("{v_name}_max"));
        let (a, b) = (py_max2(bx[&kmin], v0), py_min2(bx[&kmax], v1));
        bx.insert(kmin, a);
        bx.insert(kmax, b);
    }
    let mut out = JsonMap::new();
    for (key, value) in bx {
        out.insert(key, vf(py_round(value, 3)));
    }
    Ok(Some(Value::Object(out)))
}

// py: backend/app/services/milling_placement.py::_with_part_state @ 78c2266d2836
pub fn _with_part_state(setup: &mut Value, setups: &[Value]) -> ScResult<()> {
    let Some(state) = part_state_box(setup, setups)? else { return Ok(()) };
    let face = py_str(or(get(setup, "face"), &s("")));
    let [u_name, v_name, depth_name] = face_axes(&face_axis(&face)).ok_or_else(|| ScError::key_error(face_axis(&face)))?;
    let e = empty();
    let raw = or(or(get(setup, "raw_workpiece_mm"), get(setup, "workpiece_mm")), &e).clone();
    let mut sizes = vec![];
    for name in [u_name, v_name, depth_name] {
        sizes.push(py_round(ff(&state, &format!("{name}_max"))? - ff(&state, &format!("{name}_min"))?, 3));
    }
    set(setup, "part_state_box", state.clone());
    let mut same = true;
    for (a, key) in sizes.iter().zip(["length", "width", "height"]) {
        if !((a - ff(&raw, key)?).abs() < 0.01) {
            same = false;
            break;
        }
    }
    if same {
        return Ok(());
    }
    set(setup, "raw_workpiece_mm", raw.clone());
    set(setup, "workpiece_mm", obj(vec![("length", vf(sizes[0])), ("width", vf(sizes[1])), ("height", vf(sizes[2]))]));
    let up = face.starts_with('>');
    let top_key = format!("{depth_name}_{}", if up { "max" } else { "min" });
    let raw_height = ff(&raw, "height")?;
    let lowered = (ff(&state, &top_key)? - if up { raw_height / 2.0 } else { -raw_height / 2.0 }).abs();
    let height = sizes[2];
    let mut regions = vec![];
    for region in items_if_list(get(setup, "cut_regions")) {
        if is_dict(region) {
            let depth = py_round(py_max2(py_min2(fg(region, "depth_mm", height)? - lowered, height), 0.0), 3);
            if depth <= 0.01 {
                continue;
            }
            regions.push(merge(&[region, &obj(vec![("depth_mm", vf(depth))])]));
        } else {
            regions.push(region.clone());
        }
    }
    set(setup, "cut_regions", Value::Array(regions));
    Ok(())
}

// py: backend/app/services/milling_placement.py::with_bottom_holes @ 0ee8424fa9ae
pub fn with_bottom_holes(setups: &[Value]) -> ScResult<Vec<Value>> {
    let mut setups: Vec<Value> = setups.iter().filter(|setup| is_dict(setup)).cloned().collect();
    for i in 0..setups.len() {
        let setup = &setups[i];
        let opposite = lookup(&OPPOSITE_FACES, &py_str(get(setup, "face"))).map(s).unwrap_or(Value::Null);
        let rank = rank_of(setup)?;
        let mut holes = vec![];
        for earlier in &setups {
            if !py_eq(get(earlier, "face"), &opposite) || rank_of(earlier)? >= rank {
                continue;
            }
            for region in as_list(get(earlier, "cut_regions")) {
                let bx: Vec<Value> = as_list(get(region, "box")).to_vec();
                if truthy(get(region, "divisible")) || bx.len() != 4 {
                    continue;
                }
                let b = floats(&Value::Array(bx.clone()))?;
                let (width, length) = (b[1] - b[0], b[3] - b[2]);
                if (width - length).abs() < 0.5 && width >= SUBPLATE_DOWEL_MM - EPS && fg(region, "depth_mm", 0.0)? >= SUBPLATE_ENGAGEMENT_MM - EPS {
                    holes.push(obj(vec![
                        ("box", Value::Array(bx)),
                        ("diameter", vf(py_round(width, 3))),
                        ("depth_mm", get(region, "depth_mm").clone()),
                    ]));
                }
            }
        }
        set(&mut setups[i], "bottom_holes", Value::Array(holes));
        let snapshot = setups.clone();
        _with_part_state(&mut setups[i], &snapshot)?;
        let setup = &setups[i];
        let face = get(setup, "face").clone();
        let mut grip = vec![];
        for earlier in &setups {
            let ef = get(earlier, "face");
            if !(py_eq(ef, &face) || py_eq(ef, &opposite)) || rank_of(earlier)? >= rank_of(setup)? {
                continue;
            }
            for outline in items_if_list(get(earlier, "outlines")) {
                if !is_dict(outline) {
                    continue;
                }
                let points: Vec<Value> =
                    as_list(get(outline, "points")).iter().map(|p| Value::Array(as_list(p).iter().take(2).cloned().collect())).collect();
                grip.push(obj(vec![
                    ("points", Value::Array(points)),
                    ("depth_mm", get(outline, "depth_mm").clone()),
                    ("from", s(if py_eq(ef, &opposite) { "opposite" } else { "same" })),
                ]));
            }
        }
        set(&mut setups[i], "grip_outlines", Value::Array(grip));
    }
    Ok(setups)
}

// py: backend/app/services/milling_placement.py::_subplate_holding @ 9e6632cbb149
pub fn _subplate_holding(setup: &Value, rotation: i64, size: (f64, f64), height: f64, layout: &Lay, regions: &[Value], xlo: f64,
                         xhi: f64, ylo: f64, yhi: f64, y_mid: f64, x_mid: f64, density: f64, values: &Value,
                         force: Option<&Value>) -> ScResult<Held> {
    let (a, b) = size;
    let mut centres: Vec<(f64, f64, f64)> = vec![];
    for hole in as_list(get(setup, "bottom_holes")) {
        let bx = _rotate(bx_of(idx(hole, "box")?)?, rotation)?;
        centres.push(((bx[0] + bx[1]) / 2.0, (bx[2] + bx[3]) / 2.0, ff(hole, "diameter")?));
    }
    if centres.len() < 2 {
        return Ok(Held::Reason("No two holes of an earlier setup open on the face on the table for dowel pins in a sub-plate.".into()));
    }
    let mut best: Option<(f64, (f64, f64, f64), (f64, f64, f64))> = None;
    for (index, one) in centres.iter().enumerate() {
        for two in &centres[index + 1..] {
            let d = py_hypot(one.0 - two.0, one.1 - two.1);
            if best.map(|(bd, _, _)| d > bd).unwrap_or(true) {
                best = Some((d, *one, *two));
            }
        }
    }
    let (_, first, second) = best.unwrap();
    if py_hypot(first.0 - second.0, first.1 - second.1) < py_max2(50.0, 0.3 * py_max2(a, b)) - EPS {
        return Ok(Held::Reason("The holes for the dowel pins are too near together to hold the workpiece in place.".into()));
    }
    let (spoil, thickness, margin) = (SUBPLATE_SPOIL, SUBPLATE_THICKNESS, SUBPLATE_MARGIN);
    for region in regions {
        if fg(region, "depth_mm", 0.0)? > height + spoil + EPS {
            return Ok(Held::Reason(format!("A cut goes more than {} mm into the sub-plate.", gf(spoil))));
        }
    }
    let (low, high) = (py_max2(xlo, a / 2.0 + margin), py_min2(xhi, layout.length - a / 2.0 - margin));
    if low > high + EPS {
        return Ok(Held::Reason("The sub-plate with its margin is not on the table where the spindle reaches the cuts.".into()));
    }
    let x = py_min2(py_max2(x_mid, low), high);
    let mut placed_y: Option<(f64, Vec<f64>)> = None;
    for y in _positions(py_max2(ylo, b / 2.0 + margin), py_min2(yhi, layout.width - b / 2.0 - margin), y_mid)? {
        let under: Vec<f64> = layout.slots.iter().copied().filter(|slot| y - b / 2.0 - margin < *slot && *slot < y + b / 2.0 + margin).collect();
        if under.len() >= 2 {
            placed_y = Some((y, under));
            break;
        }
    }
    let Some((y, under)) = placed_y else {
        return Ok(Held::Reason("The sub-plate is not on two T-slots on the table.".into()));
    };
    let mass = density * a * b * height * 1e-6;
    let lift_force = match force {
        Some(f) if truthy(f) => ff(f, "lift_n")?,
        _ => ff(values, "holding_lift_force_n")?,
    };
    let lift = ff(values, "holding_safety_factor")? * lift_force;
    if lift > mass * 9.81 + EPS {
        let program = matches!(force, Some(f) if truthy(f) && py_eq(get(f, "source"), &s("program")));
        return Ok(Held::Reason(format!(
            "The workpiece is {} kg: its weight does not hold the upward pull of the cut on dowel pins ({} N with the safety factor{}).",
            ff_spec(".0f", mass),
            gf(lift),
            if program { ", the cutting force of the setup" } else { "" }
        )));
    }
    let mut record: Option<Value> = None;
    match force {
        None => {
            if let Some(reason) = tipping_reason(size, height, density, 0.0, values)? {
                return Ok(Held::Reason(reason));
            }
        }
        Some(force) => {
            let rec = holding_force::free_checks(force, size, height, values, density, None, Some(0.0), None, &[])?;
            if !truthy(idx(&rec, "ok")?) {
                return Ok(Held::Reason(holding_force::failure_text(&rec, "sub-plate")?));
            }
            record = Some(rec);
        }
    }
    let dowel = py_min2(first.2, second.2);
    let mut slots = vec![];
    for slot in &under {
        slots.push(json!(index_of(&layout.slots, *slot)? + 1));
    }
    let mut result = obj(vec![
        ("status", s("placed")),
        ("holding", s("sub_plate")),
        ("item_ids", json!([])),
        ("rotation_deg", json!(rotation)),
        ("center_mm", vfl(&[py_round(x, 1), py_round(y, 1)])),
        ("stock_top_mm", vf(py_round(height + thickness, 1))),
        ("clampings", json!([])),
        ("sub_plate", obj(vec![
            ("box_mm", vfl(&[
                py_round(x - a / 2.0 - margin, 1),
                py_round(x + a / 2.0 + margin, 1),
                py_round(y - b / 2.0 - margin, 1),
                py_round(y + b / 2.0 + margin, 1),
            ])),
            ("thickness_mm", vf(thickness)),
            ("spoil_mm", vf(spoil)),
            ("slots", Value::Array(slots)),
        ])),
        ("dowels", Value::Array(
            [first, second]
                .iter()
                .map(|point| obj(vec![("center_mm", vfl(&[py_round(x + point.0, 1), py_round(y + point.1, 1)])), ("diameter_mm", vf(point.2))]))
                .collect(),
        )),
    ]);
    if let Some(r) = record.filter(|r| truthy(r)) {
        set(&mut result, "holding_force", r);
    }
    set(&mut result, "needs", json!([
        {"item": format!("sub-plate {} × {} × {} mm with 2 dowel holes", gf(a + 2.0 * margin), gf(b + 2.0 * margin), gf(thickness)),
         "count": 1, "action": "make"},
        {"item": format!("dowel pin Ø{} mm", gf(dowel)), "count": 2, "action": "buy"}
    ]));
    Ok(Held::Placed(result))
}

// py: backend/app/services/milling_placement.py::_soft_jaw_holding @ 42aeec63ef63
/// ``setup``, ``jaw_tools``: Null is None; ``density``: None is ``DEFAULT_DENSITY_G_CM3``.
pub fn _soft_jaw_holding(size: (f64, f64), height: f64, layout: &Lay, vises: &[Value], boxes: &[Bx], regions: &[Value], ylo: f64,
                         yhi: f64, y_mid: f64, x: f64, rotation: i64, values: &Value, setup: &Value, jaw_tools: &Value,
                         force: Option<&Value>, density: Option<f64>, modulus: Option<f64>) -> ScResult<Held> {
    let density = density.unwrap_or(DEFAULT_DENSITY_G_CM3);
    if vises.is_empty() {
        return Ok(Held::Reason("We have no vise for soft jaws.".into()));
    }
    let mut depths = vec![];
    for region in regions {
        depths.push(fg(region, "depth_mm", height)?);
    }
    let e = empty();
    let raw_stock_setup1 = is_setup1_raw_stock(or(setup, &e));
    let mut outline_items: Vec<Value> = if raw_stock_setup1 {
        vec![]
    } else {
        as_list(get(or(setup, &e), "grip_outlines")).to_vec()
    };
    if truthy(get(or(setup, &e), "workpiece_outline")) && !raw_stock_setup1 {
        outline_items.push(obj(vec![
            ("points", get(or(setup, &e), "workpiece_outline").clone()),
            ("depth_mm", vf(height)),
            ("from", s("same")),
        ]));
    }
    let grip_outlines_val = Value::Array(outline_items);
    let grip_outlines = &grip_outlines_val;
    let mut reasons: Vec<String> = vec![];
    for vise in vises {
        if size.1 > ff(vise, "opening")? + EPS {
            reasons.push(format!("The workpiece is {} mm wide: the vise opens {} mm.", gf(size.1), gv(&vise["opening"])?));
            continue;
        }
        if let Some(cantilever_why) = vise_cantilever_reason(size.0, ff(vise, "jaw_width")?) {
            reasons.push(cantilever_why);
            continue;
        }
        let jaw = fg(vise, "jaw_height", VISE_JAW_HEIGHT_MM)?;
        let floor = SOFT_JAW_FLOOR;
        let jaw_width = ff(vise, "jaw_width")?;
        let lowered = merge(&[vise, &obj(vec![("jaw_height", vf(jaw - floor))])]);
        let (_, reason, _record) = _vise_grip(&lowered, size, height, boxes, &depths, values, force, Some(density), modulus, None, true)?;
        if let Some(reason) = reason.filter(|r| !r.is_empty()) {
            if _record.is_some() {
                let at_jaws = at_jaws_of(boxes, &depths, jaw_width / 2.0, size.1 / 2.0);
                let gap = if !at_jaws.is_empty() { fget(values, "jaw_clearance_mm", 0.0)? } else { 0.0 };
                let deepest = py_round(py_min2(jaw - floor, height - fmax(&at_jaws).unwrap_or(0.0) - gap), 1);
                let mut off = [0.0, 0.0];
                if !jaw_tools.is_null() {
                    let own = _turned_size(size, rotation)?;
                    let section = grip_section_call(own, grip_outlines, deepest, height, rotation)?;
                    let (plan, _) = pocket_plan_call(&section, deepest, jaw_width, jaw, SOFT_JAW_THICKNESS, floor, jaw_tools)?;
                    if py_eq(idx(&plan, "status")?, &s("refused")) {
                        reasons.push(py_str(idx(&plan, "reason")?));
                        continue;
                    }
                    if truthy(get(&plan, "offset_mm")) {
                        let o = floats(&plan["offset_mm"])?;
                        off = [o[0], o[1]];
                    }
                }
                let mut fits = false;
                for &slot in &layout.slots {
                    if ylo - EPS <= slot - off[1] && slot - off[1] <= yhi + EPS && _vise_on_table(vise, x + off[0], slot, layout)? {
                        fits = true;
                        break;
                    }
                }
                if !fits {
                    reasons.push("The vise body does not fit on the table on a T-slot line where the spindle reaches the cuts.".into());
                    continue;
                }
            }
            reasons.push(reason.replace("vise jaws", "soft jaws"));
            continue;
        }
        let at_jaws = at_jaws_of(boxes, &depths, jaw_width / 2.0, size.1 / 2.0);
        let gap = if !at_jaws.is_empty() { fget(values, "jaw_clearance_mm", 0.0)? } else { 0.0 };
        let deepest = py_round(py_min2(jaw - floor, height - fmax(&at_jaws).unwrap_or(0.0) - gap), 1);
        let contact = (py_min2(size.0, jaw_width), size.1);
        let (pocket, record) = match force {
            None => {
                let p = or_f(least_vise_grip(contact, height, fg(vise, "clamp_force_n", VISE_CLAMP_FORCE_N)?, values, deepest)?, deepest);
                (p, None)
            }
            Some(force) => {
                let p = or_f(least_force_grip(vise, force, size, height, values, deepest, density, modulus, true)?, deepest);
                let r = vise_force_checks(vise, force, size, height, p, values, density, modulus, None, true)?;
                (p, Some(r))
            }
        };
        let thickness = SOFT_JAW_THICKNESS;
        let own = _turned_size(size, rotation)?;
        let section = grip_section_call(own, grip_outlines, pocket, height, rotation)?;
        let (plan, toolpath) = pocket_plan_call(&section, pocket, jaw_width, jaw, thickness, floor, jaw_tools)?;
        if py_eq(idx(&plan, "status")?, &s("refused")) {
            reasons.push(py_str(idx(&plan, "reason")?));
            continue;
        }
        let off = if truthy(get(&plan, "offset_mm")) { floats(&plan["offset_mm"])? } else { vec![0.0, 0.0] };
        let pocket_size: Value = if truthy(get(&plan, "pocket_size_mm")) {
            plan["pocket_size_mm"].clone()
        } else {
            vfl(&[py_round(size.0, 1), py_round(size.1, 1)])
        };
        let in_reach: Vec<f64> = layout.slots.iter().copied().filter(|s| ylo - EPS <= s - off[1] && s - off[1] <= yhi + EPS).collect();
        for y in sorted_near(&in_reach, off[1] + y_mid).into_iter() {
            if !_vise_on_table(vise, x + off[0], y, layout)? {
                continue;
            }
            let blank = [jaw_width, jaw, thickness];
            let kg = py_round(2.0 * blank[0] * blank[1] * blank[2] * SOFT_JAW_DENSITY_G_CM3 * 1e-6, 3);
            let mut assumed = strs(get(vise, "assumed"));
            if !truthy(get(vise, "jaw_height")) {
                assumed.push("vise jaw height".into());
            }
            assumed.push("soft jaw blank thickness".into());
            assumed.extend(strs(get(&plan, "assumed")));
            let top = if truthy(get(vise, "height")) { Some(ff(vise, "height")? - pocket + height) } else { None };
            let planned = py_eq(get(&plan, "status"), &s("planned"));
            let ps = as_list(&pocket_size);
            let mut first_need = obj(vec![
                ("item", s(&format!(
                    "soft jaw pair {} × {} × {} mm, aluminium, pocket {} × {} × {} mm",
                    gf(blank[0]),
                    gf(blank[1]),
                    gf(blank[2]),
                    gv(at(&pocket_size, 0)?)?,
                    gv(at(&pocket_size, 1)?)?,
                    gf(pocket)
                ))),
                ("count", json!(1)),
                ("action", s("make")),
                ("blank_kg", vf(kg)),
                ("material_family", s("aluminum")),
            ]);
            let _ = ps;
            if planned {
                set(&mut first_need, "in_release", json!(true));
            }
            let mut needs = vec![first_need];
            let tool = if truthy(get(&plan, "tool")) { plan["tool"].clone() } else { empty() };
            if planned && py_eq(get(&tool, "source"), &s("catalogue")) {
                let mut item = format!("end mill Ø{} mm for the soft jaw pocket", gv(idx(&tool, "diameter_mm")?)?);
                if truthy(get(&tool, "name")) {
                    item.push_str(&format!(" ({})", py_str(&tool["name"])));
                }
                let mut need = obj(vec![("item", s(&item)), ("count", json!(1)), ("action", s("buy"))]);
                if truthy(get(&tool, "catalogue_id")) {
                    set(&mut need, "catalogue_id", tool["catalogue_id"].clone());
                }
                needs.push(need);
            }
            let mut result = obj(vec![
                ("status", s("placed")),
                ("holding", s("soft_jaws")),
                ("item_ids", json!([get(vise, "id").clone()])),
                ("rotation_deg", json!(rotation)),
                ("center_mm", vfl(&[py_round(x, 1), py_round(y - off[1], 1)])),
                ("slot", json!(index_of(&layout.slots, y)? + 1)),
                ("clampings", json!([])),
                ("stock_top_mm", opt_v(top.map(|t| py_round(t, 1)))),
                ("soft_jaws", obj(vec![
                    ("pocket_mm", pocket_size.clone()),
                    ("pocket_depth_mm", vf(pocket)),
                    ("blank_mm", vfl(&blank)),
                    ("count", json!(2)),
                    ("material", s(SOFT_JAW_MATERIAL)),
                    ("blank_kg", vf(kg)),
                    ("pocket", plan.clone()),
                ])),
            ]);
            if truthy(&toolpath) {
                set(&mut result, "jaw_toolpath", toolpath.clone());
            }
            result = merge(&[&result, &_vise_station(vise, record.as_ref())?]);
            set(&mut result, "needs", Value::Array(needs));
            set(&mut result, "assumed", vstrs(&assumed));
            return Ok(Held::Placed(result));
        }
        reasons.push("The vise body does not fit on the table on a T-slot line where the spindle reaches the cuts.".into());
    }
    Ok(Held::Reason(fromkeys(reasons).join(" ")))
}

// py: backend/app/services/milling_placement.py::release_rule_reason @ 77d3880d76f1
pub fn release_rule_reason(placement: &Value) -> Option<String> {
    if !truthy(placement) || !py_eq(get(placement, "status"), &s("placed")) {
        return None;
    }
    if py_eq(get(placement, "holding"), &s("soft_jaws")) {
        let e = empty();
        let pocket = or(get(or(get(placement, "soft_jaws"), &e), "pocket"), &e);
        if py_eq(get(pocket, "status"), &s("planned")) {
            return None;
        }
        return Some(if truthy(get(pocket, "reason")) {
            py_str(&pocket["reason"])
        } else {
            lookup(&NO_RELEASE_RULE, "soft_jaws").unwrap().to_string()
        });
    }
    lookup(&NO_RELEASE_RULE, &py_str(get(placement, "holding"))).map(|r| r.to_string())
}

// py: backend/app/services/milling_placement.py::_unsized_strap_kit @ 004879df53d7
pub fn _unsized_strap_kit(items: &[Value]) -> ScResult<bool> {
    let e = empty();
    for item in items {
        let specs = or(get(item, "specs"), &e);
        let status = get(item, "status");
        let ok_status = status.is_null() || py_eq(status, &s("available")) || py_eq(status, &s("in_use"));
        let clamp_type = py_str(or(get(specs, "clamp_type"), &s("")));
        if !py_eq(get(item, "category"), &s("clamp")) || !ok_status || fo(get(item, "quantity"), 0.0)? <= 0.0
            || clamp_type == "Edge clamp" || clamp_type == "Fixed stop" {
            continue;
        }
        if strap_sizes_of(specs)?.is_empty() {
            return Ok(true);
        }
    }
    Ok(false)
}

fn station_values_call(values: &Value) -> ScResult<Option<Value>> {
    Ok(crate::vise_calibration::station_values(values))
}

fn stop_offset_mm_call(values: &Value) -> ScResult<Value> {
    Ok(crate::vise_calibration::stop_offset_mm(values).map_or(Value::Null, |mm| json!(mm)))
}

fn min_jaw_contact_share_call(values: &Value) -> ScResult<Value> {
    Ok(crate::vise_calibration::min_jaw_contact_share(values).map_or(Value::Null, |share| json!(share)))
}

// py: backend/app/services/milling_placement.py::placement_inputs @ 3254fec3c711
/// ``rates``: Null is None. ``cutters``: the planning cutters (`planning_milling_cutters`, an `OwnedCutters` with its
/// context), or None.
pub fn placement_inputs(values: &Value, items: &[Value], rates: &Value, cutters: Option<crate::milling_hole_methods::CutterList<'_>>) -> ScResult<Option<Value>> {
    let Some(layout) = table_layout(values)? else { return Ok(None) };
    let mut kit = holding_kit(items, Some(ff(&layout, "slot_width")?))?;
    let station = if is_dict(values) { get(values, "vise_station") } else { &NONE };
    let side = if is_dict(station) { lower(or(get(station, "fixed_jaw_side"), &s(""))) } else { String::new() };
    if side == "back" || side == "front" {
        let vises: Vec<Value> = as_list(&kit["vises"])
            .iter()
            .map(|vise| if truthy(get(vise, "fixed_jaw")) { vise.clone() } else { merge(&[vise, &obj(vec![("fixed_jaw", s(&side))])]) })
            .collect();
        set(&mut kit, "vises", Value::Array(vises));
    }
    if let Some(vise_station) = station_values_call(values)? {
        let mut pairs = vec![];
        for key in ["vise_item_id", "slot", "x_mm", "fixed_jaw_side", "stop_side", "stop_height_mm", "work_offset", "grip_band_mm", "station_key"] {
            pairs.push((key, idx(&vise_station, key)?.clone()));
        }
        pairs.push(("assumed", Value::Array(as_list(get(&vise_station, "assumed")).to_vec())));
        pairs.push(("stop_offset_mm", stop_offset_mm_call(values)?));
        pairs.push(("min_jaw_contact_share", min_jaw_contact_share_call(values)?));
        set(&mut kit, "station", obj(pairs));
    }
    let mut assumed: Vec<String> = strs(get(&layout, "assumed"));
    let straps = get(&kit, "straps").clone();
    if !truthy(&straps) && (!truthy(get(&kit, "vises")) || _unsized_strap_kit(items)?) {
        let default = merge(&[&*STRAP_DEFAULTS, &obj(vec![
            ("item_ids", json!([])),
            ("hardware", HARDWARE_DEFAULTS.clone()),
            ("hardware_assumed", json!([])),
        ])]);
        set(&mut kit, "straps", default);
        assumed.push("strap clamp kit".into());
    } else if truthy(&straps) && !truthy(get(&straps, "capacity")) {
        set(&mut kit, "straps", merge(&[&straps, &obj(vec![("capacity", STRAP_DEFAULTS["capacity"].clone())])]));
        assumed.push("clamp height capacity".into());
    }
    Ok(Some(obj(vec![
        ("layout", layout),
        ("kit", kit),
        ("values", placement_values(rates)?),
        ("assumed", vstrs(&assumed)),
        ("jaw_tools", jaw_tools_call(cutters, rates, values)?),
    ])))
}

// py: backend/app/services/milling_placement.py::assumed_values @ cd125d5cd3b9
pub fn assumed_values(inputs: &Value, placements: &[Value]) -> Vec<String> {
    let e = empty();
    let inputs = or(inputs, &e);
    let mut names = strs(get(inputs, "assumed"));
    names.extend(strs(get(or(get(inputs, "layout"), &e), "assumed")));
    for vise in as_list(get(or(get(inputs, "kit"), &e), "vises")) {
        names.extend(strs(get(vise, "assumed")));
    }
    for item in placements {
        names.extend(strs(get(item, "assumed")));
    }
    fromkeys(names)
}

/// `int(key)` of a dict key text (Python ``int`` of a str: spaces round it are allowed).
fn int_key(key: &str) -> Option<i64> {
    key.trim().replace('_', "").parse::<i64>().ok()
}

// py: backend/app/services/milling_placement.py::forces_by_rank @ 2a7990bbe224
pub fn forces_by_rank(forces: &Value) -> IndexMap<i64, Value> {
    let mut found: IndexMap<i64, Value> = IndexMap::new();
    if let Some(m) = as_dict(forces) {
        for (key, value) in m {
            let Some(rank) = int_key(key) else { continue };
            if is_dict(value) && _number(get(value, "side_n")).is_some() {
                found.insert(rank, value.clone());
            }
        }
    }
    found
}

/// A rank map as a dict value (the ranks as keys).
pub fn rank_map_value(forces: &IndexMap<i64, Value>) -> Value {
    let mut m = JsonMap::new();
    for (rank, value) in forces {
        m.insert(rank.to_string(), value.clone());
    }
    Value::Object(m)
}

// py: backend/app/services/milling_placement.py::_rank @ 4445628a575e
// py-suspect-ok: py_int_of is int(); a JSON value gives only a TypeError or a ValueError
pub fn _rank(value: &Value) -> Option<i64> {
    py_int_of(value).ok()
}

// py: backend/app/services/milling_placement.py::setup_placements @ 79a7b9c4ee31
/// ``forces``, ``datum``: Null is None; ``fallback``: None is True.
pub fn setup_placements(setups: &[Value], inputs: &Value, forces: &Value, fallback: Option<bool>, datum: &Value) -> ScResult<Vec<Value>> {
    let forces = forces_by_rank(forces);
    let mut entries = vec![];
    let mut earlier: Vec<Value> = vec![];
    let e = empty();
    for (index, setup) in with_bottom_holes(setups)?.iter().enumerate() {
        let number = index as i64 + 1;
        let rank = get(setup, "rank").clone();
        let turn_check = if truthy(datum) {
            crate::milling_datum_plan::station_turn_check(datum, setup, earlier.clone(), number)?
        } else {
            None
        };
        earlier.push(rank.clone());
        let Some(framed) = in_setup_frame(setup)? else { continue };
        let face = get(setup, "face");
        let mut pairs = vec![
            ("rank", rank.clone()),
            ("face", face.clone()),
            ("tool_axis", lookup(&FACE_TOOL_AXES, &py_str(face)).map(s).unwrap_or(Value::Null)),
        ];
        if truthy(get(setup, "part_state_box")) {
            pairs.push(("part_state_box", setup["part_state_box"].clone()));
        }
        let wp = or(get(&framed, "workpiece_mm"), &e);
        let mut part_size = vec![];
        for key in ["length", "width", "height"] {
            part_size.push(py_round(fg(wp, key, 0.0)?, 3));
        }
        pairs.push(("part_size_mm", vfl(&part_size)));
        pairs.push(("_setup", framed.clone()));
        let force = _rank(&rank).and_then(|r| forces.get(&r));
        let check_ref: Option<&dyn Fn(&Value) -> ScResult<Option<String>>> = turn_check.as_ref().map(|b| b.as_ref() as &dyn Fn(&Value) -> ScResult<Option<String>>);
        let placed = place_setup(&framed, idx(inputs, "layout")?, idx(inputs, "kit")?, idx(inputs, "values")?, get(inputs, "jaw_tools"), force,
                                 fallback, check_ref)?;
        let entry = merge(&[&obj(pairs), &placed]);
        entries.push(entry);
    }
    Ok(entries)
}

pub const LIMIT_MARGIN: f64 = 0.98;

// py: backend/app/services/milling_placement.py::_needs_custom_holding @ 35d39c40fbeb
pub fn _needs_custom_holding(entry: &Value) -> bool {
    py_eq(get(entry, "status"), &s("placed")) && truthy(get(entry, "needs"))
}

// py: backend/app/services/milling_placement.py::_place_at_force @ 26063fbc8218
pub fn _place_at_force(setup: &Value, inputs: &Value, force: &Value, side_n: f64) -> ScResult<Value> {
    let full = ff(force, "side_n")?;
    let lift = if full > EPS { py_round(fg(force, "lift_n", 0.0)? * side_n / full, 1) } else { 0.0 };
    let scaled = merge(&[force, &obj(vec![("side_n", vf(side_n)), ("lift_n", vf(lift))])]);
    place_setup(setup, idx(inputs, "layout")?, idx(inputs, "kit")?, idx(inputs, "values")?, get(inputs, "jaw_tools"), Some(&scaled),
                Some(false), None)
}

// py: backend/app/services/milling_placement.py::holding_force_limits @ 6a269757d58d
pub fn holding_force_limits(setups: &[Value], inputs: Option<&Value>, forces: &Value) -> ScResult<IndexMap<i64, f64>> {
    let forces = forces_by_rank(forces);
    let Some(inputs) = inputs else { return Ok(IndexMap::new()) };
    if forces.is_empty() {
        return Ok(IndexMap::new());
    }
    let mut limits: IndexMap<i64, f64> = IndexMap::new();
    for entry in setup_placements(setups, inputs, &rank_map_value(&forces), Some(false), &NONE)? {
        let rank = _rank(get(&entry, "rank"));
        let force = rank.and_then(|r| forces.get(&r));
        let least = match force {
            Some(f) => fg(f, "min_side_n", 0.0)?,
            None => 0.0,
        };
        let needs_custom = _needs_custom_holding(&entry);
        let Some(force) = force.filter(|f| truthy(f)) else { continue };
        if (!py_eq(get(&entry, "status"), &s("no_placement")) && !needs_custom) || py_eq(get(force, "source"), &s("assumed")) {
            continue;
        }
        let rank = rank.unwrap();
        let side_n = ff(force, "side_n")?;
        if least == 0.0 || least >= side_n - EPS {
            continue;
        }
        let setup = idx(&entry, "_setup")?;
        let placed = _place_at_force(setup, inputs, force, least)?;
        if !py_eq(get(&placed, "status"), &s("placed")) || (needs_custom && truthy(get(&placed, "needs"))) {
            continue;
        }
        let e = empty();
        let allowed = fg(or(get(&placed, "holding_force"), &e), "allowed_side_n", least)?;
        let mut limit = py_round(py_max2(least, py_min2(allowed * LIMIT_MARGIN, side_n)), 1);
        if limit >= side_n - EPS {
            continue;
        }
        let _ok = |result: &Value| py_eq(get(result, "status"), &s("placed")) && (!needs_custom || !truthy(get(result, "needs")));
        if !_ok(&_place_at_force(setup, inputs, force, limit)?) {
            let (mut lo, mut hi) = (least, limit);
            for _ in 0..10 {
                let mid = py_round((lo + hi) / 2.0, 1);
                if mid <= lo + EPS || mid >= hi - EPS {
                    break;
                }
                if _ok(&_place_at_force(setup, inputs, force, mid)?) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            limit = py_round(lo, 1);
            if limit >= side_n - EPS {
                continue;
            }
        }
        limits.insert(rank, limit);
    }
    Ok(limits)
}

pub const HELD_ROUNDS: usize = 3;

// py: backend/app/services/milling_placement.py::held_program @ 3f1c659af022
/// ``make(None)`` builds the program at its own feeds, ``make(Some(limits))`` with the force limits; ``setups_of``: None
/// is ``program["setups"]``.
pub fn held_program(make: &dyn Fn(Option<&IndexMap<i64, f64>>) -> ScResult<Value>, inputs: Option<&Value>,
                    setups_of: Option<&dyn Fn(&Value) -> ScResult<Value>>) -> ScResult<Value> {
    let defer_final = inputs.is_some();
    crate::milling_program::with_program_round_cache(defer_final, || {
        let mut program = make(None)?;
        let mut winning_finalizer = crate::milling_program::take_pending_finalizer();
        if inputs.is_none() || !is_dict(&program) || !truthy(get(&program, "holding_forces")) {
            if let Some(finalize) = winning_finalizer {
                finalize(&mut program)?;
            }
            return Ok(program);
        }
        let default_of = |found: &Value| -> ScResult<Value> { Ok(get(found, "setups").clone()) };
        let setups_of: &dyn Fn(&Value) -> ScResult<Value> = match setups_of {
            Some(f) => f,
            None => &default_of,
        };
        let mut limits = holding_force_limits(as_list(&setups_of(&program)?), inputs, get(&program, "holding_forces"))?;
        if limits.is_empty() {
            if let Some(finalize) = winning_finalizer {
                finalize(&mut program)?;
            }
            return Ok(program);
        }
        let mut held = program;
        for _ in 0..HELD_ROUNDS {
            let lighter = make(Some(&limits))?;
            let round_finalizer = crate::milling_program::take_pending_finalizer();
            if !is_dict(&lighter) || py_eq(get(&lighter, "status"), &s("failed")) {
                break;
            }
            held = lighter;
            winning_finalizer = round_finalizer;
            let more = holding_force_limits(as_list(&setups_of(&held)?), inputs, get(&held, "holding_forces"))?;
            let lower: Vec<(i64, f64)> =
                more.iter().filter(|(rank, value)| **value < limits.get(*rank).copied().unwrap_or(f64::INFINITY) - EPS).map(|(r, v)| (*r, *v)).collect();
            if lower.is_empty() {
                break;
            }
            for (rank, value) in lower {
                limits.insert(rank, value);
            }
        }
        if let Some(finalize) = winning_finalizer {
            finalize(&mut held)?;
        }
        Ok(held)
    })
}

// py: backend/app/services/milling_placement.py::place_setups @ 238b3d8f8bcc
/// ``rates``, ``forces``, ``datum``: Null is None. ``cutters``: the planning cutters (an `OwnedCutters` with its
/// context), or None.
pub fn place_setups(setups: &[Value], values: &Value, items: &[Value], rates: &Value, cutters: Option<crate::milling_hole_methods::CutterList<'_>>, forces: &Value,
                    datum: &Value) -> ScResult<Option<Vec<Value>>> {
    let Some(found) = placement_inputs(values, items, rates, cutters)? else { return Ok(None) };
    let mut entries = setup_placements(setups, &found, forces, None, datum)?;
    if truthy(forces) && entries.iter().any(|entry| py_eq(get(entry, "status"), &s("no_placement")) || truthy(get(entry, "needs"))) {
        let limits = holding_force_limits(setups, Some(&found), forces)?;
        if !limits.is_empty() {
            let mut program = forces_by_rank(forces);
            let mut lighter: IndexMap<i64, Value> = IndexMap::new();
            for (rank, force) in &program {
                if let Some(limit) = limits.get(rank) {
                    let side = ff(force, "side_n")?;
                    lighter.insert(*rank, merge(&[force, &obj(vec![
                        ("side_n", vf(*limit)),
                        ("lift_n", vf(py_round(fg(force, "lift_n", 0.0)? * limit / side, 1))),
                        ("limited_from_n", vf(side)),
                    ])]));
                }
            }
            for (rank, force) in lighter {
                program.insert(rank, force);
            }
            entries = setup_placements(setups, &found, &rank_map_value(&program), None, datum)?;
        }
    }
    Ok(Some(
        entries
            .into_iter()
            .map(|mut entry| {
                pop(&mut entry, "_setup");
                pop(&mut entry, "jaw_toolpath");
                entry
            })
            .collect(),
    ))
}

pub const FACE_TOOL_AXES: [(&str, &str); 6] = [(">Z", "+Z"), ("<Z", "-Z"), (">X", "+X"), ("<X", "-X"), (">Y", "+Y"), ("<Y", "-Y")];
pub const SETUP_KEYS: [&str; 12] = ["rank", "face", "holding", "workpiece_mm", "reach_mm", "cut_regions", "outlines", "density_g_cm3",
                                    "youngs_modulus_mpa", "workpiece_outline", "turned_part", "faced_mm"];
pub const FACE_FRAMES: [(&str, [i64; 4]); 6] = [(">Z", [1, 0, 0, 1]), ("<Z", [1, 0, 0, -1]), (">X", [0, -1, 1, 0]), ("<X", [0, 1, 1, 0]),
                                                (">Y", [1, 0, 0, -1]), ("<Y", [1, 0, 0, 1])];

// py: backend/app/services/milling_placement.py::_framed_box @ ab989c71d129
pub fn _framed_box(bx: &Bx, frame: [i64; 4]) -> Bx {
    let [a, b, c, d] = frame.map(|v| v as f64);
    let mut xs = vec![];
    let mut ys = vec![];
    for u in &bx[..2] {
        for v in &bx[2..] {
            xs.push(a * u + b * v);
            ys.push(c * u + d * v);
        }
    }
    [fmin(&xs).unwrap(), fmax(&xs).unwrap(), fmin(&ys).unwrap(), fmax(&ys).unwrap()]
}

fn framed_points(points: &Value, frame: [i64; 4]) -> ScResult<Value> {
    let [a, b, c, d] = frame.map(|v| v as f64);
    let mut out = vec![];
    for p in as_list(points) {
        let (x, y) = (py_float(at(p, 0)?)?, py_float(at(p, 1)?)?);
        out.push(vfl(&[a * x + b * y, c * x + d * y]));
    }
    Ok(Value::Array(out))
}

// py: backend/app/services/milling_placement.py::in_setup_frame @ 62af65ffb8c1
pub fn in_setup_frame(setup: &Value) -> ScResult<Option<Value>> {
    let Some(frame) = FACE_FRAMES.iter().find(|(k, _)| *k == py_str(get(setup, "face"))).map(|(_, f)| *f) else {
        return Ok(None);
    };
    let e = empty();
    let mut workpiece = or(get(setup, "workpiece_mm"), &e).clone();
    let mut raw_workpiece = get(setup, "raw_workpiece_mm").clone();
    if frame[0] == 0 {
        let (w, l) = (get(&workpiece, "width").clone(), get(&workpiece, "length").clone());
        set(&mut workpiece, "length", w);
        set(&mut workpiece, "width", l);
        if is_dict(&raw_workpiece) {
            let (rw, rl) = (get(&raw_workpiece, "width").clone(), get(&raw_workpiece, "length").clone());
            set(&mut raw_workpiece, "length", rw);
            set(&mut raw_workpiece, "width", rl);
        }
    }
    let mut regions = vec![];
    for region in items_if_list(get(setup, "cut_regions")) {
        if is_dict(region) && truthy(get(region, "box")) {
            let bx = _framed_box(&bx_of(&region["box"])?, frame);
            regions.push(merge(&[region, &obj(vec![("box", vfl(&bx))])]));
        }
    }
    let mut holes = vec![];
    for hole in as_list(get(setup, "bottom_holes")) {
        let bx = _framed_box(&bx_of(idx(hole, "box")?)?, frame);
        holes.push(merge(&[hole, &obj(vec![("box", vfl(&bx))])]));
    }
    let mut outlines = vec![];
    for outline in as_list(get(setup, "grip_outlines")) {
        outlines.push(merge(&[outline, &obj(vec![("points", framed_points(get(outline, "points"), frame)?)])]));
    }
    let mut framed = merge(&[setup, &obj(vec![
        ("workpiece_mm", workpiece),
        ("cut_regions", Value::Array(regions)),
        ("bottom_holes", Value::Array(holes)),
        ("grip_outlines", Value::Array(outlines)),
    ])]);
    if is_dict(&raw_workpiece) {
        set(&mut framed, "raw_workpiece_mm", raw_workpiece);
    }
    if truthy(get(setup, "workpiece_outline")) {
        let points = framed_points(&setup["workpiece_outline"], frame)?;
        set(&mut framed, "workpiece_outline", points);
    }
    Ok(Some(framed))
}

// py: backend/app/services/milling_placement.py::_table_box @ 2972615d745d
pub fn _table_box(bx: &Bx, rotation: i64, centre: &[f64]) -> ScResult<Bx> {
    let [u0, u1, v0, v1] = _rotate(*bx, rotation)?;
    Ok([py_round(centre[0] + u0, 1), py_round(centre[0] + u1, 1), py_round(centre[1] + v0, 1), py_round(centre[1] + v1, 1)])
}

// py: backend/app/services/milling_placement.py::table_view @ b37d41cd0058
pub fn table_view(setup: &Value, placement: &Value, kit: &Value, values: &Value) -> ScResult<Value> {
    let e = empty();
    let workpiece = or(get(setup, "workpiece_mm"), &e);
    let (length, width) = (fg(workpiece, "length", 0.0)?, fg(workpiece, "width", 0.0)?);
    let rotation = py_int_of(idx(placement, "rotation_deg")?)?;
    let centre = floats(idx(placement, "center_mm")?)?;
    let mut regions = vec![];
    for region in items_if_list(get(setup, "cut_regions")) {
        if is_dict(region) && truthy(get(region, "box")) {
            regions.push(obj(vec![
                ("box_mm", vfl(&_table_box(&bx_of(&region["box"])?, rotation, &centre)?)),
                ("divisible", json!(truthy(get(region, "divisible")))),
            ]));
        }
    }
    let mut view = obj(vec![
        ("workpiece_mm", vfl(&_table_box(&[-length / 2.0, length / 2.0, -width / 2.0, width / 2.0], rotation, &centre)?)),
        ("cut_regions", Value::Array(regions)),
    ]);
    let holding = py_str(idx(placement, "holding")?);
    let straps = get(kit, "straps");
    if holding == "clamps" && truthy(straps) {
        set(&mut view, "strap_width_mm", idx(straps, "width")?.clone());
        set(&mut view, "clamp_clearance_mm", idx(values, "clamp_clearance_mm")?.clone());
        let hardware = if truthy(get(straps, "hardware")) { straps["hardware"].clone() } else { HARDWARE_DEFAULTS.clone() };
        set(&mut view, "hardware", hardware);
        if truthy(get(straps, "capacity")) {
            set(&mut view, "strap_capacity_mm", straps["capacity"].clone());
        }
    } else if holding == "vise" || holding == "soft_jaws" {
        if holding == "soft_jaws" {
            set(&mut view, "soft_jaws", or(get(placement, "soft_jaws"), &e).clone());
        }
        let ids = as_list(get(placement, "item_ids"));
        let vise = as_list(get(kit, "vises")).iter().find(|item| contains(ids, get(item, "id")));
        if truthy(get(placement, "grip_box_mm")) {
            let g = floats(&placement["grip_box_mm"])?;
            set(&mut view, "grip_box_mm", vfl(&[
                py_round(centre[0] + g[0], 1),
                py_round(centre[0] + g[1], 1),
                py_round(centre[1] + g[2], 1),
                py_round(centre[1] + g[3], 1),
            ]));
        }
        if let Some(vise) = vise.filter(|v| truthy(v)) {
            let center = if truthy(get(placement, "vise_center_mm")) { placement["vise_center_mm"].clone() } else { vfl(&centre) };
            let mut pairs = vec![
                ("jaw_width_mm", idx(vise, "jaw_width")?.clone()),
                ("max_opening_mm", idx(vise, "opening")?.clone()),
                ("center_mm", center),
                ("body_length_mm", get(vise, "body_length").clone()),
                ("body_width_mm", get(vise, "body_width").clone()),
                ("jaw_height_mm", get(vise, "jaw_height").clone()),
                ("height_mm", get(vise, "height").clone()),
            ];
            if truthy(get(vise, "fixed_jaw")) {
                pairs.push(("fixed_jaw", vise["fixed_jaw"].clone()));
            }
            set(&mut view, "vise", obj(pairs));
        }
    } else if holding == "edge_clamps" {
        set(&mut view, "edge_clamps", Value::Array(as_list(get(placement, "edge_clamps")).to_vec()));
        set(&mut view, "edge_height_mm", get(placement, "edge_height_mm").clone());
    } else if holding == "sub_plate" {
        set(&mut view, "sub_plate", or(get(placement, "sub_plate"), &e).clone());
        set(&mut view, "dowels", Value::Array(as_list(get(placement, "dowels")).to_vec()));
    } else if holding == "angle_plate" {
        set(&mut view, "angle_plates", Value::Array(as_list(get(placement, "angle_plates")).to_vec()));
        set(&mut view, "angle_clamps", Value::Array(as_list(get(placement, "angle_clamps")).to_vec()));
    }
    let hardware = if truthy(get(&view, "hardware")) { view["hardware"].clone() } else { HARDWARE_DEFAULTS.clone() };
    let solids = holding_solids(&merge(&[placement, &obj(vec![("view", view.clone())])]), fg(workpiece, "height", 0.0)?, &hardware)?;
    set(&mut view, "solids", Value::Array(solids));
    Ok(view)
}

// py: backend/app/services/milling_placement.py::job_placements @ 0702e07523a8
/// ``inputs``: None is no table; ``forces``, ``datum``: Null is None.
pub fn job_placements(setups: &[Value], inputs: Option<&Value>, forces: &Value, datum: &Value) -> ScResult<Value> {
    let mut any = false;
    for setup in setups {
        if in_setup_frame(setup)?.map(|f| truthy(&f)).unwrap_or(false) {
            any = true;
            break;
        }
    }
    if !any {
        return Ok(json!({"check": {"result": "not_checked", "reason": "The production milling plan has no setups."}, "placements": []}));
    }
    let Some(inputs) = inputs else {
        return Ok(json!({"check": {"result": "not_checked", "reason": "The machine has no table size and no travels (Setup → the mill)."},
                         "placements": []}));
    };
    let (kit, values) = (idx(inputs, "kit")?, idx(inputs, "values")?);
    let (mut placements, mut failed, mut changes, mut refused): (Vec<Value>, Vec<String>, Vec<Value>, Vec<Value>) = (vec![], vec![], vec![], vec![]);
    for mut entry in setup_placements(setups, inputs, forces, None, datum)? {
        let setup = pop(&mut entry, "_setup");
        let rank = py_str(get(&setup, "rank"));
        let status = py_str(idx(&entry, "status")?);
        if status == "placed" {
            let view = table_view(&setup, &entry, kit, values)?;
            set(&mut entry, "view", view);
            if as_list(idx(&entry, "clampings")?).len() > 1 {
                changes.push(get(&setup, "rank").clone());
            }
            let outside: Vec<Value> = as_list(get(&entry, "needs")).iter().filter(|need| !truthy(get(need, "in_release"))).cloned().collect();
            if let Some(reason) = release_rule_reason(&entry) {
                failed.push(format!("Setup {rank}: {reason}"));
                refused.push(entry.clone());
            } else if !outside.is_empty() {
                failed.push(format!("Setup {rank}: {}", needs_text(&outside)?));
            }
        } else if status == "no_placement" {
            failed.push(format!("Setup {rank}: {}", py_str(idx(&entry, "reason")?)));
            refused.push(entry.clone());
        }
        placements.push(entry);
    }
    let assumed = assumed_values(inputs, &placements);
    let check = if !failed.is_empty() {
        let used = assumed_values(inputs, &refused);
        let note = if !used.is_empty() { format!(" Assumed values: {}.", used.join(", ")) } else { String::new() };
        let mut pairs = vec![("result", s("fail")), ("reason", s(&format!("{}{note}", failed.join(" "))))];
        if !used.is_empty() {
            pairs.push(("assumed", vstrs(&used)));
        }
        obj(pairs)
    } else if !placements.iter().any(|item| py_eq(get(item, "status"), &s("placed"))) {
        json!({"result": "not_checked", "reason": "No setup has its cut regions."})
    } else {
        let mut pairs = vec![("result", s("pass"))];
        if !changes.is_empty() {
            pairs.push(("clamp_changes", Value::Array(changes)));
        }
        if !assumed.is_empty() {
            pairs.push(("assumed", vstrs(&assumed)));
        }
        obj(pairs)
    };
    Ok(obj(vec![("check", check), ("placements", Value::Array(placements))]))
}

// py: backend/app/services/milling_placement.py::holding_force_summary @ 90ca1d32dc60
pub fn holding_force_summary(placements: &[Value]) -> ScResult<Vec<Value>> {
    let mut rows = vec![];
    for item in placements {
        let record = if is_dict(item) { get(item, "holding_force") } else { &NONE };
        if !is_dict(record) {
            continue;
        }
        let mut margins = JsonMap::new();
        for check in as_list(get(record, "checks")) {
            margins.insert(py_str(idx(check, "check")?), get(check, "margin").clone());
        }
        let mut pairs = vec![
            ("rank", get(item, "rank").clone()),
            ("holding", get(item, "holding").clone()),
            ("side_n", get(record, "side_n").clone()),
            ("lift_n", get(record, "lift_n").clone()),
            ("source", get(record, "source").clone()),
            ("safety_factor", get(record, "safety_factor").clone()),
            ("margins", Value::Object(margins)),
        ];
        for key in ["allowed_side_n", "limited_from_n", "grip_mm", "clamp_force_kn", "stick_out_mm", "strap_force_kn", "straps", "step", "fixture"] {
            if !get(record, key).is_null() {
                pairs.push((key, record[key].clone()));
            }
        }
        if truthy(get(record, "assumed")) {
            pairs.push(("assumed", Value::Array(as_list(&record["assumed"]).to_vec())));
        }
        rows.push(obj(pairs));
    }
    Ok(rows)
}

// py: backend/app/services/milling_placement.py::table_sheet @ deb4e8750a35
pub fn table_sheet(inputs: Option<&Value>) -> ScResult<Option<Value>> {
    let Some(inputs) = inputs else { return Ok(None) };
    let layout = idx(inputs, "layout")?;
    Ok(Some(obj(vec![
        ("length_mm", idx(layout, "length")?.clone()),
        ("width_mm", idx(layout, "width")?.clone()),
        ("slot_width_mm", idx(layout, "slot_width")?.clone()),
        ("slots_mm", Value::Array(as_list(idx(layout, "slots")?).to_vec())),
        ("reach_mm", Value::Array(as_list(idx(layout, "reach")?).to_vec())),
    ])))
}

pub const TURNED_PART_KEY: &str = "turned_part";
pub const TURNED_FIXTURE: &str = "fixture";
pub const TURNED_FIXTURE_REASON: &str = "A fixture holds the turned part in this setup.";

// py: backend/app/services/milling_placement.py::turned_fixture_placements @ 89274f573bd4
pub fn turned_fixture_placements(setups: &[Value], placements: Option<Vec<Value>>) -> Option<Vec<Value>> {
    let turned: Vec<Value> = setups
        .iter()
        .filter(|setup| is_dict(setup) && truthy(get(setup, TURNED_PART_KEY)))
        .map(|setup| get(setup, "rank").clone())
        .collect();
    let placements = match placements {
        Some(p) if !turned.is_empty() && !p.is_empty() => p,
        other => return other,
    };
    let mut result = vec![];
    for item in placements {
        let refused = match release_rule_reason(&item) {
            Some(r) if !r.is_empty() => s(&r),
            _ => {
                if py_eq(get(&item, "status"), &s("no_placement")) {
                    get(&item, "reason").clone()
                } else {
                    Value::Null
                }
            }
        };
        if truthy(&refused) && contains(&turned, get(&item, "rank")) {
            let mut pairs: Vec<(&str, Value)> = vec![];
            for key in ["rank", "face", "tool_axis"] {
                if let Some(v) = item.get(key) {
                    pairs.push((key, v.clone()));
                }
            }
            pairs.push(("status", s(TURNED_FIXTURE)));
            pairs.push(("holding", s("needs_fixture")));
            pairs.push(("reason", s(TURNED_FIXTURE_REASON)));
            pairs.push(("placement_reason", refused));
            result.push(obj(pairs));
        } else {
            result.push(item);
        }
    }
    Some(result)
}

// py: backend/app/services/milling_placement.py::station_stop @ 77cb0b7adaf0
pub fn station_stop(station: &Value) -> &'static str {
    if py_eq(or(get(station, "stop_side"), &s("none")), &s("none")) {
        return "none";
    }
    if truthy(get(station, "stop_used")) {
        "used"
    } else {
        "not_used"
    }
}

fn in_ints(value: &Value, set: &[i64]) -> bool {
    set.iter().any(|i| py_eq(value, &json!(i)))
}

// py: backend/app/services/milling_placement.py::with_placements @ e302d50fe9b4
/// ``vise_zero``: None is the empty set.
pub fn with_placements(setups: Option<Vec<Value>>, placements: Option<&[Value]>, vise_zero: Option<&[i64]>) -> ScResult<Option<Vec<Value>>> {
    let (Some(setups), Some(placements)) = (setups.clone(), placements) else { return Ok(setups) };
    if setups.is_empty() || placements.is_empty() {
        return Ok(Some(setups));
    }
    let placed_items: Vec<&Value> = placements.iter().filter(|item| py_eq(get(item, "status"), &s("placed"))).collect();
    let fixtures: Vec<Value> =
        placements.iter().filter(|item| py_eq(get(item, "status"), &s(TURNED_FIXTURE))).map(|item| get(item, "rank").clone()).collect();
    let mut result = vec![];
    for setup in setups {
        let placed = if is_dict(&setup) {
            placed_items.iter().rev().find(|item| py_eq(get(item, "rank"), get(&setup, "rank"))).copied()
        } else {
            None
        };
        if is_dict(&setup) && contains(&fixtures, get(&setup, "rank")) {
            result.push(merge(&[&setup, &json!({"holding": "needs_fixture", "placement_holding": TURNED_FIXTURE, "clampings": 1})]));
            continue;
        }
        let Some(placed) = placed.filter(|p| truthy(p)) else {
            result.push(setup);
            continue;
        };
        let e = empty();
        let limited = or(get(placed, "holding_force"), &e);
        let at_station = truthy(get(placed, "vise_station")) && in_ints(get(&setup, "rank"), vise_zero.unwrap_or(&[]));
        let mut pairs = vec![
            ("placement_holding", idx(placed, "holding")?.clone()),
            ("clampings", json!(std::cmp::max(as_list(idx(placed, "clampings")?).len(), 1))),
        ];
        if py_eq(idx(placed, "holding")?, &s("fixture")) {
            pairs.push(("holding", s("needs_fixture")));
            pairs.push(("custom_fixture_review", json!(true)));
            if truthy(get(placed, "fixture_reason")) {
                pairs.push(("fixture_reason", get(placed, "fixture_reason").clone()));
            }
        }
        if truthy(get(placed, "sacrificial_carrier_mm")) {
            pairs.push(("sacrificial_carrier_mm", get(placed, "sacrificial_carrier_mm").clone()));
        }
        if truthy(get(placed, "step_jaws")) {
            pairs.push(("step_jaws", json!(true)));
        }
        if truthy(get(limited, "limited_from_n")) {
            pairs.push(("force_limited", json!(true)));
        }
        if at_station {
            pairs.push(("vise_station", json!(true)));
            pairs.push(("station_stop", s(station_stop(or(get(placed, "station"), &e)))));
        }
        result.push(merge(&[&setup, &obj(pairs)]));
    }
    Ok(Some(result))
}

fn tool_length_call(record: &Value) -> Option<f64> {
    crate::milling_magazine_plan::tool_length(record)
}

// py: backend/app/services/milling_placement.py::z_stack @ bbd217a96edc
/// ``posted``: changed in place (the placement of a strap clamped setup on risers); ``z_travel``: None is no Z travel.
pub fn z_stack(posted: &mut [Value], tools: &Value, values: &Value, z_travel: Option<f64>) -> ScResult<Value> {
    let nose = machine_value(values, &["spindle_nose_to_table"]);
    let (Some(nose), Some(z_travel)) = (nose.filter(|n| *n != 0.0), z_travel.filter(|z| *z != 0.0)) else {
        return Ok(json!({"result": "not_checked", "reason": "The machine has no spindle nose to table distance at Z top or no Z travel (Setup → the mill → Work size)."}));
    };
    let (mut problems, mut unknown, mut assumed, mut risers): (Vec<String>, Vec<String>, Vec<String>, Vec<Value>) = (vec![], vec![], vec![], vec![]);
    let e = empty();
    for (i, nc) in posted.iter_mut().enumerate() {
        let index = i + 1;
        let placement = or(get(nc, "placement"), &e).clone();
        let top_v = if py_eq(get(&placement, "status"), &s("placed")) { get(&placement, "stock_top_mm").clone() } else { Value::Null };
        if top_v.is_null() {
            unknown.push(format!("setup {index}: no stock height on the table (placement, vise height and jaw height)"));
            continue;
        }
        let mut top = py_float(&top_v)?;
        let lift = if py_eq(get(&placement, "holding"), &s("clamps")) { _riser(nc, tools, nose, z_travel, top)? } else { None };
        if let Some(lift) = lift.filter(|l| *l != 0.0) {
            top = py_round(top + lift, 3);
            if truthy(get(nc, "placement")) {
                if let Some(p) = nc.get_mut("placement") {
                    set(p, "parallels_mm", vf(lift));
                    set(p, "stock_top_mm", vf(top));
                }
            }
            risers.push(json!({"setup": index, "parallels_mm": vf(lift)}));
            assumed.push(format!("parallels under the strap clamped workpiece ({} mm)", gf(lift)));
        }
        let clearance = fg(nc, "clearance_z", 0.0)?;
        for tool in as_list(get(nc, "tools")) {
            let assembly = py_str(idx(tool, "assembly_id")?);
            let record = or(get(tools, &assembly), &e).clone();
            let mut length = tool_length_call(&record);
            if !t(length) {
                let projection = _number(get(&record, "stickout_mm")).or_else(|| _number(get(&record, "reach_mm")));
                let Some(projection) = projection.filter(|p| *p != 0.0) else {
                    unknown.push(format!("setup {index}: no length of {assembly}"));
                    continue;
                };
                let l = or_f(_number(get(&record, "holder_length_mm")), ff(&TOOL_DEFAULTS, "holder_length_mm")?) + projection;
                length = Some(l);
                assumed.push(format!("length of {assembly} ({} mm)", gf(l)));
            }
            let length = length.unwrap();
            let depth = fg(tool, "depth_mm", 0.0)?;
            if nose - length < top + clearance - EPS {
                problems.push(format!(
                    "Setup {index}: the {} mm tool {assembly} does not clear the stock top ({} mm on the table) with the spindle at Z top ({} mm).",
                    gf(length),
                    gf(top),
                    gf(nose)
                ));
            } else if nose - z_travel - length > top - depth + EPS {
                problems.push(format!(
                    "Setup {index}: the {} mm tool {assembly} does not reach its cut {} mm below the stock top with the spindle at Z bottom.",
                    gf(length),
                    gf(depth)
                ));
            }
        }
    }
    let extra = if !risers.is_empty() { vec![("risers", Value::Array(risers))] } else { vec![] };
    if !problems.is_empty() {
        let mut pairs = vec![("result", s("fail")), ("reason", s(&problems[0])), ("problems", vstrs(&problems))];
        pairs.extend(extra);
        return Ok(obj(pairs));
    }
    if !unknown.is_empty() {
        let mut pairs = vec![("result", s("not_checked")), ("reason", s(&unknown[0])), ("unknown", vstrs(&unknown))];
        pairs.extend(extra);
        return Ok(obj(pairs));
    }
    let mut pairs = vec![("result", s("pass"))];
    if !assumed.is_empty() {
        pairs.push(("assumed", vstrs(&fromkeys(assumed))));
    }
    pairs.extend(extra);
    Ok(obj(pairs))
}

pub const RISER_STEP_MM: f64 = 5.0;

// py: backend/app/services/milling_placement.py::_riser @ f39f80035103
pub fn _riser(nc: &Value, tools: &Value, nose: f64, z_travel: f64, top: f64) -> ScResult<Option<f64>> {
    let e = empty();
    let mut needs: Vec<(f64, f64)> = vec![];
    for tool in as_list(get(nc, "tools")) {
        let record = or(get(tools, &py_str(idx(tool, "assembly_id")?)), &e).clone();
        let mut length = tool_length_call(&record);
        if !t(length) {
            let projection = _number(get(&record, "stickout_mm")).or_else(|| _number(get(&record, "reach_mm")));
            let Some(projection) = projection.filter(|p| *p != 0.0) else { return Ok(None) };
            length = Some(or_f(_number(get(&record, "holder_length_mm")), ff(&TOOL_DEFAULTS, "holder_length_mm")?) + projection);
        }
        needs.push((length.unwrap(), fg(tool, "depth_mm", 0.0)?));
    }
    let lows: Vec<f64> = needs.iter().map(|(length, depth)| nose - z_travel - length - (top - depth)).collect();
    let low = fmax(&lows).unwrap_or(0.0);
    if low <= EPS {
        return Ok(None);
    }
    let lift = py_ceil((low - EPS) / RISER_STEP_MM)? as f64 * RISER_STEP_MM;
    let capacity = _number(get(or(get(or(get(nc, "placement"), &e), "view"), &e), "strap_capacity_mm"));
    let clear = fg(nc, "clearance_z", 0.0)?;
    if (t(capacity) && top + lift > capacity.unwrap() + EPS) || needs.iter().any(|(length, _)| nose - length < top + lift + clear - EPS) {
        return Ok(None);
    }
    Ok(Some(lift))
}

// py: backend/app/services/milling_placement.py::needs_text @ 86c57c6c1671
pub fn needs_text(needs: &[Value]) -> ScResult<String> {
    let mut parts = vec![];
    for item in needs {
        parts.push(format!("{} × {}", py_str(idx(item, "count")?), py_str(idx(item, "item")?)));
    }
    let mut actions: Vec<String> =
        fromkeys(needs.iter().map(|item| if truthy(get(item, "action")) { py_str(&item["action"]) } else { "make".to_string() }));
    actions.sort();
    Ok(format!("We must {} {} first.", actions.join(" or "), parts.join(" and ")))
}

// py: backend/app/services/milling_placement.py::_clamp_text @ 1353c86d4c82
pub fn _clamp_text(clamping: &[Value]) -> ScResult<String> {
    let mut parts = vec![];
    for edge in ["front", "back", "left", "right"] {
        let clamps: Vec<&Value> = clamping.iter().filter(|clamp| py_eq(get(clamp, "edge"), &s(edge))).collect();
        if clamps.is_empty() {
            continue;
        }
        let mut places = vec![];
        for clamp in &clamps {
            let (stud, pad) = (idx(clamp, "stud_mm")?, idx(clamp, "pad_mm")?);
            let mut text = format!(
                "stud in T-slot {} at X {} Y {}, pad at X {} Y {}",
                py_str(idx(clamp, "slot")?),
                gv(at(stud, 0)?)?,
                gv(at(stud, 1)?)?,
                gv(at(pad, 0)?)?,
                gv(at(pad, 1)?)?
            );
            let e = empty();
            let strap = or(get(clamp, "strap"), &e);
            if truthy(get(strap, "length_mm")) {
                text.push_str(&format!(", {} mm strap", gv(&strap["length_mm"])?));
            }
            places.push(text);
        }
        parts.push(format!("{edge} edge {} {} ({})", clamps.len(), if clamps.len() == 1 { "strap" } else { "straps" }, places.join(", ")));
    }
    Ok(parts.join("; "))
}

// py: backend/app/services/milling_placement.py::placement_text @ c64a67d87b6b
pub fn placement_text(entry: &Value) -> ScResult<Option<String>> {
    if !truthy(entry) || !py_eq(get(entry, "status"), &s("placed")) {
        return Ok(None);
    }
    let e = empty();
    let zero = json!([0, 0, 0, 0]);
    let bxv = or(get(or(get(entry, "view"), &e), "workpiece_mm"), &zero);
    let bx = floats(bxv)?;
    let (along_x, along_y) = (py_round(bx[1] - bx[0], 1), py_round(bx[3] - bx[2], 1));
    let centre = idx(entry, "center_mm")?;
    let items = as_list(centre);
    if items.len() != 2 {
        return Err(ScError::value_error("expected 2 values to unpack"));
    }
    let (x, y) = (gv(&items[0])?, gv(&items[1])?);
    let holding = py_str(idx(entry, "holding")?);
    if holding == "sub_plate" {
        let plate = or(get(entry, "sub_plate"), &e);
        let mut pins = vec![];
        for dowel in as_list(get(entry, "dowels")) {
            let c = idx(dowel, "center_mm")?;
            pins.push(format!("Ø{} mm at X {} Y {}", gv(idx(dowel, "diameter_mm")?)?, gv(at(c, 0)?)?, gv(at(c, 1)?)?));
        }
        let slots: Vec<String> = as_list(get(plate, "slots")).iter().map(py_str).collect();
        return Ok(Some(format!(
            "Bolt the sub-plate flush to the table on T-slots {}, its centre at X {x} Y {y} mm. Put the dowel pins in it ({}) and lower the stock on them with its {} mm side along X: the pins go into the holes of the earlier setup.",
            slots.join(", "),
            pins.join("; "),
            gf(along_x)
        )));
    }
    if holding == "angle_plate" {
        let plates = as_list(get(entry, "angle_plates"));
        let mut places = vec![];
        for plate in plates {
            let b = floats(idx(plate, "box_mm")?)?;
            places.push(format!("T-slot {}, X {}", py_str(idx(plate, "slot")?), gf((b[0] + b[1]) / 2.0)));
        }
        return Ok(Some(format!(
            "Bolt the angle {} to the table ({}), face to the {}. Stand the stock on the table with its {} mm side along X against the face, centre at X {x} Y {y} mm. Clamp each end of the stock to the plate near the face top.",
            if plates.len() == 1 { "plate" } else { "plates" },
            places.join("; "),
            if py_eq(get(entry, "angle_side"), &s("back")) { "front" } else { "back" },
            gf(along_x)
        )));
    }
    if holding == "edge_clamps" {
        let mut places = vec![];
        for body in as_list(get(entry, "edge_clamps")) {
            let b = floats(idx(body, "box_mm")?)?;
            places.push(format!(
                "{} at the {} face, T-slot {}, X {} Y {}",
                if py_eq(idx(body, "kind")?, &s("clamp")) { "edge clamp" } else { "fixed stop" },
                py_str(idx(body, "edge")?),
                py_str(idx(body, "slot")?),
                gf((b[0] + b[1]) / 2.0),
                gf((b[2] + b[3]) / 2.0)
            ));
        }
        return Ok(Some(format!(
            "Put the stock on the table with its {} mm side along X and its centre at X {x} Y {y} mm. Push it against the fixed stops with the edge clamps: {}. The top face stays free.",
            gf(along_x),
            places.join("; ")
        )));
    }
    if holding == "vise" {
        let parallels = if truthy(get(entry, "parallels_mm")) {
            format!(" Put the stock on parallels {} mm high.", gv(&entry["parallels_mm"])?)
        } else {
            String::new()
        };
        if truthy(get(entry, "jaw_opening_mm")) && (ff(entry, "jaw_opening_mm")? - along_y).abs() > 0.05 {
            return Ok(Some(format!(
                "Put the vise with its keys in T-slot {} (from the front). Grip the part across its machined {} mm walls, the {} mm side along X, the part centre at X {x} mm from the left end of the table.{}",
                py_str(idx(entry, "slot")?),
                gf(ff(entry, "jaw_opening_mm")?),
                gf(along_x),
                parallels.replace("stock", "part")
            )));
        }
        return Ok(Some(format!(
            "Put the vise with its keys in T-slot {} (from the front). Grip the stock across its {} mm side, the {} mm side along X, the stock centre at X {x} mm from the left end of the table.{parallels}",
            py_str(idx(entry, "slot")?),
            gf(along_y),
            gf(along_x)
        )));
    }
    if holding == "soft_jaws" {
        let jaws = or(get(entry, "soft_jaws"), &e);
        let depth = get(jaws, "pocket_depth_mm");
        let deep = if truthy(depth) { format!(" ({} mm deep)", gv(depth)?) } else { String::new() };
        return Ok(Some(format!(
            "Keep the vise with the soft jaws of this job in T-slot {} (from the front). Put the stock in the jaw pocket with its {} mm side along X, down on the pocket floor{deep}, and close the vise.",
            py_str(idx(entry, "slot")?),
            gf(along_x)
        )));
    }
    if holding == "jaw_blanks" {
        let jaws = or(get(entry, "soft_jaws"), &e);
        let zero3 = json!([0, 0, 0]);
        let blank = or(get(jaws, "blank_mm"), &zero3);
        let gap = get(or(get(jaws, "pocket"), &e), "jaw_gap_mm");
        let spacer = if truthy(gap) { format!(", put a {} mm spacer between them", gv(gap)?) } else { String::new() };
        return Ok(Some(format!(
            "Put the vise with its keys in T-slot {} (from the front). Bolt the two aluminium soft jaw blanks ({} × {} × {} mm) on the vise in place of the hard jaws{spacer} and close the vise. The jaw centre is at X {x} mm from the left end of the table.",
            py_str(idx(entry, "slot")?),
            gv(at(blank, 0)?)?,
            gv(at(blank, 1)?)?,
            gv(at(blank, 2)?)?
        )));
    }
    if holding == "fixture" {
        let why = if truthy(get(entry, "fixture_reason")) {
            format!(" ({})", py_str(get(entry, "fixture_reason")))
        } else {
            String::new()
        };
        return Ok(Some(format!(
            "Mount the custom fixture for this setup on the table with the workpiece centre at X {x} Y {y} mm and its {} mm side along X.{why}",
            gf(along_x)
        )));
    }
    let text = format!(
        "Put the stock with its {} mm side along X and its centre at X {x} Y {y} mm (from the left end and the front edge of the table). ",
        gf(along_x)
    );
    let clampings = as_list(get(entry, "clampings"));
    let first = as_list(at(&Value::Array(clampings.to_vec()), 0)?).to_vec();
    if clampings.len() == 1 {
        return Ok(Some(format!("{text}Clamp it: {}.", _clamp_text(&first)?)));
    }
    let second = as_list(at(&Value::Array(clampings.to_vec()), 1)?).to_vec();
    Ok(Some(format!(
        "{text}Clamping 1: {}. When the machine stops for the clamp change, move one strap at a time to its place of clamping 2 (the other straps hold the stock). Clamping 2: {}.",
        _clamp_text(&first)?,
        _clamp_text(&second)?
    )))
}
