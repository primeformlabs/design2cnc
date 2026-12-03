//! 1:1 Rust port of `backend/app/services/milling_cutting_data.py` (451 lines, 12 functions in the scope): the one
//! milling cutting-data resolver (d2o#1651): the spindle speed and the feed of a cutter on a mill.
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! The Python functions first try the compiled `d2o_native.milling_math` module (`_rust_milling_math`). This port is
//! the native code: it has no bridge, and each function is the Python fallback path (the reference).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;
use std::f64::consts::PI;
use std::sync::OnceLock;

pub const ASSUMED_MAX_FEED_MM_MIN: f64 = 10_000.0;
pub const MIN_FEED_RATIO: f64 = 0.5;
pub const DRILL_EDGES: i64 = 2;
/// `INSERT_DATA`: the insert data of each insert cutter kind.
pub const INSERT_DATA: &[(&str, &str)] =
    &[("indexable_end_mill", "indexable"), ("face_mill", "indexable"), ("high_feed_mill", "high_feed")];
pub const DRILL_KINDS: &[&str] = &["drill", "drill_bit", "spot_drill", "reamer"];
/// `YOUNGS_MODULUS` in N/mm².
pub const YOUNGS_MODULUS_CARBIDE: f64 = 600_000.0;
pub const YOUNGS_MODULUS_STEEL: f64 = 210_000.0;
pub const FLUTE_DIAMETER_RATIO: f64 = 0.8;
pub const ASSUMED_DEFLECTION_LIMIT_MM: f64 = 0.05;
pub const ASSUMED_FINISH_DEFLECTION_LIMIT_MM: f64 = 0.025;
pub const TOLERANCE_SHARE: f64 = 0.25;
pub const ASSUMED_FLUTE_RATIO: f64 = 3.0;
pub const ASSUMED_SHANK_OUT_RATIO: f64 = 1.0;
pub const MIN_RADIAL_RATIO: f64 = 0.05;
pub const MIN_DEPTH_RATIO: f64 = 0.05;
pub const MIN_CHIP_MM: f64 = 0.01;
pub const FINISH_ALLOWANCE_MM: f64 = 0.2;

/// `INSERT_DATA.get(kind)`.
pub fn insert_data(kind: &Value) -> Option<&'static str> {
    let kind = kind.as_str()?;
    INSERT_DATA.iter().find(|(k, _)| *k == kind).map(|(_, v)| *v)
}

/// An empty dict (`{}`) for the `x or {}` reads.
pub fn empty_dict() -> &'static Value {
    static EMPTY: OnceLock<Value> = OnceLock::new();
    EMPTY.get_or_init(|| Value::Object(Dict::new()))
}

// py: backend/app/services/milling_cutting_data.py::_rust_milling_math @ 0ab179db0a64
/// The bridge to the compiled module: this port is that module, so there is no bridge (always None).
pub fn _rust_milling_math() -> Option<()> {
    None // py-suspect-ok
}

// py: backend/app/services/milling_cutting_data.py::_number @ 17b3ea4d0015
pub fn _number(value: &Value) -> Option<f64> {
    if value.is_boolean() {
        return None;
    }
    let number = py_float(value).ok()?;
    if number.is_finite() && number > 0.0 {
        Some(number)
    } else {
        None
    }
}

/// `_number(x)` for a Python float or None argument.
pub fn _number_f(value: Option<f64>) -> Option<f64> {
    value.filter(|n| n.is_finite() && *n > 0.0)
}

/// The constrained cutting data of one cutter (the Python frozen dataclass `Feeds`).
#[derive(Clone, Debug, PartialEq)]
pub struct Feeds {
    pub rpm: f64,
    pub feed_mm_min: f64,
    pub tooth_mm: f64,
    pub vc_m_min: f64,
    pub teeth: i64,
    pub ap_mm: Option<f64>,
    pub thinning: f64,
    pub limits: Vec<String>,
    pub assumed: Vec<String>,
    pub ae_mm: Option<f64>,
    pub deflection_mm: Option<f64>,
    pub deflection_limit_mm: Option<f64>,
    pub stickout_mm: Option<f64>,
    pub held: bool,
}

impl Feeds {
    // py: backend/app/services/milling_cutting_data.py::Feeds.record @ f32c8b5699bd
    pub fn record(&self) -> Value {
        let mut out = Dict::new();
        out.insert("rpm".into(), num_f(py_round(self.rpm, 1)));
        out.insert("feed_mm_min".into(), num_f(py_round(self.feed_mm_min, 1)));
        out.insert("fz_mm".into(), num_f(py_round(self.tooth_mm, 5)));
        out.insert("vc_m_min".into(), num_f(py_round(self.vc_m_min, 2)));
        out.insert("teeth".into(), num_i(self.teeth));
        if num_truthy(self.ae_mm) {
            out.insert("ae_mm".into(), num_f(py_round(self.ae_mm.unwrap(), 4)));
        }
        if num_truthy(self.ap_mm) {
            out.insert("ap_mm".into(), num_f(py_round(self.ap_mm.unwrap(), 4)));
        }
        if let Some(deflection) = self.deflection_mm {
            out.insert("deflection_mm".into(), num_f(py_round(deflection, 5)));
            out.insert("deflection_limit_mm".into(), num_f(py_round(self.deflection_limit_mm.unwrap_or(f64::NAN), 5)));
            out.insert("stickout_mm".into(), num_f(py_round(self.stickout_mm.unwrap_or(f64::NAN), 3)));
        }
        if !self.held {
            out.insert("held".into(), json!(false));
        }
        if self.thinning != 1.0 {
            out.insert("chip_thinning".into(), num_f(py_round(self.thinning, 4)));
        }
        if !self.limits.is_empty() {
            out.insert("limits".into(), json!(self.limits));
        }
        if !self.assumed.is_empty() {
            out.insert("assumed".into(), json!(self.assumed));
        }
        Value::Object(out)
    }
}

// py: backend/app/services/milling_cutting_data.py::machine_values @ 2b4d23f5e285
pub fn machine_values(machine: Option<&Value>) -> &Value {
    let machine = match machine {
        Some(m) if truthy(m) => m,
        _ => empty_dict(),
    };
    let values = get(machine, "values");
    if is_dict(values) {
        values
    } else {
        machine
    }
}

/// `{**tool, key: value}`.
pub fn with_key(tool: &Value, key: &str, value: Value) -> Value {
    let mut merged = match tool {
        Value::Object(map) => map.clone(),
        _ => Dict::new(),
    };
    merged.insert(key.into(), value);
    Value::Object(merged)
}

/// The tool without its cost context, for a function that reads no cost context (the cutting data and the hole
/// time rules). The context is about 0.2 MB in each catalogue cutter, and a copy of it costs much time.
pub fn without_cost_context(tool: &Value) -> Value {
    match tool {
        Value::Object(map) => {
            Value::Object(map.iter().filter(|(key, _)| key.as_str() != "cost_context").map(|(k, v)| (k.clone(), v.clone())).collect())
        }
        other => other.clone(),
    }
}

// py: backend/app/services/milling_cutting_data.py::tool_kind @ ae1ea6de3adc
/// The cutter kind (None as `Value::Null`; a kind is the record's own category value).
pub fn tool_kind(tool: &Value) -> Value {
    let category = or(get(tool, "category"), get(tool, "tool_type"));
    if str_in(category, DRILL_KINDS) {
        return json!("drill");
    }
    if truthy(category) {
        // `milling_roughing.kind` reads only these keys of `{**tool, "category": category}`.
        let mut record = Dict::new();
        for key in ["source", "assembly", "name"] {
            if let Some(value) = as_dict(tool).and_then(|map| map.get(key)) {
                record.insert(key.into(), value.clone());
            }
        }
        record.insert("category".into(), category.clone());
        crate::milling_roughing::kind(&Value::Object(record))
    } else {
        Value::Null
    }
}

/// The keyword arguments of `resolve` (Python defaults: `operation="mill"`, `chip_thinning=True`, the others None or
/// False).
#[derive(Clone, Copy)]
pub struct ResolveArgs<'a> {
    pub operation: &'a str,
    pub machine: Option<&'a Value>,
    pub group: Option<&'a str>,
    pub ae_mm: Option<f64>,
    pub ap_mm: Option<f64>,
    pub section_mm2: Option<f64>,
    pub deflection_limit_mm: Option<f64>,
    pub tolerance_mm: Option<f64>,
    pub reach_mm: Option<f64>,
    pub chip_thinning: bool,
    pub finishing: bool,
}

impl Default for ResolveArgs<'_> {
    fn default() -> Self {
        ResolveArgs {
            operation: "mill",
            machine: None,
            group: None,
            ae_mm: None,
            ap_mm: None,
            section_mm2: None,
            deflection_limit_mm: None,
            tolerance_mm: None,
            reach_mm: None,
            chip_thinning: true,
            finishing: false,
        }
    }
}

// py: backend/app/services/milling_cutting_data.py::resolve @ 6d15aeb20c2c
/// The rpm and feed of `tool` for the operation; None when the tool or the cutting data have no value for it.
pub fn resolve(tool: Option<&Value>, cutting: Option<&Value>, args: ResolveArgs) -> ScResult<Option<Feeds>> {
    let tool = match tool {
        Some(t) if truthy(t) => t,
        _ => empty_dict(),
    };
    let diameter = match _number(get(tool, "diameter_mm")) {
        Some(d) => d,
        None => return Ok(None),
    };
    let cutting = match cutting {
        Some(c) if is_dict(c) => c,
        _ => return Ok(None),
    };
    let drilling = args.operation == "drill";
    let kind = if drilling { json!("drill") } else { tool_kind(tool) };
    let key = if drilling {
        "drill"
    } else {
        let lookup = if truthy(&kind) { kind.clone() } else { json!("") };
        insert_data(&lookup).unwrap_or("end_mill")
    };
    let data = if is_dict(get(cutting, key)) { get(cutting, key) } else { empty_dict() };
    let speed = if key == "drill" || key == "end_mill" {
        crate::cutting_data_model::tool_speed(_number(get(data, "vc_m_min")), key, Some(tool))
    } else {
        _number(get(data, "vc_m_min"))
    };
    let (teeth, tooth): (i64, Option<f64>);
    if drilling {
        let per_rev = _number(get(data, "feed_per_rev_ratio"));
        teeth = DRILL_EDGES;
        tooth = per_rev.map(|p| p * diameter / DRILL_EDGES as f64);
    } else {
        let flutes = or_num(or_num(_number(get(tool, "flutes")), _number(get(tool, "num_flutes"))), _number(get(tool, "pockets")));
        teeth = py_int(flutes.unwrap_or(0.0))?;
        if key == "end_mill" {
            let ratio = _number(get(data, "feed_per_tooth_ratio"));
            tooth = ratio.map(|r| r * diameter);
        } else {
            tooth = _number(get(data, "fz_mm"));
        }
    }
    let (speed, tooth) = match (speed, tooth) {
        (Some(s), Some(t)) if s != 0.0 && t != 0.0 && teeth != 0 => (s, t),
        _ => return Ok(None),
    };
    let values = machine_values(args.machine);
    let mut limits: Vec<String> = Vec::new();
    let mut assumed: Vec<String> = Vec::new();
    let mut rpm = 1000.0 * speed / (PI * diameter);
    let tops = [
        ("machine_rpm", _number(get(values, "maximum_spindle_speed_rpm"))),
        ("tool_rpm", or_num(_number(get(tool, "maximum_spindle_speed_rpm")), _number(get(tool, "max_rpm")))),
    ];
    for (name, top) in tops {
        if let Some(top) = top {
            if rpm > top + 1e-9 {
                rpm = top;
                limits.push(name.into());
            }
        }
    }
    let mut ae = _number_f(args.ae_mm);
    let top_feed = _number(get(values, "max_cutting_feed_mm_min"));
    let top_or = top_feed.unwrap_or(ASSUMED_MAX_FEED_MM_MIN);
    let chip_thinning = args.chip_thinning;
    let thinned = |width: Option<f64>| -> f64 {
        let width = match width {
            Some(w) if w != 0.0 => w,
            _ => return 1.0,
        };
        if drilling || !chip_thinning || width >= diameter / 2.0 {
            return 1.0;
        }
        let x = width / diameter;
        1.0 / (2.0 * (x * (1.0 - x)).sqrt())
    };
    let free_feed = |width: Option<f64>| -> f64 { py_min2(tooth * thinned(width) * teeth as f64 * rpm, top_or) };
    let mut thinning = thinned(ae);
    let mut feed = tooth * thinning * teeth as f64 * rpm;
    if feed > top_or + 1e-9 {
        feed = top_or;
        limits.push("machine_feed".into());
        if top_feed.is_none() {
            assumed.push("max_cutting_feed_mm_min".into());
        }
    }
    let mut ap = _number_f(args.ap_mm);
    let section = or_num(_number_f(args.section_mm2), match (ae, ap) {
        (Some(a), Some(p)) => Some(a * p),
        _ => None,
    });
    let (removal, power_assumed) = crate::milling_roughing::power_limit(Some(values), args.group);
    if let (Some(removal), Some(section)) = (removal.filter(|r| *r != 0.0), section.filter(|s| *s != 0.0)) {
        if feed * section > removal + 1e-9 {
            limits.push("spindle_power".into());
            if power_assumed {
                assumed.push("spindle_power_kw".into());
            }
            let lowest = feed * MIN_FEED_RATIO;
            if removal / section >= lowest || drilling || !(ae.is_some() && ap.is_some()) || _number_f(args.section_mm2).is_some()
            {
                feed = removal / section;
            } else {
                // The feed at its lowest still removes too much: a shallower cut.
                let new_ap = removal / (lowest * ae.unwrap());
                feed = lowest;
                ap = Some(new_ap);
            }
        }
    }
    let mut bend = None;
    if !drilling && ae.is_some() && ap.is_some() && _number_f(args.section_mm2).is_none() {
        bend = _deflection(tool, &kind, diameter, args.group, rpm, args.reach_mm, &mut assumed)?;
    }
    let (mut deflection, mut limit, mut stickout): (Option<f64>, Option<f64>, Option<f64>) = (None, None, None);
    let mut held = true;
    if let Some((compliance, stick, kc)) = bend {
        stickout = Some(stick);
        let vc = PI * diameter * rpm / 1000.0;
        let bending = |width: f64, depth: f64, rate: f64| -> f64 { kc * width * depth * rate / (1000.0 * vc) * compliance };
        let fed = |width: f64, depth: f64| -> f64 {
            let rate = free_feed(Some(width));
            match removal {
                Some(r) if r != 0.0 => py_min2(rate, r / (width * depth)),
                _ => rate,
            }
        };
        let mut lim = match _number_f(args.deflection_limit_mm) {
            Some(l) => l,
            None => {
                assumed.push(if args.finishing { "finish_deflection_limit_mm" } else { "deflection_limit_mm" }.into());
                if args.finishing {
                    ASSUMED_FINISH_DEFLECTION_LIMIT_MM
                } else {
                    ASSUMED_DEFLECTION_LIMIT_MM
                }
            }
        };
        if _number_f(args.tolerance_mm).is_some() {
            lim = py_min2(lim, TOLERANCE_SHARE * args.tolerance_mm.unwrap());
        }
        let (mut a, mut p) = (ae.unwrap(), ap.unwrap());
        let mut d = bending(a, p, feed);
        if d > lim + 1e-12 {
            limits.push("deflection".into());
            // 1. A narrower cut (a full-width slot has no width to give).
            if a < diameter - 1e-9 {
                let depth = p;
                a = _largest(py_min2(a, MIN_RADIAL_RATIO * diameter), a, &|width| bending(width, depth, fed(width, depth)) <= lim);
                feed = fed(a, p);
            }
            // 2. A shallower cut (more passes).
            if bending(a, p, feed) > lim + 1e-12 {
                let width = a;
                p = _largest(py_min2(p, MIN_DEPTH_RATIO * diameter), p, &|depth| bending(width, depth, fed(width, depth)) <= lim);
                feed = fed(a, p);
            }
            // 3. A lower feed, down to the feed whose largest chip is `MIN_CHIP_MM`; never up.
            d = bending(a, p, feed);
            if d > lim + 1e-12 {
                let x = a / diameter;
                let chip_ratio = if x < 0.5 { 2.0 * (x * (1.0 - x)).sqrt() } else { 1.0 };
                let floor = py_min2(feed, MIN_CHIP_MM / chip_ratio * teeth as f64 * rpm);
                if feed * lim / d < floor {
                    assumed.push("min_chip_mm".into());
                }
                feed = py_max2(feed * lim / d, floor);
                d = bending(a, p, feed);
            }
            held = d <= lim + 1e-9;
            thinning = thinned(Some(a));
        }
        ae = Some(a);
        ap = Some(p);
        deflection = Some(d);
        limit = Some(lim);
    }
    let assumed: Vec<String> = assumed.into_iter().collect::<IndexSet<String>>().into_iter().collect();
    Ok(Some(Feeds {
        rpm,
        feed_mm_min: feed,
        tooth_mm: feed / (teeth as f64 * rpm),
        vc_m_min: PI * diameter * rpm / 1000.0,
        teeth,
        ap_mm: ap,
        thinning,
        limits,
        assumed,
        ae_mm: ae,
        deflection_mm: deflection,
        deflection_limit_mm: limit,
        stickout_mm: stickout,
        held,
    }))
}

// py: backend/app/services/milling_cutting_data.py::stiffest @ cb8705d58c2d
/// The cutter of the smallest deflection (over its limit) at its least cut, from (cutter, cut) pairs.
pub fn stiffest(unheld: &[(Value, Feeds)]) -> Option<Value> {
    if unheld.is_empty() {
        return None;
    }
    let key = |item: &&(Value, Feeds)| {
        let d = item.1.deflection_mm.filter(|v| *v != 0.0).unwrap_or(0.0);
        let l = item.1.deflection_limit_mm.filter(|v| *v != 0.0).unwrap_or(1.0);
        PyFloat(d / l)
    };
    py_min_by_key(unheld.iter(), key).map(|item| item.0.clone())
}

// py: backend/app/services/milling_cutting_data.py::over_limit_warning @ 01a20c45ed95
/// The warning of a step that no cutter cuts within the deflection limit. TypeError (as the Python f-string) when the
/// cut has no deflection values.
pub fn over_limit_warning(found: &Feeds) -> ScResult<Value> {
    let none = || ScError::type_error("unsupported format string passed to NoneType.__format__");
    let limit = found.deflection_limit_mm.ok_or_else(none)?;
    let stickout = found.stickout_mm.ok_or_else(none)?;
    let deflection = found.deflection_mm.ok_or_else(none)?;
    let message = format!(
        "No cutter holds {} mm of deflection at {} mm reach: we price the least cut of the stiffest cutter ({} mm).",
        fmt_g(limit),
        py_format(".0f", stickout)?,
        py_format(".3f", deflection)?
    );
    Ok(json!({
        "code": "deflection_over_limit",
        "deflection_mm": num_f(py_round(found.deflection_mm.filter(|v| *v != 0.0).unwrap_or(0.0), 5)),
        "deflection_limit_mm": num_f(py_round(found.deflection_limit_mm.filter(|v| *v != 0.0).unwrap_or(0.0), 5)),
        "stickout_mm": num_f(py_round(found.stickout_mm.filter(|v| *v != 0.0).unwrap_or(0.0), 3)),
        "message": message,
    }))
}

fn py_format(spec: &str, x: f64) -> ScResult<String> {
    sc_py::py_format(spec, x)
}

/// `f"{value or ''}"`.
pub fn text_or_empty(value: &Value) -> String {
    if truthy(value) {
        py_str(value)
    } else {
        String::new()
    }
}

// py: backend/app/services/milling_cutting_data.py::tightest_tolerance_mm @ 765028adb0a9
pub fn tightest_tolerance_mm(config: Option<&Value>) -> ScResult<Option<f64>> {
    let mut bands: Vec<f64> = Vec::new();
    for (key, entry) in crate::feature_tolerances::answers_of(config) {
        let kind = sc_py::py_lower(&format!(
            "{} {}",
            text_or_empty(get(&entry, "feature_kind")),
            text_or_empty(get(&entry, "aspect"))
        ));
        // An angle answer is in degrees; holes and threads are not cut by a wall pass.
        if truthy(get(&entry, "stale"))
            || key.starts_with(crate::feature_tolerances::STALE_PREFIX)
            || ["hole", "bore", "thread", "angle"].iter().any(|word| kind.contains(word))
        {
            continue;
        }
        let spec = if is_dict(get(&entry, "spec")) { get(&entry, "spec") } else { empty_dict() };
        let band = if get_str(spec, "type") == Some("plus_minus") {
            let (upper, lower) = (get(spec, "upper"), get(spec, "lower"));
            if is_number(upper) && is_number(lower) {
                Some(py_float(upper)? - py_float(lower)?)
            } else {
                None
            }
        } else if get_str(spec, "type") == Some("geometric") {
            _number(get(spec, "value"))
        } else {
            None
        };
        if let Some(band) = band {
            if band != 0.0 && band > 0.0 {
                bands.push(band);
            }
        }
    }
    Ok(bands.into_iter().reduce(py_min2))
}

// py: backend/app/services/milling_cutting_data.py::_largest @ 65bd7ec302dd
/// The largest value in [low, high] that `holds`; `low` when none holds.
pub fn _largest(low: f64, high: f64, holds: &dyn Fn(f64) -> bool) -> f64 {
    let (mut low, mut high) = (low, high);
    if holds(high) {
        return high;
    }
    if !holds(low) {
        return low;
    }
    for _ in 0..60 {
        let middle = (low + high) / 2.0;
        if holds(middle) {
            low = middle;
        } else {
            high = middle;
        }
    }
    low
}

// py: backend/app/services/milling_cutting_data.py::_deflection @ 394c4b73c855
/// (the tip deflection in mm of 1 N on the cutter, the stickout in mm, kc in N/mm²); None with no kc for the group.
pub fn _deflection(
    tool: &Value,
    kind: &Value,
    diameter: f64,
    group: Option<&str>,
    rpm: f64,
    reach_mm: Option<f64>,
    assumed: &mut Vec<String>,
) -> ScResult<Option<(f64, f64, f64)>> {
    let kc = match crate::milling_roughing::specific_cutting_force(group.unwrap_or("")) {
        Some(kc) if kc != 0.0 && rpm > 0.0 => kc,
        _ => return Ok(None),
    };
    let mut flute = or_num(
        or_num(or_num(_number(get(tool, "flute_mm")), _number(get(tool, "length_of_cut_mm"))), _number(get(tool, "flute_length_mm"))),
        _number(get(tool, "max_depth_mm")),
    )
    .unwrap_or(0.0);
    if flute == 0.0 {
        flute = ASSUMED_FLUTE_RATIO * diameter;
        assumed.push("flute_length_mm".into());
    }
    let mut stickout = or_num(_number(get(tool, "stickout_mm")), _number(get(tool, "projection_mm"))).unwrap_or(0.0);
    if stickout == 0.0 {
        stickout = flute + ASSUMED_SHANK_OUT_RATIO * diameter;
        assumed.push("stickout_mm".into());
    }
    stickout = py_max2(py_max2(stickout, flute), _number_f(reach_mm).unwrap_or(0.0));
    flute = py_min2(flute, stickout);
    let shank = or_num(_number(get(tool, "shank_diameter_mm")), _number(get(tool, "shank_mm"))).unwrap_or(diameter);
    // An insert cutter bends in its steel body; a solid cutter in its substrate (an unknown one is carbide).
    let steel = insert_data(kind).is_some() || crate::cutting_data_model::cutter_material(Some(tool)) == Some("hss");
    let modulus = if steel { YOUNGS_MODULUS_STEEL } else { YOUNGS_MODULUS_CARBIDE };
    let inertia = |d: f64| PI * d.powf(4.0) / 64.0;
    let compliance = (flute.powf(3.0) / inertia(FLUTE_DIAMETER_RATIO * diameter)
        + (stickout.powf(3.0) - flute.powf(3.0)) / inertia(shank))
        / (3.0 * modulus);
    Ok(Some((compliance, stickout, kc)))
}

// py: backend/app/services/milling_cutting_data.py::power_seconds @ 71cd57672554 // py-suspect-ok: the Rust bridge branch is not ported
/// (the least seconds in which the spindle power removes `volume_mm3`, the power is assumed); 0 with no limit.
pub fn power_seconds(volume_mm3: f64, machine: Option<&Value>, group: Option<&str>) -> (f64, bool) {
    let (removal, assumed) = crate::milling_roughing::power_limit(Some(machine_values(machine)), group);
    match removal {
        Some(removal) if removal != 0.0 && volume_mm3 > 0.0 => (volume_mm3 / removal * 60.0, assumed),
        _ => (0.0, false),
    }
}
