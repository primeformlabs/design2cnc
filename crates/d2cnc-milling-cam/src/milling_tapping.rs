//! 1:1 Rust port of `backend/app/services/milling_tapping.py` (724 lines, 26 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//! The `_rust_milling_math` bridge is not used: each function is the Python fallback path.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_math_program::{levels, number, MathematicalProgram, StrSet, Tool};
use crate::shared::prelude::*;
use regex::Regex;
use std::sync::OnceLock;

/// Assumed cutting speed of an HSS-E machine tap (m/min) by CNC group.
pub const ASSUMED_TAP_CUTTING: &[(&str, f64)] =
    &[("CN-ST", 10.0), ("CN-SS", 5.0), ("CN-AL", 20.0), ("CN-CU", 15.0), ("CN-HD", 3.0), ("CN-PL", 15.0), ("CN-GF", 5.0)];
/// A part of no known CNC group: the speed of the slowest common group but hard steel.
pub const ASSUMED_TAP_CUTTING_OTHER: f64 = 5.0;
/// The lead (chamfer) of a tap in threads, by tap type (DIN 2197).
pub const ASSUMED_LEAD_THREADS: &[(&str, f64)] =
    &[("spiral_point", 4.5), ("spiral_flute", 2.5), ("forming", 2.5), ("machine", 3.5)];
pub const ASSUMED_TAP_DEPTH_RATIO: f64 = 3.0;
pub const ASSUMED_TAP_FLUTES: i64 = 3;
pub const ASSUMED_TAP_HOLDER_GRIP_MM: f64 = 25.0;
pub const ASSUMED_TOLERANCE: &str = "6H";
pub const FORMING_GROUPS: &[&str] = &["P", "M", "N"];
/// `TAP_ORDER[True]` (a through thread) and `TAP_ORDER[False]` (a blind thread).
pub const TAP_ORDER_THROUGH: &[&str] = &["spiral_point", "forming", "spiral_flute", "machine"];
pub const TAP_ORDER_BLIND: &[&str] = &["spiral_flute", "forming", "machine"];
pub const BLIND_TIP_CLEARANCE_THREADS: f64 = 1.0;
/// `ASSUMED_LEAD_THREADS["spiral_flute"]`.
pub const BLIND_LEAD_THREADS: f64 = 2.5;
pub const ASSUMED_WORDS: &[(&str, &str)] = &[
    ("hand", "right hand"),
    ("tap_drill_mm", "pilot = standard tap drill"),
    ("lead_length_mm", "lead by tap type"),
    ("tolerance", "tolerance class 6H"),
    ("depth_mm", "tapping depth 3 x D"),
    ("flutes", "3 flutes"),
    ("holder_grip_mm", "holder grip 25 mm (reduced-shank tap)"),
    ("vc_m_min", "cutting speed by material group"),
    (
        "thread_depth",
        "thread depth = hole depth less the tap lead and one pitch (blind), at most the reach of a standard tap less its lead",
    ),
];
/// The minor diameter tolerance TD1 of grade 6 (ISO 965-1), in µm, by pitch.
pub const MINOR_TD1_GRADE6_UM: &[(f64, i64)] = &[
    (0.25, 56), (0.3, 85), (0.35, 100), (0.4, 112), (0.45, 125), (0.5, 140), (0.6, 160), (0.7, 180), (0.75, 190),
    (0.8, 200), (1.0, 236), (1.25, 265), (1.5, 300), (1.75, 335), (2.0, 375), (2.5, 450), (3.0, 500), (3.5, 560),
    (4.0, 600), (4.5, 670), (5.0, 710), (5.5, 750), (6.0, 800),
];
/// TD1 of the other tolerance grades as a part of grade 6.
pub const MINOR_GRADE_FACTOR: &[(i64, f64)] = &[(4, 0.63), (5, 0.8), (6, 1.0), (7, 1.25), (8, 1.6)];
pub const FORMING_PILOT_BAND: f64 = 0.25;
/// The tap starts at the R plane above the entry: at least this clearance or the tap radius.
pub const TAP_APPROACH_MM: f64 = 3.0;
/// A mill with no recorded rigid tapping capability taps with this assumed value (B1 reads it).
pub const ASSUMED_RIGID_TAPPING: &str = "full_retract_peck";
pub const ENTRY_TOLERANCE_MM: f64 = 0.05;

/// `step_parser.METRIC_THREADS` (private copy: the module is not in the port scope): size, pitch, tap drill.
const METRIC_THREADS: &[(&str, f64, f64)] = &[
    ("M2", 0.4, 1.6), ("M2.5", 0.45, 2.05), ("M3", 0.5, 2.5), ("M4", 0.7, 3.3), ("M5", 0.8, 4.2), ("M6", 1.0, 5.0),
    ("M8", 1.25, 6.8), ("M10", 1.5, 8.5), ("M12", 1.75, 10.2), ("M14", 2.0, 12.0), ("M16", 2.0, 14.0),
    ("M20", 2.5, 17.5), ("M24", 3.0, 21.0), ("M30", 3.5, 26.5),
];

fn metric_row(size: &str) -> Option<(f64, f64)> {
    METRIC_THREADS.iter().find(|(s, _, _)| *s == size).map(|(_, p, d)| (*p, *d))
}

fn lead_threads(kind: &str) -> Option<f64> {
    ASSUMED_LEAD_THREADS.iter().find(|(k, _)| *k == kind).map(|(_, v)| *v)
}

fn tap_order(through: bool) -> &'static [&'static str] {
    if through {
        TAP_ORDER_THROUGH
    } else {
        TAP_ORDER_BLIND
    }
}

fn opt(x: Option<f64>) -> Value {
    x.map(num_f).unwrap_or(Value::Null)
}

/// `_positive` of a Python float (or None).
fn pos(x: Option<f64>) -> Option<f64> {
    x.filter(|v| v.is_finite() && *v > 0.0)
}

fn with(thread: &Value, entries: &[(&str, Value)]) -> Value {
    let mut map = as_dict(thread).cloned().unwrap_or_default();
    for (k, v) in entries {
        map.insert((*k).to_string(), v.clone());
    }
    Value::Object(map)
}

fn item<'a>(d: &'a Value, key: &str) -> ScResult<&'a Value> {
    as_dict(d).and_then(|m| m.get(key)).ok_or_else(|| ScError::key_error(py_repr(&json!(key))))
}

fn as_dict_mut(v: &mut Value) -> Option<&mut Dict> {
    match v {
        Value::Object(map) => Some(map),
        _ => None,
    }
}

fn thread_re() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"^M(\d+(?:\.\d+)?)(?:\s*[X×]\s*(\d+(?:\.\d+)?))?$").unwrap())
}

fn tolerance_re() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"^\s*([4-8])\s*([GH])\s*$").unwrap())
}

// py: backend/app/services/milling_tapping.py::metric_thread @ 5f064cbaf1ed
pub fn metric_thread(size: &Value, pitch: &Value) -> ScResult<(f64, f64)> {
    let text = py_str(size).trim().to_uppercase();
    let caps = thread_re()
        .captures(&text)
        .ok_or_else(|| ScError::value_error(format!("Unsupported metric thread designation: {}.", py_str(size))))?;
    let pitch = number(pitch, "thread pitch", true)?;
    if let Some(given) = caps.get(2) {
        if (given.as_str().parse::<f64>().unwrap_or(f64::NAN) - pitch).abs() > 1e-6 {
            return Err(ScError::value_error("The pitch differs from the thread designation."));
        }
    }
    Ok((caps[1].parse::<f64>().unwrap_or(f64::NAN), pitch))
}

// py: backend/app/services/milling_tapping.py::tap_kind @ 0ba0aca3aaea
/// The tap type as a key (`spiral_point`, `spiral_flute`, `forming`, `machine`, `hand`), else None.
pub fn tap_kind(value: &Value) -> Option<&'static str> {
    // `re.sub(r"[\s_-]+", " ", ...)` changes no word that the tests look for, so the text is the stripped lower text.
    let text = py_str(or(value, &json!(""))).trim().to_lowercase();
    if text.is_empty() {
        return None;
    }
    if text.contains("point") || text.contains("gun") {
        return Some("spiral_point");
    }
    if text.contains("spiral") || text.contains("helical") {
        return Some("spiral_flute");
    }
    if text.contains("form") || text.contains("roll") || text.contains("fluteless") {
        return Some("forming");
    }
    if text.contains("hand") {
        return Some("hand");
    }
    if text.contains("machine") || text.contains("straight") {
        return Some("machine");
    }
    None
}

// py: backend/app/services/milling_tapping.py::_positive @ 717173db962a
pub fn _positive(value: &Value) -> Option<f64> {
    // py-suspect-ok
    py_float(value).ok().filter(|v| v.is_finite() && *v > 0.0)
}

// py: backend/app/services/milling_tapping.py::standard_pilot @ 34f48706f406
/// The pilot hole of a metric thread: the coarse tap drill of the table (D - P), a forming tap D - 0.45 P.
/// Python default: `kind=None`.
pub fn standard_pilot(diameter: f64, pitch: f64, kind: Option<&str>) -> f64 {
    if kind == Some("forming") {
        return py_round(diameter - 0.45 * pitch, 2);
    }
    if let Some((row_pitch, drill)) = metric_row(&format!("M{}", fmt_g(diameter))) {
        if drill != 0.0 && (row_pitch - pitch).abs() <= 1e-6 {
            return drill;
        }
    }
    py_round(diameter - pitch, 2)
}

// py: backend/app/services/milling_tapping.py::minor_band @ 1e17a50d6cd5
/// (smallest, largest) minor diameter of an internal metric thread of the class `tolerance` (6H when not known):
/// D1 = D - 1.082532 P, plus the fundamental deviation of the position, plus TD1 of the grade.
/// Python default: `tolerance=None` (pass `&Value::Null`).
pub fn minor_band(diameter: f64, pitch: f64, tolerance: &Value) -> (f64, f64) {
    let text = py_str(or(tolerance, &json!(ASSUMED_TOLERANCE))).to_uppercase();
    let (grade, position) = match tolerance_re().captures(&text) {
        Some(caps) => (caps[1].parse::<i64>().unwrap_or(6), caps[2].to_string()),
        None => (6, "H".to_string()),
    };
    let key = py_round(pitch, 3);
    let td1: f64 = match MINOR_TD1_GRADE6_UM.iter().find(|(p, _)| *p == key) {
        Some((_, um)) => *um as f64,
        None => {
            if pitch < 1.0 {
                433.0 * pitch - 190.0 * pitch.powf(1.22)
            } else {
                230.0 * pitch.powf(0.7)
            }
        }
    };
    let deviation = if position == "G" { (15.0 + 11.0 * pitch) / 1000.0 } else { 0.0 };
    let low = diameter - 1.082532 * pitch + deviation;
    let factor = MINOR_GRADE_FACTOR.iter().find(|(g, _)| *g == grade).map(|(_, f)| *f).unwrap_or(1.0);
    (py_round(low, 4), py_round(low + td1 * factor / 1000.0, 4))
}

// py: backend/app/services/milling_tapping.py::pilot_refusal @ 1b7b026b0920
/// Why the pilot hole `drill` does not fit this tap: None when it fits. A cutting tap: the hole is inside the minor
/// diameter band of the thread class. A forming tap: its own pilot within `FORMING_PILOT_BAND` of the band.
/// Python default: `tolerance=None` (pass `&Value::Null`).
pub fn pilot_refusal(tap: &Value, drill: &Value, tolerance: &Value) -> Option<String> {
    let (diameter, pitch) = (_positive(get(tap, "diameter_mm")), _positive(get(tap, "pitch_mm")));
    let (drill, diameter, pitch) = match (_positive(drill), diameter, pitch) {
        (Some(a), Some(b), Some(c)) => (a, b, c),
        _ => return None,
    };
    let (low, high) = minor_band(diameter, pitch, or(tolerance, get(tap, "tolerance")));
    if get_str(tap, "tap_type") == Some("forming") {
        let pilot =
            _positive(get(tap, "tap_drill_mm")).unwrap_or_else(|| standard_pilot(diameter, pitch, Some("forming")));
        let band = FORMING_PILOT_BAND * (high - low);
        if (drill - pilot).abs() > band + 1e-6 {
            // Rust `{:.2}` and Python `:.2f` both round the exact binary value.
            return Some(format!(
                "the forming tap needs a Ø{} mm pilot hole (± {:.2} mm), the plan drills Ø{} mm",
                fmt_g(pilot),
                band,
                fmt_g(drill)
            ));
        }
        return None;
    }
    if drill < low - 1e-6 || drill > high + 1e-6 {
        let class = py_str(or(or(tolerance, get(tap, "tolerance")), &json!(ASSUMED_TOLERANCE)));
        return Some(format!(
            "the plan drills Ø{} mm; the pilot hole of this thread is Ø{:.3} to Ø{:.3} mm (minor diameter {})",
            fmt_g(drill),
            low,
            high,
            class
        ));
    }
    None
}

// py: backend/app/services/milling_tapping.py::tap_values @ 57340e21cc76
/// The values of a machine tap from its record (a store item, its tool type or a catalogue row), with the assumed
/// values for what it does not record, listed in `assumed`. None: no metric thread size and pitch.
pub fn tap_values(specs: Option<&Value>) -> ScResult<Option<Value>> {
    let empty = json!({});
    let specs = specs.filter(|s| truthy(s)).unwrap_or(&empty);
    let thread = or(get(specs, "thread"), get(specs, "size")).clone();
    let mut pitch = _positive(or(get(specs, "pitch_mm"), get(specs, "pitch")));
    if pitch.is_none() && truthy(&thread) {
        pitch = metric_row(&py_str(&thread).trim().to_uppercase()).and_then(|(p, _)| pos(Some(p)));
    }
    let (diameter, pitch) = match metric_thread(&thread, &opt(pitch)) {
        Ok(v) => v,
        Err(ScError::TypeError(_)) | Err(ScError::ValueError(_)) => return Ok(None),
        Err(e) => return Err(e),
    };
    let kind = tap_kind(get(specs, "tap_type"));
    let mut assumed: Vec<&str> = vec![];
    let mut hand = py_str(or(get(specs, "hand"), &json!(""))).trim().to_lowercase();
    if hand.is_empty() {
        hand = "right".into();
        assumed.push("hand");
    }
    let pilot = match _positive(get(specs, "tap_drill_mm")) {
        Some(p) => p,
        None => {
            assumed.push("tap_drill_mm");
            standard_pilot(diameter, pitch, kind)
        }
    };
    let mut lead = _positive(get(specs, "lead_length_mm"));
    if lead.is_none() {
        if let Some(threads) = kind.and_then(lead_threads) {
            lead = Some(py_round(threads * pitch, 3));
            assumed.push("lead_length_mm");
        }
    }
    let mut tolerance = py_str(or(get(specs, "tolerance"), &json!(""))).trim().to_string();
    if tolerance.is_empty() {
        tolerance = ASSUMED_TOLERANCE.into();
        assumed.push("tolerance");
    }
    let mut depth = _positive(or(get(specs, "max_thread_depth_mm"), get(specs, "max_depth_mm")));
    let overall = _positive(get(specs, "overall_length_mm"));
    let shank = _positive(or(get(specs, "shank_diameter_mm"), get(specs, "shank_mm")));
    if let (None, Some(overall), Some(shank)) = (depth, overall, shank) {
        if shank < pilot - 1e-6 {
            // A reduced-shank tap (DIN 376 type): the shank is smaller than the tap drill, so it follows the tap into
            // the tapped hole. The tap reaches its overall length less the length that the holder grips.
            let grip = match _positive(get(specs, "holder_grip_mm")) {
                Some(g) => g,
                None => {
                    assumed.push("holder_grip_mm");
                    ASSUMED_TAP_HOLDER_GRIP_MM
                }
            };
            if overall > grip {
                depth = Some(py_round(overall - grip, 3));
            }
        }
    }
    let mut depth = match depth {
        Some(d) => d,
        None => {
            // A shank as wide as the thread (DIN 371 type) stops at the hole: the usual reach of such a tap.
            assumed.push("depth_mm");
            py_round(ASSUMED_TAP_DEPTH_RATIO * diameter, 3)
        }
    };
    let flutes: i64 = match _positive(or(get(specs, "flutes"), get(specs, "num_flutes"))) {
        Some(f) => py_int(f)?,
        None => {
            assumed.push("flutes");
            ASSUMED_TAP_FLUTES
        }
    };
    if let Some(overall) = overall {
        // The tap cannot tap deeper than it is long.
        depth = py_min2(depth, overall);
    }
    let hand = if ["r", "rh", "right"].contains(&hand.as_str()) { "right".to_string() } else { hand };
    let mut out = json!({
        "thread": format!("M{}", fmt_g(diameter)), "diameter_mm": diameter, "pitch_mm": pitch,
        "tap_type": kind.map(|k| json!(k)).unwrap_or(Value::Null),
        "hand": hand, "tap_drill_mm": pilot, "lead_length_mm": opt(lead),
        "tolerance": tolerance, "depth_mm": depth, "flutes": flutes, "tool_material": get(specs, "tool_material").clone(),
    });
    let map = as_dict_mut(&mut out).unwrap();
    if _positive(get(specs, "max_rpm")).is_some() {
        map.insert("max_rpm".into(), get(specs, "max_rpm").clone());
    }
    map.insert("assumed".into(), json!(assumed));
    Ok(Some(out))
}

// py: backend/app/services/milling_tapping.py::thread_words @ c6e76304bd56
pub fn thread_words(thread: &Value) -> String {
    // py-suspect-ok
    match thread_size(thread) {
        (Some(d), Some(p)) if d != 0.0 && p != 0.0 => format!("M{} x {}", fmt_g(d), fmt_g(p)),
        _ => py_str(or(get(thread, "size"), &json!("thread"))),
    }
}

// py: backend/app/services/milling_tapping.py::thread_size @ 8e8998bba7ac
/// (nominal diameter, pitch) of a plan thread: its size and pitch, else the coarse pitch of the size.
pub fn thread_size(thread: &Value) -> (Option<f64>, Option<f64>) {
    let size = py_str(or(or(get(thread, "size"), get(thread, "thread_size")), &json!("")))
        .trim()
        .to_uppercase()
        .replace(' ', "");
    let mut pitch = _positive(or(get(thread, "thread_pitch"), get(thread, "pitch")));
    if pitch.is_none() {
        let first = size.split('X').next().unwrap_or("");
        pitch = metric_row(first).and_then(|(p, _)| pos(Some(p)));
    }
    match metric_thread(&json!(size), &opt(pitch)) {
        Ok((d, p)) => (Some(d), Some(p)),
        // metric_thread raises only ValueError or TypeError here.
        Err(_) => match (_positive(get(thread, "diameter")), pitch) {
            (Some(d), Some(p)) => (Some(d), Some(p)),
            _ => (None, None),
        },
    }
}

// py: backend/app/services/milling_tapping.py::tap_reach_needed @ 2336ab070fe2
/// How deep the tap tip goes below the thread entry: the full thread and the lead (chamfer) of the tap.
pub fn tap_reach_needed(thread: &Value, lead: Option<f64>) -> f64 {
    // py-suspect-ok
    let depth = or_num(or_num(_positive(get(thread, "depth")), _positive(get(thread, "hole_depth"))), Some(0.0)).unwrap();
    depth + or_num(lead, Some(0.0)).unwrap()
}

// py: backend/app/services/milling_tapping.py::blind_thread_depth @ adf6dee83891
/// The full thread depth that a tap cuts in a blind hole of `hole_depth`. None: the hole is too short for a thread.
/// The arguments are the values that Python passes to `_positive`. Python defaults: `diameter=None`, `lead=None`.
pub fn blind_thread_depth(
    hole_depth: Option<f64>,
    pitch: Option<f64>,
    diameter: Option<f64>,
    lead: Option<f64>,
) -> Option<f64> {
    let (hole, pitch) = match (pos(hole_depth), pos(pitch)) {
        (Some(h), Some(p)) => (h, p),
        _ => return None,
    };
    let lead_mm = pos(lead).unwrap_or(BLIND_LEAD_THREADS * pitch);
    let mut depth = hole - lead_mm - BLIND_TIP_CLEARANCE_THREADS * pitch;
    if let Some(reach) = standard_thread_reach(diameter, Some(pitch), false) {
        depth = py_min2(depth, reach);
    }
    if depth > 1e-6 {
        Some(py_round(depth, 3))
    } else {
        None
    }
}

// py: backend/app/services/milling_tapping.py::standard_thread_reach @ a08d8bb9e896
/// The deepest full thread of a standard machine tap less its lead (the tap type of the hole). None: no diameter
/// or pitch.
pub fn standard_thread_reach(diameter: Option<f64>, pitch: Option<f64>, through: bool) -> Option<f64> {
    let (diameter, pitch) = match (pos(diameter), pos(pitch)) {
        (Some(d), Some(p)) => (d, p),
        _ => return None,
    };
    let lead = lead_threads(tap_order(through)[0]).unwrap() * pitch;
    Some(py_round(ASSUMED_TAP_DEPTH_RATIO * diameter - lead, 3))
}

// py: backend/app/services/milling_tapping.py::own_depth @ 2c8c095d0a39
/// A thread with a depth of its own (the classifier or the customer): shorter than its hole by more than one pitch.
pub fn own_depth(thread: &Value) -> bool {
    let (hole, depth) = (_positive(get(thread, "hole_depth")), _positive(get(thread, "depth")));
    let margin = py_max2(or_num(thread_size(thread).1, Some(0.0)).unwrap(), 1e-3);
    match depth {
        None => false,
        Some(d) => hole.map_or(true, |h| d < h - margin),
    }
}

/// True when the far end of a threaded hole breaks open into free space — either a two-sided
/// through hole (`through`) or a single-wall cross-hole opening into an internal bore/cavity
/// (`through_wall` / `far_end_open`).
pub fn thread_is_open_exit(thread: &Value) -> bool {
    truthy(get(thread, "through"))
        || truthy(get(thread, "through_wall"))
        || truthy(get(thread, "far_end_open"))
}

// py: backend/app/services/milling_tapping.py::made_thread @ ec466889981f
/// The thread as the tap makes it (d2o#2061). `tap`: the tap of the plan (B6, d2o#2122 open 2): an assumed depth is
/// at most what this tap reaches less its lead. Python default: `tap=None`.
pub fn made_thread(thread: &Value, tap: Option<&Value>) -> ScResult<Value> {
    let hole = match _positive(get(thread, "hole_depth")) {
        Some(h) if !own_depth(thread) => h,
        _ => return Ok(thread.clone()),
    };
    let (diameter, pitch) = thread_size(thread);
    let tap = tap.filter(|t| truthy(t));
    if let Some(tm) = tap.filter(|t| crate::milling_thread_mill::is_thread_mill(t)) {
        // Helical thread milling has zero tap-lead chamfer penalty: thread up to hole_depth (clamped by cutter reach).
        let reach = [
            _positive(get(tm, "flute_mm")),
            _positive(get(tm, "reach_mm")),
            _positive(get(tm, "cutting_length_mm")),
        ]
        .into_iter()
        .flatten()
        .reduce(py_min2);
        let target = match reach {
            Some(r) if hole > r + 1e-3 => py_round(r, 3),
            _ => hole,
        };
        return Ok(if _positive(get(thread, "depth")) != Some(target) {
            with(thread, &[("depth", num_f(target))])
        } else {
            thread.clone()
        });
    }
    let through = thread_is_open_exit(thread);
    let limit = if tap.is_some() { tap_thread_reach(tap, pitch, through) } else { None };
    if through {
        let mut reach = standard_thread_reach(diameter, pitch, true);
        if let Some(limit) = limit {
            reach = Some(match reach {
                Some(r) => py_min2(r, limit),
                None => limit,
            });
        }
        return Ok(match reach {
            Some(r) if !(hole <= r + 1e-3) => with(thread, &[("depth", num_f(r)), ("depth_assumed", json!(true))]),
            _ => {
                if _positive(get(thread, "depth")) != Some(hole) {
                    with(thread, &[("depth", num_f(hole))])
                } else {
                    thread.clone()
                }
            }
        });
    }
    let mut tap_lead = None;
    if let Some(tap) = tap {
        tap_lead = _positive(get(tap, "lead_length_mm"));
        if tap_lead.is_none() && pitch.is_some() {
            if let Some(threads) = get_str(tap, "tap_type").and_then(lead_threads) {
                tap_lead = Some(threads * pitch.unwrap());
            }
        }
    }
    let mut made = blind_thread_depth(Some(hole), pitch, diameter, tap_lead);
    if let (Some(m), Some(limit)) = (made, limit) {
        if m != 0.0 && limit > 1e-6 {
            made = Some(py_round(py_min2(m, limit), 3));
        }
    }
    Ok(match made {
        Some(m) if m != 0.0 => with(thread, &[("depth", num_f(m)), ("depth_assumed", json!(true))]),
        _ => thread.clone(),
    })
}

// py: backend/app/services/milling_tapping.py::tap_thread_reach @ 5df76e628eb9
/// The deepest full thread that this tap cuts: its reach (the shorter of its flute and its reach below the holder)
/// less its lead. None: the tap records no reach.
pub fn tap_thread_reach(tap: Option<&Value>, pitch: Option<f64>, through: bool) -> Option<f64> {
    let tap = tap.filter(|t| truthy(t))?;
    let values: Vec<f64> =
        [_positive(get(tap, "flute_mm")), _positive(get(tap, "reach_mm"))].into_iter().flatten().collect();
    let pitch = pos(pitch);
    if values.is_empty() || pitch.is_none() {
        return None;
    }
    let pitch = pitch.unwrap();
    let lead = match _positive(get(tap, "lead_length_mm")) {
        Some(l) => l,
        None => {
            let kind =
                get_str(tap, "tap_type").filter(|k| lead_threads(k).is_some()).unwrap_or(tap_order(through)[0]);
            lead_threads(kind).unwrap() * pitch
        }
    };
    Some(py_round(values.iter().copied().reduce(py_min2).unwrap() - lead, 3))
}

// py: backend/app/services/milling_tapping.py::blind_tip_refusal @ 9aa9ae6b5b27
/// Why a tap of this lead cannot cut this blind thread: the thread, the lead and the clearance below the tip need a
/// deeper hole.
pub fn blind_tip_refusal(thread: &Value, lead: Option<f64>) -> Option<String> {
    if thread_is_open_exit(thread) {
        if let (Some(clear), Some(hole), Some(depth), Some(lead)) = (
            _positive(get(thread, "far_clearance_mm")),
            _positive(get(thread, "hole_depth")),
            _positive(get(thread, "depth")),
            pos(lead),
        ) {
            let protrusion = depth + lead - hole;
            if protrusion > clear - 1e-3 {
                return Some(format!(
                    "{}: the tap tip protrudes {} mm into the internal cavity, which has only {} mm clearance.",
                    thread_words(thread),
                    fmt_g(py_round(protrusion, 3)),
                    fmt_g(py_round(clear, 3)),
                ));
            }
        }
        return None;
    }
    let (hole, depth, lead) = (_positive(get(thread, "hole_depth")), _positive(get(thread, "depth")), pos(lead));
    let pitch = thread_size(thread).1;
    let (hole, pitch) = match (hole, pitch) {
        (Some(h), Some(p)) => (h, p),
        _ => return None,
    };
    let depth = match depth {
        None => {
            return Some(format!("{}: the {} mm blind hole is too short for a thread.", thread_words(thread), fmt_g(hole)))
        }
        Some(d) => d,
    };
    let lead = lead?;
    let needed = py_round(depth + lead + BLIND_TIP_CLEARANCE_THREADS * pitch, 3);
    if needed > hole + 1e-3 {
        return Some(format!(
            "{}: a {} mm thread needs a {} mm deep hole with this tap (lead {} mm, {} mm below the tip); the hole is {} mm deep.",
            thread_words(thread),
            fmt_g(depth),
            fmt_g(needed),
            fmt_g(lead),
            fmt_g(BLIND_TIP_CLEARANCE_THREADS * pitch),
            fmt_g(hole)
        ));
    }
    None
}

// py: backend/app/services/milling_tapping.py::tap_refusal @ 58f036a66976
/// Why this tap cannot tap this thread: None when it can, "" when it is a tap of another size (no reason to give),
/// else the reason in the customer's words. Python defaults: `iso=None`, `owned=True`.
pub fn tap_refusal(tap: &Value, thread: &Value, iso: Option<&str>, owned: bool) -> ScResult<Option<String>> {
    let (diameter, pitch) = thread_size(thread);
    let (tap_d, tap_p) = (_positive(get(tap, "diameter_mm")), _positive(get(tap, "pitch_mm")));
    let (diameter, pitch, tap_d, tap_p) = match (diameter, pitch, tap_d, tap_p) {
        (Some(a), Some(b), Some(c), Some(d)) if a != 0.0 && b != 0.0 => (a, b, c, d),
        _ => return Ok(Some(String::new())),
    };
    if (tap_d - diameter).abs() > 1e-3 || (tap_p - pitch).abs() > 1e-6 {
        return Ok(Some(String::new()));
    }
    let words = thread_words(thread);
    let right = |v: &Value| ["right", "rh", "r"].contains(&py_str(or(v, &json!("right"))).to_lowercase().as_str());
    let starts = or(get(thread, "starts"), &json!(1)).clone();
    if !right(get(thread, "hand")) || py_int_of(&starts)? != 1 {
        return Ok(Some(format!("{words}: we tap right-hand single-start threads only.")));
    }
    if !right(get(tap, "hand")) {
        return Ok(Some(String::new()));
    }
    let kind = get(tap, "tap_type");
    let through = thread_is_open_exit(thread);
    if !str_in(kind, tap_order(through)) {
        if kind.as_str() == Some("spiral_point") && !through {
            return Ok(Some(format!("{words}: a spiral point tap pushes the chips into the blind hole.")));
        }
        return Ok(Some(String::new()));
    }
    if kind.as_str() == Some("forming") && (!owned || !iso.map_or(false, |i| FORMING_GROUPS.contains(&i))) {
        return Ok(Some(String::new()));
    }
    if let Some(pilot) = pilot_refusal(tap, get(thread, "drill_mm"), get(thread, "thread_class")) {
        if !pilot.is_empty() {
            return Ok(Some(format!("{words}: {pilot}.")));
        }
    }
    let class = get(thread, "thread_class");
    if truthy(class) && truthy(get(tap, "tolerance")) && py_str(class) != py_str(get(tap, "tolerance")) {
        return Ok(Some(format!("{words}: no tap of the tolerance class {}.", py_str(class))));
    }
    let needed = tap_reach_needed(thread, _positive(get(tap, "lead_length_mm")));
    let reaches: Vec<f64> =
        [_positive(get(tap, "flute_mm")), _positive(get(tap, "reach_mm"))].into_iter().flatten().collect();
    if let Some(reach) = reaches.iter().copied().reduce(py_min2) {
        if reach < needed - 1e-6 {
            let listed: Vec<String> = as_list(or(get(tap, "assumed"), &json!([]))).iter().map(py_str).collect();
            let assumed = if listed.iter().any(|k| k == "depth_mm" || k == "holder_grip_mm") { " (assumed)" } else { "" };
            return Ok(Some(format!(
                "{words}: the tap reaches {} mm{assumed}; the thread and the tap lead need {} mm.",
                fmt_g(reach),
                fmt_g(needed)
            )));
        }
    }
    let mut lead = _positive(get(tap, "lead_length_mm"));
    if lead.is_none() {
        if let Some(threads) = kind.as_str().and_then(lead_threads) {
            lead = Some(threads * pitch);
        }
    }
    Ok(blind_tip_refusal(thread, lead))
}

// py: backend/app/services/milling_tapping.py::tap_stroke @ c143a50175cf
/// The travel of the tap from the R plane: the clearance, the thread and the lead of the tap.
pub fn tap_stroke(diameter: f64, depth: f64, lead: Option<f64>) -> f64 {
    // py-suspect-ok
    py_max2(TAP_APPROACH_MM, diameter / 2.0) + py_max2(depth, 0.0) + or_num(lead, Some(0.0)).unwrap()
}

// py: backend/app/services/milling_tapping.py::thread_through @ 2624713add99
/// A thread of a through hole: the hole's own mark, else its depth is the part's extent along its axis. Not known:
/// a blind hole (a spiral flute tap cuts both).
pub fn thread_through(hole: Option<&Value>, box_: Option<&Value>) -> ScResult<bool> {
    let empty = json!({});
    let hole = hole.filter(|h| truthy(h)).unwrap_or(&empty);
    if let Value::Bool(through) = get(hole, "through") {
        return Ok(*through);
    }
    let axis = if is_dict(get(hole, "axis")) { get(hole, "axis") } else { &empty };
    let mut values: Vec<(&str, f64)> = vec![];
    for key in ["x", "y", "z"] {
        // `float(axis.get(key) or 0)` raises for a text that is no number, as in Python.
        let raw = py_float(or(get(axis, key), &json!(0)))?.abs();
        values.push((key, or_num(pos(Some(raw)), Some(0.0)).unwrap().abs()));
    }
    let name = if values.iter().any(|(_, v)| *v != 0.0) {
        // `max(values, key=values.get)`: the first key of the largest value.
        let mut best = values[0];
        for entry in &values[1..] {
            if entry.1 > best.1 {
                best = *entry;
            }
        }
        Some(best.0)
    } else {
        None
    };
    let depth = _positive(get(hole, "depth"));
    let box_ = box_.filter(|b| truthy(b)).unwrap_or(&empty);
    let extent = name.and_then(|name| {
        let high = py_float(item(box_, &format!("{name}_max")).ok()?).ok()?;
        let low = py_float(item(box_, &format!("{name}_min")).ok()?).ok()?;
        Some(high - low)
    });
    Ok(match (depth, extent) {
        (Some(d), Some(e)) if e != 0.0 => d >= e - 0.1,
        _ => false,
    })
}

// py: backend/app/services/milling_tapping.py::tap_rank @ 9af08882fb85
pub fn tap_rank(kind: Option<&str>, through: bool) -> i64 {
    // py-suspect-ok
    let order = tap_order(through);
    kind.and_then(|k| order.iter().position(|o| *o == k)).unwrap_or(order.len()) as i64
}

// py: backend/app/services/milling_tapping.py::tap_cutting @ 6f9afe9ad92c
/// (the cutting data of a tap, the assumed fields): the grade table (`tap_grade`) and then the group table (`tap`) of
/// the CNC milling row by the tap's assembly or tool material (`keys`), else `ASSUMED_TAP_CUTTING`.
/// Python defaults: `keys=()`, `group=None`.
pub fn tap_cutting(cutting: Option<&Value>, keys: &[Value], group: Option<&str>) -> ScResult<(Value, Vec<String>)> {
    let empty = json!({});
    let cutting = cutting.filter(|c| truthy(c)).unwrap_or(&empty);
    let group_table = or(get(cutting, "tap"), &empty);
    let grade_table = or(get(cutting, "tap_grade"), &empty);
    let keys: Vec<&Value> = keys.iter().filter(|k| truthy(k)).collect();
    let mut found: Option<Value> = None;
    'tables: for table in [grade_table, group_table] {
        for key in &keys {
            if let Some(k) = key.as_str() {
                let entry = get(table, k);
                if is_dict(entry) {
                    found = Some(entry.clone());
                    break 'tables;
                }
            }
        }
    }
    let cut = found.filter(|c| truthy(c)).unwrap_or_else(|| json!({}));
    if _positive(get(&cut, "vc_m_min")).is_some() {
        return Ok((cut, vec![]));
    }
    let wanted = group.unwrap_or("");
    let speed =
        ASSUMED_TAP_CUTTING.iter().find(|(g, _)| *g == wanted).map(|(_, v)| *v).unwrap_or(ASSUMED_TAP_CUTTING_OTHER);
    let mut map = as_dict(&cut).cloned().unwrap_or_default();
    map.insert("vc_m_min".into(), num_f(speed));
    Ok((Value::Object(map), vec!["vc_m_min".to_string()]))
}

// py: backend/app/services/milling_tapping.py::tapping_seconds @ a0a2b5e6d3e0
/// The time of one rigid tapping cycle: the spindle speed of the cutting speed (at most the limits), the feed of one
/// pitch for each turn, in and out at that feed over `stroke`, each peck from the R plane.
/// Python defaults: `max_rpm=None`, `max_feed_mm_min=None`, `peck_mm=None`.
pub fn tapping_seconds(
    diameter: f64,
    pitch: f64,
    stroke: f64,
    vc_m_min: f64,
    max_rpm: Option<f64>,
    max_feed_mm_min: Option<f64>,
    peck_mm: Option<f64>,
) -> ScResult<Value> {
    let mut limit = max_rpm;
    if num_truthy(max_feed_mm_min) {
        let by_feed = max_feed_mm_min.unwrap() / pitch;
        limit = Some(if num_truthy(limit) { py_min2(limit.unwrap(), by_feed) } else { by_feed });
    }
    let mut rpm = 1000.0 * vc_m_min / (std::f64::consts::PI * diameter);
    if num_truthy(limit) {
        rpm = py_min2(rpm, py_floor(limit.unwrap())? as f64);
    }
    let rpm = std::cmp::max(py_round0(rpm)?, 1);
    let feed = rpm as f64 * pitch;
    let travel = if num_truthy(peck_mm) && stroke > peck_mm.unwrap() {
        _levels(stroke, peck_mm.unwrap())?.iter().fold(0.0f64, |acc, level| acc + 2.0 * level)
    } else {
        2.0 * stroke
    };
    Ok(json!({"rpm": rpm, "feed_mm_min": feed, "seconds": travel / feed * 60.0}))
}

// py: backend/app/services/milling_tapping.py::_levels @ 28fbfc0ae528
pub fn _levels(stroke: f64, step: f64) -> ScResult<Vec<f64>> {
    // py-suspect-ok
    let count = py_ceil(stroke / step - 1e-9)?;
    Ok((1..=count).map(|index| py_min2(step * index as f64, stroke)).collect())
}

// py: backend/app/services/milling_tapping.py::rigid_tapping @ cbde4fbee3e5
pub fn rigid_tapping(machine: &Value) -> Value {
    // py-suspect-ok
    or(get(machine, "rigid_tapping"), &json!(ASSUMED_RIGID_TAPPING)).clone()
}

// py: backend/app/services/milling_tapping.py::tap_path @ 0094d1bc6e89
pub fn tap_path(
    generator: &mut MathematicalProgram,
    selector: &Value,
    thread: &Value,
    wanted: Option<&StrSet>,
) -> ScResult<Value> {
    let original_thread = thread;
    let thread = made_thread(thread, None)?;
    let machine = generator.machine.clone();
    let capability = rigid_tapping(&machine);
    let (diameter, pitch) = metric_thread(get(&thread, "size"), get(&thread, "thread_pitch"))?;
    if get(&thread, "confirmed") == &Value::Bool(false) {
        return Err(ScError::value_error("Confirm the thread requirement before tapping."));
    }
    if !py_eq(get(&thread, "starts"), &json!(1)) {
        return Err(ScError::value_error("The milling plan needs a right-hand single-start thread."));
    }
    let hand_is_right = str_in(get(&thread, "hand"), &["right", "RH", "r"]) || get(&thread, "hand").is_null();
    if !hand_is_right {
        // Rigid tapping supports right-hand threads only; fall back to helical thread milling
        // ONLY when a real compatible thread mill exists in the active tool crib.
        if let Ok(native) = crate::milling_thread_mill::thread_mill_path(generator, selector, original_thread, wanted) {
            return Ok(native);
        }
        return Err(ScError::value_error("The milling plan needs a right-hand single-start thread."));
    }
    let selector_text = py_str(selector);
    let pilot = generator.pilot_holes.get(&(selector_text.clone(), py_str(get(&thread, "hole_id")))).copied();
    let (x, y, pilot_d, pilot_top, pilot_bottom) = match pilot {
        Some(p) => p,
        None => return Err(ScError::value_error("The milling plan has no pilot hole before the tap in this setup.")),
    };
    if (x - py_float(item(&thread, "cx")?)?).abs() > 0.001
        || (y - py_float(item(&thread, "cy")?)?).abs() > 0.001
        || (pilot_d - number(get(&thread, "drill_mm"), "tap drill diameter", true)?).abs() > 0.001
    {
        return Err(ScError::value_error("The pilot hole differs from the thread position or drill size."));
    }
    let mut entry = match get(&thread, "entry_plane_mm") {
        Value::Null => {
            // Only a through hole spanning the full section establishes both ends without an axial range.
            let hole = py_float(or(get(&thread, "hole_depth"), &json!(0)))?;
            if !truthy(get(&thread, "through")) || ((pilot_top - pilot_bottom) - hole).abs() > 0.01 {
                return Err(ScError::value_error("The thread has no measured hole entry plane."));
            }
            pilot_top
        }
        value => py_float(value)?,
    };
    let hole_depth = number(get(&thread, "hole_depth"), "pilot hole depth", true)?;
    let mut depth_value = get(&thread, "depth").clone();
    if depth_value.is_null() && thread_is_open_exit(&thread) {
        depth_value = num_f(hole_depth);
    }
    if depth_value.is_null() {
        // Shallow blind hole where standard tap blind_thread_depth returned None: try helical thread mill fallback.
        if let Ok(native) = crate::milling_thread_mill::thread_mill_path(generator, selector, original_thread, wanted) {
            return Ok(native);
        }
    }
    let depth = number(&depth_value, "full thread depth", true)?;
    if !(0.0 < pilot_d && pilot_d < diameter) {
        return Err(ScError::value_error("The tap requires a pilot smaller than the nominal thread diameter."));
    }
    if depth > hole_depth + 0.001 || entry > pilot_top + ENTRY_TOLERANCE_MM {
        return Err(ScError::value_error("The thread extends beyond the measured pilot hole."));
    }
    if entry > pilot_top {
        entry = pilot_top;
    }
    let group = get(or(&generator.cutting, &json!({})), "_group").clone();
    let mut failures: Vec<String> = vec![];
    let records: Vec<(String, Value)> = generator.records.iter().map(|(k, v)| (k.clone(), v.clone())).collect();
    for (key, row) in records {
        // A catalogue tap (`owned` false) is in the tool scope of the price program only: the release scope has the
        // owned tools (`ProgramInputs(include_catalogue=False)`).
        let qualified = as_list(or(get(&row, "interface_qualified_machines"), &json!([])))
            .iter()
            .any(|m| py_eq(get(m, "machine_id"), get(&machine, "machine_id")));
        if get_str(&row, "tool_type") != Some("tap")
            || get(&row, "eligible_for_current_material") != &Value::Bool(true)
            || wanted.map_or(false, |w| !w.is_empty() && !w.contains(&key))
            || !qualified
        {
            continue;
        }
        let components = or(get(&row, "components"), &NONE);
        let specs =
            or(or(get(&row, "tap_specs"), get(or(get(components, "cutter_tool_item_id"), &NONE), "specs")), &json!({}))
                .clone();
        let values = match tap_values(Some(&specs))? {
            Some(v) => v,
            None => continue,
        };
        let vf = |k: &str| get(&values, k).as_f64().unwrap_or(f64::NAN);
        if !str_in(get(&values, "tap_type"), &["machine", "spiral_flute", "spiral_point", "forming"])
            || get_str(&values, "hand") != Some("right")
            || (py_float(item(&row, "diameter_mm")?)? - diameter).abs() > 0.001
            || (vf("diameter_mm") - diameter).abs() > 0.001
            || (vf("pitch_mm") - pitch).abs() > 1e-6
        {
            continue;
        }
        let tap_type = get_str(&values, "tap_type").unwrap_or("").to_string();
        if !thread_is_open_exit(&thread) && tap_type == "spiral_point" {
            failures.push("The blind hole requires a tap suitable for blind holes.".into());
            continue;
        }
        if tap_type == "forming" && !truthy(as_dict(&row).and_then(|m| m.get("owned")).unwrap_or(&Value::Bool(true))) {
            continue;
        }
        if truthy(get(&thread, "thread_class")) && !py_eq(get(&thread, "thread_class"), get(&values, "tolerance")) {
            failures.push("The tap does not match the specified thread tolerance class.".into());
            continue;
        }
        // One pilot rule with the plan check (tap_refusal): the hole inside the minor diameter band (d2o#2122).
        if let Some(reason) = pilot_refusal(&values, &num_f(pilot_d), get(&thread, "thread_class")).filter(|r| !r.is_empty())
        {
            let mut chars = reason.chars();
            let first = chars.next().map(|c| c.to_uppercase().collect::<String>()).unwrap_or_default();
            failures.push(format!("{first}{}.", chars.as_str()));
            continue;
        }
        let keys = vec![json!(key.clone()), get(&values, "tool_material").clone(), get(&specs, "tool_material").clone()];
        let (cut, cut_assumed) = tap_cutting(Some(&generator.cutting), &keys, group.as_str())?;
        let mut assumed: Vec<Value> = as_list(get(&values, "assumed")).to_vec();
        assumed.extend(cut_assumed.into_iter().map(Value::String));
        if truthy(get(&thread, "depth_assumed")) {
            assumed.push(json!("thread_depth"));
        }
        let lead_value = get(&values, "lead_length_mm");
        if lead_value.is_null() {
            failures.push(format!("Record the lead length of tap {key}."));
            continue;
        }
        let lead = number(lead_value, "tap lead length", true)?;
        let mut tap_depth = depth;
        if truthy(get(&thread, "depth_assumed")) && !thread_is_open_exit(&thread) {
            if let Some(fitted) = blind_thread_depth(Some(hole_depth), Some(pitch), Some(diameter), Some(lead)) {
                tap_depth = py_min2(depth, fitted);
            }
        }
        let tip = entry - tap_depth - lead;
        let through_exit = thread_is_open_exit(&thread) && pilot_bottom <= entry - hole_depth + 0.001;
        // One rule with the plan check (tap_refusal): the thread, the lead and the clearance below the tip in the hole.
        let at_depth = with(&thread, &[("depth", num_f(tap_depth))]);
        let refusal = if through_exit && _positive(get(&thread, "far_clearance_mm")).is_none() {
            None
        } else {
            blind_tip_refusal(&at_depth, Some(lead))
        };
        if let Some(refusal) = refusal.filter(|r| !r.is_empty()) {
            failures.push(refusal.splitn(2, ": ").last().unwrap_or("").to_string());
            continue;
        }
        if !through_exit && tip <= py_max2(pilot_bottom, entry - hole_depth) + 0.001 {
            failures.push("The blind pilot hole has insufficient clearance below the tap tip.".into());
            continue;
        }
        // The flutes go from the hole entry to the tip: the thread and the lead, the rule of the plan check
        // (tap_reach_needed in tap_refusal).
        let reach = tap_reach_needed(&at_depth, Some(lead));
        let stickout = py_float(item(&row, "stickout_mm")?)?;
        let row_reach = if truthy(get(&row, "reach_mm")) { py_float(get(&row, "reach_mm"))? } else { stickout };
        if py_min2(py_min2(py_float(item(&row, "flute_length_mm")?)?, stickout), row_reach) < reach {
            failures.push("The tap cannot reach the thread depth.".into());
            continue;
        }
        let speed = number(item(&cut, "vc_m_min")?, "tap cutting speed", true)?;
        let mut maximum = number(get(&machine, "maximum_spindle_speed_rpm"), "mill spindle limit", true)?;
        if truthy(get(&machine, "max_cutting_feed_mm_min")) {
            maximum = py_min2(maximum, py_float(get(&machine, "max_cutting_feed_mm_min"))? / pitch);
        }
        let holder = get(or(get(&row, "components"), &NONE), "holder_tool_item_id");
        let holder = if is_dict(holder) { holder.clone() } else { json!({}) };
        let holder_limit = get(or(get(&holder, "specs"), &NONE), "max_rpm").clone();
        for limit in [get(&cut, "max_rpm").clone(), get(&specs, "max_rpm").clone(), holder_limit] {
            if !limit.is_null() {
                maximum = py_min2(maximum, number(&limit, "tap spindle limit", true)?);
            }
        }
        let rpm = std::cmp::min(py_round0(1000.0 * speed / (std::f64::consts::PI * diameter))?, py_floor(maximum)?);
        if rpm < 1 {
            return Err(ScError::value_error("The mill cannot hold the pitch at one rpm."));
        }
        let tool = Tool { row: row.clone(), cutter: json!({}), feed: rpm as f64 * pitch, rpm: rpm as f64 };
        let mut path = generator.path("tapping", &selector_text, &tool)?;
        // Start the canned cycle at the safe plane. Q measures travel from the R plane.
        let r = path.safe;
        let mut peck: Option<f64> = None;
        let peck_value = get(&cut, "peck_depth_mm");
        if !peck_value.is_null() {
            let p = number(peck_value, "tap peck depth", true)?;
            if depth <= p {
                peck = None;
            } else if capability.as_str() != Some("full_retract_peck") {
                failures.push("This tap requires full-retract peck tapping on the mill.".into());
                continue;
            } else {
                peck = Some(p);
            }
        }
        path.r#move("rapid", (x, y, r), None, None, None)?;
        let zs = if num_truthy(peck) { levels(r, tip, peck.unwrap())? } else { vec![tip] };
        for z in zs {
            path.r#move("plunge", (x, y, z), None, None, None)?;
            path.r#move("feed", (x, y, r), None, None, None)?;
        }
        let mut native = path.finish()?;
        let mut tapping = json!({
            "hole_id": item(&thread, "hole_id")?.clone(), "pitch_mm": pitch, "peck_mm": opt(peck), "pilot_mm": pilot_d,
            "entry_mm": entry, "exit_mm": entry - hole_depth, "lead_mm": lead,
            "vc_m_min": speed, "tap_type": tap_type, "through": through_exit,
        });
        if !assumed.is_empty() {
            // The values that the tap and the CNC milling row do not record (d2o#2056).
            as_dict_mut(&mut tapping).unwrap().insert("assumed".into(), json!(assumed_words(&assumed)));
        }
        match as_dict_mut(&mut native).and_then(|m| m.get_mut("toolpath")) {
            Some(Value::Object(toolpath)) => {
                toolpath.insert("through".into(), json!(through_exit));
                toolpath.insert("tapping".into(), tapping);
            }
            _ => return Err(ScError::key_error("'toolpath'")),
        }
        return Ok(native);
    }
    // Rigid tapping was refused or no qualified tap exists: fall back to helical thread milling
    // ONLY when a real compatible `thread_mill` exists in `generator.records` (strictly owned-only in release scope).
    if let Ok(native) = crate::milling_thread_mill::thread_mill_path(generator, selector, original_thread, wanted) {
        return Ok(native);
    }
    let reason = failures.first().cloned().unwrap_or_else(|| "no qualified owned machine tap.".to_string());
    Err(ScError::value_error(format!("M{} x {}: {}", fmt_g(diameter), fmt_g(pitch), reason)))
}

// py: backend/app/services/milling_tapping.py::assumed_words @ b4a6fd66ca97
/// The assumed values of a tap in words ("lead by tap type (assumed)"), once each.
pub fn assumed_words(assumed: &[Value]) -> Vec<String> {
    // py-suspect-ok
    let mut seen: Vec<String> = vec![];
    for key in assumed {
        let text = py_str(key);
        if !seen.contains(&text) {
            seen.push(text);
        }
    }
    seen.iter()
        .map(|key| {
            let words =
                ASSUMED_WORDS.iter().find(|(k, _)| k == key).map(|(_, w)| w.to_string()).unwrap_or_else(|| key.clone());
            format!("{words} (assumed)")
        })
        .collect()
}
