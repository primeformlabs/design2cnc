//! Helical thread milling planning, real-crib selection, timing, and helical toolpath synthesis.
//!
//! Strict shop policy:
//! - Rigid tapping remains first priority whenever a real owned/procurable machine tap passes safely.
//! - Helical thread milling is used ONLY as a fallback when rigid tapping is refused (e.g. shallow
//!   blind holes failing `blind_tip_refusal`, missing tap size / fine pitch / M12+ not in crib,
//!   left-hand threads, or hardened `CN-HD` material where single-tooth carbide thread mills are
//!   rated ISO `"H"`) AND a compatible real `thread_mill` exists.
//! - Owned shop crib takes strict priority over procurable catalogue tools.
//! - Procurable catalogue thread mills are eligible ONLY in quoting/pricing scope (when catalogue
//!   tools are included); release scope (`include_catalogue == false`) uses owned shop tools only.
//! - NEVER fabricates non-existent tools.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_math_program::{number, MathematicalProgram, StrSet, Tool};
use crate::milling_tapping::{metric_thread, minor_band, thread_size, thread_words, _positive, ENTRY_TOLERANCE_MM};
use crate::shared::prelude::*;

/// Assumed flute count for a solid-carbide thread mill when the catalogue/store omits `flutes`.
pub const ASSUMED_THREAD_MILL_FLUTES: i64 = 3;
/// Default cutter compensation mode for ClearNC helical thread milling.
pub const ASSUMED_THREAD_MILL_COMP_MODE: &str = "wear";
/// ClearNC minimum radial/diametral clearance between thread mill OD and internal minor/pilot diameter (mm).
pub const THREAD_MILL_CLEARANCE_MM: f64 = 0.05;
/// Above 93% of minor diameter ClearNC emits a tight-clearance warning; prefer smaller when available.
pub const THREAD_MILL_COMFORT_RATIO: f64 = 0.93;
/// ClearNC multi-form fixed-pitch tolerance (mm).
pub const THREAD_MILL_PITCH_TOL_MM: f64 = 0.02;
/// Approach clearance above the hole entry plane (mm).
pub const THREAD_MILL_APPROACH_MM: f64 = 2.0;

/// Assumed cutting speed (m/min) for TiAlN solid-carbide thread mills by CNC material group
/// (mid-range of ClearNC `thread_mill_vc_window`).
pub const ASSUMED_THREAD_MILL_VC: &[(&str, f64)] = &[
    ("CN-AL", 180.0),
    ("CN-CU", 160.0),
    ("CN-PL", 150.0),
    ("CN-ST", 100.0),
    ("CN-SS", 60.0),
    ("CN-HD", 45.0),
    ("CN-GF", 50.0),
];
pub const ASSUMED_THREAD_MILL_VC_OTHER: f64 = 80.0;

/// Assumed peripheral chip load (mm/tooth) for carbide thread mills by CNC material group
/// (mid-range of ClearNC `thread_mill_fz_window`).
pub const ASSUMED_THREAD_MILL_FZ: &[(&str, f64)] = &[
    ("CN-AL", 0.040),
    ("CN-CU", 0.035),
    ("CN-PL", 0.045),
    ("CN-ST", 0.030),
    ("CN-SS", 0.022),
    ("CN-HD", 0.015),
    ("CN-GF", 0.020),
];
pub const ASSUMED_THREAD_MILL_FZ_OTHER: f64 = 0.025;

pub const THREAD_MILL_ASSUMED_WORDS: &[(&str, &str)] = &[
    ("flutes", "3 flutes"),
    ("vc_m_min", "carbide thread mill cutting speed by material group"),
    ("fz_mm", "carbide thread mill chip load by material group"),
    ("comp_mode", "wear cutter compensation"),
];

fn opt(x: Option<f64>) -> Value {
    x.map(num_f).unwrap_or(Value::Null)
}

fn item<'a>(d: &'a Value, key: &str) -> ScResult<&'a Value> {
    as_dict(d)
        .and_then(|m| m.get(key))
        .ok_or_else(|| ScError::key_error(py_repr(&json!(key))))
}

fn as_dict_mut(v: &mut Value) -> Option<&mut Dict> {
    match v {
        Value::Object(map) => Some(map),
        _ => None,
    }
}

fn normalize_hand(value: &Value) -> &'static str {
    let text = py_str(or(value, &json!("right"))).trim().to_lowercase();
    match text.as_str() {
        "left" | "lh" | "l" => "left",
        _ => "right",
    }
}

fn normalize_side(value: &Value) -> &'static str {
    let text = py_str(or(value, &json!("inside"))).trim().to_lowercase();
    match text.as_str() {
        "outside" | "od" | "external" => "outside",
        _ => "inside",
    }
}

fn normalize_direction(value: &Value) -> &'static str {
    let text = py_str(or(value, &json!("climb"))).trim().to_lowercase();
    match text.as_str() {
        "conventional" | "conv" => "conventional",
        _ => "climb",
    }
}

fn normalize_comp_mode(value: &Value) -> String {
    let text = py_str(or(value, &json!(""))).trim().to_lowercase();
    match text.as_str() {
        "cam" | "wear" | "controller" => text,
        _ => ASSUMED_THREAD_MILL_COMP_MODE.to_string(),
    }
}

/// True when a tool/cutter record represents a thread mill.
pub fn is_thread_mill(tool: &Value) -> bool {
    get_str(tool, "category") == Some("thread_mill")
        || get_str(tool, "tool_type") == Some("thread_mill")
        || get_str(tool, "family") == Some("thread_mill")
}

/// Default radial pass count by CNC material group (matches ClearNC `resolve_default_passes`
/// for timing estimation and native helical path generation; `tp["thread_milling"]["passes"]`
/// stays `null` unless explicitly requested so ClearNC auto-applies material defaults).
pub fn default_passes_for_group(group: Option<&str>) -> usize {
    match group.unwrap_or("") {
        "CN-HD" => 3,
        "CN-SS" => 2,
        _ => 1,
    }
}

/// Cumulative radial depth fractions for multi-pass thread milling plus optional spring pass
/// (exact mirror of ClearNC `thread_mill::radial_pass_schedule`).
pub fn radial_pass_schedule(passes: usize, spring_pass: bool) -> Vec<(f64, bool)> {
    let n = passes.clamp(1, 10);
    let mut out: Vec<(f64, bool)> = match n {
        1 => vec![(1.0, false)],
        2 => vec![(0.65, false), (1.0, false)],
        3 => vec![(0.50, false), (0.80, false), (1.0, false)],
        _ => (1..=n)
            .map(|k| {
                let frac = if k == n { 1.0 } else { ((k as f64) / (n as f64)).sqrt() };
                (frac, false)
            })
            .collect(),
    };
    if spring_pass {
        out.push((1.0, true));
    }
    out
}

/// Exact number of full 360° helical turns required for `depth_mm` at `pitch_mm` with `teeth`
/// axial cutting teeth (exact mirror of ClearNC `thread_mill::effective_helical_turns`).
pub fn effective_helical_turns(depth_mm: f64, pitch_mm: f64, teeth: usize) -> usize {
    if pitch_mm <= 1e-6 || depth_mm <= 1e-6 {
        return 1;
    }
    let total_pitches = (depth_mm / pitch_mm).ceil().max(1.0) as usize;
    total_pitches.saturating_sub(teeth.saturating_sub(1)).max(1)
}

/// Normalized thread-mill tool parameters from a catalogue row, store item, or snapshot record.
///
/// Always emits explicit `teeth` (`1` for single-tooth cutters; `N > 1` for multi-form cutters)
/// and `comp_mode` (default `"wear"`), matching the ClearNC v0.19 `thread_mill` contract.
pub fn thread_mill_values(specs: Option<&Value>) -> ScResult<Option<Value>> {
    let empty = json!({});
    let specs = specs.filter(|s| truthy(s)).unwrap_or(&empty);
    let nested = get(specs, "thread_mill_specs");
    let merged_specs: Value = if is_dict(nested) && truthy(nested) {
        let mut map = as_dict(nested).cloned().unwrap_or_default();
        for (k, v) in as_dict(specs).into_iter().flatten() {
            if !v.is_null() {
                map.entry(k.clone()).or_insert_with(|| v.clone());
            }
        }
        Value::Object(map)
    } else {
        specs.clone()
    };
    let s = &merged_specs;

    let diameter = match _positive(get(s, "diameter_mm")) {
        Some(d) => d,
        None => return Ok(None),
    };
    let cutting_length = _positive(or(
        or(get(s, "cutting_length_mm"), get(s, "length_of_cut_mm")),
        or(get(s, "flute_length_mm"), get(s, "flute_mm")),
    ));
    let reach = _positive(or(get(s, "reach_mm"), get(s, "stickout_mm"))).or(cutting_length);
    let shank = _positive(or(get(s, "shank_diameter_mm"), get(s, "shank_mm")));
    let neck_dia = _positive(or(get(s, "neck_dia_mm"), get(s, "neck_diameter_mm")));
    let pitch = _positive(or(get(s, "pitch_mm"), get(s, "pitch")));
    let pitch_min = _positive(get(s, "pitch_min_mm"));
    let pitch_max = _positive(get(s, "pitch_max_mm"));
    let min_hole = _positive(get(s, "min_hole_mm"));

    let mut assumed: Vec<&str> = Vec::new();
    let flutes: i64 = match _positive(or(get(s, "flutes"), get(s, "num_flutes"))) {
        Some(f) => py_int(f)?,
        None => {
            assumed.push("flutes");
            ASSUMED_THREAD_MILL_FLUTES
        }
    };

    // Determine single-tooth vs multi-form and explicit axial `teeth` count.
    let explicit_single = match get(s, "single_tooth") {
        Value::Bool(b) => Some(*b),
        _ => {
            let tm_type = py_str(or(get(s, "thread_mill_type"), &json!(""))).trim().to_lowercase();
            if tm_type.contains("single") {
                Some(true)
            } else if tm_type.contains("full") || tm_type.contains("multi") {
                Some(false)
            } else {
                None
            }
        }
    };
    let explicit_teeth = _positive(get(s, "teeth")).map(|t| (t.round() as i64).max(1));

    let (single_tooth, teeth): (bool, i64) = if explicit_single == Some(true) {
        (true, 1)
    } else if let Some(t) = explicit_teeth {
        (t == 1, t)
    } else if explicit_single == Some(false) || pitch.is_some() {
        let inferred = match (cutting_length, pitch) {
            (Some(cl), Some(p)) if p > 0.05 && cl >= 1.5 * p => ((cl / p).floor() as i64).max(2),
            _ => {
                if explicit_single == Some(false) {
                    2
                } else {
                    1
                }
            }
        };
        (inferred == 1, inferred)
    } else if pitch_min.is_some() && pitch_max.is_some() {
        (true, 1)
    } else {
        (true, 1)
    };

    let raw_comp = get(s, "comp_mode");
    let comp_mode = if truthy(raw_comp) {
        normalize_comp_mode(raw_comp)
    } else {
        assumed.push("comp_mode");
        ASSUMED_THREAD_MILL_COMP_MODE.to_string()
    };

    let profile = {
        let p = py_str(or(get(s, "profile"), &json!(""))).trim().to_string();
        if p.is_empty() { "metric60".to_string() } else { p }
    };

    let mut out = Dict::new();
    out.insert("diameter_mm".into(), num_f(diameter));
    out.insert("flutes".into(), json!(flutes));
    out.insert("cutting_length_mm".into(), opt(cutting_length));
    out.insert("reach_mm".into(), opt(reach));
    out.insert("shank_diameter_mm".into(), opt(shank));
    if let Some(nd) = neck_dia {
        out.insert("neck_dia_mm".into(), num_f(nd));
    }
    out.insert("single_tooth".into(), json!(single_tooth));
    out.insert("teeth".into(), json!(teeth));
    out.insert("pitch_mm".into(), opt(pitch));
    if let Some(lo) = pitch_min {
        out.insert("pitch_min_mm".into(), num_f(lo));
    }
    if let Some(hi) = pitch_max {
        out.insert("pitch_max_mm".into(), num_f(hi));
    }
    if let Some(mh) = min_hole {
        out.insert("min_hole_mm".into(), num_f(mh));
    }
    out.insert("profile".into(), json!(profile));
    out.insert("comp_mode".into(), json!(comp_mode));
    if truthy(get(s, "tool_material")) {
        out.insert("tool_material".into(), get(s, "tool_material").clone());
    }
    if _positive(get(s, "max_rpm")).is_some() {
        out.insert("max_rpm".into(), get(s, "max_rpm").clone());
    }
    out.insert("assumed".into(), json!(assumed));
    Ok(Some(Value::Object(out)))
}

/// Cutting data `(cut_dict, assumed_keys)` for a carbide thread mill in CNC group `group`.
pub fn thread_mill_cutting(
    cutting: Option<&Value>,
    keys: &[Value],
    group: Option<&str>,
) -> ScResult<(Value, Vec<String>)> {
    let empty = json!({});
    let cutting = cutting.filter(|c| truthy(c)).unwrap_or(&empty);
    let group_table = or(get(cutting, "thread_mill"), &empty);
    let grade_table = or(get(cutting, "thread_mill_grade"), &empty);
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
    let mut map = as_dict(&cut).cloned().unwrap_or_default();
    let mut assumed = Vec::new();
    let wanted = group.unwrap_or("");
    if _positive(get(&cut, "vc_m_min")).is_none() {
        let vc = ASSUMED_THREAD_MILL_VC
            .iter()
            .find(|(g, _)| *g == wanted)
            .map(|(_, v)| *v)
            .unwrap_or(ASSUMED_THREAD_MILL_VC_OTHER);
        map.insert("vc_m_min".into(), num_f(vc));
        assumed.push("vc_m_min".to_string());
    }
    if _positive(get(&cut, "fz_mm")).is_none() {
        let fz = ASSUMED_THREAD_MILL_FZ
            .iter()
            .find(|(g, _)| *g == wanted)
            .map(|(_, v)| *v)
            .unwrap_or(ASSUMED_THREAD_MILL_FZ_OTHER);
        map.insert("fz_mm".into(), num_f(fz));
        assumed.push("fz_mm".to_string());
    }
    Ok((Value::Object(map), assumed))
}

/// Time, spindle speed, peripheral feed, and centerline feed of one helical thread-milling hole.
#[allow(clippy::too_many_arguments)]
pub fn thread_mill_seconds(
    major_dia_mm: f64,
    pitch_mm: f64,
    depth_mm: f64,
    tool_dia_mm: f64,
    flutes: i64,
    teeth: usize,
    vc_m_min: f64,
    fz_mm: f64,
    passes: usize,
    spring_pass: bool,
    max_rpm: Option<f64>,
    max_feed_mm_min: Option<f64>,
) -> ScResult<Value> {
    let flutes = flutes.max(1);
    let teeth = teeth.max(1);
    let passes = passes.clamp(1, 10);

    let mut rpm = 1000.0 * vc_m_min / (std::f64::consts::PI * tool_dia_mm.max(0.5));
    if let Some(lim) = max_rpm.filter(|v| v.is_finite() && *v > 0.0) {
        rpm = py_min2(rpm, py_floor(lim)? as f64);
    }
    let rpm = std::cmp::max(py_round0(rpm)?, 1);

    // Diameter-scaled peripheral chip load (matches ClearNC `thread_mill_fz_window`).
    let dia_scale = (tool_dia_mm.max(2.0) / 8.0).clamp(0.65, 1.45);
    let eff_fz = (fz_mm * dia_scale).clamp(0.008, 0.10);
    let mut periph_feed = rpm as f64 * flutes as f64 * eff_fz;
    if let Some(max_f) = max_feed_mm_min.filter(|v| v.is_finite() && *v > 0.0) {
        periph_feed = py_min2(periph_feed, max_f);
    }
    periph_feed = py_round(periph_feed.max(15.0), 2);

    let r_cut = major_dia_mm * 0.5;
    let r_tool = tool_dia_mm * 0.5;
    let r_orbit = (r_cut - r_tool).max(0.05);
    let feed_scale = (r_orbit / r_cut.max(0.1)).clamp(0.08, 1.0);
    let centerline_feed = py_round((periph_feed * feed_scale).max(10.0), 2);
    let approach_feed = (periph_feed * 2.0).clamp(300.0, 1200.0);

    let turns = effective_helical_turns(depth_mm, pitch_mm, teeth);
    let lead_len = (std::f64::consts::PI * (0.5 * r_orbit)).hypot(0.25 * pitch_mm);
    let turn_len = (2.0 * std::f64::consts::PI * r_orbit).hypot(pitch_mm);
    let helix_len_per_pass = 2.0 * lead_len + (turns as f64) * turn_len;
    let total_passes = passes + if spring_pass { 1 } else { 0 };
    let axial_len = 2.0 * (depth_mm + THREAD_MILL_APPROACH_MM);

    let seconds = (total_passes as f64 * helix_len_per_pass / centerline_feed + axial_len / approach_feed) * 60.0;

    Ok(json!({
        "rpm": rpm,
        "periph_feed_mm_min": periph_feed,
        "feed_mm_min": centerline_feed,
        "feed_scale": py_round(feed_scale, 4),
        "turns": turns,
        "passes": passes,
        "seconds": py_round(seconds, 4),
    }))
}

/// Check whether a real `thread_mill` cutter can safely cut `thread`.
///
/// Returns `Ok(None)` when the cutter passes every geometric, pitch, material, and reach gate;
/// `Ok(Some(""))` when it is simply a different size/pitch; or `Ok(Some(reason))` for a specific
/// refusal explanation.
pub fn thread_mill_refusal(cutter: &Value, thread: &Value, iso: Option<&str>) -> ScResult<Option<String>> {
    if !is_thread_mill(cutter) {
        return Ok(Some(String::new()));
    }
    let (diameter, pitch) = thread_size(thread);
    let (diameter, pitch) = match (diameter, pitch) {
        (Some(d), Some(p)) if d > 0.0 && p > 0.0 => (d, p),
        _ => return Ok(Some(String::new())),
    };
    let words = thread_words(thread);

    let starts = or(get(thread, "starts"), &json!(1)).clone();
    if py_int_of(&starts)? != 1 {
        return Ok(Some(format!("{words}: single-start threads only.")));
    }

    // Material ISO group check (e.g. single-tooth carbide rated "H" passes CN-HD; multi-form P/M/K/N does not).
    if let Some(iso_group) = iso.filter(|s| !s.is_empty()) {
        let groups = as_list(get(cutter, "material_groups"));
        if !groups.is_empty() && !groups.iter().any(|g| g.as_str() == Some(iso_group)) {
            return Ok(Some(String::new()));
        }
    }

    let tm = match thread_mill_values(Some(cutter))? {
        Some(v) => v,
        None => return Ok(Some(String::new())),
    };
    let tool_dia = match _positive(get(&tm, "diameter_mm")) {
        Some(d) => d,
        None => return Ok(Some(String::new())),
    };
    let single_tooth = truthy(get(&tm, "single_tooth")) || get(&tm, "teeth").as_i64() == Some(1);

    // Pitch compatibility check (exact ClearNC gate).
    if single_tooth {
        let pmin = _positive(get(&tm, "pitch_min_mm"));
        let pmax = _positive(get(&tm, "pitch_max_mm"));
        let fixed = _positive(get(&tm, "pitch_mm"));
        let pitch_ok = match (pmin, pmax) {
            (Some(lo), Some(hi)) => pitch >= lo - 1e-6 && pitch <= hi + 1e-6,
            _ => fixed.map_or(true, |p| (p - pitch).abs() <= THREAD_MILL_PITCH_TOL_MM),
        };
        if !pitch_ok {
            return Ok(Some(String::new()));
        }
    } else {
        match _positive(get(&tm, "pitch_mm")) {
            Some(p) if (p - pitch).abs() <= THREAD_MILL_PITCH_TOL_MM => {}
            _ => return Ok(Some(String::new())),
        }
    }

    // Minor diameter & pilot clearance gate (ClearNC: `dia < minor - 0.05` and `pilot > dia + 0.05`).
    let (minor_low, minor_high) = minor_band(diameter, pitch, get(thread, "thread_class"));
    if tool_dia >= minor_low - THREAD_MILL_CLEARANCE_MM - 1e-6 {
        return Ok(Some(String::new()));
    }
    if let Some(pilot_d) = _positive(get(thread, "drill_mm")) {
        if pilot_d <= tool_dia + THREAD_MILL_CLEARANCE_MM + 1e-6 {
            return Ok(Some(format!(
                "{words}: thread mill Ø{} mm needs a pilot hole wider than Ø{:.2} mm (got Ø{} mm).",
                fmt_g(tool_dia),
                tool_dia + THREAD_MILL_CLEARANCE_MM,
                fmt_g(pilot_d)
            )));
        }
        if pilot_d < minor_low - 0.05 - 1e-6 || pilot_d > minor_high + 0.05 + 1e-6 {
            return Ok(Some(format!(
                "{words}: pilot hole Ø{} mm is outside the minor diameter band Ø{:.3}–{:.3} mm.",
                fmt_g(pilot_d),
                minor_low,
                minor_high
            )));
        }
    }

    // Depth & reach check — ZERO tap-lead chamfer penalty (`pilot_depth >= depth_mm`).
    let hole_depth = _positive(get(thread, "hole_depth"));
    let depth = _positive(get(thread, "depth")).or(hole_depth);
    if let (Some(d), Some(h)) = (depth, hole_depth) {
        if d > h + 0.001 {
            return Ok(Some(format!(
                "{words}: thread depth {} mm exceeds pilot hole depth {} mm.",
                fmt_g(d),
                fmt_g(h)
            )));
        }
    }
    if let Some(d) = depth {
        let reach_limit = _positive(get(cutter, "reach_mm"))
            .or_else(|| _positive(get(cutter, "stickout_mm")))
            .or_else(|| _positive(get(&tm, "reach_mm")));
        let cut_len = _positive(get(cutter, "flute_mm"))
            .or_else(|| _positive(get(cutter, "flute_length_mm")))
            .or_else(|| _positive(get(&tm, "cutting_length_mm")));
        let neck_dia = _positive(get(&tm, "neck_dia_mm"));
        let relieved_neck = neck_dia.map_or(false, |nd| nd < minor_low - THREAD_MILL_CLEARANCE_MM);

        let effective_reach = match (reach_limit, cut_len) {
            (Some(r), Some(c)) if !relieved_neck => Some(py_min2(r, c)),
            (Some(r), _) => Some(r),
            (None, Some(c)) => Some(c),
            (None, None) => None,
        };
        if let Some(r) = effective_reach {
            if r < d - 1e-6 {
                return Ok(Some(format!(
                    "{words}: thread mill reaches {} mm; thread depth needs {} mm.",
                    fmt_g(r),
                    fmt_g(d)
                )));
            }
        }
    }

    Ok(None)
}

/// Select the best real-crib `thread_mill` for a list of threads.
///
/// Strictly prefers owned shop thread mills over procurable catalogue ones (and never fabricates tools).
/// Returns `(Some(cutter), None)` when a compatible real `thread_mill` exists, else `(None, Some(reason))`.
pub fn thread_mill_cutter(
    threads: &Value,
    cutters: Option<&[Value]>,
    material: Option<&str>,
) -> ScResult<(Option<Value>, Option<String>)> {
    use crate::milling_catalogue::{catalogue_tool_group, choose_purchase, cost_context_of, cutter_cost, is_catalogue};

    let items: Vec<&Value> = items_if_list(threads).iter().filter(|item| is_dict(item)).collect();
    if items.is_empty() {
        return Ok((None, None));
    }
    let mills: Vec<&Value> = cutters.unwrap_or(&[]).iter().filter(|c| is_thread_mill(c)).collect();
    if mills.is_empty() {
        return Ok((None, Some(format!("{}: no compatible thread mill in the tool crib.", thread_words(items[0])))));
    }

    let context = mills.iter().map(|c| cost_context_of(c)).find(|c| truthy(c)).cloned();
    let wanted = material.map(|m| json!(m)).unwrap_or(Value::Null);
    let family = as_list(get(context.as_ref().unwrap_or(&NONE), "materials"))
        .iter()
        .find(|grade| py_eq(get(grade, "engine_material_key"), &wanted))
        .map(|grade| get(grade, "family").clone())
        .unwrap_or(Value::Null);
    let iso = catalogue_tool_group(&family);

    let mut fitting: Vec<&Value> = Vec::new();
    let mut reasons: Vec<String> = Vec::new();
    for cutter in &mills {
        let mut refused: Option<String> = None;
        for item in &items {
            if let Some(r) = thread_mill_refusal(cutter, item, iso.as_deref())? {
                refused = Some(r);
                break;
            }
        }
        match refused {
            None => fitting.push(*cutter),
            Some(reason) if !reason.is_empty() => reasons.push(reason),
            Some(_) => {}
        }
    }

    if fitting.is_empty() {
        let reason = reasons
            .into_iter()
            .next()
            .unwrap_or_else(|| format!("{}: no compatible thread mill in the tool crib.", thread_words(items[0])));
        return Ok((None, Some(reason)));
    }

    let (diameter, pitch) = thread_size(items[0]);
    let minor_low = match (diameter, pitch) {
        (Some(d), Some(p)) => minor_band(d, p, get(items[0], "thread_class")).0,
        _ => 0.0,
    };

    let rank_cutter = |c: &Value| -> (bool, bool, PyFloat, String) {
        let dia = _positive(get(c, "diameter_mm")).unwrap_or(0.0);
        let tight = minor_low > 0.0 && dia > minor_low * THREAD_MILL_COMFORT_RATIO;
        let single = truthy(get(c, "single_tooth")) || get(c, "teeth").as_i64() == Some(1);
        // Prefer comfortable clearance, then multi-form (faster), then larger (stiffer) diameter, then stable id.
        (tight, single, PyFloat(-dia), py_str(get(c, "id")))
    };

    let owned: Vec<&Value> = fitting.iter().copied().filter(|c| !is_catalogue(c)).collect();
    let market: Vec<&Value> = fitting.iter().copied().filter(|c| is_catalogue(c)).collect();

    let owned_choice = owned.iter().copied().min_by(|a, b| rank_cutter(a).cmp(&rank_cutter(b)));
    // Strict shop policy: owned shop crib ALWAYS takes first priority; never buy a catalogue
    // thread mill when an owned shop thread mill already fits safely.
    if let Some(owned_tm) = owned_choice {
        return Ok((Some(owned_tm.clone()), None));
    }

    let depth = items
        .iter()
        .filter_map(|t| _positive(get(t, "depth")).or_else(|| _positive(get(t, "hole_depth"))))
        .fold(0.0f64, py_max2);
    let depth_or_one = if depth > 0.0 { depth } else { 1.0 };

    let mut market_best: Option<((bool, bool, PyFloat, PyFloat, String), &Value)> = None;
    for c in &market {
        let (tight, single, neg_dia, id) = rank_cutter(c);
        let cost = cutter_cost(c, material, depth_or_one, diameter, None, false)?.unwrap_or(0.0);
        let key = (tight, single, PyFloat(cost), neg_dia, id);
        if market_best.as_ref().map_or(true, |(bk, _)| key < *bk) {
            market_best = Some((key, *c));
        }
    }
    let bought = market_best.map(|(_, c)| c);
    Ok((bought.cloned(), None))
}

/// Emit a helical arc move on `path`: true `"arc"` when `path.axis == 'z'`, or bounded linear
/// `"feed"` chords on side-axis setups (`>X`/`<X`/`>Y`/`<Y`) where legacy `milling_nc_post`
/// restricts `G02`/`G03` to the Z setup plane.
#[allow(clippy::too_many_arguments)]
fn emit_helical_arc(
    path: &mut crate::milling_math_program::Path,
    start: (f64, f64, f64),
    end: (f64, f64, f64),
    center: (f64, f64),
    ccw: bool,
    full_circle: bool,
    feed: f64,
) -> ScResult<()> {
    let dir = if ccw { "ccw" } else { "cw" };
    if path.axis == 'z' {
        return path.r#move("arc", end, Some(feed), Some((center.0, center.1, start.2)), Some(dir));
    }
    let r = ((start.0 - center.0).powi(2) + (start.1 - center.1).powi(2)).sqrt();
    if r <= 1e-6 {
        return path.r#move("feed", end, Some(feed), None, None);
    }
    let tau = 2.0 * std::f64::consts::PI;
    let t0 = (start.1 - center.1).atan2(start.0 - center.0);
    let sweep = if full_circle {
        tau
    } else {
        let t1 = (end.1 - center.1).atan2(end.0 - center.0);
        let raw = if ccw { (t1 - t0).rem_euclid(tau) } else { (t0 - t1).rem_euclid(tau) };
        if raw <= 1e-6 { tau } else { raw }
    };
    let steps = ((sweep / (10.0_f64.to_radians())).ceil() as usize).max(4);
    let sign = if ccw { 1.0 } else { -1.0 };
    for step in 1..=steps {
        let frac = step as f64 / steps as f64;
        let t = t0 + sign * sweep * frac;
        let px = if step == steps { end.0 } else { center.0 + r * t.cos() };
        let py = if step == steps { end.1 } else { center.1 + r * t.sin() };
        let pz = start.2 + (end.2 - start.2) * frac;
        path.r#move("feed", (px, py, pz), Some(feed), None, None)?;
    }
    Ok(())
}

/// Generate a native helical thread-milling toolpath using a real qualified `thread_mill` from
/// `generator.records` (owned tools only in release scope; owned + catalogue in quoting scope).
///
/// Emits `op_type` / `operation`: `"thread_milling"` and attaches the structured
/// `toolpath["thread_milling"]` contract object consumed by `d2cnc-clearnc` (`step2-clearnc-mill`).
pub fn thread_mill_path(
    generator: &mut MathematicalProgram,
    selector: &Value,
    thread: &Value,
    wanted: Option<&StrSet>,
) -> ScResult<Value> {
    let machine = generator.machine.clone();
    let (diameter, pitch) = match metric_thread(get(thread, "size"), get(thread, "thread_pitch")) {
        Ok(pair) => pair,
        Err(_) => match thread_size(thread) {
            (Some(d), Some(p)) => (d, p),
            _ => return Err(ScError::value_error("Unsupported metric thread designation for thread milling.")),
        },
    };
    if get(thread, "confirmed") == &Value::Bool(false) {
        return Err(ScError::value_error("Confirm the thread requirement before thread milling."));
    }
    let starts = or(get(thread, "starts"), &json!(1)).clone();
    if py_int_of(&starts)? != 1 {
        return Err(ScError::value_error("Thread milling supports single-start threads only."));
    }

    let side = normalize_side(get(thread, "side"));
    let hand = normalize_hand(get(thread, "hand"));
    let direction = normalize_direction(get(thread, "direction"));

    let selector_text = py_str(selector);
    let pilot = generator
        .pilot_holes
        .get(&(selector_text.clone(), py_str(get(thread, "hole_id"))))
        .copied();
    let (x, y, pilot_d, pilot_top, pilot_bottom) = match pilot {
        Some(p) => p,
        None => {
            return Err(ScError::value_error(
                "The milling plan has no pilot hole before thread milling in this setup.",
            ))
        }
    };
    if (x - py_float(item(thread, "cx")?)?).abs() > 0.001
        || (y - py_float(item(thread, "cy")?)?).abs() > 0.001
        || (pilot_d - number(get(thread, "drill_mm"), "pilot drill diameter", true)?).abs() > 0.001
    {
        return Err(ScError::value_error(
            "The pilot hole differs from the thread position or drill size.",
        ));
    }

    let mut entry = match get(thread, "entry_plane_mm") {
        Value::Null => {
            let hole = py_float(or(get(thread, "hole_depth"), &json!(0)))?;
            if !truthy(get(thread, "through")) || ((pilot_top - pilot_bottom) - hole).abs() > 0.01 {
                return Err(ScError::value_error("The thread has no measured hole entry plane."));
            }
            pilot_top
        }
        value => py_float(value)?,
    };
    let hole_depth = number(get(thread, "hole_depth"), "pilot hole depth", true)?;
    let depth = match _positive(get(thread, "depth")) {
        Some(d) => d,
        None => hole_depth,
    };
    if !(0.0 < pilot_d && pilot_d < diameter) {
        return Err(ScError::value_error(
            "Thread milling requires a pilot hole smaller than the nominal thread diameter.",
        ));
    }
    // Zero tap-lead chamfer penalty: only require pilot_depth >= depth_mm.
    if depth > hole_depth + 0.001 || entry > pilot_top + ENTRY_TOLERANCE_MM {
        return Err(ScError::value_error("The thread extends beyond the measured pilot hole."));
    }
    if entry > pilot_top {
        entry = pilot_top;
    }

    let (minor_low, minor_high) = minor_band(diameter, pitch, get(thread, "thread_class"));
    if pilot_d < minor_low - 0.05 - 1e-6 || pilot_d > minor_high + 0.05 + 1e-6 {
        return Err(ScError::value_error(format!(
            "M{} x {}: pilot hole Ø{} mm is outside the minor diameter band Ø{:.3}–{:.3} mm.",
            fmt_g(diameter),
            fmt_g(pitch),
            fmt_g(pilot_d),
            minor_low,
            minor_high
        )));
    }

    let group = get(or(&generator.cutting, &json!({})), "_group").clone();
    let mut failures: Vec<String> = Vec::new();

    // Gather and rank real thread_mill records from `generator.records`: owned first, then comfortable
    // clearance (<= 0.93 * minor), then multi-form before single-tooth, then stiffest (largest) diameter.
    let mut candidates: Vec<(String, Value, Value)> = Vec::new();
    for (key, row) in &generator.records {
        let qualified = as_list(or(get(row, "interface_qualified_machines"), &json!([])))
            .iter()
            .any(|m| py_eq(get(m, "machine_id"), get(&machine, "machine_id")));
        if get_str(row, "tool_type") != Some("thread_mill")
            || get(row, "eligible_for_current_material") != &Value::Bool(true)
            || wanted.map_or(false, |w| !w.is_empty() && !w.contains(key))
            || !qualified
        {
            continue;
        }
        let components = or(get(row, "components"), &NONE);
        let raw_specs = or(
            get(row, "thread_mill_specs"),
            get(or(get(components, "cutter_tool_item_id"), &NONE), "specs"),
        );
        let mut combined = as_dict(row).cloned().unwrap_or_default();
        if let Some(sp) = as_dict(raw_specs) {
            for (k, v) in sp {
                if !v.is_null() {
                    combined.entry(k.clone()).or_insert_with(|| v.clone());
                }
            }
        }
        let combined_val = Value::Object(combined);
        let values = match thread_mill_values(Some(&combined_val))? {
            Some(v) => v,
            None => continue,
        };
        candidates.push((key.clone(), row.clone(), values));
    }

    candidates.sort_by(|(ka, ra, va), (kb, rb, vb)| {
        let owned_a = as_dict(ra).and_then(|m| m.get("owned")).map_or(true, truthy);
        let owned_b = as_dict(rb).and_then(|m| m.get("owned")).map_or(true, truthy);
        let dia_a = _positive(get(va, "diameter_mm")).unwrap_or(0.0);
        let dia_b = _positive(get(vb, "diameter_mm")).unwrap_or(0.0);
        let tight_a = dia_a > minor_low * THREAD_MILL_COMFORT_RATIO;
        let tight_b = dia_b > minor_low * THREAD_MILL_COMFORT_RATIO;
        let single_a = truthy(get(va, "single_tooth")) || get(va, "teeth").as_i64() == Some(1);
        let single_b = truthy(get(vb, "single_tooth")) || get(vb, "teeth").as_i64() == Some(1);
        (!owned_a, tight_a, single_a, PyFloat(-dia_a), ka).cmp(&(!owned_b, tight_b, single_b, PyFloat(-dia_b), kb))
    });

    for (key, row, values) in candidates {
        let tool_dia = match _positive(get(&values, "diameter_mm")) {
            Some(d) => d,
            None => continue,
        };
        let single_tooth = truthy(get(&values, "single_tooth")) || get(&values, "teeth").as_i64() == Some(1);
        let teeth = get(&values, "teeth").as_i64().unwrap_or(if single_tooth { 1 } else { 2 }).max(1) as usize;

        // Pitch check
        if single_tooth {
            let pmin = _positive(get(&values, "pitch_min_mm"));
            let pmax = _positive(get(&values, "pitch_max_mm"));
            let fixed = _positive(get(&values, "pitch_mm"));
            let ok = match (pmin, pmax) {
                (Some(lo), Some(hi)) => pitch >= lo - 1e-6 && pitch <= hi + 1e-6,
                _ => fixed.map_or(true, |p| (p - pitch).abs() <= THREAD_MILL_PITCH_TOL_MM),
            };
            if !ok {
                continue;
            }
        } else {
            match _positive(get(&values, "pitch_mm")) {
                Some(p) if (p - pitch).abs() <= THREAD_MILL_PITCH_TOL_MM => {}
                _ => continue,
            }
        }

        // Strict ClearNC clearance gates: dia < minor - 0.05 AND pilot_dia > dia + 0.05.
        if tool_dia >= minor_low - THREAD_MILL_CLEARANCE_MM - 1e-6 {
            continue;
        }
        if pilot_d <= tool_dia + THREAD_MILL_CLEARANCE_MM + 1e-6 {
            failures.push(format!(
                "Thread mill {key} (Ø{} mm) has insufficient clearance in Ø{} mm pilot hole.",
                fmt_g(tool_dia),
                fmt_g(pilot_d)
            ));
            continue;
        }

        // Reach check (zero tap-lead chamfer penalty).
        let stickout = _positive(get(&row, "stickout_mm")).unwrap_or(0.0);
        let row_reach = _positive(get(&row, "reach_mm")).unwrap_or(stickout);
        let flute = _positive(or(get(&row, "flute_length_mm"), get(&values, "cutting_length_mm"))).unwrap_or(row_reach);
        let neck_dia = _positive(get(&values, "neck_dia_mm"));
        let relieved_neck = neck_dia.map_or(false, |nd| nd < pilot_d - THREAD_MILL_CLEARANCE_MM);

        let axial_reach = py_min2(stickout, row_reach);
        let effective_reach = if relieved_neck { axial_reach } else { py_min2(axial_reach, flute) };
        if effective_reach < depth - 1e-6 {
            failures.push(format!(
                "Thread mill {key} reaches {} mm; thread depth needs {} mm.",
                fmt_g(effective_reach),
                fmt_g(depth)
            ));
            continue;
        }

        // Cutting data & spindle/feed limits.
        let keys = vec![json!(key.clone()), get(&values, "tool_material").clone(), get(&row, "tool_material").clone()];
        let (cut, cut_assumed) = thread_mill_cutting(Some(&generator.cutting), &keys, group.as_str())?;
        let vc = number(item(&cut, "vc_m_min")?, "thread mill cutting speed", true)?;
        let fz = number(item(&cut, "fz_mm")?, "thread mill chip load", true)?;
        let flutes = get(&values, "flutes").as_i64().unwrap_or(ASSUMED_THREAD_MILL_FLUTES).max(1);

        let mut max_rpm = number(get(&machine, "maximum_spindle_speed_rpm"), "mill spindle limit", true)?;
        let holder = get(or(get(&row, "components"), &NONE), "holder_tool_item_id");
        let holder_limit = if is_dict(holder) {
            get(or(get(holder, "specs"), &NONE), "max_rpm").clone()
        } else {
            Value::Null
        };
        for limit in [get(&cut, "max_rpm").clone(), get(&values, "max_rpm").clone(), holder_limit] {
            if !limit.is_null() {
                max_rpm = py_min2(max_rpm, number(&limit, "thread mill spindle limit", true)?);
            }
        }
        let max_feed = _positive(get(&machine, "max_cutting_feed_mm_min"));

        // Explicit `passes` on the thread overrides ClearNC default; otherwise keep `null` in the
        // structured `thread_milling` payload so ClearNC auto-applies 1 Al/MS, 2 SS, 3 Ti/Inconel.
        let explicit_passes: Option<usize> = _positive(get(thread, "passes")).map(|p| (p.round() as usize).clamp(1, 10));
        let sim_passes = explicit_passes.unwrap_or_else(|| default_passes_for_group(group.as_str()));
        let spring_pass = truthy(get(thread, "spring_pass"));

        let timing = thread_mill_seconds(
            diameter,
            pitch,
            depth,
            tool_dia,
            flutes,
            teeth,
            vc,
            fz,
            sim_passes,
            spring_pass,
            Some(max_rpm),
            max_feed,
        )?;
        let rpm = py_float(item(&timing, "rpm")?)?;
        let periph_feed = py_float(item(&timing, "periph_feed_mm_min")?)?;
        let comp_mode = py_str(or(get(&values, "comp_mode"), &json!(ASSUMED_THREAD_MILL_COMP_MODE)));

        // Store peripheral feed on `Tool` so `toolpath["feed_mm_min"]` matches ClearNC's peripheral
        // feed input, while each individual helical arc move carries exact centerline-scaled feed!
        let tool = Tool { row: row.clone(), cutter: values.clone(), feed: periph_feed, rpm };
        let mut path = generator.path("thread_milling", &selector_text, &tool)?;

        // Helical kinematics under M03 (CW spindle), exact mirror of ClearNC `thread_kinematics`.
        let is_ccw = (side == "inside") == (direction == "climb");
        let bottom_up = is_ccw ^ (hand == "left");
        let turns = effective_helical_turns(depth, pitch, teeth);
        let schedule = radial_pass_schedule(sim_passes, spring_pass);
        let radial_depth_internal = 0.5 * (diameter - minor_low);
        let r_tool = 0.5 * tool_dia;
        let approach_feed = py_round((periph_feed * 2.0).clamp(300.0, 1200.0), 2);

        let z_bot = entry - depth;
        let dz_lead = 0.25 * pitch;
        let (z_entry, z_helix_start, z_helix_end, z_exit, z_step_sign) = if bottom_up {
            let ze = z_bot;
            let zhs = ze + dz_lead;
            let zhe = zhs + (turns as f64) * pitch;
            let zx = zhe + dz_lead;
            (ze, zhs, zhe, zx, 1.0_f64)
        } else {
            let zx = z_bot;
            let zhe = zx + dz_lead;
            let zhs = zhe + (turns as f64) * pitch;
            let ze = zhs + dz_lead;
            (ze, zhs, zhe, zx, -1.0_f64)
        };
        let z_safe = py_max2(path.safe, py_max2(z_entry, z_exit) + 1.0);
        path.safe = z_safe;

        path.r#move("rapid", (x, y, z_safe), None, None, None)?;

        for &(rad_frac, _is_spring) in &schedule {
            let r_cut = 0.5 * minor_low + rad_frac * radial_depth_internal;
            let r_orbit = (r_cut - r_tool).max(0.05);
            let r_half = 0.5 * r_orbit;
            let feed_scale = (r_orbit / r_cut.max(0.1)).clamp(0.08, 1.0);
            let cut_feed = py_round((periph_feed * feed_scale).max(10.0), 2);
            let lead_feed = py_round((cut_feed * 0.85).max(10.0), 2);

            let p_engage_x = x + r_orbit;
            let acx = x + r_half;

            // 1. Position down hole centerline to z_entry
            path.r#move("plunge", (x, y, z_entry), Some(approach_feed), None, None)?;

            // 2. Smooth tangential semicircular lead-in arc into thread wall ramping Z by pitch/4
            emit_helical_arc(
                &mut path,
                (x, y, z_entry),
                (p_engage_x, y, z_helix_start),
                (acx, y),
                is_ccw,
                false,
                lead_feed,
            )?;

            // 3. Full 360° helical thread turns
            let mut z_cur = z_helix_start;
            for t in 1..=turns {
                let z_next = if t == turns {
                    z_helix_end
                } else {
                    z_helix_start + z_step_sign * (t as f64) * pitch
                };
                emit_helical_arc(
                    &mut path,
                    (p_engage_x, y, z_cur),
                    (p_engage_x, y, z_next),
                    (x, y),
                    is_ccw,
                    true,
                    cut_feed,
                )?;
                z_cur = z_next;
            }

            // 4. Smooth tangential semicircular lead-out arc back to hole center ramping Z by pitch/4
            emit_helical_arc(
                &mut path,
                (p_engage_x, y, z_helix_end),
                (x, y, z_exit),
                (acx, y),
                is_ccw,
                false,
                lead_feed,
            )?;

            // 5. Retract straight up pilot centerline
            path.r#move("retract", (x, y, z_safe), None, None, None)?;
        }

        let mut native = path.finish()?;

        // Enrich `native` with explicit `op_type` and thread-mill tool fields for ClearNC contract parity.
        if let Some(nat_map) = as_dict_mut(&mut native) {
            nat_map.insert("op_type".into(), json!("thread_milling"));
            if let Some(Value::Object(tool_map)) = nat_map.get_mut("tool") {
                tool_map.insert("tool_type".into(), json!("thread_mill"));
                tool_map.insert("cutting_length_mm".into(), num_f(flute));
                tool_map.insert("reach_mm".into(), num_f(row_reach));
                if let Some(sh) = _positive(or(get(&row, "shank_diameter_mm"), get(&values, "shank_diameter_mm"))) {
                    tool_map.insert("shank_diameter_mm".into(), num_f(sh));
                }
                if let Some(nd) = neck_dia {
                    tool_map.insert("neck_dia_mm".into(), num_f(nd));
                }
                tool_map.insert("pitch_mm".into(), num_f(_positive(get(&values, "pitch_mm")).unwrap_or(pitch)));
                tool_map.insert("teeth".into(), json!(teeth as i64));
                tool_map.insert("single_tooth".into(), json!(single_tooth));
                tool_map.insert("comp_mode".into(), json!(comp_mode.clone()));
            }
        }

        let spec = format!("M{}x{}", fmt_g(diameter), fmt_g(pitch));
        let through_exit = crate::milling_tapping::thread_is_open_exit(thread);
        let mut tm_meta = json!({
            "hole_id": item(thread, "hole_id")?.clone(),
            "spec": spec,
            "pitch_mm": num_f(pitch),
            "side": side,
            "hand": hand,
            "direction": direction,
            "teeth": teeth as i64,
            "passes": explicit_passes.map(|p| json!(p as i64)).unwrap_or(Value::Null),
            "spring_pass": spring_pass,
            "pilot_mm": num_f(pilot_d),
            "entry_mm": num_f(entry),
            "exit_mm": num_f(entry - hole_depth),
            "depth_mm": num_f(depth),
            "major_dia_mm": num_f(diameter),
            "comp_mode": comp_mode,
            "vc_m_min": num_f(vc),
            "through": through_exit,
        });
        let mut assumed_all: Vec<Value> = as_list(get(&values, "assumed")).to_vec();
        assumed_all.extend(cut_assumed.into_iter().map(Value::String));
        if !assumed_all.is_empty() {
            as_dict_mut(&mut tm_meta).unwrap().insert("assumed".into(), json!(thread_mill_assumed_words(&assumed_all)));
        }

        match as_dict_mut(&mut native).and_then(|m| m.get_mut("toolpath")) {
            Some(Value::Object(toolpath)) => {
                toolpath.insert("through".into(), json!(through_exit));
                toolpath.insert("thread_milling".into(), tm_meta);
            }
            _ => return Err(ScError::key_error("'toolpath'")),
        }
        return Ok(native);
    }

    let reason = failures
        .first()
        .cloned()
        .unwrap_or_else(|| "no qualified real thread mill in the tool crib.".to_string());
    Err(ScError::value_error(format!("M{} x {}: {}", fmt_g(diameter), fmt_g(pitch), reason)))
}

/// Human-readable assumed values for a thread-milling operation, once each.
pub fn thread_mill_assumed_words(assumed: &[Value]) -> Vec<String> {
    let mut seen: Vec<String> = Vec::new();
    for key in assumed {
        let text = py_str(key);
        if !seen.contains(&text) {
            seen.push(text);
        }
    }
    seen.iter()
        .map(|key| {
            let words = THREAD_MILL_ASSUMED_WORDS
                .iter()
                .find(|(k, _)| k == key)
                .map(|(_, w)| (*w).to_string())
                .unwrap_or_else(|| key.clone());
            format!("{words} (assumed)")
        })
        .collect()
}
