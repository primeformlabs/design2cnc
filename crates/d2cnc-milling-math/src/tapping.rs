//! Rigid tapping math, metric/imperial/NPT/BSP thread parsing, pilot bands, blind/through depth
//! rules, tap refusals, and tapping cycle time (`milling_tapping.py` + `milling_catalogue` tap helpers).

use std::collections::HashSet;
use std::f64::consts::PI;
use std::sync::OnceLock;

use regex::Regex;
use serde::{Deserialize, Serialize};
use serde_json::{json, Map, Value};

use crate::roughing::{assumed_tool_life, tool_purchase_price, LOWEST_PRICE, WHEN_NEEDED, purchase_rule};
use crate::util::{catalogue_tool_group, dedup_preserve, fin_num, fmt_g, pos_f64, pos_num, round_dp, val_str};

pub const ASSUMED_TAP_DEPTH_RATIO: f64 = 3.0;
pub const ASSUMED_TAP_FLUTES: i64 = 3;
pub const ASSUMED_TAP_HOLDER_GRIP_MM: f64 = 25.0;
pub const ASSUMED_TOLERANCE: &str = "6H";
pub const BLIND_TIP_CLEARANCE_THREADS: f64 = 1.0;
pub const BLIND_LEAD_THREADS: f64 = 2.5; // spiral_flute
pub const FORMING_PILOT_BAND: f64 = 0.25;
pub const TAP_APPROACH_MM: f64 = 3.0;
pub const ASSUMED_RIGID_TAPPING: &str = "full_retract_peck";
pub const ENTRY_TOLERANCE_MM: f64 = 0.05;

pub const TAP_ORDER_THROUGH: &[&str] = &["spiral_point", "forming", "spiral_flute", "machine"];
pub const TAP_ORDER_BLIND: &[&str] = &["spiral_flute", "forming", "machine"];

/// ISO metric coarse thread table (M2 through M30, matching `step_parser.METRIC_THREADS`).
pub const METRIC_THREADS: &[(&str, f64, f64, f64)] = &[
    ("M2", 2.0, 0.4, 1.6),
    ("M2.5", 2.5, 0.45, 2.05),
    ("M3", 3.0, 0.5, 2.5),
    ("M4", 4.0, 0.7, 3.3),
    ("M5", 5.0, 0.8, 4.2),
    ("M6", 6.0, 1.0, 5.0),
    ("M8", 8.0, 1.25, 6.8),
    ("M10", 10.0, 1.5, 8.5),
    ("M12", 12.0, 1.75, 10.2),
    ("M14", 14.0, 2.0, 12.0),
    ("M16", 16.0, 2.0, 14.0),
    ("M20", 20.0, 2.5, 17.5),
    ("M24", 24.0, 3.0, 21.0),
    ("M30", 30.0, 3.5, 26.5),
];

/// Common Unified Imperial (UNC/UNF) threads: `(designation, major_in, tpi, tap_drill_mm)`.
pub const IMPERIAL_THREADS: &[(&str, f64, f64, f64)] = &[
    ("#2-56", 0.0860, 56.0, 1.80),
    ("#4-40", 0.1120, 40.0, 2.35),
    ("#6-32", 0.1380, 32.0, 2.85),
    ("#8-32", 0.1640, 32.0, 3.50),
    ("#10-24", 0.1900, 24.0, 3.90),
    ("#10-32", 0.1900, 32.0, 4.10),
    ("1/4-20", 0.2500, 20.0, 5.10),
    ("1/4-28", 0.2500, 28.0, 5.50),
    ("5/16-18", 0.3125, 18.0, 6.60),
    ("5/16-24", 0.3125, 24.0, 6.90),
    ("3/8-16", 0.3750, 16.0, 8.00),
    ("3/8-24", 0.3750, 24.0, 8.50),
    ("7/16-14", 0.4375, 14.0, 9.40),
    ("7/16-20", 0.4375, 20.0, 9.90),
    ("1/2-13", 0.5000, 13.0, 10.80),
    ("1/2-20", 0.5000, 20.0, 11.50),
    ("5/8-11", 0.6250, 11.0, 13.50),
    ("5/8-18", 0.6250, 18.0, 14.50),
    ("3/4-10", 0.7500, 10.0, 16.50),
    ("3/4-16", 0.7500, 16.0, 17.50),
    ("1-8", 1.0000, 8.0, 22.25),
    ("1-12", 1.0000, 12.0, 23.25),
];

/// NPT pipe threads (ASME B1.20.1): `(nominal_size, major_mm, tpi, tap_drill_mm)`.
pub const NPT_THREADS: &[(&str, f64, f64, f64)] = &[
    ("1/16", 7.895, 27.0, 6.35),
    ("1/8", 10.242, 27.0, 8.50),
    ("1/4", 13.616, 18.0, 11.10),
    ("3/8", 17.055, 18.0, 14.50),
    ("1/2", 21.223, 14.0, 18.00),
    ("3/4", 26.568, 14.0, 23.25),
    ("1", 33.228, 11.5, 29.00),
    ("1-1/4", 41.985, 11.5, 38.00),
    ("1-1/2", 48.054, 11.5, 44.00),
    ("2", 60.092, 11.5, 56.00),
];

/// BSP (G / BSPP / BSPT) pipe threads (ISO 228 / ISO 7): `(nominal_size, major_mm, tpi, tap_drill_mm)`.
pub const BSP_THREADS: &[(&str, f64, f64, f64)] = &[
    ("1/8", 9.728, 28.0, 8.80),
    ("1/4", 13.157, 19.0, 11.80),
    ("3/8", 16.662, 19.0, 15.25),
    ("1/2", 20.955, 14.0, 19.00),
    ("5/8", 22.911, 14.0, 21.00),
    ("3/4", 26.441, 14.0, 24.50),
    ("1", 33.249, 11.0, 30.75),
    ("1-1/4", 41.910, 11.0, 39.50),
    ("1-1/2", 47.803, 11.0, 45.25),
    ("2", 59.614, 11.0, 57.00),
];

/// Parsed general thread specification supporting Metric, Imperial (UNC/UNF), NPT, and BSP.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ThreadSpec {
    pub standard: String,
    pub designation: String,
    pub major_mm: f64,
    pub pitch_mm: f64,
    pub tap_drill_mm: f64,
    pub tpi: Option<f64>,
    pub tapered: bool,
}

/// Parse an imperial UNC/UNF/UNEF thread designation (e.g. `"1/4-20 UNC"`, `"#10-32"`, `"3/8-16"`).
pub fn imperial_thread(designation: &str) -> Result<ThreadSpec, String> {
    let norm = designation
        .trim()
        .to_uppercase()
        .replace("UNC", "")
        .replace("UNF", "")
        .replace("UNEF", "")
        .replace("UN", "")
        .trim()
        .to_string();
    for &(name, major_in, tpi, drill) in IMPERIAL_THREADS {
        if norm == name || norm == name.trim_start_matches('#') {
            let major_mm = round_dp(major_in * 25.4, 4);
            let pitch_mm = round_dp(25.4 / tpi, 4);
            return Ok(ThreadSpec {
                standard: "imperial".to_string(),
                designation: name.to_string(),
                major_mm,
                pitch_mm,
                tap_drill_mm: drill,
                tpi: Some(tpi),
                tapered: false,
            });
        }
    }
    // Generic fraction or decimal major-tpi: e.g. "5/16-18" or "0.25-20"
    static RE: OnceLock<Regex> = OnceLock::new();
    let re = RE.get_or_init(|| {
        Regex::new(r"^(?:(\d+)/(\d+)|(\d+(?:\.\d+)?))\s*-\s*(\d+(?:\.\d+)?)$").unwrap()
    });
    if let Some(caps) = re.captures(&norm) {
        let major_in = if let (Some(num), Some(den)) = (caps.get(1), caps.get(2)) {
            let n: f64 = num.as_str().parse().map_err(|_| "invalid numerator")?;
            let d: f64 = den.as_str().parse().map_err(|_| "invalid denominator")?;
            if d <= 0.0 {
                return Err("Invalid imperial thread fraction.".to_string());
            }
            n / d
        } else {
            caps.get(3)
                .unwrap()
                .as_str()
                .parse::<f64>()
                .map_err(|_| "invalid diameter")?
        };
        let tpi: f64 = caps
            .get(4)
            .unwrap()
            .as_str()
            .parse()
            .map_err(|_| "invalid TPI")?;
        if major_in <= 0.0 || tpi <= 0.0 {
            return Err("Imperial thread diameter and TPI must be positive.".to_string());
        }
        let major_mm = round_dp(major_in * 25.4, 4);
        let pitch_mm = round_dp(25.4 / tpi, 4);
        let tap_drill_mm = round_dp(major_mm - pitch_mm, 2);
        return Ok(ThreadSpec {
            standard: "imperial".to_string(),
            designation: norm,
            major_mm,
            pitch_mm,
            tap_drill_mm,
            tpi: Some(tpi),
            tapered: false,
        });
    }
    Err(format!("Unsupported imperial thread designation: {designation}."))
}

/// Parse an NPT / NPTF pipe thread designation (e.g. `"1/4 NPT"`, `"1/2-14 NPT"`).
pub fn npt_thread(designation: &str) -> Result<ThreadSpec, String> {
    let upper = designation.trim().to_uppercase();
    if !upper.contains("NPT") {
        return Err(format!("Unsupported NPT thread designation: {designation}."));
    }
    let clean = upper
        .replace("NPTF", "")
        .replace("NPT", "")
        .trim()
        .to_string();
    let base = clean.split('-').next().unwrap_or(&clean).trim();
    // Handle "1-1/4", "1-1/2" by checking full clean first.
    for &(size, major_mm, tpi, drill) in NPT_THREADS {
        if clean == size || base == size {
            return Ok(ThreadSpec {
                standard: "npt".to_string(),
                designation: format!("{size} NPT"),
                major_mm,
                pitch_mm: round_dp(25.4 / tpi, 4),
                tap_drill_mm: drill,
                tpi: Some(tpi),
                tapered: true,
            });
        }
    }
    Err(format!("Unsupported NPT thread designation: {designation}."))
}

/// Parse a BSP / BSPP / BSPT / G / R pipe thread designation (e.g. `"G1/4"`, `"1/2 BSPP"`, `"3/8 BSPT"`).
pub fn bsp_thread(designation: &str) -> Result<ThreadSpec, String> {
    let upper = designation.trim().to_uppercase();
    let tapered = upper.contains("BSPT") || upper.starts_with("R");
    let clean = upper
        .replace("BSPP", "")
        .replace("BSPT", "")
        .replace("BSP", "")
        .trim_start_matches('G')
        .trim_start_matches("RC")
        .trim_start_matches("RP")
        .trim_start_matches('R')
        .trim()
        .to_string();
    let base = clean.split('-').next().unwrap_or(&clean).trim();
    for &(size, major_mm, tpi, drill) in BSP_THREADS {
        if clean == size || base == size {
            return Ok(ThreadSpec {
                standard: if tapered { "bspt" } else { "bspp" }.to_string(),
                designation: format!("{} {}", size, if tapered { "BSPT" } else { "BSPP" }),
                major_mm,
                pitch_mm: round_dp(25.4 / tpi, 4),
                tap_drill_mm: drill,
                tpi: Some(tpi),
                tapered,
            });
        }
    }
    Err(format!("Unsupported BSP thread designation: {designation}."))
}

/// Parse any supported thread designation (Metric, NPT, BSP, or Imperial UNC/UNF).
pub fn parse_thread_spec(designation: &str, pitch_mm: Option<f64>) -> Result<ThreadSpec, String> {
    let trimmed = designation.trim();
    let upper = trimmed.to_uppercase();
    if upper.starts_with('M') {
        let base = upper.split(['X', '×']).next().unwrap_or(&upper).trim();
        let p = pitch_mm.or_else(|| {
            if let Some(rest) = upper.split(['X', '×']).nth(1) {
                rest.trim().parse::<f64>().ok()
            } else {
                metric_coarse_row(base).map(|(_, p, _)| p)
            }
        });
        let (d, p) = metric_thread(trimmed, p)?;
        let drill = standard_pilot(d, p, None);
        return Ok(ThreadSpec {
            standard: "metric".to_string(),
            designation: format!("M{} x {}", fmt_g(d), fmt_g(p)),
            major_mm: d,
            pitch_mm: p,
            tap_drill_mm: drill,
            tpi: None,
            tapered: false,
        });
    }
    if upper.contains("NPT") {
        return npt_thread(trimmed);
    }
    if upper.contains("BSP") || upper.starts_with('G') || upper.starts_with('R') {
        return bsp_thread(trimmed);
    }
    imperial_thread(trimmed)
}

pub fn metric_coarse_row(size: &str) -> Option<(f64, f64, f64)> {
    let key = size.trim().to_uppercase();
    METRIC_THREADS
        .iter()
        .find(|&&(k, _, _, _)| k == key)
        .map(|&(_, major, pitch, drill)| (major, pitch, drill))
}

/// Parse a metric thread designation (`milling_tapping.metric_thread`).
pub fn metric_thread(size: &str, pitch: Option<f64>) -> Result<(f64, f64), String> {
    static RE: OnceLock<Regex> = OnceLock::new();
    let re = RE.get_or_init(|| {
        Regex::new(r"^M(\d+(?:\.\d+)?)(?:\s*[X×]\s*(\d+(?:\.\d+)?))?$").unwrap()
    });
    let upper = size.trim().to_uppercase();
    let Some(caps) = re.captures(&upper) else {
        return Err(format!("Unsupported metric thread designation: {size}."));
    };
    let pitch = match pitch {
        Some(p) if p.is_finite() && p > 0.0 => p,
        _ => return Err("thread pitch must be a positive finite number.".to_string()),
    };
    if let Some(m2) = caps.get(2) {
        let designated: f64 = m2
            .as_str()
            .parse()
            .map_err(|_| format!("Unsupported metric thread designation: {size}."))?;
        if (designated - pitch).abs() > 1e-6 {
            return Err("The pitch differs from the thread designation.".to_string());
        }
    }
    let major: f64 = caps[1]
        .parse()
        .map_err(|_| format!("Unsupported metric thread designation: {size}."))?;
    Ok((major, pitch))
}

pub fn assumed_tap_vc(group: Option<&str>) -> f64 {
    match group {
        Some("CN-ST") => 10.0,
        Some("CN-SS") => 5.0,
        Some("CN-AL") => 20.0,
        Some("CN-CU") => 15.0,
        Some("CN-HD") => 3.0,
        Some("CN-PL") => 15.0,
        Some("CN-GF") => 5.0,
        _ => 5.0,
    }
}

pub fn assumed_lead_threads(kind: &str) -> Option<f64> {
    match kind {
        "spiral_point" => Some(4.5),
        "spiral_flute" => Some(2.5),
        "forming" => Some(2.5),
        "machine" => Some(3.5),
        _ => None,
    }
}

pub fn is_forming_iso(iso: Option<&str>) -> bool {
    matches!(iso, Some("P" | "M" | "N"))
}

pub fn tap_order(through: bool) -> &'static [&'static str] {
    if through {
        TAP_ORDER_THROUGH
    } else {
        TAP_ORDER_BLIND
    }
}

fn minor_td1_grade6_um(pitch_rounded: f64) -> Option<f64> {
    let table: &[(f64, f64)] = &[
        (0.25, 56.0),
        (0.3, 85.0),
        (0.35, 100.0),
        (0.4, 112.0),
        (0.45, 125.0),
        (0.5, 140.0),
        (0.6, 160.0),
        (0.7, 180.0),
        (0.75, 190.0),
        (0.8, 200.0),
        (1.0, 236.0),
        (1.25, 265.0),
        (1.5, 300.0),
        (1.75, 335.0),
        (2.0, 375.0),
        (2.5, 450.0),
        (3.0, 500.0),
        (3.5, 560.0),
        (4.0, 600.0),
        (4.5, 670.0),
        (5.0, 710.0),
        (5.5, 750.0),
        (6.0, 800.0),
    ];
    table
        .iter()
        .find(|&&(p, _)| (p - pitch_rounded).abs() <= 1e-9)
        .map(|&(_, um)| um)
}

fn minor_grade_factor(grade: u8) -> f64 {
    match grade {
        4 => 0.63,
        5 => 0.8,
        6 => 1.0,
        7 => 1.25,
        8 => 1.6,
        _ => 1.0,
    }
}

/// Normalize tap type string into canonical key (`milling_tapping.tap_kind`).
pub fn tap_kind(value: Option<&str>) -> Option<&'static str> {
    let raw = value?.trim().to_lowercase();
    if raw.is_empty() {
        return None;
    }
    let mut text = String::with_capacity(raw.len());
    let mut prev_sp = false;
    for ch in raw.chars() {
        if ch.is_whitespace() || ch == '_' || ch == '-' {
            if !prev_sp {
                text.push(' ');
                prev_sp = true;
            }
        } else {
            text.push(ch);
            prev_sp = false;
        }
    }
    if text.contains("point") || text.contains("gun") {
        Some("spiral_point")
    } else if text.contains("spiral") || text.contains("helical") {
        Some("spiral_flute")
    } else if text.contains("form") || text.contains("roll") || text.contains("fluteless") {
        Some("forming")
    } else if text.contains("hand") {
        Some("hand")
    } else if text.contains("machine") || text.contains("straight") {
        Some("machine")
    } else {
        None
    }
}

/// Standard pilot hole diameter of a metric thread (`milling_tapping.standard_pilot`).
pub fn standard_pilot(diameter: f64, pitch: f64, kind: Option<&str>) -> f64 {
    if kind == Some("forming") {
        return round_dp(diameter - 0.45 * pitch, 2);
    }
    let key = format!("M{}", fmt_g(diameter));
    if let Some((_, coarse_pitch, drill)) = metric_coarse_row(&key) {
        if (coarse_pitch - pitch).abs() <= 1e-6 {
            return drill;
        }
    }
    round_dp(diameter - pitch, 2)
}

/// `(smallest, largest)` minor diameter of an internal metric thread (`milling_tapping.minor_band`).
pub fn minor_band(diameter: f64, pitch: f64, tolerance: Option<&str>) -> (f64, f64) {
    static RE: OnceLock<Regex> = OnceLock::new();
    let re = RE.get_or_init(|| Regex::new(r"^\s*([4-8])\s*([GH])\s*$").unwrap());
    let tol_str = tolerance
        .filter(|s| !s.trim().is_empty())
        .unwrap_or(ASSUMED_TOLERANCE)
        .to_uppercase();
    let (grade, position) = if let Some(caps) = re.captures(&tol_str) {
        (caps[1].parse::<u8>().unwrap_or(6), caps[2].to_string())
    } else {
        (6u8, "H".to_string())
    };
    let td1 = minor_td1_grade6_um(round_dp(pitch, 3)).unwrap_or_else(|| {
        if pitch < 1.0 {
            433.0 * pitch - 190.0 * pitch.powf(1.22)
        } else {
            230.0 * pitch.powf(0.7)
        }
    });
    let deviation = if position == "G" {
        (15.0 + 11.0 * pitch) / 1000.0
    } else {
        0.0
    };
    let low = diameter - 1.082532 * pitch + deviation;
    (
        round_dp(low, 4),
        round_dp(low + td1 * minor_grade_factor(grade) / 1000.0, 4),
    )
}

/// Why the pilot hole `drill` does not fit this tap; `None` when it fits (`milling_tapping.pilot_refusal`).
pub fn pilot_refusal(tap: &Value, drill: Option<f64>, tolerance: Option<&str>) -> Option<String> {
    let diameter = pos_num(tap.get("diameter_mm"))?;
    let pitch = pos_num(tap.get("pitch_mm"))?;
    let drill = pos_f64(drill)?;
    let eff_tol = tolerance
        .filter(|s| !s.is_empty())
        .or_else(|| tap.get("tolerance").and_then(Value::as_str).filter(|s| !s.is_empty()));
    let (low, high) = minor_band(diameter, pitch, eff_tol);
    if tap.get("tap_type").and_then(Value::as_str) == Some("forming") {
        let pilot = pos_num(tap.get("tap_drill_mm"))
            .unwrap_or_else(|| standard_pilot(diameter, pitch, Some("forming")));
        let band = FORMING_PILOT_BAND * (high - low);
        if (drill - pilot).abs() > band + 1e-6 {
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
        let tol_label = eff_tol.unwrap_or(ASSUMED_TOLERANCE);
        return Some(format!(
            "the plan drills Ø{} mm; the pilot hole of this thread is Ø{:.3} to Ø{:.3} mm (minor diameter {})",
            fmt_g(drill),
            low,
            high,
            tol_label
        ));
    }
    None
}

/// Normalize tap specs with assumed values (`milling_tapping.tap_values`).
pub fn tap_values(specs: Option<&Value>) -> Option<Value> {
    let specs = specs?;
    let thread_val = specs
        .get("thread")
        .filter(|v| !v.is_null() && v.as_str().map_or(true, |s| !s.is_empty()))
        .or_else(|| specs.get("size"));
    let thread_str = val_str(thread_val);
    if thread_str.is_empty() {
        return None;
    }
    let mut pitch = pos_num(specs.get("pitch_mm")).or_else(|| pos_num(specs.get("pitch")));
    if pitch.is_none() {
        pitch = metric_coarse_row(&thread_str).map(|(_, p, _)| p);
    }
    let (diameter, pitch) = metric_thread(&thread_str, pitch).ok()?;
    let kind = tap_kind(specs.get("tap_type").and_then(Value::as_str));
    let mut assumed: Vec<String> = Vec::new();

    let mut hand = val_str(specs.get("hand")).trim().to_lowercase();
    if hand.is_empty() {
        hand = "right".to_string();
        assumed.push("hand".to_string());
    }
    let pilot = match pos_num(specs.get("tap_drill_mm")) {
        Some(p) => p,
        None => {
            assumed.push("tap_drill_mm".to_string());
            standard_pilot(diameter, pitch, kind)
        }
    };
    let mut lead = pos_num(specs.get("lead_length_mm"));
    if lead.is_none() {
        if let Some(k) = kind {
            if let Some(lt) = assumed_lead_threads(k) {
                lead = Some(round_dp(lt * pitch, 3));
                assumed.push("lead_length_mm".to_string());
            }
        }
    }
    let mut tolerance = val_str(specs.get("tolerance")).trim().to_string();
    if tolerance.is_empty() {
        tolerance = ASSUMED_TOLERANCE.to_string();
        assumed.push("tolerance".to_string());
    }
    let mut depth = pos_num(specs.get("max_thread_depth_mm"))
        .or_else(|| pos_num(specs.get("max_depth_mm")));
    let overall = pos_num(specs.get("overall_length_mm"));
    let shank = pos_num(specs.get("shank_diameter_mm")).or_else(|| pos_num(specs.get("shank_mm")));
    if depth.is_none() {
        if let (Some(ov), Some(sh)) = (overall, shank) {
            if sh < pilot - 1e-6 {
                let grip = match pos_num(specs.get("holder_grip_mm")) {
                    Some(g) => g,
                    None => {
                        assumed.push("holder_grip_mm".to_string());
                        ASSUMED_TAP_HOLDER_GRIP_MM
                    }
                };
                if ov > grip {
                    depth = Some(round_dp(ov - grip, 3));
                }
            }
        }
    }
    if depth.is_none() {
        depth = Some(round_dp(ASSUMED_TAP_DEPTH_RATIO * diameter, 3));
        assumed.push("depth_mm".to_string());
    }
    let flutes = match pos_num(specs.get("flutes")).or_else(|| pos_num(specs.get("num_flutes"))) {
        Some(f) => f as i64,
        None => {
            assumed.push("flutes".to_string());
            ASSUMED_TAP_FLUTES
        }
    };
    let mut depth_val = depth.unwrap();
    if let Some(ov) = overall {
        depth_val = depth_val.min(ov);
    }
    let norm_hand = if matches!(hand.as_str(), "r" | "rh" | "right") {
        "right".to_string()
    } else {
        hand
    };

    let mut map = Map::new();
    map.insert("thread".to_string(), json!(format!("M{}", fmt_g(diameter))));
    map.insert("diameter_mm".to_string(), json!(diameter));
    map.insert("pitch_mm".to_string(), json!(pitch));
    map.insert(
        "tap_type".to_string(),
        kind.map(|k| Value::String(k.to_string()))
            .unwrap_or(Value::Null),
    );
    map.insert("hand".to_string(), json!(norm_hand));
    map.insert("tap_drill_mm".to_string(), json!(pilot));
    map.insert(
        "lead_length_mm".to_string(),
        lead.map(|v| json!(v)).unwrap_or(Value::Null),
    );
    map.insert("tolerance".to_string(), json!(tolerance));
    map.insert("depth_mm".to_string(), json!(depth_val));
    map.insert("flutes".to_string(), json!(flutes));
    map.insert(
        "tool_material".to_string(),
        specs.get("tool_material").cloned().unwrap_or(Value::Null),
    );
    if pos_num(specs.get("max_rpm")).is_some() {
        map.insert("max_rpm".to_string(), specs["max_rpm"].clone());
    }
    map.insert("assumed".to_string(), json!(assumed));
    Some(Value::Object(map))
}

/// `(nominal diameter, pitch)` of a plan thread (`milling_tapping.thread_size`).
pub fn thread_size(thread: &Value) -> (Option<f64>, Option<f64>) {
    let raw_size = thread
        .get("size")
        .filter(|v| !v.is_null() && v.as_str().map_or(true, |s| !s.is_empty()))
        .or_else(|| thread.get("thread_size"));
    let size = val_str(raw_size).trim().to_uppercase().replace(' ', "");
    let mut pitch = pos_num(thread.get("thread_pitch")).or_else(|| pos_num(thread.get("pitch")));
    if pitch.is_none() {
        let base = size.split('X').next().unwrap_or(&size);
        pitch = metric_coarse_row(base).map(|(_, p, _)| p);
    }
    match metric_thread(&size, pitch) {
        Ok((d, p)) => (Some(d), Some(p)),
        Err(_) => {
            let d = pos_num(thread.get("diameter"));
            match (d, pitch) {
                (Some(dv), Some(pv)) => (Some(dv), Some(pv)),
                _ => (None, None),
            }
        }
    }
}

pub fn thread_words(thread: &Value) -> String {
    match thread_size(thread) {
        (Some(d), Some(p)) => format!("M{} x {}", fmt_g(d), fmt_g(p)),
        _ => {
            let s = val_str(thread.get("size"));
            if s.is_empty() {
                "thread".to_string()
            } else {
                s
            }
        }
    }
}

/// How deep the tap tip goes below the thread entry (`milling_tapping.tap_reach_needed`).
pub fn tap_reach_needed(thread: &Value, lead: Option<f64>) -> f64 {
    let depth = pos_num(thread.get("depth"))
        .or_else(|| pos_num(thread.get("hole_depth")))
        .unwrap_or(0.0);
    depth + lead.unwrap_or(0.0)
}

/// The deepest full thread of a standard machine tap (`milling_tapping.standard_thread_reach`).
pub fn standard_thread_reach(
    diameter: Option<f64>,
    pitch: Option<f64>,
    through: bool,
) -> Option<f64> {
    let d = pos_f64(diameter)?;
    let p = pos_f64(pitch)?;
    let first_kind = tap_order(through)[0];
    let lead = assumed_lead_threads(first_kind).unwrap_or(0.0) * p;
    Some(round_dp(ASSUMED_TAP_DEPTH_RATIO * d - lead, 3))
}

/// The full thread depth that a tap cuts in a blind hole (`milling_tapping.blind_thread_depth`).
pub fn blind_thread_depth(
    hole_depth: Option<f64>,
    pitch: Option<f64>,
    diameter: Option<f64>,
    lead: Option<f64>,
) -> Option<f64> {
    let hole = pos_f64(hole_depth)?;
    let p = pos_f64(pitch)?;
    let lead_mm = pos_f64(lead).unwrap_or(BLIND_LEAD_THREADS * p);
    let mut depth = hole - lead_mm - BLIND_TIP_CLEARANCE_THREADS * p;
    if let Some(reach) = standard_thread_reach(diameter, Some(p), false) {
        depth = depth.min(reach);
    }
    if depth > 1e-6 {
        Some(round_dp(depth, 3))
    } else {
        None
    }
}

/// Whether a thread has a depth of its own (`milling_tapping.own_depth`).
pub fn own_depth(thread: &Value) -> bool {
    let hole = pos_num(thread.get("hole_depth"));
    let depth = pos_num(thread.get("depth"));
    let margin = thread_size(thread).1.unwrap_or(0.0).max(1e-3);
    match (depth, hole) {
        (Some(_), None) => true,
        (Some(d), Some(h)) => d < h - margin,
        (None, _) => false,
    }
}

/// The deepest full thread that this tap cuts (`milling_tapping.tap_thread_reach`).
pub fn tap_thread_reach(tap: Option<&Value>, pitch: Option<f64>, through: bool) -> Option<f64> {
    let tap = tap?;
    let mut values = Vec::new();
    if let Some(f) = pos_num(tap.get("flute_mm")) {
        values.push(f);
    }
    if let Some(r) = pos_num(tap.get("reach_mm")) {
        values.push(r);
    }
    let p = pos_f64(pitch)?;
    let min_val = values.into_iter().reduce(f64::min)?;
    let lead = pos_num(tap.get("lead_length_mm")).unwrap_or_else(|| {
        let tap_type = tap.get("tap_type").and_then(Value::as_str);
        let kind = tap_type
            .filter(|k| assumed_lead_threads(k).is_some())
            .unwrap_or(tap_order(through)[0]);
        assumed_lead_threads(kind).unwrap_or(0.0) * p
    });
    Some(round_dp(min_val - lead, 3))
}

/// True when the far end of a threaded hole breaks open into free space — either a two-sided
/// through hole (`through`) or a single-wall cross-hole opening into an internal bore/cavity
/// (`through_wall` / `far_end_open`).
pub fn thread_is_open_exit(thread: &Value) -> bool {
    thread.get("through").and_then(Value::as_bool).unwrap_or(false)
        || thread.get("through_wall").and_then(Value::as_bool).unwrap_or(false)
        || thread.get("far_end_open").and_then(Value::as_bool).unwrap_or(false)
}

/// The thread as the tap makes it (`milling_tapping.made_thread`).
pub fn made_thread(thread: &Value, tap: Option<&Value>) -> Value {
    let Some(hole) = pos_num(thread.get("hole_depth")) else {
        return thread.clone();
    };
    if own_depth(thread) {
        return thread.clone();
    }
    let (diameter, pitch) = thread_size(thread);
    let through = thread_is_open_exit(thread);
    let limit = tap.and_then(|t| tap_thread_reach(Some(t), pitch, through));
    if through {
        let mut reach = standard_thread_reach(diameter, pitch, true);
        if let Some(lim) = limit {
            reach = Some(match reach {
                Some(r) => r.min(lim),
                None => lim,
            });
        }
        if reach.map_or(true, |r| hole <= r + 1e-3) {
            if pos_num(thread.get("depth")) != Some(hole) {
                let mut out = thread.clone();
                if let Some(obj) = out.as_object_mut() {
                    obj.insert("depth".to_string(), json!(hole));
                }
                return out;
            }
            return thread.clone();
        }
        let mut out = thread.clone();
        if let Some(obj) = out.as_object_mut() {
            obj.insert("depth".to_string(), json!(reach.unwrap()));
            obj.insert("depth_assumed".to_string(), json!(true));
        }
        return out;
    }
    let mut tap_lead = None;
    if let Some(t) = tap {
        tap_lead = pos_num(t.get("lead_length_mm"));
        if tap_lead.is_none() {
            if let (Some(p), Some(k)) = (pitch, t.get("tap_type").and_then(Value::as_str)) {
                if let Some(lt) = assumed_lead_threads(k) {
                    tap_lead = Some(lt * p);
                }
            }
        }
    }
    let mut made = blind_thread_depth(Some(hole), pitch, diameter, tap_lead);
    if let (Some(m), Some(lim)) = (made, limit) {
        if lim > 1e-6 {
            made = Some(round_dp(m.min(lim), 3));
        }
    }
    if let Some(m) = made {
        let mut out = thread.clone();
        if let Some(obj) = out.as_object_mut() {
            obj.insert("depth".to_string(), json!(m));
            obj.insert("depth_assumed".to_string(), json!(true));
        }
        out
    } else {
        thread.clone()
    }
}

/// Why a tap of this lead cannot cut this blind thread (`milling_tapping.blind_tip_refusal`).
pub fn blind_tip_refusal(thread: &Value, lead: Option<f64>) -> Option<String> {
    if thread_is_open_exit(thread) {
        if let (Some(clear), Some(hole), Some(depth), Some(lead)) = (
            pos_num(thread.get("far_clearance_mm")),
            pos_num(thread.get("hole_depth")),
            pos_num(thread.get("depth")),
            pos_f64(lead),
        ) {
            let protrusion = depth + lead - hole;
            if protrusion > clear - 1e-3 {
                return Some(format!(
                    "{}: the tap tip protrudes {} mm into the internal cavity, which has only {} mm clearance.",
                    thread_words(thread),
                    fmt_g(round_dp(protrusion, 3)),
                    fmt_g(round_dp(clear, 3)),
                ));
            }
        }
        return None;
    }
    let hole = pos_num(thread.get("hole_depth"))?;
    let pitch = thread_size(thread).1?;
    let depth = pos_num(thread.get("depth"));
    let Some(depth) = depth else {
        return Some(format!(
            "{}: the {} mm blind hole is too short for a thread.",
            thread_words(thread),
            fmt_g(hole)
        ));
    };
    let lead = pos_f64(lead)?;
    let needed = round_dp(depth + lead + BLIND_TIP_CLEARANCE_THREADS * pitch, 3);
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

/// Why this tap cannot tap this thread: `None` when it can, `Some("")` when wrong size,
/// else the customer-facing reason (`milling_tapping.tap_refusal`).
pub fn tap_refusal(
    tap: &Value,
    thread: &Value,
    iso: Option<&str>,
    owned: bool,
) -> Option<String> {
    let (diameter, pitch) = thread_size(thread);
    let (Some(diameter), Some(pitch)) = (diameter, pitch) else {
        return Some(String::new());
    };
    let (Some(tap_d), Some(tap_p)) = (
        pos_num(tap.get("diameter_mm")),
        pos_num(tap.get("pitch_mm")),
    ) else {
        return Some(String::new());
    };
    if (tap_d - diameter).abs() > 1e-3 || (tap_p - pitch).abs() > 1e-6 {
        return Some(String::new());
    }
    let words = thread_words(thread);
    let thread_hand = thread
        .get("hand")
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
        .unwrap_or("right")
        .to_lowercase();
    let starts = fin_num(thread.get("starts")).unwrap_or(1.0) as i64;
    if !matches!(thread_hand.as_str(), "right" | "rh" | "r") || starts != 1 {
        return Some(format!(
            "{words}: we tap right-hand single-start threads only."
        ));
    }
    let tap_hand = tap
        .get("hand")
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
        .unwrap_or("right")
        .to_lowercase();
    if !matches!(tap_hand.as_str(), "right" | "rh" | "r") {
        return Some(String::new());
    }
    let kind = tap.get("tap_type").and_then(Value::as_str);
    let through = thread_is_open_exit(thread);
    let order = tap_order(through);
    if !kind.map_or(false, |k| order.contains(&k)) {
        if kind == Some("spiral_point") && !through {
            return Some(format!(
                "{words}: a spiral point tap pushes the chips into the blind hole."
            ));
        }
        return Some(String::new());
    }
    if kind == Some("forming") && (!owned || !is_forming_iso(iso)) {
        return Some(String::new());
    }
    let thread_class = thread
        .get("thread_class")
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty());
    if let Some(pilot_msg) = pilot_refusal(tap, pos_num(thread.get("drill_mm")), thread_class) {
        return Some(format!("{words}: {pilot_msg}."));
    }
    if let (Some(tc), Some(tt)) = (
        thread_class,
        tap.get("tolerance").and_then(Value::as_str).filter(|s| !s.is_empty()),
    ) {
        if tc != tt {
            return Some(format!("{words}: no tap of the tolerance class {tc}."));
        }
    }
    let needed = tap_reach_needed(thread, pos_num(tap.get("lead_length_mm")));
    let reach = match (pos_num(tap.get("flute_mm")), pos_num(tap.get("reach_mm"))) {
        (Some(f), Some(r)) => Some(f.min(r)),
        (Some(f), None) => Some(f),
        (None, Some(r)) => Some(r),
        (None, None) => None,
    };
    if let Some(r) = reach {
        if r < needed - 1e-6 {
            let tap_assumed: HashSet<&str> = tap
                .get("assumed")
                .and_then(Value::as_array)
                .map(|arr| arr.iter().filter_map(Value::as_str).collect())
                .unwrap_or_default();
            let assumed = if tap_assumed.contains("depth_mm") || tap_assumed.contains("holder_grip_mm")
            {
                " (assumed)"
            } else {
                ""
            };
            return Some(format!(
                "{words}: the tap reaches {} mm{assumed}; the thread and the tap lead need {} mm.",
                fmt_g(r),
                fmt_g(needed)
            ));
        }
    }
    let mut lead = pos_num(tap.get("lead_length_mm"));
    if lead.is_none() {
        if let Some(k) = kind {
            if let Some(lt) = assumed_lead_threads(k) {
                lead = Some(lt * pitch);
            }
        }
    }
    blind_tip_refusal(thread, lead)
}

/// The travel of the tap from the R plane (`milling_tapping.tap_stroke`).
pub fn tap_stroke(diameter: f64, depth: f64, lead: Option<f64>) -> f64 {
    TAP_APPROACH_MM.max(diameter / 2.0) + depth.max(0.0) + lead.unwrap_or(0.0)
}

/// Whether a thread belongs to a through hole (`milling_tapping.thread_through`).
pub fn thread_through(hole: Option<&Value>, bounding_box: Option<&Value>) -> bool {
    let Some(hole) = hole else {
        return false;
    };
    if let Some(b) = hole.get("through").and_then(Value::as_bool) {
        return b;
    }
    let axis = hole.get("axis").and_then(Value::as_object);
    let mut best_axis: Option<&str> = None;
    let mut best_val = 0.0;
    if let Some(ax) = axis {
        for key in ["x", "y", "z"] {
            let v = fin_num(ax.get(key)).unwrap_or(0.0).abs();
            if v > best_val {
                best_val = v;
                best_axis = Some(key);
            }
        }
    }
    let depth = pos_num(hole.get("depth"));
    let extent = match (best_axis, bounding_box.and_then(Value::as_object)) {
        (Some(name), Some(bb)) => {
            match (
                fin_num(bb.get(&format!("{name}_max"))),
                fin_num(bb.get(&format!("{name}_min"))),
            ) {
                (Some(mx), Some(mn)) => Some(mx - mn),
                _ => None,
            }
        }
        _ => None,
    };
    match (depth, extent) {
        (Some(d), Some(e)) if e > 0.0 => d >= e - 0.1,
        _ => false,
    }
}

pub fn tap_rank(kind: Option<&str>, through: bool) -> usize {
    let order = tap_order(through);
    match kind {
        Some(k) => order.iter().position(|&item| item == k).unwrap_or(order.len()),
        None => order.len(),
    }
}

/// `(the cutting data of a tap, the assumed fields)` (`milling_tapping.tap_cutting`).
pub fn tap_cutting(
    cutting: Option<&Value>,
    keys: &[&str],
    group: Option<&str>,
) -> (Value, Vec<String>) {
    let group_table = cutting.and_then(|c| c.get("tap")).and_then(Value::as_object);
    let grade_table = cutting
        .and_then(|c| c.get("tap_grade"))
        .and_then(Value::as_object);
    let mut cut: Option<Map<String, Value>> = None;
    for table in [grade_table, group_table].into_iter().flatten() {
        for &key in keys {
            if key.is_empty() {
                continue;
            }
            if let Some(row) = table.get(key).and_then(Value::as_object) {
                cut = Some(row.clone());
                break;
            }
        }
        if cut.is_some() {
            break;
        }
    }
    let mut map = cut.unwrap_or_default();
    if pos_num(map.get("vc_m_min")).is_some() {
        return (Value::Object(map), Vec::new());
    }
    map.insert("vc_m_min".to_string(), json!(assumed_tap_vc(group)));
    (Value::Object(map), vec!["vc_m_min".to_string()])
}

fn peck_levels(stroke: f64, step: f64) -> Vec<f64> {
    let count = ((stroke / step) - 1e-9).ceil() as usize;
    (1..=count)
        .map(|index| (step * (index as f64)).min(stroke))
        .collect()
}

/// Output of `tapping_seconds`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TappingTiming {
    pub rpm: i64,
    pub feed_mm_min: f64,
    pub seconds: f64,
}

/// The time of one rigid tapping cycle (`milling_tapping.tapping_seconds`).
pub fn tapping_seconds(
    diameter: f64,
    pitch: f64,
    stroke: f64,
    vc_m_min: f64,
    max_rpm: Option<f64>,
    max_feed_mm_min: Option<f64>,
    peck_mm: Option<f64>,
) -> TappingTiming {
    let mut limit = max_rpm.filter(|&v| v > 0.0);
    if let Some(mf) = max_feed_mm_min.filter(|&v| v > 0.0) {
        let feed_rpm = mf / pitch;
        limit = Some(match limit {
            Some(l) => l.min(feed_rpm),
            None => feed_rpm,
        });
    }
    let mut rpm = 1000.0 * vc_m_min / (PI * diameter);
    if let Some(l) = limit {
        rpm = rpm.min(l.floor());
    }
    let rpm_i = (rpm.round_ties_even() as i64).max(1);
    let feed = (rpm_i as f64) * pitch;
    let travel = match peck_mm.filter(|&p| p > 0.0 && stroke > p) {
        Some(p) => peck_levels(stroke, p).into_iter().map(|lv| 2.0 * lv).sum(),
        None => 2.0 * stroke,
    };
    TappingTiming {
        rpm: rpm_i,
        feed_mm_min: feed,
        seconds: travel / feed * 60.0,
    }
}

pub fn rigid_tapping(machine: Option<&Value>) -> String {
    machine
        .and_then(|m| m.get("rigid_tapping"))
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
        .unwrap_or(ASSUMED_RIGID_TAPPING)
        .to_string()
}

pub fn assumed_words(assumed: &[String]) -> Vec<String> {
    let unique = dedup_preserve(assumed.to_vec());
    unique
        .into_iter()
        .map(|key| {
            let desc = match key.as_str() {
                "hand" => "right hand".to_string(),
                "tap_drill_mm" => "pilot = standard tap drill".to_string(),
                "lead_length_mm" => "lead by tap type".to_string(),
                "tolerance" => "tolerance class 6H".to_string(),
                "depth_mm" => "tapping depth 3 x D".to_string(),
                "flutes" => "3 flutes".to_string(),
                "holder_grip_mm" => {
                    format!(
                        "holder grip {} mm (reduced-shank tap)",
                        fmt_g(ASSUMED_TAP_HOLDER_GRIP_MM)
                    )
                }
                "vc_m_min" => "cutting speed by material group".to_string(),
                "thread_depth" => {
                    "thread depth = hole depth less the tap lead and one pitch (blind), at most the reach of a standard tap less its lead".to_string()
                }
                other => other.to_string(),
            };
            format!("{desc} (assumed)")
        })
        .collect()
}

/// Tap life in cutting minutes (`milling_catalogue.tap_life_minutes`).
pub fn tap_life_minutes(context: Option<&Value>, family: Option<&str>) -> Option<f64> {
    let iso = catalogue_tool_group(family);
    let key = format!("tap:{}", iso.unwrap_or(""));
    let minutes = context
        .and_then(|c| c.get("life"))
        .and_then(|l| l.get("minutes"))
        .and_then(|m| pos_num(m.get(&key)));
    minutes.or_else(|| assumed_tool_life("tap", iso))
}

/// Time of one tapped thread (`milling_catalogue.tap_timing`).
pub fn tap_timing(
    tool: &Value,
    cutting: Option<&Value>,
    depth: f64,
    group: Option<&str>,
    machine: Option<&Value>,
    keys: &[&str],
) -> Option<Value> {
    let diameter = pos_num(tool.get("diameter_mm"))?;
    let pitch = pos_num(tool.get("pitch_mm"))?;
    let mut all_keys: Vec<String> = keys.iter().map(|s| s.to_string()).collect();
    if let Some(a) = tool.get("assembly_id").and_then(Value::as_str) {
        all_keys.push(a.to_string());
    }
    if let Some(tm) = tool.get("tool_material").and_then(Value::as_str) {
        all_keys.push(tm.to_string());
    }
    let key_refs: Vec<&str> = all_keys.iter().map(|s| s.as_str()).collect();
    let (cut, cut_assumed) = tap_cutting(cutting, &key_refs, group);
    let mut limits = Vec::new();
    if let Some(v) = machine.and_then(|m| pos_num(m.get("maximum_spindle_speed_rpm"))) {
        limits.push(v);
    }
    if let Some(v) = pos_num(cut.get("max_rpm")) {
        limits.push(v);
    }
    if let Some(v) = pos_num(tool.get("max_rpm")) {
        limits.push(v);
    }
    let max_rpm = limits.into_iter().reduce(f64::min);
    let stroke = tap_stroke(diameter, depth, pos_num(tool.get("lead_length_mm")));
    let vc = fin_num(cut.get("vc_m_min"))?;
    let timing = tapping_seconds(
        diameter,
        pitch,
        stroke,
        vc,
        max_rpm,
        machine.and_then(|m| pos_num(m.get("max_cutting_feed_mm_min"))),
        pos_num(cut.get("peck_depth_mm")),
    );
    let mut assumed = cut_assumed;
    if let Some(arr) = tool.get("assumed").and_then(Value::as_array) {
        for item in arr {
            if let Some(s) = item.as_str() {
                assumed.push(s.to_string());
            }
        }
    }
    Some(json!({
        "rpm": timing.rpm,
        "feed_mm_min": timing.feed_mm_min,
        "seconds": timing.seconds,
        "assumed": assumed,
    }))
}

pub fn tap_cost(
    tool: &Value,
    cutting: Option<&Value>,
    rates: &Value,
    context: Option<&Value>,
    family: Option<&str>,
    group: Option<&str>,
    depth: f64,
    timed_only: bool,
) -> Option<f64> {
    let unit_price = fin_num(tool.get("price_inr")).unwrap_or(0.0)
        / fin_num(tool.get("pack_qty")).unwrap_or(1.0).max(1.0);
    let machine = context.and_then(|c| c.get("machine"));
    let timing = tap_timing(tool, cutting, depth.max(0.001), group, machine, &[]);
    let minutes = tap_life_minutes(context, family);
    match (timing, minutes) {
        (Some(t), Some(m)) if m > 0.0 => {
            let hourly = fin_num(rates.get("rate_per_hour")).unwrap_or(0.0)
                + fin_num(rates.get("labor_rate_per_hour")).unwrap_or(0.0);
            let seconds = fin_num(t.get("seconds")).unwrap_or(0.0);
            Some(seconds / 60.0 * (hourly / 60.0 + unit_price / m))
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

/// Select the machine tap of a threading step (`milling_catalogue.tap_cutter`).
pub fn tap_cutter(
    threads: &[Value],
    cutters: &[Value],
    material: Option<&str>,
    context_override: Option<&Value>,
) -> (Option<Value>, Option<String>) {
    let items: Vec<Value> = threads
        .iter()
        .filter(|item| item.is_object())
        .map(|item| made_thread(item, None))
        .collect();
    if items.is_empty() {
        return (None, None);
    }
    let taps: Vec<&Value> = cutters
        .iter()
        .filter(|c| c.get("category").and_then(Value::as_str) == Some("tap"))
        .collect();
    let context = context_override.or_else(|| {
        taps.iter()
            .find_map(|c| c.get("cost_context").filter(|v| v.is_object()))
    });
    let family = context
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
    let iso = catalogue_tool_group(family);
    let through = items.iter().all(|item| thread_is_open_exit(item));

    let is_cat = |c: &Value| {
        c.get("source").and_then(Value::as_str) == Some("catalogue")
            || c.get("owned").and_then(Value::as_bool) == Some(false)
    };

    let mut fitting: Vec<&Value> = Vec::new();
    let mut reasons: Vec<(usize, String)> = Vec::new();
    for &cutter in &taps {
        let made: Vec<Value> = threads
            .iter()
            .filter(|item| item.is_object())
            .map(|item| made_thread(item, Some(cutter)))
            .collect();
        let found = made
            .iter()
            .find_map(|item| tap_refusal(cutter, item, iso, !is_cat(cutter)));
        match found {
            None => fitting.push(cutter),
            Some(r) if !r.is_empty() => {
                reasons.push((tap_rank(cutter.get("tap_type").and_then(Value::as_str), through), r));
            }
            Some(_) => {}
        }
    }
    if fitting.is_empty() {
        reasons.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
        let msg = reasons
            .into_iter()
            .next()
            .map(|(_, r)| r)
            .unwrap_or_else(|| {
                format!(
                    "{}: no machine tap that we have or can buy.",
                    thread_words(&items[0])
                )
            });
        return (None, Some(msg));
    }

    let deepest = |cutter: &Value| -> f64 {
        threads
            .iter()
            .filter(|t| t.is_object())
            .map(|t| {
                let m = made_thread(t, Some(cutter));
                pos_num(m.get("depth"))
                    .or_else(|| pos_num(m.get("hole_depth")))
                    .unwrap_or(0.0)
            })
            .fold(0.0_f64, f64::max)
    };

    let owned: Vec<&Value> = fitting.iter().copied().filter(|c| !is_cat(c)).collect();
    let mut market: Vec<&Value> = fitting.iter().copied().filter(|c| is_cat(c)).collect();

    let mut owned_best: Option<(usize, f64, String, &Value)> = None;
    for c in owned {
        let r = tap_rank(c.get("tap_type").and_then(Value::as_str), through);
        let d = -round_dp(deepest(c), 3);
        let id = val_str(c.get("id"));
        let replace = match &owned_best {
            None => true,
            Some((br, bd, bid, _)) => {
                r.cmp(br)
                    .then_with(|| d.total_cmp(bd))
                    .then_with(|| id.cmp(bid))
                    == std::cmp::Ordering::Less
            }
        };
        if replace {
            owned_best = Some((r, d, id, c));
        }
    }
    let owned_choice = owned_best.map(|(_, _, _, c)| c);

    if !market.is_empty() {
        let best_rank = market
            .iter()
            .map(|c| tap_rank(c.get("tap_type").and_then(Value::as_str), through))
            .min()
            .unwrap_or(usize::MAX);
        market.retain(|c| tap_rank(c.get("tap_type").and_then(Value::as_str), through) == best_rank);
    }

    let depth = items
        .iter()
        .map(|it| {
            pos_num(it.get("depth"))
                .or_else(|| pos_num(it.get("hole_depth")))
                .unwrap_or(0.0)
        })
        .fold(0.0_f64, f64::max);
    let eff_depth = if depth > 0.0 { depth } else { 1.0 };

    let empty_rates = Value::Object(Map::new());
    let rates = context.and_then(|c| c.get("rates")).unwrap_or(&empty_rates);
    let group = crate::util::milling_cutting_group(family);
    let cutting = rates
        .get("cutting_data")
        .and_then(|cd| cd.get("groups"))
        .and_then(|g| g.get(group));

    let mut bought_best: Option<(f64, f64, String, &Value)> = None;
    for c in market {
        let d = -round_dp(deepest(c), 3);
        let cost = tap_cost(c, cutting, rates, context, family, Some(group), eff_depth, false)
            .unwrap_or(f64::INFINITY);
        let id = val_str(c.get("id"));
        let replace = match &bought_best {
            None => true,
            Some((bd, bc, bid, _)) => {
                d.total_cmp(bd)
                    .then_with(|| cost.total_cmp(bc))
                    .then_with(|| id.cmp(bid))
                    == std::cmp::Ordering::Less
            }
        };
        if replace {
            bought_best = Some((d, cost, id, c));
        }
    }
    let bought_choice = bought_best.map(|(_, _, _, c)| c);

    let chosen = match (owned_choice, bought_choice) {
        (None, b) => b.cloned(),
        (o, None) => o.cloned(),
        (Some(o), Some(b)) => {
            let rule = purchase_rule(context);
            if rule == WHEN_NEEDED {
                Some(o.clone())
            } else {
                let oc = tap_cost(o, cutting, rates, context, family, Some(group), eff_depth, true);
                let bc = tap_cost(b, cutting, rates, context, family, Some(group), eff_depth, true);
                match (oc, bc) {
                    (Some(oc), Some(bc)) => {
                        let saving = oc - bc;
                        if rule == LOWEST_PRICE {
                            Some(if saving > 1e-9 { b.clone() } else { o.clone() })
                        } else if saving > 1e-9
                            && saving * (items.len().max(1) as f64) >= tool_purchase_price(b)
                        {
                            Some(b.clone())
                        } else {
                            Some(o.clone())
                        }
                    }
                    _ => Some(o.clone()),
                }
            }
        }
    };
    (chosen, None)
}
