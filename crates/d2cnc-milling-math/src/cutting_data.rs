//! The one milling cutting-data resolver (`milling_cutting_data.py`, d2o#1651 & d2o#1680):
//! spindle speed, feed rate, radial chip thinning, spindle power limits, cutter deflection limits,
//! and assumed-value tracking.

use std::f64::consts::PI;

use serde::{Deserialize, Serialize};
use serde_json::{json, Map, Value};

use crate::roughing::{power_limit_map, specific_cutting_force};
use crate::util::{
    cutter_material, dedup_preserve, fin_num, fmt_g, pos_f64, pos_num, round_dp, tool_speed,
};

pub const ASSUMED_MAX_FEED_MM_MIN: f64 = 10_000.0;
pub const MIN_FEED_RATIO: f64 = 0.5;
pub const DRILL_EDGES: usize = 2;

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
pub const STALE_PREFIX: &str = "stale:";

/// Insert cutting-data key for an insert cutter kind; `None` for solid cutters (`end_mill`).
pub fn insert_data_key(kind: Option<&str>) -> Option<&'static str> {
    match kind? {
        "indexable_end_mill" | "face_mill" => Some("indexable"),
        "high_feed_mill" => Some("high_feed"),
        _ => None,
    }
}

pub fn is_drill_kind(category: Option<&str>) -> bool {
    matches!(
        category,
        Some("drill" | "drill_bit" | "spot_drill" | "reamer")
    )
}

/// The constrained cutting data of one cutter (`milling_cutting_data.Feeds`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Feeds {
    pub rpm: f64,
    pub feed_mm_min: f64,
    pub tooth_mm: f64,
    pub vc_m_min: f64,
    pub teeth: usize,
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
    /// Convert to the `Feeds.record()` dictionary shape.
    pub fn record(&self) -> Value {
        let mut map = Map::new();
        map.insert("rpm".to_string(), json!(round_dp(self.rpm, 1)));
        map.insert(
            "feed_mm_min".to_string(),
            json!(round_dp(self.feed_mm_min, 1)),
        );
        map.insert("fz_mm".to_string(), json!(round_dp(self.tooth_mm, 5)));
        map.insert("vc_m_min".to_string(), json!(round_dp(self.vc_m_min, 2)));
        map.insert("teeth".to_string(), json!(self.teeth));
        if let Some(ae) = self.ae_mm.filter(|&v| v != 0.0) {
            map.insert("ae_mm".to_string(), json!(round_dp(ae, 4)));
        }
        if let Some(ap) = self.ap_mm.filter(|&v| v != 0.0) {
            map.insert("ap_mm".to_string(), json!(round_dp(ap, 4)));
        }
        if let Some(defl) = self.deflection_mm {
            map.insert("deflection_mm".to_string(), json!(round_dp(defl, 5)));
            if let Some(lim) = self.deflection_limit_mm {
                map.insert("deflection_limit_mm".to_string(), json!(round_dp(lim, 5)));
            }
            if let Some(so) = self.stickout_mm {
                map.insert("stickout_mm".to_string(), json!(round_dp(so, 3)));
            }
        }
        if !self.held {
            map.insert("held".to_string(), json!(false));
        }
        if self.thinning != 1.0 {
            map.insert(
                "chip_thinning".to_string(),
                json!(round_dp(self.thinning, 4)),
            );
        }
        if !self.limits.is_empty() {
            map.insert("limits".to_string(), json!(self.limits));
        }
        if !self.assumed.is_empty() {
            map.insert("assumed".to_string(), json!(self.assumed));
        }
        Value::Object(map)
    }
}

/// Optional parameters for `resolve`.
#[derive(Debug, Clone, Default)]
pub struct ResolveOptions<'a> {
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

impl<'a> ResolveOptions<'a> {
    pub fn mill() -> Self {
        Self {
            operation: "mill",
            chip_thinning: true,
            ..Default::default()
        }
    }

    pub fn drill() -> Self {
        Self {
            operation: "drill",
            chip_thinning: true,
            ..Default::default()
        }
    }
}

/// Borrow the Setup values object of a mill without cloning.
#[inline]
pub(crate) fn machine_values_ref(machine: Option<&Value>) -> Option<&Map<String, Value>> {
    let m = machine?;
    if let Some(vals) = m.get("values").and_then(Value::as_object) {
        return Some(vals);
    }
    m.as_object()
}

/// Extract the Setup values of a mill from a profile (`{values}`), a machine row, or the values themselves.
pub fn machine_values(machine: Option<&Value>) -> Value {
    match machine_values_ref(machine) {
        Some(obj) => Value::Object(obj.clone()),
        None => Value::Object(Map::new()),
    }
}

/// The cutter kind of a tool record: a store category, a SubCAD tool type, or an indexable end mill by its name.
pub fn tool_kind(tool: &Value) -> Option<String> {
    let category = tool
        .get("category")
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
        .or_else(|| {
            tool.get("tool_type")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
        })?;
    if is_drill_kind(Some(category)) {
        return Some("drill".to_string());
    }
    if category == "end_mill" && tool.get("source").and_then(Value::as_str) != Some("catalogue") {
        let name = tool.get("name").and_then(Value::as_str).unwrap_or("");
        let asm_name = tool
            .get("assembly")
            .and_then(Value::as_object)
            .and_then(|a| a.get("name"))
            .and_then(Value::as_str)
            .unwrap_or("");
        if contains_ascii_ci(name, "indexable")
            || contains_ascii_ci(name, "insert")
            || contains_ascii_ci(asm_name, "indexable")
            || contains_ascii_ci(asm_name, "insert")
        {
            return Some("indexable_end_mill".to_string());
        }
    }
    Some(category.to_string())
}

#[inline]
fn contains_ascii_ci(haystack: &str, needle_lower: &str) -> bool {
    let hb = haystack.as_bytes();
    let nb = needle_lower.as_bytes();
    if nb.is_empty() || hb.len() < nb.len() {
        return false;
    }
    hb.windows(nb.len())
        .any(|w| w.iter().zip(nb).all(|(a, b)| a.to_ascii_lowercase() == *b))
}

fn largest(low: f64, high: f64, holds: impl Fn(f64) -> bool) -> f64 {
    if holds(high) {
        return high;
    }
    if !holds(low) {
        return low;
    }
    let mut lo = low;
    let mut hi = high;
    for _ in 0..60 {
        let mid = (lo + hi) / 2.0;
        if holds(mid) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    lo
}

fn deflection_model(
    tool: &Value,
    kind: Option<&str>,
    diameter: f64,
    group: Option<&str>,
    rpm: f64,
    reach_mm: Option<f64>,
    assumed: &mut Vec<String>,
) -> Option<(f64, f64, f64)> {
    let kc = specific_cutting_force(group)?;
    if rpm <= 0.0 {
        return None;
    }
    let mut flute = pos_num(tool.get("flute_mm"))
        .or_else(|| pos_num(tool.get("length_of_cut_mm")))
        .or_else(|| pos_num(tool.get("flute_length_mm")))
        .or_else(|| pos_num(tool.get("max_depth_mm")));
    if flute.is_none() {
        flute = Some(ASSUMED_FLUTE_RATIO * diameter);
        assumed.push("flute_length_mm".to_string());
    }
    let mut flute = flute.unwrap();
    let mut stickout = pos_num(tool.get("stickout_mm")).or_else(|| pos_num(tool.get("projection_mm")));
    if stickout.is_none() {
        stickout = Some(flute + ASSUMED_SHANK_OUT_RATIO * diameter);
        assumed.push("stickout_mm".to_string());
    }
    let stickout = stickout
        .unwrap()
        .max(flute)
        .max(pos_f64(reach_mm).unwrap_or(0.0));
    flute = flute.min(stickout);
    let shank = pos_num(tool.get("shank_diameter_mm"))
        .or_else(|| pos_num(tool.get("shank_mm")))
        .unwrap_or(diameter);
    let steel = insert_data_key(kind).is_some() || cutter_material(Some(tool)) == Some("hss");
    let modulus = if steel {
        YOUNGS_MODULUS_STEEL
    } else {
        YOUNGS_MODULUS_CARBIDE
    };
    let inertia = |d: f64| PI * d.powi(4) / 64.0;
    let compliance = (flute.powi(3) / inertia(FLUTE_DIAMETER_RATIO * diameter)
        + (stickout.powi(3) - flute.powi(3)) / inertia(shank))
        / (3.0 * modulus);
    Some((compliance, stickout, kc))
}

/// The one milling cutting-data resolver (`milling_cutting_data.resolve`).
pub fn resolve(
    tool: Option<&Value>,
    cutting: Option<&Value>,
    opts: &ResolveOptions<'_>,
) -> Option<Feeds> {
    let tool = tool?;
    let cutting = cutting?.as_object()?;
    let diameter = pos_num(tool.get("diameter_mm"))?;

    let drilling = opts.operation == "drill";
    let kind = if drilling {
        Some("drill".to_string())
    } else {
        tool_kind(tool)
    };
    let key = if drilling {
        "drill"
    } else {
        insert_data_key(kind.as_deref()).unwrap_or("end_mill")
    };
    let data = cutting.get(key).and_then(Value::as_object);
    let vc_raw = data.and_then(|d| pos_num(d.get("vc_m_min")));
    let speed = if key == "drill" || key == "end_mill" {
        tool_speed(vc_raw, key, Some(tool))
    } else {
        vc_raw
    }?;
    if speed <= 0.0 {
        return None;
    }

    let (teeth, tooth) = if drilling {
        let per_rev = data.and_then(|d| pos_num(d.get("feed_per_rev_ratio")))?;
        (DRILL_EDGES, per_rev * diameter / (DRILL_EDGES as f64))
    } else {
        let teeth_f = pos_num(tool.get("flutes"))
            .or_else(|| pos_num(tool.get("num_flutes")))
            .or_else(|| pos_num(tool.get("pockets")))
            .unwrap_or(0.0);
        let teeth = teeth_f as usize;
        if teeth == 0 {
            return None;
        }
        let tooth = if key == "end_mill" {
            let ratio = data.and_then(|d| pos_num(d.get("feed_per_tooth_ratio")))?;
            ratio * diameter
        } else {
            data.and_then(|d| pos_num(d.get("fz_mm")))?
        };
        (teeth, tooth)
    };
    if tooth <= 0.0 || teeth == 0 {
        return None;
    }

    let values = machine_values_ref(opts.machine);
    let mut limits: Vec<String> = Vec::new();
    let mut assumed: Vec<String> = Vec::new();

    let mut rpm = 1000.0 * speed / (PI * diameter);
    let rpm_caps = [
        (
            "machine_rpm",
            values.and_then(|v| pos_num(v.get("maximum_spindle_speed_rpm"))),
        ),
        (
            "tool_rpm",
            pos_num(tool.get("maximum_spindle_speed_rpm"))
                .or_else(|| pos_num(tool.get("max_rpm"))),
        ),
    ];
    for (name, cap) in rpm_caps {
        if let Some(top) = cap {
            if rpm > top + 1e-9 {
                rpm = top;
                limits.push(name.to_string());
            }
        }
    }

    let mut ae = pos_f64(opts.ae_mm);
    let top_feed = values.and_then(|v| pos_num(v.get("max_cutting_feed_mm_min")));
    let feed_cap = top_feed.unwrap_or(ASSUMED_MAX_FEED_MM_MIN);

    let thinned = |width: Option<f64>| -> f64 {
        if drilling || !opts.chip_thinning {
            return 1.0;
        }
        let Some(w) = width else {
            return 1.0;
        };
        if w <= 0.0 || w >= diameter / 2.0 {
            return 1.0;
        }
        let x = w / diameter;
        1.0 / (2.0 * (x * (1.0 - x)).sqrt())
    };

    let free_feed = |width: Option<f64>| -> f64 {
        (tooth * thinned(width) * (teeth as f64) * rpm).min(feed_cap)
    };

    let mut thinning = thinned(ae);
    let mut feed = tooth * thinning * (teeth as f64) * rpm;
    if feed > feed_cap + 1e-9 {
        feed = feed_cap;
        limits.push("machine_feed".to_string());
        if top_feed.is_none() {
            assumed.push("max_cutting_feed_mm_min".to_string());
        }
    }

    let mut ap = pos_f64(opts.ap_mm);
    let explicit_section = pos_f64(opts.section_mm2);
    let section = explicit_section.or_else(|| match (ae, ap) {
        (Some(a), Some(p)) => Some(a * p),
        _ => None,
    });
    let (removal, power_assumed) = power_limit_map(values, opts.group);
    if let (Some(rem), Some(sec)) = (removal, section) {
        if feed * sec > rem + 1e-9 {
            limits.push("spindle_power".to_string());
            if power_assumed {
                assumed.push("spindle_power_kw".to_string());
            }
            let lowest = feed * MIN_FEED_RATIO;
            if rem / sec >= lowest
                || drilling
                || ae.is_none()
                || ap.is_none()
                || explicit_section.is_some()
            {
                feed = rem / sec;
            } else {
                feed = lowest;
                ap = Some(rem / (lowest * ae.unwrap()));
            }
        }
    }

    let bend = if !drilling && ae.is_some() && ap.is_some() && explicit_section.is_none() {
        deflection_model(
            tool,
            kind.as_deref(),
            diameter,
            opts.group,
            rpm,
            opts.reach_mm,
            &mut assumed,
        )
    } else {
        None
    };

    let mut deflection: Option<f64> = None;
    let mut limit: Option<f64> = None;
    let mut stickout_out: Option<f64> = None;
    let mut held = true;

    if let Some((compliance, stickout, kc)) = bend {
        stickout_out = Some(stickout);
        let vc = PI * diameter * rpm / 1000.0;
        let bending = |w: f64, d: f64, rate: f64| -> f64 {
            kc * w * d * rate / (1000.0 * vc) * compliance
        };
        let fed = |w: f64, d: f64| -> f64 {
            let rate = free_feed(Some(w));
            if let Some(rem) = removal {
                rate.min(rem / (w * d))
            } else {
                rate
            }
        };

        let mut lim = match pos_f64(opts.deflection_limit_mm) {
            Some(v) => v,
            None => {
                assumed.push(
                    if opts.finishing {
                        "finish_deflection_limit_mm"
                    } else {
                        "deflection_limit_mm"
                    }
                    .to_string(),
                );
                if opts.finishing {
                    ASSUMED_FINISH_DEFLECTION_LIMIT_MM
                } else {
                    ASSUMED_DEFLECTION_LIMIT_MM
                }
            }
        };
        if let Some(tol) = pos_f64(opts.tolerance_mm) {
            lim = lim.min(TOLERANCE_SHARE * tol);
        }
        limit = Some(lim);

        let mut cur_ae = ae.unwrap();
        let mut cur_ap = ap.unwrap();
        let mut cur_defl = bending(cur_ae, cur_ap, feed);
        if cur_defl > lim + 1e-12 {
            limits.push("deflection".to_string());
            // 1. Narrower radial cut (full-width slot has no width to give).
            if cur_ae < diameter - 1e-9 {
                cur_ae = largest(
                    cur_ae.min(MIN_RADIAL_RATIO * diameter),
                    cur_ae,
                    |w| bending(w, cur_ap, fed(w, cur_ap)) <= lim,
                );
                feed = fed(cur_ae, cur_ap);
            }
            // 2. Shallower axial cut.
            if bending(cur_ae, cur_ap, feed) > lim + 1e-12 {
                cur_ap = largest(
                    cur_ap.min(MIN_DEPTH_RATIO * diameter),
                    cur_ap,
                    |d| bending(cur_ae, d, fed(cur_ae, d)) <= lim,
                );
                feed = fed(cur_ae, cur_ap);
            }
            // 3. Lower feed down to MIN_CHIP_MM floor.
            cur_defl = bending(cur_ae, cur_ap, feed);
            if cur_defl > lim + 1e-12 {
                let x = cur_ae / diameter;
                let chip_ratio = if x < 0.5 {
                    2.0 * (x * (1.0 - x)).sqrt()
                } else {
                    1.0
                };
                let floor = feed.min(MIN_CHIP_MM / chip_ratio * (teeth as f64) * rpm);
                if feed * lim / cur_defl < floor {
                    assumed.push("min_chip_mm".to_string());
                }
                feed = (feed * lim / cur_defl).max(floor);
                cur_defl = bending(cur_ae, cur_ap, feed);
            }
            held = cur_defl <= lim + 1e-9;
            ae = Some(cur_ae);
            ap = Some(cur_ap);
            thinning = thinned(ae);
        }
        deflection = Some(cur_defl);
    }

    Some(Feeds {
        rpm,
        feed_mm_min: feed,
        tooth_mm: feed / ((teeth as f64) * rpm),
        vc_m_min: PI * diameter * rpm / 1000.0,
        teeth,
        ap_mm: ap,
        thinning,
        limits,
        assumed: dedup_preserve(assumed),
        ae_mm: ae,
        deflection_mm: deflection,
        deflection_limit_mm: limit,
        stickout_mm: stickout_out,
        held,
    })
}

/// The cutter with the smallest deflection-to-limit ratio from `(cutter, Feeds)` pairs (`milling_cutting_data.stiffest`).
pub fn stiffest<'a>(unheld: &'a [(Value, Feeds)]) -> Option<&'a Value> {
    unheld
        .iter()
        .min_by(|a, b| {
            let ra = a.1.deflection_mm.unwrap_or(0.0) / a.1.deflection_limit_mm.unwrap_or(1.0);
            let rb = b.1.deflection_mm.unwrap_or(0.0) / b.1.deflection_limit_mm.unwrap_or(1.0);
            ra.total_cmp(&rb)
        })
        .map(|(tool, _)| tool)
}

/// The `deflection_over_limit` warning dictionary (`milling_cutting_data.over_limit_warning`).
pub fn over_limit_warning(found: &Feeds) -> Value {
    let defl = found.deflection_mm.unwrap_or(0.0);
    let lim = found.deflection_limit_mm.unwrap_or(0.0);
    let stickout = found.stickout_mm.unwrap_or(0.0);
    json!({
        "code": "deflection_over_limit",
        "deflection_mm": round_dp(defl, 5),
        "deflection_limit_mm": round_dp(lim, 5),
        "stickout_mm": round_dp(stickout, 3),
        "message": format!(
            "No cutter holds {} mm of deflection at {:.0} mm reach: we price the least cut of the stiffest cutter ({:.3} mm).",
            fmt_g(lim),
            stickout,
            defl
        ),
    })
}

/// The tightest tolerance band (mm) of the part's feature tolerance answers that a milled wall
/// or face holds (`milling_cutting_data.tightest_tolerance_mm`).
pub fn tightest_tolerance_mm(config: Option<&Value>) -> Option<f64> {
    let answers = config?.get("feature_tolerances")?.as_object()?;
    let mut min_band: Option<f64> = None;
    for (key, entry) in answers {
        let Some(obj) = entry.as_object() else {
            continue;
        };
        if obj.get("stale").and_then(Value::as_bool).unwrap_or(false)
            || key.starts_with(STALE_PREFIX)
        {
            continue;
        }
        let fk = obj
            .get("feature_kind")
            .and_then(Value::as_str)
            .unwrap_or("");
        let aspect = obj.get("aspect").and_then(Value::as_str).unwrap_or("");
        let kind_str = format!("{fk} {aspect}").to_lowercase();
        if kind_str.contains("hole")
            || kind_str.contains("bore")
            || kind_str.contains("thread")
            || kind_str.contains("angle")
        {
            continue;
        }
        let Some(spec) = obj.get("spec").and_then(Value::as_object) else {
            continue;
        };
        let band = match spec.get("type").and_then(Value::as_str) {
            Some("plus_minus") => {
                match (fin_num(spec.get("upper")), fin_num(spec.get("lower"))) {
                    (Some(u), Some(l)) => Some(u - l),
                    _ => None,
                }
            }
            Some("geometric") => pos_num(spec.get("value")),
            _ => None,
        };
        if let Some(b) = band.filter(|&v| v > 0.0) {
            min_band = Some(match min_band {
                None => b,
                Some(cur) => cur.min(b),
            });
        }
    }
    min_band
}

/// `(the least seconds in which the spindle power removes volume_mm3, the power is assumed)`
/// (`milling_cutting_data.power_seconds`).
pub fn power_seconds(
    volume_mm3: f64,
    machine: Option<&Value>,
    group: Option<&str>,
) -> (f64, bool) {
    let vals = machine_values_ref(machine);
    let (removal, assumed) = power_limit_map(vals, group);
    let Some(rem) = removal else {
        return (0.0, false);
    };
    if rem <= 0.0 || volume_mm3 <= 0.0 {
        return (0.0, false);
    }
    (volume_mm3 / rem * 60.0, assumed)
}
