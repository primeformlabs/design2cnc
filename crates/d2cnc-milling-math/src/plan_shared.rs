//! Pure machining-plan constants, derived tool-life table, and surface finish masking rules
//! shared between `d2o-milling-review` and `d2o-pricing` without pulling DB/sqlx dependencies
//! into the geometry/CAM planning layer.

use std::collections::BTreeMap;
use std::str::FromStr;

use rust_decimal::Decimal;
use serde::{Deserialize, Serialize};
use serde_json::Value;

/// Default machining-plan version constant (`d2o-pricing` & `d2o-milling-review`).
// py-diff: rc71 adds through-slot Z-side reach flipping and 2D side-corner contour fallback for vertical-flange rounds.
// py-diff: rc73 fixes deep internal fillet reach checks, fillet-bridged level-rough walls, 2D side-profile gap milling,
// unobstructed through-pocket/side-corner approach selection, and tool/manufacturability alignment (PT-008767).
// py-diff: rc76 prunes redundant side-setup level_rough ops after EDM handover (thin-wall Wire EDM handoff).
// py-diff: rc78 adds ClearNC v0.19.1 real-crib helical thread milling fallback for un-tappable holes.
// py-diff: rc80 integrates #2307 lathe CAM & 7 milling CAM/placement fixes so cached plans recompute.
// py-diff: rc82 fixes #2312 non-cardinal angled hole axial span / approach plane calculation (v_range_mm + v15 self-heal).
// py-diff: rc83 fixes PT-011907 coaxial thread-to-hole disambiguation (diameter + axial span) and open-bore cross-hole tapping.
// py-diff: rc85 fixes d2o#2326 tight-clearance side bore skipping oversized op35_side_bore_rough and splits oversized end mill diagnostic.
// py-diff: rc86 fixes d2o#2327 (cross-drill stub absorption, cavity cone 3D ball-nose routing) & d2o#2331 (revolved B-spline UV/period alignment).
// py-diff: rc87 fixes d2o#2333 (horizontal open step & channel floor fillets via multi-pass bull/ball-nose + _level_prisms clearance), d2o#2327 residual (stale through_countersink unchamferable cavity cones), & d2o#2328 residual (bore_boss_recess annular VMC handoff).
// py-diff: rc89 fixes PT-014924..26 near-standard chamfer matching, 0-based countersink face normalization, and face-less blocker retention.
// py-diff: rc90 fixes d2o#2351 false-positive milling sharp-corner rows when v6+ B-Rep open_corners is present or walls are mutually parallel.
pub const DEFAULT_MACHINING_PLAN_VERSION: &str = "2026-12-21.rc90";

/// Derived tool life table (`kind:group` -> cutting minutes).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DerivedToolLife {
    pub minutes: BTreeMap<String, Decimal>,
    pub typical: Vec<String>,
    pub saved: bool,
}

fn dec(s: &str) -> Decimal {
    Decimal::from_str(s).expect("valid static decimal")
}

fn json_dec(v: Option<&Value>) -> Option<Decimal> {
    let v = v?;
    match v {
        Value::Bool(_) | Value::Null => None,
        Value::Number(n) => Decimal::from_str(&n.to_string()).ok(),
        Value::String(s) => {
            let trimmed = s.trim();
            if trimmed.is_empty() {
                None
            } else {
                Decimal::from_str(trimmed).ok()
            }
        }
        _ => None,
    }
}

// =============================================================================
// Finish Masking (`finish_masking.py`)
// =============================================================================

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FinishMaskingKind {
    Layer,
    Blasting,
    NoLayer,
    Softening,
    CaseHardening,
    ThroughHardening,
    None,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FinishMaskingPlan {
    pub kind: FinishMaskingKind,
    pub masked: Vec<String>,
    pub after: Vec<String>,
    pub text: String,
    pub tooltip: String,
}

const NOT_SELECTED: &[&str] = &[
    "",
    "none",
    "not set",
    "not selected",
    "to_be_confirmed",
    "tbd",
    "unknown",
    "0",
];

const LAYER_FINISHES: &[&str] = &[
    "powder_coating",
    "wet_painting",
    "anodizing_type_ii",
    "anodizing_type_iii",
    "zinc_plating",
    "electroless_nickel_plating",
    "chrome_plating",
    "teflon_coating",
];

const BLAST_FINISHES: &[&str] = &["bead_blasting", "sand_blasting"];

const NO_LAYER_FINISHES: &[&str] = &[
    "as_machined",
    "oxygen_cleaning",
    "passivation",
    "polishing",
    "brushing",
    "electropolishing",
    "black_oxide",
    "alodine_chem_film",
    "tumbling_deburring",
    "laser_engraving_part_marking",
];

const FIT_WORDS: &str = "A thread, a fit (such as H7), a thread class, a diameter band of 0.1 mm or less or a surface of Ra 1.6 µm or finer is a protected feature. A feature with the general tolerance is not.";

fn selected_opt(val: Option<&str>) -> Option<String> {
    let trimmed = val?.trim();
    if NOT_SELECTED.contains(&trimmed.to_ascii_lowercase().as_str()) {
        None
    } else {
        Some(trimmed.to_string())
    }
}

fn slug_key(text: &str) -> String {
    let mut out = String::new();
    let mut prev_us = true;
    for ch in text.chars() {
        if ch.is_ascii_alphanumeric() {
            out.push(ch.to_ascii_lowercase());
            prev_us = false;
        } else if !prev_us {
            out.push('_');
            prev_us = true;
        }
    }
    out.trim_matches('_').to_string()
}

/// Determine masking kind from `surface_treatment` and `heat_treatment`.
pub fn finish_masking_kind(
    surface_treatment: Option<&str>,
    heat_treatment: Option<&str>,
) -> (FinishMaskingKind, Option<String>) {
    let surface = selected_opt(surface_treatment);
    let heat = selected_opt(heat_treatment);
    if let Some(ref s) = surface {
        let sk = slug_key(s);
        if sk != "heat_treatment" {
            if LAYER_FINISHES.contains(&sk.as_str()) {
                return (FinishMaskingKind::Layer, surface);
            }
            if BLAST_FINISHES.contains(&sk.as_str()) {
                return (FinishMaskingKind::Blasting, surface);
            }
            if NO_LAYER_FINISHES.contains(&sk.as_str()) {
                return (FinishMaskingKind::NoLayer, surface);
            }
            return (FinishMaskingKind::Layer, surface);
        }
    }
    if surface.is_none() && heat.is_none() {
        return (FinishMaskingKind::None, None);
    }
    match heat.as_deref() {
        Some("annealed" | "normalized") => (FinishMaskingKind::Softening, heat),
        Some("case_hardened") => (FinishMaskingKind::CaseHardening, heat),
        _ => (FinishMaskingKind::ThroughHardening, heat),
    }
}

fn parse_it_grade(fit: &str) -> Option<u32> {
    let s = fit.trim();
    let digit_start = s.find(|c: char| c.is_ascii_digit())?;
    let letters = &s[..digit_start];
    let digits = s[digit_start..].trim();
    if !(1..=2).contains(&letters.len()) || !letters.chars().all(|c| c.is_ascii_alphabetic()) {
        return None;
    }
    if !(1..=2).contains(&digits.len()) || !digits.chars().all(|c| c.is_ascii_digit()) {
        return None;
    }
    digits.parse::<u32>().ok()
}

fn masking_tooltip(kind: FinishMaskingKind, finish: Option<&str>) -> String {
    match kind {
        FinishMaskingKind::ThroughHardening => {
            let what = if finish == Some("quenched_tempered") {
                "Quenching and tempering"
            } else {
                "Hardening"
            };
            format!("{what} makes the full part hard, so a mask does not protect a face. The heat changes the sizes a little and makes scale. We finish threads, fits and tapers after the heat treatment. {FIT_WORDS}")
        }
        FinishMaskingKind::CaseHardening => {
            format!("Case hardening makes a hard layer on the faces. We mask threads so that they stay tough. We grind fits and tapers after the hardening. {FIT_WORDS}")
        }
        FinishMaskingKind::Softening => {
            let what = if finish == Some("normalized") {
                "Normalizing"
            } else {
                "Annealing"
            };
            format!("{what} makes the part softer and does not harden a face. No feature needs masking.")
        }
        FinishMaskingKind::Layer => {
            let f = finish.unwrap_or("The finish");
            format!("{f} adds a layer on the faces. We mask threads, fits and tapers so that they keep their size. We make a feature with \"Size after coating\" after the coating. {FIT_WORDS}")
        }
        FinishMaskingKind::Blasting => {
            let f = finish.unwrap_or("The finish");
            format!("{f} removes a thin layer from the faces. We mask threads, fits and tapers so that they keep their size and surface. {FIT_WORDS}")
        }
        FinishMaskingKind::NoLayer => {
            let f = finish.unwrap_or("The finish");
            format!("{f} does not change a size of the part. No feature needs masking.")
        }
        FinishMaskingKind::None => "No finish is selected. No feature needs masking.".to_string(),
    }
}

/// Build the masking plan for a part config (`finish_masking.finish_masking`).
pub fn finish_masking(
    config: &Value,
    threads: &[Value],
    lathe_result: Option<&Value>,
) -> FinishMaskingPlan {
    let surface = config.get("surface_treatment").and_then(Value::as_str);
    let heat = config.get("heat_treatment").and_then(Value::as_str);
    let (kind, finish) = finish_masking_kind(surface, heat);
    let tooltip = masking_tooltip(kind, finish.as_deref());

    if matches!(
        kind,
        FinishMaskingKind::None | FinishMaskingKind::Softening | FinishMaskingKind::NoLayer
    ) {
        return FinishMaskingPlan {
            kind,
            masked: Vec::new(),
            after: Vec::new(),
            text: "No masking".to_string(),
            tooltip,
        };
    }

    let coated = matches!(kind, FinishMaskingKind::Layer | FinishMaskingKind::Blasting);
    let mut features: Vec<(String, &'static str, bool)> = Vec::new();

    // Threads (part threads + lathe threads)
    let mut thread_names: Vec<String> = Vec::new();
    for t in threads {
        if let Some(sz) = t.get("thread_size").and_then(Value::as_str).map(str::trim) {
            if !sz.is_empty() {
                thread_names.push(format!("{sz} thread"));
            }
        }
    }
    if let Some(lathe_threads) = config.get("lathe_threads").and_then(Value::as_array) {
        for t in lathe_threads {
            if let Some(des) = t.get("designation").and_then(Value::as_str).map(str::trim) {
                if !des.is_empty() {
                    thread_names.push(format!("{des} thread"));
                }
            }
        }
    }
    for counted in count_names(&thread_names) {
        features.push((counted, "thread", false));
    }

    // Feature tolerances
    if let Some(answers) = config.get("feature_tolerances").and_then(Value::as_object) {
        for (answer_key, entry) in answers {
            if answer_key.starts_with("stale:")
                || entry.get("stale").and_then(Value::as_bool) == Some(true)
            {
                continue;
            }
            let spec = entry.get("spec").and_then(Value::as_object);
            let spec_type = spec
                .and_then(|s| s.get("type"))
                .and_then(Value::as_str)
                .unwrap_or("");
            let fkind = entry
                .get("feature_kind")
                .and_then(Value::as_str)
                .unwrap_or("");
            let aspect = entry.get("aspect").and_then(Value::as_str).unwrap_or("");
            let cap = entry.get("capability").and_then(Value::as_object);
            let masking_req = cap
                .and_then(|c| c.get("coating"))
                .and_then(|co| co.get("masking_required"))
                .and_then(Value::as_bool)
                == Some(true);

            let is_thread = spec_type == "thread_class"
                || matches!(
                    fkind,
                    "thread_internal" | "thread_external" | "thread_unresolved"
                );
            let upper = spec.and_then(|s| json_dec(s.get("upper")));
            let lower = spec.and_then(|s| json_dec(s.get("lower")));
            let ra = spec.and_then(|s| json_dec(s.get("ra_um")));
            let is_fit = spec_type == "fit"
                || (spec_type == "plus_minus"
                    && aspect == "diameter"
                    && matches!((upper, lower), (Some(u), Some(l)) if u - l <= dec("0.1")))
                || (spec_type == "ra" && matches!(ra, Some(r) if r <= dec("1.6")))
                || (coated && masking_req);

            if !is_thread && !is_fit {
                continue;
            }

            let proc_name = cap
                .and_then(|c| c.get("extra_process").or_else(|| c.get("process")))
                .and_then(Value::as_str)
                .unwrap_or("");
            let grade = spec
                .and_then(|s| s.get("fit"))
                .and_then(Value::as_str)
                .and_then(parse_it_grade);
            let after_coating_flag = spec
                .and_then(|s| s.get("after_coating"))
                .and_then(Value::as_bool)
                == Some(true);
            let after = coated
                && (after_coating_flag
                    || (aspect == "diameter"
                        && grade.map(|g| g <= 6).unwrap_or(false)
                        && matches!(proc_name, "cnc_milling" | "cnc_turning")));

            let label = match spec_type {
                "fit" => format!(
                    "{} {}",
                    fkind.replace('_', " "),
                    spec.and_then(|s| s.get("fit"))
                        .and_then(Value::as_str)
                        .unwrap_or("")
                )
                .trim()
                .to_string(),
                "ra" => format!("{} Ra {} µm", fkind.replace('_', " "), ra.unwrap_or_default()),
                _ => fkind.replace('_', " "),
            };
            features.push((label, if is_thread { "thread" } else { "fit" }, after));
        }
    }

    // Lathe tapers
    if let Some(res) = lathe_result {
        let mut taper_names = Vec::new();
        let mut standard_tapers = Vec::new();
        if let Some(std_feats) = res.get("standard_features").and_then(Value::as_array) {
            for f in std_feats {
                if f.get("kind").and_then(Value::as_str) == Some("taper") {
                    if let Some(des) = f.get("designation").and_then(Value::as_str).map(str::trim) {
                        if !des.is_empty() {
                            standard_tapers.push(des.to_string());
                            taper_names.push(format!("{des} taper"));
                        }
                    }
                }
            }
        }
        if let Some(devs) = res.get("deviations").and_then(Value::as_array) {
            for d in devs {
                if d.get("kind").and_then(Value::as_str) == Some("socket_standard_depth") {
                    if let Some(des) = d.get("designation").and_then(Value::as_str).map(str::trim) {
                        if !des.is_empty() && !standard_tapers.iter().any(|t| t == des) {
                            taper_names.push(format!("{des} taper socket"));
                        }
                    }
                }
            }
        }
        for counted in count_names(&taper_names) {
            features.push((counted, "fit", false));
        }
    }

    let mut masked = Vec::new();
    let mut after = Vec::new();
    for (name, group, is_after) in features {
        let goes_after = kind == FinishMaskingKind::ThroughHardening
            || (kind == FinishMaskingKind::CaseHardening && group == "fit")
            || (coated && is_after);
        if goes_after {
            after.push(name);
        } else {
            masked.push(name);
        }
    }

    let after_words = if coated {
        "Made after coating"
    } else {
        "Finished after heat treatment"
    };
    let mut parts = vec![if masked.is_empty() {
        "No masking".to_string()
    } else {
        format!("Masked: {}", masked.join(", "))
    }];
    if !after.is_empty() {
        parts.push(format!("{after_words}: {}", after.join(", ")));
    }

    FinishMaskingPlan {
        kind,
        masked,
        after,
        text: parts.join(". "),
        tooltip,
    }
}

fn count_names(names: &[String]) -> Vec<String> {
    let mut order: Vec<String> = Vec::new();
    let mut counts: BTreeMap<String, usize> = BTreeMap::new();
    for name in names {
        if !counts.contains_key(name) {
            order.push(name.clone());
        }
        *counts.entry(name.clone()).or_insert(0) += 1;
    }
    order
        .into_iter()
        .map(|name| {
            let c = counts[&name];
            if c > 1 {
                format!("{c} × {name}")
            } else {
                name
            }
        })
        .collect()
}
