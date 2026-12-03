//! ISO metric and ISO trapezoidal (Tr) basic profiles, without tolerance compensation.

use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::sync::OnceLock;

use regex::Regex;
use sc_py::{py_format, py_sorted_by_key, JsonMap, PyFloat, ScError, ScResult, Value};
use serde::{Deserialize, Serialize};

// ISO metric coarse series, including second-choice nominal diameters.
pub const COARSE_PITCH_MM: &[(f64, f64)] = &[
    (1.6, 0.35),
    (1.8, 0.35),
    (2.0, 0.4),
    (2.2, 0.45),
    (2.5, 0.45),
    (3.0, 0.5),
    (3.5, 0.6),
    (4.0, 0.7),
    (4.5, 0.75),
    (5.0, 0.8),
    (5.5, 0.9),
    (6.0, 1.0),
    (7.0, 1.0),
    (8.0, 1.25),
    (9.0, 1.25),
    (10.0, 1.5),
    (11.0, 1.5),
    (12.0, 1.75),
    (14.0, 2.0),
    (16.0, 2.0),
    (18.0, 2.5),
    (20.0, 2.5),
    (22.0, 2.5),
    (24.0, 3.0),
    (27.0, 3.0),
    (30.0, 3.5),
    (33.0, 3.5),
    (36.0, 4.0),
    (39.0, 4.0),
    (42.0, 4.5),
    (45.0, 4.5),
    (48.0, 5.0),
    (52.0, 5.0),
    (56.0, 5.5),
    (60.0, 5.5),
    (64.0, 6.0),
    (68.0, 6.0),
];

// Deliberately bounded fine-pitch subset; arbitrary pitches are not ISO guesses.
pub const FINE_PITCH_MM: &[(f64, &[f64])] = &[
    (1.6, &[0.2]),
    (1.8, &[0.2]),
    (2.0, &[0.25]),
    (2.2, &[0.25]),
    (2.5, &[0.35]),
    (3.0, &[0.35]),
    (3.5, &[0.35]),
    (4.0, &[0.5]),
    (4.5, &[0.5]),
    (5.0, &[0.5]),
    (5.5, &[0.5]),
    (6.0, &[0.75]),
    (7.0, &[0.75]),
    (8.0, &[1.0, 0.75]),
    (9.0, &[1.0, 0.75]),
    (10.0, &[1.25, 1.0, 0.75]),
    (11.0, &[1.0, 0.75]),
    (12.0, &[1.5, 1.25, 1.0]),
    (14.0, &[1.5, 1.25, 1.0]),
    (16.0, &[1.5, 1.0]),
    (18.0, &[2.0, 1.5, 1.0]),
    (20.0, &[2.0, 1.5, 1.0]),
    (22.0, &[2.0, 1.5, 1.0]),
    (24.0, &[2.0, 1.5, 1.0]),
    (27.0, &[2.0, 1.5, 1.0]),
    (30.0, &[3.0, 2.0, 1.5, 1.0]),
    (33.0, &[3.0, 2.0, 1.5]),
    (36.0, &[3.0, 2.0, 1.5]),
    (39.0, &[3.0, 2.0, 1.5]),
    (42.0, &[4.0, 3.0, 2.0, 1.5]),
    (45.0, &[4.0, 3.0, 2.0, 1.5]),
    (48.0, &[4.0, 3.0, 2.0, 1.5]),
    (52.0, &[4.0, 3.0, 2.0, 1.5]),
    (56.0, &[4.0, 3.0, 2.0, 1.5]),
    (60.0, &[4.0, 3.0, 2.0, 1.5]),
    (64.0, &[4.0, 3.0, 2.0, 1.5]),
    (68.0, &[4.0, 3.0, 2.0, 1.5]),
];

// ISO 261 sizes that have no coarse pitch: only these fine pitches.
pub const FINE_ONLY_PITCH_MM: &[(f64, &[f64])] = &[(32.0, &[2.0, 1.5])];

// ISO 2902 diameter and pitch combinations of the trapezoidal (Tr) series, d 8 to 80 mm.
pub const TRAPEZOIDAL_PITCH_MM: &[(f64, &[f64])] = &[
    (8.0, &[1.5]),
    (9.0, &[2.0, 1.5]),
    (10.0, &[2.0, 1.5]),
    (11.0, &[3.0, 2.0]),
    (12.0, &[3.0, 2.0]),
    (14.0, &[3.0, 2.0]),
    (16.0, &[4.0, 2.0]),
    (18.0, &[4.0, 2.0]),
    (20.0, &[4.0, 2.0]),
    (22.0, &[8.0, 5.0, 3.0]),
    (24.0, &[8.0, 5.0, 3.0]),
    (26.0, &[8.0, 5.0, 3.0]),
    (28.0, &[8.0, 5.0, 3.0]),
    (30.0, &[10.0, 6.0, 3.0]),
    (32.0, &[10.0, 6.0, 3.0]),
    (34.0, &[10.0, 6.0, 3.0]),
    (36.0, &[10.0, 6.0, 3.0]),
    (38.0, &[10.0, 7.0, 3.0]),
    (40.0, &[10.0, 7.0, 3.0]),
    (42.0, &[10.0, 7.0, 3.0]),
    (44.0, &[12.0, 7.0, 3.0]),
    (46.0, &[12.0, 8.0, 3.0]),
    (48.0, &[12.0, 8.0, 3.0]),
    (50.0, &[12.0, 8.0, 3.0]),
    (52.0, &[12.0, 8.0, 3.0]),
    (55.0, &[14.0, 9.0, 3.0]),
    (60.0, &[14.0, 9.0, 3.0]),
    (65.0, &[16.0, 10.0, 4.0]),
    (70.0, &[16.0, 10.0, 4.0]),
    (75.0, &[16.0, 10.0, 4.0]),
    (80.0, &[16.0, 10.0, 4.0]),
];

// The preferred (first choice) pitch of each diameter.
pub const TRAPEZOIDAL_PREFERRED_PITCH_MM: &[(f64, f64)] = &[
    (8.0, 1.5),
    (9.0, 2.0),
    (10.0, 2.0),
    (11.0, 2.0),
    (12.0, 3.0),
    (14.0, 3.0),
    (16.0, 4.0),
    (18.0, 4.0),
    (20.0, 4.0),
    (22.0, 5.0),
    (24.0, 5.0),
    (26.0, 5.0),
    (28.0, 5.0),
    (30.0, 6.0),
    (32.0, 6.0),
    (34.0, 6.0),
    (36.0, 6.0),
    (38.0, 7.0),
    (40.0, 7.0),
    (42.0, 7.0),
    (44.0, 7.0),
    (46.0, 8.0),
    (48.0, 8.0),
    (50.0, 8.0),
    (52.0, 8.0),
    (55.0, 9.0),
    (60.0, 9.0),
    (65.0, 10.0),
    (70.0, 10.0),
    (75.0, 10.0),
    (80.0, 10.0),
];

pub const FORMS: [&str; 3] = ["metric", "trapezoidal", "worm"];
// ZA worm (DIN 3975): axial pressure angle, addendum and dedendum in modules.
pub const WORM_AXIAL_ANGLE_DEG: f64 = 20.0;
pub const WORM_ADDENDUM: f64 = 1.0;
pub const WORM_DEDENDUM: f64 = 1.2;

// ISO 54 modules (series I and II), mm — mirrors `worm::MODULES_MM`.
pub const WORM_MODULES_MM: &[f64] = &[
    0.5, 0.6, 0.7, 0.75, 0.8, 0.9, 1.0, 1.125, 1.25, 1.375, 1.5, 1.75, 2.0, 2.25, 2.5, 2.75, 3.0,
    3.5, 4.0, 4.5, 5.0, 5.5, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0, 14.0, 16.0, 18.0, 20.0,
];

// ISO 262 selected sizes and pitches (first and second choice) within the supported M1.6-M64 series.
pub const ISO_262_PITCH_MM: &[(f64, &[f64])] = &[
    (1.6, &[0.35]),
    (1.8, &[0.35]),
    (2.0, &[0.4]),
    (2.5, &[0.45]),
    (3.0, &[0.5]),
    (3.5, &[0.6]),
    (4.0, &[0.7]),
    (5.0, &[0.8]),
    (6.0, &[1.0]),
    (8.0, &[1.25, 1.0]),
    (10.0, &[1.5, 1.25, 1.0]),
    (12.0, &[1.75, 1.5, 1.25]),
    (14.0, &[2.0, 1.5]),
    (16.0, &[2.0, 1.5]),
    (18.0, &[2.5, 2.0, 1.5]),
    (20.0, &[2.5, 2.0, 1.5]),
    (22.0, &[2.5, 2.0, 1.5]),
    (24.0, &[3.0, 2.0]),
    (27.0, &[3.0, 2.0]),
    (30.0, &[3.5, 2.0]),
    (33.0, &[3.5, 2.0]),
    (36.0, &[4.0, 3.0]),
    (39.0, &[4.0, 3.0]),
    (42.0, &[4.5, 3.0]),
    (45.0, &[4.5, 3.0]),
    (48.0, &[5.0, 3.0]),
    (52.0, &[5.0, 4.0]),
    (56.0, &[5.5, 4.0]),
    (60.0, &[5.5, 4.0]),
    (64.0, &[6.0, 4.0]),
];

// A tapped hole in CAD is the basic minor diameter D1 or the tap drill (ISO 2306: about d - P).
pub const TAP_DRILL_TOLERANCE_MM: f64 = 0.05;

fn fmt_g(v: f64) -> String {
    py_format("g", v).unwrap_or_else(|_| format!("{v}"))
}

fn tr_re() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| {
        Regex::new(r"^TR(\d+(?:\.\d+)?)[X\u{00d7}](\d+(?:\.\d+)?)(LH)?(?:-(\d+[A-Z]))?$").unwrap()
    })
}

fn worm_re() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"^ZA\s*M(\d+(?:\.\d+)?)\s*DA(\d+(?:\.\d+)?)$").unwrap())
}

fn metric_re() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| {
        Regex::new(r"^M(\d+(?:\.\d+)?)(?:[xX\u{00d7}](\d+(?:\.\d+)?))?(?:-(\d+[gGhH]))?$").unwrap()
    })
}

// py: lathe_cam/thread_spec.py::metric_sizes @ 871fe6fa89e1
pub fn metric_sizes() -> Vec<(f64, Vec<f64>)> {
    let coarse: BTreeMap<PyFloat, f64> = COARSE_PITCH_MM
        .iter()
        .map(|&(d, p)| (PyFloat(d), p))
        .collect();
    let fine: BTreeMap<PyFloat, &[f64]> = FINE_PITCH_MM
        .iter()
        .map(|&(d, p)| (PyFloat(d), p))
        .collect();
    let fine_only: BTreeMap<PyFloat, &[f64]> = FINE_ONLY_PITCH_MM
        .iter()
        .map(|&(d, p)| (PyFloat(d), p))
        .collect();
    let mut keys: Vec<PyFloat> = coarse.keys().chain(fine_only.keys()).copied().collect();
    keys.sort();
    keys.dedup();
    keys.into_iter()
        .map(|d| {
            let pitches = if let Some(&cp) = coarse.get(&d) {
                let mut v = vec![cp];
                if let Some(&fp) = fine.get(&d) {
                    v.extend_from_slice(fp);
                }
                v
            } else {
                fine_only[&d].to_vec()
            };
            (d.0, pitches)
        })
        .collect()
}

// py: lathe_cam/thread_spec.py::trapezoidal_crest_clearance_mm @ 83049b9f7f45
pub fn trapezoidal_crest_clearance_mm(pitch: f64) -> ScResult<f64> {
    if !(1.5..=44.0).contains(&pitch) {
        return Err(ScError::custom(
            "ThreadSpecError",
            format!("unsupported trapezoidal pitch {}", fmt_g(pitch)),
        ));
    }
    Ok(if pitch == 1.5 {
        0.15
    } else if pitch <= 5.0 {
        0.25
    } else if pitch <= 12.0 {
        0.5
    } else {
        1.0
    })
}

// py: lathe_cam/thread_spec.py::normalize_form @ 3cc20cb3b15c
pub fn normalize_form(form: Option<&str>) -> ScResult<Option<String>> {
    let Some(f) = form else {
        return Ok(None);
    };
    if !FORMS.contains(&f) {
        return Err(ScError::custom(
            "ThreadSpecError",
            "thread form must be metric, trapezoidal or worm".to_string(),
        ));
    }
    Ok(Some(f.to_string()))
}

// py: lathe_cam/thread_spec.py::thread_form @ d9e749c195d8
pub fn thread_form(designation: Option<&str>) -> &'static str {
    let text = designation
        .map(|s| s.trim().to_uppercase())
        .unwrap_or_default();
    if text.starts_with("TR") {
        "trapezoidal"
    } else if text.starts_with("ZA") {
        "worm"
    } else {
        "metric"
    }
}

// py: lathe_cam/thread_spec.py::normalize_side @ 7e98e6595801
pub fn normalize_side(side: &str) -> ScResult<&'static str> {
    match side {
        "od" | "external" => Ok("od"),
        "id" | "internal" => Ok("id"),
        _ => Err(ScError::custom(
            "ThreadSpecError",
            "thread side must be od/external or id/internal".to_string(),
        )),
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ThreadSpec {
    pub designation: String,
    pub major_mm: f64,
    pub pitch_mm: f64,
    pub pitch_diameter_mm: f64,
    pub external_minor_mm: f64,
    pub internal_minor_mm: f64,
    pub tolerance_class: Option<String>,
    pub side: String,
    pub form: String,
    pub profile_angle_deg: f64,
    pub crest_clearance_mm: f64,
}

impl ThreadSpec {
    // py: lathe_cam/thread_spec.py::ThreadSpec.minor_mm @ 2e92c64d71c2
    pub fn minor_mm(&self) -> f64 {
        if self.side == "od" {
            self.external_minor_mm
        } else {
            self.internal_minor_mm
        }
    }

    // py: lathe_cam/thread_spec.py::ThreadSpec.fundamental_height_mm @ 1036055f5796
    pub fn fundamental_height_mm(&self) -> f64 {
        if self.form == "worm" {
            return (WORM_ADDENDUM + WORM_DEDENDUM) * self.pitch_mm / PI;
        }
        if self.form == "metric" {
            0.866025 * self.pitch_mm
        } else {
            0.5 * self.pitch_mm
        }
    }

    // py: lathe_cam/thread_spec.py::ThreadSpec.root_flat_mm @ 3c5821865e17
    pub fn root_flat_mm(&self) -> f64 {
        if self.form == "worm" {
            let m = self.pitch_mm / PI;
            return (PI / 2.0 - 2.0 * WORM_DEDENDUM * WORM_AXIAL_ANGLE_DEG.to_radians().tan()) * m;
        }
        if self.form != "trapezoidal" {
            return 0.0;
        }
        0.366025 * self.pitch_mm - 0.535898 * self.crest_clearance_mm
    }

    // py: lathe_cam/thread_spec.py::ThreadSpec.to_dict @ 41914dc99420
    pub fn to_dict(&self) -> JsonMap<String, Value> {
        let mut out = JsonMap::new();
        out.insert(
            "designation".to_string(),
            Value::String(self.designation.clone()),
        );
        out.insert("major_mm".to_string(), serde_json::json!(self.major_mm));
        out.insert("pitch_mm".to_string(), serde_json::json!(self.pitch_mm));
        out.insert(
            "pitch_diameter_mm".to_string(),
            serde_json::json!(self.pitch_diameter_mm),
        );
        out.insert(
            "external_minor_mm".to_string(),
            serde_json::json!(self.external_minor_mm),
        );
        out.insert(
            "internal_minor_mm".to_string(),
            serde_json::json!(self.internal_minor_mm),
        );
        let cls_val = self
            .tolerance_class
            .as_ref()
            .map(|c| Value::String(c.clone()))
            .unwrap_or(Value::Null);
        out.insert("tolerance_class".to_string(), cls_val.clone());
        out.insert("side".to_string(), Value::String(self.side.clone()));
        out.insert("form".to_string(), Value::String(self.form.clone()));
        out.insert(
            "profile_angle_deg".to_string(),
            serde_json::json!(self.profile_angle_deg),
        );
        out.insert(
            "crest_clearance_mm".to_string(),
            serde_json::json!(self.crest_clearance_mm),
        );
        out.insert("minor_mm".to_string(), serde_json::json!(self.minor_mm()));
        out.insert("class".to_string(), cls_val);
        out
    }
}

// py: lathe_cam/thread_spec.py::_parse_trapezoidal @ 3be36d59e1e2
pub fn _parse_trapezoidal(text: &str, side: Option<&str>) -> ScResult<ThreadSpec> {
    let cleaned = text.to_uppercase().replace(' ', "");
    let Some(caps) = tr_re().captures(&cleaned) else {
        return Err(ScError::custom("ThreadSpecError", 
            "unsupported trapezoidal designation: use Tr16x4 or Tr16x4-7e (right-hand, single-start)"
                .to_string(),
        ));
    };
    let d: f64 = caps[1].parse().unwrap();
    let p: f64 = caps[2].parse().unwrap();
    if caps.get(3).is_some() {
        return Err(ScError::custom(
            "ThreadSpecError",
            "left-hand threads are not supported".to_string(),
        ));
    }
    let Some(&(_, pitches)) = TRAPEZOIDAL_PITCH_MM.iter().find(|&&(td, _)| td == d) else {
        return Err(ScError::custom(
            "ThreadSpecError",
            format!(
                "unsupported trapezoidal nominal diameter Tr{}; supported series Tr8-Tr80",
                fmt_g(d)
            ),
        ));
    };
    if !pitches.contains(&p) {
        return Err(ScError::custom(
            "ThreadSpecError",
            format!("unsupported ISO 2902 pitch {} for Tr{}", fmt_g(p), fmt_g(d)),
        ));
    }
    let cls: Option<String> = match caps.get(4) {
        None => None,
        Some(m) => {
            let raw = m.as_str();
            let last = raw.chars().last().unwrap();
            let prefix = &raw[..raw.len() - last.len_utf8()];
            let normalized = if last == 'H' {
                format!("{prefix}H")
            } else {
                format!("{prefix}{}", last.to_ascii_lowercase())
            };
            if !matches!(
                normalized.as_str(),
                "7e" | "8e" | "7c" | "8c" | "9c" | "7H" | "8H"
            ) {
                return Err(ScError::custom(
                    "ThreadSpecError",
                    format!("unsupported trapezoidal tolerance class {normalized}"),
                ));
            }
            Some(normalized)
        }
    };
    let inferred = if cls.as_deref().is_some_and(|c| c.ends_with('H')) {
        "id"
    } else {
        "od"
    };
    let resolved_side = match side {
        Some(s) => normalize_side(s)?,
        None => inferred,
    };
    if cls.is_some() && resolved_side != inferred {
        return Err(ScError::custom(
            "ThreadSpecError",
            "tolerance class conflicts with thread side".to_string(),
        ));
    }
    let ac = trapezoidal_crest_clearance_mm(p)?;
    let suffix = match &cls {
        Some(c) => format!("-{c}"),
        None => String::new(),
    };
    Ok(ThreadSpec {
        designation: format!("Tr{}x{}{suffix}", fmt_g(d), fmt_g(p)),
        major_mm: d,
        pitch_mm: p,
        pitch_diameter_mm: d - 0.5 * p,
        external_minor_mm: d - 2.0 * (0.5 * p + ac),
        internal_minor_mm: d - p,
        tolerance_class: cls,
        side: resolved_side.to_string(),
        form: "trapezoidal".to_string(),
        profile_angle_deg: 30.0,
        crest_clearance_mm: ac,
    })
}

// py: lathe_cam/thread_spec.py::worm_spec @ 302b05430e9c
pub fn worm_spec(module_mm: f64, tip_diameter_mm: f64, side: &str) -> ScResult<ThreadSpec> {
    let m = module_mm;
    let da = tip_diameter_mm;
    if !WORM_MODULES_MM.contains(&m) {
        return Err(ScError::custom(
            "ThreadSpecError",
            format!("unsupported worm module {}; ISO 54 modules only", fmt_g(m)),
        ));
    }
    if normalize_side(side)? != "od" {
        return Err(ScError::custom(
            "ThreadSpecError",
            "the engine plans external worms only".to_string(),
        ));
    }
    if !(da > 2.0 * (WORM_ADDENDUM + WORM_DEDENDUM) * m) {
        return Err(ScError::custom(
            "ThreadSpecError",
            format!(
                "the worm tip diameter {} mm is too small for module {}",
                fmt_g(da),
                fmt_g(m)
            ),
        ));
    }
    let root = da - 2.0 * (WORM_ADDENDUM + WORM_DEDENDUM) * m;
    Ok(ThreadSpec {
        designation: format!("ZA m{} da{}", fmt_g(m), fmt_g(da)),
        major_mm: da,
        pitch_mm: PI * m,
        pitch_diameter_mm: da - 2.0 * WORM_ADDENDUM * m,
        external_minor_mm: root,
        internal_minor_mm: root,
        tolerance_class: None,
        side: "od".to_string(),
        form: "worm".to_string(),
        profile_angle_deg: 2.0 * WORM_AXIAL_ANGLE_DEG,
        crest_clearance_mm: (WORM_DEDENDUM - WORM_ADDENDUM) * m,
    })
}

// py: lathe_cam/thread_spec.py::_parse_worm @ 3032058d1928
pub fn _parse_worm(text: &str, side: Option<&str>) -> ScResult<ThreadSpec> {
    let up = text.to_uppercase();
    let Some(caps) = worm_re().captures(&up) else {
        return Err(ScError::custom(
            "ThreadSpecError",
            "unsupported worm designation: use ZA m2 da28 (module, tip diameter)".to_string(),
        ));
    };
    let m: f64 = caps[1].parse().unwrap();
    let da: f64 = caps[2].parse().unwrap();
    worm_spec(m, da, side.unwrap_or("od"))
}

// py: lathe_cam/thread_spec.py::parse_thread_spec @ 93f85f7ec3bd
pub fn parse_thread_spec(
    designation: &str,
    side: Option<&str>,
    form: Option<&str>,
) -> ScResult<ThreadSpec> {
    let form = normalize_form(form)?;
    let named = thread_form(Some(designation));
    if let Some(ref f) = form {
        if f != named {
            return Err(ScError::custom(
                "ThreadSpecError",
                format!("the designation {} is not a {f} thread", designation.trim()),
            ));
        }
    }
    if named == "trapezoidal" {
        return _parse_trapezoidal(designation.trim(), side);
    }
    if named == "worm" {
        return _parse_worm(designation.trim(), side);
    }
    let Some(caps) = metric_re().captures(designation.trim()) else {
        return Err(ScError::custom(
            "ThreadSpecError",
            "unsupported designation: use M20, M20x1.5 or M20x1.5-6g (right-hand, single-start)"
                .to_string(),
        ));
    };
    let d: f64 = caps[1].parse().unwrap();
    let sizes: BTreeMap<PyFloat, Vec<f64>> = metric_sizes()
        .into_iter()
        .map(|(k, v)| (PyFloat(k), v))
        .collect();
    let Some(pitches) = sizes.get(&PyFloat(d)) else {
        return Err(ScError::custom(
            "ThreadSpecError",
            format!(
                "unsupported metric nominal diameter M{}; supported series M1.6\u{2013}M68",
                fmt_g(d)
            ),
        ));
    };
    let coarse_p = COARSE_PITCH_MM
        .iter()
        .find(|&&(cd, _)| cd == d)
        .map(|&(_, cp)| cp);
    let pitch_cap = caps.get(2).map(|m| m.as_str());
    if pitch_cap.is_none() && coarse_p.is_none() {
        return Err(ScError::custom(
            "ThreadSpecError",
            format!(
                "M{} has no coarse pitch; give the pitch, for example M{}x{}",
                fmt_g(d),
                fmt_g(d),
                fmt_g(pitches[0])
            ),
        ));
    }
    let p = match pitch_cap {
        Some(ps) => ps.parse::<f64>().unwrap(),
        None => coarse_p.unwrap(),
    };
    if !pitches.contains(&p) {
        return Err(ScError::custom(
            "ThreadSpecError",
            format!(
                "unsupported ISO metric pitch {} for M{}",
                fmt_g(p),
                fmt_g(d)
            ),
        ));
    }
    let cls = caps.get(3).map(|m| m.as_str().to_string());
    if let Some(ref c) = cls {
        if !matches!(
            c.as_str(),
            "4g" | "6g" | "6h" | "4h" | "4H" | "5H" | "6H" | "7H"
        ) {
            return Err(ScError::custom(
                "ThreadSpecError",
                format!("unsupported tolerance class {c}"),
            ));
        }
    }
    let inferred = if cls
        .as_deref()
        .is_some_and(|c| c.chars().last().is_some_and(|ch| ch.is_ascii_uppercase()))
    {
        "id"
    } else {
        "od"
    };
    let resolved_side = match side {
        Some(s) => normalize_side(s)?,
        None => inferred,
    };
    if cls.is_some() && resolved_side != inferred {
        return Err(ScError::custom(
            "ThreadSpecError",
            "tolerance class case conflicts with thread side".to_string(),
        ));
    }
    let suffix = match &cls {
        Some(c) => format!("-{c}"),
        None => String::new(),
    };
    Ok(ThreadSpec {
        designation: format!("M{}x{}{suffix}", fmt_g(d), fmt_g(p)),
        major_mm: d,
        pitch_mm: p,
        pitch_diameter_mm: d - 0.649519 * p,
        external_minor_mm: d - 2.0 * 0.61343 * p,
        internal_minor_mm: d - 2.0 * 0.54127 * p,
        tolerance_class: cls,
        side: resolved_side.to_string(),
        form: "metric".to_string(),
        profile_angle_deg: 60.0,
        crest_clearance_mm: 0.0,
    })
}

// py: lathe_cam/thread_spec.py::thread_depth_mm @ 72f452417a12
pub fn thread_depth_mm(spec: &ThreadSpec, side: &str) -> ScResult<f64> {
    let side = normalize_side(side)?;
    if spec.tolerance_class.is_some() && spec.side != side {
        return Err(ScError::custom(
            "ThreadSpecError",
            "tolerance class conflicts with requested side".to_string(),
        ));
    }
    if spec.form == "trapezoidal" {
        return Ok(0.5 * spec.pitch_mm + spec.crest_clearance_mm);
    }
    if spec.form == "worm" {
        return Ok((spec.major_mm - spec.external_minor_mm) / 2.0);
    }
    Ok(if side == "od" { 0.61343 } else { 0.54127 } * spec.pitch_mm)
}

// py: lathe_cam/thread_spec.py::match_candidates @ b0c69468843f
pub fn match_candidates(diameter_mm: f64, side: &str, tol: f64) -> ScResult<Vec<ThreadSpec>> {
    let side = normalize_side(side)?;
    if !diameter_mm.is_finite() || diameter_mm <= 0.0 || !tol.is_finite() || tol < 0.0 {
        return Err(ScError::custom(
            "ThreadSpecError",
            "candidate diameter must be positive and tolerance finite/nonnegative".to_string(),
        ));
    }
    let mut matches = Vec::new();
    for (d, pitches) in metric_sizes() {
        for p in pitches {
            let spec = parse_thread_spec(&format!("M{}x{}", fmt_g(d), fmt_g(p)), Some(side), None)?;
            let basic = if side == "od" {
                spec.major_mm
            } else {
                spec.internal_minor_mm
            };
            if (basic - diameter_mm).abs() <= tol + 1e-12 {
                matches.push(spec);
            }
        }
    }
    Ok(matches)
}

// py: lathe_cam/thread_spec.py::match_trapezoidal_candidates @ 24710dfb5e4e
pub fn match_trapezoidal_candidates(
    diameter_mm: f64,
    side: &str,
    tol: f64,
) -> ScResult<Vec<ThreadSpec>> {
    if normalize_side(side)? != "od" {
        return Ok(Vec::new());
    }
    if !diameter_mm.is_finite() || diameter_mm <= 0.0 {
        return Err(ScError::custom(
            "ThreadSpecError",
            "candidate diameter must be positive".to_string(),
        ));
    }
    let mut matches = Vec::new();
    for &(d, pitches) in TRAPEZOIDAL_PITCH_MM {
        if (d - diameter_mm).abs() <= tol + 1e-12 {
            let preferred = TRAPEZOIDAL_PREFERRED_PITCH_MM
                .iter()
                .find(|&&(td, _)| td == d)
                .map(|&(_, tp)| tp)
                .unwrap();
            let ordered = py_sorted_by_key(pitches.to_vec(), |&p| p != preferred, false);
            for p in ordered {
                matches.push(parse_thread_spec(
                    &format!("Tr{}x{}", fmt_g(d), fmt_g(p)),
                    Some("od"),
                    None,
                )?);
            }
        }
    }
    Ok(matches)
}

// py: lathe_cam/thread_spec.py::match_tapped_bore_candidates @ 6559f6febdc1
pub fn match_tapped_bore_candidates(diameter_mm: f64) -> ScResult<Vec<ThreadSpec>> {
    if !diameter_mm.is_finite() || diameter_mm <= 0.0 {
        return Err(ScError::custom(
            "ThreadSpecError",
            "candidate diameter must be positive".to_string(),
        ));
    }
    let mut matches = Vec::new();
    for &(d, pitches) in ISO_262_PITCH_MM {
        for &p in pitches {
            let spec = parse_thread_spec(&format!("M{}x{}", fmt_g(d), fmt_g(p)), Some("id"), None)?;
            if spec.internal_minor_mm - TAP_DRILL_TOLERANCE_MM - 1e-9 <= diameter_mm
                && diameter_mm <= d - p + TAP_DRILL_TOLERANCE_MM + 1e-9
            {
                matches.push(spec);
            }
        }
    }
    Ok(matches)
}
