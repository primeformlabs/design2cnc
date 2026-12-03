//! Per-feature tolerances in lathe planning (primeformlabs/d2o#203 item H, d2o#87).

use std::collections::{BTreeMap, BTreeSet};
use std::sync::OnceLock;

use indexmap::{IndexMap, IndexSet};
use regex::Regex;
use d2cnc_classifier::tolerance_questions::{it_tolerance_mm, ASPECTS};
use sc_py::{py_round, JsonMap, ScError, ScResult, Value};

use crate::result_v1::result_issue;

pub const CAPABILITY: &str = "feature_tolerances_v1";
pub const SPEC_TYPES: [&str; 7] = [
    "plus_minus",
    "fit",
    "general",
    "thread_class",
    "geometric",
    "ra",
    "angle",
];
pub const MAX_ITEMS: usize = 1000;

// Machine limits (TL460, carbide inserts, 3-jaw chuck).
pub const MIN_RA_UM: f64 = 0.8;
pub const MIN_IT_GRADE: i64 = 6;
pub const MIN_BAND_MM: f64 = 0.010;
pub const MIN_GEOMETRIC_MM: f64 = 0.005;
pub const MIN_THREAD_GRADE: i64 = 5;
// A part-off face holds about +/-0.05 mm; a tighter overall length needs a facing pass after re-chucking.
pub const MIN_PARTED_LENGTH_BAND_MM: f64 = 0.10;
// Tight size: IT7 and finer, or a total band of 0.04 mm (+/-0.02) or less.
pub const TIGHT_IT_GRADE: i64 = 7;
pub const TIGHT_BAND_MM: f64 = 0.04;
pub const MEASURED_IT_GRADE: i64 = 6;
// The finish pass removes this radial stock after the semi-finish pass.
pub const FINISH_PASS_MM: f64 = 0.1;
// Operator time for one in-process measurement stop: stop, measure, set the wear offset, restart.
pub const MEASUREMENT_STOP_S: f64 = 90.0;
// The Ra that an IT grade needs for a reliable measurement (ISO 286 practice).
pub const IT_RA_CAP_UM: [(i64, f64); 2] = [(6, 0.8), (7, 1.6)];

pub const _GEOMETRIC_ASPECTS: [&str; 12] = [
    "flatness",
    "perpendicularity",
    "parallelism",
    "position",
    "runout",
    "concentricity",
    "straightness",
    "circularity",
    "cylindricity",
    "angularity",
    "symmetry",
    "profile",
];
pub const _DATUM_ASPECTS: [&str; 2] = ["runout", "concentricity"];
pub const _ID_KINDS: [&str; 2] = ["bore", "centre_hole"];
pub const FINAL_KINDS: [&str; 11] = [
    "od_finish",
    "id_finish",
    "ream",
    "thread_od",
    "thread_id",
    "tap",
    "groove_od",
    "groove_id",
    "part_off",
    "chamfer",
    "knurl",
];

pub const REASON_TEXT: [(&str, &str); 10] = [
    (
        "size_band_below_machine_capability",
        "The band is IT5 or finer, or 0.010 mm or less.",
    ),
    (
        "surface_finish_below_machine_capability",
        "The surface finish is below Ra 0.8 um.",
    ),
    (
        "thread_class_below_machine_capability",
        "The thread tolerance grade is finer than 5.",
    ),
    (
        "geometric_value_below_machine_capability",
        "The geometric tolerance is below 0.005 mm.",
    ),
    (
        "parted_face_length",
        "The parted face holds about 0.05 mm; a tighter overall length needs a facing pass after re-chucking.",
    ),
    (
        "centre_hole_size",
        "A centre drill does not hold a toleranced size.",
    ),
    (
        "reamer_holds_h7_only",
        "The bore is reamed, and a reamer holds H7 only.",
    ),
    (
        "finish_feed_below_tool_range",
        "The finish feed for this Ra is below the feed range of the finishing insert.",
    ),
    ("feature_not_found", "Send the face_ids of the register feature."),
    (
        "thread_not_confirmed",
        "The request has no confirmed thread on this feature.",
    ),
];

fn fit_regex() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"^([A-Za-z]{1,2})(\d{1,2})$").expect("valid fit regex"))
}

fn thread_class_regex() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| {
        Regex::new(r"^(\d)([a-hA-H])(?:(\d)([a-hA-H]))?$").expect("valid thread class regex")
    })
}

fn allowed_spec_types(aspect: &str) -> &'static [&'static str] {
    match aspect {
        "diameter" => &["plus_minus", "fit", "general", "ra"],
        "thread_class" => &["thread_class", "general"],
        "surface_finish" => &["ra", "general"],
        "angle" | "bend_angle" => &["angle", "general"],
        other if _GEOMETRIC_ASPECTS.contains(&other) => &["geometric", "general"],
        _ => &["plus_minus", "general"],
    }
}

fn it_ra_cap(grade: i64) -> f64 {
    IT_RA_CAP_UM
        .iter()
        .find(|(g, _)| *g == grade)
        .map(|(_, v)| *v)
        .unwrap_or(1.6)
}

fn reason_text_lookup(code: &str) -> Option<&'static str> {
    REASON_TEXT
        .iter()
        .find(|(k, _)| *k == code)
        .map(|(_, v)| *v)
}

fn points_zr(feature: &JsonMap<String, Value>) -> Vec<(f64, f64)> {
    feature
        .get("points_zr")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(|p| {
                    let pair = p.as_array()?;
                    if pair.len() < 2 {
                        return None;
                    }
                    Some((pair[0].as_f64()?, pair[1].as_f64()?))
                })
                .collect()
        })
        .unwrap_or_default()
}

fn str_list(map: &JsonMap<String, Value>, key: &str) -> Vec<String> {
    map.get(key)
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(Value::as_str)
                .map(str::to_string)
                .collect()
        })
        .unwrap_or_default()
}

fn push_reason(entry: &mut JsonMap<String, Value>, reason: impl Into<String>) {
    let list = entry
        .entry("reasons".to_string())
        .or_insert_with(|| Value::Array(Vec::new()));
    if let Value::Array(ref mut arr) = list {
        arr.push(Value::String(reason.into()));
    }
}

fn entry_has_reason(entry: &JsonMap<String, Value>, code: &str) -> bool {
    entry
        .get("reasons")
        .and_then(Value::as_array)
        .is_some_and(|arr| arr.iter().any(|v| v.as_str() == Some(code)))
}

fn entry_bool(entry: &JsonMap<String, Value>, key: &str) -> bool {
    entry.get(key).and_then(Value::as_bool).unwrap_or(false)
}

fn entry_str<'a>(entry: &'a JsonMap<String, Value>, key: &str) -> Option<&'a str> {
    entry.get(key).and_then(Value::as_str)
}

// py: lathe_cam/feature_tolerances.py::requested @ a754cd7e72cf
pub fn requested(request: Option<&Value>) -> bool {
    let options = request
        .and_then(Value::as_object)
        .and_then(|r| r.get("options"))
        .and_then(Value::as_object);
    options.is_some_and(|o| o.contains_key("feature_tolerances"))
}

// py: lathe_cam/feature_tolerances.py::_number @ 843b1a14fd88
pub fn _number(
    value: Option<&Value>,
    name: &str,
    positive: bool,
    nonnegative: bool,
) -> ScResult<f64> {
    let Some(val) = value else {
        return Err(ScError::ValueError(format!(
            "{name} must be a finite number."
        )));
    };
    if val.is_boolean() {
        return Err(ScError::ValueError(format!(
            "{name} must be a finite number."
        )));
    }
    let Some(num) = val.as_f64() else {
        return Err(ScError::ValueError(format!(
            "{name} must be a finite number."
        )));
    };
    if !num.is_finite() {
        return Err(ScError::ValueError(format!(
            "{name} must be a finite number."
        )));
    }
    if positive && num <= 0.0 {
        return Err(ScError::ValueError(format!("{name} must be positive.")));
    }
    if nonnegative && num < 0.0 {
        return Err(ScError::ValueError(format!("{name} must not be negative.")));
    }
    Ok(num)
}

// py: lathe_cam/feature_tolerances.py::_face_ids @ a340ca75ce70
pub fn _face_ids(value: Option<&Value>, name: &str) -> ScResult<Option<Vec<i64>>> {
    let Some(val) = value.filter(|v| !v.is_null()) else {
        return Ok(None);
    };
    let Some(arr) = val.as_array() else {
        return Err(ScError::ValueError(format!(
            "{name} must be a list of face indices (integers from 0)."
        )));
    };
    let mut unique = BTreeSet::new();
    for v in arr {
        if v.is_boolean() {
            return Err(ScError::ValueError(format!(
                "{name} must be a list of face indices (integers from 0)."
            )));
        }
        let Some(idx) = v.as_i64() else {
            return Err(ScError::ValueError(format!(
                "{name} must be a list of face indices (integers from 0)."
            )));
        };
        if idx < 0 {
            return Err(ScError::ValueError(format!(
                "{name} must be a list of face indices (integers from 0)."
            )));
        }
        unique.insert(idx);
    }
    Ok(Some(unique.into_iter().collect()))
}

// py: lathe_cam/feature_tolerances.py::_spec @ c1739d81bfeb
pub fn _spec(value: Option<&Value>, aspect: &str, name: &str) -> ScResult<JsonMap<String, Value>> {
    let Some(val) = value.and_then(Value::as_object) else {
        return Err(ScError::ValueError(format!(
            "{name}.spec must be an object."
        )));
    };
    let kind = val.get("type").and_then(Value::as_str).unwrap_or("");
    if !SPEC_TYPES.contains(&kind) {
        return Err(ScError::ValueError(format!(
            "{name}.spec.type must be one of {}.",
            SPEC_TYPES.join(", ")
        )));
    }
    let allowed = allowed_spec_types(aspect);
    if !allowed.contains(&kind) {
        return Err(ScError::ValueError(format!(
            "{name}: the spec type {kind} does not apply to the aspect {aspect}."
        )));
    }
    let mut spec = JsonMap::new();
    spec.insert("type".to_string(), Value::String(kind.to_string()));
    if kind == "plus_minus" {
        let upper = _number(
            val.get("upper"),
            &format!("{name}.spec.upper"),
            false,
            false,
        )?;
        let lower = _number(
            val.get("lower"),
            &format!("{name}.spec.lower"),
            false,
            false,
        )?;
        if upper <= lower || upper.abs().max(lower.abs()) > 100.0 {
            return Err(ScError::ValueError(format!(
                "{name}.spec needs upper > lower, both within 100 mm."
            )));
        }
        spec.insert("upper".to_string(), Value::from(upper));
        spec.insert("lower".to_string(), Value::from(lower));
    } else if kind == "fit" {
        let fit_str = val.get("fit").and_then(Value::as_str);
        let valid_fit = fit_str.and_then(|s| {
            let caps = fit_regex().captures(s)?;
            let grade: i64 = caps.get(2)?.as_str().parse().ok()?;
            if (1..=16).contains(&grade) {
                Some(s)
            } else {
                None
            }
        });
        let Some(fit_ok) = valid_fit else {
            return Err(ScError::ValueError(format!(
                "{name}.spec.fit must be an ISO 286 code such as H7 or h6."
            )));
        };
        spec.insert("fit".to_string(), Value::String(fit_ok.to_string()));
    } else if kind == "general" {
        if let Some(cls_val) = val.get("class").filter(|v| !v.is_null()) {
            let cls = cls_val.as_str().unwrap_or("");
            if !matches!(cls, "f" | "m" | "c" | "v") {
                return Err(ScError::ValueError(format!(
                    "{name}.spec.class must be f, m, c, or v."
                )));
            }
            spec.insert("class".to_string(), Value::String(cls.to_string()));
        }
    } else if kind == "thread_class" {
        let cls = val.get("class").and_then(Value::as_str);
        let Some(cls_str) = cls.filter(|s| thread_class_regex().is_match(s)) else {
            return Err(ScError::ValueError(format!(
                "{name}.spec.class must be an ISO 965 class such as 6g or 6H."
            )));
        };
        spec.insert("class".to_string(), Value::String(cls_str.to_string()));
    } else if kind == "geometric" {
        let v = _number(val.get("value"), &format!("{name}.spec.value"), true, false)?;
        spec.insert("value".to_string(), Value::from(v));
        let datums_raw = val.get("datums").filter(|v| !v.is_null());
        let mut datums_out: Vec<Value> = Vec::new();
        if let Some(dval) = datums_raw {
            let Some(arr) = dval.as_array() else {
                return Err(ScError::ValueError(format!(
                    "{name}.spec.datums must be a list of datum names."
                )));
            };
            for d in arr {
                let Some(ds) = d.as_str().filter(|s| !s.is_empty()) else {
                    return Err(ScError::ValueError(format!(
                        "{name}.spec.datums must be a list of datum names."
                    )));
                };
                datums_out.push(Value::String(ds.to_string()));
            }
        }
        spec.insert("datums".to_string(), Value::Array(datums_out));
    } else if kind == "ra" {
        let ra = _number(val.get("ra_um"), &format!("{name}.spec.ra_um"), true, false)?;
        spec.insert("ra_um".to_string(), Value::from(ra));
    } else if kind == "angle" {
        let plus = _number(
            val.get("plus_deg"),
            &format!("{name}.spec.plus_deg"),
            false,
            true,
        )?;
        let minus = _number(
            val.get("minus_deg"),
            &format!("{name}.spec.minus_deg"),
            false,
            true,
        )?;
        spec.insert("plus_deg".to_string(), Value::from(plus));
        spec.insert("minus_deg".to_string(), Value::from(minus));
    }
    Ok(spec)
}

// py: lathe_cam/feature_tolerances.py::parse_options @ 3a9537fea467
pub fn parse_options(options: Option<&Value>) -> ScResult<Option<JsonMap<String, Value>>> {
    let Some(opts) = options.and_then(Value::as_object) else {
        return Ok(None);
    };
    if !opts.contains_key("feature_tolerances") {
        return Ok(None);
    }
    let raw_val = opts.get("feature_tolerances");
    let raw_list: Vec<Value> = match raw_val {
        None | Some(Value::Null) => Vec::new(),
        Some(Value::Array(arr)) => arr.clone(),
        _ => {
            return Err(ScError::ValueError(
                "options.feature_tolerances must be a list of objects.".to_string(),
            ));
        }
    };
    if raw_list.iter().any(|item| !item.is_object()) {
        return Err(ScError::ValueError(
            "options.feature_tolerances must be a list of objects.".to_string(),
        ));
    }
    if raw_list.len() > MAX_ITEMS {
        return Err(ScError::ValueError(format!(
            "options.feature_tolerances accepts at most {MAX_ITEMS} items."
        )));
    }
    let mut items: Vec<Value> = Vec::with_capacity(raw_list.len());
    for (index, item_val) in raw_list.iter().enumerate() {
        let item = item_val.as_object().unwrap();
        let name = format!("options.feature_tolerances[{index}]");
        let feature_id = item.get("feature_id").and_then(Value::as_str);
        let Some(fid) = feature_id.filter(|s| !s.is_empty() && s.len() <= 200) else {
            return Err(ScError::ValueError(format!(
                "{name}.feature_id must be a register feature id."
            )));
        };
        let aspect = item.get("aspect").and_then(Value::as_str).unwrap_or("");
        if !ASPECTS.contains(&aspect) {
            return Err(ScError::ValueError(format!(
                "{name}.aspect must be one of the tolerance contract aspects."
            )));
        }
        let question_id = match item.get("question_id") {
            None | Some(Value::Null) => None,
            Some(Value::String(s)) => Some(s.clone()),
            _ => {
                return Err(ScError::ValueError(format!(
                    "{name}.question_id must be text."
                )));
            }
        };
        let spec = _spec(item.get("spec"), aspect, &name)?;
        let face_ids = _face_ids(item.get("face_ids"), &format!("{name}.face_ids"))?;

        let mut parsed_item = JsonMap::new();
        parsed_item.insert("index".to_string(), Value::from(index as i64));
        parsed_item.insert("feature_id".to_string(), Value::String(fid.to_string()));
        parsed_item.insert("aspect".to_string(), Value::String(aspect.to_string()));
        parsed_item.insert("spec".to_string(), Value::Object(spec));
        parsed_item.insert(
            "face_ids".to_string(),
            match face_ids {
                Some(fids) => Value::Array(fids.into_iter().map(Value::from).collect()),
                None => Value::Null,
            },
        );
        parsed_item.insert(
            "question_id".to_string(),
            question_id.map(Value::String).unwrap_or(Value::Null),
        );
        items.push(Value::Object(parsed_item));
    }

    let mut datums = JsonMap::new();
    let raw_datums_list: Vec<Value> = match opts.get("datums") {
        None | Some(Value::Null) => Vec::new(),
        Some(Value::Array(arr)) => arr.clone(),
        _ => {
            return Err(ScError::ValueError(
                "options.datums must be a list of objects.".to_string(),
            ));
        }
    };
    if raw_datums_list.iter().any(|item| !item.is_object()) {
        return Err(ScError::ValueError(
            "options.datums must be a list of objects.".to_string(),
        ));
    }
    for (index, item_val) in raw_datums_list.iter().enumerate() {
        let item = item_val.as_object().unwrap();
        let name = format!("options.datums[{index}]");
        let Some(label) = item
            .get("name")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
        else {
            return Err(ScError::ValueError(format!(
                "{name}.name must be the datum letter."
            )));
        };
        let feature_id = match item.get("feature_id") {
            None | Some(Value::Null) => None,
            Some(Value::String(s)) => Some(s.clone()),
            _ => {
                return Err(ScError::ValueError(format!(
                    "{name}.feature_id must be a register feature id."
                )));
            }
        };
        let face_ids = _face_ids(item.get("face_ids"), &format!("{name}.face_ids"))?;
        let has_faces = face_ids.as_ref().is_some_and(|v| !v.is_empty());
        if feature_id.is_none() && !has_faces {
            return Err(ScError::ValueError(format!(
                "{name} needs feature_id or face_ids."
            )));
        }
        let mut datum_obj = JsonMap::new();
        datum_obj.insert("name".to_string(), Value::String(label.to_string()));
        datum_obj.insert(
            "feature_id".to_string(),
            feature_id.map(Value::String).unwrap_or(Value::Null),
        );
        datum_obj.insert(
            "face_ids".to_string(),
            match face_ids {
                Some(fids) => Value::Array(fids.into_iter().map(Value::from).collect()),
                None => Value::Null,
            },
        );
        datums.insert(label.to_string(), Value::Object(datum_obj));
    }

    let mut out = JsonMap::new();
    out.insert("items".to_string(), Value::Array(items));
    out.insert("datums".to_string(), Value::Object(datums));
    Ok(Some(out))
}

// ---------------------------------------------------------------------------
// Size requirements

// py: lathe_cam/feature_tolerances.py::equivalent_it @ 790a207c1e9a
pub fn equivalent_it(band_mm: Option<f64>, nominal_mm: Option<f64>) -> Option<i64> {
    let band = band_mm?;
    let nominal = nominal_mm?;
    if nominal <= 0.0 {
        return None;
    }
    let mut grade = 0i64;
    for candidate in 1..=16 {
        let value = it_tolerance_mm(candidate, Some(nominal))?;
        if value <= band + 1e-9 {
            grade = candidate;
        }
    }
    Some(grade)
}

// py: lathe_cam/feature_tolerances.py::size_requirement @ f777db08b146
pub fn size_requirement(
    spec: &JsonMap<String, Value>,
    nominal_mm: Option<f64>,
) -> (Option<f64>, Option<i64>) {
    let spec_type = spec.get("type").and_then(Value::as_str).unwrap_or("");
    if spec_type == "plus_minus" {
        let upper = spec.get("upper").and_then(Value::as_f64).unwrap_or(0.0);
        let lower = spec.get("lower").and_then(Value::as_f64).unwrap_or(0.0);
        let band = upper - lower;
        return (Some(band), equivalent_it(Some(band), nominal_mm));
    }
    if spec_type == "fit" {
        if let Some(fit_str) = spec.get("fit").and_then(Value::as_str) {
            if let Some(caps) = fit_regex().captures(fit_str) {
                if let Ok(grade) = caps.get(2).unwrap().as_str().parse::<i64>() {
                    let band = match nominal_mm {
                        Some(nom) if nom != 0.0 => it_tolerance_mm(grade, Some(nom)),
                        _ => None,
                    };
                    return (band, Some(grade));
                }
            }
        }
    }
    (None, None)
}

// py: lathe_cam/feature_tolerances.py::thread_grade @ e68762c0cd4b
pub fn thread_grade(cls: Option<&str>) -> Option<i64> {
    let text = cls.unwrap_or("");
    let caps = thread_class_regex().captures(text)?;
    let g1: i64 = caps.get(1)?.as_str().parse().ok()?;
    let g2: i64 = caps
        .get(3)
        .and_then(|m| m.as_str().parse().ok())
        .unwrap_or(9);
    Some(g1.min(g2))
}

// ---------------------------------------------------------------------------
// Feature mapping

// py: lathe_cam/feature_tolerances.py::_engine_diameter @ 6bc95bb1eafd
pub fn _engine_diameter(feature: &JsonMap<String, Value>) -> Option<f64> {
    let kind = feature.get("kind").and_then(Value::as_str).unwrap_or("");
    if _ID_KINDS.contains(&kind) {
        return feature.get("diameter_min_mm").and_then(Value::as_f64);
    }
    if kind == "groove" {
        return feature
            .get("radius_mm")
            .and_then(Value::as_f64)
            .map(|r| 2.0 * r);
    }
    let pts = points_zr(feature);
    if pts.is_empty() {
        return None;
    }
    let max_r = pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
    Some(2.0 * max_r)
}

// py: lathe_cam/feature_tolerances.py::_compatible @ a895f74ec8a9
pub fn _compatible(aspect: &str, feature: &JsonMap<String, Value>) -> bool {
    let kind = feature.get("kind").and_then(Value::as_str).unwrap_or("");
    let side = feature.get("side").and_then(Value::as_str).unwrap_or("");
    if aspect == "diameter" {
        return matches!(kind, "cylinder" | "bore" | "centre_hole" | "groove");
    }
    if aspect == "thread_class" {
        return matches!(kind, "cylinder" | "bore");
    }
    if matches!(aspect, "length" | "depth" | "flange_length") {
        return side == "radial_wall" || matches!(kind, "groove" | "bore");
    }
    if matches!(aspect, "chamfer" | "angle" | "bend_angle") {
        return matches!(kind, "chamfer" | "taper");
    }
    true
}

#[derive(Debug, Clone, Default)]
pub struct TaskMeta {
    pub semi_added: bool,
    pub owner_idx: Option<usize>,
    pub stop_owner_idx: Option<usize>,
    pub feed_owner_idx: Option<usize>,
    pub feed_before: Option<f64>,
    pub thread_class: Option<String>,
}

#[derive(Debug, Clone)]
pub struct ToleranceState {
    pub items: Vec<JsonMap<String, Value>>,
    pub datums: IndexMap<String, JsonMap<String, Value>>,
    pub request_ra: f64,
    pub entries: Vec<JsonMap<String, Value>>,
    pub engine_features: IndexMap<String, JsonMap<String, Value>>,
    pub feature_faces: IndexMap<String, Vec<i64>>,
    pub setup_of: IndexMap<String, String>,
    pub downstream: BTreeMap<i64, String>,
    pub threads: Vec<JsonMap<String, Value>>,
    pub hole_strategy: IndexMap<String, Value>,
    pub planned_ops: Option<Vec<JsonMap<String, Value>>>,
    pub ops_changed: bool,
    pub meta: IndexMap<usize, TaskMeta>,
    pub op_ids: IndexMap<usize, String>,
    pub cutting_s: IndexMap<String, f64>,
    task_keys: Vec<usize>,
    next_task_key: usize,
    front_z: Option<f64>,
    back_z: Option<f64>,
    cached_holes: Option<IndexMap<String, Vec<i64>>>,
}

impl ToleranceState {
    // py: lathe_cam/feature_tolerances.py::ToleranceState.__init__ @ 49817af123bc
    pub fn __init__(parsed: &JsonMap<String, Value>, request: &JsonMap<String, Value>) -> Self {
        let items: Vec<JsonMap<String, Value>> = parsed
            .get("items")
            .and_then(Value::as_array)
            .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
            .unwrap_or_default();
        let mut datums: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
        if let Some(dmap) = parsed.get("datums").and_then(Value::as_object) {
            for (k, v) in dmap {
                if let Some(obj) = v.as_object() {
                    datums.insert(k.clone(), obj.clone());
                }
            }
        }
        let ra_val = request
            .get("options")
            .and_then(Value::as_object)
            .and_then(|o| o.get("ra_um"));
        let request_ra = match ra_val {
            Some(v) if !v.is_boolean() => match v.as_f64() {
                Some(f) if f > 0.0 => f,
                _ => 3.2,
            },
            _ => 3.2,
        };
        let entries: Vec<JsonMap<String, Value>> = items.iter().map(Self::_entry).collect();
        Self {
            items,
            datums,
            request_ra,
            entries,
            engine_features: IndexMap::new(),
            feature_faces: IndexMap::new(),
            setup_of: IndexMap::new(),
            downstream: BTreeMap::new(),
            threads: Vec::new(),
            hole_strategy: IndexMap::new(),
            planned_ops: None,
            ops_changed: false,
            meta: IndexMap::new(),
            op_ids: IndexMap::new(),
            cutting_s: IndexMap::new(),
            task_keys: Vec::new(),
            next_task_key: 1,
            front_z: None,
            back_z: None,
            cached_holes: None,
        }
    }

    // py: lathe_cam/feature_tolerances.py::ToleranceState._meta @ 1e281b34e42d
    pub fn _meta(&mut self, task_key: usize) -> &mut TaskMeta {
        self.meta.entry(task_key).or_default()
    }

    // py: lathe_cam/feature_tolerances.py::ToleranceState._entry @ 06bac33f5139
    pub fn _entry(item: &JsonMap<String, Value>) -> JsonMap<String, Value> {
        let mut out = JsonMap::new();
        out.insert(
            "feature_id".to_string(),
            item.get("feature_id").cloned().unwrap_or(Value::Null),
        );
        out.insert(
            "question_id".to_string(),
            item.get("question_id").cloned().unwrap_or(Value::Null),
        );
        out.insert(
            "aspect".to_string(),
            item.get("aspect").cloned().unwrap_or(Value::Null),
        );
        out.insert(
            "spec".to_string(),
            item.get("spec").cloned().unwrap_or(Value::Null),
        );
        out.insert("lathe_feature_ids".to_string(), Value::Array(Vec::new()));
        out.insert("match".to_string(), Value::Null);
        out.insert("nominal_mm".to_string(), Value::Null);
        out.insert("band_mm".to_string(), Value::Null);
        out.insert("it_grade".to_string(), Value::Null);
        out.insert("method".to_string(), Value::Null);
        out.insert("passes".to_string(), Value::Null);
        out.insert("operation_ids".to_string(), Value::Array(Vec::new()));
        out.insert("cycle_time_s_added".to_string(), Value::from(0.0));
        out.insert("ra_target_um".to_string(), Value::Null);
        out.insert("finish_feed_mm_rev".to_string(), Value::Null);
        out.insert("inspection".to_string(), Value::Null);
        out.insert("status".to_string(), Value::String("unmatched".to_string()));
        out.insert("reasons".to_string(), Value::Array(Vec::new()));
        out
    }

    fn faces_for_internal(
        &mut self,
        feature_id: &str,
        face_ids: Option<&[i64]>,
        register_holes: Option<&dyn Fn() -> ScResult<Vec<JsonMap<String, Value>>>>,
    ) -> (Option<Vec<i64>>, Option<String>) {
        if let Some(fids) = face_ids.filter(|f| !f.is_empty()) {
            return (Some(fids.to_vec()), Some("face_ids".to_string()));
        }
        if let Some(rest) = feature_id.strip_prefix("face:") {
            if !rest.is_empty() && rest.chars().all(|c| c.is_ascii_digit()) {
                if let Ok(idx) = rest.parse::<i64>() {
                    return (Some(vec![idx]), Some("face_ids".to_string()));
                }
            }
        }
        if feature_id.starts_with("hole:") {
            if self.cached_holes.is_none() {
                if let Some(lookup) = register_holes {
                    let mut map = IndexMap::new();
                    if let Ok(rows) = lookup() {
                        for row in rows {
                            if let Some(id) = row.get("id").and_then(Value::as_str) {
                                let fids: Vec<i64> = if let Some(arr) =
                                    row.get("cylindrical_face_ids").and_then(Value::as_array)
                                {
                                    arr.iter().filter_map(Value::as_i64).collect()
                                } else if let Some(single) =
                                    row.get("cylindrical_face_id").and_then(Value::as_i64)
                                {
                                    vec![single]
                                } else {
                                    Vec::new()
                                };
                                map.insert(id.to_string(), fids);
                            }
                        }
                    }
                    self.cached_holes = Some(map);
                }
            }
            if let Some(ref holes) = self.cached_holes {
                if let Some(fids) = holes.get(feature_id) {
                    return (Some(fids.clone()), Some("hole_faces".to_string()));
                }
            }
        }
        (None, None)
    }

    fn resolve_internal(
        &mut self,
        feature_id: &str,
        face_ids: Option<&[i64]>,
        aspect: &str,
        register_holes: Option<&dyn Fn() -> ScResult<Vec<JsonMap<String, Value>>>>,
    ) -> (Vec<String>, Option<String>) {
        if feature_id == "turned:length:overall" {
            if let (Some(front), Some(back)) = (self.front_z, self.back_z) {
                let mut walls = Vec::new();
                for (fid, f) in &self.engine_features {
                    if f.get("side").and_then(Value::as_str) == Some("radial_wall") {
                        let pts = points_zr(f);
                        if !pts.is_empty()
                            && pts.iter().all(|p| (p.0 - pts[0].0).abs() < 1e-7)
                            && ((pts[0].0 - front).abs() < 1e-7 || (pts[0].0 - back).abs() < 1e-7)
                        {
                            walls.push(fid.clone());
                        }
                    }
                }
                return (walls, Some("overall_length".to_string()));
            }
        }
        let (faces, source) = self.faces_for_internal(feature_id, face_ids, register_holes);
        if let Some(direct) = feature_id.strip_prefix("turned:") {
            if let Some(direct_feat) = self.engine_features.get(direct) {
                let direct_faces: BTreeSet<i64> = self
                    .feature_faces
                    .get(direct)
                    .cloned()
                    .unwrap_or_default()
                    .into_iter()
                    .collect();
                let any_faces = self.feature_faces.values().any(|v| !v.is_empty());
                let faces_match = match faces {
                    None => true,
                    Some(ref fs) => fs.iter().any(|f| direct_faces.contains(f)) || !any_faces,
                };
                if faces_match {
                    let direct_edges: BTreeSet<String> = direct_feat
                        .get("source_edges")
                        .and_then(Value::as_array)
                        .map(|arr| arr.iter().map(|v| v.to_string()).collect())
                        .unwrap_or_default();
                    let mut group = vec![direct.to_string()];
                    for (fid, f) in &self.engine_features {
                        if fid == direct {
                            continue;
                        }
                        let f_edges_match = f
                            .get("source_edges")
                            .and_then(Value::as_array)
                            .is_some_and(|arr| {
                                arr.iter().any(|v| direct_edges.contains(&v.to_string()))
                            });
                        if f_edges_match {
                            group.push(fid.clone());
                        }
                    }
                    return (group, Some("section_id".to_string()));
                }
            }
        }
        let Some(ref faces_vec) = faces.filter(|v| !v.is_empty()) else {
            return (Vec::new(), None);
        };
        let face_set: BTreeSet<i64> = faces_vec.iter().copied().collect();
        let mut hits: Vec<(usize, String)> = Vec::new();
        for (fid, linked) in &self.feature_faces {
            let count = linked.iter().filter(|f| face_set.contains(f)).count();
            if count > 0 {
                hits.push((count, fid.clone()));
            }
        }
        if hits.is_empty() {
            let is_ds = faces_vec.iter().any(|f| self.downstream.contains_key(f));
            return (
                Vec::new(),
                if is_ds {
                    Some("downstream".to_string())
                } else {
                    None
                },
            );
        }
        let compatible: Vec<(usize, String)> = hits
            .iter()
            .filter(|(_, fid)| _compatible(aspect, &self.engine_features[fid]))
            .cloned()
            .collect();
        let mut chosen = if compatible.is_empty() {
            hits
        } else {
            compatible
        };
        chosen.sort_by(|a, b| b.0.cmp(&a.0).then_with(|| a.1.cmp(&b.1)));
        (chosen.into_iter().map(|(_, fid)| fid).collect(), source)
    }

    // py: lathe_cam/feature_tolerances.py::ToleranceState.map_features @ 8c1b00ba680c
    pub fn map_features(
        &mut self,
        features: &[JsonMap<String, Value>],
        links: &IndexMap<String, Vec<i64>>,
        register_holes: Option<&dyn Fn() -> ScResult<Vec<JsonMap<String, Value>>>>,
        nonturning: &[JsonMap<String, Value>],
    ) {
        self.engine_features.clear();
        for f in features {
            if let Some(fid) = f.get("feature_id").and_then(Value::as_str) {
                self.engine_features.insert(fid.to_string(), f.clone());
            }
        }
        self.feature_faces.clear();
        for (fid, f) in &self.engine_features {
            let mut face_set = BTreeSet::new();
            if let Some(edges) = f.get("source_edges").and_then(Value::as_array) {
                for edge in edges {
                    let key = match edge {
                        Value::String(s) => s.clone(),
                        other => other.to_string(),
                    };
                    if let Some(linked) = links.get(&key) {
                        for face in linked {
                            face_set.insert(*face);
                        }
                    }
                }
            }
            self.feature_faces
                .insert(fid.clone(), face_set.into_iter().collect());
        }
        for f in features {
            let Some(fid) = f.get("feature_id").and_then(Value::as_str) else {
                continue;
            };
            let kind = f.get("kind").and_then(Value::as_str).unwrap_or("");
            let openings: Vec<i64> = f
                .get("openings")
                .and_then(Value::as_array)
                .map(|arr| arr.iter().filter_map(Value::as_i64).collect())
                .unwrap_or_default();
            let closed_front = _ID_KINDS.contains(&kind) && openings == [-1];
            self.setup_of.insert(
                fid.to_string(),
                if closed_front {
                    "second_setup".to_string()
                } else {
                    "turning".to_string()
                },
            );
        }
        for handed in nonturning {
            let route = handed
                .get("route_to")
                .and_then(Value::as_str)
                .unwrap_or("cnc_milling")
                .to_string();
            if let Some(fids) = handed.get("source_face_ids").and_then(Value::as_array) {
                for face in fids.iter().filter_map(Value::as_i64) {
                    self.downstream.insert(face, route.clone());
                }
            }
        }
        let z_values: Vec<f64> = features
            .iter()
            .flat_map(|f| points_zr(f).into_iter().map(|p| p.0))
            .collect();
        if !z_values.is_empty() {
            let front = z_values.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let back = z_values.iter().copied().fold(f64::INFINITY, f64::min);
            self.front_z = Some(front);
            self.back_z = Some(back);
        } else {
            self.front_z = None;
            self.back_z = None;
        }
        self.cached_holes = None;

        let item_count = self.items.len();
        for idx in 0..item_count {
            let fid = self.items[idx]
                .get("feature_id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            let face_ids: Option<Vec<i64>> = self.items[idx]
                .get("face_ids")
                .and_then(Value::as_array)
                .map(|arr| arr.iter().filter_map(Value::as_i64).collect());
            let aspect = self.items[idx]
                .get("aspect")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();

            let (ids, match_kind) =
                self.resolve_internal(&fid, face_ids.as_deref(), &aspect, register_holes);

            self.entries[idx].insert(
                "match".to_string(),
                match_kind.clone().map(Value::String).unwrap_or(Value::Null),
            );
            self.entries[idx].insert(
                "lathe_feature_ids".to_string(),
                Value::Array(ids.iter().cloned().map(Value::String).collect()),
            );

            if match_kind.as_deref() == Some("downstream") {
                let (faces, _) = self.faces_for_internal(&fid, face_ids.as_deref(), register_holes);
                let mut routes = BTreeSet::new();
                if let Some(fs) = faces {
                    for f in fs {
                        if let Some(r) = self.downstream.get(&f) {
                            routes.insert(r.clone());
                        }
                    }
                }
                self.entries[idx].insert(
                    "status".to_string(),
                    Value::String("downstream".to_string()),
                );
                self.entries[idx].insert(
                    "method".to_string(),
                    Value::String("downstream".to_string()),
                );
                self.entries[idx].insert(
                    "route_to".to_string(),
                    Value::Array(routes.into_iter().map(Value::String).collect()),
                );
                push_reason(&mut self.entries[idx], "feature_handed_off");
            } else if ids.is_empty() {
                push_reason(&mut self.entries[idx], "feature_not_found");
            } else {
                let nominal = if matches!(aspect.as_str(), "diameter" | "thread_class") {
                    let primary = &self.engine_features[&ids[0]];
                    _round(_engine_diameter(primary), 6)
                } else {
                    None
                };
                self.entries[idx].insert(
                    "nominal_mm".to_string(),
                    nominal.map(Value::from).unwrap_or(Value::Null),
                );
            }
        }
    }

    // py: lathe_cam/feature_tolerances.py::ToleranceState.datum_setup @ 3f1d966229e3
    pub fn datum_setup(&mut self, name: &str) -> (Option<String>, Vec<String>) {
        let Some(datum) = self.datums.get(name).cloned() else {
            return (None, Vec::new());
        };
        let fid = datum
            .get("feature_id")
            .and_then(Value::as_str)
            .unwrap_or("");
        let face_ids: Option<Vec<i64>> = datum
            .get("face_ids")
            .and_then(Value::as_array)
            .map(|arr| arr.iter().filter_map(Value::as_i64).collect());
        let (ids, match_kind) = self.resolve_internal(fid, face_ids.as_deref(), "datum", None);
        if match_kind.as_deref() == Some("downstream") {
            let (faces, _) = self.faces_for_internal(fid, face_ids.as_deref(), None);
            let mut routes = BTreeSet::new();
            if let Some(fs) = faces {
                for f in fs {
                    if let Some(r) = self.downstream.get(&f) {
                        routes.insert(r.clone());
                    }
                }
            }
            let joined: Vec<String> = routes.into_iter().collect();
            return (Some(format!("downstream:{}", joined.join(","))), Vec::new());
        }
        if ids.is_empty() {
            return (None, Vec::new());
        }
        let mut setups = BTreeSet::new();
        for id in &ids {
            setups.insert(
                self.setup_of
                    .get(id)
                    .cloned()
                    .unwrap_or_else(|| "turning".to_string()),
            );
        }
        let chosen = if setups.contains("turning") {
            "turning".to_string()
        } else {
            setups
                .into_iter()
                .next()
                .unwrap_or_else(|| "turning".to_string())
        };
        (Some(chosen), ids)
    }

    // py: lathe_cam/feature_tolerances.py::ToleranceState.assess @ 6abfce85bdf2
    pub fn assess(&mut self) {
        let count = self.items.len();
        for idx in 0..count {
            let status = entry_str(&self.entries[idx], "status").unwrap_or("");
            let lathe_ids = str_list(&self.entries[idx], "lathe_feature_ids");
            if status == "downstream" || lathe_ids.is_empty() {
                continue;
            }
            let spec = self.items[idx]
                .get("spec")
                .and_then(Value::as_object)
                .cloned()
                .unwrap_or_default();
            let aspect = self.items[idx]
                .get("aspect")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            let item_fid = self.items[idx]
                .get("feature_id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            let primary = self.engine_features[&lathe_ids[0]].clone();
            let primary_kind = primary.get("kind").and_then(Value::as_str).unwrap_or("");
            let primary_side = primary.get("side").and_then(Value::as_str);
            let side = if _ID_KINDS.contains(&primary_kind) || primary_side == Some("id") {
                Some("id".to_string())
            } else {
                primary_side.map(str::to_string)
            };
            self.entries[idx].insert(
                "side".to_string(),
                side.map(Value::String).unwrap_or(Value::Null),
            );
            self.entries[idx].insert("status".to_string(), Value::String("planned".to_string()));

            let spec_type = spec.get("type").and_then(Value::as_str).unwrap_or("");
            if spec_type == "general" {
                self.entries[idx].insert(
                    "method".to_string(),
                    Value::String("general_tolerance".to_string()),
                );
                self.entries[idx].insert("passes".to_string(), Value::from(1));
                continue;
            }
            if matches!(spec_type, "plus_minus" | "fit") {
                let nominal = if aspect == "diameter" {
                    self.entries[idx].get("nominal_mm").and_then(Value::as_f64)
                } else {
                    _length_nominal(&primary, &aspect)
                };
                let (mut band, grade) = size_requirement(&spec, nominal);
                if band.is_none() && spec_type == "plus_minus" {
                    let upper = spec.get("upper").and_then(Value::as_f64).unwrap_or(0.0);
                    let lower = spec.get("lower").and_then(Value::as_f64).unwrap_or(0.0);
                    band = Some(upper - lower);
                }
                self.entries[idx].insert(
                    "band_mm".to_string(),
                    _round(band, 6).map(Value::from).unwrap_or(Value::Null),
                );
                self.entries[idx].insert(
                    "it_grade".to_string(),
                    grade.map(Value::from).unwrap_or(Value::Null),
                );
                let below_band = band.is_some_and(|b| b <= MIN_BAND_MM + 1e-9);
                let below_it = grade.is_some_and(|g| g < MIN_IT_GRADE);
                if below_band || below_it {
                    Self::_not_achievable(
                        &mut self.entries[idx],
                        "size_band_below_machine_capability",
                    );
                    continue;
                }
                if aspect == "diameter" {
                    let tight = band.is_some_and(|b| b <= TIGHT_BAND_MM + 1e-9)
                        || grade.is_some_and(|g| g <= TIGHT_IT_GRADE);
                    let measured = grade.is_some_and(|g| g <= MEASURED_IT_GRADE);
                    self.entries[idx].insert("tight".to_string(), Value::Bool(tight));
                    self.entries[idx].insert("measured".to_string(), Value::Bool(measured));
                    if tight {
                        let cap = it_ra_cap(if measured {
                            MEASURED_IT_GRADE
                        } else {
                            TIGHT_IT_GRADE
                        });
                        self.entries[idx].insert(
                            "ra_target_um".to_string(),
                            Value::from(self.request_ra.min(cap)),
                        );
                    }
                    if primary_kind == "groove" {
                        self.entries[idx].insert(
                            "method".to_string(),
                            Value::String("groove_plunge".to_string()),
                        );
                        self.entries[idx].insert("passes".to_string(), Value::from(1));
                    } else if primary_kind == "centre_hole" {
                        Self::_not_achievable(&mut self.entries[idx], "centre_hole_size");
                    } else {
                        let method = if tight {
                            if measured {
                                "semi_finish_measure_finish"
                            } else {
                                "semi_finish_and_finish"
                            }
                        } else {
                            "finish"
                        };
                        self.entries[idx]
                            .insert("method".to_string(), Value::String(method.to_string()));
                        self.entries[idx]
                            .insert("passes".to_string(), Value::from(if tight { 2 } else { 1 }));
                    }
                } else {
                    if item_fid == "turned:length:overall"
                        && band.is_some_and(|b| b < MIN_PARTED_LENGTH_BAND_MM - 1e-9)
                    {
                        Self::_not_achievable(&mut self.entries[idx], "parted_face_length");
                        continue;
                    }
                    self.entries[idx].insert(
                        "method".to_string(),
                        Value::String("finish_contour".to_string()),
                    );
                    self.entries[idx].insert("passes".to_string(), Value::from(1));
                    self.entries[idx].insert(
                        "tight".to_string(),
                        Value::Bool(band.is_some_and(|b| b <= TIGHT_BAND_MM + 1e-9)),
                    );
                }
                continue;
            }
            if spec_type == "ra" {
                let ra_um = spec.get("ra_um").and_then(Value::as_f64).unwrap_or(0.0);
                if ra_um < MIN_RA_UM - 1e-9 {
                    Self::_not_achievable(
                        &mut self.entries[idx],
                        "surface_finish_below_machine_capability",
                    );
                    continue;
                }
                self.entries[idx].insert(
                    "method".to_string(),
                    Value::String("finish_feed".to_string()),
                );
                self.entries[idx].insert("passes".to_string(), Value::from(1));
                self.entries[idx].insert("ra_target_um".to_string(), Value::from(ra_um));
                continue;
            }
            if spec_type == "thread_class" {
                let cls = spec.get("class").and_then(Value::as_str);
                let grade = thread_grade(cls);
                if grade.is_some_and(|g| g < MIN_THREAD_GRADE) {
                    Self::_not_achievable(
                        &mut self.entries[idx],
                        "thread_class_below_machine_capability",
                    );
                    continue;
                }
                self.entries[idx].insert(
                    "method".to_string(),
                    Value::String("single_point_thread".to_string()),
                );
                self.entries[idx].insert("passes".to_string(), Value::Null);
                continue;
            }
            if spec_type == "geometric" {
                let gval = spec.get("value").and_then(Value::as_f64).unwrap_or(0.0);
                if gval < MIN_GEOMETRIC_MM - 1e-9 {
                    Self::_not_achievable(
                        &mut self.entries[idx],
                        "geometric_value_below_machine_capability",
                    );
                    continue;
                }
                self.entries[idx]
                    .insert("method".to_string(), Value::String("one_setup".to_string()));
                self.entries[idx].insert("passes".to_string(), Value::from(1));
                let datums_in_spec = str_list(&spec, "datums");
                if _DATUM_ASPECTS.contains(&aspect.as_str()) || !datums_in_spec.is_empty() {
                    let own: BTreeSet<String> = lathe_ids
                        .iter()
                        .map(|fid| {
                            self.setup_of
                                .get(fid)
                                .cloned()
                                .unwrap_or_else(|| "turning".to_string())
                        })
                        .collect();
                    let mut datum_setups = Vec::new();
                    for name in &datums_in_spec {
                        let (setup, _ids) = self.datum_setup(name);
                        match setup {
                            None => {
                                push_reason(
                                    &mut self.entries[idx],
                                    format!("datum_unresolved:{name}"),
                                );
                            }
                            Some(s) => datum_setups.push(s),
                        }
                    }
                    if datum_setups.iter().any(|s| !own.contains(s)) || own.contains("second_setup")
                    {
                        self.entries[idx].insert("across_setups".to_string(), Value::Bool(true));
                        self.entries[idx].insert(
                            "method".to_string(),
                            Value::String("datum_in_other_setup".to_string()),
                        );
                        push_reason(&mut self.entries[idx], "runout_across_setups");
                    }
                }
                continue;
            }
            if spec_type == "angle" {
                self.entries[idx].insert(
                    "method".to_string(),
                    Value::String("finish_contour".to_string()),
                );
                self.entries[idx].insert("passes".to_string(), Value::from(1));
            }
        }
    }

    // py: lathe_cam/feature_tolerances.py::ToleranceState._not_achievable @ 014e6b420f00
    pub fn _not_achievable(entry: &mut JsonMap<String, Value>, reason: &str) {
        entry.insert(
            "status".to_string(),
            Value::String("not_achievable".to_string()),
        );
        entry.insert("method".to_string(), Value::Null);
        entry.insert("passes".to_string(), Value::Null);
        push_reason(entry, reason);
    }

    // ------------------------------------------------------------ hole planning

    // py: lathe_cam/feature_tolerances.py::ToleranceState.diameter_limits @ 20e68eb10790
    pub fn diameter_limits(&self) -> IndexMap<String, [f64; 2]> {
        let mut out = IndexMap::new();
        for entry in &self.entries {
            let aspect = entry_str(entry, "aspect").unwrap_or("");
            let side = entry_str(entry, "side");
            let lathe_ids = str_list(entry, "lathe_feature_ids");
            if aspect != "diameter" || side != Some("id") || lathe_ids.is_empty() {
                continue;
            }
            let Some(spec) = entry.get("spec").and_then(Value::as_object) else {
                continue;
            };
            let spec_type = spec.get("type").and_then(Value::as_str).unwrap_or("");
            let limits = if spec_type == "plus_minus" {
                let lower = spec.get("lower").and_then(Value::as_f64).unwrap_or(0.0);
                let upper = spec.get("upper").and_then(Value::as_f64).unwrap_or(0.0);
                [lower, upper]
            } else if spec_type == "fit" {
                let fit_str = spec.get("fit").and_then(Value::as_str).unwrap_or("");
                if let Some(caps) = fit_regex().captures(fit_str) {
                    let letter = caps.get(1).unwrap().as_str();
                    let grade: i64 = caps.get(2).unwrap().as_str().parse().unwrap_or(0);
                    let nominal = entry.get("nominal_mm").and_then(Value::as_f64);
                    let band = match nominal {
                        Some(n) if n != 0.0 => it_tolerance_mm(grade, Some(n)),
                        _ => None,
                    };
                    if letter == "H" {
                        if let Some(b) = band {
                            [0.0, b]
                        } else {
                            [0.0, 0.0]
                        }
                    } else {
                        [0.0, 0.0]
                    }
                } else {
                    [0.0, 0.0]
                }
            } else {
                continue;
            };
            for fid in lathe_ids {
                out.insert(fid, limits);
            }
        }
        out
    }

    // py: lathe_cam/feature_tolerances.py::ToleranceState.precision_bores @ f30ad7fc5ca3
    pub fn precision_bores(&self) -> BTreeSet<String> {
        let mut ids = BTreeSet::new();
        for entry in &self.entries {
            if entry_str(entry, "status") == Some("planned")
                && entry_str(entry, "aspect") == Some("diameter")
                && entry_str(entry, "side") == Some("id")
                && entry_bool(entry, "tight")
            {
                for fid in str_list(entry, "lathe_feature_ids") {
                    ids.insert(fid);
                }
            }
        }
        ids
    }

    // ------------------------------------------------------------ operation changes

    // py: lathe_cam/feature_tolerances.py::ToleranceState._serves @ 1ee4d07adf36
    pub fn _serves(task: &JsonMap<String, Value>, ids: &[String]) -> bool {
        let mut own = BTreeSet::new();
        if let Some(fid) = task.get("feature_id").and_then(Value::as_str) {
            own.insert(fid.to_string());
        }
        for fid in str_list(task, "covered_feature_ids") {
            own.insert(fid);
        }
        for fid in str_list(task, "profile_feature_ids") {
            own.insert(fid);
        }
        ids.iter().any(|id| own.contains(id))
    }

    fn alloc_task_key(&mut self) -> usize {
        let k = self.next_task_key;
        self.next_task_key += 1;
        k
    }

    // py: lathe_cam/feature_tolerances.py::ToleranceState.apply @ f36c136f9b54
    pub fn apply<F>(
        &mut self,
        operations: &mut Vec<JsonMap<String, Value>>,
        features: &[JsonMap<String, Value>],
        mut recompute: F,
    ) where
        F: FnMut(&mut JsonMap<String, Value>, f64) -> ScResult<()>,
    {
        let mut by_id: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
        for f in features {
            if let Some(fid) = f.get("feature_id").and_then(Value::as_str) {
                by_id.insert(fid.to_string(), f.clone());
            }
        }
        self.task_keys = (0..operations.len())
            .map(|_| self.alloc_task_key())
            .collect();

        let planned_indices: Vec<usize> = (0..self.items.len())
            .filter(|&i| entry_str(&self.entries[i], "status") == Some("planned"))
            .collect();

        // 1. Bore method from the hole plan (reaming or boring).
        for &idx in &planned_indices {
            let side = entry_str(&self.entries[idx], "side");
            let aspect = self.items[idx]
                .get("aspect")
                .and_then(Value::as_str)
                .unwrap_or("");
            let spec_type = self.items[idx]
                .get("spec")
                .and_then(Value::as_object)
                .and_then(|s| s.get("type"))
                .and_then(Value::as_str)
                .unwrap_or("");
            if side != Some("id") || aspect != "diameter" || spec_type == "general" {
                continue;
            }
            let lathe_ids = str_list(&self.entries[idx], "lathe_feature_ids");
            let has_ream = operations.iter().any(|t| {
                t.get("operation_kind").and_then(Value::as_str) == Some("ream")
                    && Self::_serves(t, &lathe_ids)
            });
            if has_ream {
                self.entries[idx].insert("method".to_string(), Value::String("ream".to_string()));
                self.entries[idx].insert("passes".to_string(), Value::from(1));
                if entry_bool(&self.entries[idx], "measured") {
                    Self::_not_achievable(&mut self.entries[idx], "reamer_holds_h7_only");
                }
                self.entries[idx].insert("reamed".to_string(), Value::Bool(true));
                self.entries[idx].insert("ra_target_um".to_string(), Value::Null);
            }
        }

        // 2. Semi-finish passes and measurement stops for tight diameters.
        let mut inserted: Vec<(usize, usize, JsonMap<String, Value>)> = Vec::new();
        for &idx in &planned_indices {
            let aspect = self.items[idx]
                .get("aspect")
                .and_then(Value::as_str)
                .unwrap_or("");
            if entry_str(&self.entries[idx], "status") != Some("planned")
                || !entry_bool(&self.entries[idx], "tight")
                || entry_bool(&self.entries[idx], "reamed")
                || aspect != "diameter"
                || entry_str(&self.entries[idx], "method") == Some("groove_plunge")
            {
                continue;
            }
            let lathe_ids = str_list(&self.entries[idx], "lathe_feature_ids");
            let finish_positions: Vec<usize> = operations
                .iter()
                .enumerate()
                .filter(|(_, t)| {
                    Self::_finish_task(t, &by_id, true) && Self::_serves(t, &lathe_ids)
                })
                .map(|(pos, _)| pos)
                .collect();
            if finish_positions.is_empty() {
                push_reason(&mut self.entries[idx], "no_separate_finish_pass");
                self.entries[idx].insert("method".to_string(), Value::String("finish".to_string()));
                self.entries[idx].insert("passes".to_string(), Value::from(1));
                continue;
            }
            let is_measured = entry_bool(&self.entries[idx], "measured");
            for pos in finish_positions {
                let task_key = self.task_keys[pos];
                let already_semi = self._meta(task_key).semi_added;
                if already_semi {
                    if is_measured
                        && !operations[pos]
                            .get("measurement_stop_before")
                            .and_then(Value::as_bool)
                            .unwrap_or(false)
                    {
                        operations[pos]
                            .insert("measurement_stop_before".to_string(), Value::Bool(true));
                        self._meta(task_key).stop_owner_idx = Some(idx);
                    }
                    continue;
                }
                let semi = Self::_semi_task(&mut operations[pos], &by_id);
                let Some(semi_task) = semi else {
                    push_reason(&mut self.entries[idx], "no_semi_finish_room");
                    self.entries[idx]
                        .insert("method".to_string(), Value::String("finish".to_string()));
                    self.entries[idx].insert("passes".to_string(), Value::from(1));
                    continue;
                };
                self._meta(task_key).semi_added = true;
                let semi_key = self.alloc_task_key();
                self._meta(semi_key).owner_idx = Some(idx);
                if is_measured {
                    operations[pos]
                        .insert("measurement_stop_before".to_string(), Value::Bool(true));
                    self._meta(task_key).stop_owner_idx = Some(idx);
                }
                inserted.push((task_key, semi_key, semi_task));
            }
        }
        for (target_key, semi_key, semi_task) in inserted {
            if let Some(index) = self.task_keys.iter().position(|&k| k == target_key) {
                operations.insert(index, semi_task);
                self.task_keys.insert(index, semi_key);
                self.ops_changed = true;
            }
        }
        if operations.iter().any(|t| {
            t.get("measurement_stop_before")
                .and_then(Value::as_bool)
                .unwrap_or(false)
        }) {
            self.ops_changed = true;
        }

        // 3. Finish feeds for the target Ra.
        let mut targets: IndexMap<usize, (f64, usize)> = IndexMap::new();
        for &idx in &planned_indices {
            if entry_str(&self.entries[idx], "status") != Some("planned") {
                continue;
            }
            let Some(ra_target) = self.entries[idx]
                .get("ra_target_um")
                .and_then(Value::as_f64)
            else {
                continue;
            };
            let lathe_ids = str_list(&self.entries[idx], "lathe_feature_ids");
            let task_positions: Vec<usize> = operations
                .iter()
                .enumerate()
                .filter(|(_, t)| {
                    Self::_finish_task(t, &by_id, false) && Self::_serves(t, &lathe_ids)
                })
                .map(|(pos, _)| pos)
                .collect();
            if task_positions.is_empty() {
                push_reason(&mut self.entries[idx], "no_finish_operation_for_ra");
                continue;
            }
            for pos in task_positions {
                let task_key = self.task_keys[pos];
                let replace = match targets.get(&task_key) {
                    None => true,
                    Some((cur_ra, _)) => ra_target < *cur_ra,
                };
                if replace {
                    targets.insert(task_key, (ra_target, idx));
                }
            }
        }
        for (task_key, (ra, owner_idx)) in targets {
            if ra >= self.request_ra - 1e-12 {
                continue;
            }
            let Some(pos) = self.task_keys.iter().position(|&k| k == task_key) else {
                continue;
            };
            let old_cutting = operations[pos]
                .get("cutting")
                .cloned()
                .unwrap_or(Value::Null);
            let old_feed = old_cutting
                .as_object()
                .and_then(|c| c.get("feed"))
                .and_then(Value::as_f64);
            if recompute(&mut operations[pos], ra).is_err() {
                operations[pos].insert("cutting".to_string(), old_cutting);
                for other_idx in 0..self.entries.len() {
                    if entry_str(&self.entries[other_idx], "status") == Some("planned") {
                        if let Some(other_ra) = self.entries[other_idx]
                            .get("ra_target_um")
                            .and_then(Value::as_f64)
                        {
                            let other_ids = str_list(&self.entries[other_idx], "lathe_feature_ids");
                            if Self::_serves(&operations[pos], &other_ids) && other_ra <= ra + 1e-12
                            {
                                Self::_not_achievable(
                                    &mut self.entries[other_idx],
                                    "finish_feed_below_tool_range",
                                );
                            }
                        }
                    }
                }
                continue;
            }
            let meta = self._meta(task_key);
            meta.feed_owner_idx = Some(owner_idx);
            meta.feed_before = old_feed;
            self.ops_changed = true;
        }
        for &idx in &planned_indices {
            if entry_str(&self.entries[idx], "status") != Some("planned")
                || self.entries[idx]
                    .get("ra_target_um")
                    .and_then(Value::as_f64)
                    .is_none()
            {
                continue;
            }
            let lathe_ids = str_list(&self.entries[idx], "lathe_feature_ids");
            let feeds: Vec<f64> = operations
                .iter()
                .filter(|t| Self::_finish_task(t, &by_id, false) && Self::_serves(t, &lathe_ids))
                .filter_map(|t| {
                    t.get("cutting")
                        .and_then(Value::as_object)
                        .and_then(|c| c.get("feed"))
                        .and_then(Value::as_f64)
                })
                .collect();
            if !feeds.is_empty() {
                let min_feed = feeds.into_iter().fold(f64::INFINITY, f64::min);
                self.entries[idx].insert(
                    "finish_feed_mm_rev".to_string(),
                    _round(Some(min_feed), 6)
                        .map(Value::from)
                        .unwrap_or(Value::Null),
                );
            }
        }

        // 4. Threads keep single-point threading (or tapping) with the class.
        for &idx in &planned_indices {
            let spec = self.items[idx]
                .get("spec")
                .and_then(Value::as_object)
                .cloned()
                .unwrap_or_default();
            if entry_str(&self.entries[idx], "status") != Some("planned")
                || spec.get("type").and_then(Value::as_str) != Some("thread_class")
            {
                continue;
            }
            let lathe_ids = str_list(&self.entries[idx], "lathe_feature_ids");
            let lathe_set: BTreeSet<String> = lathe_ids.iter().cloned().collect();
            let thread_positions: Vec<usize> = operations
                .iter()
                .enumerate()
                .filter(|(_, t)| {
                    let strat = t.get("strategy").and_then(Value::as_str).unwrap_or("");
                    if !matches!(strat, "g76" | "tapping") {
                        return false;
                    }
                    let fid_match = t
                        .get("feature_id")
                        .and_then(Value::as_str)
                        .is_some_and(|f| lathe_set.contains(f));
                    let cov_match = str_list(t, "covered_feature_ids")
                        .iter()
                        .any(|f| lathe_set.contains(f));
                    fid_match || cov_match
                })
                .map(|(pos, _)| pos)
                .collect();
            if thread_positions.is_empty() {
                self.entries[idx]
                    .insert("status".to_string(), Value::String("unmatched".to_string()));
                self.entries[idx].insert("method".to_string(), Value::Null);
                push_reason(&mut self.entries[idx], "thread_not_confirmed");
                continue;
            }
            let cls = spec
                .get("class")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            let mut any_tapping = false;
            for pos in thread_positions {
                let task_key = self.task_keys[pos];
                self._meta(task_key).thread_class = Some(cls.clone());
                let requested_class = operations[pos]
                    .get("thread")
                    .and_then(Value::as_object)
                    .and_then(|th| th.get("spec"))
                    .and_then(Value::as_object)
                    .and_then(|sp| sp.get("class"))
                    .and_then(Value::as_str);
                if let Some(req_cls) = requested_class {
                    if !req_cls.is_empty() && req_cls != cls {
                        push_reason(
                            &mut self.entries[idx],
                            "thread_class_differs_from_threads_request",
                        );
                    }
                }
                if operations[pos].get("strategy").and_then(Value::as_str) == Some("tapping") {
                    any_tapping = true;
                }
            }
            self.entries[idx].insert(
                "method".to_string(),
                Value::String(
                    if any_tapping {
                        "tapping"
                    } else {
                        "single_point_thread"
                    }
                    .to_string(),
                ),
            );
        }

        for idx in 0..self.items.len() {
            let insp = inspection(&self.items[idx], &self.entries[idx]);
            self.entries[idx].insert(
                "inspection".to_string(),
                insp.map(Value::Object).unwrap_or(Value::Null),
            );
        }
        self.planned_ops = Some(operations.clone());
    }

    // py: lathe_cam/feature_tolerances.py::ToleranceState._finish_task @ 77bdf43c73ea
    pub fn _finish_task(
        task: &JsonMap<String, Value>,
        _by_id: &IndexMap<String, JsonMap<String, Value>>,
        semi_ok: bool,
    ) -> bool {
        if task
            .get("semi_finish")
            .and_then(Value::as_bool)
            .unwrap_or(false)
            && !semi_ok
        {
            return false;
        }
        let kind = task.get("operation_kind").and_then(Value::as_str);
        let strategy = task.get("strategy").and_then(Value::as_str);
        if strategy == Some("profile")
            && kind == Some("od_finish")
            && task
                .get("finish_only")
                .and_then(Value::as_bool)
                .unwrap_or(false)
        {
            return true;
        }
        matches!(strategy, Some("boring") | Some("profile"))
            && kind == Some("id_finish")
            && task.get("tool_code").and_then(Value::as_i64) == Some(104)
    }

    // py: lathe_cam/feature_tolerances.py::ToleranceState._semi_task @ eb15a48f04bf
    pub fn _semi_task(
        task: &mut JsonMap<String, Value>,
        by_id: &IndexMap<String, JsonMap<String, Value>>,
    ) -> Option<JsonMap<String, Value>> {
        let cutting = task
            .get("cutting")
            .and_then(Value::as_object)
            .cloned()
            .unwrap_or_default();
        if task.get("operation_kind").and_then(Value::as_str) == Some("od_finish") {
            if task.get("cutting_role").and_then(Value::as_str) == Some("part_off") {
                return None;
            }
            let ids = {
                let pfids = str_list(task, "profile_feature_ids");
                if !pfids.is_empty() {
                    pfids
                } else {
                    task.get("feature_id")
                        .and_then(Value::as_str)
                        .map(|s| vec![s.to_string()])
                        .unwrap_or_default()
                }
            };
            if ids.iter().any(|fid| {
                by_id
                    .get(fid)
                    .and_then(|f| f.get("profile_kind"))
                    .and_then(Value::as_str)
                    == Some("arc")
            }) {
                return None;
            }
            let incoming = cutting
                .get("finish_stock_allowance_mm")
                .and_then(Value::as_f64)?;
            if incoming - FINISH_PASS_MM < 0.05 {
                return None;
            }
            let mut semi = task.clone();
            semi.shift_remove("transition");
            semi.shift_remove("measurement_stop_before");
            semi.insert("semi_finish".to_string(), Value::Bool(true));
            let mut semi_cutting = semi
                .get("cutting")
                .and_then(Value::as_object)
                .cloned()
                .unwrap_or_default();
            semi_cutting.insert(
                "finish_allowance_mm".to_string(),
                Value::from(FINISH_PASS_MM),
            );
            semi.insert("cutting".to_string(), Value::Object(semi_cutting));

            let mut new_cutting = cutting;
            new_cutting.insert(
                "finish_stock_allowance_mm".to_string(),
                Value::from(FINISH_PASS_MM),
            );
            task.insert("cutting".to_string(), Value::Object(new_cutting));
            return Some(semi);
        }
        if task.get("strategy").and_then(Value::as_str) != Some("boring") {
            return None;
        }
        let fid = task.get("feature_id").and_then(Value::as_str).unwrap_or("");
        let empty = JsonMap::new();
        let feature = by_id.get(fid).unwrap_or(&empty);
        let pts = points_zr(feature);
        let target = task
            .get("bore_radius_mm")
            .and_then(Value::as_f64)
            .filter(|&v| v != 0.0)
            .or_else(|| {
                if pts.is_empty() {
                    None
                } else {
                    Some(pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min))
                }
            })?;
        let start = task.get("start_radius_mm").and_then(Value::as_f64)?;
        if target - start < FINISH_PASS_MM + 0.05 {
            return None;
        }
        let mut semi = task.clone();
        semi.shift_remove("transition");
        semi.shift_remove("measurement_stop_before");
        semi.insert("semi_finish".to_string(), Value::Bool(true));
        let mut semi_cutting = semi
            .get("cutting")
            .and_then(Value::as_object)
            .cloned()
            .unwrap_or_default();
        semi_cutting.insert(
            "finish_allowance_mm".to_string(),
            Value::from(FINISH_PASS_MM),
        );
        semi.insert("cutting".to_string(), Value::Object(semi_cutting));
        task.insert(
            "start_radius_mm".to_string(),
            Value::from(target - FINISH_PASS_MM),
        );
        Some(semi)
    }

    // ------------------------------------------------------------ result

    // py: lathe_cam/feature_tolerances.py::ToleranceState.annotate_operations @ 2a27fa702f08
    pub fn annotate_operations(
        &mut self,
        result_operations: &mut [JsonMap<String, Value>],
        planned_operations: &[JsonMap<String, Value>],
    ) {
        self.op_ids.clear();
        self.planned_ops = Some(planned_operations.to_vec());
        let pair_count = result_operations.len().min(planned_operations.len());

        // Ensure task_keys covers planned_operations.
        if self.task_keys.len() < pair_count {
            while self.task_keys.len() < pair_count {
                let k = self.alloc_task_key();
                self.task_keys.push(k);
            }
        }

        let mut serving: Vec<BTreeSet<String>> = Vec::with_capacity(self.entries.len());
        for entry in &mut self.entries {
            entry.insert("operation_ids".to_string(), Value::Array(Vec::new()));
            let lathe_ids = str_list(entry, "lathe_feature_ids");
            let mut covering: Vec<String> = Vec::new();
            let mut final_ops: Vec<String> = Vec::new();
            for i in 0..pair_count {
                let op = &result_operations[i];
                let task = &planned_operations[i];
                let Some(oid) = op.get("op_id").and_then(Value::as_str) else {
                    continue;
                };
                if !lathe_ids.is_empty() && Self::_serves(task, &lathe_ids) {
                    covering.push(oid.to_string());
                    let is_final_kind = op
                        .get("kind")
                        .and_then(Value::as_str)
                        .is_some_and(|k| FINAL_KINDS.contains(&k));
                    let is_semi = task
                        .get("semi_finish")
                        .and_then(Value::as_bool)
                        .unwrap_or(false);
                    let is_finish_only = task
                        .get("finish_only")
                        .and_then(Value::as_bool)
                        .unwrap_or(false);
                    if is_final_kind || is_semi || is_finish_only {
                        final_ops.push(oid.to_string());
                    }
                }
            }
            let chosen: BTreeSet<String> = if !final_ops.is_empty() {
                final_ops.into_iter().collect()
            } else {
                covering.into_iter().last().into_iter().collect()
            };
            serving.push(chosen);
        }

        for i in 0..pair_count {
            let task = &planned_operations[i];
            let task_key = self.task_keys[i];
            let meta = self.meta.get(&task_key).cloned().unwrap_or_default();
            let mut seen_ids = IndexSet::new();
            if let Some(fid) = task.get("feature_id").and_then(Value::as_str) {
                if !fid.is_empty() {
                    seen_ids.insert(fid.to_string());
                }
            }
            for fid in str_list(task, "covered_feature_ids") {
                if !fid.is_empty() {
                    seen_ids.insert(fid);
                }
            }
            for fid in str_list(task, "profile_feature_ids") {
                if !fid.is_empty() {
                    seen_ids.insert(fid);
                }
            }
            let op_id = result_operations[i]
                .get("op_id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            result_operations[i].insert(
                "feature_ids".to_string(),
                Value::Array(seen_ids.into_iter().map(Value::String).collect()),
            );

            let mut served: Vec<Value> = Vec::new();
            for idx in 0..self.items.len() {
                let status = entry_str(&self.entries[idx], "status")
                    .unwrap_or("")
                    .to_string();
                if !matches!(status.as_str(), "planned" | "not_achievable")
                    || !serving[idx].contains(&op_id)
                {
                    continue;
                }
                if status == "planned" {
                    if let Some(Value::Array(ref mut arr)) =
                        self.entries[idx].get_mut("operation_ids")
                    {
                        arr.push(Value::String(op_id.clone()));
                    }
                }
                let mut item_served = JsonMap::new();
                item_served.insert(
                    "feature_id".to_string(),
                    self.items[idx]
                        .get("feature_id")
                        .cloned()
                        .unwrap_or(Value::Null),
                );
                item_served.insert(
                    "aspect".to_string(),
                    self.items[idx]
                        .get("aspect")
                        .cloned()
                        .unwrap_or(Value::Null),
                );
                item_served.insert(
                    "spec_type".to_string(),
                    self.items[idx]
                        .get("spec")
                        .and_then(Value::as_object)
                        .and_then(|s| s.get("type"))
                        .cloned()
                        .unwrap_or(Value::Null),
                );
                item_served.insert("status".to_string(), Value::String(status.to_string()));
                item_served.insert(
                    "method".to_string(),
                    self.entries[idx]
                        .get("method")
                        .cloned()
                        .unwrap_or(Value::Null),
                );
                served.push(Value::Object(item_served));
            }
            result_operations[i].insert("tolerances".to_string(), Value::Array(served));
            if task
                .get("semi_finish")
                .and_then(Value::as_bool)
                .unwrap_or(false)
            {
                result_operations[i].insert(
                    "tolerance_pass".to_string(),
                    Value::String("semi_finish".to_string()),
                );
            } else if meta.semi_added {
                result_operations[i].insert(
                    "tolerance_pass".to_string(),
                    Value::String("finish".to_string()),
                );
            }
            if task
                .get("measurement_stop_before")
                .and_then(Value::as_bool)
                .unwrap_or(false)
            {
                result_operations[i]
                    .insert("measurement_stop_before".to_string(), Value::Bool(true));
            }
            if let Some(ref tc) = meta.thread_class {
                let thread = task.get("thread").and_then(Value::as_object);
                let mut th_obj = JsonMap::new();
                th_obj.insert(
                    "designation".to_string(),
                    thread
                        .and_then(|t| t.get("spec"))
                        .and_then(Value::as_object)
                        .and_then(|s| s.get("designation"))
                        .cloned()
                        .unwrap_or(Value::Null),
                );
                th_obj.insert(
                    "side".to_string(),
                    thread
                        .and_then(|t| t.get("side"))
                        .cloned()
                        .unwrap_or(Value::Null),
                );
                th_obj.insert("class".to_string(), Value::String(tc.clone()));
                result_operations[i].insert("thread".to_string(), Value::Object(th_obj));
            }
            self.op_ids.insert(task_key, op_id);
        }
    }

    // py: lathe_cam/feature_tolerances.py::ToleranceState.finalize @ c38ec5f00e87
    pub fn finalize(&mut self, result: &mut JsonMap<String, Value>) {
        let mut ops_by_id: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
        if let Some(ops) = result.get("operations").and_then(Value::as_array) {
            for op in ops {
                if let Some(obj) = op.as_object() {
                    if let Some(oid) = obj.get("op_id").and_then(Value::as_str) {
                        ops_by_id.insert(oid.to_string(), obj.clone());
                    }
                }
            }
        }
        let planned = self.planned_ops.clone().unwrap_or_default();
        for (i, task) in planned.iter().enumerate() {
            let Some(&task_key) = self.task_keys.get(i) else {
                continue;
            };
            let Some(oid) = self.op_ids.get(&task_key).cloned() else {
                continue;
            };
            let Some(op) = ops_by_id.get(&oid) else {
                continue;
            };
            let Some(cycle_time_s) = op.get("cycle_time_s").and_then(Value::as_f64) else {
                continue;
            };
            let meta = self.meta.get(&task_key).cloned().unwrap_or_default();
            if task
                .get("semi_finish")
                .and_then(Value::as_bool)
                .unwrap_or(false)
            {
                if let Some(owner_idx) = meta.owner_idx {
                    let cur = self.entries[owner_idx]
                        .get("cycle_time_s_added")
                        .and_then(Value::as_f64)
                        .unwrap_or(0.0);
                    self.entries[owner_idx].insert(
                        "cycle_time_s_added".to_string(),
                        Value::from(cur + cycle_time_s),
                    );
                }
            }
            if task
                .get("measurement_stop_before")
                .and_then(Value::as_bool)
                .unwrap_or(false)
            {
                if let Some(stop_idx) = meta.stop_owner_idx {
                    let cur = self.entries[stop_idx]
                        .get("cycle_time_s_added")
                        .and_then(Value::as_f64)
                        .unwrap_or(0.0);
                    self.entries[stop_idx].insert(
                        "cycle_time_s_added".to_string(),
                        Value::from(cur + MEASUREMENT_STOP_S),
                    );
                }
            }
            let feed = task
                .get("cutting")
                .and_then(Value::as_object)
                .and_then(|c| c.get("feed"))
                .and_then(Value::as_f64);
            if let (Some(owner_idx), Some(before), Some(feed_val), Some(&cut_s)) = (
                meta.feed_owner_idx,
                meta.feed_before,
                feed,
                self.cutting_s.get(&oid),
            ) {
                if before > 0.0 && feed_val > 0.0 && before > feed_val {
                    let cur = self.entries[owner_idx]
                        .get("cycle_time_s_added")
                        .and_then(Value::as_f64)
                        .unwrap_or(0.0);
                    self.entries[owner_idx].insert(
                        "cycle_time_s_added".to_string(),
                        Value::from(cur + cut_s * (1.0 - feed_val / before)),
                    );
                }
            }
        }

        for idx in 0..self.items.len() {
            let insp = inspection(&self.items[idx], &self.entries[idx]);
            self.entries[idx].insert(
                "inspection".to_string(),
                insp.map(Value::Object).unwrap_or(Value::Null),
            );
        }

        let mut plan: Vec<Value> = Vec::with_capacity(self.entries.len());
        for entry in &self.entries {
            let mut row = JsonMap::new();
            for key in [
                "feature_id",
                "question_id",
                "aspect",
                "spec",
                "lathe_feature_ids",
                "match",
                "nominal_mm",
                "band_mm",
                "it_grade",
                "method",
                "passes",
                "operation_ids",
                "ra_target_um",
                "finish_feed_mm_rev",
                "inspection",
                "status",
                "reasons",
            ] {
                row.insert(
                    key.to_string(),
                    entry.get(key).cloned().unwrap_or(Value::Null),
                );
            }
            let added = entry
                .get("cycle_time_s_added")
                .and_then(Value::as_f64)
                .unwrap_or(0.0);
            row.insert(
                "cycle_time_s_added".to_string(),
                Value::from(py_round(added, 3)),
            );
            if let Some(rt) = entry.get("route_to") {
                if rt.as_array().is_some_and(|a| !a.is_empty()) {
                    row.insert("route_to".to_string(), rt.clone());
                }
            }
            plan.push(Value::Object(row));
        }
        result.insert("tolerance_plan".to_string(), Value::Array(plan));

        let because = |entry: &JsonMap<String, Value>| -> String {
            let texts: Vec<&str> = str_list(entry, "reasons")
                .iter()
                .filter_map(|r| reason_text_lookup(r))
                .collect();
            if texts.is_empty() {
                String::new()
            } else {
                format!(" {}", texts.join(" "))
            }
        };

        let warnings = result
            .entry("warnings".to_string())
            .or_insert_with(|| Value::Array(Vec::new()));
        if let Value::Array(ref mut warn_arr) = warnings {
            for (item, entry) in self.items.iter().zip(self.entries.iter()) {
                let fid = item.get("feature_id").and_then(Value::as_str).unwrap_or("");
                let aspect = item.get("aspect").and_then(Value::as_str).unwrap_or("");
                let status = entry_str(entry, "status").unwrap_or("");
                if status == "not_achievable" {
                    let msg = format!(
                        "The lathe cannot hold the {} tolerance of feature {fid}.{} D2O decides.",
                        aspect.replace('_', " "),
                        because(entry)
                    );
                    let fids = vec![Value::String(fid.to_string())];
                    warn_arr.push(Value::Object(result_issue(
                        "tolerance_not_achievable",
                        "warning",
                        &msg,
                        &fids,
                        None,
                        None,
                        None,
                    )));
                } else if status == "unmatched" {
                    let msg = format!(
                        "The tolerance of feature {fid} has no matching lathe feature.{}",
                        because(entry)
                    );
                    let fids = vec![Value::String(fid.to_string())];
                    warn_arr.push(Value::Object(result_issue(
                        "tolerance_feature_unmatched",
                        "warning",
                        &msg,
                        &fids,
                        None,
                        None,
                        None,
                    )));
                }
                if entry_has_reason(entry, "runout_across_setups") {
                    let mut fids = vec![Value::String(fid.to_string())];
                    if let Some(spec) = item.get("spec").and_then(Value::as_object) {
                        for name in str_list(spec, "datums") {
                            if let Some(datum) = self.datums.get(&name) {
                                if let Some(dfid) = datum.get("feature_id").and_then(Value::as_str)
                                {
                                    if !dfid.is_empty() {
                                        fids.push(Value::String(dfid.to_string()));
                                    }
                                }
                            }
                        }
                    }
                    let msg = format!(
                        "Feature {fid} and its datum are not made in one setup. Runout across setups depends on re-chucking."
                    );
                    warn_arr.push(Value::Object(result_issue(
                        "runout_across_setups",
                        "warning",
                        &msg,
                        &fids,
                        None,
                        None,
                        None,
                    )));
                }
            }
        }
    }
}

// py: lathe_cam/feature_tolerances.py::_length_nominal @ 3a3d2fd8305d
pub fn _length_nominal(feature: &JsonMap<String, Value>, _aspect: &str) -> Option<f64> {
    let pts = points_zr(feature);
    if pts.is_empty() {
        return None;
    }
    let z_max = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
    let z_min = pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let span = (z_max - z_min).abs();
    if span == 0.0 {
        None
    } else {
        Some(span)
    }
}

// py: lathe_cam/feature_tolerances.py::_round @ c8e95a0f09b9
pub fn _round(value: Option<f64>, digits: i32) -> Option<f64> {
    match value {
        None => None,
        Some(v) => Some(py_round(v, digits)),
    }
}

// py: lathe_cam/feature_tolerances.py::inspection @ 7f810a714cb2
pub fn inspection(
    item: &JsonMap<String, Value>,
    entry: &JsonMap<String, Value>,
) -> Option<JsonMap<String, Value>> {
    let status = entry_str(entry, "status").unwrap_or("");
    if !matches!(status, "planned" | "not_achievable") {
        return None;
    }
    let spec = item.get("spec").and_then(Value::as_object)?;
    let spec_type = spec.get("type").and_then(Value::as_str).unwrap_or("");
    let aspect = item.get("aspect").and_then(Value::as_str).unwrap_or("");
    let side = entry_str(entry, "side");
    let measured = entry_bool(entry, "measured");
    let tight = entry_bool(entry, "tight");

    let first_piece = measured || tight || matches!(spec_type, "thread_class" | "geometric");
    let in_process = measured && status == "planned";

    let gauge: String = if spec_type == "general" {
        "vernier caliper".to_string()
    } else if aspect == "diameter" {
        if side == Some("id") {
            let fit_str = spec.get("fit").and_then(Value::as_str).unwrap_or("");
            if spec_type == "fit"
                && fit_str.to_ascii_uppercase().starts_with('H')
                && fit_str.get(1..) == Some("7")
            {
                "H7 plug gauge (GO/NO-GO)".to_string()
            } else if spec_type == "fit" && fit_str.starts_with('H') {
                format!("{fit_str} plug gauge (GO/NO-GO)")
            } else if measured {
                "bore gauge (0.001 mm)".to_string()
            } else {
                "bore gauge".to_string()
            }
        } else if measured {
            "outside micrometer (0.001 mm)".to_string()
        } else if tight {
            "outside micrometer".to_string()
        } else {
            "vernier caliper".to_string()
        }
    } else if spec_type == "thread_class" {
        let cls = spec.get("class").and_then(Value::as_str).unwrap_or("");
        let is_internal = cls.chars().nth(1).is_some_and(|c| c.is_ascii_uppercase());
        if is_internal {
            format!("{cls} thread plug gauge (GO/NO-GO)")
        } else {
            format!("{cls} thread ring gauge (GO/NO-GO)")
        }
    } else if spec_type == "ra" {
        "surface roughness tester".to_string()
    } else if _DATUM_ASPECTS.contains(&aspect) {
        "dial indicator (0.001 mm), part held on the datum".to_string()
    } else if spec_type == "geometric" {
        "dial indicator (0.001 mm) on a surface plate".to_string()
    } else if spec_type == "angle" {
        "bevel protractor".to_string()
    } else if tight {
        "outside micrometer or height gauge".to_string()
    } else {
        "vernier caliper".to_string()
    };

    let mut out = JsonMap::new();
    out.insert(
        "kind".to_string(),
        Value::String(if spec_type == "thread_class" {
            "thread".to_string()
        } else {
            aspect.to_string()
        }),
    );
    out.insert("gauge".to_string(), Value::String(gauge));
    out.insert("first_piece".to_string(), Value::Bool(first_piece));
    out.insert("in_process".to_string(), Value::Bool(in_process));
    Some(out)
}
