//! 1:1 Rust port of `backend/app/services/milling_job_tooling.py` (956 lines, 39 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//! The store is the `load_store` dict (Python reads it from the database). Ids are their `str()`.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;
use regex::Regex;
use std::collections::{HashMap, HashSet};
use std::sync::LazyLock;

pub const ER_HOLDER: &str = "ER collet chuck";
pub const DRILL_CHUCK: &str = "Drill chuck";
pub const FLAT_END_MILLS: [&str; 1] = ["end_mill"];
pub const DRILLS: [&str; 1] = ["drill_bit"];
pub const CHAMFER_MILLS: [&str; 3] = ["chamfer_mill", "countersink", "spot_drill"];
pub const CORNER_ROUNDING_MILLS: [&str; 1] = ["corner_rounding_mill"];
pub const TAPS: [&str; 1] = ["tap"];
pub const THREAD_MILLS: [&str; 1] = ["thread_mill"];
pub const BALL_END_MILLS: [&str; 2] = ["end_mill", "ball_end_mill"];
pub const BULL_END_MILLS: [&str; 2] = ["end_mill", "corner_radius_end_mill"];
pub const NOT_HOLE_DRILLS: [&str; 3] = ["centre", "center", "spot"];
pub const OWNED_STATUSES: [&str; 2] = ["available", "in_use"];
pub const INSERT_CATEGORIES: [&str; 3] = ["indexable_end_mill", "face_mill", "high_feed_mill"];
pub const INSERT_KINDS: [&str; 3] = ["indexable_end_mill", "face_mill", "high_feed_mill"];
pub const JOB_BUILD_KINDS: [&str; 10] =
    ["flat_endmill", "ball_endmill", "bull_nose", "drill", "chamfer", "tap", "thread_mill", "indexable_end_mill", "face_mill", "high_feed_mill"];
pub const SHELL_ARBOR: &str = "Shell mill arbor";
pub const SIDE_LOCK: &str = "Side lock";
pub const SEAT_DEPTH_MM: [(&str, f64); 4] = [("AP11", 10.0), ("AP16", 15.0), ("SE12", 6.0), ("LN03", 1.0)];
pub const ASSUMED_SHANK_REACH_RATIO: f64 = 3.0;
pub const ASSUMED_SHELL_HEIGHT_MM: f64 = 40.0;
pub const DIN_338_JOBBER: [(f64, i64); 23] = [
    (1.06, 34), (1.18, 36), (1.32, 38), (1.5, 40), (1.7, 43), (1.9, 46), (2.12, 49), (2.36, 53),
    (2.65, 57), (3.0, 61), (3.35, 65), (3.75, 70), (4.25, 75), (4.75, 80), (5.3, 86), (6.0, 93),
    (6.7, 101), (7.5, 109), (8.5, 117), (9.5, 125), (10.6, 133), (11.8, 142), (13.2, 151),
];
pub const ASSUMED_GRIP_MM: [(&str, f64); 4] =
    [(ER_HOLDER, 30.0), (DRILL_CHUCK, 27.0), ("Side lock", 50.0), ("Shell mill arbor", 50.0)];
const _ITEM_FROM_ASSEMBLY: [(&str, &str); 3] = [
    ("shank_diameter_mm", "shank_diameter_mm"),
    ("overall_length_mm", "overall_length_mm"),
    ("length_of_cut_mm", "flute_length_mm"),
];
const _PLANNED_VALUES: [&str; 9] = [
    "tool_type", "diameter_mm", "flutes", "shank_diameter_mm", "length_of_cut_mm", "overall_length_mm",
    "stickout_mm", "reach_mm", "point_angle_deg",
];
pub const ER_NUT_DIAMETER_MM: [(&str, f64); 6] =
    [("ER11", 19.0), ("ER16", 28.0), ("ER20", 34.0), ("ER25", 42.0), ("ER32", 50.0), ("ER40", 63.0)];
pub const DRILL_CHUCK_DIAMETER_MM: f64 = 50.0;
pub const SIDE_LOCK_FACTOR: f64 = 2.25;
pub const SHELL_ARBOR_FACTOR: f64 = 2.2;

static ER_RE: LazyLock<Regex> = LazyLock::new(|| Regex::new(r"(?i)\bER\s?(\d{2})\b").unwrap());
static CHUCK_RE: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"(\d+(?:\.\d+)?)\s*[–-]\s*(\d+(?:\.\d+)?)\s*mm").unwrap());
static _INSERT_CODE: LazyLock<Regex> = LazyLock::new(|| Regex::new(r"^([A-Z]+)\s*([0-9]+)").unwrap());
static BAP_RE: LazyLock<Regex> = LazyLock::new(|| Regex::new(r"BAP\d+R-\d+-(\d+)-").unwrap());
static SH_RE: LazyLock<Regex> = LazyLock::new(|| Regex::new(r"\bSH(\d+)").unwrap());
static HOLDER_RE: LazyLock<Regex> = LazyLock::new(|| Regex::new(r"\b(SLA|FMB)\s?(\d+(?:\.\d+)?)").unwrap());

/// `d[key]` (KeyError when missing).
fn req<'a>(d: &'a Value, key: &str) -> ScResult<&'a Value> {
    as_dict(d).and_then(|m| m.get(key)).ok_or_else(|| ScError::key_error(py_repr(&Value::from(key))))
}

/// `str(value or "")`
fn text_or_empty(value: &Value) -> String {
    if truthy(value) {
        py_str(value)
    } else {
        String::new()
    }
}

/// `value in (a, b, ...)` for a string value.
fn is_one_of(value: &Value, names: &[&str]) -> bool {
    matches!(value, Value::String(s) if names.contains(&s.as_str()))
}

/// `{**a, **b}` of two dicts.
fn merged(a: &Value, b: &Value) -> Value {
    let mut out = as_dict(a).cloned().unwrap_or_default();
    for (key, value) in as_dict(b).into_iter().flatten() {
        out.insert(key.clone(), value.clone());
    }
    Value::Object(out)
}

fn opt_num(x: Option<f64>) -> Value {
    x.map(num_f).unwrap_or(Value::Null)
}

/// `str(id)[:8].upper()`
fn short_upper(id: &str) -> String {
    id.chars().take(8).collect::<String>().to_uppercase()
}

fn py_g(x: f64) -> String {
    sc_py::py_format("g", x).unwrap_or_else(|_| py_float_repr(x))
}

// py: backend/app/services/milling_job_tooling.py::_number @ 59ffeca82def
pub fn _number(value: &Value) -> Option<f64> {
    match py_float(value) {
        Ok(number) if number > 0.0 => Some(number),
        _ => None,
    }
}

// py: backend/app/services/milling_job_tooling.py::_er_system @ 2804927f0407
pub fn _er_system(name: &str) -> Option<String> {
    ER_RE.captures(name).map(|found| format!("ER{}", &found[1]))
}

// py: backend/app/services/milling_job_tooling.py::holder_er_system @ 1a02314ed509
pub fn holder_er_system(holder: &Value) -> Option<String> {
    let first = or(get(holder, "size"), get(holder, "system"));
    _er_system(&text_or_empty(first)).or_else(|| {
        let name = match as_dict(holder).and_then(|d| d.get("name")) {
            Some(name) => name,
            None => return _er_system(""),
        };
        _er_system(&text_or_empty(name))
    })
}

// py: backend/app/services/milling_job_tooling.py::_chuck_range @ 8130f643ec01
pub fn _chuck_range(holder: &Value) -> Option<(f64, f64)> {
    let low = _number(get(holder, "min_diameter_mm"));
    let high = _number(get(holder, "max_diameter_mm"));
    if let (Some(low), Some(high)) = (low, high) {
        return Some((low, high));
    }
    let name = text_or_empty(get(holder, "name"));
    let found = CHUCK_RE.captures(&name)?;
    Some((found[1].parse::<f64>().ok()?, found[2].parse::<f64>().ok()?))
}

// py: backend/app/services/milling_job_tooling.py::collet_fits @ e96290a0ea0b
pub fn collet_fits(collet: &Value, shank: f64, system: Option<&str>) -> bool {
    let size = _number(get(collet, "size_mm")).unwrap_or(0.0);
    py_eq(get(collet, "category"), &json!("collet"))
        && size - 1.0 - 1e-6 < shank
        && shank <= size + 1e-6
        && match system {
            None => true,
            Some(system) => py_eq(get(collet, "system"), &json!(system)),
        }
}

// py: backend/app/services/milling_job_tooling.py::insert_kind @ df2f0f180fdc
pub fn insert_kind(cutter: &Value) -> Option<String> {
    let category = get(cutter, "category");
    if !is_one_of(category, &INSERT_CATEGORIES) {
        return None;
    }
    let catalogue = text_or_empty(get(cutter, "catalogue_id"));
    let family = catalogue.split(':').next().unwrap_or("").to_string();
    if family == "high_feed_mill" || family == "face_mill" {
        return Some(family);
    }
    if py_eq(category, &json!("face_mill")) && text_or_empty(get(cutter, "name")).to_uppercase().contains("BAP") {
        return Some("indexable_end_mill".into());
    }
    Some(py_str(category))
}

// py: backend/app/services/milling_job_tooling.py::seat_key @ a3c3aea2637e
pub fn seat_key(code: &Value) -> Option<String> {
    let text = text_or_empty(code).to_uppercase();
    let text = text.trim();
    let found = _INSERT_CODE.captures(text)?;
    let (letters, digits) = (&found[1], &found[2]);
    if letters.chars().count() < 2 || digits.chars().count() < 2 {
        return None;
    }
    Some(format!("{}{}", &letters[..2], &digits[..2]))
}

// py: backend/app/services/milling_job_tooling.py::insert_fits @ 57b4d646bc38
pub fn insert_fits(cutter_code: &Value, insert_code: &Value) -> bool {
    let cutter_text = text_or_empty(cutter_code).to_uppercase().trim().to_string();
    let insert_text = text_or_empty(insert_code).to_uppercase().trim().to_string();
    if cutter_text.is_empty() || insert_text.is_empty() {
        return false;
    }
    if cutter_text == insert_text {
        return true;
    }
    let seat = seat_key(&json!(cutter_text));
    seat.is_some() && seat == seat_key(&json!(insert_text))
}

// py: backend/app/services/milling_job_tooling.py::insert_seat @ 591ac1ca1dc3
pub fn insert_seat(cutter: &Value) -> Option<String> {
    let code: Vec<char> = text_or_empty(get(cutter, "insert_iso_code")).to_uppercase().chars().collect();
    if code.len() >= 6 {
        Some(format!("{}{}", code[..2].iter().collect::<String>(), code[4..6].iter().collect::<String>()))
    } else {
        None
    }
}

// py: backend/app/services/milling_job_tooling.py::insert_depth @ fba9a1b4c000
pub fn insert_depth(cutter: &Value) -> Option<f64> {
    _number(get(cutter, "length_of_cut_mm")).or_else(|| _number(get(cutter, "max_depth_mm"))).or_else(|| {
        let seat = insert_seat(cutter).unwrap_or_default();
        SEAT_DEPTH_MM.iter().find(|(key, _)| *key == seat).map(|(_, depth)| *depth)
    })
}

// py: backend/app/services/milling_job_tooling.py::insert_mount @ a9587dd5e4e4
pub fn insert_mount(cutter: &Value) -> Option<(String, f64)> {
    let name = text_or_empty(get(cutter, "name")).to_uppercase();
    let group = |re: &Regex| -> Value {
        re.captures(&name).map(|found| Value::String(found[1].to_string())).unwrap_or(Value::Null)
    };
    let bore = _number(get(cutter, "arbor_bore_mm")).or_else(|| _number(&group(&BAP_RE)));
    if let Some(bore) = bore {
        return Some((SHELL_ARBOR.into(), bore));
    }
    let shank = _number(get(cutter, "shank_diameter_mm")).or_else(|| _number(&group(&SH_RE)));
    shank.map(|shank| (SIDE_LOCK.to_string(), shank))
}

// py: backend/app/services/milling_job_tooling.py::holder_takes @ e86e40d5b993
pub fn holder_takes(holder: &Value, mount: &(String, f64)) -> bool {
    let (kind, size) = (mount.0.as_str(), mount.1);
    let label = if kind == SHELL_ARBOR { format!("FMB{}", py_g(size)) } else { format!("SLA{}", py_g(size)) };
    let mut recorded =
        _number(get(holder, if kind == SHELL_ARBOR { "arbor_bore_mm" } else { "clamping_diameter_mm" }));
    if recorded.is_none() && kind != SHELL_ARBOR {
        let low = _number(get(holder, "range_min_mm"));
        let high = _number(get(holder, "range_max_mm"));
        recorded = match (low, high) {
            (Some(low), Some(high)) if low - 1e-6 <= size && size <= high + 1e-6 => Some(size),
            _ => None,
        };
    }
    text_or_empty(get(holder, "name")).to_uppercase().contains(&label)
        || (py_eq(get(holder, "holder_type"), &json!(kind)) && recorded == Some(size))
}

// py: backend/app/services/milling_job_tooling.py::insert_reach @ c73b48e1d009
pub fn insert_reach(cutter: &Value, holder: &Value) -> ScResult<f64> {
    let mount = insert_mount(cutter);
    let reach = match mount {
        Some((kind, _)) if kind == SHELL_ARBOR => {
            _number(get(holder, "gauge_length_mm")).unwrap_or(0.0)
                + _number(get(cutter, "height_mm")).unwrap_or(ASSUMED_SHELL_HEIGHT_MM)
        }
        _ => ASSUMED_SHANK_REACH_RATIO * py_float(req(cutter, "diameter_mm")?)?,
    };
    let depth = insert_depth(cutter).unwrap_or(0.0);
    Ok(if depth > reach { depth } else { reach })
}

// py: backend/app/services/milling_job_tooling.py::cutter_kind @ e5e054ec3b9d
pub fn cutter_kind(cutter: &Value) -> Option<String> {
    if let Some(kind) = insert_kind(cutter) {
        return Some(kind);
    }
    let words = text_or_empty(get(cutter, "name")).to_lowercase();
    let category = get(cutter, "category");
    let end_type = text_or_empty(get(cutter, "end_type")).to_lowercase();
    if is_one_of(category, &FLAT_END_MILLS) && end_type == "flat" {
        return Some("flat_endmill".into());
    }
    if is_one_of(category, &BALL_END_MILLS) && end_type == "ball" {
        return Some("ball_endmill".into());
    }
    if is_one_of(category, &BULL_END_MILLS) && (end_type == "corner radius" || end_type == "bull_nose") {
        return Some("bull_nose".into());
    }
    if is_one_of(category, &DRILLS) && !NOT_HOLE_DRILLS.iter().any(|word| words.contains(word)) {
        return Some("drill".into());
    }
    if is_one_of(category, &CHAMFER_MILLS) {
        return Some("chamfer".into());
    }
    if is_one_of(category, &CORNER_ROUNDING_MILLS) {
        return Some("corner_round".into());
    }
    if is_one_of(category, &TAPS) {
        return Some("tap".into());
    }
    if is_one_of(category, &THREAD_MILLS) {
        return Some("thread_mill".into());
    }
    None
}

// py: backend/app/services/milling_job_tooling.py::with_tap_values @ 8cea7010b9fa
pub fn with_tap_values(cutter: &Value) -> ScResult<Value> {
    if !is_one_of(get(cutter, "category"), &TAPS) {
        return Ok(cutter.clone());
    }
    let values: Option<Value> = crate::milling_tapping::tap_values(Some(cutter))?;
    let values = match values {
        Some(values) if !values.is_null() => values,
        _ => return Ok(cutter.clone()),
    };
    let mut out = as_dict(cutter).cloned().unwrap_or_default();
    out.insert("diameter_mm".into(), get(&values, "diameter_mm").clone());
    out.insert("length_of_cut_mm".into(), get(&values, "depth_mm").clone());
    out.insert("flutes".into(), or(get(cutter, "flutes"), get(&values, "flutes")).clone());
    out.insert("tap".into(), values.clone());
    Ok(Value::Object(out))
}

/// Normalize thread-mill dimensions and ClearNC contract fields (`teeth`, `pitch_mm`, `neck_dia_mm`, `comp_mode`).
pub fn with_thread_mill_values(cutter: &Value) -> ScResult<Value> {
    if !is_one_of(get(cutter, "category"), &THREAD_MILLS) {
        return Ok(cutter.clone());
    }
    let values = match crate::milling_thread_mill::thread_mill_values(Some(cutter))? {
        Some(v) if !v.is_null() => v,
        _ => return Ok(cutter.clone()),
    };
    let mut out = as_dict(cutter).cloned().unwrap_or_default();
    if _number(get(cutter, "length_of_cut_mm")).is_none() {
        if let Some(cl) = _number(get(&values, "cutting_length_mm")) {
            out.insert("length_of_cut_mm".into(), num_f(cl));
        }
    }
    if !truthy(get(cutter, "flutes")) {
        out.insert("flutes".into(), get(&values, "flutes").clone());
    }
    for key in [
        "cutting_length_mm", "neck_dia_mm", "pitch_mm", "pitch_min_mm", "pitch_max_mm",
        "single_tooth", "teeth", "profile", "min_hole_mm", "comp_mode",
    ] {
        if !get(&values, key).is_null() {
            out.insert(key.into(), get(&values, key).clone());
        }
    }
    out.insert("thread_mill_specs".into(), values);
    Ok(Value::Object(out))
}

// py: backend/app/services/milling_job_tooling.py::shank_mm @ 6651e407d02c
pub fn shank_mm(cutter: &Value) -> Option<f64> {
    if let Some(shank) = _number(get(cutter, "shank_diameter_mm")) {
        return Some(shank);
    }
    let shank = get(cutter, "shank");
    let shank = if truthy(shank) { py_str(shank) } else { "Straight".to_string() };
    if is_one_of(get(cutter, "category"), &DRILLS) && shank == "Straight" {
        return _number(get(cutter, "diameter_mm"));
    }
    None
}

// py: backend/app/services/milling_job_tooling.py::overall_length_mm @ a0af2fc4bb1e
pub fn overall_length_mm(cutter: &Value) -> Option<f64> {
    if let Some(length) = _number(get(cutter, "overall_length_mm")) {
        return Some(length);
    }
    let diameter = _number(get(cutter, "diameter_mm"));
    if let Some(diameter) = diameter {
        if is_one_of(get(cutter, "category"), &DRILLS) && py_eq(get(cutter, "length_class"), &json!("Jobber")) {
            return DIN_338_JOBBER.iter().find(|(largest, _)| diameter <= largest + 1e-6).map(|(_, v)| *v as f64);
        }
    }
    None
}

// py: backend/app/services/milling_job_tooling.py::job_built @ 81714450cf16
pub fn job_built(assembly: &Value) -> bool {
    text_or_empty(get(assembly, "assembly_id")).starts_with("JOB-")
}

/// `statistics.median(values)`
fn median(values: &[f64]) -> f64 {
    let mut data = values.to_vec();
    data.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let n = data.len();
    if n % 2 == 1 {
        data[n / 2]
    } else {
        (data[n / 2 - 1] + data[n / 2]) / 2.0
    }
}

// py: backend/app/services/milling_job_tooling.py::grip_value @ 45b5f51be17e
pub fn grip_value(store: &Value, holder_type: Option<&str>) -> ScResult<(Option<f64>, bool)> {
    let holder_type = holder_type.unwrap_or(ER_HOLDER);
    let mut holders: HashMap<String, &Value> = HashMap::new();
    for item in as_list(req(store, "holders")?) {
        holders.insert(py_str(req(item, "id")?), item);
    }
    let assemblies = req(store, "assemblies")?;
    let source = as_dict(store).and_then(|d| d.get("grip_assemblies")).unwrap_or(assemblies);
    let mut grips = vec![];
    for assembly in as_list(source) {
        if job_built(assembly) {
            continue;
        }
        let holder = holders.get(&py_str(get(assembly, "holder_id")));
        let length = _number(get(assembly, "overall_length_mm"));
        let projection = _number(get(assembly, "stickout_mm"));
        if let (Some(holder), Some(length), Some(projection)) = (holder, length, projection) {
            if truthy(holder) && py_eq(get(holder, "holder_type"), &json!(holder_type)) && length > projection {
                grips.push(length - projection);
            }
        }
    }
    if !grips.is_empty() {
        return Ok((Some(py_round(median(&grips), 3)), false));
    }
    Ok((ASSUMED_GRIP_MM.iter().find(|(key, _)| *key == holder_type).map(|(_, v)| *v), true))
}

// py: backend/app/services/milling_job_tooling.py::grip_mm @ 51a9b7c3db6c
pub fn grip_mm(store: &Value, holder_type: Option<&str>) -> ScResult<Option<f64>> {
    Ok(grip_value(store, holder_type)?.0)
}

// py: backend/app/services/milling_job_tooling.py::planning_store @ 4643be6a3e14
pub fn planning_store(store: &Value) -> ScResult<Value> {
    if as_dict(store).map_or(false, |d| d.contains_key("grip_assemblies")) {
        return Ok(store.clone());
    }
    let shop: Vec<Value> = as_list(req(store, "assemblies")?).iter().filter(|a| !job_built(a)).cloned().collect();
    let mut by_cutter: IndexMap<String, Vec<&Value>> = IndexMap::new();
    for assembly in &shop {
        if truthy(get(assembly, "cutter_id")) {
            by_cutter.entry(py_str(req(assembly, "cutter_id")?)).or_default().push(assembly);
        }
    }
    let mut cutters = vec![];
    for item in as_list(req(store, "cutters")?) {
        let mut records: Vec<&Value> = by_cutter.get(&py_str(req(item, "id")?)).cloned().unwrap_or_default();
        let mut keys = vec![];
        for record in &records {
            keys.push(py_str(req(record, "assembly_id")?));
        }
        let mut order: Vec<usize> = (0..records.len()).collect();
        order.sort_by(|a, b| keys[*a].cmp(&keys[*b]));
        records = order.into_iter().map(|i| records[i]).collect();
        let mut filled = as_dict(item).cloned().unwrap_or_default();
        for record in &records {
            for (item_key, key) in _ITEM_FROM_ASSEMBLY {
                let have = filled.get(item_key).map(_number).unwrap_or(None);
                if have.is_none() {
                    if let Some(value) = _number(get(record, key)) {
                        filled.insert(item_key.into(), num_f(value));
                    }
                }
            }
        }
        if !records.is_empty() && records.iter().all(|record| truthy(get(record, "materials"))) {
            let mut all: Vec<String> = vec![];
            for record in &records {
                for material in as_list(req(record, "materials")?) {
                    let text = py_str(material);
                    if !all.contains(&text) {
                        all.push(text);
                    }
                }
            }
            all.sort();
            filled.insert("planning_materials".into(), json!(all));
        }
        let reaches: Vec<Option<f64>> = records
            .iter()
            .map(|record| _number(get(record, "reach_mm")).or_else(|| _number(get(record, "stickout_mm"))))
            .collect();
        if reaches.iter().any(|r| r.is_some()) {
            let best = py_max_by_key(reaches.iter().flatten().cloned(), |r| PyFloat(*r)).unwrap();
            filled.insert("shop_reach_mm".into(), num_f(best));
        }
        cutters.push(Value::Object(filled));
    }
    let mut out = as_dict(store).cloned().unwrap_or_default();
    out.insert("cutters".into(), Value::Array(cutters));
    out.insert("assemblies".into(), json!([]));
    out.insert("planned".into(), json!([]));
    out.insert("reserved".into(), json!([]));
    out.insert("grip_assemblies".into(), Value::Array(shop));
    out.insert("planning".into(), json!(true));
    Ok(Value::Object(out))
}

// py: backend/app/services/milling_job_tooling.py::_with_shop_reach @ 90b45a15ddc6
pub fn _with_shop_reach(tool: &Value, cutter: &Value) -> Value {
    let shop = _number(get(cutter, "shop_reach_mm"));
    let reach = _number(get(tool, "reach_mm"));
    match (shop, reach) {
        (Some(shop), Some(reach)) if shop > reach => {
            let mut out = as_dict(tool).cloned().unwrap_or_default();
            out.insert("reach_mm".into(), num_f(shop));
            out.insert("stickout_mm".into(), num_f(shop));
            out.shift_remove("reach_assumed");
            Value::Object(out)
        }
        _ => tool.clone(),
    }
}

// py: backend/app/services/milling_job_tooling.py::rule_reach @ 8b8abf1d4559
pub fn rule_reach(store: &Value, cutter: &Value, holder_type: Option<&str>) -> ScResult<Option<f64>> {
    let length = overall_length_mm(cutter);
    let grip = match holder_type {
        Some(kind) if !kind.is_empty() => grip_mm(store, Some(kind))?,
        _ => None,
    };
    Ok(match (length, grip) {
        (Some(length), Some(grip)) if grip != 0.0 && length > grip => Some(py_round(length - grip, 3)),
        _ => None,
    })
}

// py: backend/app/services/milling_job_tooling.py::er_grip_mm @ 40f0385e3071
pub fn er_grip_mm(store: &Value) -> ScResult<Option<f64>> {
    grip_mm(store, Some(ER_HOLDER))
}

// py: backend/app/services/milling_job_tooling.py::planned_assemblies @ d39a465601f0
pub fn planned_assemblies(store: &Value) -> ScResult<Vec<Value>> {
    let mut result = vec![];
    for tool in as_list(get(store, "planned")) {
        let build = or(get(tool, "build"), &NONE);
        if truthy(get(tool, "assembly_id")) && truthy(get(build, "cutter_id")) {
            result.push(json!({
                "assembly_id": req(tool, "assembly_id")?, "cutter_id": req(build, "cutter_id")?,
                "holder_id": get(build, "holder_id"), "coupling_id": get(build, "coupling_id"),
                "stud_id": get(build, "stud_id"), "build": build,
            }));
        }
    }
    Ok(result)
}

/// How many units of each component the job takes, and which assemblies hold the rest.
pub struct _Units {
    pub quantity: HashMap<String, i64>,
    pub held: HashMap<String, Vec<String>>,
    pub taken: HashMap<String, i64>,
    pub given_up: HashSet<String>,
    pub reserved: HashSet<String>,
}

impl _Units {
    // py: backend/app/services/milling_job_tooling.py::_Units.__init__ @ e076fb8e87af
    pub fn __init__(store: &Value) -> ScResult<_Units> {
        let mut quantity = HashMap::new();
        for key in ["holders", "couplings", "studs"] {
            for item in as_list(req(store, key)?) {
                let one = Value::from(1);
                let q = or(get(item, "quantity"), &one);
                let q = py_int_of(q)?;
                quantity.insert(py_str(req(item, "id")?), if q > 1 { q } else { 1 });
            }
        }
        for item in as_list(req(store, "holders")?) {
            quantity.insert(py_str(req(item, "id")?), 1);
        }
        let mut held: HashMap<String, Vec<String>> = HashMap::new();
        let planned = planned_assemblies(store)?;
        for assembly in as_list(req(store, "assemblies")?).iter().chain(planned.iter()) {
            for field in ["holder_id", "coupling_id", "stud_id"] {
                if truthy(get(assembly, field)) {
                    held.entry(py_str(get(assembly, field))).or_default().push(py_str(req(assembly, "assembly_id")?));
                }
            }
        }
        let mut reserved: HashSet<String> = as_list(get(store, "reserved")).iter().map(py_str).collect();
        for item in &planned {
            reserved.insert(py_str(req(item, "assembly_id")?));
        }
        Ok(_Units { quantity, held, taken: HashMap::new(), given_up: HashSet::new(), reserved })
    }

    // py: backend/app/services/milling_job_tooling.py::_Units.free @ 0dfda11894d4
    pub fn free(&self, item_id: &str, kept: &HashSet<String>) -> i64 {
        let holding = self
            .held
            .get(item_id)
            .map(|list| list.iter().filter(|a| !kept.contains(*a) && !self.given_up.contains(*a)).count())
            .unwrap_or(0) as i64;
        self.quantity.get(item_id).cloned().unwrap_or(0) - self.taken.get(item_id).cloned().unwrap_or(0) - holding
    }

    // py: backend/app/services/milling_job_tooling.py::_Units.donor @ c7199f06fcec
    pub fn donor(&self, item_id: &str, kept: &HashSet<String>) -> Option<String> {
        if self.quantity.get(item_id).cloned().unwrap_or(0) - self.taken.get(item_id).cloned().unwrap_or(0) <= 0 {
            return None;
        }
        let mut list = self.held.get(item_id).cloned().unwrap_or_default();
        list.sort();
        list.into_iter()
            .find(|a| !kept.contains(a) && !self.given_up.contains(a) && !self.reserved.contains(a))
    }

    // py: backend/app/services/milling_job_tooling.py::_Units.take @ 6e0e4c273ed3
    pub fn take(&mut self, item_id: &Value) {
        if truthy(item_id) {
            *self.taken.entry(py_str(item_id)).or_insert(0) += 1;
        }
    }
}

/// `(item id, the assembly it is taken from or None)`
pub type Pick = (Value, Option<String>);

fn sorted_strings(set: impl IntoIterator<Item = String>) -> Vec<String> {
    let mut out: Vec<String> = vec![];
    for item in set {
        if !out.contains(&item) {
            out.push(item);
        }
    }
    out.sort();
    out
}

// py: backend/app/services/milling_job_tooling.py::plan_job_tools @ 0bbcc6bcb92c
pub fn plan_job_tools(
    store: &Value,
    wanted: &[String],
    interface: Option<&str>,
    used: Option<&HashSet<String>>,
) -> ScResult<Value> {
    let interface = interface.unwrap_or("BT40");
    let empty_used = HashSet::new();
    let used = used.unwrap_or(&empty_used);
    let planning = planning_store(store)?;
    let mut cutters: HashMap<String, Value> = HashMap::new();
    for item in as_list(req(&planning, "cutters")?) {
        let enriched = with_thread_mill_values(&with_tap_values(item)?)?;
        cutters.insert(py_str(req(item, "id")?), enriched);
    }
    let mut by_cutter: HashMap<String, Vec<&Value>> = HashMap::new();
    for assembly in as_list(req(store, "assemblies")?) {
        by_cutter.entry(py_str(req(assembly, "cutter_id")?)).or_default().push(assembly);
    }
    let mut units = _Units::__init__(store)?;
    let mut kept: HashSet<String> = HashSet::new();
    let mut tools: HashMap<String, Value> = HashMap::new();
    let mut conditions: Vec<Value> = vec![];
    let mut holder_types: HashMap<String, Value> = HashMap::new();
    for item in as_list(req(store, "holders")?) {
        holder_types.insert(py_str(req(item, "id")?), get(item, "holder_type").clone());
    }
    let mut facts: HashMap<String, Value> = HashMap::new();
    if truthy(req(store, "assemblies")?) {
        for item in as_list(req(&planning, "cutters")?) {
            facts.insert(py_str(req(item, "id")?), item.clone());
        }
    }
    let empty = json!({});
    // Pass 1
    for cutter_id in wanted {
        for assembly in by_cutter.get(cutter_id).cloned().unwrap_or_default() {
            let assembly_id = py_str(req(assembly, "assembly_id")?);
            if kept.contains(&assembly_id) {
                continue;
            }
            let reach = _number(get(assembly, "reach_mm")).or_else(|| _number(get(assembly, "stickout_mm")));
            let holder_type = holder_types.get(&py_str(get(assembly, "holder_id"))).cloned().unwrap_or(Value::Null);
            let holder_type = if truthy(&holder_type) { Some(py_str(&holder_type)) } else { None };
            let needed = rule_reach(store, facts.get(cutter_id).unwrap_or(&empty), holder_type.as_deref())?;
            let short = matches!((needed, reach), (Some(n), Some(r)) if r < n - 0.5);
            if short && (!used.contains(&assembly_id) || used.contains(&format!("JOB-{}", short_upper(cutter_id)))) {
                continue;
            }
            kept.insert(assembly_id.clone());
            for field in ["holder_id", "coupling_id", "stud_id"] {
                units.take(get(assembly, field));
            }
            let cutter = cutters.get(cutter_id).unwrap_or(&empty);
            let tool_type = insert_kind(cutter).map(Value::String).unwrap_or_else(|| get(assembly, "tool_type").clone());
            let mut tool = json!({
                "cutter_id": cutter_id, "kind": "kept", "assembly_id": req(assembly, "assembly_id")?,
                "tool_type": tool_type, "holder_id": get(assembly, "holder_id"),
                "coupling_id": get(assembly, "coupling_id"), "stud_id": get(assembly, "stud_id"),
                "from_assemblies": [],
            });
            tool = merged(&tool, &_cutter_values(cutter, assembly));
            if !truthy(get(&tool, "holder_diameter_mm")) && truthy(get(assembly, "holder_id")) {
                tool["holder_diameter_mm"] = opt_num(_holder_diameter(store, &py_str(req(assembly, "holder_id")?))?);
            }
            tools.insert(cutter_id.clone(), tool);
            break;
        }
    }
    // Pass 1b
    let mut planned: HashMap<String, Value> = HashMap::new();
    for item in planned_assemblies(store)? {
        planned.entry(py_str(req(&item, "cutter_id")?)).or_insert(item);
    }
    let mut refused: HashSet<String> = HashSet::new();
    for cutter_id in wanted {
        let item = match planned.get(cutter_id) {
            Some(item) if !tools.contains_key(cutter_id) => item.clone(),
            _ => continue,
        };
        let build = req(&item, "build")?.clone();
        let donors = sorted_strings(as_list(or(get(&build, "from_assemblies"), &NONE)).iter().map(py_str));
        let assembly_id = py_str(req(&item, "assembly_id")?);
        if kept.contains(&assembly_id) || donors.iter().any(|d| kept.contains(d)) {
            conditions.push(json!({"cutter_id": cutter_id, "reason": "Another job builds this tool from a tool that this job keeps."}));
            refused.insert(cutter_id.clone());
            continue;
        }
        kept.insert(assembly_id);
        units.given_up.extend(donors.iter().cloned());
        for field in ["holder_id", "coupling_id", "stud_id"] {
            units.take(get(&item, field));
        }
        let mut tool = json!({
            "cutter_id": cutter_id, "kind": if donors.is_empty() { "built" } else { "rebuilt" },
            "assembly_id": req(&item, "assembly_id")?, "holder_id": get(&item, "holder_id"),
            "coupling_id": get(&item, "coupling_id"), "stud_id": get(&item, "stud_id"), "from_assemblies": donors,
        });
        for key in _PLANNED_VALUES {
            tool[key] = get(&build, key).clone();
        }
        if truthy(get(&build, "component_donors")) {
            tool["component_donors"] = req(&build, "component_donors")?.clone();
        }
        tool["holder_diameter_mm"] = if truthy(get(&item, "holder_id")) {
            opt_num(_holder_diameter(store, &py_str(req(&item, "holder_id")?))?)
        } else {
            Value::Null
        };
        tools.insert(cutter_id.clone(), tool);
    }
    // Pass 2
    let is_planning = truthy(get(store, "planning"));
    for cutter_id in wanted {
        if tools.contains_key(cutter_id) || refused.contains(cutter_id) {
            continue;
        }
        let cutter = match cutters.get(cutter_id) {
            Some(cutter) => cutter.clone(),
            None => {
                conditions.push(json!({"cutter_id": cutter_id, "reason": "D2O does not have this tool."}));
                continue;
            }
        };
        let kind = match cutter_kind(&cutter) {
            Some(kind) => kind,
            None => {
                conditions.push(json!({"cutter_id": cutter_id, "reason": "Only a solid end mill, a ball end mill, a drill, a chamfer mill, a corner-rounding mill, a machine tap, a thread mill or an insert cutter can be assembled for a job; this cutter needs a recorded assembly."}));
                continue;
            }
        };
        if INSERT_KINDS.contains(&kind.as_str()) {
            match _insert_tool(store, &mut units, &kept, interface, &cutter, &kind)? {
                Err(reason) => conditions.push(json!({"cutter_id": cutter_id, "reason": reason})),
                Ok(built) => {
                    tools.insert(cutter_id.clone(), if is_planning { _with_shop_reach(&built, &cutter) } else { built });
                }
            }
            continue;
        }
        let (shank, length) = match (shank_mm(&cutter), overall_length_mm(&cutter)) {
            (Some(s), Some(l)) => (s, l),
            _ => {
                conditions.push(json!({"cutter_id": cutter_id, "reason": "The shank diameter or the overall length of the cutter is not recorded."}));
                continue;
            }
        };
        let choice = match _components(store, &mut units, &kept, interface, shank, &kind)? {
            Err(reason) => {
                let mut condition =
                    json!({"cutter_id": cutter_id, "reason": reason, "shank_mm": num_f(shank), "interface": interface});
                condition = merged(&condition, &owned_part(store, &mut units, &kept, interface, shank)?);
                conditions.push(condition);
                continue;
            }
            Ok(choice) => choice,
        };
        let (grip, grip_assumed) = grip_value(store, Some(&choice.holder_type))?;
        let grip = match grip {
            Some(grip) if length - grip > 0.0 => grip,
            _ => {
                conditions.push(json!({"cutter_id": cutter_id, "reason": format!("No recorded {} assembly gives the grip length for the projection.", choice.holder_type)}));
                continue;
            }
        };
        let mut picks: Vec<&Pick> = vec![&choice.holder];
        if let Some(coupling) = &choice.coupling {
            picks.push(coupling);
        }
        picks.push(&choice.stud);
        let donors = sorted_strings(picks.iter().filter_map(|(_, donor)| donor.clone()));
        units.given_up.extend(donors.iter().cloned());
        for (item_id, _) in &picks {
            units.take(item_id);
        }
        let projection = py_round(length - grip, 3);
        let mut component_donors = JsonMap::new();
        for (role, pick) in [("holder", Some(&choice.holder)), ("coupling", choice.coupling.as_ref()), ("stud", Some(&choice.stud))] {
            if let Some((_, Some(donor))) = pick {
                component_donors.insert(role.into(), json!(donor));
            }
        }
        let mut tool = json!({
            "cutter_id": cutter_id, "kind": if donors.is_empty() { "built" } else { "rebuilt" },
            "assembly_id": format!("JOB-{}", short_upper(cutter_id)), "tool_type": kind,
            "holder_id": choice.holder.0.clone(),
            "coupling_id": choice.coupling.as_ref().map(|c| c.0.clone()).unwrap_or(Value::Null),
            "stud_id": choice.stud.0.clone(), "from_assemblies": donors, "component_donors": component_donors,
        });
        if grip_assumed {
            tool["reach_assumed"] = json!(true);
        }
        let values_cutter = merged(&cutter, &json!({"shank_diameter_mm": num_f(shank), "overall_length_mm": num_f(length)}));
        let values_assembly = json!({
            "stickout_mm": num_f(projection), "reach_mm": num_f(projection),
            "holder_diameter_mm": opt_num(_holder_diameter(store, &py_str(&choice.holder.0))?),
        });
        tool = merged(&tool, &_cutter_values(&values_cutter, &values_assembly));
        if is_planning {
            tool = _with_shop_reach(&tool, &cutter);
        }
        tools.insert(cutter_id.clone(), tool);
    }
    let ordered: Vec<Value> = wanted.iter().filter_map(|id| tools.get(id).cloned()).collect();
    Ok(json!({"tools": ordered, "conditions": conditions}))
}

// py: backend/app/services/milling_job_tooling.py::owned_part @ 53ade134d044
pub fn owned_part(store: &Value, units: &mut _Units, kept: &HashSet<String>, interface: &str, shank: f64) -> ScResult<Value> {
    let mut stud = None;
    for item in as_list(req(store, "studs")?) {
        if py_eq(get(item, "taper"), &json!(interface)) && units.free(&py_str(req(item, "id")?), kept) > 0 {
            stud = Some(req(item, "id")?.clone());
            break;
        }
    }
    let stud = match stud {
        Some(stud) => stud,
        None => return Ok(json!({})),
    };
    let mut holders: Vec<&Value> = as_list(req(store, "holders")?)
        .iter()
        .filter(|item| py_eq(get(item, "taper"), &json!(interface)) && py_eq(get(item, "holder_type"), &json!(ER_HOLDER)))
        .collect();
    let mut keys = vec![];
    for holder in &holders {
        keys.push(py_str(req(holder, "id")?));
    }
    let mut order: Vec<usize> = (0..holders.len()).collect();
    order.sort_by(|a, b| keys[*a].cmp(&keys[*b]));
    holders = order.into_iter().map(|i| holders[i]).collect();
    for holder in holders {
        let system = holder_er_system(holder);
        let low = _number(get(holder, "range_min_mm"));
        let high = _number(get(holder, "range_max_mm"));
        let id = req(holder, "id")?;
        if system.is_none()
            || units.free(&py_str(id), kept) <= 0
            || low.map_or(false, |low| shank < low - 1e-6)
            || high.map_or(false, |high| shank > high + 1e-6)
        {
            continue;
        }
        units.take(id);
        units.take(&stud);
        return Ok(json!({"buy": "collet", "er_system": system, "owned_holder_id": id}));
    }
    let mut couplings: Vec<&Value> = as_list(req(store, "couplings")?).iter().collect();
    sort_collets(&mut couplings, shank);
    for collet in couplings {
        let system = get(collet, "system");
        if truthy(system) && collet_fits(collet, shank, Some(&py_str(system))) {
            let id = req(collet, "id")?;
            if units.free(&py_str(id), kept) > 0 {
                units.take(id);
                units.take(&stud);
                return Ok(json!({"buy": "holder", "er_system": system, "owned_collet_id": id}));
            }
        }
    }
    Ok(json!({}))
}

// py: backend/app/services/milling_job_tooling.py::_pick @ 8bc272f20a67
pub fn _pick(units: &_Units, kept: &HashSet<String>, items: &[&Value]) -> ScResult<Option<Pick>> {
    for item in items {
        let id = req(item, "id")?;
        if units.free(&py_str(id), kept) > 0 {
            return Ok(Some((id.clone(), None)));
        }
    }
    for item in items {
        let id = req(item, "id")?;
        if let Some(donor) = units.donor(&py_str(id), kept) {
            return Ok(Some((id.clone(), Some(donor))));
        }
    }
    Ok(None)
}

/// The items sorted by `str(item["id"])`.
fn sorted_by_id<'a>(items: Vec<&'a Value>) -> ScResult<Vec<&'a Value>> {
    let mut keys = vec![];
    for item in &items {
        keys.push(py_str(req(item, "id")?));
    }
    let mut order: Vec<usize> = (0..items.len()).collect();
    order.sort_by(|a, b| keys[*a].cmp(&keys[*b]));
    Ok(order.into_iter().map(|i| items[i]).collect())
}

// py: backend/app/services/milling_job_tooling.py::_insert_tool @ 1117aaaab7f1
pub fn _insert_tool(
    store: &Value,
    units: &mut _Units,
    kept: &HashSet<String>,
    interface: &str,
    cutter: &Value,
    kind: &str,
) -> ScResult<Result<Value, String>> {
    let mount = insert_mount(cutter);
    let depth = insert_depth(cutter);
    let mount = match mount {
        Some(mount) => mount,
        None => return Ok(Err("The arbor bore or the shank of the insert cutter is not recorded.".into())),
    };
    let depth = match depth {
        Some(depth) if _number(get(cutter, "diameter_mm")).is_some() => depth,
        _ => return Ok(Err("The diameter or the insert seat of the insert cutter is not recorded.".into())),
    };
    let holders = sorted_by_id(
        as_list(req(store, "holders")?)
            .iter()
            .filter(|item| py_eq(get(item, "taper"), &json!(interface)) && holder_takes(item, &mount))
            .collect(),
    )?;
    if holders.is_empty() {
        return Ok(Err(format!(
            "The store has no {} {} for a {} mm {}.",
            interface,
            mount.0.to_lowercase(),
            py_g(mount.1),
            if mount.0 == SHELL_ARBOR { "bore" } else { "shank" }
        )));
    }
    let holder = match _pick(units, kept, &holders)? {
        Some(pick) => pick,
        None => {
            return Ok(Err(format!(
                "Every {} {} for this cutter carries a cutter that this job keeps.",
                interface,
                mount.0.to_lowercase()
            )))
        }
    };
    let studs: Vec<&Value> =
        as_list(req(store, "studs")?).iter().filter(|item| py_eq(get(item, "taper"), &json!(interface))).collect();
    let stud = match _pick(units, kept, &studs)? {
        Some(pick) => pick,
        None => return Ok(Err(format!("No {interface} pull stud is free in this job."))),
    };
    let donors = sorted_strings([&holder, &stud].iter().filter_map(|(_, donor)| donor.clone()));
    let mut component_donors = JsonMap::new();
    for (role, item) in [("holder", &holder), ("stud", &stud)] {
        if let Some(donor) = &item.1 {
            component_donors.insert(role.into(), json!(donor));
        }
    }
    units.given_up.extend(donors.iter().cloned());
    for (item_id, _) in [&holder, &stud] {
        units.take(item_id);
    }
    let mut record = None;
    for item in &holders {
        if py_eq(req(item, "id")?, &holder.0) {
            record = Some(*item);
            break;
        }
    }
    let record = record.ok_or_else(|| ScError::StopIteration(String::new()))?;
    let reach = py_round(insert_reach(cutter, record)?, 3);
    let shank = if mount.0 == SIDE_LOCK { Some(mount.1) } else { None };
    let cutter_id = py_str(req(cutter, "id")?);
    let mut tool = json!({
        "cutter_id": req(cutter, "id")?, "kind": if donors.is_empty() { "built" } else { "rebuilt" },
        "assembly_id": format!("JOB-{}", short_upper(&cutter_id)), "tool_type": kind,
        "holder_id": holder.0.clone(), "coupling_id": null, "stud_id": stud.0.clone(), "from_assemblies": donors,
        "component_donors": component_donors, "reach_assumed": true,
    });
    let values_cutter = merged(
        cutter,
        &json!({
            "length_of_cut_mm": num_f(depth),
            "flutes": or(get(cutter, "flutes"), get(cutter, "insert_pockets")),
            "shank_diameter_mm": opt_num(shank),
            "overall_length_mm": num_f(py_round(reach + _number(get(record, "gauge_length_mm")).unwrap_or(0.0), 3)),
        }),
    );
    let values_assembly = json!({
        "stickout_mm": num_f(reach), "reach_mm": num_f(reach),
        "holder_diameter_mm": opt_num(_holder_diameter(store, &py_str(&holder.0))?),
    });
    tool = merged(&tool, &_cutter_values(&values_cutter, &values_assembly));
    Ok(Ok(tool))
}

// py: backend/app/services/milling_job_tooling.py::_collet_rank @ c1184bb7f3c4
pub fn _collet_rank(collet: &Value, shank: f64) -> (i64, f64, String) {
    let size = _number(get(collet, "size_mm")).unwrap_or(0.0);
    (if (size - shank).abs() < 1e-6 { 0 } else { 1 }, size, py_str(get(collet, "id")))
}

fn sort_collets(collets: &mut Vec<&Value>, shank: f64) {
    let mut keyed: Vec<((i64, f64, String), &Value)> = collets.drain(..).map(|c| (_collet_rank(c, shank), c)).collect();
    keyed.sort_by(|a, b| {
        (a.0 .0)
            .cmp(&b.0 .0)
            .then(a.0 .1.partial_cmp(&b.0 .1).unwrap_or(std::cmp::Ordering::Equal))
            .then_with(|| a.0 .2.cmp(&b.0 .2))
    });
    collets.extend(keyed.into_iter().map(|(_, c)| c));
}

/// A holder set for a straight shank (`_components`).
pub struct Choice {
    pub holder_type: String,
    pub holder: Pick,
    pub coupling: Option<Pick>,
    pub stud: Pick,
}

// py: backend/app/services/milling_job_tooling.py::_components @ 51bb47a8f7dd
pub fn _components(
    store: &Value,
    units: &mut _Units,
    kept: &HashSet<String>,
    interface: &str,
    shank: f64,
    kind: &str,
) -> ScResult<Result<Choice, String>> {
    let holders: Vec<&Value> =
        as_list(req(store, "holders")?).iter().filter(|item| py_eq(get(item, "taper"), &json!(interface))).collect();
    let er_holders = sorted_by_id(
        holders.iter().cloned().filter(|item| py_eq(get(item, "holder_type"), &json!(ER_HOLDER))).collect(),
    )?;
    let chucks = sorted_by_id(
        holders
            .iter()
            .cloned()
            .filter(|item| {
                py_eq(get(item, "holder_type"), &json!(DRILL_CHUCK))
                    && kind == "drill"
                    && _chuck_range(item).map_or(false, |span| span.0 - 1e-6 <= shank && shank <= span.1 + 1e-6)
            })
            .collect(),
    )?;
    let mut sorted_couplings: Vec<&Value> = as_list(req(store, "couplings")?).iter().collect();
    sort_collets(&mut sorted_couplings, shank);
    let mut collets: IndexMap<String, &Value> = IndexMap::new();
    for item in sorted_couplings {
        collets.insert(py_str(req(item, "id")?), item);
    }
    let studs: Vec<&Value> =
        as_list(req(store, "studs")?).iter().filter(|item| py_eq(get(item, "taper"), &json!(interface))).collect();
    let mut by_id: HashMap<String, &Value> = HashMap::new();
    for item in &holders {
        by_id.insert(py_str(req(item, "id")?), item);
    }
    let in_list = |holder: Option<&&Value>, list: &[&Value]| -> bool {
        holder.map_or(false, |h| list.iter().any(|item| std::ptr::eq(*item, *h) || py_eq(item, h)))
    };
    let free_stud = |units: &_Units| -> ScResult<Option<Value>> {
        for item in &studs {
            let id = req(item, "id")?;
            if units.free(&py_str(id), kept) > 0 {
                return Ok(Some(id.clone()));
            }
        }
        Ok(None)
    };
    let free_er = |units: &_Units, exact: bool| -> ScResult<Option<Choice>> {
        for holder in &er_holders {
            let holder_id = req(holder, "id")?;
            if units.free(&py_str(holder_id), kept) <= 0 {
                continue;
            }
            let system = holder_er_system(holder);
            let mut collet = None;
            for item in collets.values() {
                if collet_fits(item, shank, system.as_deref())
                    && units.free(&py_str(req(item, "id")?), kept) > 0
                    && (!exact || _collet_rank(item, shank).0 == 0)
                {
                    collet = Some(*item);
                    break;
                }
            }
            let stud = free_stud(units)?;
            if let (Some(collet), Some(stud)) = (collet, stud) {
                return Ok(Some(Choice {
                    holder_type: ER_HOLDER.into(),
                    holder: (holder_id.clone(), None),
                    coupling: Some((req(collet, "id")?.clone(), None)),
                    stud: (stud, None),
                }));
            }
        }
        Ok(None)
    };
    let mut assemblies: Vec<&Value> = as_list(req(store, "assemblies")?).iter().collect();
    let mut keys = vec![];
    for assembly in &assemblies {
        keys.push(py_str(req(assembly, "assembly_id")?));
    }
    let mut order: Vec<usize> = (0..assemblies.len()).collect();
    order.sort_by(|a, b| keys[*a].cmp(&keys[*b]));
    assemblies = order.into_iter().map(|i| assemblies[i]).collect();
    let open = |units: &_Units, assembly: &Value| -> ScResult<bool> {
        let id = py_str(req(assembly, "assembly_id")?);
        Ok(!(kept.contains(&id) || units.given_up.contains(&id) || units.reserved.contains(&id) || !truthy(get(assembly, "stud_id"))))
    };
    let swap_er = |units: &_Units, exact: bool| -> ScResult<Option<Choice>> {
        for assembly in &assemblies {
            if !open(units, assembly)? {
                continue;
            }
            let holder = by_id.get(&py_str(get(assembly, "holder_id")));
            let collet = collets.get(&py_str(get(assembly, "coupling_id")));
            if let (true, Some(collet)) = (in_list(holder, &er_holders), collet) {
                let holder = *holder.unwrap();
                if collet_fits(collet, shank, holder_er_system(holder).as_deref())
                    && (!exact || _collet_rank(collet, shank).0 == 0)
                {
                    let donor = py_str(req(assembly, "assembly_id")?);
                    return Ok(Some(Choice {
                        holder_type: ER_HOLDER.into(),
                        holder: (req(holder, "id")?.clone(), Some(donor.clone())),
                        coupling: Some((req(collet, "id")?.clone(), Some(donor.clone()))),
                        stud: (req(assembly, "stud_id")?.clone(), Some(donor)),
                    }));
                }
            }
        }
        Ok(None)
    };
    // 0.
    if let Some(exact) = free_er(units, true)? {
        return Ok(Ok(exact));
    }
    if let Some(exact) = swap_er(units, true)? {
        return Ok(Ok(exact));
    }
    // 1.
    if let Some(found) = free_er(units, false)? {
        return Ok(Ok(found));
    }
    for holder in &chucks {
        let stud = free_stud(units)?;
        let holder_id = req(holder, "id")?;
        if units.free(&py_str(holder_id), kept) > 0 {
            if let Some(stud) = stud {
                return Ok(Ok(Choice {
                    holder_type: DRILL_CHUCK.into(),
                    holder: (holder_id.clone(), None),
                    coupling: None,
                    stud: (stud, None),
                }));
            }
        }
    }
    // 2.
    for assembly in &assemblies {
        if !open(units, assembly)? {
            continue;
        }
        let holder = by_id.get(&py_str(get(assembly, "holder_id")));
        let donor = py_str(req(assembly, "assembly_id")?);
        if in_list(holder, &er_holders) {
            let holder = *holder.unwrap();
            if let Some(collet) = collets.get(&py_str(get(assembly, "coupling_id"))) {
                if collet_fits(collet, shank, holder_er_system(holder).as_deref()) {
                    return Ok(Ok(Choice {
                        holder_type: ER_HOLDER.into(),
                        holder: (req(holder, "id")?.clone(), Some(donor.clone())),
                        coupling: Some((req(collet, "id")?.clone(), Some(donor.clone()))),
                        stud: (req(assembly, "stud_id")?.clone(), Some(donor)),
                    }));
                }
            }
        } else if in_list(holder, &chucks) {
            let holder = *holder.unwrap();
            return Ok(Ok(Choice {
                holder_type: DRILL_CHUCK.into(),
                holder: (req(holder, "id")?.clone(), Some(donor.clone())),
                coupling: None,
                stud: (req(assembly, "stud_id")?.clone(), Some(donor)),
            }));
        }
    }
    // 3.
    let pick = |units: &_Units, items: &[&Value], label: &str| -> ScResult<Result<Pick, String>> {
        match _pick(units, kept, items)? {
            Some(pick) => Ok(Ok(pick)),
            None => Ok(Err(label.to_string())),
        }
    };
    let mut first_reason: Option<String> = None;
    for holder in &er_holders {
        let system = holder_er_system(holder);
        let fitting: Vec<&Value> =
            collets.values().cloned().filter(|item| collet_fits(item, shank, system.as_deref())).collect();
        let er = system.clone().unwrap_or_else(|| "ER".into());
        if fitting.is_empty() {
            if first_reason.as_deref().map_or(true, |r| r.is_empty()) {
                first_reason = Some(format!("The store has no {er} collet for a {} mm shank.", py_g(shank)));
            }
            continue;
        }
        let holder_pick = match pick(units, &[*holder], "")? {
            Ok(pick) => pick,
            Err(_) => {
                first_reason = Some(format!("No ER holder for a {} mm shank is free in this job.", py_g(shank)));
                continue;
            }
        };
        let collet_pick =
            match pick(units, &fitting, &format!("No {er} collet for a {} mm shank is free in this job.", py_g(shank)))? {
                Ok(pick) => pick,
                Err(reason) => {
                    if first_reason.as_deref().map_or(true, |r| r.is_empty()) {
                        first_reason = Some(reason);
                    }
                    continue;
                }
            };
        let stud_pick = match pick(units, &studs, &format!("No {interface} pull stud is free in this job."))? {
            Ok(pick) => pick,
            Err(reason) => return Ok(Err(reason)),
        };
        return Ok(Ok(Choice {
            holder_type: ER_HOLDER.into(),
            holder: holder_pick,
            coupling: Some(collet_pick),
            stud: stud_pick,
        }));
    }
    if let Some(reason) = first_reason {
        if !reason.is_empty() {
            return Ok(Err(reason));
        }
    }
    if er_holders.is_empty() && chucks.is_empty() {
        return Ok(Err(format!("The store has no {interface} holder for a {} mm shank.", py_g(shank))));
    }
    Ok(Err(format!("Every {interface} holder that fits a {} mm shank carries a cutter that this job keeps.", py_g(shank))))
}

// py: backend/app/services/milling_job_tooling.py::holder_item_diameter @ ede787648ba3
pub fn holder_item_diameter(holder: &Value) -> Option<f64> {
    for key in ["holder_diameter_mm", "nut_diameter_mm", "outer_diameter_mm", "diameter_mm"] {
        if let Some(value) = _number(get(holder, key)) {
            return Some(value);
        }
    }
    let name = text_or_empty(get(holder, "name")).to_uppercase();
    if let Some(system) = holder_er_system(holder) {
        if let Some((_, d)) = ER_NUT_DIAMETER_MM.iter().find(|(key, _)| *key == system) {
            return Some(*d);
        }
    }
    if let Some(found) = HOLDER_RE.captures(&name) {
        let size: f64 = found[2].parse().unwrap_or(0.0);
        return Some(py_round(size * if &found[1] == "SLA" { SIDE_LOCK_FACTOR } else { SHELL_ARBOR_FACTOR }, 1));
    }
    if py_eq(get(holder, "holder_type"), &json!(DRILL_CHUCK)) || name.contains("DRILL CHUCK") {
        return Some(DRILL_CHUCK_DIAMETER_MM);
    }
    None
}

// py: backend/app/services/milling_job_tooling.py::_holder_diameter @ b0c2ae8b1ed5
pub fn _holder_diameter(store: &Value, holder_id: &str) -> ScResult<Option<f64>> {
    for item in as_list(req(store, "holders")?) {
        if py_str(req(item, "id")?) == holder_id {
            return Ok(holder_item_diameter(item));
        }
    }
    Ok(holder_item_diameter(&json!({})))
}

// py: backend/app/services/milling_job_tooling.py::_cutter_values @ d202eb76d00b
pub fn _cutter_values(cutter: &Value, assembly: &Value) -> Value {
    let n = |d: &Value, key: &str| _number(get(d, key));
    let mut out = json!({
        "diameter_mm": opt_num(n(assembly, "diameter_mm").or_else(|| n(cutter, "diameter_mm"))),
        "flutes": or(get(assembly, "num_flutes"), get(cutter, "flutes")),
        "shank_diameter_mm": opt_num(n(assembly, "shank_diameter_mm").or_else(|| n(cutter, "shank_diameter_mm"))),
        "length_of_cut_mm": opt_num(n(assembly, "flute_length_mm").or_else(|| n(cutter, "length_of_cut_mm")).or_else(|| n(cutter, "cutting_length_mm")).or_else(|| n(cutter, "max_depth_mm"))),
        "overall_length_mm": opt_num(n(assembly, "overall_length_mm").or_else(|| n(cutter, "overall_length_mm"))),
        "stickout_mm": opt_num(n(assembly, "stickout_mm")),
        "reach_mm": opt_num(n(assembly, "reach_mm").or_else(|| n(assembly, "stickout_mm"))),
        "holder_diameter_mm": opt_num(n(assembly, "holder_diameter_mm")),
        "point_angle_deg": opt_num(n(assembly, "tip_angle_deg").or_else(|| n(cutter, "point_angle_deg")).or_else(|| n(cutter, "angle_deg"))),
        "tip_diameter_mm": opt_num(n(assembly, "tip_diameter_mm").or_else(|| n(cutter, "tip_diameter_mm"))),
        "tool_material": get(cutter, "tool_material"), "coating": get(cutter, "coating"),
        "materials": get(assembly, "materials"),
    });
    if let Some(radius) = n(cutter, "radius_mm") {
        out["radius_mm"] = num_f(radius);
    }
    if is_one_of(get(cutter, "category"), &THREAD_MILLS) {
        if let Some(cl) = n(cutter, "cutting_length_mm").or_else(|| n(cutter, "length_of_cut_mm")) {
            out["cutting_length_mm"] = num_f(cl);
        }
        if let Some(nd) = n(cutter, "neck_dia_mm").or_else(|| n(cutter, "neck_diameter_mm")) {
            out["neck_dia_mm"] = num_f(nd);
        }
        for key in ["pitch_mm", "pitch_min_mm", "pitch_max_mm", "single_tooth", "teeth", "profile", "min_hole_mm", "comp_mode", "thread_mill_specs"] {
            if !get(cutter, key).is_null() {
                out[key] = get(cutter, key).clone();
            }
        }
    }
    out
}

// py: backend/app/services/milling_job_tooling.py::cutter_options @ c991ce1b95a5
pub fn cutter_options(store: &Value, interface: Option<&str>, kinds: Option<&[&str]>) -> ScResult<Vec<Value>> {
    let interface = interface.unwrap_or("BT40");
    let kinds: &[&str] = kinds.unwrap_or(&["flat_endmill"]);
    let mut names: HashMap<String, Value> = HashMap::new();
    let mut by_id: HashMap<String, &Value> = HashMap::new();
    for item in as_list(req(store, "cutters")?) {
        let id = py_str(req(item, "id")?);
        names.insert(id.clone(), get(item, "name").clone());
        by_id.insert(id, item);
    }
    let empty = json!({});
    let mut wanted: Vec<String> = vec![];
    for assembly in as_list(req(store, "assemblies")?) {
        if !truthy(get(assembly, "cutter_id")) {
            continue;
        }
        let cutter_id = py_str(req(assembly, "cutter_id")?);
        let kind = insert_kind(by_id.get(&cutter_id).cloned().unwrap_or(&empty))
            .map(Value::String)
            .unwrap_or_else(|| get(assembly, "tool_type").clone());
        if is_one_of(&kind, kinds) {
            wanted.push(cutter_id);
        }
    }
    let before = wanted.clone();
    for cutter in as_list(req(store, "cutters")?) {
        let id = py_str(req(cutter, "id")?);
        if cutter_kind(cutter).map_or(false, |k| kinds.contains(&k.as_str())) && !before.contains(&id) {
            wanted.push(id);
        }
    }
    let mut options = vec![];
    let mut seen: Vec<String> = vec![];
    for cutter_id in wanted {
        if seen.contains(&cutter_id) {
            continue;
        }
        seen.push(cutter_id.clone());
        let plan = plan_job_tools(store, &[cutter_id.clone()], Some(interface), None)?;
        let first = as_list(get(&plan, "tools")).first().cloned();
        if let Some(first) = first {
            if is_one_of(get(&first, "tool_type"), kinds) {
                let mut option = first.clone();
                option["name"] = names.get(&cutter_id).cloned().unwrap_or(Value::Null);
                options.push(option);
            }
        }
    }
    let key = |item: &Value| -> (String, f64, bool) {
        (
            text_or_empty(get(item, "tool_type")),
            if truthy(get(item, "diameter_mm")) { py_float(get(item, "diameter_mm")).unwrap_or(0.0) } else { 0.0 },
            !py_eq(get(item, "kind"), &json!("kept")),
        )
    };
    let mut keyed: Vec<((String, f64, bool), Value)> = options.into_iter().map(|o| (key(&o), o)).collect();
    keyed.sort_by(|a, b| {
        a.0 .0
            .cmp(&b.0 .0)
            .then(a.0 .1.partial_cmp(&b.0 .1).unwrap_or(std::cmp::Ordering::Equal))
            .then(a.0 .2.cmp(&b.0 .2))
    });
    Ok(keyed.into_iter().map(|(_, o)| o).collect())
}
