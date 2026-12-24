//! Tolerance questions for D2O (step-classifier#51).

use std::collections::{BTreeMap, BTreeSet};
use std::sync::OnceLock;

use indexmap::IndexMap;
use regex::bytes::Regex as BytesRegex;
use regex::Regex;
use sc_py::{py_round, JsonMap, Value};

use crate::feature_register::register_version_number;

pub const TOLERANCES_VERSION: i64 = 1;
// v3: a datum binds to the smallest feature that holds exactly its faces (step-classifier#294).
pub const TOLERANCES_ALGORITHM: &str = "register_pmi_key_features_flat_faces/v3";
// The block asks flatness, parallelism and Ra on the flat faces of milled and turned parts
// (primeformlabs/d2o#803). A block made from a register older than v3 does not have the flag.
pub const PLANAR_FACE_CAPABILITY: &str = "planar_face_tolerances_v1";
pub const DEFAULT_GENERAL_CLASS: &str = "m";
pub const GENERAL_STANDARD: &str = "ISO 2768-1";
// A sheet panel at or above this face area gets a flatness question (about 200 mm x 200 mm).
pub const LARGE_PANEL_AREA_MM2: f64 = 40_000.0;
// A flat face (plane:N) of a milled or turned part gets questions at or above this area
// (10 mm x 10 mm) and this width (the short side of its outline rectangle). The width rule
// leaves out chamfers up to C3 (4.2 mm wide) and the tops of thin walls.
pub const MIN_FLAT_FACE_AREA_MM2: f64 = 100.0;
pub const MIN_FLAT_FACE_WIDTH_MM: f64 = 5.0;
// Only the largest flat faces above this count get questions (an issue says so).
pub const MAX_FLAT_FACES: usize = 60;
// Two flat faces are parallel when 1 - |cos| of the angle between their normals is at most this.
pub const _PARALLEL_TOLERANCE: f64 = 1e-6;
pub const _FLAT_FACE_FAMILIES: [&str; 4] = ["milling", "mill_5axis", "turning", "turn_mill"];
pub const _FLAT_FACE_ASPECTS: [&str; 3] = ["flatness", "parallelism", "surface_finish"];
// Key features without PMI above this count are left out (an issue says so).
pub const MAX_KEY_FEATURES: usize = 300;
pub const _EPSILON_MM: f64 = 1e-6;

pub const ASPECTS: [&str; 21] = [
    "diameter",
    "length",
    "depth",
    "thread_class",
    "bend_angle",
    "flange_length",
    "flatness",
    "perpendicularity",
    "parallelism",
    "position",
    "runout",
    "concentricity",
    "surface_finish",
    "angle",
    "chamfer",
    // Contract v1 extension: geometric characteristics that v1 does not name.
    "straightness",
    "circularity",
    "cylindricity",
    "angularity",
    "symmetry",
    "profile",
];

fn gt_aspect(gt_type: &str) -> Option<&'static str> {
    match gt_type {
        "flatness" => Some("flatness"),
        "straightness" => Some("straightness"),
        "circularity" => Some("circularity"),
        "cylindricity" => Some("cylindricity"),
        "perpendicularity" => Some("perpendicularity"),
        "parallelism" => Some("parallelism"),
        "angularity" => Some("angularity"),
        "position" => Some("position"),
        "concentricity" | "coaxiality" => Some("concentricity"),
        "symmetry" => Some("symmetry"),
        "circular_runout" | "total_runout" => Some("runout"),
        "profile_of_line" | "profile_of_surface" => Some("profile"),
        _ => None,
    }
}

fn is_geometric_aspect(aspect: &str) -> bool {
    matches!(
        aspect,
        "flatness"
            | "straightness"
            | "circularity"
            | "cylindricity"
            | "perpendicularity"
            | "parallelism"
            | "angularity"
            | "position"
            | "concentricity"
            | "symmetry"
            | "runout"
            | "profile"
    )
}

fn allowed_for_aspect(aspect: &str) -> Vec<&'static str> {
    match aspect {
        "diameter" => vec!["plus_minus", "fit", "general"],
        "length" | "depth" | "flange_length" | "chamfer" => vec!["plus_minus", "general"],
        "thread_class" => vec!["thread_class", "general"],
        "bend_angle" | "angle" => vec!["angle", "general"],
        "surface_finish" => vec!["ra", "general"],
        _ if is_geometric_aspect(aspect) => vec!["geometric", "general"],
        _ => vec!["plus_minus", "general"],
    }
}

const _HOLE_KINDS: [&str; 2] = ["hole_through", "hole_blind"];
const _THREAD_KINDS: [&str; 3] = ["thread_external", "thread_internal", "thread_unresolved"];
const _TURNED_SIZE_KINDS: [&str; 4] = ["bore", "turned_diameter", "centre_hole", "groove"];
const _TURNED_KINDS: [&str; 10] = [
    "bore",
    "turned_diameter",
    "centre_hole",
    "groove",
    "turned_shoulder",
    "turned_length",
    "chamfer",
    "taper",
    "fillet",
    "turned_profile",
];
const _MILLED_KINDS: [&str; 4] = ["hole_through", "hole_blind", "pocket", "cutout"];
const _BEND_KINDS: [&str; 2] = ["bend_angle", "flange_length"];
const _TURNING_FAMILIES: [&str; 2] = ["turning", "turn_mill"];

fn fallback_processes(family: &str) -> &'static [&'static str] {
    match family {
        "milling" | "mill_5axis" => &["vmc"],
        "turning" => &["lathe_cam"],
        "turn_mill" => &["lathe_cam", "vmc"],
        _ => &[],
    }
}

fn general_note_re() -> &'static BytesRegex {
    static RE: OnceLock<BytesRegex> = OnceLock::new();
    RE.get_or_init(|| {
        BytesRegex::new(
            r"(?i)ISO\s*2768(?:\s*-\s*1)?(?:\s*:\s*\d{4})?\s*[-:/]?\s*(?:CLASS\s+)?(?:(VERY\s+COARSE|FINE|MEDIUM|COARSE)|([FMCV])(?:\s*([HKL]))?)(?:$|[^A-Z0-9])",
        )
        .unwrap()
    })
}

fn fit_code_re() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"^([A-Za-z]{1,2})(\d{1,2})$").unwrap())
}

fn ws_re() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"\s+").unwrap())
}

fn contains_bytes(haystack: &[u8], needle: &[u8]) -> bool {
    if needle.is_empty() {
        return true;
    }
    haystack.windows(needle.len()).any(|w| w == needle)
}

fn opt_f64_to_val(v: Option<f64>) -> Value {
    v.map(Value::from).unwrap_or(Value::Null)
}

fn json_i64_vec(v: Option<&Value>) -> Vec<i64> {
    v.and_then(Value::as_array)
        .map(|a| a.iter().filter_map(Value::as_i64).collect())
        .unwrap_or_default()
}

fn json_str_vec(v: Option<&Value>) -> Vec<String> {
    v.and_then(Value::as_array)
        .map(|a| {
            a.iter()
                .filter_map(|x| x.as_str().map(str::to_string))
                .collect()
        })
        .unwrap_or_default()
}

// py: classifier/tolerance_questions.py::_diameter_kinds @ a19552032ae0
pub fn _diameter_kinds(family: Option<&str>) -> Vec<&'static str> {
    if family
        .map(|f| _TURNING_FAMILIES.contains(&f))
        .unwrap_or(false)
    {
        let mut out = Vec::with_capacity(9);
        out.extend_from_slice(&_TURNED_SIZE_KINDS);
        out.extend_from_slice(&_THREAD_KINDS);
        out.extend_from_slice(&_HOLE_KINDS);
        out
    } else {
        let mut out = Vec::with_capacity(9);
        out.extend_from_slice(&_HOLE_KINDS);
        out.extend_from_slice(&_TURNED_SIZE_KINDS);
        out.extend_from_slice(&_THREAD_KINDS);
        out
    }
}

// py: classifier/tolerance_questions.py::_attach_kinds @ 549d83a2edb9
pub fn _attach_kinds(aspect: &str, family: Option<&str>) -> Vec<&'static str> {
    if aspect == "diameter" {
        return _diameter_kinds(family);
    }
    if aspect == "thread_class" {
        return _THREAD_KINDS.to_vec();
    }
    if matches!(aspect, "angle" | "bend_angle") {
        return vec!["bend_angle", "chamfer", "taper"];
    }
    if matches!(aspect, "length" | "flange_length" | "chamfer" | "depth") {
        return vec![
            "turned_length",
            "turned_shoulder",
            "flange_length",
            "chamfer",
            "groove",
            "pocket",
            "hole_through",
            "hole_blind",
        ];
    }
    // Geometric tolerances, datums and surface finish: the feature of size first, then
    // the sheet panel; a plain face stays face:N.
    let mut out = _diameter_kinds(family);
    out.extend_from_slice(&[
        "panel_flatness",
        "turned_shoulder",
        "pocket",
        "cutout",
        "chamfer",
        "taper",
    ]);
    out
}

// --------------------------------------------------------------------------
// General tolerance
// --------------------------------------------------------------------------

// py: classifier/tolerance_questions.py::detect_general_tolerance @ 3eeb0f7c5faf
pub fn detect_general_tolerance(data: Option<&[u8]>) -> Option<JsonMap<String, Value>> {
    let data = data?;
    if data.is_empty() || !contains_bytes(data, b"2768") {
        return None;
    }
    let caps = general_note_re().captures(data)?;
    if let Some(m1) = caps.get(1) {
        let raw: String = m1.as_bytes().iter().map(|&b| b as char).collect();
        let word = ws_re().replace_all(&raw.to_uppercase(), " ").into_owned();
        let cls = match word.as_str() {
            "FINE" => "f",
            "MEDIUM" => "m",
            "COARSE" => "c",
            "VERY COARSE" => "v",
            _ => return None,
        };
        let mut out = JsonMap::new();
        out.insert("class".to_string(), Value::String(cls.to_string()));
        out.insert("geometric_class".to_string(), Value::Null);
        return Some(out);
    }
    let m2 = caps.get(2)?;
    let cls: String = m2
        .as_bytes()
        .iter()
        .map(|&b| (b as char).to_ascii_lowercase())
        .collect();
    let geometric: Option<String> = caps.get(3).map(|m3| {
        m3.as_bytes()
            .iter()
            .map(|&b| (b as char).to_ascii_uppercase())
            .collect()
    });
    let mut out = JsonMap::new();
    out.insert("class".to_string(), Value::String(cls));
    out.insert(
        "geometric_class".to_string(),
        geometric.map(Value::String).unwrap_or(Value::Null),
    );
    Some(out)
}

// py: classifier/tolerance_questions.py::general_block @ ac880b741166
pub fn general_block(found: Option<&JsonMap<String, Value>>) -> JsonMap<String, Value> {
    if let Some(f) = found {
        if let Some(cls) = f.get("class").and_then(Value::as_str) {
            if matches!(cls, "f" | "m" | "c" | "v") {
                let source = f
                    .get("source")
                    .and_then(Value::as_str)
                    .filter(|s| !s.is_empty())
                    .unwrap_or("pmi");
                let mut block = JsonMap::new();
                block.insert(
                    "standard".to_string(),
                    Value::String(GENERAL_STANDARD.to_string()),
                );
                block.insert("class".to_string(), Value::String(cls.to_string()));
                block.insert("source".to_string(), Value::String(source.to_string()));
                if let Some(gc) = f.get("geometric_class").and_then(Value::as_str) {
                    if matches!(gc, "H" | "K" | "L") {
                        block.insert("geometric_class".to_string(), Value::String(gc.to_string()));
                    }
                }
                return block;
            }
        }
    }
    let mut block = JsonMap::new();
    block.insert(
        "standard".to_string(),
        Value::String(GENERAL_STANDARD.to_string()),
    );
    block.insert(
        "class".to_string(),
        Value::String(DEFAULT_GENERAL_CLASS.to_string()),
    );
    block.insert("source".to_string(), Value::String("default".to_string()));
    block
}

// py: classifier/tolerance_questions.py::_general_label @ d8b8f9a07438
pub fn _general_label(general: &JsonMap<String, Value>) -> String {
    let cls = general.get("class").and_then(Value::as_str).unwrap_or("");
    let gc = general
        .get("geometric_class")
        .and_then(Value::as_str)
        .unwrap_or("");
    format!("ISO 2768-{cls}{gc}")
}

// --------------------------------------------------------------------------
// ISO 286 fits
// --------------------------------------------------------------------------

const _IT_SIZE_LIMITS_MM: [f64; 13] = [
    3.0, 6.0, 10.0, 18.0, 30.0, 50.0, 80.0, 120.0, 180.0, 250.0, 315.0, 400.0, 500.0,
];

fn it_table_row(grade: i64) -> Option<&'static [f64; 13]> {
    match grade {
        1 => Some(&[
            0.8, 1.0, 1.0, 1.2, 1.5, 1.5, 2.0, 2.5, 3.5, 4.5, 6.0, 7.0, 8.0,
        ]),
        2 => Some(&[
            1.2, 1.5, 1.5, 2.0, 2.5, 2.5, 3.0, 4.0, 5.0, 7.0, 8.0, 9.0, 10.0,
        ]),
        3 => Some(&[
            2.0, 2.5, 2.5, 3.0, 4.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 13.0, 15.0,
        ]),
        4 => Some(&[
            3.0, 4.0, 4.0, 5.0, 6.0, 7.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0,
        ]),
        5 => Some(&[
            4.0, 5.0, 6.0, 8.0, 9.0, 11.0, 13.0, 15.0, 18.0, 20.0, 23.0, 25.0, 27.0,
        ]),
        6 => Some(&[
            6.0, 8.0, 9.0, 11.0, 13.0, 16.0, 19.0, 22.0, 25.0, 29.0, 32.0, 36.0, 40.0,
        ]),
        7 => Some(&[
            10.0, 12.0, 15.0, 18.0, 21.0, 25.0, 30.0, 35.0, 40.0, 46.0, 52.0, 57.0, 63.0,
        ]),
        8 => Some(&[
            14.0, 18.0, 22.0, 27.0, 33.0, 39.0, 46.0, 54.0, 63.0, 72.0, 81.0, 89.0, 97.0,
        ]),
        9 => Some(&[
            25.0, 30.0, 36.0, 43.0, 52.0, 62.0, 74.0, 87.0, 100.0, 115.0, 130.0, 140.0, 155.0,
        ]),
        10 => Some(&[
            40.0, 48.0, 58.0, 70.0, 84.0, 100.0, 120.0, 140.0, 160.0, 185.0, 210.0, 230.0, 250.0,
        ]),
        11 => Some(&[
            60.0, 75.0, 90.0, 110.0, 130.0, 160.0, 190.0, 220.0, 250.0, 290.0, 320.0, 360.0, 400.0,
        ]),
        12 => Some(&[
            100.0, 120.0, 150.0, 180.0, 210.0, 250.0, 300.0, 350.0, 400.0, 460.0, 520.0, 570.0,
            630.0,
        ]),
        13 => Some(&[
            140.0, 180.0, 220.0, 270.0, 330.0, 390.0, 460.0, 540.0, 630.0, 720.0, 810.0, 890.0,
            970.0,
        ]),
        14 => Some(&[
            250.0, 300.0, 360.0, 430.0, 520.0, 620.0, 740.0, 870.0, 1000.0, 1150.0, 1300.0, 1400.0,
            1550.0,
        ]),
        15 => Some(&[
            400.0, 480.0, 580.0, 700.0, 840.0, 1000.0, 1200.0, 1400.0, 1600.0, 1850.0, 2100.0,
            2300.0, 2500.0,
        ]),
        16 => Some(&[
            600.0, 750.0, 900.0, 1100.0, 1300.0, 1600.0, 1900.0, 2200.0, 2500.0, 2900.0, 3200.0,
            3600.0, 4000.0,
        ]),
        _ => None,
    }
}

// py: classifier/tolerance_questions.py::it_tolerance_mm @ feacd1336d2d
pub fn it_tolerance_mm(grade: i64, nominal_mm: Option<f64>) -> Option<f64> {
    let values = it_table_row(grade)?;
    let nominal = nominal_mm?;
    if nominal <= 0.0 {
        return None;
    }
    for (&limit, &value) in _IT_SIZE_LIMITS_MM.iter().zip(values.iter()) {
        if nominal <= limit {
            return Some(value / 1000.0);
        }
    }
    None
}

// py: classifier/tolerance_questions.py::fit_deviations @ dbb5e14e50ec
pub fn fit_deviations(code: Option<&str>, nominal_mm: Option<f64>) -> (Option<f64>, Option<f64>) {
    let Some(caps) = fit_code_re().captures(code.unwrap_or("")) else {
        return (None, None);
    };
    let letters = &caps[1];
    let Ok(grade) = caps[2].parse::<i64>() else {
        return (None, None);
    };
    let Some(band) = it_tolerance_mm(grade, nominal_mm) else {
        return (None, None);
    };
    if letters == "H" {
        return (_r(Some(band)), Some(0.0));
    }
    if letters == "h" {
        return (Some(0.0), _r(Some(-band)));
    }
    if matches!(letters, "JS" | "js") {
        return (_r(Some(band / 2.0)), _r(Some(-band / 2.0)));
    }
    (None, None)
}

// --------------------------------------------------------------------------
// Block
// --------------------------------------------------------------------------

// py: classifier/tolerance_questions.py::consumer_family @ 35d019e230f9
pub fn consumer_family(family: Option<&str>, candidates: Option<&[Value]>) -> Option<String> {
    if let Some(f) = family {
        if !f.is_empty() && f != "ambiguous" {
            return Some(f.to_string());
        }
    }
    let ranked: Vec<&JsonMap<String, Value>> = candidates
        .unwrap_or(&[])
        .iter()
        .filter_map(|row| {
            let obj = row.as_object()?;
            let fam = obj.get("family").and_then(Value::as_str)?;
            if fam.is_empty() {
                None
            } else {
                Some(obj)
            }
        })
        .collect();
    if ranked.is_empty() {
        return None;
    }
    let best = sc_py::py_max_by_key(ranked, |r| {
        sc_py::PyFloat(r.get("confidence").and_then(Value::as_f64).unwrap_or(0.0))
    })?;
    best.get("family")
        .and_then(Value::as_str)
        .map(str::to_string)
}

// py: classifier/tolerance_questions.py::empty_tolerances @ 59c6ae7433ea
pub fn empty_tolerances(
    pmi_source: &str,
    general: Option<&JsonMap<String, Value>>,
    issues: Option<Vec<JsonMap<String, Value>>>,
    capabilities: Option<Vec<String>>,
) -> JsonMap<String, Value> {
    let caps = capabilities.unwrap_or_else(|| vec![PLANAR_FACE_CAPABILITY.to_string()]);
    let mut out = JsonMap::new();
    out.insert("version".to_string(), Value::from(TOLERANCES_VERSION));
    out.insert(
        "capabilities".to_string(),
        Value::Array(caps.into_iter().map(Value::String).collect()),
    );
    out.insert(
        "pmi_source".to_string(),
        Value::String(pmi_source.to_string()),
    );
    out.insert("general".to_string(), Value::Object(general_block(general)));
    out.insert("datums".to_string(), Value::Array(vec![]));
    out.insert("features".to_string(), Value::Array(vec![]));
    out.insert("questions".to_string(), Value::Array(vec![]));
    out.insert(
        "issues".to_string(),
        Value::Array(
            issues
                .unwrap_or_default()
                .into_iter()
                .map(Value::Object)
                .collect(),
        ),
    );
    out
}

// py: classifier/tolerance_questions.py::block_capabilities @ e8b924fd73e7
pub fn block_capabilities(register: Option<&JsonMap<String, Value>>) -> Vec<String> {
    let Some(reg) = register else {
        return vec![PLANAR_FACE_CAPABILITY.to_string()];
    };
    let ver = reg.get("version").and_then(Value::as_str);
    if register_version_number(ver) >= 3 {
        vec![PLANAR_FACE_CAPABILITY.to_string()]
    } else {
        Vec::new()
    }
}

// py: classifier/tolerance_questions.py::build_tolerances @ 34b2423524fd
pub fn build_tolerances(
    register: Option<&JsonMap<String, Value>>,
    pmi: Option<&JsonMap<String, Value>>,
    family: Option<&str>,
    status: Option<&str>,
    general: Option<&JsonMap<String, Value>>,
    flat_cut_fallback: Option<&str>,
) -> JsonMap<String, Value> {
    let empty_pmi_map = JsonMap::new();
    let pmi = pmi.unwrap_or(&empty_pmi_map);
    let pmi_source = pmi
        .get("source")
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
        .unwrap_or("none");
    let capabilities = block_capabilities(register);
    if !matches!(status, Some("classified") | Some("ambiguous")) {
        return empty_tolerances(pmi_source, general, None, Some(capabilities));
    }
    let features: Vec<JsonMap<String, Value>> = register
        .and_then(|r| r.get("features"))
        .and_then(Value::as_array)
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    if features.is_empty() {
        let mut issue = JsonMap::new();
        issue.insert(
            "code".to_string(),
            Value::String("feature_register_unavailable".to_string()),
        );
        return empty_tolerances(pmi_source, general, Some(vec![issue]), Some(capabilities));
    }
    let mut builder = _Builder::__init__(
        features,
        pmi.clone(),
        family.map(str::to_string),
        general_block(general),
        flat_cut_fallback.map(str::to_string),
    );
    builder.build(pmi_source, Some(capabilities))
}

pub struct _Builder {
    pub features: Vec<JsonMap<String, Value>>,
    pub pmi: JsonMap<String, Value>,
    pub family: Option<String>,
    pub general: JsonMap<String, Value>,
    pub label: String,
    pub by_id: IndexMap<String, usize>,
    pub order: IndexMap<String, usize>,
    pub by_face: BTreeMap<i64, Vec<usize>>,
    pub questions: IndexMap<String, JsonMap<String, Value>>,
    pub question_by_aspect: IndexMap<(String, String), String>,
    pub feature_pmi: IndexMap<String, Vec<JsonMap<String, Value>>>,
    pub feature_edges: IndexMap<String, BTreeSet<i64>>,
    pub key_ids: BTreeSet<String>,
    pub issues: Vec<JsonMap<String, Value>>,
    pub flat_blank_fallback: Option<String>,
    pub flat_datums: IndexMap<String, Vec<String>>,
}

impl _Builder {
    // py: classifier/tolerance_questions.py::_Builder.__init__ @ 730a520ddd01
    pub fn __init__(
        features: Vec<JsonMap<String, Value>>,
        pmi: JsonMap<String, Value>,
        family: Option<String>,
        general: JsonMap<String, Value>,
        flat_cut_fallback: Option<String>,
    ) -> Self {
        let label = _general_label(&general);
        let mut by_id: IndexMap<String, usize> = IndexMap::new();
        let mut order: IndexMap<String, usize> = IndexMap::new();
        let mut by_face: BTreeMap<i64, Vec<usize>> = BTreeMap::new();
        for (index, feature) in features.iter().enumerate() {
            if let Some(fid) = feature.get("id").and_then(Value::as_str) {
                by_id.insert(fid.to_string(), index);
                order.insert(fid.to_string(), index);
                if !fid.starts_with("face:") && !fid.starts_with("edge:") {
                    for face_id in json_i64_vec(feature.get("face_ids")) {
                        by_face.entry(face_id).or_default().push(index);
                    }
                }
            }
        }
        // A flat cut-only blank is milled or turned when no laser can cut it (D2O's laser data,
        // step-classifier#73): its flat faces get questions too. A bent sheet part gets none.
        let flat_blank_fallback = if family.as_deref() == Some("sheet_metal") {
            flat_cut_fallback.filter(|f| _FLAT_FACE_FAMILIES.contains(&f.as_str()))
        } else {
            None
        };
        let asked = family
            .as_deref()
            .map(|f| _FLAT_FACE_FAMILIES.contains(&f))
            .unwrap_or(false)
            || flat_blank_fallback.is_some();

        let mut builder = Self {
            features,
            pmi,
            family,
            general,
            label,
            by_id,
            order,
            by_face,
            questions: IndexMap::new(),
            question_by_aspect: IndexMap::new(),
            feature_pmi: IndexMap::new(),
            feature_edges: IndexMap::new(),
            key_ids: BTreeSet::new(),
            issues: Vec::new(),
            flat_blank_fallback,
            flat_datums: IndexMap::new(),
        };
        if asked {
            builder.flat_datums = builder._flat_faces();
        }
        builder
    }

    // py: classifier/tolerance_questions.py::_Builder._flat_faces @ f86edb0aed32
    pub fn _flat_faces(&mut self) -> IndexMap<String, Vec<String>> {
        let mut planes: Vec<usize> = Vec::new();
        for (idx, feature) in self.features.iter().enumerate() {
            if feature.get("kind").and_then(Value::as_str) != Some("flat_face") {
                continue;
            }
            let nominal = feature.get("nominal").and_then(Value::as_object);
            let area = nominal
                .and_then(|n| n.get("area_mm2"))
                .and_then(Value::as_f64);
            let width = nominal
                .and_then(|n| n.get("width_mm"))
                .and_then(Value::as_f64);
            if area.map(|a| a < MIN_FLAT_FACE_AREA_MM2).unwrap_or(true) {
                continue;
            }
            if let Some(w) = width {
                if w < MIN_FLAT_FACE_WIDTH_MM {
                    continue;
                }
            }
            planes.push(idx);
        }
        if planes.len() > MAX_FLAT_FACES {
            let mut issue = JsonMap::new();
            issue.insert(
                "code".to_string(),
                Value::String("flat_faces_truncated".to_string()),
            );
            issue.insert("kept".to_string(), Value::from(MAX_FLAT_FACES as i64));
            issue.insert("total".to_string(), Value::from(planes.len() as i64));
            self.issues.push(issue);
            planes.sort_by(|&a, &b| {
                let area_a = self.features[a]
                    .get("nominal")
                    .and_then(Value::as_object)
                    .and_then(|n| n.get("area_mm2"))
                    .and_then(Value::as_f64)
                    .unwrap_or(0.0);
                let area_b = self.features[b]
                    .get("nominal")
                    .and_then(Value::as_object)
                    .and_then(|n| n.get("area_mm2"))
                    .and_then(Value::as_f64)
                    .unwrap_or(0.0);
                (-area_a).total_cmp(&(-area_b)).then_with(|| a.cmp(&b))
            });
            planes.truncate(MAX_FLAT_FACES);
            planes.sort();
        }
        let normals: Vec<Option<(f64, f64, f64)>> = planes
            .iter()
            .map(|&idx| {
                let arr = self.features[idx]
                    .get("signature")
                    .and_then(Value::as_object)
                    .and_then(|s| s.get("normal"))
                    .and_then(Value::as_array)?;
                if arr.len() != 3 {
                    return None;
                }
                Some((arr[0].as_f64()?, arr[1].as_f64()?, arr[2].as_f64()?))
            })
            .collect();

        let mut result: IndexMap<String, Vec<String>> = IndexMap::new();
        for (i, &idx) in planes.iter().enumerate() {
            let fid = self.features[idx]
                .get("id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            let mut parallel_ids: Vec<String> = Vec::new();
            if let Some(n1) = normals[i] {
                for (j, &other_idx) in planes.iter().enumerate() {
                    if other_idx == idx {
                        continue;
                    }
                    if let Some(n2) = normals[j] {
                        let d = (n1.0 * n2.0 + n1.1 * n2.1 + n1.2 * n2.2).abs();
                        if d >= 1.0 - _PARALLEL_TOLERANCE {
                            if let Some(oid) =
                                self.features[other_idx].get("id").and_then(Value::as_str)
                            {
                                parallel_ids.push(oid.to_string());
                            }
                        }
                    }
                }
            }
            result.insert(fid, parallel_ids);
        }
        result
    }

    // py: classifier/tolerance_questions.py::_Builder._attach @ 98037b2635e1
    pub fn _attach(
        &self,
        face_ids: &[i64],
        edge_ids: &[i64],
        aspect: &str,
        composite_only: bool,
    ) -> Option<usize> {
        let kinds = _attach_kinds(aspect, self.family.as_deref());
        let rank: IndexMap<&str, usize> =
            kinds.iter().enumerate().map(|(idx, &k)| (k, idx)).collect();
        if !face_ids.is_empty() {
            let wanted: BTreeSet<i64> = face_ids.iter().copied().collect();
            let mut best: Option<((usize, usize, usize), usize)> = None;
            if let Some(cands) = self.by_face.get(&face_ids[0]) {
                for &idx in cands {
                    let feature = &self.features[idx];
                    let Some(kind) = feature.get("kind").and_then(Value::as_str) else {
                        continue;
                    };
                    let Some(&r) = rank.get(kind) else {
                        continue;
                    };
                    let f_faces: BTreeSet<i64> =
                        json_i64_vec(feature.get("face_ids")).into_iter().collect();
                    if !wanted.is_subset(&f_faces) {
                        continue;
                    }
                    let f_len = feature
                        .get("face_ids")
                        .and_then(Value::as_array)
                        .map(|a| a.len())
                        .unwrap_or(0);
                    let fid = feature.get("id").and_then(Value::as_str).unwrap_or("");
                    let ord = self.order.get(fid).copied().unwrap_or(usize::MAX);
                    let key = (r, f_len, ord);
                    if best.map(|(bk, _)| key < bk).unwrap_or(true) {
                        best = Some((key, idx));
                    }
                }
            }
            if let Some((_, idx)) = best {
                return Some(idx);
            }
            if composite_only {
                return None;
            }
            return self.by_id.get(&format!("face:{}", face_ids[0])).copied();
        }
        if !edge_ids.is_empty() && !composite_only {
            return self.by_id.get(&format!("edge:{}", edge_ids[0])).copied();
        }
        None
    }

    // py: classifier/tolerance_questions.py::_Builder._attach_item @ 5966cf99908a
    pub fn _attach_item(
        &self,
        item: &JsonMap<String, Value>,
        aspect: &str,
    ) -> (Option<usize>, Vec<String>) {
        let first = json_str_vec(item.get("first_refs"));
        let second = json_str_vec(item.get("second_refs"));
        if !first.is_empty() && !second.is_empty() {
            let fids = json_i64_vec(item.get("face_ids"));
            if let Some(feature) = self._attach(&fids, &[], aspect, true) {
                return (Some(feature), Vec::new());
            }
            let (s_faces, s_edges) = _split(&second);
            let (f_faces, f_edges) = _split(&first);
            let target = self._attach(&s_faces, &s_edges, aspect, false);
            let origin = self._attach(&f_faces, &f_edges, aspect, false);
            let Some(target_idx) = target else {
                return (origin, Vec::new());
            };
            let target_id = self.features[target_idx]
                .get("id")
                .and_then(Value::as_str)
                .unwrap_or("");
            let related = match origin {
                Some(origin_idx) => {
                    let origin_id = self.features[origin_idx]
                        .get("id")
                        .and_then(Value::as_str)
                        .unwrap_or("");
                    if origin_id != target_id {
                        vec![origin_id.to_string()]
                    } else {
                        Vec::new()
                    }
                }
                None => Vec::new(),
            };
            return (Some(target_idx), related);
        }
        let fids = json_i64_vec(item.get("face_ids"));
        let eids = json_i64_vec(item.get("edge_ids"));
        (self._attach(&fids, &eids, aspect, false), Vec::new())
    }

    // py: classifier/tolerance_questions.py::_Builder._key_aspects @ f831f32dc579
    pub fn _key_aspects(
        &self,
        feature: &JsonMap<String, Value>,
    ) -> Vec<(&'static str, Option<f64>, &'static str)> {
        let kind = feature.get("kind").and_then(Value::as_str).unwrap_or("");
        let nominal = feature.get("nominal").and_then(Value::as_object);
        let get_f = |k: &str| nominal.and_then(|n| n.get(k)).and_then(Value::as_f64);
        if _HOLE_KINDS.contains(&kind) {
            return vec![("diameter", get_f("diameter_mm"), "mm")];
        }
        if kind == "bore" {
            return vec![("diameter", get_f("diameter_min_mm"), "mm")];
        }
        if kind == "turned_diameter" {
            return vec![("diameter", get_f("diameter_mm"), "mm")];
        }
        if kind == "turned_length" {
            return vec![("length", get_f("length_mm"), "mm")];
        }
        if kind == "turned_shoulder" {
            let low = get_f("distance_from_z_min_mm");
            let high = get_f("distance_from_z_max_mm");
            // End faces are the overall length; an inside shoulder is a step length from z min.
            if let (Some(l), Some(h)) = (low, high) {
                if l > _EPSILON_MM && h > _EPSILON_MM {
                    return vec![("length", Some(l), "mm")];
                }
            }
            return Vec::new();
        }
        if _THREAD_KINDS.contains(&kind) {
            let diameters: Vec<f64> = nominal
                .and_then(|n| n.get("helix_diameters_mm"))
                .and_then(Value::as_array)
                .map(|a| a.iter().filter_map(Value::as_f64).collect())
                .unwrap_or_default();
            let major = get_f("major_diameter_mm")
                .filter(|&v| v != 0.0)
                .or_else(|| diameters.into_iter().reduce(f64::max));
            return vec![("thread_class", major, "mm")];
        }
        if kind == "bend_angle" {
            return vec![("bend_angle", get_f("bend_angle_deg"), "deg")];
        }
        if kind == "flange_length" {
            return vec![("flange_length", get_f("flange_length_mm"), "mm")];
        }
        if kind == "panel_flatness" && get_f("area_mm2").unwrap_or(0.0) >= LARGE_PANEL_AREA_MM2 {
            return vec![("flatness", None, "mm")];
        }
        if kind == "flat_face" {
            let fid = feature.get("id").and_then(Value::as_str).unwrap_or("");
            if let Some(datums) = self.flat_datums.get(fid) {
                let mut aspects = vec![("flatness", None, "mm")];
                if !datums.is_empty() {
                    aspects.push(("parallelism", None, "mm"));
                }
                aspects.push(("surface_finish", None, "um"));
                return aspects;
            }
        }
        Vec::new()
    }

    // py: classifier/tolerance_questions.py::_Builder._key_features @ 4b467034aae3
    pub fn _key_features(&self) -> Vec<usize> {
        let rank: IndexMap<&str, usize> = _diameter_kinds(self.family.as_deref())
            .into_iter()
            .enumerate()
            .filter(|(_, k)| !_THREAD_KINDS.contains(k))
            .map(|(idx, k)| (k, idx))
            .collect();
        let mut best_by_faces: BTreeMap<BTreeSet<i64>, usize> = BTreeMap::new();
        for (idx, feature) in self.features.iter().enumerate() {
            let kind = feature.get("kind").and_then(Value::as_str).unwrap_or("");
            let fids: BTreeSet<i64> = json_i64_vec(feature.get("face_ids")).into_iter().collect();
            if let Some(&r) = rank.get(kind) {
                if !fids.is_empty() {
                    let replace = match best_by_faces.get(&fids) {
                        None => true,
                        Some(&cur_idx) => {
                            let cur_kind = self.features[cur_idx]
                                .get("kind")
                                .and_then(Value::as_str)
                                .unwrap_or("");
                            r < rank.get(cur_kind).copied().unwrap_or(usize::MAX)
                        }
                    };
                    if replace {
                        best_by_faces.insert(fids, idx);
                    }
                }
            }
        }
        let mut keys: Vec<usize> = Vec::new();
        for (idx, feature) in self.features.iter().enumerate() {
            let kind = feature.get("kind").and_then(Value::as_str).unwrap_or("");
            let fids: BTreeSet<i64> = json_i64_vec(feature.get("face_ids")).into_iter().collect();
            if rank.contains_key(kind) && !fids.is_empty() {
                if best_by_faces.get(&fids).copied() != Some(idx) {
                    continue;
                }
            }
            if self
                ._key_aspects(feature)
                .into_iter()
                .any(|(aspect, nominal, _)| _asked(aspect, nominal))
            {
                keys.push(idx);
            }
        }
        keys
    }

    // py: classifier/tolerance_questions.py::_Builder._question @ 36b2185294f1
    pub fn _question(
        &mut self,
        feature_idx: usize,
        aspect: &str,
        nominal: Option<f64>,
        unit: &str,
        prefill: Option<JsonMap<String, Value>>,
        related: Option<&[String]>,
        pmi_id: Option<&str>,
    ) -> String {
        let feature = self.features[feature_idx].clone();
        let feature_id = feature
            .get("id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        let kind = feature
            .get("kind")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        let key = (feature_id.clone(), aspect.to_string());
        let mut question_id = format!("q:{feature_id}:{aspect}");
        if self.questions.contains_key(&question_id) {
            if let Some(pid) = pmi_id.filter(|s| !s.is_empty()) {
                question_id = format!("{question_id}:{pid}");
            }
            if self.questions.contains_key(&question_id) {
                return question_id;
            }
        }
        let mut default = JsonMap::new();
        default.insert("general".to_string(), Value::String(self.label.clone()));
        if aspect == "thread_class" {
            let thread_class = match kind.as_str() {
                "thread_internal" => Some("6H"),
                "thread_external" => Some("6g"),
                _ => None,
            };
            if let Some(tc) = thread_class {
                default.insert("thread_class".to_string(), Value::String(tc.to_string()));
            }
        }
        let mut question = JsonMap::new();
        question.insert("id".to_string(), Value::String(question_id.clone()));
        question.insert("feature_id".to_string(), Value::String(feature_id.clone()));
        question.insert("aspect".to_string(), Value::String(aspect.to_string()));
        question.insert(
            "nominal".to_string(),
            self._nominal(&feature, aspect, nominal),
        );
        question.insert("unit".to_string(), Value::String(unit.to_string()));
        question.insert(
            "prefill".to_string(),
            prefill.map(Value::Object).unwrap_or(Value::Null),
        );
        question.insert("default_if_unanswered".to_string(), Value::Object(default));
        question.insert(
            "allowed".to_string(),
            Value::Array(
                allowed_for_aspect(aspect)
                    .into_iter()
                    .map(|s| Value::String(s.to_string()))
                    .collect(),
            ),
        );
        question.insert(
            "consumers".to_string(),
            Value::Array(
                self._consumers(&kind, Some(&feature))
                    .into_iter()
                    .map(Value::String)
                    .collect(),
            ),
        );
        if let Some(rel) = related.filter(|r| !r.is_empty()) {
            question.insert(
                "related_feature_ids".to_string(),
                Value::Array(rel.iter().cloned().map(Value::String).collect()),
            );
        }
        if aspect == "parallelism" && kind == "flat_face" {
            if let Some(cands) = self.flat_datums.get(&feature_id).filter(|c| !c.is_empty()) {
                // The parallel flat faces of the block: the faces that can be the datum.
                question.insert(
                    "datum_candidates".to_string(),
                    Value::Array(cands.iter().cloned().map(Value::String).collect()),
                );
            }
        }
        self.questions.insert(question_id.clone(), question);
        self.question_by_aspect
            .entry(key)
            .or_insert_with(|| question_id.clone());
        question_id
    }

    // py: classifier/tolerance_questions.py::_Builder._nominal @ a43b93fce0ae
    pub fn _nominal(
        &self,
        feature: &JsonMap<String, Value>,
        aspect: &str,
        value: Option<f64>,
    ) -> Value {
        if aspect != "bend_angle" {
            return opt_f64_to_val(_r(value));
        }
        let fid = feature.get("id").and_then(Value::as_str).unwrap_or("");
        let bend_id = feature
            .get("bend_id")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .unwrap_or_else(|| fid.strip_prefix("bend:").unwrap_or(fid));
        let mut legs: Vec<f64> = Vec::new();
        for side in ["fixed", "moving"] {
            let key = format!("flange:{bend_id}:{side}");
            if let Some(&idx) = self.by_id.get(&key) {
                if let Some(leg) = self.features[idx]
                    .get("nominal")
                    .and_then(Value::as_object)
                    .and_then(|n| n.get("flange_length_mm"))
                    .and_then(Value::as_f64)
                {
                    legs.push(leg);
                }
            }
        }
        let shorter = legs.into_iter().reduce(f64::min);
        let mut out = JsonMap::new();
        out.insert("angle_deg".to_string(), opt_f64_to_val(_r(value)));
        out.insert("shorter_leg_mm".to_string(), opt_f64_to_val(_r(shorter)));
        Value::Object(out)
    }

    // py: classifier/tolerance_questions.py::_Builder._consumers @ d789a572559d
    pub fn _consumers(&self, kind: &str, feature: Option<&JsonMap<String, Value>>) -> Vec<String> {
        let mut process: Vec<String> = match self.family.as_deref() {
            Some("turning") => vec!["lathe_cam".to_string()],
            Some("turn_mill") => {
                let across = if kind == "flat_face" {
                    feature
                        .and_then(|f| f.get("across_turning_axis"))
                        .and_then(Value::as_bool)
                } else {
                    None
                };
                if across == Some(true) {
                    vec!["lathe_cam".to_string()] // an end face or a shoulder
                } else if across == Some(false) || _MILLED_KINDS.contains(&kind) {
                    // across False: a milled flat
                    vec!["vmc".to_string()]
                } else if _TURNED_KINDS.contains(&kind) || _THREAD_KINDS.contains(&kind) {
                    vec!["lathe_cam".to_string()]
                } else {
                    vec!["lathe_cam".to_string(), "vmc".to_string()]
                }
            }
            Some("sheet_metal") => {
                let mut p = if _BEND_KINDS.contains(&kind) {
                    vec!["press_brake".to_string()]
                } else {
                    vec!["laser".to_string()]
                };
                if kind == "flat_face" {
                    if let Some(ref fb) = self.flat_blank_fallback {
                        // The laser cuts the blank; the fallback process machines it when no laser can.
                        for proc_name in fallback_processes(fb) {
                            p.push((*proc_name).to_string());
                        }
                    }
                }
                p
            }
            Some("milling" | "mill_5axis") => vec!["vmc".to_string()],
            _ => Vec::new(),
        };
        process.push("inspection".to_string());
        process
    }

    // py: classifier/tolerance_questions.py::_Builder._pmi_question @ 390c4101c9b7
    pub fn _pmi_question(
        &mut self,
        feature_idx: usize,
        aspect: &str,
        nominal: Option<f64>,
        unit: &str,
        prefill: Option<JsonMap<String, Value>>,
        related: &[String],
        pmi_id: Option<&str>,
    ) -> String {
        let feature = self.features[feature_idx].clone();
        let feature_id = feature
            .get("id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        if let Some(existing_id) = self
            .question_by_aspect
            .get(&(feature_id, aspect.to_string()))
            .cloned()
        {
            let prefill_is_none = self
                .questions
                .get(&existing_id)
                .map(|q| q.get("prefill").map(Value::is_null).unwrap_or(true))
                .unwrap_or(false);
            if prefill_is_none {
                let nom_val = nominal.map(|v| self._nominal(&feature, aspect, Some(v)));
                if let Some(existing) = self.questions.get_mut(&existing_id) {
                    existing.insert(
                        "prefill".to_string(),
                        prefill.map(Value::Object).unwrap_or(Value::Null),
                    );
                    if let Some(nv) = nom_val {
                        existing.insert("nominal".to_string(), nv);
                    }
                    if !related.is_empty() {
                        existing.insert(
                            "related_feature_ids".to_string(),
                            Value::Array(related.iter().cloned().map(Value::String).collect()),
                        );
                    }
                }
                return existing_id;
            }
        }
        self._question(
            feature_idx,
            aspect,
            nominal,
            unit,
            prefill,
            Some(related),
            pmi_id,
        )
    }

    // py: classifier/tolerance_questions.py::_Builder._record @ 7f1f18e94275
    pub fn _record(
        &mut self,
        feature_idx: usize,
        entry: JsonMap<String, Value>,
        item: &JsonMap<String, Value>,
    ) {
        let feature = &self.features[feature_idx];
        let fid = feature
            .get("id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        let feat_edges: BTreeSet<i64> = json_i64_vec(feature.get("edge_ids")).into_iter().collect();
        self.feature_pmi.entry(fid.clone()).or_default().push(entry);
        let edges = self.feature_edges.entry(fid).or_default();
        for edge in json_i64_vec(item.get("edge_ids")) {
            if feat_edges.contains(&edge) {
                edges.insert(edge);
            }
        }
    }

    // ---------------------------------------------------------------- PMI items

    // py: classifier/tolerance_questions.py::_Builder._dimension @ d8579827d161
    pub fn _dimension(&mut self, item: &JsonMap<String, Value>) {
        let dimension_type = item.get("type").and_then(Value::as_str).unwrap_or("");
        let angular = dimension_type.contains("angular")
            || item.get("unit").and_then(Value::as_str) == Some("deg");
        let mut aspect = if dimension_type.contains("diameter") {
            "diameter"
        } else if angular {
            "angle"
        } else {
            "length"
        };
        let (feature_opt, related) = self._attach_item(item, aspect);
        let Some(feature_idx) = feature_opt else {
            let mut issue = JsonMap::new();
            issue.insert(
                "code".to_string(),
                Value::String("pmi_item_without_feature".to_string()),
            );
            issue.insert(
                "pmi_id".to_string(),
                item.get("id").cloned().unwrap_or(Value::Null),
            );
            self.issues.push(issue);
            return;
        };
        let feat_kind = self.features[feature_idx]
            .get("kind")
            .and_then(Value::as_str)
            .unwrap_or("");
        if aspect == "angle" && feat_kind == "bend_angle" {
            aspect = "bend_angle";
        } else if aspect == "length" && feat_kind == "flange_length" {
            aspect = "flange_length";
        } else if aspect == "length" && feat_kind == "chamfer" {
            aspect = "chamfer";
        }
        let value = item.get("value").and_then(Value::as_f64);
        let pmi_id_val = item.get("id").cloned().unwrap_or(Value::Null);
        let pmi_id_str = item.get("id").and_then(Value::as_str);

        let mut entry = JsonMap::new();
        entry.insert("pmi_id".to_string(), pmi_id_val.clone());
        entry.insert("type".to_string(), Value::String(aspect.to_string()));
        entry.insert(
            "value".to_string(),
            item.get("value").cloned().unwrap_or(Value::Null),
        );

        let mut prefill = JsonMap::new();
        prefill.insert("source".to_string(), Value::String("pmi".to_string()));
        prefill.insert("pmi_id".to_string(), pmi_id_val);

        let fit = item
            .get("fit")
            .and_then(Value::as_object)
            .and_then(|f| f.get("code"))
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty());
        let mut upper = item.get("upper_deviation").and_then(Value::as_f64);
        let mut lower = item.get("lower_deviation").and_then(Value::as_f64);
        if (upper.is_none() || lower.is_none()) && value.is_some() {
            if let Some(limits) = item.get("limits").and_then(Value::as_object) {
                if let (Some(lu), Some(ll)) = (
                    limits.get("upper").and_then(Value::as_f64),
                    limits.get("lower").and_then(Value::as_f64),
                ) {
                    let v = value.unwrap();
                    upper = _r(Some(lu - v));
                    lower = _r(Some(ll - v));
                }
            }
        }
        if let Some(fit_code) = fit {
            let (fit_upper, fit_lower) = fit_deviations(Some(fit_code), value);
            prefill.insert("type".to_string(), Value::String("fit".to_string()));
            prefill.insert("fit".to_string(), Value::String(fit_code.to_string()));
            prefill.insert("upper".to_string(), opt_f64_to_val(fit_upper));
            prefill.insert("lower".to_string(), opt_f64_to_val(fit_lower));
            entry.insert("upper".to_string(), opt_f64_to_val(fit_upper));
            entry.insert("lower".to_string(), opt_f64_to_val(fit_lower));
            entry.insert("fit".to_string(), Value::String(fit_code.to_string()));
        } else if let (Some(u), Some(l)) = (upper, lower) {
            if matches!(aspect, "angle" | "bend_angle") {
                prefill.insert("type".to_string(), Value::String("angle".to_string()));
                prefill.insert("plus_deg".to_string(), opt_f64_to_val(_r(Some(u))));
                prefill.insert("minus_deg".to_string(), opt_f64_to_val(_r(Some(l.abs()))));
            } else {
                prefill.insert("type".to_string(), Value::String("plus_minus".to_string()));
                prefill.insert("upper".to_string(), opt_f64_to_val(_r(Some(u))));
                prefill.insert("lower".to_string(), opt_f64_to_val(_r(Some(l))));
            }
            entry.insert("upper".to_string(), opt_f64_to_val(_r(Some(u))));
            entry.insert("lower".to_string(), opt_f64_to_val(_r(Some(l))));
        } else if value.is_none() {
            // No value and no tolerance: a basic dimension shown without a number, or the
            // size of a datum feature. The feature keeps the PMI entry; no question.
            if !related.is_empty() {
                entry.insert(
                    "related_feature_ids".to_string(),
                    Value::Array(related.iter().cloned().map(Value::String).collect()),
                );
            }
            self._record(feature_idx, entry, item);
            return;
        } else {
            // A dimension without a tolerance takes the general tolerance.
            prefill.insert("type".to_string(), Value::String("general".to_string()));
        }
        if !related.is_empty() {
            entry.insert(
                "related_feature_ids".to_string(),
                Value::Array(related.iter().cloned().map(Value::String).collect()),
            );
        }
        self._record(feature_idx, entry, item);
        let unit = if matches!(aspect, "angle" | "bend_angle") {
            "deg"
        } else {
            "mm"
        };
        self._pmi_question(
            feature_idx,
            aspect,
            value,
            unit,
            Some(prefill),
            &related,
            pmi_id_str,
        );
    }

    // py: classifier/tolerance_questions.py::_Builder._tolerance @ f57292b9e27c
    pub fn _tolerance(&mut self, item: &JsonMap<String, Value>) {
        let gt_type = item.get("type").and_then(Value::as_str).unwrap_or("");
        let Some(aspect) = gt_aspect(gt_type) else {
            let mut issue = JsonMap::new();
            issue.insert(
                "code".to_string(),
                Value::String("pmi_type_unsupported".to_string()),
            );
            issue.insert(
                "pmi_id".to_string(),
                item.get("id").cloned().unwrap_or(Value::Null),
            );
            issue.insert(
                "type".to_string(),
                item.get("type").cloned().unwrap_or(Value::Null),
            );
            self.issues.push(issue);
            return;
        };
        let (feature_opt, related) = self._attach_item(item, aspect);
        let Some(feature_idx) = feature_opt else {
            let mut issue = JsonMap::new();
            issue.insert(
                "code".to_string(),
                Value::String("pmi_item_without_feature".to_string()),
            );
            issue.insert(
                "pmi_id".to_string(),
                item.get("id").cloned().unwrap_or(Value::Null),
            );
            self.issues.push(issue);
            return;
        };
        let datums: Vec<Value> = item
            .get("datums")
            .and_then(Value::as_array)
            .map(|a| {
                a.iter()
                    .filter_map(|row| {
                        let name = row.get("name").and_then(Value::as_str)?;
                        if name.is_empty() {
                            None
                        } else {
                            Some(Value::String(name.to_string()))
                        }
                    })
                    .collect()
            })
            .unwrap_or_default();
        let pmi_id_val = item.get("id").cloned().unwrap_or(Value::Null);
        let val = item.get("value").cloned().unwrap_or(Value::Null);

        let mut entry = JsonMap::new();
        entry.insert("pmi_id".to_string(), pmi_id_val.clone());
        entry.insert(
            "type".to_string(),
            item.get("type").cloned().unwrap_or(Value::Null),
        );
        entry.insert("value".to_string(), val.clone());
        entry.insert("datums".to_string(), Value::Array(datums.clone()));

        let mut prefill = JsonMap::new();
        prefill.insert("source".to_string(), Value::String("pmi".to_string()));
        prefill.insert("pmi_id".to_string(), pmi_id_val);
        prefill.insert("type".to_string(), Value::String("geometric".to_string()));
        prefill.insert("value".to_string(), val);
        prefill.insert("datums".to_string(), Value::Array(datums));

        if let Some(mm) = item
            .get("material_modifier")
            .filter(|v| !v.is_null() && v.as_str() != Some(""))
        {
            entry.insert("material_modifier".to_string(), mm.clone());
            prefill.insert("material_modifier".to_string(), mm.clone());
        }
        self._record(feature_idx, entry, item);
        self._pmi_question(
            feature_idx,
            aspect,
            None,
            "mm",
            Some(prefill),
            &related,
            item.get("id").and_then(Value::as_str),
        );
    }

    // py: classifier/tolerance_questions.py::_Builder._surface_finish @ 789a94305782
    pub fn _surface_finish(&mut self, item: &JsonMap<String, Value>) {
        let (feature_opt, _) = self._attach_item(item, "surface_finish");
        let Some(feature_idx) = feature_opt else {
            let mut issue = JsonMap::new();
            issue.insert(
                "code".to_string(),
                Value::String("pmi_item_without_feature".to_string()),
            );
            issue.insert(
                "pmi_id".to_string(),
                item.get("id").cloned().unwrap_or(Value::Null),
            );
            self.issues.push(issue);
            return;
        };
        let pmi_id_val = item.get("id").cloned().unwrap_or(Value::Null);
        let ra = item.get("ra_um").cloned().unwrap_or(Value::Null);
        let mut entry = JsonMap::new();
        entry.insert("pmi_id".to_string(), pmi_id_val.clone());
        entry.insert(
            "type".to_string(),
            Value::String("surface_finish".to_string()),
        );
        entry.insert("ra_um".to_string(), ra.clone());
        self._record(feature_idx, entry, item);

        let prefill = if !ra.is_null() {
            let mut p = JsonMap::new();
            p.insert("source".to_string(), Value::String("pmi".to_string()));
            p.insert("pmi_id".to_string(), pmi_id_val);
            p.insert("type".to_string(), Value::String("ra".to_string()));
            p.insert("ra_um".to_string(), ra);
            Some(p)
        } else {
            let mut issue = JsonMap::new();
            issue.insert(
                "code".to_string(),
                Value::String("surface_finish_without_ra".to_string()),
            );
            issue.insert("pmi_id".to_string(), pmi_id_val);
            self.issues.push(issue);
            None
        };
        self._pmi_question(
            feature_idx,
            "surface_finish",
            None,
            "um",
            prefill,
            &[],
            item.get("id").and_then(Value::as_str),
        );
    }

    // py: classifier/tolerance_questions.py::_Builder._datum_feature @ 38b7279e342b
    pub fn _datum_feature(&self, item: &JsonMap<String, Value>) -> Option<usize> {
        let face_ids: BTreeSet<i64> = json_i64_vec(item.get("face_ids")).into_iter().collect();
        if face_ids.is_empty() {
            return self._attach_item(item, "datum").0;
        }
        let mut kinds = _attach_kinds("datum", self.family.as_deref());
        kinds.push("flat_face");
        let rank: IndexMap<&str, usize> =
            kinds.iter().enumerate().map(|(idx, &k)| (k, idx)).collect();
        let first = *face_ids.iter().next().unwrap();
        let holding: Vec<usize> = self
            .by_face
            .get(&first)
            .map(|list| {
                list.iter()
                    .copied()
                    .filter(|&idx| {
                        let f_faces: BTreeSet<i64> =
                            json_i64_vec(self.features[idx].get("face_ids"))
                                .into_iter()
                                .collect();
                        face_ids.is_subset(&f_faces)
                    })
                    .collect()
            })
            .unwrap_or_default();
        let exact: Vec<usize> = holding
            .iter()
            .copied()
            .filter(|&idx| {
                let f_faces: BTreeSet<i64> = json_i64_vec(self.features[idx].get("face_ids"))
                    .into_iter()
                    .collect();
                f_faces.len() == face_ids.len()
            })
            .collect();
        if !exact.is_empty() {
            return exact.into_iter().min_by_key(|&idx| {
                let f = &self.features[idx];
                let kind = f.get("kind").and_then(Value::as_str).unwrap_or("");
                let fid = f.get("id").and_then(Value::as_str).unwrap_or("");
                (
                    rank.get(kind).copied().unwrap_or(rank.len()),
                    self.order.get(fid).copied().unwrap_or(usize::MAX),
                )
            });
        }
        if face_ids.len() == 1 || holding.is_empty() {
            return self.by_id.get(&format!("face:{first}")).copied();
        }
        holding.into_iter().min_by_key(|&idx| {
            let f = &self.features[idx];
            let kind = f.get("kind").and_then(Value::as_str).unwrap_or("");
            let fid = f.get("id").and_then(Value::as_str).unwrap_or("");
            let f_faces: BTreeSet<i64> = json_i64_vec(f.get("face_ids")).into_iter().collect();
            (
                f_faces.len(),
                rank.get(kind).copied().unwrap_or(rank.len()),
                self.order.get(fid).copied().unwrap_or(usize::MAX),
            )
        })
    }

    // py: classifier/tolerance_questions.py::_Builder._datum @ 9300fd6216e8
    pub fn _datum(
        &mut self,
        item: &JsonMap<String, Value>,
        datums: &mut Vec<JsonMap<String, Value>>,
    ) {
        let Some(feature_idx) = self._datum_feature(item) else {
            let mut issue = JsonMap::new();
            issue.insert(
                "code".to_string(),
                Value::String("pmi_item_without_feature".to_string()),
            );
            issue.insert(
                "pmi_id".to_string(),
                item.get("id").cloned().unwrap_or(Value::Null),
            );
            self.issues.push(issue);
            return;
        };
        let name = item.get("name").cloned().unwrap_or(Value::Null);
        let mut entry = JsonMap::new();
        entry.insert(
            "pmi_id".to_string(),
            item.get("id").cloned().unwrap_or(Value::Null),
        );
        entry.insert("type".to_string(), Value::String("datum".to_string()));
        entry.insert("name".to_string(), name.clone());
        self._record(feature_idx, entry, item);

        let datum_id = match name.as_str().filter(|s| !s.is_empty()) {
            Some(n) => format!("datum:{n}"),
            None => item
                .get("id")
                .and_then(Value::as_str)
                .unwrap_or("None")
                .to_string(),
        };
        if !datums
            .iter()
            .any(|row| row.get("id").and_then(Value::as_str) == Some(datum_id.as_str()))
        {
            let fid = self.features[feature_idx]
                .get("id")
                .cloned()
                .unwrap_or(Value::Null);
            let mut d = JsonMap::new();
            d.insert("id".to_string(), Value::String(datum_id));
            d.insert("name".to_string(), name);
            d.insert("feature_id".to_string(), fid);
            datums.push(d);
        }
    }

    // ---------------------------------------------------------------- build

    // py: classifier/tolerance_questions.py::_Builder.build @ f6a4a2940136
    pub fn build(
        &mut self,
        pmi_source: &str,
        capabilities: Option<Vec<String>>,
    ) -> JsonMap<String, Value> {
        let keys = self._key_features();
        // Questions come in register order: key questions first, then PMI.
        for feature_idx in keys {
            let aspects = self._key_aspects(&self.features[feature_idx]);
            for (aspect, nominal, unit) in aspects {
                if _asked(aspect, nominal) {
                    self._question(feature_idx, aspect, nominal, unit, None, None, None);
                }
            }
            if let Some(fid) = self.features[feature_idx].get("id").and_then(Value::as_str) {
                self.key_ids.insert(fid.to_string());
            }
        }

        let mut datums: Vec<JsonMap<String, Value>> = Vec::new();
        let dims: Vec<JsonMap<String, Value>> = self
            .pmi
            .get("dimensions")
            .and_then(Value::as_array)
            .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
            .unwrap_or_default();
        for item in &dims {
            self._dimension(item);
        }
        let gts: Vec<JsonMap<String, Value>> = self
            .pmi
            .get("geometric_tolerances")
            .and_then(Value::as_array)
            .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
            .unwrap_or_default();
        for item in &gts {
            self._tolerance(item);
        }
        let sfs: Vec<JsonMap<String, Value>> = self
            .pmi
            .get("surface_finish")
            .and_then(Value::as_array)
            .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
            .unwrap_or_default();
        for item in &sfs {
            self._surface_finish(item);
        }
        let pmi_datums: Vec<JsonMap<String, Value>> = self
            .pmi
            .get("datums")
            .and_then(Value::as_array)
            .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
            .unwrap_or_default();
        for item in &pmi_datums {
            self._datum(item, &mut datums);
        }
        let unresolved: Vec<JsonMap<String, Value>> = self
            .pmi
            .get("unresolved")
            .and_then(Value::as_array)
            .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
            .unwrap_or_default();
        for item in &unresolved {
            let mut issue = JsonMap::new();
            issue.insert(
                "code".to_string(),
                Value::String("pmi_unresolved".to_string()),
            );
            issue.insert(
                "category".to_string(),
                item.get("category").cloned().unwrap_or(Value::Null),
            );
            issue.insert(
                "reason".to_string(),
                item.get("reason").cloned().unwrap_or(Value::Null),
            );
            if let Some(pid) = item
                .get("id")
                .filter(|v| !v.is_null() && v.as_str() != Some(""))
            {
                issue.insert("pmi_id".to_string(), pid.clone());
            }
            self.issues.push(issue);
        }
        self._drop_flat_questions_with_face_pmi();

        // The cap: every PMI-carrying feature stays; plain key features stop at MAX_KEY_FEATURES.
        let mut sorted_keys: Vec<String> = self.key_ids.iter().cloned().collect();
        sorted_keys.sort_by_key(|fid| self.order.get(fid).copied().unwrap_or(usize::MAX));
        let plain_keys: Vec<String> = sorted_keys
            .into_iter()
            .filter(|fid| !self.feature_pmi.contains_key(fid))
            .collect();
        let dropped: BTreeSet<String> = plain_keys.iter().skip(MAX_KEY_FEATURES).cloned().collect();
        if !dropped.is_empty() {
            let mut issue = JsonMap::new();
            issue.insert(
                "code".to_string(),
                Value::String("key_features_truncated".to_string()),
            );
            issue.insert("kept".to_string(), Value::from(MAX_KEY_FEATURES as i64));
            issue.insert("total".to_string(), Value::from(plain_keys.len() as i64));
            self.issues.push(issue);
        }
        let mut listed_set: BTreeSet<String> = self.key_ids.clone();
        for fid in self.feature_pmi.keys() {
            listed_set.insert(fid.clone());
        }
        for fid in &dropped {
            listed_set.remove(fid);
        }
        let mut listed: Vec<String> = listed_set.iter().cloned().collect();
        listed.sort_by_key(|fid| self.order.get(fid).copied().unwrap_or(usize::MAX));
        self._keep_listed_datum_candidates(&listed_set);

        let compact: Vec<Value> = listed
            .iter()
            .filter_map(|fid| {
                let &idx = self.by_id.get(fid)?;
                Some(Value::Object(self._compact(&self.features[idx])))
            })
            .collect();
        let mut questions: Vec<JsonMap<String, Value>> = self
            .questions
            .values()
            .filter(|q| {
                let fid = q.get("feature_id").and_then(Value::as_str).unwrap_or("");
                !dropped.contains(fid)
            })
            .cloned()
            .collect();
        questions.sort_by_key(|q| {
            let fid = q.get("feature_id").and_then(Value::as_str).unwrap_or("");
            self.order.get(fid).copied().unwrap_or(usize::MAX)
        });

        let caps = capabilities.unwrap_or_else(|| vec![PLANAR_FACE_CAPABILITY.to_string()]);
        let mut out = JsonMap::new();
        out.insert("version".to_string(), Value::from(TOLERANCES_VERSION));
        out.insert(
            "capabilities".to_string(),
            Value::Array(caps.into_iter().map(Value::String).collect()),
        );
        out.insert(
            "pmi_source".to_string(),
            Value::String(pmi_source.to_string()),
        );
        out.insert("general".to_string(), Value::Object(self.general.clone()));
        out.insert(
            "datums".to_string(),
            Value::Array(datums.into_iter().map(Value::Object).collect()),
        );
        out.insert("features".to_string(), Value::Array(compact));
        out.insert(
            "questions".to_string(),
            Value::Array(questions.into_iter().map(Value::Object).collect()),
        );
        out.insert(
            "issues".to_string(),
            Value::Array(self.issues.iter().cloned().map(Value::Object).collect()),
        );
        out
    }

    // py: classifier/tolerance_questions.py::_Builder._keep_listed_datum_candidates @ 1e852823b14a
    pub fn _keep_listed_datum_candidates(&mut self, listed: &BTreeSet<String>) {
        let mut to_remove: Vec<String> = Vec::new();
        for (question_id, question) in self.questions.iter_mut() {
            if !question.contains_key("datum_candidates") {
                continue;
            }
            let kept: Vec<Value> = question
                .get("datum_candidates")
                .and_then(Value::as_array)
                .map(|a| {
                    a.iter()
                        .filter(|item| item.as_str().map(|s| listed.contains(s)).unwrap_or(false))
                        .cloned()
                        .collect()
                })
                .unwrap_or_default();
            if kept.is_empty() {
                to_remove.push(question_id.clone());
            } else {
                question.insert("datum_candidates".to_string(), Value::Array(kept));
            }
        }
        for qid in to_remove {
            self.questions.shift_remove(&qid);
        }
    }

    // py: classifier/tolerance_questions.py::_Builder._drop_flat_questions_with_face_pmi @ 7f3bf81fa382
    pub fn _drop_flat_questions_with_face_pmi(&mut self) {
        let mut asked_on_faces: IndexMap<String, BTreeSet<i64>> = IndexMap::new();
        for question in self.questions.values() {
            let fid = question
                .get("feature_id")
                .and_then(Value::as_str)
                .unwrap_or("");
            let Some(&idx) = self.by_id.get(fid) else {
                continue;
            };
            let feature = &self.features[idx];
            // Only PMI asks on face:N; a sheet panel asks its flatness (key or PMI).
            let kind = feature.get("kind").and_then(Value::as_str).unwrap_or("");
            if matches!(kind, "planar_face" | "panel_flatness") {
                let aspect = question
                    .get("aspect")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string();
                let entry = asked_on_faces.entry(aspect).or_default();
                for face_id in json_i64_vec(feature.get("face_ids")) {
                    entry.insert(face_id);
                }
            }
        }
        if asked_on_faces.is_empty() {
            return;
        }
        let mut to_remove: Vec<(String, String, String)> = Vec::new();
        for (question_id, question) in &self.questions {
            let fid = question
                .get("feature_id")
                .and_then(Value::as_str)
                .unwrap_or("");
            let Some(&idx) = self.by_id.get(fid) else {
                continue;
            };
            let feature = &self.features[idx];
            if feature.get("kind").and_then(Value::as_str) != Some("flat_face") {
                continue;
            }
            let aspect = question.get("aspect").and_then(Value::as_str).unwrap_or("");
            if let Some(asked_set) = asked_on_faces.get(aspect) {
                let f_faces = json_i64_vec(feature.get("face_ids"));
                if f_faces.iter().any(|f| asked_set.contains(f)) {
                    to_remove.push((question_id.clone(), fid.to_string(), aspect.to_string()));
                }
            }
        }
        for (qid, fid, aspect) in to_remove {
            self.questions.shift_remove(&qid);
            let k = (fid, aspect);
            if self.question_by_aspect.get(&k).map(String::as_str) == Some(qid.as_str()) {
                self.question_by_aspect.shift_remove(&k);
            }
        }
        let still_asked: BTreeSet<String> = self
            .questions
            .values()
            .filter_map(|q| {
                q.get("feature_id")
                    .and_then(Value::as_str)
                    .map(str::to_string)
            })
            .collect();
        self.key_ids.retain(|fid| {
            let is_flat = self
                .by_id
                .get(fid)
                .and_then(|&idx| self.features[idx].get("kind"))
                .and_then(Value::as_str)
                == Some("flat_face");
            !is_flat || still_asked.contains(fid)
        });
    }

    // py: classifier/tolerance_questions.py::_Builder._compact @ 71fd40496dfd
    pub fn _compact(&self, feature: &JsonMap<String, Value>) -> JsonMap<String, Value> {
        let feature_id = feature
            .get("id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        let edge_ids: Vec<Value> = if feature_id.starts_with("edge:") {
            feature
                .get("edge_ids")
                .and_then(Value::as_array)
                .cloned()
                .unwrap_or_default()
        } else {
            self.feature_edges
                .get(&feature_id)
                .map(|s| s.iter().map(|&id| Value::from(id)).collect())
                .unwrap_or_default()
        };
        let pmi_rows: Vec<Value> = self
            .feature_pmi
            .get(&feature_id)
            .map(|v| v.iter().cloned().map(Value::Object).collect())
            .unwrap_or_default();
        let mut out = JsonMap::new();
        out.insert("id".to_string(), Value::String(feature_id.clone()));
        out.insert(
            "kind".to_string(),
            feature.get("kind").cloned().unwrap_or(Value::Null),
        );
        out.insert(
            "face_ids".to_string(),
            feature
                .get("face_ids")
                .cloned()
                .unwrap_or(Value::Array(vec![])),
        );
        out.insert("edge_ids".to_string(), Value::Array(edge_ids));
        out.insert(
            "nominal".to_string(),
            feature
                .get("nominal")
                .cloned()
                .unwrap_or(Value::Object(JsonMap::new())),
        );
        out.insert(
            "signature".to_string(),
            feature
                .get("signature")
                .cloned()
                .unwrap_or(Value::Object(JsonMap::new())),
        );
        out.insert("pmi".to_string(), Value::Array(pmi_rows));
        out.insert(
            "key".to_string(),
            Value::Bool(self.key_ids.contains(&feature_id)),
        );
        out
    }
}

// py: classifier/tolerance_questions.py::_asked @ f6c4b2da86aa
pub fn _asked(aspect: &str, nominal: Option<f64>) -> bool {
    nominal.is_some() || _FLAT_FACE_ASPECTS.contains(&aspect)
}

// py: classifier/tolerance_questions.py::_split @ dfc97145b79a
pub fn _split(refs: &[String]) -> (Vec<i64>, Vec<i64>) {
    let mut faces: Vec<i64> = Vec::new();
    let mut edges: Vec<i64> = Vec::new();
    for r in refs {
        if let Some(rest) = r.strip_prefix("face:") {
            if let Ok(v) = rest.parse::<i64>() {
                faces.push(v);
            }
        } else if let Some(rest) = r.strip_prefix("edge:") {
            if let Ok(v) = rest.parse::<i64>() {
                edges.push(v);
            }
        }
    }
    (faces, edges)
}

// py: classifier/tolerance_questions.py::_r @ 3e517680d323
pub fn _r(value: Option<f64>) -> Option<f64> {
    let v = value?;
    let rounded = py_round(v, 6);
    Some(if rounded == 0.0 { 0.0 } else { rounded })
}
