//! Pilot drilling and finite-tool internal turning on the upload route.
//! Ported 1:1 from `lathe_cam/axial_holes.py`.

use std::collections::BTreeSet;
use std::fmt;
use std::sync::OnceLock;

use sc_py::{py_format, JsonMap, PyFormatValue, ScError, ScResult, Value};

pub const BORING_ALLOWANCE_MM: f64 = 0.5;
pub const BREAK_THROUGH_MM: f64 = 1.0;
pub const TOLERANCE_GRADES: [&str; 3] = ["standard", "precision", "high_precision"];
pub const REAMING_ALLOWANCE_MM: f64 = 0.2;
// A drawn drill point matches a drill when the two point lengths differ by no more than this (ISO 2768-f, lengths up
// to 6 mm). CAD often rounds the cone length: a 5 mm hole drawn with a 1.5 mm cone is 118.07 degrees (PT-008592).
pub const POINT_LENGTH_MATCH_MM: f64 = 0.05;

// py: lathe_cam/axial_holes.py::point_matches @ 048c70752dfd
pub fn point_matches(diameter: f64, drawn_angle: f64, drill_angle: f64) -> bool {
    // True when a drill of `drill_angle` makes the drawn cone of `drawn_angle` on `diameter` within
    // `POINT_LENGTH_MATCH_MM` of point length.
    if !(0.0 < drawn_angle && drawn_angle < 180.0 && 0.0 < drill_angle && drill_angle < 180.0) {
        return (drawn_angle - drill_angle).abs() <= 1e-5;
    }
    let length = |a: f64| diameter / 2.0 / (a / 2.0).to_radians().tan();
    (length(drawn_angle) - length(drill_angle)).abs() <= POINT_LENGTH_MATCH_MM + 1e-9
}

// py: lathe_cam/axial_holes.py::_point_end @ 9bddc1ca173b
pub fn _point_end(
    cone: &JsonMap<String, Value>,
    diameter: f64,
    drawn_angle: f64,
    drill_angle: f64,
) -> f64 {
    // Z where the drill reaches full diameter so that its point stays inside the drawn cone: the drawn cone top, or
    // higher by the extra length of a longer drill point (`point_matches`, PT-008592).
    let length = |a: f64| {
        if a >= 180.0 {
            0.0
        } else {
            diameter / 2.0 / (a / 2.0).to_radians().tan()
        }
    };
    let z1 = cone
        .get("z1_mm")
        .and_then(|v| {
            if v.is_boolean() {
                None
            } else {
                v.as_f64()
                    .or_else(|| v.as_i64().map(|i| i as f64))
                    .or_else(|| v.as_u64().map(|u| u as f64))
            }
        })
        .unwrap_or(0.0);
    z1 + (length(drill_angle) - length(drawn_angle)).max(0.0)
}
pub const FLAT_FINISH_STOCK_MM: f64 = 0.25;
pub const FLAT_FINISH_FEED_FACTOR: f64 = 0.5;
pub const HOLE_ENTRY_CLEARANCE_MM: f64 = 2.0;
pub const SPOT_ENTRY_CLEARANCE_MM: f64 = HOLE_ENTRY_CLEARANCE_MM;
pub const MIN_SPOT_DEPTH_MM: f64 = 0.5;
pub const CENTRE_PILOT_MATCH_MM: f64 = 0.05;
pub const TAPER_REAM_STOCK_MM: f64 = 0.15;
pub const TAPER_STEP_MM: f64 = 0.5;
pub const TAPER_REAM_MAX_FEED: f64 = 0.15;

/// An incomplete hole plan cannot produce motion.
#[derive(Debug, Clone)]
pub struct HolePlanningError {
    pub blockers: Vec<JsonMap<String, Value>>,
    pub message: String,
}

impl fmt::Display for HolePlanningError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for HolePlanningError {}

impl From<HolePlanningError> for ScError {
    fn from(err: HolePlanningError) -> Self {
        ScError::ValueError(err.message)
    }
}

#[derive(Debug, Clone)]
pub enum HoleOperationsError {
    Planning(HolePlanningError),
    Other(ScError),
}

impl From<ScError> for HoleOperationsError {
    fn from(err: ScError) -> Self {
        Self::Other(err)
    }
}

impl From<HolePlanningError> for HoleOperationsError {
    fn from(err: HolePlanningError) -> Self {
        Self::Planning(err)
    }
}

impl From<HoleOperationsError> for ScError {
    fn from(err: HoleOperationsError) -> Self {
        match err {
            HoleOperationsError::Planning(p) => p.into(),
            HoleOperationsError::Other(o) => o,
        }
    }
}

pub type CandidatesFn = fn(
    &JsonMap<String, Value>,
    &JsonMap<String, Value>,
    &str,
    &Value,
) -> ScResult<Vec<JsonMap<String, Value>>>;
pub type QuantityFn = fn(&JsonMap<String, Value>, &str) -> Option<Value>;
pub type GrooveOwnedFn = fn(&[JsonMap<String, Value>]) -> BTreeSet<String>;
pub type CuttingPolygonFn = fn(&JsonMap<String, Value>, &str) -> ScResult<Vec<(f64, f64)>>;

#[derive(Clone, Copy)]
pub struct UploadedTurningHoleHooks {
    pub candidates: CandidatesFn,
    pub quantity: QuantityFn,
    pub groove_owned: GrooveOwnedFn,
    pub cutting_polygon: CuttingPolygonFn,
}

static UPLOADED_TURNING_HOLE_HOOKS: OnceLock<UploadedTurningHoleHooks> = OnceLock::new();

pub fn register_uploaded_turning_hole_hooks(hooks: UploadedTurningHoleHooks) {
    let _ = UPLOADED_TURNING_HOLE_HOOKS.set(hooks);
}

pub(crate) fn candidates_hook(
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    role: &str,
    material: &Value,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let hooks = UPLOADED_TURNING_HOLE_HOOKS.get().ok_or_else(|| {
        ScError::RuntimeError(
            "axial_holes: uploaded_turning hooks not registered (call register_uploaded_turning_hole_hooks)"
                .to_string(),
        )
    })?;
    (hooks.candidates)(config, machine, role, material)
}

pub(crate) fn q_val(tool: &JsonMap<String, Value>, name: &str) -> Option<Value> {
    if let Some(hooks) = UPLOADED_TURNING_HOLE_HOOKS.get() {
        return (hooks.quantity)(tool, name);
    }
    let q = tool
        .get("quantities")
        .and_then(Value::as_object)
        .and_then(|qs| qs.get(name))
        .and_then(Value::as_object)?;
    let state = q.get("state").and_then(Value::as_str).unwrap_or("");
    if !matches!(state, "assumed" | "measured" | "verified") {
        return None;
    }
    let val = q.get("value")?;
    if val.is_null() {
        None
    } else {
        Some(val.clone())
    }
}

pub(crate) fn q_f64(tool: &JsonMap<String, Value>, name: &str) -> Option<f64> {
    let v = q_val(tool, name)?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64().filter(|f| f.is_finite())
}

pub(crate) fn groove_owned_hook(features: &[JsonMap<String, Value>]) -> BTreeSet<String> {
    if let Some(hooks) = UPLOADED_TURNING_HOLE_HOOKS.get() {
        return (hooks.groove_owned)(features);
    }
    let mut groove_edges: BTreeSet<String> = BTreeSet::new();
    for f in features {
        if f.get("kind").and_then(Value::as_str) == Some("groove") {
            for e in source_edges_vec(f) {
                groove_edges.insert(e);
            }
        }
    }
    let mut owned = BTreeSet::new();
    for f in features {
        if f.get("kind").and_then(Value::as_str) != Some("groove")
            && source_edges_vec(f).iter().any(|e| groove_edges.contains(e))
        {
            owned.insert(feature_id_str(f));
        }
    }
    owned
}

pub(crate) fn cutting_polygon_hook(
    tool: &JsonMap<String, Value>,
    role: &str,
) -> ScResult<Vec<(f64, f64)>> {
    let hooks = UPLOADED_TURNING_HOLE_HOOKS.get().ok_or_else(|| {
        ScError::RuntimeError(
            "axial_holes: uploaded_turning hooks not registered (call register_uploaded_turning_hole_hooks)"
                .to_string(),
        )
    })?;
    (hooks.cutting_polygon)(tool, role)
}

pub(crate) fn val_is_truthy(v: Option<&Value>) -> bool {
    match v {
        None | Some(Value::Null) => false,
        Some(Value::Bool(b)) => *b,
        Some(Value::Number(n)) => n.as_f64().is_some_and(|f| f != 0.0),
        Some(Value::String(s)) => !s.is_empty(),
        Some(Value::Array(a)) => !a.is_empty(),
        Some(Value::Object(m)) => !m.is_empty(),
    }
}

pub(crate) fn opt_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64().filter(|f| f.is_finite())
}

pub(crate) fn req_f64(m: &JsonMap<String, Value>, key: &str) -> ScResult<f64> {
    opt_f64(m.get(key)).ok_or_else(|| ScError::KeyError(key.to_string()))
}

pub(crate) fn feature_id_str(feature: &JsonMap<String, Value>) -> String {
    feature
        .get("feature_id")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_string()
}

pub(crate) fn points_zr(feature: &JsonMap<String, Value>) -> Vec<(f64, f64)> {
    let Some(arr) = feature.get("points_zr").and_then(Value::as_array) else {
        return Vec::new();
    };
    let mut out = Vec::with_capacity(arr.len());
    for item in arr {
        if let Some(pair) = item.as_array() {
            if pair.len() == 2 {
                if let (Some(z), Some(r)) = (opt_f64(pair.first()), opt_f64(pair.get(1))) {
                    out.push((z, r));
                }
            }
        }
    }
    out
}

pub(crate) fn source_edges_vec(feature: &JsonMap<String, Value>) -> Vec<String> {
    feature
        .get("source_edges")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(Value::as_str)
                .map(String::from)
                .collect()
        })
        .unwrap_or_default()
}

pub(crate) fn openings_vec(feature: &JsonMap<String, Value>) -> Vec<i64> {
    feature
        .get("openings")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(Value::as_i64).collect())
        .unwrap_or_default()
}

pub(crate) fn fmt_g(v: f64) -> String {
    py_format("g", PyFormatValue::Float(v)).unwrap_or_else(|_| format!("{v}"))
}

pub(crate) fn dist2(a: (f64, f64), b: (f64, f64)) -> f64 {
    sc_py::py_hypot(a.0 - b.0, a.1 - b.1)
}

pub(crate) fn parse_poly_pairs(v: Option<&Value>) -> Option<Vec<(f64, f64)>> {
    let arr = v?.as_array()?;
    let mut out = Vec::with_capacity(arr.len());
    for item in arr {
        let pair = item.as_array()?;
        if pair.len() != 2 {
            return None;
        }
        out.push((opt_f64(pair.first())?, opt_f64(pair.get(1))?));
    }
    Some(out)
}

pub(crate) fn unique_ids(features: &[JsonMap<String, Value>]) -> Vec<Value> {
    let mut seen: BTreeSet<String> = BTreeSet::new();
    let mut out: Vec<Value> = Vec::new();
    for f in features {
        let id = feature_id_str(f);
        if seen.insert(id.clone()) {
            out.push(Value::String(id));
        }
    }
    out
}

pub mod part_01;
pub mod part_02;
pub mod part_03;

pub use part_01::*;
pub use part_02::*;
pub use part_03::*;
