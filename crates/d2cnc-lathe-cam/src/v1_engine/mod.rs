//! Uploaded STEP production entry point, using the common 3D stock/NC engine.
//!
//! Verified means computed agreement within Engine C's numerical policy. The
//! fixture-free development simulation and provisional tooling still need prove-out.

use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::sync::Arc;

use d2cnc_classifier::models::{OpaqueShape, StepGeometry};
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{IndexMap, JsonMap, ScError, ScResult, Value};

pub struct TempDirGuard(pub std::path::PathBuf);

impl TempDirGuard {
    pub fn path(&self) -> &std::path::Path {
        &self.0
    }
}

impl Drop for TempDirGuard {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

pub fn temp_dir_guard(prefix: &str) -> ScResult<TempDirGuard> {
    let dir = std::env::temp_dir().join(format!("{prefix}{}", crate::work_dir::unique_tag()));
    std::fs::create_dir_all(&dir).map_err(|e| ScError::RuntimeError(e.to_string()))?;
    Ok(TempDirGuard(dir))
}

impl From<crate::part_grooves::GrooveError> for V1ControlError {
    fn from(exc: crate::part_grooves::GrooveError) -> Self {
        V1ControlError::Error(ScError::ValueError(exc.message))
    }
}

use crate::issue_geometry::GeometryIndex;
use crate::material_regions::SectionModel;
use crate::result_v1::{BLOCKER_CODES, WARNING_CODES};
use crate::section_boolean::Edge;
use crate::tool_inventory::ItemPlan;

pub mod part_01;
pub mod part_02;
pub mod part_03;
pub mod part_04;
pub mod part_05;
pub mod part_06;
pub mod part_07;

pub use part_01::*;
pub use part_02::*;
pub use part_03::*;
pub use part_04::*;
pub use part_05::*;
pub use part_06::*;
pub use part_07::*;

pub const ENGINE_VERSION: &str = "engine-c/v1.24.31";

pub const HANDOFF_KEEP_ASPECTS: &[&str] = &[
    "runout",
    "concentricity",
    "position",
    "circularity",
    "cylindricity",
];

pub const MAX_THREAD_LENGTH_DIAMETERS: f64 = 4.0;
pub const THREAD_EXCLUDING_TAPER_KINDS: &[&str] = &["taper", "taper_bore", "morse_taper"];
pub const THREAD_EVIDENCE_TOL_MM: f64 = 0.05;
pub const THREAD_EXCLUDING_KINDS: &[&str] = &["keyway", "internal_keyway", "flat"];

pub const D2O_TOOL_LIMIT_LISTS: &[&str] = &["stations", "spares", "tool_limits"];
pub const D2O_LIMIT_ROLES: &[&str] = &["drill", "pilot_drill"];
pub const D2O_BAR_FIELDS: &[&str] = &["f_mm", "insert_protrusion_mm"];
pub const D2O_THREAD_FIELDS: &[(&str, &str)] = &[
    ("profile_angle", "profile_angle_deg"),
    ("profile_angle_deg", "profile_angle_deg"),
    ("pitch_range", "pitch_range_mm"),
    ("pitch_range_mm", "pitch_range_mm"),
    ("tip_width", "tip_width_mm"),
    ("tip_width_mm", "tip_width_mm"),
];

pub const PATH_REFERENCE: &str = "imaginary_tip";
pub const COMPENSATION: &str = "G40_engine";
pub const BLADE_ROLES: &[&str] = &[
    "groove_external",
    "groove_internal",
    "groove_face",
    "partoff",
    "parting",
];
pub const GROOVE_ROLES: &[&str] = &["groove_external", "groove_internal", "groove_face"];
pub const PROVISIONAL_SCHEMA: &str = "lathe-cam-provisional/v1";
pub const QUOTE_TURRET_KEYS: &[&str] = &[
    "stations",
    "external_shank_mm",
    "max_boring_bar_od_mm",
    "insert_change_s",
    "tool_side",
];
pub const FAST_QUOTE_ENV: &str = "LATHE_FAST_QUOTE";
pub const FAST_QUOTE_STRATEGIES: &[&str] = &[
    "profile",
    "groove",
    "groove_mouth",
    "face_groove",
    "parting",
    "drilling",
    "pilot_drilling",
    "boring",
    "form_knurl",
    "knurl_prepare",
    "g76",
    "tapping",
    "thread_prepare",
    "thread_chamfer",
];
pub const FAST_QUOTE_BUDGET_S: f64 = 8.0;

pub const REASON_MESSAGES: &[(&str, &str)] = &[
    (
        "parting_reach_insufficient",
        "The parting tool cannot cut deep enough to separate the part from the bar.",
    ),
    ("parting_tool_unresolved", "No parting tool is available."),
    (
        "no_compatible_parting_tool",
        "No parting tool is available for this material.",
    ),
    (
        "parting_holder_enters_bar",
        "The parting tool holder would hit the bar before the cut is complete.",
    ),
    (
        "no_compatible_od_tool",
        "No outside turning tool is available for this material.",
    ),
    (
        "no_compatible_od_finish_tool",
        "No outside finishing tool is available for this material.",
    ),
    (
        "unsupported_geometry",
        "The part has a feature that a lathe cannot make.",
    ),
    (
        "unresolved_geometry",
        "The engine could not read the shape of a turned feature.",
    ),
    (
        "recess_unresolved",
        "The engine cannot plan this inside wall: no end of the part opens to it along the axis.",
    ),
    (
        "section_curve_unresolved",
        "The section of this turned surface is not a line or a circle arc.",
    ),
    (
        "fillet_unresolved",
        "The engine could not read the radius of this fillet.",
    ),
    (
        "no_external_profile",
        "The part has no outside profile to turn.",
    ),
];

/// Contract capabilities reported by Engine C.
pub fn capabilities() -> JsonMap<String, Value> {
    let mut map = JsonMap::new();
    map.insert(
        "posts".to_string(),
        Value::Array(vec![Value::String("syntec_22ta_lathe".to_string())]),
    );
    map.insert(
        "operations".to_string(),
        Value::Array(
            [
                "face",
                "od_rough",
                "od_finish",
                "groove_od",
                "part_off",
                "center_drill",
                "drill",
                "ream",
                "id_rough",
                "id_finish",
                "groove_id",
                "thread_od",
                "thread_id",
            ]
            .iter()
            .map(|s| Value::String((*s).to_string()))
            .collect(),
        ),
    );
    map.insert(
        "thread_standards".to_string(),
        Value::Array(vec![
            Value::String(
                "ISO metric, single-start, right-hand or left-hand, 60-degree".to_string(),
            ),
            Value::String(
                "ISO 2904 trapezoidal (Tr), external, single-start, right-hand or left-hand, 30-degree"
                    .to_string(),
            ),
        ]),
    );
    map.insert(
        "features".to_string(),
        Value::Array(
            [
                "tool_availability_v1",
                "feature_tolerances_v1",
                "provisional_result_v1",
                "hex_stock_v1",
                "d2o_tool_limits_v1",
                "issue_geometry_v1",
                "view_2d_v1",
                "tailstock_v1",
                "section_profile_v1",
                "fast_quote_check_v1",
                "dynamic_tool_assemblies_v1",
                "sawn_blank_v1",
                "second_setup_v1",
                "plate_blank_v1",
                "trapezoidal_thread_v1",
                "relief_groove_v1",
                "tool_catalogue_v1",
                "centre_hole_standard_v1",
                "left_hand_thread_v1",
                "machine_sockets_v1",
                "d2o_tool_categories_v1",
                "modeled_thread_v1",
                "thread_profile_standard_v1",
                "relief_standard_v1",
                "milling_feature_kinds_v1",
                "hex_section_turning_v1",
                "eccentric_disc_v1",
                "worm_profile_standard_v1",
                "thread_offer_evidence_v1",
                "interrupted_thread_v1",
                "modeled_thread_second_setup_v1",
                "turning_target_volume_v1",
                "modeled_thread_setup2_v1",
                "tap_drill_depth_v1",
                "thread_run_in_speed_v1",
                "drill_point_bottom_v1",
                "metric_thread_runout_groove_v1",
                "tool_corner_radius_gap_v1",
                "view_2d_second_setup_v1",
                "material_hardness_v1",
                "thread_profile_trapezoidal_v1",
                "thread_suggestion_v1",
                "chuck_jaw_clearance_v1",
                "collision_detail_v1",
                "setup_verification_v1",
                "as_made_v1",
                "path_reference_v1",
                "tool_side_v1",
                "machine_layout_v1",
            ]
            .iter()
            .map(|s| Value::String((*s).to_string()))
            .collect(),
        ),
    );
    map
}

/// Look up registered blocker message text.
pub fn blocker_message(code: &str) -> Option<&'static str> {
    BLOCKER_CODES
        .iter()
        .find(|(k, _)| *k == code)
        .map(|(_, v)| *v)
}

/// Look up registered warning message text.
pub fn warning_message(code: &str) -> Option<&'static str> {
    WARNING_CODES
        .iter()
        .find(|(k, _)| *k == code)
        .map(|(_, v)| *v)
}

/// Look up detailed reason message text.
pub fn reason_message(code: &str) -> Option<&'static str> {
    REASON_MESSAGES
        .iter()
        .find(|(k, _)| *k == code)
        .map(|(_, v)| *v)
}

/// No centre drill of the pilot of the free-end centre hole in this tool tier.
#[derive(Debug, Clone)]
pub struct _CentreDrillMissing {
    pub pilot: f64,
}

/// Structured error returned by `_turning_target_3d` / `_turning_target` carrying Python attributes.
#[derive(Debug, Clone)]
pub struct TargetUnresolvedError {
    pub message: String,
    pub feature_ids: Vec<String>,
    pub reason: Option<String>,
    pub values: Option<JsonMap<String, Value>>,
}

impl TargetUnresolvedError {
    pub fn simple(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
            feature_ids: Vec::new(),
            reason: None,
            values: None,
        }
    }
}

impl From<ScError> for TargetUnresolvedError {
    fn from(err: ScError) -> Self {
        Self::simple(err.message().to_string())
    }
}

/// Special control-flow signals used by `run_v1_provisional` and `lathe_cam::feasibility`.
#[derive(Debug)]
pub enum V1ControlError {
    /// Raised when `run_v1_provisional` stops `_run` at the `"simulate"` stage.
    PlanOnlyDone,
    /// Raised when `DECIDED` callback captures the decision snapshot and terminates `_run`.
    Decided,
    /// Timeout error that must propagate out of `_run` / `_run_once`.
    Timeout(String),
    /// Standard runtime error.
    Error(ScError),
}

impl From<ScError> for V1ControlError {
    fn from(err: ScError) -> Self {
        V1ControlError::Error(err)
    }
}

/// Result of `_turning_target_3d`: the STEP geometry plus optional `z_bands` metadata.
#[derive(Clone)]
pub struct TurningTarget3d {
    pub geometry: StepGeometry,
    pub z_bands: Option<Vec<JsonMap<String, Value>>>,
}

/// Axis detection tuple `(origin, direction, source)`.
pub type FoundAxis = ((f64, f64, f64), (f64, f64, f64), String);

/// Cache shared across tool-tier runs and setup-2 runs of one job.
#[derive(Default)]
pub struct V1Cache {
    pub geometry: Option<StepGeometry>,
    pub canonical: HashMap<(String, String, bool), (StepGeometry, JsonMap<String, Value>)>,
    pub modeled_threads: HashMap<(String, String, String, bool, bool), JsonMap<String, Value>>,
    pub turning_target: HashMap<(String, String, String, String), StepGeometry>,
    pub turning_target_flip:
        HashMap<(String, String), (StepGeometry, [f64; 4])>,
    pub machine_profiles:
        HashMap<(String, Option<i64>), (JsonMap<String, Value>, JsonMap<String, Value>, Vec<Value>)>,
}

/// Native as-made state kept in side-channel alongside JSON `result`.
#[derive(Clone)]
pub struct AsMadeState {
    pub geometry: StepGeometry,
    pub frame: JsonMap<String, Value>,
    pub loops: Vec<Vec<Edge>>,
}

/// Side-channel holding native Rust objects that Python stashed in `result["_..."]` or `planned["item_plan"]`.
#[derive(Default)]
pub struct RunSideState {
    pub as_made: Option<AsMadeState>,
    pub as_made_hole: bool,
    pub view_2d: Option<JsonMap<String, Value>>,
    pub view_2d_second: Option<JsonMap<String, Value>>,
    pub stock_routes: Option<Vec<JsonMap<String, Value>>>,
    pub handoffs: Vec<JsonMap<String, Value>>,
    pub jaw_restart_mm: Option<f64>,
    pub item_plan: Option<ItemPlan>,
    pub item_plan_insert_codes: IndexMap<String, Option<String>>,
    pub setup2_as_made_loops: Vec<Vec<Edge>>,
}

/// Split state passed from setup 1 to setup 2 (for both back-end zones and sawn/plate slices).
#[derive(Clone)]
pub struct SplitState {
    pub kind: String,
    pub zones: Vec<JsonMap<String, Value>>,
    pub zone: Option<JsonMap<String, Value>>,
    pub bore_zones: Vec<JsonMap<String, Value>>,
    pub outside: Option<JsonMap<String, Value>>,
    pub grip: JsonMap<String, Value>,
    pub limits: JsonMap<String, Value>,
    pub geometry: StepGeometry,
    pub section: SectionModel,
    pub features: Vec<JsonMap<String, Value>>,
    pub final_features: Vec<JsonMap<String, Value>>,
    pub final_geometry: Option<StepGeometry>,
    pub setup1_target: Option<(StepGeometry, SectionModel)>,
    pub sawn: Option<JsonMap<String, Value>>,
    pub layout: Option<JsonMap<String, Value>>,
    pub planning_fill: Vec<Vec<(f64, f64)>>,
    pub setup1_grip: Option<JsonMap<String, Value>>,
    pub setup1_grip_check: Option<JsonMap<String, Value>>,
    pub hex_geometry: Option<JsonMap<String, Value>>,
    pub found: Option<FoundAxis>,
    pub holes: Vec<JsonMap<String, Value>>,
    pub setup2_threads: BTreeSet<String>,
    pub reverse: bool,
    pub face_rows: Vec<(JsonMap<String, Value>, Vec<i64>)>,
    pub part_changes: Vec<JsonMap<String, Value>>,
    pub centre_hole: Option<Vec<(f64, f64)>>,
    pub setup1_drilled_radius_mm: Option<f64>,
}

/// Input bundle passed as `second` to `_run` for setup 2 of a split part.
#[derive(Clone)]
pub struct SecondSetupInput {
    pub found: FoundAxis,
    pub reverse: bool,
    pub program_offset: i64,
    pub op_offset: usize,
    pub stock: JsonMap<String, Value>,
    pub stock_row: JsonMap<String, Value>,
    pub grip: JsonMap<String, Value>,
    pub grip_check: Option<JsonMap<String, Value>>,
    pub length_mm: f64,
    pub planning_fill: Vec<Vec<(f64, f64)>>,
    pub zone: Option<JsonMap<String, Value>>,
    pub zones: Vec<JsonMap<String, Value>>,
    pub bore_zones: Vec<JsonMap<String, Value>>,
    pub outside: Option<JsonMap<String, Value>>,
    pub sawn_layout: Option<JsonMap<String, Value>>,
    pub part_changes: Vec<JsonMap<String, Value>>,
    pub modeled_threads: BTreeSet<String>,
    pub carried_thread_zones: Vec<JsonMap<String, Value>>,
    pub as_made_loops: Vec<Vec<Edge>>,
    pub features: IndexMap<String, JsonMap<String, Value>>,
}

/// Output of `_tailstock_targets`.
#[derive(Clone)]
pub struct TailstockTargets {
    pub geometry: Option<StepGeometry>,
    pub section: Option<SectionModel>,
    pub features: Option<Vec<JsonMap<String, Value>>>,
    pub planning_geometry: Option<StepGeometry>,
    pub aligned: Vec<JsonMap<String, Value>>,
    pub missing: Vec<JsonMap<String, Value>>,
}

/// Output of `_second_setup_work`.
#[derive(Clone)]
pub struct SecondSetupWork {
    pub planning_geometry: StepGeometry,
    pub features: Vec<JsonMap<String, Value>>,
    pub target: StepGeometry,
    pub planned_ids: BTreeSet<String>,
}

/// Snapshot captured at the `DECIDED` hook point inside `_run` for `lathe_cam::feasibility`.
pub struct DecidedSnapshot {
    pub result: JsonMap<String, Value>,
    pub planned: JsonMap<String, Value>,
    pub common_request: JsonMap<String, Value>,
    pub features: Vec<JsonMap<String, Value>>,
    pub feature_map: IndexMap<String, JsonMap<String, Value>>,
    pub inherited_ids: BTreeSet<String>,
    pub tail: JsonMap<String, Value>,
    pub threads: Vec<JsonMap<String, Value>>,
    pub knurls: Vec<JsonMap<String, Value>>,
    pub nonturning: Vec<JsonMap<String, Value>>,
    pub hex_geometry: Option<JsonMap<String, Value>>,
    pub split: Option<SplitState>,
    pub work: Option<SecondSetupWork>,
    pub second: Option<SecondSetupInput>,
    pub machine: JsonMap<String, Value>,
    pub config: JsonMap<String, Value>,
    pub material_spec: Value,
    pub modeled_relief_aliases: IndexMap<String, String>,
    pub target_volume: Option<f64>,
    pub geometry: StepGeometry,
    pub planning_geometry: Option<StepGeometry>,
    pub original_geometry: StepGeometry,
    pub request: JsonMap<String, Value>,
    pub max_tier: Option<i64>,
}

/// Stored geometry index for issue geometry attachment after `_run` finishes.
pub struct OwnedGeometryIndex {
    pub geometry: StepGeometry,
    pub face_features_rows: Vec<JsonMap<String, Value>>,
    pub sections: Vec<(SectionModel, Vec<JsonMap<String, Value>>)>,
}

impl OwnedGeometryIndex {
    pub fn new(geometry: StepGeometry) -> Self {
        Self {
            geometry,
            face_features_rows: Vec::new(),
            sections: Vec::new(),
        }
    }

    pub fn attach_to(&self, result: &mut JsonMap<String, Value>) {
        let mut idx = GeometryIndex::__init__(&self.geometry);
        if !self.face_features_rows.is_empty() {
            idx.add_face_features(&self.face_features_rows);
        }
        for (sec, feats) in &self.sections {
            idx.add_section(sec, feats);
        }
        idx.attach(result);
    }
}

/// Options struct for `_run` / `_run_once`.
pub struct RunOptions<'a> {
    pub max_tier: Option<i64>,
    pub cache: Option<&'a mut V1Cache>,
    pub second: Option<&'a mut SecondSetupInput>,
    pub handoff: Vec<JsonMap<String, Value>>,
    pub reverse: bool,
    pub jaw_clearance: f64,
    pub deadline: Option<std::time::Instant>,
}

impl Default for RunOptions<'_> {
    fn default() -> Self {
        Self {
            max_tier: None,
            cache: None,
            second: None,
            handoff: Vec::new(),
            reverse: false,
            jaw_clearance: 0.0,
            deadline: None,
        }
    }
}

// ---------------------------------------------------------------------------
// Thread-local ContextVar equivalents: _SKIPPED_ROUTES and DECIDED
// ---------------------------------------------------------------------------

type DecidedHook = Box<dyn FnMut(DecidedSnapshot)>;

thread_local! {
    static SKIPPED_ROUTES: RefCell<BTreeSet<String>> = const { RefCell::new(BTreeSet::new()) };
    static DECIDED_HOOK: RefCell<Option<DecidedHook>> = RefCell::new(None);
}

/// Read the current thread-local `_SKIPPED_ROUTES` set.
pub fn current_skipped_routes() -> BTreeSet<String> {
    SKIPPED_ROUTES.with(|cell| cell.borrow().clone())
}

/// Execute `f` with `_SKIPPED_ROUTES` temporarily set to `routes` (restored on exit/panic).
pub fn with_skipped_routes<R>(routes: BTreeSet<String>, f: impl FnOnce() -> R) -> R {
    struct Guard(BTreeSet<String>);
    impl Drop for Guard {
        fn drop(&mut self) {
            SKIPPED_ROUTES.with(|cell| {
                *cell.borrow_mut() = std::mem::take(&mut self.0);
            });
        }
    }
    let prev = SKIPPED_ROUTES.with(|cell| std::mem::replace(&mut *cell.borrow_mut(), routes));
    let _guard = Guard(prev);
    f()
}

/// Check whether a `DECIDED` callback is installed on this thread.
pub fn has_decided_hook() -> bool {
    DECIDED_HOOK.with(|cell| cell.borrow().is_some())
}

/// Invoke the installed `DECIDED` callback if present; returns true if triggered.
pub fn fire_decided_hook(snapshot: DecidedSnapshot) -> bool {
    let mut hook_opt = DECIDED_HOOK.with(|cell| cell.borrow_mut().take());
    if let Some(mut hook) = hook_opt.take() {
        hook(snapshot);
        DECIDED_HOOK.with(|cell| {
            *cell.borrow_mut() = Some(hook);
        });
        true
    } else {
        false
    }
}

/// Execute `f` with a `DECIDED` callback installed (restored on exit/panic).
pub fn with_decided_hook<R>(
    hook: impl FnMut(DecidedSnapshot) + 'static,
    f: impl FnOnce() -> R,
) -> R {
    struct Guard(Option<DecidedHook>);
    impl Drop for Guard {
        fn drop(&mut self) {
            DECIDED_HOOK.with(|cell| {
                *cell.borrow_mut() = self.0.take();
            });
        }
    }
    let prev = DECIDED_HOOK.with(|cell| cell.borrow_mut().replace(Box::new(hook)));
    let _guard = Guard(prev);
    f()
}

// ---------------------------------------------------------------------------
// Shared JSON / geometry helpers
// ---------------------------------------------------------------------------

pub(crate) fn val_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
}

pub(crate) fn val_i64_strict(v: Option<&Value>) -> Option<i64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_i64()
}

pub(crate) fn val_is_num(v: Option<&Value>) -> bool {
    val_f64(v).is_some()
}

/// `result.setdefault("_handoffs", []).append(dict(item["handoff"]))` (v1_engine._planning_blockers): Rust keeps the
/// hand-offs in `RunSideState.handoffs`; the feasibility check reads them from the result, as Python does.
pub(crate) fn put_handoffs(
    result: &mut JsonMap<String, Value>,
    handoffs: &[JsonMap<String, Value>],
) {
    if handoffs.is_empty() {
        return;
    }
    let entry = result
        .entry("_handoffs".to_string())
        .or_insert_with(|| Value::Array(Vec::new()));
    if let Some(arr) = entry.as_array_mut() {
        arr.extend(handoffs.iter().cloned().map(Value::Object));
    }
}

pub(crate) fn fmt_g(value: f64) -> String {
    // Python f"{value:g}": 6 significant digits (237.655212 -> "237.655").
    sc_py::py_format("g", sc_py::PyFormatValue::Float(value)).unwrap_or_else(|_| format!("{value}"))
}

pub(crate) fn extract_shape(geometry: &StepGeometry) -> ScResult<&TopoDS_Shape> {
    geometry
        .shape
        .as_ref()
        .and_then(|o| o.0.downcast_ref::<TopoDS_Shape>())
        .ok_or_else(|| ScError::ValueError("geometry has no TopoDS_Shape".to_string()))
}

pub(crate) fn wrap_shape(shape: TopoDS_Shape) -> Option<OpaqueShape> {
    Some(OpaqueShape(Arc::new(shape)))
}

pub(crate) fn points_zr_of(feature: &JsonMap<String, Value>) -> Vec<(f64, f64)> {
    feature
        .get("points_zr")
        .and_then(|v| v.as_array())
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

pub(crate) fn push_json_array_item(map: &mut JsonMap<String, Value>, key: &str, item: Value) {
    let entry = map
        .entry(key.to_string())
        .or_insert_with(|| Value::Array(Vec::new()));
    if let Value::Array(arr) = entry {
        arr.push(item);
    }
}

pub(crate) fn get_array_of_maps(
    map: &JsonMap<String, Value>,
    key: &str,
) -> Vec<JsonMap<String, Value>> {
    map.get(key)
        .and_then(|v| v.as_array())
        .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default()
}

pub(crate) fn vec_of_maps_to_value(items: &[JsonMap<String, Value>]) -> Value {
    Value::Array(items.iter().cloned().map(Value::Object).collect())
}

pub(crate) fn string_list_from_value(v: Option<&Value>) -> Vec<String> {
    v.and_then(|x| x.as_array())
        .map(|arr| {
            arr.iter()
                .filter_map(|i| i.as_str().map(|s| s.to_string()))
                .collect()
        })
        .unwrap_or_default()
}

pub(crate) fn i64_list_from_value(v: Option<&Value>) -> Vec<i64> {
    v.and_then(|x| x.as_array())
        .map(|arr| arr.iter().filter_map(|i| i.as_i64()).collect())
        .unwrap_or_default()
}

pub(crate) fn map_to_f64_pair(v: &Value) -> Option<(f64, f64)> {
    let arr = v.as_array()?;
    if arr.len() < 2 {
        return None;
    }
    Some((arr[0].as_f64()?, arr[1].as_f64()?))
}

pub(crate) fn canonical_json_str(value: &Value) -> String {
    sc_py::py_json_dumps(value, true, None, false)
}

pub(crate) fn btreemap_to_indexmap<K: Clone + Eq + std::hash::Hash, V: Clone>(
    src: &BTreeMap<K, V>,
) -> IndexMap<K, V> {
    src.iter().map(|(k, v)| (k.clone(), v.clone())).collect()
}
