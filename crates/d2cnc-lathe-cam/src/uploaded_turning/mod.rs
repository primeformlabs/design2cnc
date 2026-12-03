//! Uploaded STEP turning workflow for the supported TL460 inventory.
//!
//! Tool numbers that the catalogue does not establish are stored as provisional
//! assumptions. They are configurable, they are not measurements, and they do not
//! make the physical machine ready. The v1 engine adds confirmed ISO metric threads.
//! Modeled helices and milling remain outside this upload planner.

use std::collections::BTreeSet;
use std::sync::OnceLock;

use d2cnc_classifier::models::StepGeometry;
use sc_py::{JsonMap, ScError, ScResult, Value};

pub mod part_01;
pub mod part_02;
pub mod part_03;

pub use part_01::*;
pub use part_02::*;
pub use part_03::*;

pub const SCHEMA: &str = "tl460-uploaded-turning/v1";
pub const _BASIS: &str = "provisional_development_assumption";
pub const _SOURCE: &str = "provisional TL460 development configuration; not a shop measurement";

// The entry bore of an internal grooving bar without a stated minimum bore: the bar diameter plus this value.
pub const GROOVE_BAR_BORE_CLEARANCE_MM: f64 = 4.0;
// The bar body of an internal grooving bar stays this far inside the bore wall at its full groove depth.
pub const GROOVE_BAR_WALL_CLEARANCE_MM: f64 = 0.5;
// In its minimum bore the bar travels with the tip 0.1 mm inside the wall (the groove approach radius): its
// opposite side keeps 0.1 mm more from the opposite wall.
pub const GROOVE_BAR_ENTRY_MARGIN_MM: f64 = 0.2;

pub const _OD_ROLES: [&str; 4] = ["od_rough", "od_profile", "od_finish", "face"];
pub const _REFUSED: [&str; 6] = ["screw_evidence", "thread", "flat", "slot", "pocket", "hole"];
pub const FACE_GROOVE_MOUTH_MAX_MM: f64 = 1.5;
pub const PARTING_BORE_OVERLAP_MM: f64 = 0.5;
pub const CLEANUP_WINDOW_MARGIN_MM: f64 = 1.0;
pub const ISO_5608_F1_MM: [(i64, f64); 4] = [(16, 20.0), (20, 25.0), (25, 32.0), (32, 40.0)];
pub const ISO_5608_F1_STYLES: [&str; 3] = ["J", "L", "U"];

pub enum HoleOpsError {
    HolePlanning(Vec<JsonMap<String, Value>>),
    Other(ScError),
}

pub type SelectHoleToolsResult = (
    JsonMap<String, Value>,
    Vec<JsonMap<String, Value>>,
    Option<JsonMap<String, Value>>,
);

#[derive(Clone, Copy)]
pub struct UploadedTurningAxialHolesHooks {
    pub axial_profile_blockers: fn(&[JsonMap<String, Value>]) -> Vec<JsonMap<String, Value>>,
    pub second_setup_blocker:
        fn(&[String], Option<&JsonMap<String, Value>>) -> JsonMap<String, Value>,
    pub internal_walls: fn(&[JsonMap<String, Value>]) -> BTreeSet<String>,
    pub select_hole_tools: fn(
        &[JsonMap<String, Value>],
        &JsonMap<String, Value>,
        &JsonMap<String, Value>,
        &Value,
        f64,
        &str,
        Option<&JsonMap<String, Value>>,
        Option<&str>,
        Option<f64>,
    ) -> ScResult<SelectHoleToolsResult>,
    pub step_corner_specs:
        fn(
            &[JsonMap<String, Value>],
            &JsonMap<String, Value>,
            &JsonMap<String, Value>,
            &JsonMap<String, Value>,
            f64,
            bool,
        ) -> ScResult<(Vec<JsonMap<String, Value>>, Vec<JsonMap<String, Value>>)>,
    pub hole_operations: fn(
        &[JsonMap<String, Value>],
        &JsonMap<String, Value>,
        Option<&JsonMap<String, Value>>,
        &JsonMap<String, Value>,
        &JsonMap<String, Value>,
    ) -> Result<Vec<JsonMap<String, Value>>, HoleOpsError>,
    pub reamer_cutting_polygon: fn(&JsonMap<String, Value>) -> ScResult<Vec<[f64; 2]>>,
    pub taper_reamer_polygon: fn(&JsonMap<String, Value>) -> ScResult<Vec<[f64; 2]>>,
}

pub type RunCommonPipelineFn =
    fn(&StepGeometry, &JsonMap<String, Value>, bool) -> ScResult<JsonMap<String, Value>>;

static AXIAL_HOLES_HOOKS: OnceLock<UploadedTurningAxialHolesHooks> = OnceLock::new();
static RUN_COMMON_PIPELINE_HOOK: OnceLock<RunCommonPipelineFn> = OnceLock::new();

pub fn register_axial_holes_hooks(hooks: UploadedTurningAxialHolesHooks) {
    let _ = AXIAL_HOLES_HOOKS.set(hooks);
}

pub fn register_run_common_pipeline(func: RunCommonPipelineFn) {
    let _ = RUN_COMMON_PIPELINE_HOOK.set(func);
}

pub(crate) fn axial_hooks() -> ScResult<UploadedTurningAxialHolesHooks> {
    AXIAL_HOLES_HOOKS.get().copied().ok_or_else(|| {
        ScError::RuntimeError("uploaded_turning axial_holes hooks not registered".to_string())
    })
}

pub(crate) fn common_pipeline_hook() -> ScResult<RunCommonPipelineFn> {
    RUN_COMMON_PIPELINE_HOOK.get().copied().ok_or_else(|| {
        ScError::RuntimeError(
            "uploaded_turning run_common_pipeline hook not registered".to_string(),
        )
    })
}

pub(crate) fn provisional_defaults() -> Vec<(&'static str, Value)> {
    vec![
        ("projection_mm", Value::from(32.0)),
        ("reach_mm", Value::from(32.0)),
        ("centre_height_mm", Value::from(0.0)),
        ("reference_point", Value::String("nose_centre".to_string())),
        ("x_offset_mm", Value::from(0.0)),
        ("z_offset_mm", Value::from(0.0)),
        ("stock_allowance_mm", Value::from(2.0)),
        ("radial_clearance_mm", Value::from(6.0)),
        ("axial_clearance_mm", Value::from(12.0)),
        ("feed_mm_rev", Value::from(0.2)),
        ("rpm", Value::from(400.0)),
        ("radial_step_mm", Value::from(1.5)),
        ("max_groove_depth_mm", Value::from(4.0)),
        ("min_bore_clearance_mm", Value::from(2.0)),
        ("drill_point_angle_deg", Value::from(140.0)),
        ("drill_max_depth_mm", Value::from(40.0)),
        ("parting_reach_mm", Value::from(25.0)),
        ("bore_reach_mm", Value::from(80.0)),
        ("maximum_doc_mm", Value::from(2.0)),
        ("planning_x_min_mm", Value::from(-0.2)),
        ("planning_z_min_mm", Value::from(-100.0)),
        ("holder_standoff_mm", Value::from(8.0)),
        ("exchange_radius_mm", Value::from(120.0)),
        ("exchange_length_mm", Value::from(50.0)),
        ("parting_scrap_mm", Value::from(2.0)),
    ]
}

pub(crate) fn provisional_val(name: &str) -> Value {
    provisional_defaults()
        .into_iter()
        .find_map(|(k, v)| if k == name { Some(v) } else { None })
        .unwrap_or(Value::Null)
}

pub(crate) fn val_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

pub(crate) fn dist2(a: (f64, f64), b: (f64, f64)) -> f64 {
    sc_py::py_hypot(a.0 - b.0, a.1 - b.1)
}

pub(crate) fn pts_zr(feature: &JsonMap<String, Value>) -> Vec<(f64, f64)> {
    feature
        .get("points_zr")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|p| {
            let a = p.as_array()?;
            Some((val_f64(a.first())?, val_f64(a.get(1))?))
        })
        .collect()
}

pub(crate) fn poly_from_val(v: Option<&Value>) -> Option<Vec<(f64, f64)>> {
    let arr = v?.as_array()?;
    let mut out = Vec::with_capacity(arr.len());
    for p in arr {
        let pair = p.as_array()?;
        out.push((val_f64(pair.first())?, val_f64(pair.get(1))?));
    }
    Some(out)
}

pub(crate) fn poly_to_val(pts: &[[f64; 2]]) -> Value {
    Value::Array(
        pts.iter()
            .map(|p| Value::Array(vec![Value::from(p[0]), Value::from(p[1])]))
            .collect(),
    )
}

pub(crate) fn f_id(feature: &JsonMap<String, Value>) -> &str {
    feature
        .get("feature_id")
        .and_then(Value::as_str)
        .unwrap_or("")
}

pub(crate) fn fmt_g(v: f64) -> String {
    sc_py::py_format("g", v).unwrap_or_else(|_| format!("{v}"))
}
