#![forbid(unsafe_code)]
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use std::collections::{BTreeMap, BTreeSet};
use std::sync::OnceLock;

use sc_py::{JsonMap, Value};

/// Section model snapshot returned by `LatheCamBridge::extract_turning_section`
/// (mirrors `lathe_cam.material_regions.extract_section_loops` + `classify_material_regions`
/// + `turning_features.{recognize_bores, recognize_recesses, recognize_profile_features}`).
#[derive(Debug, Clone)]
pub struct TurnedSectionModel {
    pub origin: (f64, f64, f64),
    pub axis: (f64, f64, f64),
    pub radial: (f64, f64, f64),
    pub has_loops: bool,
    pub issues: Vec<JsonMap<String, Value>>,
    pub same_shape_as_geometry: bool,
    pub classified_edges: Vec<JsonMap<String, Value>>,
    pub recognized_rows: Vec<JsonMap<String, Value>>,
}

/// Runtime bridge for the classifier modules that call into `sc-lathe`
/// (`coaxial_body`, `threaded_turning`, `cross_hole_routing`, `shaft_routing`,
/// `feature_register`), avoiding a circular Cargo dependency (`sc-lathe` depends
/// on `sc-classifier`). Registered once at startup by `sc-api` / `sc-parity`.
pub trait LatheCamBridge: Send + Sync {
    fn thread_extraction_groups(
        &self,
        threads: &[JsonMap<String, Value>],
    ) -> Vec<Vec<JsonMap<String, Value>>>;

    fn extract_thread_configuration(
        &self,
        geometry: &models::StepGeometry,
        threads: &[JsonMap<String, Value>],
    ) -> JsonMap<String, Value>;

    fn intermediate_outline_evidence(
        &self,
        geometry: &models::StepGeometry,
        origin: (f64, f64, f64),
        direction: (f64, f64, f64),
    ) -> Vec<JsonMap<String, Value>>;

    fn detect_modeled_threads(
        &self,
        geometry: &models::StepGeometry,
    ) -> Vec<JsonMap<String, Value>>;

    fn thread_termination_faces(
        &self,
        geometry: &models::StepGeometry,
        threads: &[JsonMap<String, Value>],
    ) -> Vec<i64>;

    fn recognize_flats_slots_pockets(
        &self,
        geometry: &models::StepGeometry,
        spindle_origin: (f64, f64, f64),
        spindle_axis: (f64, f64, f64),
        exclude_face_ids: &BTreeSet<i64>,
    ) -> Vec<JsonMap<String, Value>>;

    fn resolve_turning_axis(
        &self,
        geometry: &models::StepGeometry,
        spin_test: Option<&JsonMap<String, Value>>,
    ) -> Option<((f64, f64, f64), (f64, f64, f64))>;

    fn extract_turning_section(
        &self,
        geometry: &models::StepGeometry,
        origin: (f64, f64, f64),
        direction: (f64, f64, f64),
    ) -> TurnedSectionModel;

    fn taper_standard(
        &self,
        major_diameter_mm: f64,
        minor_diameter_mm: f64,
        length_mm: f64,
    ) -> Option<JsonMap<String, Value>>;

    fn link_section_edges(
        &self,
        geometry: &models::StepGeometry,
        origin: (f64, f64, f64),
        axis: (f64, f64, f64),
        radial: (f64, f64, f64),
        edges: &BTreeMap<String, JsonMap<String, Value>>,
    ) -> BTreeMap<String, Vec<i64>>;
}

static LATHE_CAM_BRIDGE: OnceLock<&'static dyn LatheCamBridge> = OnceLock::new();

pub fn register_lathe_cam_bridge(bridge: &'static dyn LatheCamBridge) {
    let _ = LATHE_CAM_BRIDGE.set(bridge);
}

pub(crate) fn lathe_cam_bridge() -> &'static dyn LatheCamBridge {
    *LATHE_CAM_BRIDGE
        .get()
        .expect("d2cnc_classifier::LatheCamBridge must be registered before routing calls")
}

pub mod api_messages;
pub mod assembly_split;
pub mod bar_turning;
pub mod boundary_extent;
pub mod classifier;
pub mod closure_seams;
pub mod coaxial_body;
pub mod contour_curves;
pub mod contour_sources;
pub mod cross_hole_routing;
pub mod cut_clearance;
pub mod debug_log;
pub mod dxf_hole_overrides;
pub mod eccentric_turning;
pub mod edge_convexity;
pub mod edm;
pub mod edm_features;
pub mod family_fingerprints;
pub mod feature_register;
pub mod five_axis;
pub mod fold_faces;
pub mod geometry_loader;
pub mod manufacturing;
pub mod material;
pub mod mesh2d;
pub mod milled_shapes;
pub mod milling_fallback;
pub mod models;
pub mod pmi;
pub mod process_routes;
pub mod profile_geometry;
pub mod rest_material;
pub mod rolled_shell;
pub mod section;
pub mod shaft_routing;
pub mod sheet_countersinks;
pub mod sheet_dxf;
pub mod sheet_metal;
pub mod sheet_metal_worker;
pub mod sheet_tolerances;
pub mod sheet_unfold;
pub mod solid_check;
pub mod spin_test;
pub mod thin_plate;
pub mod threaded_turning;
pub mod through_profile;
pub mod tolerance_questions;
pub mod unfold_test;

// Re-exports matching `classifier/__init__.py::__all__` (T0, version 0.8.28) + zero-copy SolidCore entry points.
pub use classifier::{
    classify_family_with_mfg_model, classify_geometry, classify_solidcore_brep,
    classify_solidcore_brep_with_step_bytes, classify_step_file, classify_with_mfg_model,
    unfold_solidcore_brep, unfold_with_mfg_model, ENGINE_VERSION,
};
pub use five_axis::{
    detect_five_axis_from_geometry, detect_five_axis_from_mfg_model, FiveAxisAssessment,
    FiveAxisMode,
};
pub use geometry_loader::{
    load_geometry_from_shape, load_geometry_from_solidcore_brep, load_step_geometry,
    with_solidcore_brep,
};
pub use models::{ClassificationResult, ClassificationStatus, ProcessFamily, StepGeometry, TestResult};

#[cfg(test)]
mod solidcore_tests;
#[cfg(test)]
mod eccentric_turning_tests;
#[cfg(test)]
mod recess_openings_tests;
#[cfg(all(test, feature = "full-processes"))]
mod circular_sheet_slots_tests;
