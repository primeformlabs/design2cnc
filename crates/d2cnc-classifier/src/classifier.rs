//! Top-level STEP geometry classifier orchestrator and decision chain.

use std::collections::BTreeSet;
use std::path::Path;
use std::process::Command;
use std::sync::{LazyLock, Mutex};

use sc_py::{py_json_dumps, py_round, py_sha256_hex, JsonMap, MonotonicTimer, Value};

use crate::bar_turning::stock_bar_evidence;
use crate::closure_seams::CLOSURE_SEAMS_VERSION;
use crate::coaxial_body::coaxial_body_evidence;
use crate::contour_sources::CONTOUR_SOURCES_VERSION;
use crate::cross_hole_routing::cross_hole_routing_evidence;
use crate::debug_log::DebugLog;
use crate::edm::{flat_blank_size, EDM_VERSION};
use crate::edm_features::{detect_edm_geometry, EDM_FEATURES_VERSION};
use crate::feature_register::{build_feature_register, FEATURE_REGISTER_VERSION};
use crate::five_axis::{
    detect_five_axis_from_geometry, detect_five_axis_from_mfg_model, FiveAxisAssessment,
};
use crate::geometry_loader::{
    load_geometry_from_solidcore_brep, load_step_geometry, occ_backend_info, GeometryLoadError,
};
use crate::manufacturing::{build_manufacturing_plan, detect_manufacturing_features};
use crate::milling_fallback::{prismatic_faces, run_milling_check};
use crate::models::{
    ClassificationResult, ClassificationStatus, ProcessFamily, StepGeometry, TestResult,
};
use crate::pmi::{empty_pmi, read_pmi, PMI_ALGORITHM, PMI_VERSION};
use crate::process_routes::ALGORITHM as PROCESS_ROUTES_ALGORITHM;
use crate::profile_geometry::{face_interval, interval, parallel, points};
use crate::rest_material::REST_VERSION;
use crate::rolled_shell::{
    rolled_manufacturing_plan, rolled_sheet_analysis, rolled_shell_evidence, rolled_unfold_result,
};
use crate::section::{section_manufacturing_plan, section_profile_evidence};
use crate::eccentric_turning::eccentric_turning_evidence;
use crate::shaft_routing::shaft_routing_evidence;
use crate::sheet_metal::{analyze_sheet_metal, SHEET_METAL_ANALYSIS_VERSION};
use crate::sheet_tolerances::BEND_SKIN_TOLERANCE_MM;
use crate::solid_check::single_solid_blocker;
use crate::spin_test::{
    _bounds_diagonal, run_spin_test, MAX_AXIS_CANDIDATES, MIN_COAXIAL_CURVE_FRACTION,
    ROTATION_ANGLES_DEGREES, SPIN_METHOD, SPIN_TIME_BUDGET_SECONDS,
};
use crate::thin_plate::{measured_thin_plate, FLAT_BLANK_RULE};
use crate::threaded_turning::threaded_turning_evidence;
use crate::through_profile::{through_profile, THROUGH_PROFILE_ALGORITHM, THROUGH_PROFILE_VERSION};
use crate::tolerance_questions::{
    build_tolerances, consumer_family, detect_general_tolerance, empty_tolerances,
    TOLERANCES_ALGORITHM, TOLERANCES_VERSION,
};
use crate::unfold_test::run_unfold_test;

pub const ENGINE_VERSION: &str = "0.8.34";

// One part per STEP file: D2O splits assemblies and sends each part on its own.
pub const MULTIPLE_PARTS_CODE: &str = "multiple_parts_not_supported";
pub const MULTIPLE_PARTS_MESSAGE: &str = "Send one part per STEP file.";
// One solid plus loose faces or shells is the solid alone (step-classifier#294). D2O sends the
// original file (with its PMI) when GET /api/v1/classify/capabilities lists this feature.
pub const ONE_SOLID_LOOSE_FACES_CAPABILITY: &str = "one_solid_loose_faces_v1";

pub fn algorithm_config() -> JsonMap<String, Value> {
    let mut pmi_cfg = JsonMap::new();
    pmi_cfg.insert("version".to_string(), Value::from(PMI_VERSION));
    pmi_cfg.insert(
        "algorithm".to_string(),
        Value::String(PMI_ALGORITHM.to_string()),
    );

    let mut tol_cfg = JsonMap::new();
    tol_cfg.insert("version".to_string(), Value::from(TOLERANCES_VERSION));
    tol_cfg.insert(
        "algorithm".to_string(),
        Value::String(TOLERANCES_ALGORITHM.to_string()),
    );

    let mut tp_cfg = JsonMap::new();
    tp_cfg.insert("version".to_string(), Value::from(THROUGH_PROFILE_VERSION));
    tp_cfg.insert(
        "algorithm".to_string(),
        Value::String(THROUGH_PROFILE_ALGORITHM.to_string()),
    );

    let mut cfg = JsonMap::new();
    cfg.insert("implementation_revision".to_string(), Value::from(52));
    cfg.insert(
        "shaft_routing".to_string(),
        Value::String("two_journals_complete_face_partition/v2".to_string()),
    );
    cfg.insert(
        "eccentric_turning".to_string(),
        Value::String(crate::eccentric_turning::VERSION.to_string()),
    );
    cfg.insert(
        "cross_hole_routing".to_string(),
        Value::String("revolved_faces_and_off_axis_holes/v1".to_string()),
    );
    cfg.insert(
        "bend_solid_check".to_string(),
        Value::String("plate_prism_2d/v1".to_string()),
    );
    cfg.insert(
        "lathe_meridian_section".to_string(),
        Value::String("analytic_face_profile_with_face_ids/v1".to_string()),
    );
    cfg.insert(
        "geometry_checks".to_string(),
        Value::String("boundary_mesh_2d_sections_and_rays/v1".to_string()),
    );
    cfg.insert(
        "spin_method".to_string(),
        Value::String(SPIN_METHOD.to_string()),
    );
    cfg.insert(
        "section_profile".to_string(),
        Value::String("trimmed_boundary_and_open_bore_section/v2".to_string()),
    );
    cfg.insert(
        "rolled_shell".to_string(),
        Value::String("coaxial_cylinder_cone_neutral_surface/v1".to_string()),
    );
    cfg.insert(
        "thin_plate".to_string(),
        Value::String("complete_boundary_planar_skins_and_cut_walls/v4".to_string()),
    );
    cfg.insert(
        "flat_blank".to_string(),
        Value::String(FLAT_BLANK_RULE.to_string()),
    );
    cfg.insert(
        "flat_cut_fallback".to_string(),
        Value::String("decision_chain_without_flat_route/v3_flat_blank_milling".to_string()),
    );
    cfg.insert("edm".to_string(), Value::String(EDM_VERSION.to_string()));
    cfg.insert(
        "bend_skin_tolerance_mm".to_string(),
        Value::from(*BEND_SKIN_TOLERANCE_MM),
    );
    cfg.insert(
        "manufacturing_analysis".to_string(),
        Value::String("topology_routing_evidence_v6_turning_perimeter_scope".to_string()),
    );
    cfg.insert(
        "bar_stock_routing".to_string(),
        Value::String("regular_polygon_coaxial_bore_or_thread/v4".to_string()),
    );
    cfg.insert(
        "spin_prefilter".to_string(),
        Value::String("coaxial_exterior_or_periodic_pattern/v6".to_string()),
    );
    cfg.insert(
        "periodic_pattern_routing".to_string(),
        Value::String("gear_turn_mill_knurl_turning/v1".to_string()),
    );
    cfg.insert(
        "spin_timeout_routing".to_string(),
        Value::String("accepted_coaxial_body_or_ambiguous/v1".to_string()),
    );
    cfg.insert(
        "spin_budget_seconds".to_string(),
        Value::from(SPIN_TIME_BUDGET_SECONDS),
    );
    cfg.insert(
        "spin_max_axis_candidates".to_string(),
        Value::from(MAX_AXIS_CANDIDATES as i64),
    );
    cfg.insert(
        "spin_min_coaxial_curve_fraction".to_string(),
        Value::from(MIN_COAXIAL_CURVE_FRACTION),
    );
    cfg.insert(
        "sheet_metal_analysis".to_string(),
        Value::String(SHEET_METAL_ANALYSIS_VERSION.to_string()),
    );
    cfg.insert(
        "closure_seams".to_string(),
        Value::String(CLOSURE_SEAMS_VERSION.to_string()),
    );
    cfg.insert(
        "sheet_metal_unfold".to_string(),
        Value::String("panel_graph_k_factor_unfold/v41".to_string()),
    );
    cfg.insert(
        "flat_pattern_contour_sources".to_string(),
        Value::String(CONTOUR_SOURCES_VERSION.to_string()),
    );
    cfg.insert(
        "spin_angles".to_string(),
        Value::Array(
            ROTATION_ANGLES_DEGREES
                .iter()
                .map(|&v| Value::from(v))
                .collect(),
        ),
    );
    cfg.insert("turning_threshold".to_string(), Value::from(0.97));
    cfg.insert("turn_mill_threshold".to_string(), Value::from(0.90));
    cfg.insert("sheet_coverage_threshold".to_string(), Value::from(0.70));
    cfg.insert("sheet_refold_threshold".to_string(), Value::from(0.97));
    cfg.insert("milling_threshold".to_string(), Value::from(0.62));
    cfg.insert(
        "machined_plate".to_string(),
        Value::String("plate_skins_and_machined_edge_walls/v1".to_string()),
    );
    cfg.insert("metadata_hints".to_string(), Value::Bool(false));
    cfg.insert(
        "feature_register".to_string(),
        Value::String(FEATURE_REGISTER_VERSION.to_string()),
    );
    cfg.insert("pmi".to_string(), Value::Object(pmi_cfg));
    cfg.insert("tolerances".to_string(), Value::Object(tol_cfg));
    cfg.insert(
        "edm_features".to_string(),
        Value::String(EDM_FEATURES_VERSION.to_string()),
    );
    cfg.insert(
        "rest_material".to_string(),
        Value::String(REST_VERSION.to_string()),
    );
    cfg.insert("through_profile".to_string(), Value::Object(tp_cfg));
    cfg.insert(
        "process_routes".to_string(),
        Value::String(PROCESS_ROUTES_ALGORITHM.to_string()),
    );
    cfg
}

pub static ALGORITHM_CONFIG: LazyLock<JsonMap<String, Value>> = LazyLock::new(algorithm_config);

pub static ALGORITHM_FINGERPRINT: LazyLock<String> = LazyLock::new(|| {
    let dumped = py_json_dumps(&Value::Object(ALGORITHM_CONFIG.clone()), true, None, true);
    py_sha256_hex(dumped.as_bytes())[..16].to_string()
});

static _OCC_AVAILABLE_CACHE: Mutex<Option<(bool, Option<String>)>> = Mutex::new(None);

fn is_register_status(status: ClassificationStatus) -> bool {
    matches!(
        status,
        ClassificationStatus::CLASSIFIED | ClassificationStatus::AMBIGUOUS
    )
}

fn is_truthy(v: Option<&Value>) -> bool {
    match v {
        None | Some(Value::Null) => false,
        Some(Value::Bool(b)) => *b,
        Some(Value::Number(n)) => n.as_f64().unwrap_or(0.0) != 0.0,
        Some(Value::String(s)) => !s.is_empty(),
        Some(Value::Array(a)) => !a.is_empty(),
        Some(Value::Object(m)) => !m.is_empty(),
    }
}

fn vec3_from_val(v: Option<&Value>) -> Option<(f64, f64, f64)> {
    let a = v?.as_array()?;
    if a.len() != 3 {
        return None;
    }
    Some((a[0].as_f64()?, a[1].as_f64()?, a[2].as_f64()?))
}

fn format_g(value: f64) -> String {
    if value.fract() == 0.0 && value.abs() < 1e15 {
        format!("{}", value as i64)
    } else {
        format!("{value}")
    }
}

// py: classifier/classifier.py::classifier_available @ 9f78f4e72810
pub fn classifier_available() -> (bool, Option<String>) {
    if let Ok(guard) = _OCC_AVAILABLE_CACHE.lock() {
        if let Some(ref cached) = *guard {
            return cached.clone();
        }
    }
    let isolate_raw =
        std::env::var("STEP_CLASSIFIER_ISOLATE_OCC").unwrap_or_else(|_| "1".to_string());
    let isolate = !matches!(
        isolate_raw.trim().to_ascii_lowercase().as_str(),
        "0" | "false" | "no" | "off"
    );
    let result = if isolate {
        _probe_occ_subprocess()
    } else {
        match occ_backend_info() {
            Ok(_) => (true, None),
            Err(exc) => (false, Some(format!("{exc:?}"))),
        }
    };
    if let Ok(mut guard) = _OCC_AVAILABLE_CACHE.lock() {
        *guard = Some(result.clone());
    }
    result
}

// py: classifier/classifier.py::_probe_occ_subprocess @ 80a4a187fa61
pub fn _probe_occ_subprocess() -> (bool, Option<String>) {
    // The child is `step-classifier worker occ-probe` (Python: `python -m storage.occ_probe`).
    let exe = match std::env::current_exe() {
        Ok(exe) => exe,
        Err(exc) => return (false, Some(format!("OpenCASCADE probe failed: {exc}"))),
    };
    let completed = match Command::new(exe).arg("worker").arg("occ-probe").output() {
        Ok(completed) => completed,
        Err(exc) => return (false, Some(format!("OpenCASCADE probe failed: {exc}"))),
    };
    if completed.status.success() {
        return (true, None);
    }
    let stderr = String::from_utf8_lossy(&completed.stderr).to_string();
    let stdout = String::from_utf8_lossy(&completed.stdout).to_string();
    let raw = if !stderr.is_empty() {
        stderr
    } else if !stdout.is_empty() {
        stdout
    } else {
        "OCC probe failed".to_string()
    };
    let detail: String = raw.trim().chars().take(300).collect();
    (false, Some(detail))
}

// py: classifier/classifier.py::classify_step_file @ 73aa2638ebeb
pub fn classify_step_file(path: &Path) -> ClassificationResult {
    let started = MonotonicTimer::now();
    let mut debug = DebugLog::new();
    let mut data: Option<Vec<u8>> = None;
    let mut result = match load_step_geometry(path, Some(&mut debug)) {
        Ok(geometry) => {
            let mut res = classify_geometry(&geometry, Some(&mut debug), None, None, None, true);
            data = _source_bytes(path);
            let mut debug_entries: Vec<JsonMap<String, Value>> = res
                .debug_log
                .iter()
                .filter_map(|v| v.as_object().cloned())
                .collect();
            let pmi = _read_step_pmi(path, &mut debug_entries, data.as_deref());
            res.debug_log = debug_entries.into_iter().map(Value::Object).collect();
            res.pmi = Some(Value::Object(pmi));
            res
        }
        Err(GeometryLoadError::BackendUnavailable(msg)) => _failure(
            ClassificationStatus::ERROR,
            "backend_unavailable",
            &msg,
            &mut debug,
        ),
        Err(GeometryLoadError::ReadError(msg)) => _failure(
            ClassificationStatus::ERROR,
            "step_read_error",
            &msg,
            &mut debug,
        ),
    };
    let tols = _result_tolerances(&result, data.as_deref());
    result.tolerances = Some(Value::Object(tols));
    result.runtime_seconds = Some(py_round(started.elapsed().as_secs_f64(), 6));
    result
}

/// Zero-copy entry point: classify a part directly from a shared `Arc<solidcore_record::brep::Brep>`
/// (e.g. from `d2cnc_cad::OcctDocument::solidcore_node_brep_arc`) with zero STEP write or re-parse.
pub fn classify_solidcore_brep(
    brep: std::sync::Arc<solidcore_record::brep::Brep>,
    label: &str,
    source_sha256: Option<String>,
) -> ClassificationResult {
    classify_solidcore_brep_with_step_bytes(brep, label, source_sha256, None)
}

/// Zero-copy entry point with optional raw STEP text bytes for AP242 PMI / general-tolerance
/// text extraction (still zero STEP geometry re-parsing — uses `brep` directly).
pub fn classify_solidcore_brep_with_step_bytes(
    brep: std::sync::Arc<solidcore_record::brep::Brep>,
    label: &str,
    source_sha256: Option<String>,
    step_bytes: Option<&[u8]>,
) -> ClassificationResult {
    let started = MonotonicTimer::now();
    let mut debug = DebugLog::new();
    let sha = source_sha256.or_else(|| step_bytes.map(py_sha256_hex));
    let mut result = match load_geometry_from_solidcore_brep(brep, label, sha, Some(&mut debug)) {
        Ok(geometry) => {
            let mut res = classify_geometry(&geometry, Some(&mut debug), None, None, None, true);
            let pmi = match step_bytes {
                Some(bytes) => {
                    let mut debug_entries: Vec<JsonMap<String, Value>> = res
                        .debug_log
                        .iter()
                        .filter_map(|v| v.as_object().cloned())
                        .collect();
                    let pmi = _read_step_pmi(Path::new(label), &mut debug_entries, Some(bytes));
                    res.debug_log = debug_entries.into_iter().map(Value::Object).collect();
                    pmi
                }
                None => empty_pmi("", "none"),
            };
            res.pmi = Some(Value::Object(pmi));
            res
        }
        Err(GeometryLoadError::BackendUnavailable(msg)) => _failure(
            ClassificationStatus::ERROR,
            "backend_unavailable",
            &msg,
            &mut debug,
        ),
        Err(GeometryLoadError::ReadError(msg)) => _failure(
            ClassificationStatus::ERROR,
            "step_read_error",
            &msg,
            &mut debug,
        ),
    };
    let tols = _result_tolerances(&result, step_bytes);
    result.tolerances = Some(Value::Object(tols));
    result.runtime_seconds = Some(py_round(started.elapsed().as_secs_f64(), 6));
    result
}

/// Zero-copy entry point: run the sheet-metal unfold test directly on a shared
/// `Arc<solidcore_record::brep::Brep>` with zero STEP write or re-parse.
pub fn unfold_solidcore_brep(
    brep: std::sync::Arc<solidcore_record::brep::Brep>,
    label: &str,
    source_sha256: Option<String>,
) -> Result<TestResult, GeometryLoadError> {
    let geometry = load_geometry_from_solidcore_brep(brep, label, source_sha256, None)?;
    Ok(run_unfold_test(&geometry, None))
}

fn _five_axis_routing_plan(assessment: &FiveAxisAssessment) -> JsonMap<String, Value> {
    let mut plan = JsonMap::new();
    plan.insert(
        "selected_family".to_string(),
        Value::String(ProcessFamily::MILL_5AXIS.as_str().to_string()),
    );
    plan.insert(
        "routing_evidence".to_string(),
        Value::String("strong".to_string()),
    );
    plan.insert(
        "summary".to_string(),
        Value::String(format!(
            "Routing evidence for the 5-Axis Milling flow; machinability is decided by that flow's CAM. {}",
            assessment.summary
        )),
    );
    let mut ops = Vec::new();
    let mut op1 = JsonMap::new();
    op1.insert("step".to_string(), Value::from(1_i64));
    op1.insert(
        "operation".to_string(),
        Value::String("Prepare billet stock".to_string()),
    );
    op1.insert(
        "process_family".to_string(),
        Value::String("mill_5axis".to_string()),
    );
    op1.insert("feature_ids".to_string(), Value::Array(Vec::new()));
    op1.insert(
        "rationale".to_string(),
        Value::String(
            "Use billet or round stock sized around the part envelope for 5-axis workholding."
                .to_string(),
        ),
    );
    ops.push(Value::Object(op1));
    let mut op2 = JsonMap::new();
    op2.insert("step".to_string(), Value::from(2_i64));
    op2.insert(
        "operation".to_string(),
        Value::String("Rough and finish 5-axis indexed and simultaneous surfaces".to_string()),
    );
    op2.insert(
        "process_family".to_string(),
        Value::String("mill_5axis".to_string()),
    );
    op2.insert("feature_ids".to_string(), Value::Array(Vec::new()));
    op2.insert("rationale".to_string(), Value::String(assessment.summary.clone()));
    ops.push(Value::Object(op2));
    plan.insert("operations".to_string(), Value::Array(ops));
    plan.insert(
        "assumptions".to_string(),
        Value::Array(vec![Value::String(
            "Routing evidence covers nominal STEP topology only; the flow's CAM decides machinability."
                .to_string(),
        )]),
    );
    plan.insert("issues".to_string(), Value::Array(Vec::new()));
    plan
}

fn _five_axis_tier0_result(
    model: &d2cnc_mfg_model::MfgPartModel,
    assessment: &FiveAxisAssessment,
    label: &str,
    step_bytes: Option<&[u8]>,
    full_payload: bool,
    started: &MonotonicTimer,
) -> ClassificationResult {
    let mut debug = DebugLog::new();
    let mut extra = JsonMap::new();
    extra.insert(
        "mode".to_string(),
        Value::String(assessment.mode.as_str().to_string()),
    );
    extra.insert(
        "confidence".to_string(),
        Value::from(py_round(assessment.confidence, 6)),
    );
    extra.insert(
        "non_cardinal_direction_clusters".to_string(),
        Value::from(assessment.non_cardinal_direction_clusters as i64),
    );
    extra.insert(
        "compound_3d_feature_count".to_string(),
        Value::from(assessment.compound_3d_feature_count as i64),
    );
    extra.insert(
        "freeform_face_count".to_string(),
        Value::from(assessment.freeform_face_count as i64),
    );
    extra.insert(
        "freeform_area_fraction".to_string(),
        Value::from(py_round(assessment.freeform_area_fraction, 6)),
    );
    debug.add(
        "classifier",
        "Tier-0 5-axis detector classified part as mill_5axis",
        Some(extra),
    );

    let candidates = vec![Value::Object(_candidate(
        ProcessFamily::MILL_5AXIS,
        assessment.confidence,
        assessment.mode.as_str(),
    ))];
    let evidence = serde_json::to_value(assessment).ok();

    if !full_payload {
        let mut res = _family_only(
            Some(ProcessFamily::MILL_5AXIS),
            Some(assessment.confidence),
            ClassificationStatus::CLASSIFIED,
            candidates,
            None,
            None,
        );
        res.debug_log = debug.to_list().into_iter().map(Value::Object).collect();
        res.five_axis_evidence = evidence;
        res.runtime_seconds = Some(py_round(started.elapsed().as_secs_f64(), 6));
        return res;
    }

    let (backend_name, backend_version) =
        occ_backend_info().unwrap_or_else(|_| ("solidcore".to_string(), ENGINE_VERSION.to_string()));
    let mut debug_entries = debug.to_list();
    let pmi = match step_bytes {
        Some(bytes) => _read_step_pmi(Path::new(label), &mut debug_entries, Some(bytes)),
        None => empty_pmi("", "none"),
    };
    let summary = d2cnc_mfg_model::MfgModelSummary::from_model(model, false);
    let mfg_model_val = serde_json::to_value(&summary).ok();

    let mut res = ClassificationResult {
        family: Some(ProcessFamily::MILL_5AXIS),
        confidence: Some(py_round(assessment.confidence, 6)),
        candidates,
        spin_test: None,
        unfold_test: None,
        milling_evidence: None,
        debug_log: debug_entries.into_iter().map(Value::Object).collect(),
        engine_version: ENGINE_VERSION.to_string(),
        manufacturing_plan: Some(Value::Object(_five_axis_routing_plan(assessment))),
        sheet_metal_analysis: None,
        status: ClassificationStatus::CLASSIFIED,
        backend_name,
        backend_version,
        algorithm_fingerprint: ALGORITHM_FINGERPRINT.clone(),
        runtime_seconds: None,
        error_code: None,
        error_message: None,
        feature_register: None,
        pmi: Some(Value::Object(pmi)),
        tolerances: None,
        flat_cut_fallback: None,
        edm_geometry: None,
        through_profile: None,
        mfg_model: mfg_model_val,
        feature_patterns: None,
        five_axis_evidence: evidence,
    };
    res.__post_init__();
    let tols = _result_tolerances(&res, step_bytes);
    res.tolerances = Some(Value::Object(tols));
    res.runtime_seconds = Some(py_round(started.elapsed().as_secs_f64(), 6));
    res
}

/// Zero-copy entry point backed by a shared Layer 2 [`d2cnc_mfg_model::MfgPartModel`].
///
/// Passes `Arc::clone(model.brep())` zero-copy into [`classify_solidcore_brep_with_step_bytes`]
/// (preserving 100% OCCT / Python parity on every existing classification field) and attaches
/// an additive, non-breaking `"mfg_model"` [`d2cnc_mfg_model::MfgModelSummary`] payload.
pub fn classify_with_mfg_model(
    model: std::sync::Arc<d2cnc_mfg_model::MfgPartModel>,
    label: &str,
    source_sha256: Option<String>,
    step_bytes: Option<&[u8]>,
) -> ClassificationResult {
    let started = MonotonicTimer::now();
    let five_axis = detect_five_axis_from_mfg_model(&model);
    if five_axis.is_five_axis {
        return _five_axis_tier0_result(&model, &five_axis, label, step_bytes, true, &started);
    }

    let mut result = classify_solidcore_brep_with_step_bytes(
        std::sync::Arc::clone(model.brep()),
        label,
        source_sha256,
        step_bytes,
    );
    let summary = d2cnc_mfg_model::MfgModelSummary::from_model(&model, true);
    if let Ok(val) = serde_json::to_value(&summary) {
        result.mfg_model = Some(val);
    }
    let patterns = model.feature_pattern_groups();
    if let Ok(val) = serde_json::to_value(&patterns) {
        result.feature_patterns = Some(val);
    }
    result
}

/// Fast family-only classification backed by a shared Layer 2 [`d2cnc_mfg_model::MfgPartModel`].
///
/// Determines `status`, `family`, `confidence`, and `candidates` identically to
/// [`classify_with_mfg_model`] while skipping the heavy feature-register build (including
/// modeled-thread section ray-casting), PMI parsing, and EDM geometry analysis.
pub fn classify_family_with_mfg_model(
    model: std::sync::Arc<d2cnc_mfg_model::MfgPartModel>,
    label: &str,
    source_sha256: Option<String>,
) -> ClassificationResult {
    let started = MonotonicTimer::now();
    let five_axis = detect_five_axis_from_mfg_model(&model);
    if five_axis.is_five_axis {
        return _five_axis_tier0_result(&model, &five_axis, label, None, false, &started);
    }

    let mut debug = DebugLog::new();
    let mut result = match load_geometry_from_solidcore_brep(
        std::sync::Arc::clone(model.brep()),
        label,
        source_sha256,
        Some(&mut debug),
    ) {
        Ok(geometry) => classify_geometry(&geometry, Some(&mut debug), None, None, None, false),
        Err(GeometryLoadError::BackendUnavailable(msg)) => _failure(
            ClassificationStatus::ERROR,
            "backend_unavailable",
            &msg,
            &mut debug,
        ),
        Err(GeometryLoadError::ReadError(msg)) => _failure(
            ClassificationStatus::ERROR,
            "step_read_error",
            &msg,
            &mut debug,
        ),
    };
    result.runtime_seconds = Some(py_round(started.elapsed().as_secs_f64(), 6));
    result
}

/// Zero-copy sheet-metal unfold entry point backed by a shared Layer 2
/// [`d2cnc_mfg_model::MfgPartModel`].
pub fn unfold_with_mfg_model(
    model: std::sync::Arc<d2cnc_mfg_model::MfgPartModel>,
    label: &str,
    source_sha256: Option<String>,
) -> Result<TestResult, GeometryLoadError> {
    unfold_solidcore_brep(std::sync::Arc::clone(model.brep()), label, source_sha256)
}

// py: classifier/classifier.py::stopped_classification @ 28cafc900a96
pub fn stopped_classification(message: &str, runtime_seconds: f64) -> ClassificationResult {
    let mut debug = DebugLog::new();
    let mut result = _failure(
        ClassificationStatus::ERROR,
        "geometry_exception",
        message,
        &mut debug,
    );
    let tols = _result_tolerances(&result, None);
    result.tolerances = Some(Value::Object(tols));
    result.runtime_seconds = Some(py_round(runtime_seconds, 6));
    result
}

// py: classifier/classifier.py::timed_out_classification @ 524802cf6459
pub fn timed_out_classification(
    budget_seconds: f64,
    last_step: Option<&str>,
    runtime_seconds: f64,
) -> ClassificationResult {
    let after = match last_step.filter(|s| !s.is_empty()) {
        Some(step) => format!("the step {step}"),
        None => "no step (the STEP load did not finish)".to_string(),
    };
    let message = format!(
        "Classification exceeded its time budget of {} seconds after {after}.",
        format_g(budget_seconds)
    );
    let mut debug = DebugLog::new();
    let mut extra = JsonMap::new();
    extra.insert("budget_seconds".to_string(), Value::from(budget_seconds));
    extra.insert(
        "last_finished_step".to_string(),
        last_step
            .map(|s| Value::String(s.to_string()))
            .unwrap_or(Value::Null),
    );
    debug.add(
        "classifier",
        "Classification time budget exceeded",
        Some(extra),
    );
    let mut result = _failure(
        ClassificationStatus::TIMEOUT,
        "classification_timeout",
        &message,
        &mut debug,
    );
    let tols = _result_tolerances(&result, None);
    result.tolerances = Some(Value::Object(tols));
    result.runtime_seconds = Some(py_round(runtime_seconds, 6));
    result
}

// py: classifier/classifier.py::_source_bytes @ a5eb8ff4a635
pub fn _source_bytes(path: &Path) -> Option<Vec<u8>> {
    match std::fs::read(path) {
        Ok(bytes) => Some(bytes),
        Err(_) => None,
    }
}

// py: classifier/classifier.py::_result_tolerances @ 7b8f1c74fdcd
pub fn _result_tolerances(
    result: &ClassificationResult,
    data: Option<&[u8]>,
) -> JsonMap<String, Value> {
    let pmi_map = result.pmi.as_ref().and_then(Value::as_object);
    let pmi_source = pmi_map
        .and_then(|p| p.get("source"))
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
        .unwrap_or("none");
    let family = consumer_family(result.family.map(|f| f.as_str()), Some(&result.candidates));
    let register = result.feature_register.as_ref().and_then(Value::as_object);
    let general = detect_general_tolerance(data);
    let fcf = result
        .flat_cut_fallback
        .as_ref()
        .and_then(Value::as_object)
        .and_then(|m| m.get("family"))
        .and_then(Value::as_str);
    let _ = pmi_source;
    build_tolerances(
        register,
        pmi_map,
        family.as_deref(),
        Some(result.status.as_str()),
        general.as_ref(),
        fcf,
    )
}

// py: classifier/classifier.py::_read_step_pmi @ 852eb8190265
pub fn _read_step_pmi(
    path: &Path,
    debug_log: &mut Vec<JsonMap<String, Value>>,
    data: Option<&[u8]>,
) -> JsonMap<String, Value> {
    #[cfg(not(feature = "full-processes"))]
    {
        let _ = (path, debug_log, data);
        return empty_pmi("", "none");
    }
    #[cfg(feature = "full-processes")]
    {
    let started = MonotonicTimer::now();
    let pmi = read_pmi(path, data, true);
    let source = pmi.get("source").and_then(Value::as_str).unwrap_or("none");
    let has_unresolved = pmi
        .get("unresolved")
        .and_then(Value::as_array)
        .map(|a| !a.is_empty())
        .unwrap_or(false);
    if source != "none" || has_unresolved {
        // Files without PMI keep their debug log unchanged.
        let mut entry = JsonMap::new();
        entry.insert("step".to_string(), Value::String("pmi".to_string()));
        entry.insert(
            "message".to_string(),
            Value::String("Read STEP PMI".to_string()),
        );
        entry.insert("source".to_string(), Value::String(source.to_string()));
        entry.insert(
            "schema".to_string(),
            pmi.get("schema").cloned().unwrap_or(Value::Null),
        );
        entry.insert(
            "seconds".to_string(),
            Value::from(py_round(started.elapsed().as_secs_f64(), 6)),
        );
        debug_log.push(entry);
    }
    let _ = empty_pmi;
    pmi
    }
}

pub type SpinRunner<'a> = &'a dyn Fn(&StepGeometry, Option<&mut DebugLog>) -> TestResult;
pub type UnfoldRunner<'a> = &'a dyn Fn(&StepGeometry, Option<&mut DebugLog>) -> TestResult;
pub type MillingRunner<'a> = &'a dyn Fn(&StepGeometry, Option<&mut DebugLog>) -> TestResult;

// py: classifier/classifier.py::classify_geometry @ ed4f3243d87b
pub fn classify_geometry(
    geometry: &StepGeometry,
    debug: Option<&mut DebugLog>,
    spin_runner: Option<SpinRunner<'_>>,
    unfold_runner: Option<UnfoldRunner<'_>>,
    milling_runner: Option<MillingRunner<'_>>,
    flat_route: bool,
) -> ClassificationResult {
    let mut owned_debug = DebugLog::new();
    let debug = match debug {
        Some(d) => d,
        None => &mut owned_debug,
    };

    let build_fn = |family: Option<ProcessFamily>,
                    confidence: Option<f64>,
                    status: ClassificationStatus,
                    candidates: Vec<Value>,
                    spin_test: Option<JsonMap<String, Value>>,
                    unfold_test: Option<JsonMap<String, Value>>,
                    milling_evidence: Option<JsonMap<String, Value>>,
                    dbg: &mut DebugLog,
                    geom: Option<&StepGeometry>,
                    section: Option<&JsonMap<String, Value>>,
                    error_code: Option<&str>,
                    error_message: Option<&str>|
     -> ClassificationResult {
        if flat_route {
            _result(
                family,
                confidence,
                status,
                candidates,
                spin_test,
                unfold_test,
                milling_evidence,
                dbg,
                geom,
                section,
                error_code,
                error_message,
            )
        } else {
            _family_only(
                family,
                confidence,
                status,
                candidates,
                error_code,
                error_message,
            )
        }
    };

    // One solid plus loose faces is the solid alone (the loader leaves the loose faces out,
    // step-classifier#294). More than one solid is more than one part.
    if geometry.body_count > 1 {
        let mut extra = JsonMap::new();
        extra.insert("body_count".to_string(), Value::from(geometry.body_count));
        extra.insert(
            "loose_face_count".to_string(),
            Value::from(geometry.loose_face_count),
        );
        debug.add("classifier", MULTIPLE_PARTS_MESSAGE, Some(extra.clone()));
        return build_fn(
            None,
            None,
            ClassificationStatus::UNSUPPORTED,
            Vec::new(),
            None,
            Some(extra),
            None,
            debug,
            Some(geometry),
            None,
            Some(MULTIPLE_PARTS_CODE),
            Some(MULTIPLE_PARTS_MESSAGE),
        );
    }
    if geometry.body_count != 1 {
        let blocker = single_solid_blocker(geometry).unwrap_or_default();
        let msg = blocker
            .get("message")
            .and_then(Value::as_str)
            .unwrap_or("Unsupported body count.")
            .to_string();
        let mut extra = JsonMap::new();
        extra.insert("body_count".to_string(), Value::from(geometry.body_count));
        debug.add("classifier", &msg, Some(extra.clone()));
        return build_fn(
            None,
            None,
            ClassificationStatus::UNSUPPORTED,
            Vec::new(),
            None,
            Some(extra),
            None,
            debug,
            Some(geometry),
            None,
            Some("unsupported_body_count"),
            Some(&msg),
        );
    }

    if geometry.ignored_loose_face_count != 0 {
        let mut extra = JsonMap::new();
        extra.insert(
            "ignored_loose_face_count".to_string(),
            Value::from(geometry.ignored_loose_face_count),
        );
        debug.add(
            "classifier",
            "Classified the one solid; loose faces next to it are not a part",
            Some(extra),
        );
    }

    let mut candidates: Vec<Value> = Vec::new();
    if let Some(section) = section_profile_evidence(geometry) {
        let conf = section
            .get("confidence")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        let method = section.get("method").and_then(Value::as_str).unwrap_or("");
        candidates.push(Value::Object(_candidate(
            ProcessFamily::SECTION,
            conf,
            method,
        )));
        let mut extra = JsonMap::new();
        extra.insert("evidence".to_string(), Value::Object(section.clone()));
        debug.add(
            "classifier",
            "Constant section profile passed as Section",
            Some(extra),
        );
        return build_fn(
            Some(ProcessFamily::SECTION),
            Some(conf),
            ClassificationStatus::CLASSIFIED,
            candidates,
            None,
            None,
            None,
            debug,
            Some(geometry),
            Some(&section),
            None,
            None,
        );
    }

    let five_axis_assessment = detect_five_axis_from_geometry(geometry);
    if five_axis_assessment.is_five_axis {
        candidates.push(Value::Object(_candidate(
            ProcessFamily::MILL_5AXIS,
            five_axis_assessment.confidence,
            five_axis_assessment.mode.as_str(),
        )));
        let mut extra = JsonMap::new();
        extra.insert(
            "mode".to_string(),
            Value::String(five_axis_assessment.mode.as_str().to_string()),
        );
        extra.insert(
            "confidence".to_string(),
            Value::from(py_round(five_axis_assessment.confidence, 6)),
        );
        debug.add(
            "classifier",
            "5-axis geometry detector classified part as mill_5axis",
            Some(extra),
        );
        let mut res = build_fn(
            Some(ProcessFamily::MILL_5AXIS),
            Some(five_axis_assessment.confidence),
            ClassificationStatus::CLASSIFIED,
            candidates,
            None,
            None,
            None,
            debug,
            Some(geometry),
            None,
            None,
            None,
        );
        res.five_axis_evidence = serde_json::to_value(&five_axis_assessment).ok();
        return res;
    }

    let run_unfold = |g: &StepGeometry, d: Option<&mut DebugLog>| -> TestResult {
        match unfold_runner {
            Some(f) => f(g, d),
            None => {
                #[cfg(feature = "full-processes")]
                {
                    run_unfold_test(g, d)
                }
                #[cfg(not(feature = "full-processes"))]
                {
                    let _ = (g, d);
                    TestResult {
                        passed: false,
                        confidence: 0.0,
                        details: JsonMap::new(),
                    }
                }
            }
        }
    };
    let run_spin = |g: &StepGeometry, d: Option<&mut DebugLog>| -> TestResult {
        match spin_runner {
            Some(f) => f(g, d),
            None => run_spin_test(g, d),
        }
    };
    let run_milling = |g: &StepGeometry, d: Option<&mut DebugLog>| -> TestResult {
        match milling_runner {
            Some(f) => f(g, d),
            None => run_milling_check(g, d, true),
        }
    };

    #[cfg(feature = "full-processes")]
    if let Some(rolled) = rolled_shell_evidence(geometry, false) {
        let unfold = run_unfold(geometry, Some(debug));
        if unfold.passed && is_truthy(unfold.details.get("rolled_shell")) {
            candidates.push(Value::Object(_candidate(
                ProcessFamily::SHEET_METAL,
                unfold.confidence,
                "rolled_shell_verified",
            )));
            let mut extra = JsonMap::new();
            extra.insert("evidence".to_string(), Value::Object(rolled));
            debug.add(
                "classifier",
                "Developable rolled shell passed as Sheet Metal",
                Some(extra),
            );
            return build_fn(
                Some(ProcessFamily::SHEET_METAL),
                Some(unfold.confidence),
                ClassificationStatus::CLASSIFIED,
                candidates,
                None,
                Some(unfold.details),
                None,
                debug,
                Some(geometry),
                None,
                None,
                None,
            );
        }
    }

    let threaded = threaded_turning_evidence(geometry);
    let bar = stock_bar_evidence(geometry, Some(threaded.as_ref()));
    let threaded_recognized = threaded
        .as_ref()
        .and_then(|t| t.get("recognized"))
        .and_then(Value::as_bool)
        .unwrap_or(false);
    let threads_vec: Vec<JsonMap<String, Value>> = threaded
        .as_ref()
        .and_then(|t| t.get("threads"))
        .and_then(Value::as_array)
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();

    if bar.is_some() || threaded_recognized {
        let evidence = bar.as_ref().or(threaded.as_ref()).unwrap();
        let mut spin_details = JsonMap::new();
        spin_details.insert("best_match".to_string(), Value::Null);
        spin_details.insert("best_axis".to_string(), Value::Null);
        spin_details.insert("candidates".to_string(), Value::Array(vec![]));
        spin_details.insert(
            "measurement_status".to_string(),
            Value::String("not_evaluated".to_string()),
        );
        spin_details.insert(
            "skipped".to_string(),
            Value::String("analytic_family_evidence".to_string()),
        );
        spin_details.insert("method".to_string(), Value::String(SPIN_METHOD.to_string()));
        spin_details.insert(
            "non_axisymmetric_features".to_string(),
            Value::Array(vec![]),
        );
        if let Some(ref b) = bar {
            spin_details.insert("bar_turning_evidence".to_string(), Value::Object(b.clone()));
            spin_details.insert(
                "stock_form_hint".to_string(),
                b.get("stock_form_hint").cloned().unwrap_or(Value::Null),
            );
        }
        if let Some(ref t) = threaded {
            spin_details.insert(
                "threaded_turning_evidence".to_string(),
                Value::Object(t.clone()),
            );
        }
        let mut body = coaxial_body_evidence(geometry, &threads_vec);
        if let Some(ref b) = bar {
            let stock_faces: BTreeSet<i64> = b
                .get("flat_face_ids")
                .and_then(Value::as_array)
                .map(|a| a.iter().filter_map(Value::as_i64).collect())
                .unwrap_or_default();
            let filtered: Vec<Value> = body
                .get("secondary_features")
                .and_then(Value::as_array)
                .map(|arr| {
                    arr.iter()
                        .filter(|row| {
                            let fids: BTreeSet<i64> = row
                                .get("face_ids")
                                .and_then(Value::as_array)
                                .map(|a| a.iter().filter_map(Value::as_i64).collect())
                                .unwrap_or_default();
                            !fids.is_subset(&stock_faces)
                        })
                        .cloned()
                        .collect()
                })
                .unwrap_or_default();
            body.insert("secondary_features".to_string(), Value::Array(filtered));
        }
        spin_details.insert("coaxial_body_evidence".to_string(), Value::Object(body));
        let conf = evidence
            .get("confidence")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        let method = evidence.get("method").and_then(Value::as_str).unwrap_or("");
        candidates.push(Value::Object(_candidate(
            ProcessFamily::TURNING,
            conf,
            method,
        )));
        let mut extra = JsonMap::new();
        extra.insert("evidence".to_string(), Value::Object(evidence.clone()));
        debug.add(
            "classifier",
            "Analytic stock/body evidence supports Turning routing; CAM decides machinability",
            Some(extra),
        );
        return build_fn(
            Some(ProcessFamily::TURNING),
            Some(conf),
            ClassificationStatus::CLASSIFIED,
            candidates,
            Some(spin_details),
            None,
            None,
            debug,
            Some(geometry),
            None,
            None,
            None,
        );
    }

    let mut spin = run_spin(geometry, Some(debug));
    spin.details.insert(
        "coaxial_body_evidence".to_string(),
        Value::Object(coaxial_body_evidence(geometry, &threads_vec)),
    );
    if let Some(ref t) = threaded {
        spin.details.insert(
            "threaded_turning_evidence".to_string(),
            Value::Object(t.clone()),
        );
        let end_caps: BTreeSet<i64> = t
            .get("thread_termination_face_ids")
            .and_then(Value::as_array)
            .map(|a| a.iter().filter_map(Value::as_i64).collect())
            .unwrap_or_default();
        let filtered: Vec<Value> = spin
            .details
            .get("non_axisymmetric_features")
            .and_then(Value::as_array)
            .map(|arr| {
                arr.iter()
                    .filter(|row| {
                        row.get("face")
                            .and_then(Value::as_i64)
                            .map(|f| !end_caps.contains(&f))
                            .unwrap_or(true)
                    })
                    .cloned()
                    .collect()
            })
            .unwrap_or_default();
        spin.details.insert(
            "non_axisymmetric_features".to_string(),
            Value::Array(filtered),
        );
    }
    let spin_details = &mut spin.details;
    let spin_match = spin_details
        .get("best_match")
        .and_then(Value::as_f64)
        .unwrap_or(spin.confidence);
    let extra_turn_mill_features: Vec<JsonMap<String, Value>> = spin_details
        .get("non_axisymmetric_features")
        .and_then(Value::as_array)
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let patterns: Vec<JsonMap<String, Value>> = spin_details
        .get("manufacturing_features")
        .and_then(Value::as_array)
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let gear = patterns
        .iter()
        .any(|f| f.get("kind").and_then(Value::as_str) == Some("gear_teeth"));
    let knurl = patterns
        .iter()
        .any(|f| f.get("kind").and_then(Value::as_str) == Some("knurl"));

    if is_truthy(spin_details.get("spin_timeout"))
        || spin_details.get("reason").and_then(Value::as_str) == Some("spin_timeout")
    {
        spin_details.insert(
            "reason".to_string(),
            Value::String("spin_timeout".to_string()),
        );
        let body = spin_details
            .get("coaxial_body_evidence")
            .and_then(Value::as_object);
        let auto_proof = body
            .and_then(|b| b.get("automatic_family_proof"))
            .and_then(Value::as_bool)
            == Some(true);
        let whole_cov = body
            .and_then(|b| b.get("whole_part_coverage_verified"))
            .and_then(Value::as_bool)
            == Some(true);
        if auto_proof && whole_cov {
            let has_sec = is_truthy(body.and_then(|b| b.get("secondary_features")));
            let family = if gear || (!knurl && has_sec) {
                ProcessFamily::TURN_MILL
            } else {
                ProcessFamily::TURNING
            };
            let confidence = body
                .and_then(|b| b.get("confidence"))
                .and_then(Value::as_f64);
            if let Some(c) = confidence {
                candidates.push(Value::Object(_candidate(
                    family,
                    c,
                    "accepted_coaxial_body_after_spin_timeout",
                )));
            }
            let mut extra = JsonMap::new();
            extra.insert(
                "family".to_string(),
                Value::String(family.as_str().to_string()),
            );
            debug.add(
                "classifier",
                "Accepted coaxial-body proof selects the process after a spin timeout",
                Some(extra),
            );
            return build_fn(
                Some(family),
                confidence,
                ClassificationStatus::CLASSIFIED,
                candidates,
                Some(spin_details.clone()),
                None,
                None,
                debug,
                Some(geometry),
                None,
                None,
                None,
            );
        }
        let mut extra = JsonMap::new();
        extra.insert(
            "reason".to_string(),
            Value::String("spin_timeout".to_string()),
        );
        debug.add(
            "classifier",
            "Spin timeout has no accepted coaxial-body proof",
            Some(extra),
        );
        return build_fn(
            Some(ProcessFamily::AMBIGUOUS),
            None,
            ClassificationStatus::AMBIGUOUS,
            candidates,
            Some(spin_details.clone()),
            None,
            None,
            debug,
            Some(geometry),
            None,
            Some("spin_timeout"),
            Some("The spin test exceeded its time budget."),
        );
    }

    if let Some(shaft) = shaft_routing_evidence(geometry, &threads_vec) {
        spin_details.insert(
            "shaft_routing_evidence".to_string(),
            Value::Object(shaft.clone()),
        );
        let conf = shaft
            .get("confidence")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        let method = shaft.get("method").and_then(Value::as_str).unwrap_or("");
        candidates.push(Value::Object(_candidate(
            ProcessFamily::TURN_MILL,
            conf,
            method,
        )));
        let mut extra = JsonMap::new();
        extra.insert("evidence".to_string(), Value::Object(shaft));
        debug.add(
            "classifier",
            "Journal and secondary face partition supports Turn + Mill",
            Some(extra),
        );
        return build_fn(
            Some(ProcessFamily::TURN_MILL),
            Some(conf),
            ClassificationStatus::CLASSIFIED,
            candidates,
            Some(spin_details.clone()),
            None,
            None,
            debug,
            Some(geometry),
            None,
            None,
            None,
        );
    }

    if let Some(eccentric) = eccentric_turning_evidence(geometry, &threads_vec) {
        // The same evidence key: the manufacturing plan and feature register read its operations.
        spin_details.insert(
            "shaft_routing_evidence".to_string(),
            Value::Object(eccentric.clone()),
        );
        let milled = eccentric
            .get("secondary_operations")
            .and_then(Value::as_array)
            .map_or(false, |ops| {
                ops.iter()
                    .any(|op| op.get("machine_role").and_then(Value::as_str) == Some("vmc"))
            });
        let family = if milled {
            ProcessFamily::TURN_MILL
        } else {
            ProcessFamily::TURNING
        };
        let conf = eccentric
            .get("confidence")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        let method = eccentric
            .get("method")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        candidates.push(Value::Object(_candidate(family, conf, &method)));
        let mut extra = JsonMap::new();
        extra.insert(
            "family".to_string(),
            Value::String(family.as_str().to_string()),
        );
        extra.insert("evidence".to_string(), Value::Object(eccentric));
        debug.add(
            "classifier",
            if milled {
                "Parallel offset axes are eccentric turning setups with secondary milling"
            } else {
                "Parallel offset axes are eccentric turning setups"
            },
            Some(extra),
        );
        return build_fn(
            Some(family),
            Some(conf),
            ClassificationStatus::CLASSIFIED,
            candidates,
            Some(spin_details.clone()),
            None,
            None,
            debug,
            Some(geometry),
            None,
            None,
            None,
        );
    }

    let flat_revolution = spin_match >= 0.97 && _flat_revolution_candidate(geometry, spin_details);
    // Side cuts must still prove through-thickness cutting before overriding turn-mill.
    // A thin toothed plate (sprocket) is a laser-cut blank: check sheet before gears.
    if flat_route
        && (flat_revolution
            || (spin_match >= 0.90
                && _through_sheet_profile_cuts(geometry, &extra_turn_mill_features)))
    {
        let unfold = run_unfold(geometry, Some(debug));
        let unfold_details = &unfold.details;
        if _is_thin_stock(geometry, unfold_details)
            && (extra_turn_mill_features.is_empty()
                || _through_sheet_profile_cuts(geometry, &extra_turn_mill_features))
        {
            candidates.push(Value::Object(_candidate(
                ProcessFamily::SHEET_METAL,
                unfold.confidence,
                "flat_cut_only_blank",
            )));
            let mut extra = JsonMap::new();
            extra.insert("confidence".to_string(), Value::from(unfold.confidence));
            extra.insert("match".to_string(), Value::from(spin_match));
            debug.add(
                "classifier",
                "Thin blank with through-thickness profile cuts passed as Sheet Metal",
                Some(extra),
            );
            let res = build_fn(
                Some(ProcessFamily::SHEET_METAL),
                Some(unfold.confidence),
                ClassificationStatus::CLASSIFIED,
                candidates,
                Some(spin_details.clone()),
                Some(unfold_details.clone()),
                None,
                debug,
                Some(geometry),
                None,
                None,
                None,
            );
            return _with_flat_cut_fallback(res, geometry, &spin, &unfold, milling_runner, debug);
        }
    }

    let five_axis_blocks_gear_override = spin_match < 0.90
        && (five_axis_assessment.is_five_axis
            || five_axis_assessment.compound_3d_feature_count > 0
            || (five_axis_assessment.freeform_area_fraction >= 0.08
                && five_axis_assessment.non_cardinal_direction_clusters >= 4));
    if (gear || knurl) && !five_axis_blocks_gear_override {
        let family = if gear {
            ProcessFamily::TURN_MILL
        } else {
            ProcessFamily::TURNING
        };
        let evidence = if gear {
            "gear_teeth_require_secondary_cutting"
        } else {
            "knurl_pattern_on_coaxial_body"
        };
        let confidence = if spin_details
            .get("best_match")
            .map(|v| !v.is_null())
            .unwrap_or(false)
        {
            Some(spin_match)
        } else {
            None
        };
        if let Some(c) = confidence {
            candidates.push(Value::Object(_candidate(family, c, evidence)));
        }
        let mut extra = JsonMap::new();
        extra.insert(
            "family".to_string(),
            Value::String(family.as_str().to_string()),
        );
        extra.insert(
            "features".to_string(),
            Value::Array(patterns.into_iter().map(Value::Object).collect()),
        );
        debug.add(
            "classifier",
            "Periodic features select their manufacturing process",
            Some(extra),
        );
        return build_fn(
            Some(family),
            confidence,
            ClassificationStatus::CLASSIFIED,
            candidates,
            Some(spin_details.clone()),
            None,
            None,
            debug,
            Some(geometry),
            None,
            None,
            None,
        );
    }

    if spin_match >= 0.97 && !extra_turn_mill_features.is_empty() {
        candidates.push(Value::Object(_candidate(
            ProcessFamily::TURN_MILL,
            spin_match,
            "rotational_base_with_non_axisymmetric_cuts",
        )));
        let mut extra = JsonMap::new();
        extra.insert("match".to_string(), Value::from(spin_match));
        extra.insert(
            "features".to_string(),
            Value::Array(
                extra_turn_mill_features
                    .into_iter()
                    .map(Value::Object)
                    .collect(),
            ),
        );
        debug.add(
            "classifier",
            "Rotational base contains non-axisymmetric cut features",
            Some(extra),
        );
        return build_fn(
            Some(ProcessFamily::TURN_MILL),
            Some(spin_match),
            ClassificationStatus::CLASSIFIED,
            candidates,
            Some(spin_details.clone()),
            None,
            None,
            debug,
            Some(geometry),
            None,
            None,
            None,
        );
    }
    if spin_match >= 0.97 {
        candidates.push(Value::Object(_candidate(
            ProcessFamily::TURNING,
            spin_match,
            "rotational_volume_overlap",
        )));
        let mut extra = JsonMap::new();
        extra.insert("match".to_string(), Value::from(spin_match));
        debug.add(
            "classifier",
            "Rotational overlap passed as Turning",
            Some(extra),
        );
        return build_fn(
            Some(ProcessFamily::TURNING),
            Some(spin_match),
            ClassificationStatus::CLASSIFIED,
            candidates,
            Some(spin_details.clone()),
            None,
            None,
            debug,
            Some(geometry),
            None,
            None,
            None,
        );
    }
    if spin_match >= 0.90 && !_is_thin_flat_plate_for_partial_spin(geometry, spin_details) {
        candidates.push(Value::Object(_candidate(
            ProcessFamily::TURN_MILL,
            spin_match,
            "partial_rotational_volume_overlap",
        )));
        let mut extra = JsonMap::new();
        extra.insert("match".to_string(), Value::from(spin_match));
        debug.add(
            "classifier",
            "Rotational overlap passed as Turn + Mill",
            Some(extra),
        );
        return build_fn(
            Some(ProcessFamily::TURN_MILL),
            Some(spin_match),
            ClassificationStatus::CLASSIFIED,
            candidates,
            Some(spin_details.clone()),
            None,
            None,
            debug,
            Some(geometry),
            None,
            None,
            None,
        );
    }

    let unfold = run_unfold(geometry, Some(debug));
    let unfold_details = &unfold.details;
    if unfold.passed {
        candidates.push(Value::Object(_candidate(
            ProcessFamily::SHEET_METAL,
            unfold.confidence,
            "connected_developable_shell",
        )));
        let mut extra = JsonMap::new();
        extra.insert("confidence".to_string(), Value::from(unfold.confidence));
        debug.add(
            "classifier",
            "Developable shell passed as Sheet Metal",
            Some(extra),
        );
        return build_fn(
            Some(ProcessFamily::SHEET_METAL),
            Some(unfold.confidence),
            ClassificationStatus::CLASSIFIED,
            candidates,
            Some(spin_details.clone()),
            Some(unfold_details.clone()),
            None,
            debug,
            Some(geometry),
            None,
            None,
            None,
        );
    }

    if flat_route && _is_thin_stock(geometry, unfold_details) {
        candidates.push(Value::Object(_candidate(
            ProcessFamily::SHEET_METAL,
            unfold.confidence,
            "flat_cut_only_blank",
        )));
        let mut extra = JsonMap::new();
        extra.insert("confidence".to_string(), Value::from(unfold.confidence));
        debug.add(
            "classifier",
            "Flat cut-only blank passed as Sheet Metal",
            Some(extra),
        );
        let res = build_fn(
            Some(ProcessFamily::SHEET_METAL),
            Some(unfold.confidence),
            ClassificationStatus::CLASSIFIED,
            candidates,
            Some(spin_details.clone()),
            Some(unfold_details.clone()),
            None,
            debug,
            Some(geometry),
            None,
            None,
            None,
        );
        return _with_flat_cut_fallback(res, geometry, &spin, &unfold, milling_runner, debug);
    }

    if let Some(cross) = cross_hole_routing_evidence(geometry, &threads_vec) {
        // A turned body with cross holes is Turn + Mill, also when the holes lower the overlap (#205).
        spin_details.insert(
            "cross_hole_routing_evidence".to_string(),
            Value::Object(cross.clone()),
        );
        let conf = cross
            .get("confidence")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        let method = cross.get("method").and_then(Value::as_str).unwrap_or("");
        candidates.push(Value::Object(_candidate(
            ProcessFamily::TURN_MILL,
            conf,
            method,
        )));
        let mut extra = JsonMap::new();
        extra.insert("evidence".to_string(), Value::Object(cross));
        debug.add(
            "classifier",
            "Revolved faces and off-axis holes support Turn + Mill",
            Some(extra),
        );
        return build_fn(
            Some(ProcessFamily::TURN_MILL),
            Some(conf),
            ClassificationStatus::CLASSIFIED,
            candidates,
            Some(spin_details.clone()),
            Some(unfold_details.clone()),
            None,
            debug,
            Some(geometry),
            None,
            None,
            None,
        );
    }

    let mut milling = run_milling(geometry, Some(debug));
    if milling.passed {
        let evidence = milling
            .details
            .get("evidence")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .unwrap_or("positive_internal_cut_evidence")
            .to_string();
        candidates.push(Value::Object(_candidate(
            ProcessFamily::MILLING,
            milling.confidence,
            &evidence,
        )));
        let mut extra = JsonMap::new();
        extra.insert("confidence".to_string(), Value::from(milling.confidence));
        extra.insert("evidence".to_string(), Value::String(evidence));
        debug.add(
            "classifier",
            "Positive cut evidence passed as Milling",
            Some(extra),
        );
        if let Some(turned_ext) = _turned_exterior_turn_mill_evidence(geometry, spin_details) {
            spin_details.insert(
                "turned_exterior_evidence".to_string(),
                Value::Object(turned_ext),
            );
        }
        let res = build_fn(
            Some(ProcessFamily::MILLING),
            Some(milling.confidence),
            ClassificationStatus::CLASSIFIED,
            candidates,
            Some(spin_details.clone()),
            Some(unfold_details.clone()),
            Some(milling.details),
            debug,
            Some(geometry),
            None,
            None,
            None,
        );
        return _with_through_profile(res, geometry, unfold_details, flat_route, debug);
    }

    if !flat_route && _is_thin_stock(geometry, unfold_details) {
        // A proven flat blank that no other check routes is milled to size from stock (d2o#853,
        // Rajesh 2026-10-22): a plain plate too thick for every laser needs no review.
        candidates.push(Value::Object(_candidate(
            ProcessFamily::MILLING,
            unfold.confidence,
            "flat_blank_profile",
        )));
        let mut extra = JsonMap::new();
        extra.insert("confidence".to_string(), Value::from(unfold.confidence));
        debug.add(
            "classifier",
            "Flat blank without the flat route is machined to size",
            Some(extra),
        );
        return build_fn(
            Some(ProcessFamily::MILLING),
            Some(unfold.confidence),
            ClassificationStatus::CLASSIFIED,
            candidates,
            Some(spin_details.clone()),
            Some(unfold_details.clone()),
            Some(milling.details),
            debug,
            Some(geometry),
            None,
            None,
            None,
        );
    }

    if let Some(strip) = rolled_shell_evidence(geometry, true) {
        // A short arc of a thin wall (d2o EXV-2 tabs: 1 mm, R48.5, 12 x 19 mm): the sheet thickness is the wall.
        let strip_unfold = rolled_unfold_result(&strip);
        candidates.push(Value::Object(_candidate(
            ProcessFamily::SHEET_METAL,
            strip_unfold.confidence,
            "rolled_shell_verified",
        )));
        let mut extra = JsonMap::new();
        extra.insert("evidence".to_string(), Value::Object(strip));
        debug.add(
            "classifier",
            "Short arc of a rolled wall passed as Sheet Metal",
            Some(extra),
        );
        return build_fn(
            Some(ProcessFamily::SHEET_METAL),
            Some(strip_unfold.confidence),
            ClassificationStatus::CLASSIFIED,
            candidates,
            Some(spin_details.clone()),
            Some(strip_unfold.details),
            None,
            debug,
            Some(geometry),
            None,
            None,
            None,
        );
    }

    if let Some(prismatic) = prismatic_faces(geometry, Some(unfold_details)) {
        if let Some(body) = prismatic.get("turned_body").and_then(Value::as_object) {
            // The round faces are one turned body; the planes are its ends, shoulders and flats (d2o EXV-2 vent pins).
            let has_flats = body
                .get("flat_face_ids")
                .and_then(Value::as_array)
                .map(|a| !a.is_empty())
                .unwrap_or(false);
            let family = if has_flats {
                ProcessFamily::TURN_MILL
            } else {
                ProcessFamily::TURNING
            };
            spin_details.insert(
                "aligned_turned_body".to_string(),
                Value::Object(prismatic.clone()),
            );
            candidates.push(Value::Object(_candidate(
                family,
                0.9,
                "coaxial_turned_body_with_flats",
            )));
            let mut extra = JsonMap::new();
            extra.insert(
                "family".to_string(),
                Value::String(family.as_str().to_string()),
            );
            extra.insert("evidence".to_string(), Value::Object(prismatic));
            debug.add(
                "classifier",
                "Every face is along the axes of one frame and the round faces are one turned body",
                Some(extra),
            );
            return build_fn(
                Some(family),
                Some(0.9),
                ClassificationStatus::CLASSIFIED,
                candidates,
                Some(spin_details.clone()),
                Some(unfold_details.clone()),
                Some(milling.details),
                debug,
                Some(geometry),
                None,
                None,
                None,
            );
        }
        // Every face is reached along the axes of one frame (step-classifier#308, d2o PT-002427; d2o EXV-2).
        milling.details.insert(
            "prismatic_faces".to_string(),
            Value::Object(prismatic.clone()),
        );
        candidates.push(Value::Object(_candidate(
            ProcessFamily::MILLING,
            0.9,
            "prismatic_faces_2_5d",
        )));
        let mut extra = JsonMap::new();
        extra.insert("evidence".to_string(), Value::Object(prismatic));
        debug.add(
            "classifier",
            "Every face is reached along a file axis: Milling",
            Some(extra),
        );
        if let Some(turned_ext) = _turned_exterior_turn_mill_evidence(geometry, spin_details) {
            spin_details.insert(
                "turned_exterior_evidence".to_string(),
                Value::Object(turned_ext),
            );
        }
        let res = build_fn(
            Some(ProcessFamily::MILLING),
            Some(0.9),
            ClassificationStatus::CLASSIFIED,
            candidates,
            Some(spin_details.clone()),
            Some(unfold_details.clone()),
            Some(milling.details),
            debug,
            Some(geometry),
            None,
            None,
            None,
        );
        return _with_through_profile(res, geometry, unfold_details, flat_route, debug);
    }

    _append_evidence_candidates(&mut candidates, &spin, &unfold, &milling);
    debug.add(
        "classifier",
        "No family had sufficient geometric proof; result is Ambiguous",
        None,
    );
    build_fn(
        Some(ProcessFamily::AMBIGUOUS),
        None,
        ClassificationStatus::AMBIGUOUS,
        candidates,
        Some(spin.details),
        Some(unfold.details),
        Some(milling.details),
        debug,
        Some(geometry),
        None,
        None,
        None,
    )
}

// py: classifier/classifier.py::_with_through_profile @ 9b8be244c266
pub fn _with_through_profile(
    mut result: ClassificationResult,
    geometry: &StepGeometry,
    unfold_details: &JsonMap<String, Value>,
    flat_route: bool,
    debug: &mut DebugLog,
) -> ClassificationResult {
    if !flat_route {
        return result;
    }
    let started = MonotonicTimer::now();
    let block = through_profile(geometry, Some(unfold_details));
    let res_count = block
        .as_ref()
        .and_then(|b| b.get("residual_features"))
        .and_then(Value::as_array)
        .map(|a| a.len())
        .unwrap_or(0);
    let mut extra = JsonMap::new();
    extra.insert(
        "residual_feature_count".to_string(),
        Value::from(res_count as i64),
    );
    extra.insert(
        "seconds".to_string(),
        Value::from(py_round(started.elapsed().as_secs_f64(), 6)),
    );
    debug.add(
        "through_profile",
        if block.is_some() {
            "Laser through profile of the plate"
        } else {
            "No laser through profile"
        },
        Some(extra),
    );
    if let Some(b) = block {
        result.through_profile = Some(Value::Object(b));
        result.debug_log = debug.to_list().into_iter().map(Value::Object).collect();
    }
    result
}

// py: classifier/classifier.py::_with_flat_cut_fallback @ ed626d3596dc
pub fn _with_flat_cut_fallback(
    mut result: ClassificationResult,
    geometry: &StepGeometry,
    spin: &TestResult,
    unfold: &TestResult,
    milling_runner: Option<MillingRunner<'_>>,
    debug: &mut DebugLog,
) -> ClassificationResult {
    let spin_clone = spin.clone();
    let unfold_clone = unfold.clone();
    let spin_fn = |_g: &StepGeometry, _d: Option<&mut DebugLog>| spin_clone.clone();
    let unfold_fn = |_g: &StepGeometry, _d: Option<&mut DebugLog>| unfold_clone.clone();
    let default_fallback_milling =
        |g: &StepGeometry, d: Option<&mut DebugLog>| run_milling_check(g, d, false);
    let fallback_milling: MillingRunner<'_> = match milling_runner {
        Some(f) => f,
        None => &default_fallback_milling,
    };
    let mut dummy_debug = DebugLog::new();
    let other = classify_geometry(
        geometry,
        Some(&mut dummy_debug),
        Some(&spin_fn),
        Some(&unfold_fn),
        Some(fallback_milling),
        false,
    );
    let last = other.candidates.last().and_then(Value::as_object);
    let other_family = other.family.map(|f| f.as_str().to_string());
    let evidence = last.and_then(|l| {
        if l.get("family").and_then(Value::as_str) == other_family.as_deref() {
            l.get("evidence").cloned()
        } else {
            None
        }
    });
    let mut fb = JsonMap::new();
    fb.insert(
        "family".to_string(),
        other_family.map(Value::String).unwrap_or(Value::Null),
    );
    fb.insert(
        "status".to_string(),
        Value::String(other.status.as_str().to_string()),
    );
    fb.insert(
        "confidence".to_string(),
        other.confidence.map(Value::from).unwrap_or(Value::Null),
    );
    fb.insert("evidence".to_string(), evidence.unwrap_or(Value::Null));
    // The blank size for the wire EDM check against D2O's machines (step-classifier#89).
    if let Some(blank) = flat_blank_size(geometry, Some(&unfold.details)) {
        fb.insert("blank".to_string(), Value::Object(blank));
    }
    debug.add(
        "classifier",
        "Flat cut-only fallback family",
        Some(fb.clone()),
    );
    result.flat_cut_fallback = Some(Value::Object(fb));
    result
}

// py: classifier/classifier.py::_edm_geometry @ d80e205f5145
pub fn _edm_geometry(
    geometry: Option<&StepGeometry>,
    family: Option<ProcessFamily>,
    status: ClassificationStatus,
    section: Option<&JsonMap<String, Value>>,
    rolled: Option<&JsonMap<String, Value>>,
    sheet_metal_analysis: Option<&JsonMap<String, Value>>,
    spin_test: Option<&JsonMap<String, Value>>,
    debug: &mut DebugLog,
) -> Option<JsonMap<String, Value>> {
    let geometry = geometry?;
    let family = family?;
    if !is_register_status(status) || section.is_some() || rolled.is_some() {
        return None;
    }
    if family == ProcessFamily::SHEET_METAL
        && sheet_metal_analysis
            .and_then(|s| s.get("operation_mode"))
            .and_then(Value::as_str)
            != Some("cut_only")
    {
        return None;
    }
    #[cfg(not(feature = "full-processes"))]
    {
        let _ = (geometry, spin_test, debug);
        return None;
    }
    #[cfg(feature = "full-processes")]
    {
    let started = MonotonicTimer::now();
    let result = match detect_edm_geometry(geometry, spin_test) {
        Ok(result) => result,
        Err(exc) => {
            // py: `except Exception as exc`: str(exc) or the class name.
            let message = if exc.message().is_empty() {
                exc.class_name().to_string()
            } else {
                exc.message().to_string()
            };
            let mut extra = JsonMap::new();
            extra.insert("error".to_string(), Value::String(message.clone()));
            debug.add("edm_features", "EDM measures unavailable", Some(extra));
            let mut out = JsonMap::new();
            out.insert(
                "version".to_string(),
                Value::String(EDM_FEATURES_VERSION.to_string()),
            );
            out.insert("profiles".to_string(), Value::Array(Vec::new()));
            out.insert("teeth".to_string(), Value::Array(Vec::new()));
            out.insert("error".to_string(), Value::String(message));
            return Some(out);
        }
    };
    let profile_count = result
        .get("profiles")
        .and_then(Value::as_array)
        .map(|a| a.len())
        .unwrap_or(0);
    let teeth_count = result
        .get("teeth")
        .and_then(Value::as_array)
        .map(|a| a.len())
        .unwrap_or(0);
    let mut extra = JsonMap::new();
    extra.insert(
        "profile_count".to_string(),
        Value::from(profile_count as i64),
    );
    extra.insert("teeth_count".to_string(), Value::from(teeth_count as i64));
    extra.insert(
        "seconds".to_string(),
        Value::from(py_round(started.elapsed().as_secs_f64(), 6)),
    );
    debug.add("edm_features", "Measured the EDM profiles", Some(extra));
    Some(result)
    }
}

// py: classifier/classifier.py::_family_only @ 54cebc179191
pub fn _family_only(
    family: Option<ProcessFamily>,
    confidence: Option<f64>,
    status: ClassificationStatus,
    candidates: Vec<Value>,
    error_code: Option<&str>,
    error_message: Option<&str>,
) -> ClassificationResult {
    let mut res = ClassificationResult {
        family,
        confidence: confidence.map(|c| py_round(c, 6)),
        candidates,
        spin_test: None,
        unfold_test: None,
        milling_evidence: None,
        debug_log: Vec::new(),
        engine_version: ENGINE_VERSION.to_string(),
        manufacturing_plan: None,
        sheet_metal_analysis: None,
        status,
        backend_name: "unknown".to_string(),
        backend_version: "unknown".to_string(),
        algorithm_fingerprint: String::new(),
        runtime_seconds: None,
        error_code: error_code.map(str::to_string),
        error_message: error_message.map(str::to_string),
        feature_register: None,
        pmi: None,
        tolerances: None,
        flat_cut_fallback: None,
        edm_geometry: None,
        through_profile: None,
        mfg_model: None,
        feature_patterns: None,
        five_axis_evidence: None,
    };
    res.__post_init__();
    res
}

// py: classifier/classifier.py::_bounds_dimensions @ 5cd33f382fa0
pub fn _bounds_dimensions(geometry: &StepGeometry) -> Option<[f64; 3]> {
    let (Some(lo), Some(hi)) = (geometry.bounds_min, geometry.bounds_max) else {
        return None;
    };
    let dimensions = [
        (hi.0 - lo.0).max(0.0),
        (hi.1 - lo.1).max(0.0),
        (hi.2 - lo.2).max(0.0),
    ];
    if dimensions.iter().any(|&v| v <= 0.0 || !v.is_finite()) {
        return None;
    }
    Some(dimensions)
}

// py: classifier/classifier.py::_is_thin_stock @ b72b92bdd2ba
pub fn _is_thin_stock(geometry: &StepGeometry, unfold_details: &JsonMap<String, Value>) -> bool {
    measured_thin_plate(geometry, unfold_details)
}

/// Reject thin flat plates (e.g. PT-010855 `202 x 171 x 10 mm`, D/L ≈ 20.2, or large flat
/// cover plates like PT-010898 `Ø219 x 10 mm`, D/L ≈ 21.9 with no coaxial turned bores/steps)
/// from taking the `partial_rotational_volume_overlap` (`0.90 <= spin_match < 0.97`) `turn_mill`
/// shortcut so they fall through to `sheet_metal` / `milling` (and laser + milling routes).
pub fn _is_thin_flat_plate_for_partial_spin(
    geometry: &StepGeometry,
    spin_details: &JsonMap<String, Value>,
) -> bool {
    let best_axis = spin_details
        .get("best_axis")
        .and_then(Value::as_object);
    let axis_dir = best_axis
        .and_then(|ba| vec3_from_val(ba.get("direction")))
        .and_then(|d| {
            let n = (d.0 * d.0 + d.1 * d.1 + d.2 * d.2).sqrt();
            (n > 1e-9).then_some((d.0 / n, d.1 / n, d.2 / n))
        });
    let Some(axis) = axis_dir else {
        return false;
    };
    let axis_origin = best_axis
        .and_then(|ba| vec3_from_val(ba.get("origin")))
        .or(geometry.center_of_mass)
        .unwrap_or((0.0, 0.0, 0.0));

    let mut spans: Vec<(f64, f64)> = geometry
        .face_features
        .iter()
        .filter_map(|f| face_interval(geometry, f, axis))
        .collect();
    let pts = points(geometry);
    if let Some(span) = interval(&pts, axis) {
        spans.push(span);
    }
    if spans.is_empty() {
        return false;
    }
    let lo = spans.iter().map(|s| s.0).fold(f64::INFINITY, f64::min);
    let hi = spans.iter().map(|s| s.1).fold(f64::NEG_INFINITY, f64::max);
    let length = hi - lo;
    if length <= 0.0 || length > 25.0 {
        return false;
    }

    // Build an orthonormal basis (u, v) perpendicular to `axis` to measure transverse plate spans.
    let ref_v = if axis.0.abs() < 0.9 {
        (1.0, 0.0, 0.0)
    } else {
        (0.0, 1.0, 0.0)
    };
    let ux = axis.1 * ref_v.2 - axis.2 * ref_v.1;
    let uy = axis.2 * ref_v.0 - axis.0 * ref_v.2;
    let uz = axis.0 * ref_v.1 - axis.1 * ref_v.0;
    let un = (ux * ux + uy * uy + uz * uz).sqrt();
    if un <= 1e-9 {
        return false;
    }
    let u = (ux / un, uy / un, uz / un);
    let v = (
        axis.1 * u.2 - axis.2 * u.1,
        axis.2 * u.0 - axis.0 * u.2,
        axis.0 * u.1 - axis.1 * u.0,
    );

    let (span_u, span_v) = if !pts.is_empty() {
        let su = interval(&pts, u).map(|(a, b)| b - a).unwrap_or(0.0);
        let sv = interval(&pts, v).map(|(a, b)| b - a).unwrap_or(0.0);
        (su, sv)
    } else if let Some(dims) = _bounds_dimensions(geometry) {
        let mut sorted = dims;
        sorted.sort_by(|a, b| a.total_cmp(b));
        (sorted[1], sorted[2])
    } else {
        (0.0, 0.0)
    };
    let max_perp = span_u.max(span_v);
    let min_perp = span_u.min(span_v);
    let width = _radial_width(geometry, axis).unwrap_or(0.0).max(max_perp);
    if width <= 0.0 {
        return false;
    }

    let aspect = width / length;
    if aspect < 6.0 {
        return false;
    }

    // Check whether the outer perimeter is non-circular (aspect > 1.05, planar outer side faces,
    // or missing a near-complete 315° coaxial outer cylinder at the outer radius).
    let non_circular_bbox = min_perp > 1e-6 && (max_perp / min_perp) > 1.05;
    let outer_r_threshold = 0.45 * width;
    let coaxial_outer_cyl_span: f64 = geometry
        .face_features
        .iter()
        .filter(|f| {
            f.surface_type == "cylinder"
                && f.concave != Some(true)
                && f.radius.is_some_and(|r| r >= outer_r_threshold)
                && parallel(f.axis_direction, Some(axis))
        })
        .map(|f| f.angular_span.unwrap_or(std::f64::consts::TAU))
        .sum();
    let missing_full_od = coaxial_outer_cyl_span < 1.75 * std::f64::consts::PI;

    let has_planar_side_walls = geometry.face_features.iter().any(|f| {
        f.surface_type == "plane"
            && f.area >= 0.5 * length * length
            && f.normal.is_some_and(|n| {
                let d = (n.0 * axis.0 + n.1 * axis.1 + n.2 * axis.2).abs();
                d <= 0.05
            })
    });

    if non_circular_bbox || missing_full_od || has_planar_side_walls {
        return true;
    }

    // Large thin flat circular plate (e.g. Ø219 x 10 mm cover plate, D/L >= 10, D >= 120 mm)
    // with NO coaxial internal bores or turned steps on the spin axis: cut from sheet/plate
    // and mill off-axis holes rather than turning from giant round bar.
    if aspect >= 10.0 && width >= 120.0 {
        let has_coaxial_turned_feature = geometry.face_features.iter().any(|f| {
            if !matches!(f.surface_type.as_str(), "cylinder" | "cone" | "torus") {
                return false;
            }
            if !parallel(f.axis_direction, Some(axis)) {
                return false;
            }
            let Some(fo) = f.axis_origin else {
                return false;
            };
            let dx = fo.0 - axis_origin.0;
            let dy = fo.1 - axis_origin.1;
            let dz = fo.2 - axis_origin.2;
            let proj = dx * axis.0 + dy * axis.1 + dz * axis.2;
            let perp = ((dx - proj * axis.0).powi(2)
                + (dy - proj * axis.1).powi(2)
                + (dz - proj * axis.2).powi(2))
            .sqrt();
            if perp > 0.25 {
                return false;
            }
            // Exclude the single outer rim cylinder at full plate diameter.
            let is_outer_rim = f.surface_type == "cylinder"
                && f.concave != Some(true)
                && f.radius.is_some_and(|r| (2.0 * r - width).abs() <= 1.0);
            !is_outer_rim
        });
        if !has_coaxial_turned_feature {
            return true;
        }
    }

    false
}

/// Minimum measured spin overlap (`best_match`) for a `family == "milling"` part with a proven
/// turned cylindrical exterior to emit `turn_mill` (`[cnc_turning, cnc_milling]`) as a secondary
/// candidate route in `process_routes`. The primary `turn_mill` threshold stays at `0.90`.
pub const SECONDARY_TURN_MILL_MIN_SPIN_MATCH: f64 = 0.55;

/// Strict geometric proof that a `family == "milling"` part whose `spin_match` fell below the
/// `0.90` primary `turn_mill` threshold (e.g. a cylindrical housing with a deep side cavity like
/// `PT-011908`) still has a genuine turned cylindrical exterior with coaxial external steps or an
/// external radial groove around `best_axis`.
///
/// Rejects thin flat plates (PT-010855, PT-010898) and rectangular milled blocks with bores or
/// smaller bosses so `process_routes` can safely emit `turn_mill` as a secondary candidate route
/// without lowering the primary `0.90` threshold.
pub fn _turned_exterior_turn_mill_evidence(
    geometry: &StepGeometry,
    spin_details: &JsonMap<String, Value>,
) -> Option<JsonMap<String, Value>> {
    if is_truthy(spin_details.get("spin_timeout")) {
        return None;
    }
    let best_axis = spin_details.get("best_axis").and_then(Value::as_object)?;
    let axis_dir = vec3_from_val(best_axis.get("direction")).and_then(|d| {
        let n = (d.0 * d.0 + d.1 * d.1 + d.2 * d.2).sqrt();
        (n > 1e-9).then_some((d.0 / n, d.1 / n, d.2 / n))
    })?;
    let axis_origin = vec3_from_val(best_axis.get("origin"))?;
    let spin_match = spin_details
        .get("best_match")
        .and_then(Value::as_f64)
        .or_else(|| best_axis.get("score").and_then(Value::as_f64))?;
    if !spin_match.is_finite() || spin_match < SECONDARY_TURN_MILL_MIN_SPIN_MATCH {
        return None;
    }
    if _is_thin_flat_plate_for_partial_spin(geometry, spin_details) {
        return None;
    }

    // Measure axial extent along `axis_dir` and transverse envelope perpendicular to `axis_dir`.
    let mut part_spans: Vec<(f64, f64)> = geometry
        .face_features
        .iter()
        .filter_map(|f| face_interval(geometry, f, axis_dir))
        .collect();
    let pts = points(geometry);
    if let Some(span) = interval(&pts, axis_dir) {
        part_spans.push(span);
    }
    if part_spans.is_empty() {
        return None;
    }
    let part_z_lo = part_spans.iter().map(|s| s.0).fold(f64::INFINITY, f64::min);
    let part_z_hi = part_spans
        .iter()
        .map(|s| s.1)
        .fold(f64::NEG_INFINITY, f64::max);
    let part_length = part_z_hi - part_z_lo;
    if !part_length.is_finite() || part_length <= 0.0 {
        return None;
    }

    let ref_v = if axis_dir.0.abs() < 0.9 {
        (1.0, 0.0, 0.0)
    } else {
        (0.0, 1.0, 0.0)
    };
    let ux = axis_dir.1 * ref_v.2 - axis_dir.2 * ref_v.1;
    let uy = axis_dir.2 * ref_v.0 - axis_dir.0 * ref_v.2;
    let uz = axis_dir.0 * ref_v.1 - axis_dir.1 * ref_v.0;
    let un = (ux * ux + uy * uy + uz * uz).sqrt();
    if un <= 1e-9 {
        return None;
    }
    let u = (ux / un, uy / un, uz / un);
    let v = (
        axis_dir.1 * u.2 - axis_dir.2 * u.1,
        axis_dir.2 * u.0 - axis_dir.0 * u.2,
        axis_dir.0 * u.1 - axis_dir.1 * u.0,
    );

    let (span_u, span_v) = if !pts.is_empty() {
        let su = interval(&pts, u).map(|(a, b)| b - a).unwrap_or(0.0);
        let sv = interval(&pts, v).map(|(a, b)| b - a).unwrap_or(0.0);
        (su, sv)
    } else if let Some(dims) = _bounds_dimensions(geometry) {
        let mut sorted = dims;
        sorted.sort_by(|a, b| a.total_cmp(b));
        (sorted[1], sorted[2])
    } else {
        (0.0, 0.0)
    };
    let max_perp = span_u.max(span_v);
    if !max_perp.is_finite() || max_perp <= 0.0 {
        return None;
    }

    // Collect external (convex) cylindrical faces coaxial with `best_axis`.
    let coaxial_tol = (_bounds_diagonal(geometry) * 1e-4).clamp(1e-3, 0.25);
    struct ExtCyl {
        radius: f64,
        z_lo: f64,
        z_hi: f64,
        angular_span: f64,
    }
    let mut ext_cyls: Vec<ExtCyl> = Vec::new();
    for face in &geometry.face_features {
        if face.surface_type != "cylinder" {
            continue;
        }
        let is_external = match face.concave {
            Some(c) => !c,
            None => face.orientation == 0,
        };
        if !is_external {
            continue;
        }
        let Some(radius) = face.radius.filter(|&r| r.is_finite() && r > 0.0) else {
            continue;
        };
        if !parallel(face.axis_direction, Some(axis_dir)) {
            continue;
        }
        let Some(fo) = face.axis_origin else {
            continue;
        };
        let dx = fo.0 - axis_origin.0;
        let dy = fo.1 - axis_origin.1;
        let dz = fo.2 - axis_origin.2;
        let proj = dx * axis_dir.0 + dy * axis_dir.1 + dz * axis_dir.2;
        let perp = ((dx - proj * axis_dir.0).powi(2)
            + (dy - proj * axis_dir.1).powi(2)
            + (dz - proj * axis_dir.2).powi(2))
        .sqrt();
        if perp > coaxial_tol {
            continue;
        }
        let Some((z_lo, z_hi)) = face_interval(geometry, face, axis_dir) else {
            continue;
        };
        if !z_lo.is_finite() || !z_hi.is_finite() || z_hi - z_lo < 0.3 {
            continue;
        }
        let angular_span = face
            .angular_span
            .unwrap_or(0.0)
            .clamp(0.0, std::f64::consts::TAU);
        if angular_span <= 0.0 {
            continue;
        }
        ext_cyls.push(ExtCyl {
            radius,
            z_lo,
            z_hi,
            angular_span,
        });
    }
    if ext_cyls.is_empty() {
        return None;
    }

    // Compute exact angular wrap at each face's midpoint Z across faces of matching radius
    // (within 0.25 mm) so split 180° half-cylinders combine accurately without inflating stacked
    // axial segments. Keep only coaxial exterior faces with at least ~180° wrap.
    const RADIUS_CLUSTER_TOL_MM: f64 = 0.25;
    struct SubstantialCyl {
        radius: f64,
        z_lo: f64,
        z_hi: f64,
        effective_span: f64,
    }
    let mut substantial_cyls: Vec<SubstantialCyl> = Vec::new();
    for c in &ext_cyls {
        let z_mid = 0.5 * (c.z_lo + c.z_hi);
        let wrap_at_mid: f64 = ext_cyls
            .iter()
            .filter(|other| {
                (other.radius - c.radius).abs() <= RADIUS_CLUSTER_TOL_MM
                    && other.z_lo <= z_mid + 1e-6
                    && other.z_hi >= z_mid - 1e-6
            })
            .map(|other| other.angular_span)
            .sum::<f64>()
            .min(std::f64::consts::TAU);
        if wrap_at_mid >= std::f64::consts::PI - 0.05 {
            substantial_cyls.push(SubstantialCyl {
                radius: c.radius,
                z_lo: c.z_lo,
                z_hi: c.z_hi,
                effective_span: wrap_at_mid,
            });
        }
    }
    if substantial_cyls.is_empty() {
        return None;
    }

    let max_od_radius = substantial_cyls
        .iter()
        .map(|b| b.radius)
        .fold(0.0_f64, f64::max);

    // Outer cylindrical envelope checks:
    // 1. Largest coaxial exterior OD must span at least 90% of the widest transverse extent,
    //    rejecting rectangular blocks with smaller bosses or elongated plates.
    if 2.0 * max_od_radius < 0.90 * max_perp {
        return None;
    }
    // 2. When vertex coordinates are present (all real B-reps), no part vertex may protrude
    //    significantly beyond the coaxial OD (rejects even a square block with a flush ØW boss,
    //    whose corners sit at radius W/√2 ≈ 1.414 * R_od).
    if !geometry.vertex_points.is_empty() {
        let max_vertex_r = geometry
            .vertex_points
            .values()
            .map(|p| {
                let dx = p.0 - axis_origin.0;
                let dy = p.1 - axis_origin.1;
                let dz = p.2 - axis_origin.2;
                let proj = dx * axis_dir.0 + dy * axis_dir.1 + dz * axis_dir.2;
                ((dx - proj * axis_dir.0).powi(2)
                    + (dy - proj * axis_dir.1).powi(2)
                    + (dz - proj * axis_dir.2).powi(2))
                .sqrt()
            })
            .fold(0.0_f64, f64::max);
        if max_vertex_r > 0.0 && max_od_radius + 0.25 < 0.90 * max_vertex_r {
            return None;
        }
    }

    // At least one coaxial exterior cylinder (e.g., top rim, groove floor, or coaxial boss) must
    // wrap nearly 360° (>= 315°), and coaxial exterior cylinders must span >= 50% of part length.
    let max_any_span = substantial_cyls
        .iter()
        .map(|b| b.effective_span)
        .fold(0.0_f64, f64::max);
    if max_any_span < 1.75 * std::f64::consts::PI - 0.05 {
        return None;
    }

    let mut axial_intervals: Vec<(f64, f64)> = substantial_cyls
        .iter()
        .map(|b| (b.z_lo, b.z_hi))
        .collect();
    axial_intervals.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut merged_axial: Vec<(f64, f64)> = Vec::new();
    for (lo, hi) in axial_intervals {
        if let Some(last) = merged_axial.last_mut() {
            if lo <= last.1 + 0.05 {
                last.1 = last.1.max(hi);
                continue;
            }
        }
        merged_axial.push((lo, hi));
    }
    let covered_length: f64 = merged_axial.iter().map(|(lo, hi)| (hi - lo).max(0.0)).sum();
    let axial_coverage_ratio = (covered_length / part_length).clamp(0.0, 1.0);
    if axial_coverage_ratio < 0.50 {
        return None;
    }

    // Strict turned-exterior feature evidence:
    // (a) External radial groove: a near-360° coaxial exterior cylinder axially flanked on both
    //     sides by strictly larger-radius (>= +0.4 mm) coaxial exterior cylinders.
    let has_external_radial_groove = substantial_cyls.iter().any(|groove| {
        if groove.effective_span < 1.75 * std::f64::consts::PI - 0.05 {
            return false;
        }
        let has_lower_shoulder = substantial_cyls
            .iter()
            .any(|b| b.radius >= groove.radius + 0.4 && b.z_lo < groove.z_lo - 0.1);
        let has_upper_shoulder = substantial_cyls
            .iter()
            .any(|b| b.radius >= groove.radius + 0.4 && b.z_hi > groove.z_hi + 0.1);
        has_lower_shoulder && has_upper_shoulder
    });

    // (b) Coaxial external cylindrical steps: at least 2 distinct radii (separated by >= 0.5 mm)
    //     among substantial coaxial exterior cylinders with axial length >= 0.5 mm.
    let mut step_radii: Vec<f64> = Vec::new();
    let mut sorted_step_cyls: Vec<&SubstantialCyl> = substantial_cyls
        .iter()
        .filter(|b| b.z_hi - b.z_lo >= 0.5)
        .collect();
    sorted_step_cyls.sort_by(|a, b| a.radius.total_cmp(&b.radius));
    for b in sorted_step_cyls {
        if step_radii
            .last()
            .is_none_or(|&prev| (b.radius - prev).abs() >= 0.5)
        {
            step_radii.push(b.radius);
        }
    }
    let has_coaxial_external_steps = step_radii.len() >= 2;

    if !has_external_radial_groove && !has_coaxial_external_steps {
        return None;
    }

    let mut all_radii: Vec<f64> = Vec::new();
    let mut sorted_all: Vec<f64> = substantial_cyls.iter().map(|b| b.radius).collect();
    sorted_all.sort_by(|a, b| a.total_cmp(b));
    for r in sorted_all {
        if all_radii
            .last()
            .is_none_or(|&prev| (r - prev).abs() >= RADIUS_CLUSTER_TOL_MM)
        {
            all_radii.push(py_round(r, 6));
        }
    }

    let mut ev = JsonMap::new();
    ev.insert("eligible".to_string(), Value::Bool(true));
    ev.insert(
        "spin_match".to_string(),
        Value::from(py_round(spin_match, 6)),
    );
    ev.insert("is_thin_flat_plate".to_string(), Value::Bool(false));
    ev.insert(
        "has_external_radial_groove".to_string(),
        Value::Bool(has_external_radial_groove),
    );
    ev.insert(
        "has_coaxial_external_steps".to_string(),
        Value::Bool(has_coaxial_external_steps),
    );
    ev.insert(
        "max_od_radius_mm".to_string(),
        Value::from(py_round(max_od_radius, 6)),
    );
    ev.insert(
        "distinct_exterior_radii_mm".to_string(),
        serde_json::json!(all_radii),
    );
    ev.insert(
        "axial_coverage_ratio".to_string(),
        Value::from(py_round(axial_coverage_ratio, 6)),
    );
    Some(ev)
}

// py: classifier/classifier.py::_flat_revolution_candidate @ e0c03a421b3d
pub fn _flat_revolution_candidate(
    geometry: &StepGeometry,
    spin_details: &JsonMap<String, Value>,
) -> bool {
    if let Some(axis) = spin_details
        .get("best_axis")
        .and_then(Value::as_object)
        .and_then(|ba| vec3_from_val(ba.get("direction")))
    {
        let mut spans: Vec<(f64, f64)> = geometry
            .face_features
            .iter()
            .filter_map(|f| face_interval(geometry, f, axis))
            .collect();
        let pts = points(geometry);
        if let Some(span) = interval(&pts, axis) {
            spans.push(span);
        }
        let width = _radial_width(geometry, axis);
        if !spans.is_empty() {
            if let Some(w) = width.filter(|&v| v != 0.0) {
                let lo = spans.iter().map(|s| s.0).fold(f64::INFINITY, f64::min);
                let hi = spans.iter().map(|s| s.1).fold(f64::NEG_INFINITY, f64::max);
                let length = hi - lo;
                return length > 0.0 && length < w;
            }
        }
    }
    if let Some(mut dims) = _bounds_dimensions(geometry) {
        dims.sort_by(|a, b| a.total_cmp(b));
        return dims[0] < dims[1];
    }
    false
}

// py: classifier/classifier.py::_radial_width @ 3e1c0952e3b1
pub fn _radial_width(geometry: &StepGeometry, axis: (f64, f64, f64)) -> Option<f64> {
    let mut widths: Vec<f64> = geometry
        .face_features
        .iter()
        .filter_map(|face| {
            if face.surface_type == "cylinder"
                && face.radius.unwrap_or(0.0) != 0.0
                && face.axis_direction.is_some()
                && parallel(face.axis_direction, Some(axis))
            {
                Some(2.0 * face.radius.unwrap())
            } else {
                None
            }
        })
        .collect();
    if let Some(dimensions) = _bounds_dimensions(geometry) {
        let components = [axis.0, axis.1, axis.2];
        for (index, &component) in components.iter().enumerate() {
            if (component.abs() - 1.0).abs() <= 1e-6 {
                for (other, &value) in dimensions.iter().enumerate() {
                    if other != index {
                        widths.push(value);
                    }
                }
            }
        }
    }
    widths.into_iter().reduce(f64::max)
}

// py: classifier/classifier.py::_sheet_normal @ 3cdbc267d26a
pub fn _sheet_normal(geometry: &StepGeometry) -> Option<(f64, f64, f64)> {
    let dimensions = _bounds_dimensions(geometry)?;
    let smallest = dimensions[0].min(dimensions[1]).min(dimensions[2]);
    let tolerance = smallest.max(1.0) * 1e-6;
    let thin_axes: Vec<usize> = dimensions
        .iter()
        .enumerate()
        .filter_map(|(index, &value)| {
            if (value - smallest).abs() <= tolerance {
                Some(index)
            } else {
                None
            }
        })
        .collect();
    if thin_axes.len() != 1 {
        return None;
    }
    let mut normal = [0.0, 0.0, 0.0];
    normal[thin_axes[0]] = 1.0;
    Some((normal[0], normal[1], normal[2]))
}

// py: classifier/classifier.py::_through_sheet_profile_cuts @ 1caee101c9fb
pub fn _through_sheet_profile_cuts(
    geometry: &StepGeometry,
    features: &[JsonMap<String, Value>],
) -> bool {
    if features.is_empty() {
        return false;
    }
    let Some(normal) = _sheet_normal(geometry) else {
        return false;
    };
    let Some(dimensions) = _bounds_dimensions(geometry) else {
        return false;
    };
    let sheet_thickness = dimensions[0].min(dimensions[1]).min(dimensions[2]);
    if sheet_thickness <= 0.0 {
        return false;
    }
    let plate_span = crate::boundary_extent::boundary_interval(geometry, normal, None).or_else(
        || {
            let (Some(bmin), Some(bmax)) = (geometry.bounds_min, geometry.bounds_max) else {
                return None;
            };
            let lo = normal.0 * bmin.0 + normal.1 * bmin.1 + normal.2 * bmin.2;
            let hi = normal.0 * bmax.0 + normal.1 * bmax.1 + normal.2 * bmax.2;
            Some((lo.min(hi), lo.max(hi)))
        },
    );
    let end_tol = (sheet_thickness * 0.05).max(1e-3);

    for feature in features {
        let kind = feature.get("kind").and_then(Value::as_str);
        let face_opt = feature.get("face").and_then(Value::as_i64).and_then(|idx| {
            if idx >= 0 {
                if let Some(f) = geometry.face_features.get(idx as usize) {
                    if f.index == idx {
                        return Some(f);
                    }
                }
            }
            geometry.face_features.iter().find(|f| f.index == idx)
        });

        match kind {
            Some("non_coaxial_internal_cylinder") => {
                let Some(direction) = vec3_from_val(feature.get("axis_direction"))
                    .or_else(|| face_opt.and_then(|f| f.axis_direction))
                else {
                    return false;
                };
                let alignment = (normal.0 * direction.0
                    + normal.1 * direction.1
                    + normal.2 * direction.2)
                    .abs();
                if alignment < 1.0 - 1e-5 {
                    return false;
                }
                // Prefer exact axial span when face geometry is available so partial-arc through
                // cutouts (e.g. 180° stadium slot ends, 90° corner fillets, split STEP cylinders)
                // pass while blind holes and stepped counterbores are rejected.
                let span_ok = face_opt
                    .and_then(|face| face_interval(geometry, face, normal))
                    .and_then(|(f_lo, f_hi)| {
                        let (p_lo, p_hi) = plate_span?;
                        let height = f_hi - f_lo;
                        Some(
                            (height - sheet_thickness).abs() / sheet_thickness <= 0.15
                                && (f_lo - p_lo).abs() <= end_tol
                                && (f_hi - p_hi).abs() <= end_tol,
                        )
                    });
                if let Some(ok) = span_ok {
                    if !ok {
                        return false;
                    }
                    continue;
                }
                let Some(diameter) = feature
                    .get("diameter_mm")
                    .and_then(Value::as_f64)
                    .filter(|&d| d != 0.0)
                else {
                    return false;
                };
                let Some(area) = feature.get("area").and_then(Value::as_f64) else {
                    return false;
                };
                let arc_length = match face_opt.and_then(|f| f.angular_span) {
                    Some(span) if span.is_finite() && span > 1e-6 => 0.5 * diameter * span,
                    _ => std::f64::consts::PI * diameter,
                };
                let wall_height = area / arc_length;
                if (wall_height - sheet_thickness).abs() / sheet_thickness > 0.15 {
                    return false;
                }
            }
            Some("axial_side_flat") => {
                let Some(face) = face_opt else {
                    return false;
                };
                if face.surface_type != "plane" {
                    return false;
                }
                let Some(face_normal) = face.normal else {
                    return false;
                };
                let alignment = (normal.0 * face_normal.0
                    + normal.1 * face_normal.1
                    + normal.2 * face_normal.2)
                    .abs();
                if alignment > 1e-5 {
                    return false;
                }
                let Some((p_lo, p_hi)) = plate_span else {
                    return false;
                };
                let Some((f_lo, f_hi)) = face_interval(geometry, face, normal) else {
                    return false;
                };
                let height = f_hi - f_lo;
                if (height - sheet_thickness).abs() / sheet_thickness > 0.15
                    || (f_lo - p_lo).abs() > end_tol
                    || (f_hi - p_hi).abs() > end_tol
                {
                    return false;
                }
            }
            _ => return false,
        }
    }
    true
}

// py: classifier/classifier.py::_append_evidence_candidates @ 70fe4074431d
pub fn _append_evidence_candidates(
    candidates: &mut Vec<Value>,
    spin: &TestResult,
    unfold: &TestResult,
    milling: &TestResult,
) {
    let mut evidence = [
        (
            ProcessFamily::TURNING,
            spin.confidence,
            "rotational_overlap_below_threshold",
        ),
        (
            ProcessFamily::SHEET_METAL,
            unfold.confidence,
            "shell_evidence_below_threshold",
        ),
        (
            ProcessFamily::MILLING,
            milling.confidence,
            "cut_evidence_below_threshold",
        ),
    ];
    evidence.sort_by(|a, b| {
        (-a.1)
            .total_cmp(&(-b.1))
            .then_with(|| a.0.as_str().cmp(b.0.as_str()))
    });
    for (family, score, name) in evidence {
        if score >= 0.20 {
            candidates.push(Value::Object(_candidate(family, score, name)));
        }
    }
}

// py: classifier/classifier.py::_candidate @ b0968fa9aeca
pub fn _candidate(
    family: ProcessFamily,
    confidence: f64,
    evidence: &str,
) -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    out.insert(
        "family".to_string(),
        Value::String(family.as_str().to_string()),
    );
    out.insert(
        "confidence".to_string(),
        Value::from(py_round(confidence, 6)),
    );
    out.insert("evidence".to_string(), Value::String(evidence.to_string()));
    out
}

// py: classifier/classifier.py::_failure @ b4d227e1e5b7
pub fn _failure(
    status: ClassificationStatus,
    code: &str,
    message: &str,
    debug: &mut DebugLog,
) -> ClassificationResult {
    let mut extra = JsonMap::new();
    extra.insert(
        "status".to_string(),
        Value::String(status.as_str().to_string()),
    );
    extra.insert("error_code".to_string(), Value::String(code.to_string()));
    extra.insert("error".to_string(), Value::String(message.to_string()));
    debug.add("classifier", "Classification failed", Some(extra));
    let (backend_name, backend_version) = occ_backend_info()
        .unwrap_or_else(|_| ("unavailable".to_string(), "unavailable".to_string()));
    let mut res = ClassificationResult {
        family: None,
        confidence: None,
        candidates: Vec::new(),
        spin_test: None,
        unfold_test: None,
        milling_evidence: None,
        manufacturing_plan: None,
        sheet_metal_analysis: None,
        debug_log: debug.to_list().into_iter().map(Value::Object).collect(),
        engine_version: ENGINE_VERSION.to_string(),
        status,
        backend_name,
        backend_version,
        algorithm_fingerprint: ALGORITHM_FINGERPRINT.clone(),
        runtime_seconds: None,
        error_code: Some(code.to_string()),
        error_message: Some(message.to_string()),
        feature_register: None,
        pmi: None,
        tolerances: None,
        flat_cut_fallback: None,
        edm_geometry: None,
        through_profile: None,
        mfg_model: None,
        feature_patterns: None,
        five_axis_evidence: None,
    };
    res.__post_init__();
    res
}

// py: classifier/classifier.py::_result @ 81d2fc9a09f3
pub fn _result(
    family: Option<ProcessFamily>,
    confidence: Option<f64>,
    status: ClassificationStatus,
    candidates: Vec<Value>,
    spin_test: Option<JsonMap<String, Value>>,
    unfold_test: Option<JsonMap<String, Value>>,
    milling_evidence: Option<JsonMap<String, Value>>,
    debug: &mut DebugLog,
    geometry: Option<&StepGeometry>,
    section: Option<&JsonMap<String, Value>>,
    error_code: Option<&str>,
    error_message: Option<&str>,
) -> ClassificationResult {
    let rolled = if family == Some(ProcessFamily::SHEET_METAL) {
        unfold_test
            .as_ref()
            .and_then(|u| u.get("rolled_shell"))
            .and_then(Value::as_object)
            .cloned()
    } else {
        None
    };
    let mut sheet_metal_analysis: Option<JsonMap<String, Value>> = {
        #[cfg(feature = "full-processes")]
        {
            if let Some(ref r) = rolled {
                Some(rolled_sheet_analysis(r))
            } else if let (Some(geom), Some(ProcessFamily::SHEET_METAL)) = (geometry, family) {
                Some(analyze_sheet_metal(
                    geom,
                    unfold_test.as_ref(),
                    None,
                    "mild_steel",
                    None,
                ))
            } else {
                None
            }
        }
        #[cfg(not(feature = "full-processes"))]
        {
            None
        }
    };
    if let (Some(_), Some(geom), Some(ref mut sma)) =
        (rolled.as_ref(), geometry, sheet_metal_analysis.as_mut())
    {
        sma.insert(
            "source_step_hash".to_string(),
            geom.source_sha256
                .clone()
                .map(Value::String)
                .unwrap_or(Value::Null),
        );
    }

    let mut features: Option<JsonMap<String, Value>> = None;
    if let (Some(geom), Some(fam)) = (geometry, family) {
        if is_register_status(status) {
            let exclude_convex = matches!(fam, ProcessFamily::TURNING | ProcessFamily::TURN_MILL);
            features = Some(detect_manufacturing_features(geom, exclude_convex));
        }
    }

    let manufacturing_plan: Option<JsonMap<String, Value>> = if let Some(geom) = geometry {
        if let Some(sec) = section {
            Some(section_manufacturing_plan(sec))
        } else if let Some(ref r) = rolled {
            Some(rolled_manufacturing_plan(r))
        } else {
            build_manufacturing_plan(
                geom,
                family,
                spin_test.as_ref(),
                unfold_test.as_ref(),
                sheet_metal_analysis.as_ref(),
                features.as_ref(),
            )
        }
    } else {
        None
    };

    let mut feature_register: Option<JsonMap<String, Value>> = None;
    if let (Some(geom), Some(_fam)) = (geometry, family) {
        if is_register_status(status) {
            let started = MonotonicTimer::now();
            let reg = build_feature_register(
                geom,
                family,
                spin_test.as_ref(),
                unfold_test.as_ref(),
                sheet_metal_analysis.as_ref(),
                features.as_ref(),
            );
            let fcount = reg
                .get("features")
                .and_then(Value::as_array)
                .map(|a| a.len())
                .unwrap_or(0);
            let mut extra = JsonMap::new();
            extra.insert("feature_count".to_string(), Value::from(fcount as i64));
            extra.insert(
                "seconds".to_string(),
                Value::from(py_round(started.elapsed().as_secs_f64(), 6)),
            );
            debug.add(
                "feature_register",
                "Built the feature register",
                Some(extra),
            );
            feature_register = Some(reg);
        }
    }

    let edm_geometry = _edm_geometry(
        geometry,
        family,
        status,
        section,
        rolled.as_ref(),
        sheet_metal_analysis.as_ref(),
        spin_test.as_ref(),
        debug,
    );

    let backend_name = geometry
        .and_then(|g| g.backend_name.clone())
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| "unknown".to_string());
    let backend_version = geometry
        .and_then(|g| g.backend_version.clone())
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| "unknown".to_string());

    let mut res = ClassificationResult {
        edm_geometry: edm_geometry.map(Value::Object),
        family,
        confidence: confidence.map(|c| py_round(c, 6)),
        candidates,
        spin_test: spin_test.map(Value::Object),
        unfold_test: unfold_test.map(Value::Object),
        milling_evidence: milling_evidence.map(Value::Object),
        manufacturing_plan: manufacturing_plan.map(Value::Object),
        sheet_metal_analysis: sheet_metal_analysis.map(Value::Object),
        debug_log: debug.to_list().into_iter().map(Value::Object).collect(),
        engine_version: ENGINE_VERSION.to_string(),
        status,
        backend_name,
        backend_version,
        algorithm_fingerprint: ALGORITHM_FINGERPRINT.clone(),
        runtime_seconds: None,
        error_code: error_code.map(str::to_string),
        error_message: error_message.map(str::to_string),
        feature_register: feature_register.map(Value::Object),
        pmi: None,
        tolerances: None,
        flat_cut_fallback: None,
        through_profile: None,
        mfg_model: None,
        feature_patterns: None,
        five_axis_evidence: None,
    };
    res.__post_init__();
    res
}

#[cfg(test)]
mod thin_plate_partial_spin_tests {
    use super::*;
    use crate::models::{FaceFeature, StepGeometry};

    #[test]
    fn pt010855_thin_flat_plate_rejected_from_partial_spin_while_turned_body_passes() {
        let make_plane = |index: i64, area: f64, normal: (f64, f64, f64)| FaceFeature {
            index,
            surface_type: "plane".to_string(),
            area,
            center: (0.0, 0.0, 0.0),
            orientation: 0,
            normal: Some(normal),
            oriented_normal: Some(normal),
            axis_origin: None,
            axis_direction: None,
            radius: None,
            angular_span: None,
            body_id: 0,
            concave: None,
            extrusion_direction: None,
        };

        // Synthetic PT-010855 (front_plate): 202 x 171 x 10 mm flat plate with planar side walls.
        let mut plate = StepGeometry::new(std::path::PathBuf::from("plate.step"), "plate.step".to_string());
        plate.bounds_min = Some((-101.0, -85.5, 0.0));
        plate.bounds_max = Some((101.0, 85.5, 10.0));
        for (idx, pt) in [
            (-101.0, -85.5, 0.0),
            (101.0, -85.5, 0.0),
            (101.0, 85.5, 0.0),
            (-101.0, 85.5, 0.0),
            (-101.0, -85.5, 10.0),
            (101.0, -85.5, 10.0),
            (101.0, 85.5, 10.0),
            (-101.0, 85.5, 10.0),
        ]
        .into_iter()
        .enumerate()
        {
            plate.vertex_points.insert(idx as i64, pt);
        }
        plate.face_features = vec![
            make_plane(1, 202.0 * 171.0, (0.0, 0.0, 1.0)),
            make_plane(2, 202.0 * 171.0, (0.0, 0.0, -1.0)),
            make_plane(3, 202.0 * 10.0, (0.0, 1.0, 0.0)),
            make_plane(4, 171.0 * 10.0, (1.0, 0.0, 0.0)),
        ];
        let mut plate_spin = JsonMap::new();
        plate_spin.insert(
            "best_axis".to_string(),
            serde_json::json!({"direction": [0.0, 0.0, 1.0], "origin": [0.0, 0.0, 5.0]}),
        );
        assert!(
            _is_thin_flat_plate_for_partial_spin(&plate, &plate_spin),
            "202 x 171 x 10 mm flat plate must NOT route to turn_mill via partial_rotational_volume_overlap"
        );

        // Genuine stepped turned body (Ø34 x 45 mm with full 360° OD) must NOT be rejected.
        let mut turned = StepGeometry::new(std::path::PathBuf::from("turned.step"), "turned.step".to_string());
        turned.bounds_min = Some((-17.0, -17.0, 0.0));
        turned.bounds_max = Some((17.0, 17.0, 45.0));
        for (idx, pt) in [
            (-17.0, 0.0, 0.0),
            (17.0, 0.0, 0.0),
            (0.0, 17.0, 45.0),
            (0.0, -17.0, 45.0),
        ]
        .into_iter()
        .enumerate()
        {
            turned.vertex_points.insert(idx as i64, pt);
        }
        turned.face_features = vec![FaceFeature {
            index: 1,
            surface_type: "cylinder".to_string(),
            area: std::f64::consts::PI * 34.0 * 45.0,
            center: (17.0, 0.0, 22.5),
            orientation: 0,
            normal: None,
            oriented_normal: None,
            axis_origin: Some((0.0, 0.0, 0.0)),
            axis_direction: Some((0.0, 0.0, 1.0)),
            radius: Some(17.0),
            angular_span: Some(2.0 * std::f64::consts::PI),
            body_id: 0,
            concave: Some(false),
            extrusion_direction: None,
        }];
        let mut turned_spin = JsonMap::new();
        turned_spin.insert(
            "best_axis".to_string(),
            serde_json::json!({"direction": [0.0, 0.0, 1.0], "origin": [0.0, 0.0, 22.5]}),
        );
        assert!(
            !_is_thin_flat_plate_for_partial_spin(&turned, &turned_spin),
            "genuine Ø34 x 45 mm turned body must remain eligible for turn_mill"
        );
    }
}

#[cfg(test)]
mod turned_exterior_turn_mill_tests {
    use super::*;
    use crate::models::{FaceFeature, StepGeometry, TestResult};
    use crate::process_routes::{
        build_process_routes, CNC_MILLING, CNC_TURNING, TURNED_EXTERIOR_TURN_MILL,
    };

    fn make_plane(
        index: i64,
        area: f64,
        center: (f64, f64, f64),
        normal: (f64, f64, f64),
    ) -> FaceFeature {
        FaceFeature {
            index,
            surface_type: "plane".to_string(),
            area,
            center,
            orientation: 0,
            normal: Some(normal),
            oriented_normal: Some(normal),
            axis_origin: None,
            axis_direction: None,
            radius: None,
            angular_span: None,
            body_id: 0,
            concave: None,
            extrusion_direction: None,
        }
    }

    fn make_cyl(
        index: i64,
        radius: f64,
        z_lo: f64,
        z_hi: f64,
        angular_span: f64,
        axis_origin: (f64, f64, f64),
        concave: bool,
    ) -> FaceFeature {
        let z_mid = 0.5 * (z_lo + z_hi);
        let height = (z_hi - z_lo).max(0.0);
        FaceFeature {
            index,
            surface_type: "cylinder".to_string(),
            area: radius * angular_span * height,
            center: (axis_origin.0 + radius, axis_origin.1, z_mid),
            orientation: if concave { 1 } else { 0 },
            normal: None,
            oriented_normal: None,
            axis_origin: Some(axis_origin),
            axis_direction: Some((0.0, 0.0, 1.0)),
            radius: Some(radius),
            angular_span: Some(angular_span),
            body_id: 0,
            concave: Some(concave),
            extrusion_direction: None,
        }
    }

    fn add_circle_vertices(geom: &mut StepGeometry, radius: f64, z: f64, count: usize) {
        let base = geom.vertex_points.len() as i64;
        for i in 0..count {
            let theta = (i as f64) * std::f64::consts::TAU / (count as f64);
            geom.vertex_points
                .insert(base + i as i64, (radius * theta.cos(), radius * theta.sin(), z));
        }
    }

    fn make_spin_details(score: f64) -> JsonMap<String, Value> {
        let mut spin = JsonMap::new();
        spin.insert("best_match".to_string(), Value::from(score));
        spin.insert(
            "best_axis".to_string(),
            serde_json::json!({
                "label": "cylinder face 1",
                "origin": [0.0, 0.0, 0.0],
                "direction": [0.0, 0.0, 1.0],
                "score": score,
            }),
        );
        spin.insert(
            "measurement_status".to_string(),
            Value::String("measured".to_string()),
        );
        spin.insert("spin_timeout".to_string(), Value::Bool(false));
        spin.insert("non_axisymmetric_features".to_string(), serde_json::json!([]));
        spin
    }

    fn classify_as_milling_with_spin(
        geom: &StepGeometry,
        spin_score: f64,
    ) -> (ClassificationResult, JsonMap<String, Value>) {
        crate::solidcore_tests::register_stub_lathe_cam_bridge();
        let spin_runner = |_g: &StepGeometry, _d: Option<&mut DebugLog>| TestResult {
            passed: false,
            confidence: spin_score,
            details: make_spin_details(spin_score),
        };
        let unfold_runner = |_g: &StepGeometry, _d: Option<&mut DebugLog>| TestResult {
            passed: false,
            confidence: 0.0,
            details: JsonMap::new(),
        };
        let milling_runner = |_g: &StepGeometry, _d: Option<&mut DebugLog>| {
            let mut details = JsonMap::new();
            details.insert(
                "evidence".to_string(),
                Value::String("positive_internal_cut_evidence".to_string()),
            );
            TestResult {
                passed: true,
                confidence: 0.85,
                details,
            }
        };
        let res = classify_geometry(
            geom,
            None,
            Some(&spin_runner),
            Some(&unfold_runner),
            Some(&milling_runner),
            true,
        );
        let routes = build_process_routes(&res.to_dict(), None);
        (res, routes)
    }

    fn route_process_chains(routes_block: &JsonMap<String, Value>) -> Vec<Vec<String>> {
        routes_block["routes"]
            .as_array()
            .unwrap()
            .iter()
            .map(|r| {
                r["steps"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .map(|s| s["process"].as_str().unwrap().to_string())
                    .collect()
            })
            .collect()
    }

    /// Synthetic PT-011908 (`battery_block`): Ø48 × 47.5 mm cylindrical housing with coaxial
    /// bottom boss, 360° external radial groove (3.8 mm wide) near top rim, and a large deep +X
    /// side battery cavity.
    fn pt011908_battery_block_geometry() -> StepGeometry {
        let mut geom = StepGeometry::new(
            std::path::PathBuf::from("battery_block.step"),
            "battery_block.step".to_string(),
        );
        geom.body_count = 1;
        geom.bounds_min = Some((-24.0, -24.0, 0.0));
        geom.bounds_max = Some((24.0, 24.0, 47.5));
        geom.center_of_mass = Some((-2.0, 0.0, 23.75));
        add_circle_vertices(&mut geom, 16.0, 0.0, 8);
        add_circle_vertices(&mut geom, 24.0, 8.0, 12);
        add_circle_vertices(&mut geom, 21.0, 39.7, 8);
        add_circle_vertices(&mut geom, 24.0, 43.5, 12);
        add_circle_vertices(&mut geom, 24.0, 47.5, 12);
        geom.face_features = vec![
            // Coaxial bottom boss (Ø32, z = 0..8 mm)
            make_cyl(0, 16.0, 0.0, 8.0, std::f64::consts::TAU, (0.0, 0.0, 0.0), false),
            // Main Ø48 exterior cylinder cut on +X by the deep battery cavity (z = 8..39.7 mm)
            make_cyl(
                1,
                24.0,
                8.0,
                39.7,
                1.35 * std::f64::consts::PI,
                (0.0, 0.0, 0.0),
                false,
            ),
            // 360° external radial groove floor (Ø42, width 3.8 mm, split into two 180° halves)
            make_cyl(2, 21.0, 39.7, 43.5, std::f64::consts::PI, (0.0, 0.0, 0.0), false),
            make_cyl(3, 21.0, 39.7, 43.5, std::f64::consts::PI, (0.0, 0.0, 0.0), false),
            // Top rim above groove (Ø48, z = 43.5..47.5 mm)
            make_cyl(4, 24.0, 43.5, 47.5, std::f64::consts::TAU, (0.0, 0.0, 0.0), false),
            // End caps & groove shoulders
            make_plane(5, std::f64::consts::PI * 16.0 * 16.0, (0.0, 0.0, 0.0), (0.0, 0.0, -1.0)),
            make_plane(6, std::f64::consts::PI * 24.0 * 24.0, (0.0, 0.0, 47.5), (0.0, 0.0, 1.0)),
            // Planar walls of the deep +X side battery cavity
            make_plane(7, 22.0 * 30.0, (4.0, 0.0, 24.0), (1.0, 0.0, 0.0)),
            make_plane(8, 18.0 * 30.0, (12.0, 11.0, 24.0), (0.0, -1.0, 0.0)),
            make_plane(9, 18.0 * 30.0, (12.0, -11.0, 24.0), (0.0, 1.0, 0.0)),
        ];
        geom
    }

    #[test]
    fn pt011908_cylindrical_housing_with_side_cavity_emits_milling_and_turn_mill_routes() {
        let geom = pt011908_battery_block_geometry();
        for spin_score in [0.65, 0.72, 0.85] {
            let (res, routes) = classify_as_milling_with_spin(&geom, spin_score);
            assert_eq!(res.status, ClassificationStatus::CLASSIFIED);
            assert_eq!(
                res.family,
                Some(ProcessFamily::MILLING),
                "primary 0.90 threshold must remain unchanged at spin_match={spin_score}"
            );
            let spin_obj = res.spin_test.as_ref().unwrap().as_object().unwrap();
            let ev = spin_obj
                .get("turned_exterior_evidence")
                .and_then(Value::as_object)
                .expect("turned_exterior_evidence should be recorded for PT-011908");
            assert_eq!(ev.get("eligible"), Some(&Value::Bool(true)));
            assert_eq!(ev.get("has_external_radial_groove"), Some(&Value::Bool(true)));
            assert_eq!(ev.get("has_coaxial_external_steps"), Some(&Value::Bool(true)));

            let chains = route_process_chains(&routes);
            assert_eq!(
                chains,
                vec![
                    vec![CNC_MILLING.to_string()],
                    vec![CNC_TURNING.to_string(), CNC_MILLING.to_string()],
                ],
                "expected milling + secondary turn_mill at spin_match={spin_score}"
            );
            assert_eq!(
                routes["routes"][1]["evidence"],
                Value::String(TURNED_EXTERIOR_TURN_MILL.to_string())
            );
        }
    }

    #[test]
    fn cylindrical_housing_with_coaxial_steps_only_emits_secondary_turn_mill() {
        let mut geom = StepGeometry::new(
            std::path::PathBuf::from("stepped_housing.step"),
            "stepped_housing.step".to_string(),
        );
        geom.body_count = 1;
        geom.bounds_min = Some((-24.0, -24.0, 0.0));
        geom.bounds_max = Some((24.0, 24.0, 47.5));
        add_circle_vertices(&mut geom, 16.0, 0.0, 8);
        add_circle_vertices(&mut geom, 24.0, 8.0, 12);
        add_circle_vertices(&mut geom, 24.0, 47.5, 12);
        geom.face_features = vec![
            make_cyl(0, 16.0, 0.0, 8.0, std::f64::consts::TAU, (0.0, 0.0, 0.0), false),
            make_cyl(
                1,
                24.0,
                8.0,
                47.5,
                1.4 * std::f64::consts::PI,
                (0.0, 0.0, 0.0),
                false,
            ),
            make_plane(2, std::f64::consts::PI * 16.0 * 16.0, (0.0, 0.0, 0.0), (0.0, 0.0, -1.0)),
            make_plane(3, std::f64::consts::PI * 24.0 * 24.0, (0.0, 0.0, 47.5), (0.0, 0.0, 1.0)),
            make_plane(4, 22.0 * 35.0, (6.0, 0.0, 28.0), (1.0, 0.0, 0.0)),
        ];

        let (res, routes) = classify_as_milling_with_spin(&geom, 0.70);
        assert_eq!(res.family, Some(ProcessFamily::MILLING));
        let ev = res.spin_test.as_ref().unwrap()["turned_exterior_evidence"]
            .as_object()
            .unwrap();
        assert_eq!(ev.get("has_external_radial_groove"), Some(&Value::Bool(false)));
        assert_eq!(ev.get("has_coaxial_external_steps"), Some(&Value::Bool(true)));
        assert_eq!(
            route_process_chains(&routes),
            vec![
                vec![CNC_MILLING.to_string()],
                vec![CNC_TURNING.to_string(), CNC_MILLING.to_string()],
            ]
        );
    }

    #[test]
    fn flat_plates_pt010855_and_pt010898_never_emit_turn_mill() {
        // 1. PT-010855 shape: 202 x 171 x 10 mm flat rectangular plate with planar side walls.
        let mut pt010855 = StepGeometry::new(
            std::path::PathBuf::from("pt010855.step"),
            "pt010855.step".to_string(),
        );
        pt010855.body_count = 1;
        pt010855.bounds_min = Some((-101.0, -85.5, 0.0));
        pt010855.bounds_max = Some((101.0, 85.5, 10.0));
        for (idx, pt) in [
            (-101.0, -85.5, 0.0),
            (101.0, -85.5, 0.0),
            (101.0, 85.5, 0.0),
            (-101.0, 85.5, 0.0),
            (-101.0, -85.5, 10.0),
            (101.0, -85.5, 10.0),
            (101.0, 85.5, 10.0),
            (-101.0, 85.5, 10.0),
        ]
        .into_iter()
        .enumerate()
        {
            pt010855.vertex_points.insert(idx as i64, pt);
        }
        pt010855.face_features = vec![
            make_plane(0, 202.0 * 171.0, (0.0, 0.0, 10.0), (0.0, 0.0, 1.0)),
            make_plane(1, 202.0 * 171.0, (0.0, 0.0, 0.0), (0.0, 0.0, -1.0)),
            make_plane(2, 202.0 * 10.0, (0.0, 85.5, 5.0), (0.0, 1.0, 0.0)),
            make_plane(3, 171.0 * 10.0, (101.0, 0.0, 5.0), (1.0, 0.0, 0.0)),
        ];
        let (res_855, routes_855) = classify_as_milling_with_spin(&pt010855, 0.78);
        assert_eq!(res_855.family, Some(ProcessFamily::MILLING));
        assert!(
            res_855.spin_test.as_ref().unwrap().get("turned_exterior_evidence").is_none(),
            "PT-010855 flat plate must not get turned_exterior_evidence"
        );
        assert_eq!(
            route_process_chains(&routes_855),
            vec![vec![CNC_MILLING.to_string()]]
        );

        // 2. PT-010898 shape: Ø219 x 10 mm flat circular cover plate with off-axis bolt holes.
        let mut pt010898 = StepGeometry::new(
            std::path::PathBuf::from("pt010898.step"),
            "pt010898.step".to_string(),
        );
        pt010898.body_count = 1;
        pt010898.bounds_min = Some((-109.5, -109.5, 0.0));
        pt010898.bounds_max = Some((109.5, 109.5, 10.0));
        add_circle_vertices(&mut pt010898, 109.5, 0.0, 16);
        add_circle_vertices(&mut pt010898, 109.5, 10.0, 16);
        pt010898.face_features = vec![
            make_cyl(0, 109.5, 0.0, 10.0, std::f64::consts::TAU, (0.0, 0.0, 0.0), false),
            make_cyl(1, 5.0, 0.0, 10.0, std::f64::consts::TAU, (80.0, 0.0, 0.0), true),
            make_plane(
                2,
                std::f64::consts::PI * 109.5 * 109.5,
                (0.0, 0.0, 10.0),
                (0.0, 0.0, 1.0),
            ),
            make_plane(
                3,
                std::f64::consts::PI * 109.5 * 109.5,
                (0.0, 0.0, 0.0),
                (0.0, 0.0, -1.0),
            ),
        ];
        let (res_898, routes_898) = classify_as_milling_with_spin(&pt010898, 0.85);
        assert_eq!(res_898.family, Some(ProcessFamily::MILLING));
        assert!(
            res_898.spin_test.as_ref().unwrap().get("turned_exterior_evidence").is_none(),
            "PT-010898 circular cover plate must not get turned_exterior_evidence"
        );
        assert_eq!(
            route_process_chains(&routes_898),
            vec![vec![CNC_MILLING.to_string()]]
        );
    }

    #[test]
    fn rectangular_milled_blocks_with_bores_or_bosses_never_emit_turn_mill() {
        // 1. Rectangular 80 x 50 x 40 mm block with stepped coaxial internal bores.
        let mut bored_block = StepGeometry::new(
            std::path::PathBuf::from("bored_block.step"),
            "bored_block.step".to_string(),
        );
        bored_block.body_count = 1;
        bored_block.bounds_min = Some((-40.0, -25.0, 0.0));
        bored_block.bounds_max = Some((40.0, 25.0, 40.0));
        for (idx, pt) in [
            (-40.0, -25.0, 0.0),
            (40.0, -25.0, 0.0),
            (40.0, 25.0, 0.0),
            (-40.0, 25.0, 0.0),
            (-40.0, -25.0, 40.0),
            (40.0, -25.0, 40.0),
            (40.0, 25.0, 40.0),
            (-40.0, 25.0, 40.0),
        ]
        .into_iter()
        .enumerate()
        {
            bored_block.vertex_points.insert(idx as i64, pt);
        }
        bored_block.face_features = vec![
            // Internal stepped bores (concave = true) must never count as turned exterior
            make_cyl(0, 15.0, 0.0, 25.0, std::f64::consts::TAU, (0.0, 0.0, 0.0), true),
            make_cyl(1, 20.0, 25.0, 40.0, std::f64::consts::TAU, (0.0, 0.0, 0.0), true),
            make_plane(2, 80.0 * 50.0, (0.0, 0.0, 40.0), (0.0, 0.0, 1.0)),
            make_plane(3, 80.0 * 50.0, (0.0, 0.0, 0.0), (0.0, 0.0, -1.0)),
            make_plane(4, 80.0 * 40.0, (0.0, 25.0, 20.0), (0.0, 1.0, 0.0)),
            make_plane(5, 50.0 * 40.0, (40.0, 0.0, 20.0), (1.0, 0.0, 0.0)),
        ];
        let (res_bored, routes_bored) = classify_as_milling_with_spin(&bored_block, 0.75);
        assert_eq!(res_bored.family, Some(ProcessFamily::MILLING));
        assert!(res_bored
            .spin_test
            .as_ref()
            .unwrap()
            .get("turned_exterior_evidence")
            .is_none());
        assert_eq!(
            route_process_chains(&routes_bored),
            vec![vec![CNC_MILLING.to_string()]]
        );

        // 2. Square 60 x 60 x 50 mm milled block with flush Ø60 + Ø40 coaxial bosses on top:
        //    corners protrude to radius 30*sqrt(2) ≈ 42.43 mm > max_od_radius = 30.0 mm.
        let mut bossed_block = StepGeometry::new(
            std::path::PathBuf::from("bossed_block.step"),
            "bossed_block.step".to_string(),
        );
        bossed_block.body_count = 1;
        bossed_block.bounds_min = Some((-30.0, -30.0, 0.0));
        bossed_block.bounds_max = Some((30.0, 30.0, 50.0));
        for (idx, pt) in [
            (-30.0, -30.0, 0.0),
            (30.0, -30.0, 0.0),
            (30.0, 30.0, 0.0),
            (-30.0, 30.0, 0.0),
            (-30.0, -30.0, 20.0),
            (30.0, -30.0, 20.0),
            (30.0, 30.0, 20.0),
            (-30.0, 30.0, 20.0),
        ]
        .into_iter()
        .enumerate()
        {
            bossed_block.vertex_points.insert(idx as i64, pt);
        }
        bossed_block.face_features = vec![
            make_cyl(0, 30.0, 20.0, 38.0, std::f64::consts::TAU, (0.0, 0.0, 0.0), false),
            make_cyl(1, 20.0, 38.0, 50.0, std::f64::consts::TAU, (0.0, 0.0, 0.0), false),
            make_plane(2, 60.0 * 60.0, (0.0, 0.0, 0.0), (0.0, 0.0, -1.0)),
            make_plane(3, std::f64::consts::PI * 20.0 * 20.0, (0.0, 0.0, 50.0), (0.0, 0.0, 1.0)),
            make_plane(4, 60.0 * 20.0, (0.0, 30.0, 10.0), (0.0, 1.0, 0.0)),
            make_plane(5, 60.0 * 20.0, (30.0, 0.0, 10.0), (1.0, 0.0, 0.0)),
        ];
        let (res_bossed, routes_bossed) = classify_as_milling_with_spin(&bossed_block, 0.74);
        assert_eq!(res_bossed.family, Some(ProcessFamily::MILLING));
        assert!(res_bossed
            .spin_test
            .as_ref()
            .unwrap()
            .get("turned_exterior_evidence")
            .is_none());
        assert_eq!(
            route_process_chains(&routes_bossed),
            vec![vec![CNC_MILLING.to_string()]]
        );
    }

    #[test]
    fn low_spin_match_below_threshold_never_emits_turn_mill() {
        let geom = pt011908_battery_block_geometry();
        let (res, routes) = classify_as_milling_with_spin(&geom, 0.50);
        assert_eq!(res.family, Some(ProcessFamily::MILLING));
        assert!(res
            .spin_test
            .as_ref()
            .unwrap()
            .get("turned_exterior_evidence")
            .is_none());
        assert_eq!(
            route_process_chains(&routes),
            vec![vec![CNC_MILLING.to_string()]]
        );
    }
}
