//! Full phased lathe pipeline: profile -> plan -> toolpath IR -> verify -> optional teaching NC.
//! Ported 1:1 from `lathe_cam/pipeline.py`.

use std::collections::BTreeSet;
use std::path::Path;

use d2cnc_classifier::models::StepGeometry;
use sc_py::{py_json_dumps, py_sha256_hex, IndexMap, JsonMap, ScError, ScResult, Value};

use crate::blocked_profile::blocked_profile_result;
use crate::capabilities::{assess_capabilities, capability_matrix};
use crate::drawing::drawing_payload;
use crate::features::{detect_machining_features, feature_coverage_report};
use crate::feeds::resolve_material;
use crate::general_pipeline::run_common_pipeline;
use crate::handoff::{assess_handoff, axis_evidence, input_identity, workflow_family};
use crate::intermediate::{prepare_intermediate, thread_tool_compatibility};
use crate::machine::load_machine;
use crate::manufacturing_job::attach_manufacturing_job;
use crate::models::{FeasibilityStatus, OutputClass};
use crate::offsets::{resolve_offsets, verify_machine_placement};
use crate::planning::build_process_plan;
use crate::post::post_tl460_gcode;
use crate::preparation::execute_preparation;
use crate::profile::extract_turning_profile;
use crate::result_presentation::build_result_presentation;
use crate::status_scopes::scoped_status;
use crate::thread_configuration::{
    digest as thread_config_digest, resolve_configuration, validate_review,
};
use crate::thread_execution::execute as execute_threads;
use crate::thread_extraction::extract_thread_configuration;
use crate::thread_stages::{stage, verify_original_step_target, StepTargetGeometry};
use crate::toolpath::plan_passes_and_toolpath;
use crate::verification_timeout::enrich_timeout_error;
use crate::verify::verify_toolpath;

#[derive(Debug, Clone)]
pub struct LathePipelineOptions {
    pub spin_test: Option<JsonMap<String, Value>>,
    pub family: String,
    pub material_type: Option<String>,
    pub machine_id: String,
    pub thread_specs: Option<Vec<JsonMap<String, Value>>>,
    pub program_name: String,
    pub emit_gcode: bool,
    pub material_was_omitted: bool,
    pub offset_candidates: Option<JsonMap<String, Value>>,
    pub stock_definition: Option<JsonMap<String, Value>>,
    pub setup_definition: Option<JsonMap<String, Value>>,
    pub tooling_state: Option<JsonMap<String, Value>>,
    pub human_confirmed_family: Option<String>,
    pub axis_confirmation: Option<JsonMap<String, Value>>,
    pub human_review_revision: Option<String>,
    pub thread_configuration: Option<Value>,
}

impl Default for LathePipelineOptions {
    fn default() -> Self {
        Self {
            spin_test: None,
            family: "turning".to_string(),
            material_type: Some("mild_steel".to_string()),
            machine_id: crate::machine::default_machine_id(),
            thread_specs: None,
            program_name: "O1001".to_string(),
            emit_gcode: true,
            material_was_omitted: false,
            offset_candidates: None,
            stock_definition: None,
            setup_definition: None,
            tooling_state: None,
            human_confirmed_family: None,
            axis_confirmation: None,
            human_review_revision: None,
            thread_configuration: None,
        }
    }
}

impl LathePipelineOptions {
    pub fn from_json_map(map: &JsonMap<String, Value>) -> ScResult<Self> {
        let mut opts = Self::default();
        if let Some(v) = map.get("spin_test").and_then(Value::as_object) {
            opts.spin_test = Some(v.clone());
        }
        if let Some(v) = map.get("family").and_then(Value::as_str) {
            opts.family = v.to_string();
        }
        if let Some(v) = map.get("material_type") {
            opts.material_type = v.as_str().map(String::from);
        }
        if let Some(v) = map.get("machine_id").and_then(Value::as_str) {
            opts.machine_id = v.to_string();
        }
        if let Some(arr) = map.get("thread_specs").and_then(Value::as_array) {
            opts.thread_specs = Some(arr.iter().filter_map(|v| v.as_object().cloned()).collect());
        }
        if let Some(v) = map.get("program_name").and_then(Value::as_str) {
            opts.program_name = v.to_string();
        }
        if let Some(v) = map.get("emit_gcode").and_then(Value::as_bool) {
            opts.emit_gcode = v;
        }
        if let Some(v) = map.get("material_was_omitted").and_then(Value::as_bool) {
            opts.material_was_omitted = v;
        }
        if let Some(v) = map.get("offset_candidates").and_then(Value::as_object) {
            opts.offset_candidates = Some(v.clone());
        }
        if let Some(v) = map.get("stock_definition").and_then(Value::as_object) {
            opts.stock_definition = Some(v.clone());
        }
        if let Some(v) = map.get("setup_definition").and_then(Value::as_object) {
            opts.setup_definition = Some(v.clone());
        }
        if let Some(v) = map.get("tooling_state").and_then(Value::as_object) {
            opts.tooling_state = Some(v.clone());
        }
        if let Some(v) = map.get("human_confirmed_family").and_then(Value::as_str) {
            opts.human_confirmed_family = Some(v.to_string());
        }
        if let Some(v) = map.get("axis_confirmation").and_then(Value::as_object) {
            opts.axis_confirmation = Some(v.clone());
        }
        if let Some(v) = map.get("human_review_revision").and_then(Value::as_str) {
            opts.human_review_revision = Some(v.to_string());
        }
        if let Some(v) = map.get("thread_configuration").filter(|v| !v.is_null()) {
            opts.thread_configuration = Some(v.clone());
        }
        Ok(opts)
    }
}

fn val_is_truthy(v: Option<&Value>) -> bool {
    match v {
        None | Some(Value::Null) => false,
        Some(Value::Bool(b)) => *b,
        Some(Value::Number(n)) => n.as_f64().is_some_and(|f| f != 0.0),
        Some(Value::String(s)) => !s.is_empty(),
        Some(Value::Array(a)) => !a.is_empty(),
        Some(Value::Object(m)) => !m.is_empty(),
    }
}

fn opt_str_nonempty(v: Option<&Value>) -> Option<String> {
    match v {
        Some(Value::String(s)) if !s.is_empty() => Some(s.clone()),
        _ => None,
    }
}

fn capitalize_first(s: &str) -> String {
    let mut chars = s.chars();
    match chars.next() {
        None => String::new(),
        Some(first) => first.to_uppercase().collect::<String>() + chars.as_str(),
    }
}

fn with_progress<R>(
    progress: &mut Option<&mut dyn FnMut(&str)>,
    f: impl FnOnce(Option<&mut dyn FnMut(&str)>) -> R,
) -> R {
    if let Some(cb) = progress.as_deref_mut() {
        let mut fwd = |msg: &str| cb(msg);
        f(Some(&mut fwd))
    } else {
        f(None)
    }
}

fn report_msg(progress: &mut Option<&mut dyn FnMut(&str)>, msg: &str) {
    if let Some(cb) = progress.as_deref_mut() {
        cb(msg);
    }
}

// py: lathe_cam/pipeline.py::_geometry_provenance @ d1c668921db7
pub fn _geometry_provenance(geometry: &StepGeometry) -> JsonMap<String, Value> {
    let sha = geometry.source_sha256.clone();
    let status = if sha.as_deref().is_some_and(|s| !s.is_empty()) {
        "input_geometry_hashed"
    } else {
        "provenance_unavailable"
    };
    let mut out = JsonMap::new();
    out.insert(
        "input_path".to_string(),
        Value::String(geometry.path.to_string_lossy().to_string()),
    );
    out.insert(
        "input_sha256".to_string(),
        sha.map(Value::String).unwrap_or(Value::Null),
    );
    out.insert("status".to_string(), Value::String(status.to_string()));
    out.insert(
        "note".to_string(),
        Value::String(
            "SHA-256 recorded when STEP was imported; runtime profile is bound separately."
                .to_string(),
        ),
    );
    out
}

// py: lathe_cam/pipeline.py::_dependency_hashes @ c4aab3d7fd1e
#[allow(clippy::too_many_arguments)]
pub fn _dependency_hashes(
    geometry_sha: Option<&str>,
    material_type: Option<&str>,
    machine_id: &str,
    stock_definition: Option<&JsonMap<String, Value>>,
    setup_definition: Option<&JsonMap<String, Value>>,
    tooling_state: Option<&JsonMap<String, Value>>,
    offset_candidates: Option<&JsonMap<String, Value>>,
) -> JsonMap<String, Value> {
    let digest = |payload: &Value| -> String {
        let raw = py_json_dumps(payload, true, None, false);
        py_sha256_hex(raw.as_bytes())
    };
    let mat_val = material_type
        .map(|s| Value::String(s.to_string()))
        .unwrap_or(Value::Null);
    let mach_val = Value::String(machine_id.to_string());
    let stock_val = Value::Object(stock_definition.cloned().unwrap_or_default());
    let setup_val = Value::Object(setup_definition.cloned().unwrap_or_default());
    let tool_val = Value::Object(tooling_state.cloned().unwrap_or_default());
    let off_val = Value::Object(offset_candidates.cloned().unwrap_or_default());

    let mut inputs = JsonMap::new();
    inputs.insert(
        "geometry".to_string(),
        geometry_sha
            .map(|s| Value::String(s.to_string()))
            .unwrap_or(Value::Null),
    );
    inputs.insert("material".to_string(), mat_val.clone());
    inputs.insert("machine".to_string(), mach_val.clone());
    inputs.insert("stock".to_string(), stock_val.clone());
    inputs.insert("setup".to_string(), setup_val.clone());
    inputs.insert("tooling".to_string(), tool_val.clone());
    inputs.insert("offsets".to_string(), off_val.clone());

    let mut out = JsonMap::new();
    out.insert(
        "geometry_sha256".to_string(),
        Value::String(geometry_sha.unwrap_or("").to_string()),
    );
    out.insert(
        "material_sha256".to_string(),
        Value::String(digest(&mat_val)),
    );
    out.insert(
        "machine_sha256".to_string(),
        Value::String(digest(&mach_val)),
    );
    out.insert(
        "stock_sha256".to_string(),
        Value::String(digest(&stock_val)),
    );
    out.insert(
        "setup_sha256".to_string(),
        Value::String(digest(&setup_val)),
    );
    out.insert(
        "tooling_sha256".to_string(),
        Value::String(digest(&tool_val)),
    );
    out.insert(
        "offsets_sha256".to_string(),
        Value::String(digest(&off_val)),
    );
    out.insert(
        "inputs_sha256".to_string(),
        Value::String(digest(&Value::Object(inputs))),
    );
    out
}

// py: lathe_cam/pipeline.py::run_lathe_pipeline @ 5b1c631d05b4
pub fn run_lathe_pipeline(
    geometry: &StepGeometry,
    opts: &LathePipelineOptions,
    mut progress: Option<&mut dyn FnMut(&str)>,
) -> ScResult<JsonMap<String, Value>> {
    if let Some(common_job) = opts
        .setup_definition
        .as_ref()
        .and_then(|s| s.get("common_job"))
        .filter(|v| !v.is_null())
        .and_then(Value::as_object)
    {
        return with_progress(&mut progress, |p| {
            run_common_pipeline(geometry, common_job, opts.emit_gcode, p, false, None)
        });
    }

    report_msg(&mut progress, "Resolving family and turning axis");
    let machine = load_machine(&opts.machine_id)?;
    let max_rpm = machine
        .get("envelope")
        .and_then(Value::as_object)
        .and_then(|e| e.get("max_spindle_rpm"))
        .filter(|v| val_is_truthy(Some(v)))
        .and_then(Value::as_f64)
        .unwrap_or(3500.0);

    let (material_type, material_was_omitted) = match opts.material_type.as_deref() {
        None => ("mild_steel".to_string(), true),
        Some(m) => (m.to_string(), opts.material_was_omitted),
    };

    let automatic_family = opts.family.as_str();
    let family = workflow_family(
        Some(automatic_family),
        opts.human_confirmed_family.as_deref(),
    )
    .unwrap_or_else(|| automatic_family.to_string());
    let mut axis = axis_evidence(
        geometry,
        opts.spin_test.as_ref(),
        opts.axis_confirmation.as_ref(),
    )?;

    let mut profile_spin = opts.spin_test.clone().unwrap_or_default();
    if opts
        .axis_confirmation
        .as_ref()
        .is_some_and(|m| !m.is_empty())
    {
        if let Some(sel) = axis.get("selected").cloned() {
            profile_spin.insert("best_axis".to_string(), sel);
        }
        profile_spin.insert(
            "non_axisymmetric_features".to_string(),
            Value::Array(Vec::new()),
        );
    }

    let profile = with_progress(&mut progress, |p| {
        extract_turning_profile(geometry, Some(&profile_spin), p)
    });
    if geometry.body_count == 1 {
        let mut eval = JsonMap::new();
        eval.insert(
            "origin".to_string(),
            Value::Array(vec![
                Value::from(profile.axis_origin.0),
                Value::from(profile.axis_origin.1),
                Value::from(profile.axis_origin.2),
            ]),
        );
        eval.insert(
            "direction".to_string(),
            Value::Array(vec![
                Value::from(profile.axis_direction.0),
                Value::from(profile.axis_direction.1),
                Value::from(profile.axis_direction.2),
            ]),
        );
        axis.insert("evaluated".to_string(), Value::Object(eval));
    } else {
        axis.insert("evaluated".to_string(), Value::Null);
    }

    let mut handoff = assess_handoff(
        &profile,
        geometry,
        &mut axis,
        Some(automatic_family),
        opts.human_confirmed_family.as_deref(),
    );

    let geom_sha_str = geometry.source_sha256.as_deref().unwrap_or("");
    validate_review(opts.thread_configuration.as_ref(), geom_sha_str)?;

    let mut thread_config: Option<JsonMap<String, Value>> = None;
    if !profile.thread_geometry.is_empty() {
        let extracted = with_progress(&mut progress, |p| {
            extract_thread_configuration(geometry, Some(&profile.thread_geometry), p)
        })?;
        let mut tc = resolve_configuration(&extracted, opts.thread_configuration.as_ref())?;
        let mut thread_faces: BTreeSet<i64> = BTreeSet::new();
        if let Some(regions) = tc.get("regions").and_then(Value::as_array) {
            for region in regions {
                if let Some(fids) = region
                    .as_object()
                    .and_then(|r| r.get("face_ids"))
                    .and_then(Value::as_array)
                {
                    for fid in fids {
                        if let Some(id) = fid.as_i64() {
                            thread_faces.insert(id);
                        }
                    }
                }
            }
        }
        let mut remaining_ops: Vec<Value> = handoff
            .get("remaining_operations")
            .and_then(Value::as_array)
            .cloned()
            .unwrap_or_default()
            .into_iter()
            .filter(|row| {
                let Some(obj) = row.as_object() else {
                    return true;
                };
                obj.get("reason").and_then(Value::as_str) != Some("unsupported_modeled_thread")
                    && obj
                        .get("face_id")
                        .and_then(Value::as_i64)
                        .is_none_or(|id| !thread_faces.contains(&id))
            })
            .collect();
        if let Some(regions) = tc.get("regions").and_then(Value::as_array) {
            for region in regions {
                if let Some(r) = region.as_object() {
                    let tgv = r
                        .get("teaching_geometry_values")
                        .and_then(Value::as_object)
                        .cloned()
                        .unwrap_or_default();
                    let side = tgv.get("side").and_then(Value::as_str).unwrap_or("");
                    let mut entry = JsonMap::new();
                    entry.insert(
                        "region_id".to_string(),
                        r.get("region_id").cloned().unwrap_or(Value::Null),
                    );
                    entry.insert(
                        "face_ids".to_string(),
                        r.get("face_ids").cloned().unwrap_or(Value::Null),
                    );
                    entry.insert(
                        "axis".to_string(),
                        tgv.get("axis").cloned().unwrap_or(Value::Null),
                    );
                    entry.insert(
                        "required_operation".to_string(),
                        Value::String(format!(
                            "{} thread machining (unsupported)",
                            capitalize_first(side)
                        )),
                    );
                    entry.insert(
                        "reason".to_string(),
                        Value::String("unsupported_modeled_thread".to_string()),
                    );
                    entry.insert("status".to_string(), Value::String("remaining".to_string()));
                    remaining_ops.push(Value::Object(entry));
                }
            }
        }
        handoff.insert(
            "remaining_operations".to_string(),
            Value::Array(remaining_ops),
        );

        report_msg(
            &mut progress,
            "Checking original STEP target identity and B-rep validity for teaching",
        );
        let target_check = verify_original_step_target(&StepTargetGeometry {
            shape: geometry.shape_ref(),
            body_count: geometry.body_count,
            volume: geometry.volume,
            source_sha256: geometry.source_sha256.as_deref(),
            path: &geometry.path,
        });
        let target_ok = val_is_truthy(target_check.get("ok"));
        tc.insert(
            "target_geometry_verification".to_string(),
            Value::Object(target_check.clone()),
        );
        let mut has_conflict = false;
        if let Some(regions) = tc.get_mut("regions").and_then(Value::as_array_mut) {
            for region_val in regions {
                if let Some(region) = region_val.as_object_mut() {
                    if let Some(ss) = region
                        .get_mut("stage_status")
                        .and_then(Value::as_object_mut)
                    {
                        ss.insert(
                            "original_step_target_geometry".to_string(),
                            Value::Object(target_check.clone()),
                        );
                        if !target_ok {
                            if let Some(check) = ss
                                .get_mut("teaching_geometry_configuration")
                                .and_then(Value::as_object_mut)
                            {
                                check.insert(
                                    "status".to_string(),
                                    Value::String("blocked".to_string()),
                                );
                                check.insert("ok".to_string(), Value::Bool(false));
                                if let (Some(dst), Some(src)) = (
                                    check.get_mut("issues").and_then(Value::as_array_mut),
                                    target_check.get("issues").and_then(Value::as_array),
                                ) {
                                    dst.extend(src.iter().cloned());
                                }
                            }
                            region.insert(
                                "geometry_configuration_ready".to_string(),
                                Value::Bool(false),
                            );
                        }
                    }
                    if val_is_truthy(region.get("conflicts"))
                        && region.get("target_decision").and_then(Value::as_str)
                            != Some("keep_step")
                    {
                        has_conflict = true;
                    }
                }
            }
        }
        let geom_ready = val_is_truthy(tc.get("geometry_configuration_ready")) && target_ok;
        tc.insert(
            "geometry_configuration_ready".to_string(),
            Value::Bool(geom_ready),
        );
        if has_conflict {
            let mut blk = JsonMap::new();
            blk.insert(
                "code".to_string(),
                Value::String("thread_target_design_conflict".to_string()),
            );
            blk.insert("severity".to_string(), Value::String("error".to_string()));
            blk.insert(
                "message".to_string(),
                Value::String(
                    "Thread edits conflict with original STEP evidence. Review each region and select the target design; revised targets require new geometry verification."
                        .to_string(),
                ),
            );
            if let Some(blks) = handoff.get_mut("blockers").and_then(Value::as_array_mut) {
                blks.push(Value::Object(blk));
            }
        }
        thread_config = Some(tc);
    } else if opts
        .thread_configuration
        .as_ref()
        .and_then(Value::as_object)
        .is_some_and(|m| val_is_truthy(m.get("regions")))
    {
        return Err(ScError::ValueError(
            "Saved thread regions were not recovered from this STEP; configuration cannot be applied."
                .to_string(),
        ));
    }

    let mut features = detect_machining_features(&profile);
    let drawing = drawing_payload(&profile);
    report_msg(
        &mut progress,
        "Calculating operations and lathe feasibility",
    );
    let mut process_plan = build_process_plan(
        &profile,
        &mut features,
        Some(&material_type),
        &opts.machine_id,
        &family,
        opts.thread_specs.as_deref(),
        true,
        material_was_omitted,
        opts.stock_definition.as_ref(),
        opts.setup_definition.as_ref(),
        opts.tooling_state.as_ref(),
    )?;
    process_plan.insert(
        "geometry_provenance".to_string(),
        Value::Object(_geometry_provenance(geometry)),
    );

    let sha_val = geometry
        .source_sha256
        .clone()
        .map(Value::String)
        .unwrap_or(Value::Null);
    let auto_val = Value::String(automatic_family.to_string());
    let human_val = opts
        .human_confirmed_family
        .clone()
        .map(Value::String)
        .unwrap_or(Value::Null);
    let spin_val = opts
        .spin_test
        .clone()
        .map(Value::Object)
        .unwrap_or(Value::Null);
    let axis_conf_val = opts
        .axis_confirmation
        .clone()
        .map(Value::Object)
        .unwrap_or(Value::Null);
    let rev_val = opts.human_review_revision.clone().map(Value::String);

    if profile.coverage_status != "complete_within_scope" && profile.segments.is_empty() {
        report_msg(
            &mut progress,
            "Finished-part profile blocked; checking independent preparation geometry",
        );
        let mut blocked = blocked_profile_result(
            profile.to_dict(),
            &mut handoff,
            &process_plan,
            &machine,
            &family,
        );
        blocked.insert(
            "geometry_provenance".to_string(),
            Value::Object(_geometry_provenance(geometry)),
        );
        let mut dep_hashes = _dependency_hashes(
            geometry.source_sha256.as_deref(),
            Some(&material_type),
            &opts.machine_id,
            opts.stock_definition.as_ref(),
            opts.setup_definition.as_ref(),
            opts.tooling_state.as_ref(),
            opts.offset_candidates.as_ref(),
        );
        let handoff_sha = input_identity(
            &sha_val,
            &auto_val,
            &human_val,
            &spin_val,
            &axis_conf_val,
            rev_val.as_ref(),
        );
        let prev_inputs_sha = dep_hashes
            .get("inputs_sha256")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        dep_hashes.insert(
            "handoff_sha256".to_string(),
            Value::String(handoff_sha.clone()),
        );
        dep_hashes.insert(
            "inputs_sha256".to_string(),
            Value::String(py_sha256_hex(
                format!("{prev_inputs_sha}{handoff_sha}").as_bytes(),
            )),
        );
        blocked.insert(
            "input_snapshot".to_string(),
            process_plan
                .get("input_snapshot")
                .cloned()
                .unwrap_or(Value::Null),
        );

        if let Some(mut tc) = thread_config {
            let face_allow = opts
                .setup_definition
                .as_ref()
                .and_then(|s| s.get("face_allowance_mm"))
                .and_then(Value::as_f64)
                .unwrap_or(1.0);
            let mut inter = with_progress(&mut progress, |p| {
                prepare_intermediate(
                    geometry,
                    &tc,
                    &axis,
                    opts.stock_definition.as_ref(),
                    face_allow,
                    p,
                )
            })?;
            let compat = thread_tool_compatibility(&tc, &machine)?;
            blocked.insert(
                "thread_tool_compatibility".to_string(),
                Value::Array(compat.into_iter().map(Value::Object).collect()),
            );

            report_msg(
                &mut progress,
                "Checking scoped preparation toolpaths, cutter replay and teaching NC",
            );
            let preparation = with_progress(&mut progress, |p| {
                execute_preparation(
                    geometry,
                    &inter,
                    &machine,
                    opts.setup_definition.as_ref(),
                    &material_type,
                    opts.emit_gcode,
                    p,
                )
            });
            blocked.insert(
                "preparation_execution".to_string(),
                Value::Object(preparation.clone()),
            );
            let thread_exec = with_progress(&mut progress, |p| {
                execute_threads(
                    geometry,
                    &tc,
                    &preparation,
                    &machine,
                    opts.setup_definition.as_ref(),
                    opts.emit_gcode,
                    &material_type,
                    p,
                )
            })?;
            blocked.insert(
                "thread_execution".to_string(),
                Value::Object(thread_exec.clone()),
            );

            if let Some(exec_regions) = thread_exec.get("regions").and_then(Value::as_array) {
                for row_val in exec_regions {
                    let Some(row) = row_val.as_object() else {
                        continue;
                    };
                    let rid = row.get("region_id");
                    if let Some(tc_regions) = tc.get_mut("regions").and_then(Value::as_array_mut) {
                        if let Some(region) = tc_regions
                            .iter_mut()
                            .filter_map(Value::as_object_mut)
                            .find(|r| r.get("region_id") == rid)
                        {
                            if let Some(ss) = region
                                .get_mut("stage_status")
                                .and_then(Value::as_object_mut)
                            {
                                if let Some(sim_st) = ss
                                    .get_mut("teaching_thread_removal_simulation")
                                    .and_then(Value::as_object_mut)
                                {
                                    sim_st.insert(
                                        "status".to_string(),
                                        row.get("status").cloned().unwrap_or(Value::Null),
                                    );
                                    sim_st.insert(
                                        "ok".to_string(),
                                        row.get("simulation_eligible")
                                            .cloned()
                                            .unwrap_or(Value::Bool(false)),
                                    );
                                    sim_st.insert(
                                        "issues".to_string(),
                                        row.get("issues")
                                            .cloned()
                                            .unwrap_or_else(|| Value::Array(Vec::new())),
                                    );
                                    sim_st.insert(
                                        "missing_capabilities".to_string(),
                                        Value::Array(Vec::new()),
                                    );
                                    sim_st.insert(
                                        "missing_inputs".to_string(),
                                        row.get("missing_inputs")
                                            .cloned()
                                            .unwrap_or_else(|| Value::Array(Vec::new())),
                                    );
                                    sim_st.insert(
                                        "scope".to_string(),
                                        Value::String(
                                            "Rough synchronized ruled-sweep teaching only; thread finish and manufacturing conformity remain unverified."
                                                .to_string(),
                                        ),
                                    );
                                }
                                if let Some(blank) = row
                                    .get("local_preparation")
                                    .filter(|v| val_is_truthy(Some(v)))
                                    .and_then(Value::as_object)
                                {
                                    if let Some(pre_st) = ss
                                        .get_mut("pre_thread_geometry_preparation")
                                        .and_then(Value::as_object_mut)
                                    {
                                        let blank_ok = val_is_truthy(blank.get("ok"));
                                        pre_st.insert(
                                            "status".to_string(),
                                            Value::String(
                                                if blank_ok { "passed" } else { "blocked" }
                                                    .to_string(),
                                            ),
                                        );
                                        pre_st.insert("ok".to_string(), Value::Bool(blank_ok));
                                        pre_st.insert(
                                            "missing_capabilities".to_string(),
                                            Value::Array(Vec::new()),
                                        );
                                        pre_st.insert(
                                            "missing_inputs".to_string(),
                                            Value::Array(Vec::new()),
                                        );
                                        pre_st.insert(
                                            "issues".to_string(),
                                            blank
                                                .get("issues")
                                                .cloned()
                                                .unwrap_or_else(|| Value::Array(Vec::new())),
                                        );
                                        pre_st.insert(
                                            "scope".to_string(),
                                            Value::String(
                                                "Local finite-nose stock removal and declared holder / retained grip checks against original STEP."
                                                    .to_string(),
                                            ),
                                        );
                                    }
                                }
                                let comparison = row
                                    .get("target_comparison")
                                    .and_then(Value::as_object)
                                    .cloned()
                                    .unwrap_or_default();
                                let cmp_status = if val_is_truthy(comparison.get("ok")) {
                                    "passed"
                                } else if !comparison.is_empty() {
                                    "failed"
                                } else {
                                    "not_evaluated"
                                };
                                ss.insert(
                                    "finished_step_comparison".to_string(),
                                    Value::Object(stage(
                                        cmp_status,
                                        &[],
                                        &[],
                                        &[],
                                        "Nominal OCC stock within modeled interval; separate from manufacturing conformity.",
                                    )),
                                );
                                let nc = row
                                    .get("nc_verification")
                                    .and_then(Value::as_object)
                                    .cloned()
                                    .unwrap_or_default();
                                let nc_st = if val_is_truthy(nc.get("ok")) {
                                    "passed"
                                } else if !nc.is_empty() {
                                    "failed"
                                } else {
                                    "not_evaluated"
                                };
                                ss.insert(
                                    "independent_thread_nc_reconstruction".to_string(),
                                    Value::Object(stage(
                                        nc_st,
                                        &[],
                                        &[],
                                        &[],
                                        "Executable teaching words and ordered stock replay; no controller approval.",
                                    )),
                                );
                            }
                        }
                    }
                }
            }

            inter.insert(
                "missing_capabilities".to_string(),
                preparation
                    .get("missing_implementation")
                    .cloned()
                    .unwrap_or_else(|| Value::Array(Vec::new())),
            );
            inter.insert(
                "missing_inputs".to_string(),
                preparation
                    .get("missing_inputs")
                    .cloned()
                    .unwrap_or_else(|| Value::Array(Vec::new())),
            );
            inter.insert(
                "execution_evaluated_separately".to_string(),
                Value::Bool(true),
            );
            if val_is_truthy(preparation.get("simulation_eligible")) {
                blocked.insert(
                    "analysis_state".to_string(),
                    Value::String("partial".to_string()),
                );
            }

            if let Some(timeout) = thread_exec
                .get("verification_timeout")
                .filter(|v| val_is_truthy(Some(v)))
                .and_then(Value::as_object)
            {
                let side = opt_str_nonempty(timeout.get("operation_side"))
                    .unwrap_or_else(|| "external".to_string());
                let motion = if val_is_truthy(timeout.get("segment"))
                    && val_is_truthy(timeout.get("segments"))
                {
                    let start_s = timeout
                        .get("start")
                        .map(sc_py::py_str_value)
                        .unwrap_or_else(|| "None".to_string());
                    let pass_s = timeout
                        .get("pass")
                        .map(sc_py::py_str_value)
                        .unwrap_or_else(|| "None".to_string());
                    let seg_s = timeout
                        .get("segment")
                        .map(sc_py::py_str_value)
                        .unwrap_or_else(|| "None".to_string());
                    let segs_s = timeout
                        .get("segments")
                        .map(sc_py::py_str_value)
                        .unwrap_or_else(|| "None".to_string());
                    Some(format!(
                        "{side} helical verification: start {start_s}, pass {pass_s}, segment {seg_s}/{segs_s}"
                    ))
                } else {
                    None
                };
                let last_check = opt_str_nonempty(timeout.get("last_check"))
                    .unwrap_or_else(|| "original_distance".to_string());
                let ev_stage = format!("OCC {last_check} started");
                let mut evidence = JsonMap::new();
                evidence.insert(
                    "operation".to_string(),
                    timeout.get("operation").cloned().unwrap_or(Value::Null),
                );
                evidence.insert(
                    "motion".to_string(),
                    motion.map(Value::String).unwrap_or(Value::Null),
                );
                evidence.insert("stage".to_string(), Value::String(ev_stage.clone()));
                evidence.insert(
                    "journal_path".to_string(),
                    timeout.get("journal_path").cloned().unwrap_or(Value::Null),
                );
                blocked.insert(
                    "analysis_state".to_string(),
                    Value::String("failed".to_string()),
                );
                blocked.insert(
                    "output_class".to_string(),
                    Value::String("blocked".to_string()),
                );
                blocked.insert("gcode".to_string(), Value::Null);
                blocked.insert("physical_machine_ready".to_string(), Value::Bool(false));
                blocked.insert(
                    "verification_verdict".to_string(),
                    Value::String("timeout".to_string()),
                );
                let mut err_obj = JsonMap::new();
                err_obj.insert(
                    "code".to_string(),
                    Value::String("verification_timeout".to_string()),
                );
                err_obj.insert(
                    "message".to_string(),
                    Value::String(
                        "Verification timed out; pending cuts are unverified.".to_string(),
                    ),
                );
                err_obj.insert("stage".to_string(), Value::String(ev_stage));
                let budget = timeout
                    .get("worker_budget_seconds")
                    .and_then(Value::as_f64)
                    .unwrap_or(120.0);
                let jp = timeout
                    .get("journal_path")
                    .and_then(Value::as_str)
                    .map(Path::new);
                let enriched =
                    enrich_timeout_error(&mut err_obj, Some(&Value::Object(evidence)), budget, jp);
                blocked.insert("analysis_error".to_string(), enriched);
            } else if let Some(v) = thread_exec
                .get("verification_verdict")
                .filter(|v| val_is_truthy(Some(v)))
            {
                blocked.insert("verification_verdict".to_string(), v.clone());
            }

            if let Some(ps) = blocked
                .get_mut("phase_status")
                .and_then(Value::as_object_mut)
            {
                let mut prep_sim = JsonMap::new();
                prep_sim.insert(
                    "status".to_string(),
                    preparation.get("status").cloned().unwrap_or(Value::Null),
                );
                prep_sim.insert(
                    "ok".to_string(),
                    preparation
                        .get("simulation_eligible")
                        .cloned()
                        .unwrap_or(Value::Bool(false)),
                );
                prep_sim.insert(
                    "scope".to_string(),
                    preparation.get("label").cloned().unwrap_or(Value::Null),
                );
                ps.insert(
                    "preparation_simulation".to_string(),
                    Value::Object(prep_sim),
                );

                let teach_ok = val_is_truthy(preparation.get("teaching_nc_eligible"));
                let sim_ok = val_is_truthy(preparation.get("simulation_eligible"));
                let teach_status = if teach_ok {
                    "verified"
                } else if !opts.emit_gcode {
                    "not_requested"
                } else if sim_ok {
                    "blocked"
                } else {
                    "not_evaluated"
                };
                let mut prep_nc = JsonMap::new();
                prep_nc.insert("ok".to_string(), Value::Bool(teach_ok));
                prep_nc.insert(
                    "scope".to_string(),
                    preparation.get("label").cloned().unwrap_or(Value::Null),
                );
                prep_nc.insert(
                    "status".to_string(),
                    Value::String(teach_status.to_string()),
                );
                ps.insert(
                    "preparation_teaching_nc".to_string(),
                    Value::Object(prep_nc),
                );

                let inter_status = inter.get("status").and_then(Value::as_str).unwrap_or("");
                let mut inter_ps = JsonMap::new();
                inter_ps.insert(
                    "status".to_string(),
                    Value::String(inter_status.to_string()),
                );
                inter_ps.insert(
                    "ok".to_string(),
                    Value::Bool(inter_status == "geometry_verified"),
                );
                inter_ps.insert(
                    "scope".to_string(),
                    inter.get("scope").cloned().unwrap_or(Value::Null),
                );
                ps.insert(
                    "intermediate_turning_geometry".to_string(),
                    Value::Object(inter_ps),
                );
                ps.insert(
                    "original_step_target_geometry".to_string(),
                    tc.get("target_geometry_verification")
                        .cloned()
                        .unwrap_or(Value::Null),
                );
                if let Some(tc_regions) = tc.get("regions").and_then(Value::as_array) {
                    for r_val in tc_regions {
                        if let Some(r) = r_val.as_object() {
                            let rid = r.get("region_id").and_then(Value::as_str).unwrap_or("");
                            if let Some(ss) = r.get("stage_status").and_then(Value::as_object) {
                                for (name, check) in ss {
                                    ps.insert(format!("{rid}:{name}"), check.clone());
                                }
                            }
                        }
                    }
                }
            }
            if let Some(ps_clone) = blocked.get("phase_status").cloned() {
                if let Some(ver) = blocked
                    .get_mut("verification")
                    .and_then(Value::as_object_mut)
                {
                    ver.insert("results".to_string(), ps_clone.clone());
                }
                if let Some(cap) = blocked
                    .get_mut("capability_assessment")
                    .and_then(Value::as_object_mut)
                {
                    cap.insert("stages".to_string(), ps_clone);
                }
            }
            blocked.insert(
                "intermediate_turning_stage".to_string(),
                Value::Object(inter),
            );
            blocked.insert(
                "thread_configuration".to_string(),
                Value::Object(tc.clone()),
            );
            thread_config = Some(tc);
        } else {
            blocked.insert("thread_configuration".to_string(), Value::Null);
        }

        let tc_digest = thread_config_digest(&Value::Array(vec![
            opts.thread_configuration.clone().unwrap_or(Value::Null),
            opts.thread_specs
                .clone()
                .map(|v| Value::Array(v.into_iter().map(Value::Object).collect()))
                .unwrap_or(Value::Null),
            thread_config
                .clone()
                .map(Value::Object)
                .unwrap_or(Value::Null),
        ]));
        let cur_in = dep_hashes
            .get("inputs_sha256")
            .cloned()
            .unwrap_or(Value::Null);
        dep_hashes.insert(
            "thread_configuration_sha256".to_string(),
            Value::String(tc_digest.clone()),
        );
        dep_hashes.insert(
            "inputs_sha256".to_string(),
            Value::String(thread_config_digest(&Value::Array(vec![
                cur_in,
                Value::String(tc_digest),
            ]))),
        );
        blocked.insert("dependency_hashes".to_string(), Value::Object(dep_hashes));
        if thread_config.is_some() {
            let scoped = scoped_status(&blocked, opts.setup_definition.as_ref());
            blocked.insert("scoped_status".to_string(), Value::Object(scoped));
        }
        report_msg(
            &mut progress,
            "Complete: machining blocked; independent geometry checks reported",
        );
        return attach_manufacturing_job(&mut blocked, geometry, Some(&machine));
    }

    let geometry_blocked = !val_is_truthy(handoff.get("complete_part_geometry_verified"))
        || !matches!(family.as_str(), "turning" | "turn_mill");
    let mut planning_input = if geometry_blocked {
        if let (Some(dst), Some(src)) = (
            process_plan.get_mut("issues").and_then(Value::as_array_mut),
            handoff.get("blockers").and_then(Value::as_array),
        ) {
            dst.extend(src.iter().cloned());
        }
        process_plan.insert(
            "feasibility".to_string(),
            Value::String("not_doable".to_string()),
        );
        if let Some(ops) = process_plan
            .get_mut("operations")
            .and_then(Value::as_array_mut)
        {
            for op in ops {
                if let Some(obj) = op.as_object_mut() {
                    obj.insert("status".to_string(), Value::String("blocked".to_string()));
                }
            }
        }
        let mut p = process_plan.clone();
        p.insert("operations".to_string(), Value::Array(Vec::new()));
        p
    } else {
        process_plan.clone()
    };

    let setup_blocker_codes = [
        "stock_diameter_undersized",
        "stock_length_insufficient",
        "insufficient_chuck_grip",
        "insufficient_blade_to_jaw_clearance",
        "axis_reversed_setup_unverified",
        "partoff_cutting_width_unresolved",
    ];
    let setup_blockers: Vec<Value> = process_plan
        .get("issues")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter(|v| {
                    v.as_object()
                        .and_then(|m| m.get("code"))
                        .and_then(Value::as_str)
                        .is_some_and(|c| setup_blocker_codes.contains(&c))
                })
                .cloned()
                .collect()
        })
        .unwrap_or_default();

    report_msg(&mut progress, "Planning toolpath IR");
    let mut toolpath_ir =
        plan_passes_and_toolpath(&profile, &mut planning_input, Some(&features), max_rpm)?;
    if !geometry_blocked {
        process_plan = planning_input;
    }

    let plan_setup = process_plan
        .get("setup")
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();
    let plan_ops_vals = process_plan
        .get("operations")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    let offsets = resolve_offsets(
        &machine,
        &plan_setup,
        &plan_ops_vals,
        opts.offset_candidates.as_ref(),
    );
    toolpath_ir.insert(
        "resolved_offsets".to_string(),
        Value::Object(offsets.clone()),
    );
    let placement = verify_machine_placement(&toolpath_ir, &machine, &offsets)?;
    toolpath_ir.insert("machine_placement".to_string(), Value::Object(placement));
    process_plan.insert(
        "resolved_offsets".to_string(),
        Value::Object(offsets.clone()),
    );

    report_msg(
        &mut progress,
        "Verifying stock, tools and geometry coverage",
    );
    let mut verification = verify_toolpath(
        &mut toolpath_ir,
        &process_plan,
        &opts.machine_id,
        Some(profile.max_od_mm),
        Some(profile.overall_length_mm),
        Some(&profile),
        Some(&features),
        Some(geometry),
    )?;

    report_msg(&mut progress, "Checking teaching NC eligibility");
    let profile_dict = profile.to_dict();
    let features_vals: Vec<Value> = features
        .iter()
        .map(|f| Value::Object(f.to_dict()))
        .collect();
    let provisional = assess_capabilities(
        Some(&profile_dict),
        Some(&features_vals),
        Some(&process_plan),
        Some(&toolpath_ir),
        Some(&verification),
        None,
        Some(&setup_blockers),
    );
    let stage_ok = |assess: &JsonMap<String, Value>, name: &str| -> bool {
        assess
            .get("stages")
            .and_then(Value::as_object)
            .and_then(|s| s.get(name))
            .and_then(Value::as_object)
            .is_some_and(|st| val_is_truthy(st.get("ok")))
    };
    let teaching_gates = stage_ok(&provisional, "extraction")
        && stage_ok(&provisional, "planning")
        && stage_ok(&provisional, "tooling")
        && stage_ok(&provisional, "replay")
        && stage_ok(&provisional, "step_comparison");
    let has_moves = val_is_truthy(toolpath_ir.get("moves"));
    verification.insert(
        "allows_teaching_preview".to_string(),
        Value::Bool(teaching_gates && has_moves),
    );

    let mut gcode_payload: Option<JsonMap<String, Value>> = None;
    if opts.emit_gcode {
        let dialect = opt_str_nonempty(machine.get("default_post_dialect"))
            .unwrap_or_else(|| "fanuc_lathe_teaching".to_string());
        let mut gp = post_tl460_gcode(
            &toolpath_ir,
            &process_plan,
            &verification,
            &opts.program_name,
            &dialect,
            true,
        )?;
        let nc_ok = gp
            .get("nc_verification")
            .and_then(Value::as_object)
            .is_some_and(|nv| val_is_truthy(nv.get("ok")));
        if val_is_truthy(gp.get("ok")) && !nc_ok {
            gp.insert("ok".to_string(), Value::Bool(false));
            gp.insert("gcode".to_string(), Value::Null);
            gp.insert("gcode_compact".to_string(), Value::Null);
            gp.insert("teaching_preview".to_string(), Value::Bool(false));
            gp.insert(
                "output_class".to_string(),
                Value::String("blocked".to_string()),
            );
            gp.insert(
                "message".to_string(),
                Value::String(
                    "Teaching NC blocked: NC\u{2194}IR agreement failed under the declared dialect."
                        .to_string(),
                ),
            );
        }
        gcode_payload = Some(gp);
    }

    let capability_assessment = assess_capabilities(
        Some(&profile_dict),
        Some(&features_vals),
        Some(&process_plan),
        Some(&toolpath_ir),
        Some(&verification),
        gcode_payload.as_ref(),
        Some(&setup_blockers),
    );

    let output_class = if gcode_payload
        .as_ref()
        .is_some_and(|g| val_is_truthy(g.get("validated_machine_ready")))
    {
        OutputClass::VALIDATED_MACHINE_READY.as_str().to_string()
    } else if gcode_payload
        .as_ref()
        .is_some_and(|g| val_is_truthy(g.get("teaching_preview")) && val_is_truthy(g.get("ok")))
        && val_is_truthy(capability_assessment.get("teaching_nc_eligible"))
    {
        OutputClass::TEACHING_NC_PREVIEW.as_str().to_string()
    } else if has_moves && setup_blockers.is_empty() {
        if let Some(ref mut gp) = gcode_payload {
            if val_is_truthy(gp.get("gcode")) {
                gp.insert("ok".to_string(), Value::Bool(false));
                gp.insert("gcode".to_string(), Value::Null);
                gp.insert("gcode_compact".to_string(), Value::Null);
                gp.insert("teaching_preview".to_string(), Value::Bool(false));
                gp.insert(
                    "output_class".to_string(),
                    Value::String("plan_preview".to_string()),
                );
                gp.insert(
                    "message".to_string(),
                    Value::String(
                        "Candidate toolpath generated\u{2014}verification failed; teaching NC withheld."
                            .to_string(),
                    ),
                );
            }
        }
        OutputClass::PLAN_PREVIEW.as_str().to_string()
    } else {
        if let Some(ref mut gp) = gcode_payload {
            gp.insert("ok".to_string(), Value::Bool(false));
            gp.insert("gcode".to_string(), Value::Null);
            gp.insert("gcode_compact".to_string(), Value::Null);
            gp.insert("teaching_preview".to_string(), Value::Bool(false));
            gp.insert(
                "output_class".to_string(),
                Value::String("blocked".to_string()),
            );
        }
        OutputClass::BLOCKED.as_str().to_string()
    };

    let nc_status = gcode_payload
        .as_ref()
        .and_then(|gp| gp.get("nc_verification"))
        .and_then(Value::as_object)
        .and_then(|nv| nv.get("status"))
        .cloned()
        .unwrap_or(Value::Null);

    let mut verify_results = verification
        .get("results")
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();
    if let Some(nc_v) = gcode_payload
        .as_ref()
        .and_then(|gp| gp.get("nc_verification"))
        .filter(|v| val_is_truthy(Some(v)))
        .and_then(Value::as_object)
    {
        let mut nr = JsonMap::new();
        nr.insert(
            "status".to_string(),
            nc_v.get("status").cloned().unwrap_or(Value::Null),
        );
        nr.insert(
            "ok".to_string(),
            nc_v.get("ok").cloned().unwrap_or(Value::Null),
        );
        nr.insert(
            "note".to_string(),
            Value::String(
                "NC\u{2194}IR reconstruction only \u{2014} both can share the same machining error; not sufficient for validated export."
                    .to_string(),
            ),
        );
        verify_results.insert("nc_reconstruction".to_string(), Value::Object(nr));
        verification.insert("results".to_string(), Value::Object(verify_results.clone()));
    }

    if gcode_payload.is_none() {
        let mut nr = JsonMap::new();
        nr.insert("status".to_string(), Value::String("not_run".to_string()));
        nr.insert("ok".to_string(), Value::Bool(false));
        verify_results.insert("nc_reconstruction".to_string(), Value::Object(nr));
    } else if !gcode_payload
        .as_ref()
        .and_then(|gp| gp.get("nc_verification"))
        .and_then(Value::as_object)
        .is_some_and(|nv| val_is_truthy(nv.get("ok")))
    {
        verification.insert("ok".to_string(), Value::Bool(false));
        let ver_failed = verification.get("status").and_then(Value::as_str) == Some("failed");
        let nc_failed = gcode_payload
            .as_ref()
            .and_then(|gp| gp.get("nc_verification"))
            .and_then(Value::as_object)
            .and_then(|nv| nv.get("status"))
            .and_then(Value::as_str)
            == Some("failed");
        verification.insert(
            "status".to_string(),
            Value::String(
                if ver_failed || nc_failed {
                    "failed"
                } else {
                    "unresolved"
                }
                .to_string(),
            ),
        );
    }

    let mut phase_status = JsonMap::new();
    phase_status.insert(
        "phase1_profile".to_string(),
        Value::String(if profile.complete_part_geometry_verified {
            "ok".to_string()
        } else {
            profile.coverage_status.clone()
        }),
    );
    phase_status.insert(
        "phase2_planning".to_string(),
        process_plan
            .get("feasibility")
            .cloned()
            .unwrap_or(Value::Null),
    );
    phase_status.insert(
        "phase3_toolpath_ir".to_string(),
        Value::String(if has_moves { "ok" } else { "empty" }.to_string()),
    );
    phase_status.insert(
        "phase4_verification".to_string(),
        verification.get("status").cloned().unwrap_or(Value::Null),
    );
    phase_status.insert(
        "phase5_gcode".to_string(),
        if !opts.emit_gcode {
            Value::Null
        } else if gcode_payload
            .as_ref()
            .is_some_and(|gp| val_is_truthy(gp.get("ok")))
        {
            Value::String("teaching_preview".to_string())
        } else {
            Value::String("blocked".to_string())
        },
    );
    phase_status.insert("nc_verification".to_string(), nc_status);
    phase_status.insert("results".to_string(), Value::Object(verify_results.clone()));
    phase_status.insert(
        "geometry_coverage".to_string(),
        verify_results
            .get("geometry_coverage")
            .cloned()
            .unwrap_or(Value::Null),
    );
    phase_status.insert(
        "path_stock_verification".to_string(),
        verify_results
            .get("path_stock_verification")
            .cloned()
            .unwrap_or(Value::Null),
    );
    phase_status.insert(
        "nc_reconstruction".to_string(),
        verify_results
            .get("nc_reconstruction")
            .cloned()
            .unwrap_or(Value::Null),
    );
    phase_status.insert(
        "machine_configuration".to_string(),
        verify_results
            .get("machine_configuration")
            .cloned()
            .unwrap_or(Value::Null),
    );

    let material_assumption = if val_is_truthy(process_plan.get("material_assumption")) {
        process_plan
            .get("material_assumption")
            .cloned()
            .unwrap_or(Value::Null)
    } else {
        Value::Object(resolve_material(Some(&material_type))?)
    };
    let geometry_provenance = _geometry_provenance(geometry);
    let mut dependency_hashes = _dependency_hashes(
        geometry_provenance
            .get("input_sha256")
            .and_then(Value::as_str),
        process_plan.get("material_type").and_then(Value::as_str),
        &opts.machine_id,
        opts.stock_definition.as_ref(),
        opts.setup_definition.as_ref(),
        opts.tooling_state.as_ref(),
        opts.offset_candidates.as_ref(),
    );
    let handoff_sha = input_identity(
        &sha_val,
        &auto_val,
        &human_val,
        &spin_val,
        &axis_conf_val,
        rev_val.as_ref(),
    );
    let prev_in = dependency_hashes
        .get("inputs_sha256")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_string();
    dependency_hashes.insert(
        "handoff_sha256".to_string(),
        Value::String(handoff_sha.clone()),
    );
    dependency_hashes.insert(
        "inputs_sha256".to_string(),
        Value::String(py_sha256_hex(format!("{prev_in}{handoff_sha}").as_bytes())),
    );

    let stage_verified = !geometry_blocked
        && [
            "extraction",
            "planning",
            "tooling",
            "replay",
            "step_comparison",
        ]
        .iter()
        .all(|st| stage_ok(&capability_assessment, st));
    let ops_covered: Vec<Value> = if stage_verified {
        process_plan
            .get("operations")
            .and_then(Value::as_array)
            .map(|arr| {
                arr.iter()
                    .filter(|op| {
                        op.as_object()
                            .and_then(|m| m.get("status"))
                            .and_then(Value::as_str)
                            == Some("planned")
                    })
                    .cloned()
                    .collect()
            })
            .unwrap_or_default()
    } else {
        Vec::new()
    };
    handoff.insert("operations_covered".to_string(), Value::Array(ops_covered));
    handoff.insert(
        "turning_stage_plan_verified".to_string(),
        Value::Bool(stage_verified),
    );
    let exec_allowed =
        output_class == OutputClass::TEACHING_NC_PREVIEW.as_str() && !geometry_blocked;
    handoff.insert(
        "executable_output_allowed".to_string(),
        Value::Bool(exec_allowed),
    );
    handoff.insert(
        "eligibility".to_string(),
        Value::String(
            if exec_allowed {
                "teaching_only"
            } else {
                "blocked"
            }
            .to_string(),
        ),
    );
    let verification_errors: Vec<Value> = verification
        .get("issues")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter(|i| {
                    i.as_object()
                        .and_then(|m| m.get("severity"))
                        .and_then(Value::as_str)
                        == Some("error")
                })
                .cloned()
                .collect()
        })
        .unwrap_or_default();
    handoff.insert(
        "machine_readiness_blockers".to_string(),
        Value::Array(if exec_allowed {
            verification_errors.clone()
        } else {
            Vec::new()
        }),
    );
    let mut existing_blockers = handoff
        .get("blockers")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    let mut extra_sources = process_plan
        .get("issues")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    if !exec_allowed {
        extra_sources.extend(verification_errors);
    }
    for iss in extra_sources {
        let is_err = iss
            .as_object()
            .and_then(|m| m.get("severity"))
            .and_then(Value::as_str)
            == Some("error");
        if is_err && !existing_blockers.contains(&iss) {
            existing_blockers.push(iss);
        }
    }
    let reason = if exec_allowed {
        "Complete turning pipeline verified for offline teaching only; physical machine readiness remains unverified."
            .to_string()
    } else {
        let mut seen: IndexMap<String, ()> = IndexMap::new();
        for b in &existing_blockers {
            if let Some(m) = b.as_object() {
                let msg = m
                    .get("message")
                    .and_then(Value::as_str)
                    .or_else(|| m.get("code").and_then(Value::as_str))
                    .unwrap_or("Unresolved check");
                seen.insert(msg.to_string(), ());
            }
        }
        let joined = seen.keys().cloned().collect::<Vec<_>>().join("; ");
        if joined.is_empty() {
            "The existing capability checks have not verified executable output.".to_string()
        } else {
            joined
        }
    };
    handoff.insert("blockers".to_string(), Value::Array(existing_blockers));
    handoff.insert(
        "verification_stages".to_string(),
        capability_assessment
            .get("stages")
            .cloned()
            .unwrap_or_else(|| Value::Object(JsonMap::new())),
    );
    handoff.insert("reason".to_string(), Value::String(reason));

    let envelope_unverified = process_plan.get("envelope_status").and_then(Value::as_str)
        == Some(FeasibilityStatus::ENVELOPE_UNVERIFIED.as_str());
    let mut payload = JsonMap::new();
    payload.insert(
        "schema_version".to_string(),
        Value::String("lathe-pipeline/v1".to_string()),
    );
    payload.insert(
        "machine_id".to_string(),
        machine.get("machine_id").cloned().unwrap_or(Value::Null),
    );
    payload.insert(
        "machine_slug".to_string(),
        Value::String(opts.machine_id.clone()),
    );
    payload.insert("family".to_string(), Value::String(family));
    payload.insert("handoff".to_string(), Value::Object(handoff.clone()));
    payload.insert(
        "material_type".to_string(),
        process_plan
            .get("material_type")
            .cloned()
            .unwrap_or(Value::Null),
    );
    payload.insert("material_assumption".to_string(), material_assumption);
    payload.insert(
        "output_class".to_string(),
        Value::String(output_class.clone()),
    );
    payload.insert("profile".to_string(), Value::Object(profile_dict));
    payload.insert("features".to_string(), Value::Array(features_vals));
    payload.insert(
        "feature_coverage".to_string(),
        Value::Object(feature_coverage_report(&features)),
    );
    payload.insert("drawing".to_string(), Value::Object(drawing));
    payload.insert(
        "process_plan".to_string(),
        Value::Object(process_plan.clone()),
    );
    payload.insert("toolpath_ir".to_string(), Value::Object(toolpath_ir));
    payload.insert("verification".to_string(), Value::Object(verification));
    payload.insert(
        "gcode".to_string(),
        gcode_payload
            .clone()
            .map(Value::Object)
            .unwrap_or(Value::Null),
    );
    payload.insert("phase_status".to_string(), Value::Object(phase_status));
    payload.insert(
        "feasibility".to_string(),
        process_plan
            .get("feasibility")
            .cloned()
            .unwrap_or(Value::Null),
    );
    payload.insert(
        "envelope_status".to_string(),
        process_plan
            .get("envelope_status")
            .cloned()
            .unwrap_or(Value::Null),
    );
    payload.insert(
        "envelope_unverified".to_string(),
        Value::Bool(envelope_unverified),
    );
    payload.insert(
        "assumptions".to_string(),
        process_plan
            .get("assumptions")
            .filter(|v| v.is_array())
            .cloned()
            .unwrap_or_else(|| Value::Array(Vec::new())),
    );
    payload.insert(
        "geometry_provenance".to_string(),
        Value::Object(geometry_provenance),
    );
    payload.insert("resolved_offsets".to_string(), Value::Object(offsets));
    payload.insert(
        "capability_matrix".to_string(),
        Value::Array(capability_matrix().into_iter().map(Value::Object).collect()),
    );
    payload.insert(
        "capability_assessment".to_string(),
        Value::Object(capability_assessment),
    );
    payload.insert(
        "input_snapshot".to_string(),
        process_plan
            .get("input_snapshot")
            .cloned()
            .unwrap_or(Value::Null),
    );
    payload.insert(
        "setup_candidates".to_string(),
        process_plan
            .get("setup_candidates")
            .cloned()
            .unwrap_or(Value::Null),
    );
    payload.insert(
        "orientation_support".to_string(),
        process_plan
            .get("orientation_support")
            .cloned()
            .unwrap_or(Value::Null),
    );
    payload.insert(
        "selected_tools".to_string(),
        process_plan
            .get("selected_tools")
            .filter(|v| val_is_truthy(Some(v)))
            .cloned()
            .unwrap_or_else(|| Value::Array(Vec::new())),
    );
    payload.insert(
        "missing_inputs".to_string(),
        process_plan
            .get("missing_inputs")
            .filter(|v| val_is_truthy(Some(v)))
            .cloned()
            .unwrap_or_else(|| Value::Array(Vec::new())),
    );
    payload.insert(
        "dependency_hashes".to_string(),
        Value::Object(dependency_hashes),
    );
    payload.insert("physical_machine_ready".to_string(), Value::Bool(false));
    payload.insert("setup_blockers".to_string(), Value::Array(setup_blockers));

    let presentation = build_result_presentation(&payload);
    let diag_preview = val_is_truthy(presentation.get("diagnostic_preview"));
    payload.insert(
        "result_presentation".to_string(),
        Value::Object(presentation),
    );
    payload.insert("diagnostic_preview".to_string(), Value::Bool(diag_preview));
    if diag_preview {
        if let Some(mut gp) = gcode_payload {
            let msg = opt_str_nonempty(gp.get("message")).unwrap_or_else(|| {
                "Candidate toolpath generated\u{2014}verification failed; teaching NC withheld."
                    .to_string()
            });
            gp.insert("ok".to_string(), Value::Bool(false));
            gp.insert("gcode".to_string(), Value::Null);
            gp.insert("gcode_compact".to_string(), Value::Null);
            gp.insert("teaching_preview".to_string(), Value::Bool(false));
            gp.insert("output_class".to_string(), Value::String(output_class));
            gp.insert("message".to_string(), Value::String(msg));
            gp.insert("diagnostic_preview".to_string(), Value::Bool(true));
            payload.insert("gcode".to_string(), Value::Object(gp));
        }
    }

    let gcode_ok = payload
        .get("gcode")
        .and_then(Value::as_object)
        .is_some_and(|g| val_is_truthy(g.get("ok")));
    let analysis_state = if gcode_ok {
        "ready"
    } else if geometry_blocked || !exec_allowed {
        "blocked"
    } else {
        "partial"
    };
    payload.insert(
        "analysis_state".to_string(),
        Value::String(analysis_state.to_string()),
    );
    report_msg(&mut progress, &format!("Complete: {analysis_state}"));
    attach_manufacturing_job(&mut payload, geometry, Some(&machine))
}

/// Zero-copy entry point: run the full phased lathe pipeline directly from a shared
/// `Arc<solidcore_record::brep::Brep>` with zero STEP writes or re-parsing.
pub fn run_lathe_pipeline_from_solidcore_brep(
    brep: std::sync::Arc<solidcore_record::brep::Brep>,
    label: &str,
    source_sha256: Option<String>,
    options: &LathePipelineOptions,
    progress: Option<&mut dyn FnMut(&str)>,
) -> ScResult<JsonMap<String, Value>> {
    crate::init_runtime_hooks();
    let geometry = d2cnc_classifier::load_geometry_from_solidcore_brep(
        brep,
        label,
        source_sha256,
        None,
    )
    .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    run_lathe_pipeline(&geometry, options, progress)
}
