//! One-Shot `STEP bytes + Material + Machine + Tooling -> ClearNC -> Verified NC` API.
//!
//! Consumed by both the standalone native `step-to-nc` CLI binary and the `wasm32-unknown-unknown`
//! `cdylib` (`step_to_nc_eval`).

#[cfg(feature = "clearnc-compile")]
use std::collections::HashMap;
#[cfg(all(feature = "clearnc-compile", not(target_arch = "wasm32")))]
use std::sync::atomic::{AtomicU64, Ordering};

#[cfg(feature = "clearnc-compile")]
use clearnc::{
    AutoDefaultsAudit, CertificationReport, CompiledGcode, MultiToolPlanSummary,
    PreFlightSetupCard, ProcessHealthReport,
};
use clearnc::{LathePostOptions, Mill3PostOptions, Mill5PostOptions, ToolSetupOptions};
use d2cnc_classifier::models::ProcessFamily;
#[cfg(feature = "clearnc-compile")]
use d2cnc_clearnc::clearnc_geom_verify::{
    verify_lathe_parity_and_geometry, verify_mill5_geometry, verify_milling_parity_and_geometry,
    AxisBounds3D, ClearncGeomVerifyReport, FindingSeverity, GeomVerifyTolerances,
    LatheGeomVerifyInput, Mill5GeomVerifyInput, MillingGeomVerifyInput,
};
use d2cnc_clearnc::clearnc_lathe::render_lathe_clearnc;
use d2cnc_clearnc::clearnc_mill5::render_mill5_clearnc;
use d2cnc_clearnc::clearnc_milling::render_milling_clearnc;
#[cfg(feature = "clearnc-compile")]
use d2cnc_clearnc::clearnc_pipeline::{
    build_lathe_tool_nose_radii_by_station, build_lathe_tool_roles_by_station,
    extract_lathe_target_segments_with_plan, extract_milling_target_bounds,
    ordered_compiled_setup_nc, simulate_clearnc_source,
};
#[cfg(feature = "clearnc-compile")]
use d2cnc_clearnc::clearnc_verify::{ClearncGcodeVerifySummary, ClearncReplaySummary};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use crate::cad_mesh::{build_cad_mesh, CadMeshPayload};
use crate::presets::{build_lathe_request, build_mill5_setup, build_milling_setup, PresetOverrides};
#[cfg(feature = "clearnc-compile")]
use crate::session::{compile_and_verify, CompileAndVerifyOptions};
use crate::session::{
    translate_lathe_to_clearnc, translate_mill5_to_clearnc, translate_milling_to_clearnc,
    Mill5PlanConfig, MillingPlanConfig, StepSession,
};
use crate::{Result, StepToNcError};

/// Process selection override for [`StepToNcRequest`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ProcessOverride {
    Auto,
    Lathe,
    #[serde(
        rename = "mill_3axis",
        alias = "mill3axis",
        alias = "milling",
        alias = "cnc_milling"
    )]
    Mill3axis,
    #[serde(
        rename = "mill_5axis",
        alias = "mill5axis",
        alias = "5axis",
        alias = "five_axis"
    )]
    Mill5axis,
}

impl Default for ProcessOverride {
    fn default() -> Self {
        Self::Auto
    }
}

/// Request payload for one-shot [`step_to_nc`].
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct StepToNcRequest {
    #[serde(default)]
    pub part_name: Option<String>,
    #[serde(default)]
    pub material_family: Option<String>,
    #[serde(default)]
    pub material_grade: Option<String>,
    #[serde(default)]
    pub process_override: Option<ProcessOverride>,
    #[serde(default)]
    pub machine_profile: Option<Value>,
    #[serde(default)]
    pub controller: Option<String>,
    #[serde(default)]
    pub tools: Option<Vec<Value>>,
    #[serde(default)]
    pub stock_override: Option<Value>,
    #[serde(default)]
    pub stock_allowance_mm: Option<f64>,
    #[serde(default)]
    pub workholding: Option<Value>,
    /// When `true`, restrict tool selection strictly to caller-supplied owned shop tools
    /// (never auto-procure or substitute unowned catalog cutters).
    #[serde(default)]
    pub strict_owned_tools: bool,
    /// When `Some(true)`, emit `optional_stop: true` (M01 between tools) in milling `safety {}`.
    #[serde(default)]
    pub optional_stop: Option<bool>,
    /// Optional lathe execution purpose (e.g. `"quote"` for fast meridian verification or omitted for full 3D).
    #[serde(default)]
    pub lathe_purpose: Option<String>,
    #[serde(default)]
    pub provider_options: Option<Value>,
    #[serde(default)]
    pub program_number: Option<u32>,
    #[serde(default)]
    pub optimize_tool_changes: Option<bool>,
    #[serde(default)]
    pub resolution: Option<String>,
    #[serde(default)]
    pub include_simulation: bool,
    #[serde(default)]
    pub include_geom_verify: bool,
    #[serde(default)]
    pub split_lathe_setups: bool,
    /// When `true`, parse + classify + tessellate the raw STEP solid into `cad_mesh` (`frame: "raw_step"`)
    /// and return immediately without running milling/lathe CAM planning.
    #[serde(default)]
    pub preview_only: bool,
    /// When `true`, include `cad_mesh` transformed into the Op 1 machining datum frame (`frame: "op1_datum"`)
    /// alongside the generated ClearNC program.
    #[serde(default)]
    pub include_cad_mesh: bool,
    /// Optional linear chord deflection hint (mm) for `cad_mesh` tessellation.
    #[serde(default)]
    pub mesh_deflection_mm: Option<f64>,
    /// Optional ClearNC v0.27.1 3-axis milling post options (`prove_mode`, `safe_restart_blocks`,
    /// `optional_stop_on_tool_change`, `prestage_next_tool`, `emit_soft_jaw_subprograms`,
    /// `only_stage`, `resume_from_stage`, `stage_overrides`, etc.).
    #[serde(default)]
    pub mill3_post: Option<Mill3PostOptions>,
    /// Optional ClearNC 5-axis milling post options (`prove_mode`, `safe_restart`).
    #[serde(default)]
    pub mill5_post: Option<Mill5PostOptions>,
    /// Optional ClearNC v0.27.1 lathe post options (`thread_cycle`, `use_g28_home`,
    /// `tailstock_engage_code`, `tailstock_retract_code`, `split_setups`).
    #[serde(default)]
    pub lathe_post: Option<LathePostOptions>,
    /// Optional companion one-time tool touch-off NC program options (`tool_setup_gcode`).
    #[serde(default)]
    pub tool_setup: Option<ToolSetupOptions>,
    /// Optional spindle/turret touch-probe availability flag for ClearNC datum pickup.
    #[serde(default)]
    pub has_probe: Option<bool>,
    /// Optional ClearNC datum pickup mode (`"auto"`, `"manual"`, `"guided_macro"`, `"probe"`).
    #[serde(default)]
    pub pickup_mode: Option<String>,
    /// When `true`, also run ClearNC's formal safety certifier (`clearnc::certify_program`).
    #[serde(default)]
    pub certify: bool,
    /// When `true`, normalize emitted NC strings to CNC-standard CRLF (`\r\n`) endings.
    #[serde(default)]
    pub normalize_crlf: bool,
    /// Optional explicit/PMI thread specifications forwarded into milling feature recognition.
    #[serde(default)]
    pub threads: Option<Vec<Value>>,
}

/// Compact summary of the SolidCore STEP classification result.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ClassificationSummary {
    pub status: String,
    pub family: Option<String>,
    pub confidence: Option<f64>,
}

/// Complete response from one-shot [`step_to_nc`].
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct StepToNcResult {
    pub ok: bool,
    pub process_family: String,
    pub part_name: String,
    pub material: String,
    pub controller: String,
    pub classification_summary: ClassificationSummary,
    pub clearnc_source: String,
    #[cfg(feature = "clearnc-compile")]
    pub compiled_gcode: Option<CompiledGcode>,
    #[cfg(not(feature = "clearnc-compile"))]
    pub compiled_gcode: Option<Value>,
    pub setups_nc: Vec<(String, String)>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_setup_gcode: Option<String>,
    pub source_map: Option<Value>,
    pub validation: Value,
    #[serde(default)]
    pub error_count: usize,
    #[serde(default)]
    pub warning_count: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub optimization: Option<Value>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_changes_saved: Option<usize>,
    #[cfg(feature = "clearnc-compile")]
    pub gcode_verification: Option<ClearncGcodeVerifySummary>,
    #[cfg(not(feature = "clearnc-compile"))]
    pub gcode_verification: Option<Value>,
    #[cfg(feature = "clearnc-compile")]
    pub replay_summary: Option<ClearncReplaySummary>,
    #[cfg(not(feature = "clearnc-compile"))]
    pub replay_summary: Option<Value>,
    #[cfg(feature = "clearnc-compile")]
    pub geom_verify: Option<ClearncGeomVerifyReport>,
    #[cfg(not(feature = "clearnc-compile"))]
    pub geom_verify: Option<Value>,
    pub simulation: Option<Value>,
    #[cfg(feature = "clearnc-compile")]
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub process_health: Option<ProcessHealthReport>,
    #[cfg(not(feature = "clearnc-compile"))]
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub process_health: Option<Value>,
    #[cfg(feature = "clearnc-compile")]
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub setup_card: Option<PreFlightSetupCard>,
    #[cfg(not(feature = "clearnc-compile"))]
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub setup_card: Option<Value>,
    #[cfg(feature = "clearnc-compile")]
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub auto_defaults_audit: Option<AutoDefaultsAudit>,
    #[cfg(not(feature = "clearnc-compile"))]
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub auto_defaults_audit: Option<Value>,
    #[cfg(feature = "clearnc-compile")]
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub multi_tool_plans: Vec<MultiToolPlanSummary>,
    #[cfg(not(feature = "clearnc-compile"))]
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub multi_tool_plans: Vec<Value>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub auto_derived_ops: Vec<Value>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub referencing_plans: Vec<Value>,
    #[cfg(feature = "clearnc-compile")]
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub certification: Option<CertificationReport>,
    #[cfg(not(feature = "clearnc-compile"))]
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub certification: Option<Value>,
    pub estimated_cycle_seconds: Option<f64>,
    pub warnings: Vec<String>,
    pub errors: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cad_mesh: Option<CadMeshPayload>,
}

fn infer_process_family(
    override_opt: Option<ProcessOverride>,
    classified: Option<ProcessFamily>,
) -> &'static str {
    match override_opt.unwrap_or(ProcessOverride::Auto) {
        ProcessOverride::Lathe => "lathe",
        ProcessOverride::Mill3axis => "mill_3axis",
        ProcessOverride::Mill5axis => "mill_5axis",
        ProcessOverride::Auto => match classified {
            Some(ProcessFamily::MILL_5AXIS) => "mill_5axis",
            Some(ProcessFamily::TURNING) | Some(ProcessFamily::TURN_MILL) => "lathe",
            _ => "mill_3axis",
        },
    }
}

/// Execute the full pure-Rust `STEP bytes -> Classify -> Plan -> ClearNC -> Verified NC` pipeline.
pub fn step_to_nc(step_bytes: &[u8], req: &StepToNcRequest) -> Result<StepToNcResult> {
    if step_bytes.is_empty() {
        return Err(StepToNcError::InvalidRequest(
            "step_bytes must not be empty".to_string(),
        ));
    }

    let part_name = req
        .part_name
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .unwrap_or("part")
        .to_string();

    let session = StepSession::from_step_bytes(step_bytes, None, Some(&part_name))?;
    let classification = session.classify_family()?;
    let classification_summary = ClassificationSummary {
        status: classification.status.as_str().to_string(),
        family: classification.family.map(|f| f.as_str().to_string()),
        confidence: classification.confidence,
    };

    let effective_lathe_purpose = req
        .lathe_purpose
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .or_else(|| {
            req.provider_options
                .as_ref()
                .and_then(|o| o.get("lathe_purpose"))
                .and_then(Value::as_str)
                .map(str::trim)
                .filter(|s| !s.is_empty())
        })
        .or({
            #[cfg(target_arch = "wasm32")]
            {
                Some("quote")
            }
            #[cfg(not(target_arch = "wasm32"))]
            {
                None
            }
        });

    let target_process = infer_process_family(req.process_override, classification.family);

    if req.preview_only {
        let cad_mesh = build_cad_mesh(
            session.mfg_model(),
            req.mesh_deflection_mm,
            None,
            "raw_step",
            "raw_step_mm",
        )?;
        let default_material = match target_process {
            "lathe" => "EN8",
            "mill_5axis" => "AL6061-T6",
            _ => "AL6061-T6",
        };
        let default_controller = match target_process {
            "lathe" => "syntec_22ta",
            "mill_5axis" => "fanuc_5axis",
            _ => "mitsubishi_m80",
        };
        let material = req
            .material_grade
            .as_deref()
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .unwrap_or(default_material)
            .to_string();
        let controller = req
            .controller
            .as_deref()
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .unwrap_or(default_controller)
            .to_string();
        return Ok(StepToNcResult {
            ok: true,
            process_family: target_process.to_string(),
            part_name,
            material,
            controller,
            classification_summary,
            clearnc_source: String::new(),
            compiled_gcode: None,
            setups_nc: Vec::new(),
            tool_setup_gcode: None,
            source_map: None,
            validation: Value::Null,
            error_count: 0,
            warning_count: 0,
            optimization: None,
            tool_changes_saved: None,
            gcode_verification: None,
            replay_summary: None,
            geom_verify: None,
            simulation: None,
            process_health: None,
            setup_card: None,
            auto_defaults_audit: None,
            multi_tool_plans: Vec::new(),
            auto_derived_ops: Vec::new(),
            referencing_plans: Vec::new(),
            certification: None,
            estimated_cycle_seconds: None,
            warnings: Vec::new(),
            errors: Vec::new(),
            cad_mesh: Some(cad_mesh),
        });
    }

    let overrides = PresetOverrides {
        material_family: req.material_family.as_deref(),
        material_grade: req.material_grade.as_deref(),
        controller: req.controller.as_deref(),
        machine_profile: req.machine_profile.as_ref(),
        tools: req.tools.as_deref(),
        stock_override: req.stock_override.as_ref(),
        stock_allowance_mm: req.stock_allowance_mm,
        workholding: req.workholding.as_ref(),
        strict_owned_tools: req.strict_owned_tools,
        optional_stop: req.optional_stop.unwrap_or(false),
        lathe_purpose: effective_lathe_purpose,
    };

    match target_process {
        "lathe" => run_lathe_oneshot(
            &session,
            &part_name,
            classification_summary,
            &overrides,
            req,
        ),
        "mill_5axis" => run_mill5_oneshot(
            &session,
            &part_name,
            classification_summary,
            &overrides,
            req,
        ),
        _ => run_milling_oneshot(
            &session,
            &part_name,
            classification_summary,
            &overrides,
            req,
        ),
    }
}

#[cfg(all(feature = "clearnc-compile", not(target_arch = "wasm32")))]
struct TempDirGuard(std::path::PathBuf);

#[cfg(all(feature = "clearnc-compile", not(target_arch = "wasm32")))]
impl Drop for TempDirGuard {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

#[cfg(all(feature = "clearnc-compile", not(target_arch = "wasm32")))]
fn create_lathe_geom_temp_dir() -> Option<TempDirGuard> {
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let seq = COUNTER.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!(
        "d2cnc_lathe_geom_{}_{}",
        std::process::id(),
        seq
    ));
    std::fs::create_dir_all(&dir).ok()?;
    Some(TempDirGuard(dir))
}

#[cfg(feature = "clearnc-compile")]
fn collect_outcome_errors(
    outcome: &d2cnc_clearnc::clearnc_pipeline::ClearncCompileOutcome,
    geom_verify: Option<&ClearncGeomVerifyReport>,
) -> Vec<String> {
    let mut errors = Vec::new();
    if !outcome.ok {
        if let Some(diags) = outcome.validation.get("diagnostics").and_then(Value::as_array) {
            for d in diags {
                if d.get("severity")
                    .and_then(Value::as_str)
                    .is_some_and(|s| s.eq_ignore_ascii_case("error"))
                {
                    let code = d.get("code").and_then(Value::as_str).unwrap_or("ERR");
                    let msg = d.get("message").and_then(Value::as_str).unwrap_or("");
                    errors.push(format!("{code}: {msg}"));
                }
            }
        }
        if let Some(gv) = outcome.gcode_verification.as_ref() {
            if !gv.ok {
                for iss in &gv.issues {
                    if !errors.contains(iss) {
                        errors.push(iss.clone());
                    }
                }
            }
        }
        if let Some(rep) = outcome.replay.as_ref() {
            if !rep.ok {
                errors.extend(rep.problems.clone());
            }
        }
        if let Some(cert) = outcome.certification.as_ref() {
            if !cert.ok {
                for f in &cert.failures {
                    errors.push(format!(
                        "certify [{} L{}] {}: {}",
                        f.setup, f.line, f.code, f.message
                    ));
                }
            }
        }
    }
    if let Some(gv) = geom_verify {
        if !gv.overall_ok {
            for f in &gv.findings {
                if f.severity == FindingSeverity::Error {
                    errors.push(format!(
                        "geom_verify:{}:{}: {}",
                        f.category, f.code, f.message
                    ));
                }
            }
        }
    }
    errors
}

fn run_lathe_oneshot(
    session: &StepSession,
    part_name: &str,
    classification_summary: ClassificationSummary,
    overrides: &PresetOverrides<'_>,
    req: &StepToNcRequest,
) -> Result<StepToNcResult> {
    let lathe_req_map = build_lathe_request(overrides);
    let lathe_req_val = Value::Object(lathe_req_map.clone());
    #[cfg(all(feature = "clearnc-compile", not(target_arch = "wasm32")))]
    let legacy_nc_guard = if req.include_geom_verify {
        create_lathe_geom_temp_dir()
    } else {
        None
    };
    #[cfg(all(feature = "clearnc-compile", not(target_arch = "wasm32")))]
    let result_val = session.plan_lathe_with_output_dir(
        &lathe_req_map,
        legacy_nc_guard.as_ref().map(|g| g.0.as_path()),
    )?;
    #[cfg(not(all(feature = "clearnc-compile", not(target_arch = "wasm32"))))]
    let result_val = session.plan_lathe(&lathe_req_map)?;

    let verdict = result_val
        .get("verdict")
        .and_then(Value::as_str)
        .unwrap_or("unknown");
    let only_milling_handoff = result_val
        .get("blockers")
        .and_then(Value::as_array)
        .is_some_and(|arr| {
            !arr.is_empty()
                && arr.iter().all(|b| {
                    b.get("code").and_then(Value::as_str) == Some("milling_handoff_pending")
                })
        });
    if verdict != "verified" && !only_milling_handoff {
        let blocker = result_val
            .get("blockers")
            .and_then(Value::as_array)
            .and_then(|a| a.first())
            .map(|b| {
                let c = b.get("code").and_then(Value::as_str).unwrap_or("blocked");
                let m = b.get("message").and_then(Value::as_str).unwrap_or("");
                if m.is_empty() {
                    c.to_string()
                } else {
                    format!("{c}: {m}")
                }
            })
            .unwrap_or_else(|| format!("lathe verdict={verdict}"));
        return Err(StepToNcError::LathePlan(blocker));
    }

    let plan = translate_lathe_to_clearnc(&result_val, &lathe_req_val, part_name)?;
    let clearnc_source = render_lathe_clearnc(&plan);
    let controller = req
        .controller
        .clone()
        .unwrap_or_else(|| plan.controller.clone());

    let mut warnings = Vec::new();
    warnings.extend(plan.warnings.iter().cloned());
    if only_milling_handoff {
        warnings.push("Secondary milling handoff features exist beyond turning stage".to_string());
    }
    if let Some(changes) = result_val.get("part_changes").and_then(Value::as_array) {
        for ch in changes {
            if ch.get("kind").and_then(Value::as_str) == Some("thread_profile") {
                if let Some(note) = ch
                    .get("summary")
                    .or_else(|| ch.get("message"))
                    .or_else(|| ch.get("reason"))
                    .and_then(Value::as_str)
                {
                    warnings.push(format!("Thread profile normalized: {note}"));
                } else if let Some(desig) = ch.get("designation").and_then(Value::as_str) {
                    warnings.push(format!(
                        "Modeled thread matched to standard ISO profile {desig}"
                    ));
                }
            }
        }
    }

    let cad_mesh = if req.include_cad_mesh {
        let (frame, conv) = if plan.op1_transform.is_some() {
            ("op1_datum", "lathe_op1_spindle_z")
        } else {
            ("raw_step", "raw_step_mm")
        };
        Some(build_cad_mesh(
            session.mfg_model(),
            req.mesh_deflection_mm,
            plan.op1_transform,
            frame,
            conv,
        )?)
    } else {
        None
    };

    #[cfg(not(feature = "clearnc-compile"))]
    {
        return Ok(StepToNcResult {
            ok: true,
            process_family: "lathe".to_string(),
            part_name: part_name.to_string(),
            material: plan.material.clone(),
            controller,
            classification_summary,
            clearnc_source,
            compiled_gcode: None,
            setups_nc: Vec::new(),
            tool_setup_gcode: None,
            source_map: None,
            validation: Value::Null,
            error_count: 0,
            warning_count: warnings.len(),
            optimization: None,
            tool_changes_saved: None,
            gcode_verification: None,
            replay_summary: None,
            geom_verify: None,
            simulation: None,
            process_health: None,
            setup_card: None,
            auto_defaults_audit: None,
            multi_tool_plans: Vec::new(),
            auto_derived_ops: Vec::new(),
            referencing_plans: Vec::new(),
            certification: None,
            estimated_cycle_seconds: None,
            warnings,
            errors: Vec::new(),
            cad_mesh,
        });
    }

    #[cfg(feature = "clearnc-compile")]
    {
    let tooling_hash: HashMap<String, usize> = plan
        .tooling_map
        .iter()
        .map(|(k, &v)| (k.clone(), v))
        .collect();

    let mut lathe_post = req.lathe_post.clone().unwrap_or_default();
    if req.split_lathe_setups {
        lathe_post.split_setups = true;
    }

    let mut outcome = compile_and_verify(
        &clearnc_source,
        &CompileAndVerifyOptions {
            controller: Some(controller.clone()),
            tooling_map: Some(tooling_hash),
            tool_offsets: Some(plan.tool_offsets.clone()),
            program_number: req.program_number,
            optimize_tool_changes: Some(req.optimize_tool_changes.unwrap_or(false)),
            resolution: Some(
                req.resolution
                    .clone()
                    .unwrap_or_else(|| "standard".to_string()),
            ),
            mill3_post: req.mill3_post.clone().unwrap_or_default(),
            mill5_post: req.mill5_post.clone().unwrap_or_default(),
            lathe_post,
            tool_setup: req.tool_setup.clone().unwrap_or_default(),
            has_probe: req.has_probe,
            pickup_mode: req.pickup_mode.clone(),
            certify: req.certify,
            normalize_crlf: req.normalize_crlf,
        },
    );
    outcome.extend_warnings(plan.warnings.iter().cloned());

    let setups_nc = outcome
        .gcode
        .as_ref()
        .map(ordered_compiled_setup_nc)
        .unwrap_or_default();

    let geom_verify = if req.include_geom_verify && !setups_nc.is_empty() {
        let mut legacy_parts: Vec<String> = Vec::new();
        if let Some(progs) = result_val.get("programs").and_then(Value::as_array) {
            for p in progs {
                if let Some(inline_nc) = p
                    .get("nc")
                    .or_else(|| p.get("text"))
                    .and_then(Value::as_str)
                    .filter(|s| !s.trim().is_empty())
                {
                    legacy_parts.push(inline_nc.to_string());
                    continue;
                }
                #[cfg(not(target_arch = "wasm32"))]
                if let (Some(ref guard), Some(fname)) = (
                    &legacy_nc_guard,
                    p.get("file").and_then(Value::as_str),
                ) {
                    if let Ok(nc) = std::fs::read_to_string(guard.0.join(fname)) {
                        if !nc.trim().is_empty() {
                            legacy_parts.push(nc);
                        }
                    }
                }
            }
        }

        let clearnc_nc = setups_nc
            .iter()
            .map(|(_, nc)| nc.as_str())
            .collect::<Vec<_>>()
            .join("\n");
        // When legacy lathe NC was posted (full mode), run full ClearNC-vs-Legacy + target meridian
        // verification. When legacy NC was skipped (e.g. `lathe_purpose: "quote"` or wasm32 without
        // filesystem), still verify ClearNC NC directly against the target OD/ID meridian, curved
        // arc preservation, Op1/Op2 isolation, and ClearNC simulator.
        let legacy_nc = if !legacy_parts.is_empty() {
            legacy_parts.join("\n")
        } else {
            clearnc_nc.clone()
        };

        let expected_setup_count = result_val
            .get("programs")
            .and_then(Value::as_array)
            .map(Vec::len)
            .filter(|&n| n > 0)
            .unwrap_or_else(|| plan.setups.len().max(1));
        let legacy_estimated_seconds = result_val
            .get("programs")
            .and_then(Value::as_array)
            .map(|arr| {
                arr.iter()
                    .filter_map(|p| p.get("cycle_time_s").and_then(Value::as_f64))
                    .sum::<f64>()
            })
            .filter(|&s| s.is_finite() && s > 0.0);
        Some(verify_lathe_parity_and_geometry(
            &LatheGeomVerifyInput {
                legacy_nc,
                clearnc_nc,
                controller: outcome
                    .controller
                    .clone()
                    .unwrap_or_else(|| controller.clone()),
                bar_dia_mm: plan.bar_dia_mm,
                bar_length_mm: plan.bar_length_mm,
                expected_setup_count,
                tool_roles_by_station: build_lathe_tool_roles_by_station(&plan),
                tool_nose_radii_by_station: build_lathe_tool_nose_radii_by_station(&plan),
                target_outside_profile: extract_lathe_target_segments_with_plan(
                    &result_val,
                    &plan,
                    "outside",
                ),
                target_inside_profile: extract_lathe_target_segments_with_plan(
                    &result_val,
                    &plan,
                    "inside",
                ),
                clearnc_simulation: outcome.simulation.clone(),
                clearnc_estimated_seconds: outcome.estimated_cycle_seconds,
                legacy_estimated_seconds,
            },
            &GeomVerifyTolerances::default(),
        ))
    } else {
        None
    };

    // Reuse `outcome.simulation` from `compile_and_verify` instead of re-simulating from scratch;
    // only run standalone simulation if requested and compilation stopped before simulating.
    let simulation = outcome.simulation.clone().or_else(|| {
        req.include_simulation.then(|| {
            simulate_clearnc_source(
                &clearnc_source,
                Some(req.optimize_tool_changes.unwrap_or(false)),
                req.resolution.as_deref(),
            )
        })
    });

    let errors = collect_outcome_errors(&outcome, geom_verify.as_ref());
    let ok = outcome.ok && geom_verify.as_ref().is_none_or(|g| g.overall_ok);

    Ok(StepToNcResult {
        ok,
        process_family: "lathe".to_string(),
        part_name: part_name.to_string(),
        material: plan.material.clone(),
        controller,
        classification_summary,
        clearnc_source,
        compiled_gcode: outcome.gcode,
        setups_nc,
        tool_setup_gcode: outcome.tool_setup_gcode,
        source_map: outcome.source_map,
        validation: outcome.validation,
        error_count: outcome.error_count,
        warning_count: outcome.warning_count,
        optimization: outcome.optimization,
        tool_changes_saved: outcome.tool_changes_saved,
        gcode_verification: outcome.gcode_verification,
        replay_summary: outcome.replay,
        geom_verify,
        simulation,
        process_health: outcome.process_health,
        setup_card: outcome.setup_card,
        auto_defaults_audit: outcome.auto_defaults_audit,
        multi_tool_plans: outcome.multi_tool_plans,
        auto_derived_ops: outcome.auto_derived_ops,
        referencing_plans: outcome.referencing_plans,
        certification: outcome.certification,
        estimated_cycle_seconds: outcome.estimated_cycle_seconds,
        warnings,
        errors,
        cad_mesh,
    })
    }
}

fn run_milling_oneshot(
    session: &StepSession,
    part_name: &str,
    classification_summary: ClassificationSummary,
    overrides: &PresetOverrides<'_>,
    req: &StepToNcRequest,
) -> Result<StepToNcResult> {
    let setup = build_milling_setup(overrides);
    let tool_dias = setup.tool_diameters.clone();
    let mut cfg = MillingPlanConfig::new(setup);
    cfg.allow_3axis_best_effort = req
        .provider_options
        .as_ref()
        .and_then(|o| o.get("allow_3axis_best_effort"))
        .and_then(Value::as_bool)
        .unwrap_or(false);
    if let Some(ref threads) = req.threads {
        cfg.threads = threads.clone();
    }
    let planned = session.plan_milling(&cfg)?;
    // Align raw STEP B-Rep contours into `d2cnc-milling-cam`'s centered `part_mm` coordinate
    // frame so non-origin-centered STEP files lower pockets, cutouts, slots, and bosses to
    // native ClearNC `pocket` / `rest_pocket` / `profile_*` ops with exact B-Rep arcs.
    let bridge = match session.raw_part_center_mm() {
        Some(c) => session.clearnc_mfg_bridge().translated([-c[0], -c[1], -c[2]]),
        None => session.clearnc_mfg_bridge(),
    };
    let plan = translate_milling_to_clearnc(
        &planned.program,
        part_name,
        &planned.state,
        &planned.posted,
        Some(&bridge),
    )?;
    let clearnc_source = render_milling_clearnc(&plan);
    let controller = req
        .controller
        .clone()
        .unwrap_or_else(|| plan.controller.clone());

    // Surface any skipped / failed milling operations (e.g. deep walls exceeding owned tool flute
    // reach) as explicit warnings instead of silently omitting those features from the program.
    let mut warnings = Vec::new();
    if let Some(ops) = planned.program.get("operations").and_then(Value::as_array) {
        for op in ops {
            let status = op.get("status").and_then(Value::as_str).unwrap_or("");
            if status != "ready" && status != "ok" && !status.is_empty() {
                let op_id = op.get("id").and_then(Value::as_str).unwrap_or("op");
                let label = op.get("label").and_then(Value::as_str).unwrap_or(op_id);
                let reason = op
                    .get("reason")
                    .and_then(Value::as_str)
                    .filter(|s| !s.trim().is_empty())
                    .unwrap_or("Operation could not be planned with the current tool crib");
                warnings.push(format!("Skipped {op_id} ({label}): {reason}"));
            }
            warnings.extend(drilled_under_size_warnings(op));
        }
    }
    warnings.extend(collect_finished_part_check_warnings(
        &planned.program,
        &planned.posted,
    ));

    let cad_mesh = if req.include_cad_mesh {
        let (frame, conv) = if plan.op1_transform.is_some() {
            ("op1_datum", "mill_op1_workpiece")
        } else {
            ("raw_step", "raw_step_mm")
        };
        // Milling `plan.op1_transform` maps part-centered coordinates `p_centered = p_raw - c_raw`
        // into ClearNC Op 1 stock coordinates (`p_op1 = R * (p_raw - c_raw) + t`).
        // Fold `-R * c_raw` into the translation column so raw STEP B-Rep vertices exported with
        // non-zero CAD origins (e.g. corner at (0,0,0)) align 1:1 with Op 1 machined stock!
        let aligned_op1_transform = plan.op1_transform.map(|mut m| {
            if let Some(c) = session.raw_part_center_mm() {
                for row in 0..3 {
                    m[row][3] -= m[row][0] * c[0] + m[row][1] * c[1] + m[row][2] * c[2];
                }
            }
            m
        });
        Some(build_cad_mesh(
            session.mfg_model(),
            req.mesh_deflection_mm,
            aligned_op1_transform,
            frame,
            conv,
        )?)
    } else {
        None
    };

    #[cfg(not(feature = "clearnc-compile"))]
    {
        let _ = tool_dias;
        return Ok(StepToNcResult {
            ok: true,
            process_family: "mill_3axis".to_string(),
            part_name: part_name.to_string(),
            material: plan.material.clone(),
            controller,
            classification_summary,
            clearnc_source,
            compiled_gcode: None,
            setups_nc: Vec::new(),
            tool_setup_gcode: None,
            source_map: None,
            validation: Value::Null,
            error_count: 0,
            warning_count: warnings.len(),
            optimization: None,
            tool_changes_saved: None,
            gcode_verification: None,
            replay_summary: None,
            geom_verify: None,
            simulation: None,
            process_health: None,
            setup_card: None,
            auto_defaults_audit: None,
            multi_tool_plans: Vec::new(),
            auto_derived_ops: Vec::new(),
            referencing_plans: Vec::new(),
            certification: None,
            estimated_cycle_seconds: None,
            warnings,
            errors: Vec::new(),
            cad_mesh,
        });
    }

    #[cfg(feature = "clearnc-compile")]
    {
    let tooling_hash: HashMap<String, usize> = plan
        .tooling_map
        .iter()
        .map(|(k, &v)| (k.clone(), v))
        .collect();

    let mut mill3_post = req.mill3_post.clone().unwrap_or_default();
    if req.optional_stop == Some(true) {
        mill3_post.optional_stop_on_tool_change = true;
    }

    let outcome = compile_and_verify(
        &clearnc_source,
        &CompileAndVerifyOptions {
            controller: Some(controller.clone()),
            tooling_map: Some(tooling_hash),
            tool_offsets: Some(plan.tool_offsets.clone()),
            program_number: req.program_number,
            optimize_tool_changes: Some(req.optimize_tool_changes.unwrap_or(false)),
            resolution: Some(
                req.resolution
                    .clone()
                    .unwrap_or_else(|| "standard".to_string()),
            ),
            mill3_post,
            mill5_post: req.mill5_post.clone().unwrap_or_default(),
            lathe_post: req.lathe_post.clone().unwrap_or_default(),
            tool_setup: req.tool_setup.clone().unwrap_or_default(),
            has_probe: req.has_probe,
            pickup_mode: req.pickup_mode.clone(),
            certify: req.certify,
            normalize_crlf: req.normalize_crlf,
        },
    );

    let setups_nc = outcome
        .gcode
        .as_ref()
        .map(ordered_compiled_setup_nc)
        .unwrap_or_default();

    let geom_verify = if req.include_geom_verify && !setups_nc.is_empty() {
        let legacy_setups_nc: Vec<(String, String)> = planned
            .posted
            .get("setups")
            .and_then(Value::as_array)
            .map(|arr| {
                arr.iter()
                    .enumerate()
                    .filter_map(|(i, s)| {
                        let nc = s
                            .get("nc")
                            .or_else(|| s.get("text"))
                            .and_then(Value::as_str)?;
                        let name = s
                            .get("name")
                            .or_else(|| s.get("title"))
                            .and_then(Value::as_str)
                            .map(str::to_string)
                            .unwrap_or_else(|| format!("Setup {}", i + 1));
                        Some((name, nc.to_string()))
                    })
                    .collect()
            })
            .unwrap_or_default();

        if !legacy_setups_nc.is_empty() {
            Some(verify_milling_parity_and_geometry(
                &MillingGeomVerifyInput {
                    legacy_setups_nc,
                    clearnc_setups_nc: setups_nc.clone(),
                    tool_diameters_mm: tool_dias,
                    stock_size_mm: Some(plan.stock_size_mm),
                    target_part_bounds: extract_milling_target_bounds(&planned.program),
                    clearnc_simulation: outcome.simulation.clone(),
                    clearnc_estimated_seconds: outcome.estimated_cycle_seconds,
                    legacy_estimated_seconds: None,
                },
                &GeomVerifyTolerances::default(),
            ))
        } else {
            None
        }
    } else {
        None
    };

    // Reuse `outcome.simulation` from `compile_and_verify` instead of re-simulating from scratch;
    // only run standalone simulation if requested and compilation stopped before simulating.
    let simulation = outcome.simulation.clone().or_else(|| {
        req.include_simulation.then(|| {
            simulate_clearnc_source(
                &clearnc_source,
                Some(req.optimize_tool_changes.unwrap_or(false)),
                req.resolution.as_deref(),
            )
        })
    });

    let errors = collect_outcome_errors(&outcome, geom_verify.as_ref());

    Ok(StepToNcResult {
        ok: outcome.ok && geom_verify.as_ref().is_none_or(|g| g.overall_ok),
        process_family: "mill_3axis".to_string(),
        part_name: part_name.to_string(),
        material: plan.material.clone(),
        controller,
        classification_summary,
        clearnc_source,
        compiled_gcode: outcome.gcode,
        setups_nc,
        tool_setup_gcode: outcome.tool_setup_gcode,
        source_map: outcome.source_map,
        validation: outcome.validation,
        error_count: outcome.error_count,
        warning_count: outcome.warning_count,
        optimization: outcome.optimization,
        tool_changes_saved: outcome.tool_changes_saved,
        gcode_verification: outcome.gcode_verification,
        replay_summary: outcome.replay,
        geom_verify,
        simulation,
        process_health: outcome.process_health,
        setup_card: outcome.setup_card,
        auto_defaults_audit: outcome.auto_defaults_audit,
        multi_tool_plans: outcome.multi_tool_plans,
        auto_derived_ops: outcome.auto_derived_ops,
        referencing_plans: outcome.referencing_plans,
        certification: outcome.certification,
        estimated_cycle_seconds: outcome.estimated_cycle_seconds,
        warnings,
        errors,
        cad_mesh,
    })
    }
}

fn run_mill5_oneshot(
    session: &StepSession,
    part_name: &str,
    classification_summary: ClassificationSummary,
    overrides: &PresetOverrides<'_>,
    req: &StepToNcRequest,
) -> Result<StepToNcResult> {
    let setup = build_mill5_setup(overrides);
    let mut cfg = Mill5PlanConfig::new(setup);
    if let Some(opts) = req.provider_options.as_ref().and_then(Value::as_object) {
        if let Some(sc) = opts
            .get("scallop_height_mm")
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite() && *v > 0.0)
        {
            cfg.scallop_height_mm = sc;
        }
        if let Some(en) = opts.get("enable_simultaneous_5x").and_then(Value::as_bool) {
            cfg.enable_simultaneous_5x = en;
        }
        if let Some(mw) = opts
            .get("max_workplanes")
            .and_then(Value::as_u64)
            .filter(|&n| n > 0)
        {
            cfg.max_workplanes = mw as usize;
        }
        if let Some(mm) = opts
            .get("max_simultaneous_moves")
            .and_then(Value::as_u64)
            .filter(|&n| n > 0)
        {
            cfg.max_simultaneous_moves = mm as usize;
        }
    }

    let planned = session.plan_mill5(&cfg)?;
    let plan = translate_mill5_to_clearnc(&planned.plan, part_name)?;
    let clearnc_source = render_mill5_clearnc(&plan);
    let controller = req
        .controller
        .clone()
        .unwrap_or_else(|| plan.controller.clone());

    let cad_mesh = if req.include_cad_mesh {
        Some(build_cad_mesh(
            session.mfg_model(),
            req.mesh_deflection_mm,
            Some(plan.op1_transform),
            "op1_datum",
            "mill5_op1_workpiece",
        )?)
    } else {
        None
    };

    #[cfg(not(feature = "clearnc-compile"))]
    {
        let warnings = plan.warnings.clone();
        return Ok(StepToNcResult {
            ok: true,
            process_family: "mill_5axis".to_string(),
            part_name: part_name.to_string(),
            material: plan.material.clone(),
            controller,
            classification_summary,
            clearnc_source,
            compiled_gcode: None,
            setups_nc: Vec::new(),
            tool_setup_gcode: None,
            source_map: None,
            validation: Value::Null,
            error_count: 0,
            warning_count: warnings.len(),
            optimization: None,
            tool_changes_saved: None,
            gcode_verification: None,
            replay_summary: None,
            geom_verify: None,
            simulation: None,
            process_health: None,
            setup_card: None,
            auto_defaults_audit: None,
            multi_tool_plans: Vec::new(),
            auto_derived_ops: Vec::new(),
            referencing_plans: Vec::new(),
            certification: None,
            estimated_cycle_seconds: None,
            warnings,
            errors: Vec::new(),
            cad_mesh,
        });
    }

    #[cfg(feature = "clearnc-compile")]
    {
        let tooling_hash: HashMap<String, usize> = plan
            .tooling_map
            .iter()
            .map(|(k, &v)| (k.clone(), v))
            .collect();

        let mill5_post = req.mill5_post.clone().unwrap_or_default();

        let mut outcome = compile_and_verify(
            &clearnc_source,
            &CompileAndVerifyOptions {
                controller: Some(controller.clone()),
                tooling_map: Some(tooling_hash),
                tool_offsets: Some(plan.tool_offsets.clone()),
                program_number: req.program_number,
                optimize_tool_changes: Some(req.optimize_tool_changes.unwrap_or(true)),
                resolution: Some(
                    req.resolution
                        .clone()
                        .unwrap_or_else(|| "standard".to_string()),
                ),
                mill3_post: req.mill3_post.clone().unwrap_or_default(),
                mill5_post,
                lathe_post: req.lathe_post.clone().unwrap_or_default(),
                tool_setup: req.tool_setup.clone().unwrap_or_default(),
                has_probe: req.has_probe,
                pickup_mode: req.pickup_mode.clone(),
                certify: req.certify,
                normalize_crlf: req.normalize_crlf,
            },
        );
        outcome.extend_warnings(plan.warnings.iter().cloned());

        let setups_nc = outcome
            .gcode
            .as_ref()
            .map(ordered_compiled_setup_nc)
            .unwrap_or_default();

        let geom_verify = if req.include_geom_verify && !setups_nc.is_empty() {
            let expected_tools: Vec<usize> = plan.tooling_map.values().copied().collect();
            let expected_work_plane_count = plan
                .work_planes
                .iter()
                .filter(|wp| {
                    !wp.operations.is_empty()
                        && !(wp.is_top_plane
                            && wp.tilt_a_deg.abs() <= 1e-3
                            && wp.tilt_b_deg.abs() <= 1e-3
                            && wp.rotate_c_deg.abs() <= 1e-3
                            && wp.origin_mm[0].abs() <= 1e-3
                            && wp.origin_mm[1].abs() <= 1e-3
                            && wp.origin_mm[2].abs() <= 1e-3)
                })
                .count();
            let pb = plan.part_bounds_op1_mm;
            let target_part_bounds = Some(AxisBounds3D {
                x_min: pb[0][0],
                x_max: pb[1][0],
                y_min: pb[0][1],
                y_max: pb[1][1],
                z_min: pb[0][2],
                z_max: pb[1][2],
            });
            let [sx, sy, sz] = plan.stock.bounding_size_mm();
            let stock_bounds = Some(AxisBounds3D {
                x_min: -0.5 * sx,
                x_max: 0.5 * sx,
                y_min: -0.5 * sy,
                y_max: 0.5 * sy,
                z_min: -sz,
                z_max: 0.0,
            });
            Some(verify_mill5_geometry(
                &Mill5GeomVerifyInput {
                    clearnc_setups_nc: setups_nc.clone(),
                    controller: Some(
                        outcome
                            .controller
                            .clone()
                            .unwrap_or_else(|| controller.clone()),
                    ),
                    clearnc_simulation: outcome.simulation.clone(),
                    expected_tools,
                    expected_work_plane_count,
                    expect_rtcp: !plan.simultaneous_ops.is_empty(),
                    target_part_bounds,
                    stock_bounds,
                    clearnc_estimated_seconds: outcome.estimated_cycle_seconds,
                },
                &GeomVerifyTolerances::default(),
            ))
        } else {
            None
        };

        let simulation = outcome.simulation.clone().or_else(|| {
            req.include_simulation.then(|| {
                simulate_clearnc_source(
                    &clearnc_source,
                    Some(req.optimize_tool_changes.unwrap_or(true)),
                    req.resolution.as_deref(),
                )
            })
        });

        let errors = collect_outcome_errors(&outcome, geom_verify.as_ref());
        let ok = outcome.ok && geom_verify.as_ref().is_none_or(|g| g.overall_ok);

        Ok(StepToNcResult {
            ok,
            process_family: "mill_5axis".to_string(),
            part_name: part_name.to_string(),
            material: plan.material.clone(),
            controller: outcome.controller.unwrap_or(controller),
            classification_summary,
            clearnc_source,
            compiled_gcode: outcome.gcode,
            setups_nc,
            tool_setup_gcode: outcome.tool_setup_gcode,
            source_map: outcome.source_map,
            validation: outcome.validation,
            error_count: outcome.error_count,
            warning_count: outcome.warning_count,
            optimization: outcome.optimization,
            tool_changes_saved: outcome.tool_changes_saved,
            gcode_verification: outcome.gcode_verification,
            replay_summary: outcome.replay,
            geom_verify,
            simulation,
            process_health: outcome.process_health,
            setup_card: outcome.setup_card,
            auto_defaults_audit: outcome.auto_defaults_audit,
            multi_tool_plans: outcome.multi_tool_plans,
            auto_derived_ops: outcome.auto_derived_ops,
            referencing_plans: outcome.referencing_plans,
            certification: outcome.certification,
            estimated_cycle_seconds: outcome.estimated_cycle_seconds,
            warnings: outcome.warnings,
            errors,
            cad_mesh,
        })
    }
}

/// One warning for each hole that a drill a little under its drawn size makes, with the tolerance that accepts it.
pub(crate) fn drilled_under_size_warnings(op: &Value) -> Vec<String> {
    let op_id = op.get("id").and_then(Value::as_str).unwrap_or("op");
    let holes = op
        .get("params")
        .and_then(|p| p.get("holes"))
        .and_then(Value::as_array);
    holes
        .into_iter()
        .flatten()
        .filter_map(|hole| {
            let number = |key: &str| hole.get(key).and_then(Value::as_f64);
            let (drawn, drilled, tolerance) = (
                number("hole_diameter")?,
                number("diameter")?,
                number("size_tolerance_mm")?,
            );
            let id = hole.get("id").and_then(Value::as_str).unwrap_or("hole");
            Some(format!(
                "{op_id}: hole {id} is drawn D{drawn} mm and drilled D{drilled} mm. No owned tool makes the exact size; \
                 the general tolerance of the hole is +/-{tolerance} mm."
            ))
        })
        .collect()
}

/// Inspect milling's finished-part geometric verification (`finished_part_check` /
/// `program_check.stock_vs_step` / `posted.checks.stock_vs_step`) and surface clear,
/// actionable warnings whenever it reports `not_checked`, `fail`, or `0 faces` checked.
pub(crate) fn collect_finished_part_check_warnings(program: &Value, posted: &Value) -> Vec<String> {
    let mut warnings = Vec::new();
    let check = program
        .get("finished_part_check")
        .filter(|v| v.is_object())
        .or_else(|| {
            program
                .get("program_check")
                .and_then(|pc| pc.get("stock_vs_step"))
                .filter(|v| v.is_object())
        })
        .or_else(|| {
            posted
                .get("checks")
                .and_then(|c| c.get("stock_vs_step"))
                .filter(|v| v.is_object())
        });
    let Some(check_obj) = check else {
        return warnings;
    };

    let result_str = check_obj
        .get("result")
        .or_else(|| check_obj.get("status"))
        .and_then(Value::as_str)
        .map(|s| s.trim().to_ascii_lowercase())
        .unwrap_or_default();
    let reason = check_obj
        .get("reason")
        .and_then(Value::as_str)
        .map(str::trim)
        .filter(|s| !s.is_empty());

    match result_str.as_str() {
        "not_checked" => {
            let detail = reason.unwrap_or("finished-part geometric comparison did not run");
            warnings.push(format!(
                "Finished-part check was not_checked: {detail}. Verify stock alignment, toolpaths, and ClearNC simulation before cutting."
            ));
        }
        "fail" | "failed" => {
            let detail = reason.unwrap_or("finished-part geometric comparison detected gouge or uncut material");
            warnings.push(format!(
                "Finished-part check failed: {detail}. Inspect toolpaths and simulated geometry before running on machine."
            ));
        }
        _ => {}
    }

    let faces_checked = check_obj
        .get("faces")
        .and_then(Value::as_u64)
        .or_else(|| {
            check_obj
                .get("left")
                .and_then(|l| l.get("faces"))
                .and_then(Value::as_u64)
        });
    if faces_checked == Some(0) && result_str != "not_checked" {
        warnings.push(
            "Finished-part check inspected 0 faces (no machined STEP faces matched the program record); verify finished geometry with ClearNC simulation."
                .to_string(),
        );
    }

    warnings
}

/// Evaluate raw STEP bytes + UTF-8 JSON [`StepToNcRequest`] into UTF-8 JSON [`StepToNcResult`].
pub fn eval_step_to_nc_bytes(step_bytes: &[u8], req_json: &[u8]) -> std::result::Result<Vec<u8>, String> {
    let req: StepToNcRequest = if req_json.is_empty() {
        StepToNcRequest::default()
    } else {
        serde_json::from_slice(req_json)
            .map_err(|e| format!("Invalid StepToNcRequest JSON: {e}"))?
    };
    let result = step_to_nc(step_bytes, &req).map_err(|e| e.to_string())?;
    serde_json::to_vec(&result).map_err(|e| format!("StepToNcResult serialization failed: {e}"))
}

/// Strip any internal crate/engine identifiers or filesystem paths from public error messages.
pub fn sanitize_public_error(msg: &str) -> String {
    let mut out = msg.to_string();
    for (needle, replacement) in [
        ("design2order", "provider"),
        ("Design2Order", "provider"),
        ("DESIGN2ORDER", "provider"),
        ("solidcore", "geometry kernel"),
        ("SolidCore", "geometry kernel"),
        ("SOLIDCORE", "geometry kernel"),
        ("d2o_", ""),
        ("d2o-", ""),
        ("D2O_", ""),
        ("D2O", "CAM"),
        ("d2o", "cam"),
        ("sc_occ", "brep"),
        ("sc-occ", "brep"),
    ] {
        if out.contains(needle) {
            out = out.replace(needle, replacement);
        }
    }
    out
}

/// Convenience error envelope JSON matching `clearnc.wasm`.
pub fn error_envelope_json(msg: &str) -> Vec<u8> {
    let clean = sanitize_public_error(msg);
    serde_json::to_vec(&json!({ "ok": false, "error": clean }))
        .unwrap_or_else(|_| b"{\"ok\":false,\"error\":\"serialization_failed\"}".to_vec())
}

#[cfg(all(test, feature = "clearnc-compile"))]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn examples_dir() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/step")
    }

    #[test]
    fn oneshot_lathe_geom_verify_and_v027_shop_floor_outputs() {
        let step_bytes = std::fs::read(examples_dir().join("stepped_shaft_20_14.step"))
            .expect("read stepped_shaft_20_14.step");
        let res = step_to_nc(
            &step_bytes,
            &StepToNcRequest {
                part_name: Some("stepped_shaft_v027".into()),
                material_family: Some("steel".into()),
                material_grade: Some("EN8".into()),
                controller: Some("syntec_22ta".into()),
                lathe_purpose: Some("quote".into()),
                include_geom_verify: true,
                include_simulation: true,
                tool_setup: Some(ToolSetupOptions {
                    include_all_tools: true,
                    ..Default::default()
                }),
                certify: true,
                normalize_crlf: true,
                ..Default::default()
            },
        )
        .expect("lathe oneshot");
        assert!(res.ok, "lathe oneshot failed: {:?}", res.errors);
        assert!(
            res.geom_verify.as_ref().is_some_and(|g| g.overall_ok),
            "expected lathe geom_verify overall_ok=true: {:?}",
            res.geom_verify
        );
        assert!(res.process_health.is_some(), "expected process_health");
        assert!(res.setup_card.is_some(), "expected setup_card");
        assert!(res.auto_defaults_audit.is_some(), "expected auto_defaults_audit");
        assert!(res.tool_setup_gcode.is_some(), "expected tool_setup_gcode");
        assert!(
            res.certification.as_ref().is_some_and(|c| c.ok),
            "expected certification ok: {:?}",
            res.certification
        );
        assert!(res.simulation.is_some(), "expected reused simulation");
    }

    #[test]
    fn oneshot_milling_prove_mode_target_bounds_and_v027_outputs() {
        let step_bytes = std::fs::read(examples_dir().join("hard_jaw_pocket_plate.step"))
            .expect("read hard_jaw_pocket_plate.step");
        let mut mill3_post = Mill3PostOptions::default();
        mill3_post.prove_mode = true;
        mill3_post.safe_restart_blocks = true;
        let res = step_to_nc(
            &step_bytes,
            &StepToNcRequest {
                part_name: Some("pocket_plate_v027".into()),
                material_family: Some("aluminum".into()),
                material_grade: Some("AL6061-T6".into()),
                controller: Some("mitsubishi_m80".into()),
                include_geom_verify: true,
                mill3_post: Some(mill3_post),
                tool_setup: Some(ToolSetupOptions {
                    include_all_tools: true,
                    ..Default::default()
                }),
                certify: true,
                ..Default::default()
            },
        )
        .expect("milling oneshot");
        assert!(res.ok, "milling oneshot failed: {:?}", res.errors);
        assert!(
            res.geom_verify.as_ref().is_some_and(|g| g.overall_ok),
            "expected milling geom_verify overall_ok=true: {:?}",
            res.geom_verify
        );
        assert!(res.process_health.is_some(), "expected process_health");
        assert!(res.setup_card.is_some(), "expected setup_card");
        assert!(res.auto_defaults_audit.is_some(), "expected auto_defaults_audit");
        assert!(res.tool_setup_gcode.is_some(), "expected tool_setup_gcode");
        assert!(
            res.certification.as_ref().is_some_and(|c| c.ok),
            "expected certification ok: {:?}",
            res.certification
        );
    }

    /// The plate has D6 holes. The shop has one drill, of `drill_mm`.
    fn plate_with_drill(drill_mm: f64, threads: Option<Vec<Value>>) -> Result<StepToNcResult> {
        let tool = |pocket: u32, id: &str, category: &str, d: f64, flute: f64, centre: bool| {
            json!({"pocket": pocket, "tool_number": pocket, "length_offset_number": pocket, "assembly_id": id,
                   "diameter_offset_number": pocket, "name": id, "category": category, "diameter_mm": d,
                   "flute_length_mm": flute, "reach_mm": flute + 15.0, "flutes": 4, "tool_material": "carbide",
                   "shank_diameter_mm": d, "holder_diameter_mm": 34.0, "center_cutting": centre})
        };
        let step_bytes = std::fs::read(examples_dir().join("hard_jaw_pocket_plate.step")).unwrap();
        step_to_nc(
            &step_bytes,
            &StepToNcRequest {
                part_name: Some("plate".into()),
                material_family: Some("steel".into()),
                material_grade: Some("EN8".into()),
                controller: Some("mitsubishi_m80".into()),
                strict_owned_tools: true,
                tools: Some(vec![
                    tool(1, "FM50", "face_mill", 50.0, 15.0, false),
                    tool(2, "EM12", "end_mill", 12.0, 30.0, true),
                    tool(3, "EM8", "end_mill", 8.0, 25.0, true),
                    tool(4, "DRILL", "drill_bit", drill_mm, 60.0, true),
                ]),
                threads,
                ..Default::default()
            },
        )
    }

    #[test]
    fn a_drill_a_little_under_the_hole_is_used_and_reported() {
        let exact = plate_with_drill(6.0, None).unwrap();
        assert!(exact.ok, "{:?}", exact.errors);
        assert!(
            !exact.warnings.iter().any(|w| w.contains("is drawn")),
            "{:?}",
            exact.warnings
        );

        // The general tolerance of a D6 hole is +/-0.1 mm (ISO 2768-m).
        let near = plate_with_drill(5.95, None).unwrap();
        assert!(near.ok, "{:?}", near.errors);
        let notes: Vec<&String> = near
            .warnings
            .iter()
            .filter(|w| w.contains("is drawn D6 mm"))
            .collect();
        assert!(!notes.is_empty(), "{:?}", near.warnings);
        assert!(
            notes
                .iter()
                .all(|w| w.contains("drilled D5.95 mm") && w.contains("+/-0.1 mm")),
            "{notes:?}"
        );
        assert!(
            !near
                .warnings
                .iter()
                .any(|w| w.contains("Finished-part check failed")),
            "{:?}",
            near.warnings
        );
    }

    #[test]
    fn a_drill_outside_the_tolerance_or_over_the_size_is_refused() {
        for drill in [5.85, 6.05] {
            let error = match plate_with_drill(drill, None) {
                Err(error) => error.to_string(),
                Ok(made) => panic!("D{drill} made the D6 holes: {:?}", made.warnings),
            };
            assert!(error.contains("No planned tool"), "D{drill}: {error}");
        }
    }

    #[test]
    fn finished_part_check_warnings_surface_not_checked_fail_and_zero_faces() {
        // 1. not_checked via program_check.stock_vs_step
        let w_nc = collect_finished_part_check_warnings(
            &json!({
                "program_check": {
                    "stock_vs_step": {
                        "result": "not_checked",
                        "reason": "The part solid is not inside the stock of the milling plan."
                    }
                }
            }),
            &json!({}),
        );
        assert_eq!(w_nc.len(), 1, "expected 1 warning for not_checked: {w_nc:?}");
        assert!(w_nc[0].contains("not_checked") && w_nc[0].contains("not inside the stock"));

        // 2. fail via finished_part_check
        let w_fail = collect_finished_part_check_warnings(
            &json!({
                "finished_part_check": {
                    "result": "fail",
                    "reason": "Material stays on face F12 (42 points more than 0.2 mm from a cut)."
                }
            }),
            &json!({}),
        );
        assert_eq!(w_fail.len(), 1, "expected 1 warning for fail: {w_fail:?}");
        assert!(w_fail[0].contains("failed") && w_fail[0].contains("face F12"));

        // 3. pass with 0 faces checked via posted.checks.stock_vs_step
        let w_zero = collect_finished_part_check_warnings(
            &json!({}),
            &json!({
                "checks": {
                    "stock_vs_step": {
                        "result": "pass",
                        "left": { "faces": 0, "points": 0 }
                    }
                }
            }),
        );
        assert_eq!(w_zero.len(), 1, "expected 1 warning for 0 faces: {w_zero:?}");
        assert!(w_zero[0].contains("0 faces"));

        // 4. Clean pass with >0 faces produces zero warnings
        let w_ok = collect_finished_part_check_warnings(
            &json!({
                "program_check": {
                    "stock_vs_step": {
                        "result": "pass",
                        "left": { "faces": 18, "points": 0 }
                    }
                }
            }),
            &json!({}),
        );
        assert!(w_ok.is_empty(), "expected zero warnings on clean pass: {w_ok:?}");
    }

    #[test]
    fn oneshot_lathe_accepts_clearnc_studio_11_station_starter_turret() {
        // Reproduces ClearNC Studio's Metric CNC Lathe Starter Turret (`tool_number: 1..11`)
        // which previously failed with `invalid_request: CAM turret station numbers must be unique
        // integers within the machine turret range` when `machine.turret.stations` defaulted to 8.
        let studio_starter_turret = vec![
            json!({ "tool_number": 1,  "assembly_id": "OD-CNMG",  "name": "OD Rough CNMG 120408", "type": "od_turn", "nose_rad": 0.8 }),
            json!({ "tool_number": 2,  "assembly_id": "OD-DNMG",  "name": "OD Finish DNMG 110404", "type": "od_turn", "nose_rad": 0.4 }),
            json!({ "tool_number": 3,  "assembly_id": "OD-VNMG",  "name": "OD Profile VNMG 160404", "type": "od_turn", "nose_rad": 0.4 }),
            json!({ "tool_number": 4,  "assembly_id": "ID-CCMT",  "name": "ID Boring Bar S16Q-SCLCR09", "type": "id_bore", "nose_rad": 0.4 }),
            json!({ "tool_number": 5,  "assembly_id": "GROOVE-3", "name": "OD Groove 3mm", "type": "od_groove", "blade_width_mm": 3.0 }),
            json!({ "tool_number": 6,  "assembly_id": "THR-EXT",  "name": "OD Thread 60deg", "type": "od_thread" }),
            json!({ "tool_number": 7,  "assembly_id": "CD-3",     "name": "Center Drill #3", "type": "center_drill", "dia_mm": 3.15 }),
            json!({ "tool_number": 8,  "assembly_id": "DR-10",    "name": "Twist Drill 10mm", "type": "twist_drill", "dia_mm": 10.0 }),
            json!({ "tool_number": 9,  "assembly_id": "TAP-M10",  "name": "Rigid Tap M10x1.5", "type": "tap", "dia_mm": 10.0 }),
            json!({ "tool_number": 10, "assembly_id": "PART-3",   "name": "Part-Off Blade 3mm", "type": "part_off", "blade_width_mm": 3.0 }),
            json!({ "tool_number": 11, "assembly_id": "UDR-16",   "name": "Indexable U-Drill 16mm", "type": "u_drill", "dia_mm": 16.0 }),
        ];

        // 1. Verify `build_lathe_request` explicitly sets `machine.turret.stations >= 12`.
        let req_map = build_lathe_request(&PresetOverrides {
            material_family: Some("steel"),
            material_grade: Some("EN8"),
            controller: Some("syntec_22ta"),
            tools: Some(&studio_starter_turret),
            ..Default::default()
        });
        let turret_stations = req_map
            .get("machine")
            .and_then(|m| m.get("turret"))
            .and_then(|t| t.get("stations"))
            .and_then(Value::as_i64);
        assert!(
            turret_stations.is_some_and(|n| n >= 12),
            "expected machine.turret.stations >= 12, got {turret_stations:?}"
        );

        // 2. Verify full `step_to_nc` succeeds cleanly with zero errors on `stepped_shaft_20_14.step`.
        let step_bytes = std::fs::read(examples_dir().join("stepped_shaft_20_14.step"))
            .expect("read stepped_shaft_20_14.step");
        let res = step_to_nc(
            &step_bytes,
            &StepToNcRequest {
                part_name: Some("studio_starter_turret_shaft".into()),
                material_family: Some("steel".into()),
                material_grade: Some("EN8".into()),
                controller: Some("syntec_22ta".into()),
                tools: Some(studio_starter_turret),
                strict_owned_tools: false,
                lathe_purpose: Some("quote".into()),
                ..Default::default()
            },
        )
        .expect("lathe oneshot with Studio 11-station starter turret");
        assert!(
            res.ok && res.errors.is_empty(),
            "expected Studio 11-station starter turret to succeed with 0 errors, got ok={} errors={:?}",
            res.ok,
            res.errors
        );
    }
}
