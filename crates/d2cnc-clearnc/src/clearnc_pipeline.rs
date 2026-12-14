//! Direct Full-Replacement ClearNC Release Pipeline for D2O 3-Axis VMC and CNC Lathe.
//!
//! Responsibilities:
//! - Translates live D2O `milling_program` and `d2o-lathe-engine::result_v1` payloads into
//!   canonical ClearNC source (via `clearnc_milling` and `clearnc_lathe`, with zero synthetic
//!   fallbacks).
//! - Validates, optimizes, simulates, and compiles via the embedded pure-Rust `clearnc` crate
//!   (`default-features = false`, zero HTTP server code).
//! - Preserves D2O's authoritative independent safety verifiers (`d2cnc_milling_cam::milling_nc_post::replay`
//!   and `d2cnc_lathe_cam::nc_interpreter::parse_program` + turning safety checks).
//! - Persists `.cnc` source and `sourcemap.json` in `PrivateStorage` (`production-programs/clearnc/...`),
//!   returning only compact `ClearncArtifactMetadata` for Postgres `production_program_artifacts.details`.

use std::collections::{BTreeMap, HashMap};

use clearnc::{
    compile_program_with_config, simulate_source_full, tooling_map_from_pockets, validate_source,
    CompileOptions, CompiledGcode, LathePostOptions, Mill3PostOptions, ToolSlot, ToolingMap,
};
use crate::clearnc_adapter::ClearncToolOffset;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use crate::clearnc_geom_verify::{
    verify_lathe_parity_and_geometry, verify_milling_parity_and_geometry, AxisBounds3D,
    ClearncGeomVerifyReport, FindingSeverity, GeomVerifyTolerances, LatheGeomVerifyInput,
    LatheTargetSegment, MillingGeomVerifyInput,
};
use crate::clearnc_lathe::LatheClearncPlan;
use crate::clearnc_milling::MillingClearncPlan;
use crate::clearnc_verify::{
    summarize_gcode_verification, verify_lathe_nc, verify_milling_nc_setups,
    ClearncGcodeVerifySummary, ClearncReplaySummary, ClearncSetupReplay,
};

pub const MILLING_REPLAY_VERIFIER: &str = "d2o_milling_nc_post_replay";
pub const LATHE_REPLAY_VERIFIER: &str = "d2o_lathe_nc_interpreter";

/// Read the per-machine `clearnc_primary_gcode` toggle from a machine row, a
/// `process_configuration.values` object, or a milling release `state`.
///
/// Defaults strictly to `false` (shadow mode) whenever omitted, null, or non-boolean so zero live
/// shop behavior changes until explicitly opted in per machine.
pub fn machine_clearnc_primary_enabled(value: &Value) -> bool {
    if let Some(enabled) = value.get("clearnc_primary_gcode").and_then(Value::as_bool) {
        return enabled;
    }
    if let Some(enabled) = value
        .get("process_configuration")
        .and_then(|cfg| cfg.get("values"))
        .and_then(|vals| vals.get("clearnc_primary_gcode"))
        .and_then(Value::as_bool)
    {
        return enabled;
    }
    if let Some(enabled) = value
        .get("machine_values")
        .and_then(|vals| vals.get("clearnc_primary_gcode"))
        .and_then(Value::as_bool)
    {
        return enabled;
    }
    if let Some(enabled) = value
        .get("values")
        .and_then(|vals| vals.get("clearnc_primary_gcode"))
        .and_then(Value::as_bool)
    {
        return enabled;
    }
    false
}

/// Result of running the ClearNC release pipeline with per-machine primary-mode gating.
#[derive(Clone, Debug)]
pub struct ClearncReleaseResult {
    /// Compact metadata JSON stored in `production_program_artifacts.details["clearnc"]`.
    pub metadata: Value,
    /// True ONLY when `primary_mode == true` AND every safety, replay, setup-order, and
    /// Stage 2 parity/geometry verification gate passed.
    pub use_clearnc_primary: bool,
    /// Ordered per-setup compiled ClearNC NC strings (matching legacy setups 1:1 in order)
    /// populated when `use_clearnc_primary == true`; empty otherwise.
    pub primary_setup_nc: Vec<String>,
    /// Explicit failure reasons recorded when `primary_mode == true` fell back to legacy NC.
    pub fallback_reasons: Vec<String>,
}

/// Extract compiled per-setup `(name, nc_text)` pairs in exact numeric setup order
/// (`setup_1`, `setup_2`, ..., `setup_10`), keeping any `_soft_jaws` subprogram before its target setup.
pub fn ordered_compiled_setup_nc(gcode: &CompiledGcode) -> Vec<(String, String)> {
    match gcode {
        CompiledGcode::Single(s) => vec![("setup_1".to_string(), s.clone())],
        CompiledGcode::Setups(map) => {
            let mut items: Vec<(usize, bool, String, String)> = map
                .iter()
                .map(|(k, v)| {
                    let is_soft_jaw = k.ends_with("_soft_jaws");
                    let idx = k
                        .strip_prefix("setup_")
                        .and_then(|rest| rest.split('_').next())
                        .and_then(|num| num.parse::<usize>().ok())
                        .unwrap_or(usize::MAX);
                    (idx, !is_soft_jaw, k.clone(), v.clone())
                })
                .collect();
            items.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.cmp(&b.1)).then(a.2.cmp(&b.2)));
            items.into_iter().map(|(_, _, k, v)| (k, v)).collect()
        }
    }
}

/// Default authoritative D2O replay verifier name for a ClearNC program flavor/controller.
pub fn default_replay_verifier(flavor: Option<&str>, controller: Option<&str>) -> &'static str {
    if matches!(flavor, Some("lathe"))
        || controller
            .map(|c| c.to_ascii_lowercase())
            .is_some_and(|c| c.contains("lathe") || c.contains("syntec"))
    {
        LATHE_REPLAY_VERIFIER
    } else {
        MILLING_REPLAY_VERIFIER
    }
}

/// Normalize a real D2O `(family, grade)` pair into a clear, unambiguous ClearNC material name.
///
/// NEVER silently defaults to `"AL6061-T6"` when material data is missing or unrecognized.
pub fn normalize_clearnc_material(raw_family: Option<&str>, raw_grade: Option<&str>) -> String {
    let family_clean = raw_family
        .map(str::trim)
        .filter(|s| !s.is_empty() && !s.eq_ignore_ascii_case("none") && !s.eq_ignore_ascii_case("null"));
    let grade_clean = raw_grade
        .map(str::trim)
        .filter(|s| !s.is_empty() && !s.eq_ignore_ascii_case("none") && !s.eq_ignore_ascii_case("null"));

    let fam_lower = family_clean.map(|f| f.to_ascii_lowercase());

    if let Some(grade) = grade_clean {
        let g_upper = grade.to_ascii_uppercase();
        let g_lower = grade.to_ascii_lowercase();
        match fam_lower.as_deref() {
            Some("stainless" | "stainless_steel" | "stainless steel") => {
                if g_upper.starts_with("SS") || g_lower.contains("stainless") {
                    return grade.to_string();
                }
                if g_upper.chars().next().is_some_and(|c| c.is_ascii_digit()) {
                    return format!("SS{g_upper}");
                }
                return format!("Stainless {grade}");
            }
            Some("aluminum" | "aluminium") => {
                if g_upper.starts_with("AL") || g_lower.contains("alum") {
                    return grade.to_string();
                }
                if g_upper.chars().next().is_some_and(|c| c.is_ascii_digit()) {
                    return format!("AL{g_upper}");
                }
                return format!("Aluminum {grade}");
            }
            Some("steel" | "mild_steel" | "mild steel" | "carbon_steel" | "carbon steel") => {
                if g_lower.contains("steel") || g_upper.starts_with("EN") {
                    return grade.to_string();
                }
                return format!("Steel {grade}");
            }
            Some("brass") => {
                if g_lower.contains("brass") {
                    return grade.to_string();
                }
                return format!("Brass {grade}");
            }
            Some("copper") => {
                if g_lower.contains("copper") {
                    return grade.to_string();
                }
                return format!("Copper {grade}");
            }
            Some("titanium") => {
                if g_lower.contains("titanium") || g_upper.starts_with("TI") {
                    return grade.to_string();
                }
                return format!("Titanium {grade}");
            }
            _ => return grade.to_string(),
        }
    }

    match fam_lower.as_deref() {
        Some("steel" | "mild_steel" | "mild steel" | "carbon_steel" | "carbon steel") => {
            "Mild Steel".to_string()
        }
        Some("stainless" | "stainless_steel" | "stainless steel") => "Stainless Steel".to_string(),
        Some("aluminum" | "aluminium") => "Aluminum".to_string(),
        Some("brass") => "Brass".to_string(),
        Some("copper") => "Copper".to_string(),
        Some("titanium") => "Titanium".to_string(),
        Some(_) => family_clean.unwrap_or("Unspecified").to_string(),
        None => "Unspecified".to_string(),
    }
}

fn clean_non_empty(v: Option<&Value>) -> Option<String> {
    let s = v?.as_str()?.trim();
    if s.is_empty() || s.eq_ignore_ascii_case("none") || s.eq_ignore_ascii_case("null") {
        None
    } else {
        Some(s.to_string())
    }
}

fn is_bare_material_family(s: &str) -> bool {
    matches!(
        s.to_ascii_lowercase().as_str(),
        "steel"
            | "mild_steel"
            | "mild steel"
            | "carbon_steel"
            | "carbon steel"
            | "stainless"
            | "stainless_steel"
            | "stainless steel"
            | "aluminum"
            | "aluminium"
            | "brass"
            | "copper"
            | "titanium"
            | "plastic"
    )
}

/// Extract `(family, grade)` from a dedicated `material` field (either a string like `"AL6061-T6"` / `"steel"`
/// or an object like `{"family": "steel", "grade": "A36"}` / `{"name": "EN8"}`).
pub fn extract_material_from_material_field(val: &Value) -> (Option<String>, Option<String>) {
    if let Some(s) = clean_non_empty(Some(val)) {
        return if is_bare_material_family(&s) {
            (Some(s), None)
        } else {
            (None, Some(s))
        };
    }
    let Some(obj) = val.as_object() else {
        return (None, None);
    };
    let family = clean_non_empty(obj.get("material_family"))
        .or_else(|| clean_non_empty(obj.get("family")));
    let grade = clean_non_empty(obj.get("material_grade"))
        .or_else(|| clean_non_empty(obj.get("grade")))
        .or_else(|| clean_non_empty(obj.get("code")))
        .or_else(|| clean_non_empty(obj.get("label")))
        .or_else(|| clean_non_empty(obj.get("name")));
    (family, grade)
}

/// Extract `(family, grade)` from a container object (`program`, `configuration`, `node_config`,
/// `production_body`, `request`, `result`) using ONLY explicit material keys so unrelated
/// `name`/`code`/`label` fields (e.g. part file names) are never mistaken for material grades.
pub fn extract_material_from_value(val: &Value) -> (Option<String>, Option<String>) {
    if val.is_string() {
        return extract_material_from_material_field(val);
    }
    let Some(obj) = val.as_object() else {
        return (None, None);
    };
    let mut family = clean_non_empty(obj.get("material_family"));
    let mut grade = clean_non_empty(obj.get("material_grade"));

    if let Some(nested) = obj.get("material") {
        let (nf, ng) = extract_material_from_material_field(nested);
        if family.is_none() {
            family = nf;
        }
        if grade.is_none() {
            grade = ng;
        }
    }

    // Some snapshots carry `grade` alongside `material`/`material_family` or `family`.
    if family.is_none() && (grade.is_some() || obj.contains_key("material")) {
        family = clean_non_empty(obj.get("family"));
    }
    if grade.is_none() && (family.is_some() || obj.contains_key("material") || obj.contains_key("material_family")) {
        grade = clean_non_empty(obj.get("grade"));
    }

    (family, grade)
}

/// Static validation + setup/step outline tree matching `clearnc.wasm::validate_json` 1:1.
pub fn validate_clearnc_source(source: &str) -> Value {
    let (report, expanded_opt) = validate_source(source);
    let (program_name, flavor, setups) = match expanded_opt {
        Some(exp) => {
            let setups: Vec<Value> = exp
                .setups
                .iter()
                .map(|su| {
                    let steps: Vec<Value> = su
                        .steps
                        .iter()
                        .map(|st| {
                            let ops: Vec<Value> = st
                                .ops
                                .iter()
                                .map(|op| {
                                    json!({
                                        "kind": op.kind,
                                        "tool": op.fields.get("tool").and_then(|v| v.as_str()),
                                        "line": op.span.line,
                                        "transform_label": op.transform.label,
                                    })
                                })
                                .collect();
                            json!({
                                "index": st.index,
                                "title": st.title,
                                "line": st.span.line,
                                "ops": ops,
                            })
                        })
                        .collect();
                    json!({
                        "index": su.index,
                        "title": su.title,
                        "orientation": su.orientation,
                        "line": su.span.line,
                        "steps": steps,
                    })
                })
                .collect();
            (Some(exp.name), Some(exp.flavor), setups)
        }
        None => (None, None, Vec::new()),
    };

    json!({
        "ok": report.ok(),
        "program_name": program_name,
        "flavor": flavor,
        "validation": report,
        "setups": setups,
    })
}

/// Server-side 2.5D/2D material-removal simulation matching `clearnc.wasm::simulate_json` 1:1.
pub fn simulate_clearnc_source(
    source: &str,
    optimize_tool_changes: Option<bool>,
    resolution: Option<&str>,
) -> Value {
    let (report, sim_opt, exp_opt, opt_summary) =
        simulate_source_full(source, optimize_tool_changes, resolution);
    let ok = report.ok() && sim_opt.as_ref().is_none_or(|s| s.ok);
    json!({
        "ok": ok,
        "program_name": exp_opt.as_ref().map(|e| e.name.clone()),
        "flavor": exp_opt.as_ref().map(|e| e.flavor.clone()),
        "validation": report,
        "simulation": sim_opt,
        "optimization": opt_summary,
    })
}

/// Result of compiling ClearNC source + running D2O's authoritative independent safety verifier.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ClearncCompileOutcome {
    pub ok: bool,
    pub program_name: Option<String>,
    pub flavor: Option<String>,
    pub controller: Option<String>,
    pub estimated_cycle_seconds: Option<f64>,
    pub validation: Value,
    pub error_count: usize,
    pub warning_count: usize,
    pub optimization: Option<Value>,
    pub tool_changes_saved: Option<usize>,
    pub gcode: Option<CompiledGcode>,
    pub source_map: Option<Value>,
    pub replay: Option<ClearncReplaySummary>,
    pub gcode_verification: Option<ClearncGcodeVerifySummary>,
    pub simulation: Option<Value>,
    /// Auto-derived cutting parameters surfaced from ClearNC v0.19+ (`compiled.auto_derived_ops`).
    #[serde(default)]
    pub auto_derived_ops: Vec<Value>,
    /// Per-setup referencing plans surfaced from ClearNC v0.19+ (`simulation.setups[].referencing`).
    #[serde(default)]
    pub referencing_plans: Vec<Value>,
}

impl ClearncCompileOutcome {
    pub fn to_api_json(&self) -> Value {
        json!({
            "ok": self.ok,
            "program_name": self.program_name,
            "flavor": self.flavor,
            "controller": self.controller,
            "estimated_cycle_seconds": self.estimated_cycle_seconds,
            "validation": self.validation,
            "optimization": self.optimization,
            "gcode": self.gcode,
            "source_map": self.source_map,
            "replay": self.replay,
            "gcode_verification": self.gcode_verification,
            "simulation": self.simulation,
            "auto_derived_ops": self.auto_derived_ops,
            "referencing_plans": self.referencing_plans,
        })
    }

    /// Combine compiled NC text into a single downloadable ASCII payload for artifact promotion.
    pub fn primary_nc_bytes(&self) -> Option<Vec<u8>> {
        match self.gcode.as_ref()? {
            CompiledGcode::Single(s) => Some(s.as_bytes().to_vec()),
            CompiledGcode::Setups(map) => {
                if map.len() == 1 {
                    map.values().next().map(|s| s.as_bytes().to_vec())
                } else {
                    let mut combined = String::new();
                    for (name, nc) in map {
                        combined.push_str(&format!("(=== {name} ===)\n"));
                        combined.push_str(nc);
                        if !nc.ends_with('\n') {
                            combined.push('\n');
                        }
                    }
                    Some(combined.into_bytes())
                }
            }
        }
    }
}

/// Compile ClearNC source via the embedded `clearnc` crate AND verify the emitted NC through
/// D2O's authoritative independent VMC / Lathe safety verifiers.
#[allow(clippy::too_many_arguments)]
pub fn compile_clearnc_source(
    source: &str,
    controller: Option<&str>,
    tooling_map: Option<&HashMap<String, usize>>,
    tool_offsets: Option<&BTreeMap<String, ClearncToolOffset>>,
    program_number: Option<u32>,
    optimize_tool_changes: Option<bool>,
    resolution: Option<&str>,
) -> ClearncCompileOutcome {
    compile_clearnc_source_with_lathe_options(
        source,
        controller,
        tooling_map,
        tool_offsets,
        program_number,
        optimize_tool_changes,
        resolution,
        LathePostOptions::default(),
    )
}

/// Compile ClearNC source with explicit `LathePostOptions` (e.g. `split_setups: true` for
/// per-setup lathe production release artifacts), verifying every emitted setup independently.
#[allow(clippy::too_many_arguments)]
pub fn compile_clearnc_source_with_lathe_options(
    source: &str,
    controller: Option<&str>,
    tooling_map: Option<&HashMap<String, usize>>,
    tool_offsets: Option<&BTreeMap<String, ClearncToolOffset>>,
    program_number: Option<u32>,
    optimize_tool_changes: Option<bool>,
    resolution: Option<&str>,
    lathe_post: LathePostOptions,
) -> ClearncCompileOutcome {
    // Build decoupled v2 ToolingMap (T / H / D registers), preferring explicit `tool_offsets`.
    let resolved_tmap: Option<ToolingMap> = if let Some(offs) = tool_offsets.filter(|m| !m.is_empty()) {
        let mut map = HashMap::with_capacity(offs.len());
        for (k, v) in offs {
            map.insert(
                k.clone(),
                ToolSlot::new(v.tool_number, Some(v.length_offset), Some(v.diameter_offset)),
            );
        }
        Some(map)
    } else {
        tooling_map.map(tooling_map_from_pockets)
    };

    let options = CompileOptions {
        controller: controller.map(str::to_string),
        tooling_map: resolved_tmap,
        program_number,
        optimize_tool_changes,
        resolution: resolution.map(str::to_string),
        mill3_post: Mill3PostOptions {
            flip_arcs_on_neg_z: false,
            ..Default::default()
        },
        lathe_post,
        ..Default::default()
    };

    let compiled = compile_program_with_config(source, &options);

    let replay: Option<ClearncReplaySummary> = match (&compiled.gcode, compiled.flavor.as_deref()) {
        (Some(CompiledGcode::Setups(map)), Some("mill_3axis")) => Some(verify_milling_nc_setups(map)),
        (Some(CompiledGcode::Single(nc)), Some("mill_3axis")) => {
            let mut map = BTreeMap::new();
            map.insert("Setup 1".to_string(), nc.clone());
            Some(verify_milling_nc_setups(&map))
        }
        (Some(CompiledGcode::Single(nc)), Some("lathe")) => Some(verify_lathe_nc(
            nc,
            compiled.controller.as_deref().unwrap_or("syntec_22ta"),
        )),
        (Some(CompiledGcode::Setups(map)), Some("lathe")) => {
            let ctrl = compiled.controller.as_deref().unwrap_or("syntec_22ta");
            let ordered = ordered_compiled_setup_nc(&CompiledGcode::Setups(map.clone()));
            let mut all_problems: Vec<String> = Vec::new();
            let mut setups: BTreeMap<String, ClearncSetupReplay> = BTreeMap::new();
            if ordered.is_empty() {
                all_problems.push("lathe_replay:no_nc_setups_emitted".to_string());
            }
            for (setup_name, nc_text) in ordered {
                let single = verify_lathe_nc(&nc_text, ctrl);
                for p in &single.problems {
                    all_problems.push(format!("{setup_name}: {p}"));
                }
                let entry = single.setups.into_values().next().unwrap_or(ClearncSetupReplay {
                    ok: single.ok,
                    problems: single.problems,
                    move_count: None,
                    cutting_seconds: None,
                    block_count: Some(nc_text.lines().count()),
                });
                setups.insert(setup_name, entry);
            }
            Some(ClearncReplaySummary {
                ok: all_problems.is_empty() && !setups.is_empty(),
                verifier: LATHE_REPLAY_VERIFIER.to_string(),
                problems: all_problems,
                setups,
            })
        }
        _ => {
            let verifier = default_replay_verifier(
                compiled.flavor.as_deref(),
                compiled.controller.as_deref().or(controller),
            );
            Some(ClearncReplaySummary {
                ok: false,
                verifier: verifier.to_string(),
                problems: vec![
                    "ClearNC did not emit NC code for independent replay (fix validation/simulation errors first)."
                        .to_string(),
                ],
                setups: BTreeMap::new(),
            })
        }
    };

    let gcode_verification = compiled
        .gcode_verification
        .as_ref()
        .map(summarize_gcode_verification);
    let sim_ok = compiled.simulation.as_ref().is_none_or(|s| s.ok);
    let replay_ok = replay.as_ref().is_some_and(|r| r.ok);
    let gcode_verify_ok = gcode_verification.as_ref().is_none_or(|g| g.ok);
    let error_count = compiled.validation.error_count();
    let warning_count = compiled.validation.warning_count();
    let tool_changes_saved = compiled
        .optimization
        .as_ref()
        .map(|o| o.tool_changes_saved);
    let auto_derived_ops: Vec<Value> = compiled
        .auto_derived_ops
        .iter()
        .filter_map(|op| serde_json::to_value(op).ok())
        .collect();
    let referencing_plans: Vec<Value> = compiled
        .simulation
        .as_ref()
        .map(|sim| {
            sim.setups
                .iter()
                .filter_map(|setup| {
                    let ref_plan = setup.referencing.as_ref()?;
                    let mut val = serde_json::to_value(ref_plan).ok()?;
                    if let Some(obj) = val.as_object_mut() {
                        obj.insert("setup_index".to_string(), json!(setup.setup_index));
                        obj.insert("setup_title".to_string(), json!(setup.title));
                        obj.insert("orientation".to_string(), json!(setup.orientation));
                    }
                    Some(val)
                })
                .collect()
        })
        .unwrap_or_default();

    ClearncCompileOutcome {
        ok: compiled.ok && sim_ok && replay_ok && gcode_verify_ok,
        program_name: compiled.program_name,
        flavor: compiled.flavor,
        controller: compiled.controller,
        estimated_cycle_seconds: compiled.estimated_cycle_seconds,
        validation: serde_json::to_value(&compiled.validation).unwrap_or_else(|_| json!({})),
        error_count,
        warning_count,
        optimization: compiled
            .optimization
            .as_ref()
            .and_then(|o| serde_json::to_value(o).ok()),
        tool_changes_saved,
        gcode: compiled.gcode,
        source_map: compiled
            .source_map
            .as_ref()
            .and_then(|s| serde_json::to_value(s).ok()),
        replay,
        gcode_verification,
        simulation: compiled
            .simulation
            .as_ref()
            .and_then(|s| serde_json::to_value(s).ok()),
        auto_derived_ops,
        referencing_plans,
    }
}

fn strip_nc_line_comments(line: &str) -> String {
    let mut out = String::with_capacity(line.len());
    let mut depth = 0usize;
    for ch in line.chars() {
        match ch {
            '(' => depth += 1,
            ')' => depth = depth.saturating_sub(1),
            ';' if depth == 0 => break,
            _ if depth == 0 => out.push(ch),
            _ => {}
        }
    }
    out
}

fn nc_contains_program_number(nc: &str, expected: u32) -> bool {
    for raw in nc.lines() {
        let cleaned = strip_nc_line_comments(raw);
        let upper = cleaned.trim().to_ascii_uppercase();
        if let Some(rest) = upper.strip_prefix('O') {
            let digits: String = rest.chars().take_while(|c| c.is_ascii_digit()).collect();
            if let Ok(parsed) = digits.parse::<u32>() {
                if parsed == expected {
                    return true;
                }
            }
        }
    }
    false
}

fn nc_contains_code(nc: &str, expected_code: &str) -> bool {
    let target = expected_code.trim().to_ascii_uppercase();
    if target.is_empty() {
        return true;
    }
    for raw in nc.lines() {
        let cleaned = strip_nc_line_comments(raw);
        for tok in cleaned.to_ascii_uppercase().split_whitespace() {
            if tok == target {
                return true;
            }
        }
    }
    false
}

pub fn geom_report_summary_json(rep: &ClearncGeomVerifyReport) -> Value {
    let error_codes: Vec<String> = rep
        .findings
        .iter()
        .filter(|f| f.severity == FindingSeverity::Error)
        .map(|f| format!("{}:{}", f.category, f.code))
        .collect();
    json!({
        "overall_ok": rep.overall_ok,
        "parity_ok": rep.parity_ok,
        "cycle_time_ok": rep.cycle_time_ok,
        "geometry_ok": rep.geometry_ok,
        "sim_ok": rep.sim_ok,
        "envelope_iou": rep.geometry.envelope_iou,
        "max_overcut_mm": rep.geometry.max_overcut_mm,
        "max_undercut_mm": rep.geometry.max_undercut_mm,
        "double_offset_suspected": rep.geometry.double_offset_suspected,
        "missed_holes_count": rep.geometry.missed_holes_count,
        "cycle_time_drift_pct": rep.parity.cycle_time.as_ref().map(|c| c.drift_pct),
        "error_codes": error_codes,
    })
}

pub fn attach_traceability(
    meta: &mut Value,
    primary_mode: bool,
    generator: &str,
    fallback_used: bool,
    fallback_reasons: &[String],
    geom_verify: Option<Value>,
) {
    if let Some(obj) = meta.as_object_mut() {
        obj.insert("primary_mode".to_string(), json!(primary_mode));
        obj.insert("generator".to_string(), json!(generator));
        obj.insert("fallback_used".to_string(), json!(fallback_used));
        if fallback_used && !fallback_reasons.is_empty() {
            obj.insert("fallback_reasons".to_string(), json!(fallback_reasons));
        }
        if let Some(gv) = geom_verify {
            obj.insert("geom_verify".to_string(), gv);
        }
    }
}

pub fn extract_milling_target_bounds(program: &Value) -> Option<AxisBounds3D> {
    let b = program
        .get("part_box")
        .or_else(|| program.get("part_bounds"))
        .and_then(Value::as_object)?;
    let num = |k: &str| b.get(k).and_then(Value::as_f64);
    let (x_min, x_max) = (num("x_min").or_else(|| num("min_x"))?, num("x_max").or_else(|| num("max_x"))?);
    let (y_min, y_max) = (num("y_min").or_else(|| num("min_y"))?, num("y_max").or_else(|| num("max_y"))?);
    let (z_min, z_max) = (num("z_min").or_else(|| num("min_z"))?, num("z_max").or_else(|| num("max_z"))?);
    if x_min.is_finite()
        && x_max.is_finite()
        && y_min.is_finite()
        && y_max.is_finite()
        && z_min.is_finite()
        && z_max.is_finite()
        && x_max >= x_min
        && y_max >= y_min
        && z_max >= z_min
    {
        Some(AxisBounds3D {
            x_min,
            x_max,
            y_min,
            y_max,
            z_min,
            z_max,
        })
    } else {
        None
    }
}

pub fn extract_lathe_target_segments(result: &Value, key: &str) -> Vec<LatheTargetSegment> {
    let mut out = Vec::new();
    let Some(arr) = result
        .get("section_profile")
        .and_then(|sp| sp.get(key))
        .and_then(Value::as_array)
    else {
        return out;
    };
    for seg in arr {
        let Some(z0) = seg.get("z_from_mm").and_then(Value::as_f64) else {
            continue;
        };
        let Some(z1) = seg.get("z_to_mm").and_then(Value::as_f64) else {
            continue;
        };
        let Some(d0) = seg
            .get("diameter_mm")
            .or_else(|| seg.get("dia_from_mm"))
            .and_then(Value::as_f64)
        else {
            continue;
        };
        let d1 = seg
            .get("diameter_to_mm")
            .or_else(|| seg.get("dia_to_mm"))
            .and_then(Value::as_f64)
            .unwrap_or(d0);
        let kind = seg
            .get("kind")
            .and_then(Value::as_str)
            .unwrap_or("cylinder")
            .to_string();
        let kind_lower = kind.to_ascii_lowercase();
        let is_curved = seg.get("radius_mm").and_then(Value::as_f64).is_some()
            || kind_lower.contains("arc")
            || kind_lower.contains("fillet")
            || kind_lower.contains("torus")
            || kind_lower.contains("sphere");
        out.push(LatheTargetSegment {
            z_from_mm: z0,
            z_to_mm: z1,
            dia_from_mm: d0,
            dia_to_mm: d1,
            kind,
            is_curved,
        });
    }
    out
}

/// Evaluate ALL Stage 4 safety gates for Milling Primary Mode.
/// Never relaxes any verification gate or tolerance.
pub fn evaluate_milling_primary_gates(
    plan: &MillingClearncPlan,
    outcome: &ClearncCompileOutcome,
    posted: &Value,
    program: &Value,
) -> (Vec<String>, Vec<String>, Option<Value>) {
    let mut reasons: Vec<String> = Vec::new();

    if outcome.error_count > 0 {
        reasons.push(format!(
            "clearnc_validation_failed: {} validation error(s)",
            outcome.error_count
        ));
    }
    match outcome.simulation.as_ref() {
        Some(sim) if sim.get("ok").and_then(Value::as_bool) == Some(true) => {}
        Some(_) => reasons.push("clearnc_simulation_failed".to_string()),
        None => reasons.push("clearnc_simulation_missing".to_string()),
    }
    match outcome.gcode_verification.as_ref() {
        Some(gv) if gv.ok => {}
        Some(gv) => {
            let detail = gv
                .issues
                .first()
                .cloned()
                .or_else(|| gv.error_codes.first().cloned())
                .unwrap_or_else(|| "verification errors present".to_string());
            reasons.push(format!("gcode_verify_failed: {detail}"));
        }
        None => {
            reasons.push("gcode_verify_missing".to_string());
        }
    }
    match outcome.replay.as_ref() {
        Some(rep) if rep.ok => {}
        Some(rep) => {
            let detail = rep
                .problems
                .first()
                .cloned()
                .unwrap_or_else(|| "independent replay reported failure".to_string());
            reasons.push(format!("independent_replay_failed: {detail}"));
        }
        None => {
            reasons.push("independent_replay_missing".to_string());
        }
    }
    if !outcome.ok && reasons.is_empty() {
        reasons.push("clearnc_compile_not_ok".to_string());
    }

    let Some(gcode) = outcome.gcode.as_ref() else {
        reasons.push("clearnc_gcode_missing".to_string());
        return (reasons, Vec::new(), None);
    };

    let clearnc_setups = ordered_compiled_setup_nc(gcode);
    let posted_setups = posted
        .get("setups")
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[]);

    if posted_setups.is_empty() {
        reasons.push("posted_setups_empty".to_string());
    } else if clearnc_setups.len() != posted_setups.len() || plan.setups.len() != posted_setups.len() {
        reasons.push(format!(
            "setup_count_mismatch: posted={}, clearnc_plan={}, clearnc_nc={}",
            posted_setups.len(),
            plan.setups.len(),
            clearnc_setups.len()
        ));
    }

    let mut legacy_setups_nc: Vec<(String, String)> = Vec::with_capacity(posted_setups.len());
    let mut legacy_missing = false;
    for (idx, posted_setup) in posted_setups.iter().enumerate() {
        let label = format!("setup_{}", idx + 1);
        let legacy_text = posted_setup
            .get("text")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        if legacy_text.trim().is_empty() {
            legacy_missing = true;
        }
        legacy_setups_nc.push((label, legacy_text));

        if let (Some((_, clr_nc)), Some(plan_setup)) = (clearnc_setups.get(idx), plan.setups.get(idx)) {
            if clr_nc.trim().is_empty() {
                reasons.push(format!("setup_{}: empty ClearNC NC", idx + 1));
            } else if !clr_nc.is_ascii() {
                reasons.push(format!("setup_{}: non-ASCII ClearNC NC", idx + 1));
            }

            let posted_is_jaw = posted_setup
                .get("jaw_pocket")
                .and_then(Value::as_bool)
                .unwrap_or(false);
            if posted_is_jaw != plan_setup.is_soft_jaw_setup {
                reasons.push(format!(
                    "setup_{}: soft_jaw_order_mismatch (posted={}, clearnc={})",
                    idx + 1,
                    posted_is_jaw,
                    plan_setup.is_soft_jaw_setup
                ));
            }

            if let Some(wo) = posted_setup
                .get("work_offset")
                .and_then(Value::as_str)
                .map(str::trim)
                .filter(|s| !s.is_empty())
            {
                if !nc_contains_code(clr_nc, wo) {
                    reasons.push(format!(
                        "setup_{}: work_offset_mismatch (expected {})",
                        idx + 1,
                        wo
                    ));
                }
            }

            if let Some(pnum) = posted_setup
                .get("program_number")
                .and_then(Value::as_u64)
                .and_then(|n| u32::try_from(n).ok())
                .filter(|&n| (1..=9999).contains(&n))
            {
                if !nc_contains_program_number(clr_nc, pnum) {
                    reasons.push(format!(
                        "setup_{}: program_number_mismatch (expected O{:04})",
                        idx + 1,
                        pnum
                    ));
                }
            }
        }
    }

    let mut geom_summary: Option<Value> = None;
    if legacy_missing {
        reasons.push("legacy_nc_missing_for_parity_check".to_string());
    } else if !legacy_setups_nc.is_empty() && !clearnc_setups.is_empty() {
        let mut tool_dias: BTreeMap<usize, f64> = BTreeMap::new();
        for t in &plan.tools {
            if let Some(&tnum) = plan.tooling_map.get(&t.key) {
                if t.dia_mm > 0.0 {
                    tool_dias.insert(tnum, t.dia_mm);
                }
            }
        }
        let geom_rep = verify_milling_parity_and_geometry(
            &MillingGeomVerifyInput {
                legacy_setups_nc,
                clearnc_setups_nc: clearnc_setups.clone(),
                tool_diameters_mm: tool_dias,
                stock_size_mm: Some(plan.stock_size_mm),
                target_part_bounds: extract_milling_target_bounds(program),
                clearnc_simulation: outcome.simulation.clone(),
                clearnc_estimated_seconds: outcome.estimated_cycle_seconds,
                legacy_estimated_seconds: None,
            },
            &GeomVerifyTolerances::default(),
        );
        geom_summary = Some(geom_report_summary_json(&geom_rep));
        if !(geom_rep.overall_ok && geom_rep.parity_ok && geom_rep.geometry_ok && geom_rep.sim_ok) {
            let mut pushed = false;
            for f in &geom_rep.findings {
                if f.severity == FindingSeverity::Error {
                    reasons.push(format!("geom_verify:{}:{}: {}", f.category, f.code, f.message));
                    pushed = true;
                }
            }
            if !pushed {
                reasons.push(format!(
                    "geom_verify_failed: overall_ok={}, parity_ok={}, geometry_ok={}, sim_ok={}",
                    geom_rep.overall_ok, geom_rep.parity_ok, geom_rep.geometry_ok, geom_rep.sim_ok
                ));
            }
        }
    }

    let primary_nc = if reasons.is_empty() {
        clearnc_setups.into_iter().map(|(_, nc)| nc).collect()
    } else {
        Vec::new()
    };
    (reasons, primary_nc, geom_summary)
}

/// Evaluate ALL Stage 4 safety gates for CNC Lathe Primary Mode.
/// Never relaxes any verification gate or tolerance.
pub fn evaluate_lathe_primary_gates(
    plan: &LatheClearncPlan,
    outcome: &ClearncCompileOutcome,
    result: &Value,
    legacy_setup_nc: Option<&[String]>,
) -> (Vec<String>, Vec<String>, Option<Value>) {
    let mut reasons: Vec<String> = Vec::new();

    if outcome.error_count > 0 {
        reasons.push(format!(
            "clearnc_validation_failed: {} validation error(s)",
            outcome.error_count
        ));
    }
    match outcome.simulation.as_ref() {
        Some(sim) if sim.get("ok").and_then(Value::as_bool) == Some(true) => {}
        Some(_) => reasons.push("clearnc_simulation_failed".to_string()),
        None => reasons.push("clearnc_simulation_missing".to_string()),
    }
    match outcome.gcode_verification.as_ref() {
        Some(gv) if gv.ok => {}
        Some(gv) => {
            let detail = gv
                .issues
                .first()
                .cloned()
                .or_else(|| gv.error_codes.first().cloned())
                .unwrap_or_else(|| "verification errors present".to_string());
            reasons.push(format!("gcode_verify_failed: {detail}"));
        }
        None => {
            reasons.push("gcode_verify_missing".to_string());
        }
    }
    match outcome.replay.as_ref() {
        Some(rep) if rep.ok => {}
        Some(rep) => {
            let detail = rep
                .problems
                .first()
                .cloned()
                .unwrap_or_else(|| "independent lathe replay reported failure".to_string());
            reasons.push(format!("independent_replay_failed: {detail}"));
        }
        None => {
            reasons.push("independent_replay_missing".to_string());
        }
    }
    if !outcome.ok && reasons.is_empty() {
        reasons.push("clearnc_compile_not_ok".to_string());
    }

    let Some(gcode) = outcome.gcode.as_ref() else {
        reasons.push("clearnc_gcode_missing".to_string());
        return (reasons, Vec::new(), None);
    };

    let clearnc_setups = ordered_compiled_setup_nc(gcode);
    let result_programs = result
        .get("programs")
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[]);
    let result_setups = result
        .get("setups")
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[]);
    let expected_setup_count = if !result_programs.is_empty() {
        result_programs.len()
    } else if !result_setups.is_empty() {
        result_setups.len()
    } else {
        plan.setups.len().max(1)
    };

    if clearnc_setups.len() != expected_setup_count || plan.setups.len() != expected_setup_count {
        reasons.push(format!(
            "lathe_setup_count_mismatch: expected={}, clearnc_plan={}, clearnc_nc={}",
            expected_setup_count,
            plan.setups.len(),
            clearnc_setups.len()
        ));
    }

    for (idx, (_, clr_nc)) in clearnc_setups.iter().enumerate() {
        if clr_nc.trim().is_empty() {
            reasons.push(format!("setup_{}: empty ClearNC lathe NC", idx + 1));
        } else if !clr_nc.is_ascii() {
            reasons.push(format!("setup_{}: non-ASCII ClearNC lathe NC", idx + 1));
        }

        if let Some(prog) = result_programs.get(idx) {
            if let Some(pnum) = prog
                .get("program_number")
                .and_then(Value::as_u64)
                .and_then(|n| u32::try_from(n).ok())
                .filter(|&n| (1..=9999).contains(&n))
            {
                if !nc_contains_program_number(clr_nc, pnum) {
                    reasons.push(format!(
                        "setup_{}: program_number_mismatch (expected O{:04})",
                        idx + 1,
                        pnum
                    ));
                }
            }
            if let (Some(expected_sid), Some(plan_setup)) = (
                prog.get("setup_id")
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty()),
                plan.setups.get(idx),
            ) {
                if !plan_setup.setup_id.is_empty()
                    && !plan_setup.setup_id.eq_ignore_ascii_case(expected_sid)
                {
                    reasons.push(format!(
                        "setup_{}: setup_id_mismatch (expected {}, got {})",
                        idx + 1,
                        expected_sid,
                        plan_setup.setup_id
                    ));
                }
            }
        }

        if let Some(su) = result_setups.get(idx) {
            if let Some(wo) = su
                .get("work_offset")
                .and_then(Value::as_str)
                .map(str::trim)
                .filter(|s| !s.is_empty())
            {
                if !nc_contains_code(clr_nc, wo) {
                    reasons.push(format!(
                        "setup_{}: work_offset_mismatch (expected {})",
                        idx + 1,
                        wo
                    ));
                }
            }
        }
    }

    let mut geom_summary: Option<Value> = None;
    if let Some(leg_setups) = legacy_setup_nc {
        if leg_setups.len() != expected_setup_count
            || leg_setups.iter().any(|nc| nc.trim().is_empty())
        {
            reasons.push(format!(
                "legacy_lathe_nc_mismatch: expected={} setups, got={}",
                expected_setup_count,
                leg_setups.len()
            ));
        } else if !clearnc_setups.is_empty() {
            let legacy_nc = leg_setups.join("\n");
            let clearnc_nc = clearnc_setups
                .iter()
                .map(|(_, nc)| nc.as_str())
                .collect::<Vec<_>>()
                .join("\n");
            let mut tool_roles_by_station = BTreeMap::new();
            let mut tool_nose_radii_by_station = BTreeMap::new();
            for t in &plan.tools {
                if let Some(&station) = plan.tooling_map.get(&t.key) {
                    tool_roles_by_station.insert(station, t.role.clone());
                    let is_rh = t
                        .hand
                        .as_deref()
                        .is_none_or(|h| h.eq_ignore_ascii_case("right"));
                    if t.clearnc_type == "od_turn" && is_rh && t.tip_orientation.unwrap_or(3) == 3 {
                        if let Some(nr) = t.nose_radius_mm.filter(|&r| r > 0.0) {
                            tool_nose_radii_by_station.insert(station, nr);
                        }
                    }
                }
            }
            let target_outside = extract_lathe_target_segments(result, "outside");
            let target_inside = extract_lathe_target_segments(result, "inside");
            let geom_rep = verify_lathe_parity_and_geometry(
                &LatheGeomVerifyInput {
                    legacy_nc,
                    clearnc_nc,
                    controller: outcome
                        .controller
                        .clone()
                        .unwrap_or_else(|| plan.controller.clone()),
                    bar_dia_mm: plan.bar_dia_mm,
                    bar_length_mm: plan.bar_length_mm,
                    expected_setup_count,
                    tool_roles_by_station,
                    tool_nose_radii_by_station,
                    target_outside_profile: target_outside,
                    target_inside_profile: target_inside,
                    clearnc_simulation: outcome.simulation.clone(),
                    clearnc_estimated_seconds: outcome.estimated_cycle_seconds,
                    legacy_estimated_seconds: None,
                },
                &GeomVerifyTolerances::default(),
            );
            geom_summary = Some(geom_report_summary_json(&geom_rep));
            if !(geom_rep.overall_ok
                && geom_rep.parity_ok
                && geom_rep.geometry_ok
                && geom_rep.sim_ok)
            {
                let mut pushed = false;
                for f in &geom_rep.findings {
                    if f.severity == FindingSeverity::Error {
                        reasons.push(format!("geom_verify:{}:{}: {}", f.category, f.code, f.message));
                        pushed = true;
                    }
                }
                if !pushed {
                    reasons.push(format!(
                        "geom_verify_failed: overall_ok={}, parity_ok={}, geometry_ok={}, sim_ok={}",
                        geom_rep.overall_ok,
                        geom_rep.parity_ok,
                        geom_rep.geometry_ok,
                        geom_rep.sim_ok
                    ));
                }
            }
        }
    }

    let primary_nc = if reasons.is_empty() {
        clearnc_setups.into_iter().map(|(_, nc)| nc).collect()
    } else {
        Vec::new()
    };
    (reasons, primary_nc, geom_summary)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn surfaces_auto_derived_ops_and_referencing_plans_in_outcome_and_api_json() {
        // Lathe program omitting explicit speed/feed on face + turn_rough so ClearNC v0.19.1
        // auto_params derives them, while simulation emits a structured SetupReferencingPlan.
        let src = r#"clearnc v1
program "PIPELINE_TRANSPARENCY_TEST" {
  flavor:   lathe
  units:    metric
  material: "EN8"
  author:   auto_cam
}
stock {
  form:      round_bar
  dia:       40mm
  stick_out: 60mm
}
tools {
  tool t01_od_turn { type: od_turn, nose_rad: 0.8mm, tip_direction: 3, nose_comp: true, hand: right }
}
profile od_main (side: od) {
  start dia 34mm, z 0mm
  line  dia 34mm, z -28mm
}
setup "Op 1 - Main" {
  workholding {
    chuck:      hard_3jaw
    grip_len:   20mm
    jaw_face_z: -45mm
  }
  datum {
    z_zero:      finished_front_face
    work_offset: "G54"
  }
  safety {
    max_spindle:   2500 rpm
    safe_index:    (dia 80mm, 25mm)
    clearance_rad: 2mm
    clearance_z:   2mm
  }
  step "Face" {
    face {
      tool:   t01_od_turn
      from_z: 1mm
      to_z:   0mm
    }
  }
  step "Turn Rough" {
    turn_rough {
      tool:    t01_od_turn
      profile: od_main
    }
  }
}
"#;

        let outcome = compile_clearnc_source(
            src,
            Some("syntec_22ta"),
            None,
            None,
            None,
            Some(false),
            Some("standard"),
        );
        assert!(
            outcome.ok,
            "pipeline transparency compile failed: validation={}\nreplay={:?}\ngcode_verify={:?}",
            outcome.validation, outcome.replay, outcome.gcode_verification
        );
        assert!(
            !outcome.auto_derived_ops.is_empty(),
            "expected non-empty auto_derived_ops when speed/feed omitted"
        );
        assert!(
            outcome.auto_derived_ops.iter().any(|op| {
                op.get("op_kind").and_then(Value::as_str) == Some("turn_rough")
                    && op
                        .get("fields")
                        .and_then(Value::as_array)
                        .is_some_and(|f| !f.is_empty())
            }),
            "expected turn_rough in auto_derived_ops: {:?}",
            outcome.auto_derived_ops
        );
        assert_eq!(
            outcome.referencing_plans.len(),
            1,
            "expected 1 setup referencing plan, got: {:?}",
            outcome.referencing_plans
        );
        let rp0 = &outcome.referencing_plans[0];
        assert_eq!(rp0.get("setup_index").and_then(Value::as_u64), Some(1));
        assert_eq!(rp0.get("work_offset").and_then(Value::as_str), Some("G54"));
        assert!(
            rp0.get("axes")
                .and_then(Value::as_array)
                .is_some_and(|a| !a.is_empty()),
            "expected populated axes in referencing plan: {rp0}"
        );

        // Verify backward-compatible JSON keys in `to_api_json()` and `#[serde(default)]` deserialization.
        let api = outcome.to_api_json();
        assert_eq!(
            api.get("auto_derived_ops")
                .and_then(Value::as_array)
                .map(Vec::len),
            Some(outcome.auto_derived_ops.len())
        );
        assert_eq!(
            api.get("referencing_plans")
                .and_then(Value::as_array)
                .map(Vec::len),
            Some(1)
        );
        assert!(api.get("ok").and_then(Value::as_bool) == Some(true));
        assert!(api.get("validation").is_some());
        assert!(api.get("simulation").is_some());

        // Older serialized ClearncCompileOutcome JSON omitting the new fields must still deserialize cleanly.
        let mut legacy_json = serde_json::to_value(&outcome).expect("serialize outcome");
        let obj = legacy_json.as_object_mut().expect("object");
        obj.remove("auto_derived_ops");
        obj.remove("referencing_plans");
        let roundtrip: ClearncCompileOutcome =
            serde_json::from_value(legacy_json).expect("deserialize legacy outcome without new keys");
        assert!(roundtrip.auto_derived_ops.is_empty());
        assert!(roundtrip.referencing_plans.is_empty());
    }
}
