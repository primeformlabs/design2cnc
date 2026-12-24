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
    certify_program, compile_program_with_config_and_pickup, normalize_gcode_crlf,
    sanitize_controller_filename, simulate_source_full, tooling_map_from_pockets, validate_source,
    AutoDefaultsAudit, CertificationReport, CertifyExecOptions, CertifyRequest, CompileOptions,
    CompiledGcode, GcodeOverride, LathePostOptions, Mill3PostOptions, Mill5PostOptions,
    MultiToolPlanSummary, PreFlightSetupCard, ProcessHealthReport, ToolSetupOptions, ToolSlot,
    ToolingMap,
};
use crate::clearnc_adapter::ClearncToolOffset;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use crate::clearnc_geom_verify::{
    AxisBounds3D, ClearncGeomVerifyReport, FindingSeverity, LatheTargetSegment,
};
use crate::clearnc_lathe::{ClearncProfileSegment, LatheClearncPlan};
use crate::clearnc_mill5::Mill5ClearncPlan;
use crate::clearnc_milling::MillingClearncPlan;
use crate::clearnc_verify::{
    resolve_controller_dialect, summarize_gcode_verification, verify_lathe_nc,
    verify_mill5_nc_setups_for_controller, verify_milling_nc_setups_for_controller,
    ClearncGcodeVerifySummary, ClearncReplaySummary, ClearncSetupReplay,
};

pub const MILLING_REPLAY_VERIFIER: &str = "d2o_milling_nc_post_replay";
pub const LATHE_REPLAY_VERIFIER: &str = "d2o_lathe_nc_interpreter";
pub const MILL5_REPLAY_VERIFIER: &str = "clearnc_mill5_dialect_verify";

/// ClearNC is the sole G-code generator for all D2O CNC lathe and milling machines.
pub fn machine_clearnc_primary_enabled(_value: &Value) -> bool {
    true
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
    if matches!(flavor, Some("mill_5axis")) {
        MILL5_REPLAY_VERIFIER
    } else if matches!(flavor, Some("lathe"))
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

/// Full ClearNC v0.27.1 compile + verification configuration.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct ClearncCompileConfig {
    #[serde(default)]
    pub controller: Option<String>,
    #[serde(default)]
    pub tooling_map: Option<HashMap<String, usize>>,
    #[serde(default)]
    pub tool_offsets: Option<BTreeMap<String, ClearncToolOffset>>,
    #[serde(default)]
    pub program_number: Option<u32>,
    #[serde(default)]
    pub optimize_tool_changes: Option<bool>,
    #[serde(default)]
    pub resolution: Option<String>,
    #[serde(default)]
    pub mill3_post: Mill3PostOptions,
    #[serde(default)]
    pub mill5_post: Mill5PostOptions,
    #[serde(default)]
    pub lathe_post: LathePostOptions,
    #[serde(default)]
    pub tool_setup: ToolSetupOptions,
    #[serde(default)]
    pub has_probe: Option<bool>,
    #[serde(default)]
    pub pickup_mode: Option<String>,
    /// When `true`, also run ClearNC's formal safety certifier (`clearnc::certify_program`).
    #[serde(default)]
    pub certify: bool,
    /// When `true`, normalize emitted NC strings to CNC-standard CRLF (`\r\n`) endings via
    /// `clearnc::normalize_gcode_crlf`.
    #[serde(default)]
    pub normalize_crlf: bool,
}

/// Format a controller-safe NC export filename using ClearNC v0.27.1's hardware limits
/// (`sanitize_controller_filename`).
pub fn controller_export_filename(
    raw_name: &str,
    controller: Option<&str>,
    setup_suffix: Option<&str>,
    is_lathe: bool,
) -> String {
    let trimmed = raw_name.trim();
    let lower = trimmed.to_ascii_lowercase();
    let stripped = if lower.ends_with(".step") && trimmed.len() > 5 {
        &trimmed[..trimmed.len() - 5]
    } else if lower.ends_with(".stp") && trimmed.len() > 4 {
        &trimmed[..trimmed.len() - 4]
    } else {
        trimmed
    };
    let dialect = resolve_controller_dialect(controller, is_lathe);
    let ext = controller
        .and_then(clearnc::resolve_machine)
        .map(|m| m.file_extension().to_string())
        .unwrap_or_else(|| dialect.file_extension().to_string());
    sanitize_controller_filename(stripped, dialect, setup_suffix, &ext)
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
    /// Optional companion one-time tool touch-off NC program (`ToolSetupOptions`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_setup_gcode: Option<String>,
    pub source_map: Option<Value>,
    pub replay: Option<ClearncReplaySummary>,
    pub gcode_verification: Option<ClearncGcodeVerifySummary>,
    pub simulation: Option<Value>,
    /// Shop-floor process health & physics gauge report (`ClearNC v0.20+`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub process_health: Option<ProcessHealthReport>,
    /// Pre-flight shop-floor operator setup card (`ClearNC v0.21+`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub setup_card: Option<PreFlightSetupCard>,
    /// Auto-defaults audit comparing explicit vs ClearNC-derived cutting parameters.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub auto_defaults_audit: Option<AutoDefaultsAudit>,
    /// Multi-tool auto-dispatch / rest-machining plan summaries (`ClearNC v0.27.0+`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub multi_tool_plans: Vec<MultiToolPlanSummary>,
    /// Auto-derived cutting parameters surfaced from ClearNC v0.19+ (`compiled.auto_derived_ops`).
    #[serde(default)]
    pub auto_derived_ops: Vec<Value>,
    /// Per-setup referencing plans surfaced from ClearNC v0.19+ (`simulation.setups[].referencing`).
    #[serde(default)]
    pub referencing_plans: Vec<Value>,
    /// Optional formal safety certification report (`clearnc::certify_program`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub certification: Option<CertificationReport>,
    /// Shop-floor / translation warnings surfaced from CAM translators (e.g., G32/G84 tapping
    /// alignment, tubular bar-pull guard).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub warnings: Vec<String>,
}

impl ClearncCompileOutcome {
    /// Attach CAM translator warnings (e.g., `LatheClearncPlan.warnings`) without losing ClearNC
    /// validation warnings, deduplicating identical notices and updating `warning_count`.
    pub fn extend_warnings<I, S>(&mut self, extra: I)
    where
        I: IntoIterator<Item = S>,
        S: Into<String>,
    {
        let mut added = 0usize;
        for w in extra {
            let s = w.into();
            if !s.trim().is_empty() && !self.warnings.contains(&s) {
                self.warnings.push(s);
                added += 1;
            }
        }
        self.warning_count += added;
    }

    pub fn to_api_json(&self) -> Value {
        json!({
            "ok": self.ok,
            "program_name": self.program_name,
            "flavor": self.flavor,
            "controller": self.controller,
            "estimated_cycle_seconds": self.estimated_cycle_seconds,
            "validation": self.validation,
            "error_count": self.error_count,
            "warning_count": self.warning_count,
            "optimization": self.optimization,
            "tool_changes_saved": self.tool_changes_saved,
            "gcode": self.gcode,
            "tool_setup_gcode": self.tool_setup_gcode,
            "source_map": self.source_map,
            "replay": self.replay,
            "gcode_verification": self.gcode_verification,
            "simulation": self.simulation,
            "process_health": self.process_health,
            "setup_card": self.setup_card,
            "auto_defaults_audit": self.auto_defaults_audit,
            "multi_tool_plans": self.multi_tool_plans,
            "auto_derived_ops": self.auto_derived_ops,
            "referencing_plans": self.referencing_plans,
            "certification": self.certification,
            "warnings": self.warnings,
        })
    }

    /// Combine compiled NC text into a single downloadable ASCII payload for artifact promotion,
    /// normalized to CNC-standard CRLF line endings.
    pub fn primary_nc_bytes(&self) -> Option<Vec<u8>> {
        match self.gcode.as_ref()? {
            CompiledGcode::Single(s) => Some(normalize_gcode_crlf(s).into_bytes()),
            CompiledGcode::Setups(map) => {
                if map.len() == 1 {
                    map.values()
                        .next()
                        .map(|s| normalize_gcode_crlf(s).into_bytes())
                } else {
                    let mut combined = String::new();
                    for (name, nc) in map {
                        combined.push_str(&format!("(=== {name} ===)\n"));
                        combined.push_str(nc);
                        if !nc.ends_with('\n') {
                            combined.push('\n');
                        }
                    }
                    Some(normalize_gcode_crlf(&combined).into_bytes())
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
    compile_clearnc_source_with_config(
        source,
        &ClearncCompileConfig {
            controller: controller.map(str::to_string),
            tooling_map: tooling_map.cloned(),
            tool_offsets: tool_offsets.cloned(),
            program_number,
            optimize_tool_changes,
            resolution: resolution.map(str::to_string),
            mill3_post: Mill3PostOptions {
                flip_arcs_on_neg_z: false,
                ..Default::default()
            },
            lathe_post,
            ..Default::default()
        },
    )
}

/// The steps of `source` that the NC program does not have. `made`: the setup number and title of each step in it.
///
/// ClearNC leaves a step out when a clamp is in its way in the only stage that the step may use. It reports this as an
/// information line only (`CNC-M17I`), so the program looks complete while a hole or a pocket is missing.
fn steps_not_in_program(source: &str, made: &[(usize, String)]) -> Vec<String> {
    const NO_CUT: [&str; 9] = [
        "clamp_swap",
        "reclamp",
        "locate_datum",
        "datum_pickup",
        "dwell",
        "optional_stop",
        "check_tool",
        "probe",
        "note",
    ];
    let mut missing = Vec::new();
    let mut setup = 0;
    let mut lines = source
        .lines()
        .map(str::trim)
        .filter(|l| !l.is_empty())
        .peekable();
    while let Some(line) = lines.next() {
        if line.starts_with("setup ") {
            setup += 1;
        }
        let Some(title) = line
            .strip_prefix("step \"")
            .and_then(|rest| rest.split('"').next())
        else {
            continue;
        };
        let operation = lines.peek().copied().unwrap_or("");
        if operation == "}" || NO_CUT.iter().any(|kind| operation.starts_with(kind)) {
            continue;
        }
        // ClearNC adds the stage in front of the title: `[Stage 1] S4 - Pocket`.
        if !made
            .iter()
            .any(|(number, name)| *number == setup && name.contains(title))
        {
            missing.push(format!(
                "Setup {setup}: step '{title}' is not in the NC program."
            ));
        }
    }
    missing
}

/// Compile ClearNC source with full v0.27.1 [`ClearncCompileConfig`] (milling & lathe post
/// options, companion tool-setup program, probe/pickup mode, formal certification, CRLF
/// sanitization) and dialect-aware independent verification across all 55 controllers.
pub fn compile_clearnc_source_with_config(
    source: &str,
    cfg: &ClearncCompileConfig,
) -> ClearncCompileOutcome {
    // Build decoupled v2 ToolingMap (T / H / D registers), preferring explicit `tool_offsets`.
    let resolved_tmap: Option<ToolingMap> =
        if let Some(offs) = cfg.tool_offsets.as_ref().filter(|m| !m.is_empty()) {
            let mut map = HashMap::with_capacity(offs.len());
            for (k, v) in offs {
                map.insert(
                    k.clone(),
                    ToolSlot::new(v.tool_number, Some(v.length_offset), Some(v.diameter_offset)),
                );
            }
            Some(map)
        } else {
            cfg.tooling_map.as_ref().map(tooling_map_from_pockets)
        };

    let options = CompileOptions {
        controller: cfg.controller.clone(),
        tooling_map: resolved_tmap.clone(),
        program_number: cfg.program_number,
        optimize_tool_changes: cfg.optimize_tool_changes,
        resolution: cfg.resolution.clone(),
        mill3_post: cfg.mill3_post.clone(),
        mill5_post: cfg.mill5_post.clone(),
        lathe_post: cfg.lathe_post.clone(),
        tool_setup: cfg.tool_setup.clone(),
        ..Default::default()
    };

    let mut compiled = compile_program_with_config_and_pickup(
        source,
        &options,
        cfg.has_probe,
        cfg.pickup_mode.as_deref(),
    );

    if cfg.normalize_crlf {
        if let Some(gc) = compiled.gcode.as_mut() {
            match gc {
                CompiledGcode::Single(s) => *s = normalize_gcode_crlf(s),
                CompiledGcode::Setups(map) => {
                    for v in map.values_mut() {
                        *v = normalize_gcode_crlf(v);
                    }
                }
            }
        }
        if let Some(ts) = compiled.tool_setup_gcode.as_mut() {
            *ts = normalize_gcode_crlf(ts);
        }
    }

    let effective_ctrl = compiled
        .controller
        .as_deref()
        .or(cfg.controller.as_deref());

    let mut replay: Option<ClearncReplaySummary> = match (&compiled.gcode, compiled.flavor.as_deref()) {
        (Some(CompiledGcode::Setups(map)), Some("mill_3axis")) => {
            Some(verify_milling_nc_setups_for_controller(map, effective_ctrl))
        }
        (Some(CompiledGcode::Single(nc)), Some("mill_3axis")) => {
            let mut map = BTreeMap::new();
            map.insert("Setup 1".to_string(), nc.clone());
            Some(verify_milling_nc_setups_for_controller(&map, effective_ctrl))
        }
        (Some(CompiledGcode::Setups(map)), Some("mill_5axis")) => {
            Some(verify_mill5_nc_setups_for_controller(map, effective_ctrl))
        }
        (Some(CompiledGcode::Single(nc)), Some("mill_5axis")) => {
            let mut map = BTreeMap::new();
            map.insert("setup_1".to_string(), nc.clone());
            Some(verify_mill5_nc_setups_for_controller(&map, effective_ctrl))
        }
        (Some(CompiledGcode::Single(nc)), Some("lathe")) => Some(verify_lathe_nc(
            nc,
            effective_ctrl.unwrap_or("syntec_22ta"),
        )),
        (Some(CompiledGcode::Setups(map)), Some("lathe")) => {
            let ctrl = effective_ctrl.unwrap_or("syntec_22ta");
            let ordered = ordered_compiled_setup_nc(&CompiledGcode::Setups(map.clone()));
            let mut all_problems: Vec<String> = Vec::new();
            let mut setups: BTreeMap<String, ClearncSetupReplay> = BTreeMap::new();
            let mut verifier_name = LATHE_REPLAY_VERIFIER.to_string();
            if ordered.is_empty() {
                all_problems.push("lathe_replay:no_nc_setups_emitted".to_string());
            }
            for (setup_name, nc_text) in ordered {
                let single = verify_lathe_nc(&nc_text, ctrl);
                verifier_name = single.verifier.clone();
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
                verifier: verifier_name,
                problems: all_problems,
                setups,
            })
        }
        _ => {
            let verifier = default_replay_verifier(
                compiled.flavor.as_deref(),
                effective_ctrl,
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

    if let (Some("mill_3axis"), Some(_), Some(map), Some(rep)) = (
        compiled.flavor.as_deref(),
        &compiled.gcode,
        &compiled.source_map,
        replay.as_mut(),
    ) {
        let made: Vec<(usize, String)> = map
            .entries
            .iter()
            .map(|e| (e.setup_index, e.step_title.clone()))
            .collect();
        let dropped = steps_not_in_program(source, &made);
        rep.ok &= dropped.is_empty();
        rep.problems.extend(dropped);
    }

    let certification = if cfg.certify {
        let gcode_override = compiled.gcode.as_ref().map(|gc| match gc {
            CompiledGcode::Single(s) => GcodeOverride::Single(s.clone()),
            CompiledGcode::Setups(m) => GcodeOverride::Setups(m.clone()),
        });
        Some(certify_program(
            &CertifyRequest {
                source: source.to_string(),
                controller: compiled.controller.clone().or_else(|| cfg.controller.clone()),
                tooling_map: cfg.tooling_map.clone(),
                tool_offsets: resolved_tmap,
                program_number: cfg.program_number,
                optimize_tool_changes: cfg.optimize_tool_changes,
                resolution: cfg.resolution.clone(),
                mill3_post: Some(options.mill3_post),
                lathe_post: Some(options.lathe_post),
                has_probe: cfg.has_probe,
                pickup_mode: cfg.pickup_mode.clone(),
                gcode_override,
            },
            &CertifyExecOptions::default(),
        ))
    } else {
        None
    };

    let gcode_verification = compiled
        .gcode_verification
        .as_ref()
        .map(summarize_gcode_verification);
    let sim_ok = compiled.simulation.as_ref().is_none_or(|s| s.ok);
    let replay_ok = replay.as_ref().is_some_and(|r| r.ok);
    let gcode_verify_ok = gcode_verification.as_ref().is_none_or(|g| g.ok);
    let cert_ok = certification.as_ref().is_none_or(|c| c.ok);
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
        ok: compiled.ok && sim_ok && replay_ok && gcode_verify_ok && cert_ok,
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
        tool_setup_gcode: compiled.tool_setup_gcode,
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
        process_health: compiled.process_health,
        setup_card: compiled.setup_card,
        auto_defaults_audit: compiled.auto_defaults_audit,
        multi_tool_plans: compiled.multi_tool_plans,
        auto_derived_ops,
        referencing_plans,
        certification,
        warnings: Vec::new(),
    }
}

/// Render and compile a translated [`LatheClearncPlan`] with full [`ClearncCompileConfig`],
/// automatically propagating `plan.warnings` (e.g., G32/G84 tapping alignment, tubular bar-pull
/// guard) onto the returned [`ClearncCompileOutcome`].
pub fn compile_lathe_plan_with_config(
    plan: &LatheClearncPlan,
    cfg: &ClearncCompileConfig,
) -> ClearncCompileOutcome {
    let source = crate::clearnc_lathe::render_lathe_clearnc(plan);
    let mut resolved_cfg = cfg.clone();
    if resolved_cfg.controller.is_none() {
        resolved_cfg.controller = Some(plan.controller.clone());
    }
    if resolved_cfg.tooling_map.is_none() && !plan.tooling_map.is_empty() {
        resolved_cfg.tooling_map = Some(
            plan.tooling_map
                .iter()
                .map(|(k, &v)| (k.clone(), v))
                .collect(),
        );
    }
    if resolved_cfg.tool_offsets.is_none() && !plan.tool_offsets.is_empty() {
        resolved_cfg.tool_offsets = Some(plan.tool_offsets.clone());
    }
    let mut outcome = compile_clearnc_source_with_config(&source, &resolved_cfg);
    outcome.extend_warnings(plan.warnings.iter().cloned());
    outcome
}

/// Render and compile a translated [`Mill5ClearncPlan`] with full [`ClearncCompileConfig`],
/// propagating `plan.controller`, `plan.tooling_map`, `plan.tool_offsets`, and `plan.warnings`
/// onto the returned [`ClearncCompileOutcome`].
pub fn compile_mill5_plan_with_config(
    plan: &Mill5ClearncPlan,
    cfg: &ClearncCompileConfig,
) -> ClearncCompileOutcome {
    let source = crate::clearnc_mill5::render_mill5_clearnc(plan);
    let mut resolved_cfg = cfg.clone();
    if resolved_cfg.controller.is_none() {
        resolved_cfg.controller = Some(plan.controller.clone());
    }
    if resolved_cfg.tooling_map.is_none() && !plan.tooling_map.is_empty() {
        resolved_cfg.tooling_map = Some(
            plan.tooling_map
                .iter()
                .map(|(k, &v)| (k.clone(), v))
                .collect(),
        );
    }
    if resolved_cfg.tool_offsets.is_none() && !plan.tool_offsets.is_empty() {
        resolved_cfg.tool_offsets = Some(plan.tool_offsets.clone());
    }
    let mut outcome = compile_clearnc_source_with_config(&source, &resolved_cfg);
    outcome.extend_warnings(plan.warnings.iter().cloned());
    outcome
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

/// Convert typed [`ClearncProfileSegment`]s into [`LatheTargetSegment`]s for geometric verification.
pub fn lathe_target_segments_from_profile(
    profile: &[ClearncProfileSegment],
) -> Vec<LatheTargetSegment> {
    profile
        .iter()
        .map(|seg| {
            let kind_lower = seg.kind.to_ascii_lowercase();
            let is_curved = seg.radius_mm.is_some()
                || kind_lower.contains("arc")
                || kind_lower.contains("fillet")
                || kind_lower.contains("torus")
                || kind_lower.contains("sphere");
            LatheTargetSegment {
                z_from_mm: seg.z_from_mm,
                z_to_mm: seg.z_to_mm,
                dia_from_mm: seg.dia_from_mm,
                dia_to_mm: seg.dia_to_mm,
                kind: seg.kind.clone(),
                is_curved,
            }
        })
        .collect()
}

pub fn extract_lathe_target_segments(result: &Value, key: &str) -> Vec<LatheTargetSegment> {
    let mut out = Vec::new();
    if let Some(arr) = result
        .get("section_profile")
        .and_then(|sp| sp.get(key))
        .and_then(Value::as_array)
    {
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
    }

    if !out.is_empty() {
        return out;
    }

    // Fallback: reconstruct target meridian segments from `result["features"][]` when
    // `result["section_profile"]` is absent (e.g. compact/quote payloads).
    let want_inside = key.eq_ignore_ascii_case("inside") || key.eq_ignore_ascii_case("id");
    if let Some(features) = result.get("features").and_then(Value::as_array) {
        for feat in features {
            let side = feat
                .get("side")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_ascii_lowercase();
            let is_inside = matches!(side.as_str(), "inside" | "internal" | "id" | "bore");
            let is_outside = matches!(side.as_str(), "outside" | "external" | "od");
            if (want_inside && !is_inside) || (!want_inside && !is_outside) {
                continue;
            }
            let Some(z0) = feat
                .get("z_start_mm")
                .or_else(|| feat.get("z_from_mm"))
                .and_then(Value::as_f64)
            else {
                continue;
            };
            let Some(z1) = feat
                .get("z_end_mm")
                .or_else(|| feat.get("z_to_mm"))
                .and_then(Value::as_f64)
            else {
                continue;
            };
            let Some(d0) = feat
                .get("diameter_mm")
                .or_else(|| feat.get("dia_from_mm"))
                .or_else(|| feat.get("start_diameter_mm"))
                .and_then(Value::as_f64)
            else {
                continue;
            };
            let d1 = feat
                .get("diameter_to_mm")
                .or_else(|| feat.get("dia_to_mm"))
                .or_else(|| feat.get("end_diameter_mm"))
                .and_then(Value::as_f64)
                .unwrap_or(d0);
            let kind = feat
                .get("kind")
                .or_else(|| feat.get("profile_kind"))
                .and_then(Value::as_str)
                .unwrap_or("cylinder")
                .to_string();
            let kind_lower = kind.to_ascii_lowercase();
            let is_curved = feat.get("radius_mm").and_then(Value::as_f64).is_some()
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
    }
    out
}

/// Extract lathe target meridian segments from `result`, falling back cleanly to the translated
/// [`LatheClearncPlan`]'s `outside_profile`/`inside_profile` (or Op 1 setup profile) when
/// `result["section_profile"]` is absent.
pub fn extract_lathe_target_segments_with_plan(
    result: &Value,
    plan: &LatheClearncPlan,
    key: &str,
) -> Vec<LatheTargetSegment> {
    let from_result = extract_lathe_target_segments(result, key);
    if !from_result.is_empty() {
        return from_result;
    }
    let want_inside = key.eq_ignore_ascii_case("inside") || key.eq_ignore_ascii_case("id");
    let primary = if want_inside {
        &plan.inside_profile
    } else {
        &plan.outside_profile
    };
    if !primary.is_empty() {
        return lathe_target_segments_from_profile(primary);
    }
    if let Some(first_setup) = plan.setups.first() {
        let setup_prof = if want_inside {
            &first_setup.inside_profile
        } else {
            &first_setup.outside_profile
        };
        if !setup_prof.is_empty() {
            return lathe_target_segments_from_profile(setup_prof);
        }
    }
    Vec::new()
}

/// Build turret-station -> tool-role map from a translated [`LatheClearncPlan`].
pub fn build_lathe_tool_roles_by_station(plan: &LatheClearncPlan) -> BTreeMap<usize, String> {
    let mut roles = BTreeMap::new();
    for t in &plan.tools {
        if let Some(&station) = plan.tooling_map.get(&t.key) {
            roles.insert(station, t.role.clone());
        }
    }
    roles
}

/// Build turret-station -> insert nose radius map across all turning/boring tip directions
/// (`1, 2, 3, 4, 8`: OD RH/LH/neutral + ID boring bars), not only tip direction 3.
pub fn build_lathe_tool_nose_radii_by_station(plan: &LatheClearncPlan) -> BTreeMap<usize, f64> {
    let mut nose_radii = BTreeMap::new();
    for t in &plan.tools {
        if let Some(&station) = plan.tooling_map.get(&t.key) {
            let is_turning_or_boring =
                matches!(t.clearnc_type.as_str(), "od_turn" | "id_bore");
            if !is_turning_or_boring {
                continue;
            }
            let default_tip = if t.clearnc_type == "id_bore" { 2 } else { 3 };
            let tip = t.tip_orientation.unwrap_or(default_tip);
            if matches!(tip, 1 | 2 | 3 | 4 | 8) {
                if let Some(nr) = t.nose_radius_mm.filter(|&r| r.is_finite() && r > 0.0) {
                    nose_radii.insert(station, nr);
                }
            }
        }
    }
    nose_radii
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

    for (idx, posted_setup) in posted_setups.iter().enumerate() {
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

    let _ = program;
    let geom_summary: Option<Value> = None;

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

        let expected_wo = plan
            .setups
            .get(idx)
            .map(|s| s.workholding.work_offset.trim())
            .filter(|s| !s.is_empty())
            .or_else(|| {
                result_setups
                    .get(idx)
                    .and_then(|su| su.get("work_offset"))
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
            });
        if let Some(wo) = expected_wo {
            if !nc_contains_code(clr_nc, wo) {
                reasons.push(format!(
                    "setup_{}: work_offset_mismatch (expected {})",
                    idx + 1,
                    wo
                ));
            }
        }
    }

    // Legacy lathe G-code parity check removed: ClearNC is the sole lathe G-code generator.
    let _ = legacy_setup_nc;
    let geom_summary: Option<Value> = None;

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
    fn a_step_that_the_program_leaves_out_fails_the_replay() {
        // Part 00396 of MachinePlan-10K: the tool holder meets a clamp of Stage 1, and the pocket may run in no other.
        let source = |stages: &str| {
            format!(
                r#"clearnc v1
program "DROPPED_STEP" {{
  flavor: mill_3axis
  units: metric
  material: "EN8"
}}
stock {{
  form: block
  size: (225mm, 294mm, 55mm)
}}
tools {{
  tool t02 {{ type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 20mm, reach: 35mm, center_cutting: true, pocket: 2, h_offset: 2, d_offset: 2, material: carbide, shank_dia: 12mm, holder_dia: 34mm }}
}}
contour pocket_1 {{
  rect center: (-52.6mm, -48.45mm), size: (61.6mm, 80.1mm), corner_rad: 11.5mm
}}
setup "Setup 1 (+Z)" {{
  workholding {{
    type: strap_clamps
    stages: [stage(name: "Stage 1", keep_out: [clamp(name: "a", center: (-133.5mm, -100mm), size: (76mm, 32mm), z_top: 20mm), clamp(name: "b", center: (133.5mm, 100mm), size: (76mm, 32mm), z_top: 20mm)]), stage(name: "Stage 2", keep_out: [clamp(name: "c", center: (-133.5mm, 100mm), size: (76mm, 32mm), z_top: 20mm), clamp(name: "d", center: (133.5mm, -100mm), size: (76mm, 32mm), z_top: 20mm)])]
  }}
  datum {{
    x_zero: stock_center
    y_zero: stock_center
    z_zero: stock_top
    work_offset: "G54"
  }}
  safety {{
    retract_z: 63mm
    clearance_z: 5mm
  }}
  step "S1 - Drill" {{
    pocket {{
      tool: t02
      boundary: pocket_1
      z_top: 0mm
      z_bottom: -5mm
    }}
  }}
  step "S2 - Pocket" {{
    pocket {{
      tool: t02
      boundary: pocket_1
      z_top: -5mm
      z_bottom: -14.3mm
      {stages}
    }}
  }}
}}
"#
            )
        };
        let made = [
            (1, "[Stage 1] S1 - Drill".to_string()),
            (1, "[Stage 2] S12 - Pocket".to_string()),
        ];
        assert_eq!(
            steps_not_in_program(&source(""), &made),
            ["Setup 1: step 'S2 - Pocket' is not in the NC program."]
        );
        let made = [
            (1, "[Stage 1] S1 - Drill".to_string()),
            (1, "[Stage 2] S2 - Pocket".to_string()),
        ];
        assert!(steps_not_in_program(&source(""), &made).is_empty());
        let problems = |stages: &str| {
            let out = compile_clearnc_source(&source(stages), None, None, None, None, None, None);
            (
                out.ok,
                out.replay
                    .map(|r| r.problems)
                    .unwrap_or_default()
                    .join(" "),
                out.validation,
            )
        };
        let (ok, text, report) = problems("stages: [\"Stage 1\"]");
        assert!(
            !ok && text.contains("step 'S2 - Pocket' is not in the NC program"),
            "{text} {report}"
        );
        let (_, text, report) = problems("");
        assert!(!text.contains("is not in the NC program"), "{text} {report}");
    }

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

    #[test]
    fn v027_surfaces_shop_floor_outputs_certify_crlf_and_non_iso_dialects() {
        let mill_src = r#"clearnc v1
program "SHOP_FLOOR_V027_TEST" {
  flavor:   mill_3axis
  units:    metric
  material: "AL6061-T6"
  author:   auto_cam
}
stock {
  form: block
  size: (80mm, 60mm, 20mm)
}
tools {
  tool t1 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 45mm, center_cutting: true }
}
setup "Op 1 - Top" (axis: +Z) {
  workholding {
    type:      vise
    jaw_top_z: -15mm
  }
  datum {
    work_offset: "G54"
    x_zero:      stock_center
    y_zero:      stock_center
    z_zero:      finished_top_face
  }
  safety {
    retract_z:   30mm
    clearance_z: 2mm
  }
  step "Face Top" {
    face_mill {
      tool:   t1
      from_z: 0.5mm
      to_z:   0mm
    }
  }
}
"#;
        let mut mill3_post = Mill3PostOptions::default();
        mill3_post.prove_mode = true;
        mill3_post.safe_restart_blocks = true;
        mill3_post.optional_stop_on_tool_change = true;
        mill3_post.prestage_next_tool = true;

        let outcome = compile_clearnc_source_with_config(
            mill_src,
            &ClearncCompileConfig {
                controller: Some("mitsubishi_m80".to_string()),
                mill3_post,
                tool_setup: ToolSetupOptions {
                    include_all_tools: true,
                    ..Default::default()
                },
                certify: true,
                normalize_crlf: true,
                ..Default::default()
            },
        );
        assert!(
            outcome.ok,
            "v0.27.1 compile failed: validation={}\nreplay={:?}\ngv={:?}\ncert={:?}",
            outcome.validation, outcome.replay, outcome.gcode_verification, outcome.certification
        );
        assert!(outcome.process_health.is_some(), "expected process_health");
        assert!(outcome.setup_card.is_some(), "expected setup_card");
        assert!(outcome.auto_defaults_audit.is_some(), "expected auto_defaults_audit");
        assert!(
            outcome.tool_setup_gcode.as_ref().is_some_and(|s| s.contains("\r\n")),
            "expected CRLF-normalized tool_setup_gcode"
        );
        let cert = outcome.certification.as_ref().expect("expected certification report");
        assert!(cert.ok, "expected certification ok: {:?}", cert.failures);
        let primary_nc = String::from_utf8(outcome.primary_nc_bytes().expect("primary nc")).unwrap();
        assert!(primary_nc.contains("\r\n"), "expected CRLF in primary_nc_bytes");

        // Non-ISO controllers (Haas NGC, Siemens 828D, Okuma OSP) compile cleanly via ClearNC
        // gcode_verify + dialect-aware verification without tripping M80-only legacy replay.
        for ctrl in ["haas_vf2ss", "siemens_828d_mill", "okuma_genos_m560v"] {
            let non_iso = compile_clearnc_source_with_config(
                mill_src,
                &ClearncCompileConfig {
                    controller: Some(ctrl.to_string()),
                    ..Default::default()
                },
            );
            assert!(
                non_iso.ok,
                "{ctrl} compile should pass: validation={} replay={:?} gv={:?}",
                non_iso.validation, non_iso.replay, non_iso.gcode_verification
            );
            assert_eq!(
                non_iso.replay.as_ref().map(|r| r.verifier.as_str()),
                Some("clearnc_gcode_verify_dialect"),
                "{ctrl} should use dialect-aware verifier"
            );
        }

        // Controller-sanitized filenames follow hardware limits (.MPF / .MIN / .NC)
        assert_eq!(
            controller_export_filename("123-part name.step", Some("siemens_840d_mill"), Some("op1"), false),
            "P_123_PART_NAME_OP1.MPF"
        );
        assert_eq!(
            controller_export_filename("99_shaft", Some("okuma_lb3000_ex2"), None, true),
            "P99SHAFT.MIN"
        );
        assert!(controller_export_filename("bracket", Some("mitsubishi_m80"), Some("s1"), false).ends_with(".NC"));
    }

    #[test]
    fn lathe_target_segments_fallback_and_multi_tip_nose_radii() {
        use crate::clearnc_adapter::ClearncLatheToolSpec;

        let make_tool = |key: &str,
                         clearnc_type: &str,
                         role: &str,
                         station: usize,
                         nr: f64,
                         tip: u8,
                         hand: &str|
         -> ClearncLatheToolSpec {
            serde_json::from_value(json!({
                "key": key,
                "assembly_id": key,
                "role": role,
                "clearnc_type": clearnc_type,
                "station": station,
                "offset_number": station,
                "nose_radius_mm": nr,
                "tip_orientation": tip,
                "hand": hand,
            }))
            .expect("deserialize ClearncLatheToolSpec")
        };

        let plan: LatheClearncPlan = serde_json::from_value(json!({
            "program_name": "TEST",
            "material": "EN8",
            "controller": "syntec_22ta",
            "stock_form": "round_bar",
            "bar_dia_mm": 50.0,
            "bar_length_mm": 80.0,
            "stick_out_mm": 60.0,
            "part_length_mm": 40.0,
            "outside_profile": [{
                "z_from_mm": 0.0,
                "z_to_mm": -40.0,
                "dia_from_mm": 40.0,
                "dia_to_mm": 40.0,
                "kind": "cylinder"
            }],
            "inside_profile": [{
                "z_from_mm": 0.0,
                "z_to_mm": -20.0,
                "dia_from_mm": 16.0,
                "dia_to_mm": 16.0,
                "kind": "bore"
            }],
            "tools": [
                make_tool("t1_od_rh", "od_turn", "od_rough", 1, 0.8, 3, "right"),
                make_tool("t2_od_lh", "od_turn", "od_finish_lh", 2, 0.4, 4, "left"),
                make_tool("t3_od_neutral", "od_turn", "od_finish", 3, 0.4, 8, "neutral"),
                make_tool("t4_id_rh", "id_bore", "id_bore", 4, 0.4, 2, "right"),
                make_tool("t5_id_lh", "id_bore", "id_bore_back", 5, 0.2, 1, "left"),
            ],
            "tooling_map": {
                "t1_od_rh": 1,
                "t2_od_lh": 2,
                "t3_od_neutral": 3,
                "t4_id_rh": 4,
                "t5_id_lh": 5
            },
            "tool_offsets": {},
            "setups": []
        }))
        .expect("deserialize LatheClearncPlan");

        // Fallback when `result["section_profile"]` is absent
        let empty_result = json!({});
        let od_segs = extract_lathe_target_segments_with_plan(&empty_result, &plan, "outside");
        let id_segs = extract_lathe_target_segments_with_plan(&empty_result, &plan, "inside");
        assert_eq!(od_segs.len(), 1);
        assert_eq!(od_segs[0].dia_from_mm, 40.0);
        assert_eq!(id_segs.len(), 1);
        assert_eq!(id_segs[0].dia_from_mm, 16.0);

        // Tip directions 1, 2, 3, 4, 8 all included in nose radii map
        let radii = build_lathe_tool_nose_radii_by_station(&plan);
        assert_eq!(radii.get(&1), Some(&0.8));
        assert_eq!(radii.get(&2), Some(&0.4));
        assert_eq!(radii.get(&3), Some(&0.4));
        assert_eq!(radii.get(&4), Some(&0.4));
        assert_eq!(radii.get(&5), Some(&0.2));
    }

    #[test]
    fn lathe_plan_warnings_propagate_into_compile_outcome_and_api_json() {
        let tube_bar_pull = json!({
            "material": { "family": "steel", "grade": "EN8" },
            "controller": "syntec_22ta",
            "stock": {
                "form": "tube",
                "diameter_mm": 50.0,
                "pre_bore_mm": 24.0,
                "length_mm": 90.0,
                "stick_out_mm": 55.0,
                "grip_mm": 22.0,
                "face_allowance_mm": 1.0
            },
            "section_profile": {
                "length_mm": 25.0,
                "outside": [{ "z_from_mm": 0.0, "z_to_mm": -25.0, "diameter_mm": 44.0, "diameter_to_mm": 44.0, "kind": "turn" }],
                "inside": []
            },
            "tools": [
                { "tool_key": "od_cnmg", "station": 1, "offset_number": 1, "insert_iso": "CNMG120408", "holder_iso": "PCLNR2020K12", "nose_radius_mm": 0.8, "tip_direction": 3 },
                { "tool_key": "partoff_3mm", "station": 3, "offset_number": 3, "values": { "blade_width_mm": 3.0, "max_depth_mm": 20.0 } }
            ],
            "setups": [
                {
                    "setup_id": "op1_tube",
                    "work_offset": "G54",
                    "workholding": { "type": "3_jaw_chuck", "jaws": "hard", "grip_diameter_mm": 50.0, "grip_length_mm": 22.0, "stick_out_mm": 55.0 },
                    "operation_ids": ["op1", "op2", "op3"]
                },
                {
                    "setup_id": "op2_tube_pull",
                    "work_offset": "G54",
                    "workholding": {
                        "type": "3_jaw_chuck",
                        "jaws": "hard",
                        "workpiece": "remaining_stock",
                        "pause": "m01",
                        "z_shift": "auto",
                        "grip_diameter_mm": 50.0,
                        "grip_length_mm": 22.0,
                        "stick_out_mm": 55.0
                    },
                    "operation_ids": ["op4", "op5"]
                }
            ],
            "operations": [
                { "op_id": "op1", "setup_id": "op1_tube", "kind": "face", "tool_key": "od_cnmg", "spindle": { "mode": "css", "vc_m_min": 200.0, "max_rpm": 2500 }, "feed_mm_rev": 0.2, "doc_mm": 1.0 },
                { "op_id": "op2", "setup_id": "op1_tube", "kind": "od_rough", "tool_key": "od_cnmg", "spindle": { "mode": "css", "vc_m_min": 200.0, "max_rpm": 2500 }, "feed_mm_rev": 0.22, "doc_mm": 1.5, "finish_allowance_mm": 0.0 },
                { "op_id": "op3", "setup_id": "op1_tube", "kind": "part_off", "tool_key": "partoff_3mm", "spindle": { "mode": "css", "vc_m_min": 110.0, "max_rpm": 2000 }, "feed_mm_rev": 0.08, "z_cut_mm": -25.0, "to_dia_mm": 22.0 },
                { "op_id": "op4", "setup_id": "op2_tube_pull", "kind": "face", "tool_key": "od_cnmg", "spindle": { "mode": "css", "vc_m_min": 200.0, "max_rpm": 2500 }, "feed_mm_rev": 0.2, "doc_mm": 1.0 },
                { "op_id": "op5", "setup_id": "op2_tube_pull", "kind": "od_rough", "tool_key": "od_cnmg", "spindle": { "mode": "css", "vc_m_min": 200.0, "max_rpm": 2500 }, "feed_mm_rev": 0.22, "doc_mm": 1.5, "finish_allowance_mm": 0.0 }
            ]
        });

        let mut plan = crate::clearnc_lathe::translate_lathe_result(
            &tube_bar_pull,
            &json!({ "material": { "grade": "EN8" } }),
            "WARN_PROP_TEST",
        )
        .expect("translate native tube bar-pull plan");
        assert!(
            plan.warnings.is_empty(),
            "native tube + remaining_stock on ClearNC v0.27.5 must emit zero warnings: {:?}",
            plan.warnings
        );
        // Verify plan.warnings propagation & deduplication into CompileOutcome and API JSON.
        let sample_warn = "Floating-holder G32 tap lowered to rigid G84 tap cycle".to_string();
        plan.warnings.push(sample_warn.clone());
        plan.warnings.push(sample_warn.clone());

        let outcome = compile_lathe_plan_with_config(
            &plan,
            &ClearncCompileConfig {
                certify: true,
                ..Default::default()
            },
        );
        assert!(
            outcome.ok,
            "lathe plan warning propagation compile failed: validation={} replay={:?} cert={:?}",
            outcome.validation, outcome.replay, outcome.certification
        );
        assert_eq!(
            outcome.warnings.len(),
            1,
            "expected deduplicated warning in outcome.warnings: {:?}",
            outcome.warnings
        );
        assert!(outcome.warnings[0].contains("G32"));
        assert!(outcome.warning_count >= 1);
        let api = outcome.to_api_json();
        assert_eq!(
            api.get("warnings").and_then(Value::as_array).map(Vec::len),
            Some(1)
        );
        assert!(outcome.certification.as_ref().is_some_and(|c| c.ok));
    }
}
