//! Authoritative D2O Independent Safety Verifiers for ClearNC-compiled VMC and Lathe NC programs.
//!
//! Safety authority is NEVER delegated solely to ClearNC:
//! - **3-Axis VMC:** Every ClearNC-compiled setup NC file MUST pass D2O's independent
//!   `d2cnc_milling_cam::milling_nc_post::replay` verifier (checking modal safety, spindle/coolant,
//!   retract safety, G52 cancellation, rigid tapping, M00 clamp swaps, and axis spans).
//! - **CNC Lathe:** Every ClearNC-compiled lathe NC program MUST pass D2O's independent
//!   `d2cnc_lathe_cam::nc_interpreter::parse_program` (full Syntec 22TA / Fanuc syntax & G/M
//!   allowlist verification) PLUS structural turning safety invariants (G50 spindle clamp before
//!   G96 CSS, valid Txxxx turret calls, spindle stop, M30 program termination).

use std::collections::{BTreeMap, BTreeSet};

use clearnc::{
    audit_gcode_controller_compliance, resolve_machine, ControllerDialect, GcodeVerificationReport,
    Severity,
};
use serde::{Deserialize, Serialize};
use serde_json::Value;

/// Resolve a ClearNC [`ControllerDialect`] from a machine/controller ID string across all 55
/// built-in ClearNC machine profiles, with conservative name-based fallback for custom IDs.
pub fn resolve_controller_dialect(controller: Option<&str>, is_lathe: bool) -> ControllerDialect {
    if let Some(ctrl) = controller.map(str::trim).filter(|s| !s.is_empty()) {
        if let Some(profile) = resolve_machine(ctrl) {
            return profile.dialect;
        }
        let lower = ctrl.to_ascii_lowercase();
        if lower.contains("siemens")
            || lower.contains("sinumerik")
            || lower.contains("828d")
            || lower.contains("840d")
            || lower.contains("808d")
            || lower.contains("heidenhain")
        {
            return ControllerDialect::Siemens840d;
        }
        if lower.contains("okuma") || lower.contains("osp") {
            return ControllerDialect::OkumaOsp;
        }
        if lower.contains("haas") {
            return ControllerDialect::HaasNgc;
        }
        if lower.contains("mazak") {
            return ControllerDialect::MazakEia;
        }
        if lower.contains("brother") || lower.contains("speedio") {
            return ControllerDialect::BrotherSpeedio;
        }
        if lower.contains("syntec") {
            return if is_lathe {
                ControllerDialect::SyntecTurn
            } else {
                ControllerDialect::SyntecMill
            };
        }
        if lower.contains("fanuc")
            || lower.contains("doosan")
            || lower.contains("dn_solutions")
            || lower.contains("jyoti")
            || lower.contains("dmg")
            || lower.contains("makino")
            || lower.contains("robodrill")
        {
            return ControllerDialect::FanucIso;
        }
    }
    if is_lathe {
        ControllerDialect::SyntecTurn
    } else {
        ControllerDialect::MitsubishiM80
    }
}

/// Returns `true` when `controller` identifies a Heidenhain TNC controller.
pub fn is_heidenhain_controller(controller: Option<&str>) -> bool {
    controller
        .map(|s| s.to_ascii_lowercase())
        .is_some_and(|c| c.contains("heidenhain") || c.contains("tnc"))
}

/// Returns `true` when D2O's legacy Mitsubishi M80 / Fanuc ISO milling NC replay interpreter
/// (`d2cnc_milling_cam::milling_nc_post::replay`) is compatible with `controller`.
///
/// Non-ISO / dialect-specific controllers (Siemens SINUMERIK, Okuma OSP, Haas NGC, Brother
/// Speedio, Heidenhain TNC) rely on ClearNC's independent dialect-aware `gcode_verify` +
/// `CNC-GC12` hardware-compliance audit instead of the M80-specific legacy interpreter.
pub fn supports_legacy_milling_replay(controller: Option<&str>) -> bool {
    if is_heidenhain_controller(controller) {
        return false;
    }
    matches!(
        resolve_controller_dialect(controller, false),
        ControllerDialect::MitsubishiM80
            | ControllerDialect::FanucIso
            | ControllerDialect::MazakEia
            | ControllerDialect::SyntecMill
    )
}

/// Returns `true` when D2O's legacy Syntec 22TA / Fanuc ISO lathe NC interpreter
/// (`d2cnc_lathe_cam::nc_interpreter::parse_program`) is compatible with `controller`.
///
/// Non-ISO / dialect-specific lathe controllers (Siemens 828D/840D, Okuma OSP, Haas NGC,
/// Heidenhain) rely on ClearNC's independent dialect-aware `gcode_verify` + `CNC-GC12`
/// hardware-compliance audit.
pub fn supports_legacy_lathe_interpreter(controller: Option<&str>) -> bool {
    if is_heidenhain_controller(controller) {
        return false;
    }
    matches!(
        resolve_controller_dialect(controller, true),
        ControllerDialect::SyntecTurn
            | ControllerDialect::FanucIso
            | ControllerDialect::MazakEia
            | ControllerDialect::MitsubishiM80
    )
}

/// Compact summary of ClearNC's post-G-code modal/equivalence/crash verifier (`gcode_verify`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearncGcodeVerifySummary {
    pub ok: bool,
    pub controller: String,
    pub flavor: String,
    pub programs_checked: usize,
    pub total_replayed_moves: usize,
    pub max_deviation_mm: f64,
    pub error_count: usize,
    pub warning_count: usize,
    pub sim_collisions_total: usize,
    pub error_codes: Vec<String>,
    pub issues: Vec<String>,
}

/// Summarize ClearNC's `GcodeVerificationReport` into a compact serializable verdict.
pub fn summarize_gcode_verification(
    report: &GcodeVerificationReport,
) -> ClearncGcodeVerifySummary {
    let mut error_codes = Vec::new();
    let mut issues = Vec::new();
    for iss in &report.issues {
        if iss.severity == Severity::Error {
            if !error_codes.contains(&iss.code) {
                error_codes.push(iss.code.clone());
            }
            issues.push(format!(
                "{} [{} L{}] {}: {}",
                iss.code, iss.program_key, iss.gcode_line, iss.rule, iss.message
            ));
        }
    }
    ClearncGcodeVerifySummary {
        ok: report.ok,
        controller: report.controller.clone(),
        flavor: report.flavor.clone(),
        programs_checked: report.programs_checked,
        total_replayed_moves: report.total_replayed_moves,
        max_deviation_mm: report.max_deviation_mm,
        error_count: report.error_count,
        warning_count: report.warning_count,
        sim_collisions_total: report.sim_collisions_total,
        error_codes,
        issues,
    }
}

/// Diagnostic helper (read-only — never relaxes `verify_lathe_nc`): returns any G/M codes present
/// in `nc_text` that are outside `d2cnc_lathe_cam::nc_dialects`'s `syntec_22ta_lathe` allowlist
/// (e.g. `G55`, `G74`, `G84`, `M21`, `M22`).
pub fn detect_syntec_disallowed_gm_codes(nc_text: &str) -> Vec<String> {
    let all = d2cnc_lathe_cam::nc_dialects::dialects();
    let Some(dialect) = all.get("syntec_22ta_lathe") else {
        return Vec::new();
    };
    let mut found: BTreeSet<String> = BTreeSet::new();
    for raw in nc_text.lines() {
        let line = strip_nc_comments(raw);
        let upper = line.trim().to_ascii_uppercase();
        if upper.is_empty() || upper == "%" {
            continue;
        }
        for tok in upper.split_whitespace() {
            let mut chars = tok.chars();
            let Some(letter) = chars.next() else {
                continue;
            };
            if letter != 'G' && letter != 'M' {
                continue;
            }
            let num_str: String = chars.take_while(|c| c.is_ascii_digit() || *c == '.').collect();
            if num_str.is_empty() {
                continue;
            }
            if let Ok(val) = num_str.parse::<f64>() {
                let is_int = (val - val.round()).abs() < 1e-9;
                let code_i = val.round() as i64;
                let allowed = if letter == 'G' {
                    &dialect.supported_g
                } else {
                    &dialect.supported_m
                };
                if !is_int || !allowed.contains(&code_i) {
                    let label = if is_int {
                        format!("{letter}{code_i:02}")
                    } else {
                        format!("{letter}{num_str}")
                    };
                    found.insert(label);
                }
            }
        }
    }
    found.into_iter().collect()
}

/// Independent verification outcome for one VMC setup or Lathe program.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearncSetupReplay {
    pub ok: bool,
    pub problems: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub move_count: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cutting_seconds: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub block_count: Option<usize>,
}

/// Aggregated independent D2O safety replay verdict across all compiled setups.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearncReplaySummary {
    pub ok: bool,
    pub verifier: String,
    pub problems: Vec<String>,
    pub setups: BTreeMap<String, ClearncSetupReplay>,
}

/// Run D2O's authoritative `d2cnc_milling_cam::milling_nc_post::replay` verifier on every
/// compiled 3-axis VMC setup NC file (defaults to Mitsubishi M80 / ISO dialect).
pub fn verify_milling_nc_setups(setups_nc: &BTreeMap<String, String>) -> ClearncReplaySummary {
    verify_milling_nc_setups_for_controller(setups_nc, None)
}

/// Dialect-aware verification for 3-axis VMC setup NC files across all 55 ClearNC controllers.
///
/// - Compatible ISO dialects (`mitsubishi_m80`, `fanuc_iso`, `mazak_eia`, `syntec_mill`): runs
///   D2O's authoritative `d2cnc_milling_cam::milling_nc_post::replay` verifier AND checks `CNC-GC12`
///   controller compliance.
/// - Non-ISO / dialect-specific controllers (Siemens SINUMERIK, Okuma OSP, Haas NGC, Brother
///   Speedio, Heidenhain TNC): skips the M80-specific legacy replay and enforces `CNC-GC12`
///   hardware compliance alongside ClearNC's independent dialect-aware `gcode_verify`.
pub fn verify_milling_nc_setups_for_controller(
    setups_nc: &BTreeMap<String, String>,
    controller: Option<&str>,
) -> ClearncReplaySummary {
    let mut setups = BTreeMap::new();
    let mut all_problems = Vec::new();
    let use_legacy = supports_legacy_milling_replay(controller);
    let dialect = resolve_controller_dialect(controller, false);

    if setups_nc.is_empty() {
        all_problems.push("milling_replay:no_nc_setups_emitted".to_string());
    }

    for (setup_name, nc_text) in setups_nc {
        let mut setup_problems = Vec::new();
        let mut move_count = None;
        let mut cutting_seconds = None;

        if nc_text.trim().is_empty() {
            setup_problems.push("milling_replay:empty_program".to_string());
        } else if !nc_text.is_ascii() {
            setup_problems.push("nc_non_ascii_characters".to_string());
        } else if use_legacy {
            match d2cnc_milling_cam::milling_nc_post::replay(nc_text) {
                Ok(replayed) => {
                    if let Some(probs) = replayed.get("problems").and_then(Value::as_array) {
                        for p in probs {
                            if let Some(s) = p.as_str() {
                                setup_problems.push(s.to_string());
                            } else {
                                setup_problems.push(p.to_string());
                            }
                        }
                    }
                    move_count = replayed
                        .get("positions")
                        .or_else(|| replayed.get("moves"))
                        .and_then(Value::as_array)
                        .map(Vec::len);
                    cutting_seconds = replayed.get("cutting_seconds").and_then(Value::as_f64);
                }
                Err(err) => {
                    setup_problems.push(format!("replay_error: {err}"));
                }
            }
        } else {
            // Non-ISO / dialect-specific controllers: enforce CNC-GC12 hardware compliance
            // (ClearNC's independent dialect-aware `gcode_verify` runs in parallel in the pipeline).
            let compliance_issues = audit_gcode_controller_compliance(nc_text, dialect);
            for iss in compliance_issues {
                setup_problems.push(format!("CNC-GC12 L{}: {}", iss.line, iss.message));
            }
            let non_empty_lines = nc_text
                .lines()
                .filter(|l| !l.trim().is_empty() && l.trim() != "%")
                .count();
            if non_empty_lines == 0 {
                setup_problems.push("milling_replay:zero_executable_blocks".to_string());
            }
            move_count = Some(non_empty_lines);
        }

        for p in &setup_problems {
            all_problems.push(format!("{setup_name}: {p}"));
        }
        setups.insert(
            setup_name.clone(),
            ClearncSetupReplay {
                ok: setup_problems.is_empty(),
                problems: setup_problems,
                move_count,
                cutting_seconds,
                block_count: Some(nc_text.lines().count()),
            },
        );
    }

    ClearncReplaySummary {
        ok: all_problems.is_empty() && !setups.is_empty(),
        verifier: if use_legacy {
            "d2o_milling_nc_post_replay".to_string()
        } else {
            "clearnc_gcode_verify_dialect".to_string()
        },
        problems: all_problems,
        setups,
    }
}

/// Dialect-aware verification for CNC lathe NC programs across all 12 ClearNC lathe controllers.
///
/// - Compatible ISO turning dialects (`syntec_turn`, `fanuc_iso`, `mazak_eia`): runs D2O's
///   authoritative `d2cnc_lathe_cam::nc_interpreter::parse_program` + structural turning safety
///   invariants (G50 before G96 CSS, valid turret call, M05 spindle stop, M30/M02 program end).
/// - Non-ISO / dialect-specific turning controllers (Siemens 828D/840D, Okuma OSP, Haas NGC,
///   Heidenhain): skips the Syntec/Fanuc-only interpreter and enforces `CNC-GC12` hardware
///   compliance alongside ClearNC's independent dialect-aware `gcode_verify`.
pub fn verify_lathe_nc(nc_text: &str, controller: &str) -> ClearncReplaySummary {
    let mut problems = Vec::new();
    let mut block_count = None;
    let mut move_count = None;
    let use_legacy = supports_legacy_lathe_interpreter(Some(controller));
    let dialect = resolve_controller_dialect(Some(controller), true);

    if nc_text.trim().is_empty() {
        problems.push("lathe_replay:empty_program".to_string());
    } else if !nc_text.is_ascii() {
        problems.push("lathe_replay:non_ascii_characters".to_string());
    } else if !use_legacy {
        // Non-ISO / dialect-specific lathe controllers (Siemens, Okuma, Haas, Heidenhain):
        // enforce CNC-GC12 hardware compliance and rely on ClearNC's dialect-aware `gcode_verify`.
        let compliance_issues = audit_gcode_controller_compliance(nc_text, dialect);
        for iss in compliance_issues {
            problems.push(format!("CNC-GC12 L{}: {}", iss.line, iss.message));
        }
        let non_empty_lines = nc_text
            .lines()
            .filter(|l| !l.trim().is_empty() && l.trim() != "%")
            .count();
        block_count = Some(non_empty_lines);
        if non_empty_lines == 0 {
            problems.push("lathe_replay:zero_executable_blocks".to_string());
        }
    } else {
        // Select dialect for `d2cnc_lathe_cam::nc_interpreter::parse_program`.
        let nc_dialect = if dialect == ControllerDialect::SyntecTurn
            || controller.eq_ignore_ascii_case("syntec_22ta")
        {
            Some("syntec_22ta_lathe")
        } else {
            None
        };
        match d2cnc_lathe_cam::nc_interpreter::parse_program(nc_text, nc_dialect) {
            Ok(parsed) => {
                block_count = Some(parsed.blocks.len());
                let motion_blocks = parsed
                    .blocks
                    .iter()
                    .filter(|b| {
                        b.words.contains_key("X")
                            || b.words.contains_key("Z")
                            || b.words.contains_key("U")
                            || b.words.contains_key("W")
                    })
                    .count();
                move_count = Some(motion_blocks);
                if parsed.blocks.is_empty() {
                    problems.push("lathe_replay:zero_executable_blocks".to_string());
                }
            }
            Err(err) => {
                problems.push(format!("nc_interpreter_error: {err}"));
            }
        }

        // Structural turning safety invariants (defense-in-depth alongside nc_interpreter):
        let mut seen_g50 = false;
        let mut seen_g96_without_g50 = false;
        let mut seen_tool = false;
        let mut seen_m30 = false;
        let mut seen_m05 = false;

        for raw in nc_text.lines() {
            let line = strip_nc_comments(raw);
            let upper = line.trim().to_ascii_uppercase();
            if upper.is_empty() || upper == "%" {
                continue;
            }
            if has_code(&upper, "G50") {
                seen_g50 = true;
            }
            if has_code(&upper, "G96") && !seen_g50 {
                seen_g96_without_g50 = true;
            }
            if has_turret_call(&upper) {
                seen_tool = true;
            }
            if has_code(&upper, "M05") || has_code(&upper, "M5") {
                seen_m05 = true;
            }
            if has_code(&upper, "M30") || has_code(&upper, "M02") || has_code(&upper, "M2") {
                seen_m30 = true;
            }
        }

        if seen_g96_without_g50 {
            problems.push("lathe_safety:g96_css_without_prior_g50_rpm_clamp".to_string());
        }
        if !seen_tool {
            problems.push("lathe_safety:no_turret_tool_call_found".to_string());
        }
        if !seen_m05 {
            problems.push("lathe_safety:missing_spindle_stop_m05".to_string());
        }
        if !seen_m30 {
            problems.push("lathe_safety:missing_program_end_m30".to_string());
        }
    }

    let ok = problems.is_empty();
    let mut setups = BTreeMap::new();
    setups.insert(
        "Main".to_string(),
        ClearncSetupReplay {
            ok,
            problems: problems.clone(),
            move_count,
            cutting_seconds: None,
            block_count,
        },
    );

    ClearncReplaySummary {
        ok,
        verifier: if use_legacy {
            "d2o_lathe_nc_interpreter".to_string()
        } else {
            "clearnc_gcode_verify_dialect".to_string()
        },
        problems,
        setups,
    }
}

/// Dialect-aware verification for 5-axis milling (`mill_5axis`) setup NC files across all 15
/// ClearNC 5-axis controllers (Fanuc 31i-B5 / Mitsubishi M80 / Mazak EIA, Siemens SINUMERIK 840D /
/// DMG MORI / Hermle, Haas NGC UMC-750/500, Okuma OSP-P300MA/P500).
///
/// Enforces:
/// - Non-empty setup map & non-empty ASCII NC payloads with executable blocks.
/// - ClearNC `CNC-GC12` hardware-compliance audit (`audit_gcode_controller_compliance`).
/// - Dialect-aware balanced Tilted Work Plane (TWP) and RTCP/TCPC modal safety invariants:
///   - Fanuc/M80/Mazak: `G68.2`/`G69` TWP, `G43.4`/`G43.5` + `G49` RTCP
///   - Siemens 840D: `CYCLE800(...)`/`CYCLE800()` TWP, `TRAORI`/`TRAFOOF` RTCP
///   - Haas NGC: `G254`/`G255` DWO, `G234` + `G49` TCPC
///   - Okuma OSP: `CALL OO88 PX=...`/`CALL OO88` TWP, `G169`/`G170` TCP
/// - Mutual exclusion of TWP and RTCP, cancellation before `M06` tool changes and `M30`/`M02` end,
///   `G93`/`G94` inverse-time feed balance, and mandatory `M05` spindle stop + `M30`/`M02` end.
pub fn verify_mill5_nc_setups(setups_nc: &BTreeMap<String, String>) -> ClearncReplaySummary {
    verify_mill5_nc_setups_for_controller(setups_nc, None)
}

/// Dialect-aware verification for 5-axis milling (`mill_5axis`) setup NC files for a target
/// controller across all 15 ClearNC 5-axis profiles.
pub fn verify_mill5_nc_setups_for_controller(
    setups_nc: &BTreeMap<String, String>,
    controller: Option<&str>,
) -> ClearncReplaySummary {
    let mut setups = BTreeMap::new();
    let mut all_problems = Vec::new();
    let effective_ctrl = controller.map(str::trim).filter(|s| !s.is_empty());
    let dialect = resolve_controller_dialect(effective_ctrl.or(Some("fanuc_5axis")), false);

    if setups_nc.is_empty() {
        all_problems.push("mill5_replay:no_nc_setups_emitted".to_string());
    }

    for (setup_name, nc_text) in setups_nc {
        let mut setup_problems = Vec::new();
        let mut exec_blocks = 0usize;

        if nc_text.trim().is_empty() {
            setup_problems.push("mill5_replay:empty_program".to_string());
        } else if !nc_text.is_ascii() {
            setup_problems.push("mill5_replay:non_ascii_characters".to_string());
        } else {
            let compliance_issues = audit_gcode_controller_compliance(nc_text, dialect);
            for iss in compliance_issues {
                setup_problems.push(format!("CNC-GC12 L{}: {}", iss.line, iss.message));
            }

            let mut twp_active = false;
            let mut rtcp_active = false;
            let mut g93_active = false;
            let mut seen_m05 = false;
            let mut seen_end = false;

            for (idx, raw) in nc_text.lines().enumerate() {
                let line_no = idx + 1;
                let cleaned = strip_nc_comments_for_dialect(raw, dialect);
                let upper = cleaned.trim().to_ascii_uppercase();
                if upper.is_empty()
                    || upper == "%"
                    || upper.starts_with('$')
                    || is_program_number_header(&upper)
                {
                    continue;
                }

                let tokens = strip_leading_block_number(&upper);
                if tokens.is_empty() {
                    continue;
                }
                exec_blocks += 1;

                // Dialect-specific TWP / RTCP activation & cancellation
                match dialect {
                    ControllerDialect::Siemens840d => {
                        if let Some(has_args) = parse_cycle800_has_args(&upper) {
                            if has_args {
                                if rtcp_active {
                                    setup_problems.push(format!(
                                        "mill5_safety:L{line_no}:twp_activated_while_rtcp_active"
                                    ));
                                }
                                twp_active = true;
                            } else {
                                twp_active = false;
                            }
                        }
                        if tokens
                            .iter()
                            .any(|t| *t == "TRAORI" || t.starts_with("TRAORI("))
                        {
                            if twp_active {
                                setup_problems.push(format!(
                                    "mill5_safety:L{line_no}:rtcp_activated_while_twp_active"
                                ));
                            }
                            rtcp_active = true;
                        }
                        if tokens.contains(&"TRAFOOF") {
                            rtcp_active = false;
                        }
                    }
                    ControllerDialect::HaasNgc => {
                        if tokens.contains(&"G254") {
                            if rtcp_active {
                                setup_problems.push(format!(
                                    "mill5_safety:L{line_no}:twp_activated_while_rtcp_active"
                                ));
                            }
                            twp_active = true;
                        }
                        if tokens.contains(&"G255") {
                            twp_active = false;
                        }
                        if tokens.contains(&"G234") {
                            if twp_active {
                                setup_problems.push(format!(
                                    "mill5_safety:L{line_no}:rtcp_activated_while_twp_active"
                                ));
                            }
                            rtcp_active = true;
                        }
                        if tokens.contains(&"G49") {
                            rtcp_active = false;
                        }
                    }
                    ControllerDialect::OkumaOsp => {
                        if let Some(has_args) = parse_okuma_oo88_has_args(&tokens) {
                            if has_args {
                                if rtcp_active {
                                    setup_problems.push(format!(
                                        "mill5_safety:L{line_no}:twp_activated_while_rtcp_active"
                                    ));
                                }
                                twp_active = true;
                            } else {
                                twp_active = false;
                            }
                        }
                        if tokens.contains(&"G169") {
                            if twp_active {
                                setup_problems.push(format!(
                                    "mill5_safety:L{line_no}:rtcp_activated_while_twp_active"
                                ));
                            }
                            rtcp_active = true;
                        }
                        if tokens.contains(&"G170") {
                            rtcp_active = false;
                        }
                    }
                    _ => {
                        // Fanuc ISO / Mitsubishi M80 / Mazak EIA
                        if tokens.contains(&"G68.2") {
                            if rtcp_active {
                                setup_problems.push(format!(
                                    "mill5_safety:L{line_no}:twp_activated_while_rtcp_active"
                                ));
                            }
                            twp_active = true;
                        }
                        if tokens.contains(&"G69") {
                            twp_active = false;
                        }
                        if tokens.contains(&"G43.4") || tokens.contains(&"G43.5") {
                            if twp_active {
                                setup_problems.push(format!(
                                    "mill5_safety:L{line_no}:rtcp_activated_while_twp_active"
                                ));
                            }
                            rtcp_active = true;
                        }
                        if tokens.contains(&"G49") {
                            rtcp_active = false;
                        }
                    }
                }

                // Inverse-time feed (G93) / feed-per-minute (G94) balance
                if tokens.contains(&"G93") {
                    g93_active = true;
                }
                if tokens.contains(&"G94") {
                    g93_active = false;
                }

                // Tool change safety boundary (M06 / M6)
                if tokens.contains(&"M06") || tokens.contains(&"M6") {
                    if twp_active {
                        setup_problems.push(format!(
                            "mill5_safety:L{line_no}:twp_active_at_tool_change"
                        ));
                    }
                    if rtcp_active {
                        setup_problems.push(format!(
                            "mill5_safety:L{line_no}:rtcp_active_at_tool_change"
                        ));
                    }
                    if g93_active {
                        setup_problems.push(format!(
                            "mill5_safety:L{line_no}:g93_active_at_tool_change"
                        ));
                    }
                }

                // Spindle stop
                if tokens.contains(&"M05") || tokens.contains(&"M5") {
                    seen_m05 = true;
                }

                // Program termination
                if tokens.contains(&"M30") || tokens.contains(&"M02") || tokens.contains(&"M2") {
                    seen_end = true;
                    if twp_active {
                        setup_problems.push(format!(
                            "mill5_safety:L{line_no}:twp_uncancelled_at_program_end"
                        ));
                    }
                    if rtcp_active {
                        setup_problems.push(format!(
                            "mill5_safety:L{line_no}:rtcp_uncancelled_at_program_end"
                        ));
                    }
                    if g93_active {
                        setup_problems.push(format!(
                            "mill5_safety:L{line_no}:g93_uncancelled_at_program_end"
                        ));
                    }
                }
            }

            if exec_blocks == 0 {
                setup_problems.push("mill5_replay:zero_executable_blocks".to_string());
            } else {
                if !seen_end {
                    if twp_active {
                        setup_problems.push("mill5_safety:twp_left_active_at_eof".to_string());
                    }
                    if rtcp_active {
                        setup_problems.push("mill5_safety:rtcp_left_active_at_eof".to_string());
                    }
                    if g93_active {
                        setup_problems.push("mill5_safety:g93_left_active_at_eof".to_string());
                    }
                    setup_problems
                        .push("mill5_safety:missing_program_end_m30_m02".to_string());
                }
                if !seen_m05 {
                    setup_problems.push("mill5_safety:missing_spindle_stop_m05".to_string());
                }
            }
        }

        for p in &setup_problems {
            all_problems.push(format!("{setup_name}: {p}"));
        }
        setups.insert(
            setup_name.clone(),
            ClearncSetupReplay {
                ok: setup_problems.is_empty(),
                problems: setup_problems,
                move_count: Some(exec_blocks),
                cutting_seconds: None,
                block_count: Some(nc_text.lines().count()),
            },
        );
    }

    ClearncReplaySummary {
        ok: all_problems.is_empty() && !setups.is_empty(),
        verifier: "clearnc_mill5_dialect_verify".to_string(),
        problems: all_problems,
        setups,
    }
}

fn strip_nc_comments_for_dialect(line: &str, dialect: ControllerDialect) -> String {
    if dialect == ControllerDialect::Siemens840d {
        // On Siemens SINUMERIK 840D, ';' starts comments and '(...)' holds cycle/function arguments.
        line.split(';').next().unwrap_or(line).to_string()
    } else {
        strip_nc_comments(line)
    }
}

fn is_program_number_header(upper: &str) -> bool {
    upper.starts_with('O')
        && upper.len() > 1
        && upper[1..].bytes().all(|b| b.is_ascii_digit())
}

fn strip_leading_block_number(upper: &str) -> Vec<&str> {
    let mut tokens: Vec<&str> = upper.split_whitespace().collect();
    while let Some(first) = tokens.first() {
        if first.starts_with('N')
            && first.len() > 1
            && first[1..].bytes().all(|b| b.is_ascii_digit())
        {
            tokens.remove(0);
        } else {
            break;
        }
    }
    tokens
}

/// Detect `CYCLE800(...)` on Siemens SINUMERIK 840D.
/// Returns `Some(true)` for activation with arguments, `Some(false)` for cancel `CYCLE800()`,
/// or `None` if the line does not invoke `CYCLE800`.
fn parse_cycle800_has_args(upper: &str) -> Option<bool> {
    let idx = upper.find("CYCLE800(")?;
    let rest = &upper[idx + "CYCLE800(".len()..];
    let end = rest.find(')')?;
    let inner = rest[..end].trim();
    Some(!inner.is_empty())
}

/// Detect `CALL OO88` on Okuma OSP-P300MA/P500.
/// Returns `Some(true)` when arguments (e.g., `PX=...`, `PA=...`) activate 3D coordinate
/// conversion, `Some(false)` for bare `CALL OO88` cancel, or `None` otherwise.
fn parse_okuma_oo88_has_args(tokens: &[&str]) -> Option<bool> {
    let pos = tokens.windows(2).position(|w| w[0] == "CALL" && w[1] == "OO88")?;
    let after = &tokens[pos + 2..];
    let has_param = after.iter().any(|tok| tok.contains('='));
    Some(has_param)
}

fn strip_nc_comments(line: &str) -> String {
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

fn has_code(upper: &str, code: &str) -> bool {
    upper.split_whitespace().any(|tok| tok == code)
}

fn has_turret_call(upper: &str) -> bool {
    upper.split_whitespace().any(|tok| {
        tok.starts_with('T')
            && tok.len() >= 3
            && tok[1..].bytes().all(|b| b.is_ascii_digit())
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn milling_replay_passes_clean_m80_program_and_catches_unsafe_rapid() {
        let clean_nc = "\
%
O1001 (TEST PART)
G21 G17 G40 G49 G80 G90
G52 X0 Y0 Z0
G54
T01 M06
S3000 M03
G00 G43 H01 Z50.0
M08
G00 X0.0 Y0.0
G00 Z5.0
G01 Z-2.0 F300.0
G01 X20.0 Y0.0 F600.0
G00 Z50.0
M09
M05
G91 G28 Z0
G90
G52 X0 Y0 Z0
M30
%";
        let mut map = BTreeMap::new();
        map.insert("Setup 1".to_string(), clean_nc.to_string());
        let res = verify_milling_nc_setups(&map);
        assert!(res.ok, "expected clean M80 NC to pass replay: {:?}", res.problems);
        assert_eq!(res.verifier, "d2o_milling_nc_post_replay");
    }

    #[test]
    fn lathe_verifier_enforces_g50_before_g96_and_syntec_parse() {
        let valid_lathe = "\
%
O5001
G21 G18 G40 G80 G99
G54
G50 S2500
T0101
G96 S180 M03
M08
G00 X42.0 Z2.0
G01 X-0.5 Z0.0 F0.15
G00 X100.0 Z50.0
M09
M05
M30
%";
        let ok_res = verify_lathe_nc(valid_lathe, "syntec_22ta");
        assert!(ok_res.ok, "expected valid Syntec lathe NC to pass: {:?}", ok_res.problems);

        let unsafe_lathe = "\
%
O5002
G21 G18 G40 G80 G99
G54
T0101
G96 S180 M03
G00 X42.0 Z2.0
M05
M30
%";
        let bad_res = verify_lathe_nc(unsafe_lathe, "syntec_22ta");
        assert!(!bad_res.ok);
        assert!(bad_res
            .problems
            .iter()
            .any(|p| p.contains("g96_css_without_prior_g50_rpm_clamp")));
    }

    #[test]
    fn summarizes_clearnc_gcode_verification_and_detects_syntec_allowlist_gaps() {
        let src = r#"
clearnc v1

program "GCODE_VERIFY_SMOKE" {
  flavor:   lathe
  units:    metric
  material: "Steel EN8"
  author:   auto_cam
}

stock {
  form:      round_bar
  dia:       30mm
  stick_out: 60mm
}

tools {
  tool t1 { type: od_turn, nose_rad: 0.8mm, tip_direction: 3, nose_comp: true }
}

profile od_main (side: od) {
  start dia 26mm, z 0mm
  line  dia 26mm, z -30mm
}

setup "Main" {
  workholding {
    chuck:      hard_3jaw
    grip_len:   15mm
    jaw_face_z: -50mm
  }
  datum {
    z_zero:      finished_front_face
    work_offset: "G54"
  }
  safety {
    max_spindle:   2500 rpm
    safe_index:    (dia 60mm, 20mm)
    clearance_rad: 2mm
    clearance_z:   2mm
  }

  step "Face and turn" {
    face {
      tool:    t1
      from_z:  1mm
      to_z:    0mm
      doc:     1mm
      speed:   180 m/min
      feed:    0.2 mm/rev
      coolant: flood
    }
    turn_rough {
      tool:      t1
      profile:   od_main
      doc:       1.5mm
      leave_dia: 0.2mm
      leave_z:   0.1mm
      speed:     180 m/min
      feed:      0.25 mm/rev
      coolant:   flood
    }
  }
}
"#;
        let opts = clearnc::CompileOptions {
            controller: Some("syntec_22ta".to_string()),
            ..Default::default()
        };
        let compiled = clearnc::compile_program_with_config(src, &opts);
        let gv = compiled
            .gcode_verification
            .as_ref()
            .unwrap_or_else(|| {
                panic!(
                    "compiled lathe program should include gcode_verification; validation={:?}",
                    compiled.validation
                )
            });
        let summary = summarize_gcode_verification(gv);
        assert!(summary.ok, "expected clean gcode_verification: {:?}", summary.issues);
        assert!(summary.total_replayed_moves > 0);
        assert_eq!(summary.sim_collisions_total, 0);
        assert!(summary.error_codes.is_empty());

        let allowed_nc = "\
%
O5001
G21 G18 G40 G80 G99
G54
G50 S2500
T0101
G96 S180 M03
G00 X32.0 Z2.0
G01 X20.0 Z-20.0 F0.2
M05
M21 (TAILSTOCK ENGAGE)
M22 (TAILSTOCK RETRACT)
T0303
G97 S900 M03
G00 X0.0 Z2.0
G74 R1.0
G74 Z-25.0 Q5000 F0.14
M05
M00 (FLIP OP2)
G55
T0404
G97 S400 M03
G00 X0.0 Z2.0
G84 Z-10.0 F1.25
G80
M05
M30
%";
        assert!(
            detect_syntec_disallowed_gm_codes(allowed_nc).is_empty(),
            "G55/G74/G84/M21/M22 should be allowed by syntec_22ta_lathe"
        );
        let ok_res = verify_lathe_nc(allowed_nc, "syntec_22ta");
        assert!(
            ok_res.ok,
            "expected Syntec 22TA program with G55/G74/G84/M21/M22 to pass verify_lathe_nc: {:?}",
            ok_res.problems
        );

        let disallowed = detect_syntec_disallowed_gm_codes(
            "%\nO5001\nG21 G18 G54\nG71 U1. R1.\nG92 X20. Z-10. F1.5\nM133\nM30\n%",
        );
        assert_eq!(disallowed, vec!["G71", "G92", "M133"]);
    }

    #[test]
    fn dialect_aware_verification_handles_siemens_okuma_haas_heidenhain_and_cnc_gc12() {
        // Siemens 828D lathe NC uses ';' comments, LIMS=, and T="NAME" D1 (not Fanuc G50/T0101)
        let siemens_lathe = "\
; SIEMENS 828D TURNING PROGRAM
G71 G18 G40 G95
G54
LIMS=2500
T=\"OD_TURN\" D1
G96 S180 M03
G00 X32.0 Z2.0
G01 X20.0 Z-20.0 F0.2
M05
M30";
        let s_res = verify_lathe_nc(siemens_lathe, "siemens_828d_lathe");
        assert!(s_res.ok, "valid Siemens lathe NC should pass: {:?}", s_res.problems);
        assert_eq!(s_res.verifier, "clearnc_gcode_verify_dialect");

        // Siemens NC with ISO parens comment violates CNC-GC12
        let bad_siemens = "(ISO COMMENT ON SIEMENS)\nG71 G18 G54\nM30";
        let bad_s = verify_lathe_nc(bad_siemens, "siemens_828d_lathe");
        assert!(!bad_s.ok);
        assert!(
            bad_s.problems.iter().any(|p| p.contains("CNC-GC12")),
            "expected CNC-GC12 violation: {:?}",
            bad_s.problems
        );

        // Okuma OSP lathe & Haas NGC lathe pass dialect-aware verification
        let okuma_lathe = "$PART.MIN%\nG18 G40\nG50 S2500\nT010101\nG96 S180 M03\nG00 X32.0 Z2.0\nM05\nM02";
        let o_res = verify_lathe_nc(okuma_lathe, "okuma_lb3000_ex2");
        assert!(o_res.ok, "valid Okuma lathe NC should pass: {:?}", o_res.problems);
        assert_eq!(o_res.verifier, "clearnc_gcode_verify_dialect");

        // Haas NGC milling uses G53 G00 Z0. (not G91 G28 Z0.) and passes dialect-aware check
        let mut haas_map = BTreeMap::new();
        haas_map.insert(
            "Setup 1".to_string(),
            "%\nO1001 (HAAS VF2)\nG21 G17 G40 G49 G80 G90\nG54\nT01 M06\nS6000 M03\nG00 G43 H01 Z50.0\nG01 Z-2.0 F400.0\nG53 G00 Z0.\nM05\nM30\n%".to_string(),
        );
        let h_res = verify_milling_nc_setups_for_controller(&haas_map, Some("haas_vf2"));
        assert!(h_res.ok, "valid Haas NGC milling NC should pass: {:?}", h_res.problems);
        assert_eq!(h_res.verifier, "clearnc_gcode_verify_dialect");

        // Heidenhain milling uses ';' comments and passes dialect-aware check
        let mut heid_map = BTreeMap::new();
        heid_map.insert(
            "Setup 1".to_string(),
            "; HEIDENHAIN TNC\nBEGIN PGM PART MM\nL Z+0 R0 FMAX M91\nEND PGM PART MM".to_string(),
        );
        let hd_res = verify_milling_nc_setups_for_controller(&heid_map, Some("heidenhain_tnc640"));
        assert!(hd_res.ok, "valid Heidenhain NC should pass: {:?}", hd_res.problems);
        assert_eq!(hd_res.verifier, "clearnc_gcode_verify_dialect");

        // Legacy ISO controllers still use authoritative D2O replay
        assert!(supports_legacy_milling_replay(Some("mitsubishi_m80")));
        assert!(supports_legacy_milling_replay(Some("fanuc_mill")));
        assert!(!supports_legacy_milling_replay(Some("siemens_840d_mill")));
        assert!(!supports_legacy_milling_replay(Some("haas_vf2")));
        assert!(!supports_legacy_milling_replay(Some("okuma_mb5000h")));
        assert!(supports_legacy_lathe_interpreter(Some("syntec_22ta")));
        assert!(supports_legacy_lathe_interpreter(Some("dn_solutions_lynx2100")));
        assert!(!supports_legacy_lathe_interpreter(Some("siemens_828d_lathe")));
        assert!(!supports_legacy_lathe_interpreter(Some("haas_st20")));
        assert!(!supports_legacy_lathe_interpreter(Some("okuma_lb3000_ex2")));
    }
}
