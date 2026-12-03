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

use clearnc::{GcodeVerificationReport, Severity};
use serde::{Deserialize, Serialize};
use serde_json::Value;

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
/// compiled 3-axis VMC setup NC file.
pub fn verify_milling_nc_setups(setups_nc: &BTreeMap<String, String>) -> ClearncReplaySummary {
    let mut setups = BTreeMap::new();
    let mut all_problems = Vec::new();

    if setups_nc.is_empty() {
        all_problems.push("milling_replay:no_nc_setups_emitted".to_string());
    }

    for (setup_name, nc_text) in setups_nc {
        let mut setup_problems = Vec::new();
        let mut move_count = None;
        let mut cutting_seconds = None;

        if !nc_text.is_ascii() {
            setup_problems.push("nc_non_ascii_characters".to_string());
        } else {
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
        verifier: "d2o_milling_nc_post_replay".to_string(),
        problems: all_problems,
        setups,
    }
}

/// Run D2O's authoritative `d2cnc_lathe_cam::nc_interpreter::parse_program` + structural
/// lathe safety checks on a compiled Syntec 22TA / Fanuc lathe NC program.
pub fn verify_lathe_nc(nc_text: &str, controller: &str) -> ClearncReplaySummary {
    let mut problems = Vec::new();
    let mut block_count = None;
    let mut move_count = None;

    if nc_text.trim().is_empty() {
        problems.push("lathe_replay:empty_program".to_string());
    } else if !nc_text.is_ascii() {
        problems.push("lathe_replay:non_ascii_characters".to_string());
    } else {
        // Select dialect for `d2cnc_lathe_cam::nc_interpreter::parse_program`.
        let dialect = if controller.eq_ignore_ascii_case("syntec_22ta") {
            Some("syntec_22ta_lathe")
        } else {
            None
        };
        match d2cnc_lathe_cam::nc_interpreter::parse_program(nc_text, dialect) {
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
        verifier: "d2o_lathe_nc_interpreter".to_string(),
        problems,
        setups,
    }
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
}
