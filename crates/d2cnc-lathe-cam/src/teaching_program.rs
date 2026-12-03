//! Common teaching post and byte-bound stage manifests; no machine-ready output.
//! Ported 1:1 from `lathe_cam/teaching_program.py`.

use sc_py::{py_format, py_mod_f64, py_sha256_hex, IndexMap, JsonMap, ScError, ScResult, Value};

use crate::cam_resources::{finite, finite_opt, identity, MotionPoint, MotionStream, ToolContract};

#[derive(Debug, Clone)]
pub struct InitialTeachingState {
    pub dialect: String,
    pub position: Option<MotionPoint>,
    pub default_work_offset: i64,
    pub work_frames: IndexMap<i64, Value>,
    pub tools: IndexMap<String, ToolContract>,
    pub spindle_direction: i64,
}

fn fmt9(v: f64) -> String {
    py_format(".9f", v).unwrap_or_else(|_| format!("{v:.9}"))
}

fn is_identity_milling_frame(frame: &Value) -> bool {
    let Some(obj) = frame.as_object() else {
        return false;
    };
    if obj.len() != 2 || obj.get("kind").and_then(Value::as_str) != Some("rigid_3d") {
        return false;
    }
    let Some(rows) = obj.get("matrix").and_then(Value::as_array) else {
        return false;
    };
    let expected = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ];
    if rows.len() != 4 {
        return false;
    }
    for (r, exp_row) in rows.iter().zip(expected.iter()) {
        let Some(cols) = r.as_array() else {
            return false;
        };
        if cols.len() != 4 {
            return false;
        }
        for (val, &exp) in cols.iter().zip(exp_row.iter()) {
            if val.as_f64() != Some(exp) {
                return false;
            }
        }
    }
    true
}

fn is_identity_turning_frame(frame: &Value) -> bool {
    let Some(obj) = frame.as_object() else {
        return false;
    };
    obj.len() == 4
        && obj.get("kind").and_then(Value::as_str) == Some("rz")
        && obj.get("z_sign").and_then(Value::as_f64) == Some(1.0)
        && obj.get("origin_z_mm").and_then(Value::as_f64) == Some(0.0)
        && obj.get("radius_offset_mm").and_then(Value::as_f64) == Some(0.0)
}

fn value_is_truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().is_some_and(|x| x != 0.0),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    }
}

// py: lathe_cam/teaching_program.py::post_motion @ bfd9a448ada0
pub fn post_motion(stream: &MotionStream, initial: &InitialTeachingState) -> ScResult<String> {
    if stream.current_identity()? != stream.content_sha256
        || stream.initial_position != initial.position
    {
        return Err(ScError::ValueError(
            "motion or initial setup identity mismatch".to_string(),
        ));
    }
    if stream.offset_applications != 0 {
        return Err(ScError::ValueError(
            "work registration already applied".to_string(),
        ));
    }
    let milling = initial.dialect == "stepsorter_milling_v1";
    if !matches!(
        initial.dialect.as_str(),
        "stepsorter_milling_v1" | "stepsorter_turning_v2"
    ) {
        return Err(ScError::ValueError(
            "unsupported teaching dialect".to_string(),
        ));
    }
    let frame = initial
        .work_frames
        .get(&initial.default_work_offset)
        .ok_or_else(|| ScError::KeyError(initial.default_work_offset.to_string()))?;
    if milling {
        if !is_identity_milling_frame(frame) {
            return Err(ScError::ValueError(
                "common milling post requires explicit identity work registration".to_string(),
            ));
        }
    } else if !is_identity_turning_frame(frame) {
        return Err(ScError::ValueError(
            "common turning post requires explicit identity work registration".to_string(),
        ));
    }

    let mut lines = vec![
        "(STEPSORTER EXPLICIT TEACHING DIALECT - NOT MACHINE READY)".to_string(),
        format!(
            "G21 G90 G40 G97 {}",
            if milling { "G17 G98" } else { "G18 G99" }
        ),
        format!("G{}", initial.default_work_offset),
        "M5".to_string(),
    ];

    let mut codes: IndexMap<String, String> = IndexMap::new();
    for (code, t) in &initial.tools {
        codes.insert(t.tool_id.clone(), code.clone());
    }
    let mut active: Option<String> = None;
    let mut running = false;
    let mut position = stream.initial_position.clone();

    for event in &stream.events {
        let tool_id = match event.tool_id.as_deref() {
            Some(tid) if codes.contains_key(tid) => tid,
            _ => {
                return Err(ScError::ValueError(
                    "tool installation code unknown".to_string(),
                ));
            }
        };
        if event.kind == "dwell" {
            let seconds = event.parameters.get("seconds");
            let valid_secs = seconds
                .filter(|s| finite(&s.value))
                .and_then(|s| s.value.as_f64())
                .filter(|&v| v > 0.0);
            if !running || active.as_deref() != Some(tool_id) || valid_secs.is_none() {
                return Err(ScError::ValueError(
                    "dwell requires a running installed tool and positive seconds".to_string(),
                ));
            }
            lines.push(format!("G4 P{}", fmt9(valid_secs.unwrap())));
            continue;
        }
        if active.as_deref() != Some(tool_id) {
            if running {
                lines.push(if milling { "M135" } else { "M5" }.to_string());
            }
            lines.push(format!("T{}", codes[tool_id]));
            active = Some(tool_id.to_string());
            running = false;
        }
        if matches!(
            event.kind.as_str(),
            "spindle_unlock" | "spindle_lock" | "driven_tool_start" | "driven_tool_stop" | "index"
        ) {
            if !milling {
                return Err(ScError::ValueError(
                    "milling event in turning stream".to_string(),
                ));
            }
            if event.kind == "index" {
                let ang = event
                    .parameters
                    .get("angle_deg")
                    .and_then(|p| p.value.as_f64())
                    .ok_or_else(|| ScError::KeyError("angle_deg".to_string()))?;
                lines.push(format!("G0 C{}", fmt9(ang)));
            } else if event.kind == "driven_tool_start" {
                if !finite_opt(event.spindle_rpm) || event.spindle_rpm.unwrap() <= 0.0 {
                    return Err(ScError::ValueError(
                        "driven spindle RPM unknown".to_string(),
                    ));
                }
                lines.push(format!("S{} M133", fmt9(event.spindle_rpm.unwrap())));
                running = true;
            } else {
                let mcode = match event.kind.as_str() {
                    "spindle_unlock" => "M155",
                    "spindle_lock" => "M154",
                    "driven_tool_stop" => "M135",
                    _ => unreachable!(),
                };
                lines.push(mcode.to_string());
                if event.kind == "driven_tool_stop" {
                    running = false;
                }
            }
            continue;
        }
        if event.start != position || event.end.is_none() {
            return Err(ScError::ValueError(
                "discontinuous common motion".to_string(),
            ));
        }
        if !matches!(
            event.kind.as_str(),
            "rapid" | "linear" | "synchronized" | "synchronized_linear" | "arc_cw" | "arc_ccw"
        ) {
            return Err(ScError::ValueError("unsupported common motion".to_string()));
        }
        if !milling && !running {
            if !finite_opt(event.spindle_rpm)
                || event.spindle_rpm.unwrap() <= 0.0
                || !matches!(initial.spindle_direction, -1 | 1)
            {
                return Err(ScError::ValueError(
                    "turning spindle contract unknown".to_string(),
                ));
            }
            let mdir = if initial.spindle_direction == 1 { 4 } else { 3 };
            lines.push(format!("S{} M{mdir}", fmt9(event.spindle_rpm.unwrap())));
            running = true;
        }
        let end = event.end.as_ref().unwrap();
        let coordinates = if milling {
            let x = end.linear_mm["X"].unwrap();
            let y = end.linear_mm["Y"].unwrap();
            let z = end.linear_mm["Z"].unwrap();
            format!("X{} Y{} Z{}", fmt9(x), fmt9(y), fmt9(z))
        } else {
            let r = end.linear_mm["R"].unwrap();
            let z = end.linear_mm["Z"].unwrap();
            format!("X{} Z{}", fmt9(2.0 * r), fmt9(z))
        };
        let code = match event.kind.as_str() {
            "rapid" => 0,
            "linear" => 1,
            "synchronized" | "synchronized_linear" => 32,
            "arc_cw" => 2,
            "arc_ccw" => 3,
            _ => unreachable!(),
        };
        let mut line = format!("G{code} {coordinates}");
        if event.kind != "rapid" {
            let required = if milling {
                "per_minute"
            } else if event.synchronization.is_some() {
                "synchronized_lead"
            } else {
                "per_revolution"
            };
            if event.feed.mode != required
                || !finite_opt(event.feed.value)
                || event.feed.value.unwrap() <= 0.0
            {
                return Err(ScError::ValueError(
                    "motion feed mode/value unresolved".to_string(),
                ));
            }
            line.push_str(&format!(" F{}", fmt9(event.feed.value.unwrap())));
        }
        if event.synchronization.is_some() {
            let phase = event
                .start
                .as_ref()
                .and_then(|s| s.spindle_phase_deg)
                .ok_or_else(|| ScError::ValueError("thread start phase unknown".to_string()))?;
            let wrapped = py_mod_f64(phase, 360.0)?;
            line.push_str(&format!(" Q{}", fmt9(wrapped)));
        }
        if matches!(code, 2 | 3) {
            let i_val = event.arc_center_offset_mm["R"].unwrap();
            let k_val = event.arc_center_offset_mm["Z"].unwrap();
            line.push_str(&format!(" I{} K{}", fmt9(i_val), fmt9(k_val)));
        }
        lines.push(line);
        position = Some(end.clone());
    }
    if running {
        lines.push(if milling { "M135" } else { "M5" }.to_string());
    }
    lines.push("M30".to_string());
    Ok(format!("{}\n", lines.join("\n")))
}

// py: lathe_cam/teaching_program.py::validate_transitions @ d7ac4277c8fc
pub fn validate_transitions(stages: &[JsonMap<String, Value>]) -> JsonMap<String, Value> {
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    let empty = JsonMap::new();
    for pair in stages.windows(2) {
        let (a, b) = (&pair[0], &pair[1]);
        if a.get("stock_after_sha256") != b.get("stock_before_sha256") {
            let mut issue = JsonMap::new();
            issue.insert(
                "code".to_string(),
                Value::String("program_stock_chain_discontinuous".to_string()),
            );
            issues.push(issue);
        }
        let needs_transition = a.get("setup_id") != b.get("setup_id")
            || a.get("tool_id") != b.get("tool_id")
            || a.get("final_position") != b.get("initial_position")
            || !b.get("initial_position").is_some_and(value_is_truthy);
        if needs_transition {
            let transition = b
                .get("transition")
                .and_then(Value::as_object)
                .unwrap_or(&empty);
            if transition.get("ok") != Some(&Value::Bool(true))
                || transition.get("stock_sha256") != b.get("stock_before_sha256")
                || transition.get("from_motion") != a.get("motion_sha256")
                || transition.get("to_motion") != b.get("motion_sha256")
            {
                let mut issue = JsonMap::new();
                issue.insert(
                    "code".to_string(),
                    Value::String("program_setup_transition_unverified".to_string()),
                );
                issues.push(issue);
            }
        }
    }
    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(issues.is_empty()));
    out.insert(
        "issues".to_string(),
        Value::Array(issues.into_iter().map(Value::Object).collect()),
    );
    out
}

// py: lathe_cam/teaching_program.py::assemble_stages @ 618e04057c2f
pub fn assemble_stages(
    stages: &[JsonMap<String, Value>],
    whole_part_evidence: &JsonMap<String, Value>,
) -> JsonMap<String, Value> {
    let mut issues: Vec<Value> = validate_transitions(stages)
        .get("issues")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    if stages.is_empty() {
        let mut issue = JsonMap::new();
        issue.insert(
            "code".to_string(),
            Value::String("no_program_stages".to_string()),
        );
        issues.push(Value::Object(issue));
    }
    let empty = JsonMap::new();
    for stage in stages {
        let proof = stage
            .get("nc_verification")
            .and_then(Value::as_object)
            .unwrap_or(&empty);
        let nc = stage.get("nc").and_then(Value::as_str).unwrap_or("");
        let sha = py_sha256_hex(nc.as_bytes());
        if proof.get("ok") != Some(&Value::Bool(true))
            || proof.get("nc_sha256").and_then(Value::as_str) != Some(sha.as_str())
        {
            let mut issue = JsonMap::new();
            issue.insert(
                "code".to_string(),
                Value::String("stage_nc_evidence_missing_or_stale".to_string()),
            );
            issue.insert(
                "stage".to_string(),
                stage.get("stage_id").cloned().unwrap_or(Value::Null),
            );
            issues.push(Value::Object(issue));
        }
    }
    if whole_part_evidence.get("ok") != Some(&Value::Bool(true)) {
        let mut issue = JsonMap::new();
        issue.insert(
            "code".to_string(),
            Value::String("whole_part_geometry_unverified".to_string()),
        );
        issues.push(Value::Object(issue));
    }
    if let Some(last) = stages.last() {
        if whole_part_evidence.get("stock_sha256") != last.get("stock_after_sha256") {
            let mut issue = JsonMap::new();
            issue.insert(
                "code".to_string(),
                Value::String("whole_part_stock_identity_mismatch".to_string()),
            );
            issues.push(Value::Object(issue));
        }
    }
    let evidence = whole_part_evidence.clone();
    let released: Vec<Value> = if issues.is_empty() {
        stages.iter().cloned().map(Value::Object).collect()
    } else {
        Vec::new()
    };
    let mut manifest_input = JsonMap::new();
    manifest_input.insert("stages".to_string(), Value::Array(released.clone()));
    manifest_input.insert(
        "whole_part_evidence".to_string(),
        Value::Object(evidence.clone()),
    );
    let manifest_sha256 = identity(&Value::Object(manifest_input));

    let ok = issues.is_empty();
    let mut out = JsonMap::new();
    out.insert(
        "schema_version".to_string(),
        Value::String("common-teaching-program/v1".to_string()),
    );
    out.insert("ok".to_string(), Value::Bool(ok));
    out.insert("issues".to_string(), Value::Array(issues));
    out.insert("stages".to_string(), Value::Array(released));
    out.insert("whole_part_evidence".to_string(), Value::Object(evidence));
    out.insert(
        "manifest_sha256".to_string(),
        Value::String(manifest_sha256),
    );
    out.insert("teaching_nc_eligible".to_string(), Value::Bool(ok));
    out.insert("physical_machine_ready".to_string(), Value::Bool(false));
    out.insert(
        "scope".to_string(),
        Value::String(
            "declared offline teaching dialect; independent NC stock verification".to_string(),
        ),
    );
    out
}
