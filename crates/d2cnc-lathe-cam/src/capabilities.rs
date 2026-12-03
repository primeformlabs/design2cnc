use sc_py::{JsonMap, Value};

// py: lathe_cam/capabilities.py::capability_matrix @ 7497184d391d
pub fn capability_matrix() -> Vec<JsonMap<String, Value>> {
    let rows = [
        (
            "shafts",
            "supported",
            "OD profile extraction, plan, ordered replay and STEP comparison",
        ),
        (
            "steps",
            "partial",
            "equal-Z G71 replay is available; zero-radius concave shoulders are unreachable with finite-radius OD inserts and block NC",
        ),
        (
            "tapers",
            "supported",
            "linear monotone OD segments replay with the declared insert nose",
        ),
        (
            "chamfers",
            "supported",
            "linear chamfers preserve angle and are sampled against STEP",
        ),
        (
            "fillets",
            "partial",
            "extracted as sampled profile; native arc planning/post semantics are not certified",
        ),
        (
            "grooves",
            "partial",
            "external groove replay exists for declared blade geometry; deep/profile access still limited",
        ),
        (
            "undercuts",
            "partial",
            "wide recesses use multi-plunge groove blades when depth fits; exact corners need tip geometry",
        ),
        (
            "bores",
            "partial",
            "straight axial bore/drill replay implemented; entry/overhang failures still block",
        ),
        (
            "threads",
            "unsupported",
            "metadata/tool selection only; synchronized cutting replay and controller cycle are missing",
        ),
        (
            "multiple setups",
            "unsupported",
            "one spindle-axis datum and one G54 setup are implemented",
        ),
    ];
    let mut out = Vec::with_capacity(rows.len());
    for (feature, status, note) in rows {
        let st = match status {
            "supported" => [true, true, true, true, true],
            "partial" => [true, true, true, true, false],
            _ => [false, false, false, false, false],
        };
        let mut item = JsonMap::new();
        item.insert("feature".to_string(), Value::String(feature.to_string()));
        item.insert("status".to_string(), Value::String(status.to_string()));
        item.insert("extraction".to_string(), Value::Bool(st[0]));
        item.insert("planning".to_string(), Value::Bool(st[1]));
        item.insert("tooling".to_string(), Value::Bool(status != "unsupported"));
        item.insert("replay".to_string(), Value::Bool(st[2]));
        item.insert("verification".to_string(), Value::Bool(st[3]));
        item.insert("output".to_string(), Value::Bool(st[4]));
        item.insert("note".to_string(), Value::String(note.to_string()));
        out.push(item);
    }
    out
}

// py: lathe_cam/capabilities.py::assess_capabilities @ 3b2db7bcb135
#[allow(clippy::too_many_arguments)]
pub fn assess_capabilities(
    profile: Option<&JsonMap<String, Value>>,
    features: Option<&[Value]>,
    process_plan: Option<&JsonMap<String, Value>>,
    toolpath_ir: Option<&JsonMap<String, Value>>,
    verification: Option<&JsonMap<String, Value>>,
    gcode: Option<&JsonMap<String, Value>>,
    setup_blockers: Option<&[Value]>,
) -> JsonMap<String, Value> {
    let empty_map = JsonMap::new();
    let empty_vec: Vec<Value> = Vec::new();
    let profile = profile.unwrap_or(&empty_map);
    let features = features.unwrap_or(&empty_vec);
    let process_plan = process_plan.unwrap_or(&empty_map);
    let toolpath_ir = toolpath_ir.unwrap_or(&empty_map);
    let verification = verification.unwrap_or(&empty_map);
    let setup_blockers_slice = setup_blockers.unwrap_or(&empty_vec);

    let results = verification
        .get("results")
        .and_then(|v| v.as_object())
        .unwrap_or(&empty_map);
    let ops: &[Value] = process_plan
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|v| v.as_slice())
        .unwrap_or(&empty_vec);
    let mut issues: Vec<Value> = process_plan
        .get("issues")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    if let Some(v_issues) = verification.get("issues").and_then(|v| v.as_array()) {
        issues.extend(v_issues.iter().cloned());
    }

    let extraction_ok = profile
        .get("complete_part_geometry_verified")
        .map(is_truthy)
        .unwrap_or(false)
        && profile.get("coverage_status").and_then(|v| v.as_str()) == Some("complete_within_scope");
    let planning_ok = matches!(
        process_plan.get("feasibility").and_then(|v| v.as_str()),
        Some("doable" | "conditional" | "envelope_unverified")
    ) && setup_blockers_slice.is_empty();

    let tooling_gaps: Vec<&JsonMap<String, Value>> = ops
        .iter()
        .filter_map(|op| op.as_object())
        .filter(|op| {
            matches!(
                op.get("status").and_then(|v| v.as_str()),
                Some("no_compatible_tool" | "blocked_precondition")
            ) || !op.get("assembly").map(is_truthy).unwrap_or(false)
        })
        .collect();
    let required_ops: Vec<&JsonMap<String, Value>> = ops
        .iter()
        .filter_map(|op| op.as_object())
        .filter(|op| {
            op.get("status").and_then(|v| v.as_str()) != Some("conditional")
                && !op
                    .get("operation")
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .to_lowercase()
                    .starts_with("secondary")
        })
        .collect();
    let tooling_ok = !required_ops.is_empty()
        && tooling_gaps.is_empty()
        && required_ops.iter().all(|op| {
            if op.get("status").and_then(|v| v.as_str()) == Some("planned") {
                op.get("assembly")
                    .and_then(|v| v.as_object())
                    .and_then(|a| a.get("assembly_id"))
                    .map(is_truthy)
                    .unwrap_or(false)
            } else {
                true
            }
        });

    let replay = results
        .get("stock_replay")
        .and_then(|v| v.as_object())
        .filter(|m| !m.is_empty())
        .or_else(|| {
            toolpath_ir
                .get("stock_replay")
                .and_then(|v| v.as_object())
                .filter(|m| !m.is_empty())
        })
        .unwrap_or(&empty_map);
    let mut replay_ok = replay.get("ok").map(is_truthy).unwrap_or(false)
        && replay.get("status").and_then(|v| v.as_str()) == Some("passed");
    let motion_checks = results
        .get("teaching_geometric_verification")
        .and_then(|v| v.as_object())
        .unwrap_or(&empty_map);
    replay_ok = replay_ok && motion_checks.get("ok").map(is_truthy).unwrap_or(false);

    let step_cmp = results
        .get("finished_part_vs_step")
        .and_then(|v| v.as_object())
        .unwrap_or(&empty_map);
    let step_ok = if !step_cmp.is_empty() {
        step_cmp.get("ok").map(is_truthy).unwrap_or(false)
    } else {
        false
    };
    let nc = gcode
        .and_then(|g| g.get("nc_verification"))
        .and_then(|v| v.as_object())
        .filter(|m| !m.is_empty())
        .or_else(|| {
            results
                .get("nc_reconstruction")
                .and_then(|v| v.as_object())
                .filter(|m| !m.is_empty())
        })
        .unwrap_or(&empty_map);
    let nc_ok = nc.get("ok").map(is_truthy).unwrap_or(false)
        && nc.get("status").and_then(|v| v.as_str()) == Some("passed");

    let unsupported_features: Vec<&JsonMap<String, Value>> = features
        .iter()
        .filter_map(|f| f.as_object())
        .filter(|f| {
            matches!(
                f.get("status").and_then(|v| v.as_str()),
                Some("unsupported" | "unresolved")
            ) || matches!(
                f.get("kind").and_then(|v| v.as_str()),
                Some("thread" | "thread_external" | "thread_internal")
            )
        })
        .collect();
    let has_thread_features = features.iter().filter_map(|f| f.as_object()).any(|f| {
        f.get("kind")
            .and_then(|v| v.as_str())
            .unwrap_or("")
            .contains("thread")
    });

    let mut remaining_requirements: Vec<Value> = Vec::new();
    for f in unsupported_features {
        let mut req = JsonMap::new();
        req.insert(
            "feature_id".to_string(),
            f.get("feature_id").cloned().unwrap_or(Value::Null),
        );
        req.insert(
            "kind".to_string(),
            f.get("kind").cloned().unwrap_or(Value::Null),
        );
        let reason_code = f
            .get("reason_code")
            .filter(|v| is_truthy(v))
            .cloned()
            .or_else(|| f.get("status").filter(|v| is_truthy(v)).cloned())
            .unwrap_or_else(|| Value::String("unsupported_geometry".to_string()));
        let msg = f
            .get("notes")
            .filter(|v| is_truthy(v))
            .cloned()
            .or_else(|| f.get("message").filter(|v| is_truthy(v)).cloned())
            .unwrap_or_else(|| {
                Value::String("Feature remains in remaining requirements.".to_string())
            });
        req.insert("reason_code".to_string(), reason_code);
        req.insert("message".to_string(), msg);
        remaining_requirements.push(Value::Object(req));
    }
    for issue_val in &issues {
        let Some(issue) = issue_val.as_object() else {
            continue;
        };
        if matches!(
            issue.get("severity").and_then(|v| v.as_str()),
            Some("error" | "warning")
        ) {
            let mut req = JsonMap::new();
            let reason_code = issue
                .get("code")
                .filter(|v| is_truthy(v))
                .cloned()
                .or_else(|| issue.get("reason_code").cloned())
                .unwrap_or(Value::Null);
            let msg = issue
                .get("message")
                .filter(|v| is_truthy(v))
                .cloned()
                .or_else(|| issue.get("explanation").cloned())
                .unwrap_or(Value::Null);
            req.insert("reason_code".to_string(), reason_code);
            req.insert("message".to_string(), msg);
            remaining_requirements.push(Value::Object(req));
        }
    }
    for blocker_val in setup_blockers_slice {
        let Some(blocker) = blocker_val.as_object() else {
            continue;
        };
        let mut req = JsonMap::new();
        req.insert(
            "reason_code".to_string(),
            blocker.get("code").cloned().unwrap_or(Value::Null),
        );
        let msg = blocker
            .get("message")
            .filter(|v| is_truthy(v))
            .cloned()
            .or_else(|| blocker.get("explanation").cloned())
            .unwrap_or(Value::Null);
        req.insert("message".to_string(), msg);
        remaining_requirements.push(Value::Object(req));
    }

    let mut stages = JsonMap::new();
    let mut s_ext = JsonMap::new();
    s_ext.insert("ok".to_string(), Value::Bool(extraction_ok));
    s_ext.insert(
        "status".to_string(),
        Value::String(if extraction_ok { "passed" } else { "failed" }.to_string()),
    );
    stages.insert("extraction".to_string(), Value::Object(s_ext));

    let mut s_plan = JsonMap::new();
    s_plan.insert("ok".to_string(), Value::Bool(planning_ok));
    s_plan.insert(
        "status".to_string(),
        Value::String(if planning_ok { "passed" } else { "failed" }.to_string()),
    );
    s_plan.insert(
        "blockers".to_string(),
        Value::Array(setup_blockers_slice.to_vec()),
    );
    stages.insert("planning".to_string(), Value::Object(s_plan));

    let mut s_tool = JsonMap::new();
    s_tool.insert("ok".to_string(), Value::Bool(tooling_ok));
    s_tool.insert(
        "status".to_string(),
        Value::String(if tooling_ok { "passed" } else { "failed" }.to_string()),
    );
    s_tool.insert(
        "missing_operations".to_string(),
        Value::Array(
            tooling_gaps
                .iter()
                .map(|op| op.get("op_id").cloned().unwrap_or(Value::Null))
                .collect(),
        ),
    );
    stages.insert("tooling".to_string(), Value::Object(s_tool));

    let mut s_rep = JsonMap::new();
    s_rep.insert("ok".to_string(), Value::Bool(replay_ok));
    s_rep.insert(
        "status".to_string(),
        Value::String(if replay_ok { "passed" } else { "failed" }.to_string()),
    );
    stages.insert("replay".to_string(), Value::Object(s_rep));

    let mut s_step = JsonMap::new();
    s_step.insert("ok".to_string(), Value::Bool(step_ok));
    let step_status = step_cmp
        .get("status")
        .filter(|v| is_truthy(v))
        .cloned()
        .unwrap_or_else(|| Value::String(if step_ok { "passed" } else { "failed" }.to_string()));
    s_step.insert("status".to_string(), step_status);
    stages.insert("step_comparison".to_string(), Value::Object(s_step));

    let mut s_nc = JsonMap::new();
    s_nc.insert("ok".to_string(), Value::Bool(nc_ok));
    let nc_status = nc
        .get("status")
        .filter(|v| is_truthy(v))
        .cloned()
        .unwrap_or_else(|| Value::String(if nc_ok { "passed" } else { "failed" }.to_string()));
    s_nc.insert("status".to_string(), nc_status);
    stages.insert("nc_output".to_string(), Value::Object(s_nc));

    let complete = stages.values().all(|s| {
        s.as_object()
            .and_then(|m| m.get("ok"))
            .and_then(|v| v.as_bool())
            .unwrap_or(false)
    }) && !has_thread_features;
    let failed: Vec<Value> = stages
        .iter()
        .filter(|(_, s)| {
            !s.as_object()
                .and_then(|m| m.get("ok"))
                .and_then(|v| v.as_bool())
                .unwrap_or(false)
        })
        .map(|(name, _)| Value::String(name.clone()))
        .collect();

    let mut out = JsonMap::new();
    out.insert(
        "schema_version".to_string(),
        Value::String("lathe-capability-assessment/v1".to_string()),
    );
    out.insert("complete_toolpath".to_string(), Value::Bool(complete));
    out.insert("teaching_nc_eligible".to_string(), Value::Bool(complete));
    out.insert("machine_ready_eligible".to_string(), Value::Bool(false));
    out.insert("failed_stages".to_string(), Value::Array(failed));
    out.insert("stages".to_string(), Value::Object(stages));
    out.insert(
        "remaining_requirements".to_string(),
        Value::Array(remaining_requirements),
    );
    out.insert(
        "baseline_matrix".to_string(),
        Value::Array(capability_matrix().into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "notes".to_string(),
        Value::Array(vec![
            Value::String(
                "Machine-ready export remains unavailable until physical machine verification exists."
                    .to_string(),
            ),
            Value::String(
                "Helical/thread geometry is retained in remaining requirements when present."
                    .to_string(),
            ),
        ]),
    );
    out
}

fn is_truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().map(|f| f != 0.0).unwrap_or(false),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    }
}
