use sc_py::{JsonMap, Value};

// py: lathe_cam/blocked_profile.py::blocked_profile_result @ 8be5d8e090c3
pub fn blocked_profile_result(
    profile_dict: JsonMap<String, Value>,
    handoff: &mut JsonMap<String, Value>,
    plan: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    family: &str,
) -> JsonMap<String, Value> {
    let independent_codes = [
        "controller_unconfirmed",
        "chuck_fixture_unverified",
        "insufficient_chuck_grip",
        "insufficient_blade_to_jaw_clearance",
        "axis_reversed_setup_unverified",
    ];
    let mut limitations: Vec<Value> = plan
        .get("issues")
        .and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .filter(|item| {
                    item.as_object()
                        .and_then(|m| m.get("code"))
                        .and_then(|v| v.as_str())
                        .map(|c| independent_codes.contains(&c))
                        .unwrap_or(false)
                })
                .cloned()
                .collect()
        })
        .unwrap_or_default();

    let mut swept_lim = JsonMap::new();
    swept_lim.insert(
        "code".to_string(),
        Value::String("swept_clearance_unimplemented".to_string()),
    );
    swept_lim.insert("severity".to_string(), Value::String("error".to_string()));
    swept_lim.insert(
        "message".to_string(),
        Value::String(
            "Full holder/chuck/fixture swept clearance is not implemented; physical machine readiness remains unverified."
                .to_string(),
        ),
    );
    limitations.push(Value::Object(swept_lim));

    let roots: Vec<Value> = handoff
        .get("blockers")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    let blocked_by: Vec<Value> = roots
        .iter()
        .filter_map(|b| b.as_object()?.get("code").cloned())
        .collect();

    let reason = "A verified turning profile is unavailable. Resolve the profile blocker before evaluating this check.";
    let names = [
        "planning",
        "tooling",
        "toolpath",
        "offsets",
        "machine_placement",
        "parting",
        "replay",
        "step_comparison",
        "finished_part_comparison",
        "teaching_nc",
    ];
    let mut checks = JsonMap::new();
    for name in names {
        let mut entry = JsonMap::new();
        entry.insert(
            "status".to_string(),
            Value::String("not_evaluated".to_string()),
        );
        entry.insert("ok".to_string(), Value::Bool(false));
        entry.insert("reason".to_string(), Value::String(reason.to_string()));
        entry.insert("blocked_by".to_string(), Value::Array(blocked_by.clone()));
        checks.insert(name.to_string(), Value::Object(entry));
    }
    let mut extraction = JsonMap::new();
    extraction.insert("status".to_string(), Value::String("blocked".to_string()));
    extraction.insert("ok".to_string(), Value::Bool(false));
    extraction.insert("issues".to_string(), Value::Array(roots.clone()));
    checks.insert("extraction".to_string(), Value::Object(extraction));

    let mut combined_issues = roots.clone();
    combined_issues.extend(limitations.iter().cloned());

    let mut new_plan = plan.clone();
    new_plan.insert("operations".to_string(), Value::Array(Vec::new()));
    new_plan.insert("selected_tools".to_string(), Value::Array(Vec::new()));
    new_plan.insert("stock".to_string(), Value::Object(JsonMap::new()));
    new_plan.insert("setup".to_string(), Value::Object(JsonMap::new()));
    new_plan.insert("issues".to_string(), Value::Array(combined_issues));
    new_plan.insert(
        "feasibility".to_string(),
        Value::String("not_doable".to_string()),
    );
    new_plan.insert(
        "status".to_string(),
        Value::String("not_evaluated".to_string()),
    );
    new_plan.insert("setup_candidates".to_string(), Value::Array(Vec::new()));
    new_plan.insert(
        "independent_limitations".to_string(),
        Value::Array(limitations.clone()),
    );

    let joined_reason: String = roots
        .iter()
        .filter_map(|b| {
            b.as_object()?
                .get("message")
                .and_then(|v| v.as_str())
                .map(|s| s.to_string())
        })
        .collect::<Vec<_>>()
        .join("; ");
    handoff.insert(
        "eligibility".to_string(),
        Value::String("blocked".to_string()),
    );
    handoff.insert("reason".to_string(), Value::String(joined_reason));
    handoff.insert(
        "machine_readiness_blockers".to_string(),
        Value::Array(limitations.clone()),
    );

    let offsets_check = checks.get("offsets").cloned().unwrap_or(Value::Null);
    let teaching_nc_check = checks.get("teaching_nc").cloned().unwrap_or(Value::Null);

    let mut toolpath_ir = JsonMap::new();
    toolpath_ir.insert(
        "status".to_string(),
        Value::String("not_evaluated".to_string()),
    );
    toolpath_ir.insert("moves".to_string(), Value::Array(Vec::new()));
    toolpath_ir.insert("reason".to_string(), Value::String(reason.to_string()));

    let mut verification = JsonMap::new();
    verification.insert(
        "status".to_string(),
        Value::String("not_evaluated".to_string()),
    );
    verification.insert("ok".to_string(), Value::Bool(false));
    verification.insert("issues".to_string(), Value::Array(Vec::new()));
    verification.insert("results".to_string(), Value::Object(checks.clone()));
    verification.insert("allows_teaching_preview".to_string(), Value::Bool(false));

    let mut gcode = JsonMap::new();
    gcode.insert(
        "status".to_string(),
        Value::String("not_evaluated".to_string()),
    );
    gcode.insert("ok".to_string(), Value::Bool(false));
    gcode.insert("gcode".to_string(), Value::Null);
    gcode.insert("nc_verification".to_string(), teaching_nc_check);
    gcode.insert("teaching_preview".to_string(), Value::Bool(false));

    let mut cap_assess = JsonMap::new();
    cap_assess.insert("stages".to_string(), Value::Object(checks.clone()));
    cap_assess.insert("complete_toolpath".to_string(), Value::Bool(false));
    cap_assess.insert("teaching_nc_eligible".to_string(), Value::Bool(false));

    let mut out = JsonMap::new();
    out.insert(
        "schema_version".to_string(),
        Value::String("lathe-pipeline/v1".to_string()),
    );
    out.insert(
        "machine_id".to_string(),
        machine.get("machine_id").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "machine_slug".to_string(),
        new_plan.get("machine_slug").cloned().unwrap_or(Value::Null),
    );
    out.insert("family".to_string(), Value::String(family.to_string()));
    out.insert("handoff".to_string(), Value::Object(handoff.clone()));
    out.insert(
        "analysis_state".to_string(),
        Value::String("blocked".to_string()),
    );
    out.insert(
        "output_class".to_string(),
        Value::String("blocked".to_string()),
    );
    out.insert("physical_machine_ready".to_string(), Value::Bool(false));
    out.insert("profile".to_string(), Value::Object(profile_dict));
    out.insert("features".to_string(), Value::Array(Vec::new()));
    out.insert("drawing".to_string(), Value::Object(JsonMap::new()));
    out.insert(
        "material_type".to_string(),
        new_plan
            .get("material_type")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert(
        "material_assumption".to_string(),
        new_plan
            .get("material_assumption")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert("process_plan".to_string(), Value::Object(new_plan));
    out.insert("toolpath_ir".to_string(), Value::Object(toolpath_ir));
    out.insert("resolved_offsets".to_string(), offsets_check);
    out.insert("verification".to_string(), Value::Object(verification));
    out.insert("gcode".to_string(), Value::Object(gcode));
    out.insert("phase_status".to_string(), Value::Object(checks));
    out.insert("root_blockers".to_string(), Value::Array(roots));
    out.insert(
        "independent_limitations".to_string(),
        Value::Array(limitations),
    );
    out.insert(
        "capability_assessment".to_string(),
        Value::Object(cap_assess),
    );
    out.insert(
        "feasibility".to_string(),
        Value::String("not_doable".to_string()),
    );
    out.insert(
        "envelope_status".to_string(),
        Value::String("not_evaluated".to_string()),
    );
    out.insert("selected_tools".to_string(), Value::Array(Vec::new()));
    out.insert("diagnostic_preview".to_string(), Value::Bool(false));
    out
}
