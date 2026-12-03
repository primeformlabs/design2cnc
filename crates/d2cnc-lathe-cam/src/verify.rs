//! Scoped stock/travel/reach verification for lathe toolpath IR.
//! Ported 1:1 from `lathe_cam/verify.py`.

use d2cnc_classifier::models::StepGeometry;
use sc_py::{
    py_json_dumps, py_round, py_sha256_hex, BTreeSet, IndexMap, JsonMap, ScError, ScResult, Value,
};

use crate::cam_resources::finite_tree;
use crate::compensation::compensation_is_uniform_x_shift;
use crate::machine::{envelope_verified, load_machine};
use crate::machining_compare::{
    compare_finished_stock_to_target, isolate_finished_component, machining_compare_budgets,
};
use crate::models::{FeasibilityStatus, MachiningFeature, TurningProfile};
use crate::profile::_polyline_radius_at;
use crate::step_machining_compare::compare_executed_part;
use crate::stock_model::{gouge_against_finished_od, replay_toolpath_stock};
use crate::teaching_replay::point_segment_enters;
use crate::tool_conventions::{
    assembly_tool_convention, blade_cutting_width, reconstruct_od_cutting_diameter_mm,
};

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

fn val_f64(v: Option<&Value>) -> ScResult<f64> {
    let Some(v) = v else {
        return Err(ScError::TypeError("float() argument cannot be None".into()));
    };
    match v {
        Value::Number(n) => n
            .as_f64()
            .ok_or_else(|| ScError::ValueError("invalid float".into())),
        Value::Bool(b) => Ok(if *b { 1.0 } else { 0.0 }),
        Value::String(s) => s
            .trim()
            .parse::<f64>()
            .map_err(|_| ScError::ValueError(format!("could not convert string to float: {s:?}"))),
        _ => Err(ScError::TypeError(format!("cannot convert {v} to float"))),
    }
}

fn val_f64_or_zero(v: Option<&Value>) -> f64 {
    if !val_is_truthy(v) {
        return 0.0;
    }
    val_f64(v).unwrap_or(0.0)
}

fn val_str(v: Option<&Value>) -> String {
    match v {
        None | Some(Value::Null) => "None".to_string(),
        Some(Value::String(s)) => s.clone(),
        Some(Value::Bool(b)) => {
            if *b {
                "True".to_string()
            } else {
                "False".to_string()
            }
        }
        Some(Value::Number(n)) => n.to_string(),
        Some(other) => other.to_string(),
    }
}

fn opt_str_nonempty(v: Option<&Value>) -> Option<String> {
    match v {
        Some(Value::String(s)) if !s.is_empty() => Some(s.clone()),
        _ => None,
    }
}

fn value_array_to_maps(arr: &[Value]) -> Vec<JsonMap<String, Value>> {
    arr.iter().filter_map(|v| v.as_object().cloned()).collect()
}

fn digest_json(value: &Value) -> Option<String> {
    if !finite_tree(value) {
        return None;
    }
    let encoded = py_json_dumps(value, true, Some((",", ":")), true);
    Some(py_sha256_hex(encoded.as_bytes()))
}

fn budgets_to_value(budgets: &IndexMap<String, f64>) -> Value {
    let mut m = JsonMap::new();
    for (k, &v) in budgets {
        m.insert(k.clone(), Value::from(v));
    }
    Value::Object(m)
}

fn format_py_float(v: f64) -> String {
    // Python str(float) / f"{v}": repr (1e-05, 1e+16, inf), not Rust `{}`.
    sc_py::py_float_repr(v)
}

// py: lathe_cam/verify.py::_opt_float @ c20a70d20716
pub fn _opt_float(value: Option<&Value>) -> ScResult<Option<f64>> {
    match value {
        None | Some(Value::Null) => Ok(None),
        Some(Value::String(s)) if s.is_empty() => Ok(None),
        Some(v) => Ok(Some(val_f64(Some(v))?)),
    }
}

// py: lathe_cam/verify.py::_issue @ 8a0c933a1ee4
pub fn _issue(
    code: &str,
    severity: &str,
    explanation: &str,
    operation: Option<&str>,
    evidence: Option<&str>,
    required_correction: Option<&str>,
    extra: Option<JsonMap<String, Value>>,
) -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    out.insert("code".to_string(), Value::String(code.to_string()));
    out.insert("reason_code".to_string(), Value::String(code.to_string()));
    out.insert("severity".to_string(), Value::String(severity.to_string()));
    out.insert(
        "message".to_string(),
        Value::String(explanation.to_string()),
    );
    out.insert(
        "explanation".to_string(),
        Value::String(explanation.to_string()),
    );
    out.insert(
        "operation".to_string(),
        Value::String(operation.unwrap_or("").to_string()),
    );
    out.insert(
        "evidence".to_string(),
        Value::String(evidence.unwrap_or("").to_string()),
    );
    out.insert(
        "required_correction".to_string(),
        Value::String(required_correction.unwrap_or("").to_string()),
    );
    if let Some(extra_map) = extra {
        for (k, v) in extra_map {
            out.insert(k, v);
        }
    }
    out
}

// py: lathe_cam/verify.py::verify_toolpath @ 6bea1d3117be
#[allow(clippy::too_many_arguments)]
pub fn verify_toolpath(
    toolpath_ir: &mut JsonMap<String, Value>,
    process_plan: &JsonMap<String, Value>,
    machine_id: &str,
    profile_max_od_mm: Option<f64>,
    profile_length_mm: Option<f64>,
    profile: Option<&TurningProfile>,
    features: Option<&[MachiningFeature]>,
    geometry: Option<&StepGeometry>,
) -> ScResult<JsonMap<String, Value>> {
    let machine = load_machine(machine_id)?;
    let envelope = machine
        .get("envelope")
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();
    let replay = replay_toolpath_stock(toolpath_ir, process_plan);
    let mut issues: Vec<JsonMap<String, Value>> = replay
        .get("issues")
        .and_then(Value::as_array)
        .map(|a| value_array_to_maps(a))
        .unwrap_or_default();

    let placement: JsonMap<String, Value> = toolpath_ir
        .get("machine_placement")
        .filter(|v| val_is_truthy(Some(v)))
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_else(|| {
            let mut p = JsonMap::new();
            p.insert(
                "status".to_string(),
                Value::String("unresolved".to_string()),
            );
            p.insert("ok".to_string(), Value::Bool(false));
            let mut iss = JsonMap::new();
            iss.insert(
                "code".to_string(),
                Value::String("offset_placement_unresolved".to_string()),
            );
            iss.insert("severity".to_string(), Value::String("error".to_string()));
            iss.insert(
                "explanation".to_string(),
                Value::String("Resolved offset placement was not supplied.".to_string()),
            );
            p.insert("issues".to_string(), Value::Array(vec![Value::Object(iss)]));
            p
        });
    if let Some(p_issues) = placement.get("issues").and_then(Value::as_array) {
        issues.extend(value_array_to_maps(p_issues));
    }

    let resolved_offsets = toolpath_ir
        .get("resolved_offsets")
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();
    let plan_offsets = process_plan
        .get("resolved_offsets")
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();
    let expected_offset_id = resolved_offsets.get("identity_sha256");
    if !val_is_truthy(expected_offset_id)
        || plan_offsets.get("identity_sha256") != expected_offset_id
        || placement.get("offset_identity_sha256") != expected_offset_id
    {
        issues.push(_issue(
            "offset_verification_invalidated",
            "error",
            "Resolved offsets changed without recomputing all dependent transforms.",
            None,
            None,
            None,
            None,
        ));
    }

    let moves: Vec<JsonMap<String, Value>> = toolpath_ir
        .get("moves")
        .and_then(Value::as_array)
        .map(|a| value_array_to_maps(a))
        .unwrap_or_default();

    let mut verification_scope = JsonMap::new();
    verification_scope.insert("travel_limits".to_string(), Value::Bool(true));
    verification_scope.insert("evolving_stock_silhouette".to_string(), Value::Bool(true));
    verification_scope.insert("finished_profile_gouge".to_string(), Value::Bool(true));
    verification_scope.insert(
        "remaining_material_heuristic".to_string(),
        Value::Bool(true),
    );
    verification_scope.insert(
        "non_cutting_phases_no_removal".to_string(),
        Value::Bool(true),
    );
    verification_scope.insert("facing_constant_z".to_string(), Value::Bool(true));
    verification_scope.insert("g71_cycle_start_vs_stock".to_string(), Value::Bool(true));
    verification_scope.insert("g40_compensation_contour".to_string(), Value::Bool(true));
    verification_scope.insert("partoff_separation".to_string(), Value::Bool(true));
    verification_scope.insert("boring_entry_and_ld".to_string(), Value::Bool(true));
    verification_scope.insert("tool_reference_conventions".to_string(), Value::Bool(true));
    verification_scope.insert("operation_stock_removal".to_string(), Value::Bool(true));
    verification_scope.insert("rapid_vs_stock".to_string(), Value::Bool(true));
    verification_scope.insert("finished_part_vs_target".to_string(), Value::Bool(true));
    verification_scope.insert(
        "holder_checks".to_string(),
        Value::String("reach_heuristics_only".to_string()),
    );
    verification_scope.insert(
        "fixture_chuck_solid".to_string(),
        Value::String("out_of_verified_scope".to_string()),
    );
    verification_scope.insert(
        "controller_identity".to_string(),
        Value::String("unconfirmed".to_string()),
    );
    verification_scope.insert(
        "cycle_execution".to_string(),
        Value::String("unresolved".to_string()),
    );

    let mut check_results: JsonMap<String, Value> = JsonMap::new();

    if moves.is_empty() {
        issues.push(_issue(
            "empty_toolpath",
            "error",
            "Toolpath IR has no moves.",
            None,
            None,
            Some("Regenerate toolpath after a successful process plan."),
            None,
        ));
    }

    let mut extent_points: Vec<(f64, f64)> = Vec::new();
    for m in &moves {
        extent_points.push((
            val_f64_or_zero(m.get("x_mm")),
            val_f64_or_zero(m.get("z_mm")),
        ));
        if m.get("move_type").and_then(Value::as_str) == Some("g71") {
            if let Some(prof) = m
                .get("g71")
                .and_then(Value::as_object)
                .and_then(|c| c.get("profile"))
                .and_then(Value::as_array)
            {
                for pt in value_array_to_maps(prof) {
                    extent_points.push((
                        val_f64_or_zero(pt.get("x_mm")),
                        val_f64_or_zero(pt.get("z_mm")),
                    ));
                }
            }
        }
        if m.get("move_type").and_then(Value::as_str) == Some("g70") {
            if let Some(prof) = m
                .get("g70")
                .and_then(Value::as_object)
                .and_then(|c| c.get("profile"))
                .and_then(Value::as_array)
            {
                for pt in value_array_to_maps(prof) {
                    extent_points.push((
                        val_f64_or_zero(pt.get("x_mm")),
                        val_f64_or_zero(pt.get("z_mm")),
                    ));
                }
            }
        }
    }

    let max_x = extent_points
        .iter()
        .map(|p| p.0)
        .fold(None, |acc: Option<f64>, v| {
            Some(acc.map_or(v, |a| a.max(v)))
        })
        .unwrap_or(0.0);
    let min_x = extent_points
        .iter()
        .map(|p| p.0)
        .fold(None, |acc: Option<f64>, v| {
            Some(acc.map_or(v, |a| a.min(v)))
        })
        .unwrap_or(0.0);
    let max_z = extent_points
        .iter()
        .map(|p| p.1)
        .fold(None, |acc: Option<f64>, v| {
            Some(acc.map_or(v, |a| a.max(v)))
        })
        .unwrap_or(0.0);
    let min_z = extent_points
        .iter()
        .map(|p| p.1)
        .fold(None, |acc: Option<f64>, v| {
            Some(acc.map_or(v, |a| a.min(v)))
        })
        .unwrap_or(0.0);

    let partoff_overtravel_ok = moves.iter().any(|m| {
        val_is_truthy(m.get("partoff_separation"))
            || m.get("comment")
                .filter(|v| !v.is_null())
                .map(|v| val_str(Some(v)).to_lowercase().contains("partoff"))
                .unwrap_or(false)
    });
    if min_x < -0.05 && !(partoff_overtravel_ok && min_x >= -2.0) {
        issues.push(_issue(
            "negative_diameter",
            "error",
            "Toolpath commands a negative diameter (invalid X).",
            Some("path"),
            Some(&format!("min X={min_x:.3}")),
            Some("Clamp programmed X to valid diameter mode, except intentional part-off past center."),
            None,
        ));
    }

    if !envelope_verified(&machine) {
        let mut extra = JsonMap::new();
        extra.insert(
            "feasibility".to_string(),
            Value::String(FeasibilityStatus::ENVELOPE_UNVERIFIED.as_str().to_string()),
        );
        issues.push(_issue(
            "envelope_unverified",
            "warning",
            "Travel limit checks are non-authoritative until envelope is verified.",
            Some("machine_configuration"),
            None,
            Some("Confirm machine envelope against the controller / datasheet."),
            Some(extra),
        ));
    } else {
        let x_travel = val_f64_or_zero(envelope.get("x_travel_mm"));
        let z_travel_raw = if val_is_truthy(envelope.get("z_travel_mm")) {
            envelope.get("z_travel_mm")
        } else {
            envelope.get("max_turning_length_mm")
        };
        let z_travel = val_f64_or_zero(z_travel_raw);
        if x_travel != 0.0 && (max_x / 2.0) > x_travel + 5.0 {
            issues.push(_issue(
                "exceeds_x_travel",
                "error",
                &format!(
                    "Toolpath X reach {:.1} mm radius exceeds X travel {:.1} mm.",
                    max_x / 2.0,
                    x_travel
                ),
                Some("machine_configuration"),
                None,
                Some("Reduce stock/part diameter or use a larger envelope machine."),
                None,
            ));
        }
        let span_z = (max_z - min_z).abs();
        if z_travel != 0.0 && span_z > z_travel + 1.0 {
            issues.push(_issue(
                "exceeds_z_travel",
                "error",
                &format!(
                    "Toolpath Z span {:.1} mm exceeds Z travel {:.1} mm.",
                    span_z, z_travel
                ),
                Some("machine_configuration"),
                None,
                Some("Shorten stickout / finished length or use a longer Z envelope."),
                None,
            ));
        }
        let max_dia = val_f64_or_zero(envelope.get("max_turning_dia_mm"));
        let stock_dia = if val_is_truthy(toolpath_ir.get("stock_diameter_mm")) {
            val_f64_or_zero(toolpath_ir.get("stock_diameter_mm"))
        } else {
            profile_max_od_mm.unwrap_or(0.0)
        };
        if max_dia != 0.0 && stock_dia > max_dia {
            issues.push(_issue(
                "stock_exceeds_envelope",
                "error",
                &format!(
                    "Stock diameter {:.1} mm exceeds max turning dia {:.1} mm.",
                    stock_dia, max_dia
                ),
                Some("machine_configuration"),
                None,
                Some("Select smaller stock or a machine with larger swing."),
                None,
            ));
        }
    }

    for move_item in &moves {
        if move_item.get("move_type").and_then(Value::as_str) == Some("linear")
            && move_item.get("feed_mm_rev").is_some_and(|v| !v.is_null())
            && val_f64(move_item.get("feed_mm_rev"))? <= 0.0
        {
            issues.push(_issue(
                "invalid_feed",
                "error",
                "Linear move has non-positive feed.",
                Some("path"),
                None,
                Some("Assign a positive mm/rev feed to cutting moves."),
                None,
            ));
            break;
        }
    }

    issues.extend(_verify_facing(toolpath_ir, process_plan)?);
    issues.extend(_verify_g71_cycle_start(toolpath_ir, process_plan)?);
    issues.extend(_verify_compensation_contour(toolpath_ir)?);
    issues.extend(_verify_partoff_separation(
        toolpath_ir,
        process_plan,
        profile,
    )?);

    let pass_groups_snapshot: Vec<JsonMap<String, Value>> = toolpath_ir
        .get("pass_groups")
        .and_then(Value::as_array)
        .map(|a| value_array_to_maps(a))
        .unwrap_or_default();
    let plan_ops: Vec<JsonMap<String, Value>> = process_plan
        .get("operations")
        .and_then(Value::as_array)
        .map(|a| value_array_to_maps(a))
        .unwrap_or_default();

    // Holder reach heuristics (not verified clearance)
    for group in &pass_groups_snapshot {
        if group.get("role").and_then(Value::as_str) != Some("bore") {
            continue;
        }
        let depth = if val_is_truthy(toolpath_ir.get("part_length_mm")) {
            val_f64_or_zero(toolpath_ir.get("part_length_mm"))
        } else {
            profile_length_mm.unwrap_or(0.0)
        };
        let assembly_id = group
            .get("assembly_id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        let mut bar_od = 12.0_f64;
        let mut entry: Option<f64> = None;
        for op in &plan_ops {
            let asm = op
                .get("assembly")
                .and_then(Value::as_object)
                .cloned()
                .unwrap_or_default();
            if !assembly_id.is_empty()
                && asm.get("assembly_id").and_then(Value::as_str) == Some(assembly_id.as_str())
                && asm.get("bar_od_mm").is_some_and(|v| !v.is_null())
            {
                bar_od = val_f64(asm.get("bar_od_mm"))?;
            }
            if asm.get("role").and_then(Value::as_str) == Some("drill")
                && asm.get("drill_dia_mm").is_some_and(|v| !v.is_null())
            {
                entry = Some(val_f64(asm.get("drill_dia_mm"))?);
            }
        }
        if let Some(passes) = group.get("passes").and_then(Value::as_array) {
            for p in value_array_to_maps(passes) {
                if p.get("entry_dia_mm").is_some_and(|v| !v.is_null()) {
                    entry = Some(val_f64(p.get("entry_dia_mm"))?);
                }
            }
        }
        if let Some(entry_val) = entry {
            if bar_od > entry_val - 0.5 {
                let mut extra = JsonMap::new();
                extra.insert(
                    "assembly_id".to_string(),
                    Value::String(assembly_id.clone()),
                );
                issues.push(_issue(
                    "boring_bar_cannot_enter",
                    "error",
                    &format!(
                        "Boring bar \u{00d8}{bar_od:.0} cannot enter \u{00d8}{entry_val:.1} pre-drill \u{2014} reach heuristic."
                    ),
                    Some("Boring"),
                    Some(&format!("assembly_id={assembly_id}")),
                    Some("Pre-drill larger or select a smaller boring bar."),
                    Some(extra),
                ));
            }
        }
        if depth > 4.0 * bar_od {
            let mut extra = JsonMap::new();
            extra.insert(
                "assembly_id".to_string(),
                Value::String(assembly_id.clone()),
            );
            issues.push(_issue(
                "excessive_boring_overhang",
                "warning",
                &format!(
                    "Bore depth {depth:.1} mm exceeds ~4\u{00d7} bar OD {bar_od:.0} mm \u{2014} reach heuristic only (not verified holder clearance)."
                ),
                Some("Boring"),
                Some(&format!("assembly_id={assembly_id}")),
                Some("Confirm L/D and holder clearance on the machine."),
                Some(extra),
            ));
        }
    }

    for group in &pass_groups_snapshot {
        if group.get("role").and_then(Value::as_str) != Some("drill") {
            continue;
        }
        if let Some(passes) = group.get("passes").and_then(Value::as_array) {
            if let Some(p) = passes.first().and_then(Value::as_object) {
                let depth = val_f64_or_zero(p.get("depth_mm"));
                let mut max_depth: Option<f64> = None;
                for op in &plan_ops {
                    let asm = op
                        .get("assembly")
                        .and_then(Value::as_object)
                        .cloned()
                        .unwrap_or_default();
                    if asm.get("role").and_then(Value::as_str) == Some("drill") {
                        max_depth = _opt_float(asm.get("max_depth_mm"))?;
                        break;
                    }
                }
                if let Some(md) = max_depth.filter(|&v| v != 0.0) {
                    if depth > md + 0.05 {
                        issues.push(_issue(
                            "drill_exceeds_rated_depth",
                            "warning",
                            &format!("Drill depth {depth:.1} mm exceeds tool rating ~{md:.0} mm."),
                            Some("Drill"),
                            None,
                            Some("Select a longer drill or peck strategy within rating."),
                            None,
                        ));
                    }
                }
            }
        }
    }

    // Remaining material / gouge vs finished OD polyline
    let finished = profile_max_od_mm.unwrap_or(0.0);
    if finished > 0.0 {
        let mut od_targets: Vec<f64> = Vec::new();
        for g in &pass_groups_snapshot {
            if let Some(passes) = g.get("passes").and_then(Value::as_array) {
                for p in value_array_to_maps(passes) {
                    if matches!(
                        p.get("kind").and_then(Value::as_str),
                        Some("od_rough" | "od_finish" | "g71_stock_removal")
                    ) && p.get("target_dia_mm").is_some_and(|v| !v.is_null())
                    {
                        od_targets.push(val_f64_or_zero(p.get("target_dia_mm")));
                    }
                }
            }
        }
        for g in &pass_groups_snapshot {
            if let Some(passes) = g.get("passes").and_then(Value::as_array) {
                for p in value_array_to_maps(passes) {
                    if p.get("kind").and_then(Value::as_str) == Some("g70_finish")
                        && p.get("coordinate_frame").and_then(Value::as_str)
                            != Some("compensated_tool_reference")
                        && p.get("target_dia_mm").is_some_and(|v| !v.is_null())
                    {
                        od_targets.push(val_f64(p.get("target_dia_mm"))?);
                    }
                }
            }
        }
        if let Some(min_target) = od_targets.iter().copied().reduce(f64::min) {
            if min_target > finished + 0.6 {
                issues.push(_issue(
                    "remaining_od_stock",
                    "warning",
                    "OD passes leave more than expected stock vs finished profile.",
                    Some("OD finish"),
                    Some(&format!(
                        "min target \u{00d8}{min_target:.3} vs finished \u{00d8}{finished:.3}"
                    )),
                    Some("Tighten finish allowance or regenerate OD finish passes."),
                    None,
                ));
            }
        }
    }

    let mut final_stock_id: Option<String> = None;
    for group in &pass_groups_snapshot {
        if let Some(sid) = opt_str_nonempty(group.get("stock_after_id")) {
            final_stock_id = Some(sid);
        }
    }
    let final_stock: Option<JsonMap<String, Value>> = toolpath_ir
        .get("stock_states")
        .and_then(Value::as_object)
        .and_then(|states| states.get(final_stock_id.as_deref().unwrap_or("")))
        .and_then(Value::as_object)
        .cloned();

    let replay_ok = val_is_truthy(replay.get("ok"));
    if replay_ok {
        if let (Some(ref fstock), Some(prof)) = (&final_stock, profile) {
            if !prof.od_polyline.is_empty() {
                let z_min = prof.z_min_mm;
                let z_max = prof.z_max_mm;
                let partoff_band = 1.0_f64;

                let finished_r = |z: f64| -> Option<f64> {
                    if z <= z_min + partoff_band {
                        return None;
                    }
                    if z > z_max + 0.2 {
                        return None;
                    }
                    _polyline_radius_at(&prof.od_polyline, z)
                };

                let gouges = gouge_against_finished_od(fstock, finished_r, 0.05);
                if !gouges.is_empty() {
                    let first_details =
                        _first_gouge_operation(toolpath_ir, process_plan, finished_r);
                    let mut evidence_parts: Vec<String> = Vec::with_capacity(gouges.len());
                    for g in &gouges {
                        let fin_r = val_f64(g.get("finished_radius_mm"))?;
                        let stk_r = val_f64(g.get("stock_od_radius_mm"))?;
                        let depth = if val_is_truthy(g.get("gouge_depth_mm")) {
                            val_f64(g.get("gouge_depth_mm"))?
                        } else {
                            fin_r - stk_r
                        };
                        let z_val = val_f64(g.get("z_mm"))?;
                        evidence_parts.push(format!(
                            "Z={z_val:.3}: stock_r={stk_r:.3} < finished_r={fin_r:.3} (gouge_depth={depth:.3} mm)"
                        ));
                    }
                    let op_label = first_details
                        .as_ref()
                        .and_then(|d| {
                            opt_str_nonempty(d.get("operation"))
                                .or_else(|| opt_str_nonempty(d.get("role")))
                        })
                        .unwrap_or_else(|| "path_stock_verification".to_string());
                    let mut extra = JsonMap::new();
                    extra.insert(
                        "gouges".to_string(),
                        Value::Array(gouges.iter().cloned().map(Value::Object).collect()),
                    );
                    extra.insert(
                        "first_gouge_operation".to_string(),
                        first_details.map(Value::Object).unwrap_or(Value::Null),
                    );
                    issues.push(_issue(
                        "finished_profile_gouge",
                        "error",
                        &format!(
                            "Evolving stock gouges finished OD at {} axial location(s).",
                            gouges.len()
                        ),
                        Some(&op_label),
                        Some(&evidence_parts.join("; ")),
                        Some(
                            "Correct the cutting path or stock sweep so remaining OD never undercuts \
                             the finished silhouette (check tapered/chamfer segment interpolation).",
                        ),
                        Some(extra),
                    ));
                }

                // Excess material: remaining stock above finished + small tol after finish ops
                let excess = _excess_against_finished_od(fstock, finished_r, 0.35)?;
                if !excess.is_empty() {
                    let mut ev_parts: Vec<String> = Vec::with_capacity(excess.len());
                    for e in &excess {
                        let z_val = val_f64(e.get("z_mm"))?;
                        let stk_r = val_f64(e.get("stock_od_radius_mm"))?;
                        let fin_r = val_f64(e.get("finished_radius_mm"))?;
                        let ex_mm = val_f64(e.get("excess_mm"))?;
                        ev_parts.push(format!(
                            "Z={z_val:.3}: stock_r={stk_r:.3} > finished_r={fin_r:.3} (excess={ex_mm:.3} mm)"
                        ));
                    }
                    let mut extra = JsonMap::new();
                    extra.insert(
                        "excess_locations".to_string(),
                        Value::Array(excess.iter().cloned().map(Value::Object).collect()),
                    );
                    issues.push(_issue(
                        "finished_profile_excess",
                        "error",
                        &format!(
                            "Remaining stock leaves excess material vs finished OD at {} axial location(s).",
                            excess.len()
                        ),
                        Some("path_stock_verification"),
                        Some(&ev_parts.join("; ")),
                        Some("Finish path / insert envelope must remove down to the target contour."),
                        Some(extra),
                    ));
                }
            }
        }
    }

    if let Some(feats) = features {
        let has_undercuts = feats.iter().any(|f| f.kind == "undercut");
        if has_undercuts {
            let g71 = pass_groups_snapshot.iter().any(|g| {
                g.get("strategy").and_then(Value::as_str) == Some("g71_stock_removal")
                    || g.get("passes")
                        .and_then(Value::as_array)
                        .and_then(|a| a.first())
                        .and_then(Value::as_object)
                        .and_then(|p| p.get("kind"))
                        .and_then(Value::as_str)
                        == Some("g71_stock_removal")
            });
            let blade = pass_groups_snapshot
                .iter()
                .any(|g| g.get("role").and_then(Value::as_str) == Some("groove_external"));
            if !g71 && !blade {
                issues.push(_issue(
                    "undercut_strategy_unverified",
                    "error",
                    "Undercut present without multi-plunge groove or G71 (or equivalent) strategy in toolpath.",
                    Some("OD rough"),
                    None,
                    Some("Plan repeated radial groove plunges or G71 Type II stock removal for the undercut."),
                    None,
                ));
            }
        }
    }

    // Placeholder ops (e.g. threads) must block complete-machining claims.
    for g in &pass_groups_snapshot {
        if val_is_truthy(g.get("placeholder")) {
            let op_name = opt_str_nonempty(g.get("role"))
                .or_else(|| opt_str_nonempty(g.get("op_id")))
                .unwrap_or_else(|| "operation".to_string());
            let op_id_str = val_str(g.get("op_id"));
            let role_str = val_str(g.get("role"));
            issues.push(_issue(
                "operation_path_placeholder",
                "error",
                &format!(
                    "Operation {op_id_str} ({role_str}) is a placeholder with no \
                     machined path \u{2014} cannot claim complete machining."
                ),
                Some(&op_name),
                None,
                Some("Implement and verify the requested cutting path before claiming completion."),
                None,
            ));
        }
    }

    // Tool-reference conventions + cutting-boundary reconstruction (finish Ø)
    let tool_conv_result =
        _verify_tool_conventions_and_finish_diameter(toolpath_ir, process_plan, profile_max_od_mm)?;
    if let Some(tc_issues) = tool_conv_result.get("issues").and_then(Value::as_array) {
        issues.extend(value_array_to_maps(tc_issues));
    }
    let tool_conv_summary = tool_conv_result
        .get("summary")
        .cloned()
        .unwrap_or(Value::Null);
    check_results.insert(
        "tool_reference_conventions".to_string(),
        tool_conv_summary.clone(),
    );

    // Rapid moves vs remaining stock (cutting-geometry scope only)
    let rapid_result = _verify_rapids_against_stock(toolpath_ir)?;
    if let Some(r_issues) = rapid_result.get("issues").and_then(Value::as_array) {
        issues.extend(value_array_to_maps(r_issues));
    }
    let rapid_summary = rapid_result.get("summary").cloned().unwrap_or(Value::Null);
    check_results.insert("rapid_vs_stock".to_string(), rapid_summary.clone());

    // Independent finished-component vs target (no compensation reuse)
    let finished_compare = _verify_finished_part_vs_target(toolpath_ir, profile, process_plan)?;
    if let Some(fc_issues) = finished_compare.get("issues").and_then(Value::as_array) {
        issues.extend(value_array_to_maps(fc_issues));
    }
    let finished_compare_summary = finished_compare
        .get("summary")
        .cloned()
        .unwrap_or(Value::Null);
    check_results.insert(
        "finished_part_vs_target".to_string(),
        finished_compare_summary.clone(),
    );

    let mut step_compare = if let Some(prof) = profile {
        compare_executed_part(toolpath_ir, prof, geometry)
    } else {
        let mut sc = JsonMap::new();
        sc.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        sc.insert("ok".to_string(), Value::Bool(false));
        sc.insert(
            "reason".to_string(),
            Value::String("profile_unavailable".to_string()),
        );
        sc
    };
    let finished_summary_ok = finished_compare_summary
        .as_object()
        .is_some_and(|m| val_is_truthy(m.get("ok")));
    if val_is_truthy(step_compare.get("ok"))
        && (!finished_summary_ok || !profile.is_some_and(|p| p.complete_part_geometry_verified))
    {
        step_compare.insert("status".to_string(), Value::String("failed".to_string()));
        step_compare.insert("ok".to_string(), Value::Bool(false));
        step_compare.insert(
            "reason".to_string(),
            Value::String("dimensional_or_geometry_coverage_check_failed".to_string()),
        );
    }
    if geometry.is_some() && !val_is_truthy(step_compare.get("ok")) {
        let sc_status = step_compare
            .get("status")
            .and_then(Value::as_str)
            .unwrap_or("unresolved");
        issues.push(_issue(
            &format!("finished_step_comparison_{sc_status}"),
            "error",
            "Executed part does not pass direct STEP material/separation comparison.",
            None,
            None,
            None,
            None,
        ));
    }

    let plan_issues: Vec<JsonMap<String, Value>> = process_plan
        .get("issues")
        .and_then(Value::as_array)
        .map(|a| value_array_to_maps(a))
        .unwrap_or_default();
    let plan_codes: BTreeSet<String> = plan_issues
        .iter()
        .filter_map(|i| i.get("code").and_then(Value::as_str).map(String::from))
        .collect();
    if !plan_codes.contains("holder_clearance_heuristic_only") {
        issues.push(_issue(
            "holder_clearance_heuristic_only",
            "info",
            "Holder checks are reach heuristics only \u{2014} not verified holder/fixture clearance.",
            Some("machine_configuration"),
            None,
            Some("Validate holder clearance on the physical machine before production."),
            None,
        ));
    }
    if !plan_codes.contains("chuck_fixture_unverified")
        && !plan_codes.contains("chuck_fixture_out_of_scope")
    {
        issues.push(_issue(
            "chuck_fixture_out_of_scope",
            "info",
            "Chuck/fixture solid interference is outside verified scope.",
            Some("machine_configuration"),
            None,
            Some("Confirm chuck grip, stickout, and jaw clearance independently."),
            None,
        ));
    }

    // Missing operations or unproven assumptions cannot become verified by absence of errors.
    for op in &plan_ops {
        let op_id = op.get("op_id");
        let executed = moves.iter().any(|m| {
            m.get("op_id") == op_id && m.get("move_type").and_then(Value::as_str) != Some("rapid")
        });
        if !executed
            || op.get("status").and_then(Value::as_str) != Some("planned")
            || !val_is_truthy(op.get("assembly"))
        {
            issues.push(_issue(
                "operation_execution_unresolved",
                "error",
                "Required operation lacks an executable path/assembly.",
                op.get("op_id").and_then(Value::as_str),
                None,
                None,
                None,
            ));
        }
    }
    if !profile.is_some_and(|p| p.complete_part_geometry_verified) {
        issues.push(_issue(
            "geometry_coverage_unresolved",
            "error",
            "Complete STEP/profile coverage is not established.",
            None,
            None,
            None,
            None,
        ));
    }
    if val_is_truthy(
        process_plan
            .get("material_assumption")
            .and_then(Value::as_object)
            .and_then(|m| m.get("assumed")),
    ) {
        issues.push(_issue(
            "material_assumption_unresolved",
            "error",
            "Material remains assumed.",
            None,
            None,
            None,
            None,
        ));
    }
    if val_is_truthy(
        process_plan
            .get("stock")
            .and_then(Value::as_object)
            .and_then(|s| s.get("provenance"))
            .and_then(Value::as_object)
            .and_then(|p| p.get("auto_derived")),
    ) {
        issues.push(_issue(
            "setup_assumption_unresolved",
            "error",
            "Stock/grip/jaw setup is a teaching proposal.",
            None,
            None,
            None,
            None,
        ));
    }
    if !val_is_truthy(
        process_plan
            .get("geometry_provenance")
            .and_then(Value::as_object)
            .and_then(|g| g.get("input_sha256")),
    ) {
        issues.push(_issue(
            "input_provenance_unresolved",
            "error",
            "Loaded STEP identity is unavailable.",
            None,
            None,
            None,
            None,
        ));
    }
    issues.push(_issue(
        "holder_clearance_unresolved",
        "error",
        "Insert/holder/fixture swept clearance is not implemented.",
        None,
        None,
        None,
        None,
    ));
    for plan_issue in &plan_issues {
        if plan_issue.get("severity").and_then(Value::as_str) == Some("error") {
            issues.push(plan_issue.clone());
        }
    }

    let allows_teaching_preview = !moves.is_empty()
        && !issues
            .iter()
            .any(|i| i.get("code").and_then(Value::as_str) == Some("empty_toolpath"));
    let blocks_validated_export = true;
    let controller_confirmed = val_is_truthy(machine.get("controller_confirmed"));
    if !controller_confirmed
        && !plan_codes.contains("controller_unconfirmed")
        && !plan_codes.contains("validated_export_blocked_controller")
    {
        issues.push(_issue(
            "validated_export_blocked_controller",
            "info",
            "Validated machine-ready NC blocked: controller unconfirmed.",
            Some("machine_configuration"),
            None,
            Some("Confirm controller identity and dialect before enabling validated export."),
            None,
        ));
    }

    let coverage_status: String = profile
        .map(|p| p.coverage_status.clone())
        .filter(|s| !s.is_empty())
        .or_else(|| opt_str_nonempty(process_plan.get("coverage_status")))
        .or_else(|| {
            process_plan
                .get("feature_coverage")
                .and_then(Value::as_object)
                .and_then(|fc| opt_str_nonempty(fc.get("status")))
        })
        .or_else(|| opt_str_nonempty(toolpath_ir.get("coverage_status")))
        .unwrap_or_else(|| "unknown".to_string());

    // Split machining checks — never collapse into a single opaque "passed"
    let pass_groups_current: Vec<JsonMap<String, Value>> = toolpath_ir
        .get("pass_groups")
        .and_then(Value::as_array)
        .map(|a| value_array_to_maps(a))
        .unwrap_or_default();
    let roles: BTreeSet<String> = pass_groups_current
        .iter()
        .filter_map(|g| g.get("role").and_then(Value::as_str).map(String::from))
        .collect();

    let facing_codes: BTreeSet<String> = [
        "FACING_DIAGONAL_CUT",
        "FACING_TARGET_NOT_REACHED",
        "facing_target_unresolved",
        "facing_execution_unresolved",
    ]
    .into_iter()
    .map(String::from)
    .collect();
    let mut facing_summary =
        _summarize_check(&issues, &facing_codes, "facing", roles.contains("face"));

    let g71_codes: BTreeSet<String> = [
        "G71_CYCLE_START_INSIDE_STOCK",
        "G71_CYCLE_START_FOLLOWS_PROFILE",
        "G71_PROFILE_EXCEEDS_START_X",
    ]
    .into_iter()
    .map(String::from)
    .collect();
    let g71_relevant = pass_groups_current.iter().any(|g| {
        g.get("strategy").and_then(Value::as_str) == Some("g71_stock_removal")
            || g.get("passes")
                .and_then(Value::as_array)
                .and_then(|a| a.first())
                .and_then(Value::as_object)
                .and_then(|p| p.get("kind"))
                .and_then(Value::as_str)
                == Some("g71_stock_removal")
    });
    let mut g71_summary = _summarize_check(&issues, &g71_codes, "g71_roughing", g71_relevant);

    let finish_codes: BTreeSet<String> = [
        "COMPENSATION_UNIFORM_X_SHIFT",
        "COMPENSATION_MISSING",
        "COMPENSATION_CONTOUR_MISSING",
        "COMPENSATION_APPROACH_ONLY",
        "G70_DUPLICATE_TRAVERSAL_RISK",
        "finished_profile_gouge",
        "finished_profile_excess",
        "finish_cutting_diameter_mismatch",
        "tool_convention_unresolved",
    ]
    .into_iter()
    .map(String::from)
    .collect();
    let finish_relevant = roles.contains("od_profile") || roles.contains("od_finish");
    let mut finish_summary =
        _summarize_check(&issues, &finish_codes, "od_finishing", finish_relevant);

    let partoff_codes: BTreeSet<String> = issues
        .iter()
        .filter_map(|i| i.get("code").and_then(Value::as_str))
        .filter(|c| c.starts_with("PARTOFF_"))
        .map(String::from)
        .collect();
    let mut partoff_summary = _summarize_check(
        &issues,
        &partoff_codes,
        "partoff",
        roles.contains("partoff"),
    );

    let stock_gouge_codes: BTreeSet<String> = [
        "finished_profile_gouge",
        "finished_profile_excess",
        "remaining_od_stock",
    ]
    .into_iter()
    .map(String::from)
    .collect();
    let mut stock_gouge_summary =
        _summarize_check(&issues, &stock_gouge_codes, "stock_silhouette", true);

    let role_summary_pairs: [(&[&str], &mut JsonMap<String, Value>); 4] = [
        (&["face"], &mut facing_summary),
        (&["od_rough"], &mut g71_summary),
        (&["od_profile", "od_finish"], &mut finish_summary),
        (&["partoff"], &mut partoff_summary),
    ];
    for (role_set, summary) in role_summary_pairs {
        let op_ids: BTreeSet<String> = plan_ops
            .iter()
            .filter(|op| {
                op.get("assembly")
                    .and_then(Value::as_object)
                    .and_then(|a| a.get("role"))
                    .and_then(Value::as_str)
                    .is_some_and(|r| role_set.contains(&r))
            })
            .filter_map(|op| op.get("op_id").and_then(Value::as_str).map(String::from))
            .collect();
        let local: Vec<JsonMap<String, Value>> = issues
            .iter()
            .filter(|i| {
                i.get("operation")
                    .and_then(Value::as_str)
                    .is_some_and(|op| op_ids.contains(op))
            })
            .cloned()
            .collect();
        if !local.is_empty() && summary.get("status").and_then(Value::as_str) != Some("not_run") {
            let existing_codes: BTreeSet<String> = summary
                .get("issues")
                .and_then(Value::as_array)
                .map(|arr| {
                    arr.iter()
                        .filter_map(|r| r.as_object())
                        .filter_map(|r| r.get("code").and_then(Value::as_str).map(String::from))
                        .collect()
                })
                .unwrap_or_default();
            let mut combined = local;
            for i in &issues {
                if i.get("code")
                    .and_then(Value::as_str)
                    .is_some_and(|c| existing_codes.contains(c))
                {
                    combined.push(i.clone());
                }
            }
            let combined_codes: BTreeSet<String> = combined
                .iter()
                .filter_map(|i| i.get("code").and_then(Value::as_str).map(String::from))
                .collect();
            let name = summary
                .get("name")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            let updated = _summarize_check(&combined, &combined_codes, &name, true);
            for (k, v) in updated {
                summary.insert(k, v);
            }
        }
    }

    if !replay_ok {
        stock_gouge_summary.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        stock_gouge_summary.insert("ok".to_string(), Value::Bool(false));
    }

    // Any unimplemented global requirement prevents an overall verified result.
    let has_known_failures = issues.iter().any(|i| {
        if i.get("severity").and_then(Value::as_str) != Some("error") {
            return false;
        }
        let code_lower = i
            .get("code")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_lowercase();
        !["unresolved", "assumed", "unexecuted", "not_executed"]
            .iter()
            .any(|word| code_lower.contains(word))
    });
    let ok = !issues
        .iter()
        .any(|i| i.get("severity").and_then(Value::as_str) == Some("error"));
    let status = if has_known_failures {
        "failed"
    } else if ok {
        "passed"
    } else {
        "unresolved"
    };

    let setup_or_stock = if val_is_truthy(process_plan.get("setup")) {
        process_plan.get("setup").cloned().unwrap_or(Value::Null)
    } else {
        process_plan.get("stock").cloned().unwrap_or(Value::Null)
    };
    let ops_val = process_plan
        .get("operations")
        .filter(|v| val_is_truthy(Some(v)))
        .cloned()
        .unwrap_or_else(|| Value::Array(Vec::new()));
    let mut replay_contract_obj = JsonMap::new();
    replay_contract_obj.insert(
        "contract".to_string(),
        process_plan
            .get("cutting_replay_contract")
            .cloned()
            .unwrap_or(Value::Null),
    );
    replay_contract_obj.insert(
        "initial_position".to_string(),
        toolpath_ir
            .get("initial_position")
            .cloned()
            .unwrap_or(Value::Null),
    );
    replay_contract_obj.insert(
        "cutter_sagitta_mm".to_string(),
        replay
            .get("cutter_sagitta_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );
    replay_contract_obj.insert(
        "resolved_offsets".to_string(),
        toolpath_ir
            .get("resolved_offsets")
            .cloned()
            .unwrap_or(Value::Null),
    );
    let stripped_moves: Vec<Value> = moves
        .iter()
        .map(|m| {
            let mut nm = JsonMap::new();
            for (k, v) in m {
                if k != "stock_sweep" && k != "stock_before_id" && k != "stock_after_id" {
                    nm.insert(k.clone(), v.clone());
                }
            }
            Value::Object(nm)
        })
        .collect();

    let mut evidence_binding = JsonMap::new();
    evidence_binding.insert(
        "input_sha256".to_string(),
        process_plan
            .get("geometry_provenance")
            .and_then(Value::as_object)
            .and_then(|g| g.get("input_sha256"))
            .cloned()
            .unwrap_or(Value::Null),
    );
    evidence_binding.insert(
        "profile_sha256".to_string(),
        profile
            .and_then(|p| digest_json(&Value::Object(p.to_dict())))
            .map(Value::String)
            .unwrap_or(Value::Null),
    );
    evidence_binding.insert(
        "setup_sha256".to_string(),
        digest_json(&setup_or_stock)
            .map(Value::String)
            .unwrap_or(Value::Null),
    );
    evidence_binding.insert(
        "operations_sha256".to_string(),
        digest_json(&ops_val)
            .map(Value::String)
            .unwrap_or(Value::Null),
    );
    evidence_binding.insert(
        "replay_contract_sha256".to_string(),
        digest_json(&Value::Object(replay_contract_obj))
            .map(Value::String)
            .unwrap_or(Value::Null),
    );
    evidence_binding.insert(
        "ir_moves_sha256".to_string(),
        digest_json(&Value::Array(stripped_moves))
            .map(Value::String)
            .unwrap_or(Value::Null),
    );
    let prof_rep_id = profile
        .map(|p| p.verified_profile_representation_id.clone())
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| "lathe-profile/v1:od_id_polyline".to_string());
    evidence_binding.insert(
        "profile_representation_id".to_string(),
        Value::String(prof_rep_id),
    );
    evidence_binding.insert(
        "coverage_method".to_string(),
        profile
            .map(|p| Value::String(p.coverage_method.clone()))
            .unwrap_or(Value::Null),
    );
    evidence_binding.insert(
        "setup_schema".to_string(),
        process_plan
            .get("setup")
            .and_then(Value::as_object)
            .and_then(|s| s.get("schema_version"))
            .cloned()
            .unwrap_or(Value::Null),
    );
    evidence_binding.insert(
        "stock_length_mm".to_string(),
        process_plan
            .get("stock")
            .and_then(Value::as_object)
            .and_then(|s| s.get("length_mm"))
            .cloned()
            .unwrap_or(Value::Null),
    );
    evidence_binding.insert(
        "stock_diameter_mm".to_string(),
        toolpath_ir
            .get("stock_diameter_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );
    evidence_binding.insert("move_count".to_string(), Value::from(moves.len() as i64));
    evidence_binding.insert(
        "pass_group_count".to_string(),
        Value::from(pass_groups_current.len() as i64),
    );
    evidence_binding.insert(
        "input_binding_note".to_string(),
        Value::String(
            "Evidence is bound to CAM profile representation, setup model, and toolpath IR; \
             SHA-256 identities are recomputed for this verification invocation."
                .to_string(),
        ),
    );

    let empty_map = JsonMap::new();
    let tc_map = tool_conv_summary.as_object().unwrap_or(&empty_map);
    let rapid_map = rapid_summary.as_object().unwrap_or(&empty_map);
    let fc_map = finished_compare_summary.as_object().unwrap_or(&empty_map);
    let geometric_rows: [&JsonMap<String, Value>; 10] = [
        &replay,
        &facing_summary,
        &g71_summary,
        &finish_summary,
        &partoff_summary,
        &stock_gouge_summary,
        tc_map,
        rapid_map,
        fc_map,
        &step_compare,
    ];
    let geometric_ok = geometric_rows.iter().all(|r| val_is_truthy(r.get("ok")));
    let geometric_status = if geometric_ok {
        "passed"
    } else if geometric_rows
        .iter()
        .any(|r| r.get("status").and_then(Value::as_str) == Some("failed"))
    {
        "failed"
    } else {
        "unresolved"
    };

    let mut geom_cov = JsonMap::new();
    let geom_cov_status = if !coverage_status.is_empty() {
        coverage_status
    } else {
        opt_str_nonempty(process_plan.get("feasibility")).unwrap_or_else(|| "unknown".to_string())
    };
    geom_cov.insert("status".to_string(), Value::String(geom_cov_status));
    let cov_method = profile
        .map(|p| p.coverage_method.clone())
        .filter(|s| !s.is_empty())
        .or_else(|| opt_str_nonempty(process_plan.get("coverage_method")));
    geom_cov.insert(
        "coverage_method".to_string(),
        cov_method.map(Value::String).unwrap_or(Value::Null),
    );
    geom_cov.insert(
        "complete_part_geometry_verified".to_string(),
        Value::Bool(profile.is_some_and(|p| p.complete_part_geometry_verified)),
    );
    geom_cov.insert(
        "verified_profile_representation_id".to_string(),
        Value::String(
            profile
                .map(|p| p.verified_profile_representation_id.clone())
                .unwrap_or_default(),
        ),
    );
    geom_cov.insert(
        "note".to_string(),
        Value::String(
            "Coverage must use reconstructed-solid evidence for complete_within_scope; \
             vertex_screening alone never certifies complete-part geometry."
                .to_string(),
        ),
    );

    let mut holder_fixture = JsonMap::new();
    holder_fixture.insert(
        "status".to_string(),
        Value::String("unresolved".to_string()),
    );
    holder_fixture.insert("ok".to_string(), Value::Bool(false));

    let mut teaching_geom = JsonMap::new();
    teaching_geom.insert(
        "status".to_string(),
        Value::String(geometric_status.to_string()),
    );
    teaching_geom.insert("ok".to_string(), Value::Bool(geometric_ok));
    teaching_geom.insert(
        "basis".to_string(),
        Value::String("declared_teaching_assumptions".to_string()),
    );
    teaching_geom.insert("machine_setup_confirmed".to_string(), Value::Bool(false));
    teaching_geom.insert(
        "note".to_string(),
        Value::String(
            "Geometric cuts and separation under declared teaching assumptions; machine-ready export remains blocked."
                .to_string(),
        ),
    );

    let mut path_stock = JsonMap::new();
    path_stock.insert(
        "status".to_string(),
        Value::String(geometric_status.to_string()),
    );
    path_stock.insert("ok".to_string(), Value::Bool(geometric_ok));
    path_stock.insert(
        "basis".to_string(),
        Value::String("declared_teaching_assumptions".to_string()),
    );
    path_stock.insert("machine_setup_confirmed".to_string(), Value::Bool(false));
    path_stock.insert(
        "note".to_string(),
        Value::String(
            "Geometric cutting/stock checks under declared teaching assumptions. \
             Machine setup and holder/fixture clearance remain separate and unconfirmed."
                .to_string(),
        ),
    );
    path_stock.insert(
        "split_checks".to_string(),
        Value::Array(
            [
                "facing",
                "g71_roughing",
                "od_finishing",
                "partoff",
                "stock_silhouette",
                "tool_reference_conventions",
                "rapid_vs_stock",
                "finished_part_vs_target",
                "finished_part_vs_step",
            ]
            .into_iter()
            .map(|s| Value::String(s.to_string()))
            .collect(),
        ),
    );

    let mut nc_recon = JsonMap::new();
    nc_recon.insert(
        "status".to_string(),
        Value::String("pending_post".to_string()),
    );
    nc_recon.insert(
        "note".to_string(),
        Value::String(
            "Filled after post; IR\u{2194}NC agreement alone does not prove correct machining."
                .to_string(),
        ),
    );

    let mut machine_cfg = JsonMap::new();
    let machine_cfg_status = if !controller_confirmed {
        "unconfirmed"
    } else if !envelope_verified(&machine) {
        "envelope_unverified"
    } else {
        "confirmed"
    };
    machine_cfg.insert(
        "status".to_string(),
        Value::String(machine_cfg_status.to_string()),
    );
    machine_cfg.insert(
        "controller_confirmed".to_string(),
        Value::Bool(controller_confirmed),
    );
    machine_cfg.insert(
        "blocks_validated_export".to_string(),
        Value::Bool(blocks_validated_export),
    );

    let mut results = JsonMap::new();
    results.insert("geometry_coverage".to_string(), Value::Object(geom_cov));
    results.insert("stock_replay".to_string(), Value::Object(replay));
    results.insert(
        "holder_fixture_clearance".to_string(),
        Value::Object(holder_fixture),
    );
    results.insert(
        "finished_part_vs_step".to_string(),
        Value::Object(step_compare),
    );
    results.insert(
        "teaching_geometric_verification".to_string(),
        Value::Object(teaching_geom),
    );
    results.insert("facing".to_string(), Value::Object(facing_summary));
    results.insert("g71_roughing".to_string(), Value::Object(g71_summary));
    results.insert("od_finishing".to_string(), Value::Object(finish_summary));
    results.insert("partoff".to_string(), Value::Object(partoff_summary));
    results.insert(
        "stock_silhouette".to_string(),
        Value::Object(stock_gouge_summary),
    );
    results.insert(
        "tool_reference_conventions".to_string(),
        check_results
            .get("tool_reference_conventions")
            .cloned()
            .unwrap_or(Value::Null),
    );
    results.insert(
        "rapid_vs_stock".to_string(),
        check_results
            .get("rapid_vs_stock")
            .cloned()
            .unwrap_or(Value::Null),
    );
    results.insert(
        "finished_part_vs_target".to_string(),
        check_results
            .get("finished_part_vs_target")
            .cloned()
            .unwrap_or(Value::Null),
    );
    results.insert(
        "path_stock_verification".to_string(),
        Value::Object(path_stock),
    );
    results.insert("nc_reconstruction".to_string(), Value::Object(nc_recon));
    results.insert(
        "machine_configuration".to_string(),
        Value::Object(machine_cfg),
    );
    results.insert(
        "resolved_offsets".to_string(),
        Value::Object(resolved_offsets),
    );
    results.insert(
        "offset_machine_placement".to_string(),
        Value::Object(placement),
    );
    results.insert(
        "evidence_binding".to_string(),
        Value::Object(evidence_binding),
    );
    results.insert(
        "machining_compare_budgets".to_string(),
        budgets_to_value(&machining_compare_budgets()),
    );

    let mut extents = JsonMap::new();
    extents.insert("min_x_mm".to_string(), Value::from(min_x));
    extents.insert("max_x_mm".to_string(), Value::from(max_x));
    extents.insert("min_z_mm".to_string(), Value::from(min_z));
    extents.insert("max_z_mm".to_string(), Value::from(max_z));

    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(ok));
    out.insert("status".to_string(), Value::String(status.to_string()));
    out.insert(
        "issues".to_string(),
        Value::Array(issues.into_iter().map(Value::Object).collect()),
    );
    out.insert("extents".to_string(), Value::Object(extents));
    out.insert(
        "verification_scope".to_string(),
        Value::Object(verification_scope),
    );
    out.insert("results".to_string(), Value::Object(results));
    out.insert(
        "allows_teaching_preview".to_string(),
        Value::Bool(allows_teaching_preview),
    );
    out.insert(
        "blocks_validated_export".to_string(),
        Value::Bool(blocks_validated_export),
    );
    out.insert(
        "blocks_gcode".to_string(),
        Value::Bool(blocks_validated_export),
    );
    out.insert(
        "final_stock_id".to_string(),
        final_stock_id.map(Value::String).unwrap_or(Value::Null),
    );
    Ok(out)
}

// py: lathe_cam/verify.py::_verify_facing @ a446fffe80aa
pub fn _verify_facing(
    toolpath_ir: &JsonMap<String, Value>,
    process_plan: &JsonMap<String, Value>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    let moves = toolpath_ir
        .get("moves")
        .and_then(Value::as_array)
        .map(|a| value_array_to_maps(a))
        .unwrap_or_default();
    let face_groups: Vec<JsonMap<String, Value>> = toolpath_ir
        .get("pass_groups")
        .and_then(Value::as_array)
        .map(|a| value_array_to_maps(a))
        .unwrap_or_default()
        .into_iter()
        .filter(|g| g.get("role").and_then(Value::as_str) == Some("face"))
        .collect();
    if face_groups.is_empty() {
        return Ok(issues);
    }

    let stock = process_plan
        .get("stock")
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();
    let setup = process_plan
        .get("setup")
        .filter(|v| val_is_truthy(Some(v)))
        .and_then(Value::as_object)
        .or_else(|| stock.get("setup").and_then(Value::as_object))
        .cloned()
        .unwrap_or_default();
    let Some(z_finished_val) = setup.get("finished_front_z_mm").filter(|v| !v.is_null()) else {
        return Ok(vec![_issue(
            "facing_target_unresolved",
            "error",
            "Setup has no finished-front coordinate.",
            Some("Facing"),
            None,
            None,
            None,
        )]);
    };
    let z_finished = val_f64(Some(z_finished_val))?;
    let face_op_ids: BTreeSet<String> = face_groups
        .iter()
        .filter_map(|g| g.get("op_id").and_then(Value::as_str).map(String::from))
        .collect();

    let mut prev_x: Option<f64> = None;
    let mut prev_z: Option<f64> = None;
    let mut face_cuts: Vec<JsonMap<String, Value>> = Vec::new();
    for m in &moves {
        let mtype = m.get("move_type").and_then(Value::as_str);
        if mtype == Some("linear")
            && m.get("op_id")
                .and_then(Value::as_str)
                .is_some_and(|id| face_op_ids.contains(id))
        {
            let x1 = val_f64(m.get("x_mm"))?;
            let z1 = val_f64(m.get("z_mm"))?;
            if let (Some(px), Some(pz)) = (prev_x, prev_z) {
                let dx = (x1 - px).abs();
                let dz = (z1 - pz).abs();
                if dx > 0.05 && dz > 0.05 {
                    issues.push(_issue(
                        "FACING_DIAGONAL_CUT",
                        "error",
                        "Generated motion does not establish a planar face at constant Z.",
                        Some("Facing"),
                        Some(&format!(
                            "Diagonal cut from X{px:.3} Z{pz:.3} to X{x1:.3} Z{z1:.3}"
                        )),
                        Some("Regenerate facing passes at constant Z with axial approach first."),
                        None,
                    ));
                }
            }
            face_cuts.push(m.clone());
        }
        if matches!(mtype, Some("rapid" | "linear" | "arc_cw" | "arc_ccw")) {
            prev_x = Some(val_f64_or_zero(m.get("x_mm")));
            prev_z = Some(val_f64_or_zero(m.get("z_mm")));
        }
    }

    if face_cuts.is_empty() {
        issues.push(_issue(
            "facing_execution_unresolved",
            "error",
            "Facing operation has no actual cutting move.",
            Some("Facing"),
            None,
            None,
            None,
        ));
    } else {
        let final_cut = face_cuts.last().unwrap();
        let final_z = val_f64(final_cut.get("z_mm"))?;
        let final_x = val_f64(final_cut.get("x_mm"))?;
        if (final_z - z_finished).abs() > 0.05 {
            issues.push(_issue(
                "FACING_TARGET_NOT_REACHED",
                "error",
                "Generated motion does not establish the target planar face.",
                Some("Facing"),
                Some(&format!(
                    "Final face cut Z={final_z:.3}; target Z={z_finished:.3}"
                )),
                Some("Regenerate facing passes to the finished free-end Z."),
                None,
            ));
        }
        if final_x > 0.15 {
            issues.push(_issue(
                "FACING_TARGET_NOT_REACHED",
                "error",
                "Facing pass does not reach the axis (residual face boss).",
                Some("Facing"),
                Some(&format!("Final face X={final_x:.3}")),
                Some("Face through to X0 at the finished Z plane."),
                None,
            ));
        }
    }

    // Swept stock after facing must not leave blank beyond finished Z
    let states = toolpath_ir.get("stock_states").and_then(Value::as_object);
    for group in &face_groups {
        let after_id = group
            .get("stock_after_id")
            .and_then(Value::as_str)
            .unwrap_or("");
        let Some(after) = states
            .and_then(|s| s.get(after_id))
            .and_then(Value::as_object)
        else {
            continue;
        };
        let z_hi = after
            .get("intervals")
            .and_then(Value::as_array)
            .map(|ivs| {
                ivs.iter()
                    .filter_map(Value::as_object)
                    .map(|iv| val_f64_or_zero(iv.get("z1_mm")))
                    .fold(None, |acc: Option<f64>, v| {
                        Some(acc.map_or(v, |a| a.max(v)))
                    })
            })
            .unwrap_or(None);
        if let Some(zh) = z_hi {
            if zh > z_finished + 0.15 {
                issues.push(_issue(
                    "FACING_TARGET_NOT_REACHED",
                    "error",
                    "Swept cutting geometry leaves stock beyond the finished face plane.",
                    Some("Facing"),
                    Some(&format!(
                        "stock z_max={zh:.3} after face; target Z={z_finished:.3}"
                    )),
                    Some("Regenerate constant-Z facing so the free-end stock face is trimmed."),
                    None,
                ));
            }
        }
        if let Some(passes) = group.get("passes").and_then(Value::as_array) {
            for p in value_array_to_maps(passes) {
                if p.get("constant_z") == Some(&Value::Bool(false)) {
                    issues.push(_issue(
                        "FACING_DIAGONAL_CUT",
                        "error",
                        "Face pass group is not marked constant-Z.",
                        Some("Facing"),
                        None,
                        Some("Regenerate facing with constant-Z cutting moves."),
                        None,
                    ));
                }
            }
        }
    }
    Ok(issues)
}

// py: lathe_cam/verify.py::_verify_g71_cycle_start @ ba3fcadf7f9b
pub fn _verify_g71_cycle_start(
    toolpath_ir: &JsonMap<String, Value>,
    process_plan: &JsonMap<String, Value>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    let stock_dia = if val_is_truthy(toolpath_ir.get("stock_diameter_mm")) {
        val_f64_or_zero(toolpath_ir.get("stock_diameter_mm"))
    } else {
        val_f64_or_zero(
            process_plan
                .get("stock")
                .and_then(Value::as_object)
                .and_then(|s| s.get("diameter_mm")),
        )
    };

    for move_item in toolpath_ir
        .get("moves")
        .and_then(Value::as_array)
        .map(|a| value_array_to_maps(a))
        .unwrap_or_default()
    {
        if move_item.get("move_type").and_then(Value::as_str) != Some("g71") {
            continue;
        }
        let cfg = move_item
            .get("g71")
            .and_then(Value::as_object)
            .cloned()
            .unwrap_or_default();
        let profile = cfg
            .get("profile")
            .and_then(Value::as_array)
            .map(|a| value_array_to_maps(a))
            .unwrap_or_default();
        if profile.is_empty() {
            continue;
        }
        let cycle_start = if val_is_truthy(cfg.get("cycle_start_x_mm")) {
            val_f64_or_zero(cfg.get("cycle_start_x_mm"))
        } else {
            val_f64_or_zero(move_item.get("x_mm"))
        };
        let first_x = val_f64(profile[0].get("x_mm"))?;
        let mut max_profile_x = f64::NEG_INFINITY;
        for p in &profile {
            let x = val_f64(p.get("x_mm"))?;
            if x > max_profile_x {
                max_profile_x = x;
            }
        }
        if stock_dia > 0.0 && cycle_start + 0.05 < stock_dia {
            issues.push(_issue(
                "G71_CYCLE_START_INSIDE_STOCK",
                "error",
                "G71 cycle start is inside the current stock radial envelope for conventional OD Type II roughing.",
                Some("OD rough (G71)"),
                Some(&format!(
                    "cycle start X{cycle_start:.3}; stock \u{00d8}{stock_dia:.3}; \
                     profile first X{first_x:.3}; profile max X{max_profile_x:.3}"
                )),
                Some("Derive cycle start from stock diameter (+ clearance), independent of profile P."),
                None,
            ));
        }
        if (cycle_start - first_x).abs() < 0.05 && max_profile_x > first_x + 0.05 {
            issues.push(_issue(
                "G71_CYCLE_START_FOLLOWS_PROFILE",
                "error",
                "G71 start equals the profile first X while the Type II profile later exceeds that start \u{2014} Haas-style Type II constraint risk.",
                Some("OD rough (G71)"),
                Some(&format!(
                    "start=X{cycle_start:.3} == profile[0]; later max X{max_profile_x:.3}"
                )),
                Some("Start at stock OD so the defining profile stays at/under start X until Q."),
                None,
            ));
        }
        if max_profile_x > cycle_start + 0.05 {
            issues.push(_issue(
                "G71_PROFILE_EXCEEDS_START_X",
                "error",
                "Type II profile exceeds cycle-start X before the ending Q block.",
                Some("OD rough (G71)"),
                Some(&format!(
                    "max profile X{max_profile_x:.3} > start X{cycle_start:.3}"
                )),
                Some("Raise cycle start to at least stock/profile envelope before G71."),
                None,
            ));
        }
    }
    Ok(issues)
}

// py: lathe_cam/verify.py::_verify_compensation_contour @ 59af431a979b
pub fn _verify_compensation_contour(
    toolpath_ir: &JsonMap<String, Value>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    let finish_moves: Vec<JsonMap<String, Value>> = toolpath_ir
        .get("moves")
        .and_then(Value::as_array)
        .map(|a| value_array_to_maps(a))
        .unwrap_or_default()
        .into_iter()
        .filter(|m| {
            m.get("move_type").and_then(Value::as_str) == Some("g70")
                || (m.get("phase").and_then(Value::as_str) == Some("cutting")
                    && m.get("coordinate_frame").and_then(Value::as_str)
                        == Some("compensated_tool_reference"))
        })
        .collect();
    if finish_moves.is_empty() {
        return Ok(issues);
    }

    let sample = finish_moves
        .iter()
        .find(|m| {
            val_is_truthy(m.get("compensated_profile"))
                || val_is_truthy(
                    m.get("g70")
                        .and_then(Value::as_object)
                        .and_then(|c| c.get("profile")),
                )
        })
        .unwrap_or(&finish_moves[0]);
    let cfg = sample
        .get("g70")
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();
    let frame =
        opt_str_nonempty(sample.get("coordinate_frame")).unwrap_or_else(|| "contour".to_string());
    let compensated: Vec<JsonMap<String, Value>> =
        if val_is_truthy(sample.get("compensated_profile")) {
            sample
                .get("compensated_profile")
                .and_then(Value::as_array)
                .map(|a| value_array_to_maps(a))
                .unwrap_or_default()
        } else {
            cfg.get("profile")
                .and_then(Value::as_array)
                .map(|a| value_array_to_maps(a))
                .unwrap_or_default()
        };
    let contour: Vec<JsonMap<String, Value>> = if val_is_truthy(sample.get("contour_profile")) {
        sample
            .get("contour_profile")
            .and_then(Value::as_array)
            .map(|a| value_array_to_maps(a))
            .unwrap_or_default()
    } else if val_is_truthy(sample.get("finish_envelope_profile")) {
        sample
            .get("finish_envelope_profile")
            .and_then(Value::as_array)
            .map(|a| value_array_to_maps(a))
            .unwrap_or_default()
    } else {
        cfg.get("contour_profile")
            .and_then(Value::as_array)
            .map(|a| value_array_to_maps(a))
            .unwrap_or_default()
    };

    if frame != "compensated_tool_reference" {
        return Ok(issues);
    }
    if compensated.is_empty() || contour.is_empty() {
        issues.push(_issue(
            "COMPENSATION_CONTOUR_MISSING",
            "error",
            "Finishing claims engine compensation but profile data is incomplete.",
            Some("OD finish"),
            None,
            Some("Emit a full nose-centre compensated contour under G40."),
            None,
        ));
        return Ok(issues);
    }

    if sample.get("move_type").and_then(Value::as_str) == Some("g70")
        && val_is_truthy(cfg.get("emit_own_blocks"))
    {
        issues.push(_issue(
            "G70_DUPLICATE_TRAVERSAL_RISK",
            "error",
            "G70 with live own blocks would execute the contour twice.",
            Some("OD finish"),
            None,
            Some("Use explicit finish moves once, or defer profile blocks correctly."),
            None,
        ));
    }

    let tool_ref = opt_str_nonempty(sample.get("tool_reference"))
        .or_else(|| opt_str_nonempty(cfg.get("tool_reference")))
        .unwrap_or_else(|| "nose_centre".to_string());
    let mut c_max_x = f64::NEG_INFINITY;
    let mut c_min_x = f64::INFINITY;
    for p in &contour {
        let x = val_f64(p.get("x_mm"))?;
        if x > c_max_x {
            c_max_x = x;
        }
        if x < c_min_x {
            c_min_x = x;
        }
    }
    let non_cylindrical = (c_max_x - c_min_x) > 1e-6;
    if non_cylindrical && compensation_is_uniform_x_shift(&contour, &compensated, 0.02, 0.05) {
        let c_preview: Vec<Value> = contour.iter().take(2).cloned().map(Value::Object).collect();
        let comp_preview: Vec<Value> = compensated
            .iter()
            .take(2)
            .cloned()
            .map(Value::Object)
            .collect();
        issues.push(_issue(
            "COMPENSATION_UNIFORM_X_SHIFT",
            "error",
            "Nose compensation is a uniform X shift with unchanged Z \u{2014} insufficient for chamfers/shoulders under a circular nose model.",
            Some("OD finish"),
            Some(&format!(
                "tool_reference={tool_ref}; sample contour={}\u{2026} compensated={}\u{2026}",
                Value::Array(c_preview),
                Value::Array(comp_preview),
            )),
            Some("Offset along surface normals with corner transitions; allow Z to change on tapers."),
            None,
        ));
    }

    // Geometric evidence: compensated path must differ, and not only in X
    let mut z_changed = compensated.len() != contour.len();
    if !z_changed {
        for (a, b) in compensated.iter().zip(contour.iter()) {
            if (val_f64(a.get("z_mm"))? - val_f64(b.get("z_mm"))?).abs() > 0.02 {
                z_changed = true;
                break;
            }
        }
    }
    let mut diffs: Vec<f64> = Vec::with_capacity(contour.len());
    for c in &contour {
        let cz = val_f64(c.get("z_mm"))?;
        let cx = val_f64(c.get("x_mm"))?;
        let mut best_dist = f64::INFINITY;
        let mut best_p: Option<&JsonMap<String, Value>> = None;
        for p in &compensated {
            let pz = val_f64(p.get("z_mm"))?;
            let px = val_f64(p.get("x_mm"))?;
            let d = (pz - cz).abs() + 0.01 * (px - cx).abs();
            if d < best_dist {
                best_dist = d;
                best_p = Some(p);
            }
        }
        if let Some(nearest) = best_p {
            let nx = val_f64(nearest.get("x_mm"))?;
            let nz = val_f64(nearest.get("z_mm"))?;
            diffs.push((nx - cx).abs() + (nz - cz).abs());
        }
    }
    let max_diff = diffs.iter().copied().reduce(f64::max).unwrap_or(0.0);
    if diffs.is_empty() || max_diff < 0.05 {
        issues.push(_issue(
            "COMPENSATION_APPROACH_ONLY",
            "error",
            "Compensation is not applied through the finishing contour.",
            Some("OD finish"),
            Some(&format!("max |\u{0394}|={max_diff:.4} mm")),
            Some("Apply nose-centre offset through the complete finishing contour."),
            None,
        ));
    } else if !z_changed && contour.len() >= 3 {
        let mut has_taper = false;
        for i in 0..(contour.len() - 1) {
            let dx =
                (val_f64(contour[i].get("x_mm"))? - val_f64(contour[i + 1].get("x_mm"))?).abs();
            let dz =
                (val_f64(contour[i].get("z_mm"))? - val_f64(contour[i + 1].get("z_mm"))?).abs();
            if dx > 0.2 && dz > 0.2 {
                has_taper = true;
                break;
            }
        }
        if has_taper {
            issues.push(_issue(
                "COMPENSATION_UNIFORM_X_SHIFT",
                "error",
                "Tapered/chamfer segments present but compensated Z matches nominal \u{2014} expected normal-based Z participation for nose-centre path.",
                Some("OD finish"),
                None,
                Some("Recompute compensation with segment normals and corner arcs."),
                None,
            ));
        }
    }
    Ok(issues)
}

// py: lathe_cam/verify.py::_verify_partoff_separation @ 631a6476119f
pub fn _verify_partoff_separation(
    toolpath_ir: &JsonMap<String, Value>,
    process_plan: &JsonMap<String, Value>,
    profile: Option<&TurningProfile>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    let required = val_is_truthy(
        process_plan
            .get("stock")
            .and_then(Value::as_object)
            .and_then(|s| s.get("assumed_bar_work")),
    );
    let ops: Vec<JsonMap<String, Value>> = process_plan
        .get("operations")
        .and_then(Value::as_array)
        .map(|a| value_array_to_maps(a))
        .unwrap_or_default()
        .into_iter()
        .filter(|op| {
            op.get("assembly")
                .and_then(Value::as_object)
                .and_then(|a| a.get("role"))
                .and_then(Value::as_str)
                == Some("partoff")
        })
        .collect();
    let cuts: Vec<JsonMap<String, Value>> = toolpath_ir
        .get("moves")
        .and_then(Value::as_array)
        .map(|a| value_array_to_maps(a))
        .unwrap_or_default()
        .into_iter()
        .filter(|m| {
            m.get("move_type").and_then(Value::as_str) == Some("linear")
                && ops.iter().any(|op| m.get("op_id") == op.get("op_id"))
        })
        .collect();
    if required && cuts.is_empty() {
        return Ok(vec![_issue(
            "PARTOFF_execution_unresolved",
            "error",
            "Required separation has no executed parting cut.",
            Some("Part-off"),
            None,
            None,
            None,
        )]);
    }
    let length_budget = machining_compare_budgets()
        .get("length_abs_mm")
        .copied()
        .unwrap_or(0.10);
    for move_item in &cuts {
        let asm = ops
            .iter()
            .find(|op| op.get("op_id") == move_item.get("op_id"))
            .and_then(|op| op.get("assembly"))
            .and_then(Value::as_object)
            .cloned()
            .unwrap_or_default();
        let width = match blade_cutting_width(&asm) {
            Ok(w) => w,
            Err(exc) => {
                issues.push(_issue(
                    "PARTOFF_cutting_width_unresolved",
                    "error",
                    exc.message(),
                    Some("Part-off"),
                    None,
                    None,
                    None,
                ));
                continue;
            }
        };
        let setup_width = process_plan
            .get("setup")
            .filter(|v| val_is_truthy(Some(v)))
            .and_then(Value::as_object)
            .or_else(|| {
                process_plan
                    .get("stock")
                    .and_then(Value::as_object)
                    .and_then(|s| s.get("setup"))
                    .and_then(Value::as_object)
            })
            .and_then(|s| s.get("kerf_width_mm"))
            .filter(|v| !v.is_null());
        let width_mismatch = match setup_width {
            None => true,
            Some(sw) => (val_f64(Some(sw))? - width).abs() > 1e-8,
        };
        if width_mismatch {
            issues.push(_issue(
                "PARTOFF_setup_width_mismatch",
                "error",
                "Stock setup kerf does not match the selected insert cutting width.",
                Some("Part-off"),
                None,
                None,
                None,
            ));
        }
        if asm.get("crosses_centerline") != Some(&Value::Bool(true)) {
            issues.push(_issue(
                "PARTOFF_TOOL_CANNOT_SEPARATE",
                "error",
                "Blade centreline-crossing capability is not declared true.",
                Some("Part-off"),
                None,
                None,
                None,
            ));
        }
        if val_f64(move_item.get("x_mm"))? > 0.0 {
            issues.push(_issue(
                "PARTOFF_INCOMPLETE_SEPARATION",
                "error",
                "Actual cut ends above the spindle axis.",
                Some("Part-off"),
                None,
                None,
                None,
            ));
        }
        let sweep = move_item.get("stock_sweep").and_then(Value::as_object);
        let Some(sw) = sweep.filter(|s| s.get("role").and_then(Value::as_str) == Some("partoff"))
        else {
            issues.push(_issue(
                "PARTOFF_sweep_unresolved",
                "error",
                "Actual blade sweep could not be reconstructed.",
                Some("Part-off"),
                None,
                None,
                None,
            ));
            continue;
        };
        let z0 = val_f64(sw.get("z0"))?;
        let z1 = val_f64(sw.get("z1"))?;
        let free = z0.max(z1);
        if ((z1 - z0).abs() - width).abs() > 1e-8 {
            issues.push(_issue(
                "PARTOFF_sweep_width_mismatch",
                "error",
                "Replayed slot width differs from the selected cutting edge.",
                Some("Part-off"),
                None,
                None,
                None,
            ));
        }
        if let Some(prof) = profile {
            let err = (free - prof.z_min_mm).abs();
            if err > length_budget {
                let mut extra = JsonMap::new();
                extra.insert("measured_error_mm".to_string(), Value::from(err));
                extra.insert("budget_mm".to_string(), Value::from(length_budget));
                issues.push(_issue(
                    "PARTOFF_INSERT_WIDTH_SHORTENS_PART",
                    "error",
                    "Actual blade free edge differs from the target rear face.",
                    Some("Part-off"),
                    None,
                    None,
                    Some(extra),
                ));
            }
        }
    }
    if !cuts.is_empty()
        && !val_is_truthy(
            toolpath_ir
                .get("stock_replay")
                .and_then(Value::as_object)
                .and_then(|r| r.get("ok")),
        )
    {
        issues.push(_issue(
            "PARTOFF_stock_unresolved",
            "error",
            "Upstream stock/removal is unresolved; complete separation is not certified.",
            Some("Part-off"),
            None,
            None,
            None,
        ));
    }
    Ok(issues)
}

// py: lathe_cam/verify.py::_first_gouge_operation @ 6dfff12bf155
pub fn _first_gouge_operation(
    toolpath_ir: &JsonMap<String, Value>,
    process_plan: &JsonMap<String, Value>,
    mut finished_r_fn: impl FnMut(f64) -> Option<f64>,
) -> Option<JsonMap<String, Value>> {
    let mut op_by_id: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    if let Some(ops) = process_plan.get("operations").and_then(Value::as_array) {
        for op in value_array_to_maps(ops) {
            if let Some(id) = op.get("op_id").and_then(Value::as_str) {
                op_by_id.insert(id.to_string(), op);
            }
        }
    }
    let states = toolpath_ir.get("stock_states").and_then(Value::as_object);
    let moves = toolpath_ir
        .get("moves")
        .and_then(Value::as_array)
        .map(|a| value_array_to_maps(a))
        .unwrap_or_default();

    for group in toolpath_ir
        .get("pass_groups")
        .and_then(Value::as_array)
        .map(|a| value_array_to_maps(a))
        .unwrap_or_default()
    {
        let before = states
            .and_then(|s| {
                s.get(
                    group
                        .get("stock_before_id")
                        .and_then(Value::as_str)
                        .unwrap_or(""),
                )
            })
            .and_then(Value::as_object);
        let Some(after) = states
            .and_then(|s| {
                s.get(
                    group
                        .get("stock_after_id")
                        .and_then(Value::as_str)
                        .unwrap_or(""),
                )
            })
            .and_then(Value::as_object)
        else {
            continue;
        };
        let gb = before
            .map(|b| gouge_against_finished_od(b, &mut finished_r_fn, 0.05))
            .unwrap_or_default();
        let ga = gouge_against_finished_od(after, &mut finished_r_fn, 0.05);
        if !ga.is_empty() && gb.is_empty() {
            let op_opt = group
                .get("op_id")
                .and_then(Value::as_str)
                .and_then(|id| op_by_id.get(id));
            let mut move_id: Option<usize> = None;
            let mut move_info: Option<JsonMap<String, Value>> = None;
            let tool_id = group.get("tool_id");
            let has_tool_id = val_is_truthy(tool_id);
            for (idx, m) in moves.iter().enumerate() {
                if has_tool_id && m.get("tool_id") != tool_id {
                    continue;
                }
                if m.get("phase").and_then(Value::as_str) != Some("cutting")
                    && !matches!(
                        m.get("move_type").and_then(Value::as_str),
                        Some("g71" | "g70")
                    )
                {
                    continue;
                }
                move_id = Some(idx);
                let mut mi = JsonMap::new();
                mi.insert("move_index".to_string(), Value::from(idx as i64));
                mi.insert(
                    "move_type".to_string(),
                    m.get("move_type").cloned().unwrap_or(Value::Null),
                );
                mi.insert(
                    "comment".to_string(),
                    m.get("comment").cloned().unwrap_or(Value::Null),
                );
                mi.insert(
                    "x_mm".to_string(),
                    m.get("x_mm").cloned().unwrap_or(Value::Null),
                );
                mi.insert(
                    "z_mm".to_string(),
                    m.get("z_mm").cloned().unwrap_or(Value::Null),
                );
                mi.insert(
                    "coordinate_frame".to_string(),
                    m.get("coordinate_frame").cloned().unwrap_or(Value::Null),
                );
                move_info = Some(mi);
                break;
            }
            let mut out = JsonMap::new();
            out.insert(
                "op_id".to_string(),
                group.get("op_id").cloned().unwrap_or(Value::Null),
            );
            let operation_val = op_opt
                .and_then(|o| o.get("operation"))
                .filter(|v| val_is_truthy(Some(v)))
                .cloned()
                .unwrap_or_else(|| group.get("role").cloned().unwrap_or(Value::Null));
            out.insert("operation".to_string(), operation_val);
            out.insert(
                "role".to_string(),
                group.get("role").cloned().unwrap_or(Value::Null),
            );
            out.insert(
                "tool_id".to_string(),
                tool_id.cloned().unwrap_or(Value::Null),
            );
            out.insert(
                "assembly_id".to_string(),
                group.get("assembly_id").cloned().unwrap_or(Value::Null),
            );
            out.insert(
                "stock_before_id".to_string(),
                group.get("stock_before_id").cloned().unwrap_or(Value::Null),
            );
            out.insert(
                "stock_after_id".to_string(),
                group.get("stock_after_id").cloned().unwrap_or(Value::Null),
            );
            out.insert(
                "move".to_string(),
                move_info.map(Value::Object).unwrap_or(Value::Null),
            );
            out.insert(
                "move_id".to_string(),
                move_id
                    .map(|i| Value::from(i as i64))
                    .unwrap_or(Value::Null),
            );
            out.insert(
                "gouges_introduced".to_string(),
                Value::Array(ga.into_iter().map(Value::Object).collect()),
            );
            return Some(out);
        }
    }
    None
}

// py: lathe_cam/verify.py::_excess_against_finished_od @ 7f84f4d831b3
pub fn _excess_against_finished_od(
    stock: &JsonMap<String, Value>,
    mut finished_r_fn: impl FnMut(f64) -> Option<f64>,
    tol_mm: f64,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let mut found: Vec<JsonMap<String, Value>> = Vec::new();
    for iv in stock
        .get("intervals")
        .and_then(Value::as_array)
        .map(|a| value_array_to_maps(a))
        .unwrap_or_default()
    {
        let z0 = val_f64(iv.get("z0_mm"))?;
        let z1 = val_f64(iv.get("z1_mm"))?;
        let span = (z1 - z0).abs();
        if span < 0.1 {
            continue;
        }
        let inset = if span > 1e-6 {
            0.2_f64.min(0.25 * span)
        } else {
            0.0
        };
        let mut samples = vec![0.5 * (z0 + z1)];
        if span > 0.5 {
            samples.push(z0 + inset);
            samples.push(z1 - inset);
        }
        for z in samples {
            let Some(finished_r) = finished_r_fn(z) else {
                continue;
            };
            let stock_r = val_f64(iv.get("od_radius_mm"))?;
            if stock_r > finished_r + tol_mm {
                let mut rec = JsonMap::new();
                rec.insert("z_mm".to_string(), Value::from(z));
                rec.insert("axial_location_mm".to_string(), Value::from(z));
                rec.insert("stock_od_radius_mm".to_string(), Value::from(stock_r));
                rec.insert("finished_radius_mm".to_string(), Value::from(finished_r));
                rec.insert(
                    "excess_mm".to_string(),
                    Value::from(py_round(stock_r - finished_r, 4)),
                );
                found.push(rec);
                break;
            }
        }
    }
    Ok(found)
}

// py: lathe_cam/verify.py::_summarize_check @ 7327043165cc
pub fn _summarize_check(
    issues: &[JsonMap<String, Value>],
    codes: &BTreeSet<String>,
    name: &str,
    relevant: bool,
) -> JsonMap<String, Value> {
    if !relevant {
        let mut out = JsonMap::new();
        out.insert("status".to_string(), Value::String("not_run".to_string()));
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert("name".to_string(), Value::String(name.to_string()));
        out.insert("issue_count".to_string(), Value::from(0));
        out.insert("measured_error_mm".to_string(), Value::Null);
        out.insert("budget_mm".to_string(), Value::Null);
        out.insert(
            "scope".to_string(),
            Value::String(format!("cutting_geometry:{name}")),
        );
        out.insert("issues".to_string(), Value::Array(Vec::new()));
        out.insert(
            "note".to_string(),
            Value::String("Check not applicable \u{2014} operation absent from IR.".to_string()),
        );
        return out;
    }

    let matched: Vec<&JsonMap<String, Value>> = issues
        .iter()
        .filter(|i| {
            let c =
                opt_str_nonempty(i.get("code")).or_else(|| opt_str_nonempty(i.get("reason_code")));
            c.is_some_and(|code| codes.contains(&code))
        })
        .collect();
    let has_errors = matched
        .iter()
        .any(|i| i.get("severity").and_then(Value::as_str) == Some("error"));
    let has_unresolved = matched.iter().any(|i| {
        let code_lower = i
            .get("code")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_lowercase();
        code_lower.contains("unresolved") || code_lower.contains("assumed")
    });
    let (status, ok) = if has_unresolved {
        ("unresolved", false)
    } else if has_errors {
        ("failed", false)
    } else if !matched.is_empty() {
        ("passed_with_warnings", true)
    } else {
        ("passed", true)
    };
    let mut measured = Value::Null;
    let mut budget = Value::Null;
    for i in &matched {
        if let Some(m) = i.get("measured_error_mm").filter(|v| !v.is_null()) {
            measured = m.clone();
            budget = i.get("budget_mm").cloned().unwrap_or(Value::Null);
            break;
        }
    }
    let summary_issues: Vec<Value> = matched
        .iter()
        .take(8)
        .map(|i| {
            let mut row = JsonMap::new();
            row.insert(
                "code".to_string(),
                i.get("code").cloned().unwrap_or(Value::Null),
            );
            row.insert(
                "severity".to_string(),
                i.get("severity").cloned().unwrap_or(Value::Null),
            );
            Value::Object(row)
        })
        .collect();

    let mut out = JsonMap::new();
    out.insert("status".to_string(), Value::String(status.to_string()));
    out.insert("ok".to_string(), Value::Bool(ok));
    out.insert("name".to_string(), Value::String(name.to_string()));
    out.insert("issue_count".to_string(), Value::from(matched.len() as i64));
    out.insert("measured_error_mm".to_string(), measured);
    out.insert("budget_mm".to_string(), budget);
    out.insert(
        "scope".to_string(),
        Value::String(format!("cutting_geometry:{name}")),
    );
    out.insert("issues".to_string(), Value::Array(summary_issues));
    out
}

// py: lathe_cam/verify.py::_verify_tool_conventions_and_finish_diameter @ c0e0f7ff3971
pub fn _verify_tool_conventions_and_finish_diameter(
    toolpath_ir: &mut JsonMap<String, Value>,
    process_plan: &JsonMap<String, Value>,
    profile_max_od_mm: Option<f64>,
) -> ScResult<JsonMap<String, Value>> {
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    let finish_indices: Vec<usize> = toolpath_ir
        .get("pass_groups")
        .and_then(Value::as_array)
        .map(|groups| {
            groups
                .iter()
                .enumerate()
                .filter_map(|(idx, g)| {
                    let role = g.as_object()?.get("role")?.as_str()?;
                    if matches!(role, "od_profile" | "od_finish") {
                        Some(idx)
                    } else {
                        None
                    }
                })
                .collect()
        })
        .unwrap_or_default();

    if finish_indices.is_empty() {
        let mut summary = JsonMap::new();
        summary.insert("status".to_string(), Value::String("not_run".to_string()));
        summary.insert("ok".to_string(), Value::Bool(false));
        summary.insert(
            "note".to_string(),
            Value::String("No OD finish group in IR.".to_string()),
        );
        summary.insert(
            "scope".to_string(),
            Value::String("tool_reference_conventions".to_string()),
        );
        let mut out = JsonMap::new();
        out.insert("issues".to_string(), Value::Array(Vec::new()));
        out.insert("summary".to_string(), Value::Object(summary));
        return Ok(out);
    }

    let plan_ops = process_plan
        .get("operations")
        .and_then(Value::as_array)
        .map(|a| value_array_to_maps(a))
        .unwrap_or_default();
    let moves = toolpath_ir
        .get("moves")
        .and_then(Value::as_array)
        .map(|a| value_array_to_maps(a))
        .unwrap_or_default();

    let mut measured_prog: Option<f64> = None;
    let mut measured_cut: Option<f64> = None;
    let mut nose_r: Option<f64> = None;

    for idx in finish_indices {
        let group = toolpath_ir
            .get("pass_groups")
            .and_then(Value::as_array)
            .and_then(|a| a.get(idx))
            .and_then(Value::as_object)
            .cloned()
            .unwrap_or_default();

        let mut assembly = JsonMap::new();
        for op in &plan_ops {
            if op.get("op_id") == group.get("op_id") {
                assembly = op
                    .get("assembly")
                    .and_then(Value::as_object)
                    .cloned()
                    .unwrap_or_default();
                break;
            }
        }
        if assembly.is_empty() {
            assembly.insert(
                "assembly_id".to_string(),
                group.get("assembly_id").cloned().unwrap_or(Value::Null),
            );
            assembly.insert(
                "role".to_string(),
                group.get("role").cloned().unwrap_or(Value::Null),
            );
        }
        let role_for_conv =
            opt_str_nonempty(group.get("role")).unwrap_or_else(|| "od_profile".to_string());
        let mut convention = assembly_tool_convention(Some(&assembly), &role_for_conv)?;
        if let Some(groups_arr) = toolpath_ir
            .get_mut("pass_groups")
            .and_then(Value::as_array_mut)
        {
            if let Some(g_obj) = groups_arr.get_mut(idx).and_then(Value::as_object_mut) {
                g_obj.insert(
                    "tool_convention".to_string(),
                    Value::Object(convention.clone()),
                );
            }
        }

        if convention.get("status").and_then(Value::as_str) != Some("ok") {
            let missing_fields: Vec<String> = convention
                .get("missing_fields")
                .and_then(Value::as_array)
                .map(|arr| {
                    arr.iter()
                        .filter_map(Value::as_str)
                        .map(String::from)
                        .collect()
                })
                .unwrap_or_default();
            let ev_str = match convention.get("missing_fields") {
                Some(Value::Array(arr)) => {
                    let parts: Vec<String> = arr
                        .iter()
                        .map(|v| match v {
                            Value::String(s) => format!("'{s}'"),
                            other => other.to_string(),
                        })
                        .collect();
                    format!("[{}]", parts.join(", "))
                }
                other => val_str(other),
            };
            let role_op = val_str(group.get("role"));
            issues.push(_issue(
                "tool_convention_unresolved",
                "error",
                &format!(
                    "Tool IR/cutting-boundary reference incomplete: {}",
                    missing_fields.join(", ")
                ),
                Some(&role_op),
                Some(&ev_str),
                Some("Declare nose radius / IR reference on the assembly before verifying finish diameter."),
                None,
            ));
            if convention.get("nose_radius_mm").is_none_or(Value::is_null)
                || convention.get("ir_reference").and_then(Value::as_str) != Some("nose_centre")
            {
                continue;
            }
            convention.insert("status".to_string(), Value::String("ok".to_string()));
        }

        let mut programmed: Option<f64> = None;
        let finish_cuts: Vec<&JsonMap<String, Value>> = moves
            .iter()
            .filter(|m| {
                m.get("move_type").and_then(Value::as_str) == Some("linear")
                    && m.get("op_id") == group.get("op_id")
                    && m.get("phase").and_then(Value::as_str) == Some("cutting")
            })
            .collect();
        if !finish_cuts.is_empty() {
            programmed = finish_cuts
                .iter()
                .map(|m| val_f64_or_zero(m.get("x_mm")))
                .reduce(f64::max);
            nose_r = Some(if val_is_truthy(finish_cuts[0].get("nose_radius_mm")) {
                val_f64_or_zero(finish_cuts[0].get("nose_radius_mm"))
            } else {
                val_f64_or_zero(convention.get("nose_radius_mm"))
            });
        }
        let Some(prog_val) = programmed else {
            issues.push(_issue(
                "tool_convention_unresolved",
                "error",
                "Cannot locate programmed finish diameter for cutting-boundary reconstruction.",
                Some("od_finish"),
                None,
                Some("Emit compensated_profile or tool_reference_target_dia_mm on finish passes."),
                None,
            ));
            continue;
        };

        let mapped = reconstruct_od_cutting_diameter_mm(prog_val, &convention);
        if mapped.get("status").and_then(Value::as_str) != Some("ok") {
            issues.push(_issue(
                "tool_convention_unresolved",
                "error",
                &format!(
                    "Cutting-boundary mapping unresolved: {}",
                    val_str(mapped.get("reason"))
                ),
                Some("od_finish"),
                None,
                Some("Complete tool reference declaration."),
                None,
            ));
            continue;
        }

        measured_prog = Some(prog_val);
        let cut_val = val_f64(mapped.get("cutting_boundary_diameter_mm"))?;
        measured_cut = Some(cut_val);
        let target = profile_max_od_mm.unwrap_or(0.0);
        let budget = 0.05_f64;
        let err = if target != 0.0 {
            (cut_val - target).abs()
        } else {
            0.0
        };
        if target != 0.0 && err > budget {
            let nose_r_str = nose_r
                .map(format_py_float)
                .unwrap_or_else(|| "None".to_string());
            let mut extra = JsonMap::new();
            extra.insert(
                "measured_error_mm".to_string(),
                Value::from(py_round(err, 4)),
            );
            extra.insert("budget_mm".to_string(), Value::from(budget));
            issues.push(_issue(
                "finish_cutting_diameter_mismatch",
                "error",
                &format!(
                    "Reconstructed cutting boundary \u{00d8}{cut_val:.3} mm vs target \u{00d8}{target:.3} mm \
                     (programmed IR \u{00d8}{prog_val:.3} mm, Rn={nose_r_str})."
                ),
                Some("od_finish"),
                Some(&format!(
                    "programmed={prog_val:.3}; cutting={cut_val:.3}; \
                     target={target:.3}; relation=cutting=programmed-2*Rn"
                )),
                Some("Correct compensation / IR reference mapping \u{2014} do not blind-edit programmed X."),
                Some(extra),
            ));
        }
    }

    let (status, ok) = if issues
        .iter()
        .any(|i| i.get("code").and_then(Value::as_str) == Some("tool_convention_unresolved"))
    {
        ("unresolved", false)
    } else if issues
        .iter()
        .any(|i| i.get("severity").and_then(Value::as_str) == Some("error"))
    {
        ("failed", false)
    } else {
        ("passed", true)
    };

    let measured_error = match (measured_cut, profile_max_od_mm) {
        (Some(mc), Some(target)) if target != 0.0 => Value::from(py_round((mc - target).abs(), 4)),
        _ => Value::Null,
    };

    let mut summary = JsonMap::new();
    summary.insert("status".to_string(), Value::String(status.to_string()));
    summary.insert("ok".to_string(), Value::Bool(ok));
    summary.insert(
        "programmed_diameter_mm".to_string(),
        measured_prog.map(Value::from).unwrap_or(Value::Null),
    );
    summary.insert(
        "cutting_boundary_diameter_mm".to_string(),
        measured_cut.map(Value::from).unwrap_or(Value::Null),
    );
    summary.insert(
        "nose_radius_mm".to_string(),
        nose_r.map(Value::from).unwrap_or(Value::Null),
    );
    summary.insert(
        "target_od_mm".to_string(),
        profile_max_od_mm.map(Value::from).unwrap_or(Value::Null),
    );
    summary.insert("measured_error_mm".to_string(), measured_error);
    summary.insert("budget_mm".to_string(), Value::from(0.05));
    summary.insert(
        "scope".to_string(),
        Value::String("cutting_geometry:tool_reference".to_string()),
    );
    summary.insert(
        "basis".to_string(),
        Value::String("declared_teaching_assumptions".to_string()),
    );
    summary.insert("machine_setup_confirmed".to_string(), Value::Bool(false));
    summary.insert(
        "note".to_string(),
        Value::String(
            "X programmed on nose-centre finish is typically target_od + 2*Rn \
             (e.g. 7.5 + 0.8 = 8.3). Verification reconstructs the cutting boundary."
                .to_string(),
        ),
    );

    let mut out = JsonMap::new();
    out.insert(
        "issues".to_string(),
        Value::Array(issues.into_iter().map(Value::Object).collect()),
    );
    out.insert("summary".to_string(), Value::Object(summary));
    Ok(out)
}

// py: lathe_cam/verify.py::_segment_enters_material @ 6a190cea4ff7
pub fn _segment_enters_material(
    start: (f64, f64),
    end: (f64, f64),
    stock: &JsonMap<String, Value>,
) -> ScResult<bool> {
    if let Some(rz_val) = stock.get("rz_regions").filter(|v| !v.is_null()) {
        let mut regions: Vec<Vec<Vec<(f64, f64)>>> = Vec::new();
        if let Some(reg_arr) = rz_val.as_array() {
            for loops_val in reg_arr {
                let mut loops_vec: Vec<Vec<(f64, f64)>> = Vec::new();
                if let Some(loops_arr) = loops_val.as_array() {
                    for lp_val in loops_arr {
                        let mut pts: Vec<(f64, f64)> = Vec::new();
                        if let Some(pts_arr) = lp_val.as_array() {
                            for p_val in pts_arr {
                                if let Some(pair) = p_val.as_array() {
                                    if pair.len() >= 2 {
                                        pts.push((val_f64(pair.first())?, val_f64(pair.get(1))?));
                                    }
                                }
                            }
                        }
                        loops_vec.push(pts);
                    }
                }
                regions.push(loops_vec);
            }
        }
        return Ok(point_segment_enters(start, end, &regions));
    }

    for iv in stock
        .get("intervals")
        .and_then(Value::as_array)
        .map(|a| value_array_to_maps(a))
        .unwrap_or_default()
    {
        let inner = match iv.get("id_radius_mm") {
            Some(v) => val_f64(Some(v))?,
            None => 0.0,
        };
        let outer = val_f64(iv.get("od_radius_mm"))?;
        if outer <= inner {
            continue;
        }
        let z0 = val_f64(iv.get("z0_mm"))?;
        let z1 = val_f64(iv.get("z1_mm"))?;
        for (rlo, rhi) in [(inner, outer), (-outer, -inner)] {
            let mut lo = 0.0_f64;
            let mut hi = 1.0_f64;
            for (a, b, lower, upper) in [
                (start.0 / 2.0, end.0 / 2.0, rlo, rhi),
                (start.1, end.1, z0, z1),
            ] {
                let delta = b - a;
                if delta.abs() < 1e-12 {
                    let on_axis = lower == 0.0 && a == 0.0 && inner == 0.0 && upper == outer;
                    if !((lower < a && a < upper) || on_axis) {
                        lo = 1.0;
                        hi = 0.0;
                        break;
                    }
                } else {
                    let t1 = (lower - a) / delta;
                    let t2 = (upper - a) / delta;
                    let (u, v) = if t1 <= t2 { (t1, t2) } else { (t2, t1) };
                    lo = lo.max(u);
                    hi = hi.min(v);
                }
            }
            if hi - lo > 1e-12 {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

// py: lathe_cam/verify.py::_verify_rapids_against_stock @ 5d388f99f42e
pub fn _verify_rapids_against_stock(
    toolpath_ir: &JsonMap<String, Value>,
) -> ScResult<JsonMap<String, Value>> {
    let states = toolpath_ir
        .get("stock_states")
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();
    let mut current: Option<JsonMap<String, Value>> =
        states.get("S0").and_then(Value::as_object).cloned();
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    let initial = toolpath_ir
        .get("initial_position")
        .and_then(Value::as_object)
        .filter(|m| !m.is_empty());
    let mut previous: Option<(f64, f64)> = match initial {
        Some(init) => Some((val_f64(init.get("x_mm"))?, val_f64(init.get("z_mm"))?)),
        None => None,
    };
    let mut count: usize = 0;
    let mut incomplete = current.is_none();

    for move_item in toolpath_ir
        .get("moves")
        .and_then(Value::as_array)
        .map(|a| value_array_to_maps(a))
        .unwrap_or_default()
    {
        let end = (
            match move_item.get("x_mm") {
                Some(v) => val_f64(Some(v))?,
                None => 0.0,
            },
            match move_item.get("z_mm") {
                Some(v) => val_f64(Some(v))?,
                None => 0.0,
            },
        );
        let before: Option<JsonMap<String, Value>> = move_item
            .get("stock_before_id")
            .and_then(Value::as_str)
            .and_then(|id| states.get(id))
            .and_then(Value::as_object)
            .cloned()
            .or_else(|| current.clone());
        if move_item.get("move_type").and_then(Value::as_str) == Some("rapid") {
            count += 1;
            match (&before, previous) {
                (None, _) | (_, None) => {
                    incomplete = true;
                }
                (Some(bef), Some(prev)) => {
                    if bef.get("verification_status").and_then(Value::as_str) == Some("unresolved")
                    {
                        incomplete = true;
                    } else if _segment_enters_material(prev, end, bef)? {
                        let sid = val_str(bef.get("stock_id"));
                        issues.push(_issue(
                            "rapid_through_remaining_stock",
                            "error",
                            "Rapid reference-point trajectory intersects remaining material.",
                            move_item.get("op_id").and_then(Value::as_str),
                            Some(&format!(
                                "({}, {}) -> ({}, {}); stock={sid}",
                                format_py_float(prev.0),
                                format_py_float(prev.1),
                                format_py_float(end.0),
                                format_py_float(end.1),
                            )),
                            None,
                            None,
                        ));
                    }
                }
            }
        }
        if let Some(after_obj) = move_item
            .get("stock_after_id")
            .and_then(Value::as_str)
            .and_then(|id| states.get(id))
            .and_then(Value::as_object)
            .cloned()
        {
            current = Some(after_obj);
        }
        if let Some(expanded) = move_item
            .get("expanded_moves")
            .filter(|v| val_is_truthy(Some(v)))
        {
            if let Some(prev) = previous {
                let mut nested_ir = JsonMap::new();
                nested_ir.insert("stock_states".to_string(), Value::Object(states.clone()));
                nested_ir.insert("moves".to_string(), expanded.clone());
                let mut init_pos = JsonMap::new();
                init_pos.insert("x_mm".to_string(), Value::from(prev.0));
                init_pos.insert("z_mm".to_string(), Value::from(prev.1));
                nested_ir.insert("initial_position".to_string(), Value::Object(init_pos));
                let nested = _verify_rapids_against_stock(&nested_ir)?;
                if let Some(n_issues) = nested.get("issues").and_then(Value::as_array) {
                    issues.extend(value_array_to_maps(n_issues));
                }
                if nested
                    .get("summary")
                    .and_then(Value::as_object)
                    .and_then(|s| s.get("status"))
                    .and_then(Value::as_str)
                    == Some("unresolved")
                {
                    incomplete = true;
                }
            }
        }
        let returned = move_item
            .get("cycle_return")
            .filter(|v| val_is_truthy(Some(v)))
            .and_then(Value::as_object);
        previous = if let Some(ret) = returned {
            Some((val_f64(ret.get("x_mm"))?, val_f64(ret.get("z_mm"))?))
        } else if matches!(
            move_item.get("move_type").and_then(Value::as_str),
            Some("g71" | "g70")
        ) {
            None
        } else {
            Some(end)
        };
    }

    if incomplete {
        issues.push(_issue(
            "rapid_stock_unresolved",
            "error",
            "Initial position or chronological stock is unresolved.",
            None,
            None,
            None,
            None,
        ));
    }
    let status = if count == 0 {
        "not_run"
    } else if issues
        .iter()
        .any(|i| i.get("code").and_then(Value::as_str) == Some("rapid_through_remaining_stock"))
    {
        "failed"
    } else if incomplete {
        "unresolved"
    } else {
        "passed"
    };

    let mut summary = JsonMap::new();
    summary.insert("status".to_string(), Value::String(status.to_string()));
    summary.insert("ok".to_string(), Value::Bool(status == "passed"));
    summary.insert(
        "scope".to_string(),
        Value::String("rapid_reference_point_segments".to_string()),
    );
    summary.insert(
        "insert_holder_clearance".to_string(),
        Value::String("unresolved".to_string()),
    );

    let mut out = JsonMap::new();
    out.insert(
        "issues".to_string(),
        Value::Array(issues.into_iter().map(Value::Object).collect()),
    );
    out.insert("summary".to_string(), Value::Object(summary));
    Ok(out)
}

// py: lathe_cam/verify.py::_verify_finished_part_vs_target @ f7dbb9d8bb71
pub fn _verify_finished_part_vs_target(
    toolpath_ir: &JsonMap<String, Value>,
    profile: Option<&TurningProfile>,
    process_plan: &JsonMap<String, Value>,
) -> ScResult<JsonMap<String, Value>> {
    let Some(prof) = profile.filter(|p| !p.od_polyline.is_empty()) else {
        let mut summary = JsonMap::new();
        summary.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        summary.insert("ok".to_string(), Value::Bool(false));
        summary.insert(
            "scope".to_string(),
            Value::String("finished_part_vs_target".to_string()),
        );
        let mut out = JsonMap::new();
        out.insert(
            "issues".to_string(),
            Value::Array(vec![Value::Object(_issue(
                "finished_part_compare_unresolved",
                "error",
                "Profile unavailable for finished-part comparison.",
                Some("finished_part_vs_target"),
                None,
                Some("Provide turning profile with OD polyline."),
                None,
            ))]),
        );
        out.insert("summary".to_string(), Value::Object(summary));
        return Ok(out);
    };

    let mut final_stock_id: Option<String> = None;
    for group in toolpath_ir
        .get("pass_groups")
        .and_then(Value::as_array)
        .map(|a| value_array_to_maps(a))
        .unwrap_or_default()
    {
        if let Some(sid) = opt_str_nonempty(group.get("stock_after_id")) {
            final_stock_id = Some(sid);
        }
    }
    let final_stock = toolpath_ir
        .get("stock_states")
        .and_then(Value::as_object)
        .and_then(|s| s.get(final_stock_id.as_deref().unwrap_or("")))
        .and_then(Value::as_object);
    let Some(fstock) = final_stock.filter(|m| !m.is_empty()) else {
        let mut summary = JsonMap::new();
        summary.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        summary.insert("ok".to_string(), Value::Bool(false));
        summary.insert(
            "scope".to_string(),
            Value::String("finished_part_vs_target".to_string()),
        );
        let mut out = JsonMap::new();
        out.insert(
            "issues".to_string(),
            Value::Array(vec![Value::Object(_issue(
                "finished_part_compare_unresolved",
                "error",
                "Final stock state missing after toolpath simulation.",
                Some("finished_part_vs_target"),
                None,
                Some("Ensure stock_states are recorded for each pass group."),
                None,
            ))]),
        );
        out.insert("summary".to_string(), Value::Object(summary));
        return Ok(out);
    };

    let setup = process_plan
        .get("setup")
        .filter(|v| val_is_truthy(Some(v)))
        .and_then(Value::as_object)
        .or_else(|| {
            process_plan
                .get("stock")
                .and_then(Value::as_object)
                .and_then(|s| s.get("setup"))
                .and_then(Value::as_object)
        })
        .cloned()
        .unwrap_or_default();
    let z_min = match setup.get("finished_rear_z_mm") {
        Some(v) => val_f64(Some(v))?,
        None => prof.z_min_mm,
    };
    let z_max = match setup.get("finished_front_z_mm") {
        Some(v) => val_f64(Some(v))?,
        None => prof.z_max_mm,
    };
    let component = isolate_finished_component(fstock, z_min, z_max)?;
    let target_poly: Vec<JsonMap<String, Value>> = prof
        .od_polyline
        .iter()
        .map(|p| {
            let mut m = JsonMap::new();
            m.insert("z_mm".to_string(), Value::from(p.z_mm));
            m.insert("radius_mm".to_string(), Value::from(p.radius_mm));
            m
        })
        .collect();
    let target_id_poly: Vec<JsonMap<String, Value>> = prof
        .id_polyline
        .iter()
        .map(|p| {
            let mut m = JsonMap::new();
            m.insert("z_mm".to_string(), Value::from(p.z_mm));
            m.insert("radius_mm".to_string(), Value::from(p.radius_mm));
            m
        })
        .collect();
    let compare = compare_finished_stock_to_target(
        &component,
        &target_poly,
        z_min,
        z_max,
        prof.max_od_mm,
        Some(prof.min_od_mm),
        Some(&target_id_poly),
    );

    if (prof.has_bore && prof.id_polyline.is_empty())
        || !val_is_truthy(
            toolpath_ir
                .get("stock_replay")
                .and_then(Value::as_object)
                .and_then(|r| r.get("ok")),
        )
    {
        let mut summary = JsonMap::new();
        summary.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        summary.insert("ok".to_string(), Value::Bool(false));
        summary.insert("diagnostic_comparison".to_string(), Value::Object(compare));
        summary.insert(
            "scope".to_string(),
            Value::String("finished_part_vs_target".to_string()),
        );
        let mut out = JsonMap::new();
        out.insert(
            "issues".to_string(),
            Value::Array(vec![Value::Object(_issue(
                "finished_part_compare_unresolved",
                "error",
                "Target ID or executed stock is unresolved; diagnostic comparison cannot certify the part.",
                None,
                None,
                None,
                None,
            ))]),
        );
        out.insert("summary".to_string(), Value::Object(summary));
        return Ok(out);
    }

    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    for raw in compare
        .get("issues")
        .and_then(Value::as_array)
        .map(|a| value_array_to_maps(a))
        .unwrap_or_default()
    {
        let code = opt_str_nonempty(raw.get("code"))
            .unwrap_or_else(|| "finished_part_compare_failed".to_string());
        let severity = opt_str_nonempty(raw.get("severity")).unwrap_or_else(|| "error".to_string());
        let explanation = opt_str_nonempty(raw.get("explanation"))
            .or_else(|| opt_str_nonempty(raw.get("message")))
            .unwrap_or_default();
        let mut extra = JsonMap::new();
        extra.insert(
            "measured_error_mm".to_string(),
            raw.get("measured_error_mm").cloned().unwrap_or(Value::Null),
        );
        extra.insert(
            "budget_mm".to_string(),
            raw.get("budget_mm").cloned().unwrap_or(Value::Null),
        );
        issues.push(_issue(
            &code,
            &severity,
            &explanation,
            Some("finished_part_vs_target"),
            None,
            Some("Correct operation stock removal so the finished component matches the target."),
            Some(extra),
        ));
    }

    let mut summary = JsonMap::new();
    summary.insert(
        "status".to_string(),
        compare.get("status").cloned().unwrap_or(Value::Null),
    );
    summary.insert(
        "ok".to_string(),
        Value::Bool(val_is_truthy(compare.get("ok"))),
    );
    summary.insert(
        "measured".to_string(),
        compare.get("measured").cloned().unwrap_or(Value::Null),
    );
    summary.insert(
        "chamfer_checks".to_string(),
        compare
            .get("chamfer_checks")
            .cloned()
            .unwrap_or(Value::Null),
    );
    summary.insert(
        "budgets".to_string(),
        compare.get("budgets").cloned().unwrap_or(Value::Null),
    );
    summary.insert(
        "scope".to_string(),
        compare.get("scope").cloned().unwrap_or(Value::Null),
    );
    summary.insert(
        "note".to_string(),
        compare.get("note").cloned().unwrap_or(Value::Null),
    );
    let iv_count = component
        .get("intervals")
        .and_then(Value::as_array)
        .map(|a| a.len() as i64)
        .unwrap_or(0);
    summary.insert(
        "finished_component_interval_count".to_string(),
        Value::from(iv_count),
    );

    let mut out = JsonMap::new();
    out.insert(
        "issues".to_string(),
        Value::Array(issues.into_iter().map(Value::Object).collect()),
    );
    out.insert("summary".to_string(), Value::Object(summary));
    Ok(out)
}
