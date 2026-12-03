//! User-facing result summary for lathe CAM runs.
//!
//! Separates tooling access limits from invalid candidate-path / verification failures.

use sc_py::{py_float_repr, IndexMap, IndexSet, JsonMap, Value};

pub const SHOULDER_CODE: &str = "sharp_internal_shoulder_unreachable";
pub const PATH_VERIFY_CODES: &[&str] = &[
    "finished_profile_gouge",
    "rapid_through_remaining_stock",
    "missing_material_vs_target",
    "excess_material_vs_target",
    "finished_profile_excess",
    "finished_step_comparison_failed",
    "stock_silhouette_failed",
];

pub const TOOLPATH_NO: &str = "No toolpath generated.";
pub const TOOLPATH_PARTIAL: &str = "Partial toolpath generated.";
pub const TOOLPATH_CANDIDATE_FAILED: &str =
    "Candidate toolpath generated\u{2014}verification failed.";
pub const TOOLPATH_VERIFIED: &str = "Verified teaching toolpath available.";
pub const SIM_DIAGNOSTIC: &str = "Diagnostic simulation\u{2014}unverified";
pub const SIM_VERIFIED: &str = "Verified teaching simulation (assumed tooling)";
pub const SIM_NONE: &str = "No simulation";

fn value_truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().is_some_and(|x| x != 0.0),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    }
}

fn py_fmt_val(v: Option<&Value>) -> String {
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
        Some(Value::Number(n)) => {
            if let Some(i) = n.as_i64() {
                i.to_string()
            } else if let Some(u) = n.as_u64() {
                u.to_string()
            } else if let Some(f) = n.as_f64() {
                py_float_repr(f)
            } else {
                n.to_string()
            }
        }
        Some(other) => other.to_string(),
    }
}

fn val_to_f64_or_zero(v: Option<&Value>) -> f64 {
    match v {
        Some(val) if value_truthy(val) => val
            .as_f64()
            .or_else(|| val.as_i64().map(|i| i as f64))
            .or_else(|| val.as_u64().map(|u| u as f64))
            .or_else(|| val.as_str().and_then(|s| s.trim().parse::<f64>().ok()))
            .unwrap_or(0.0),
        _ => 0.0,
    }
}

fn first_truthy_str<'a>(map: &'a JsonMap<String, Value>, k1: &str, k2: &str) -> Option<&'a str> {
    map.get(k1)
        .filter(|v| value_truthy(v))
        .and_then(Value::as_str)
        .or_else(|| {
            map.get(k2)
                .filter(|v| value_truthy(v))
                .and_then(Value::as_str)
        })
}

fn opt_str_or_empty(v: Option<&Value>) -> String {
    match v {
        Some(val) if value_truthy(val) => py_fmt_val(Some(val)),
        _ => String::new(),
    }
}

// py: lathe_cam/result_presentation.py::_issues @ 6ca5bf3f2b8b
pub fn _issues(payload: &JsonMap<String, Value>) -> Vec<JsonMap<String, Value>> {
    let empty_map = JsonMap::new();
    let empty_vec: Vec<Value> = Vec::new();
    let plan = payload
        .get("process_plan")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let ver = payload
        .get("verification")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let nc = payload
        .get("gcode")
        .and_then(Value::as_object)
        .and_then(|g| g.get("nc_verification"))
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let mut out: Vec<JsonMap<String, Value>> = Vec::new();
    let groups = [
        (
            "plan",
            plan.get("issues")
                .and_then(Value::as_array)
                .unwrap_or(&empty_vec),
        ),
        (
            "verification",
            ver.get("issues")
                .and_then(Value::as_array)
                .unwrap_or(&empty_vec),
        ),
        (
            "nc",
            nc.get("issues")
                .and_then(Value::as_array)
                .unwrap_or(&empty_vec),
        ),
    ];
    for (source, rows) in groups {
        for issue in rows {
            let Some(issue_map) = issue.as_object() else {
                continue;
            };
            let mut row = issue_map.clone();
            row.entry("source".to_string())
                .or_insert_with(|| Value::from(source));
            if !row.contains_key("code") {
                let code_val = row
                    .get("reason_code")
                    .filter(|v| value_truthy(v))
                    .cloned()
                    .unwrap_or_else(|| Value::from(""));
                row.insert("code".to_string(), code_val);
            }
            out.push(row);
        }
    }
    out
}

// py: lathe_cam/result_presentation.py::group_issues @ 8f917bb216a8
pub fn group_issues(issues: &[JsonMap<String, Value>]) -> Vec<JsonMap<String, Value>> {
    let mut buckets: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    let mut order: Vec<String> = Vec::new();
    for issue in issues {
        let code = issue
            .get("code")
            .filter(|v| value_truthy(v))
            .or_else(|| issue.get("reason_code").filter(|v| value_truthy(v)))
            .map(|v| py_fmt_val(Some(v)))
            .unwrap_or_else(|| "issue".to_string());
        let sev = opt_str_or_empty(issue.get("severity"));
        let key = format!("{code}|{sev}");
        let msg_val = issue
            .get("explanation")
            .filter(|v| value_truthy(v))
            .or_else(|| issue.get("message").filter(|v| value_truthy(v)))
            .cloned()
            .unwrap_or_else(|| Value::from(""));
        if !buckets.contains_key(&key) {
            let mut b = JsonMap::new();
            b.insert("code".to_string(), Value::from(code));
            b.insert("severity".to_string(), Value::from(sev));
            b.insert("count".to_string(), Value::from(0_i64));
            b.insert("message".to_string(), msg_val.clone());
            b.insert(
                "operation".to_string(),
                issue
                    .get("operation")
                    .filter(|v| value_truthy(v))
                    .cloned()
                    .unwrap_or_else(|| Value::from("")),
            );
            b.insert("locations".to_string(), Value::Array(Vec::new()));
            b.insert("samples".to_string(), Value::Array(Vec::new()));
            b.insert(
                "required_correction".to_string(),
                issue
                    .get("required_correction")
                    .filter(|v| value_truthy(v))
                    .cloned()
                    .unwrap_or_else(|| Value::from("")),
            );
            buckets.insert(key.clone(), b);
            order.push(key.clone());
        }
        let bucket = buckets.get_mut(&key).unwrap();
        let next_count = bucket.get("count").and_then(Value::as_i64).unwrap_or(0) + 1;
        bucket.insert("count".to_string(), Value::from(next_count));
        let mut loc: Option<String> = None;
        let msg_str = msg_val.as_str().unwrap_or("");
        if msg_str.contains("Z=") {
            loc = Some(msg_str.to_string());
        }
        if let Some(gouges) = issue.get("gouges").and_then(Value::as_array) {
            for gouge in gouges {
                if let Some(gmap) = gouge.as_object() {
                    if let Some(z_val) = gmap.get("z_mm").filter(|v| !v.is_null()) {
                        let z_f = z_val.as_f64().unwrap_or(0.0);
                        let depth_str = py_fmt_val(gmap.get("gouge_depth_mm"));
                        loc = Some(format!("Z={z_f:.3} mm (gouge_depth={depth_str})"));
                        break;
                    }
                }
            }
        }
        if let Some(loc_s) = loc {
            if !loc_s.is_empty() {
                let loc_val = Value::from(loc_s);
                if let Some(Value::Array(locs)) = bucket.get_mut("locations") {
                    if !locs.contains(&loc_val) {
                        locs.push(loc_val);
                    }
                }
            }
        }
        if let Some(Value::Array(samples)) = bucket.get_mut("samples") {
            if samples.len() < 3 {
                let mut sample = JsonMap::new();
                sample.insert("message".to_string(), msg_val);
                sample.insert(
                    "operation".to_string(),
                    issue.get("operation").cloned().unwrap_or(Value::Null),
                );
                sample.insert(
                    "evidence".to_string(),
                    issue.get("evidence").cloned().unwrap_or(Value::Null),
                );
                if let Some(fg) = issue
                    .get("first_gouge_operation")
                    .filter(|v| value_truthy(v))
                {
                    sample.insert("first_gouge_operation".to_string(), fg.clone());
                }
                samples.push(Value::Object(sample));
            }
        }
        let has_req = bucket
            .get("required_correction")
            .map(value_truthy)
            .unwrap_or(false);
        if !has_req {
            if let Some(req) = issue.get("required_correction").filter(|v| value_truthy(v)) {
                bucket.insert("required_correction".to_string(), req.clone());
            }
        }
    }
    order
        .into_iter()
        .filter_map(|k| buckets.shift_remove(&k))
        .collect()
}

// py: lathe_cam/result_presentation.py::_feature_toolability @ 988e7ff6311b
pub fn _feature_toolability(payload: &JsonMap<String, Value>) -> Vec<JsonMap<String, Value>> {
    let empty_vec: Vec<Value> = Vec::new();
    let empty_map = JsonMap::new();
    let features = payload
        .get("features")
        .and_then(Value::as_array)
        .unwrap_or(&empty_vec);
    let ops = payload
        .get("process_plan")
        .and_then(Value::as_object)
        .and_then(|p| p.get("operations"))
        .and_then(Value::as_array)
        .unwrap_or(&empty_vec);
    let mut assemblies: IndexMap<String, &JsonMap<String, Value>> = IndexMap::new();
    let mut groove_by_feature: IndexMap<String, &JsonMap<String, Value>> = IndexMap::new();
    for op_val in ops {
        let Some(op) = op_val.as_object() else {
            continue;
        };
        if let Some(asm) = op
            .get("assembly")
            .and_then(Value::as_object)
            .filter(|m| !m.is_empty())
        {
            if let Some(role) = asm.get("role").and_then(Value::as_str) {
                assemblies.insert(role.to_string(), asm);
            }
            if asm.get("role").and_then(Value::as_str) == Some("groove_external") {
                if let Some(fids) = op.get("feature_ids").and_then(Value::as_array) {
                    for fid in fids {
                        groove_by_feature.insert(py_fmt_val(Some(fid)), asm);
                    }
                }
            }
        }
    }
    let finish = assemblies
        .get("od_profile")
        .or_else(|| assemblies.get("od_finish"))
        .copied()
        .unwrap_or(&empty_map);
    let rough = assemblies.get("od_rough").copied().unwrap_or(&empty_map);
    let groove = assemblies
        .get("groove_external")
        .copied()
        .unwrap_or(&empty_map);
    let nose = py_fmt_val(finish.get("nose_radius_mm"));
    let insert = finish
        .get("insert_code")
        .filter(|v| value_truthy(v))
        .map(|v| py_fmt_val(Some(v)))
        .unwrap_or_else(|| "selected OD finish insert".to_string());
    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    for feature_val in features {
        let Some(feature) = feature_val.as_object() else {
            continue;
        };
        let kind_val = feature.get("kind").cloned().unwrap_or(Value::Null);
        let kind_str = kind_val.as_str();
        let fid_val = feature.get("feature_id").cloned().unwrap_or(Value::Null);
        let fid = opt_str_or_empty(feature.get("feature_id"));
        let mut row = JsonMap::new();
        row.insert("feature_id".to_string(), fid_val);
        row.insert("kind".to_string(), kind_val.clone());
        if kind_str == Some("face") {
            row.insert("producible".to_string(), Value::from(true));
            row.insert(
                "summary".to_string(),
                Value::from(
                    "Facing with catalogue face/OD insert is within current teaching scope.",
                ),
            );
        } else if matches!(kind_str, Some("od_cylinder" | "od_taper" | "chamfer")) {
            let rough_insert = rough
                .get("insert_code")
                .filter(|v| value_truthy(v))
                .map(|v| py_fmt_val(Some(v)))
                .unwrap_or_else(|| "catalogue rough insert".to_string());
            row.insert("producible".to_string(), Value::from(true));
            row.insert(
                "summary".to_string(),
                Value::from(format!(
                    "OD turning with {rough_insert} / {insert} can form this monotone OD segment when verification passes."
                )),
            );
        } else if kind_str == Some("groove") {
            let blade = groove_by_feature
                .get(&fid)
                .copied()
                .filter(|b| !b.is_empty())
                .or_else(|| {
                    if !groove.is_empty() {
                        Some(groove)
                    } else {
                        None
                    }
                });
            if let Some(blade) = blade {
                row.insert("producible".to_string(), Value::from(true));
                row.insert(
                    "summary".to_string(),
                    Value::from(format!(
                        "Rectangular external groove mapped to {} ({}); blade width/depth limits still apply.",
                        py_fmt_val(blade.get("insert_code")),
                        py_fmt_val(blade.get("assembly_id")),
                    )),
                );
            } else {
                row.insert("producible".to_string(), Value::from(false));
                row.insert(
                    "summary".to_string(),
                    Value::from("No compatible groove blade selected from the catalogue."),
                );
            }
        } else if kind_str == Some("undercut") {
            let width = py_fmt_val(feature.get("width_mm"));
            let dia = py_fmt_val(feature.get("diameter_mm"));
            let blade = groove_by_feature
                .get(&fid)
                .copied()
                .filter(|b| !b.is_empty())
                .or_else(|| {
                    if !groove.is_empty() {
                        Some(groove)
                    } else {
                        None
                    }
                });
            if let Some(blade) = blade {
                let tip_w = py_fmt_val(blade.get("groove_width_mm"));
                let tip_r_val = blade.get("tip_radius_mm").filter(|v| !v.is_null());
                let tip_r_note = match tip_r_val {
                    Some(v) => format!("Tip corner radius declared as {} mm.", py_fmt_val(Some(v))),
                    None => "Tip corner radius unspecified \u{2014} teaching uses rectangular-blade assumption; not a certified sharp corner.".to_string(),
                };
                row.insert("producible".to_string(), Value::from(true));
                row.insert(
                    "summary".to_string(),
                    Value::from(format!(
                        "Recess \u{00d8}{dia} \u{00d7} width {width} mm planned as repeated radial plunges with {} tip\u{2248}{tip_w} mm (axial stationing). Bulk floor/walls are separated from exact corner certification.",
                        py_fmt_val(blade.get("insert_code")),
                    )),
                );
                row.insert(
                    "catalogue_notes".to_string(),
                    Value::Array(vec![
                        Value::from(format!(
                            "Multi-plunge blade strategy; tip width {tip_w} mm need not equal recess width."
                        )),
                        Value::from(tip_r_note),
                        Value::from(format!(
                            "OD envelope finish uses {insert} Rn={nose} mm with lips raised over the recess."
                        )),
                    ]),
                );
            } else {
                row.insert("producible".to_string(), Value::from(false));
                row.insert(
                    "summary".to_string(),
                    Value::from(format!(
                        "Recess \u{00d8}{dia} \u{00d7} width {width} mm has no catalogue blade that both fits and reaches the required depth. OD G71 through the recess is not used as a substitute teaching strategy."
                    )),
                );
                row.insert(
                    "catalogue_notes".to_string(),
                    Value::Array(vec![
                        Value::from(
                            "Incompatible available tooling for multi-plunge recess removal.",
                        ),
                        Value::from(format!(
                            "{insert} Rn={nose} mm alone cannot certify this recess."
                        )),
                    ]),
                );
            }
        } else if value_truthy(&kind_val) && py_fmt_val(Some(&kind_val)).contains("thread") {
            row.insert("producible".to_string(), Value::from(false));
            row.insert(
                "summary".to_string(),
                Value::from("Threads are unsupported in the current teaching pipeline."),
            );
        } else {
            let status_str = feature.get("status").and_then(Value::as_str);
            let producible = matches!(
                status_str,
                Some("planned" | "recognized" | "supported" | "verified")
            );
            row.insert("producible".to_string(), Value::from(producible));
            row.insert(
                "summary".to_string(),
                Value::from(format!(
                    "Feature status: {}.",
                    py_fmt_val(feature.get("status"))
                )),
            );
        }
        rows.push(row);
    }
    rows
}

// py: lathe_cam/result_presentation.py::_failure_classes @ bde04e6c7794
pub fn _failure_classes(
    issues: &[JsonMap<String, Value>],
    results: &JsonMap<String, Value>,
) -> JsonMap<String, Value> {
    let codes: IndexSet<String> = issues
        .iter()
        .map(|i| opt_str_or_empty(i.get("code")))
        .collect();
    let empty_map = JsonMap::new();
    let target = results
        .get("finished_part_vs_target")
        .and_then(Value::as_object)
        .and_then(|t| t.get("measured"))
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let missing = val_to_f64_or_zero(target.get("missing_radial_max_mm"));
    let excess = val_to_f64_or_zero(target.get("excess_radial_max_mm"));
    let gouge_issue = issues
        .iter()
        .find(|i| i.get("code").and_then(Value::as_str) == Some("finished_profile_gouge"));
    let mut gouge_depth: Option<f64> = None;
    if let Some(gi) = gouge_issue {
        if let Some(gouges) = gi.get("gouges").and_then(Value::as_array) {
            if !gouges.is_empty() {
                gouge_depth = gouges
                    .iter()
                    .map(|g| {
                        val_to_f64_or_zero(g.as_object().and_then(|m| m.get("gouge_depth_mm")))
                    })
                    .reduce(f64::max);
            }
        }
    }
    let shoulder = codes.contains(SHOULDER_CODE);
    let path_invalid = codes.contains("finished_profile_gouge")
        || codes.contains("rapid_through_remaining_stock")
        || missing > 1.0;
    let _nose_residual = shoulder
        && excess > 0.0
        && excess < 1.0
        && (gouge_depth.is_none() || gouge_depth.is_some_and(|d| d < 1.0) || missing > 1.0);
    let verify_keys = [
        "finished_part_vs_target",
        "finished_part_vs_step",
        "rapid_vs_stock",
        "od_finishing",
        "stock_silhouette",
        "teaching_geometric_verification",
    ];
    let verification_failed = PATH_VERIFY_CODES.iter().any(|&c| codes.contains(c))
        || verify_keys.iter().any(|&k| {
            results
                .get(k)
                .and_then(Value::as_object)
                .and_then(|m| m.get("ok"))
                == Some(&Value::Bool(false))
        });
    let notes = _failure_notes(shoulder, path_invalid, missing, excess, gouge_depth, &codes);
    let mut out = JsonMap::new();
    out.insert(
        "exact_shoulder_unsupported".to_string(),
        Value::from(shoulder),
    );
    out.insert(
        "invalid_candidate_path".to_string(),
        Value::from(path_invalid),
    );
    out.insert(
        "nose_radius_corner_residual_mm".to_string(),
        if shoulder && excess > 0.0 {
            Value::from(excess)
        } else {
            Value::Null
        },
    );
    out.insert(
        "overcut_or_missing_radial_mm".to_string(),
        if missing > 0.0 {
            Value::from(missing)
        } else {
            Value::Null
        },
    );
    out.insert(
        "gouge_depth_mm".to_string(),
        gouge_depth.map(Value::from).unwrap_or(Value::Null),
    );
    out.insert(
        "rapid_through_stock".to_string(),
        Value::from(codes.contains("rapid_through_remaining_stock")),
    );
    out.insert(
        "verification_failed".to_string(),
        Value::from(verification_failed),
    );
    out.insert(
        "notes".to_string(),
        Value::Array(notes.into_iter().map(Value::from).collect()),
    );
    out
}

// py: lathe_cam/result_presentation.py::_failure_notes @ d947202de293
pub fn _failure_notes(
    shoulder: bool,
    path_invalid: bool,
    missing: f64,
    excess: f64,
    gouge_depth: Option<f64>,
    codes: &IndexSet<String>,
) -> Vec<String> {
    let mut notes: Vec<String> = Vec::new();
    if shoulder {
        notes.push(
            "Exact zero-radius concave shoulders are unreachable with the selected finite-radius OD finish insert; residual near the nose radius is expected at those corners.".to_string(),
        );
    }
    if path_invalid || missing > 1.0 || gouge_depth.is_some_and(|d| d > 1.0) {
        notes.push(
            "Large radial overcut / gouge and rapid-through-stock findings come from an invalid candidate path (or its stock replay), not from attributing the full recess depth to nose radius alone.".to_string(),
        );
    }
    if excess > 0.0 && shoulder {
        notes.push(format!(
            "Corner residual / excess radial material is about {excess:.3} mm (consistent with finish nose radius), separate from multi-millimetre overcut."
        ));
    }
    if codes.contains("rapid_through_remaining_stock") {
        notes.push(
            "Rapid moves intersect remaining stock \u{2014} approach/retract path generation failure."
                .to_string(),
        );
    }
    if codes.contains("recess_corner_tip_geometry_unresolved") {
        notes.push(
            "Recess corners rely on an unmeasured rectangular-blade teaching assumption."
                .to_string(),
        );
    }
    notes
}

// py: lathe_cam/result_presentation.py::_outcome_label @ 6087d1f31420
pub fn _outcome_label(
    moves: &[Value],
    teaching_ok: bool,
    verification_failed: bool,
    ops: &[JsonMap<String, Value>],
) -> &'static str {
    if teaching_ok {
        return TOOLPATH_VERIFIED;
    }
    if moves.is_empty() {
        return TOOLPATH_NO;
    }
    let has_blocked = ops.iter().any(|op| {
        matches!(
            op.get("status").and_then(Value::as_str),
            Some("no_compatible_tool" | "blocked_precondition")
        )
    });
    let has_planned_cutting = ops.iter().any(|op| {
        let has_asm = op.get("assembly").map(value_truthy).unwrap_or(false);
        let status_ok = op.get("status").and_then(Value::as_str) == Some("planned");
        let role = op
            .get("assembly")
            .and_then(Value::as_object)
            .and_then(|a| a.get("role"))
            .and_then(Value::as_str);
        has_asm && status_ok && !matches!(role, None | Some("thread_external" | "thread_internal"))
    });
    if has_blocked && has_planned_cutting {
        return TOOLPATH_PARTIAL;
    }
    if verification_failed || !moves.is_empty() {
        return TOOLPATH_CANDIDATE_FAILED;
    }
    TOOLPATH_NO
}

// py: lathe_cam/result_presentation.py::_primary_reason @ 922831147795
pub fn _primary_reason(
    feasibility: Option<&str>,
    output_class: Option<&str>,
    teaching_ok: bool,
    failure_classes: &JsonMap<String, Value>,
    setup_blockers: &[JsonMap<String, Value>],
    issues: &[JsonMap<String, Value>],
    toolpath_outcome: &str,
) -> JsonMap<String, Value> {
    let make = |headline: &str, detail: &str, code: &str, outcome: &str| {
        let mut m = JsonMap::new();
        m.insert("headline".to_string(), Value::from(headline));
        m.insert("detail".to_string(), Value::from(detail));
        m.insert("code".to_string(), Value::from(code));
        m.insert("outcome".to_string(), Value::from(outcome));
        m
    };
    if let Some(blocker) = setup_blockers.first() {
        let detail = first_truthy_str(blocker, "message", "explanation")
            .unwrap_or("Stock/setup inputs block NC.");
        let code = blocker
            .get("code")
            .filter(|v| value_truthy(v))
            .and_then(Value::as_str)
            .unwrap_or("setup_blocked");
        return make("Setup blocked machining", detail, code, toolpath_outcome);
    }
    if teaching_ok && output_class == Some("teaching_nc_preview") {
        return make(
            TOOLPATH_VERIFIED,
            "Geometry, tooling, replay, STEP comparison, and NC\u{2194}IR checks passed under teaching assumptions.",
            "teaching_nc_preview",
            TOOLPATH_VERIFIED,
        );
    }
    if failure_classes
        .get("exact_shoulder_unsupported")
        .map(value_truthy)
        .unwrap_or(false)
    {
        let detail = issues
            .iter()
            .find(|i| i.get("code").and_then(Value::as_str) == Some(SHOULDER_CODE))
            .and_then(|i| first_truthy_str(i, "message", "explanation"))
            .unwrap_or(
                "Zero-radius concave OD shoulder cannot be formed by the selected finish insert nose radius.",
            );
        return make(
            "Exact shoulder unsupported with selected tooling",
            detail,
            SHOULDER_CODE,
            toolpath_outcome,
        );
    }
    if failure_classes
        .get("verification_failed")
        .map(value_truthy)
        .unwrap_or(false)
        || failure_classes
            .get("invalid_candidate_path")
            .map(value_truthy)
            .unwrap_or(false)
    {
        let notes_joined = failure_classes
            .get("notes")
            .and_then(Value::as_array)
            .map(|arr| {
                arr.iter()
                    .filter_map(Value::as_str)
                    .collect::<Vec<_>>()
                    .join("; ")
            })
            .unwrap_or_default();
        let detail = if notes_joined.is_empty() {
            "Independent path/stock/STEP checks rejected the candidate toolpath.".to_string()
        } else {
            notes_joined
        };
        return make(
            TOOLPATH_CANDIDATE_FAILED,
            &detail,
            "plan_failed_verification",
            TOOLPATH_CANDIDATE_FAILED,
        );
    }
    if let Some(no_tool) = issues.iter().find(|i| {
        matches!(
            i.get("code").and_then(Value::as_str),
            Some(
                "no_compatible_tool"
                    | "undercut_no_compatible_blade"
                    | "undercut_no_verified_strategy"
            )
        )
    }) {
        let detail = first_truthy_str(no_tool, "message", "explanation")
            .unwrap_or("No compatible catalogue tool.");
        let code = no_tool
            .get("code")
            .filter(|v| value_truthy(v))
            .and_then(Value::as_str)
            .unwrap_or("incompatible_tooling");
        return make(
            "Incompatible available tooling",
            detail,
            code,
            toolpath_outcome,
        );
    }
    if matches!(feasibility, Some("unsupported" | "unresolved")) {
        let feas = feasibility.unwrap();
        let headline = if feas == "unsupported" {
            "Unsupported strategy"
        } else {
            "Missing information"
        };
        let detail = issues
            .iter()
            .find(|i| i.get("severity").and_then(Value::as_str) == Some("error"))
            .and_then(|i| first_truthy_str(i, "message", "explanation"))
            .map(ToString::to_string)
            .unwrap_or_else(|| format!("Feasibility status is {feas}."));
        return make(headline, &detail, feas, toolpath_outcome);
    }
    if feasibility == Some("not_doable") {
        let err = issues
            .iter()
            .find(|i| i.get("severity").and_then(Value::as_str) == Some("error"));
        let headline =
            if err.and_then(|e| e.get("code")).and_then(Value::as_str) == Some(SHOULDER_CODE) {
                "Exact shoulder unsupported with selected tooling"
            } else {
                TOOLPATH_CANDIDATE_FAILED
            };
        let detail = err
            .and_then(|e| first_truthy_str(e, "message", "explanation"))
            .unwrap_or("Planning reported errors.");
        let code = err
            .and_then(|e| e.get("code"))
            .filter(|v| value_truthy(v))
            .and_then(Value::as_str)
            .unwrap_or("planning_error");
        return make(headline, detail, code, toolpath_outcome);
    }
    let headline = if toolpath_outcome != TOOLPATH_NO {
        toolpath_outcome
    } else {
        "Conditional / incomplete teaching result"
    };
    let feas_str = feasibility.unwrap_or("None");
    let out_str = output_class.unwrap_or("None");
    let detail = format!("Feasibility={feas_str}; output_class={out_str}.");
    let code = feasibility
        .filter(|s| !s.is_empty())
        .or_else(|| output_class.filter(|s| !s.is_empty()))
        .unwrap_or("conditional");
    make(headline, &detail, code, toolpath_outcome)
}

// py: lathe_cam/result_presentation.py::_next_steps @ 49c2f74a2ec9
pub fn _next_steps(
    primary: &JsonMap<String, Value>,
    failure_classes: &JsonMap<String, Value>,
    feature_rows: &[JsonMap<String, Value>],
    physical_ready: bool,
    issues: &[JsonMap<String, Value>],
) -> Vec<String> {
    let mut steps: Vec<String> = Vec::new();
    let codes: IndexSet<String> = issues
        .iter()
        .map(|i| opt_str_or_empty(i.get("code")))
        .collect();
    if primary.get("code").and_then(Value::as_str) == Some(SHOULDER_CODE)
        || failure_classes
            .get("exact_shoulder_unsupported")
            .map(value_truthy)
            .unwrap_or(false)
    {
        steps.push(
            "Provide an approved finite shoulder radius, or a documented sharp-corner tool/strategy before expecting exact concave corners.".to_string(),
        );
    }
    if codes.contains("recess_corner_tip_geometry_unresolved") {
        steps.push(
            "Declare measured groove tip corner radius (or approve the rectangular-blade teaching assumption) before certifying exact recess corners.".to_string(),
        );
    }
    if failure_classes
        .get("invalid_candidate_path")
        .map(value_truthy)
        .unwrap_or(false)
        || failure_classes
            .get("rapid_through_stock")
            .map(value_truthy)
            .unwrap_or(false)
    {
        steps.push(
            "Treat the retained moves as an unverified diagnostic simulation \u{2014} not a successful machining sequence.".to_string(),
        );
    }
    if feature_rows.iter().any(|r| {
        r.get("kind").and_then(Value::as_str) == Some("undercut")
            && !r.get("producible").map(value_truthy).unwrap_or(false)
    }) {
        steps.push(
            "Select a groove blade that fits the recess width and reaches its radial depth, or change the drawing/tooling; tip width alone need not equal recess width.".to_string(),
        );
    }
    if !physical_ready {
        steps.push(
            "Machine-ready export stays unavailable until measured tooling, offsets, and controller confirmation exist.".to_string(),
        );
    }
    if steps.is_empty() {
        steps.push(
            "Review the compact operation list and download teaching NC only for verified teaching cases.".to_string(),
        );
    }
    steps
}

// py: lathe_cam/result_presentation.py::build_result_presentation @ b41c375f4594
pub fn build_result_presentation(payload: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    let empty_map = JsonMap::new();
    let issues = _issues(payload);
    let verification = payload
        .get("verification")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let results = verification
        .get("results")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let assessment = payload
        .get("capability_assessment")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let setup_blockers: Vec<JsonMap<String, Value>> = payload
        .get("setup_blockers")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let moves: Vec<Value> = payload
        .get("toolpath_ir")
        .and_then(Value::as_object)
        .and_then(|t| t.get("moves"))
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    let ops: Vec<JsonMap<String, Value>> = payload
        .get("process_plan")
        .and_then(Value::as_object)
        .and_then(|p| p.get("operations"))
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let output_class = payload.get("output_class").and_then(Value::as_str);
    let feasibility = payload.get("feasibility").and_then(Value::as_str);
    let teaching_ok = assessment
        .get("teaching_nc_eligible")
        .map(value_truthy)
        .unwrap_or(false)
        && payload
            .get("gcode")
            .and_then(Value::as_object)
            .and_then(|g| g.get("gcode"))
            .map(value_truthy)
            .unwrap_or(false);
    let failure_classes = _failure_classes(&issues, results);
    let feature_rows = _feature_toolability(payload);
    let verification_failed = failure_classes
        .get("verification_failed")
        .map(value_truthy)
        .unwrap_or(false)
        || verification.get("ok") == Some(&Value::Bool(false));
    let toolpath_outcome = _outcome_label(&moves, teaching_ok, verification_failed, &ops);
    let primary = _primary_reason(
        feasibility,
        output_class,
        teaching_ok,
        &failure_classes,
        &setup_blockers,
        &issues,
        toolpath_outcome,
    );
    let diagnostic_preview = !moves.is_empty()
        && !teaching_ok
        && (matches!(
            primary.get("code").and_then(Value::as_str),
            Some(SHOULDER_CODE | "plan_failed_verification")
        ) || failure_classes
            .get("exact_shoulder_unsupported")
            .map(value_truthy)
            .unwrap_or(false)
            || failure_classes
                .get("invalid_candidate_path")
                .map(value_truthy)
                .unwrap_or(false)
            || verification_failed
            || matches!(
                feasibility,
                Some("not_doable" | "unsupported" | "unresolved")
            )
            || matches!(output_class, Some("plan_preview" | "blocked")));

    let sim_label = if diagnostic_preview {
        SIM_DIAGNOSTIC
    } else if !moves.is_empty() && teaching_ok {
        SIM_VERIFIED
    } else if moves.is_empty() {
        SIM_NONE
    } else {
        SIM_DIAGNOSTIC
    };
    let verification_status = if teaching_ok {
        "passed under teaching assumptions".to_string()
    } else if results
        .get("nc_reconstruction")
        .and_then(Value::as_object)
        .and_then(|m| m.get("status"))
        .and_then(Value::as_str)
        == Some("failed")
    {
        "failed".to_string()
    } else {
        results
            .get("teaching_geometric_verification")
            .and_then(Value::as_object)
            .and_then(|m| m.get("status"))
            .filter(|v| value_truthy(v))
            .map(|v| py_fmt_val(Some(v)))
            .unwrap_or_else(|| "unresolved".to_string())
    };
    let machine_verification_status = verification
        .get("status")
        .filter(|v| value_truthy(v))
        .map(|v| py_fmt_val(Some(v)))
        .unwrap_or_else(|| "unknown".to_string());

    let mut simulation_status = JsonMap::new();
    simulation_status.insert("available".to_string(), Value::from(!moves.is_empty()));
    simulation_status.insert(
        "diagnostic_preview".to_string(),
        Value::from(diagnostic_preview),
    );
    simulation_status.insert("label".to_string(), Value::from(sim_label));
    simulation_status.insert("verification_ok".to_string(), Value::from(teaching_ok));
    simulation_status.insert(
        "verification_status".to_string(),
        Value::from(verification_status),
    );
    simulation_status.insert(
        "machine_verification_status".to_string(),
        Value::from(machine_verification_status),
    );
    simulation_status.insert("profile_only".to_string(), Value::from(false));

    let physical_ready = payload
        .get("physical_machine_ready")
        .map(value_truthy)
        .unwrap_or(false);
    let mut machine_readiness = JsonMap::new();
    machine_readiness.insert("parts_catcher".to_string(), Value::from("not fitted"));
    machine_readiness.insert(
        "part_collection_method".to_string(),
        Value::from("unconfirmed"),
    );
    machine_readiness.insert(
        "physical_machine_ready".to_string(),
        Value::from(physical_ready),
    );
    machine_readiness.insert(
        "machine_ready_eligible".to_string(),
        Value::from(
            assessment
                .get("machine_ready_eligible")
                .map(value_truthy)
                .unwrap_or(false),
        ),
    );
    machine_readiness.insert(
        "teaching_nc_eligible".to_string(),
        Value::from(
            assessment
                .get("teaching_nc_eligible")
                .map(value_truthy)
                .unwrap_or(false),
        ),
    );
    machine_readiness.insert(
        "note".to_string(),
        Value::from("Machine readiness is separate from teaching-toolpath verification."),
    );

    let grouped = group_issues(&issues);
    let next_steps = _next_steps(
        &primary,
        &failure_classes,
        &feature_rows,
        physical_ready,
        &issues,
    );
    let compact_operations: Vec<Value> = ops
        .iter()
        .map(|op| {
            let asm = op
                .get("assembly")
                .and_then(Value::as_object)
                .unwrap_or(&empty_map);
            let raw_reason = asm
                .get("selection_reason")
                .filter(|v| value_truthy(v))
                .or_else(|| op.get("notes").filter(|v| value_truthy(v)))
                .map(|v| py_fmt_val(Some(v)))
                .unwrap_or_default();
            let reason: String = raw_reason.chars().take(180).collect();
            let mut item = JsonMap::new();
            item.insert(
                "operation".to_string(),
                op.get("operation").cloned().unwrap_or(Value::Null),
            );
            item.insert(
                "status".to_string(),
                op.get("status").cloned().unwrap_or(Value::Null),
            );
            item.insert(
                "role".to_string(),
                asm.get("role").cloned().unwrap_or(Value::Null),
            );
            item.insert(
                "insert".to_string(),
                asm.get("insert_code").cloned().unwrap_or(Value::Null),
            );
            item.insert(
                "holder".to_string(),
                asm.get("holder_sku").cloned().unwrap_or(Value::Null),
            );
            item.insert("reason".to_string(), Value::from(reason));
            Value::Object(item)
        })
        .collect();

    let mut out = JsonMap::new();
    out.insert(
        "schema_version".to_string(),
        Value::from("lathe-result-presentation/v1"),
    );
    out.insert("primary".to_string(), Value::Object(primary));
    out.insert(
        "toolpath_outcome".to_string(),
        Value::from(toolpath_outcome),
    );
    out.insert(
        "diagnostic_preview".to_string(),
        Value::from(diagnostic_preview),
    );
    out.insert("simulation".to_string(), Value::Object(simulation_status));
    out.insert(
        "failure_classes".to_string(),
        Value::Object(failure_classes),
    );
    out.insert(
        "feature_toolability".to_string(),
        Value::Array(feature_rows.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "grouped_issues".to_string(),
        Value::Array(grouped.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "next_steps".to_string(),
        Value::Array(next_steps.into_iter().map(Value::from).collect()),
    );
    out.insert(
        "machine_readiness".to_string(),
        Value::Object(machine_readiness),
    );
    out.insert(
        "compact_operations".to_string(),
        Value::Array(compact_operations),
    );
    out
}
