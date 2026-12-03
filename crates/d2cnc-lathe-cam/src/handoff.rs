//! Manufacturing intent selects an evaluation, never a geometry certificate.

use d2cnc_classifier::models::StepGeometry;
use d2cnc_classifier::spin_test::_axis_candidates;
use sc_py::{py_json_dumps, py_sha256_hex, py_sum_f64, JsonMap, ScError, ScResult, Value};

use crate::models::TurningProfile;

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

fn parse_float(v: &Value) -> ScResult<f64> {
    if let Some(f) = v.as_f64() {
        return Ok(f);
    }
    if let Some(i) = v.as_i64() {
        return Ok(i as f64);
    }
    if let Some(u) = v.as_u64() {
        return Ok(u as f64);
    }
    if let Some(s) = v.as_str() {
        return s
            .trim()
            .parse::<f64>()
            .map_err(|_| ScError::ValueError(format!("could not convert string to float: '{s}'")));
    }
    Err(ScError::TypeError(format!(
        "float() argument must be a string or a real number, not '{v}'"
    )))
}

fn capitalize_py(s: &str) -> String {
    let mut chars = s.chars();
    match chars.next() {
        None => String::new(),
        Some(first) => {
            let mut out: String = first.to_uppercase().collect();
            for ch in chars {
                out.extend(ch.to_lowercase());
            }
            out
        }
    }
}

// py: lathe_cam/handoff.py::workflow_family @ ee48f2db50fc
pub fn workflow_family(automatic: Option<&str>, human: Option<&str>) -> Option<String> {
    match human {
        Some(h) => Some(h.to_string()),
        None => automatic.map(ToString::to_string),
    }
}

// py: lathe_cam/handoff.py::input_identity @ d2458f9bd8f6
pub fn input_identity(
    geometry_sha: &Value,
    automatic: &Value,
    human: &Value,
    spin: &Value,
    axis: &Value,
    review_revision: Option<&Value>,
) -> String {
    let payload = Value::Array(vec![
        geometry_sha.clone(),
        automatic.clone(),
        human.clone(),
        spin.clone(),
        axis.clone(),
        review_revision.cloned().unwrap_or(Value::Null),
    ]);
    let dumped = py_json_dumps(&payload, true, None, true);
    py_sha256_hex(dumped.as_bytes())
}

// py: lathe_cam/handoff.py::confirmed_axis @ e78796dbab7c
pub fn confirmed_axis(
    value: Option<&JsonMap<String, Value>>,
    geometry_sha: Option<&str>,
) -> ScResult<Option<JsonMap<String, Value>>> {
    let Some(value) = value.filter(|m| !m.is_empty()) else {
        return Ok(None);
    };
    let val_sha = value.get("geometry_sha256").and_then(Value::as_str);
    if geometry_sha.is_none_or(|s| s.is_empty()) || val_sha != geometry_sha {
        return Err(ScError::ValueError(
            "Axis confirmation belongs to different geometry; confirm the axis again.".to_string(),
        ));
    }
    if value.get("confirmed") != Some(&Value::Bool(true)) {
        return Err(ScError::ValueError(
            "Confirm the spindle axis and orientation before applying it.".to_string(),
        ));
    }
    let origin_arr = value.get("origin").and_then(Value::as_array);
    let direction_arr = value.get("direction").and_then(Value::as_array);
    let (Some(origin_arr), Some(direction_arr)) = (origin_arr, direction_arr) else {
        return Err(ScError::ValueError(
            "Axis origin and direction must each contain three finite numbers.".to_string(),
        ));
    };
    if origin_arr.len() != 3 || direction_arr.len() != 3 {
        return Err(ScError::ValueError(
            "Axis origin and direction must each contain three finite numbers.".to_string(),
        ));
    }
    let mut origin = Vec::with_capacity(3);
    for v in origin_arr {
        origin.push(parse_float(v)?);
    }
    let mut direction = Vec::with_capacity(3);
    for v in direction_arr {
        direction.push(parse_float(v)?);
    }
    if !origin.iter().chain(direction.iter()).all(|v| v.is_finite()) {
        return Err(ScError::ValueError(
            "Axis coordinates must be finite.".to_string(),
        ));
    }
    let norm = py_sum_f64(direction.iter().map(|v| v * v), 0.0).sqrt();
    if norm < 1e-12 {
        return Err(ScError::ValueError(
            "Axis direction cannot be zero.".to_string(),
        ));
    }
    let mut out = JsonMap::new();
    out.insert(
        "origin".to_string(),
        Value::Array(origin.into_iter().map(Value::from).collect()),
    );
    out.insert(
        "direction".to_string(),
        Value::Array(
            direction
                .into_iter()
                .map(|v| Value::from(v / norm))
                .collect(),
        ),
    );
    out.insert(
        "label".to_string(),
        Value::from("Human-confirmed axis (geometry revalidation required)"),
    );
    Ok(Some(out))
}

// py: lathe_cam/handoff.py::axis_evidence @ fa88cb58dddb
pub fn axis_evidence(
    geometry: &StepGeometry,
    spin: Option<&JsonMap<String, Value>>,
    confirmation: Option<&JsonMap<String, Value>>,
) -> ScResult<JsonMap<String, Value>> {
    if geometry.body_count != 1 {
        let mut out = JsonMap::new();
        out.insert(
            "status".to_string(),
            Value::from("not_applicable_solid_count"),
        );
        out.insert("selected".to_string(), Value::Null);
        out.insert("candidates".to_string(), Value::Array(Vec::new()));
        out.insert("automatic_evidence".to_string(), Value::Null);
        return Ok(out);
    }
    let selected = confirmed_axis(confirmation, geometry.source_sha256.as_deref())?;
    let empty_map = JsonMap::new();
    let spin_map = spin.unwrap_or(&empty_map);
    let best = spin_map.get("best_axis").filter(|v| value_truthy(v));
    let coaxial = spin_map
        .get("threaded_turning_evidence")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let mut detected: Option<JsonMap<String, Value>> =
        if coaxial.get("recognized").map(value_truthy).unwrap_or(false) {
            let mut m = coaxial
                .get("axis")
                .and_then(Value::as_object)
                .cloned()
                .unwrap_or_default();
            m.insert(
                "label".to_string(),
                Value::from("Coaxial body and helical spindle line"),
            );
            Some(m)
        } else {
            None
        };
    let body = spin_map
        .get("coaxial_body_evidence")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    if detected.is_none() {
        if let Some(body_axis) = body
            .get("axis")
            .filter(|v| value_truthy(v))
            .and_then(Value::as_object)
        {
            let mut m = body_axis.clone();
            m.insert(
                "label".to_string(),
                Value::from("Measured coaxial body line; orientation unconfirmed"),
            );
            detected = Some(m);
        }
    }
    let verified = best.and_then(Value::as_object).is_some_and(|b| {
        b.get("score").and_then(Value::as_f64).unwrap_or(0.0) >= 0.97
            && !b.get("errors").map(value_truthy).unwrap_or(false)
    });
    let candidates: Vec<Value> = if geometry.body_count == 1 {
        _axis_candidates(geometry)
            .into_iter()
            .map(|c| serde_json::to_value(c).unwrap_or(Value::Null))
            .collect()
    } else {
        Vec::new()
    };
    let status = if selected.is_some() {
        "human_confirmed"
    } else if verified {
        "rotation_verified"
    } else {
        "confirmation_required"
    };
    let selected_val = selected
        .map(Value::Object)
        .or_else(|| best.cloned())
        .or_else(|| detected.clone().map(Value::Object))
        .or_else(|| candidates.first().cloned())
        .unwrap_or(Value::Null);
    let mut all_candidates = Vec::new();
    if let Some(ref det) = detected {
        all_candidates.push(Value::Object(det.clone()));
    }
    all_candidates.extend(candidates);
    let automatic_evidence = best
        .cloned()
        .or_else(|| detected.as_ref().map(|d| Value::Object(d.clone())))
        .unwrap_or(Value::Null);
    let line_detection = if detected.is_some() {
        "coaxial_geometry_detected"
    } else {
        "rotational_candidates"
    };
    let mut out = JsonMap::new();
    out.insert("status".to_string(), Value::from(status));
    out.insert("selected".to_string(), selected_val);
    out.insert("candidates".to_string(), Value::Array(all_candidates));
    out.insert("automatic_evidence".to_string(), automatic_evidence);
    out.insert("line_detection".to_string(), Value::from(line_detection));
    out.insert(
        "confirmation_reason".to_string(),
        Value::from(
            "The detected spindle line does not confirm workholding or positive axial orientation. Confirm explicitly; thread capability is evaluated separately.",
        ),
    );
    Ok(out)
}

// py: lathe_cam/handoff.py::assess_handoff @ 0ed2afda4756
pub fn assess_handoff(
    profile: &TurningProfile,
    geometry: &StepGeometry,
    axis: &mut JsonMap<String, Value>,
    automatic: Option<&str>,
    human: Option<&str>,
) -> JsonMap<String, Value> {
    let mut remaining: Vec<JsonMap<String, Value>> = Vec::new();
    for thread in &profile.thread_geometry {
        let mut item = thread.clone();
        let side = thread.get("side").and_then(Value::as_str).unwrap_or("");
        item.insert(
            "required_operation".to_string(),
            Value::from(format!(
                "{} thread machining (unsupported)",
                capitalize_py(side)
            )),
        );
        item.insert(
            "reason".to_string(),
            Value::from("unsupported_modeled_thread"),
        );
        remaining.push(item);
    }
    if geometry.body_count != 1 {
        let mut item = JsonMap::new();
        item.insert(
            "required_operation".to_string(),
            Value::from("Select and plan each component separately, then plan assembly."),
        );
        item.insert(
            "reason".to_string(),
            Value::from(format!(
                "{} solids cannot be represented as one lathe workpiece.",
                geometry.body_count
            )),
        );
        remaining.push(item);
    }
    for row in profile
        .excluded_geometry
        .iter()
        .chain(profile.unresolved_geometry.iter())
    {
        if row.category == "topology" {
            continue;
        }
        let operation = if row.reason.contains("flat") || row.reason.contains("keyway") {
            "Milling flats / keyways"
        } else if row.surface_type == "cylinder" {
            "Off-axis machining / drilling; hole intent needs review"
        } else if matches!(row.surface_type.as_str(), "bspline" | "other") {
            "Freeform or thread-like surface; identify machining strategy and thread specification if applicable"
        } else {
            "Additional surface machining requires review"
        };
        let mut item = row.to_dict();
        item.insert("required_operation".to_string(), Value::from(operation));
        remaining.push(item);
    }
    let mut blockers: Vec<JsonMap<String, Value>> = profile
        .issues
        .iter()
        .map(|i| {
            let mut b = i.clone();
            b.insert("severity".to_string(), Value::from("error"));
            b
        })
        .collect();
    let complete = profile.complete_part_geometry_verified
        && profile.coverage_status == "complete_within_scope"
        && remaining.is_empty();
    // Whole-solid B-rep agreement also verifies the selected axis for this geometry.
    if complete && axis.get("status").and_then(Value::as_str) == Some("confirmation_required") {
        axis.insert(
            "status".to_string(),
            Value::from("profile_revolve_verified"),
        );
    }
    if axis.get("status").and_then(Value::as_str) == Some("confirmation_required")
        && geometry.body_count == 1
    {
        let mut b = JsonMap::new();
        b.insert(
            "code".to_string(),
            Value::from("axis_confirmation_required"),
        );
        b.insert("severity".to_string(), Value::from("error"));
        b.insert(
            "message".to_string(),
            Value::from(
                "The geometric axis does not confirm spindle orientation or setup. Confirm these for executable planning. This does not enable unsupported thread machining.",
            ),
        );
        blockers.push(b);
    }
    // Unsupported axial threads/freeform surfaces alone do not prove a second
    // manufacturing family. Mixed work needs actual off-axis or flat evidence.
    let mixed = (!profile.segments.is_empty() || !profile.turning_surface_candidates.is_empty())
        && profile.excluded_geometry.iter().any(|row| {
            row.category == "manufacturing"
                && (row.reason.starts_with("candidate_cosine_fail")
                    || row.reason.starts_with("candidate_axis_distance_fail")
                    || row.reason == "off_axis_flat_or_keyway_plane")
        });
    if !complete && (mixed || profile.issues.is_empty()) {
        let mut b = JsonMap::new();
        b.insert(
            "code".to_string(),
            Value::from(if mixed {
                "intermediate_stock_unverified"
            } else {
                "turning_geometry_unresolved"
            }),
        );
        b.insert("severity".to_string(), Value::from("error"));
        b.insert(
            "message".to_string(),
            Value::from(if mixed {
                "Turning features are only candidates. The engine cannot verify intermediate stock and the mixed-process sequence; executable turning-stage output is blocked."
            } else {
                "The complete solid cannot be represented and verified by the current turning profile."
            }),
        );
        blockers.push(b);
    }
    let effective = workflow_family(automatic, human);
    if !matches!(effective.as_deref(), Some("turning" | "turn_mill")) {
        let eff_disp = effective
            .as_deref()
            .filter(|s| !s.is_empty())
            .unwrap_or("unresolved");
        let mut b = JsonMap::new();
        b.insert("code".to_string(), Value::from("workflow_not_lathe"));
        b.insert("severity".to_string(), Value::from("error"));
        b.insert(
            "message".to_string(),
            Value::from(format!(
                "The selected workflow is {eff_disp}; select Turning or Turn + Mill to evaluate lathe CAM."
            )),
        );
        blockers.push(b);
    }
    let mut turning_candidates: Vec<Value> = profile
        .segments
        .iter()
        .map(|s| Value::Object(s.to_dict()))
        .collect();
    turning_candidates.extend(
        profile
            .turning_surface_candidates
            .iter()
            .cloned()
            .map(Value::Object),
    );
    let mut out = JsonMap::new();
    out.insert(
        "automatic_family".to_string(),
        automatic.map(Value::from).unwrap_or(Value::Null),
    );
    out.insert(
        "human_confirmed_family".to_string(),
        human.map(Value::from).unwrap_or(Value::Null),
    );
    out.insert(
        "planning_family".to_string(),
        effective.map(Value::from).unwrap_or(Value::Null),
    );
    out.insert("solid_count".to_string(), Value::from(geometry.body_count));
    out.insert(
        "part_kind".to_string(),
        Value::from(if geometry.body_count == 1 {
            "individual_part"
        } else {
            "assembly_or_multi_solid"
        }),
    );
    out.insert("axis".to_string(), Value::Object(axis.clone()));
    out.insert(
        "geometry_status".to_string(),
        Value::from(if complete {
            "fully_supported_turning"
        } else if mixed {
            "mixed_manufacturing"
        } else {
            "unsupported_or_unresolved"
        }),
    );
    out.insert(
        "complete_part_geometry_verified".to_string(),
        Value::from(complete),
    );
    out.insert(
        "turning_candidates".to_string(),
        Value::Array(turning_candidates),
    );
    out.insert("operations_covered".to_string(), Value::Array(Vec::new()));
    out.insert(
        "remaining_operations".to_string(),
        Value::Array(remaining.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "blockers".to_string(),
        Value::Array(blockers.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "turning_stage_plan_verified".to_string(),
        Value::from(false),
    );
    out.insert("executable_output_allowed".to_string(), Value::from(false));
    out.insert("physical_machine_ready".to_string(), Value::from(false));
    out
}
