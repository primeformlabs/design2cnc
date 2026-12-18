//! Compare only after NC interpretation; replay from initial stock independently.
//! Ported 1:1 from `lathe_cam/nc_equivalence.py`.

use sc_py::{py_sha256_hex, JsonMap, ScError, ScResult, Value};

use crate::cam_resources::{finite, finite_f64, identity, MotionEvent, MotionStream, ToolContract};
use crate::nc_interpreter::{execute_program, parse_program, NCInitialState};

pub const STATE_KINDS: [&str; 8] = [
    "spindle_lock",
    "spindle_unlock",
    "driven_tool_start",
    "driven_tool_stop",
    "index",
    "setup_change",
    "dwell",
    "operator_stop",
];

pub const MOTION_KINDS: [&str; 6] = [
    "rapid",
    "linear",
    "arc_cw",
    "arc_ccw",
    "synchronized",
    "synchronized_linear",
];

pub struct NcStockVerification<S> {
    pub report: JsonMap<String, Value>,
    pub stock_shape: Option<S>,
}

fn number_equal_opt(x: Option<f64>, y: Option<f64>, tol: f64) -> bool {
    match (x, y) {
        (Some(a), Some(b)) => finite_f64(a) && finite_f64(b) && (a - b).abs() <= tol,
        _ => false,
    }
}

fn number_equal_val(x: &Value, y: &Value, tol: f64) -> bool {
    if !finite(x) || !finite(y) {
        return false;
    }
    match (x.as_f64(), y.as_f64()) {
        (Some(a), Some(b)) => (a - b).abs() <= tol,
        _ => false,
    }
}

// py: lathe_cam/nc_equivalence.py::compare_execution @ f5b08c7804c7
pub fn compare_execution(
    intended: &MotionStream,
    executed: &MotionStream,
    tolerance_mm: f64,
) -> ScResult<JsonMap<String, Value>> {
    if intended.current_identity()? != intended.content_sha256
        || executed.current_identity()? != executed.content_sha256
    {
        let mut issue = JsonMap::new();
        issue.insert(
            "code".to_string(),
            Value::String("motion_identity_stale".to_string()),
        );
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert(
            "issues".to_string(),
            Value::Array(vec![Value::Object(issue)]),
        );
        return Ok(out);
    }

    fn relevant(stream: &MotionStream) -> Vec<&MotionEvent> {
        stream
            .events
            .iter()
            .filter(|e| {
                STATE_KINDS.contains(&e.kind.as_str())
                    || (MOTION_KINDS.contains(&e.kind.as_str())
                        && (e.start != e.end || e.synchronization.is_some()))
            })
            .collect()
    }
    let a = relevant(intended);
    let b = relevant(executed);
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    if a.len() != b.len() {
        let mut iss = JsonMap::new();
        iss.insert(
            "code".to_string(),
            Value::String("nc_event_count_differs".to_string()),
        );
        iss.insert("expected".to_string(), Value::from(a.len() as i64));
        iss.insert("actual".to_string(), Value::from(b.len() as i64));
        issues.push(iss);
    }

    fn kind_of(e: &MotionEvent) -> &str {
        if e.synchronization.is_some() {
            "synchronized"
        } else {
            e.kind.as_str()
        }
    }
    for (index, (x, y)) in a.iter().zip(b.iter()).enumerate() {
        if kind_of(x) != kind_of(y) || x.tool_id != y.tool_id || x.setup_id != y.setup_id {
            let mut iss = JsonMap::new();
            iss.insert(
                "code".to_string(),
                Value::String("nc_event_identity_differs".to_string()),
            );
            iss.insert("index".to_string(), Value::from(index as i64));
            issues.push(iss);
            continue;
        }
        if STATE_KINDS.contains(&x.kind.as_str()) {
            let names: &[&str] = match x.kind.as_str() {
                "index" => &["angle_deg"],
                "dwell" => &["seconds"],
                "driven_tool_start" => &["direction"],
                _ => &[],
            };
            for &name in names {
                if x.parameters.contains_key(name) || y.parameters.contains_key(name) {
                    let ok = match (x.parameters.get(name), y.parameters.get(name)) {
                        (Some(xp), Some(yp)) => number_equal_val(&xp.value, &yp.value, 1e-7),
                        _ => false,
                    };
                    if !ok {
                        let mut iss = JsonMap::new();
                        iss.insert(
                            "code".to_string(),
                            Value::String("nc_state_differs".to_string()),
                        );
                        iss.insert("index".to_string(), Value::from(index as i64));
                        issues.push(iss);
                    }
                }
            }
            if x.kind == "driven_tool_start"
                && !number_equal_opt(x.spindle_rpm, y.spindle_rpm, 1e-7)
            {
                let mut iss = JsonMap::new();
                iss.insert(
                    "code".to_string(),
                    Value::String("nc_spindle_speed_differs".to_string()),
                );
                iss.insert("index".to_string(), Value::from(index as i64));
                issues.push(iss);
            }
            continue;
        }
        for (px, py) in [(&x.start, &y.start), (&x.end, &y.end)] {
            let pos_bad = match (px, py) {
                (Some(px), Some(py)) => {
                    px.frame_id != py.frame_id
                        || px.linear_mm.len() != py.linear_mm.len()
                        || px.linear_mm.keys().any(|k| !py.linear_mm.contains_key(k))
                        || px.linear_mm.iter().any(|(k, &xv)| {
                            !number_equal_opt(
                                xv,
                                py.linear_mm.get(k).copied().flatten(),
                                tolerance_mm,
                            )
                        })
                }
                _ => true,
            };
            if pos_bad {
                let mut iss = JsonMap::new();
                iss.insert(
                    "code".to_string(),
                    Value::String("nc_position_differs".to_string()),
                );
                iss.insert("index".to_string(), Value::from(index as i64));
                issues.push(iss);
            }
            if let (Some(px), Some(py)) = (px, py) {
                if px.rotary_deg != py.rotary_deg {
                    let mut iss = JsonMap::new();
                    iss.insert(
                        "code".to_string(),
                        Value::String("nc_rotary_position_differs".to_string()),
                    );
                    iss.insert("index".to_string(), Value::from(index as i64));
                    issues.push(iss);
                }
            }
        }
        if x.kind != "rapid"
            && (x.feed.mode != y.feed.mode
                || !number_equal_opt(x.feed.value, y.feed.value, 1e-7)
                || !number_equal_opt(x.spindle_rpm, y.spindle_rpm, 1e-7))
        {
            let mut iss = JsonMap::new();
            iss.insert(
                "code".to_string(),
                Value::String("nc_cutting_state_differs".to_string()),
            );
            iss.insert("index".to_string(), Value::from(index as i64));
            issues.push(iss);
        }
        if let (Some(xs), Some(ys)) = (&x.synchronization, &y.synchronization) {
            if !number_equal_opt(xs.signed_lead_mm, ys.signed_lead_mm, 1e-7) {
                let mut iss = JsonMap::new();
                iss.insert(
                    "code".to_string(),
                    Value::String("nc_signed_lead_differs".to_string()),
                );
                iss.insert("index".to_string(), Value::from(index as i64));
                issues.push(iss);
            }
            if let (Some(xst), Some(yst), Some(xen), Some(yen)) =
                (&x.start, &y.start, &x.end, &y.end)
            {
                let phase_bad = match (
                    xst.spindle_phase_deg,
                    yst.spindle_phase_deg,
                    xen.spindle_phase_deg,
                    yen.spindle_phase_deg,
                ) {
                    (Some(pa), Some(pb), Some(qa), Some(qb)) => {
                        ((pa - pb + 180.0).rem_euclid(360.0) - 180.0).abs() > 1e-6
                            || ((qa - pa) - (qb - pb)).abs() > 1e-6
                    }
                    _ => true,
                };
                if phase_bad {
                    let mut iss = JsonMap::new();
                    iss.insert(
                        "code".to_string(),
                        Value::String("nc_unwrapped_phase_differs".to_string()),
                    );
                    iss.insert("index".to_string(), Value::from(index as i64));
                    issues.push(iss);
                }
            }
        }
        if x.arc_center_offset_mm != y.arc_center_offset_mm {
            let keys_diff = x.arc_center_offset_mm.len() != y.arc_center_offset_mm.len()
                || x.arc_center_offset_mm
                    .keys()
                    .any(|k| !y.arc_center_offset_mm.contains_key(k));
            let vals_diff = !keys_diff
                && x.arc_center_offset_mm.iter().any(|(k, &xv)| {
                    !number_equal_opt(
                        xv,
                        y.arc_center_offset_mm.get(k).copied().flatten(),
                        tolerance_mm,
                    )
                });
            if keys_diff || vals_diff {
                let mut iss = JsonMap::new();
                iss.insert(
                    "code".to_string(),
                    Value::String("nc_arc_differs".to_string()),
                );
                iss.insert("index".to_string(), Value::from(index as i64));
                issues.push(iss);
            }
        }
    }

    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(issues.is_empty()));
    out.insert(
        "issues".to_string(),
        Value::Array(issues.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "scope".to_string(),
        Value::String("independently_interpreted_ordered_execution".to_string()),
    );
    Ok(out)
}

// py: lathe_cam/nc_equivalence.py::replay_stream @ 9a22228ba3ec
pub fn replay_stream(executed: &MotionStream) -> ScResult<MotionStream> {
    // Parser has validated all modal events. Keep geometric execution events and
    // spindle/index transitions consumed by the corresponding stock backend.
    let events: Vec<MotionEvent> = executed
        .events
        .iter()
        .filter(|e| {
            MOTION_KINDS.contains(&e.kind.as_str()) || STATE_KINDS.contains(&e.kind.as_str())
        })
        .cloned()
        .collect();
    let mut stream = MotionStream {
        stream_id: format!("{}:replay", executed.stream_id),
        events,
        source: executed.source.clone(),
        native_convention: executed.native_convention.clone(),
        initial_position: executed.initial_position.clone(),
        offset_applications: 0,
        limitations: Vec::new(),
        content_sha256: String::new(),
    };
    stream.seal()?;
    Ok(stream)
}

// py: lathe_cam/nc_equivalence.py::verify_nc_stock @ 32c7ed4a1788
#[allow(clippy::too_many_arguments)]
pub fn verify_nc_stock<S, B, C>(
    text: &str,
    initial: &NCInitialState,
    intended: &MotionStream,
    initial_stock: &S,
    planned_stock: &S,
    original: &S,
    mut backend: B,
    tools: &sc_py::IndexMap<String, ToolContract>,
    mut compare_shapes: C,
    fixtures: &[&S],
    require_complete_part: bool,
    include_stock: bool,
) -> NcStockVerification<S>
where
    B: FnMut(
        &MotionStream,
        &S,
        &sc_py::IndexMap<String, ToolContract>,
        Option<&S>,
        &[&S],
    ) -> ScResult<(JsonMap<String, Value>, S)>,
    C: FnMut(&S, &S) -> ScResult<JsonMap<String, Value>>,
{
    let mut result = JsonMap::new();
    result.insert("ok".to_string(), Value::Bool(false));
    result.insert(
        "nc_sha256".to_string(),
        Value::String(py_sha256_hex(text.as_bytes())),
    );
    result.insert("physical_machine_ready".to_string(), Value::Bool(false));
    result.insert("issues".to_string(), Value::Array(Vec::new()));
    let initial_sha = initial
        .to_contract_value()
        .map(|v| identity(&v))
        .unwrap_or_default();
    result.insert(
        "initial_contract_sha256".to_string(),
        Value::String(initial_sha),
    );
    result.insert(
        "intended_motion_sha256".to_string(),
        Value::String(intended.content_sha256.clone()),
    );

    let mut stock_shape: Option<S> = None;
    let outcome: ScResult<()> = (|| {
        let parsed = parse_program(text, None)?;
        let interpreted = execute_program(&parsed, initial)?;
        if interpreted.events.iter().any(|e| {
            e.parameters
                .get("thread_geometry")
                .is_some_and(|p| p.value.as_str() == Some("revolved_profile_approximation"))
        }) {
            result.insert(
                "thread_geometry".to_string(),
                Value::String("revolved_profile_approximation".to_string()),
            );
            result.insert("thread_form_checked".to_string(), Value::Bool(false));
        }
        if initial.dialect == "stepsorter_turning_v2"
            && (initial.spindle_direction == -1 || initial.spindle_direction == 1)
        {
            let dir_mismatch = interpreted
                .events
                .iter()
                .filter(|e| e.kind == "spindle_start")
                .any(|e| {
                    e.parameters.get("direction").and_then(|d| d.value.as_i64())
                        != Some(initial.spindle_direction)
                });
            if dir_mismatch {
                let mut iss = JsonMap::new();
                iss.insert(
                    "code".to_string(),
                    Value::String("nc_spindle_direction_differs".to_string()),
                );
                result.insert("issues".to_string(), Value::Array(vec![Value::Object(iss)]));
                return Ok(());
            }
        }
        let comparison = compare_execution(intended, &interpreted, 1e-7)?;
        result.insert(
            "execution_agreement".to_string(),
            Value::Object(comparison.clone()),
        );
        if !comparison
            .get("ok")
            .and_then(Value::as_bool)
            .unwrap_or(false)
        {
            result.insert(
                "issues".to_string(),
                comparison
                    .get("issues")
                    .cloned()
                    .unwrap_or_else(|| Value::Array(Vec::new())),
            );
            return Ok(());
        }
        let rstream = replay_stream(&interpreted)?;
        let (replayed, replayed_shape) =
            backend(&rstream, initial_stock, tools, Some(original), fixtures)?;
        let mut replay_summary = JsonMap::new();
        for (k, v) in &replayed {
            if !matches!(
                k.as_str(),
                "shape" | "all_components_shape" | "discarded_shapes"
            ) {
                replay_summary.insert(k.clone(), v.clone());
            }
        }
        result.insert("replay".to_string(), Value::Object(replay_summary));
        let replayed_ok = replayed.get("ok").and_then(Value::as_bool).unwrap_or(false);
        if !replayed_ok {
            result.insert(
                "issues".to_string(),
                replayed
                    .get("issues")
                    .cloned()
                    .unwrap_or_else(|| Value::Array(Vec::new())),
            );
            return Ok(());
        }
        let stock_check = compare_shapes(planned_stock, &replayed_shape)?;
        // A preparatory stage must agree with planned stock and preserve the
        // original target (already enforced as the protected guard during replay).
        // Comparing against the full target solid is only required for whole-part checks.
        let target_check = if require_complete_part {
            Some(compare_shapes(original, &replayed_shape)?)
        } else {
            None
        };
        let target_ok = match &target_check {
            Some(check) => check.get("ok") == Some(&Value::Bool(true)),
            None => replayed_ok,
        };
        let ok = stock_check.get("ok") == Some(&Value::Bool(true)) && target_ok;
        result.insert("stock_agreement".to_string(), Value::Object(stock_check));
        if let Some(check) = target_check {
            result.insert("original_comparison".to_string(), Value::Object(check));
        }
        result.insert("ok".to_string(), Value::Bool(ok));
        result.insert(
            "scope".to_string(),
            Value::String(
                if require_complete_part {
                    "whole_part"
                } else {
                    "stage"
                }
                .to_string(),
            ),
        );
        result.insert(
            "independent_initial_stock_replay".to_string(),
            Value::Bool(true),
        );
        if include_stock && ok {
            stock_shape = Some(replayed_shape);
        }
        Ok(())
    })();

    if let Err(exc) = outcome {
        let detail = match &exc {
            ScError::ValueError(m)
            | ScError::RuntimeError(m)
            | ScError::KeyError(m)
            | ScError::TypeError(m) => m.clone(),
            ScError::Custom { kind, message } if kind == "OccError" => message.clone(),
            other => other.to_string(),
        };
        let mut iss = JsonMap::new();
        iss.insert(
            "code".to_string(),
            Value::String("independent_nc_unresolved".to_string()),
        );
        iss.insert("detail".to_string(), Value::String(detail));
        if let Some(arr) = result.get_mut("issues").and_then(Value::as_array_mut) {
            arr.push(Value::Object(iss));
        }
    }
    NcStockVerification {
        report: result,
        stock_shape,
    }
}
