//! Chronological finite-polygon sweeps for declared axisymmetric stock.
//!
//! Planning and target geometry are not inputs to stock subtraction. Protection is a
//! separate read-only check; it never clips the cutter or repairs resulting stock.
//! Ported 1:1 from `lathe_cam/region_replay.py`.

use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{IndexMap, JsonMap, ScError, ScResult, Value};

use crate::cam_resources::{finite_f64, MotionEvent, MotionStream, ToolContract};
use crate::material_regions::revolve_section;
use crate::milling_sweep::{boolean, volume};
use crate::teaching_replay::{overlap_area, subtract};
use crate::tooling::known;
use crate::turning_arcs::{
    circular_nose_radius, positive_radius_section, rounded_insert_geometry, sweep_arc_polygon,
    sweep_cutting_tool,
};
use crate::turning_axis::signed_sweep_section;

pub struct RegionReplayResult {
    pub report: JsonMap<String, Value>,
    pub shape: TopoDS_Shape,
}

fn parse_polygon_value(v: &Value) -> ScResult<Vec<(f64, f64)>> {
    let arr = v
        .as_array()
        .ok_or_else(|| ScError::TypeError("polygon must be array".to_string()))?;
    let mut out = Vec::with_capacity(arr.len());
    for item in arr {
        let pair = item
            .as_array()
            .ok_or_else(|| ScError::TypeError("polygon point must be array".to_string()))?;
        if pair.len() < 2 {
            return Err(ScError::ValueError("polygon point length < 2".to_string()));
        }
        let z = pair[0]
            .as_f64()
            .ok_or_else(|| ScError::TypeError("polygon z must be float".to_string()))?;
        let r = pair[1]
            .as_f64()
            .ok_or_else(|| ScError::TypeError("polygon r must be float".to_string()))?;
        out.push((z, r));
    }
    Ok(out)
}

// py: lathe_cam/region_replay.py::sweep_polygon @ 8d60071952d7
pub fn sweep_polygon(
    polygon: &[(f64, f64)],
    start: (f64, f64),
    end: (f64, f64),
    tool: Option<&ToolContract>,
) -> ScResult<TopoDS_Shape> {
    signed_sweep_section(polygon, start, end, tool)
}

// py: lathe_cam/region_replay.py::is_g76_approximation @ a50eaa0242ff
pub fn is_g76_approximation(event: &MotionEvent) -> bool {
    let marker = event.parameters.get("thread_geometry");
    marker.is_some_and(|m| m.value.as_str() == Some("revolved_profile_approximation"))
        && event.parameters.contains_key("g76_pass")
}

// py: lathe_cam/region_replay.py::replay @ f73e1696bcbc
pub fn replay(
    stream: &MotionStream,
    stock: &TopoDS_Shape,
    tools: &IndexMap<String, ToolContract>,
    protected: Option<&TopoDS_Shape>,
    fixtures: &[&TopoDS_Shape],
    require_holders: bool,
) -> RegionReplayResult {
    let mut result = _replay(
        stream,
        stock,
        tools,
        protected,
        fixtures,
        require_holders,
        None,
    );
    if stream.events.iter().any(is_g76_approximation) {
        result.report.insert(
            "thread_geometry".to_string(),
            Value::String("revolved_profile_approximation".to_string()),
        );
        result
            .report
            .insert("thread_form_checked".to_string(), Value::Bool(false));
    }
    result
}

// py: lathe_cam/region_replay.py::replay_revolved @ dd4cd689db15
#[allow(clippy::too_many_arguments)]
pub fn replay_revolved(
    stream: &MotionStream,
    stock: &TopoDS_Shape,
    tools: &IndexMap<String, ToolContract>,
    protected: Option<&TopoDS_Shape>,
    fixtures: &[&TopoDS_Shape],
    require_holders: bool,
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
    radial: (f64, f64, f64),
) -> RegionReplayResult {
    // Finite R/Z tool sweeps revolved into a solid; never a helix/form check.
    //
    // Stock must be registered to the declared spindle frame. Callers can supply
    // an explicit spindle basis when the solid uses the original STEP frame.
    let mut result = _replay(
        stream,
        stock,
        tools,
        protected,
        fixtures,
        require_holders,
        Some((origin, axis, radial)),
    );
    result.report.insert(
        "thread_geometry".to_string(),
        Value::String("revolved_profile_approximation".to_string()),
    );
    result
        .report
        .insert("thread_form_checked".to_string(), Value::Bool(false));
    result.report.insert(
        "scope".to_string(),
        Value::String("revolved_finite_rz_cutter_and_holder".to_string()),
    );
    result
}

// py: lathe_cam/region_replay.py::_replay @ 0bb025c68a0b
#[allow(clippy::too_many_arguments)]
pub fn _replay(
    stream: &MotionStream,
    stock: &TopoDS_Shape,
    tools: &IndexMap<String, ToolContract>,
    protected: Option<&TopoDS_Shape>,
    fixtures: &[&TopoDS_Shape],
    require_holders: bool,
    solid_basis: Option<((f64, f64, f64), (f64, f64, f64), (f64, f64, f64))>,
) -> RegionReplayResult {
    let mut current = stock.clone();
    let mut position = stream.initial_position.clone();
    let mut evidence: Vec<JsonMap<String, Value>> = Vec::new();

    if stream.current_identity().ok().as_deref() != Some(stream.content_sha256.as_str()) {
        let mut issue = JsonMap::new();
        issue.insert(
            "code".to_string(),
            Value::String("motion_identity_changed".to_string()),
        );
        let mut report = JsonMap::new();
        report.insert("ok".to_string(), Value::Bool(false));
        report.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        report.insert(
            "issues".to_string(),
            Value::Array(vec![Value::Object(issue)]),
        );
        return RegionReplayResult {
            report,
            shape: stock.clone(),
        };
    }

    let do_sweep = |polygon: &[(f64, f64)],
                    start: (f64, f64),
                    end: (f64, f64),
                    tool: Option<&ToolContract>|
     -> ScResult<TopoDS_Shape> {
        let sec = sweep_polygon(polygon, start, end, tool)?;
        if let Some((o, a, r)) = solid_basis {
            revolve_section(&sec, o, a, r)
        } else {
            Ok(sec)
        }
    };
    let do_measure = |a: &TopoDS_Shape, b: &TopoDS_Shape| -> ScResult<f64> {
        if solid_basis.is_some() {
            Ok(volume(&boolean("common", a, b)?)?.0)
        } else {
            overlap_area(a, b)
        }
    };
    let do_difference = |a: &TopoDS_Shape, b: &TopoDS_Shape| -> ScResult<TopoDS_Shape> {
        if solid_basis.is_some() {
            boolean("cut", a, b)
        } else {
            subtract(a, b)
        }
    };

    let run: ScResult<Option<JsonMap<String, Value>>> = (|| {
        for event in &stream.events {
            let approximation = is_g76_approximation(event);
            let kind_ok = matches!(
                event.kind.as_str(),
                "rapid" | "linear" | "synchronized" | "arc_cw" | "arc_ccw"
            );
            if !kind_ok || event.start != position || event.end.is_none() {
                return Err(ScError::ValueError(
                    "unsupported or discontinuous finite turning motion".to_string(),
                ));
            }
            let start_pt = event.start.as_ref().unwrap();
            let end_pt = event.end.as_ref().unwrap();
            let start_keys_ok = start_pt.linear_mm.len() == 2
                && start_pt.linear_mm.contains_key("R")
                && start_pt.linear_mm.contains_key("Z");
            let end_keys_ok = end_pt.linear_mm.len() == 2
                && end_pt.linear_mm.contains_key("R")
                && end_pt.linear_mm.contains_key("Z");
            if start_pt.frame_id != end_pt.frame_id || !start_keys_ok || !end_keys_ok {
                return Err(ScError::ValueError(
                    "radius/Z motion in a single frame required".to_string(),
                ));
            }
            if !start_pt.rotary_deg.is_empty()
                || !end_pt.rotary_deg.is_empty()
                || (event.synchronization.is_some() && !approximation)
            {
                return Err(ScError::ValueError(
                    "asymmetric motion requires 3D replay".to_string(),
                ));
            }
            if event.kind == "synchronized" {
                let s = event.synchronization.as_ref();
                let ok = approximation
                    && s.is_some()
                    && event.feed.mode == "synchronized_lead"
                    && event.feed.unit.as_deref() == Some("mm/rev")
                    && s.unwrap().lead_mm.is_some_and(|l| finite_f64(l) && l > 0.0)
                    && s.unwrap().lead_mm == event.feed.value
                    && s.unwrap().signed_lead_mm.is_some_and(|sl| {
                        finite_f64(sl) && sl.abs() == s.unwrap().lead_mm.unwrap()
                    })
                    && start_pt.spindle_phase_deg.is_some_and(finite_f64)
                    && end_pt.spindle_phase_deg.is_some_and(finite_f64);
                if !ok {
                    return Err(ScError::ValueError(
                        "G76 synchronized replay contract unresolved".to_string(),
                    ));
                }
            }
            let cutting = matches!(
                event.kind.as_str(),
                "linear" | "synchronized" | "arc_cw" | "arc_ccw"
            );
            let (Some(sz), Some(sr), Some(ez), Some(er)) = (
                start_pt.linear_mm["Z"],
                start_pt.linear_mm["R"],
                end_pt.linear_mm["Z"],
                end_pt.linear_mm["R"],
            ) else {
                return Err(ScError::ValueError(
                    "invalid finite turning motion".to_string(),
                ));
            };
            let start = (sz, sr);
            let end = (ez, er);
            if ![start.0, start.1, end.0, end.1]
                .iter()
                .all(|&v| finite_f64(v))
            {
                return Err(ScError::ValueError(
                    "invalid finite turning motion".to_string(),
                ));
            }
            let tool_id = event
                .tool_id
                .as_deref()
                .ok_or_else(|| ScError::KeyError("tool_id".to_string()))?;
            let tool = tools
                .get(tool_id)
                .ok_or_else(|| ScError::KeyError(tool_id.to_string()))?;

            let event_sweep = |polygon: &[(f64, f64)]| -> ScResult<TopoDS_Shape> {
                if !matches!(event.kind.as_str(), "arc_cw" | "arc_ccw") {
                    return do_sweep(polygon, start, end, None);
                }
                let shape = sweep_arc_polygon(polygon, event)?;
                if let Some((o, a, r)) = solid_basis {
                    revolve_section(&shape, o, a, r)
                } else {
                    Ok(shape)
                }
            };

            let mut cutter = sweep_cutting_tool(tool, event)?;
            if let Some((o, a, r)) = solid_basis {
                let reflect = circular_nose_radius(tool)?.is_some()
                    || rounded_insert_geometry(tool)?.is_some();
                cutter = positive_radius_section(&cutter, reflect)?;
                cutter = revolve_section(&cutter, o, a, r)?;
            }
            let holders = tool.noncutting.parameters.get("holder_zr_mm");
            if require_holders && !known(holders) {
                return Err(ScError::ValueError(
                    "noncutting holder geometry unknown".to_string(),
                ));
            }
            if known(holders) {
                let h_poly = parse_polygon_value(&holders.unwrap().value)?;
                let holder = event_sweep(&h_poly)?;
                let mut hit = do_measure(&current, &holder)? > 1e-10;
                if !hit {
                    for f in fixtures {
                        if do_measure(f, &holder)? > 1e-10 {
                            hit = true;
                            break;
                        }
                    }
                }
                if hit {
                    let mut issue = JsonMap::new();
                    issue.insert(
                        "code".to_string(),
                        Value::String("holder_collision".to_string()),
                    );
                    issue.insert(
                        "event_id".to_string(),
                        Value::String(event.event_id.clone()),
                    );
                    let mut rep = JsonMap::new();
                    rep.insert("ok".to_string(), Value::Bool(false));
                    rep.insert("status".to_string(), Value::String("failed".to_string()));
                    rep.insert(
                        "issues".to_string(),
                        Value::Array(vec![Value::Object(issue)]),
                    );
                    rep.insert(
                        "events".to_string(),
                        Value::Array(evidence.iter().cloned().map(Value::Object).collect()),
                    );
                    return Ok(Some(rep));
                }
            }
            for f in fixtures {
                if do_measure(f, &cutter)? > 1e-10 {
                    let mut issue = JsonMap::new();
                    issue.insert(
                        "code".to_string(),
                        Value::String("fixture_collision".to_string()),
                    );
                    issue.insert(
                        "event_id".to_string(),
                        Value::String(event.event_id.clone()),
                    );
                    let mut rep = JsonMap::new();
                    rep.insert("ok".to_string(), Value::Bool(false));
                    rep.insert("status".to_string(), Value::String("failed".to_string()));
                    rep.insert(
                        "issues".to_string(),
                        Value::Array(vec![Value::Object(issue)]),
                    );
                    rep.insert(
                        "events".to_string(),
                        Value::Array(evidence.iter().cloned().map(Value::Object).collect()),
                    );
                    return Ok(Some(rep));
                }
            }
            let overlap = do_measure(&current, &cutter)?;
            if event.kind == "rapid" && overlap > 1e-10 {
                let mut issue = JsonMap::new();
                issue.insert(
                    "code".to_string(),
                    Value::String("rapid_through_stock".to_string()),
                );
                issue.insert(
                    "event_id".to_string(),
                    Value::String(event.event_id.clone()),
                );
                let mut rep = JsonMap::new();
                rep.insert("ok".to_string(), Value::Bool(false));
                rep.insert("status".to_string(), Value::String("failed".to_string()));
                rep.insert(
                    "issues".to_string(),
                    Value::Array(vec![Value::Object(issue)]),
                );
                rep.insert(
                    "events".to_string(),
                    Value::Array(evidence.iter().cloned().map(Value::Object).collect()),
                );
                return Ok(Some(rep));
            }
            if cutting {
                let expected_mode = if event.kind == "synchronized" {
                    "synchronized_lead"
                } else {
                    "per_revolution"
                };
                if event.feed.mode != expected_mode
                    || !event.feed.value.is_some_and(|v| finite_f64(v) && v > 0.0)
                    || !event.spindle_rpm.is_some_and(|v| finite_f64(v) && v > 0.0)
                {
                    return Err(ScError::ValueError(
                        "turning cutting data unresolved".to_string(),
                    ));
                }
                if let Some(prot) = protected {
                    if do_measure(prot, &cutter)? > 1e-10 {
                        let mut issue = JsonMap::new();
                        issue.insert(
                            "code".to_string(),
                            Value::String("protected_material_gouge".to_string()),
                        );
                        issue.insert(
                            "event_id".to_string(),
                            Value::String(event.event_id.clone()),
                        );
                        let mut rep = JsonMap::new();
                        rep.insert("ok".to_string(), Value::Bool(false));
                        rep.insert("status".to_string(), Value::String("failed".to_string()));
                        rep.insert(
                            "issues".to_string(),
                            Value::Array(vec![Value::Object(issue)]),
                        );
                        rep.insert(
                            "events".to_string(),
                            Value::Array(evidence.iter().cloned().map(Value::Object).collect()),
                        );
                        return Ok(Some(rep));
                    }
                }
                current = do_difference(&current, &cutter)?;
            }
            let mut ev = JsonMap::new();
            ev.insert(
                "event_id".to_string(),
                Value::String(event.event_id.clone()),
            );
            ev.insert("status".to_string(), Value::String("passed".to_string()));
            let removed_key = if solid_basis.is_some() {
                "removed_volume_mm3"
            } else {
                "removed_section_area_mm2"
            };
            ev.insert(
                removed_key.to_string(),
                Value::from(if cutting { overlap } else { 0.0 }),
            );
            evidence.push(ev);
            position = event.end.clone();
        }
        Ok(None)
    })();

    match run {
        Ok(Some(rep)) => RegionReplayResult {
            report: rep,
            shape: current,
        },
        Ok(None) => {
            let mut report = JsonMap::new();
            report.insert("ok".to_string(), Value::Bool(true));
            report.insert("status".to_string(), Value::String("passed".to_string()));
            report.insert("issues".to_string(), Value::Array(Vec::new()));
            report.insert(
                "events".to_string(),
                Value::Array(evidence.into_iter().map(Value::Object).collect()),
            );
            report.insert(
                "motion_sha256".to_string(),
                Value::String(stream.content_sha256.clone()),
            );
            report.insert(
                "scope".to_string(),
                Value::String("declared_axisymmetric_finite_cutter_and_holder".to_string()),
            );
            report.insert("physical_machine_ready".to_string(), Value::Bool(false));
            RegionReplayResult {
                report,
                shape: current,
            }
        }
        Err(exc) => {
            let detail = match &exc {
                ScError::ValueError(m)
                | ScError::RuntimeError(m)
                | ScError::KeyError(m)
                | ScError::TypeError(m) => m.clone(),
                ScError::Custom { kind, message } if kind == "OccError" => message.clone(),
                other => other.to_string(),
            };
            let mut issue = JsonMap::new();
            issue.insert(
                "code".to_string(),
                Value::String("finite_replay_unresolved".to_string()),
            );
            issue.insert("detail".to_string(), Value::String(detail));
            let mut report = JsonMap::new();
            report.insert("ok".to_string(), Value::Bool(false));
            report.insert(
                "status".to_string(),
                Value::String("unresolved".to_string()),
            );
            report.insert(
                "issues".to_string(),
                Value::Array(vec![Value::Object(issue)]),
            );
            report.insert(
                "events".to_string(),
                Value::Array(evidence.into_iter().map(Value::Object).collect()),
            );
            RegionReplayResult {
                report,
                shape: current,
            }
        }
    }
}
