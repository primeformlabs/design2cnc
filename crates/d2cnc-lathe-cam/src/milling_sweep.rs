//! Exact finite cylindrical sweeps for axial/plannar linear milling motion.
//! Ported 1:1 from `lathe_cam/milling_sweep.py`.

use std::collections::BTreeSet;

use sc_occ::gp::{gp_Ax2, gp_Dir, gp_Pnt, gp_Vec};
use sc_occ::BRepBuilderAPI::{
    BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire,
};
use sc_occ::BRepPrimAPI::{BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakePrism};
use sc_occ::TopoDS::TopoDS_Shape;
use sc_occ::GC::GC_MakeArcOfCircle;
use sc_py::{IndexMap, JsonMap, PyFloat, ScError, ScResult, Value};

use crate::cam_resources::{declared, finite_f64, GeometryDescription, MotionStream, ToolContract};
use crate::cutter_geometry::{build_cutting_body, build_noncutting_bodies, dimensions};
use crate::volume_check::{boolean_op, measure_volume, CONSTRUCTION_HARMLESS_ALERTS};

pub struct MillingReplayResult {
    pub report: JsonMap<String, Value>,
    pub shape: TopoDS_Shape,
}

// py: lathe_cam/milling_sweep.py::boolean @ 98b1ce29f410
pub fn boolean(kind: &str, a: &TopoDS_Shape, b: &TopoDS_Shape) -> ScResult<TopoDS_Shape> {
    // Stock construction uses the existing construction policy; measurements of
    // protected-material intersections retain the stricter volume policy.
    let harmless = if matches!(kind, "cut" | "fuse") {
        Some(CONSTRUCTION_HARMLESS_ALERTS)
    } else {
        None
    };
    let result = boolean_op(kind, a, &[b], true, false, harmless)?;
    let reasons = &result.reasons;
    let measured = result
        .volume
        .as_ref()
        .and_then(|v| v.get("abs_mm3"))
        .and_then(Value::as_f64);
    // A tangent common can be a zero-volume shell OCC cannot orient. That is
    // not material overlap. A positive volume, or any other warning, still blocks.
    if kind == "common"
        && result.shape.is_some()
        && measured == Some(0.0)
        && reasons.len() == 1
        && reasons[0] == "boolean_warnings:BOPAlgo_AlertUnableToOrientTheShape"
    {
        return Ok(result.shape.unwrap());
    }
    if result.status != "resolved" || result.shape.is_none() {
        if matches!(kind, "fuse" | "cut" | "common") {
            if let Some(fallback) = crate::meridian_replay::planar_section_boolean(kind, a, b) {
                return Ok(fallback);
            }
        }
        return Err(ScError::ValueError(format!(
            "milling {kind} Boolean unresolved: {reasons:?}"
        )));
    }
    Ok(result.shape.unwrap())
}

// py: lathe_cam/milling_sweep.py::volume @ a23a546b9ae0
pub fn volume(shape: &TopoDS_Shape) -> ScResult<(f64, f64)> {
    let result = measure_volume(Some(shape))?;
    let unc = result.get("uncertainty_mm3").and_then(Value::as_f64);
    let neg = result
        .get("negative_solid_count")
        .and_then(Value::as_i64)
        .unwrap_or(0);
    if unc.is_none() || neg != 0 {
        return Err(ScError::ValueError("milling volume unresolved".to_string()));
    }
    let abs_mm3 = result
        .get("abs_mm3")
        .and_then(Value::as_f64)
        .ok_or_else(|| ScError::KeyError("abs_mm3".to_string()))?;
    Ok((abs_mm3, unc.unwrap()))
}

// py: lathe_cam/milling_sweep.py::sweep_cutter @ 09d214586171
pub fn sweep_cutter(
    tool: &ToolContract,
    start: [f64; 3],
    end: [f64; 3],
    axis: &[f64],
) -> ScResult<TopoDS_Shape> {
    if axis.len() != 3
        || !start
            .iter()
            .chain(end.iter())
            .chain(axis.iter())
            .all(|&v| finite_f64(v))
        || (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2] - 1.0).abs() > 1e-8
    {
        return Err(ScError::ValueError(
            "finite positions and unit tool axis required".to_string(),
        ));
    }
    let axis3 = [axis[0], axis[1], axis[2]];
    let d = dimensions(&tool.cutting);
    let body = build_cutting_body(tool, start, axis3)?;
    let delta = [end[0] - start[0], end[1] - start[1], end[2] - start[2]];
    let length = (delta[0] * delta[0] + delta[1] * delta[1] + delta[2] * delta[2]).sqrt();
    if length < 1e-12 {
        return Ok(body);
    }
    let axial = delta[0] * axis3[0] + delta[1] * axis3[1] + delta[2] * axis3[2];
    let perpendicular = (length * length - axial * axial).max(0.0).sqrt();
    let radius = d
        .get("radius_mm")
        .and_then(Value::as_f64)
        .ok_or_else(|| ScError::KeyError("radius_mm".to_string()))?;
    let length_mm = d
        .get("length_mm")
        .and_then(Value::as_f64)
        .ok_or_else(|| ScError::KeyError("length_mm".to_string()))?;
    if perpendicular < 1e-8 {
        let low = if axial < 0.0 { end } else { start };
        let dir = gp_Dir::new(axis3[0], axis3[1], axis3[2])
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        if tool.cutting.representation == "drill" {
            let point_angle_deg = d
                .get("point_angle_deg")
                .and_then(Value::as_f64)
                .ok_or_else(|| ScError::KeyError("point_angle_deg".to_string()))?;
            let tip = radius / (point_angle_deg / 2.0).to_radians().tan();
            let base = [
                low[0] + axis3[0] * tip,
                low[1] + axis3[1] * tip,
                low[2] + axis3[2] * tip,
            ];
            let ax2 = gp_Ax2::new(&gp_Pnt::new(base[0], base[1], base[2]), &dir)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let cylinder = BRepPrimAPI_MakeCylinder::new(&ax2, radius, length_mm - tip + length)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?
                .Shape()
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let low_body = build_cutting_body(tool, low, axis3)?;
            return boolean("fuse", &low_body, &cylinder);
        }
        let ax2 = gp_Ax2::new(&gp_Pnt::new(low[0], low[1], low[2]), &dir)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        return BRepPrimAPI_MakeCylinder::new(&ax2, radius, length_mm + length)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?
            .Shape()
            .map_err(|e| ScError::RuntimeError(e.to_string()));
    }
    if axial.abs() > 1e-8
        || !matches!(
            tool.cutting.representation.as_str(),
            "cylinder" | "flat_end_mill"
        )
    {
        return Err(ScError::ValueError(
            "sloped/rotating or lateral drill sweep is unsupported".to_string(),
        ));
    }
    let direction = [delta[0] / length, delta[1] / length, delta[2] / length];
    let normal = [
        axis3[1] * direction[2] - axis3[2] * direction[1],
        axis3[2] * direction[0] - axis3[0] * direction[2],
        axis3[0] * direction[1] - axis3[1] * direction[0],
    ];
    // A translated flat cylinder is exactly a capsule prism. Construct its
    // analytic boundary directly; overlapping cylinders/boxes leave artificial
    // Boolean seams precisely where a real pocket wall is tangent to the tool.
    let p = |base: [f64; 3], vector: [f64; 3], sign: f64| -> gp_Pnt {
        gp_Pnt::new(
            base[0] + sign * radius * vector[0],
            base[1] + sign * radius * vector[1],
            base[2] + sign * radius * vector[2],
        )
    };
    let a = p(start, normal, 1.0);
    let b = p(end, normal, 1.0);
    let c = p(end, normal, -1.0);
    let e = p(start, normal, -1.0);
    let mut wire = BRepBuilderAPI_MakeWire::new();
    let e1 = BRepBuilderAPI_MakeEdge::from_pnts(&a, &b)
        .map_err(|err| ScError::RuntimeError(err.to_string()))?
        .Edge()
        .map_err(|err| ScError::RuntimeError(err.to_string()))?;
    wire.Add(&e1)
        .map_err(|err| ScError::RuntimeError(err.to_string()))?;

    let arc1_curve = GC_MakeArcOfCircle::from_3pnts(&b, &p(end, direction, 1.0), &c)
        .map_err(|err| ScError::RuntimeError(err.to_string()))?
        .Value()
        .map_err(|err| ScError::RuntimeError(err.to_string()))?;
    let e2 = BRepBuilderAPI_MakeEdge::from_curve(&arc1_curve)
        .map_err(|err| ScError::RuntimeError(err.to_string()))?
        .Edge()
        .map_err(|err| ScError::RuntimeError(err.to_string()))?;
    wire.Add(&e2)
        .map_err(|err| ScError::RuntimeError(err.to_string()))?;

    let e3 = BRepBuilderAPI_MakeEdge::from_pnts(&c, &e)
        .map_err(|err| ScError::RuntimeError(err.to_string()))?
        .Edge()
        .map_err(|err| ScError::RuntimeError(err.to_string()))?;
    wire.Add(&e3)
        .map_err(|err| ScError::RuntimeError(err.to_string()))?;

    let arc2_curve = GC_MakeArcOfCircle::from_3pnts(&e, &p(start, direction, -1.0), &a)
        .map_err(|err| ScError::RuntimeError(err.to_string()))?
        .Value()
        .map_err(|err| ScError::RuntimeError(err.to_string()))?;
    let e4 = BRepBuilderAPI_MakeEdge::from_curve(&arc2_curve)
        .map_err(|err| ScError::RuntimeError(err.to_string()))?
        .Edge()
        .map_err(|err| ScError::RuntimeError(err.to_string()))?;
    wire.Add(&e4)
        .map_err(|err| ScError::RuntimeError(err.to_string()))?;

    let built_wire = wire
        .Wire()
        .map_err(|err| ScError::RuntimeError(err.to_string()))?;
    let face = BRepBuilderAPI_MakeFace::from_wire(&built_wire, false)
        .map_err(|err| ScError::RuntimeError(err.to_string()))?
        .Face()
        .map_err(|err| ScError::RuntimeError(err.to_string()))?;
    let vec = gp_Vec::new(
        axis3[0] * length_mm,
        axis3[1] * length_mm,
        axis3[2] * length_mm,
    );
    BRepPrimAPI_MakePrism::new(&face, &vec, false)
        .map_err(|err| ScError::RuntimeError(err.to_string()))?
        .Shape()
        .map_err(|err| ScError::RuntimeError(err.to_string()))
}

// py: lathe_cam/milling_sweep.py::check_noncutting_clearance @ 4acc001d3c66
pub fn check_noncutting_clearance(
    tool: &ToolContract,
    start: [f64; 3],
    end: [f64; 3],
    axis: [f64; 3],
    stock: &TopoDS_Shape,
    fixtures: &[&TopoDS_Shape],
) -> ScResult<JsonMap<String, Value>> {
    for body in build_noncutting_bodies(tool)? {
        let mut params = IndexMap::new();
        for k in ["radius_mm", "length_mm"] {
            let val = body
                .get(k)
                .cloned()
                .ok_or_else(|| ScError::KeyError(k.to_string()))?;
            params.insert(
                k.to_string(),
                declared(Some(val), Some("mm"), None, None, None),
            );
        }
        let desc = GeometryDescription {
            representation: "cylinder".to_string(),
            frame_id: tool.cutting.frame_id.clone(),
            parameters: params,
            artifact_ref: None,
        };
        let mut holder = tool.clone();
        holder.cutting = desc;
        let offset_mm = body
            .get("offset_mm")
            .and_then(Value::as_f64)
            .ok_or_else(|| ScError::KeyError("offset_mm".to_string()))?;
        let a = [
            start[0] + offset_mm * axis[0],
            start[1] + offset_mm * axis[1],
            start[2] + offset_mm * axis[2],
        ];
        let b = [
            end[0] + offset_mm * axis[0],
            end[1] + offset_mm * axis[1],
            end[2] + offset_mm * axis[2],
        ];
        let sweep = sweep_cutter(&holder, a, b, &axis)?;
        for obstacle in std::iter::once(stock).chain(fixtures.iter().copied()) {
            let common = boolean("common", &sweep, obstacle)?;
            let (v, e) = volume(&common)?;
            if v + e > 1e-6 {
                let mut out = JsonMap::new();
                out.insert("ok".to_string(), Value::Bool(false));
                out.insert(
                    "code".to_string(),
                    Value::String("noncutting_collision_or_uncertainty".to_string()),
                );
                return Ok(out);
            }
        }
    }
    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(true));
    Ok(out)
}

// py: lathe_cam/milling_sweep.py::replay @ 7adc37a66846
pub fn replay(
    stream: &MotionStream,
    stock: &TopoDS_Shape,
    tools: &IndexMap<String, ToolContract>,
    protected: Option<&TopoDS_Shape>,
    fixtures: &[&TopoDS_Shape],
) -> MillingReplayResult {
    let mut current = stock.clone();
    let mut position = stream.initial_position.clone();
    let mut history: Vec<JsonMap<String, Value>> = Vec::new();
    let mut locked = false;
    let mut driven = false;
    let mut _index: Option<Value> = None;
    let mut cleared_sweeps: BTreeSet<(String, [PyFloat; 3], ([PyFloat; 3], [PyFloat; 3]))> =
        BTreeSet::new();
    let mut current_event_id: Option<String> = None;

    let run = (|| -> ScResult<Option<JsonMap<String, Value>>> {
        if stream.current_identity()? != stream.content_sha256 {
            return Err(ScError::ValueError("motion identity changed".to_string()));
        }
        for event in &stream.events {
            current_event_id = Some(event.event_id.clone());
            if matches!(
                event.kind.as_str(),
                "spindle_lock"
                    | "spindle_unlock"
                    | "driven_tool_start"
                    | "driven_tool_stop"
                    | "index"
            ) {
                match event.kind.as_str() {
                    "spindle_lock" => locked = true,
                    "spindle_unlock" => {
                        if driven {
                            return Err(ScError::ValueError(
                                "cannot unlock work spindle with driven tool running".to_string(),
                            ));
                        }
                        locked = false;
                    }
                    "driven_tool_start" => {
                        if !locked {
                            return Err(ScError::ValueError(
                                "work spindle must be locked".to_string(),
                            ));
                        }
                        driven = true;
                    }
                    "driven_tool_stop" => driven = false,
                    _ => {
                        if locked || driven {
                            return Err(ScError::ValueError(
                                "indexing requires stopped tool and unlocked work spindle"
                                    .to_string(),
                            ));
                        }
                        let angle = event
                            .parameters
                            .get("angle_deg")
                            .ok_or_else(|| ScError::KeyError("angle_deg".to_string()))?;
                        _index = Some(angle.value.clone());
                    }
                }
                let mut h = JsonMap::new();
                h.insert(
                    "event_id".to_string(),
                    Value::String(event.event_id.clone()),
                );
                h.insert("status".to_string(), Value::String("passed".to_string()));
                history.push(h);
                continue;
            }
            if !matches!(event.kind.as_str(), "rapid" | "linear")
                || event.start != position
                || event.end.is_none()
            {
                return Err(ScError::ValueError(
                    "unsupported/discontinuous milling motion".to_string(),
                ));
            }
            let start_pt = event.start.as_ref().ok_or_else(|| {
                ScError::ValueError("unsupported/discontinuous milling motion".to_string())
            })?;
            let end_pt = event.end.as_ref().unwrap();
            let end_keys_ok = end_pt.linear_mm.len() == 3
                && end_pt.linear_mm.contains_key("X")
                && end_pt.linear_mm.contains_key("Y")
                && end_pt.linear_mm.contains_key("Z");
            if start_pt.frame_id != end_pt.frame_id || !end_keys_ok {
                return Err(ScError::ValueError(
                    "Cartesian original-frame milling motion required".to_string(),
                ));
            }
            let axis_arr = event
                .parameters
                .get("tool_axis")
                .ok_or_else(|| ScError::KeyError("tool_axis".to_string()))?
                .value
                .as_array()
                .ok_or_else(|| ScError::TypeError("tool_axis must be array".to_string()))?;
            if axis_arr.len() != 3 {
                return Err(ScError::ValueError(
                    "finite positions and unit tool axis required".to_string(),
                ));
            }
            let axis = [
                axis_arr[0]
                    .as_f64()
                    .ok_or_else(|| ScError::TypeError("axis must be numeric".to_string()))?,
                axis_arr[1]
                    .as_f64()
                    .ok_or_else(|| ScError::TypeError("axis must be numeric".to_string()))?,
                axis_arr[2]
                    .as_f64()
                    .ok_or_else(|| ScError::TypeError("axis must be numeric".to_string()))?,
            ];
            let get_xyz = |pt: &crate::cam_resources::MotionPoint| -> ScResult<[f64; 3]> {
                let x = pt
                    .linear_mm
                    .get("X")
                    .ok_or_else(|| ScError::KeyError("X".to_string()))?
                    .ok_or_else(|| ScError::TypeError("X must be float".to_string()))?;
                let y = pt
                    .linear_mm
                    .get("Y")
                    .ok_or_else(|| ScError::KeyError("Y".to_string()))?
                    .ok_or_else(|| ScError::TypeError("Y must be float".to_string()))?;
                let z = pt
                    .linear_mm
                    .get("Z")
                    .ok_or_else(|| ScError::KeyError("Z".to_string()))?
                    .ok_or_else(|| ScError::TypeError("Z must be float".to_string()))?;
                Ok([x, y, z])
            };
            let start = get_xyz(start_pt)?;
            let end = get_xyz(end_pt)?;
            let tool_id = event
                .tool_id
                .as_deref()
                .ok_or_else(|| ScError::KeyError("tool_id".to_string()))?;
            let tool = tools
                .get(tool_id)
                .ok_or_else(|| ScError::KeyError(tool_id.to_string()))?;
            let holder = check_noncutting_clearance(tool, start, end, axis, &current, fixtures)?;
            if !holder.get("ok").and_then(Value::as_bool).unwrap_or(false) {
                let mut out = JsonMap::new();
                out.insert("ok".to_string(), Value::Bool(false));
                out.insert("status".to_string(), Value::String("failed".to_string()));
                out.insert(
                    "issues".to_string(),
                    Value::Array(vec![Value::Object(holder)]),
                );
                return Ok(Some(out));
            }
            let sweep = sweep_cutter(tool, start, end, &axis)?;
            let mut obstacles: Vec<&TopoDS_Shape> = fixtures.to_vec();
            if event.kind == "rapid" {
                obstacles.push(&current);
            } else if let Some(prot) = protected {
                obstacles.push(prot);
            }
            for obstacle in obstacles {
                let common = boolean("common", obstacle, &sweep)?;
                let (v, e) = volume(&common)?;
                if v + e > 1e-6 {
                    let status = if v - e > 1e-6 { "failed" } else { "unresolved" };
                    let code = if event.kind == "rapid" {
                        "rapid_collision"
                    } else {
                        "protected_material_collision"
                    };
                    let mut issue = JsonMap::new();
                    issue.insert("code".to_string(), Value::String(code.to_string()));
                    let mut out = JsonMap::new();
                    out.insert("ok".to_string(), Value::Bool(false));
                    out.insert("status".to_string(), Value::String(status.to_string()));
                    out.insert(
                        "issues".to_string(),
                        Value::Array(vec![Value::Object(issue)]),
                    );
                    return Ok(Some(out));
                }
            }
            if event.kind == "linear" {
                let feed_ok = event.feed.mode == "per_minute"
                    && event.feed.value.is_some_and(|v| finite_f64(v) && v > 0.0);
                if !locked || !driven || !feed_ok {
                    return Err(ScError::ValueError(
                        "milling spindle/lock/feed state invalid".to_string(),
                    ));
                }
                // Linear translation occupancy is direction independent. A
                // previously subtracted identical occupancy stays empty under
                // monotone removal; this is a lineage proof, not a tolerance.
                let s_key = [PyFloat(start[0]), PyFloat(start[1]), PyFloat(start[2])];
                let e_key = [PyFloat(end[0]), PyFloat(end[1]), PyFloat(end[2])];
                let pair = if s_key <= e_key {
                    (s_key, e_key)
                } else {
                    (e_key, s_key)
                };
                let signature = (
                    tool_id.to_string(),
                    [PyFloat(axis[0]), PyFloat(axis[1]), PyFloat(axis[2])],
                    pair,
                );
                if !cleared_sweeps.contains(&signature) {
                    current = boolean("cut", &current, &sweep)?;
                    cleared_sweeps.insert(signature);
                }
            }
            position = event.end.clone();
            let mut h = JsonMap::new();
            h.insert(
                "event_id".to_string(),
                Value::String(event.event_id.clone()),
            );
            h.insert("status".to_string(), Value::String("passed".to_string()));
            history.push(h);
        }
        if driven {
            return Err(ScError::ValueError("driven tool left running".to_string()));
        }
        Ok(None)
    })();

    match run {
        Ok(Some(early)) => MillingReplayResult {
            report: early,
            shape: current,
        },
        Ok(None) => {
            let mut out = JsonMap::new();
            out.insert("ok".to_string(), Value::Bool(true));
            out.insert("status".to_string(), Value::String("passed".to_string()));
            out.insert("issues".to_string(), Value::Array(Vec::new()));
            out.insert(
                "events".to_string(),
                Value::Array(history.into_iter().map(Value::Object).collect()),
            );
            out.insert(
                "scope".to_string(),
                Value::String("finite_cylinder_or_axial_drill_exact_linear_sweeps".to_string()),
            );
            out.insert("physical_machine_ready".to_string(), Value::Bool(false));
            MillingReplayResult {
                report: out,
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
                Value::String("milling_replay_unresolved".to_string()),
            );
            issue.insert(
                "event_id".to_string(),
                match current_event_id {
                    Some(id) => Value::String(id),
                    None => Value::Null,
                },
            );
            issue.insert("detail".to_string(), Value::String(detail));
            let mut out = JsonMap::new();
            out.insert("ok".to_string(), Value::Bool(false));
            out.insert(
                "status".to_string(),
                Value::String("unresolved".to_string()),
            );
            out.insert(
                "issues".to_string(),
                Value::Array(vec![Value::Object(issue)]),
            );
            out.insert(
                "events".to_string(),
                Value::Array(history.into_iter().map(Value::Object).collect()),
            );
            MillingReplayResult {
                report: out,
                shape: current,
            }
        }
    }
}
