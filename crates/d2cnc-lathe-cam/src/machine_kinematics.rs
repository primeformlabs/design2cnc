//! Explicit bounded Cartesian/indexed kinematics; unknown axes never default on.
//! Ported 1:1 from `lathe_cam/machine_kinematics.py`.

use std::f64::consts::PI;

use sc_py::{py_format, IndexMap, JsonMap, PyFormatValue, ScError, ScResult, Value};

use crate::cam_resources::{
    finite, finite_f64, FrameContract, MachineAxis, MachineContract, MotionPoint, MotionStream,
    ToolContract,
};
use crate::frame_contracts::transform_cartesian_to_parent;
use crate::machine_capabilities::evaluate_machine_support;
use crate::tooling::known;
use crate::turning_arcs::{angle_splits, arc_geometry};

fn spindle_vec3(spindle: &JsonMap<String, Value>, key: &str) -> ScResult<[f64; 3]> {
    let arr = spindle
        .get(key)
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError(key.to_string()))?;
    if arr.len() < 3 {
        return Err(ScError::IndexError(format!("spindle.{key} length < 3")));
    }
    Ok([
        arr[0]
            .as_f64()
            .ok_or_else(|| ScError::TypeError(format!("spindle.{key}[0] must be float")))?,
        arr[1]
            .as_f64()
            .ok_or_else(|| ScError::TypeError(format!("spindle.{key}[1] must be float")))?,
        arr[2]
            .as_f64()
            .ok_or_else(|| ScError::TypeError(format!("spindle.{key}[2] must be float")))?,
    ])
}

// py: lathe_cam/machine_kinematics.py::solve_axes @ 70151ca80b11
pub fn solve_axes(
    machine: &MachineContract,
    point: &MotionPoint,
    frame: &FrameContract,
    index_deg: Option<f64>,
) -> ScResult<IndexMap<String, f64>> {
    if !known(Some(&machine.kinematics)) {
        return Err(ScError::ValueError(
            "machine kinematics unknown".to_string(),
        ));
    }
    let cfg = machine
        .kinematics
        .value
        .as_object()
        .ok_or_else(|| ScError::ValueError("unsupported declared kinematics".to_string()))?;
    let placed = transform_cartesian_to_parent(point, frame)?;
    let mut xyz: IndexMap<String, f64> = IndexMap::new();
    for (k, v) in &placed.linear_mm {
        let val = v.ok_or_else(|| ScError::ValueError("axis_limits_unresolved".to_string()))?;
        xyz.insert(k.clone(), val);
    }
    let kin_type = cfg.get("type").and_then(Value::as_str);
    if kin_type == Some("indexed_z") {
        let req = vec![
            "indexed_c_axis".to_string(),
            "live_tool_spindle".to_string(),
        ];
        let support = evaluate_machine_support(Some(machine), &req);
        let sup_ok = support.get("ok").and_then(Value::as_bool).unwrap_or(false);
        let Some(idx_deg) = index_deg.filter(|&v| finite_f64(v)) else {
            return Err(ScError::ValueError(
                "indexed spindle capabilities unknown or unsupported".to_string(),
            ));
        };
        if !sup_ok {
            return Err(ScError::ValueError(
                "indexed spindle capabilities unknown or unsupported".to_string(),
            ));
        }
        let c = idx_deg.to_radians();
        let x = *xyz
            .get("X")
            .ok_or_else(|| ScError::KeyError("X".to_string()))?;
        let y = *xyz
            .get("Y")
            .ok_or_else(|| ScError::KeyError("Y".to_string()))?;
        xyz.insert("X".to_string(), x * c.cos() - y * c.sin());
        xyz.insert("Y".to_string(), x * c.sin() + y * c.cos());
        if !machine.axes.iter().any(|a| a.name == "Y") {
            if xyz["Y"].abs() > 1e-7 {
                return Err(ScError::ValueError(
                    "Y motion required but axis unavailable".to_string(),
                ));
            }
            xyz.shift_remove("Y");
        }
        xyz.insert("C".to_string(), idx_deg);
    } else if kin_type != Some("cartesian") {
        return Err(ScError::ValueError(
            "unsupported declared kinematics".to_string(),
        ));
    }
    let check = validate_axis_motion(machine, &xyz);
    if !check.get("ok").and_then(Value::as_bool).unwrap_or(false) {
        let issues = check
            .get("issues")
            .cloned()
            .unwrap_or_else(|| Value::Array(Vec::new()));
        return Err(ScError::ValueError(sc_py::py_repr(&issues)));
    }
    Ok(xyz)
}

// py: lathe_cam/machine_kinematics.py::validate_axis_motion @ 8c1b2d7bcd9f
pub fn validate_axis_motion(
    machine: &MachineContract,
    axes: &IndexMap<String, f64>,
) -> JsonMap<String, Value> {
    let mut by_name: IndexMap<&str, &MachineAxis> = IndexMap::new();
    for a in &machine.axes {
        by_name.insert(a.name.as_str(), a);
    }
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    for (name, &value) in axes {
        let axis = by_name.get(name.as_str()).copied();
        let Some(axis) = axis else {
            let mut item = JsonMap::new();
            item.insert(
                "code".to_string(),
                Value::String("axis_unavailable".to_string()),
            );
            item.insert("axis".to_string(), Value::String(name.clone()));
            issues.push(item);
            continue;
        };
        if !finite_f64(value) || !known(Some(&axis.minimum)) || !known(Some(&axis.maximum)) {
            let mut item = JsonMap::new();
            item.insert(
                "code".to_string(),
                Value::String("axis_limits_unresolved".to_string()),
            );
            item.insert("axis".to_string(), Value::String(name.clone()));
            issues.push(item);
        } else if !finite(&axis.minimum.value)
            || !finite(&axis.maximum.value)
            || !(axis.minimum.value.as_f64().unwrap() <= value
                && value <= axis.maximum.value.as_f64().unwrap())
        {
            let mut item = JsonMap::new();
            item.insert(
                "code".to_string(),
                Value::String("axis_travel_exceeded".to_string()),
            );
            item.insert("axis".to_string(), Value::String(name.clone()));
            issues.push(item);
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

// py: lathe_cam/machine_kinematics.py::solve_turning_axes @ a2dffd93aa44
pub fn solve_turning_axes(
    machine: &MachineContract,
    point: &MotionPoint,
    spindle: Option<&JsonMap<String, Value>>,
    work_frame: Option<&FrameContract>,
) -> ScResult<IndexMap<String, f64>> {
    // Map meridian motion through a declared spindle/work placement.
    let keys_ok = point.linear_mm.len() == 2
        && point.linear_mm.contains_key("R")
        && point.linear_mm.contains_key("Z");
    if !known(Some(&machine.kinematics)) || !keys_ok {
        return Err(ScError::ValueError(
            "turning machine/frame kinematics unknown".to_string(),
        ));
    }
    let cfg = machine.kinematics.value.as_object().ok_or_else(|| {
        ScError::ValueError("turning machine/frame kinematics unknown".to_string())
    })?;
    let r =
        point.linear_mm["R"].ok_or_else(|| ScError::TypeError("R must be float".to_string()))?;
    let z =
        point.linear_mm["Z"].ok_or_else(|| ScError::TypeError("Z must be float".to_string()))?;
    if cfg.get("type").and_then(Value::as_str) == Some("turning_rz") {
        let x_mode = cfg.get("x_mode").and_then(Value::as_str);
        let z_sign = cfg.get("z_sign").and_then(Value::as_i64);
        if !matches!(x_mode, Some("radius" | "diameter")) || !matches!(z_sign, Some(-1 | 1)) {
            return Err(ScError::ValueError(
                "turning machine axis conventions unknown".to_string(),
            ));
        }
        let z_origin_val = cfg.get("z_origin_mm");
        if !z_origin_val.is_some_and(finite) {
            return Err(ScError::ValueError(
                "machine Z registration unknown".to_string(),
            ));
        }
        let z_origin = z_origin_val.unwrap().as_f64().unwrap();
        let mut axes = IndexMap::new();
        axes.insert(
            "X".to_string(),
            r * if x_mode == Some("diameter") { 2.0 } else { 1.0 },
        );
        axes.insert("Z".to_string(), z_origin + (z_sign.unwrap() as f64) * z);
        let check = validate_axis_motion(machine, &axes);
        if !check.get("ok").and_then(Value::as_bool).unwrap_or(false) {
            let issues = check
                .get("issues")
                .cloned()
                .unwrap_or_else(|| Value::Array(Vec::new()));
            return Err(ScError::ValueError(sc_py::py_repr(&issues)));
        }
        return Ok(axes);
    }
    let Some(work_frame) = work_frame else {
        return Err(ScError::ValueError(
            "Cartesian spindle placement unknown".to_string(),
        ));
    };
    let spindle = spindle
        .ok_or_else(|| ScError::ValueError("Cartesian spindle placement unknown".to_string()))?;
    let origin = spindle_vec3(spindle, "origin")?;
    let axis = spindle_vec3(spindle, "axis")?;
    let radial = spindle_vec3(spindle, "radial")?;
    let mut linear = IndexMap::new();
    for (i, label) in ["X", "Y", "Z"].iter().enumerate() {
        linear.insert(
            (*label).to_string(),
            Some(origin[i] + axis[i] * z + radial[i] * r),
        );
    }
    let cart_pt = MotionPoint {
        frame_id: work_frame.frame_id.clone(),
        linear_mm: linear,
        rotary_deg: IndexMap::new(),
        spindle_phase_deg: None,
    };
    solve_axes(machine, &cart_pt, work_frame, Some(0.0))
}

// py: lathe_cam/machine_kinematics.py::validate_turning_motion @ 24490c20db85
pub fn validate_turning_motion(
    machine: &MachineContract,
    stream: &MotionStream,
    spindle: Option<&JsonMap<String, Value>>,
    work_frame: Option<&FrameContract>,
    tools: Option<&IndexMap<String, ToolContract>>,
) -> ScResult<()> {
    // Check endpoints and the directed arc extrema in each machine axis.
    //
    // Meridian-to-machine placement is affine. An axis on a circle has the form
    // constant + radius*(az*cos(theta) + ar*sin(theta)); its extrema occur at
    // atan2(ar,az) and the opposite angle. Use the same declared placement as the
    // point solver, including Cartesian spindle/work-frame rotations.
    let initial = stream.initial_position.as_ref().ok_or_else(|| {
        ScError::ValueError("turning machine/frame kinematics unknown".to_string())
    })?;
    solve_turning_axes(machine, initial, spindle, work_frame)?;

    let drill_carriage = |point: &MotionPoint, tool_id: Option<&str>| -> ScResult<()> {
        let Some(tid) = tool_id else {
            return Ok(());
        };
        let Some(tool) = tools.and_then(|m| m.get(tid)) else {
            return Ok(());
        };
        if tool.role.as_deref() != Some("drill") {
            return Ok(());
        }
        let native = tool.source.restore()?;
        let has_basis = native
            .as_object()
            .and_then(|m| m.get("iso_assembly"))
            .and_then(Value::as_object)
            .and_then(|m| m.get("drill_depth_basis"))
            .is_some_and(|v| !v.is_null() && v != &Value::Bool(false));
        if !has_basis {
            return Ok(());
        }
        let projection = tool.mounting.get("projection_mm");
        let asm_label = tool.assembly_id.as_deref().unwrap_or("None");
        if !known(projection)
            || !projection.is_some_and(|p| finite(&p.value))
            || projection
                .and_then(|p| p.value.as_f64())
                .is_none_or(|v| v <= 0.0)
        {
            return Err(ScError::ValueError(format!(
                "Drill {asm_label} projection is unknown"
            )));
        }
        let proj_val = projection.unwrap().value.as_f64().unwrap();
        let mut carriage = point.clone();
        let z_val = point
            .linear_mm
            .get("Z")
            .copied()
            .flatten()
            .ok_or_else(|| ScError::KeyError("Z".to_string()))?;
        carriage
            .linear_mm
            .insert("Z".to_string(), Some(z_val + proj_val));
        if let Err(exc) = solve_turning_axes(machine, &carriage, spindle, work_frame) {
            let exc_str = match &exc {
                ScError::ValueError(m) => m.clone(),
                other => other.to_string(),
            };
            let proj_fmt = py_format("g", PyFormatValue::Float(proj_val))
                .unwrap_or_else(|_| proj_val.to_string());
            return Err(ScError::ValueError(format!(
                "Drill {asm_label} with {proj_fmt} mm projection exceeds carriage travel: {exc_str}"
            )));
        }
        Ok(())
    };

    let mut angles: Option<Vec<f64>> = None;
    for event in &stream.events {
        if let Some(ref start) = event.start {
            drill_carriage(start, event.tool_id.as_deref())?;
        }
        if matches!(event.kind.as_str(), "arc_cw" | "arc_ccw") {
            if angles.is_none() {
                let projections: Vec<(f64, f64)> = if machine
                    .kinematics
                    .value
                    .as_object()
                    .and_then(|m| m.get("type"))
                    .and_then(Value::as_str)
                    == Some("turning_rz")
                {
                    vec![(1.0, 0.0), (0.0, 1.0)]
                } else {
                    // The first point solver validates this rigid frame. Transform
                    // basis vectors directly so large translations cannot cancel
                    // the small direction coefficients used for the extrema.
                    let matrix = work_frame
                        .and_then(|wf| wf.to_parent.as_ref())
                        .and_then(|rel| rel.matrix.as_ref())
                        .ok_or_else(|| {
                            ScError::ValueError("Cartesian spindle placement unknown".to_string())
                        })?;
                    let sp = spindle.ok_or_else(|| {
                        ScError::ValueError("Cartesian spindle placement unknown".to_string())
                    })?;
                    let sp_axis = spindle_vec3(sp, "axis")?;
                    let sp_radial = spindle_vec3(sp, "radial")?;
                    (0..3)
                        .map(|i| {
                            let az = (0..3).map(|k| matrix[i][k] * sp_axis[k]).sum::<f64>();
                            let ar = (0..3).map(|k| matrix[i][k] * sp_radial[k]).sum::<f64>();
                            (az, ar)
                        })
                        .collect()
                };
                let mut angs = Vec::new();
                for (az, ar) in projections {
                    if sc_py::py_hypot(az, ar) > 0.0 {
                        let theta = ar.atan2(az);
                        angs.push(theta);
                        angs.push(theta + PI);
                    }
                }
                angles = Some(angs);
            }
            let (center, radius, start, sweep) = arc_geometry(event)?;
            let splits = angle_splits(start, sweep, angles.as_deref().unwrap_or(&[]))?;
            if splits.len() > 2 {
                let start_pt = event
                    .start
                    .as_ref()
                    .ok_or_else(|| ScError::ValueError("event.start is None".to_string()))?;
                for &t in &splits[1..splits.len() - 1] {
                    let theta = start + sweep * t;
                    let mut pt = start_pt.clone();
                    let mut m = IndexMap::new();
                    m.insert("Z".to_string(), Some(center.0 + radius * theta.cos()));
                    m.insert("R".to_string(), Some(center.1 + radius * theta.sin()));
                    pt.linear_mm = m;
                    solve_turning_axes(machine, &pt, spindle, work_frame)?;
                }
            }
        }
        if let Some(ref end) = event.end {
            solve_turning_axes(machine, end, spindle, work_frame)?;
            drill_carriage(end, event.tool_id.as_deref())?;
        }
    }
    Ok(())
}
