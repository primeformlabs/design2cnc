//! Indexed holes and bounded 2.5D raster/slot paths in common Cartesian motion.
//! Ported 1:1 from `lathe_cam/milling_strategies.py`.

use sc_py::{py_ceil, IndexMap, JsonMap, ScError, ScResult, Value};

use crate::cam_resources::{
    declared, finite, finite_f64, DeclaredValue, FeedContract, MachineContract, MotionEvent,
    MotionPoint, MotionStream, SourceRecord, ToolContract,
};
use crate::cutter_geometry::dimensions;
use crate::machine_capabilities::evaluate_machine_support;
use crate::teaching_replay::hull;

fn point_from_value(v: &Value) -> ScResult<[f64; 3]> {
    let arr = v
        .as_array()
        .ok_or_else(|| ScError::TypeError("point must be a sequence of 3 numbers".to_string()))?;
    if arr.len() != 3 {
        return Err(ScError::ValueError(
            "point must have 3 coordinates".to_string(),
        ));
    }
    let mut out = [0.0; 3];
    for (i, item) in arr.iter().enumerate() {
        out[i] = item
            .as_f64()
            .ok_or_else(|| ScError::TypeError("coordinate must be numeric".to_string()))?;
    }
    Ok(out)
}

// py: lathe_cam/milling_strategies.py::_normalize @ f7ad200a500a
pub fn _normalize(axis: &[f64]) -> ScResult<[f64; 3]> {
    if axis.len() != 3 || !axis.iter().all(|&v| finite_f64(v)) {
        return Err(ScError::ValueError("finite tool axis required".to_string()));
    }
    let n = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt();
    if n <= 0.0 {
        return Err(ScError::ValueError(
            "nonzero tool axis required".to_string(),
        ));
    }
    Ok([axis[0] / n, axis[1] / n, axis[2] / n])
}

// py: lathe_cam/milling_strategies.py::source_boundary_uv @ 32a7efb2dc6d
pub fn source_boundary_uv(
    boundary: &JsonMap<String, Value>,
    origin: [f64; 3],
    u: [f64; 3],
    v: [f64; 3],
    tool: &ToolContract,
) -> ScResult<Vec<(f64, f64)>> {
    // Keep tool-radius corner arcs analytic instead of offsetting tiny chords.
    //
    // For a tangent rounded polygon whose corner radius equals the cutter, offset
    // straight walls meet at the exact corner centre. The finite cutter supplies the
    // arc. Other curves retain their declared approximation and final STEP gate.
    let uv = |p: [f64; 3]| -> (f64, f64) {
        let su = (0..3).map(|i| (p[i] - origin[i]) * u[i]).sum::<f64>();
        let sv = (0..3).map(|i| (p[i] - origin[i]) * v[i]).sum::<f64>();
        (su, sv)
    };
    let edges: Vec<&JsonMap<String, Value>> = boundary
        .get("edges")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(Value::as_object).collect())
        .unwrap_or_default();
    let arcs: Vec<&JsonMap<String, Value>> = edges
        .iter()
        .copied()
        .filter(|e| e.get("kind").and_then(Value::as_str) == Some("arc"))
        .collect();
    let dims = dimensions(&tool.cutting);
    let radius = dims.get("radius_mm").and_then(Value::as_f64);
    let lines: Vec<&JsonMap<String, Value>> = edges
        .iter()
        .copied()
        .filter(|e| e.get("kind").and_then(Value::as_str) == Some("line"))
        .collect();

    if !arcs.is_empty() && lines.len() >= 3 {
        let radius = radius.ok_or_else(|| {
            ScError::TypeError(
                "unsupported operand type(s) for -: 'float' and 'NoneType'".to_string(),
            )
        })?;
        let mut all_match = true;
        for e in &arcs {
            let er = e
                .get("radius_mm")
                .and_then(Value::as_f64)
                .ok_or_else(|| ScError::KeyError("radius_mm".to_string()))?;
            if (er - radius).abs() >= 1e-9 {
                all_match = false;
                break;
            }
        }
        if all_match {
            let mut corners: Vec<(f64, f64)> = Vec::new();
            let n = lines.len();
            for i in 0..n {
                let first = lines[i];
                let second = lines[(i + 1) % n];
                let fpts = first
                    .get("points")
                    .and_then(Value::as_array)
                    .ok_or_else(|| ScError::KeyError("points".to_string()))?;
                let spts = second
                    .get("points")
                    .and_then(Value::as_array)
                    .ok_or_else(|| ScError::KeyError("points".to_string()))?;
                let a = uv(point_from_value(&fpts[0])?);
                let b = uv(point_from_value(&fpts[fpts.len() - 1])?);
                let c = uv(point_from_value(&spts[0])?);
                let d = uv(point_from_value(&spts[spts.len() - 1])?);
                let (dx, dy) = (b.0 - a.0, b.1 - a.1);
                let (ex, ey) = (d.0 - c.0, d.1 - c.1);
                let determinant = dx * ey - dy * ex;
                if determinant.abs() < 1e-12 {
                    continue;
                }
                let t = ((c.0 - a.0) * ey - (c.1 - a.1) * ex) / determinant;
                corners.push((a.0 + t * dx, a.1 + t * dy));
            }
            if corners.len() >= 3 {
                return Ok(corners);
            }
        }
    }

    let bpts = boundary
        .get("points")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("points".to_string()))?;
    let mut out = Vec::with_capacity(bpts.len());
    for p in bpts {
        out.push(uv(point_from_value(p)?));
    }
    Ok(out)
}

// py: lathe_cam/milling_strategies.py::_stream @ fa3cda4145ba
pub fn _stream(
    paths: &[(String, [f64; 3])],
    tool: &ToolContract,
    operation: &str,
    setup_id: &str,
    initial: [f64; 3],
    axis: &[f64],
    feed: f64,
    rpm: f64,
    index_deg: f64,
    frame_id: &str,
    machine: Option<&MachineContract>,
) -> ScResult<MotionStream> {
    let required = vec![
        "live_tool_spindle".to_string(),
        "indexed_c_axis".to_string(),
    ];
    let support = evaluate_machine_support(machine, &required);
    if !support.get("ok").and_then(Value::as_bool).unwrap_or(false) {
        return Err(ScError::ValueError(
            "selected machine lacks declared milling/index capabilities; secondary machine required"
                .to_string(),
        ));
    }
    if !finite_f64(feed) || feed <= 0.0 || !finite_f64(rpm) || rpm <= 0.0 || !finite_f64(index_deg)
    {
        return Err(ScError::ValueError(
            "explicit finite milling cutting data required".to_string(),
        ));
    }
    let axis = _normalize(axis)?;
    let point = |p: &[f64]| -> ScResult<MotionPoint> {
        if p.len() != 3 || !p.iter().all(|&v| finite_f64(v)) {
            return Err(ScError::ValueError(
                "finite XYZ position required".to_string(),
            ));
        }
        let mut linear = IndexMap::new();
        linear.insert("X".to_string(), Some(p[0]));
        linear.insert("Y".to_string(), Some(p[1]));
        linear.insert("Z".to_string(), Some(p[2]));
        Ok(MotionPoint {
            frame_id: frame_id.to_string(),
            linear_mm: linear,
            rotary_deg: IndexMap::new(),
            spindle_phase_deg: None,
        })
    };
    let mut position = point(&initial)?;
    let mut events: Vec<MotionEvent> = Vec::new();
    let mut params: IndexMap<String, DeclaredValue> = IndexMap::new();
    params.insert(
        "tool_axis".to_string(),
        declared(
            Some(Value::Array(
                axis.iter().copied().map(Value::from).collect(),
            )),
            None,
            None,
            None,
            None,
        ),
    );
    params.insert(
        "angle_deg".to_string(),
        declared(Some(Value::from(index_deg)), Some("deg"), None, None, None),
    );
    params.insert(
        "direction".to_string(),
        declared(Some(Value::from(1_i64)), None, None, None, None),
    );

    let push_state = |events: &mut Vec<MotionEvent>, kind: &str| {
        events.push(MotionEvent {
            event_id: format!("{operation}:{}", events.len()),
            kind: kind.to_string(),
            operation_id: Some(operation.to_string()),
            tool_id: Some(tool.tool_id.clone()),
            setup_id: Some(setup_id.to_string()),
            start: None,
            end: None,
            feed: FeedContract::default(),
            spindle_rpm: Some(rpm),
            synchronization: None,
            reference_point: "unresolved".to_string(),
            compensation: DeclaredValue::default(),
            arc_center_offset_mm: IndexMap::new(),
            plane: None,
            requirement_ids: Vec::new(),
            source_path: String::new(),
            native_kind: None,
            parameters: params.clone(),
        });
    };
    push_state(&mut events, "spindle_unlock");
    push_state(&mut events, "index");
    push_state(&mut events, "spindle_lock");
    push_state(&mut events, "driven_tool_start");

    let ref_point = match &tool.reference_point.value {
        Value::String(s) => s.clone(),
        Value::Null => "unresolved".to_string(),
        other => other.to_string(),
    };
    for (kind, p) in paths {
        let end = point(p)?;
        if end == position {
            continue;
        }
        events.push(MotionEvent {
            event_id: format!("{operation}:{}", events.len()),
            kind: kind.clone(),
            operation_id: Some(operation.to_string()),
            tool_id: Some(tool.tool_id.clone()),
            setup_id: Some(setup_id.to_string()),
            start: Some(position),
            end: Some(end.clone()),
            feed: FeedContract {
                mode: "per_minute".to_string(),
                value: Some(feed),
                unit: Some("mm/min".to_string()),
            },
            spindle_rpm: Some(rpm),
            synchronization: None,
            reference_point: ref_point.clone(),
            compensation: DeclaredValue::default(),
            arc_center_offset_mm: IndexMap::new(),
            plane: None,
            requirement_ids: Vec::new(),
            source_path: String::new(),
            native_kind: None,
            parameters: params.clone(),
        });
        position = end;
    }
    push_state(&mut events, "driven_tool_stop");

    let mut src_obj = JsonMap::new();
    src_obj.insert(
        "paths".to_string(),
        Value::Array(
            paths
                .iter()
                .map(|(k, p)| {
                    Value::Array(vec![
                        Value::String(k.clone()),
                        Value::Array(p.iter().copied().map(Value::from).collect()),
                    ])
                })
                .collect(),
        ),
    );
    src_obj.insert(
        "axis".to_string(),
        Value::Array(axis.iter().copied().map(Value::from).collect()),
    );
    src_obj.insert("index_deg".to_string(), Value::from(index_deg));
    src_obj.insert("feed".to_string(), Value::from(feed));
    src_obj.insert("rpm".to_string(), Value::from(rpm));
    let source = SourceRecord::capture(&Value::Object(src_obj), "milling_strategies");

    let mut stream = MotionStream {
        stream_id: format!("{operation}:motion"),
        events,
        source,
        native_convention: "canonical_xyz".to_string(),
        initial_position: Some(point(&initial)?),
        offset_applications: 0,
        limitations: Vec::new(),
        content_sha256: String::new(),
    };
    stream.seal()?;
    Ok(stream)
}

// py: lathe_cam/milling_strategies.py::plan_indexed_drilling @ c6da692b524e
#[allow(clippy::too_many_arguments)]
pub fn plan_indexed_drilling(
    entry: [f64; 3],
    full_diameter_depth_mm: f64,
    axis: &[f64],
    safe_distance_mm: f64,
    peck_mm: f64,
    tool: &ToolContract,
    operation: &str,
    setup_id: &str,
    machine: Option<&MachineContract>,
    feed: f64,
    rpm: f64,
    index_deg: f64,
    frame_id: &str,
) -> ScResult<MotionStream> {
    let axis = _normalize(axis)?;
    let d = dimensions(&tool.cutting);
    if tool.cutting.representation != "drill" {
        return Err(ScError::ValueError("finite drill required".to_string()));
    }
    let radius_val = d.get("radius_mm");
    let angle_val = d.get("point_angle_deg");
    let radius = radius_val.filter(|v| finite(v)).and_then(Value::as_f64);
    let angle = angle_val.filter(|v| finite(v)).and_then(Value::as_f64);
    let (Some(radius), Some(angle)) = (radius, angle) else {
        return Err(ScError::ValueError(
            "drill point/radius unknown".to_string(),
        ));
    };
    if radius <= 0.0 || !(0.0 < angle && angle < 180.0) {
        return Err(ScError::ValueError(
            "drill point/radius unknown".to_string(),
        ));
    }
    if ![full_diameter_depth_mm, safe_distance_mm, peck_mm]
        .iter()
        .all(|&v| finite_f64(v) && v > 0.0)
    {
        return Err(ScError::ValueError(
            "explicit positive drill depth, clearance and peck required".to_string(),
        ));
    }
    let tip = radius / (angle / 2.0).to_radians().tan();
    let total = full_diameter_depth_mm + tip;
    let length_mm = d
        .get("length_mm")
        .filter(|v| finite(v))
        .and_then(Value::as_f64);
    if length_mm.is_none_or(|len| total > len) {
        return Err(ScError::ValueError(
            "drill reach exceeded; pecking does not extend reach".to_string(),
        ));
    }
    let safe = [
        entry[0] + axis[0] * safe_distance_mm,
        entry[1] + axis[1] * safe_distance_mm,
        entry[2] + axis[2] * safe_distance_mm,
    ];
    let mut paths: Vec<(String, [f64; 3])> = Vec::new();
    let n_pecks = py_ceil(total / peck_mm)? as usize;
    for j in 1..=n_pecks {
        let depth = total.min((j as f64) * peck_mm);
        let end = [
            entry[0] - axis[0] * depth,
            entry[1] - axis[1] * depth,
            entry[2] - axis[2] * depth,
        ];
        paths.push(("linear".to_string(), end));
        paths.push(("linear".to_string(), safe));
    }
    _stream(
        &paths, tool, operation, setup_id, safe, &axis, feed, rpm, index_deg, frame_id, machine,
    )
}

// py: lathe_cam/milling_strategies.py::plan_face_slot_pocket @ 9802b2edd4c5
#[allow(clippy::too_many_arguments)]
pub fn plan_face_slot_pocket(
    boundary_uv: &[(f64, f64)],
    origin: [f64; 3],
    axis: &[f64],
    u_direction: &[f64],
    depth_mm: f64,
    safe_distance_mm: f64,
    stepdown_mm: f64,
    stepover_mm: f64,
    tool: &ToolContract,
    operation: &str,
    setup_id: &str,
    machine: Option<&MachineContract>,
    feed: f64,
    rpm: f64,
    index_deg: f64,
    frame_id: &str,
    kind: &str,
) -> ScResult<MotionStream> {
    // Convex 2.5D boundaries; round-tool corner residuals are retained by replay.
    let axis = _normalize(axis)?;
    let u = _normalize(u_direction)?;
    if (axis[0] * u[0] + axis[1] * u[1] + axis[2] * u[2]).abs() > 1e-8 {
        return Err(ScError::ValueError(
            "milling basis not orthogonal".to_string(),
        ));
    }
    let v = [
        axis[1] * u[2] - axis[2] * u[1],
        axis[2] * u[0] - axis[0] * u[2],
        axis[0] * u[1] - axis[1] * u[0],
    ];
    let d = dimensions(&tool.cutting);
    let radius = d
        .get("radius_mm")
        .filter(|val| finite(val))
        .and_then(Value::as_f64);
    let Some(radius) = radius.filter(|&r| {
        matches!(
            tool.cutting.representation.as_str(),
            "flat_end_mill" | "cylinder"
        ) && r > 0.0
    }) else {
        return Err(ScError::ValueError(
            "finite flat-end milling tool required".to_string(),
        ));
    };
    if ![depth_mm, safe_distance_mm, stepdown_mm, stepover_mm]
        .iter()
        .all(|&x| finite_f64(x) && x > 0.0)
        || stepover_mm > 2.0 * radius
    {
        return Err(ScError::ValueError(
            "invalid depth/stepover/clearance".to_string(),
        ));
    }
    let length_mm = d
        .get("length_mm")
        .filter(|val| finite(val))
        .and_then(Value::as_f64);
    if length_mm.is_none_or(|len| depth_mm > len) {
        return Err(ScError::ValueError("cutting reach exceeded".to_string()));
    }
    let pts: Vec<(f64, f64)> = boundary_uv.to_vec();
    if pts.len() < 3 || pts.iter().any(|&(x, y)| !finite_f64(x) || !finite_f64(y)) {
        return Err(ScError::ValueError("finite boundary required".to_string()));
    }
    let convex = hull(&pts);
    let area = |ps: &[(f64, f64)]| -> f64 {
        let n = ps.len();
        if n == 0 {
            return 0.0;
        }
        let s: f64 = (0..n)
            .map(|i| {
                let a = ps[i];
                let b = ps[(i + 1) % n];
                a.0 * b.1 - a.1 * b.0
            })
            .sum();
        s.abs() / 2.0
    };
    if (area(&pts) - area(&convex)).abs() > 1e-8 {
        return Err(ScError::ValueError(
            "concave pocket requires qualified decomposition".to_string(),
        ));
    }
    if !matches!(
        kind,
        "pocket" | "slot" | "keyway" | "flat" | "contour" | "rest"
    ) {
        return Err(ScError::ValueError(
            "unsupported milling strategy".to_string(),
        ));
    }

    // Erode the convex boundary by the finite cutter radius using halfplanes.
    let mut constraints: Vec<(f64, f64, f64)> = Vec::with_capacity(convex.len());
    let offset_radius = if kind == "flat" { 0.0 } else { radius };
    let nc = convex.len();
    for i in 0..nc {
        let a = convex[i];
        let b = convex[(i + 1) % nc];
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let length = sc_py::py_hypot(dx, dy);
        let (nx, ny) = (-dy / length, dx / length);
        constraints.push((nx, ny, nx * a.0 + ny * a.1 + offset_radius));
    }

    let ymin = pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min) + offset_radius;
    let ymax = pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max) - offset_radius;
    if ymin > ymax {
        return Err(ScError::ValueError(
            "cutter too wide for milling boundary".to_string(),
        ));
    }

    let mut lanes: Vec<[(f64, f64); 2]> = Vec::new();
    let count = 1_usize.max(py_ceil((ymax - ymin) / stepover_mm)? as usize);
    for j in 0..=count {
        let y = ymin + (ymax - ymin) * (j as f64) / (count as f64);
        let (mut lo, mut hi) = (f64::NEG_INFINITY, f64::INFINITY);
        for &(nx, ny, c) in &constraints {
            if nx.abs() < 1e-12 {
                if ny * y < c - 1e-9 {
                    lo = 1.0;
                    hi = 0.0;
                    break;
                }
            } else if nx > 0.0 {
                lo = lo.max((c - ny * y) / nx);
            } else {
                hi = hi.min((c - ny * y) / nx);
            }
        }
        if lo <= hi && (lo + hi).is_finite() {
            lanes.push([(lo, y), (hi, y)]);
        }
    }
    if lanes.is_empty() {
        return Err(ScError::ValueError(
            "no accessible cutter-centre region".to_string(),
        ));
    }

    let mut corners: Vec<(f64, f64)> = Vec::new();
    for (i, &(a, b, c)) in constraints.iter().enumerate() {
        for &(d_c, e, f) in &constraints[i + 1..] {
            let determinant = a * e - b * d_c;
            if determinant.abs() < 1e-12 {
                continue;
            }
            let p = (
                (c * e - b * f) / determinant,
                (a * f - c * d_c) / determinant,
            );
            if constraints
                .iter()
                .all(|&(nx, ny, limit)| nx * p.0 + ny * p.1 >= limit - 1e-9)
                && corners
                    .iter()
                    .all(|&q| sc_py::py_hypot(p.0 - q.0, p.1 - q.1) > 1e-8)
            {
                corners.push(p);
            }
        }
    }
    let centre_boundary = if corners.len() >= 3 {
        hull(&corners)
    } else {
        Vec::new()
    };

    let xyz = |uv_pt: (f64, f64), h: f64| -> [f64; 3] {
        [
            origin[0] + u[0] * uv_pt.0 + v[0] * uv_pt.1 + axis[0] * h,
            origin[1] + u[1] * uv_pt.0 + v[1] * uv_pt.1 + axis[1] * h,
            origin[2] + u[2] * uv_pt.0 + v[2] * uv_pt.1 + axis[2] * h,
        ]
    };

    let initial = xyz(lanes[0][0], safe_distance_mm);
    let mut paths: Vec<(String, [f64; 3])> = Vec::new();
    let n_levels = py_ceil(depth_mm / stepdown_mm)? as usize;
    for k in 1..=n_levels {
        let depth = depth_mm.min((k as f64) * stepdown_mm);
        for (j, lane) in lanes.iter().enumerate() {
            let (a, b) = if j % 2 == 0 {
                (lane[0], lane[1])
            } else {
                (lane[1], lane[0])
            };
            paths.push(("rapid".to_string(), xyz(a, safe_distance_mm)));
            paths.push(("linear".to_string(), xyz(a, -depth)));
            paths.push(("linear".to_string(), xyz(b, -depth)));
            paths.push(("linear".to_string(), xyz(b, safe_distance_mm)));
        }
        if !centre_boundary.is_empty() {
            // A finishing boundary pass removes side-wall raster scallops;
            // finite corner radii remain real geometry, checked against STEP.
            let p = centre_boundary[0];
            paths.push(("rapid".to_string(), xyz(p, safe_distance_mm)));
            paths.push(("linear".to_string(), xyz(p, -depth)));
            for &pt in centre_boundary[1..]
                .iter()
                .chain(centre_boundary[..1].iter())
            {
                paths.push(("linear".to_string(), xyz(pt, -depth)));
            }
            paths.push((
                "linear".to_string(),
                xyz(centre_boundary[0], safe_distance_mm),
            ));
        }
    }
    paths.push(("rapid".to_string(), initial));
    _stream(
        &paths, tool, operation, setup_id, initial, &axis, feed, rpm, index_deg, frame_id, machine,
    )
}

// py: lathe_cam/milling_strategies.py::plan_rotary_contour @ d76c2b04960e
pub fn plan_rotary_contour() -> JsonMap<String, Value> {
    let mut issue = JsonMap::new();
    issue.insert(
        "code".to_string(),
        Value::String("continuous_rotary_cutter_sweep_not_qualified".to_string()),
    );
    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(false));
    out.insert(
        "status".to_string(),
        Value::String("unsupported".to_string()),
    );
    out.insert(
        "required_capabilities".to_string(),
        Value::Array(vec![
            Value::String("continuous_c_axis".to_string()),
            Value::String("live_tool_spindle".to_string()),
        ]),
    );
    out.insert(
        "issues".to_string(),
        Value::Array(vec![Value::Object(issue)]),
    );
    out.insert("physical_machine_ready".to_string(), Value::Bool(false));
    out
}
