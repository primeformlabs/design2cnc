//! Frame validation and explicit coordinate conversion; never applied to CAM paths.
//! Ported 1:1 from `lathe_cam/frame_contracts.py`.

use sc_py::{IndexMap, IndexSet, JsonMap, ScError, ScResult, Value};

use crate::cam_resources::{finite, finite_f64, finite_opt, FrameContract, MotionPoint};

// py: lathe_cam/frame_contracts.py::radius_from_diameter @ 103643aeee32
pub fn radius_from_diameter(value: f64) -> ScResult<f64> {
    if !finite_f64(value) {
        return Err(ScError::ValueError(
            "Finite diameter in mm required".to_string(),
        ));
    }
    Ok(value / 2.0) // Preserve sign, including parting moves beyond centre.
}

// py: lathe_cam/frame_contracts.py::diameter_from_radius @ c24c39aa65e0
pub fn diameter_from_radius(value: f64) -> ScResult<f64> {
    if !finite_f64(value) {
        return Err(ScError::ValueError(
            "Finite radius in mm required".to_string(),
        ));
    }
    Ok(value * 2.0)
}

// py: lathe_cam/frame_contracts.py::rigid_matrix_valid @ f0091b50bff9
pub fn rigid_matrix_valid(matrix: Option<&[Vec<f64>]>) -> bool {
    let Some(matrix) = matrix else {
        return false;
    };
    if matrix.len() != 4 || matrix.iter().any(|row| row.len() != 4) {
        return false;
    }
    if !matrix.iter().all(|row| row.iter().all(|&v| finite_f64(v))) {
        return false;
    }
    let last_expected = [0.0, 0.0, 0.0, 1.0];
    if matrix[3]
        .iter()
        .zip(last_expected.iter())
        .any(|(&a, &b)| (a - b).abs() > 1e-9)
    {
        return false;
    }
    let r = &matrix[..3];
    for i in 0..3 {
        for j in 0..3 {
            let dot = (0..3).map(|k| r[i][k] * r[j][k]).sum::<f64>();
            let target = if i == j { 1.0 } else { 0.0 };
            if (dot - target).abs() > 1e-9 {
                return false;
            }
        }
    }
    let det = r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1])
        - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0])
        + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0]);
    (det - 1.0).abs() <= 1e-9
}

// py: lathe_cam/frame_contracts.py::validate_frames @ 01aec437fa88
pub fn validate_frames(frames: &[FrameContract]) -> Vec<JsonMap<String, Value>> {
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    let mut by_id: IndexMap<&str, &FrameContract> = IndexMap::new();
    for f in frames {
        by_id.insert(f.frame_id.as_str(), f);
    }
    if by_id.len() != frames.len() {
        let mut issue = JsonMap::new();
        issue.insert(
            "code".to_string(),
            Value::String("duplicate_frame_id".to_string()),
        );
        issues.push(issue);
    }
    for f in frames {
        if f.linear_unit != "mm" || f.angular_unit != "deg" {
            let mut issue = JsonMap::new();
            issue.insert(
                "code".to_string(),
                Value::String("unsupported_frame_units".to_string()),
            );
            issue.insert("frame_id".to_string(), Value::String(f.frame_id.clone()));
            issues.push(issue);
        }
        if let Some(pid) = f.parent_id.as_deref() {
            if !pid.is_empty() && !by_id.contains_key(pid) {
                let mut issue = JsonMap::new();
                issue.insert(
                    "code".to_string(),
                    Value::String("unknown_parent_frame".to_string()),
                );
                issue.insert("frame_id".to_string(), Value::String(f.frame_id.clone()));
                issues.push(issue);
            }
        }
        if let Some(rel) = f.to_parent.as_ref() {
            if rel.kind == "rigid_3d" && !rigid_matrix_valid(rel.matrix.as_deref()) {
                let mut issue = JsonMap::new();
                issue.insert(
                    "code".to_string(),
                    Value::String("invalid_rigid_transform".to_string()),
                );
                issue.insert("frame_id".to_string(), Value::String(f.frame_id.clone()));
                issues.push(issue);
            }
        }
        let mut seen: IndexSet<&str> = IndexSet::new();
        seen.insert(f.frame_id.as_str());
        let mut parent = f.parent_id.as_deref();
        while let Some(pid) = parent {
            let Some(pframe) = by_id.get(pid) else {
                break;
            };
            if seen.contains(pid) {
                let mut issue = JsonMap::new();
                issue.insert("code".to_string(), Value::String("frame_cycle".to_string()));
                issue.insert("frame_id".to_string(), Value::String(f.frame_id.clone()));
                issues.push(issue);
                break;
            }
            seen.insert(pid);
            parent = pframe.parent_id.as_deref();
        }
    }
    issues
}

// py: lathe_cam/frame_contracts.py::transform_cartesian_to_parent @ 180c1582310f
pub fn transform_cartesian_to_parent(
    point: &MotionPoint,
    frame: &FrameContract,
) -> ScResult<MotionPoint> {
    let relation = frame.to_parent.as_ref();
    if point.frame_id != frame.frame_id {
        return Err(ScError::ValueError(
            "Point is not in the source frame; transformation may already be applied".to_string(),
        ));
    }
    let parent_id = frame.parent_id.as_deref().filter(|s| !s.is_empty());
    let valid_frame = frame.coordinate_system == "cartesian"
        && parent_id.is_some()
        && relation.is_some_and(|r| {
            r.kind == "rigid_3d" && r.state == "declared" && rigid_matrix_valid(r.matrix.as_deref())
        })
        && frame.linear_unit == "mm"
        && frame.angular_unit == "deg";
    if !valid_frame {
        return Err(ScError::ValueError(
            "Declared rigid Cartesian frame required".to_string(),
        ));
    }
    let has_xyz = point.linear_mm.len() == 3
        && point.linear_mm.contains_key("X")
        && point.linear_mm.contains_key("Y")
        && point.linear_mm.contains_key("Z")
        && point.linear_mm.values().all(|&v| finite_opt(v));
    if !has_xyz {
        return Err(ScError::ValueError(
            "Complete finite Cartesian XYZ position required".to_string(),
        ));
    }
    if !point.rotary_deg.is_empty() || point.spindle_phase_deg.is_some() {
        return Err(ScError::ValueError(
            "Rotary/phase transformation requires an explicit kinematic mapping".to_string(),
        ));
    }
    let xyz = [
        point.linear_mm["X"].unwrap(),
        point.linear_mm["Y"].unwrap(),
        point.linear_mm["Z"].unwrap(),
    ];
    let matrix = relation.unwrap().matrix.as_ref().unwrap();
    let mut end = IndexMap::new();
    for (i, axis_name) in ["X", "Y", "Z"].iter().enumerate() {
        let coord = (0..3).map(|k| matrix[i][k] * xyz[k]).sum::<f64>() + matrix[i][3];
        end.insert((*axis_name).to_string(), Some(coord));
    }
    Ok(MotionPoint {
        frame_id: parent_id.unwrap().to_string(),
        linear_mm: end,
        rotary_deg: IndexMap::new(),
        spindle_phase_deg: None,
    })
}

// py: lathe_cam/frame_contracts.py::map_axial_setup_point @ bdfcdc98c78d
pub fn map_axial_setup_point(point: &MotionPoint, frame: &FrameContract) -> ScResult<MotionPoint> {
    let relation = frame.to_parent.as_ref();
    if point.frame_id != frame.frame_id {
        return Err(ScError::ValueError(
            "Point must be in the unapplied setup frame".to_string(),
        ));
    }
    let parent_id = frame.parent_id.as_deref().filter(|s| !s.is_empty());
    let valid_relation = relation.is_some_and(|r| r.kind == "axial_setup" && r.state == "declared")
        && parent_id.is_some()
        && frame.linear_unit == "mm"
        && frame.angular_unit == "deg";
    if !valid_relation {
        return Err(ScError::ValueError(
            "Declared axial setup relation required".to_string(),
        ));
    }
    let rel = relation.unwrap();
    let sign = rel.parameters.get("z_sign");
    let origin = rel.parameters.get("origin_z_mm");
    let sign_val = sign.and_then(|s| s.value.as_f64());
    let origin_valid = origin.is_some_and(|o| finite(&o.value));
    if sign.is_none()
        || origin.is_none()
        || !matches!(sign_val, Some(v) if v == -1.0 || v == 1.0)
        || !origin_valid
    {
        return Err(ScError::ValueError(
            "Unknown axial setup parameters".to_string(),
        ));
    }
    let has_rz = point.linear_mm.len() == 2
        && point.linear_mm.contains_key("R")
        && point.linear_mm.contains_key("Z")
        && point.linear_mm.values().all(|&v| finite_opt(v));
    if !has_rz {
        return Err(ScError::ValueError("Finite R/Z point required".to_string()));
    }
    if !point.rotary_deg.is_empty() || point.spindle_phase_deg.is_some() {
        return Err(ScError::ValueError(
            "Axial reversal does not establish spindle phase or rotary kinematics".to_string(),
        ));
    }
    let origin_z = origin.unwrap().value.as_f64().unwrap();
    let z_sign = sign_val.unwrap();
    let mut linear_mm = IndexMap::new();
    linear_mm.insert("R".to_string(), point.linear_mm["R"]);
    linear_mm.insert(
        "Z".to_string(),
        Some(origin_z + z_sign * point.linear_mm["Z"].unwrap()),
    );
    Ok(MotionPoint {
        frame_id: parent_id.unwrap().to_string(),
        linear_mm,
        rotary_deg: IndexMap::new(),
        spindle_phase_deg: None,
    })
}
