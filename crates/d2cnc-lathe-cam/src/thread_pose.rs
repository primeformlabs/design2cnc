//! Interpolant cutter pose versus tangent-prism envelope. Not a finishing certificate.
//! Ported 1:1 from `lathe_cam/thread_pose.py`.

use sc_occ::gp::{gp_Pnt, gp_Vec};
use sc_occ::BRep::BRep_Builder;
use sc_occ::BRepBuilderAPI::BRepBuilderAPI_MakeFace;
use sc_occ::BRepCheck::BRepCheck_Analyzer;
use sc_occ::BRepClass3d::BRepClass3d_SolidClassifier;
use sc_occ::BRepOffsetAPI::BRepOffsetAPI_ThruSections;
use sc_occ::BRepPrimAPI::BRepPrimAPI_MakePrism;
use sc_occ::TopAbs::TopAbs_State;
use sc_occ::TopoDS::{TopoDS_Compound, TopoDS_Face, TopoDS_Shape};
use sc_py::{py_format, JsonMap, PyFormatValue, ScError, ScResult, Value};

use crate::thread_sweep::{_subdivisions, wire};

fn format_g(value: f64) -> String {
    py_format("g", PyFormatValue::Float(value)).unwrap_or_else(|_| format!("{value}"))
}

// py: lathe_cam/thread_pose.py::interpolant_pose @ e2e95e3ac615
pub fn interpolant_pose(a: [f64; 3], b: [f64; 3], t: f64) -> [f64; 3] {
    [
        a[0] + (b[0] - a[0]) * t,
        a[1] + (b[1] - a[1]) * t,
        a[2] + (b[2] - a[2]) * t,
    ]
}

// py: lathe_cam/thread_pose.py::tangent_prism_shoulder_lag_mm @ 838862aa4978
pub fn tangent_prism_shoulder_lag_mm(
    _nose_radius_mm: f64,
    profile_height_mm: f64,
    dtheta_deg: f64,
) -> f64 {
    // In-plane lag of the outer vertex under a nose-tangent prism.
    // A true helix displaces a point at radius R by R*dθ. The prism uses the nose
    // radius for every vertex, so height * dθ is missing at the shoulder.
    profile_height_mm.abs() * dtheta_deg.to_radians().abs()
}

// py: lathe_cam/thread_pose.py::interpolant_section @ 6d7c03a9d118
pub fn interpolant_section(profile: &[(f64, f64)], pose: [f64; 3]) -> ScResult<TopoDS_Face> {
    // Actual cutter polygon in 3-D at one path interpolant. A face, not a solid.
    let [z, r, ang] = pose;
    let theta = ang.to_radians();
    let pts: Vec<[f64; 3]> = profile
        .iter()
        .map(|&(dz, dr)| [(r + dr) * theta.cos(), (r + dr) * theta.sin(), z + dz])
        .collect();
    let w = wire(&pts)?;
    let mut mk = BRepBuilderAPI_MakeFace::from_wire(&w, false)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    mk.Face().map_err(|e| ScError::RuntimeError(e.to_string()))
}

// py: lathe_cam/thread_pose.py::tangent_prism_envelope @ 0b6c1e49499b
pub fn tangent_prism_envelope(
    profile: &[(f64, f64)],
    pose: [f64; 3],
    lead_mm: f64,
    dtheta_deg: f64,
) -> ScResult<TopoDS_Shape> {
    // Linear extrusion along the nose helix tangent. Conservative/wrong envelope.
    // This is not the physical cutter solid: outer vertices do not travel on their
    // own helix. Overlap of this envelope with original does not establish
    // interpolant-cutter penetration.
    let [_z, r, ang] = pose;
    let theta = ang.to_radians();
    let dth = dtheta_deg.to_radians();
    let face = interpolant_section(profile, pose)?;
    let vec = gp_Vec::new(
        -r * theta.sin() * dth,
        r * theta.cos() * dth,
        lead_mm * dtheta_deg / 360.0,
    );
    let mut prism = BRepPrimAPI_MakePrism::new(&face, &vec, false)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    prism
        .Shape()
        .map_err(|e| ScError::RuntimeError(e.to_string()))
}

// py: lathe_cam/thread_pose.py::interpolant_cell @ ba520fa13e7d
pub fn interpolant_cell(
    profile: &[(f64, f64)],
    a: [f64; 3],
    b: [f64; 3],
) -> ScResult<TopoDS_Shape> {
    // Ruled occupancy of the interpolant cutter between two poses.
    // Exactly two sections: the profile vertices at a and at b, in profile order.
    // This is not a multi-section ThruSections of the whole helical step and not a
    // nose-tangent prism.
    let max_diff = a
        .iter()
        .zip(b.iter())
        .map(|(&x, &y)| (x - y).abs())
        .fold(0.0_f64, f64::max);
    if max_diff < 1e-15 {
        return Err(ScError::ValueError(
            "Interpolant occupancy cell needs distinct poses".to_string(),
        ));
    }
    let mut loft = BRepOffsetAPI_ThruSections::new(true, true, 1e-7);
    loft.CheckCompatibility(false);
    for pose in [a, b] {
        let [z, r, ang] = pose;
        let theta = ang.to_radians();
        if profile.iter().any(|&(_dz, dr)| r + dr <= 0.0) {
            return Err(ScError::ValueError(
                "Tool crosses axis; unsupported signed-radius solid sweep".to_string(),
            ));
        }
        let pts: Vec<[f64; 3]> = profile
            .iter()
            .map(|&(dz, dr)| [(r + dr) * theta.cos(), (r + dr) * theta.sin(), z + dz])
            .collect();
        let w = wire(&pts)?;
        loft.AddWire(&w)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    }
    loft.Build()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    if !loft.IsDone() {
        return Err(ScError::ValueError(
            "Interpolant occupancy cell loft invalid".to_string(),
        ));
    }
    let shape = loft
        .Shape()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    if !BRepCheck_Analyzer::new(&shape)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?
        .IsValid()
    {
        return Err(ScError::ValueError(
            "Interpolant occupancy cell loft invalid".to_string(),
        ));
    }
    Ok(shape)
}

// py: lathe_cam/thread_pose.py::interpolant_occupancy_cells @ 1cb5d1d59666
pub fn interpolant_occupancy_cells(
    profile: &[(f64, f64)],
    a: [f64; 3],
    b: [f64; 3],
    step_deg: f64,
    max_span_deg: Option<f64>,
) -> ScResult<Vec<TopoDS_Shape>> {
    // Interpolant cells covering a→b. Cell span follows the same subdivision as screw_sweep.
    let span = (b[2] - a[2]).abs();
    if let Some(limit) = max_span_deg {
        if span > limit + 1e-8 {
            return Err(ScError::ValueError(format!(
                "Thread sweep span {} deg exceeds limit {} deg before loft construction",
                format_g(span),
                format_g(limit),
            )));
        }
    }
    if profile.is_empty() {
        return Err(ScError::ValueError(
            "Empty cutter profile cannot form interpolant occupancy".to_string(),
        ));
    }
    let n = _subdivisions(b[2] - a[2], step_deg)?;
    let mut cells = Vec::with_capacity(n);
    for i in 0..n {
        let p0 = interpolant_pose(a, b, (i as f64) / (n as f64));
        let p1 = interpolant_pose(a, b, ((i + 1) as f64) / (n as f64));
        cells.push(interpolant_cell(profile, p0, p1)?);
    }
    Ok(cells)
}

// py: lathe_cam/thread_pose.py::interpolant_occupancy @ ce8d13638c38
pub fn interpolant_occupancy(
    profile: &[(f64, f64)],
    a: [f64; 3],
    b: [f64; 3],
    step_deg: f64,
    max_span_deg: Option<f64>,
) -> ScResult<TopoDS_Shape> {
    // Bounded production occupancy solid of the interpolant cutter over one helical step.
    // Each cell carries the cutter vertices at its interpolant endpoints. The result
    // is one solid when the step is a single cell, otherwise a compound of those
    // cells. It is not a dense multi-hundred-section ThruSections loft.
    let mut cells = interpolant_occupancy_cells(profile, a, b, step_deg, max_span_deg)?;
    if cells.len() == 1 {
        return Ok(cells.remove(0));
    }
    let mut compound = TopoDS_Compound::new();
    let builder = BRep_Builder::new();
    builder
        .MakeCompound(&mut compound)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    for cell in &cells {
        builder
            .Add(&mut compound, cell)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    }
    Ok(compound)
}

// py: lathe_cam/thread_pose.py::interpolant_micro_loft @ 413c9a233b15
pub fn interpolant_micro_loft(
    profile: &[(f64, f64)],
    a: [f64; 3],
    b: [f64; 3],
    step_deg: f64,
) -> ScResult<TopoDS_Shape> {
    // Ruled interpolant of two nearby poses. Same cells as production occupancy.
    let span = (b[2] - a[2]).abs();
    interpolant_occupancy(profile, a, b, step_deg, Some((2.0_f64).max(span + 1e-9)))
}

// py: lathe_cam/thread_pose.py::interpolant_vertices @ e1af840b2a66
pub fn interpolant_vertices(profile: &[(f64, f64)], pose: [f64; 3]) -> Vec<[f64; 3]> {
    let [z, r, ang] = pose;
    let theta = ang.to_radians();
    profile
        .iter()
        .map(|&(dz, dr)| [(r + dr) * theta.cos(), (r + dr) * theta.sin(), z + dz])
        .collect()
}

// py: lathe_cam/thread_pose.py::classify_interpolant_vertices @ 4edaec2db1e2
pub fn classify_interpolant_vertices(
    profile: &[(f64, f64)],
    pose: [f64; 3],
    solid: &TopoDS_Shape,
    tol: f64,
) -> ScResult<JsonMap<String, Value>> {
    // Instantaneous cutter occupancy. Face vertices, not the tangent prism.
    let mut classifier = BRepClass3d_SolidClassifier::new(solid)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let mut rows: Vec<Value> = Vec::new();
    let mut interior: i64 = 0;
    let mut on_boundary: i64 = 0;
    for (xyz, &zr) in interpolant_vertices(profile, pose)
        .into_iter()
        .zip(profile.iter())
    {
        classifier
            .Perform(&gp_Pnt::new(xyz[0], xyz[1], xyz[2]), tol)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let state = classifier.State();
        let label = match state {
            TopAbs_State::TopAbs_IN => "in".to_string(),
            TopAbs_State::TopAbs_ON => "on".to_string(),
            TopAbs_State::TopAbs_OUT => "out".to_string(),
            other => (other as i32).to_string(),
        };
        let mut row = JsonMap::new();
        row.insert(
            "zr_mm".to_string(),
            Value::Array(vec![Value::from(zr.0), Value::from(zr.1)]),
        );
        row.insert(
            "xyz_mm".to_string(),
            Value::Array(vec![
                Value::from(xyz[0]),
                Value::from(xyz[1]),
                Value::from(xyz[2]),
            ]),
        );
        row.insert("state".to_string(), Value::String(label));
        rows.push(Value::Object(row));
        if state == TopAbs_State::TopAbs_IN {
            interior += 1;
        } else if state == TopAbs_State::TopAbs_ON {
            on_boundary += 1;
        }
    }
    let mut out = JsonMap::new();
    out.insert("vertices".to_string(), Value::Array(rows));
    out.insert("interior_count".to_string(), Value::from(interior));
    out.insert("on_boundary_count".to_string(), Value::from(on_boundary));
    out.insert(
        "interpolant_is_physical_cutter_section".to_string(),
        Value::Bool(true),
    );
    out.insert(
        "interior_vertices_establish_pose_penetration".to_string(),
        Value::Bool(interior > 0),
    );
    Ok(out)
}

// py: lathe_cam/thread_pose.py::prism_envelope_disclaimer @ 64ed75371b59
pub fn prism_envelope_disclaimer(
    profile_height_mm: f64,
    nose_radius_mm: f64,
    dtheta_deg: f64,
) -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    out.insert(
        "kind".to_string(),
        Value::String("tangent_prism_envelope".to_string()),
    );
    out.insert("is_physical_cutter_solid".to_string(), Value::Bool(false));
    out.insert(
        "overlap_establishes_interpolant_penetration".to_string(),
        Value::Bool(false),
    );
    out.insert(
        "shoulder_lag_mm".to_string(),
        Value::from(tangent_prism_shoulder_lag_mm(
            nose_radius_mm,
            profile_height_mm,
            dtheta_deg,
        )),
    );
    out.insert(
        "note".to_string(),
        Value::String(
            "Linear extrusion along the nose helix tangent. Outer vertices do not travel on their own helix. Envelope overlap alone is not penetration of the interpolant cutter."
                .to_string(),
        ),
    );
    out
}
