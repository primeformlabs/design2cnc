//! Declared cutter as a binormal pipe along its cylindrical helix.
//!
//! OCC 7.7 has no helix curve and no helicoid. The exact helix is a line on a
//! cylinder. ``BuildCurve3d`` replaces that line with a B-spline, and
//! ``BRepOffsetAPI_MakePipeShell`` sweeps the meridional polygon with the spindle
//! axis held as the binormal. The polygon keeps its tip flat and flank
//! orientation. The spine-edge tolerance is OCC's upper bound on the B-spline
//! versus that exact helix. ``ErrorOnSurface`` is the sweep approximation error.
//! Their sum is the distance budget. The possible volume is that budget times an
//! upper bound on the swept surface area, plus a second-order edge term. A missing
//! budget or a volume outside the 1e-6 mm³ gate does not yield a cutting solid.
//! Ported 1:1 from `lathe_cam/helical_sweep.py`.

use std::f64::consts::PI;

use sc_occ::gp::{gp_Ax3, gp_Dir, gp_Dir2d, gp_Pnt, gp_Pnt2d};
use sc_occ::BRep::BRep_Tool;
use sc_occ::BRepBuilderAPI::{
    BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeWire,
};
use sc_occ::BRepCheck::BRepCheck_Analyzer;
use sc_occ::BRepLib::breplib;
use sc_occ::BRepOffsetAPI::BRepOffsetAPI_MakePipeShell;
use sc_occ::Geom::Geom_CylindricalSurface;
use sc_occ::Geom2d::{Geom2d_Line, Geom2d_TrimmedCurve};
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{JsonMap, ScError, ScResult, Value};

use crate::helical_contact::contact_status;
use crate::volume_check::ACCEPTANCE_MM3;

#[derive(Clone)]
pub struct HelicalSweepBound {
    pub data: JsonMap<String, Value>,
    pub shape: Option<TopoDS_Shape>,
}

impl HelicalSweepBound {
    pub fn within_volume_gate(&self) -> bool {
        self.data
            .get("within_volume_gate")
            .and_then(Value::as_bool)
            .unwrap_or(false)
    }

    pub fn possible_volume_mm3(&self) -> Option<f64> {
        self.data.get("possible_volume_mm3").and_then(Value::as_f64)
    }
}

// py: lathe_cam/helical_sweep.py::swept_cutter @ a949c5ff9674
pub fn swept_cutter(
    polygon: &[(f64, f64)],
    start: &[f64],
    end: &[f64],
    tolerance: f64,
) -> HelicalSweepBound {
    let failed = _unresolved(contact_status);
    if polygon.len() < 3 || start.len() != 3 || end.len() != 3 {
        return failed("declared_cutter_motion_unresolved");
    }
    if !polygon.iter().all(|&(a, b)| a.is_finite() && b.is_finite()) {
        return failed("declared_cutter_motion_unresolved");
    }
    if !start.iter().all(|v| v.is_finite())
        || !end.iter().all(|v| v.is_finite())
        || !tolerance.is_finite()
        || tolerance <= 0.0
    {
        return failed("declared_cutter_motion_unresolved");
    }
    if (start[1] - end[1]).abs() > 1e-9 {
        return failed("cylindrical_helix_radius_changed");
    }
    let radius = start[1];
    if radius <= 0.0 || polygon.iter().any(|point| radius + point.1 <= 1e-9) {
        return failed("helical_sweep_crosses_axis");
    }
    if !_convex(polygon) {
        return failed("declared_cutter_motion_unresolved");
    }
    let span = (end[2] - start[2]).to_radians();
    let dz = end[0] - start[0];
    if sc_py::py_hypot(span, dz) <= 1e-15 {
        return failed("declared_cutter_motion_unresolved");
    }
    let (shape, spine_tolerance, surface_error) = match _pipe(
        polygon, radius, start[0], start[2], end[0], end[2], tolerance,
    ) {
        Ok(v) => v,
        Err(_) => return failed("helical_sweep_unresolved"),
    };
    if !spine_tolerance.is_finite()
        || spine_tolerance < 0.0
        || !surface_error.is_finite()
        || surface_error < 0.0
    {
        return failed("continuous_helical_error_bound_unknown");
    }
    let distance = spine_tolerance + surface_error;
    let n = polygon.len();
    let mut perimeter = 0.0;
    let mut area2 = 0.0;
    for i in 0..n {
        let a = polygon[i];
        let b = polygon[(i + 1) % n];
        perimeter += sc_py::py_hypot(b.0 - a.0, b.1 - a.1);
        area2 += a.0 * b.1 - a.1 * b.0;
    }
    let section = area2.abs() / 2.0;
    let reach = polygon
        .iter()
        .map(|point| (radius + point.1).abs())
        .fold(0.0_f64, f64::max);
    let path = sc_py::py_hypot(reach * span.abs(), dz.abs());
    let area = perimeter * path + 2.0 * section;
    let possible = area * distance + PI * perimeter * path * distance * distance;
    let mut data = contact_status(Some(distance), Some(possible));
    let within_gate = data
        .get("within_volume_gate")
        .and_then(Value::as_bool)
        .unwrap_or(false);
    data.insert(
        "continuous_error_bound_mm".to_string(),
        Value::from(distance),
    );
    data.insert("possible_volume_mm3".to_string(), Value::from(possible));
    data.insert(
        "spine_tolerance_mm".to_string(),
        Value::from(spine_tolerance),
    );
    data.insert("surface_error_mm".to_string(), Value::from(surface_error));
    HelicalSweepBound {
        data,
        shape: if within_gate { Some(shape) } else { None },
    }
}

// py: lathe_cam/helical_sweep.py::helical_pipe_intervals @ 4f1d61a3bfe0
pub fn helical_pipe_intervals(
    polygon: &[(f64, f64)],
    start: &[f64],
    end: &[f64],
    tolerance: f64,
) -> Vec<HelicalSweepBound> {
    let whole = swept_cutter(polygon, start, end, tolerance);
    if whole.within_volume_gate() && whole.shape.is_some() {
        return vec![_interval(whole, start, end)];
    }
    if start.len() != 3 || end.len() != 3 {
        return vec![_interval(whole, start, end)];
    }
    let middle = [
        (start[0] + end[0]) / 2.0,
        (start[1] + end[1]) / 2.0,
        (start[2] + end[2]) / 2.0,
    ];
    let max_delta = middle
        .iter()
        .zip(start.iter())
        .map(|(&value, &origin)| (value - origin).abs())
        .fold(0.0_f64, f64::max);
    if max_delta <= 1e-15 {
        return vec![_interval(whole, start, end)];
    }
    let first = swept_cutter(polygon, start, &middle, tolerance);
    let second = swept_cutter(polygon, &middle, end, tolerance);
    let v1 = first.possible_volume_mm3();
    let v2 = second.possible_volume_mm3();
    if first.shape.is_none()
        || second.shape.is_none()
        || v1.is_none()
        || v2.is_none()
        || (v1.unwrap() + v2.unwrap()) > ACCEPTANCE_MM3
    {
        return vec![_interval(whole, start, end)];
    }
    vec![
        _interval(first, start, &middle),
        _interval(second, &middle, end),
    ]
}

// py: lathe_cam/helical_sweep.py::holder_separation @ a3368b9e1900
pub fn holder_separation(
    polygon: &[(f64, f64)],
    start: &[f64],
    end: &[f64],
    tolerance: f64,
) -> HelicalSweepBound {
    let failed = _unresolved(contact_status);
    if polygon.len() < 3 || start.len() != 3 || end.len() != 3 {
        return failed("thread holder clearance unresolved");
    }
    if !polygon.iter().all(|&(a, b)| a.is_finite() && b.is_finite()) {
        return failed("thread holder clearance unresolved");
    }
    if !start.iter().all(|v| v.is_finite())
        || !end.iter().all(|v| v.is_finite())
        || !tolerance.is_finite()
        || tolerance <= 0.0
    {
        return failed("thread holder clearance unresolved");
    }
    if (start[1] - end[1]).abs() > 1e-9 {
        return failed("cylindrical_helix_radius_changed");
    }
    let radius = start[1];
    if radius <= 0.0 || polygon.iter().any(|point| radius + point.1 <= 1e-9) {
        return failed("helical_sweep_crosses_axis");
    }
    if !_convex(polygon) {
        return failed("thread holder clearance unresolved");
    }
    if sc_py::py_hypot((end[2] - start[2]).to_radians(), end[0] - start[0]) <= 1e-15 {
        return failed("thread holder clearance unresolved");
    }
    let (shape, spine_tolerance, surface_error) = match _pipe(
        polygon, radius, start[0], start[2], end[0], end[2], tolerance,
    ) {
        Ok(v) => v,
        Err(_) => return failed("thread holder clearance unresolved"),
    };
    if !spine_tolerance.is_finite()
        || spine_tolerance < 0.0
        || !surface_error.is_finite()
        || surface_error < 0.0
    {
        return failed("thread holder clearance unresolved");
    }
    let reach = polygon
        .iter()
        .map(|point| (radius + point.1).abs())
        .fold(0.0_f64, f64::max);
    let separation = spine_tolerance * (1.0_f64).max(reach / radius) + surface_error;
    if !separation.is_finite() || separation < 0.0 {
        return failed("thread holder clearance unresolved");
    }
    let mut data = JsonMap::new();
    data.insert("separation_mm".to_string(), Value::from(separation));
    data.insert(
        "spine_tolerance_mm".to_string(),
        Value::from(spine_tolerance),
    );
    data.insert("surface_error_mm".to_string(), Value::from(surface_error));
    data.insert("status".to_string(), Value::String("accepted".to_string()));
    HelicalSweepBound {
        data,
        shape: Some(shape),
    }
}

// py: lathe_cam/helical_sweep.py::_interval @ c97985beece9
pub fn _interval(mut bound: HelicalSweepBound, start: &[f64], end: &[f64]) -> HelicalSweepBound {
    if start.len() >= 3 && end.len() >= 3 {
        bound.data.insert(
            "z_mm".to_string(),
            Value::Array(vec![Value::from(start[0]), Value::from(end[0])]),
        );
        bound.data.insert(
            "radius_mm".to_string(),
            Value::Array(vec![Value::from(start[1]), Value::from(end[1])]),
        );
        bound.data.insert(
            "phase_deg".to_string(),
            Value::Array(vec![Value::from(start[2]), Value::from(end[2])]),
        );
    }
    bound
}

// py: lathe_cam/helical_sweep.py::_unresolved @ 97492c308a42
pub fn _unresolved(
    status_fn: fn(Option<f64>, Option<f64>) -> JsonMap<String, Value>,
) -> impl Fn(&str) -> HelicalSweepBound {
    move |reason: &str| {
        let mut data = status_fn(None, None);
        data.insert("reason".to_string(), Value::String(reason.to_string()));
        data.insert("continuous_error_bound_mm".to_string(), Value::Null);
        data.insert("possible_volume_mm3".to_string(), Value::Null);
        data.insert("spine_tolerance_mm".to_string(), Value::Null);
        data.insert("surface_error_mm".to_string(), Value::Null);
        HelicalSweepBound { data, shape: None }
    }
}

// py: lathe_cam/helical_sweep.py::_convex @ 404d28871e50
pub fn _convex(polygon: &[(f64, f64)]) -> bool {
    let mut sign: i32 = 0;
    let count = polygon.len();
    if count < 3 {
        return false;
    }
    for index in 0..count {
        let a = polygon[index];
        let b = polygon[(index + 1) % count];
        let c = polygon[(index + 2) % count];
        let cross = (b.0 - a.0) * (c.1 - b.1) - (b.1 - a.1) * (c.0 - b.0);
        if cross.abs() <= 1e-12 {
            continue;
        }
        let current = if cross > 0.0 { 1 } else { -1 };
        if sign != 0 && current != sign {
            return false;
        }
        sign = current;
    }
    sign != 0
}

// py: lathe_cam/helical_sweep.py::_pipe @ 225fdbeaf816
pub fn _pipe(
    polygon: &[(f64, f64)],
    radius: f64,
    z0: f64,
    phase0_deg: f64,
    z1: f64,
    phase1_deg: f64,
    tolerance: f64,
) -> ScResult<(TopoDS_Shape, f64, f64)> {
    let span = (phase1_deg - phase0_deg).to_radians();
    let dz = z1 - z0;
    let length = sc_py::py_hypot(span, dz);
    let theta0 = phase0_deg.to_radians();
    let z_dir = gp_Dir::new(0.0, 0.0, 1.0).map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let x_dir = gp_Dir::new(1.0, 0.0, 0.0).map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let frame = gp_Ax3::new(&gp_Pnt::new(0.0, 0.0, 0.0), &z_dir, &x_dir)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let surface = Geom_CylindricalSurface::new(&frame, radius)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let dir2d = gp_Dir2d::new(span / length, dz / length)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let line2d = Geom2d_Line::new(&gp_Pnt2d::new(theta0, z0), &dir2d)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let law = Geom2d_TrimmedCurve::new(&line2d, 0.0, length)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let mut mk_edge = BRepBuilderAPI_MakeEdge::from_curve2d_surface(&law, &surface)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let edge = mk_edge
        .Edge()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    breplib::BuildCurve3d(&edge, tolerance).map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let mut profile = BRepBuilderAPI_MakePolygon::new();
    for &(local_z, radial) in polygon {
        let pnt = gp_Pnt::new(
            (radius + radial) * theta0.cos(),
            (radius + radial) * theta0.sin(),
            z0 + local_z,
        );
        profile
            .Add(&pnt)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    }
    profile
        .Close()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let profile_wire = profile
        .Wire()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let mut spine_mk = BRepBuilderAPI_MakeWire::from_edge(&edge)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let spine_wire = spine_mk
        .Wire()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let mut pipe = BRepOffsetAPI_MakePipeShell::new(&spine_wire)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    pipe.SetModeBinormal(&z_dir);
    pipe.Add(&profile_wire, false, false)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    pipe.SetTolerance(tolerance, 1e-4, 1e-2);
    pipe.Build()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    if !pipe.IsDone() {
        return Err(ScError::RuntimeError(
            "helical pipe was not built".to_string(),
        ));
    }
    pipe.MakeSolid()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let shape = pipe
        .Shape()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    if !BRepCheck_Analyzer::new(&shape)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?
        .IsValid()
    {
        return Err(ScError::RuntimeError(
            "helical pipe is not a valid solid".to_string(),
        ));
    }
    let edge_tol = BRep_Tool::Tolerance(&edge).map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let surf_err = pipe.ErrorOnSurface();
    Ok((shape, edge_tol, surf_err))
}
