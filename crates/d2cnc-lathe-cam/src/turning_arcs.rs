//! Exact circular translation sweeps of finite, fixed-orientation cutters.
//!
//! The cutter boundary sweeps plus its initial face cover its translated volume.
//! Split each edge strip at tangent reversals so every strip is a simple face.
//! No target geometry or chord tessellation enters the swept cutter.
//! Ported 1:1 from `lathe_cam/turning_arcs.py`.

use std::collections::BTreeSet;
use std::f64::consts::PI;

use sc_occ::gp::{gp_Ax2, gp_Circ, gp_Dir, gp_Pnt, gp_Trsf};
use sc_occ::BRepBndLib::brepbndlib;
use sc_occ::BRepBuilderAPI::{
    BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire,
    BRepBuilderAPI_Transform,
};
use sc_occ::BRepCheck::BRepCheck_Analyzer;
use sc_occ::Bnd::Bnd_Box;
use sc_occ::ShapeUpgrade::ShapeUpgrade_UnifySameDomain;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_occ::GC::GC_MakeArcOfCircle;
use sc_py::{py_ceil, py_mod_f64, IndexMap, PyFloat, ScError, ScResult, Value};

use crate::cam_resources::{finite, finite_f64, MotionEvent, ToolContract};
use crate::milling_sweep::boolean;
use crate::region_replay::sweep_polygon;
use crate::teaching_replay::{face, hull, rectangle};
use crate::tooling::known;
use crate::turning_axis::qualify_axis_sweep;
use crate::turning_strategies::cutting_polygon;

pub const TAU: f64 = 2.0 * PI;

fn dist2(a: (f64, f64), b: (f64, f64)) -> f64 {
    sc_py::py_hypot(a.0 - b.0, a.1 - b.1)
}

fn event_zr(event: &MotionEvent) -> ScResult<((f64, f64), (f64, f64))> {
    let start = event
        .start
        .as_ref()
        .ok_or_else(|| ScError::ValueError("event.start is None".to_string()))?;
    let end = event
        .end
        .as_ref()
        .ok_or_else(|| ScError::ValueError("event.end is None".to_string()))?;
    let az = start
        .linear_mm
        .get("Z")
        .copied()
        .flatten()
        .ok_or_else(|| ScError::KeyError("Z".to_string()))?;
    let ar = start
        .linear_mm
        .get("R")
        .copied()
        .flatten()
        .ok_or_else(|| ScError::KeyError("R".to_string()))?;
    let bz = end
        .linear_mm
        .get("Z")
        .copied()
        .flatten()
        .ok_or_else(|| ScError::KeyError("Z".to_string()))?;
    let br = end
        .linear_mm
        .get("R")
        .copied()
        .flatten()
        .ok_or_else(|| ScError::KeyError("R".to_string()))?;
    Ok(((az, ar), (bz, br)))
}

// py: lathe_cam/turning_arcs.py::circular_nose_radius @ 3f613212ff69
pub fn circular_nose_radius(tool: &ToolContract) -> ScResult<Option<f64>> {
    if tool.cutting.representation != "circle_zr" {
        return Ok(None);
    }
    let value = tool.cutting.parameters.get("nose_radius_mm");
    if !known(value)
        || !value.is_some_and(|v| finite(&v.value))
        || value
            .and_then(|v| v.value.as_f64())
            .is_none_or(|r| r <= 0.0)
        || tool.reference_point.value.as_str() != Some("nose_centre")
    {
        return Err(ScError::ValueError(
            "circular cutter requires an explicit radius and nose-centre reference".to_string(),
        ));
    }
    Ok(value.and_then(|v| v.value.as_f64()))
}

// py: lathe_cam/turning_arcs.py::_unify @ 3abb7befa851
pub fn _unify(section: &TopoDS_Shape) -> ScResult<TopoDS_Shape> {
    let mut unified = ShapeUpgrade_UnifySameDomain::new(section, true, true, false)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    unified
        .Build()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let shape = unified
        .Shape()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    if !BRepCheck_Analyzer::new(&shape)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?
        .IsValid()
    {
        return Err(ScError::ValueError(
            "circular cutter sweep is invalid".to_string(),
        ));
    }
    Ok(shape)
}

// py: lathe_cam/turning_arcs.py::circle_face @ d60e0d85a422
pub fn circle_face(center: (f64, f64), radius: f64) -> ScResult<TopoDS_Shape> {
    let dir = gp_Dir::new(0.0, 0.0, 1.0).map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let ax2 = gp_Ax2::new(&gp_Pnt::new(center.0, center.1, 0.0), &dir)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let circle =
        gp_Circ::new(&ax2, radius).map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let edge = BRepBuilderAPI_MakeEdge::from_circ(&circle)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?
        .Edge()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let wire = BRepBuilderAPI_MakeWire::from_edge(&edge)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?
        .Wire()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    BRepBuilderAPI_MakeFace::from_wire(&wire, false)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?
        .Face()
        .map_err(|e| ScError::custom("OccError", e.to_string()))
}

// py: lathe_cam/turning_arcs.py::rounded_insert_geometry @ e02ec414fa70
pub fn rounded_insert_geometry(tool: &ToolContract) -> ScResult<Option<(Vec<(f64, f64)>, f64)>> {
    // Exact complete insert: the convex hull of its corner centres plus a disk.
    if tool.cutting.representation != "rounded_polygon_zr" {
        return Ok(None);
    }
    let core = tool.cutting.parameters.get("rounded_insert_core_zr_mm");
    let radius = tool.cutting.parameters.get("nose_radius_mm");
    if !known(core)
        || !known(radius)
        || !radius.is_some_and(|v| finite(&v.value))
        || radius
            .and_then(|v| v.value.as_f64())
            .is_none_or(|r| r <= 0.0)
        || tool.reference_point.value.as_str() != Some("nose_centre")
    {
        return Err(ScError::ValueError(
            "rounded insert requires corner centres, radius and nose-centre reference".to_string(),
        ));
    }
    let core_arr = core.unwrap().value.as_array().ok_or_else(|| {
        ScError::ValueError("rounded insert requires finite corner centres".to_string())
    })?;
    let mut points: Vec<(f64, f64)> = Vec::with_capacity(core_arr.len());
    for pv in core_arr {
        let Some(arr) = pv.as_array() else {
            return Err(ScError::ValueError(
                "rounded insert requires finite corner centres".to_string(),
            ));
        };
        if arr.len() != 2 || !arr.iter().all(finite) {
            return Err(ScError::ValueError(
                "rounded insert requires finite corner centres".to_string(),
            ));
        }
        points.push((arr[0].as_f64().unwrap(), arr[1].as_f64().unwrap()));
    }
    if points.len() < 3 {
        return Err(ScError::ValueError(
            "rounded insert requires finite corner centres".to_string(),
        ));
    }
    let points = hull(&points);
    if points.len() < 3 {
        return Err(ScError::ValueError(
            "rounded insert core has no area".to_string(),
        ));
    }
    Ok(Some((points, radius.unwrap().value.as_f64().unwrap())))
}

// py: lathe_cam/turning_arcs.py::rounded_core_face @ a375e223275c
pub fn rounded_core_face(core: &[(f64, f64)], radius: f64) -> ScResult<TopoDS_Shape> {
    // Build the exact disk offset of a convex corner-centre polygon.
    let points = hull(core);
    let mut wire = BRepBuilderAPI_MakeWire::new();
    let p = |q: (f64, f64)| gp_Pnt::new(q.0, q.1, 0.0);
    let normal = |a: (f64, f64), b: (f64, f64)| -> (f64, f64) {
        let length = dist2(a, b);
        ((b.1 - a.1) / length, (a.0 - b.0) / length)
    };
    let n = points.len();
    for i in 0..n {
        let vertex = points[i];
        let previous = points[(i + n - 1) % n];
        let following = points[(i + 1) % n];
        let before = normal(previous, vertex);
        let after = normal(vertex, following);
        let start = before.1.atan2(before.0);
        let sweep = py_mod_f64(after.1.atan2(after.0) - start, TAU)?;
        let at = |angle: f64| -> (f64, f64) {
            (
                vertex.0 + radius * angle.cos(),
                vertex.1 + radius * angle.sin(),
            )
        };
        let first = at(start);
        let middle = at(start + sweep / 2.0);
        let last = at(start + sweep);
        let arc_curve = GC_MakeArcOfCircle::from_3pnts(&p(first), &p(middle), &p(last))
            .map_err(|e| ScError::custom("OccError", e.to_string()))?
            .Value()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let arc_edge = BRepBuilderAPI_MakeEdge::from_curve(&arc_curve)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?
            .Edge()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        wire.Add(&arc_edge)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let end = (
            following.0 + radius * after.0,
            following.1 + radius * after.1,
        );
        let line_edge = BRepBuilderAPI_MakeEdge::from_pnts(&p(last), &p(end))
            .map_err(|e| ScError::custom("OccError", e.to_string()))?
            .Edge()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        wire.Add(&line_edge)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    }
    let w = wire
        .Wire()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let raw_face = BRepBuilderAPI_MakeFace::from_wire(&w, false)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?
        .Face()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    _unify(&raw_face)
}

// py: lathe_cam/turning_arcs.py::sweep_rounded_insert @ 15692c2342a8
pub fn sweep_rounded_insert(
    core: &[(f64, f64)],
    radius: f64,
    tool: &ToolContract,
    event: &MotionEvent,
) -> ScResult<TopoDS_Shape> {
    // Sweep every insert corner and edge. The target is never a sweep input.
    let (a, b) = event_zr(event)?;
    if !matches!(event.kind.as_str(), "arc_cw" | "arc_ccw") {
        qualify_axis_sweep(&cutting_polygon(tool)?, a, b, tool)?;
        let mut pts: Vec<(f64, f64)> = Vec::with_capacity(core.len() * 2);
        for &p in core {
            for q in [a, b] {
                pts.push((p.0 + q.0, p.1 + q.1));
            }
        }
        let shape = rounded_core_face(&pts, radius)?;
        return positive_radius_section(&shape, true);
    }
    // core + outward edge strips + corner disks is exactly the complete rounded
    // insert. Translation distributes over this union, including circular moves.
    let mut shape = sweep_arc_polygon(core, event)?;
    let n = core.len();
    for i in 0..n {
        let first = core[i];
        let last = core[(i + 1) % n];
        let dz = last.0 - first.0;
        let dr = last.1 - first.1;
        let scale = radius / sc_py::py_hypot(dz, dr);
        let offset = (dr * scale, -dz * scale);
        let strip = [
            first,
            last,
            (last.0 + offset.0, last.1 + offset.1),
            (first.0 + offset.0, first.1 + offset.1),
        ];
        let swept_strip = sweep_arc_polygon(&strip, event)?;
        shape = _unify(&boolean("fuse", &shape, &swept_strip)?)?;

        let mut shifted = event.clone();
        if let Some(ref mut st) = shifted.start {
            let mut m = IndexMap::new();
            m.insert("Z".to_string(), Some(a.0 + first.0));
            m.insert("R".to_string(), Some(a.1 + first.1));
            st.linear_mm = m;
        }
        if let Some(ref mut en) = shifted.end {
            let mut m = IndexMap::new();
            m.insert("Z".to_string(), Some(b.0 + first.0));
            m.insert("R".to_string(), Some(b.1 + first.1));
            en.linear_mm = m;
        }
        let swept_disk = sweep_circle(radius, &shifted)?;
        shape = _unify(&boolean("fuse", &shape, &swept_disk)?)?;
    }
    Ok(shape)
}

// py: lathe_cam/turning_arcs.py::sweep_circle @ 07b289b87993
pub fn sweep_circle(radius: f64, event: &MotionEvent) -> ScResult<TopoDS_Shape> {
    // Exact capsule for a line; concentric annular strip and end caps for an arc.
    let (a, b) = event_zr(event)?;
    let p = |q: (f64, f64)| gp_Pnt::new(q.0, q.1, 0.0);
    let line = |w: &mut BRepBuilderAPI_MakeWire, x: (f64, f64), y: (f64, f64)| -> ScResult<()> {
        if dist2(x, y) > 1e-10 {
            let e = BRepBuilderAPI_MakeEdge::from_pnts(&p(x), &p(y))
                .map_err(|e| ScError::custom("OccError", e.to_string()))?
                .Edge()
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            w.Add(&e)
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        }
        Ok(())
    };
    let arc = |w: &mut BRepBuilderAPI_MakeWire,
               x: (f64, f64),
               m: (f64, f64),
               y: (f64, f64)|
     -> ScResult<()> {
        let curve = GC_MakeArcOfCircle::from_3pnts(&p(x), &p(m), &p(y))
            .map_err(|e| ScError::custom("OccError", e.to_string()))?
            .Value()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let e = BRepBuilderAPI_MakeEdge::from_curve(&curve)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?
            .Edge()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        w.Add(&e)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        Ok(())
    };
    if !matches!(event.kind.as_str(), "arc_cw" | "arc_ccw") {
        let length = dist2(a, b);
        if length < 1e-10 {
            return circle_face(a, radius);
        }
        let t = ((b.0 - a.0) / length, (b.1 - a.1) / length);
        let n = (-t.1, t.0);
        let at = |q: (f64, f64), v: (f64, f64), s: f64| -> (f64, f64) {
            (q.0 + s * radius * v.0, q.1 + s * radius * v.1)
        };
        let mut w = BRepBuilderAPI_MakeWire::new();
        line(&mut w, at(a, n, 1.0), at(b, n, 1.0))?;
        arc(&mut w, at(b, n, 1.0), at(b, t, 1.0), at(b, n, -1.0))?;
        line(&mut w, at(b, n, -1.0), at(a, n, -1.0))?;
        arc(&mut w, at(a, n, -1.0), at(a, t, -1.0), at(a, n, 1.0))?;
        let wire = w
            .Wire()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let face = BRepBuilderAPI_MakeFace::from_wire(&wire, false)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?
            .Face()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?
            .Reversed();
        return Ok(face);
    }
    let (c, path_radius, start, sweep) = arc_geometry(event)?;
    let mut current = circle_face(a, radius)?;
    let at = |t: f64, r: f64| -> (f64, f64) {
        let theta = start + sweep * t;
        (c.0 + r * theta.cos(), c.1 + r * theta.sin())
    };
    let splits = angle_splits(start, sweep, &[])?;
    let outer = path_radius + radius;
    let inner = (path_radius - radius).max(0.0);
    for pair in splits.windows(2) {
        let (lo, hi) = (pair[0], pair[1]);
        let mut w = BRepBuilderAPI_MakeWire::new();
        let mid = (lo + hi) / 2.0;
        arc(&mut w, at(lo, outer), at(mid, outer), at(hi, outer))?;
        line(&mut w, at(hi, outer), at(hi, inner))?;
        if inner > 1e-10 {
            arc(&mut w, at(hi, inner), at(mid, inner), at(lo, inner))?;
        }
        line(&mut w, at(lo, inner), at(lo, outer))?;
        let wire = w
            .Wire()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let mut f = BRepBuilderAPI_MakeFace::from_wire(&wire, false)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?
            .Face()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        if sweep < 0.0 {
            f = f.Reversed();
        }
        current = boolean("fuse", &current, &f)?;
    }
    let end_cap = circle_face(b, radius)?;
    _unify(&boolean("fuse", &current, &end_cap)?)
}

// py: lathe_cam/turning_arcs.py::sweep_cutting_tool @ 555b2337818f
pub fn sweep_cutting_tool(tool: &ToolContract, event: &MotionEvent) -> ScResult<TopoDS_Shape> {
    if let Some((core, radius)) = rounded_insert_geometry(tool)? {
        return sweep_rounded_insert(&core, radius, tool, event);
    }
    if let Some(nose) = circular_nose_radius(tool)? {
        if !matches!(event.kind.as_str(), "arc_cw" | "arc_ccw") {
            let (a, b) = event_zr(event)?;
            qualify_axis_sweep(&cutting_polygon(tool)?, a, b, tool)?;
        }
        return sweep_circle(nose, event);
    }
    if matches!(event.kind.as_str(), "arc_cw" | "arc_ccw") {
        return sweep_arc_polygon(&cutting_polygon(tool)?, event);
    }
    let (a, b) = event_zr(event)?;
    sweep_polygon(&cutting_polygon(tool)?, a, b, Some(tool))
}

// py: lathe_cam/turning_arcs.py::arc_geometry @ 26f709441075
pub fn arc_geometry(event: &MotionEvent) -> ScResult<((f64, f64), f64, f64, f64)> {
    if !matches!(event.kind.as_str(), "arc_cw" | "arc_ccw") || event.plane.as_deref() != Some("ZR")
    {
        return Err(ScError::ValueError("directed ZR arc required".to_string()));
    }
    let offsets = &event.arc_center_offset_mm;
    let keys_ok = offsets.len() == 2 && offsets.contains_key("Z") && offsets.contains_key("R");
    let vals_ok = offsets.values().all(|v| v.is_some_and(finite_f64));
    if !keys_ok || !vals_ok {
        return Err(ScError::ValueError(
            "finite ZR arc centre required".to_string(),
        ));
    }
    let (a, b) = event_zr(event)?;
    let oz = offsets["Z"].unwrap();
    let or_ = offsets["R"].unwrap();
    let c = (a.0 + oz, a.1 + or_);
    let radius = dist2(a, c);
    if radius <= 0.0 || (dist2(b, c) - radius).abs() > 1e-7 || dist2(a, b) < 1e-9 {
        return Err(ScError::ValueError(
            "invalid or full-circle turning arc".to_string(),
        ));
    }
    let start = (a.1 - c.1).atan2(a.0 - c.0);
    let end = (b.1 - c.1).atan2(b.0 - c.0);
    let sign = if event.kind == "arc_cw" { -1.0 } else { 1.0 };
    let sweep = sign * py_mod_f64(sign * (end - start), TAU)?;
    Ok((c, radius, start, sweep))
}

// py: lathe_cam/turning_arcs.py::angle_splits @ a658fb8f6880
pub fn angle_splits(start: f64, sweep: f64, angles: &[f64]) -> ScResult<Vec<f64>> {
    // Parameters at critical angles; also split long arcs into quadrants.
    let mut values: BTreeSet<PyFloat> = BTreeSet::new();
    values.insert(PyFloat(0.0));
    values.insert(PyFloat(1.0));
    for &angle in angles {
        for k in -4..5 {
            let t = (angle + (k as f64) * TAU - start) / sweep;
            if 1e-10 < t && t < 1.0 - 1e-10 {
                values.insert(PyFloat(t));
            }
        }
    }
    let count = py_ceil(sweep.abs() / (PI / 2.0))?;
    for i in 1..count {
        values.insert(PyFloat((i as f64) / (count as f64)));
    }
    Ok(values.into_iter().map(|v| v.0).collect())
}

// py: lathe_cam/turning_arcs.py::sweep_arc_polygon @ 7a3413d18c62
pub fn sweep_arc_polygon(polygon: &[(f64, f64)], event: &MotionEvent) -> ScResult<TopoDS_Shape> {
    let (c, radius, start, sweep) = arc_geometry(event)?;
    let at = |t: f64, p: (f64, f64)| -> (f64, f64) {
        let angle = start + sweep * t;
        (
            c.0 + radius * angle.cos() + p.0,
            c.1 + radius * angle.sin() + p.1,
        )
    };
    let point = |p: (f64, f64)| gp_Pnt::new(p.0, p.1, 0.0);
    let init_pts: Vec<(f64, f64)> = polygon.iter().map(|&p| at(0.0, p)).collect();
    let mut current = face(&init_pts)?;
    let n = polygon.len();
    for i in 0..n {
        let u = polygon[i];
        let v = polygon[(i + 1) % n];
        let dz = v.0 - u.0;
        let dr = v.1 - u.1;
        if sc_py::py_hypot(dz, dr) < 1e-10 {
            continue;
        }
        let normal_angle = dr.atan2(dz) + PI / 2.0;
        let splits = angle_splits(start, sweep, &[normal_angle, normal_angle + PI])?;
        for pair in splits.windows(2) {
            let (lo, hi) = (pair[0], pair[1]);
            let mid = (lo + hi) / 2.0;
            let pts = [
                at(lo, u),
                at(mid, u),
                at(hi, u),
                at(hi, v),
                at(mid, v),
                at(lo, v),
            ];
            let mut area = 0.0_f64;
            for k in 0..6 {
                let pa = pts[k];
                let pb = pts[(k + 1) % 6];
                area += pa.0 * pb.1 - pa.1 * pb.0;
            }
            if area.abs() < 1e-12 {
                continue;
            }
            let mut wire = BRepBuilderAPI_MakeWire::new();
            let c1 = GC_MakeArcOfCircle::from_3pnts(&point(pts[0]), &point(pts[1]), &point(pts[2]))
                .map_err(|e| ScError::custom("OccError", e.to_string()))?
                .Value()
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            let e1 = BRepBuilderAPI_MakeEdge::from_curve(&c1)
                .map_err(|e| ScError::custom("OccError", e.to_string()))?
                .Edge()
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            wire.Add(&e1)
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;

            let e2 = BRepBuilderAPI_MakeEdge::from_pnts(&point(pts[2]), &point(pts[3]))
                .map_err(|e| ScError::custom("OccError", e.to_string()))?
                .Edge()
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            wire.Add(&e2)
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;

            let c2 = GC_MakeArcOfCircle::from_3pnts(&point(pts[3]), &point(pts[4]), &point(pts[5]))
                .map_err(|e| ScError::custom("OccError", e.to_string()))?
                .Value()
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            let e3 = BRepBuilderAPI_MakeEdge::from_curve(&c2)
                .map_err(|e| ScError::custom("OccError", e.to_string()))?
                .Edge()
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            wire.Add(&e3)
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;

            let e4 = BRepBuilderAPI_MakeEdge::from_pnts(&point(pts[5]), &point(pts[0]))
                .map_err(|e| ScError::custom("OccError", e.to_string()))?
                .Edge()
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            wire.Add(&e4)
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;

            let w = wire
                .Wire()
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            let mut strip = BRepBuilderAPI_MakeFace::from_wire(&w, false)
                .map_err(|e| ScError::custom("OccError", e.to_string()))?
                .Face()
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            if area < 0.0 {
                strip = strip.Reversed();
            }
            if !BRepCheck_Analyzer::new(&strip)
                .map_err(|e| ScError::custom("OccError", e.to_string()))?
                .IsValid()
            {
                return Err(ScError::ValueError(
                    "circular cutter strip is invalid".to_string(),
                ));
            }
            // Merge coplanar seams after each exact strip. Nominal rounded
            // inserts have many edges; deferred unification can exceed the
            // diagnostic bounds before the complete sweep is constructed.
            current = _unify(&boolean("fuse", &current, &strip)?)?;
        }
    }
    _unify(&current)
}

// py: lathe_cam/turning_arcs.py::positive_radius_section @ e7193e920bdd
pub fn positive_radius_section(
    section: &TopoDS_Shape,
    reflect_negative: bool,
) -> ScResult<TopoDS_Shape> {
    // Clip at the axis; reflect signed holder material before revolution.
    let mut bnd = Bnd_Box::new();
    brepbndlib::AddOptimal(section, &mut bnd)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let (z0, r0, _, z1, r1, _) = bnd
        .Get()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    if r0 >= -1e-9 {
        return Ok(section.clone());
    }
    if !reflect_negative {
        return Err(ScError::ValueError(
            "axis-crossing turning cutter is not qualified".to_string(),
        ));
    }
    let mut halves: Vec<TopoDS_Shape> = Vec::new();
    if r1 > 1e-9 {
        let pos_rect = rectangle(z0 - 1.0, z1 + 1.0, 0.0, r1 + 1.0)?;
        halves.push(boolean("common", section, &pos_rect)?);
    }
    if r0 < -1e-9 {
        let neg_rect = rectangle(z0 - 1.0, z1 + 1.0, r0 - 1.0, 0.0)?;
        let negative = boolean("common", section, &neg_rect)?;
        let mut transform = gp_Trsf::new();
        let dir =
            gp_Dir::new(0.0, 1.0, 0.0).map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let ax2 = gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, 0.0), &dir)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        transform
            .SetMirror(&ax2)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let reflected = BRepBuilderAPI_Transform::new(&negative, &transform, true)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?
            .Shape()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        halves.push(reflected);
    }
    let shape = if halves.len() == 1 {
        halves.into_iter().next().unwrap()
    } else {
        boolean("fuse", &halves[0], &halves[1])?
    };
    let mut unified = ShapeUpgrade_UnifySameDomain::new(&shape, true, true, false)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    unified
        .Build()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    unified
        .Shape()
        .map_err(|e| ScError::custom("OccError", e.to_string()))
}
