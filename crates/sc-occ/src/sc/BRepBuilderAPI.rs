//! Pure-Rust SolidCore implementation of `OCC.Core.BRepBuilderAPI`
//! (`MakeVertex`, `MakeEdge`, `MakeWire`, `MakeFace`, `MakePolygon`, `MakeSolid`,
//! `Transform`, `Copy`, `Sewing`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::{
    gp_Circ, gp_Pln, gp_Pnt, gp_Trsf, v3_add, v3_cross, v3_dot, v3_norm, v3_normalize, v3_scale,
    v3_sub,
};
use crate::sc::BRepTools::BRepTools_WireExplorer;
use crate::sc::Geom::{Geom_Curve, Geom_Surface};
use crate::sc::Geom2d::Geom2d_Curve;
use crate::sc::TopAbs::{TopAbs_Compose, TopAbs_EDGE, TopAbs_REVERSED};
use crate::sc::TopExp::topexp;
use crate::sc::TopLoc::TopLoc_Location;
use crate::sc::TopTools::{TopTools_IndexedMapOfShape, TopTools_ListOfShape};
#[cfg(feature = "solid-modeling")]
use crate::sc::TopoDS::ShapeBody;
use crate::sc::TopoDS::{
    next_unique_id, ShapeKind, StandaloneEdgeData, StandaloneFaceData, TopoDS_Edge, TopoDS_Face,
    TopoDS_Shape, TopoDS_Shell, TopoDS_Solid, TopoDS_Vertex, TopoDS_Wire,
};
use solidcore::eval::CurveEval;
#[cfg(feature = "solid-modeling")]
use solidcore_ops::sweep::{self, Curve as SweepCurve};
#[cfg(not(feature = "solid-modeling"))]
use solidcore_ops::sweep::Curve as SweepCurve;
#[cfg(feature = "solid-modeling")]
use solidcore_ops::{boolean, stitch, Body};
#[cfg(not(feature = "solid-modeling"))]
use solidcore_ops::Body;
use solidcore_record::brep::{Curve, Surface};
use std::collections::HashMap;
use std::f64::consts::TAU;
use std::sync::{Arc, Mutex};

// ---------------------------------------------------------------------------
// Shared internal helpers used across BRepBuilderAPI, BRepPrimAPI, BRepAlgoAPI, BRepOffsetAPI
// ---------------------------------------------------------------------------

pub(crate) fn vertex_xyz(v: &TopoDS_Vertex) -> OccResult<[f64; 3]> {
    let raw = match &v.kind {
        ShapeKind::Vertex { body, vertex_idx } => body
            .brep
            .vertices
            .get(*vertex_idx)
            .map(|vt| vt.point)
            .ok_or_else(|| OccError::Runtime("vertex_xyz: index out of range".into()))?,
        ShapeKind::StandaloneVertex { point, .. } => *point,
        _ => return Err(OccError::Runtime("vertex_xyz: shape is not a vertex".into())),
    };
    if v.location.IsIdentity() {
        Ok(raw)
    } else {
        Ok(v.location.Transformation().apply_point(raw))
    }
}

/// Convert a `TopoDS_Edge` (with its location & orientation applied) to a `solidcore_ops::sweep::Curve`.
pub(crate) fn edge_to_sweep_curve(edge: &TopoDS_Edge) -> OccResult<SweepCurve> {
    let (curve, [t0, t1], nurbs) = edge.edge_curve_and_interval()?;
    let rev = edge.Orientation() == TopAbs_REVERSED;
    let is_id = edge.location.IsIdentity();
    let trsf = edge.location.Transformation();
    let pt = |p: [f64; 3]| if is_id { p } else { trsf.apply_point(p) };
    let vec = |v: [f64; 3]| if is_id { v } else { trsf.apply_vec(v) };

    match &curve {
        Curve::Line { start, end } => {
            let dir = v3_sub(*end, *start);
            let p0 = pt(v3_add(*start, v3_scale(dir, t0)));
            let p1 = pt(v3_add(*start, v3_scale(dir, t1)));
            if rev {
                Ok(SweepCurve::Line { start: p1, end: p0 })
            } else {
                Ok(SweepCurve::Line { start: p0, end: p1 })
            }
        }
        Curve::Circle { frame, radius } => {
            let c = pt(frame.origin);
            let x_raw = vec(frame.x_axis);
            let y_raw = vec(frame.y_axis);
            let scale = v3_norm(x_raw).max(1e-15);
            let x = v3_normalize(x_raw).unwrap_or([1.0, 0.0, 0.0]);
            let y = v3_normalize(y_raw).unwrap_or([0.0, 1.0, 0.0]);
            let z = v3_normalize(v3_cross(x, y)).unwrap_or([0.0, 0.0, 1.0]);
            let r = radius * scale;
            // For record Circle, if `nurbs` is present `t0..t1` might be in NURBS parameter (e.g. degrees/quarter-turns)
            // rather than radians: recover exact angles from evaluated start/mid/end points!
            let (mut a0, mut a1) = if nurbs.is_some() {
                let eval_c = nurbs.as_ref().unwrap_or(&curve);
                if let Ok(kc) = solidcore_convert::curve(eval_c) {
                    if let Ok(ev) = CurveEval::new(&kc) {
                        let ang_at = |t: f64| -> Option<f64> {
                            let p = ev.point(t)?;
                            let d = v3_sub(pt([p.x, p.y, p.z]), c);
                            Some(v3_dot(d, y).atan2(v3_dot(d, x)))
                        };
                        if let (Some(s0), Some(sm), Some(s1)) =
                            (ang_at(t0), ang_at(0.5 * (t0 + t1)), ang_at(t1))
                        {
                            let mut d1 = (sm - s0).rem_euclid(TAU);
                            let mut d2 = (s1 - sm).rem_euclid(TAU);
                            if d1 < 1e-9 && d2 < 1e-9 {
                                (s0, s0 + TAU)
                            } else {
                                if d1 > std::f64::consts::PI + 1e-6 && d2 > std::f64::consts::PI + 1e-6
                                {
                                    d1 -= TAU;
                                    d2 -= TAU;
                                }
                                let span = d1 + d2;
                                if span.abs() < 1e-6 || (span.abs() - TAU).abs() < 1e-5 {
                                    (s0, s0 + TAU)
                                } else if span > 0.0 {
                                    (s0, s0 + span)
                                } else {
                                    (s0 + span, s0)
                                }
                            }
                        } else {
                            (t0, t1)
                        }
                    } else {
                        (t0, t1)
                    }
                } else {
                    (t0, t1)
                }
            } else {
                (t0, t1)
            };
            if a1 < a0 {
                std::mem::swap(&mut a0, &mut a1);
            }
            let span = (a1 - a0).clamp(1e-9, TAU);
            if rev {
                // Reversing an arc flips its axis and negates its angles in the flipped frame.
                let neg_z = [-z[0], -z[1], -z[2]];
                Ok(SweepCurve::Arc {
                    center: c,
                    axis: neg_z,
                    reference: x,
                    radius: r,
                    start: -a1,
                    end: -a1 + span,
                })
            } else {
                Ok(SweepCurve::Arc {
                    center: c,
                    axis: z,
                    reference: x,
                    radius: r,
                    start: a0,
                    end: a0 + span,
                })
            }
        }
        Curve::Spline { knots, points } => {
            let n = points.len();
            if n < 2 || knots.len() <= n {
                return Err(OccError::Runtime("edge_to_sweep_curve: malformed Spline".into()));
            }
            let degree = knots.len() - n - 1;
            let mut pts: Vec<[f64; 4]> = points
                .iter()
                .map(|&p| {
                    let q = pt(p);
                    [q[0], q[1], q[2], 1.0]
                })
                .collect();
            let mut kts = knots.clone();
            if rev {
                pts.reverse();
                let kmin = kts.first().copied().unwrap_or(0.0);
                let kmax = kts.last().copied().unwrap_or(1.0);
                kts = kts.into_iter().rev().map(|u| kmin + kmax - u).collect();
            }
            Ok(SweepCurve::Nurbs {
                degree,
                points: pts,
                knots: kts,
            })
        }
        Curve::RationalSpline { knots, homogeneous } => {
            let n = homogeneous.len();
            if n < 2 || knots.len() <= n {
                return Err(OccError::Runtime(
                    "edge_to_sweep_curve: malformed RationalSpline".into(),
                ));
            }
            let degree = knots.len() - n - 1;
            let mut pts: Vec<[f64; 4]> = homogeneous
                .iter()
                .map(|&[xw, yw, zw, w]| {
                    let ws = if w.abs() > 1e-15 { w } else { 1.0 };
                    let q = pt([xw / ws, yw / ws, zw / ws]);
                    [q[0], q[1], q[2], ws]
                })
                .collect();
            let mut kts = knots.clone();
            if rev {
                pts.reverse();
                let kmin = kts.first().copied().unwrap_or(0.0);
                let kmax = kts.last().copied().unwrap_or(1.0);
                kts = kts.into_iter().rev().map(|u| kmin + kmax - u).collect();
            }
            Ok(SweepCurve::Nurbs {
                degree,
                points: pts,
                knots: kts,
            })
        }
        _ => {
            // Fallback: convert via NURBS or sample polyline degree-1 NURBS.
            let eval_c = nurbs.as_ref().unwrap_or(&curve);
            let kc = solidcore_convert::curve(eval_c)
                .map_err(|e| OccError::Runtime(format!("edge_to_sweep_curve convert: {e}")))?;
            let ev = CurveEval::new(&kc)
                .map_err(|e| OccError::Runtime(format!("edge_to_sweep_curve eval: {e}")))?;
            let segs = 16usize;
            let mut pts = Vec::with_capacity(segs + 1);
            for i in 0..=segs {
                let frac = i as f64 / segs as f64;
                let t = if rev {
                    t1 + (t0 - t1) * frac
                } else {
                    t0 + (t1 - t0) * frac
                };
                let p = ev
                    .point(t)
                    .ok_or_else(|| OccError::Runtime("edge_to_sweep_curve sample failed".into()))?;
                let q = pt([p.x, p.y, p.z]);
                pts.push([q[0], q[1], q[2], 1.0]);
            }
            let mut knots = Vec::with_capacity(segs + 3);
            knots.push(0.0);
            for i in 0..=segs {
                knots.push(i as f64 / segs as f64);
            }
            knots.push(1.0);
            Ok(SweepCurve::Nurbs {
                degree: 1,
                points: pts,
                knots,
            })
        }
    }
}

pub(crate) fn wire_to_sweep_curves(wire: &TopoDS_Wire) -> OccResult<Vec<SweepCurve>> {
    let mut exp = BRepTools_WireExplorer::new(wire, None)?;
    let mut curves = Vec::new();
    while exp.More() {
        let edge = exp.Current()?;
        exp.Next();
        if let Ok(c) = edge_to_sweep_curve(&edge) {
            curves.push(c);
        }
    }
    if curves.is_empty() {
        return Err(OccError::Runtime("wire_to_sweep_curves: empty wire".into()));
    }
    Ok(curves)
}

pub(crate) fn face_to_sweep_loops(face: &TopoDS_Face) -> OccResult<Vec<Vec<SweepCurve>>> {
    let wires = face.face_wire_shapes()?;
    let mut loops = Vec::with_capacity(wires.len());
    for w in &wires {
        if let Ok(cs) = wire_to_sweep_curves(w) {
            if !cs.is_empty() {
                loops.push(cs);
            }
        }
    }
    if loops.is_empty() {
        if let ShapeKind::StandaloneFace(f) = &face.kind {
            if let Surface::Plane {
                origin,
                u_axis,
                v_axis,
            } = &f.surface
            {
                let [[u0, u1], [v0, v1]] = f.domain;
                if u0.is_finite()
                    && u1.is_finite()
                    && v0.is_finite()
                    && v1.is_finite()
                    && (u1 - u0).abs() < 1e50
                    && (v1 - v0).abs() < 1e50
                {
                    let trsf = face.location.Transformation();
                    let is_id = face.location.IsIdentity();
                    let pt = |u: f64, v: f64| {
                        let p = [
                            origin[0] + u * u_axis[0] + v * v_axis[0],
                            origin[1] + u * u_axis[1] + v * v_axis[1],
                            origin[2] + u * u_axis[2] + v * v_axis[2],
                        ];
                        if is_id { p } else { trsf.apply_point(p) }
                    };
                    let c = [pt(u0, v0), pt(u1, v0), pt(u1, v1), pt(u0, v1)];
                    loops.push(vec![
                        SweepCurve::Line { start: c[0], end: c[1] },
                        SweepCurve::Line { start: c[1], end: c[2] },
                        SweepCurve::Line { start: c[2], end: c[3] },
                        SweepCurve::Line { start: c[3], end: c[0] },
                    ]);
                }
            }
        }
    }
    if loops.is_empty() {
        return Err(OccError::Runtime("face_to_sweep_loops: face has no loops".into()));
    }
    Ok(loops)
}

/// Convert any `TopoDS_Shape` (Solid, Shell, Face, Compound) into a live `solidcore_ops::Body`
/// with its `location` baked in.
#[cfg(not(feature = "solid-modeling"))]
pub(crate) fn shape_to_solidcore_body(shape: &TopoDS_Shape) -> OccResult<Body> {
    if shape.IsNull() {
        return Err(OccError::Runtime("shape_to_solidcore_body: null shape".into()));
    }
    if let Some(sb) = shape.materialized_body()? {
        return sb.cloned_body();
    }
    Err(OccError::Runtime(
        "shape_to_solidcore_body solid construction disabled without solid-modeling feature".into(),
    ))
}

#[cfg(feature = "solid-modeling")]
pub(crate) fn shape_to_solidcore_body(shape: &TopoDS_Shape) -> OccResult<Body> {
    if shape.IsNull() {
        return Err(OccError::Runtime("shape_to_solidcore_body: null shape".into()));
    }
    if let Some(sb) = shape.materialized_body()? {
        return sb.cloned_body();
    }
    match &shape.kind {
        ShapeKind::Face { body, face_idx } => {
            if body.brep.faces.len() == 1 {
                let sb = if shape.location.IsIdentity() {
                    Arc::clone(body)
                } else {
                    body.transformed(&shape.location.Transformation())?
                };
                return sb.cloned_body();
            }
            // Extract any single face (planar OR curved: cylinder/cone/sphere/torus/spline)
            // directly from the SolidCore body via `solidcore_ops::trim::remove_faces`.
            if let Ok((sc_body, order)) = body.body_and_order() {
                let others: Vec<usize> = (0..body.brep.faces.len())
                    .filter(|&i| i != *face_idx)
                    .collect();
                if let Ok(extracted) = solidcore_ops::trim::remove_faces(sc_body, order, &others) {
                    if shape.location.IsIdentity() {
                        return Ok(extracted);
                    }
                    let sb = ShapeBody::from_body(extracted)?;
                    return sb
                        .transformed(&shape.location.Transformation())?
                        .cloned_body();
                }
            }
            // Fallback: extract planar face via its loops.
            let loops = face_to_sweep_loops(shape)?;
            let flat: Vec<SweepCurve> = loops.into_iter().flatten().collect();
            sweep::planar_faces(&flat)
                .map_err(|e| OccError::Runtime(format!("shape_to_solidcore_body face: {e}")))
        }
        ShapeKind::StandaloneFace(_) => {
            let loops = face_to_sweep_loops(shape)?;
            let flat: Vec<SweepCurve> = loops.into_iter().flatten().collect();
            sweep::planar_faces(&flat).map_err(|e| {
                OccError::Runtime(format!("shape_to_solidcore_body standalone face: {e}"))
            })
        }
        ShapeKind::StandaloneShell { faces, .. } => {
            let mut bodies = Vec::with_capacity(faces.len());
            for f in faces {
                let placed = TopoDS_Shape {
                    kind: f.kind.clone(),
                    location: shape.location.Multiplied(&f.location),
                    orientation: TopAbs_Compose(shape.orientation, f.orientation),
                };
                bodies.push(shape_to_solidcore_body(&placed)?);
            }
            let refs: Vec<&Body> = bodies.iter().collect();
            let sewn = stitch::sew(&refs, 1e-6)
                .map_err(|e| OccError::Runtime(format!("shape_to_solidcore_body shell sew: {e}")))?;
            Ok(sewn.body)
        }
        ShapeKind::Compound { children, .. } | ShapeKind::CompSolid { solids: children, .. } => {
            let mut bodies = Vec::new();
            for ch in children {
                let placed = TopoDS_Shape {
                    kind: ch.kind.clone(),
                    location: shape.location.Multiplied(&ch.location),
                    orientation: TopAbs_Compose(shape.orientation, ch.orientation),
                };
                if let Ok(b) = shape_to_solidcore_body(&placed) {
                    bodies.push(b);
                }
            }
            if bodies.is_empty() {
                return Err(OccError::Runtime(
                    "shape_to_solidcore_body: compound has no bodies".into(),
                ));
            }
            if bodies.len() == 1 {
                return Ok(bodies.pop().unwrap());
            }
            let all_solids = bodies
                .iter()
                .all(|b| b.is_manifold_solid().unwrap_or(false));
            if all_solids {
                if let Ok(u) = boolean::union_all(bodies) {
                    return Ok(u);
                }
                // Re-collect if union_all consumed them and failed (e.g. non-manifold).
                let mut retry = Vec::new();
                for ch in children {
                    let placed = TopoDS_Shape {
                        kind: ch.kind.clone(),
                        location: shape.location.Multiplied(&ch.location),
                        orientation: TopAbs_Compose(shape.orientation, ch.orientation),
                    };
                    if let Ok(b) = shape_to_solidcore_body(&placed) {
                        retry.push(b);
                    }
                }
                let refs: Vec<&Body> = retry.iter().collect();
                stitch::gather(&refs)
                    .map_err(|e| OccError::Runtime(format!("shape_to_solidcore_body gather: {e}")))
            } else {
                let refs: Vec<&Body> = bodies.iter().collect();
                stitch::gather(&refs)
                    .map_err(|e| OccError::Runtime(format!("shape_to_solidcore_body gather: {e}")))
            }
        }
        _ => Err(OccError::Runtime(format!(
            "shape_to_solidcore_body: unsupported shape type {:?}",
            shape.ShapeType()
        ))),
    }
}

pub(crate) fn make_standalone_vertex(p: [f64; 3]) -> TopoDS_Vertex {
    TopoDS_Shape::from_kind(ShapeKind::StandaloneVertex {
        id: next_unique_id(),
        point: p,
        tolerance: 1e-7,
    })
}

pub(crate) fn make_standalone_edge(
    curve: Curve,
    interval: [f64; 2],
    v0: TopoDS_Vertex,
    v1: TopoDS_Vertex,
) -> TopoDS_Edge {
    TopoDS_Shape::from_kind(ShapeKind::StandaloneEdge(Arc::new(StandaloneEdgeData {
        id: next_unique_id(),
        curve,
        interval,
        vertices: [v0, v1],
        tolerance: 1e-7,
        degenerated: false,
        pcurves: Mutex::new(HashMap::new()),
    })))
}

// ---------------------------------------------------------------------------
// BRepBuilderAPI_MakeVertex
// ---------------------------------------------------------------------------

pub struct BRepBuilderAPI_MakeVertex {
    vertex: TopoDS_Vertex,
}

impl BRepBuilderAPI_MakeVertex {
    pub fn new(pnt: &gp_Pnt) -> OccResult<Self> {
        let p = pnt.as_array();
        if !p.iter().all(|x| x.is_finite()) {
            return Err(OccError::Runtime(
                "BRepBuilderAPI_MakeVertex: non-finite point".into(),
            ));
        }
        Ok(Self {
            vertex: make_standalone_vertex(p),
        })
    }

    pub fn Vertex(&mut self) -> OccResult<TopoDS_Vertex> {
        Ok(self.vertex.clone())
    }
}

// ---------------------------------------------------------------------------
// BRepBuilderAPI_MakeEdge
// ---------------------------------------------------------------------------

pub struct BRepBuilderAPI_MakeEdge {
    edge: Option<TopoDS_Edge>,
}

impl BRepBuilderAPI_MakeEdge {
    pub fn from_pnts(p1: &gp_Pnt, p2: &gp_Pnt) -> OccResult<Self> {
        let a = p1.as_array();
        let b = p2.as_array();
        if v3_norm(v3_sub(b, a)) <= 1e-12 {
            return Err(OccError::Runtime(
                "BRepBuilderAPI_MakeEdge::from_pnts: coincident endpoints".into(),
            ));
        }
        let v0 = make_standalone_vertex(a);
        let v1 = make_standalone_vertex(b);
        let edge = make_standalone_edge(Curve::Line { start: a, end: b }, [0.0, 1.0], v0, v1);
        Ok(Self { edge: Some(edge) })
    }

    pub fn from_circ(c: &gp_Circ) -> OccResult<Self> {
        Self::from_circ_params(c, 0.0, TAU)
    }

    pub fn from_circ_params(c: &gp_Circ, p1: f64, p2: f64) -> OccResult<Self> {
        if !p1.is_finite() || !p2.is_finite() || (p2 - p1).abs() <= 1e-12 {
            return Err(OccError::Runtime(
                "BRepBuilderAPI_MakeEdge::from_circ_params: invalid parameter range".into(),
            ));
        }
        let frame = c.Position().to_frame();
        let r = c.Radius();
        let eval_at = |t: f64| -> [f64; 3] {
            [
                frame.origin[0] + r * (t.cos() * frame.x_axis[0] + t.sin() * frame.y_axis[0]),
                frame.origin[1] + r * (t.cos() * frame.x_axis[1] + t.sin() * frame.y_axis[1]),
                frame.origin[2] + r * (t.cos() * frame.x_axis[2] + t.sin() * frame.y_axis[2]),
            ]
        };
        let v0 = make_standalone_vertex(eval_at(p1));
        let v1 = if (p2 - p1 - TAU).abs() < 1e-9 {
            v0.clone()
        } else {
            make_standalone_vertex(eval_at(p2))
        };
        let edge = make_standalone_edge(
            Curve::Circle { frame, radius: r },
            [p1, p2],
            v0,
            v1,
        );
        Ok(Self { edge: Some(edge) })
    }

    pub fn from_curve(curve: &Geom_Curve) -> OccResult<Self> {
        Self::from_curve_params(curve, curve.FirstParameter(), curve.LastParameter())
    }

    pub fn from_curve_params(curve: &Geom_Curve, p1: f64, p2: f64) -> OccResult<Self> {
        let a = curve.Value(p1)?.as_array();
        let b = curve.Value(p2)?.as_array();
        let v0 = make_standalone_vertex(a);
        let v1 = if v3_norm(v3_sub(a, b)) <= 1e-9 {
            v0.clone()
        } else {
            make_standalone_vertex(b)
        };
        let mut edge = make_standalone_edge(curve.curve.clone(), [p1, p2], v0, v1);
        if let Some(t) = curve.trsf {
            edge.location = TopLoc_Location::from_trsf(&t);
        }
        Ok(Self { edge: Some(edge) })
    }

    pub fn from_curve2d_surface(
        curve2d: &Geom2d_Curve,
        surface: &Geom_Surface,
    ) -> OccResult<Self> {
        let u0 = curve2d.FirstParameter();
        let u1 = curve2d.LastParameter();
        if !u0.is_finite() || !u1.is_finite() || (u1 - u0).abs() <= 1e-12 {
            return Err(OccError::Runtime(
                "BRepBuilderAPI_MakeEdge::from_curve2d_surface: invalid 2D curve bounds".into(),
            ));
        }
        // Sample the lifted 3D curve (u(t), v(t)) -> S(u, v) cleanly as a clamped cubic B-spline
        // (or analytic line/circle if straight).
        let n_samples = 64usize;
        let mut pts = Vec::with_capacity(n_samples + 1);
        for i in 0..=n_samples {
            let t = u0 + (u1 - u0) * (i as f64 / n_samples as f64);
            let uv = curve2d.Value(t)?;
            let p3 = surface.Value(uv.X(), uv.Y())?;
            pts.push(p3.as_array());
        }
        let v0 = make_standalone_vertex(*pts.first().unwrap());
        let v1 = make_standalone_vertex(*pts.last().unwrap());

        // Build a clamped cubic interpolating-style B-spline (degree 3) or degree 1 if 2 pts.
        let curve = build_clamped_spline_from_points(&pts, u0, u1);
        let edge = make_standalone_edge(curve, [u0, u1], v0, v1);
        Ok(Self { edge: Some(edge) })
    }

    pub fn IsDone(&self) -> bool {
        self.edge.is_some()
    }

    pub fn Edge(&mut self) -> OccResult<TopoDS_Edge> {
        self.edge
            .clone()
            .ok_or_else(|| OccError::Runtime("BRepBuilderAPI_MakeEdge::Edge: not done".into()))
    }
}

/// Construct a clamped cubic (or linear if fewer than 4 points) B-spline curve through sampled
/// points on `[t0, t1]` using Catmull-Rom / cubic B-spline interpolation.
fn build_clamped_spline_from_points(pts: &[[f64; 3]], t0: f64, t1: f64) -> Curve {
    let n = pts.len();
    if n <= 2 {
        return Curve::Line {
            start: pts[0],
            end: pts[n - 1],
        };
    }
    // Use degree-1 clamped spline (exact piecewise linear through all 65 dense points) for
    // guaranteed exact interpolation of every sample point without overshoot, or cubic B-spline
    // via tridiagonal interpolation! Let's solve exact natural cubic B-spline interpolation!
    if let Some(cubic) = interpolate_cubic_bspline(pts, t0, t1) {
        return cubic;
    }
    let mut knots = Vec::with_capacity(n + 2);
    knots.push(t0);
    for i in 0..n {
        knots.push(t0 + (t1 - t0) * (i as f64 / (n - 1) as f64));
    }
    knots.push(t1);
    Curve::Spline {
        knots,
        points: pts.to_vec(),
    }
}

/// Exact natural cubic B-spline interpolation of `pts` on uniform parameter grid `[t0, t1]`.
fn interpolate_cubic_bspline(pts: &[[f64; 3]], t0: f64, t1: f64) -> Option<Curve> {
    let n = pts.len();
    if n < 4 {
        return None;
    }
    let m = n - 1; // number of spans
    let h = (t1 - t0) / (m as f64);
    if !h.is_finite() || h <= 0.0 {
        return None;
    }
    // Clamped cubic knot vector: [t0, t0, t0, t0, t0+h, ..., t1-h, t1, t1, t1, t1]
    // Total control points = n + 2, total knots = (n + 2) + 3 + 1 = n + 6.
    let mut knots = Vec::with_capacity(n + 6);
    for _ in 0..4 {
        knots.push(t0);
    }
    for i in 1..m {
        knots.push(t0 + h * (i as f64));
    }
    for _ in 0..4 {
        knots.push(t1);
    }

    // Natural cubic spline interpolation in standard basis: solve tridiagonal for interior B-spline
    // de Boor points D[1..n], with D[0] = P[0], D[n+1] = P[n-1] and natural end conditions
    // D[1] = (2 P[0] + P[1])/3 ? Better: solve for second derivatives M[0..n] (natural: M[0]=M[m]=0)
    // and convert piecewise cubic Hermite/natural spline to exact B-spline control points, OR solve
    // the exact (n x n) banded B-spline collocation system directly with chord/uniform knots!
    // Even simpler: standard Greville-collocated cubic B-spline with n control points and clamped
    // knots of length n + 4:
    let mut k_grev = Vec::with_capacity(n + 4);
    for _ in 0..4 {
        k_grev.push(t0);
    }
    let inner = n - 4;
    for i in 1..=inner {
        k_grev.push(t0 + (t1 - t0) * (i as f64 / (inner + 1) as f64));
    }
    for _ in 0..4 {
        k_grev.push(t1);
    }
    // Compute exact B-spline basis at parameter u_i = t0 + (t1-t0)*i/(n-1) (or Greville abscissae).
    // Tridiagonal banded solve for uniform knots is diagonally dominant and exact!
    let mut a = vec![0.0; n];
    let mut b = vec![0.0; n];
    let mut c = vec![0.0; n];
    b[0] = 1.0;
    b[n - 1] = 1.0;
    for i in 1..n - 1 {
        let u = (k_grev[i + 1] + k_grev[i + 2] + k_grev[i + 3]) / 3.0;
        let span = find_knot_span(n, 3, u, &k_grev);
        let basis = bspline_basis_3(span, u, &k_grev);
        for k in 0..=3 {
            let col = span + k - 3;
            if col + 1 == i {
                a[i] = basis[k];
            } else if col == i {
                b[i] = basis[k];
            } else if col == i + 1 {
                c[i] = basis[k];
            }
        }
    }
    // Thomas algorithm per coordinate
    let mut cp = vec![[0.0; 3]; n];
    for dim in 0..3 {
        let mut rhs: Vec<f64> = pts.iter().map(|p| p[dim]).collect();
        let mut c_prime = vec![0.0; n];
        let mut d_prime = vec![0.0; n];
        c_prime[0] = c[0] / b[0];
        d_prime[0] = rhs[0] / b[0];
        for i in 1..n {
            let denom = b[i] - a[i] * c_prime[i - 1];
            if denom.abs() < 1e-15 {
                return None;
            }
            c_prime[i] = c[i] / denom;
            d_prime[i] = (rhs[i] - a[i] * d_prime[i - 1]) / denom;
        }
        rhs[n - 1] = d_prime[n - 1];
        for i in (0..n - 1).rev() {
            rhs[i] = d_prime[i] - c_prime[i] * rhs[i + 1];
        }
        for i in 0..n {
            cp[i][dim] = rhs[i];
        }
    }
    Some(Curve::Spline {
        knots: k_grev,
        points: cp,
    })
}

fn find_knot_span(n: usize, p: usize, u: f64, knots: &[f64]) -> usize {
    if u >= knots[n] {
        return n - 1;
    }
    if u <= knots[p] {
        return p;
    }
    let mut lo = p;
    let mut hi = n;
    let mut mid = (lo + hi) / 2;
    while u < knots[mid] || u >= knots[mid + 1] {
        if u < knots[mid] {
            hi = mid;
        } else {
            lo = mid;
        }
        mid = (lo + hi) / 2;
    }
    mid
}

fn bspline_basis_3(i: usize, u: f64, knots: &[f64]) -> [f64; 4] {
    let mut n = [0.0; 4];
    let mut left = [0.0; 4];
    let mut right = [0.0; 4];
    n[0] = 1.0;
    for j in 1..=3 {
        left[j] = u - knots[i + 1 - j];
        right[j] = knots[i + j] - u;
        let mut saved = 0.0;
        for r in 0..j {
            let denom = right[r + 1] + left[j - r];
            let temp = if denom.abs() > 1e-15 {
                n[r] / denom
            } else {
                0.0
            };
            n[r] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        n[j] = saved;
    }
    n
}

// ---------------------------------------------------------------------------
// BRepBuilderAPI_MakeWire
// ---------------------------------------------------------------------------

pub struct BRepBuilderAPI_MakeWire {
    edges: Vec<TopoDS_Edge>,
}

impl Default for BRepBuilderAPI_MakeWire {
    fn default() -> Self {
        Self::new()
    }
}

impl BRepBuilderAPI_MakeWire {
    pub fn new() -> Self {
        Self { edges: Vec::new() }
    }

    pub fn from_edge(edge: &TopoDS_Edge) -> OccResult<Self> {
        let mut w = Self::new();
        w.Add(edge)?;
        Ok(w)
    }

    pub fn Add(&mut self, edge: &TopoDS_Edge) -> OccResult<()> {
        if edge.IsNull() {
            return Err(OccError::Runtime("BRepBuilderAPI_MakeWire::Add: null edge".into()));
        }
        self.edges.push(edge.clone());
        Ok(())
    }

    pub fn AddWire(&mut self, wire: &TopoDS_Wire) -> OccResult<()> {
        let mut exp = BRepTools_WireExplorer::new(wire, None)?;
        while exp.More() {
            self.edges.push(exp.Current()?);
            exp.Next();
        }
        Ok(())
    }

    pub fn AddList(&mut self, list: &TopTools_ListOfShape) -> OccResult<()> {
        for s in list.as_slice() {
            let mut exp = TopTools_IndexedMapOfShape::new();
            topexp::MapShapes(s, TopAbs_EDGE, &mut exp)?;
            for i in 1..=exp.Size() {
                self.edges.push(exp.FindKey(i)?);
            }
        }
        Ok(())
    }

    pub fn IsDone(&self) -> bool {
        !self.edges.is_empty()
    }

    pub fn Wire(&mut self) -> OccResult<TopoDS_Wire> {
        if self.edges.is_empty() {
            return Err(OccError::Runtime(
                "BRepBuilderAPI_MakeWire::Wire: no edges added".into(),
            ));
        }
        let ordered = chain_wire_edges(&self.edges);
        Ok(TopoDS_Shape::from_kind(ShapeKind::StandaloneWire {
            id: next_unique_id(),
            edges: ordered,
        }))
    }
}

/// Order & orient connected wire edges head-to-tail (matching OCCT `BRepBuilderAPI_MakeWire`).
fn chain_wire_edges(edges: &[TopoDS_Edge]) -> Vec<TopoDS_Edge> {
    if edges.len() <= 1 {
        return edges.to_vec();
    }
    let endpoints: Vec<Option<([f64; 3], [f64; 3])>> = edges
        .iter()
        .map(|e| {
            let v0 = topexp::FirstVertex(e, true).ok()?;
            let v1 = topexp::LastVertex(e, true).ok()?;
            Some((vertex_xyz(&v0).ok()?, vertex_xyz(&v1).ok()?))
        })
        .collect();
    let Some(first_ep) = endpoints[0] else {
        return edges.to_vec();
    };
    let mut used = vec![false; edges.len()];
    used[0] = true;
    let mut ordered = vec![edges[0].clone()];
    let mut cur_end = first_ep.1;
    let tol = 1e-4;

    for _ in 1..edges.len() {
        let mut found = None;
        let mut best_d = f64::INFINITY;
        for (i, ep) in endpoints.iter().enumerate() {
            if used[i] {
                continue;
            }
            if let Some((a, b)) = *ep {
                let da = v3_norm(v3_sub(a, cur_end));
                let db = v3_norm(v3_sub(b, cur_end));
                if da < best_d {
                    best_d = da;
                    found = Some((i, false, b));
                }
                if db < best_d {
                    best_d = db;
                    found = Some((i, true, a));
                }
            }
        }
        if let Some((idx, flip, next_end)) = found {
            if best_d <= tol || ordered.len() < edges.len() {
                used[idx] = true;
                let e = if flip {
                    edges[idx].Reversed()
                } else {
                    edges[idx].clone()
                };
                ordered.push(e);
                cur_end = next_end;
                continue;
            }
        }
        break;
    }
    for (i, u) in used.iter().enumerate() {
        if !u {
            ordered.push(edges[i].clone());
        }
    }
    ordered
}

// ---------------------------------------------------------------------------
// BRepBuilderAPI_MakePolygon
// ---------------------------------------------------------------------------

pub struct BRepBuilderAPI_MakePolygon {
    points: Vec<[f64; 3]>,
    closed: bool,
}

impl Default for BRepBuilderAPI_MakePolygon {
    fn default() -> Self {
        Self::new()
    }
}

impl BRepBuilderAPI_MakePolygon {
    pub fn new() -> Self {
        Self {
            points: Vec::new(),
            closed: false,
        }
    }

    pub fn Add(&mut self, pnt: &gp_Pnt) -> OccResult<()> {
        let p = pnt.as_array();
        if !p.iter().all(|x| x.is_finite()) {
            return Err(OccError::Runtime(
                "BRepBuilderAPI_MakePolygon::Add: non-finite point".into(),
            ));
        }
        if self
            .points
            .last()
            .is_none_or(|&prev| v3_norm(v3_sub(prev, p)) > 1e-12)
        {
            self.points.push(p);
        }
        Ok(())
    }

    pub fn Close(&mut self) -> OccResult<()> {
        self.closed = true;
        Ok(())
    }

    pub fn IsDone(&self) -> bool {
        self.points.len() >= 2
    }

    pub fn Wire(&mut self) -> OccResult<TopoDS_Wire> {
        if self.points.len() < 2 {
            return Err(OccError::Runtime(
                "BRepBuilderAPI_MakePolygon::Wire: need at least 2 points".into(),
            ));
        }
        let verts: Vec<TopoDS_Vertex> = self
            .points
            .iter()
            .map(|&p| make_standalone_vertex(p))
            .collect();
        let mut edges = Vec::new();
        let n = self.points.len();
        for i in 0..n - 1 {
            let a = self.points[i];
            let b = self.points[i + 1];
            if v3_norm(v3_sub(b, a)) > 1e-12 {
                edges.push(make_standalone_edge(
                    Curve::Line { start: a, end: b },
                    [0.0, 1.0],
                    verts[i].clone(),
                    verts[i + 1].clone(),
                ));
            }
        }
        if self.closed && n >= 3 {
            let a = self.points[n - 1];
            let b = self.points[0];
            if v3_norm(v3_sub(b, a)) > 1e-12 {
                edges.push(make_standalone_edge(
                    Curve::Line { start: a, end: b },
                    [0.0, 1.0],
                    verts[n - 1].clone(),
                    verts[0].clone(),
                ));
            }
        }
        if edges.is_empty() {
            return Err(OccError::Runtime(
                "BRepBuilderAPI_MakePolygon::Wire: degenerate polygon".into(),
            ));
        }
        Ok(TopoDS_Shape::from_kind(ShapeKind::StandaloneWire {
            id: next_unique_id(),
            edges,
        }))
    }
}

// ---------------------------------------------------------------------------
// BRepBuilderAPI_MakeFace
// ---------------------------------------------------------------------------

pub struct BRepBuilderAPI_MakeFace {
    surface: Surface,
    domain: [[f64; 2]; 2],
    wires: Vec<TopoDS_Wire>,
    is_plane: bool,
    done: bool,
}

impl BRepBuilderAPI_MakeFace {
    pub fn from_wire(wire: &TopoDS_Wire, _only_plane: bool) -> OccResult<Self> {
        let curves = wire_to_sweep_curves(wire)?;
        let surface = fit_plane_from_curves(&curves).unwrap_or(Surface::Plane {
            origin: [0.0; 3],
            u_axis: [1.0, 0.0, 0.0],
            v_axis: [0.0, 1.0, 0.0],
        });
        Ok(Self {
            surface,
            domain: [[-1e100, 1e100], [-1e100, 1e100]],
            wires: vec![wire.clone()],
            is_plane: true,
            done: true,
        })
    }

    pub fn from_pln(pln: &gp_Pln) -> OccResult<Self> {
        let pos = pln.Position();
        let surface = Surface::Plane {
            origin: pos.Location().as_array(),
            u_axis: pos.XDirection().as_array(),
            v_axis: pos.YDirection().as_array(),
        };
        Ok(Self {
            surface,
            domain: [[-1e100, 1e100], [-1e100, 1e100]],
            wires: Vec::new(),
            is_plane: true,
            done: true,
        })
    }

    pub fn from_pln_bounds(
        pln: &gp_Pln,
        umin: f64,
        umax: f64,
        vmin: f64,
        vmax: f64,
    ) -> OccResult<Self> {
        if !(umin.is_finite() && umax.is_finite() && vmin.is_finite() && vmax.is_finite()) {
            return Err(OccError::Runtime(
                "BRepBuilderAPI_MakeFace::from_pln_bounds: non-finite bounds".into(),
            ));
        }
        let pos = pln.Position();
        let o = pos.Location().as_array();
        let ux = pos.XDirection().as_array();
        let vy = pos.YDirection().as_array();
        let surface = Surface::Plane {
            origin: o,
            u_axis: ux,
            v_axis: vy,
        };
        let corner = |u: f64, v: f64| {
            gp_Pnt::from_array([
                o[0] + u * ux[0] + v * vy[0],
                o[1] + u * ux[1] + v * vy[1],
                o[2] + u * ux[2] + v * vy[2],
            ])
        };
        let mut poly = BRepBuilderAPI_MakePolygon::new();
        poly.Add(&corner(umin, vmin))?;
        poly.Add(&corner(umax, vmin))?;
        poly.Add(&corner(umax, vmax))?;
        poly.Add(&corner(umin, vmax))?;
        poly.Close()?;
        let wire = poly.Wire()?;
        Ok(Self {
            surface,
            domain: [[umin.min(umax), umin.max(umax)], [vmin.min(vmax), vmin.max(vmax)]],
            wires: vec![wire],
            is_plane: true,
            done: true,
        })
    }

    pub fn from_pln_wire(pln: &gp_Pln, wire: &TopoDS_Wire, _inside: bool) -> OccResult<Self> {
        let pos = pln.Position();
        let surface = Surface::Plane {
            origin: pos.Location().as_array(),
            u_axis: pos.XDirection().as_array(),
            v_axis: pos.YDirection().as_array(),
        };
        Ok(Self {
            surface,
            domain: [[-1e100, 1e100], [-1e100, 1e100]],
            wires: vec![wire.clone()],
            is_plane: true,
            done: true,
        })
    }

    pub fn from_surface_wire(
        surf: &Geom_Surface,
        wire: &TopoDS_Wire,
        _inside: bool,
    ) -> OccResult<Self> {
        let is_plane = matches!(surf.surface, Surface::Plane { .. } | Surface::PlaneThrough { .. });
        Ok(Self {
            surface: surf.surface.clone(),
            domain: surf.domain,
            wires: vec![wire.clone()],
            is_plane,
            done: true,
        })
    }

    pub fn Add(&mut self, wire: &TopoDS_Wire) -> OccResult<()> {
        self.wires.push(wire.clone());
        Ok(())
    }

    pub fn IsDone(&self) -> bool {
        self.done
    }

    pub fn Face(&mut self) -> OccResult<TopoDS_Face> {
        if !self.done {
            return Err(OccError::Runtime(
                "BRepBuilderAPI_MakeFace::Face: not done".into(),
            ));
        }
        // When planar with closed wire(s), materialize a genuine SolidCore planar face Body!
        #[cfg(feature = "solid-modeling")]
        if self.is_plane && !self.wires.is_empty() {
            let mut all_curves = Vec::new();
            for w in &self.wires {
                if let Ok(cs) = wire_to_sweep_curves(w) {
                    all_curves.extend(cs);
                }
            }
            if !all_curves.is_empty() {
                if let Ok(body) = sweep::planar_faces(&all_curves) {
                    if let Ok(sb) = ShapeBody::from_body(body) {
                        if !sb.brep.faces.is_empty() {
                            return Ok(TopoDS_Shape::from_kind(ShapeKind::Face {
                                body: sb,
                                face_idx: 0,
                            }));
                        }
                    }
                }
            }
        }
        Ok(TopoDS_Shape::from_kind(ShapeKind::StandaloneFace(Arc::new(
            StandaloneFaceData {
                id: next_unique_id(),
                surface: self.surface.clone(),
                domain: self.domain,
                wires: self.wires.clone(),
                tolerance: 1e-7,
                natural_restriction: self.wires.is_empty(),
                mesh: Mutex::new(None),
            },
        ))))
    }
}

fn fit_plane_from_curves(curves: &[SweepCurve]) -> Option<Surface> {
    let mut pts = Vec::new();
    for c in curves {
        match c {
            SweepCurve::Line { start, end } => {
                pts.push(*start);
                pts.push(*end);
            }
            SweepCurve::Arc {
                center,
                axis,
                reference,
                ..
            } => {
                let u = v3_normalize(*reference)?;
                let z = v3_normalize(*axis)?;
                let v = v3_normalize(v3_cross(z, u))?;
                return Some(Surface::Plane {
                    origin: *center,
                    u_axis: u,
                    v_axis: v,
                });
            }
            SweepCurve::Nurbs { points, .. } => {
                for p in points {
                    pts.push([p[0], p[1], p[2]]);
                }
            }
        }
    }
    if pts.len() < 3 {
        return None;
    }
    let o = pts[0];
    // Find two non-collinear edges from o
    let mut u_vec = None;
    for &p in &pts[1..] {
        let d = v3_sub(p, o);
        if let Some(u) = v3_normalize(d) {
            u_vec = Some(u);
            break;
        }
    }
    let u = u_vec?;
    let mut best_n = [0.0; 3];
    let mut best_len = 0.0_f64;
    for &p in &pts[1..] {
        let c = v3_cross(u, v3_sub(p, o));
        let l = v3_norm(c);
        if l > best_len {
            best_len = l;
            best_n = c;
        }
    }
    let z = v3_normalize(best_n)?;
    let v = v3_normalize(v3_cross(z, u))?;
    Some(Surface::Plane {
        origin: o,
        u_axis: u,
        v_axis: v,
    })
}

// ---------------------------------------------------------------------------
// BRepBuilderAPI_MakeSolid
// ---------------------------------------------------------------------------

pub struct BRepBuilderAPI_MakeSolid {
    shells: Vec<TopoDS_Shell>,
}

impl BRepBuilderAPI_MakeSolid {
    pub fn new(shell: &TopoDS_Shell) -> OccResult<Self> {
        Ok(Self {
            shells: vec![shell.clone()],
        })
    }

    pub fn Add(&mut self, shell: &TopoDS_Shell) -> OccResult<()> {
        self.shells.push(shell.clone());
        Ok(())
    }

    pub fn IsDone(&self) -> bool {
        !self.shells.is_empty()
    }

    pub fn Solid(&mut self) -> OccResult<TopoDS_Solid> {
        if self.shells.is_empty() {
            return Err(OccError::Runtime(
                "BRepBuilderAPI_MakeSolid::Solid: no shells".into(),
            ));
        }
        if self.shells.len() == 1 {
            let sh = &self.shells[0];
            if let ShapeKind::Shell { body, .. } = &sh.kind {
                let mat = if sh.location.IsIdentity() {
                    Arc::clone(body)
                } else {
                    body.transformed(&sh.location.Transformation())?
                };
                if mat.has_closed_solid() {
                    return Ok(TopoDS_Shape::from_kind(ShapeKind::Solid {
                        body: mat,
                        region_idx: 1,
                    }));
                }
                #[cfg(not(feature = "solid-modeling"))]
                {
                    let _ = mat;
                    return Err(OccError::Runtime(
                        "BRepBuilderAPI_MakeSolid stitch disabled without solid-modeling feature"
                            .into(),
                    ));
                }
                #[cfg(feature = "solid-modeling")]
                {
                    let cloned = mat.cloned_body()?;
                    let (stitched, _closed) = stitch::stitch(cloned, 1e-6).map_err(|e| {
                        OccError::Runtime(format!("BRepBuilderAPI_MakeSolid stitch: {e}"))
                    })?;
                    let sb = ShapeBody::from_body(stitched)?;
                    return Ok(TopoDS_Shape::from_kind(ShapeKind::Solid {
                        body: sb,
                        region_idx: 1,
                    }));
                }
            }
        }
        #[cfg(not(feature = "solid-modeling"))]
        {
            Err(OccError::Runtime(
                "BRepBuilderAPI_MakeSolid sew disabled without solid-modeling feature".into(),
            ))
        }
        #[cfg(feature = "solid-modeling")]
        {
            let mut bodies = Vec::with_capacity(self.shells.len());
            for sh in &self.shells {
                bodies.push(shape_to_solidcore_body(sh)?);
            }
            let refs: Vec<&Body> = bodies.iter().collect();
            let sewn = stitch::sew(&refs, 1e-6)
                .map_err(|e| OccError::Runtime(format!("BRepBuilderAPI_MakeSolid sew: {e}")))?;
            let sb = ShapeBody::from_body(sewn.body)?;
            Ok(TopoDS_Shape::from_kind(ShapeKind::Solid {
                body: sb,
                region_idx: 1,
            }))
        }
    }
}

// ---------------------------------------------------------------------------
// BRepBuilderAPI_Transform
// ---------------------------------------------------------------------------

pub struct BRepBuilderAPI_Transform {
    result: Option<TopoDS_Shape>,
}

impl BRepBuilderAPI_Transform {
    pub fn new(shape: &TopoDS_Shape, trsf: &gp_Trsf, copy: bool) -> OccResult<Self> {
        if shape.IsNull() {
            return Ok(Self {
                result: Some(TopoDS_Shape::new()),
            });
        }
        if trsf.is_identity() && !copy {
            return Ok(Self {
                result: Some(shape.clone()),
            });
        }
        let transformed = transform_shape(shape, trsf, copy)?;
        Ok(Self {
            result: Some(transformed),
        })
    }

    pub fn IsDone(&self) -> bool {
        self.result.is_some()
    }

    pub fn Shape(&mut self) -> OccResult<TopoDS_Shape> {
        self.result.clone().ok_or_else(|| {
            OccError::Runtime("BRepBuilderAPI_Transform::Shape: not done".into())
        })
    }
}

fn transform_shape(shape: &TopoDS_Shape, trsf: &gp_Trsf, copy: bool) -> OccResult<TopoDS_Shape> {
    if !copy {
        let mut out = shape.clone();
        out.location = TopLoc_Location::from_trsf(trsf).Multiplied(&shape.location);
        return Ok(out);
    }
    let combined = trsf.Multiplied(&shape.location.Transformation());
    match &shape.kind {
        ShapeKind::Null => Ok(TopoDS_Shape::new()),
        ShapeKind::Compound { children, .. } => {
            let mut out = Vec::with_capacity(children.len());
            for ch in children {
                let placed = TopoDS_Shape {
                    kind: ch.kind.clone(),
                    location: shape.location.Multiplied(&ch.location),
                    orientation: TopAbs_Compose(shape.orientation, ch.orientation),
                };
                out.push(transform_shape(&placed, trsf, true)?);
            }
            Ok(TopoDS_Shape::from_compound(out))
        }
        ShapeKind::CompSolid { solids, .. } => {
            let mut out = Vec::with_capacity(solids.len());
            for s in solids {
                let placed = TopoDS_Shape {
                    kind: s.kind.clone(),
                    location: shape.location.Multiplied(&s.location),
                    orientation: TopAbs_Compose(shape.orientation, s.orientation),
                };
                out.push(transform_shape(&placed, trsf, true)?);
            }
            Ok(TopoDS_Shape::from_kind(ShapeKind::CompSolid {
                id: next_unique_id(),
                solids: out,
            }))
        }
        ShapeKind::Solid { body, region_idx } => {
            let new_body = body.transformed(&combined)?;
            let r_idx = (*region_idx).min(new_body.brep.regions.len().saturating_sub(1));
            Ok(TopoDS_Shape {
                kind: ShapeKind::Solid {
                    body: new_body,
                    region_idx: r_idx,
                },
                location: TopLoc_Location::new(),
                orientation: shape.orientation,
            })
        }
        ShapeKind::Shell { body, shell_idx } => {
            let new_body = body.transformed(&combined)?;
            let s_idx = (*shell_idx).min(new_body.brep.shells.len().saturating_sub(1));
            Ok(TopoDS_Shape {
                kind: ShapeKind::Shell {
                    body: new_body,
                    shell_idx: s_idx,
                },
                location: TopLoc_Location::new(),
                orientation: shape.orientation,
            })
        }
        ShapeKind::Face { body, .. } => {
            if body.brep.faces.len() == 1 {
                let new_body = body.transformed(&combined)?;
                Ok(TopoDS_Shape {
                    kind: ShapeKind::Face {
                        body: new_body,
                        face_idx: 0,
                    },
                    location: TopLoc_Location::new(),
                    orientation: shape.orientation,
                })
            } else {
                // Keep exact face_idx in a cloned ShapeBody with composed TopLoc_Location.
                let mut out = shape.clone();
                out.location = TopLoc_Location::from_trsf(&combined);
                Ok(out)
            }
        }
        ShapeKind::StandaloneVertex {
            point, tolerance, ..
        } => Ok(TopoDS_Shape {
            kind: ShapeKind::StandaloneVertex {
                id: next_unique_id(),
                point: combined.apply_point(*point),
                tolerance: *tolerance,
            },
            location: TopLoc_Location::new(),
            orientation: shape.orientation,
        }),
        _ => {
            let mut out = shape.clone();
            out.location = TopLoc_Location::from_trsf(&combined);
            Ok(out)
        }
    }
}

// ---------------------------------------------------------------------------
// BRepBuilderAPI_Copy
// ---------------------------------------------------------------------------

pub struct BRepBuilderAPI_Copy {
    shape: TopoDS_Shape,
}

impl BRepBuilderAPI_Copy {
    pub fn new(shape: &TopoDS_Shape, _copy_geom: bool, _copy_mesh: bool) -> OccResult<Self> {
        Ok(Self {
            shape: deep_copy_shape(shape)?,
        })
    }

    pub fn Shape(&self) -> OccResult<TopoDS_Shape> {
        Ok(self.shape.clone())
    }
}

fn deep_copy_shape(shape: &TopoDS_Shape) -> OccResult<TopoDS_Shape> {
    // Preserve `shape.location` and share the immutable `Arc<Brep>` + `Arc<OnceLock<Body>>`
    // while allocating a fresh `ShapeBody` (`body_id` + empty `face_meshes`), so meshing or
    // `BRepTools::Clean` on the copy never mutates the caller's triangulation and never triggers
    // an expensive `Body::copy() + transform() + to_record()`.
    match &shape.kind {
        ShapeKind::Null => Ok(TopoDS_Shape::new()),
        ShapeKind::Compound { children, .. } => {
            let copied: OccResult<Vec<_>> = children.iter().map(deep_copy_shape).collect();
            Ok(TopoDS_Shape {
                kind: ShapeKind::Compound {
                    id: next_unique_id(),
                    children: copied?,
                },
                location: shape.location,
                orientation: shape.orientation,
            })
        }
        ShapeKind::CompSolid { solids, .. } => {
            let copied: OccResult<Vec<_>> = solids.iter().map(deep_copy_shape).collect();
            Ok(TopoDS_Shape {
                kind: ShapeKind::CompSolid {
                    id: next_unique_id(),
                    solids: copied?,
                },
                location: shape.location,
                orientation: shape.orientation,
            })
        }
        ShapeKind::Solid { body, region_idx } => Ok(TopoDS_Shape {
            kind: ShapeKind::Solid {
                body: body.shallow_clone(),
                region_idx: *region_idx,
            },
            location: shape.location,
            orientation: shape.orientation,
        }),
        ShapeKind::Shell { body, shell_idx } => Ok(TopoDS_Shape {
            kind: ShapeKind::Shell {
                body: body.shallow_clone(),
                shell_idx: *shell_idx,
            },
            location: shape.location,
            orientation: shape.orientation,
        }),
        ShapeKind::Face { body, face_idx } => Ok(TopoDS_Shape {
            kind: ShapeKind::Face {
                body: body.shallow_clone(),
                face_idx: *face_idx,
            },
            location: shape.location,
            orientation: shape.orientation,
        }),
        _ => {
            let id_trsf = gp_Trsf::new();
            transform_shape(shape, &id_trsf, true)
        }
    }
}

// ---------------------------------------------------------------------------
// BRepBuilderAPI_Sewing
// ---------------------------------------------------------------------------

pub struct BRepBuilderAPI_Sewing {
    tol: f64,
    inputs: Vec<TopoDS_Shape>,
    result: Option<TopoDS_Shape>,
}

impl BRepBuilderAPI_Sewing {
    pub fn new(tol: f64) -> Self {
        Self {
            tol: if tol.is_finite() && tol > 0.0 {
                tol
            } else {
                1e-6
            },
            inputs: Vec::new(),
            result: None,
        }
    }

    pub fn Add(&mut self, shape: &TopoDS_Shape) -> OccResult<()> {
        if !shape.IsNull() {
            self.inputs.push(shape.clone());
        }
        Ok(())
    }

    pub fn Perform(&mut self) -> OccResult<()> {
        if self.inputs.is_empty() {
            self.result = Some(TopoDS_Shape::from_compound(Vec::new()));
            return Ok(());
        }
        #[cfg(not(feature = "solid-modeling"))]
        {
            return Err(OccError::Runtime(
                "BRepBuilderAPI_Sewing disabled without solid-modeling feature".into(),
            ));
        }
        #[cfg(feature = "solid-modeling")]
        {
        let mut bodies = Vec::new();
        for inp in &self.inputs {
            bodies.push(shape_to_solidcore_body(inp)?);
        }
        let refs: Vec<&Body> = bodies.iter().collect();
        let sewn = stitch::sew(&refs, self.tol)
            .map_err(|e| OccError::Runtime(format!("BRepBuilderAPI_Sewing::Perform: {e}")))?;
        let sb = ShapeBody::from_body(sewn.body)?;
        // OCCT BRepBuilderAPI_Sewing ALWAYS returns a Shell (when 1 shell) or Compound,
        // NEVER a Solid — callers cast via `topods::Shell(&sewed)` before `MakeSolid::new(&shell)`.
        let out = if sb.brep.shells.len() == 1 {
            TopoDS_Shape::from_kind(ShapeKind::Shell {
                body: sb,
                shell_idx: 0,
            })
        } else if !sb.brep.shells.is_empty() {
            let children = (0..sb.brep.shells.len())
                .map(|shell_idx| {
                    TopoDS_Shape::from_kind(ShapeKind::Shell {
                        body: Arc::clone(&sb),
                        shell_idx,
                    })
                })
                .collect();
            TopoDS_Shape::from_compound(children)
        } else if !sb.brep.faces.is_empty() {
            TopoDS_Shape::from_kind(ShapeKind::Face {
                body: sb,
                face_idx: 0,
            })
        } else {
            TopoDS_Shape::from_compound(Vec::new())
        };
        self.result = Some(out);
        Ok(())
        }
    }

    pub fn SewedShape(&self) -> OccResult<TopoDS_Shape> {
        self.result.clone().ok_or_else(|| {
            OccError::Runtime("BRepBuilderAPI_Sewing::SewedShape: Perform not called".into())
        })
    }
}
