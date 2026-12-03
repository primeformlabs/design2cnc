//! Pure-Rust SolidCore implementation of `OCC.Core.BRepClass` (`BRepClass_FaceClassifier`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::{gp_Pnt, gp_Pnt2d, v3_cross, v3_dot, v3_norm, v3_sub};
use crate::sc::BRepTopAdaptor::BRepTopAdaptor_FClass2d;
use crate::sc::TopAbs::{TopAbs_EDGE, TopAbs_IN, TopAbs_ON, TopAbs_OUT, TopAbs_State};
use crate::sc::TopExp::topexp;
use crate::sc::TopTools::TopTools_IndexedMapOfShape;
use crate::sc::TopoDS::{ShapeKind, TopoDS_Face};
use solidcore::eval::CurveEval;
use solidcore_record::brep::{Curve, Loop, Surface};

pub struct BRepClass_FaceClassifier {
    state: TopAbs_State,
}

impl BRepClass_FaceClassifier {
    pub fn new(face: &TopoDS_Face, pnt: &gp_Pnt, tol: f64) -> OccResult<Self> {
        let tol = if tol.is_finite() && tol > 0.0 {
            tol
        } else {
            1e-7
        };
        let p_world = pnt.as_array();
        let p_local = if face.location.IsIdentity() {
            p_world
        } else {
            face.location
                .Transformation()
                .Inverted()?
                .apply_point(p_world)
        };

        let state = match &face.kind {
            ShapeKind::Face { body, face_idx } => {
                let brep_face = body.brep.faces.get(*face_idx).ok_or_else(|| {
                    OccError::Runtime(format!(
                        "BRepClass_FaceClassifier: face {face_idx} out of range"
                    ))
                })?;
                let (sc_body, order) = body.body_and_order()?;

                // 1. Check boundary distance (vertices & edges of this face) first so points
                //    within `tol` of the boundary return `TopAbs_ON` (matching OCCT).
                let mut on_boundary = false;
                for lp in &brep_face.loops {
                    match lp {
                        Loop::Edges { edges } => {
                            for oe in edges {
                                let ei = oe.edge as usize;
                                if let Some(ed) = body.brep.edges.get(ei) {
                                    for &vi in &ed.vertices {
                                        if let Some(v) = body.brep.vertices.get(vi as usize) {
                                            if v3_norm(v3_sub(p_local, v.point)) <= tol {
                                                on_boundary = true;
                                                break;
                                            }
                                        }
                                    }
                                }
                                if on_boundary {
                                    break;
                                }
                                if let Ok(Some(ep)) =
                                    sc_body.edge_closest_point(order, ei, p_local)
                                {
                                    if ep.distance <= tol {
                                        on_boundary = true;
                                        break;
                                    }
                                }
                            }
                        }
                        Loop::Vertex { vertex } => {
                            if let Some(v) = body.brep.vertices.get(*vertex as usize) {
                                if v3_norm(v3_sub(p_local, v.point)) <= tol {
                                    on_boundary = true;
                                }
                            }
                        }
                    }
                    if on_boundary {
                        break;
                    }
                }

                if on_boundary {
                    TopAbs_ON
                } else {
                    // 2. Interior test on exact trimmed face.
                    let on_face = sc_body
                        .point_on_face(order, *face_idx, p_local, tol)
                        .ok()
                        .flatten()
                        .is_some()
                        || body.query().face_contains(*face_idx, p_local.into(), tol);
                    if on_face {
                        TopAbs_IN
                    } else {
                        TopAbs_OUT
                    }
                }
            }
            ShapeKind::StandaloneFace(f) => {
                classify_point_on_standalone_face(&f.surface, f.domain, &f.wires, p_local, tol)
            }
            _ => {
                return Err(OccError::Runtime(
                    "BRepClass_FaceClassifier::new: shape is not a face".into(),
                ));
            }
        };

        Ok(Self { state })
    }

    pub fn new_2d(face: &TopoDS_Face, pnt2d: &gp_Pnt2d, tol: f64) -> OccResult<Self> {
        let fclass = BRepTopAdaptor_FClass2d::new(face, tol)?;
        let state = fclass.Perform(pnt2d, true)?;
        Ok(Self { state })
    }

    pub fn State(&self) -> TopAbs_State {
        self.state
    }
}

fn classify_point_on_standalone_face(
    surface: &Surface,
    domain: [[f64; 2]; 2],
    wires: &[crate::sc::TopoDS::TopoDS_Wire],
    p: [f64; 3],
    tol: f64,
) -> TopAbs_State {
    if let Surface::Plane {
        origin,
        u_axis,
        v_axis,
    } = surface
    {
        let n_raw = v3_cross(*u_axis, *v_axis);
        let n_len = v3_norm(n_raw);
        if n_len <= 1e-15 {
            return TopAbs_OUT;
        }
        let normal = [n_raw[0] / n_len, n_raw[1] / n_len, n_raw[2] / n_len];
        let diff = v3_sub(p, *origin);
        let plane_dist = v3_dot(diff, normal).abs();
        if plane_dist > tol {
            return TopAbs_OUT;
        }
        let u_len2 = v3_dot(*u_axis, *u_axis).max(1e-30);
        let v_len2 = v3_dot(*v_axis, *v_axis).max(1e-30);
        let pu = v3_dot(diff, *u_axis) / u_len2;
        let pv = v3_dot(diff, *v_axis) / v_len2;

        if wires.is_empty() {
            let [[u0, u1], [v0, v1]] = domain;
            let (umin, umax) = (u0.min(u1), u0.max(u1));
            let (vmin, vmax) = (v0.min(v1), v0.max(v1));
            if pu < umin - tol || pu > umax + tol || pv < vmin - tol || pv > vmax + tol {
                return TopAbs_OUT;
            }
            if (pu - umin).abs() <= tol
                || (pu - umax).abs() <= tol
                || (pv - vmin).abs() <= tol
                || (pv - vmax).abs() <= tol
            {
                return TopAbs_ON;
            }
            return TopAbs_IN;
        }

        let mut inside_count = 0usize;
        for w in wires {
            let poly = sample_wire_2d(w, *origin, *u_axis, *v_axis, u_len2, v_len2);
            if poly.len() < 2 {
                continue;
            }
            let dist = point_to_polygon_dist([pu, pv], &poly);
            if dist <= tol {
                return TopAbs_ON;
            }
            if point_in_polygon_2d([pu, pv], &poly) {
                inside_count += 1;
            }
        }
        if inside_count % 2 == 1 {
            TopAbs_IN
        } else {
            TopAbs_OUT
        }
    } else {
        TopAbs_OUT
    }
}

fn sample_wire_2d(
    wire: &crate::sc::TopoDS::TopoDS_Wire,
    origin: [f64; 3],
    u_axis: [f64; 3],
    v_axis: [f64; 3],
    u_len2: f64,
    v_len2: f64,
) -> Vec<[f64; 2]> {
    let mut out = Vec::new();
    let mut edge_map = TopTools_IndexedMapOfShape::new();
    if topexp::MapShapes(wire, TopAbs_EDGE, &mut edge_map).is_err() {
        return out;
    }
    for i in 1..=edge_map.Size() {
        let Ok(edge) = edge_map.FindKey(i) else { continue };
        let Ok((curve, [t0, t1], nurbs)) = edge.edge_curve_and_interval() else {
            continue;
        };
        let trsf = edge.location.Transformation();
        let is_id = edge.location.IsIdentity();
        let segs = match curve {
            Curve::Line { .. } => 1usize,
            Curve::Circle { .. } | Curve::Ellipse { .. } => 32usize,
            _ => 16usize,
        };
        let c = nurbs.as_ref().unwrap_or(&curve);
        if let Ok(kc) = solidcore_convert::curve(c) {
            if let Ok(ev) = CurveEval::new(&kc) {
                for s in 0..segs {
                    let t = t0 + (t1 - t0) * (s as f64 / segs as f64);
                    if let Some(pt) = ev.point(t) {
                        let p = if is_id {
                            [pt.x, pt.y, pt.z]
                        } else {
                            trsf.apply_point([pt.x, pt.y, pt.z])
                        };
                        let d = v3_sub(p, origin);
                        out.push([v3_dot(d, u_axis) / u_len2, v3_dot(d, v_axis) / v_len2]);
                    }
                }
            }
        }
    }
    out
}

pub(crate) fn point_to_polygon_dist(p: [f64; 2], poly: &[[f64; 2]]) -> f64 {
    let mut best = f64::INFINITY;
    let n = poly.len();
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        let d = point_to_segment_dist_2d(p, a, b);
        if d < best {
            best = d;
        }
    }
    best
}

pub(crate) fn point_to_segment_dist_2d(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let abx = b[0] - a[0];
    let aby = b[1] - a[1];
    let apx = p[0] - a[0];
    let apy = p[1] - a[1];
    let ab2 = abx * abx + aby * aby;
    let t = if ab2 <= 1e-30 {
        0.0
    } else {
        ((apx * abx + apy * aby) / ab2).clamp(0.0, 1.0)
    };
    let dx = p[0] - (a[0] + t * abx);
    let dy = p[1] - (a[1] + t * aby);
    dx.hypot(dy)
}

pub(crate) fn point_in_polygon_2d(p: [f64; 2], poly: &[[f64; 2]]) -> bool {
    let mut inside = false;
    let n = poly.len();
    let mut j = n.saturating_sub(1);
    for i in 0..n {
        let pi = poly[i];
        let pj = poly[j];
        let cond = ((pi[1] > p[1]) != (pj[1] > p[1]))
            && (p[0] < (pj[0] - pi[0]) * (p[1] - pi[1]) / (pj[1] - pi[1]) + pi[0]);
        if cond {
            inside = !inside;
        }
        j = i;
    }
    inside
}
