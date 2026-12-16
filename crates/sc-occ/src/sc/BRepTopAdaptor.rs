//! Pure-Rust SolidCore implementation of `OCC.Core.BRepTopAdaptor` (`BRepTopAdaptor_FClass2d`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::{gp_Pnt, gp_Pnt2d, gp_Trsf, gp_Vec, v3_norm};
use crate::sc::BRepAdaptor::BRepAdaptor_Surface;
use crate::sc::BRepClass::{point_in_polygon_2d, point_to_polygon_dist};
use crate::sc::Geom2d::eval_curve2;
use crate::sc::TopAbs::{TopAbs_IN, TopAbs_ON, TopAbs_OUT, TopAbs_State};
use crate::sc::TopoDS::{ShapeBody, ShapeKind, TopoDS_Face};
use solidcore_record::brep::Loop;
use std::sync::Arc;

pub struct BRepTopAdaptor_FClass2d {
    body: Option<(Arc<ShapeBody>, usize)>,
    adaptor: BRepAdaptor_Surface,
    inv_trsf: Option<gp_Trsf>,
    bounds: (f64, f64, f64, f64),
    u_period: Option<f64>,
    v_period: Option<f64>,
    loops_2d: Vec<Vec<[f64; 2]>>,
    tol: f64,
}

impl BRepTopAdaptor_FClass2d {
    pub fn new(face: &TopoDS_Face, tol: f64) -> OccResult<Self> {
        let tol = if tol.is_finite() && tol > 0.0 {
            tol
        } else {
            1e-9
        };
        let adaptor = BRepAdaptor_Surface::new(face)?;
        let bounds = adaptor.Bounds();
        let u_period = adaptor.UPeriod().ok();
        let v_period = adaptor.VPeriod().ok();
        let inv_trsf = if face.location.IsIdentity() {
            None
        } else {
            Some(face.location.Transformation().Inverted()?)
        };

        let mut loops_2d = Vec::new();
        let body = match &face.kind {
            ShapeKind::Face { body, face_idx } => {
                if body.brep.faces.get(*face_idx).is_none() {
                    return Err(OccError::Runtime(format!(
                        "BRepTopAdaptor_FClass2d: face {face_idx} out of range"
                    )));
                }
                Some((Arc::clone(body), *face_idx))
            }
            ShapeKind::StandaloneFace(f) => {
                for w in &f.wires {
                    if let ShapeKind::StandaloneWire { edges, .. } = &w.kind {
                        let mut poly = Vec::new();
                        for edge in edges {
                            if let ShapeKind::StandaloneEdge(se) = &edge.kind {
                                let guard =
                                    se.pcurves.lock().unwrap_or_else(|e| e.into_inner());
                                if let Some((pc, t0, t1)) = guard.get(&face.tshape_id()) {
                                    let segs = 16usize;
                                    for s in 0..segs {
                                        let t = t0 + (t1 - t0) * (s as f64 / segs as f64);
                                        if let Ok(uv) = eval_curve2(pc, t) {
                                            poly.push(uv);
                                        }
                                    }
                                }
                            }
                        }
                        if poly.len() >= 3 {
                            loops_2d.push(poly);
                        }
                    }
                }
                None
            }
            _ => {
                return Err(OccError::Runtime(
                    "BRepTopAdaptor_FClass2d::new: shape is not a face".into(),
                ));
            }
        };

        Ok(Self {
            body,
            adaptor,
            inv_trsf,
            bounds,
            u_period,
            v_period,
            loops_2d,
            tol,
        })
    }

    pub fn Perform(&self, uv: &gp_Pnt2d, recadre: bool) -> OccResult<TopAbs_State> {
        let [mut u, mut v] = uv.as_array();
        if !u.is_finite() || !v.is_finite() {
            return Ok(TopAbs_OUT);
        }

        let (u0, u1, v0, v1) = self.bounds;
        let (umin, umax) = (u0.min(u1), u0.max(u1));
        let (vmin, vmax) = (v0.min(v1), v0.max(v1));
        let u_bounded = umin.is_finite() && umax.is_finite() && umin.abs() < 1e50 && umax.abs() < 1e50;
        let v_bounded = vmin.is_finite() && vmax.is_finite() && vmin.abs() < 1e50 && vmax.abs() < 1e50;
        let uv_tol = self.tol.max(1e-12);

        if recadre {
            if let Some(p) = self.u_period {
                if u_bounded {
                    u = recenter_periodic(u, 0.5 * (umin + umax), p);
                }
            }
            if let Some(p) = self.v_period {
                if v_bounded {
                    v = recenter_periodic(v, 0.5 * (vmin + vmax), p);
                }
            }
        } else {
            // Respect exact 2D UV rectangle bounds when `recadre == false` so stepping outside
            // a periodic seam (e.g. `u = -1e-6` on `[0, 2π]`) returns OUT instead of wrapping.
            if u_bounded && (u < umin - uv_tol || u > umax + uv_tol) {
                return Ok(TopAbs_OUT);
            }
            if v_bounded && (v < vmin - uv_tol || v > vmax + uv_tol) {
                return Ok(TopAbs_OUT);
            }
        }

        if let Some((ref body, face_idx)) = self.body {
            let record_face = &body.brep.faces[face_idx];
            let mut p_w = gp_Pnt::new(0.0, 0.0, 0.0);
            let mut du = gp_Vec::new(1.0, 0.0, 0.0);
            let mut dv = gp_Vec::new(0.0, 1.0, 0.0);
            let eval_ok = if self.adaptor.D1(u, v, &mut p_w, &mut du, &mut dv).is_ok() {
                true
            } else if let Ok(pt) = self.adaptor.Value(u, v) {
                p_w = pt;
                true
            } else {
                false
            };

            if eval_ok {
                let p_world = p_w.as_array();
                let p_local = match self.inv_trsf {
                    Some(ref inv) => inv.apply_point(p_world),
                    None => p_world,
                };
                let speed = v3_norm(du.as_array()).max(v3_norm(dv.as_array())).max(1.0);
                // Keep 3D edge & face tolerances tight enough that caller UV_STEPS (e.g. 1e-6)
                // beside an edge clearly distinguish IN vs OUT without spuriously snapping to ON.
                let edge_tol3d = (self.tol * speed).clamp(1e-9, 5e-7);
                let face_tol3d = (self.tol * speed).clamp(1e-8, 5e-7);

                let (sc_body, order) = body.body_and_order()?;
                for lp in &record_face.loops {
                    if let Loop::Edges { edges } = lp {
                        for oe in edges {
                            if let Ok(Some(ep)) =
                                sc_body.edge_closest_point(order, oe.edge as usize, p_local)
                            {
                                if ep.distance <= edge_tol3d {
                                    return Ok(TopAbs_ON);
                                }
                            }
                        }
                    }
                }

                let on_face = sc_body
                    .point_on_face(order, face_idx, p_local, face_tol3d)
                    .ok()
                    .flatten()
                    .is_some()
                    || body.query().face_contains(face_idx, p_local.into(), face_tol3d);
                if !on_face {
                    return Ok(TopAbs_OUT);
                }

                // On periodic faces (Cylinder/Cone/Sphere/Torus), a SolidCore face may omit an
                // explicit seam edge at `u = umin` / `u = umax`; report TopAbs_ON on the seam
                // boundary when `!recadre` to match OCCT seam classification.
                if !recadre {
                    let on_u_seam = self.u_period.is_some()
                        && u_bounded
                        && ((u - umin).abs() <= uv_tol || (u - umax).abs() <= uv_tol);
                    let on_v_seam = self.v_period.is_some()
                        && v_bounded
                        && ((v - vmin).abs() <= uv_tol || (v - vmax).abs() <= uv_tol);
                    if on_u_seam || on_v_seam {
                        return Ok(TopAbs_ON);
                    }
                }
                return Ok(TopAbs_IN);
            }
        }

        // Direct 2D loop / domain box fallback (StandaloneFace).
        if self.loops_2d.is_empty() {
            if (u_bounded && (u < umin - uv_tol || u > umax + uv_tol))
                || (v_bounded && (v < vmin - uv_tol || v > vmax + uv_tol))
            {
                return Ok(TopAbs_OUT);
            }
            if (u_bounded && ((u - umin).abs() <= uv_tol || (u - umax).abs() <= uv_tol))
                || (v_bounded && ((v - vmin).abs() <= uv_tol || (v - vmax).abs() <= uv_tol))
            {
                return Ok(TopAbs_ON);
            }
            return Ok(TopAbs_IN);
        }

        let mut inside_count = 0usize;
        for poly in &self.loops_2d {
            if point_to_polygon_dist([u, v], poly) <= uv_tol {
                return Ok(TopAbs_ON);
            }
            if point_in_polygon_2d([u, v], poly) {
                inside_count += 1;
            }
        }
        Ok(if inside_count % 2 == 1 {
            TopAbs_IN
        } else {
            TopAbs_OUT
        })
    }
}

fn recenter_periodic(val: f64, center: f64, period: f64) -> f64 {
    let half = 0.5 * period;
    center + (val - center + half).rem_euclid(period) - half
}
