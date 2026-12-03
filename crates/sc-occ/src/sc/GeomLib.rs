//! Pure-Rust `OCC.Core.GeomLib` (`GeomLib_IsPlanarSurface`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::{gp_Ax3, gp_Pln, v3_cross, v3_dot, v3_normalize, v3_sub};
use crate::sc::Geom::Geom_Surface;
use solidcore_record::brep::Surface;

#[derive(Debug, Clone)]
pub struct GeomLib_IsPlanarSurface {
    plane: Option<gp_Pln>,
}

impl GeomLib_IsPlanarSurface {
    pub fn new(surf: &Geom_Surface, tol: f64) -> OccResult<Self> {
        let tol = tol.abs().max(1e-7);
        match &surf.surface {
            Surface::Plane {
                origin,
                u_axis,
                v_axis,
            } => {
                let o = surf.trsf.map_or(*origin, |t| t.apply_point(*origin));
                let ux = surf.trsf.map_or(*u_axis, |t| t.apply_vec(*u_axis));
                let vy = surf.trsf.map_or(*v_axis, |t| t.apply_vec(*v_axis));
                let n = v3_normalize(v3_cross(ux, vy)).unwrap_or([0.0, 0.0, 1.0]);
                let x = v3_normalize(ux).unwrap_or([1.0, 0.0, 0.0]);
                let y = v3_normalize(v3_cross(n, x)).unwrap_or([0.0, 1.0, 0.0]);
                return Ok(Self {
                    plane: Some(gp_Pln::from_ax3(&gp_Ax3::from_axes(o, x, y, n))),
                });
            }
            Surface::PlaneThrough {
                origin,
                u_point,
                v_point,
            } => {
                let o = surf.trsf.map_or(*origin, |t| t.apply_point(*origin));
                let ux = v3_sub(*u_point, *origin);
                let vy = v3_sub(*v_point, *origin);
                let ux = surf.trsf.map_or(ux, |t| t.apply_vec(ux));
                let vy = surf.trsf.map_or(vy, |t| t.apply_vec(vy));
                let n = v3_normalize(v3_cross(ux, vy)).unwrap_or([0.0, 0.0, 1.0]);
                let x = v3_normalize(ux).unwrap_or([1.0, 0.0, 0.0]);
                let y = v3_normalize(v3_cross(n, x)).unwrap_or([0.0, 1.0, 0.0]);
                return Ok(Self {
                    plane: Some(gp_Pln::from_ax3(&gp_Ax3::from_axes(o, x, y, n))),
                });
            }
            _ => {}
        }

        // General surface: sample a 5x5 grid over the surface domain and check coplanarity.
        let [[u0, u1], [v0, v1]] = surf.domain;
        if !u0.is_finite() || !u1.is_finite() || !v0.is_finite() || !v1.is_finite() {
            return Ok(Self { plane: None });
        }
        let mut pts = Vec::with_capacity(25);
        for i in 0..=4 {
            let u = u0 + (u1 - u0) * (i as f64 / 4.0);
            for j in 0..=4 {
                let v = v0 + (v1 - v0) * (j as f64 / 4.0);
                if let Ok(p) = surf.Value(u, v) {
                    pts.push(p.as_array());
                }
            }
        }
        if pts.len() < 3 {
            return Ok(Self { plane: None });
        }
        // Pick a well-conditioned triangle from the sampled points.
        let origin = pts[0];
        let mut best_area = 0.0;
        let mut best_n = None;
        let mut best_x = [1.0, 0.0, 0.0];
        for i in 1..pts.len() {
            let a = v3_sub(pts[i], origin);
            for j in (i + 1)..pts.len() {
                let b = v3_sub(pts[j], origin);
                let c = v3_cross(a, b);
                let area = (c[0] * c[0] + c[1] * c[1] + c[2] * c[2]).sqrt();
                if area > best_area {
                    best_area = area;
                    best_n = v3_normalize(c);
                    best_x = v3_normalize(a).unwrap_or(best_x);
                }
            }
        }
        let Some(n) = best_n else {
            return Ok(Self { plane: None });
        };
        for &p in &pts {
            let dist = v3_dot(v3_sub(p, origin), n).abs();
            if dist > tol {
                return Ok(Self { plane: None });
            }
        }
        let y = v3_normalize(v3_cross(n, best_x)).unwrap_or([0.0, 1.0, 0.0]);
        Ok(Self {
            plane: Some(gp_Pln::from_ax3(&gp_Ax3::from_axes(origin, best_x, y, n))),
        })
    }

    pub fn IsPlanar(&self) -> bool {
        self.plane.is_some()
    }

    pub fn Plan(&self) -> OccResult<gp_Pln> {
        self.plane
            .ok_or_else(|| OccError::Runtime("GeomLib_IsPlanarSurface::Plan: not planar".into()))
    }
}
