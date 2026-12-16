//! Pure-Rust SolidCore implementation of `OCC.Core.GeomAPI` (`GeomAPI_ProjectPointOnSurf`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::{
    gp_Ax3, gp_Cone, gp_Cylinder, gp_Pln, gp_Pnt, gp_Sphere, gp_Torus, v3_add, v3_cross, v3_dot,
    v3_norm, v3_normalize, v3_scale, v3_sub,
};
use crate::sc::ElSLib::elslib;
use crate::sc::Geom::Geom_Surface;
use solidcore_record::brep::Surface;

/// Pure-Rust `GeomAPI_ProjectPointOnSurf(point, surface)`.
#[derive(Debug, Clone)]
pub struct GeomAPI_ProjectPointOnSurf {
    done: bool,
    solution: Option<(f64, f64, [f64; 3], f64)>,
}

impl GeomAPI_ProjectPointOnSurf {
    /// `GeomAPI_ProjectPointOnSurf(P, Surface)`: projects `point` onto `surface` at once.
    pub fn new(point: &gp_Pnt, surface: &Geom_Surface) -> OccResult<Self> {
        let p = point.as_array();
        let sol = project_point_on_geom_surface(p, surface);
        Ok(Self {
            done: sol.is_some(),
            solution: sol,
        })
    }

    pub fn IsDone(&self) -> bool {
        self.done
    }

    pub fn NbPoints(&self) -> OccResult<i32> {
        Ok(if self.solution.is_some() { 1 } else { 0 })
    }

    pub fn LowerDistance(&self) -> OccResult<f64> {
        self.solution
            .map(|(_, _, _, d)| d)
            .ok_or_else(|| OccError::Runtime("GeomAPI_ProjectPointOnSurf: StdFail_NotDone".into()))
    }

    pub fn LowerDistanceParameters(&self) -> OccResult<(f64, f64)> {
        self.solution
            .map(|(u, v, _, _)| (u, v))
            .ok_or_else(|| OccError::Runtime("GeomAPI_ProjectPointOnSurf: StdFail_NotDone".into()))
    }

    pub fn NearestPoint(&self) -> OccResult<gp_Pnt> {
        self.solution
            .map(|(_, _, pt, _)| gp_Pnt::from_array(pt))
            .ok_or_else(|| OccError::Runtime("GeomAPI_ProjectPointOnSurf: StdFail_NotDone".into()))
    }
}

pub(crate) fn project_point_on_geom_surface(
    p: [f64; 3],
    surface: &Geom_Surface,
) -> Option<(f64, f64, [f64; 3], f64)> {
    let trsf = surface.trsf.as_ref();
    let pt = gp_Pnt::from_array(p);
    match &surface.surface {
        Surface::Plane {
            origin,
            u_axis,
            v_axis,
        } => {
            let o = trsf.map_or(*origin, |t| t.apply_point(*origin));
            let ux = trsf.map_or(*u_axis, |t| t.apply_vec(*u_axis));
            let vy = trsf.map_or(*v_axis, |t| t.apply_vec(*v_axis));
            let n = v3_normalize(v3_cross(ux, vy))?;
            let x = v3_normalize(ux)?;
            let y = v3_normalize(v3_cross(n, x))?;
            let ax3 = gp_Ax3::from_axes(o, x, y, n);
            let pln = gp_Pln::from_ax3(&ax3);
            let (u, v) = elslib::PlaneParameters(&pln.Position(), &pt).ok()?;
            let q = v3_add(o, v3_add(v3_scale(x, u), v3_scale(y, v)));
            Some((u, v, q, v3_norm(v3_sub(p, q))))
        }
        Surface::PlaneThrough {
            origin,
            u_point,
            v_point,
        } => {
            let u_axis = v3_sub(*u_point, *origin);
            let v_axis = v3_sub(*v_point, *origin);
            let o = trsf.map_or(*origin, |t| t.apply_point(*origin));
            let ux = trsf.map_or(u_axis, |t| t.apply_vec(u_axis));
            let vy = trsf.map_or(v_axis, |t| t.apply_vec(v_axis));
            let n = v3_normalize(v3_cross(ux, vy))?;
            let x = v3_normalize(ux)?;
            let y = v3_normalize(v3_cross(n, x))?;
            let ax3 = gp_Ax3::from_axes(o, x, y, n);
            let pln = gp_Pln::from_ax3(&ax3);
            let (u, v) = elslib::PlaneParameters(&pln.Position(), &pt).ok()?;
            let q = v3_add(o, v3_add(v3_scale(x, u), v3_scale(y, v)));
            Some((u, v, q, v3_norm(v3_sub(p, q))))
        }
        Surface::Cylinder { frame, radius } => {
            let ax = gp_Ax3::from_frame(frame);
            let ax3 = trsf.map_or(ax, |t| ax.transformed(t));
            let cyl = gp_Cylinder::new(&ax3, *radius).ok()?;
            let (u, v) = elslib::CylinderParameters(&cyl.Position(), cyl.Radius(), &pt).ok()?;
            let pos = cyl.Position();
            let (su, cu) = u.sin_cos();
            let rad = v3_add(
                v3_scale(pos.XDirection().as_array(), cu),
                v3_scale(pos.YDirection().as_array(), su),
            );
            let q = v3_add(
                pos.Location().as_array(),
                v3_add(
                    v3_scale(rad, cyl.Radius()),
                    v3_scale(pos.Direction().as_array(), v),
                ),
            );
            Some((u, v, q, v3_norm(v3_sub(p, q))))
        }
        Surface::Cone {
            frame,
            radius_at_origin,
            half_angle,
        } => {
            let ax = gp_Ax3::from_frame(frame);
            let ax3 = trsf.map_or(ax, |t| ax.transformed(t));
            let cone = gp_Cone::new(&ax3, *half_angle, *radius_at_origin).ok()?;
            let (u, v) = elslib::ConeParameters(
                &cone.Position(),
                cone.RefRadius(),
                cone.SemiAngle(),
                &pt,
            )
            .ok()?;
            let pos = cone.Position();
            let (sa, ca) = cone.SemiAngle().sin_cos();
            let rv = cone.RefRadius() + v * sa;
            let (su, cu) = u.sin_cos();
            let rad = v3_add(
                v3_scale(pos.XDirection().as_array(), cu),
                v3_scale(pos.YDirection().as_array(), su),
            );
            let q = v3_add(
                pos.Location().as_array(),
                v3_add(v3_scale(rad, rv), v3_scale(pos.Direction().as_array(), v * ca)),
            );
            Some((u, v, q, v3_norm(v3_sub(p, q))))
        }
        Surface::Sphere { frame, radius } => {
            let ax = gp_Ax3::from_frame(frame);
            let ax3 = trsf.map_or(ax, |t| ax.transformed(t));
            let sph = gp_Sphere::new(&ax3, *radius).ok()?;
            let (u, v) = elslib::SphereParameters(&sph.Position(), sph.Radius(), &pt).ok()?;
            let pos = sph.Position();
            let (su, cu) = u.sin_cos();
            let (sv, cv) = v.sin_cos();
            let eq = v3_add(
                v3_scale(pos.XDirection().as_array(), cu),
                v3_scale(pos.YDirection().as_array(), su),
            );
            let q = v3_add(
                pos.Location().as_array(),
                v3_add(
                    v3_scale(eq, sph.Radius() * cv),
                    v3_scale(pos.Direction().as_array(), sph.Radius() * sv),
                ),
            );
            Some((u, v, q, v3_norm(v3_sub(p, q))))
        }
        Surface::BallPatch { center, radius } => {
            let c = trsf.map_or(*center, |t| t.apply_point(*center));
            let ax3 = gp_Ax3::from_axes(c, [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
            let sph = gp_Sphere::new(&ax3, *radius).ok()?;
            let (u, v) = elslib::SphereParameters(&sph.Position(), sph.Radius(), &pt).ok()?;
            let (su, cu) = u.sin_cos();
            let (sv, cv) = v.sin_cos();
            let q = [
                c[0] + sph.Radius() * cv * cu,
                c[1] + sph.Radius() * cv * su,
                c[2] + sph.Radius() * sv,
            ];
            Some((u, v, q, v3_norm(v3_sub(p, q))))
        }
        Surface::Torus {
            frame,
            major_radius,
            minor_radius,
            ..
        } => {
            let ax = gp_Ax3::from_frame(frame);
            let ax3 = trsf.map_or(ax, |t| ax.transformed(t));
            let tor = gp_Torus::new(&ax3, *major_radius, *minor_radius).ok()?;
            let (u, v) = elslib::TorusParameters(
                &tor.Position(),
                tor.MajorRadius(),
                tor.MinorRadius(),
                &pt,
            )
            .ok()?;
            let pos = tor.Position();
            let (su, cu) = u.sin_cos();
            let (sv, cv) = v.sin_cos();
            let eq = v3_add(
                v3_scale(pos.XDirection().as_array(), cu),
                v3_scale(pos.YDirection().as_array(), su),
            );
            let rho = tor.MajorRadius() + tor.MinorRadius() * cv;
            let q = v3_add(
                pos.Location().as_array(),
                v3_add(
                    v3_scale(eq, rho),
                    v3_scale(pos.Direction().as_array(), tor.MinorRadius() * sv),
                ),
            );
            Some((u, v, q, v3_norm(v3_sub(p, q))))
        }
        _ => project_general_surface(p, surface),
    }
}

fn project_general_surface(p: [f64; 3], surface: &Geom_Surface) -> Option<(f64, f64, [f64; 3], f64)> {
    let [[u0, u1], [v0, v1]] = surface.domain;
    if !u0.is_finite() || !u1.is_finite() || !v0.is_finite() || !v1.is_finite() {
        return None;
    }
    let eval = surface.eval().ok()?;
    let trsf = surface.trsf.as_ref();
    let eval_pt = |u: f64, v: f64| -> Option<[f64; 3]> {
        let q = eval.point([u, v])?;
        let raw = [q.x, q.y, q.z];
        Some(trsf.map_or(raw, |t| t.apply_point(raw)))
    };

    let (umin, umax) = (u0.min(u1), u0.max(u1));
    let (vmin, vmax) = (v0.min(v1), v0.max(v1));

    let refine = |seed_n: usize| -> Option<(f64, f64, [f64; 3], f64)> {
        let mut best_u = 0.5 * (u0 + u1);
        let mut best_v = 0.5 * (v0 + v1);
        let mut best_q = eval_pt(best_u, best_v)?;
        let mut best_d2 = {
            let d = v3_sub(best_q, p);
            v3_dot(d, d)
        };
        for i in 0..=seed_n {
            let u = u0 + (u1 - u0) * (i as f64 / seed_n as f64);
            for j in 0..=seed_n {
                let v = v0 + (v1 - v0) * (j as f64 / seed_n as f64);
                if let Some(q) = eval_pt(u, v) {
                    let d = v3_sub(q, p);
                    let d2 = v3_dot(d, d);
                    if d2 < best_d2 {
                        best_d2 = d2;
                        best_u = u;
                        best_v = v;
                        best_q = q;
                    }
                }
            }
        }

        // Damped Gauss-Newton refinement
        for _ in 0..24 {
            let Some((q_raw, du_raw, dv_raw)) = eval.derivs(best_u, best_v) else {
                break;
            };
            let q = trsf.map_or([q_raw.x, q_raw.y, q_raw.z], |t| {
                t.apply_point([q_raw.x, q_raw.y, q_raw.z])
            });
            let du = trsf.map_or([du_raw.x, du_raw.y, du_raw.z], |t| {
                t.apply_vec([du_raw.x, du_raw.y, du_raw.z])
            });
            let dv = trsf.map_or([dv_raw.x, dv_raw.y, dv_raw.z], |t| {
                t.apply_vec([dv_raw.x, dv_raw.y, dv_raw.z])
            });
            let r = v3_sub(q, p);
            let a = v3_dot(du, du) + 1e-14;
            let b = v3_dot(du, dv);
            let c = v3_dot(dv, dv) + 1e-14;
            let det = a * c - b * b;
            if det.abs() < 1e-24 {
                break;
            }
            let rhs_u = -v3_dot(r, du);
            let rhs_v = -v3_dot(r, dv);
            let step_u = (c * rhs_u - b * rhs_v) / det;
            let step_v = (-b * rhs_u + a * rhs_v) / det;
            if step_u.abs() < 1e-11 && step_v.abs() < 1e-11 {
                break;
            }
            let mut improved = false;
            let mut alpha = 1.0;
            for _ in 0..8 {
                let nu = (best_u + alpha * step_u).clamp(umin, umax);
                let nv = (best_v + alpha * step_v).clamp(vmin, vmax);
                if let Some(nq) = eval_pt(nu, nv) {
                    let nd = v3_sub(nq, p);
                    let nd2 = v3_dot(nd, nd);
                    if nd2 < best_d2 {
                        best_u = nu;
                        best_v = nv;
                        best_q = nq;
                        best_d2 = nd2;
                        improved = true;
                        break;
                    }
                }
                alpha *= 0.5;
            }
            if !improved {
                break;
            }
        }
        Some((best_u, best_v, best_q, best_d2))
    };

    let mut best = refine(8)?;
    // If the coarse 9x9 seed landed in a local minimum (e.g. a wavy revolved diaphragm spline),
    // retry with a denser 25x25 seed grid so mesh UV projection stays exact.
    if best.3 > 1e-6 {
        if let Some(finer) = refine(24) {
            if finer.3 < best.3 {
                best = finer;
            }
        }
    }

    Some((best.0, best.1, best.2, best.3.sqrt()))
}
