//! Pure-Rust `OCC.Core.BRepAdaptor` (`BRepAdaptor_Surface`, `BRepAdaptor_Curve`,
//! `Adaptor3d_Curve`, `BRepAdaptor_Curve2d`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::{
    gp_Ax2, gp_Ax3, gp_Circ, gp_Cone, gp_Cylinder, gp_Dir, gp_Elips, gp_Lin, gp_Pln, gp_Pnt,
    gp_Pnt2d, gp_Sphere, gp_Torus, gp_Trsf, gp_Vec, v3_add, v3_cross, v3_normalize, v3_scale,
    v3_sub,
};
use crate::sc::BRep::BRep_Tool;
use crate::sc::ElSLib::elslib;
use crate::sc::Geom::{Geom_BSplineCurve, Geom_BSplineSurface, Geom_BezierCurve, Geom_BezierSurface};
use crate::sc::Geom2d::Geom2d_Curve;
use crate::sc::GeomAbs::{
    GeomAbs_BSplineCurve, GeomAbs_BSplineSurface, GeomAbs_Circle, GeomAbs_Cone, GeomAbs_CurveType,
    GeomAbs_Cylinder, GeomAbs_Ellipse, GeomAbs_Line, GeomAbs_OtherCurve, GeomAbs_OtherSurface,
    GeomAbs_Plane, GeomAbs_Shape, GeomAbs_Sphere, GeomAbs_SurfaceOfRevolution,
    GeomAbs_SurfaceType, GeomAbs_Torus,
};
use crate::sc::TColStd::TColStd_Array1OfReal;
use crate::sc::TopoDS::{ShapeKind, TopoDS_Edge, TopoDS_Face};
use solidcore::eval::{CurveEval, SurfaceEval};
use solidcore_record::brep::{Curve, Frame, Surface};
use std::f64::consts::{PI, TAU};

fn wrap_near(angle: f64, reference: f64) -> f64 {
    reference + (angle - reference + PI).rem_euclid(TAU) - PI
}

fn transform_frame(frame: &Frame, trsf: Option<&gp_Trsf>) -> gp_Ax3 {
    let ax = gp_Ax3::from_frame(frame);
    match trsf {
        Some(t) => ax.transformed(t),
        None => ax,
    }
}

fn transform_ax2(frame: &Frame, trsf: Option<&gp_Trsf>) -> gp_Ax2 {
    let ax3 = transform_frame(frame, trsf);
    gp_Ax2::new_with_vx(&ax3.Location(), &ax3.Direction(), &ax3.XDirection())
        .unwrap_or_else(|_| gp_Ax2::from_frame(frame))
}

#[derive(Debug, Clone)]
enum AnalyticSurf {
    Plane(gp_Pln),
    Cylinder(gp_Cylinder),
    Cone(gp_Cone),
    Sphere(gp_Sphere),
    Torus(gp_Torus),
    BSpline(Surface, Option<gp_Trsf>),
    Revolution {
        profile: Curve,
        origin: [f64; 3],
        axis: [f64; 3],
        surface: Surface,
        trsf: Option<gp_Trsf>,
    },
    Other(Surface, Option<gp_Trsf>),
}

impl AnalyticSurf {
    fn geom_type(&self) -> GeomAbs_SurfaceType {
        match self {
            Self::Plane(_) => GeomAbs_Plane,
            Self::Cylinder(_) => GeomAbs_Cylinder,
            Self::Cone(_) => GeomAbs_Cone,
            Self::Sphere(_) => GeomAbs_Sphere,
            Self::Torus(_) => GeomAbs_Torus,
            Self::BSpline(_, _) => GeomAbs_BSplineSurface,
            Self::Revolution { .. } => GeomAbs_SurfaceOfRevolution,
            Self::Other(_, _) => GeomAbs_OtherSurface,
        }
    }

    fn eval_d1(&self, u: f64, v: f64) -> OccResult<([f64; 3], [f64; 3], [f64; 3])> {
        match self {
            Self::Plane(pln) => {
                let pos = pln.Position();
                let o = pos.Location().as_array();
                let x = pos.XDirection().as_array();
                let y = pos.YDirection().as_array();
                let p = v3_add(o, v3_add(v3_scale(x, u), v3_scale(y, v)));
                Ok((p, x, y))
            }
            Self::Cylinder(cyl) => {
                let pos = cyl.Position();
                let o = pos.Location().as_array();
                let x = pos.XDirection().as_array();
                let y = pos.YDirection().as_array();
                let z = pos.Direction().as_array();
                let r = cyl.Radius();
                let (su, cu) = u.sin_cos();
                let rad = v3_add(v3_scale(x, cu), v3_scale(y, su));
                let p = v3_add(o, v3_add(v3_scale(rad, r), v3_scale(z, v)));
                let du = v3_add(v3_scale(x, -r * su), v3_scale(y, r * cu));
                Ok((p, du, z))
            }
            Self::Cone(cone) => {
                let pos = cone.Position();
                let o = pos.Location().as_array();
                let x = pos.XDirection().as_array();
                let y = pos.YDirection().as_array();
                let z = pos.Direction().as_array();
                let r0 = cone.RefRadius();
                let (sa, ca) = cone.SemiAngle().sin_cos();
                let rv = r0 + v * sa;
                let (su, cu) = u.sin_cos();
                let rad = v3_add(v3_scale(x, cu), v3_scale(y, su));
                let p = v3_add(o, v3_add(v3_scale(rad, rv), v3_scale(z, v * ca)));
                let du = v3_add(v3_scale(x, -rv * su), v3_scale(y, rv * cu));
                let dv = v3_add(v3_scale(rad, sa), v3_scale(z, ca));
                Ok((p, du, dv))
            }
            Self::Sphere(sph) => {
                let pos = sph.Position();
                let o = pos.Location().as_array();
                let x = pos.XDirection().as_array();
                let y = pos.YDirection().as_array();
                let z = pos.Direction().as_array();
                let r = sph.Radius();
                let (su, cu) = u.sin_cos();
                let (sv, cv) = v.sin_cos();
                let eq = v3_add(v3_scale(x, cu), v3_scale(y, su));
                let p = v3_add(o, v3_add(v3_scale(eq, r * cv), v3_scale(z, r * sv)));
                let du = v3_add(v3_scale(x, -r * cv * su), v3_scale(y, r * cv * cu));
                let dv = v3_add(v3_scale(eq, -r * sv), v3_scale(z, r * cv));
                Ok((p, du, dv))
            }
            Self::Torus(tor) => {
                let pos = tor.Position();
                let o = pos.Location().as_array();
                let x = pos.XDirection().as_array();
                let y = pos.YDirection().as_array();
                let z = pos.Direction().as_array();
                let r_maj = tor.MajorRadius();
                let r_min = tor.MinorRadius();
                let (su, cu) = u.sin_cos();
                let (sv, cv) = v.sin_cos();
                let eq = v3_add(v3_scale(x, cu), v3_scale(y, su));
                let rho = r_maj + r_min * cv;
                let p = v3_add(o, v3_add(v3_scale(eq, rho), v3_scale(z, r_min * sv)));
                let du = v3_add(v3_scale(x, -rho * su), v3_scale(y, rho * cu));
                let dv = v3_add(v3_scale(eq, -r_min * sv), v3_scale(z, r_min * cv));
                Ok((p, du, dv))
            }
            Self::BSpline(surf, trsf)
            | Self::Other(surf, trsf)
            | Self::Revolution {
                surface: surf,
                trsf,
                ..
            } => {
                let ksurf = solidcore_convert::surface(surf)
                    .map_err(|e| OccError::Runtime(format!("BRepAdaptor_Surface convert: {e}")))?;
                let eval = SurfaceEval::new(&ksurf)
                    .map_err(|e| OccError::Runtime(format!("BRepAdaptor_Surface eval: {e}")))?;
                let (p, du, dv) = eval
                    .derivs(u, v)
                    .ok_or_else(|| OccError::Runtime("BRepAdaptor_Surface::D1 failed".into()))?;
                let mut p = [p.x, p.y, p.z];
                let mut du = [du.x, du.y, du.z];
                let mut dv = [dv.x, dv.y, dv.z];
                if let Some(t) = trsf {
                    p = t.apply_point(p);
                    du = t.apply_vec(du);
                    dv = t.apply_vec(dv);
                }
                Ok((p, du, dv))
            }
        }
    }

    fn project_point(&self, p: [f64; 3]) -> Option<(f64, f64)> {
        let pt = gp_Pnt::from_array(p);
        match self {
            Self::Plane(pln) => elslib::PlaneParameters(&pln.Position(), &pt).ok(),
            Self::Cylinder(cyl) => {
                elslib::CylinderParameters(&cyl.Position(), cyl.Radius(), &pt).ok()
            }
            Self::Cone(cone) => {
                elslib::ConeParameters(&cone.Position(), cone.RefRadius(), cone.SemiAngle(), &pt)
                    .ok()
            }
            Self::Sphere(sph) => elslib::SphereParameters(&sph.Position(), sph.Radius(), &pt).ok(),
            Self::Torus(tor) => elslib::TorusParameters(
                &tor.Position(),
                tor.MajorRadius(),
                tor.MinorRadius(),
                &pt,
            )
            .ok(),
            _ => None,
        }
    }
}

/// Compute OCCT-consistent `[u0, u1, v0, v1]` UV bounds for a face.
fn compute_analytic_uv_bounds(
    analytic: &AnalyticSurf,
    param_surface: &Surface,
    raw_domain: [[f64; 2]; 2],
    trsf: Option<&gp_Trsf>,
) -> (f64, f64, f64, f64) {
    let [[ru0, ru1], [rv0, rv1]] = raw_domain;
    match analytic {
        AnalyticSurf::BSpline(_, _)
        | AnalyticSurf::Revolution { .. }
        | AnalyticSurf::Other(_, _) => (ru0, ru1, rv0, rv1),
        AnalyticSurf::Plane(pln) => {
            // If raw_domain is already infinite/huge standalone bounds, preserve it.
            if ru0.abs() > 1e50 || ru1.abs() > 1e50 {
                return (ru0, ru1, rv0, rv1);
            }
            let Ok(ksurf) = solidcore_convert::surface(param_surface) else {
                return (ru0, ru1, rv0, rv1);
            };
            let Ok(eval) = SurfaceEval::new(&ksurf) else {
                return (ru0, ru1, rv0, rv1);
            };
            let pos = pln.Position();
            let mut umin = f64::INFINITY;
            let mut umax = f64::NEG_INFINITY;
            let mut vmin = f64::INFINITY;
            let mut vmax = f64::NEG_INFINITY;
            for i in 0..=4 {
                let u = ru0 + (ru1 - ru0) * (i as f64 / 4.0);
                for j in 0..=4 {
                    let v = rv0 + (rv1 - rv0) * (j as f64 / 4.0);
                    if let Some(pt) = eval.point([u, v]) {
                        let p = trsf.map_or([pt.x, pt.y, pt.z], |t| t.apply_point([pt.x, pt.y, pt.z]));
                        if let Ok((au, av)) = elslib::PlaneParameters(&pos, &gp_Pnt::from_array(p))
                        {
                            umin = umin.min(au);
                            umax = umax.max(au);
                            vmin = vmin.min(av);
                            vmax = vmax.max(av);
                        }
                    }
                }
            }
            if umin.is_finite() && vmin.is_finite() {
                (umin, umax, vmin, vmax)
            } else {
                (ru0, ru1, rv0, rv1)
            }
        }
        AnalyticSurf::Cylinder(_)
        | AnalyticSurf::Cone(_)
        | AnalyticSurf::Sphere(_)
        | AnalyticSurf::Torus(_) => {
            if ru0.abs() > 1e50 || ru1.abs() > 1e50 || rv0.abs() > 1e50 || rv1.abs() > 1e50 {
                return (ru0, ru1, rv0, rv1);
            }
            let Ok(ksurf) = solidcore_convert::surface(param_surface) else {
                return (ru0, ru1, rv0, rv1);
            };
            let Ok(eval) = SurfaceEval::new(&ksurf) else {
                return (ru0, ru1, rv0, rv1);
            };
            let eval_uv = |ru: f64, rv: f64| -> Option<(f64, f64)> {
                let pt = eval.point([ru, rv])?;
                let p = trsf.map_or([pt.x, pt.y, pt.z], |t| t.apply_point([pt.x, pt.y, pt.z]));
                analytic.project_point(p)
            };
            let rmid_v = 0.5 * (rv0 + rv1);
            let rmid_u = 0.5 * (ru0 + ru1);
            // Unwrap U along mid-V
            let (u_first, u_last) = if let Some((first_u, _)) = eval_uv(ru0, rmid_v) {
                let mut prev = first_u;
                let mut umin = first_u;
                let mut umax = first_u;
                for i in 1..=16 {
                    let ru = ru0 + (ru1 - ru0) * (i as f64 / 16.0);
                    if let Some((au, _)) = eval_uv(ru, rmid_v) {
                        let unwrapped = wrap_near(au, prev);
                        umin = umin.min(unwrapped);
                        umax = umax.max(unwrapped);
                        prev = unwrapped;
                    }
                }
                (umin, umax)
            } else {
                (ru0, ru1)
            };
            // Unwrap V along mid-U (periodic for torus, non-periodic for cyl/cone/sphere)
            let is_v_periodic = matches!(analytic, AnalyticSurf::Torus(_));
            let (v_first, v_last) = if let Some((_, first_v)) = eval_uv(rmid_u, rv0) {
                let mut prev = first_v;
                let mut vmin = first_v;
                let mut vmax = first_v;
                for j in 1..=16 {
                    let rv = rv0 + (rv1 - rv0) * (j as f64 / 16.0);
                    if let Some((_, av)) = eval_uv(rmid_u, rv) {
                        let val = if is_v_periodic { wrap_near(av, prev) } else { av };
                        vmin = vmin.min(val);
                        vmax = vmax.max(val);
                        prev = val;
                    }
                }
                (vmin, vmax)
            } else {
                (rv0, rv1)
            };
            (u_first, u_last, v_first, v_last)
        }
    }
}

/// Detect closed periodic parameter spans on analytic and procedural/NURBS surfaces.
/// Analytic revolutions (`Cylinder`, `Cone`, `Sphere`, `Torus`) always have period `TAU`;
/// closed NURBS / `PlacedRevolution` surfaces (e.g. SolidCore's 4-span rational circle over
/// `[0, 4]`) have period `u1 - u0` (or `v1 - v0`) when opposite boundary curves coincide in 3D.
fn detect_uv_periods(
    analytic: &AnalyticSurf,
    bounds: (f64, f64, f64, f64),
) -> (Option<f64>, Option<f64>) {
    match analytic {
        AnalyticSurf::Cylinder(_) | AnalyticSurf::Cone(_) | AnalyticSurf::Sphere(_) => {
            (Some(TAU), None)
        }
        AnalyticSurf::Torus(_) => (Some(TAU), Some(TAU)),
        AnalyticSurf::Plane(_) => (None, None),
        AnalyticSurf::Revolution { .. } | AnalyticSurf::BSpline(_, _) | AnalyticSurf::Other(_, _) => {
            let (u0, u1, v0, v1) = bounds;
            let du = (u1 - u0).abs();
            let dv = (v1 - v0).abs();
            if !u0.is_finite()
                || !u1.is_finite()
                || !v0.is_finite()
                || !v1.is_finite()
                || du <= 1e-6
                || du >= 1e50
                || dv <= 1e-6
                || dv >= 1e50
            {
                return (None, None);
            }
            let dist = |a: [f64; 3], b: [f64; 3]| -> f64 {
                let d = v3_sub(a, b);
                (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
            };
            let check_u = || -> Option<f64> {
                let mut any_nontrivial = false;
                for &f in &[0.25_f64, 0.5, 0.75] {
                    let v = v0 + (v1 - v0) * f;
                    let (p0, _, _) = analytic.eval_d1(u0, v).ok()?;
                    let (p1, _, _) = analytic.eval_d1(u1, v).ok()?;
                    let (pm, _, _) = analytic.eval_d1(0.5 * (u0 + u1), v).ok()?;
                    if dist(p0, p1) > 1e-3 {
                        return None;
                    }
                    if dist(p0, pm) > 1e-2 {
                        any_nontrivial = true;
                    }
                }
                any_nontrivial.then_some(du)
            };
            let check_v = || -> Option<f64> {
                let mut any_nontrivial = false;
                for &f in &[0.25_f64, 0.5, 0.75] {
                    let u = u0 + (u1 - u0) * f;
                    let (p0, _, _) = analytic.eval_d1(u, v0).ok()?;
                    let (p1, _, _) = analytic.eval_d1(u, v1).ok()?;
                    let (pm, _, _) = analytic.eval_d1(u, 0.5 * (v0 + v1)).ok()?;
                    if dist(p0, p1) > 1e-3 {
                        return None;
                    }
                    if dist(p0, pm) > 1e-2 {
                        any_nontrivial = true;
                    }
                }
                any_nontrivial.then_some(dv)
            };
            (check_u(), check_v())
        }
    }
}

#[derive(Debug, Clone)]
pub struct BRepAdaptor_Surface {
    analytic: AnalyticSurf,
    bounds: (f64, f64, f64, f64),
    u_period: Option<f64>,
    v_period: Option<f64>,
    param_surface: Surface,
    trsf: Option<gp_Trsf>,
}

impl BRepAdaptor_Surface {
    pub fn new(face: &TopoDS_Face) -> OccResult<Self> {
        Self::new_with_restriction(face, true)
    }

    pub fn new_with_restriction(face: &TopoDS_Face, _r: bool) -> OccResult<Self> {
        let (surface, domain, nurbs) = face.face_surface_and_domain()?;
        let trsf = (!face.location.IsIdentity()).then(|| face.location.Transformation());
        let param_surface = nurbs.clone().unwrap_or_else(|| surface.clone());

        let analytic = match &surface {
            Surface::Plane {
                origin,
                u_axis,
                v_axis,
            } => {
                let o = trsf.map_or(*origin, |t| t.apply_point(*origin));
                let ux = trsf.map_or(*u_axis, |t| t.apply_vec(*u_axis));
                let vy = trsf.map_or(*v_axis, |t| t.apply_vec(*v_axis));
                let n = v3_normalize(v3_cross(ux, vy)).unwrap_or([0.0, 0.0, 1.0]);
                let x = v3_normalize(ux).unwrap_or([1.0, 0.0, 0.0]);
                let y = v3_normalize(v3_cross(n, x)).unwrap_or([0.0, 1.0, 0.0]);
                AnalyticSurf::Plane(gp_Pln::from_ax3(&gp_Ax3::from_axes(o, x, y, n)))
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
                let n = v3_normalize(v3_cross(ux, vy)).unwrap_or([0.0, 0.0, 1.0]);
                let x = v3_normalize(ux).unwrap_or([1.0, 0.0, 0.0]);
                let y = v3_normalize(v3_cross(n, x)).unwrap_or([0.0, 1.0, 0.0]);
                AnalyticSurf::Plane(gp_Pln::from_ax3(&gp_Ax3::from_axes(o, x, y, n)))
            }
            Surface::Cylinder { frame, radius } => {
                let ax3 = transform_frame(frame, trsf.as_ref());
                AnalyticSurf::Cylinder(gp_Cylinder::new(&ax3, *radius)?)
            }
            Surface::Cone {
                frame,
                radius_at_origin,
                half_angle,
            } => {
                let ax3 = transform_frame(frame, trsf.as_ref());
                AnalyticSurf::Cone(gp_Cone::new(&ax3, *half_angle, *radius_at_origin)?)
            }
            Surface::Sphere { frame, radius } => {
                let ax3 = transform_frame(frame, trsf.as_ref());
                AnalyticSurf::Sphere(gp_Sphere::new(&ax3, *radius)?)
            }
            Surface::BallPatch { center, radius } => {
                let c = trsf.map_or(*center, |t| t.apply_point(*center));
                let ax3 = gp_Ax3::from_axes(c, [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
                AnalyticSurf::Sphere(gp_Sphere::new(&ax3, *radius)?)
            }
            Surface::Torus {
                frame,
                major_radius,
                minor_radius,
                ..
            } => {
                let ax3 = transform_frame(frame, trsf.as_ref());
                AnalyticSurf::Torus(gp_Torus::new(&ax3, *major_radius, *minor_radius)?)
            }
            Surface::Spline { .. } | Surface::RationalSpline { .. } => {
                AnalyticSurf::BSpline(surface.clone(), trsf)
            }
            Surface::PlacedRevolution {
                profile,
                origin,
                axis,
                ..
            } => AnalyticSurf::Revolution {
                profile: (**profile).clone(),
                origin: *origin,
                axis: *axis,
                surface: param_surface.clone(),
                trsf,
            },
            Surface::Blend { .. } | Surface::Sweep { .. } => {
                AnalyticSurf::Other(param_surface.clone(), trsf)
            }
        };

        let bounds = compute_analytic_uv_bounds(&analytic, &param_surface, domain, trsf.as_ref());
        let (u_period, v_period) = detect_uv_periods(&analytic, bounds);
        Ok(Self {
            analytic,
            bounds,
            u_period,
            v_period,
            param_surface,
            trsf,
        })
    }

    pub fn GetType(&self) -> GeomAbs_SurfaceType {
        self.analytic.geom_type()
    }

    pub fn Plane(&self) -> OccResult<gp_Pln> {
        match &self.analytic {
            AnalyticSurf::Plane(p) => Ok(*p),
            _ => Err(OccError::Runtime("BRepAdaptor_Surface::Plane: not a plane".into())),
        }
    }

    pub fn Cylinder(&self) -> OccResult<gp_Cylinder> {
        match &self.analytic {
            AnalyticSurf::Cylinder(c) => Ok(*c),
            _ => Err(OccError::Runtime("BRepAdaptor_Surface::Cylinder: not a cylinder".into())),
        }
    }

    pub fn Cone(&self) -> OccResult<gp_Cone> {
        match &self.analytic {
            AnalyticSurf::Cone(c) => Ok(*c),
            _ => Err(OccError::Runtime("BRepAdaptor_Surface::Cone: not a cone".into())),
        }
    }

    pub fn Sphere(&self) -> OccResult<gp_Sphere> {
        match &self.analytic {
            AnalyticSurf::Sphere(s) => Ok(*s),
            _ => Err(OccError::Runtime("BRepAdaptor_Surface::Sphere: not a sphere".into())),
        }
    }

    pub fn Torus(&self) -> OccResult<gp_Torus> {
        match &self.analytic {
            AnalyticSurf::Torus(t) => Ok(*t),
            _ => Err(OccError::Runtime("BRepAdaptor_Surface::Torus: not a torus".into())),
        }
    }

    pub fn BSpline(&self) -> OccResult<Geom_BSplineSurface> {
        match &self.analytic {
            AnalyticSurf::BSpline(s, t) => Geom_BSplineSurface::from_surface(s, t.as_ref()),
            _ => Geom_BSplineSurface::from_surface(&self.param_surface, self.trsf.as_ref()),
        }
    }

    pub fn Bezier(&self) -> OccResult<Geom_BezierSurface> {
        Ok(Geom_BezierSurface::from_bspline(self.BSpline()?))
    }

    pub fn BasisCurve(&self) -> OccResult<Adaptor3d_Curve> {
        match &self.analytic {
            AnalyticSurf::Revolution { profile, trsf, .. } => {
                Adaptor3d_Curve::from_curve(profile.clone(), [0.0, 1.0], *trsf)
            }
            _ => Err(OccError::Runtime(
                "BRepAdaptor_Surface::BasisCurve: not a swept/revolution surface".into(),
            )),
        }
    }

    pub fn UDegree(&self) -> OccResult<i32> {
        Ok(self.BSpline()?.UDegree())
    }

    pub fn VDegree(&self) -> OccResult<i32> {
        Ok(self.BSpline()?.VDegree())
    }

    pub fn NbUPoles(&self) -> OccResult<i32> {
        Ok(self.BSpline()?.NbUPoles())
    }

    pub fn NbVPoles(&self) -> OccResult<i32> {
        Ok(self.BSpline()?.NbVPoles())
    }

    pub fn Direction(&self) -> OccResult<gp_Dir> {
        match &self.analytic {
            AnalyticSurf::Revolution { axis, trsf, .. } => {
                let d = trsf.map_or(*axis, |t| t.apply_vec(*axis));
                gp_Dir::from_array(d)
            }
            _ => Err(OccError::Runtime(
                "BRepAdaptor_Surface::Direction: not a linear extrusion/revolution surface".into(),
            )),
        }
    }

    pub fn FirstUParameter(&self) -> f64 {
        self.bounds.0
    }
    pub fn LastUParameter(&self) -> f64 {
        self.bounds.1
    }
    pub fn FirstVParameter(&self) -> f64 {
        self.bounds.2
    }
    pub fn LastVParameter(&self) -> f64 {
        self.bounds.3
    }
    pub fn Bounds(&self) -> (f64, f64, f64, f64) {
        self.bounds
    }

    pub fn IsUPeriodic(&self) -> bool {
        self.u_period.is_some()
    }

    pub fn UPeriod(&self) -> OccResult<f64> {
        self.u_period
            .ok_or_else(|| OccError::Runtime("BRepAdaptor_Surface::UPeriod: not U-periodic".into()))
    }

    pub fn IsVPeriodic(&self) -> bool {
        self.v_period.is_some()
    }

    pub fn VPeriod(&self) -> OccResult<f64> {
        self.v_period
            .ok_or_else(|| OccError::Runtime("BRepAdaptor_Surface::VPeriod: not V-periodic".into()))
    }

    #[inline]
    fn wrap_periodic_param(&self, u: f64, v: f64) -> (f64, f64) {
        if !matches!(
            self.analytic,
            AnalyticSurf::Revolution { .. } | AnalyticSurf::BSpline(_, _) | AnalyticSurf::Other(_, _)
        ) {
            return (u, v);
        }
        let (u0, u1, v0, v1) = self.bounds;
        let (umin, umax) = (u0.min(u1), u0.max(u1));
        let (vmin, vmax) = (v0.min(v1), v0.max(v1));
        let wu = match self.u_period {
            Some(p) if p > 0.0 && (u < umin || u > umax) => umin + (u - umin).rem_euclid(p),
            _ => u,
        };
        let wv = match self.v_period {
            Some(p) if p > 0.0 && (v < vmin || v > vmax) => vmin + (v - vmin).rem_euclid(p),
            _ => v,
        };
        (wu, wv)
    }

    pub fn Value(&self, u: f64, v: f64) -> OccResult<gp_Pnt> {
        let (wu, wv) = self.wrap_periodic_param(u, v);
        let (p, _, _) = self.analytic.eval_d1(wu, wv)?;
        Ok(gp_Pnt::from_array(p))
    }

    pub fn D1(
        &self,
        u: f64,
        v: f64,
        p: &mut gp_Pnt,
        d1u: &mut gp_Vec,
        d1v: &mut gp_Vec,
    ) -> OccResult<()> {
        let (wu, wv) = self.wrap_periodic_param(u, v);
        let (pt, du, dv) = self.analytic.eval_d1(wu, wv)?;
        *p = gp_Pnt::from_array(pt);
        *d1u = gp_Vec::from_array(du);
        *d1v = gp_Vec::from_array(dv);
        Ok(())
    }

    pub(crate) fn analytic_proj(&self) -> Option<crate::sc::Geom2d::AnalyticProj> {
        use crate::sc::Geom2d::AnalyticProj;
        match &self.analytic {
            AnalyticSurf::Plane(pln) => Some(AnalyticProj::Plane(pln.Position())),
            AnalyticSurf::Cylinder(cyl) => Some(AnalyticProj::Cylinder(cyl.Position(), cyl.Radius())),
            AnalyticSurf::Cone(cone) => {
                Some(AnalyticProj::Cone(cone.Position(), cone.RefRadius(), cone.SemiAngle()))
            }
            AnalyticSurf::Sphere(sph) => Some(AnalyticProj::Sphere(sph.Position(), sph.Radius())),
            AnalyticSurf::Torus(tor) => Some(AnalyticProj::Torus(
                tor.Position(),
                tor.MajorRadius(),
                tor.MinorRadius(),
            )),
            _ => None,
        }
    }
}

#[derive(Debug, Clone)]
pub struct BRepAdaptor_Curve {
    curve: Curve,
    param_curve: Curve,
    interval: [f64; 2],
    trsf: Option<gp_Trsf>,
    closed: bool,
}

impl BRepAdaptor_Curve {
    pub fn new(edge: &TopoDS_Edge) -> OccResult<Self> {
        let (curve, interval, nurbs) = edge.edge_curve_and_interval()?;
        let trsf = (!edge.location.IsIdentity()).then(|| edge.location.Transformation());
        let param_curve = nurbs.unwrap_or_else(|| curve.clone());
        let closed = match &edge.kind {
            ShapeKind::Edge { body, edge_idx } => body
                .brep
                .edges
                .get(*edge_idx)
                .is_some_and(|e| e.vertices[0] == e.vertices[1]),
            ShapeKind::StandaloneEdge(e) => e.vertices[0].IsSame(&e.vertices[1]),
            _ => false,
        };
        Ok(Self {
            curve,
            param_curve,
            interval,
            trsf,
            closed,
        })
    }

    fn eval_curve(&self) -> OccResult<CurveEval> {
        let kc = solidcore_convert::curve(&self.param_curve)
            .map_err(|e| OccError::Runtime(format!("BRepAdaptor_Curve convert: {e}")))?;
        CurveEval::new(&kc).map_err(|e| OccError::Runtime(format!("BRepAdaptor_Curve eval: {e}")))
    }

    pub fn GetType(&self) -> GeomAbs_CurveType {
        match &self.curve {
            Curve::Line { .. } => GeomAbs_Line,
            Curve::Circle { .. } => GeomAbs_Circle,
            Curve::Ellipse { .. } => GeomAbs_Ellipse,
            Curve::Spline { .. } | Curve::RationalSpline { .. } => GeomAbs_BSplineCurve,
            _ => GeomAbs_OtherCurve,
        }
    }

    pub fn FirstParameter(&self) -> f64 {
        self.interval[0]
    }

    pub fn LastParameter(&self) -> f64 {
        self.interval[1]
    }

    pub fn Value(&self, u: f64) -> OccResult<gp_Pnt> {
        let eval = self.eval_curve()?;
        let p = eval
            .point(u)
            .ok_or_else(|| OccError::Runtime("BRepAdaptor_Curve::Value failed".into()))?;
        let mut xyz = [p.x, p.y, p.z];
        if let Some(t) = &self.trsf {
            xyz = t.apply_point(xyz);
        }
        Ok(gp_Pnt::from_array(xyz))
    }

    pub fn D1(&self, u: f64, p: &mut gp_Pnt, v: &mut gp_Vec) -> OccResult<()> {
        let eval = self.eval_curve()?;
        let (pt, dv) = eval
            .derivs(u)
            .or_else(|| eval.jet(u).map(|j| (j.point, j.tangent)))
            .ok_or_else(|| OccError::Runtime("BRepAdaptor_Curve::D1 failed".into()))?;
        let mut p_arr = [pt.x, pt.y, pt.z];
        let mut v_arr = [dv.x, dv.y, dv.z];
        if let Some(t) = &self.trsf {
            p_arr = t.apply_point(p_arr);
            v_arr = t.apply_vec(v_arr);
        }
        *p = gp_Pnt::from_array(p_arr);
        *v = gp_Vec::from_array(v_arr);
        Ok(())
    }

    pub fn Line(&self) -> OccResult<gp_Lin> {
        match &self.curve {
            Curve::Line { start, end } => {
                let s = self.trsf.map_or(*start, |t| t.apply_point(*start));
                let e = self.trsf.map_or(*end, |t| t.apply_point(*end));
                let d = gp_Dir::from_array(v3_sub(e, s))?;
                Ok(gp_Lin::new(&gp_Pnt::from_array(s), &d))
            }
            _ => Err(OccError::Runtime("BRepAdaptor_Curve::Line: not a line".into())),
        }
    }

    pub fn Circle(&self) -> OccResult<gp_Circ> {
        match &self.curve {
            Curve::Circle { frame, radius } => {
                let ax2 = transform_ax2(frame, self.trsf.as_ref());
                gp_Circ::new(&ax2, *radius)
            }
            _ => Err(OccError::Runtime("BRepAdaptor_Curve::Circle: not a circle".into())),
        }
    }

    pub fn Ellipse(&self) -> OccResult<gp_Elips> {
        match &self.curve {
            Curve::Ellipse { frame, radii } => {
                let ax2 = transform_ax2(frame, self.trsf.as_ref());
                let (maj, min) = if radii[0] >= radii[1] {
                    (radii[0], radii[1])
                } else {
                    (radii[1], radii[0])
                };
                gp_Elips::new(&ax2, maj, min)
            }
            _ => Err(OccError::Runtime(
                "BRepAdaptor_Curve::Ellipse: not an ellipse".into(),
            )),
        }
    }

    pub fn BSpline(&self) -> OccResult<Geom_BSplineCurve> {
        Geom_BSplineCurve::from_curve(&self.param_curve, self.trsf.as_ref())
    }

    pub fn Bezier(&self) -> OccResult<Geom_BezierCurve> {
        Ok(Geom_BezierCurve::from_bspline(self.BSpline()?))
    }

    pub fn IsClosed(&self) -> bool {
        self.closed
    }

    pub fn try_IsClosed(&self) -> OccResult<bool> {
        Ok(self.closed)
    }

    fn interval_breaks(&self) -> Vec<f64> {
        let [t0, t1] = self.interval;
        let mut breaks = vec![t0];
        if let Curve::Spline { knots, .. } | Curve::RationalSpline { knots, .. } = &self.param_curve
        {
            for &k in knots {
                if k > t0 + 1e-12 && k < t1 - 1e-12 {
                    if breaks.last().is_none_or(|&prev| (k - prev).abs() > 1e-12) {
                        breaks.push(k);
                    }
                }
            }
        }
        breaks.push(t1);
        breaks
    }

    pub fn NbIntervals(&self, _s: GeomAbs_Shape) -> OccResult<i32> {
        let breaks = self.interval_breaks();
        Ok((breaks.len().saturating_sub(1)).max(1) as i32)
    }

    pub fn Intervals(&self, arr: &mut TColStd_Array1OfReal, _s: GeomAbs_Shape) -> OccResult<()> {
        let breaks = self.interval_breaks();
        let lower = arr.Lower();
        for (i, &val) in breaks.iter().enumerate() {
            arr.SetValue(lower + i as i32, val)?;
        }
        Ok(())
    }
}

#[derive(Debug, Clone)]
pub struct Adaptor3d_Curve {
    curve: Curve,
    interval: [f64; 2],
    trsf: Option<gp_Trsf>,
}

impl Adaptor3d_Curve {
    pub(crate) fn from_curve(
        curve: Curve,
        interval: [f64; 2],
        trsf: Option<gp_Trsf>,
    ) -> OccResult<Self> {
        Ok(Self {
            curve,
            interval,
            trsf,
        })
    }

    pub fn GetType(&self) -> GeomAbs_CurveType {
        match &self.curve {
            Curve::Line { .. } => GeomAbs_Line,
            Curve::Circle { .. } => GeomAbs_Circle,
            Curve::Ellipse { .. } => GeomAbs_Ellipse,
            Curve::Spline { .. } | Curve::RationalSpline { .. } => GeomAbs_BSplineCurve,
            _ => GeomAbs_OtherCurve,
        }
    }

    pub fn FirstParameter(&self) -> f64 {
        self.interval[0]
    }

    pub fn LastParameter(&self) -> f64 {
        self.interval[1]
    }

    pub fn Value(&self, u: f64) -> OccResult<gp_Pnt> {
        let kc = solidcore_convert::curve(&self.curve)
            .map_err(|e| OccError::Runtime(format!("Adaptor3d_Curve convert: {e}")))?;
        let eval = CurveEval::new(&kc)
            .map_err(|e| OccError::Runtime(format!("Adaptor3d_Curve eval: {e}")))?;
        let p = eval
            .point(u)
            .ok_or_else(|| OccError::Runtime("Adaptor3d_Curve::Value failed".into()))?;
        let mut xyz = [p.x, p.y, p.z];
        if let Some(t) = &self.trsf {
            xyz = t.apply_point(xyz);
        }
        Ok(gp_Pnt::from_array(xyz))
    }
}

#[derive(Debug, Clone)]
pub struct BRepAdaptor_Curve2d {
    pcurve: Geom2d_Curve,
    first: f64,
    last: f64,
}

impl BRepAdaptor_Curve2d {
    pub fn new(edge: &TopoDS_Edge, face: &TopoDS_Face) -> OccResult<Self> {
        let (pcurve, first, last) = BRep_Tool::CurveOnSurface(edge, face)?;
        let Some(pcurve) = pcurve else {
            return Err(OccError::Runtime(
                "BRepAdaptor_Curve2d::new: edge has no pcurve on face".into(),
            ));
        };
        Ok(Self {
            pcurve,
            first,
            last,
        })
    }

    pub fn FirstParameter(&self) -> f64 {
        self.first
    }

    pub fn LastParameter(&self) -> f64 {
        self.last
    }

    pub fn Value(&self, u: f64) -> OccResult<gp_Pnt2d> {
        self.pcurve.Value(u)
    }
}
