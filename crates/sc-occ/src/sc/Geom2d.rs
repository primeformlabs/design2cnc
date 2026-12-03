//! Pure-Rust `OCC.Core.Geom2d` (`Geom2d_Curve`, `Geom2d_Line`, `Geom2d_TrimmedCurve`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::{gp_Ax3, gp_Dir2d, gp_Pnt, gp_Pnt2d, gp_Trsf};
use crate::sc::ElSLib::elslib;
use solidcore::eval::SurfaceEval;
use solidcore_record::brep::{Curve2, Surface};
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

#[inline]
fn wrap_near(angle: f64, reference: f64) -> f64 {
    reference + (angle - reference + PI).rem_euclid(TAU) - PI
}

/// Evaluate a 2D B-spline curve via De Boor's algorithm.
pub(crate) fn eval_curve2(c: &Curve2, u: f64) -> OccResult<[f64; 2]> {
    match c {
        Curve2::Spline { knots, points } => {
            let n = points.len();
            if n == 0 || knots.len() < n + 1 {
                return Err(OccError::Runtime("Curve2::Spline malformed".into()));
            }
            let p = knots.len() - n - 1;
            let u_clamped = u.clamp(knots[p], knots[n]);
            let span = find_span(n, p, u_clamped, knots);
            let mut d: Vec<[f64; 2]> = (0..=p).map(|j| points[span - p + j]).collect();
            for r in 1..=p {
                for j in (r..=p).rev() {
                    let denom = knots[span + 1 + j - r] - knots[span + j - p];
                    let alpha = if denom.abs() > 1e-15 {
                        (u_clamped - knots[span + j - p]) / denom
                    } else {
                        0.0
                    };
                    d[j] = [
                        (1.0 - alpha) * d[j - 1][0] + alpha * d[j][0],
                        (1.0 - alpha) * d[j - 1][1] + alpha * d[j][1],
                    ];
                }
            }
            Ok(d[p])
        }
        Curve2::RationalSpline { knots, homogeneous } => {
            let n = homogeneous.len();
            if n == 0 || knots.len() < n + 1 {
                return Err(OccError::Runtime("Curve2::RationalSpline malformed".into()));
            }
            let p = knots.len() - n - 1;
            let u_clamped = u.clamp(knots[p], knots[n]);
            let span = find_span(n, p, u_clamped, knots);
            let mut d: Vec<[f64; 3]> = (0..=p).map(|j| homogeneous[span - p + j]).collect();
            for r in 1..=p {
                for j in (r..=p).rev() {
                    let denom = knots[span + 1 + j - r] - knots[span + j - p];
                    let alpha = if denom.abs() > 1e-15 {
                        (u_clamped - knots[span + j - p]) / denom
                    } else {
                        0.0
                    };
                    d[j] = [
                        (1.0 - alpha) * d[j - 1][0] + alpha * d[j][0],
                        (1.0 - alpha) * d[j - 1][1] + alpha * d[j][1],
                        (1.0 - alpha) * d[j - 1][2] + alpha * d[j][2],
                    ];
                }
            }
            let w = d[p][2];
            if w.abs() < 1e-15 {
                return Err(OccError::Runtime("Curve2::RationalSpline zero weight".into()));
            }
            Ok([d[p][0] / w, d[p][1] / w])
        }
    }
}

fn find_span(n: usize, p: usize, u: f64, knots: &[f64]) -> usize {
    if u >= knots[n] {
        return n - 1;
    }
    if u <= knots[p] {
        return p;
    }
    let mut low = p;
    let mut high = n;
    let mut mid = (low + high) / 2;
    while u < knots[mid] || u >= knots[mid + 1] {
        if u < knots[mid] {
            high = mid;
        } else {
            low = mid;
        }
        mid = (low + high) / 2;
    }
    mid
}

#[derive(Debug, Clone)]
pub(crate) enum AnalyticProj {
    Plane(gp_Ax3),
    Cylinder(gp_Ax3, f64),
    Cone(gp_Ax3, f64, f64),
    Sphere(gp_Ax3, f64),
    Torus(gp_Ax3, f64, f64),
}

impl AnalyticProj {
    fn project(&self, p: [f64; 3]) -> OccResult<(f64, f64)> {
        let pt = gp_Pnt::from_array(p);
        match self {
            Self::Plane(pos) => elslib::PlaneParameters(pos, &pt),
            Self::Cylinder(pos, r) => elslib::CylinderParameters(pos, *r, &pt),
            Self::Cone(pos, r, a) => elslib::ConeParameters(pos, *r, *a, &pt),
            Self::Sphere(pos, r) => elslib::SphereParameters(pos, *r, &pt),
            Self::Torus(pos, r_maj, r_min) => elslib::TorusParameters(pos, *r_maj, *r_min, &pt),
        }
    }

    fn is_u_periodic(&self) -> bool {
        !matches!(self, Self::Plane(_))
    }

    fn is_v_periodic(&self) -> bool {
        matches!(self, Self::Torus(_, _, _))
    }
}

/// Maps a SolidCore raw `Curve2` (in `face.parameters()` UV space, e.g. NURBS quarter-turn `[0..4]`)
/// into OCCT's canonical analytic `(u, v)` space, preserving seam values (`u = 0` vs `u = 2*pi`).
#[derive(Debug, Clone)]
pub(crate) struct AnalyticPcurveMap {
    pub(crate) curve: Curve2,
    pub(crate) eval: Arc<SurfaceEval>,
    pub(crate) trsf: Option<gp_Trsf>,
    pub(crate) proj: AnalyticProj,
    pub(crate) raw_domain: [[f64; 2]; 2],
    pub(crate) occt_bounds: (f64, f64, f64, f64),
    pub(crate) uv_swapped: bool,
    pub(crate) u_reversed: bool,
    pub(crate) v_reversed: bool,
}

impl AnalyticPcurveMap {
    pub(crate) fn eval_occt_uv(&self, t: f64) -> OccResult<[f64; 2]> {
        let [ru, rv] = eval_curve2(&self.curve, t)?;
        let pt = self
            .eval
            .point([ru, rv])
            .ok_or_else(|| OccError::Runtime("AnalyticPcurveMap: surface eval failed".into()))?;
        let p = self
            .trsf
            .as_ref()
            .map_or([pt.x, pt.y, pt.z], |tr| tr.apply_point([pt.x, pt.y, pt.z]));
        let (mut au, mut av) = self.proj.project(p)?;

        let [[ru0, ru1], [rv0, rv1]] = self.raw_domain;
        let fu = if (ru1 - ru0).abs() > 1e-15 {
            ((ru - ru0) / (ru1 - ru0)).clamp(0.0, 1.0)
        } else {
            0.5
        };
        let fv = if (rv1 - rv0).abs() > 1e-15 {
            ((rv - rv0) / (rv1 - rv0)).clamp(0.0, 1.0)
        } else {
            0.5
        };

        if self.proj.is_u_periodic() {
            let mut frac = if self.uv_swapped { fv } else { fu };
            if self.u_reversed {
                frac = 1.0 - frac;
            }
            let u_ref = self.occt_bounds.0 + frac * (self.occt_bounds.1 - self.occt_bounds.0);
            au = wrap_near(au, u_ref);
        }
        if self.proj.is_v_periodic() {
            let mut frac = if self.uv_swapped { fu } else { fv };
            if self.v_reversed {
                frac = 1.0 - frac;
            }
            let v_ref = self.occt_bounds.2 + frac * (self.occt_bounds.3 - self.occt_bounds.2);
            av = wrap_near(av, v_ref);
        }
        Ok([au, av])
    }
}

#[derive(Debug, Clone)]
pub(crate) enum Curve2dKind {
    Line {
        origin: [f64; 2],
        dir: [f64; 2],
    },
    Spline {
        curve: Curve2,
    },
    /// Exact 2D affine remap `u' = a*u + b*v + tx, v' = c*u + d*v + ty`.
    AffineSpline {
        curve: Curve2,
        m: [[f64; 3]; 2],
    },
    /// General NURBS-parameterized analytic surface remap into OCCT analytic UV space.
    AnalyticMapped(Arc<AnalyticPcurveMap>),
}

#[derive(Debug, Clone)]
pub struct Geom2d_Curve {
    pub(crate) kind: Curve2dKind,
    pub(crate) first: f64,
    pub(crate) last: f64,
}

impl Geom2d_Curve {
    pub(crate) fn from_curve2(curve: Curve2, first: f64, last: f64) -> Self {
        Self {
            kind: Curve2dKind::Spline { curve },
            first,
            last,
        }
    }

    pub(crate) fn from_affine_curve2(
        curve: Curve2,
        m: [[f64; 3]; 2],
        first: f64,
        last: f64,
    ) -> Self {
        Self {
            kind: Curve2dKind::AffineSpline { curve, m },
            first,
            last,
        }
    }

    pub(crate) fn from_analytic_map(map: AnalyticPcurveMap, first: f64, last: f64) -> Self {
        Self {
            kind: Curve2dKind::AnalyticMapped(Arc::new(map)),
            first,
            last,
        }
    }

    pub(crate) fn inner_knots(&self) -> Option<&[f64]> {
        let c = match &self.kind {
            Curve2dKind::Line { .. } => return None,
            Curve2dKind::Spline { curve } => curve,
            Curve2dKind::AffineSpline { curve, .. } => curve,
            Curve2dKind::AnalyticMapped(m) => &m.curve,
        };
        match c {
            Curve2::Spline { knots, .. } | Curve2::RationalSpline { knots, .. } => Some(knots),
        }
    }

    pub(crate) fn to_curve2(&self) -> Curve2 {
        match &self.kind {
            Curve2dKind::Line { origin, dir } => {
                let p0 = [origin[0] + dir[0] * self.first, origin[1] + dir[1] * self.first];
                let p1 = [origin[0] + dir[0] * self.last, origin[1] + dir[1] * self.last];
                Curve2::Spline {
                    knots: vec![self.first, self.first, self.last, self.last],
                    points: vec![p0, p1],
                }
            }
            Curve2dKind::Spline { curve } => curve.clone(),
            Curve2dKind::AffineSpline { curve, m } => match curve {
                Curve2::Spline { knots, points } => Curve2::Spline {
                    knots: knots.clone(),
                    points: points
                        .iter()
                        .map(|&[u, v]| {
                            [
                                m[0][0] * u + m[0][1] * v + m[0][2],
                                m[1][0] * u + m[1][1] * v + m[1][2],
                            ]
                        })
                        .collect(),
                },
                Curve2::RationalSpline { knots, homogeneous } => Curve2::RationalSpline {
                    knots: knots.clone(),
                    homogeneous: homogeneous
                        .iter()
                        .map(|&[uw, vw, w]| {
                            [
                                m[0][0] * uw + m[0][1] * vw + m[0][2] * w,
                                m[1][0] * uw + m[1][1] * vw + m[1][2] * w,
                                w,
                            ]
                        })
                        .collect(),
                },
            },
            Curve2dKind::AnalyticMapped(_) => {
                // Sample into piecewise-linear spline over [first, last].
                let n = 16usize;
                let mut pts = Vec::with_capacity(n + 1);
                let mut knots = Vec::with_capacity(n + 3);
                knots.push(self.first);
                for i in 0..=n {
                    let t = self.first + (self.last - self.first) * (i as f64 / n as f64);
                    knots.push(t);
                    let xy = self.Value(t).map_or([0.0, 0.0], |p| p.as_array());
                    pts.push(xy);
                }
                knots.push(self.last);
                Curve2::Spline { knots, points: pts }
            }
        }
    }

    pub fn Value(&self, u: f64) -> OccResult<gp_Pnt2d> {
        match &self.kind {
            Curve2dKind::Line { origin, dir } => Ok(gp_Pnt2d::new(
                origin[0] + dir[0] * u,
                origin[1] + dir[1] * u,
            )),
            Curve2dKind::Spline { curve } => {
                let xy = eval_curve2(curve, u)?;
                Ok(gp_Pnt2d::from_array(xy))
            }
            Curve2dKind::AffineSpline { curve, m } => {
                let [ru, rv] = eval_curve2(curve, u)?;
                Ok(gp_Pnt2d::new(
                    m[0][0] * ru + m[0][1] * rv + m[0][2],
                    m[1][0] * ru + m[1][1] * rv + m[1][2],
                ))
            }
            Curve2dKind::AnalyticMapped(map) => {
                let xy = map.eval_occt_uv(u)?;
                Ok(gp_Pnt2d::from_array(xy))
            }
        }
    }

    pub fn FirstParameter(&self) -> f64 {
        self.first
    }

    pub fn LastParameter(&self) -> f64 {
        self.last
    }
}

pub(crate) fn build_occt_pcurve(
    pcurve: Curve2,
    first: f64,
    last: f64,
    surface: &Surface,
    nurbs: Option<&Surface>,
    raw_domain: [[f64; 2]; 2],
    trsf: Option<gp_Trsf>,
    occt_bounds: (f64, f64, f64, f64),
    proj: Option<AnalyticProj>,
) -> Geom2d_Curve {
    let Some(proj) = proj else {
        return Geom2d_Curve::from_curve2(pcurve, first, last);
    };

    // Fast exact paths when `nurbs.is_none()` and no non-identity transform complicates the map.
    if nurbs.is_none() {
        match (surface, &proj) {
            (
                Surface::Plane {
                    origin,
                    u_axis,
                    v_axis,
                },
                AnalyticProj::Plane(pos),
            ) => {
                let o = trsf.map_or(*origin, |t| t.apply_point(*origin));
                let ux = trsf.map_or(*u_axis, |t| t.apply_vec(*u_axis));
                let vy = trsf.map_or(*v_axis, |t| t.apply_vec(*v_axis));
                let po = pos.Location().as_array();
                let px = pos.XDirection().as_array();
                let py = pos.YDirection().as_array();
                let d0 = [o[0] - po[0], o[1] - po[1], o[2] - po[2]];
                let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
                let m = [
                    [dot(ux, px), dot(vy, px), dot(d0, px)],
                    [dot(ux, py), dot(vy, py), dot(d0, py)],
                ];
                return Geom2d_Curve::from_affine_curve2(pcurve, m, first, last);
            }
            (
                Surface::PlaneThrough {
                    origin,
                    u_point,
                    v_point,
                },
                AnalyticProj::Plane(pos),
            ) => {
                let ux_raw = [
                    u_point[0] - origin[0],
                    u_point[1] - origin[1],
                    u_point[2] - origin[2],
                ];
                let vy_raw = [
                    v_point[0] - origin[0],
                    v_point[1] - origin[1],
                    v_point[2] - origin[2],
                ];
                let o = trsf.map_or(*origin, |t| t.apply_point(*origin));
                let ux = trsf.map_or(ux_raw, |t| t.apply_vec(ux_raw));
                let vy = trsf.map_or(vy_raw, |t| t.apply_vec(vy_raw));
                let po = pos.Location().as_array();
                let px = pos.XDirection().as_array();
                let py = pos.YDirection().as_array();
                let d0 = [o[0] - po[0], o[1] - po[1], o[2] - po[2]];
                let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
                let m = [
                    [dot(ux, px), dot(vy, px), dot(d0, px)],
                    [dot(ux, py), dot(vy, py), dot(d0, py)],
                ];
                return Geom2d_Curve::from_affine_curve2(pcurve, m, first, last);
            }
            (Surface::Cylinder { .. }, AnalyticProj::Cylinder(_, _))
            | (Surface::Sphere { .. }, AnalyticProj::Sphere(_, _))
                if trsf.is_none() =>
            {
                return Geom2d_Curve::from_curve2(pcurve, first, last);
            }
            (Surface::Cone { half_angle, .. }, AnalyticProj::Cone(_, _, _)) if trsf.is_none() => {
                let ca = half_angle.cos();
                let v_scale = if ca.abs() > 1e-12 { 1.0 / ca } else { 1.0 };
                let m = [[1.0, 0.0, 0.0], [0.0, v_scale, 0.0]];
                return Geom2d_Curve::from_affine_curve2(pcurve, m, first, last);
            }
            (Surface::Torus { tube_start, .. }, AnalyticProj::Torus(_, _, _)) if trsf.is_none() => {
                let m = [[1.0, 0.0, 0.0], [0.0, 1.0, *tube_start]];
                return Geom2d_Curve::from_affine_curve2(pcurve, m, first, last);
            }
            _ => {}
        }
    }

    // General path (handles NURBS-backed Cylinder/Cone/Sphere/Torus/BallPatch AND transformed faces).
    let param_surf = nurbs.unwrap_or(surface);
    let Ok(ksurf) = solidcore_convert::surface(param_surf) else {
        return Geom2d_Curve::from_curve2(pcurve, first, last);
    };
    let Ok(eval) = SurfaceEval::new(&ksurf) else {
        return Geom2d_Curve::from_curve2(pcurve, first, last);
    };

    // Detect whether raw (ru, rv) aligns with analytic (u, v) or is swapped/reversed.
    let [[ru0, ru1], [rv0, rv1]] = raw_domain;
    let rmu = 0.5 * (ru0 + ru1);
    let rmv = 0.5 * (rv0 + rv1);
    let du_step = (ru1 - ru0) * 1e-3;
    let dv_step = (rv1 - rv0) * 1e-3;

    let eval_proj = |ru: f64, rv: f64| -> Option<(f64, f64)> {
        let pt = eval.point([ru, rv])?;
        let p = trsf.map_or([pt.x, pt.y, pt.z], |t| t.apply_point([pt.x, pt.y, pt.z]));
        proj.project(p).ok()
    };

    let (mut uv_swapped, mut u_reversed, mut v_reversed) = (false, false, false);
    if let (Some((u_c, v_c)), Some((u_du, v_du)), Some((u_dv, v_dv))) = (
        eval_proj(rmu, rmv),
        eval_proj(rmu + du_step, rmv),
        eval_proj(rmu, rmv + dv_step),
    ) {
        let du_by_ru = if proj.is_u_periodic() {
            wrap_near(u_du, u_c) - u_c
        } else {
            u_du - u_c
        };
        let du_by_rv = if proj.is_u_periodic() {
            wrap_near(u_dv, u_c) - u_c
        } else {
            u_dv - u_c
        };
        let dv_by_ru = if proj.is_v_periodic() {
            wrap_near(v_du, v_c) - v_c
        } else {
            v_du - v_c
        };
        let dv_by_rv = if proj.is_v_periodic() {
            wrap_near(v_dv, v_c) - v_c
        } else {
            v_dv - v_c
        };
        uv_swapped = du_by_rv.abs() > du_by_ru.abs();
        let u_deriv = if uv_swapped { du_by_rv } else { du_by_ru };
        let v_deriv = if uv_swapped { dv_by_ru } else { dv_by_rv };
        u_reversed = u_deriv < 0.0;
        v_reversed = v_deriv < 0.0;
    }

    Geom2d_Curve::from_analytic_map(
        AnalyticPcurveMap {
            curve: pcurve,
            eval: Arc::new(eval),
            trsf,
            proj,
            raw_domain,
            occt_bounds,
            uv_swapped,
            u_reversed,
            v_reversed,
        },
        first,
        last,
    )
}

pub struct Geom2d_Line;
impl Geom2d_Line {
    pub fn new(pnt: &gp_Pnt2d, dir: &gp_Dir2d) -> OccResult<Geom2d_Curve> {
        Ok(Geom2d_Curve {
            kind: Curve2dKind::Line {
                origin: pnt.as_array(),
                dir: dir.as_array(),
            },
            first: -1e100,
            last: 1e100,
        })
    }
}

pub struct Geom2d_TrimmedCurve;
impl Geom2d_TrimmedCurve {
    pub fn new(curve: &Geom2d_Curve, u1: f64, u2: f64) -> OccResult<Geom2d_Curve> {
        if !u1.is_finite() || !u2.is_finite() || u2 < u1 {
            return Err(OccError::Runtime(format!(
                "Geom2d_TrimmedCurve: invalid bounds [{u1}, {u2}]"
            )));
        }
        Ok(Geom2d_Curve {
            kind: curve.kind.clone(),
            first: u1,
            last: u2,
        })
    }
}
