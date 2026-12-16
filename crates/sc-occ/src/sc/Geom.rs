//! Pure-Rust `OCC.Core.Geom` (`Geom_Surface`, `Geom_Curve`, `Geom_Plane`,
//! `Geom_CylindricalSurface`, `Geom_BSplineSurface`, `Geom_BezierSurface`,
//! `Geom_BSplineCurve`, `Geom_BezierCurve`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::{gp_Ax3, gp_Pln, gp_Pnt, gp_Trsf};
use crate::sc::TColStd::TColStd_Array1OfReal;
use solidcore::eval::{CurveEval, SurfaceEval};
use solidcore_record::brep::{Curve, Surface};

pub(crate) fn group_knots(flat: &[f64]) -> (Vec<f64>, Vec<i32>) {
    let mut distinct: Vec<f64> = Vec::new();
    let mut mults: Vec<i32> = Vec::new();
    for &k in flat {
        if let Some(&last) = distinct.last() {
            if (k - last).abs() <= 1e-12 {
                if let Some(m) = mults.last_mut() {
                    *m += 1;
                }
                continue;
            }
        }
        distinct.push(k);
        mults.push(1);
    }
    (distinct, mults)
}

#[derive(Debug, Clone)]
pub struct Geom_Surface {
    pub(crate) surface: Surface,
    pub(crate) domain: [[f64; 2]; 2],
    pub(crate) trsf: Option<gp_Trsf>,
}

impl Geom_Surface {
    pub(crate) fn from_record(
        surface: Surface,
        domain: [[f64; 2]; 2],
        trsf: Option<gp_Trsf>,
    ) -> Self {
        Self {
            surface,
            domain,
            trsf,
        }
    }

    pub(crate) fn eval(&self) -> OccResult<SurfaceEval> {
        let ksurf = solidcore_convert::surface(&self.surface)
            .map_err(|e| OccError::Runtime(format!("Geom_Surface convert: {e}")))?;
        SurfaceEval::new(&ksurf)
            .map_err(|e| OccError::Runtime(format!("Geom_Surface eval init: {e}")))
    }

    pub(crate) fn eval_point_and_derivs(
        &self,
        u: f64,
        v: f64,
    ) -> OccResult<([f64; 3], [f64; 3], [f64; 3])> {
        let eval = self.eval()?;
        let (p, du, dv) = eval
            .derivs(u, v)
            .ok_or_else(|| OccError::Runtime("Geom_Surface::derivs failed".into()))?;
        let mut p = [p.x, p.y, p.z];
        let mut du = [du.x, du.y, du.z];
        let mut dv = [dv.x, dv.y, dv.z];
        if let Some(t) = &self.trsf {
            p = t.apply_point(p);
            du = t.apply_vec(du);
            dv = t.apply_vec(dv);
        }
        Ok((p, du, dv))
    }

    pub fn Bounds(&self) -> OccResult<(f64, f64, f64, f64)> {
        Ok((
            self.domain[0][0],
            self.domain[0][1],
            self.domain[1][0],
            self.domain[1][1],
        ))
    }

    pub fn Value(&self, u: f64, v: f64) -> OccResult<gp_Pnt> {
        let eval = self.eval()?;
        let p = eval
            .point([u, v])
            .ok_or_else(|| OccError::Runtime("Geom_Surface::Value evaluation failed".into()))?;
        let mut xyz = [p.x, p.y, p.z];
        if let Some(t) = &self.trsf {
            xyz = t.apply_point(xyz);
        }
        Ok(gp_Pnt::from_array(xyz))
    }
}

pub struct Geom_Plane;
impl Geom_Plane {
    pub fn new(pln: &gp_Pln) -> OccResult<Geom_Surface> {
        let pos = pln.Position();
        let surface = Surface::Plane {
            origin: pos.Location().as_array(),
            u_axis: pos.XDirection().as_array(),
            v_axis: pos.YDirection().as_array(),
        };
        Ok(Geom_Surface::from_record(
            surface,
            [[-1e100, 1e100], [-1e100, 1e100]],
            None,
        ))
    }
}

pub struct Geom_CylindricalSurface;
impl Geom_CylindricalSurface {
    pub fn new(ax3: &gp_Ax3, radius: f64) -> OccResult<Geom_Surface> {
        if !radius.is_finite() || radius < 0.0 {
            return Err(OccError::Runtime(format!(
                "Geom_CylindricalSurface: invalid radius {radius}"
            )));
        }
        let surface = Surface::Cylinder {
            frame: ax3.to_frame(),
            radius,
        };
        Ok(Geom_Surface::from_record(
            surface,
            [[0.0, std::f64::consts::TAU], [-1e100, 1e100]],
            None,
        ))
    }
}

#[derive(Debug, Clone)]
pub struct Geom_Curve {
    pub(crate) curve: Curve,
    pub(crate) interval: [f64; 2],
    pub(crate) trsf: Option<gp_Trsf>,
}

impl Geom_Curve {
    pub(crate) fn from_record(curve: Curve, interval: [f64; 2], trsf: Option<gp_Trsf>) -> Self {
        Self {
            curve,
            interval,
            trsf,
        }
    }

    pub(crate) fn eval(&self) -> OccResult<CurveEval> {
        let kcurve = solidcore_convert::curve(&self.curve)
            .map_err(|e| OccError::Runtime(format!("Geom_Curve convert: {e}")))?;
        CurveEval::new(&kcurve)
            .map_err(|e| OccError::Runtime(format!("Geom_Curve eval init: {e}")))
    }

    pub fn Value(&self, u: f64) -> OccResult<gp_Pnt> {
        let eval = self.eval()?;
        let p = eval
            .point(u)
            .ok_or_else(|| OccError::Runtime("Geom_Curve::Value evaluation failed".into()))?;
        let mut xyz = [p.x, p.y, p.z];
        if let Some(t) = &self.trsf {
            xyz = t.apply_point(xyz);
        }
        Ok(gp_Pnt::from_array(xyz))
    }

    pub fn FirstParameter(&self) -> f64 {
        self.interval[0]
    }

    pub fn LastParameter(&self) -> f64 {
        self.interval[1]
    }

    /// Construct a clamped/general non-rational B-spline curve from poles, distinct knots,
    /// knot multiplicities, and polynomial degree (matching `Geom_BSplineCurve(Poles, Knots, Mults, Degree)`).
    pub fn from_bspline(
        poles: &[gp_Pnt],
        knots: &[f64],
        mults: &[i32],
        degree: i32,
    ) -> OccResult<Self> {
        if degree < 1 || poles.len() < (degree as usize) + 1 || knots.len() != mults.len() {
            return Err(OccError::Runtime(
                "Geom_Curve::from_bspline: invalid degree/poles/knots".into(),
            ));
        }
        let mut flat_knots = Vec::new();
        for (&k, &m) in knots.iter().zip(mults.iter()) {
            if m <= 0 {
                return Err(OccError::Runtime(
                    "Geom_Curve::from_bspline: non-positive knot multiplicity".into(),
                ));
            }
            for _ in 0..m {
                flat_knots.push(k);
            }
        }
        if flat_knots.len() != poles.len() + (degree as usize) + 1 {
            return Err(OccError::Runtime(format!(
                "Geom_Curve::from_bspline: knot count {} != poles {} + degree {} + 1",
                flat_knots.len(),
                poles.len(),
                degree
            )));
        }
        let u0 = flat_knots[degree as usize];
        let u1 = flat_knots[poles.len()];
        let points: Vec<[f64; 3]> = poles.iter().map(gp_Pnt::as_array).collect();
        Ok(Self::from_record(
            Curve::Spline {
                knots: flat_knots,
                points,
            },
            [u0, u1],
            None,
        ))
    }
}

#[derive(Debug, Clone)]
pub struct Geom_BSplineSurface {
    u_degree: i32,
    v_degree: i32,
    poles: Vec<Vec<[f64; 3]>>,
    weights: Vec<Vec<f64>>,
    is_rational: bool,
    u_knots: Vec<f64>,
    u_mults: Vec<i32>,
    v_knots: Vec<f64>,
    v_mults: Vec<i32>,
    domain: [[f64; 2]; 2],
    surface: Surface,
}

impl Geom_BSplineSurface {
    pub(crate) fn from_surface(surface: &Surface, trsf: Option<&gp_Trsf>) -> OccResult<Self> {
        let apply = |p: [f64; 3]| trsf.map_or(p, |t| t.apply_point(p));
        match surface {
            Surface::Spline {
                u_knots,
                v_knots,
                points,
            } => {
                let nu = points.len();
                let nv = points.first().map_or(0, Vec::len);
                if nu == 0 || nv == 0 {
                    return Err(OccError::Runtime("BSplineSurface: empty pole grid".into()));
                }
                let u_degree = u_knots.len().saturating_sub(nu + 1) as i32;
                let v_degree = v_knots.len().saturating_sub(nv + 1) as i32;
                let poles: Vec<Vec<[f64; 3]>> = points
                    .iter()
                    .map(|row| row.iter().map(|&p| apply(p)).collect())
                    .collect();
                let weights = vec![vec![1.0; nv]; nu];
                let (uk, um) = group_knots(u_knots);
                let (vk, vm) = group_knots(v_knots);
                let u0 = *u_knots.get(u_degree as usize).unwrap_or(&0.0);
                let u1 = *u_knots.get(nu).unwrap_or(&1.0);
                let v0 = *v_knots.get(v_degree as usize).unwrap_or(&0.0);
                let v1 = *v_knots.get(nv).unwrap_or(&1.0);
                let transformed_surf = Surface::Spline {
                    u_knots: u_knots.clone(),
                    v_knots: v_knots.clone(),
                    points: poles.clone(),
                };
                Ok(Self {
                    u_degree,
                    v_degree,
                    poles,
                    weights,
                    is_rational: false,
                    u_knots: uk,
                    u_mults: um,
                    v_knots: vk,
                    v_mults: vm,
                    domain: [[u0, u1], [v0, v1]],
                    surface: transformed_surf,
                })
            }
            Surface::RationalSpline {
                u_knots,
                v_knots,
                homogeneous,
            } => {
                let nu = homogeneous.len();
                let nv = homogeneous.first().map_or(0, Vec::len);
                if nu == 0 || nv == 0 {
                    return Err(OccError::Runtime("BSplineSurface: empty pole grid".into()));
                }
                let u_degree = u_knots.len().saturating_sub(nu + 1) as i32;
                let v_degree = v_knots.len().saturating_sub(nv + 1) as i32;
                let mut poles = Vec::with_capacity(nu);
                let mut weights = Vec::with_capacity(nu);
                let mut new_hom = Vec::with_capacity(nu);
                let mut has_non_unit_w = false;
                for row in homogeneous {
                    let mut prow = Vec::with_capacity(nv);
                    let mut wrow = Vec::with_capacity(nv);
                    let mut hrow = Vec::with_capacity(nv);
                    for &[xw, yw, zw, w] in row {
                        let w_safe = if w.abs() > 1e-15 { w } else { 1.0 };
                        let p = apply([xw / w_safe, yw / w_safe, zw / w_safe]);
                        if (w_safe - 1.0).abs() > 1e-12 {
                            has_non_unit_w = true;
                        }
                        prow.push(p);
                        wrow.push(w_safe);
                        hrow.push([p[0] * w_safe, p[1] * w_safe, p[2] * w_safe, w_safe]);
                    }
                    poles.push(prow);
                    weights.push(wrow);
                    new_hom.push(hrow);
                }
                let (uk, um) = group_knots(u_knots);
                let (vk, vm) = group_knots(v_knots);
                let u0 = *u_knots.get(u_degree as usize).unwrap_or(&0.0);
                let u1 = *u_knots.get(nu).unwrap_or(&1.0);
                let v0 = *v_knots.get(v_degree as usize).unwrap_or(&0.0);
                let v1 = *v_knots.get(nv).unwrap_or(&1.0);
                let transformed_surf = Surface::RationalSpline {
                    u_knots: u_knots.clone(),
                    v_knots: v_knots.clone(),
                    homogeneous: new_hom,
                };
                Ok(Self {
                    u_degree,
                    v_degree,
                    poles,
                    weights,
                    is_rational: has_non_unit_w,
                    u_knots: uk,
                    u_mults: um,
                    v_knots: vk,
                    v_mults: vm,
                    domain: [[u0, u1], [v0, v1]],
                    surface: transformed_surf,
                })
            }
            _ => Err(OccError::Runtime(
                "Geom_BSplineSurface: surface is not a B-spline".into(),
            )),
        }
    }

    pub fn UDegree(&self) -> i32 {
        self.u_degree
    }
    pub fn VDegree(&self) -> i32 {
        self.v_degree
    }
    pub fn NbUPoles(&self) -> i32 {
        self.poles.len() as i32
    }
    pub fn NbVPoles(&self) -> i32 {
        self.poles.first().map_or(0, Vec::len) as i32
    }
    pub fn IsRational(&self) -> bool {
        self.is_rational
    }
    pub fn Bounds(&self) -> OccResult<(f64, f64, f64, f64)> {
        Ok((
            self.domain[0][0],
            self.domain[0][1],
            self.domain[1][0],
            self.domain[1][1],
        ))
    }
    pub fn Pole(&self, u: i32, v: i32) -> OccResult<gp_Pnt> {
        let ui = usize::try_from(u - 1)
            .map_err(|_| OccError::Runtime(format!("BSplineSurface::Pole invalid u={u}")))?;
        let vi = usize::try_from(v - 1)
            .map_err(|_| OccError::Runtime(format!("BSplineSurface::Pole invalid v={v}")))?;
        let p = self
            .poles
            .get(ui)
            .and_then(|row| row.get(vi))
            .ok_or_else(|| OccError::Runtime(format!("BSplineSurface::Pole ({u},{v}) out of range")))?;
        Ok(gp_Pnt::from_array(*p))
    }
    pub fn Weight(&self, u: i32, v: i32) -> OccResult<f64> {
        let ui = usize::try_from(u - 1)
            .map_err(|_| OccError::Runtime(format!("BSplineSurface::Weight invalid u={u}")))?;
        let vi = usize::try_from(v - 1)
            .map_err(|_| OccError::Runtime(format!("BSplineSurface::Weight invalid v={v}")))?;
        self.weights
            .get(ui)
            .and_then(|row| row.get(vi))
            .copied()
            .ok_or_else(|| OccError::Runtime(format!("BSplineSurface::Weight ({u},{v}) out of range")))
    }
    pub fn NbUKnots(&self) -> i32 {
        self.u_knots.len() as i32
    }
    pub fn UKnot(&self, i: i32) -> OccResult<f64> {
        let idx = usize::try_from(i - 1)
            .map_err(|_| OccError::Runtime(format!("BSplineSurface::UKnot invalid i={i}")))?;
        self.u_knots
            .get(idx)
            .copied()
            .ok_or_else(|| OccError::Runtime(format!("BSplineSurface::UKnot {i} out of range")))
    }
    pub fn UMultiplicity(&self, i: i32) -> OccResult<i32> {
        let idx = usize::try_from(i - 1)
            .map_err(|_| OccError::Runtime(format!("BSplineSurface::UMultiplicity invalid i={i}")))?;
        self.u_mults
            .get(idx)
            .copied()
            .ok_or_else(|| {
                OccError::Runtime(format!("BSplineSurface::UMultiplicity {i} out of range"))
            })
    }
    pub fn NbVKnots(&self) -> i32 {
        self.v_knots.len() as i32
    }
    pub fn VKnot(&self, i: i32) -> OccResult<f64> {
        let idx = usize::try_from(i - 1)
            .map_err(|_| OccError::Runtime(format!("BSplineSurface::VKnot invalid i={i}")))?;
        self.v_knots
            .get(idx)
            .copied()
            .ok_or_else(|| OccError::Runtime(format!("BSplineSurface::VKnot {i} out of range")))
    }
    pub fn VMultiplicity(&self, i: i32) -> OccResult<i32> {
        let idx = usize::try_from(i - 1)
            .map_err(|_| OccError::Runtime(format!("BSplineSurface::VMultiplicity invalid i={i}")))?;
        self.v_mults
            .get(idx)
            .copied()
            .ok_or_else(|| {
                OccError::Runtime(format!("BSplineSurface::VMultiplicity {i} out of range"))
            })
    }
    pub fn Value(&self, u: f64, v: f64) -> OccResult<gp_Pnt> {
        let ksurf = solidcore_convert::surface(&self.surface)
            .map_err(|e| OccError::Runtime(format!("BSplineSurface convert: {e}")))?;
        let eval = SurfaceEval::new(&ksurf)
            .map_err(|e| OccError::Runtime(format!("BSplineSurface eval: {e}")))?;
        let p = eval
            .point([u, v])
            .ok_or_else(|| OccError::Runtime("BSplineSurface::Value failed".into()))?;
        Ok(gp_Pnt::new(p.x, p.y, p.z))
    }
}

#[derive(Debug, Clone)]
pub struct Geom_BezierSurface {
    inner: Geom_BSplineSurface,
}

impl Geom_BezierSurface {
    pub(crate) fn from_bspline(inner: Geom_BSplineSurface) -> Self {
        Self { inner }
    }
    pub fn UDegree(&self) -> i32 {
        self.inner.UDegree()
    }
    pub fn VDegree(&self) -> i32 {
        self.inner.VDegree()
    }
    pub fn NbUPoles(&self) -> i32 {
        self.inner.NbUPoles()
    }
    pub fn NbVPoles(&self) -> i32 {
        self.inner.NbVPoles()
    }
    pub fn Pole(&self, u: i32, v: i32) -> OccResult<gp_Pnt> {
        self.inner.Pole(u, v)
    }
    pub fn Value(&self, u: f64, v: f64) -> OccResult<gp_Pnt> {
        self.inner.Value(u, v)
    }
}

#[derive(Debug, Clone)]
pub struct Geom_BSplineCurve {
    degree: i32,
    poles: Vec<[f64; 3]>,
    weights: Vec<f64>,
    is_rational: bool,
    knots: Vec<f64>,
    curve: Curve,
}

impl Geom_BSplineCurve {
    pub(crate) fn from_curve(curve: &Curve, trsf: Option<&gp_Trsf>) -> OccResult<Self> {
        let apply = |p: [f64; 3]| trsf.map_or(p, |t| t.apply_point(p));
        match curve {
            Curve::Spline { knots, points } => {
                let n = points.len();
                if n == 0 {
                    return Err(OccError::Runtime("BSplineCurve: empty poles".into()));
                }
                let degree = knots.len().saturating_sub(n + 1) as i32;
                let poles: Vec<[f64; 3]> = points.iter().map(|&p| apply(p)).collect();
                let (distinct, _) = group_knots(knots);
                let transformed = Curve::Spline {
                    knots: knots.clone(),
                    points: poles.clone(),
                };
                Ok(Self {
                    degree,
                    poles,
                    weights: vec![1.0; n],
                    is_rational: false,
                    knots: distinct,
                    curve: transformed,
                })
            }
            Curve::RationalSpline { knots, homogeneous } => {
                let n = homogeneous.len();
                if n == 0 {
                    return Err(OccError::Runtime("BSplineCurve: empty poles".into()));
                }
                let degree = knots.len().saturating_sub(n + 1) as i32;
                let mut poles = Vec::with_capacity(n);
                let mut weights = Vec::with_capacity(n);
                let mut new_hom = Vec::with_capacity(n);
                let mut has_non_unit = false;
                for &[xw, yw, zw, w] in homogeneous {
                    let w_safe = if w.abs() > 1e-15 { w } else { 1.0 };
                    let p = apply([xw / w_safe, yw / w_safe, zw / w_safe]);
                    if (w_safe - 1.0).abs() > 1e-12 {
                        has_non_unit = true;
                    }
                    poles.push(p);
                    weights.push(w_safe);
                    new_hom.push([p[0] * w_safe, p[1] * w_safe, p[2] * w_safe, w_safe]);
                }
                let (distinct, _) = group_knots(knots);
                let transformed = Curve::RationalSpline {
                    knots: knots.clone(),
                    homogeneous: new_hom,
                };
                Ok(Self {
                    degree,
                    poles,
                    weights,
                    is_rational: has_non_unit,
                    knots: distinct,
                    curve: transformed,
                })
            }
            _ => Err(OccError::Runtime(
                "Geom_BSplineCurve: curve is not a B-spline".into(),
            )),
        }
    }

    pub fn Degree(&self) -> i32 {
        self.degree
    }
    pub fn NbPoles(&self) -> i32 {
        self.poles.len() as i32
    }
    pub fn NbKnots(&self) -> i32 {
        self.knots.len() as i32
    }
    pub fn Pole(&self, i: i32) -> OccResult<gp_Pnt> {
        let idx = usize::try_from(i - 1)
            .map_err(|_| OccError::Runtime(format!("BSplineCurve::Pole invalid i={i}")))?;
        self.poles
            .get(idx)
            .map(|&p| gp_Pnt::from_array(p))
            .ok_or_else(|| OccError::Runtime(format!("BSplineCurve::Pole {i} out of range")))
    }
    pub fn Value(&self, u: f64) -> OccResult<gp_Pnt> {
        let kc = solidcore_convert::curve(&self.curve)
            .map_err(|e| OccError::Runtime(format!("BSplineCurve convert: {e}")))?;
        let eval = CurveEval::new(&kc)
            .map_err(|e| OccError::Runtime(format!("BSplineCurve eval: {e}")))?;
        let p = eval
            .point(u)
            .ok_or_else(|| OccError::Runtime("BSplineCurve::Value failed".into()))?;
        Ok(gp_Pnt::new(p.x, p.y, p.z))
    }
    pub fn Knots(&self, arr: &mut TColStd_Array1OfReal) -> OccResult<()> {
        let lower = arr.Lower();
        for (i, &k) in self.knots.iter().enumerate() {
            arr.SetValue(lower + i as i32, k)?;
        }
        Ok(())
    }
    pub fn IsRational(&self) -> bool {
        self.is_rational
    }
    pub fn Weight(&self, i: i32) -> OccResult<f64> {
        let idx = usize::try_from(i - 1)
            .map_err(|_| OccError::Runtime(format!("BSplineCurve::Weight invalid i={i}")))?;
        self.weights
            .get(idx)
            .copied()
            .ok_or_else(|| OccError::Runtime(format!("BSplineCurve::Weight {i} out of range")))
    }
}

#[derive(Debug, Clone)]
pub struct Geom_BezierCurve {
    inner: Geom_BSplineCurve,
}

impl Geom_BezierCurve {
    pub(crate) fn from_bspline(inner: Geom_BSplineCurve) -> Self {
        Self { inner }
    }
    pub fn Degree(&self) -> i32 {
        self.inner.Degree()
    }
    pub fn NbPoles(&self) -> i32 {
        self.inner.NbPoles()
    }
    pub fn Pole(&self, i: i32) -> OccResult<gp_Pnt> {
        self.inner.Pole(i)
    }
    pub fn Value(&self, u: f64) -> OccResult<gp_Pnt> {
        self.inner.Value(u)
    }
    pub fn IsRational(&self) -> bool {
        self.inner.IsRational()
    }
    pub fn Weight(&self, i: i32) -> OccResult<f64> {
        self.inner.Weight(i)
    }
}
