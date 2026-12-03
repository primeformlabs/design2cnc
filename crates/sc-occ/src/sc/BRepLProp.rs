//! Pure-Rust `OCC.Core.BRepLProp` (`BRepLProp_SLProps`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::{gp_Dir, gp_Pnt, gp_Vec, v3_cross, v3_dot, v3_norm, v3_sub};
use crate::sc::BRepAdaptor::BRepAdaptor_Surface;
use crate::sc::GeomAbs::GeomAbs_SurfaceType;

#[derive(Debug, Clone)]
pub struct BRepLProp_SLProps {
    surf: BRepAdaptor_Surface,
    u: f64,
    v: f64,
    n_order: i32,
    res: f64,
    val: gp_Pnt,
    d1u: gp_Vec,
    d1v: gp_Vec,
    normal: Option<gp_Dir>,
    curvatures: Option<(f64, f64)>,
}

impl BRepLProp_SLProps {
    pub fn new(surf: &BRepAdaptor_Surface, u: f64, v: f64, n: i32, res: f64) -> OccResult<Self> {
        let mut me = Self {
            surf: surf.clone(),
            u,
            v,
            n_order: n,
            res: res.max(1e-15),
            val: gp_Pnt::default(),
            d1u: gp_Vec::default(),
            d1v: gp_Vec::default(),
            normal: None,
            curvatures: None,
        };
        me.SetParameters(u, v)?;
        Ok(me)
    }

    pub fn SetParameters(&mut self, u: f64, v: f64) -> OccResult<()> {
        self.u = u;
        self.v = v;
        let mut p = gp_Pnt::default();
        let mut du = gp_Vec::default();
        let mut dv = gp_Vec::default();
        self.surf.D1(u, v, &mut p, &mut du, &mut dv)?;
        self.val = p;
        self.d1u = du;
        self.d1v = dv;
        let n = v3_cross(du.as_array(), dv.as_array());
        if v3_norm(n) > self.res {
            self.normal = gp_Dir::from_array(n).ok();
        } else {
            self.normal = None;
        }
        self.curvatures = if self.n_order >= 2 {
            self.compute_curvatures(u, v)
        } else {
            None
        };
        Ok(())
    }

    fn compute_curvatures(&self, u: f64, v: f64) -> Option<(f64, f64)> {
        let normal = self.normal?.as_array();
        if self.surf.GetType() == GeomAbs_SurfaceType::GeomAbs_Plane {
            return Some((0.0, 0.0));
        }
        let du = self.d1u.as_array();
        let dv = self.d1v.as_array();
        let e = v3_dot(du, du);
        let f = v3_dot(du, dv);
        let g = v3_dot(dv, dv);
        let det1 = e * g - f * f;
        if !det1.is_finite() || det1 <= 1e-24 {
            return None;
        }

        // Centered finite differences of D1 for D2U, D2UV, D2V.
        let (u0, u1, v0, v1) = self.surf.Bounds();
        let hu = if u0.is_finite() && u1.is_finite() && (u1 - u0).abs() < 1e50 {
            ((u1 - u0).abs() * 1e-5).clamp(1e-6, 1e-4)
        } else {
            1e-5
        };
        let hv = if v0.is_finite() && v1.is_finite() && (v1 - v0).abs() < 1e50 {
            ((v1 - v0).abs() * 1e-5).clamp(1e-6, 1e-4)
        } else {
            1e-5
        };

        let eval_d1 = |uu: f64, vv: f64| -> Option<([f64; 3], [f64; 3])> {
            let mut p = gp_Pnt::default();
            let mut d1u = gp_Vec::default();
            let mut d1v = gp_Vec::default();
            self.surf.D1(uu, vv, &mut p, &mut d1u, &mut d1v).ok()?;
            Some((d1u.as_array(), d1v.as_array()))
        };

        let (du_plus, dv_uplus) = eval_d1(u + hu, v).or_else(|| Some((du, dv)))?;
        let (du_minus, dv_uminus) = eval_d1(u - hu, v).or_else(|| Some((du, dv)))?;
        let (_du_vplus, dv_plus) = eval_d1(u, v + hv).or_else(|| Some((du, dv)))?;
        let (_du_vminus, dv_minus) = eval_d1(u, v - hv).or_else(|| Some((du, dv)))?;

        let inv_2hu = 0.5 / hu;
        let inv_2hv = 0.5 / hv;
        let d2uu = v3_sub(du_plus, du_minus).map(|x| x * inv_2hu);
        let d2uv = v3_sub(dv_uplus, dv_uminus).map(|x| x * inv_2hu);
        let d2vv = v3_sub(dv_plus, dv_minus).map(|x| x * inv_2hv);

        // OCCT sign convention (`LProp_SLProps`): L = +(d2u . N), M = +(d2uv . N), N = +(d2v . N),
        // so convex outward-normal surfaces (e.g. a FORWARD cylinder) have k = -1/R < 0, and
        // REVERSED concave surfaces flip via (surface_normal . outward_normal < 0) to +1/R > 0.
        let l = v3_dot(d2uu, normal);
        let m = v3_dot(d2uv, normal);
        let n_coeff = v3_dot(d2vv, normal);

        let mean = (e * n_coeff - 2.0 * f * m + g * l) / (2.0 * det1);
        let gauss = (l * n_coeff - m * m) / det1;
        if !mean.is_finite() || !gauss.is_finite() {
            return None;
        }
        let disc = (mean * mean - gauss).max(0.0).sqrt();
        let kmin = mean - disc;
        let kmax = mean + disc;
        Some((kmin.min(kmax), kmin.max(kmax)))
    }

    pub fn IsNormalDefined(&mut self) -> bool {
        self.normal.is_some()
    }

    pub fn Normal(&mut self) -> OccResult<gp_Dir> {
        self.normal
            .ok_or_else(|| OccError::Runtime("BRepLProp_SLProps::Normal: undefined normal".into()))
    }

    pub fn Value(&self) -> OccResult<gp_Pnt> {
        Ok(self.val)
    }

    pub fn D1U(&mut self) -> OccResult<gp_Vec> {
        Ok(self.d1u)
    }

    pub fn D1V(&mut self) -> OccResult<gp_Vec> {
        Ok(self.d1v)
    }

    /// `BRepLProp_SLProps.IsCurvatureDefined()` (requires `n >= 2`).
    pub fn IsCurvatureDefined(&mut self) -> bool {
        self.curvatures.is_some()
    }

    /// `BRepLProp_SLProps.MinCurvature()`.
    pub fn MinCurvature(&mut self) -> OccResult<f64> {
        self.curvatures
            .map(|(kmin, _)| kmin)
            .ok_or_else(|| OccError::Runtime("BRepLProp_SLProps::MinCurvature: undefined".into()))
    }

    /// `BRepLProp_SLProps.MaxCurvature()`.
    pub fn MaxCurvature(&mut self) -> OccResult<f64> {
        self.curvatures
            .map(|(_, kmax)| kmax)
            .ok_or_else(|| OccError::Runtime("BRepLProp_SLProps::MaxCurvature: undefined".into()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sc::gp::{gp_Ax2, gp_Dir, gp_Pnt, gp_Vec};
    use crate::sc::BRepAlgoAPI::BRepAlgoAPI_Cut;
    use crate::sc::BRepGProp::BRepGProp_Face;
    use crate::sc::BRepPrimAPI::{BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder};
    use crate::sc::GeomAbs::GeomAbs_SurfaceType;
    use crate::sc::TopAbs::{TopAbs_Orientation, TopAbs_ShapeEnum};
    use crate::sc::TopExp::TopExp_Explorer;
    use crate::sc::TopoDS::{topods, TopoDS_Face};

    fn cylinder_side_face(radius: f64, height: f64) -> TopoDS_Face {
        let ax2 = gp_Ax2::new(
            &gp_Pnt::new(0.0, 0.0, 0.0),
            &gp_Dir::new(0.0, 0.0, 1.0).unwrap(),
        )
        .unwrap();
        let shape = BRepPrimAPI_MakeCylinder::new(&ax2, radius, height)
            .unwrap()
            .Shape()
            .unwrap();
        let mut exp = TopExp_Explorer::new(&shape, TopAbs_ShapeEnum::TopAbs_FACE).unwrap();
        while exp.More() {
            let face = topods::Face(&exp.Current().unwrap()).unwrap();
            let adaptor = BRepAdaptor_Surface::new(&face).unwrap();
            if adaptor.GetType() == GeomAbs_SurfaceType::GeomAbs_Cylinder {
                return face;
            }
            exp.Next();
        }
        panic!("cylinder solid must contain a cylindrical face");
    }

    #[test]
    fn convex_outward_cylinder_has_negative_min_curvature_and_zero_concavity() {
        let radius = 5.0;
        let face = cylinder_side_face(radius, 20.0);
        assert_eq!(face.Orientation(), TopAbs_Orientation::TopAbs_FORWARD);

        let adaptor = BRepAdaptor_Surface::new(&face).unwrap();
        let u = 0.5 * (adaptor.FirstUParameter() + adaptor.LastUParameter());
        let v = 0.5 * (adaptor.FirstVParameter() + adaptor.LastVParameter());

        let mut props = BRepLProp_SLProps::new(&adaptor, u, v, 2, 1e-7).unwrap();
        assert!(props.IsCurvatureDefined());
        let kmin = props.MinCurvature().unwrap();
        let kmax = props.MaxCurvature().unwrap();
        assert!(
            (kmin - (-1.0 / radius)).abs() < 1e-5,
            "expected convex cylinder MinCurvature = {}, got {kmin}",
            -1.0 / radius
        );
        assert!(
            kmax.abs() < 1e-5,
            "expected convex cylinder MaxCurvature = 0.0, got {kmax}"
        );

        // Verify caller sign convention (`milling_surface_finish`): FORWARD face outward normal
        // aligns with geometric surface normal (sign = +1.0) => concave curvature = 0.0.
        let mut pt = gp_Pnt::default();
        let mut outward = gp_Vec::default();
        BRepGProp_Face::new(&face)
            .unwrap()
            .Normal(u, v, &mut pt, &mut outward)
            .unwrap();
        let surf_n = props.Normal().unwrap().as_array();
        let out_n = outward.as_array();
        let sign = if v3_dot(surf_n, out_n) > 0.0 { 1.0 } else { -1.0 };
        assert_eq!(sign, 1.0);
        let concave = (sign * kmin).max(sign * kmax).max(0.0);
        assert!(concave < 1e-5, "convex cylinder must have zero concavity, got {concave}");
    }

    #[test]
    fn concave_reversed_cylinder_yields_positive_concavity_equal_to_inv_radius() {
        let radius = 8.0;
        let face = cylinder_side_face(radius, 20.0).Reversed();
        assert_eq!(face.Orientation(), TopAbs_Orientation::TopAbs_REVERSED);

        let adaptor = BRepAdaptor_Surface::new(&face).unwrap();
        let u = 0.5 * (adaptor.FirstUParameter() + adaptor.LastUParameter());
        let v = 0.5 * (adaptor.FirstVParameter() + adaptor.LastVParameter());

        let mut props = BRepLProp_SLProps::new(&adaptor, u, v, 2, 1e-7).unwrap();
        assert!(props.IsCurvatureDefined());
        let kmin = props.MinCurvature().unwrap();
        let kmax = props.MaxCurvature().unwrap();
        assert!(
            (kmin - (-1.0 / radius)).abs() < 1e-5,
            "expected underlying cylinder MinCurvature = {}, got {kmin}",
            -1.0 / radius
        );
        assert!(kmax.abs() < 1e-5);

        // REVERSED face outward normal opposes geometric surface normal (sign = -1.0),
        // so concave curvature = max(0, sign * kmin, sign * kmax) = +1/R > 0.
        let mut pt = gp_Pnt::default();
        let mut outward = gp_Vec::default();
        BRepGProp_Face::new(&face)
            .unwrap()
            .Normal(u, v, &mut pt, &mut outward)
            .unwrap();
        let surf_n = props.Normal().unwrap().as_array();
        let out_n = outward.as_array();
        let sign = if v3_dot(surf_n, out_n) > 0.0 { 1.0 } else { -1.0 };
        assert_eq!(sign, -1.0);
        let concave = (sign * kmin).max(sign * kmax).max(0.0);
        assert!(
            (concave - (1.0 / radius)).abs() < 1e-5,
            "concave REVERSED cylinder must have concavity = {}, got {concave}",
            1.0 / radius
        );
    }

    #[test]
    fn boolean_cut_internal_cylindrical_hole_has_positive_concavity() {
        let radius = 4.0;
        let box_shape = BRepPrimAPI_MakeBox::new(30.0, 30.0, 20.0)
            .unwrap()
            .Shape()
            .unwrap();
        let ax2 = gp_Ax2::new(
            &gp_Pnt::new(15.0, 15.0, -5.0),
            &gp_Dir::new(0.0, 0.0, 1.0).unwrap(),
        )
        .unwrap();
        let hole_tool = BRepPrimAPI_MakeCylinder::new(&ax2, radius, 30.0)
            .unwrap()
            .Shape()
            .unwrap();
        let part = BRepAlgoAPI_Cut::new(&box_shape, &hole_tool)
            .unwrap()
            .Shape()
            .unwrap();

        let mut found_cyl = false;
        let mut exp = TopExp_Explorer::new(&part, TopAbs_ShapeEnum::TopAbs_FACE).unwrap();
        while exp.More() {
            let face = topods::Face(&exp.Current().unwrap()).unwrap();
            let adaptor = BRepAdaptor_Surface::new(&face).unwrap();
            if adaptor.GetType() == GeomAbs_SurfaceType::GeomAbs_Cylinder {
                found_cyl = true;
                let u = 0.5 * (adaptor.FirstUParameter() + adaptor.LastUParameter());
                let v = 0.5 * (adaptor.FirstVParameter() + adaptor.LastVParameter());
                let mut props = BRepLProp_SLProps::new(&adaptor, u, v, 2, 1e-7).unwrap();
                assert!(props.IsCurvatureDefined());
                let kmin = props.MinCurvature().unwrap();
                let kmax = props.MaxCurvature().unwrap();
                let mut pt = gp_Pnt::default();
                let mut outward = gp_Vec::default();
                BRepGProp_Face::new(&face)
                    .unwrap()
                    .Normal(u, v, &mut pt, &mut outward)
                    .unwrap();
                let sign = if v3_dot(props.Normal().unwrap().as_array(), outward.as_array()) > 0.0 {
                    1.0
                } else {
                    -1.0
                };
                let concave = (sign * kmin).max(sign * kmax).max(0.0);
                assert!(
                    (concave - (1.0 / radius)).abs() < 1e-4,
                    "internal hole wall must have concavity = +1/R = {}, got {concave} (kmin={kmin}, kmax={kmax}, sign={sign})",
                    1.0 / radius
                );
            }
            exp.Next();
        }
        assert!(found_cyl, "cut box must contain an internal cylindrical hole face");
    }
}
