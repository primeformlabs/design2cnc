//! Pure-Rust `OCC.Core.ElSLib` (`elslib`) analytic surface inverse parameterizations.

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::OccResult;
use crate::sc::gp::{gp_Ax3, gp_Pnt, v3_dot, v3_sub};
use std::f64::consts::TAU;

#[inline]
fn wrap_0_tau(a: f64) -> f64 {
    let r = a.rem_euclid(TAU);
    if r >= TAU { 0.0 } else { r }
}

pub struct elslib;

impl elslib {
    pub fn PlaneParameters(pos: &gp_Ax3, p: &gp_Pnt) -> OccResult<(f64, f64)> {
        let d = v3_sub(p.as_array(), pos.Location().as_array());
        let u = v3_dot(d, pos.XDirection().as_array());
        let v = v3_dot(d, pos.YDirection().as_array());
        Ok((u, v))
    }

    pub fn CylinderParameters(pos: &gp_Ax3, _radius: f64, p: &gp_Pnt) -> OccResult<(f64, f64)> {
        let d = v3_sub(p.as_array(), pos.Location().as_array());
        let x = v3_dot(d, pos.XDirection().as_array());
        let y = v3_dot(d, pos.YDirection().as_array());
        let v = v3_dot(d, pos.Direction().as_array());
        let u = wrap_0_tau(y.atan2(x));
        Ok((u, v))
    }

    pub fn ConeParameters(
        pos: &gp_Ax3,
        radius: f64,
        semi_angle: f64,
        p: &gp_Pnt,
    ) -> OccResult<(f64, f64)> {
        let d = v3_sub(p.as_array(), pos.Location().as_array());
        let x = v3_dot(d, pos.XDirection().as_array());
        let y = v3_dot(d, pos.YDirection().as_array());
        let z = v3_dot(d, pos.Direction().as_array());
        let r_p = x.hypot(y);
        let u = if r_p > 1e-15 {
            wrap_0_tau(y.atan2(x))
        } else {
            0.0
        };
        // OCCT ElSLib::ConeParameters: P(u,v) = O + (R + v*sin(a))*(cos u X + sin u Y) + v*cos(a)*Z
        // Project (r_p - R, z) onto unit generatrix (sin(a), cos(a)).
        let sa = semi_angle.sin();
        let ca = semi_angle.cos();
        let v = (r_p - radius) * sa + z * ca;
        Ok((u, v))
    }

    pub fn SphereParameters(pos: &gp_Ax3, _radius: f64, p: &gp_Pnt) -> OccResult<(f64, f64)> {
        let d = v3_sub(p.as_array(), pos.Location().as_array());
        let x = v3_dot(d, pos.XDirection().as_array());
        let y = v3_dot(d, pos.YDirection().as_array());
        let z = v3_dot(d, pos.Direction().as_array());
        let rho = x.hypot(y);
        let u = if rho > 1e-15 {
            wrap_0_tau(y.atan2(x))
        } else {
            0.0
        };
        let v = z.atan2(rho);
        Ok((u, v))
    }

    pub fn TorusParameters(
        pos: &gp_Ax3,
        major_r: f64,
        _minor_r: f64,
        p: &gp_Pnt,
    ) -> OccResult<(f64, f64)> {
        let d = v3_sub(p.as_array(), pos.Location().as_array());
        let x = v3_dot(d, pos.XDirection().as_array());
        let y = v3_dot(d, pos.YDirection().as_array());
        let z = v3_dot(d, pos.Direction().as_array());
        let rho = x.hypot(y);
        let u = if rho > 1e-15 {
            wrap_0_tau(y.atan2(x))
        } else {
            0.0
        };
        let v = wrap_0_tau(z.atan2(rho - major_r));
        Ok((u, v))
    }
}
