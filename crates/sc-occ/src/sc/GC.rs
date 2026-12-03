//! Pure-Rust `OCC.Core.GC` (`GC_MakeArcOfCircle`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::{
    gp_Circ, gp_Pnt, v3_add, v3_cross, v3_dot, v3_norm, v3_normalize, v3_scale, v3_sub,
};
use crate::sc::Geom::Geom_Curve;
use solidcore_record::brep::{Curve, Frame};
use std::f64::consts::TAU;

#[derive(Debug, Clone)]
pub struct GC_MakeArcOfCircle {
    curve: Option<Geom_Curve>,
}

impl GC_MakeArcOfCircle {
    pub fn from_3pnts(p1: &gp_Pnt, p2: &gp_Pnt, p3: &gp_Pnt) -> OccResult<Self> {
        let a = p1.as_array();
        let b = p2.as_array();
        let c = p3.as_array();
        let ab = v3_sub(b, a);
        let ac = v3_sub(c, a);
        let n_raw = v3_cross(ab, ac);
        let n_len2 = v3_dot(n_raw, n_raw);
        if n_len2 <= 1e-24 {
            return Ok(Self { curve: None });
        }
        // Circumcenter in 3D:
        // center = a + (|ac|^2 * (n x ab) + |ab|^2 * (ac x n)) / (2 * |n|^2)
        let ab2 = v3_dot(ab, ab);
        let ac2 = v3_dot(ac, ac);
        let num = v3_add(
            v3_scale(v3_cross(n_raw, ab), ac2),
            v3_scale(v3_cross(ac, n_raw), ab2),
        );
        let center = v3_add(a, v3_scale(num, 1.0 / (2.0 * n_len2)));
        let r_vec = v3_sub(a, center);
        let radius = v3_norm(r_vec);
        if !radius.is_finite() || radius <= 1e-12 {
            return Ok(Self { curve: None });
        }
        let Some(z) = v3_normalize(n_raw) else {
            return Ok(Self { curve: None });
        };
        let Some(x) = v3_normalize(r_vec) else {
            return Ok(Self { curve: None });
        };
        let Some(y) = v3_normalize(v3_cross(z, x)) else {
            return Ok(Self { curve: None });
        };
        let angle_of = |p: [f64; 3]| -> f64 {
            let d = v3_sub(p, center);
            v3_dot(d, y).atan2(v3_dot(d, x)).rem_euclid(TAU)
        };
        let a2 = angle_of(b);
        let a3 = angle_of(c);
        // Ensure the arc starts at p1 (angle 0), passes through p2 (a2), and ends at p3 (a3).
        let (frame, interval) = if a2 <= a3 {
            (
                Frame {
                    origin: center,
                    x_axis: x,
                    y_axis: y,
                },
                [0.0, a3],
            )
        } else {
            // Flip y (and z) so positive angle goes through p2 to p3.
            let y_flip = [-y[0], -y[1], -y[2]];
            let a3_flip = (TAU - a3).rem_euclid(TAU);
            (
                Frame {
                    origin: center,
                    x_axis: x,
                    y_axis: y_flip,
                },
                [0.0, a3_flip],
            )
        };
        let curve = Geom_Curve::from_record(Curve::Circle { frame, radius }, interval, None);
        Ok(Self { curve: Some(curve) })
    }

    pub fn from_circ_params(circ: &gp_Circ, a1: f64, a2: f64, sense: bool) -> OccResult<Self> {
        let mut frame = circ.Position().to_frame();
        let (t0, t1) = if sense {
            let mut end = a2;
            while end <= a1 {
                end += TAU;
            }
            (a1, end)
        } else {
            frame.y_axis = [-frame.y_axis[0], -frame.y_axis[1], -frame.y_axis[2]];
            let s1 = -a1;
            let mut s2 = -a2;
            while s2 <= s1 {
                s2 += TAU;
            }
            (s1, s2)
        };
        let curve = Geom_Curve::from_record(
            Curve::Circle {
                frame,
                radius: circ.Radius(),
            },
            [t0, t1],
            None,
        );
        Ok(Self { curve: Some(curve) })
    }

    pub fn from_circ_pnts(
        circ: &gp_Circ,
        p1: &gp_Pnt,
        p2: &gp_Pnt,
        sense: bool,
    ) -> OccResult<Self> {
        let pos = circ.Position();
        let o = pos.Location().as_array();
        let x = pos.XDirection().as_array();
        let y = pos.YDirection().as_array();
        let angle = |p: &gp_Pnt| -> f64 {
            let d = v3_sub(p.as_array(), o);
            v3_dot(d, y).atan2(v3_dot(d, x))
        };
        Self::from_circ_params(circ, angle(p1), angle(p2), sense)
    }

    pub fn IsDone(&self) -> bool {
        self.curve.is_some()
    }

    pub fn Value(&self) -> OccResult<Geom_Curve> {
        self.curve
            .clone()
            .ok_or_else(|| OccError::Runtime("GC_MakeArcOfCircle::Value: not done".into()))
    }
}
