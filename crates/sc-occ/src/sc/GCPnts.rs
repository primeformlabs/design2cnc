//! Pure-Rust `OCC.Core.GCPnts` (`GCPnts_QuasiUniformDeflection`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::{gp_Pnt, v3_cross, v3_norm, v3_sub};
use crate::sc::BRepAdaptor::BRepAdaptor_Curve;
use crate::sc::GeomAbs::GeomAbs_Line;

pub struct GCPnts_QuasiUniformDeflection {
    done: bool,
    params: Vec<f64>,
    points: Vec<gp_Pnt>,
}

fn point_to_segment_dist(p: [f64; 3], a: [f64; 3], b: [f64; 3]) -> f64 {
    let ab = v3_sub(b, a);
    let len = v3_norm(ab);
    if len <= 1e-15 {
        return v3_norm(v3_sub(p, a));
    }
    let ap = v3_sub(p, a);
    v3_norm(v3_cross(ap, ab)) / len
}

fn subdivide(
    curve: &BRepAdaptor_Curve,
    t0: f64,
    p0: gp_Pnt,
    t1: f64,
    p1: gp_Pnt,
    defl: f64,
    depth: usize,
    out_t: &mut Vec<f64>,
    out_p: &mut Vec<gp_Pnt>,
) -> OccResult<()> {
    if depth >= 10 || (t1 - t0).abs() <= 1e-12 {
        out_t.push(t1);
        out_p.push(p1);
        return Ok(());
    }
    let tm = 0.5 * (t0 + t1);
    let pm = curve.Value(tm)?;
    let sag = point_to_segment_dist(pm.as_array(), p0.as_array(), p1.as_array());
    if sag > defl {
        subdivide(curve, t0, p0, tm, pm, defl, depth + 1, out_t, out_p)?;
        subdivide(curve, tm, pm, t1, p1, defl, depth + 1, out_t, out_p)?;
    } else {
        out_t.push(t1);
        out_p.push(p1);
    }
    Ok(())
}

impl GCPnts_QuasiUniformDeflection {
    pub fn new(curve: &BRepAdaptor_Curve, deflection: f64) -> OccResult<Self> {
        let defl = if deflection.is_finite() && deflection > 1e-9 {
            deflection
        } else {
            1e-3
        };
        let t0 = curve.FirstParameter();
        let t1 = curve.LastParameter();
        if !t0.is_finite() || !t1.is_finite() || (t1 - t0).abs() <= 1e-15 {
            return Ok(Self {
                done: false,
                params: Vec::new(),
                points: Vec::new(),
            });
        }
        let p0 = curve.Value(t0)?;
        let p1 = curve.Value(t1)?;
        if curve.GetType() == GeomAbs_Line {
            return Ok(Self {
                done: true,
                params: vec![t0, t1],
                points: vec![p0, p1],
            });
        }
        // Start with at least 4 initial spans so closed curves (p0 == p1) subdivide properly.
        let initial_spans = 8usize;
        let mut params = vec![t0];
        let mut points = vec![p0];
        let mut prev_t = t0;
        let mut prev_p = p0;
        for i in 1..=initial_spans {
            let next_t = t0 + (t1 - t0) * (i as f64 / initial_spans as f64);
            let next_p = if i == initial_spans {
                p1
            } else {
                curve.Value(next_t)?
            };
            subdivide(
                curve,
                prev_t,
                prev_p,
                next_t,
                next_p,
                defl,
                0,
                &mut params,
                &mut points,
            )?;
            prev_t = next_t;
            prev_p = next_p;
        }
        Ok(Self {
            done: true,
            params,
            points,
        })
    }

    pub fn IsDone(&self) -> bool {
        self.done
    }

    pub fn NbPoints(&self) -> i32 {
        self.points.len() as i32
    }

    pub fn try_NbPoints(&self) -> OccResult<i32> {
        Ok(self.NbPoints())
    }

    /// 1-based OCCT index.
    pub fn Value(&self, idx: i32) -> OccResult<gp_Pnt> {
        let i = usize::try_from(idx - 1).map_err(|_| {
            OccError::Runtime(format!(
                "GCPnts_QuasiUniformDeflection::Value invalid idx {idx}"
            ))
        })?;
        self.points.get(i).copied().ok_or_else(|| {
            OccError::Runtime(format!(
                "GCPnts_QuasiUniformDeflection::Value {idx} out of range"
            ))
        })
    }

    /// 1-based OCCT index.
    pub fn Parameter(&self, idx: i32) -> f64 {
        crate::sc::ffi::occ_or_panic(
            self.try_Parameter(idx),
            "GCPnts_QuasiUniformDeflection::Parameter",
        )
    }

    pub fn try_Parameter(&self, idx: i32) -> OccResult<f64> {
        let i = usize::try_from(idx - 1).map_err(|_| {
            OccError::Runtime(format!(
                "GCPnts_QuasiUniformDeflection::Parameter invalid idx {idx}"
            ))
        })?;
        self.params.get(i).copied().ok_or_else(|| {
            OccError::Runtime(format!(
                "GCPnts_QuasiUniformDeflection::Parameter {idx} out of range"
            ))
        })
    }
}
