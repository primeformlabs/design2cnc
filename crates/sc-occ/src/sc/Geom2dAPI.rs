//! Pure-Rust `OCC.Core.Geom2dAPI` (`Geom2dAPI_InterCurveCurve`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::gp_Pnt2d;
use crate::sc::Geom2d::{Curve2dKind, Geom2d_Curve};

#[derive(Debug, Clone)]
pub struct Geom2dAPI_InterCurveCurve {
    points: Vec<gp_Pnt2d>,
    /// Overlap segments as `(param_on_first_start, param_on_first_end)`.
    segments: Vec<(f64, f64)>,
}

fn seg_intersect_2d(
    a0: [f64; 2],
    a1: [f64; 2],
    b0: [f64; 2],
    b1: [f64; 2],
    tol: f64,
) -> Option<(f64, f64, [f64; 2])> {
    let da = [a1[0] - a0[0], a1[1] - a0[1]];
    let db = [b1[0] - b0[0], b1[1] - b0[1]];
    let denom = da[0] * db[1] - da[1] * db[0];
    if denom.abs() <= 1e-15 {
        return None;
    }
    let diff = [b0[0] - a0[0], b0[1] - a0[1]];
    let t = (diff[0] * db[1] - diff[1] * db[0]) / denom;
    let s = (diff[0] * da[1] - diff[1] * da[0]) / denom;
    let eps = tol.max(1e-9) / (da[0].hypot(da[1]).max(db[0].hypot(db[1])).max(1.0));
    if t >= -eps && t <= 1.0 + eps && s >= -eps && s <= 1.0 + eps {
        let tc = t.clamp(0.0, 1.0);
        let p = [a0[0] + tc * da[0], a0[1] + tc * da[1]];
        Some((tc, s.clamp(0.0, 1.0), p))
    } else {
        None
    }
}

fn sample_params(c: &Geom2d_Curve, min_samples: usize) -> Vec<f64> {
    let u0 = c.FirstParameter().clamp(-1e6, 1e6);
    let u1 = c.LastParameter().clamp(-1e6, 1e6);
    if !(u1 > u0) {
        return vec![u0];
    }
    let mut ts = Vec::with_capacity(min_samples + 32);
    for i in 0..=min_samples {
        ts.push(u0 + (u1 - u0) * (i as f64 / min_samples as f64));
    }
    if let Some(knots) = c.inner_knots() {
        for &k in knots {
            if k > u0 + 1e-12 && k < u1 - 1e-12 {
                ts.push(k);
            }
        }
    }
    ts.sort_by(|a, b| a.total_cmp(b));
    let mut dedup = Vec::with_capacity(ts.len());
    for t in ts {
        if dedup.last().is_none_or(|&prev| t - prev > 1e-12) {
            dedup.push(t);
        }
    }
    dedup
}

/// Exact intersection of a `Geom2d_Line` (`origin + t * dir`, `t in [line_first, line_last]`)
/// against any finite `Geom2d_Curve` (`u in [curve.first, curve.last]`).
/// When `line_is_first` is true, `segments` stores parameters along the line (`t`);
/// otherwise it stores parameters along `curve` (`u`).
fn intersect_line_and_curve(
    origin: [f64; 2],
    dir: [f64; 2],
    line_first: f64,
    line_last: f64,
    curve: &Geom2d_Curve,
    tol: f64,
    line_is_first: bool,
) -> (Vec<gp_Pnt2d>, Vec<(f64, f64)>) {
    let mut points: Vec<gp_Pnt2d> = Vec::new();
    let mut segments: Vec<(f64, f64)> = Vec::new();

    let signed_perp = |p: [f64; 2]| (p[0] - origin[0]) * dir[1] - (p[1] - origin[1]) * dir[0];
    let along = |p: [f64; 2]| (p[0] - origin[0]) * dir[0] + (p[1] - origin[1]) * dir[1];
    let in_line_range = |t: f64| t >= line_first - tol && t <= line_last + tol;

    let us = sample_params(curve, 128);
    if us.len() < 2 {
        return (points, segments);
    }

    let pts: Vec<(f64, [f64; 2], f64)> = us
        .into_iter()
        .filter_map(|u| {
            let p = curve.Value(u).ok()?.as_array();
            Some((u, p, signed_perp(p)))
        })
        .collect();
    if pts.len() < 2 {
        return (points, segments);
    }

    let seg_tol = tol.max(1e-7);
    let pt_tol = tol.max(1e-8);
    let mut collin_run: Option<(f64, f64)> = None;

    let push_point = |points: &mut Vec<gp_Pnt2d>, pt: gp_Pnt2d| {
        if !points
            .iter()
            .any(|prev| prev.Distance(&pt) <= tol.max(1e-8))
        {
            points.push(pt);
        }
    };

    let flush_run = |run: &mut Option<(f64, f64)>, segments: &mut Vec<(f64, f64)>| {
        if let Some((a, b)) = run.take() {
            if (b - a).abs() > 1e-11 {
                segments.push((a.min(b), a.max(b)));
            }
        }
    };

    for w in pts.windows(2) {
        let (u0, p0, f0) = w[0];
        let (u1, p1, f1) = w[1];
        let um = 0.5 * (u0 + u1);
        let pm = curve.Value(um).map_or(
            [0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1])],
            |q| q.as_array(),
        );
        let fm = signed_perp(pm);

        // Collinear overlap check: both endpoints AND midpoint lie on the line.
        if f0.abs() <= seg_tol && f1.abs() <= seg_tol && fm.abs() <= seg_tol {
            let t0 = along(p0);
            let t1 = along(p1);
            let t_lo = t0.min(t1).max(line_first);
            let t_hi = t0.max(t1).min(line_last);
            if t_hi >= t_lo - tol {
                let (s0, s1) = if line_is_first { (t_lo, t_hi) } else { (u0, u1) };
                match &mut collin_run {
                    Some((ra, rb)) => {
                        *ra = ra.min(s0.min(s1));
                        *rb = rb.max(s0.max(s1));
                    }
                    None => {
                        collin_run = Some((s0.min(s1), s0.max(s1)));
                    }
                }
            }
            continue;
        }
        flush_run(&mut collin_run, &mut segments);

        // Endpoint hits.
        if f0.abs() <= pt_tol && in_line_range(along(p0)) {
            push_point(&mut points, gp_Pnt2d::from_array(p0));
        }
        if f1.abs() <= pt_tol && in_line_range(along(p1)) {
            push_point(&mut points, gp_Pnt2d::from_array(p1));
        }

        // Strict sign change: bisect to machine precision.
        if (f0 < 0.0 && f1 > 0.0) || (f0 > 0.0 && f1 < 0.0) {
            let (mut a, mut fa) = (u0, f0);
            let mut b = u1;
            for _ in 0..60 {
                let m = 0.5 * (a + b);
                let Ok(q) = curve.Value(m) else { break };
                let fm_i = signed_perp(q.as_array());
                if fm_i.abs() <= 1e-14 || (b - a).abs() <= 1e-14 {
                    a = m;
                    b = m;
                    break;
                }
                if (fa < 0.0 && fm_i < 0.0) || (fa > 0.0 && fm_i > 0.0) {
                    a = m;
                    fa = fm_i;
                } else {
                    b = m;
                }
            }
            let root_u = 0.5 * (a + b);
            if let Ok(q) = curve.Value(root_u) {
                if in_line_range(along(q.as_array())) {
                    push_point(&mut points, q);
                }
            }
        } else if fm.abs() < f0.abs() && fm.abs() < f1.abs() && fm.abs() < 1e-2 {
            // Near-tangent touch: golden-section minimization of |signed_perp(c(u))|.
            let phi = 0.618_033_988_749_894_9;
            let (mut a, mut b) = (u0, u1);
            let mut c_pt = b - phi * (b - a);
            let mut d_pt = a + phi * (b - a);
            let eval_abs = |u: f64| {
                curve
                    .Value(u)
                    .map_or(f64::INFINITY, |q| signed_perp(q.as_array()).abs())
            };
            let mut fc = eval_abs(c_pt);
            let mut fd = eval_abs(d_pt);
            for _ in 0..45 {
                if fc < fd {
                    b = d_pt;
                    d_pt = c_pt;
                    fd = fc;
                    c_pt = b - phi * (b - a);
                    fc = eval_abs(c_pt);
                } else {
                    a = c_pt;
                    c_pt = d_pt;
                    fc = fd;
                    d_pt = a + phi * (b - a);
                    fd = eval_abs(d_pt);
                }
            }
            let u_min = 0.5 * (a + b);
            if let Ok(q) = curve.Value(u_min) {
                if signed_perp(q.as_array()).abs() <= pt_tol && in_line_range(along(q.as_array())) {
                    push_point(&mut points, q);
                }
            }
        }
    }
    flush_run(&mut collin_run, &mut segments);

    (points, segments)
}

impl Geom2dAPI_InterCurveCurve {
    pub fn new(c1: &Geom2d_Curve, c2: &Geom2d_Curve, tol: f64) -> OccResult<Self> {
        let tol = tol.abs().max(1e-10);
        let mut points = Vec::new();
        let mut segments = Vec::new();

        // 1. Exact path: Line vs Line.
        if let (
            Curve2dKind::Line {
                origin: o1,
                dir: d1,
            },
            Curve2dKind::Line {
                origin: o2,
                dir: d2,
            },
        ) = (&c1.kind, &c2.kind)
        {
            let denom = d1[0] * d2[1] - d1[1] * d2[0];
            let diff = [o2[0] - o1[0], o2[1] - o1[1]];
            if denom.abs() > 1e-12 {
                let u1 = (diff[0] * d2[1] - diff[1] * d2[0]) / denom;
                let u2 = (diff[0] * d1[1] - diff[1] * d1[0]) / denom;
                if u1 >= c1.first - tol
                    && u1 <= c1.last + tol
                    && u2 >= c2.first - tol
                    && u2 <= c2.last + tol
                {
                    points.push(gp_Pnt2d::new(o1[0] + u1 * d1[0], o1[1] + u1 * d1[1]));
                }
            } else {
                let perp = (diff[0] * d1[1] - diff[1] * d1[0]).abs();
                if perp <= tol.max(1e-8) {
                    let dot = d1[0] * d2[0] + d1[1] * d2[1];
                    let proj = |p: [f64; 2]| (p[0] - o1[0]) * d1[0] + (p[1] - o1[1]) * d1[1];
                    let p2a = [o2[0] + c2.first * d2[0], o2[1] + c2.first * d2[1]];
                    let p2b = [o2[0] + c2.last * d2[0], o2[1] + c2.last * d2[1]];
                    let (q0, q1) = if dot >= 0.0 {
                        (proj(p2a), proj(p2b))
                    } else {
                        (proj(p2b), proj(p2a))
                    };
                    let lo = c1.first.max(q0.min(q1));
                    let hi = c1.last.min(q0.max(q1));
                    if hi > lo + tol {
                        segments.push((lo, hi));
                    } else if (hi - lo).abs() <= tol {
                        let m = 0.5 * (lo + hi);
                        points.push(gp_Pnt2d::new(o1[0] + m * d1[0], o1[1] + m * d1[1]));
                    }
                }
            }
            return Ok(Self { points, segments });
        }

        // 2. Exact path: Line vs arbitrary finite 2D curve (handles infinite Geom2d_Line!).
        if let Curve2dKind::Line { origin, dir } = &c1.kind {
            let (pts, segs) =
                intersect_line_and_curve(*origin, *dir, c1.first, c1.last, c2, tol, true);
            return Ok(Self {
                points: pts,
                segments: segs,
            });
        }
        if let Curve2dKind::Line { origin, dir } = &c2.kind {
            let (pts, segs) =
                intersect_line_and_curve(*origin, *dir, c2.first, c2.last, c1, tol, false);
            return Ok(Self {
                points: pts,
                segments: segs,
            });
        }

        // 3. General 2D curve-curve intersection: polyline sampling + Newton refinement.
        let s1: Vec<(f64, [f64; 2])> = sample_params(c1, 64)
            .into_iter()
            .filter_map(|u| Some((u, c1.Value(u).ok()?.as_array())))
            .collect();
        let s2: Vec<(f64, [f64; 2])> = sample_params(c2, 64)
            .into_iter()
            .filter_map(|u| Some((u, c2.Value(u).ok()?.as_array())))
            .collect();
        for w1 in s1.windows(2) {
            for w2 in s2.windows(2) {
                if let Some((ta, tb, p)) = seg_intersect_2d(w1[0].1, w1[1].1, w2[0].1, w2[1].1, tol)
                {
                    let mut u1 = w1[0].0 + ta * (w1[1].0 - w1[0].0);
                    let mut u2 = w2[0].0 + tb * (w2[1].0 - w2[0].0);
                    let h = 1e-6;
                    for _ in 0..6 {
                        let (Ok(pa), Ok(pb)) = (c1.Value(u1), c2.Value(u2)) else {
                            break;
                        };
                        let fx = pa.X() - pb.X();
                        let fy = pa.Y() - pb.Y();
                        if fx.hypot(fy) <= 1e-12 {
                            break;
                        }
                        let (Ok(pa_h), Ok(pb_h)) = (c1.Value(u1 + h), c2.Value(u2 + h)) else {
                            break;
                        };
                        let j00 = (pa_h.X() - pa.X()) / h;
                        let j10 = (pa_h.Y() - pa.Y()) / h;
                        let j01 = -(pb_h.X() - pb.X()) / h;
                        let j11 = -(pb_h.Y() - pb.Y()) / h;
                        let det = j00 * j11 - j01 * j10;
                        if det.abs() <= 1e-18 {
                            break;
                        }
                        let du1 = (fx * j11 - fy * j01) / det;
                        let du2 = (j00 * fy - j10 * fx) / det;
                        u1 = (u1 - du1).clamp(c1.first, c1.last);
                        u2 = (u2 - du2).clamp(c2.first, c2.last);
                    }
                    let refined = c1.Value(u1).unwrap_or_else(|_| gp_Pnt2d::from_array(p));
                    if !points
                        .iter()
                        .any(|prev| prev.Distance(&refined) <= tol.max(1e-6))
                    {
                        points.push(refined);
                    }
                }
            }
        }
        Ok(Self { points, segments })
    }

    pub fn NbPoints(&self) -> i32 {
        self.points.len() as i32
    }

    pub fn NbSegments(&self) -> i32 {
        self.segments.len() as i32
    }

    /// 1-based OCCT index.
    pub fn Point(&self, idx: i32) -> OccResult<gp_Pnt2d> {
        let i = usize::try_from(idx - 1).map_err(|_| {
            OccError::Runtime(format!("Geom2dAPI_InterCurveCurve::Point invalid idx {idx}"))
        })?;
        self.points.get(i).copied().ok_or_else(|| {
            OccError::Runtime(format!(
                "Geom2dAPI_InterCurveCurve::Point {idx} out of range"
            ))
        })
    }

    /// 1-based OCCT index.
    pub fn SegmentParams(&self, idx: i32) -> OccResult<(f64, f64)> {
        let i = usize::try_from(idx - 1).map_err(|_| {
            OccError::Runtime(format!(
                "Geom2dAPI_InterCurveCurve::SegmentParams invalid idx {idx}"
            ))
        })?;
        self.segments.get(i).copied().ok_or_else(|| {
            OccError::Runtime(format!(
                "Geom2dAPI_InterCurveCurve::SegmentParams {idx} out of range"
            ))
        })
    }
}
