//! Exact 5-axis kinematics (`R = Rz(C) * Ry(B) * Rx(A)`), dual-branch IK,
//! continuous C-axis unwrapping, pole-safe RTCP move subdivision, and tilted travel envelope check.
//!
//! Conventions match `clearnc::compiler_mill5::work_plane_basis` and `clearnc::certify` 1:1.

use crate::types::{Mill5MachineSpec, Mill5MoveKind, Mill5SampledMove};

/// Maximum rotary change per RTCP move (ClearNC certifier enforces `<= 45°`).
pub const MAX_ROTARY_STEP_DEG: f64 = 30.0;
/// Tilt threshold defining the near-pole region (ClearNC certifier enforces `|A|<=5° && |B|<=5°`).
pub const POLE_TILT_DEG: f64 = 6.0;
/// Maximum C-axis delta per move inside the near-pole region (ClearNC certifier enforces `<= 15°`).
pub const MAX_POLE_C_STEP_DEG: f64 = 10.0;

/// Resolved rotary pose and exact orthonormal frame `(u, v, w)` for a tool axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RotarySolution {
    pub tilt_a_deg: f64,
    pub tilt_b_deg: f64,
    pub rotate_c_deg: f64,
    pub u_axis: [f64; 3],
    pub v_axis: [f64; 3],
    pub w_axis: [f64; 3],
}

#[inline]
fn clean_zero(v: f64) -> f64 {
    if v.abs() < 1e-12 {
        0.0
    } else {
        v
    }
}

#[inline]
pub(crate) fn r4(v: f64) -> f64 {
    let x = (v * 10_000.0).round() / 10_000.0;
    if x == 0.0 {
        0.0
    } else {
        x
    }
}

#[inline]
pub(crate) fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
pub(crate) fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
pub(crate) fn norm3(v: [f64; 3]) -> f64 {
    dot3(v, v).sqrt()
}

#[inline]
pub(crate) fn unit3(v: [f64; 3]) -> Option<[f64; 3]> {
    let n = norm3(v);
    if n <= 1e-12 || !n.is_finite() {
        return None;
    }
    Some([v[0] / n, v[1] / n, v[2] / n])
}

/// Exact right-handed orthonormal work-plane basis `(u, v, w)` for `R = Rz(C) * Ry(B) * Rx(A)`.
///
/// Matches `clearnc::compiler_mill5::work_plane_basis` identically.
/// Column `w` is the unit tool axis in global Op 1 coordinates (pointing tip -> spindle).
pub fn work_plane_basis(
    tilt_a_deg: f64,
    tilt_b_deg: f64,
    rotate_c_deg: f64,
) -> ([f64; 3], [f64; 3], [f64; 3]) {
    let a = tilt_a_deg.to_radians();
    let b = tilt_b_deg.to_radians();
    let c = rotate_c_deg.to_radians();
    let (sa, ca) = a.sin_cos();
    let (sb, cb) = b.sin_cos();
    let (sc, cc) = c.sin_cos();

    let rot = |lx: f64, ly: f64, lz: f64| -> [f64; 3] {
        // Rx(A)
        let x1 = lx;
        let y1 = ly * ca - lz * sa;
        let z1 = ly * sa + lz * ca;
        // Ry(B)
        let x2 = x1 * cb + z1 * sb;
        let y2 = y1;
        let z2 = -x1 * sb + z1 * cb;
        // Rz(C)
        let gx = x2 * cc - y2 * sc;
        let gy = x2 * sc + y2 * cc;
        let gz = z2;
        [clean_zero(gx), clean_zero(gy), clean_zero(gz)]
    };

    (rot(1.0, 0.0, 0.0), rot(0.0, 1.0, 0.0), rot(0.0, 0.0, 1.0))
}

/// Normalize an angle into `(-180.0, 180.0]` degrees.
pub fn wrap_deg_180(deg: f64) -> f64 {
    let mut w = (deg + 180.0).rem_euclid(360.0) - 180.0;
    if w <= -180.0 {
        w += 360.0;
    }
    clean_zero(w)
}

/// Unwrap `target_deg` by integer multiples of 360° so it lies inside `[min_deg, max_deg]`
/// and is closest to `reference_deg`.
pub fn unwrap_angle_in_limits(
    target_deg: f64,
    reference_deg: f64,
    limits_deg: [f64; 2],
) -> Option<f64> {
    let lo = limits_deg[0].min(limits_deg[1]);
    let hi = limits_deg[0].max(limits_deg[1]);
    let base = wrap_deg_180(target_deg);
    let mut best: Option<(f64, f64)> = None;
    for k in -4..=4 {
        let cand = base + 360.0 * (k as f64);
        if cand >= lo - 1e-6 && cand <= hi + 1e-6 {
            let clamped = cand.clamp(lo, hi);
            let dist = (clamped - reference_deg).abs();
            if best.is_none_or(|(_, best_d)| dist < best_d - 1e-9) {
                best = Some((clean_zero(clamped), dist));
            }
        }
    }
    best.map(|(v, _)| v)
}

/// Solve dual-branch 5-axis inverse kinematics for a target unit tool axis `w_target` (pointing tip -> spindle).
///
/// Evaluates both `(+tilt, C)` and `(-tilt, C + 180°)` branches so machines with asymmetric
/// tilt limits (e.g., Fanuc `A: -120..30`, DMG DMU50 `A: -35..110`, Haas UMC `B: -35..120`,
/// Makino D200Z `B: 0..180`) reach every physically feasible hemisphere without exceeding limits.
/// Always zeroes the machine's inactive rotary axis (`B=0` on `trunnion_ac`, `A=0` on `*_bc`).
pub fn solve_rotary_for_axis(
    w_target: [f64; 3],
    machine: &Mill5MachineSpec,
    prev_c_deg: Option<f64>,
) -> Option<RotarySolution> {
    let w = unit3(w_target)?;
    let uses_b = machine.kinematics.uses_b_axis();
    let [t_min, t_max] = machine.primary_tilt_limits_deg();
    let (t_lo, t_hi) = (t_min.min(t_max), t_min.max(t_max));
    let c_lim = machine.c_limits_deg;
    let c_ref = prev_c_deg.unwrap_or(0.0);

    // Near-vertical pole (+Z)
    if w[2] >= 1.0 - 1e-9 {
        if 0.0 < t_lo - 1e-6 || 0.0 > t_hi + 1e-6 {
            return None;
        }
        let c = unwrap_angle_in_limits(c_ref, c_ref, c_lim)?;
        let (u, v, wb) = work_plane_basis(0.0, 0.0, c);
        return Some(RotarySolution {
            tilt_a_deg: 0.0,
            tilt_b_deg: 0.0,
            rotate_c_deg: r4(c),
            u_axis: u,
            v_axis: v,
            w_axis: wb,
        });
    }

    let theta = w[2].clamp(-1.0, 1.0).acos().to_degrees();
    let c_pos = if uses_b {
        // Pure BC: w = [sin(B)*cos(C), sin(B)*sin(C), cos(B)]
        w[1].atan2(w[0]).to_degrees()
    } else {
        // Pure AC: w = [sin(A)*sin(C), -sin(A)*cos(C), cos(A)]
        w[0].atan2(-w[1]).to_degrees()
    };

    let candidates = [(theta, c_pos), (-theta, wrap_deg_180(c_pos + 180.0))];
    let t_mid = 0.5 * (t_lo + t_hi);

    let mut best: Option<(RotarySolution, f64)> = None;
    for (raw_tilt, raw_c) in candidates {
        if raw_tilt < t_lo - 1e-6 || raw_tilt > t_hi + 1e-6 {
            continue;
        }
        let tilt = clean_zero(raw_tilt.clamp(t_lo, t_hi));
        let Some(c) = unwrap_angle_in_limits(raw_c, c_ref, c_lim) else {
            continue;
        };
        let (a_deg, b_deg) = if uses_b { (0.0, tilt) } else { (tilt, 0.0) };
        let (u, v, wb) = work_plane_basis(a_deg, b_deg, c);
        // Verify exact forward-kinematics match
        if dot3(wb, w) < 1.0 - 1e-4 {
            continue;
        }
        // Score: continuity in C when chaining moves; otherwise prefer branch well inside tilt limits
        // (and smaller |C| as clean tie-breaker).
        let score = if let Some(pc) = prev_c_deg {
            (c - pc).abs() + 0.05 * (tilt - t_mid).abs()
        } else {
            let margin_to_edge = (tilt - t_lo).min(t_hi - tilt);
            // Prefer deeper interior margin and smaller |C|
            -margin_to_edge + 0.01 * c.abs()
        };
        let sol = RotarySolution {
            tilt_a_deg: r4(a_deg),
            tilt_b_deg: r4(b_deg),
            rotate_c_deg: r4(c),
            u_axis: u,
            v_axis: v,
            w_axis: wb,
        };
        if best.is_none_or(|(_, best_s)| score < best_s) {
            best = Some((sol, score));
        }
    }

    best.map(|(sol, _)| sol)
}

/// Check if a tool axis direction is reachable within `machine` rotary limits.
#[inline]
pub fn is_axis_reachable(w_target: [f64; 3], machine: &Mill5MachineSpec) -> bool {
    solve_rotary_for_axis(w_target, machine, None).is_some()
}

/// Build a [`Mill5SampledMove`] respecting the machine's active rotary axes (`a`/`c` vs `b`/`c`)
/// so ClearNC's `FORBIDDEN_ROTARY_AXIS` check never fires.
pub fn make_sampled_move(
    kind: Mill5MoveKind,
    pos: [f64; 3],
    sol: &RotarySolution,
    machine: &Mill5MachineSpec,
    feed_mm_min: Option<f64>,
) -> Mill5SampledMove {
    let uses_b = machine.kinematics.uses_b_axis();
    Mill5SampledMove {
        kind,
        x: r4(pos[0]),
        y: r4(pos[1]),
        z: r4(pos[2]),
        a_deg: (!uses_b).then_some(r4(sol.tilt_a_deg)),
        b_deg: uses_b.then_some(r4(sol.tilt_b_deg)),
        c_deg: Some(r4(sol.rotate_c_deg)),
        tool_axis: Some([r4(sol.w_axis[0]), r4(sol.w_axis[1]), r4(sol.w_axis[2])]),
        feed_mm_min: feed_mm_min.map(r4),
    }
}

/// Subdivide consecutive simultaneous 5-axis moves so every segment satisfies:
/// - `|ΔA|, |ΔB|, |ΔC| <= MAX_ROTARY_STEP_DEG` (`30°`, safely below certifier `45°` limit)
/// - Near pole (`|A| <= 6° && |B| <= 6°`): `|ΔC| <= MAX_POLE_C_STEP_DEG` (`10°`, safely below certifier `15°` limit)
/// - All rotary coordinates remain strictly within `machine` limits.
pub fn subdivide_5axis_moves(
    moves: &[Mill5SampledMove],
    machine: &Mill5MachineSpec,
) -> Vec<Mill5SampledMove> {
    if moves.len() <= 1 {
        return moves.to_vec();
    }
    let uses_b = machine.kinematics.uses_b_axis();
    let mut out = Vec::with_capacity(moves.len() + 16);
    out.push(moves[0].clone());

    for curr in &moves[1..] {
        let prev = out.last().expect("non-empty").clone();
        let pa = prev.a_deg.unwrap_or(0.0);
        let pb = prev.b_deg.unwrap_or(0.0);
        let pc = prev.c_deg.unwrap_or(0.0);
        let ca = curr.a_deg.unwrap_or(pa);
        let cb = curr.b_deg.unwrap_or(pb);
        let cc = curr.c_deg.unwrap_or(pc);

        let da = (ca - pa).abs();
        let db = (cb - pb).abs();
        let dc = (cc - pc).abs();

        // Check whether ANY point along the linear segment (pa,pb) -> (ca,cb) passes through
        // the near-pole box (|A| <= POLE_TILT_DEG && |B| <= POLE_TILT_DEG).
        let a_enters_pole =
            pa.min(ca) <= POLE_TILT_DEG && pa.max(ca) >= -POLE_TILT_DEG;
        let b_enters_pole =
            pb.min(cb) <= POLE_TILT_DEG && pb.max(cb) >= -POLE_TILT_DEG;
        let near_pole = a_enters_pole && b_enters_pole;

        let c_cap = if near_pole {
            MAX_POLE_C_STEP_DEG
        } else {
            MAX_ROTARY_STEP_DEG
        };

        let steps = (da / MAX_ROTARY_STEP_DEG)
            .max(db / MAX_ROTARY_STEP_DEG)
            .max(dc / c_cap)
            .ceil()
            .max(1.0) as usize;

        if steps <= 1 {
            out.push(curr.clone());
            continue;
        }

        let mut steps = steps.min(128);
        // Avoid landing an intermediate sample exactly on the A=0/B=0 singularity pole (w[2]=1.0)
        // when |C| > 10°, since ClearNC's `remap_rotary_to_limits` snaps C -> 0° at exact pole.
        if near_pole && (pc.abs() > 10.0 || cc.abs() > 10.0) {
            let hits_zero = (1..steps).any(|k| {
                let t = k as f64 / steps as f64;
                let a = pa + (ca - pa) * t;
                let b = pb + (cb - pb) * t;
                a.abs() < 0.25 && b.abs() < 0.25
            });
            if hits_zero && steps < 128 {
                steps += 1;
            }
        }
        for k in 1..=steps {
            let t = k as f64 / steps as f64;
            let x = prev.x + (curr.x - prev.x) * t;
            let y = prev.y + (curr.y - prev.y) * t;
            let z = prev.z + (curr.z - prev.z) * t;
            let mut a = pa + (ca - pa) * t;
            let mut b = pb + (cb - pb) * t;
            let c = pc + (cc - pc) * t;
            if a.abs() < 0.25 && b.abs() < 0.25 && c.abs() > 10.0 {
                if uses_b {
                    let [b_lo, b_hi] = machine.b_limits_deg;
                    b = if pb < 0.0 && -0.5 >= b_lo {
                        -0.5
                    } else if 0.5 <= b_hi {
                        0.5
                    } else {
                        (-0.5_f64).clamp(b_lo, b_hi)
                    };
                } else {
                    let [a_lo, a_hi] = machine.a_limits_deg;
                    a = if pa <= 0.0 && -0.5 >= a_lo {
                        -0.5
                    } else if 0.5 <= a_hi {
                        0.5
                    } else {
                        (-0.5_f64).clamp(a_lo, a_hi)
                    };
                }
            }
            let (_, _, w) = work_plane_basis(a, b, c);
            out.push(Mill5SampledMove {
                kind: curr.kind,
                x: r4(x),
                y: r4(y),
                z: r4(z),
                a_deg: (!uses_b).then_some(r4(a)),
                b_deg: uses_b.then_some(r4(b)),
                c_deg: Some(r4(c)),
                tool_axis: Some([r4(w[0]), r4(w[1]), r4(w[2])]),
                feed_mm_min: curr.feed_mm_min,
            });
        }
    }

    out
}

/// Compute the rotated machine-space span `[mx, my, mz]` of stock + riser when tilted by `(A, B, C)`,
/// matching ClearNC `CNC-5X06` (`validate_mill5_tilted_travel_envelope`).
pub fn tilted_bbox_machine_span(
    min_x: f64,
    max_x: f64,
    min_y: f64,
    max_y: f64,
    min_z: f64,
    max_z: f64,
    tilt_a_deg: f64,
    tilt_b_deg: f64,
    rotate_c_deg: f64,
) -> [f64; 3] {
    let (u, v, w) = work_plane_basis(tilt_a_deg, tilt_b_deg, rotate_c_deg);
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for &x in &[min_x, max_x] {
        for &y in &[min_y, max_y] {
            for &z in &[min_z, max_z] {
                let p = [x, y, z];
                let q = [dot3(p, u), dot3(p, v), dot3(p, w)];
                for k in 0..3 {
                    lo[k] = lo[k].min(q[k]);
                    hi[k] = hi[k].max(q[k]);
                }
            }
        }
    }
    [
        (hi[0] - lo[0]).max(0.0),
        (hi[1] - lo[1]).max(0.0),
        (hi[2] - lo[2]).max(0.0),
    ]
}
