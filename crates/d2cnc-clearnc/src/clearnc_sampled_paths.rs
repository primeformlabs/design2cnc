//! 2-degree ramp entry for non-center-cutting cutters on sampled (verbatim) milling paths,
//! plus native-cycle cutter-fit geometry check (`cutter_fits`).
//!
//! ClearNC follows a sampled path (`raw_toolpath`, `sampled_surface`) verbatim, so a straight
//! plunge of an indexable / non-center-cutting cutter stays a straight plunge (`CNC-M01`,
//! `CNC-SIM04`). `ramp_plunges` replaces any straight plunge into uncut material with a 2-degree
//! ramp along the planned centerline.

use d2cnc_mfg_model::ClearncVertex2D;

use crate::clearnc_adapter::ClearncMillToolSpec;
use crate::clearnc_milling::{ClearncMillingOp, ClearncSampledMove};

/// Ramp angle of a cutter without centre cutting edges. Indexable shoulder mills allow about 2 degrees or more.
pub const RAMP_ANGLE_DEG: f64 = 2.0;
/// The ramp starts this far above the material.
const RAMP_AIR_MM: f64 = 0.5;
/// A descent of no more than this needs no ramp (ClearNC `CNC-SIM04` uses the same limit).
const PLUNGE_MIN_MM: f64 = 0.15;
/// A path point is on an earlier cut when its distance to that cut is no more than this.
const SAME_PATH_MM: f64 = 0.1;

type P3 = [f64; 3];

/// One feed move with its start point. `arc`: centre and the signed sweep (counter-clockwise is positive).
#[derive(Clone, Debug)]
struct Seg {
    from: P3,
    to: P3,
    arc: Option<([f64; 2], f64)>,
}

impl Seg {
    fn new(from: P3, mv: &ClearncSampledMove) -> Option<Self> {
        let to = [mv.x, mv.y, mv.z];
        let arc = match mv.kind.as_str() {
            "arc_cw" | "arc_ccw" => {
                let c = [from[0] + mv.i?, from[1] + mv.j?];
                let a0 = (from[1] - c[1]).atan2(from[0] - c[0]);
                let a1 = (to[1] - c[1]).atan2(to[0] - c[0]);
                let turn = std::f64::consts::TAU;
                let ccw = mv.kind == "arc_ccw";
                let mut sweep = if ccw {
                    (a1 - a0).rem_euclid(turn)
                } else {
                    (a0 - a1).rem_euclid(turn)
                };
                if (from[0] - to[0]).hypot(from[1] - to[1]) < 1e-3 {
                    sweep = turn; // a full circle
                }
                Some((c, if ccw { sweep } else { -sweep }))
            }
            _ => None,
        };
        Some(Self { from, to, arc })
    }

    fn at(&self, t: f64) -> P3 {
        if t <= 0.0 {
            return self.from;
        }
        if t >= 1.0 {
            return self.to;
        }
        let z = self.from[2] + (self.to[2] - self.from[2]) * t;
        match self.arc {
            Some((c, sweep)) => {
                let (dx, dy) = (self.from[0] - c[0], self.from[1] - c[1]);
                let (s, k) = (sweep * t).sin_cos();
                [c[0] + dx * k - dy * s, c[1] + dx * s + dy * k, z]
            }
            None => [
                self.from[0] + (self.to[0] - self.from[0]) * t,
                self.from[1] + (self.to[1] - self.from[1]) * t,
                z,
            ],
        }
    }

    /// Straight chords of this move: the end point of each.
    fn chords(&self) -> Vec<P3> {
        let n = match self.arc {
            Some((_, sweep)) => ((sweep.abs().to_degrees() / 5.0).ceil() as usize).max(1),
            None => 1,
        };
        (1..=n).map(|k| self.at(k as f64 / n as f64)).collect()
    }
}

fn round4(v: f64) -> f64 {
    (v * 1e4).round() / 1e4
}

fn feed_move(
    kind: &str,
    p: P3,
    feed: Option<f64>,
    i: Option<f64>,
    j: Option<f64>,
) -> ClearncSampledMove {
    ClearncSampledMove {
        kind: kind.to_string(),
        x: round4(p[0]),
        y: round4(p[1]),
        z: round4(p[2]),
        feed_mm_min: feed,
        i,
        j,
        dwell_s: None,
    }
}

fn point_segment_distance(p: [f64; 2], a: P3, b: P3) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 1e-12 {
        (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (p[0] - a[0] - dx * t).hypot(p[1] - a[1] - dy * t)
}

// ---------------------------------------------------------------------------------------------------------------------
// Ramps
// ---------------------------------------------------------------------------------------------------------------------

/// Replaces each straight plunge into material by a ramp to and fro along the path that follows it.
///
/// The ramp stays on a planned centre line, so it cuts nothing that the path does not cut. It ends at the point of the
/// plunge, and the planned path then removes the slope. When the path that follows is shorter than the cutter radius,
/// the ramp runs along another part of the path that goes through the same point at this depth or deeper, such as the
/// wall pass round short rows. A plunge stays as it is beside the stock, when the path below it was cut before, or when no
/// ramp fits: the ClearNC check then reports it.
/// `stock_xy`: the size of the raw stock, with its centre at X0 Y0. `stock_top`: its top in the setup.
pub fn ramp_plunges(
    moves: &[ClearncSampledMove],
    tool_dia: f64,
    stock_xy: [f64; 2],
    stock_top: f64,
) -> Vec<ClearncSampledMove> {
    let mut out: Vec<ClearncSampledMove> = Vec::with_capacity(moves.len());
    let mut cut: Vec<(P3, P3)> = Vec::new();
    let lines = feed_lines(moves);
    let mut pos: Option<P3> = None;
    for (index, mv) in moves.iter().enumerate() {
        if mv.kind == "dwell" {
            out.push(mv.clone());
            continue;
        }
        let to = [mv.x, mv.y, mv.z];
        if let Some(from) = pos.filter(|_| mv.kind != "rapid") {
            let vertical = mv.kind == "linear" && (to[0] - from[0]).hypot(to[1] - from[1]) < 0.05;
            let (dx, dy) = (
                (to[0].abs() - stock_xy[0] / 2.0).max(0.0),
                (to[1].abs() - stock_xy[1] / 2.0).max(0.0),
            );
            let over_stock = dx.hypot(dy) < tool_dia / 2.0;
            if vertical && over_stock && from[2] - to[2] > PLUNGE_MIN_MM {
                out.extend(ramp(
                    from,
                    to,
                    mv.feed_mm_min,
                    &moves[index + 1..],
                    &lines,
                    &cut,
                    tool_dia,
                    stock_top,
                ));
            }
            if let Some(seg) = Seg::new(from, mv) {
                let mut a = from;
                for b in seg.chords() {
                    cut.push((a, b));
                    a = b;
                }
            }
        }
        // After a ramp this is a move to the point where the tool is now: leave it out.
        let there = out.last().is_some_and(|m| {
            m.kind == "linear"
                && mv.kind == "linear"
                && pos.is_some_and(|p| p != to)
                && (m.x - to[0]).hypot(m.y - to[1]) < 1e-4
                && (m.z - to[2]).abs() < 1e-4
        });
        if !there {
            out.push(mv.clone());
        }
        pos = Some(to);
    }
    out
}

/// Apply 2-degree ramp entry to all `SampledSurface` operations driven by non-center-cutting tools.
pub fn ramp_non_center_cutting_sampled_ops(
    ops: &mut [ClearncMillingOp],
    tools: &[ClearncMillToolSpec],
    stock_xy: [f64; 2],
    stock_top: f64,
) {
    for op in ops.iter_mut() {
        let ClearncMillingOp::SampledSurface { tool, moves, .. } = op else {
            continue;
        };
        let Some(tspec) = tools.iter().find(|t| t.key == *tool) else {
            continue;
        };
        if !tspec.center_cutting {
            *moves = ramp_plunges(moves, tspec.dia_mm, stock_xy, stock_top);
        }
    }
}

/// The feed moves between two rapid moves as lines of points.
fn feed_lines(moves: &[ClearncSampledMove]) -> Vec<Vec<P3>> {
    let mut out: Vec<Vec<P3>> = vec![Vec::new()];
    for mv in moves.iter().filter(|m| m.kind != "dwell") {
        let to = [mv.x, mv.y, mv.z];
        match out
            .last()
            .and_then(|line| line.last())
            .copied()
            .filter(|_| mv.kind != "rapid")
        {
            Some(from) => {
                let chords = Seg::new(from, mv).map_or_else(|| vec![to], |seg| seg.chords());
                out.last_mut()
                    .into_iter()
                    .for_each(|line| line.extend(&chords));
            }
            None => out.push(vec![to]),
        }
    }
    out.retain(|line| line.len() > 1);
    out
}

/// The longest way from `at` along a planned line, no higher than `at`: `wanted` long or less.
fn line_through(at: P3, lines: &[Vec<P3>], wanted: f64) -> (f64, Vec<P3>) {
    let low = |p: &P3| p[2] <= at[2] + 1e-3;
    let mut best = (0.0, vec![at]);
    for line in lines {
        for k in 1..line.len() {
            let (a, b) = (line[k - 1], line[k]);
            if !low(&a) || !low(&b) || point_segment_distance([at[0], at[1]], a, b) > SAME_PATH_MM {
                continue;
            }
            let ahead = line[k..]
                .iter()
                .take_while(|p| low(p))
                .copied()
                .collect::<Vec<_>>();
            let back = line[..k]
                .iter()
                .rev()
                .take_while(|p| low(p))
                .copied()
                .collect::<Vec<_>>();
            for way in [ahead, back] {
                let mut found = vec![at];
                let mut length = 0.0;
                for p in way {
                    let last = found[found.len() - 1];
                    let step = (p[0] - last[0]).hypot(p[1] - last[1]);
                    if step > 1e-6 {
                        length += step;
                        found.push([p[0], p[1], at[2]]);
                    }
                    if length >= wanted {
                        break;
                    }
                }
                if length > best.0 {
                    best = (length, found);
                }
            }
            if best.0 >= wanted {
                return best;
            }
        }
    }
    best
}

#[allow(clippy::too_many_arguments)]
fn ramp(
    from: P3,
    to: P3,
    feed: Option<f64>,
    next: &[ClearncSampledMove],
    lines: &[Vec<P3>],
    cut: &[(P3, P3)],
    tool_dia: f64,
    stock_top: f64,
) -> Vec<ClearncSampledMove> {
    let slope = RAMP_ANGLE_DEG.to_radians().tan();
    let bottom = to[2];
    // The path at the depth of the plunge, as far as the longest ramp needs it.
    let wanted = (from[2].min(stock_top + RAMP_AIR_MM) - bottom).max(0.0) / slope / 2.0;
    let mut line: Vec<P3> = vec![to];
    let mut length = 0.0;
    let mut at = to;
    for mv in next {
        if length >= wanted
            || !matches!(mv.kind.as_str(), "linear" | "arc_cw" | "arc_ccw")
            || (mv.z - bottom).abs() > 1e-3
        {
            break;
        }
        let Some(seg) = Seg::new(at, mv) else { break };
        for p in seg.chords() {
            let step = (p[0] - at[0]).hypot(p[1] - at[1]);
            if step > 1e-6 {
                length += step;
                line.push(p);
            }
            at = p;
        }
    }
    if length < tool_dia * 0.5 {
        (length, line) = line_through(to, lines, wanted.max(tool_dia * 0.5));
    }
    if length < tool_dia * 0.5 {
        return Vec::new();
    }
    // The material left above the bottom, by the cuts made before on this same path.
    let mut top = f64::NEG_INFINITY;
    for w in line.windows(2) {
        let n = (((w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]) / 2.0).ceil() as usize).max(1);
        for k in 0..=n {
            let t = k as f64 / n as f64;
            let p = [
                w[0][0] + (w[1][0] - w[0][0]) * t,
                w[0][1] + (w[1][1] - w[0][1]) * t,
            ];
            let here = cut
                .iter()
                .filter(|(a, b)| point_segment_distance(p, *a, *b) <= SAME_PATH_MM)
                .map(|(a, b)| a[2].max(b[2]))
                .fold(stock_top, f64::min);
            top = top.max(here);
        }
    }
    if top <= bottom + PLUNGE_MIN_MM {
        return Vec::new();
    }
    let start = from[2].min(top + RAMP_AIR_MM);
    let total = (start - bottom) / slope;
    let legs = 2 * ((total / 2.0 / length).ceil() as usize).max(1);
    let leg = total / legs as f64;

    let mut out = Vec::new();
    if from[2] - start > 1e-3 {
        out.push(feed_move("linear", [to[0], to[1], start], feed, None, None));
    }
    // The corners of one leg with their distance from its start.
    let mut stops: Vec<(f64, P3)> = vec![(0.0, line[0])];
    let mut done = 0.0;
    for w in line.windows(2) {
        let step = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
        if done + step >= leg - 1e-9 {
            let t = ((leg - done) / step).clamp(0.0, 1.0);
            stops.push((
                leg,
                [
                    w[0][0] + (w[1][0] - w[0][0]) * t,
                    w[0][1] + (w[1][1] - w[0][1]) * t,
                    bottom,
                ],
            ));
            break;
        }
        done += step;
        stops.push((done, w[1]));
    }
    for k in 0..legs {
        let z0 = start - slope * leg * k as f64;
        let mut put = |p: P3, way: f64| {
            out.push(feed_move(
                "linear",
                [p[0], p[1], (z0 - slope * way).max(bottom)],
                feed,
                None,
                None,
            ));
        };
        if k % 2 == 0 {
            stops.iter().skip(1).for_each(|&(d, p)| put(p, d));
        } else {
            stops.iter().rev().skip(1).for_each(|&(d, p)| put(p, leg - d));
        }
    }
    // Exactly the point of the plunge.
    if let Some(last) = out.last_mut() {
        (last.x, last.y, last.z) = (to[0], to[1], bottom);
    }
    out
}

// ---------------------------------------------------------------------------------------------------------------------
// Native cycles
// ---------------------------------------------------------------------------------------------------------------------

/// The straight pieces of a closed contour, an arc as 16 chords.
fn contour_edges(contour: &[ClearncVertex2D]) -> Vec<[[f64; 2]; 2]> {
    if contour.len() < 2 {
        return Vec::new();
    }
    let mut points = Vec::new();
    for (k, a) in contour.iter().enumerate() {
        let b = &contour[(k + 1) % contour.len()];
        points.push([a.x, a.y]);
        if let Some(bulge) = a.bulge.filter(|v| v.abs() > 1e-6) {
            // The centre of the arc lies on the middle line of its chord.
            let h = (1.0 - bulge * bulge) / (4.0 * bulge);
            let (cx, cy) = (
                (a.x + b.x) / 2.0 - h * (b.y - a.y),
                (a.y + b.y) / 2.0 + h * (b.x - a.x),
            );
            for n in 1..16 {
                let (sin, cos) = (4.0 * bulge.atan() * n as f64 / 16.0).sin_cos();
                let (dx, dy) = (a.x - cx, a.y - cy);
                points.push([cx + dx * cos - dy * sin, cy + dx * sin + dy * cos]);
            }
        }
    }
    (0..points.len())
        .map(|k| [points[k], points[(k + 1) % points.len()]])
        .collect()
}

/// The cutter fits somewhere between the walls of `boundary` and its `islands`.
///
/// When it does not, the native `level_rough` and `pocket` cycles still run along the middle of the contour and cut into
/// the walls on both sides. The planned path must then run as it is (when no smaller fitting crib cutter exists).
/// The cutter may go over a side that `open_sides` names, and for `auto` over a side at the edge of the stock.
pub fn cutter_fits(
    boundary: &[ClearncVertex2D],
    islands: &[Vec<ClearncVertex2D>],
    tool_dia: f64,
    open_sides: Option<&str>,
    stock_xy: [f64; 2],
) -> bool {
    const AT_SIDE_MM: f64 = 0.5;
    let need = tool_dia / 2.0 - 0.005;
    let mut edges = contour_edges(boundary);
    if edges.is_empty() {
        return true;
    }
    let mut low = [f64::INFINITY; 2];
    let mut high = [f64::NEG_INFINITY; 2];
    for p in edges.iter().flatten() {
        for k in 0..2 {
            low[k] = low[k].min(p[k]);
            high[k] = high[k].max(p[k]);
        }
    }
    let sides = open_sides.unwrap_or("").to_ascii_lowercase();
    let open = |name: &str, side: f64, stock: f64| {
        sides == "all"
            || sides.contains(name)
            || (sides.contains("auto") && (side - stock).abs() <= AT_SIDE_MM)
    };
    // An open side is no wall: it moves out by more than the cutter.
    for (k, [minus, plus]) in [["-x", "+x"], ["-y", "+y"]].into_iter().enumerate() {
        let half = stock_xy[k] / 2.0;
        let (out_low, out_high) = (open(minus, low[k], -half), open(plus, high[k], half));
        let (at_low, at_high) = (low[k], high[k]);
        for p in edges.iter_mut().flatten() {
            if out_low && p[k] <= at_low + AT_SIDE_MM {
                p[k] -= 2.0 * tool_dia;
            } else if out_high && p[k] >= at_high - AT_SIDE_MM {
                p[k] += 2.0 * tool_dia;
            }
        }
        low[k] -= if out_low { 2.0 * tool_dia } else { 0.0 };
        high[k] += if out_high { 2.0 * tool_dia } else { 0.0 };
    }
    edges.extend(islands.iter().flat_map(|island| contour_edges(island)));
    // The distance to the nearest wall, below 0 outside the area.
    let room = |x: f64, y: f64| {
        let mut inside = false;
        let mut near = f64::INFINITY;
        for [a, b] in &edges {
            if (a[1] > y) != (b[1] > y)
                && x < (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]) + a[0]
            {
                inside = !inside;
            }
            near = near.min(point_segment_distance(
                [x, y],
                [a[0], a[1], 0.0],
                [b[0], b[1], 0.0],
            ));
        }
        if inside {
            near
        } else {
            -near
        }
    };
    // Squares that can hold the centre of the cutter, each cut into four until one is found or none is left.
    let half = (high[0] - low[0]).max(high[1] - low[1]) / 2.0;
    let mut squares = vec![((low[0] + high[0]) / 2.0, (low[1] + high[1]) / 2.0, half)];
    while let Some((x, y, half)) = squares.pop() {
        let here = room(x, y);
        if here >= need {
            return true;
        }
        if here + half * std::f64::consts::SQRT_2 < need || half < 0.002 {
            continue;
        }
        let h = half / 2.0;
        squares.extend([
            (x - h, y - h, h),
            (x + h, y - h, h),
            (x - h, y + h, h),
            (x + h, y + h, h),
        ]);
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rapid(p: P3) -> ClearncSampledMove {
        feed_move("rapid", p, None, None, None)
    }

    fn line(x: f64, y: f64, z: f64) -> ClearncSampledMove {
        feed_move("linear", [x, y, z], Some(400.0), None, None)
    }

    /// The steepest feed descent in degrees.
    fn steepest(moves: &[ClearncSampledMove]) -> f64 {
        moves
            .windows(2)
            .filter(|w| w[1].kind != "rapid" && w[0].z - w[1].z > 1e-6)
            .map(|w| {
                (w[0].z - w[1].z)
                    .atan2((w[1].x - w[0].x).hypot(w[1].y - w[0].y))
                    .to_degrees()
            })
            .fold(0.0, f64::max)
    }

    #[test]
    fn a_plunge_becomes_a_ramp_on_the_planned_line() {
        let moves = vec![
            rapid([0.0, 0.0, 5.0]),
            line(0.0, 0.0, -3.0),
            line(60.0, 0.0, -3.0),
        ];
        let out = ramp_plunges(&moves, 32.0, [200.0, 100.0], 0.0);
        // Above the material the tool may go straight down.
        let cut = out.iter().position(|m| m.z < RAMP_AIR_MM + 1e-6).unwrap();
        assert!(steepest(&out[cut..]) <= RAMP_ANGLE_DEG + 0.01, "{out:?}");
        assert!(
            out.iter()
                .all(|m| m.y == 0.0 && (0.0..=60.0).contains(&m.x) && m.z >= -3.0),
            "{out:?}"
        );
        assert!(
            out.iter().any(|m| (m.x, m.y, m.z) == (0.0, 0.0, -3.0)),
            "ends at the plunge point: {out:?}"
        );
        assert_eq!(out.last(), moves.last());
    }

    #[test]
    fn a_short_row_ramps_along_the_wall_pass_through_its_start() {
        let moves = vec![
            rapid([0.0, 0.0, 5.0]),
            line(0.0, 0.0, -2.0),
            line(0.0, 3.0, -2.0),
            rapid([0.0, 3.0, 5.0]),
            rapid([-40.0, 0.0, 5.0]),
            line(-40.0, 0.0, -2.0),
            line(40.0, 0.0, -2.0),
        ];
        let out = ramp_plunges(&moves, 32.0, [200.0, 100.0], 0.0);
        let cut = out.iter().position(|m| m.z < RAMP_AIR_MM + 1e-6).unwrap();
        let first_row = out
            .iter()
            .position(|m| (m.y, m.z) == (3.0, -2.0))
            .unwrap();
        assert!(
            steepest(&out[cut..=first_row]) <= RAMP_ANGLE_DEG + 0.01,
            "{out:?}"
        );
    }

    #[test]
    fn a_descent_into_an_earlier_cut_and_a_path_with_no_room_stay_as_planned() {
        let again = vec![
            rapid([0.0, 0.0, 5.0]),
            line(0.0, 0.0, -0.1),
            line(60.0, 0.0, -0.1),
            rapid([60.0, 0.0, 5.0]),
            rapid([0.0, 0.0, 5.0]),
            line(0.0, 0.0, -0.1),
            line(60.0, 0.0, -0.1),
        ];
        assert_eq!(ramp_plunges(&again, 32.0, [200.0, 100.0], 0.0), again);
        // Beside the stock there is nothing to cut.
        let beside = vec![
            rapid([-117.0, 0.0, 5.0]),
            line(-117.0, 0.0, -3.0),
            line(117.0, 0.0, -3.0),
        ];
        assert_eq!(ramp_plunges(&beside, 32.0, [200.0, 100.0], 0.0), beside);
        // No line is long enough: the plunge stays, and the ClearNC check refuses it.
        let short = vec![
            rapid([0.0, 0.0, 5.0]),
            line(0.0, 0.0, -3.0),
            line(4.0, 0.0, -3.0),
        ];
        assert_eq!(ramp_plunges(&short, 32.0, [200.0, 100.0], 0.0), short);
    }

    #[test]
    fn a_ramp_follows_an_arc() {
        let mut arc = feed_move(
            "arc_ccw",
            [-30.0, 0.0, -2.0],
            Some(400.0),
            Some(-30.0),
            Some(0.0),
        );
        arc.y = 0.0;
        let out = ramp_plunges(
            &[rapid([30.0, 0.0, 5.0]), line(30.0, 0.0, -2.0), arc],
            32.0,
            [200.0, 100.0],
            0.0,
        );
        for m in out.iter().filter(|m| m.kind == "linear") {
            assert!((m.x.hypot(m.y) - 30.0).abs() < 0.05, "off the arc: {m:?}");
        }
        assert_eq!(out.last().unwrap().kind, "arc_ccw");
    }

    #[test]
    fn a_native_cycle_needs_a_cutter_that_fits_between_the_walls() {
        let rect = |x: f64, y: f64| {
            [[-x, -y], [x, -y], [x, y], [-x, y]]
                .map(|p| ClearncVertex2D {
                    x: p[0] / 2.0,
                    y: p[1] / 2.0,
                    bulge: None,
                })
                .to_vec()
        };
        let fits = |x: f64, y: f64, sides: Option<&str>| {
            cutter_fits(&rect(x, y), &[], 32.0, sides, [377.0, 316.0])
        };
        // Part 00006 of MachinePlan-10K: a slot of 31 mm over the whole part, and a cutter of 32 mm.
        assert!(!fits(31.0, 312.0, None));
        assert!(!fits(31.0, 312.0, Some("-y,+y")));
        assert!(fits(31.0, 312.0, Some("+x")));
        assert!(fits(32.0, 312.0, None) && fits(40.0, 33.0, None));
        // `auto` opens only a side at the edge of the stock.
        assert!(!fits(31.0, 316.0, Some("auto")));
        assert!(!fits(377.0, 20.0, Some("auto")) && fits(60.0, 316.0, Some("auto")));
        // A round pocket, and an island that leaves 30 mm on each side.
        let round = |d: f64| {
            [-d / 2.0, d / 2.0]
                .map(|x| ClearncVertex2D {
                    x,
                    y: 0.0,
                    bulge: Some(1.0),
                })
                .to_vec()
        };
        assert!(cutter_fits(&round(33.0), &[], 32.0, None, [377.0, 316.0]));
        assert!(!cutter_fits(&round(31.0), &[], 32.0, None, [377.0, 316.0]));
        assert!(!cutter_fits(
            &rect(100.0, 100.0),
            &[rect(40.0, 40.0)],
            45.0,
            None,
            [377.0, 316.0]
        ));
        assert!(cutter_fits(
            &rect(100.0, 100.0),
            &[rect(40.0, 40.0)],
            25.0,
            None,
            [377.0, 316.0]
        ));
    }
}
