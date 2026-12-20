//! Makes sampled (verbatim) milling paths machinable on the real fixture with the real cutter.
//!
//! ClearNC runs a native face mill, profile, pocket or drill cycle across two clampings by itself. It never splits a
//! sampled path (`raw_toolpath`, `sampled_surface`): one clamping must be clear for the whole path. It also follows a
//! sampled path exactly, so a straight plunge of an indexable cutter stays a straight plunge. This module
//! - cuts a path that no single clamping can run into one piece for each clamping (`split_between_clampings`), and
//! - replaces a straight plunge of a cutter that cannot cut at its centre by a ramp (`ramp_plunges`).

use std::collections::HashMap;

use clearnc::diagnostics::SourceSpan;
use clearnc::expander::{EvalVal, ExpandedOp, Transform2D};
use clearnc::units::Quantity;
use clearnc::workholding_stages::{
    compute_face_mill_pass_layout_in_bounds, plan_face_mill_stages_in_bounds, point_clear_of_stage,
    segment_clear_of_stage, FaceMillStagePlan, StageClamp, StageConfig, WorkholdingStage, DEFAULT_BLEND_OVERLAP_MM,
    DEFAULT_CLAMP_CLEARANCE_MM,
};

use d2cnc_mfg_model::ClearncVertex2D;

use crate::clearnc_adapter::{ClearncClampSpec, ClearncMillToolSpec};
use crate::clearnc_milling::{ClearncMillingOp, ClearncSampledMove};

/// Ramp angle of a cutter without centre cutting edges. Indexable shoulder mills allow about 2 degrees or more.
pub const RAMP_ANGLE_DEG: f64 = 2.0;
/// The ramp starts this far above the material.
const RAMP_AIR_MM: f64 = 0.5;
/// A descent of no more than this needs no ramp (ClearNC `CNC-SIM04` uses the same limit).
const PLUNGE_MIN_MM: f64 = 0.15;
/// A path point is on an earlier cut when its distance to that cut is no more than this.
const SAME_PATH_MM: f64 = 0.1;
/// Distance between the points at which a path is compared with the clamps.
const SAMPLE_MM: f64 = 1.0;
/// Coordinates are rounded in the ClearNC text: keep this much more than the ClearNC clearance.
const ROUNDING_MM: f64 = 0.05;

/// A line shorter than this is lost in the 3 decimals of the G-code, and the replay of the G-code then loses its place.
const SHORTEST_LINE_MM: f64 = 0.002;

type P3 = [f64; 3];

/// One feed move with its start point. `arc`: centre and the signed sweep (counter-clockwise is positive).
#[derive(Clone, Debug)]
struct Seg {
    from: P3,
    to: P3,
    feed: Option<f64>,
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
                let mut sweep = if ccw { (a1 - a0).rem_euclid(turn) } else { (a0 - a1).rem_euclid(turn) };
                if (from[0] - to[0]).hypot(from[1] - to[1]) < 1e-3 {
                    sweep = turn; // a full circle
                }
                Some((c, if ccw { sweep } else { -sweep }))
            }
            _ => None,
        };
        Some(Self { from, to, feed: mv.feed_mm_min, arc })
    }

    fn xy_length(&self) -> f64 {
        match self.arc {
            Some((c, sweep)) => (self.from[0] - c[0]).hypot(self.from[1] - c[1]) * sweep.abs(),
            None => (self.to[0] - self.from[0]).hypot(self.to[1] - self.from[1]),
        }
    }

    fn length(&self) -> f64 {
        self.xy_length().hypot(self.to[2] - self.from[2])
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

    fn part(&self, t0: f64, t1: f64) -> Self {
        Self { from: self.at(t0), to: self.at(t1), feed: self.feed, arc: self.arc.map(|(c, s)| (c, s * (t1 - t0))) }
    }

    /// Straight chords of this move: the end point of each.
    fn chords(&self) -> Vec<P3> {
        let n = match self.arc {
            Some((_, sweep)) => ((sweep.abs().to_degrees() / 5.0).ceil() as usize).max(1),
            None => 1,
        };
        (1..=n).map(|k| self.at(k as f64 / n as f64)).collect()
    }

    fn to_move(&self) -> ClearncSampledMove {
        let (kind, i, j) = match self.arc {
            Some((c, sweep)) => (
                if sweep > 0.0 { "arc_ccw" } else { "arc_cw" },
                Some(round4(c[0] - self.from[0])),
                Some(round4(c[1] - self.from[1])),
            ),
            None => ("linear", None, None),
        };
        feed_move(kind, self.to, self.feed, i, j)
    }
}

fn round4(v: f64) -> f64 {
    (v * 1e4).round() / 1e4
}

fn feed_move(kind: &str, p: P3, feed: Option<f64>, i: Option<f64>, j: Option<f64>) -> ClearncSampledMove {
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

fn rapid(p: P3) -> ClearncSampledMove {
    feed_move("rapid", p, None, None, None)
}

fn point_segment_distance(p: [f64; 2], a: P3, b: P3) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 1e-12 { (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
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
pub fn ramp_plunges(moves: &[ClearncSampledMove], tool_dia: f64, stock_xy: [f64; 2], stock_top: f64) -> Vec<ClearncSampledMove> {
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
            let (dx, dy) = ((to[0].abs() - stock_xy[0] / 2.0).max(0.0), (to[1].abs() - stock_xy[1] / 2.0).max(0.0));
            let over_stock = dx.hypot(dy) < tool_dia / 2.0;
            if vertical && over_stock && from[2] - to[2] > PLUNGE_MIN_MM {
                out.extend(ramp(from, to, mv.feed_mm_min, &moves[index + 1..], &lines, &cut, tool_dia, stock_top));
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
            m.kind == "linear" && mv.kind == "linear" && pos.is_some_and(|p| p != to)
                && (m.x - to[0]).hypot(m.y - to[1]) < 1e-4 && (m.z - to[2]).abs() < 1e-4
        });
        if !there {
            out.push(mv.clone());
        }
        pos = Some(to);
    }
    out
}

/// The feed moves between two rapid moves as lines of points.
fn feed_lines(moves: &[ClearncSampledMove]) -> Vec<Vec<P3>> {
    let mut out: Vec<Vec<P3>> = vec![Vec::new()];
    for mv in moves.iter().filter(|m| m.kind != "dwell") {
        let to = [mv.x, mv.y, mv.z];
        match out.last().and_then(|line| line.last()).copied().filter(|_| mv.kind != "rapid") {
            Some(from) => {
                let chords = Seg::new(from, mv).map_or_else(|| vec![to], |seg| seg.chords());
                out.last_mut().into_iter().for_each(|line| line.extend(&chords));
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
            let ahead = line[k..].iter().take_while(|p| low(p)).copied().collect::<Vec<_>>();
            let back = line[..k].iter().rev().take_while(|p| low(p)).copied().collect::<Vec<_>>();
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
        if length >= wanted || !matches!(mv.kind.as_str(), "linear" | "arc_cw" | "arc_ccw") || (mv.z - bottom).abs() > 1e-3 {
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
            let p = [w[0][0] + (w[1][0] - w[0][0]) * t, w[0][1] + (w[1][1] - w[0][1]) * t];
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
            stops.push((leg, [w[0][0] + (w[1][0] - w[0][0]) * t, w[0][1] + (w[1][1] - w[0][1]) * t, bottom]));
            break;
        }
        done += step;
        stops.push((done, w[1]));
    }
    for k in 0..legs {
        let z0 = start - slope * leg * k as f64;
        let mut put = |p: P3, way: f64| {
            out.push(feed_move("linear", [p[0], p[1], (z0 - slope * way).max(bottom)], feed, None, None));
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

/// Leaves out the lines that are too short for the G-code. An arc that comes next keeps its centre.
fn without_tiny_lines(moves: Vec<ClearncSampledMove>) -> Vec<ClearncSampledMove> {
    let mut out: Vec<ClearncSampledMove> = Vec::with_capacity(moves.len());
    // From the place where the tool is to the end of the line that was left out.
    let mut left_out = [0.0, 0.0];
    for mut mv in moves {
        let last = out.iter().rev().find(|m| m.kind != "dwell").map(|m| [m.x, m.y, m.z]);
        if let Some(at) = last.filter(|_| mv.kind == "linear") {
            if (mv.x - at[0]).hypot(mv.y - at[1]).hypot(mv.z - at[2]) < SHORTEST_LINE_MM {
                left_out = [mv.x - at[0], mv.y - at[1]];
                continue;
            }
        }
        if mv.kind.starts_with("arc") {
            mv.i = mv.i.map(|i| round4(i + left_out[0]));
            mv.j = mv.j.map(|j| round4(j + left_out[1]));
        }
        if mv.kind != "dwell" {
            left_out = [0.0, 0.0];
        }
        out.push(mv);
    }
    out
}

// ---------------------------------------------------------------------------------------------------------------------
// Native cycles
// ---------------------------------------------------------------------------------------------------------------------

/// The straight pieces of a closed contour, an arc as 16 chords.
fn contour_edges(contour: &[ClearncVertex2D]) -> Vec<[[f64; 2]; 2]> {
    let mut points = Vec::new();
    for (k, a) in contour.iter().enumerate() {
        let b = &contour[(k + 1) % contour.len()];
        points.push([a.x, a.y]);
        if let Some(bulge) = a.bulge.filter(|v| v.abs() > 1e-6) {
            // The centre of the arc lies on the middle line of its chord.
            let h = (1.0 - bulge * bulge) / (4.0 * bulge);
            let (cx, cy) = ((a.x + b.x) / 2.0 - h * (b.y - a.y), (a.y + b.y) / 2.0 + h * (b.x - a.x));
            for n in 1..16 {
                let (sin, cos) = (4.0 * bulge.atan() * n as f64 / 16.0).sin_cos();
                let (dx, dy) = (a.x - cx, a.y - cy);
                points.push([cx + dx * cos - dy * sin, cy + dx * sin + dy * cos]);
            }
        }
    }
    (0..points.len()).map(|k| [points[k], points[(k + 1) % points.len()]]).collect()
}

/// The cutter fits somewhere between the walls of `boundary` and its `islands`.
///
/// When it does not, the native `level_rough` and `pocket` cycles still run along the middle of the contour and cut into
/// the walls on both sides. The planned path must then run as it is. The cutter may go over a side that `open_sides`
/// names, and for `auto` over a side at the edge of the stock.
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
        sides.contains(name) || (sides.contains("auto") && (side - stock).abs() <= AT_SIDE_MM)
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
            if (a[1] > y) != (b[1] > y) && x < (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]) + a[0] {
                inside = !inside;
            }
            near = near.min(point_segment_distance([x, y], [a[0], a[1], 0.0], [b[0], b[1], 0.0]));
        }
        if inside { near } else { -near }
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
        squares.extend([(x - h, y - h, h), (x + h, y - h, h), (x - h, y + h, h), (x + h, y + h, h)]);
    }
    false
}

// ---------------------------------------------------------------------------------------------------------------------
// Clampings
// ---------------------------------------------------------------------------------------------------------------------

/// The two clampings of a setup, as ClearNC sees them.
pub struct Clampings {
    stages: [WorkholdingStage; 2],
    /// Where ClearNC runs each face mill that comes before: in the first clamping or only in the second one.
    faced: Vec<FaceMillStagePlan>,
}

fn tool_fields(tool: &ClearncMillToolSpec) -> HashMap<String, EvalVal> {
    let mut fields = HashMap::new();
    let mut put = |name: &str, value: Option<f64>| {
        if let Some(v) = value.filter(|v| *v > 0.0) {
            fields.insert(name.to_string(), EvalVal::Qty(Quantity::mm(v)));
        }
    };
    put("dia", Some(tool.dia_mm));
    put("flute_len", Some(tool.flute_len_mm));
    put("reach", Some(tool.reach_mm));
    put("shank_dia", tool.shank_dia_mm);
    put("holder_dia", tool.holder_dia_mm);
    fields
}

impl Clampings {
    /// None when the setup does not have two clampings. `before`: the operations that run before the path.
    pub fn new(
        clamps: &[ClearncClampSpec],
        before: &[ClearncMillingOp],
        tools: &[ClearncMillToolSpec],
        stock_xy: [f64; 2],
    ) -> Option<Self> {
        let stage = |index: usize| WorkholdingStage {
            index,
            name: format!("Stage {}", index + 1),
            clamps: clamps
                .iter()
                .filter(|c| (c.clamping_stage >= 2) == (index == 1))
                .map(|c| StageClamp {
                    name: c.name.clone(),
                    x_min: c.x_min_mm,
                    x_max: c.x_max_mm,
                    y_min: c.y_min_mm,
                    y_max: c.y_max_mm,
                    z_top: c.z_top_mm,
                    stud_z_top: c.stud_z_top_mm.filter(|&v| v.is_finite() && v > c.z_top_mm + 0.1),
                    stud_offset: c.stud_offset_mm,
                    stud_dia: c.stud_dia_mm,
                    polygon: None,
                    raw_eval: EvalVal::Bool(false),
                })
                .collect(),
        };
        let stages = [stage(0), stage(1)];
        if stages.iter().any(|s| s.clamps.is_empty()) {
            return None;
        }
        let config = StageConfig {
            stages: stages.to_vec(),
            clamp_clearance_mm: DEFAULT_CLAMP_CLEARANCE_MM,
            blend_overlap_mm: DEFAULT_BLEND_OVERLAP_MM,
            allow_overlapping_stages: false,
        };
        let mut faced = Vec::new();
        for op in before {
            let ClearncMillingOp::FaceMill { tool, z_end, step_over_mm, boundary, .. } = op else { continue };
            let Some(tool) = tools.iter().find(|t| t.key == *tool) else { continue };
            let bounds = boundary.as_ref().map(|points| {
                points.iter().fold((f64::MAX, f64::MIN, f64::MAX, f64::MIN), |b, p| {
                    (b.0.min(p.x), b.1.max(p.x), b.2.min(p.y), b.3.max(p.y))
                })
            });
            let fields = tool_fields(tool);
            // The step over is the planned one or, when ClearNC sets the cutting data, its own.
            for step_over in [None, Some(step_over_mm.max(tool.dia_mm * 0.1))] {
                let op = face_mill_op(step_over);
                let (sx, sy) = (stock_xy[0], stock_xy[1]);
                let rows = compute_face_mill_pass_layout_in_bounds(&op, &fields, sx, sy, "climb", bounds);
                faced.push(plan_face_mill_stages_in_bounds(
                    &config,
                    sx,
                    sy,
                    &fields,
                    *z_end,
                    &rows.pass_ys,
                    rows.ae_each,
                    rows.x_left,
                    rows.x_right,
                    rows.is_one_way,
                    "climb",
                    bounds,
                ));
            }
        }
        Some(Self { stages, faced })
    }

    fn point_clear(&self, stage: usize, tool: &HashMap<String, EvalVal>, dia: f64, p: P3, faced: bool) -> bool {
        let clearance = DEFAULT_CLAMP_CLEARANCE_MM + ROUNDING_MM;
        if !point_clear_of_stage(p[0], p[1], &self.stages[stage], tool, p[2], clearance) {
            return false;
        }
        // The first clamping can only cut where its face mill was, else ClearNC moves the cut to the second one.
        !faced || stage != 0 || self.faced.iter().all(|plan| plan.ready_stage_for_point(p[0], p[1], dia * 0.5) == 0)
    }

    /// The whole path, with its rapid moves, is clear of the clamps of this clamping.
    fn path_clear(&self, stage: usize, tool: &HashMap<String, EvalVal>, dia: f64, moves: &[ClearncSampledMove], faced: bool) -> bool {
        let mut pos: Option<P3> = None;
        for mv in moves.iter().filter(|m| m.kind != "dwell") {
            let to = [mv.x, mv.y, mv.z];
            let mut a = pos.unwrap_or(to);
            let points = match pos.filter(|_| mv.kind.starts_with("arc")).and_then(|p| Seg::new(p, mv)) {
                Some(seg) => seg.chords(),
                None => vec![to],
            };
            for b in points {
                let z = a[2].min(b[2]);
                let clearance = DEFAULT_CLAMP_CLEARANCE_MM + ROUNDING_MM * 0.5;
                if !segment_clear_of_stage(a[0], a[1], b[0], b[1], &self.stages[stage], tool, z, clearance) {
                    return false;
                }
                if faced && mv.kind != "rapid" && !self.point_clear(stage, tool, dia, b, true) {
                    return false;
                }
                a = b;
            }
            pos = Some(to);
        }
        true
    }

    /// True when one clamping can run the whole path.
    pub fn one_is_clear(&self, tool: &ClearncMillToolSpec, moves: &[ClearncSampledMove]) -> bool {
        let fields = tool_fields(tool);
        self.path_clear(1, &fields, tool.dia_mm, moves, false) || self.path_clear(0, &fields, tool.dia_mm, moves, true)
    }
}

impl Clampings {
    /// As `one_is_clear`, for an area that ClearNC clears with rows of its own inside `boundary` down to `bottom`.
    pub fn one_is_clear_for_area(
        &self,
        tool: &ClearncMillToolSpec,
        moves: &[ClearncSampledMove],
        boundary: Option<&[ClearncVertex2D]>,
        bottom: f64,
    ) -> bool {
        let mut path = moves.to_vec();
        if let Some(points) = boundary.filter(|points| !points.is_empty()) {
            let edge = points.iter().chain(points.first()).map(|p| [p.x, p.y, bottom]);
            path.extend(edge.enumerate().map(|(k, p)| if k == 0 { rapid(p) } else { feed_move("linear", p, None, None, None) }));
        }
        self.one_is_clear(tool, &path)
    }
}

/// The fields of a ClearNC face mill that set its rows.
fn face_mill_op(step_over: Option<f64>) -> ExpandedOp {
    ExpandedOp {
        kind: "face_mill".to_string(),
        fields: step_over.map(|v| ("step_over".to_string(), EvalVal::Qty(Quantity::mm(v)))).into_iter().collect(),
        setup_title: String::new(),
        step_title: String::new(),
        step_index: 0,
        op_index: 0,
        transform: Transform2D::default(),
        work_plane: None,
        macro_trace: Vec::new(),
        span: SourceSpan::default(),
    }
}

/// The feed moves between two rapid moves, and the height at which the tool comes to them.
struct Pass {
    link_z: f64,
    segs: Vec<Seg>,
}

fn passes(moves: &[ClearncSampledMove]) -> Option<Vec<Pass>> {
    let mut out: Vec<Pass> = Vec::new();
    let mut pos: Option<P3> = None;
    let mut open = false;
    for mv in moves {
        match mv.kind.as_str() {
            "dwell" => return None,
            "rapid" => open = false,
            _ => {
                let from = pos?;
                if !open {
                    out.push(Pass { link_z: from[2], segs: Vec::new() });
                    open = true;
                }
                let seg = Seg::new(from, mv)?;
                if seg.length() > 1e-6 {
                    out.last_mut()?.segs.push(seg);
                }
            }
        }
        pos = Some([mv.x, mv.y, mv.z]);
    }
    out.retain(|p| !p.segs.is_empty());
    Some(out)
}

/// The pieces of one pass: (clamping, its moves). None: a part of the pass is under a clamp in both clampings.
fn split_pass(pass: &Pass, clear: &dyn Fn(usize, P3) -> bool) -> Option<Vec<(usize, Vec<Seg>)>> {
    // Short steps along the pass: (move, from, to) and the clampings that can run each.
    let mut steps: Vec<(usize, f64, f64)> = Vec::new();
    let mut free: Vec<[bool; 2]> = Vec::new();
    for (index, seg) in pass.segs.iter().enumerate() {
        let n = ((seg.length() / SAMPLE_MM).ceil() as usize).max(1);
        let mut before = [clear(0, seg.from), clear(1, seg.from)];
        for k in 0..n {
            let (t0, t1) = (k as f64 / n as f64, (k + 1) as f64 / n as f64);
            let p = seg.at(t1);
            let after = [clear(0, p), clear(1, p)];
            let both = [before[0] && after[0], before[1] && after[1]];
            if !both[0] && !both[1] {
                return None;
            }
            steps.push((index, t0, t1));
            free.push(both);
            before = after;
        }
    }
    // A stretch that both clampings can run is cut in its middle, as far from all the clamps as possible.
    let mut owner: Vec<Option<usize>> = free.iter().map(|f| if f[0] && f[1] { None } else { Some(usize::from(!f[0])) }).collect();
    let mut k = 0;
    while k < owner.len() {
        if owner[k].is_some() {
            k += 1;
            continue;
        }
        let end = (k..owner.len()).find(|&e| owner[e].is_some()).unwrap_or(owner.len());
        let left = if k > 0 { owner[k - 1] } else { None };
        let right = owner.get(end).copied().flatten();
        let (a, b) = (left.or(right).unwrap_or(0), right.or(left).unwrap_or(0));
        let middle = if a == b { end } else { (k + end) / 2 };
        owner[k..middle].fill(Some(a));
        owner[middle..end].fill(Some(b));
        k = end;
    }
    let mut out: Vec<(usize, Vec<Seg>)> = Vec::new();
    for (step, stage) in steps.iter().zip(owner.iter().map(|o| o.unwrap_or(0))) {
        let (index, t0, t1) = *step;
        if out.last().map_or(true, |(s, _)| *s != stage) {
            out.push((stage, Vec::new()));
        }
        let piece = &mut out.last_mut()?.1;
        // Join the steps of one move again. `feed` of a whole move and its exact end points stay as planned.
        let part = pass.segs[index].part(t0, t1);
        match piece.last_mut() {
            Some(last) if t0 > 0.0 => {
                last.to = part.to;
                if let (Some((_, sweep)), Some((_, more))) = (last.arc.as_mut(), part.arc) {
                    *sweep += more;
                }
            }
            _ => piece.push(part),
        }
    }
    Some(out)
}

/// Cuts a sampled path that neither clamping can run into one path for each clamping, the first clamping first.
///
/// Each piece keeps the planned centre line, depths and feeds. A piece that starts in the middle of the planned path
/// goes straight down there: the second clamping meets the cut of the first one, and `ramp_plunges` handles the rest.
/// None when one clamping is enough, or when a part of the path is under a clamp in both clampings.
pub fn split_between_clampings(op: &ClearncMillingOp, tool: &ClearncMillToolSpec, clampings: &Clampings, retract_z: f64) -> Option<Vec<ClearncMillingOp>> {
    let ClearncMillingOp::SampledSurface { label, moves, z_max, .. } = op else { return None };
    if clampings.one_is_clear(tool, moves) {
        return None;
    }
    let fields = tool_fields(tool);
    let all = passes(moves)?;
    let clear = |stage: usize, p: P3| clampings.point_clear(stage, &fields, tool.dia_mm, p, true);
    let pieces = all.iter().map(|p| split_pass(p, &clear)).collect::<Option<Vec<_>>>()?;
    let mut out = Vec::new();
    for stage in 0..2 {
        let mut path: Vec<ClearncSampledMove> = Vec::new();
        for (pass, pieces) in all.iter().zip(&pieces) {
            for (_, segs) in pieces.iter().filter(|(s, _)| *s == stage) {
                let start = segs[0].from;
                let above = [start[0], start[1], pass.link_z];
                if let Some(last) = path.last().cloned() {
                    let up = [last.x, last.y, pass.link_z.max(last.z)];
                    let hop = [rapid([last.x, last.y, last.z]), rapid(up), rapid([above[0], above[1], up[2]])];
                    let z = if clampings.path_clear(stage, &fields, tool.dia_mm, &hop, false) { up[2] } else { retract_z };
                    path.push(rapid([last.x, last.y, z]));
                    path.push(rapid([above[0], above[1], z]));
                    if z > pass.link_z + 1e-6 {
                        path.push(rapid(above));
                    }
                } else {
                    path.push(rapid(above));
                }
                if pass.link_z - start[2] > 1e-6 {
                    path.push(feed_move("linear", start, segs[0].feed, None, None));
                }
                path.extend(segs.iter().map(Seg::to_move));
            }
        }
        if path.is_empty() {
            continue;
        }
        if !clampings.path_clear(stage, &fields, tool.dia_mm, &path, false) {
            return None;
        }
        let low = path.iter().filter(|m| m.kind != "rapid").map(|m| m.z).fold(f64::INFINITY, f64::min);
        let mut piece = op.clone();
        if let ClearncMillingOp::SampledSurface { label: l, moves: m, z_min, .. } = &mut piece {
            *l = if out.is_empty() { label.clone() } else { format!("{label} after the clamp change") };
            *m = path;
            *z_min = low.min(*z_max);
        }
        out.push(piece);
    }
    (!out.is_empty()).then_some(out)
}

/// Applies both rules to the sampled paths of one setup. `clamps` is None for a setup with one clamping.
pub fn make_machinable(
    ops: Vec<ClearncMillingOp>,
    tools: &[ClearncMillToolSpec],
    clamps: Option<&[ClearncClampSpec]>,
    stock_xy: [f64; 2],
    retract_z: f64,
) -> Vec<ClearncMillingOp> {
    let mut out: Vec<ClearncMillingOp> = Vec::with_capacity(ops.len());
    // The clampings change only with a face mill that comes before.
    let mut clampings: Option<(usize, Option<Clampings>)> = None;
    for op in ops {
        let tool = match &op {
            ClearncMillingOp::SampledSurface { tool, .. } => tools.iter().find(|t| t.key == *tool),
            _ => None,
        };
        let Some(tool) = tool else {
            out.push(op);
            continue;
        };
        let faced = out.iter().filter(|o| matches!(o, ClearncMillingOp::FaceMill { .. })).count();
        if clampings.as_ref().map_or(true, |(count, _)| *count != faced) {
            clampings = Some((faced, clamps.and_then(|c| Clampings::new(c, &out, tools, stock_xy))));
        }
        let pieces = clampings
            .as_ref()
            .and_then(|(_, c)| c.as_ref())
            .and_then(|c| split_between_clampings(&op, tool, c, retract_z))
            .unwrap_or_else(|| vec![op]);
        for mut piece in pieces {
            if let ClearncMillingOp::SampledSurface { moves, .. } = &mut piece {
                if !tool.center_cutting {
                    *moves = ramp_plunges(moves, tool.dia_mm, stock_xy, 0.0);
                }
                *moves = without_tiny_lines(std::mem::take(moves));
            }
            out.push(piece);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(x: f64, y: f64, z: f64) -> ClearncSampledMove {
        feed_move("linear", [x, y, z], Some(400.0), None, None)
    }

    fn tool(dia: f64, center_cutting: bool) -> ClearncMillToolSpec {
        serde_json::from_value(serde_json::json!({
            "key": "t", "catalog_id": "T", "label": "T", "clearnc_type": "flat_end_mill", "dia_mm": dia, "flutes": 3,
            "flute_len_mm": 30.0, "reach_mm": 80.0, "center_cutting": center_cutting,
            "offset": {"tool_number": 1, "length_offset": 1, "diameter_offset": 1}
        }))
        .unwrap()
    }

    fn clamp(name: &str, x: [f64; 2], y: [f64; 2], stage: u8) -> ClearncClampSpec {
        ClearncClampSpec {
            name: name.into(),
            x_min_mm: x[0],
            x_max_mm: x[1],
            y_min_mm: y[0],
            y_max_mm: y[1],
            z_top_mm: 12.0,
            clamping_stage: stage,
            stud_z_top_mm: None,
            stud_offset_mm: None,
            stud_dia_mm: None,
        }
    }

    fn sampled(moves: Vec<ClearncSampledMove>) -> ClearncMillingOp {
        ClearncMillingOp::SampledSurface {
            label: "edge".into(),
            tool: "t".into(),
            rpm: 1000,
            feed_mm_min: 400.0,
            z_min: -2.0,
            z_max: 0.0,
            moves,
            coolant: "flood".into(),
        }
    }

    fn moves_of(op: &ClearncMillingOp) -> &[ClearncSampledMove] {
        match op {
            ClearncMillingOp::SampledSurface { moves, .. } => moves,
            other => panic!("not a sampled path: {other:?}"),
        }
    }

    /// The steepest feed descent in degrees.
    fn steepest(moves: &[ClearncSampledMove]) -> f64 {
        moves
            .windows(2)
            .filter(|w| w[1].kind != "rapid" && w[0].z - w[1].z > 1e-6)
            .map(|w| (w[0].z - w[1].z).atan2((w[1].x - w[0].x).hypot(w[1].y - w[0].y)).to_degrees())
            .fold(0.0, f64::max)
    }

    /// The edge of a 200 x 100 mm block, 1 mm below the top: clamps on the left and right, then on the front and back.
    fn edge_and_clamps() -> (Vec<ClearncSampledMove>, Vec<ClearncClampSpec>) {
        let moves = vec![
            rapid([-50.0, -50.0, 5.0]),
            line(-50.0, -50.0, -1.0),
            line(-100.0, -50.0, -1.0),
            line(-100.0, 50.0, -1.0),
            line(100.0, 50.0, -1.0),
            line(100.0, -50.0, -1.0),
            line(-50.0, -50.0, -1.0),
            rapid([-50.0, -50.0, 30.0]),
        ];
        let clamps = vec![
            clamp("left", [-130.0, -80.0], [-10.0, 10.0], 1),
            clamp("right", [80.0, 130.0], [-10.0, 10.0], 1),
            clamp("front", [-10.0, 10.0], [-80.0, -35.0], 2),
            clamp("back", [-10.0, 10.0], [35.0, 80.0], 2),
        ];
        (moves, clamps)
    }

    #[test]
    fn a_plunge_becomes_a_ramp_on_the_planned_line() {
        let moves = vec![rapid([0.0, 0.0, 5.0]), line(0.0, 0.0, -3.0), line(60.0, 0.0, -3.0)];
        let out = ramp_plunges(&moves, 32.0, [200.0, 100.0], 0.0);
        // Above the material the tool may go straight down.
        let cut = out.iter().position(|m| m.z < RAMP_AIR_MM + 1e-6).unwrap();
        assert!(steepest(&out[cut..]) <= RAMP_ANGLE_DEG + 0.01, "{out:?}");
        assert!(out.iter().all(|m| m.y == 0.0 && (0.0..=60.0).contains(&m.x) && m.z >= -3.0), "{out:?}");
        assert!(out.iter().any(|m| (m.x, m.y, m.z) == (0.0, 0.0, -3.0)), "ends at the plunge point: {out:?}");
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
        let first_row = out.iter().position(|m| (m.y, m.z) == (3.0, -2.0)).unwrap();
        assert!(steepest(&out[cut..=first_row]) <= RAMP_ANGLE_DEG + 0.01, "{out:?}");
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
        let beside = vec![rapid([-117.0, 0.0, 5.0]), line(-117.0, 0.0, -3.0), line(117.0, 0.0, -3.0)];
        assert_eq!(ramp_plunges(&beside, 32.0, [200.0, 100.0], 0.0), beside);
        // No line is long enough: the plunge stays, and the ClearNC check refuses it.
        let short = vec![rapid([0.0, 0.0, 5.0]), line(0.0, 0.0, -3.0), line(4.0, 0.0, -3.0)];
        assert_eq!(ramp_plunges(&short, 32.0, [200.0, 100.0], 0.0), short);
    }

    #[test]
    fn a_ramp_follows_an_arc() {
        let mut arc = feed_move("arc_ccw", [-30.0, 0.0, -2.0], Some(400.0), Some(-30.0), Some(0.0));
        arc.y = 0.0;
        let out = ramp_plunges(&[rapid([30.0, 0.0, 5.0]), line(30.0, 0.0, -2.0), arc], 32.0, [200.0, 100.0], 0.0);
        for m in out.iter().filter(|m| m.kind == "linear") {
            assert!((m.x.hypot(m.y) - 30.0).abs() < 0.05, "off the arc: {m:?}");
        }
        assert_eq!(out.last().unwrap().kind, "arc_ccw");
    }

    #[test]
    fn a_line_too_short_for_the_g_code_is_left_out() {
        let arc = feed_move("arc_ccw", [20.0, 10.0, -1.0], Some(400.0), Some(0.0), Some(10.0));
        let moves = vec![rapid([0.0, 0.0, 5.0]), line(0.0, 0.0, -1.0), line(9.9996, 0.0, -1.0), line(10.0, 0.0, -1.0), arc];
        let out = without_tiny_lines(moves.clone());
        assert_eq!(out[..3], moves[..3]);
        assert_eq!(out.len(), 4);
        // The centre of the arc stays at X10 Y10.
        assert_eq!((out[3].i, out[3].j), (Some(0.0004), Some(10.0)));
        let whole = vec![rapid([0.0, 0.0, 5.0]), line(0.0, 0.0, -1.0), line(0.01, 0.0, -1.0), line(5.0, 0.0, -1.0)];
        assert_eq!(without_tiny_lines(whole.clone()), whole);
    }

    #[test]
    fn a_native_cycle_needs_a_cutter_that_fits_between_the_walls() {
        let rect = |x: f64, y: f64| {
            [[-x, -y], [x, -y], [x, y], [-x, y]].map(|p| ClearncVertex2D { x: p[0] / 2.0, y: p[1] / 2.0, bulge: None }).to_vec()
        };
        let fits = |x: f64, y: f64, sides: Option<&str>| cutter_fits(&rect(x, y), &[], 32.0, sides, [377.0, 316.0]);
        // Part 00006 of MachinePlan-10K: a slot of 31 mm over the whole part, and a cutter of 32 mm.
        assert!(!fits(31.0, 312.0, None));
        assert!(!fits(31.0, 312.0, Some("-y,+y")));
        assert!(fits(31.0, 312.0, Some("+x")));
        assert!(fits(32.0, 312.0, None) && fits(40.0, 33.0, None));
        // `auto` opens only a side at the edge of the stock.
        assert!(!fits(31.0, 316.0, Some("auto")));
        assert!(!fits(377.0, 20.0, Some("auto")) && fits(60.0, 316.0, Some("auto")));
        // A round pocket, and an island that leaves 30 mm on each side.
        let round = |d: f64| [-d / 2.0, d / 2.0].map(|x| ClearncVertex2D { x, y: 0.0, bulge: Some(1.0) }).to_vec();
        assert!(cutter_fits(&round(33.0), &[], 32.0, None, [377.0, 316.0]));
        assert!(!cutter_fits(&round(31.0), &[], 32.0, None, [377.0, 316.0]));
        assert!(!cutter_fits(&rect(100.0, 100.0), &[rect(40.0, 40.0)], 45.0, None, [377.0, 316.0]));
        assert!(cutter_fits(&rect(100.0, 100.0), &[rect(40.0, 40.0)], 25.0, None, [377.0, 316.0]));
    }

    #[test]
    fn an_edge_under_all_the_clamps_is_cut_in_one_piece_for_each_clamping() {
        let (moves, clamps) = edge_and_clamps();
        let chamfer = tool(10.0, true);
        let clampings = Clampings::new(&clamps, &[], std::slice::from_ref(&chamfer), [200.0, 100.0]).unwrap();
        assert!(!clampings.one_is_clear(&chamfer, &moves));
        let out = split_between_clampings(&sampled(moves.clone()), &chamfer, &clampings, 30.0).unwrap();
        assert_eq!(out.len(), 2);
        let fields = tool_fields(&chamfer);
        let mut cut = 0.0;
        for (stage, piece) in out.iter().enumerate() {
            assert!(clampings.path_clear(stage, &fields, 10.0, moves_of(piece), true), "clamping {stage}: {piece:?}");
            for pass in passes(moves_of(piece)).unwrap() {
                cut += pass.segs.iter().map(Seg::xy_length).sum::<f64>();
            }
        }
        // The whole edge, once.
        assert!((cut - 600.0).abs() < 0.01, "{cut}");
    }

    #[test]
    fn a_path_is_not_split_when_one_clamping_is_clear_or_both_are_blocked() {
        let (_, mut clamps) = edge_and_clamps();
        let cutter = tool(10.0, true);
        let side = vec![rapid([-100.0, -50.0, 5.0]), line(-100.0, -50.0, -1.0), line(-100.0, 50.0, -1.0)];
        let split = |clamps: &[ClearncClampSpec]| {
            let clampings = Clampings::new(clamps, &[], std::slice::from_ref(&cutter), [200.0, 100.0]).unwrap();
            split_between_clampings(&sampled(side.clone()), &cutter, &clampings, 30.0)
        };
        assert!(split(&clamps).is_none(), "the second clamping is clear");
        clamps.push(clamp("left again", [-130.0, -80.0], [-10.0, 10.0], 2));
        assert!(split(&clamps).is_none(), "the same place is under a clamp in both clampings");
    }

    #[test]
    fn a_setup_with_one_clamping_keeps_its_paths() {
        let (moves, clamps) = edge_and_clamps();
        let op = sampled(moves);
        let out = make_machinable(vec![op.clone()], &[tool(10.0, true)], Some(&clamps[..2]), [200.0, 100.0], 30.0);
        assert_eq!(out, vec![op]);
    }
}
