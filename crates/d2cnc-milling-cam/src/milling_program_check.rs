//! 1:1 Rust port of `backend/app/services/milling_program_check.py` (1617 lines, 43 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! The numpy code is written as loops on `Vec`s. The shapely calls (polygons, distances, STRtree queries, buffers,
//! unions) are the direct `shared::shapely` calls (with its `StrTree`). The OCP mesh calls of `part_mesh` and
//! `mesh_estimate` are the `occt_*` helpers (todo!: requests-w3.md).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;
use crate::milling_math_program::shp::{self, linemerge, rc, Geom, Identity, Pt};
use crate::milling_step_document::{geo, try_filter};
use crate::shared::shapely::{Cap, Geometry, Join, Predicate, StrTree};
use crate::milling_math_program::{idx, is_value_error, key};
use crate::milling_surface_extraction::{CqFace, CqShape};
use sc_py::py_format;
use rstar::{RTree, RTreeObject, AABB};
use std::cell::RefCell;
use std::rc::Rc;
use sc_py::MonotonicTimer;

pub const GOUGE_MM: f64 = 0.01;
/// The top of a drill point and the floor that it touches are the same height within this (``sweeps`` rounds the tip
/// height to 4 decimals).
const POINT_TOP_MM: f64 = 1e-4;
pub const LEFT_MM: f64 = 0.05;
pub const TOUCH_MM: f64 = 0.01;
// The surface triangles are this near to the true faces; the distance limits add it.
pub const MESH_MM: f64 = 0.002;
// The material that a cutter of radius r leaves in a sharp 90° inside corner is r(√2 − 1) thick: the accepted corner.
pub const CORNER_RATIO: f64 = 0.42;
// The height band of the shank and holder sweeps of a ball end mill path (mm, ``ball_sweeps``).
pub const BALL_BAND_MM: f64 = 0.25;
pub const SAMPLE_MIN_MM: f64 = 0.5;
pub const SAMPLE_MAX_MM: f64 = 3.0;
pub const SAMPLES_ACROSS: f64 = 400.0;
pub const ARC_STEP_DEG: f64 = 5.0;
// Arc chords must stay within one quarter of the surface mesh error.
pub const ARC_CHORD_MM: f64 = MESH_MM / 4.0;
// The triangle search trees of a setup: one for each part of the triangles sorted by their top height.
pub const TREE_PARTS: usize = 32;
// The stock grid of a setup (``_Stock``).
pub const GRID_CELLS: f64 = 1000.0;
pub const GRID_MIN_MM: f64 = 0.05;
pub const GRID_MAX_MM: f64 = 1.0;
// Per-setup memory for repeated grid windows. This changes no grid cells or distance limits.
pub const GRID_WINDOW_CACHE_BYTES: usize = 16 * 1024 * 1024;
pub const PROGRAM_FACES: [&str; 4] = ["milling", "hole", "countersink", "edge_break"];
pub const FLAT_TOOLS: [&str; 5] = ["flat_endmill", "end_mill", "indexable_end_mill", "face_mill", "high_feed_mill"];
pub const EPS: f64 = 1e-9;
// A sweep with more segments than this is queried as one prepared path (``_SetupSurface.nearest``).
pub const WHOLE_PATH_SEGMENTS: usize = 64;

pub type V2 = [f64; 2];
pub type V3 = [f64; 3];
/// Rows u, v, w of a setup frame.
pub type Frame = [V3; 3];
/// A 2D segment ((ax, ay), (bx, by)).
pub type Seg = [V2; 2];
/// (vertices, triangles, faces) of ``part_mesh``: each face a dict with "start", "end", "area", "centre" and, by its
/// surface, "cylinder" [location, direction, radius], "cone" [location, direction] or "torus" [location, direction].
pub type PartMesh = (Vec<V3>, Vec<[usize; 3]>, Vec<Value>);
/// A tool piece (z0, z1, r0, r1, name) of ``tool_profile``.
pub type Piece = (f64, f64, f64, f64, &'static str);

// --- small numpy helpers ---

fn dot3(a: &V3, b: &V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn sub3(a: &V3, b: &V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
/// `np.linalg.norm(x, axis=...)` of 3D rows: the squares added in order (numpy reduces a short axis in order).
fn norm3(a: &V3) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}
fn cross3(a: &V3, b: &V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
/// `np.linalg.norm(x, axis=...)` of 2D rows: `sqrt(x * x + y * y)` (not a hypot).
fn norm2(a: &V2) -> f64 {
    (a[0] * a[0] + a[1] * a[1]).sqrt()
}
/// `np.linalg.norm(x)` of one 1-D vector: `sc_np::linalg::norm`.
fn np_norm(x: &[f64]) -> f64 {
    sc_np::norm(x)
}
/// `frame @ p` (= `p @ frame.T`): the point in the setup frame (`sc_np::Array2::matvec`; a row of a whole
/// `points @ frame.T` array is the same sum).
fn loc(frame: &Frame, p: &V3) -> V3 {
    crate::milling_ball_path::mat_vec(frame, p)
}
/// `local @ frame`: the setup frame point in the world (`sc_np::Array2::matvec` of `frame.T`).
fn world(local: &V3, frame: &Frame) -> V3 {
    crate::milling_ball_path::vec_mat(local, frame)
}
/// numpy `max` of a non-empty slice (NaN propagates as in numpy).
fn np_max(values: &[f64]) -> f64 {
    let mut best = f64::NEG_INFINITY;
    for &v in values {
        if v.is_nan() {
            return f64::NAN;
        }
        if v > best {
            best = v;
        }
    }
    best
}
fn np_min(values: &[f64]) -> f64 {
    let mut best = f64::INFINITY;
    for &v in values {
        if v.is_nan() {
            return f64::NAN;
        }
        if v < best {
            best = v;
        }
    }
    best
}
/// numpy `mean` (NaN for an empty selection).
fn np_mean(values: &[f64]) -> f64 {
    // The numpy pairwise sum, then the division by the count.
    sc_np::np_mean(values)
}
/// numpy `argmax` (the first NaN, else the first largest value).
fn np_argmax(values: &[f64]) -> usize {
    let mut best = 0;
    for (i, &v) in values.iter().enumerate() {
        if v.is_nan() {
            return i;
        }
        if v > values[best] {
            best = i;
        }
    }
    best
}
/// numpy `unique` of indices (sorted, no repeats).
fn np_unique(mut values: Vec<usize>) -> Vec<usize> {
    values.sort_unstable();
    values.dedup();
    values
}
/// Python float `%`.
fn py_fmod(a: f64, b: f64) -> f64 {
    let mut m = a % b;
    if m != 0.0 && ((b < 0.0) != (m < 0.0)) {
        m += b;
    }
    m
}
/// numpy `arange(start, stop, step)`.
fn np_arange(start: f64, stop: f64, step: f64) -> Vec<f64> {
    let count = ((stop - start) / step).ceil();
    let count = if count.is_finite() && count > 0.0 { count as usize } else { 0 };
    (0..count).map(|i| start + i as f64 * step).collect()
}
fn v3_of(value: &Value) -> ScResult<V3> {
    Ok([py_float(idx(value, 0)?)?, py_float(idx(value, 1)?)?, py_float(idx(value, 2)?)?])
}
fn usize_of(value: &Value) -> ScResult<usize> {
    let v = py_int_of(value)?;
    usize::try_from(v).map_err(|_| ScError::value_error("negative index"))
}
fn has(d: &Value, k: &str) -> bool {
    d.as_object().map_or(false, |m| m.contains_key(k))
}
/// Python `a or b` on optional numbers (None and 0.0 are false).
fn nz(a: Option<f64>, b: Option<f64>) -> Option<f64> {
    match a {
        Some(x) if x != 0.0 => Some(x),
        _ => b,
    }
}
fn cut(s: String, n: usize) -> String {
    s.chars().take(n).collect()
}
fn r3(x: f64) -> f64 {
    py_round(x, 3)
}
fn pt(p: &V2) -> Pt {
    (p[0], p[1])
}
fn seg_line(s: &Seg) -> ScResult<Geom> {
    Ok(rc(Geometry::line_string(&[pt(&s[0]), pt(&s[1])])?))
}
/// `shapely.multilinestrings(segments)`.
fn multi_segments(segments: &[Seg]) -> ScResult<Geom> {
    Ok(rc(Geometry::multi_line_string(&segments.iter().map(|s| vec![pt(&s[0]), pt(&s[1])]).collect::<Vec<_>>())?))
}
/// `shapely.get_coordinates(shapely.shortest_line(a, b))[0]`: the end of the shortest line on ``a``.
fn shortest_line_start(a: &Geometry, b: &Geometry) -> ScResult<Pt> {
    Ok(shapely::shortest_line(a, b)?.0)
}

/// `shapely.STRtree(geoms)` of Python references (the tree keeps its own GEOS copies).
/// A2 (Rust only, no Python part): the counters of the box pre-filter of `nearest`: the candidates before and after it.
/// [2]: (with `A2_TRACE` on) the dropped candidates that the prepared dwithin keeps; the proof needs 0.
/// [3]: the candidates after the A3 distance pre-filter.
pub static NEAREST_BOX_COUNTS: [std::sync::atomic::AtomicU64; 4] = [
    std::sync::atomic::AtomicU64::new(0), std::sync::atomic::AtomicU64::new(0),
    std::sync::atomic::AtomicU64::new(0), std::sync::atomic::AtomicU64::new(0),
];
/// A3 proof (test only, 0 by default): mm added to the tool radius of the part check only (the f64 bits), so that the
/// check finds contacts on a part that has none; the paths stay the same.
pub static CHECK_RADIUS_ADD: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
/// A3 proof (test only): true turns the distance pre-filter off (the box pre-filter stays).
pub static A3_OFF: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
/// A2 proof (test only, off by default): test the dropped candidates too, and keep the gouges and hits lists of each
/// program check in `A2_LOG`.
pub static A2_TRACE: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
pub static A2_LOG: std::sync::Mutex<Vec<Value>> = std::sync::Mutex::new(Vec::new());
/// A2 proof (test only): true turns the box pre-filter off, so one binary gives the lists before and after it.
pub static A2_OFF: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

fn a2_trace() -> bool {
    A2_TRACE.load(std::sync::atomic::Ordering::Relaxed)
}

/// 3D AABB entry for fast O(log N + K) triangle lookup in `_SetupSurface`.
#[derive(Clone, Copy, Debug)]
struct TriRTreeEntry {
    index: usize,
    envelope: AABB<[f64; 3]>,
}

impl RTreeObject for TriRTreeEntry {
    type Envelope = AABB<[f64; 3]>;

    fn envelope(&self) -> Self::Envelope {
        self.envelope
    }
}

/// 2D AABB entry for fast O(log M + K) segment lookup within a sweep.
#[derive(Clone, Copy, Debug)]
struct SegRTreeEntry {
    index: usize,
    envelope: AABB<[f64; 2]>,
}

impl RTreeObject for SegRTreeEntry {
    type Envelope = AABB<[f64; 2]>;

    fn envelope(&self) -> Self::Envelope {
        self.envelope
    }
}

/// A2: the boxes of the path segments, in chunks of 16 segments with the box of each chunk,
/// plus an optional 2D R*-tree for large sweeps (> 32 segments).
pub struct SegmentBoxes {
    overall: [f64; 4],
    boxes: Vec<[f64; 4]>,
    chunks: Vec<[f64; 4]>,
    seg_tree: Option<RTree<SegRTreeEntry>>,
}

const BOX_CHUNK: usize = 16;

/// Squared gap between two 2D AABBs (`[x0, y0, x1, y1]`).
#[inline]
fn box_gap2(a: &[f64; 4], b: &[f64; 4]) -> f64 {
    let dx = (a[0] - b[2]).max(b[0] - a[2]).max(0.0);
    let dy = (a[1] - b[3]).max(b[1] - a[3]).max(0.0);
    dx * dx + dy * dy
}

/// The gap between two boxes: never more than the distance between any two shapes in them.
fn box_gap(a: &[f64; 4], b: &[f64; 4]) -> f64 {
    box_gap2(a, b).sqrt()
}

impl SegmentBoxes {
    fn new(segments: &[Seg]) -> SegmentBoxes {
        let mut overall = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
        let mut boxes: Vec<[f64; 4]> = Vec::with_capacity(segments.len());
        for s in segments {
            let b = [
                s[0][0].min(s[1][0]),
                s[0][1].min(s[1][1]),
                s[0][0].max(s[1][0]),
                s[0][1].max(s[1][1]),
            ];
            overall[0] = overall[0].min(b[0]);
            overall[1] = overall[1].min(b[1]);
            overall[2] = overall[2].max(b[2]);
            overall[3] = overall[3].max(b[3]);
            boxes.push(b);
        }
        let chunks = boxes
            .chunks(BOX_CHUNK)
            .map(|c| c.iter().fold([f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY], |u, b| {
                [u[0].min(b[0]), u[1].min(b[1]), u[2].max(b[2]), u[3].max(b[3])]
            }))
            .collect();
        let seg_tree = if boxes.len() > 32 {
            let entries: Vec<SegRTreeEntry> = boxes
                .iter()
                .enumerate()
                .filter(|(_, b)| b.iter().all(|v| v.is_finite()))
                .map(|(index, b)| SegRTreeEntry {
                    index,
                    envelope: AABB::from_corners([b[0], b[1]], [b[2], b[3]]),
                })
                .collect();
            Some(RTree::bulk_load(entries))
        } else {
            None
        };
        SegmentBoxes { overall, boxes, chunks, seg_tree }
    }

    /// Visit every segment index whose AABB is within `limit` of `b`. Stops early when `f` returns `true`.
    #[inline]
    fn for_each_near(&self, b: &[f64; 4], limit: f64, mut f: impl FnMut(usize) -> bool) {
        if self.boxes.is_empty() {
            return;
        }
        let pad = limit + 1e-12;
        let pad2 = pad * pad;
        if b.iter().all(|v| v.is_finite()) && self.overall.iter().all(|v| v.is_finite()) {
            if box_gap2(b, &self.overall) > pad2 {
                return;
            }
            if let Some(ref tree) = self.seg_tree {
                let q = AABB::from_corners([b[0] - pad, b[1] - pad], [b[2] + pad, b[3] + pad]);
                for entry in tree.locate_in_envelope_intersecting(&q) {
                    if box_gap2(b, &self.boxes[entry.index]) <= pad2 && f(entry.index) {
                        return;
                    }
                }
                return;
            }
        }
        for (k, chunk) in self.chunks.iter().enumerate() {
            if box_gap2(b, chunk) > pad2 {
                continue;
            }
            let end = ((k + 1) * BOX_CHUNK).min(self.boxes.len());
            for j in k * BOX_CHUNK..end {
                if box_gap2(b, &self.boxes[j]) <= pad2 && f(j) {
                    return;
                }
            }
        }
    }

    /// True when the box ``b`` is within ``limit`` of the box of one segment (a box that is not finite is kept).
    fn near(&self, b: &[f64; 4], limit: f64) -> bool {
        if !b.iter().all(|v| v.is_finite()) {
            return true;
        }
        let mut hit = false;
        self.for_each_near(b, limit, |_| {
            hit = true;
            true
        });
        hit
    }

    /// A3: true when the triangle ``t`` (box ``b``) is proved farther than ``limit`` from every segment.
    fn far(&self, segments: &[Seg], t: &[V2; 3], b: &[f64; 4], limit: f64) -> bool {
        let mut close = false;
        self.for_each_near(b, limit, |j| {
            if !far_from_segment(&segments[j], t, limit) {
                close = true;
                true
            } else {
                false
            }
        });
        !close
    }
}

/// Exact squared distance from point `p` to segment `a-b`, plus the closest point on `a-b`.
#[inline]
fn point_seg_dist2_closest(p: V2, a: V2, b: V2) -> (f64, V2) {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let len2 = dx * dx + dy * dy;
    let t = if len2 > 0.0 {
        (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let cx = a[0] + t * dx;
    let cy = a[1] + t * dy;
    let ex = p[0] - cx;
    let ey = p[1] - cy;
    (ex * ex + ey * ey, [cx, cy])
}

/// Exact squared distance between segment `s0-s1` and segment `e0-e1`, plus the closest point on `s0-s1`.
#[inline]
fn seg_seg_dist2_closest(s0: V2, s1: V2, e0: V2, e1: V2) -> (f64, V2) {
    let o1 = orient(&s0, &s1, &e0);
    let o2 = orient(&s0, &s1, &e1);
    let o3 = orient(&e0, &e1, &s0);
    let o4 = orient(&e0, &e1, &s1);
    if ((o1 > 0.0 && o2 < 0.0) || (o1 < 0.0 && o2 > 0.0))
        && ((o3 > 0.0 && o4 < 0.0) || (o3 < 0.0 && o4 > 0.0))
    {
        let r = [s1[0] - s0[0], s1[1] - s0[1]];
        let s = [e1[0] - e0[0], e1[1] - e0[1]];
        let rxs = r[0] * s[1] - r[1] * s[0];
        if rxs.abs() > 0.0 {
            let t = (((e0[0] - s0[0]) * s[1] - (e0[1] - s0[1]) * s[0]) / rxs).clamp(0.0, 1.0);
            return (0.0, [s0[0] + t * r[0], s0[1] + t * r[1]]);
        }
    }
    let (mut best_d2, mut best_pt) = point_seg_dist2_closest(e0, s0, s1);
    if best_d2 == 0.0 {
        return (0.0, best_pt);
    }
    let (d2, pt) = point_seg_dist2_closest(e1, s0, s1);
    if d2 < best_d2 {
        best_d2 = d2;
        best_pt = pt;
        if best_d2 == 0.0 {
            return (0.0, best_pt);
        }
    }
    let (d2, _) = point_seg_dist2_closest(s0, e0, e1);
    if d2 < best_d2 {
        best_d2 = d2;
        best_pt = s0;
        if best_d2 == 0.0 {
            return (0.0, best_pt);
        }
    }
    let (d2, _) = point_seg_dist2_closest(s1, e0, e1);
    if d2 < best_d2 {
        best_d2 = d2;
        best_pt = s1;
    }
    (best_d2, best_pt)
}

/// True when `p` lies inside or on the boundary of convex polygon `verts[..count]` (`count >= 3`).
#[inline]
fn point_in_convex_poly(p: V2, verts: &[V2], count: usize) -> bool {
    let mut has_pos = false;
    let mut has_neg = false;
    for k in 0..count {
        let next = if k + 1 < count { k + 1 } else { 0 };
        let o = orient(&verts[k], &verts[next], &p);
        if o > 0.0 {
            has_pos = true;
        } else if o < 0.0 {
            has_neg = true;
        }
        if has_pos && has_neg {
            return false;
        }
    }
    true
}

/// Exact squared distance between a 2D convex polygon (when `is_poly`) or polyline (`!is_poly`)
/// of `verts[..count]` (`count >= 2`) and segment `seg`, plus the closest point on `seg`.
#[inline]
fn poly_seg_dist2_closest(verts: &[V2], count: usize, is_poly: bool, seg: &Seg) -> (f64, V2) {
    let [s0, s1] = *seg;
    if is_poly && count >= 3 {
        if point_in_convex_poly(s0, verts, count) {
            return (0.0, s0);
        }
        if point_in_convex_poly(s1, verts, count) {
            return (0.0, s1);
        }
    }
    let edges = if is_poly { count } else { count.saturating_sub(1) };
    if edges == 0 {
        return point_seg_dist2_closest(verts[0], s0, s1);
    }
    let mut best_d2 = f64::INFINITY;
    let mut best_pt = s0;
    for k in 0..edges {
        let next = if k + 1 < count { k + 1 } else { 0 };
        let (d2, pt) = seg_seg_dist2_closest(s0, s1, verts[k], verts[next]);
        if d2 < best_d2 {
            best_d2 = d2;
            best_pt = pt;
            if best_d2 == 0.0 {
                return (0.0, best_pt);
            }
        }
    }
    (best_d2, best_pt)
}

/// Stack-allocated Sutherland-Hodgman clip of a single triangle against `low <= z <= high`.
/// Matches `clip_band` bit-for-bit with zero heap allocations.
#[inline]
fn clip_band_one(t: &[V2; 3], h: &[f64; 3], low: f64, high: f64) -> ([V3; 5], usize) {
    let mut poly = [[0.0; 3]; 6];
    for k in 0..3 {
        poly[k] = [t[k][0], t[k][1], h[k]];
    }
    let mut count = 3usize;
    for (limit, sign) in [(low, 1.0), (high, -1.0)] {
        let mut out = [[0.0; 3]; 6];
        let mut filled = 0usize;
        for k in 0..count {
            let current = poly[k];
            let following = poly[if k + 1 < count { k + 1 } else { 0 }];
            let inside = sign * (current[2] - limit) >= 0.0;
            let inside_next = sign * (following[2] - limit) >= 0.0;
            if inside {
                out[filled] = current;
                filled += 1;
            }
            if inside != inside_next {
                let step = following[2] - current[2];
                let frac = (limit - current[2]) / if step.abs() > EPS { step } else { 1.0 };
                out[filled] = [
                    current[0] + frac * (following[0] - current[0]),
                    current[1] + frac * (following[1] - current[1]),
                    current[2] + frac * (following[2] - current[2]),
                ];
                filled += 1;
            }
        }
        poly = out;
        count = filled;
    }
    let capped = count.min(5);
    let last = poly[if capped >= 1 { capped - 1 } else { 0 }];
    let mut fixed = [[0.0; 3]; 5];
    for k in 0..5 {
        fixed[k] = if k >= capped { last } else { poly[k] };
    }
    (fixed, capped)
}

/// Exact fast check: returns `true` iff triangle `t` (planar OR edge-on/vertical!) is within `radius`
/// of at least one segment in `segments`. Zero heap allocations.
#[inline]
fn tri_within_radius_fast(
    t: &[V2; 3],
    tri_aabb: &[f64; 4],
    segments: &[Seg],
    seg_boxes: &SegmentBoxes,
    radius: f64,
) -> bool {
    let r_pad = radius + 1e-12;
    let r2_pad = r_pad * r_pad;
    let area = ((t[1][0] - t[0][0]) * (t[2][1] - t[0][1]) - (t[2][0] - t[0][0]) * (t[1][1] - t[0][1])).abs() / 2.0;
    let (verts, count, is_poly): ([V2; 3], usize, bool) = if area > 1e-9 {
        (*t, 3, true)
    } else {
        // Edge-on / vertical triangle (e.g. cylinder or pocket wall): segment between two farthest corners.
        let pairs = [[0usize, 1usize], [1, 2], [0, 2]];
        let mut best_l2 = -1.0;
        let mut best_p = pairs[0];
        for p in pairs {
            let dx = t[p[0]][0] - t[p[1]][0];
            let dy = t[p[0]][1] - t[p[1]][1];
            let l2 = dx * dx + dy * dy;
            if l2 > best_l2 {
                best_l2 = l2;
                best_p = p;
            }
        }
        if best_l2 > 1e-18 {
            ([t[best_p[0]], t[best_p[1]], t[best_p[1]]], 2, false)
        } else {
            ([t[best_p[0]], t[best_p[0]], t[best_p[0]]], 1, false)
        }
    };
    let mut within = false;
    seg_boxes.for_each_near(tri_aabb, r_pad, |j| {
        let (d2, _) = poly_seg_dist2_closest(&verts, count, is_poly, &segments[j]);
        if d2 <= r2_pad {
            within = true;
            true
        } else {
            false
        }
    });
    within
}

/// A3 fast path proof (test only): the pairs where the squared decision and `py_hypot(dx, dy) > limit` differ.
pub static HYPOT_DISAGREE: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// A3: `py_hypot(dx, dy) > limit`, decided by the square when it is clearly away from the limit (coordinator rule:
/// a relative band of 1e-12; overflow, underflow and values that are not finite always take `py_hypot`).
fn farther(dx: f64, dy: f64, limit: f64) -> bool {
    let exact = || py_hypot(dx, dy) > limit;
    let (ax, ay) = (dx.abs(), dy.abs());
    if !dx.is_finite() || !dy.is_finite() || !limit.is_finite() || ax > 1e150 || ay > 1e150
        || (limit != 0.0 && ((ax < 1e-150 && ax != 0.0) || (ay < 1e-150 && ay != 0.0)))
    {
        return exact();
    }
    let d2 = dx * dx + dy * dy;
    let (low, high) = (limit * (1.0 - 1e-12), limit * (1.0 + 1e-12));
    let fast = if limit >= 0.0 && d2 > high * high {
        Some(true)
    } else if limit > 0.0 && d2 < low * low {
        Some(false)
    } else {
        None
    };
    match fast {
        Some(answer) => {
            if a2_trace() && answer != exact() {
                HYPOT_DISAGREE.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            }
            answer
        }
        None => exact(),
    }
}

/// A3: true when the point ``p`` is farther than ``limit`` from the segment ``a``-``b``.
fn point_segment_farther(p: &V2, a: &V2, b: &V2, limit: f64) -> bool {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let length2 = dx * dx + dy * dy;
    let t = if length2 > 0.0 { (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2).clamp(0.0, 1.0) } else { 0.0 };
    farther(p[0] - (a[0] + t * dx), p[1] - (a[1] + t * dy), limit)
}

/// A3: the sign of the turn a -> b -> c.
fn orient(a: &V2, b: &V2, c: &V2) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

/// A3: true when the segments ``p``-``q`` and ``a``-``b`` are farther apart than ``limit``: they do not cross, and each
/// end is farther than ``limit`` from the other segment (the distance between two segments that do not cross is the
/// smallest of these four).
fn segments_farther(p: &V2, q: &V2, a: &V2, b: &V2, limit: f64) -> bool {
    let (d1, d2, d3, d4) = (orient(a, b, p), orient(a, b, q), orient(p, q, a), orient(p, q, b));
    if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0)) && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0)) {
        return false;
    }
    point_segment_farther(p, a, b, limit)
        && point_segment_farther(q, a, b, limit)
        && point_segment_farther(a, p, q, limit)
        && point_segment_farther(b, p, q, limit)
}

/// A3: true when the point ``p`` is inside the triangle or on its border.
fn in_triangle(p: &V2, t: &[V2; 3]) -> bool {
    let (d0, d1, d2) = (orient(&t[0], &t[1], p), orient(&t[1], &t[2], p), orient(&t[2], &t[0], p));
    !((d0 < 0.0 || d1 < 0.0 || d2 < 0.0) && (d0 > 0.0 || d1 > 0.0 || d2 > 0.0))
}

/// A3: true only when the triangle is proved farther than ``limit`` from the segment: each of its 3 edges is farther
/// than ``limit`` from the segment and the first segment end is not inside it. A degenerate triangle (zero area, the
/// `_new_geoms` rule, or not finite) is never proved far: it goes to GEOS.
fn far_from_segment(s: &Seg, t: &[V2; 3], limit: f64) -> bool {
    if !t.iter().flatten().chain(s.iter().flatten()).all(|v| v.is_finite()) {
        return false;
    }
    let area = ((t[1][0] - t[0][0]) * (t[2][1] - t[0][1]) - (t[2][0] - t[0][0]) * (t[1][1] - t[0][1])).abs() / 2.0;
    if area <= 1e-9 {
        return false;
    }
    if in_triangle(&s[0], t) {
        return false;
    }
    [[0usize, 1usize], [1, 2], [2, 0]].iter().all(|e| segments_farther(&s[0], &s[1], &t[e[0]], &t[e[1]], limit))
}

fn str_tree(geoms: &[Geom]) -> ScResult<StrTree> {
    StrTree::new(geoms.iter().map(|g| (**g).clone()).collect(), 10)
}

/// `MeshGate(message)`: the part is over the size gate of the review mesh (a ValueError).
pub fn mesh_gate(message: impl Into<String>) -> ScError {
    ScError::custom("MeshGate", message)
}

// py: backend/app/services/milling_program_check.py::_number @ d4d9fe37d859
pub fn _number(value: &Value) -> Option<f64> {
    let number = match value {
        Value::Bool(b) => {
            if *b {
                1.0
            } else {
                0.0
            }
        }
        _ => py_float(value).ok()?,
    };
    if number.is_finite() {
        Some(number)
    } else {
        None
    }
}

/// `_number` of a float (a Python float argument).
fn _number_f(value: Option<f64>) -> Option<f64> {
    value.filter(|v| v.is_finite())
}

// py: backend/app/services/milling_program_check.py::setup_frame @ f266157c052f
/// Rows u, v, w of a cardinal setup: w is the tool axis (from the tip to the spindle), u and v span the plane.
pub fn setup_frame(axis: &[f64]) -> ScResult<Frame> {
    let w: Vec<f64> = axis.to_vec();
    if w.is_empty() {
        return Err(ScError::value_error("attempt to get argmax of an empty sequence"));
    }
    let abs: Vec<f64> = w.iter().map(|v| v.abs()).collect();
    let index = np_argmax(&abs);
    let rest: Vec<f64> = w.iter().enumerate().filter(|(i, _)| *i != index).map(|(_, v)| v.abs()).collect();
    if rest.is_empty() {
        return Err(ScError::value_error("zero-size array to reduction operation maximum which has no identity"));
    }
    if (w[index].abs() - 1.0).abs() > 1e-6 || np_max(&rest) > 1e-6 {
        return Err(ScError::value_error("The milling plan check needs a cardinal tool axis."));
    }
    if w.len() != 3 {
        return Err(ScError::value_error("The milling plan check needs a cardinal tool axis."));
    }
    let w: V3 = [w[0].round_ties_even(), w[1].round_ties_even(), w[2].round_ties_even()];
    let (u, v): (V3, V3) = match index {
        0 => ([0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
        1 => ([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
        2 => ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
        _ => return Err(ScError::key_error(format!("{index}"))),
    };
    Ok([u, v, w])
}

fn ext_minor_band(major: f64, pitch: f64) -> ScResult<(f64, f64)> {
    Ok(crate::milling_tapping::minor_band(major, pitch, &Value::Null))
}
fn ext_tap_values(specs: &Value) -> ScResult<Value> {
    Ok(crate::milling_tapping::tap_values(Some(specs))?.unwrap_or(Value::Null))
}

// py: backend/app/services/milling_program_check.py::tool_profile @ 0b7bcc0efa9b
/// The tool from its tip up as (z0, z1, r0, r1, name) pieces: a cone (drill point, chamfer, tap lead) or a cylinder
/// (r0 = r1). A ValueError for a tool with no rule here. A corner-rounding mill is the arc of its radius in slices of
/// equal angle, each at its inner radius (d2o#2059).
pub fn tool_profile(tool: &Value, record: Option<&Value>, tapping: Option<&Value>) -> ScResult<(Vec<Piece>, Vec<String>)> {
    let empty = json!({});
    let record = match record {
        Some(r) if truthy(r) => r,
        _ => &empty,
    };
    let (stack, mut assumed) = crate::milling_holding_solids::tool_stack(tool, record)?;
    let kind = {
        let k = or(get(tool, "tool_type"), get(record, "tool_type"));
        if truthy(k) { py_str(k) } else { "flat_endmill".to_string() }
    };
    let corner = nz(nz(_number(get(tool, "corner_radius_mm")), _number(get(record, "corner_radius_mm"))), Some(0.0)).unwrap();
    let first = stack.get(0).ok_or_else(|| ScError::index_error("list index out of range"))?;
    let (z_cut, radius) = (first.1, first.2);
    let mut pieces: Vec<Piece> = vec![];
    let catalog = || -> String {
        let c = get(tool, "catalog_id");
        if truthy(c) { py_str(c) } else { String::new() }
    };
    if ["drill", "spot_drill", "reamer"].contains(&kind.as_str()) {
        let mut angle = nz(_number(get(record, "tip_angle_deg")), _number(get(tool, "tip_angle_deg")));
        if angle.map_or(true, |a| a == 0.0) {
            angle = Some(118.0);
            assumed.push("drill point angle".to_string());
        }
        let angle = angle.unwrap();
        let point = (radius / (angle.to_radians() / 2.0).tan()).min(z_cut);
        pieces.push((0.0, point, 0.0, radius, "cutter"));
        if z_cut > point + EPS {
            pieces.push((point, z_cut, radius, radius, "cutter"));
        }
    } else if kind == "chamfer" {
        let angle = nz(_number(get(record, "tip_angle_deg")), _number(get(tool, "tip_angle_deg")));
        let tip = nz(nz(_number(get(record, "tip_diameter_mm")), _number(get(tool, "tip_diameter_mm"))), Some(0.0)).unwrap() / 2.0;
        let angle = match angle {
            Some(a) if a != 0.0 && 0.0 < a && a < 180.0 => a,
            _ => return Err(ScError::value_error(format!("The chamfer mill {} has no recorded angle.", catalog()))),
        };
        let cone = ((radius - tip) / (angle.to_radians() / 2.0).tan()).min(z_cut);
        pieces.push((0.0, cone, tip, radius, "cutter"));
        if z_cut > cone + EPS {
            pieces.push((cone, z_cut, radius, radius, "cutter"));
        }
    } else if kind == "corner_round" {
        // A corner-rounding mill (d2o#2059): the concave arc of radius rho from the tip (the pilot radius t, else
        // R − rho) up to t + rho, then the cutter radius. The arc is in slices of equal angle, each at its inner radius.
        let rho = nz(_number(get(tool, "radius_mm")), _number(get(record, "radius_mm")));
        let tip = nz(nz(_number(get(tool, "tip_diameter_mm")), _number(get(record, "tip_diameter_mm"))), Some(0.0)).unwrap() / 2.0;
        let rho = match rho {
            Some(r) if r != 0.0 && r > 0.0 => r,
            _ => return Err(ScError::value_error(format!("The corner-rounding mill {} has no recorded radius.", catalog()))),
        };
        let tip = if tip > 0.0 { tip } else { radius - rho };
        if tip < -EPS || tip + rho > radius + 1e-6 || rho > z_cut + EPS {
            return Err(ScError::value_error(format!("The corner-rounding mill {} has no arc of its radius.", catalog())));
        }
        let (tip, steps) = (tip.max(0.0), 32);
        for index in 0..steps {
            let low = std::f64::consts::PI / 2.0 * index as f64 / steps as f64;
            let high = std::f64::consts::PI / 2.0 * (index + 1) as f64 / steps as f64;
            let inner = tip + rho - rho * low.cos();
            pieces.push((rho * low.sin(), rho * high.sin(), inner, inner, "cutter"));
        }
        if z_cut > rho + EPS {
            pieces.push((rho, z_cut, radius, radius, "cutter"));
        }
    } else if kind == "ball_endmill" {
        // A ball end mill (d2o#2123 follow-up): the half sphere from the tip in slices of equal angle, each at its
        // inner radius, then the cutter radius.
        let steps = 16;
        for index in 0..steps {
            let low = std::f64::consts::PI / 2.0 * index as f64 / steps as f64;
            let high = std::f64::consts::PI / 2.0 * (index + 1) as f64 / steps as f64;
            let (z0, z1) = (radius - radius * low.cos(), radius - radius * high.cos());
            pieces.push((z0.min(z_cut), z1.min(z_cut), radius * low.sin(), radius * low.sin(), "cutter"));
        }
        if z_cut > radius + EPS {
            pieces.push((radius, z_cut, radius, radius, "cutter"));
        }
        pieces.retain(|piece| piece.1 > piece.0 + EPS);
    } else if kind == "tap" {
        // A machine tap has a tapered chamfer lead from the minor/pilot radius at the tip up to the nominal major
        // radius over ``lead``, then full major radius over the remaining flutes (#2243).
        let specs = {
            let s = get(record, "tap_specs");
            if truthy(s) {
                s.clone()
            } else {
                let comps = get(record, "components");
                let item = get(comps, "cutter_tool_item_id");
                let s = get(item, "specs");
                if truthy(s) { s.clone() } else { json!({}) }
            }
        };
        let values = if is_dict(&specs) && truthy(&specs) { Some(ext_tap_values(&specs)?) } else { None };
        let values_or = values.clone().filter(|v| truthy(v)).unwrap_or_else(|| json!({}));
        let tapping_or = tapping.filter(|t| truthy(t)).cloned().unwrap_or_else(|| json!({}));
        let lead = nz(
            nz(nz(_number(get(&tapping_or, "lead_mm")), _number(get(tool, "lead_length_mm"))), _number(get(record, "lead_length_mm"))),
            _number(get(&values_or, "lead_length_mm")),
        );
        let pilot = nz(_number(get(&tapping_or, "pilot_mm")), _number(get(&values_or, "tap_drill_mm")));
        let pitch = nz(_number(get(&tapping_or, "pitch_mm")), _number(get(&values_or, "pitch_mm")));
        let minor_min = match pitch {
            Some(p) if p != 0.0 && 2.0 * radius > p => Some(ext_minor_band(2.0 * radius, p)?.0),
            _ => None,
        };
        let tip_candidates: Vec<f64> = [pilot, minor_min].iter().filter_map(|d| *d).filter(|d| *d > 0.0).collect();
        let r_tip = if tip_candidates.is_empty() { None } else { Some((np_min(&tip_candidates) / 2.0).min(radius)) };
        match (lead, r_tip) {
            (Some(lead), Some(r_tip)) if lead != 0.0 && lead > EPS && r_tip < radius - EPS => {
                let cone = lead.min(z_cut);
                pieces.push((0.0, cone, r_tip, radius, "cutter"));
                if z_cut > cone + EPS {
                    pieces.push((cone, z_cut, radius, radius, "cutter"));
                }
            }
            _ => pieces.push((0.0, z_cut, radius, radius, "cutter")),
        }
    } else if kind == "thread_mill" {
        // A helical thread mill (single-tooth or multi-form): conservative cutting envelope at
        // its cutting diameter up to z_cut, with any relieved neck / shank / holder above from `tool_stack`.
        pieces.push((0.0, z_cut, radius, radius, "cutter"));
    } else if FLAT_TOOLS.contains(&kind.as_str()) && (corner <= EPS || kind != "flat_endmill") {
        // An insert cutter is its envelope: the cutting diameter from the tip up (SubCAD ``envelope_cutter``).
        pieces.push((0.0, z_cut, radius, radius, "cutter"));
    } else {
        return Err(ScError::value_error(format!(
            "The milling plan check has no rule for a {}{}.",
            kind.replace('_', " "),
            if corner > EPS { " with a corner radius" } else { "" }
        )));
    }
    // The parts above the cutter: the holder last, the shank before it, a neck (d2o#2161) before the shank.
    let all = ["neck", "shank", "holder"];
    let n = stack.len() - 1;
    // Python ``[-(n):]``: n == 0 gives the whole list (``[0:]``), n >= 3 the whole list too.
    let names: Vec<&'static str> = if n == 0 || n >= 3 { all.to_vec() } else { all[3 - n..].to_vec() };
    for (index, part) in stack.iter().skip(1).enumerate() {
        let name = *names.get(index).ok_or_else(|| ScError::index_error("list index out of range"))?;
        pieces.push((part.0, part.1, part.2, part.2, name));
    }
    Ok((pieces, assumed))
}

// The size gate of the fine part mesh in the machining review (d2o#2163 hotfix, 2026-11-20).
pub const REVIEW_MESH_LIMIT: i64 = 400_000;
pub const GATE_MESH_MM: f64 = 0.1;

/// One face triangulation as `part_mesh` reads it (`BRep_Tool.Triangulation_s(face, location)`). The deflection, the
/// nodes and the triangles are read when the rules read them, as in Python.
pub struct OcctFaceMesh {
    /// `mesh.NbTriangles()`.
    pub nb_triangles: usize,
    #[cfg(feature = "solidcore")]
    mesh: d2cnc_cad::sc_occ::BRep::Poly_Triangulation,
    #[cfg(feature = "solidcore")]
    location: d2cnc_cad::sc_occ::TopLoc::TopLoc_Location,
}

impl OcctFaceMesh {
    /// `mesh.Deflection()`.
    fn deflection(&self) -> f64 {
        #[cfg(feature = "solidcore")]
        return self.mesh.Deflection();
        #[cfg(not(feature = "solidcore"))]
        // No `OcctFaceMesh` exists without OCCT: `occt_face_mesh` gives the error first.
        0.0
    }
    /// `mesh.Node(i).Transformed(location.Transformation())` for i from 1 to `NbNodes()`.
    fn nodes(&self) -> ScResult<Vec<V3>> {
        #[cfg(feature = "solidcore")]
        {
            use crate::milling_surface_extraction::occt_impl::{occ, pnt};
            let transform = self.location.Transformation();
            return (1..=self.mesh.NbNodes()).map(|index| Ok(pnt(&occ(self.mesh.Node(index))?.Transformed(&transform)))).collect();
        }
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: Poly_Triangulation.Node(i).Transformed(location)"));
    }
    /// `triangle.Get()` of each triangle of `mesh.Triangles()` (node numbers from 1).
    fn triangles(&self) -> ScResult<Vec<[usize; 3]>> {
        #[cfg(feature = "solidcore")]
        {
            use crate::milling_surface_extraction::occt_impl::occ;
            return (1..=self.mesh.NbTriangles())
                .map(|index| {
                    let (a, b, c) = occ(self.mesh.Triangle(index))?;
                    Ok([a as usize, b as usize, c as usize])
                })
                .collect();
        }
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: Poly_Triangulation.Triangle(i).Get()"));
    }
}

/// `solid.copy(mesh=False)`.
fn occt_copy(solid: &CqShape) -> ScResult<CqShape> {
    // cadquery `Shape.copy`: `BRepBuilderAPI_Copy(shape, True, mesh).Shape()`.
    #[cfg(feature = "solidcore")]
    {
        use crate::milling_surface_extraction::occt_impl::{occ, wrapped};
        let copied = occ(d2cnc_cad::sc_occ::BRepBuilderAPI::BRepBuilderAPI_Copy::new(wrapped(&solid.wrapped)?, true, false))?;
        return Ok(CqShape { wrapped: Some(occ(copied.Shape())?), ..Default::default() });
    }
    #[cfg(not(feature = "solidcore"))]
    return Err(ScError::runtime_error("OCCT is not in this build: Shape.copy(mesh=False)"));
}
/// `BRepMesh_IncrementalMesh(solid.wrapped, deflection, False, 0.5, False).IsDone()`.
fn occt_incremental_mesh(solid: &CqShape, deflection: f64) -> ScResult<bool> {
    #[cfg(feature = "solidcore")]
    {
        use crate::milling_surface_extraction::occt_impl::{occ, wrapped};
        let mesher = occ(d2cnc_cad::sc_occ::BRepMesh::BRepMesh_IncrementalMesh::new(wrapped(&solid.wrapped)?, deflection, false, 0.5, false))?;
        return Ok(mesher.IsDone());
    }
    #[cfg(not(feature = "solidcore"))]
    return Err(ScError::runtime_error("OCCT is not in this build: BRepMesh_IncrementalMesh(shape, deflection, False, 0.5, False)"));
}
/// `BRepTools.Clean_s(solid.wrapped)`.
fn occt_clean(solid: &CqShape) -> ScResult<()> {
    #[cfg(feature = "solidcore")]
    {
        use crate::milling_surface_extraction::occt_impl::{occ, wrapped};
        return occ(d2cnc_cad::sc_occ::BRepTools::breptools::Clean(wrapped(&solid.wrapped)?));
    }
    #[cfg(not(feature = "solidcore"))]
    return Err(ScError::runtime_error("OCCT is not in this build: BRepTools.Clean_s(shape)"));
}
/// `BRep_Tool.Triangulation_s(face.wrapped, TopLoc_Location())`: None when the face has no triangulation.
fn occt_face_mesh(face: &CqFace) -> ScResult<Option<OcctFaceMesh>> {
    #[cfg(feature = "solidcore")]
    {
        use crate::milling_surface_extraction::occt_impl::{occ, wrapped};
        let mut location = d2cnc_cad::sc_occ::TopLoc::TopLoc_Location::new();
        let Some(mesh) = occ(d2cnc_cad::sc_occ::BRep::BRep_Tool::Triangulation(wrapped(&face.wrapped)?, &mut location))? else {
            return Ok(None);
        };
        return Ok(Some(OcctFaceMesh { nb_triangles: mesh.NbTriangles().max(0) as usize, mesh, location }));
    }
    #[cfg(not(feature = "solidcore"))]
    return Err(ScError::runtime_error("OCCT is not in this build: BRep_Tool.Triangulation_s(face, location)"));
}
/// cadquery `face.Area()`: `BRepGProp.SurfaceProperties_s(face, props)`, `props.Mass()`.
fn occt_face_area(face: &CqFace) -> ScResult<f64> {
    #[cfg(feature = "solidcore")]
    {
        use crate::milling_surface_extraction::occt_impl::{occ, wrapped};
        let mut props = d2cnc_cad::sc_occ::GProp::GProp_GProps::new();
        occ(d2cnc_cad::sc_occ::BRepGProp::brepgprop::SurfaceProperties(wrapped(&face.wrapped)?, &mut props))?;
        return Ok(props.Mass());
    }
    #[cfg(not(feature = "solidcore"))]
    return Err(ScError::runtime_error("OCCT is not in this build: cadquery Face.Area()"));
}
/// cadquery `face.BoundingBox().center`: the middle of the optimal box.
fn occt_face_centre(face: &CqFace) -> ScResult<V3> {
    #[cfg(feature = "solidcore")]
    {
        use crate::milling_surface_extraction::occt_impl::{shape_box, wrapped};
        let [xmin, ymin, zmin, xmax, ymax, zmax] = shape_box(wrapped(&face.wrapped)?)?;
        return Ok([(xmax + xmin) / 2.0, (ymax + ymin) / 2.0, (zmax + zmin) / 2.0]);
    }
    #[cfg(not(feature = "solidcore"))]
    return Err(ScError::runtime_error("OCCT is not in this build: cadquery Face.BoundingBox().center"));
}
/// `BRepAdaptor_Surface(face.wrapped)` of a CYLINDER, CONE or TORUS face: (Location().Coord(),
/// Axis().Direction().Coord(), Radius() of a cylinder, else None).
fn occt_face_axis(face: &CqFace, kind: &str) -> ScResult<(V3, V3, Option<f64>)> {
    #[cfg(feature = "solidcore")]
    {
        use crate::milling_surface_extraction::occt_impl::{dir, occ, pnt, wrapped};
        let surface = occ(d2cnc_cad::sc_occ::BRepAdaptor::BRepAdaptor_Surface::new(wrapped(&face.wrapped)?))?;
        return Ok(match kind {
            "CYLINDER" => {
                let cylinder = occ(surface.Cylinder())?;
                (pnt(&cylinder.Location()), dir(&cylinder.Axis().Direction()), Some(cylinder.Radius()))
            }
            "CONE" => {
                let cone = occ(surface.Cone())?;
                (pnt(&cone.Location()), dir(&cone.Axis().Direction()), None)
            }
            _ => {
                let torus = occ(surface.Torus())?;
                (pnt(&torus.Location()), dir(&torus.Axis().Direction()), None)
            }
        });
    }
    #[cfg(not(feature = "solidcore"))]
    return Err(ScError::runtime_error("OCCT is not in this build: BRepAdaptor_Surface(face).Cylinder(), Cone(), Torus() of {kind}"));
}

// py: backend/app/services/milling_program_check.py::mesh_estimate @ ba7a5cdf26a9
/// The estimated triangle count of the fine mesh (``part_mesh`` first attempt) from a coarse mesh of a copy.
pub fn mesh_estimate(solid: &CqShape, tolerance: f64) -> ScResult<i64> {
    let copy = occt_copy(solid)?;
    occt_incremental_mesh(&copy, GATE_MESH_MM)?;
    let ratio = GATE_MESH_MM / (tolerance / 2.0);
    let mut total = 0.0;
    for face in copy.faces()? {
        let mesh = occt_face_mesh(&face)?;
        let count = match &mesh {
            Some(mesh) => mesh.nb_triangles,
            None => 0,
        };
        let kind = face.geom_type()?;
        total += count as f64
            * if kind == "PLANE" {
                1.0
            } else if kind == "CYLINDER" || kind == "CONE" {
                ratio.sqrt()
            } else {
                ratio
            };
    }
    sc_py::py_int(total)
}

// py: backend/app/services/milling_program_check.py::review_mesh @ 51a2ad05158f
/// ``part_mesh`` behind the size gate of the review: ``MeshGate`` (no fine mesh) when the estimate is over ``limit``,
/// or when a refinement would pass it.
pub fn review_mesh(solid: &CqShape, limit: i64) -> ScResult<PartMesh> {
    let estimate = mesh_estimate(solid, MESH_MM)?;
    if estimate > limit {
        return Err(mesh_gate(format!(
            "Mesh gate: the fine mesh of the part is about {estimate} triangles, more than {limit}; the release check meshes it."
        )));
    }
    part_mesh(solid, MESH_MM, Some(limit))
}

// py: backend/app/services/milling_program_check.py::part_mesh @ c68c2f85e8b9
/// (vertices, triangles, faces) of the part surface; each face has its triangle range, area and box centre.
///
/// ``limit`` (the review, ``review_mesh``): no refinement when the triangles of the meshes made and of the next one
/// (twice the last) would pass it; ``MeshGate`` instead.
pub fn part_mesh(solid: &CqShape, tolerance: f64, limit: Option<i64>) -> ScResult<PartMesh> {
    // Read the verified triangulations directly from a private copy, without changing the caller's mesh.
    let solid = occt_copy(solid)?;
    // Adaptive deflection guard for high-face-count / freeform solids (>500 faces or >50 freeform
    // faces): prevents 2-micron tessellation from exploding into millions of triangles while
    // keeping standard <=500-face 3-axis parts at exact `tolerance`.
    let effective_tolerance = {
        let all_faces = solid.faces()?;
        let face_count = all_faces.len();
        let mut freeform_count = 0usize;
        if face_count <= 500 {
            for f in &all_faces {
                let kind = f.geom_type()?;
                if !matches!(
                    kind.as_str(),
                    "PLANE" | "CYLINDER" | "CONE" | "SPHERE" | "TORUS"
                ) {
                    freeform_count += 1;
                    if freeform_count > 50 {
                        break;
                    }
                }
            }
        }
        if face_count > 500 || freeform_count > 50 {
            let lengths = solid.bounding_box_lengths()?;
            let diag = (lengths[0] * lengths[0]
                + lengths[1] * lengths[1]
                + lengths[2] * lengths[2])
                .sqrt();
            if diag.is_finite() && diag > 0.0 {
                tolerance.max((diag * 2e-4).max(MESH_MM))
            } else {
                tolerance
            }
        } else {
            tolerance
        }
    };
    let mut made: i64 = 0;
    let mut meshes: Vec<(CqFace, OcctFaceMesh)> = vec![];
    let mut broke = false;
    // OCCT's reported face deflection can exceed its input (notably on spheres). Start with margin and refine.
    for attempt in 0..4 {
        if attempt > 0 {
            occt_clean(&solid)?;
        }
        let done = occt_incremental_mesh(&solid, effective_tolerance / 2f64.powi(attempt + 1))?;
        if !done {
            return Err(ScError::value_error("The milling checker could not mesh the part at its required accuracy."));
        }
        meshes = vec![];
        for face in solid.faces()? {
            match occt_face_mesh(&face)? {
                Some(mesh) if mesh.nb_triangles > 0 => meshes.push((face, mesh)),
                _ => return Err(ScError::value_error("The milling checker could not mesh every part face.")),
            }
        }
        if meshes.iter().all(|(_, mesh)| {
            let deflection = mesh.deflection();
            deflection.is_finite() && 0.0 <= deflection && deflection <= effective_tolerance
        }) {
            broke = true;
            break;
        }
        if let Some(limit) = limit {
            if attempt < 3 {
                // The next mesh has up to twice the triangles; the triangles of all meshes stay within the limit.
                let count: i64 = meshes.iter().map(|(_, mesh)| mesh.nb_triangles as i64).sum();
                made += count;
                if made + 2 * count > limit {
                    return Err(mesh_gate(format!(
                        "Mesh gate: the refined meshes of the part would be about {} triangles, more than {limit}; the release check meshes it.",
                        made + 2 * count
                    )));
                }
            }
        }
    }
    if !broke {
        return Err(ScError::value_error("The part mesh exceeds the milling check accuracy after refinement."));
    }
    let (mut vertices, mut triangles, mut faces): (Vec<V3>, Vec<[usize; 3]>, Vec<Value>) = (vec![], vec![], vec![]);
    for (face, mesh) in &meshes {
        let (start, base) = (triangles.len(), vertices.len());
        vertices.extend(mesh.nodes()?);
        let reverse = face.reversed()?;
        for [a, b, c] in mesh.triangles()? {
            triangles.push([a + base - 1, (if reverse { c } else { b }) + base - 1, (if reverse { b } else { c }) + base - 1]);
        }
        let centre = occt_face_centre(face)?;
        let mut record = json!({"start": start, "end": triangles.len(), "area": occt_face_area(face)?,
                                "centre": [centre[0], centre[1], centre[2]]});
        let kind = face.geom_type()?;
        if kind == "CYLINDER" {
            let (location, direction, radius) = occt_face_axis(face, &kind)?;
            record["cylinder"] = json!([location, direction, radius]);
        } else if kind == "CONE" || kind == "TORUS" {
            let (location, direction, _) = occt_face_axis(face, &kind)?;
            record[if kind == "CONE" { "cone" } else { "torus" }] = json!([location, direction]);
        }
        faces.push(record);
    }
    Ok((vertices, triangles, faces))
}

// py: backend/app/services/milling_program_check.py::match_faces @ f056c3e7f3b4
/// {mesh face index: record face id}: the same area (0.5 %) and box centre (0.5 mm) after the frame offset.
pub fn match_faces(mesh_faces: &[Value], record_faces: &[Value], offset: &[f64]) -> ScResult<IndexMap<usize, String>> {
    struct RecordFaceInfo<'a> {
        area: f64,
        tol: f64,
        centre: [f64; 3],
        id: Option<&'a Value>,
    }
    let shift = [
        offset.first().copied().unwrap_or(0.0),
        offset.get(1).copied().unwrap_or(0.0),
        offset.get(2).copied().unwrap_or(0.0),
    ];
    // Pre-extract numeric fields of `record_faces` once (avoids O(M * R) JSON cloning & string formatting).
    let mut records: Vec<RecordFaceInfo<'_>> = Vec::with_capacity(record_faces.len());
    for record in record_faces {
        let Some(area) = _number(get(record, "area")).filter(|&a| a != 0.0) else {
            continue;
        };
        let bbox = get(record, "bbox");
        if !truthy(bbox) {
            continue;
        }
        let (Some(cx), Some(cy), Some(cz)) = (
            _number(get(bbox, "x_center")),
            _number(get(bbox, "y_center")),
            _number(get(bbox, "z_center")),
        ) else {
            continue;
        };
        let tol = 0.005 * if 1.0 > area { 1.0 } else { area };
        records.push(RecordFaceInfo {
            area,
            tol,
            centre: [cx - shift[0], cy - shift[1], cz - shift[2]],
            id: record.get("id"),
        });
    }
    let mut found = IndexMap::new();
    for (index, face) in mesh_faces.iter().enumerate() {
        let face_area = py_float(face.get("area").ok_or_else(|| ScError::key_error("'area'"))?)?;
        let face_centre_list = as_list(get(face, "centre"));
        let mut fc_vals: Option<[f64; 3]> = None;
        for rec in &records {
            if (rec.area - face_area).abs() > rec.tol {
                continue;
            }
            let fc = match fc_vals {
                Some(v) => v,
                None => {
                    let mut v = [0.0; 3];
                    for i in 0..3 {
                        let c = face_centre_list
                            .get(i)
                            .ok_or_else(|| ScError::index_error("list index out of range"))?;
                        v[i] = py_float(c)?;
                    }
                    fc_vals = Some(v);
                    v
                }
            };
            if (rec.centre[0] - fc[0]).abs() <= 0.5
                && (rec.centre[1] - fc[1]).abs() <= 0.5
                && (rec.centre[2] - fc[2]).abs() <= 0.5
            {
                let id = rec.id.ok_or_else(|| ScError::key_error("'id'"))?;
                found.insert(index, py_str(id));
                break;
            }
        }
    }
    Ok(found)
}

// py: backend/app/services/milling_program_check.py::clip_band @ 55634e442f0a
/// The 2D pieces of triangles between the heights low and high, all at once (Sutherland–Hodgman on two planes).
///
/// ``points`` (n, 3, 2) and ``heights`` (n, 3); returns (n, 5, 3) vertices with their heights and the vertex count of
/// each piece (0: nothing in the band). The unused vertices repeat the last one.
pub fn clip_band(points: &[[V2; 3]], heights: &[[f64; 3]], low: f64, high: f64) -> (Vec<[V3; 5]>, Vec<usize>) {
    let n = points.len();
    let mut polygons: Vec<[V3; 5]> = Vec::with_capacity(n);
    let mut counts: Vec<usize> = Vec::with_capacity(n);
    for row in 0..n {
        let mut polygon: Vec<V3> = (0..3).map(|k| [points[row][k][0], points[row][k][1], heights[row][k]]).collect();
        let mut count = 3usize;
        for (limit, sign) in [(low, 1.0), (high, -1.0)] {
            let size = polygon.len();
            let mut out: Vec<V3> = vec![[0.0; 3]; size + 1];
            let mut filled = 0usize;
            for k in 0..size {
                let valid = k < count;
                let current = polygon[k];
                let following = polygon[if k + 1 < count { k + 1 } else { 0 }];
                let inside = sign * (current[2] - limit) >= 0.0;
                let inside_next = sign * (following[2] - limit) >= 0.0;
                if valid && inside {
                    out[filled] = current;
                    filled += 1;
                }
                if valid && inside != inside_next {
                    let step = following[2] - current[2];
                    let t = (limit - current[2]) / if step.abs() > EPS { step } else { 1.0 };
                    let meet = [
                        current[0] + t * (following[0] - current[0]),
                        current[1] + t * (following[1] - current[1]),
                        current[2] + t * (following[2] - current[2]),
                    ];
                    out[filled] = meet;
                    filled += 1;
                }
            }
            polygon = out;
            count = filled;
        }
        let last = polygon[if count >= 1 { count - 1 } else { 0 }];
        let mut fixed = [[0.0; 3]; 5];
        for k in 0..5 {
            fixed[k] = if k >= count { last } else { polygon[k] };
        }
        polygons.push(fixed);
        counts.push(count);
    }
    (polygons, counts)
}

// py: backend/app/services/milling_program_check.py::band_geoms @ fcaa70ab0d9e
/// Shapely geometries of the pieces (``clip_band``): a polygon, or its outline when it has no area (a wall).
pub fn band_geoms(polygon: &[[V3; 5]], count: &[usize]) -> ScResult<Vec<Geom>> {
    let _ = count;
    polygon
        .iter()
        .map(|ring| {
            let mut area = 0.0;
            for k in 0..5 {
                let next = ring[(k + 1) % 5];
                area += ring[k][0] * next[1] - next[0] * ring[k][1];
            }
            let area = area.abs() / 2.0;
            let pts: Vec<Pt> = ring.iter().map(|p| (p[0], p[1])).collect();
            Ok(if area <= 1e-9 { rc(Geometry::line_string(&pts)?) } else { rc(Geometry::polygon(&pts, &[])?) })
        })
        .collect()
}

/// The top grid of ``_SetupSurface.local_top``: (origin, cell, grid rows).
type TopGrid = (Option<V2>, f64, Option<Vec<Vec<f64>>>);
/// A search tree of the triangles with their top above a height, and the triangle indices of its geometries.
type TreeEntry = Rc<(Option<StrTree>, Vec<usize>)>;

/// The part surface in one setup frame: 2D triangle geometries, their height ranges, and search trees of the
/// triangles whose top is above a height (``TREE_PARTS`` suffixes of the triangles sorted by their top).
pub struct _SetupSurface {
    pub uv: Vec<[V2; 3]>,
    pub h: Vec<[f64; 3]>,
    pub low: Vec<f64>,
    pub high: Vec<f64>,
    pub geoms: Vec<Geom>,
    pub order: Vec<usize>,
    pub tops: Vec<f64>,
    pub chunk: usize,
    pub _trees: IndexMap<usize, TreeEntry>,
    pub _tops: Option<TopGrid>,
    /// A3 (Rust only): the size of the setup surface (the larger side of its 2D box), for the distance margin.
    pub _size: f64,
    /// Precomputed 2D AABB `[min_x, min_y, max_x, max_y]` per triangle.
    tri_aabbs: Vec<[f64; 4]>,
    /// Single 3D R*-tree over all finite triangles `[min_x, min_y, low_z]..[max_x, max_y, high_z]`.
    tri_tree: RTree<TriRTreeEntry>,
    /// Fallback list for any non-finite triangles (always empty on valid STEP meshes).
    non_finite_tris: Vec<usize>,
    /// Global Z bounds of all triangles for O(1) out-of-range rejection.
    min_z: f64,
    max_z: f64,
}

impl _SetupSurface {
    // py: backend/app/services/milling_program_check.py::_SetupSurface.__init__ @ a453ac756c8d
    pub fn __init__(vertices: &[V3], triangles: &[[usize; 3]], frame: &Frame) -> ScResult<_SetupSurface> {
        let local: Vec<V3> = vertices.iter().map(|v| loc(frame, v)).collect();
        let mut uv = Vec::with_capacity(triangles.len());
        let mut h = Vec::with_capacity(triangles.len());
        let mut low = Vec::with_capacity(triangles.len());
        let mut high = Vec::with_capacity(triangles.len());
        let mut tri_aabbs = Vec::with_capacity(triangles.len());
        let mut rtree_entries = Vec::with_capacity(triangles.len());
        let mut non_finite_tris = Vec::new();
        let mut extent = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
        let mut min_z = f64::INFINITY;
        let mut max_z = f64::NEG_INFINITY;
        for (index, t) in triangles.iter().enumerate() {
            let mut corners = [[0.0; 2]; 3];
            let mut heights = [0.0; 3];
            for k in 0..3 {
                let p = local.get(t[k]).ok_or_else(|| ScError::index_error("index out of bounds"))?;
                corners[k] = [p[0], p[1]];
                heights[k] = p[2];
                if p[0].is_finite() && p[1].is_finite() {
                    extent[0] = extent[0].min(p[0]);
                    extent[1] = extent[1].min(p[1]);
                    extent[2] = extent[2].max(p[0]);
                    extent[3] = extent[3].max(p[1]);
                }
            }
            let lo_z = np_min(&heights);
            let hi_z = np_max(&heights);
            let aabb = [
                corners[0][0].min(corners[1][0]).min(corners[2][0]),
                corners[0][1].min(corners[1][1]).min(corners[2][1]),
                corners[0][0].max(corners[1][0]).max(corners[2][0]),
                corners[0][1].max(corners[1][1]).max(corners[2][1]),
            ];
            if aabb.iter().all(|v| v.is_finite()) && lo_z.is_finite() && hi_z.is_finite() {
                min_z = min_z.min(lo_z);
                max_z = max_z.max(hi_z);
                rtree_entries.push(TriRTreeEntry {
                    index,
                    envelope: AABB::from_corners([aabb[0], aabb[1], lo_z], [aabb[2], aabb[3], hi_z]),
                });
            } else {
                non_finite_tris.push(index);
            }
            uv.push(corners);
            h.push(heights);
            low.push(lo_z);
            high.push(hi_z);
            tri_aabbs.push(aabb);
        }
        let tri_tree = RTree::bulk_load(rtree_entries);
        let mut order: Vec<usize> = (0..high.len()).collect();
        // numpy stable argsort: NaN last.
        order.sort_by(|&a, &b| match (high[a].is_nan(), high[b].is_nan()) {
            (false, false) => high[a].partial_cmp(&high[b]).unwrap(),
            (true, false) => std::cmp::Ordering::Greater,
            (false, true) => std::cmp::Ordering::Less,
            (true, true) => std::cmp::Ordering::Equal,
        });
        let tops: Vec<f64> = order.iter().map(|&i| high[i]).collect();
        let chunk = (order.len() / TREE_PARTS).max(1);
        let _size = if extent[0] <= extent[2] { (extent[2] - extent[0]).max(extent[3] - extent[1]) } else { 0.0 };
        Ok(_SetupSurface {
            uv,
            h,
            low,
            high,
            geoms: Vec::new(),
            order,
            tops,
            chunk,
            _trees: IndexMap::new(),
            _tops: None,
            _size,
            tri_aabbs,
            tri_tree,
            non_finite_tris,
            min_z,
            max_z,
        })
    }

    // py: backend/app/services/milling_program_check.py::_SetupSurface.local_top @ 02969909afae
    /// The highest point of the part within ``radius`` of the points ``coords`` (setup frame), or more: a grid of the
    /// setup plane whose cells hold the highest top of the triangles whose box touches them (d2o#2060). Minus infinity
    /// where no triangle is near.
    pub fn local_top(&mut self, coords: &[Seg], radius: f64) -> ScResult<f64> {
        if self._tops.is_none() {
            self._tops = Some(self._top_grid());
        }
        let (origin, cell, grid) = self._tops.as_ref().unwrap();
        let (origin, grid) = match (origin, grid) {
            (Some(o), Some(g)) => (o, g),
            _ => return Ok(f64::NEG_INFINITY),
        };
        let points: Vec<V2> = coords.iter().flat_map(|s| [s[0], s[1]]).collect();
        if points.is_empty() {
            return Err(ScError::value_error("zero-size array to reduction operation minimum which has no identity"));
        }
        let shape = [grid.len() as i64, grid.first().map_or(0, |r| r.len()) as i64];
        let mut low = [0i64; 2];
        let mut high = [0i64; 2];
        for k in 0..2 {
            let lo = np_min(&points.iter().map(|p| p[k]).collect::<Vec<_>>());
            let hi = np_max(&points.iter().map(|p| p[k]).collect::<Vec<_>>());
            low[k] = (((lo - radius - origin[k]) / cell).floor() as i64).max(0);
            high[k] = (((hi + radius - origin[k]) / cell).floor() as i64).min(shape[k] - 1);
        }
        if low[0] > high[0] || low[1] > high[1] {
            return Ok(f64::NEG_INFINITY);
        }
        let mut best = f64::NEG_INFINITY;
        for i in low[0]..=high[0] {
            for j in low[1]..=high[1] {
                let v = grid[i as usize][j as usize];
                if v.is_nan() {
                    return Ok(f64::NAN);
                }
                if v > best {
                    best = v;
                }
            }
        }
        Ok(best)
    }

    // py: backend/app/services/milling_program_check.py::_SetupSurface._top_grid @ 8f1bdac546d2
    pub fn _top_grid(&self) -> TopGrid {
        if self.uv.is_empty() {
            return (None, 0.0, None);
        }
        let lows: Vec<V2> = self.uv.iter().map(|t| [np_min(&[t[0][0], t[1][0], t[2][0]]), np_min(&[t[0][1], t[1][1], t[2][1]])]).collect();
        let highs: Vec<V2> = self.uv.iter().map(|t| [np_max(&[t[0][0], t[1][0], t[2][0]]), np_max(&[t[0][1], t[1][1], t[2][1]])]).collect();
        let origin = [np_min(&lows.iter().map(|p| p[0]).collect::<Vec<_>>()), np_min(&lows.iter().map(|p| p[1]).collect::<Vec<_>>())];
        let span = [
            np_max(&highs.iter().map(|p| p[0]).collect::<Vec<_>>()) - origin[0],
            np_max(&highs.iter().map(|p| p[1]).collect::<Vec<_>>()) - origin[1],
        ];
        let cell = (np_max(&span) / 200.0).max(0.5);
        let n0 = (span[0] / cell).floor() as usize + 1;
        let n1 = (span[1] / cell).floor() as usize + 1;
        let mut grid = vec![vec![f64::NEG_INFINITY; n1]; n0];
        let cell_of = |v: f64, o: f64| -> i64 { ((v - o) / cell).floor() as i64 };
        let firsts: Vec<[i64; 2]> = lows.iter().map(|p| [cell_of(p[0], origin[0]), cell_of(p[1], origin[1])]).collect();
        let lasts: Vec<[i64; 2]> = highs.iter().map(|p| [cell_of(p[0], origin[0]), cell_of(p[1], origin[1])]).collect();
        let one: Vec<bool> = firsts.iter().zip(&lasts).map(|(f, l)| f == l).collect();
        // ``np.maximum.at`` for the triangles in one cell, then each other triangle over its cells.
        for index in 0..self.uv.len() {
            if one[index] {
                let (i, j) = (firsts[index][0] as usize, firsts[index][1] as usize);
                grid[i][j] = np_max(&[grid[i][j], self.high[index]]);
            }
        }
        for index in 0..self.uv.len() {
            if one[index] {
                continue;
            }
            for i in firsts[index][0]..=lasts[index][0] {
                for j in firsts[index][1]..=lasts[index][1] {
                    let (i, j) = (i as usize, j as usize);
                    if i < n0 && j < n1 {
                        grid[i][j] = np_max(&[grid[i][j], self.high[index]]);
                    }
                }
            }
        }
        (Some(origin), cell, Some(grid))
    }

    // py: backend/app/services/milling_program_check.py::_SetupSurface._tree @ 3bb6fcfdfc52
    /// (tree, triangle indices) of a set of triangles that holds every triangle with its top above ``low``.
    pub fn _tree(&mut self, low: f64) -> ScResult<TreeEntry> {
        if self.geoms.is_empty() && !self.uv.is_empty() {
            self.geoms = Self::_geoms(&self.uv)?;
        }
        // ``np.searchsorted(self.tops, low, side="right")``
        let position = self.tops.partition_point(|&t| t <= low);
        let start = position / self.chunk * self.chunk;
        if !self._trees.contains_key(&start) {
            let indices: Vec<usize> = self.order[start.min(self.order.len())..].to_vec();
            let tree = if indices.is_empty() {
                None
            } else {
                Some(str_tree(&indices.iter().map(|&i| self.geoms[i].clone()).collect::<Vec<_>>())?)
            };
            self._trees.insert(start, Rc::new((tree, indices)));
        }
        Ok(self._trees[&start].clone())
    }

    // py: backend/app/services/milling_program_check.py::_SetupSurface._geoms @ 7ebfa9decd05
    // py-suspect-ok: the gc pause has no Rust part
    /// The 2D geometry of each triangle: a polygon in one vector call; a segment (a point) for a triangle seen
    /// edge-on. (The garbage collector pause of the Python code has no part here.)
    pub fn _geoms(uv: &[[V2; 3]]) -> ScResult<Vec<Geom>> {
        Ok(Self::_new_geoms(uv)?)
    }

    // py: backend/app/services/milling_program_check.py::_SetupSurface._new_geoms @ d8703890cee2
    pub fn _new_geoms(uv: &[[V2; 3]]) -> ScResult<Vec<Geom>> {
        if uv.is_empty() {
            return Ok(vec![]);
        }
        let pairs = [[0usize, 1usize], [1, 2], [0, 2]];
        uv.iter()
            .map(|t| {
                let area = ((t[1][0] - t[0][0]) * (t[2][1] - t[0][1]) - (t[2][0] - t[0][0]) * (t[1][1] - t[0][1])).abs() / 2.0;
                if area > 1e-9 {
                    return Ok(rc(Geometry::polygon(&[pt(&t[0]), pt(&t[1]), pt(&t[2])], &[])?));
                }
                // A triangle seen edge-on: the segment between its two farthest corners (a point when they meet).
                let lengths: Vec<f64> = pairs.iter().map(|p| norm2(&[t[p[0]][0] - t[p[1]][0], t[p[0]][1] - t[p[1]][1]])).collect();
                let pick = pairs[np_argmax(&lengths)];
                let (a, b) = (t[pick[0]], t[pick[1]]);
                Ok(if np_max(&lengths) > 1e-9 {
                    rc(Geometry::line_string(&[pt(&a), pt(&b)])?)
                } else {
                    rc(Geometry::point(a[0], a[1])?)
                })
            })
            .collect()
    }

    // py: backend/app/services/milling_program_check.py::_SetupSurface._geom @ c641de79b86c
    pub fn _geom(points: &[V2; 3]) -> ScResult<Geom> {
        let area = ((points[1][0] - points[0][0]) * (points[2][1] - points[0][1])
            - (points[2][0] - points[0][0]) * (points[1][1] - points[0][1]))
            .abs()
            / 2.0;
        if area > 1e-9 {
            return Ok(rc(Geometry::polygon(&[pt(&points[0]), pt(&points[1]), pt(&points[2])], &[])?));
        }
        // ``np.unique(np.round(points, 9), axis=0)``: the sorted distinct rows.
        // `np.round` is `rint(x * 1e9) / 1e9` (half to even), not the Python `round(x, 9)`.
        let mut unique: Vec<V2> = points.iter().map(|p| [sc_np::np_round(p[0], 9), sc_np::np_round(p[1], 9)]).collect();
        unique.sort_by(|a, b| a[0].partial_cmp(&b[0]).unwrap_or(std::cmp::Ordering::Equal).then(a[1].partial_cmp(&b[1]).unwrap_or(std::cmp::Ordering::Equal)));
        unique.dedup();
        Ok(if unique.len() == 1 {
            rc(Geometry::point(unique[0][0], unique[0][1])?)
        } else {
            rc(Geometry::line_string(&[pt(&unique[0]), pt(unique.last().unwrap())])?)
        })
    }

    // py: backend/app/services/milling_program_check.py::_SetupSurface._thread_region @ a655d784209c
    /// (allowed mask, (exit_bottom, entry_top), clearance_r) for a tapping toolpath (#2220, #2236).
    ///
    /// Exempts coaxial cylinder walls within the ISO minor-to-major diameter band, coaxial entry/exit chamfer or
    /// countersink cones and entry/exit fillet tori (never blind drill-point cones), and the entry/exit planes.
    pub fn _thread_region(&self, faces: &[Value], frame: &Frame, path: &Value, tap: &Value, major_mm: Option<f64>)
        -> ScResult<(Vec<bool>, (f64, f64), f64)> {
        let n = self.high.len();
        let mut allowed = vec![false; n];
        let moves: Vec<Value> = {
            let m = get(path, "moves");
            if truthy(m) { as_list(m).to_vec() } else { vec![] }
        };
        let (entry_mm, exit_mm) = (py_float(key(tap, "entry_mm")?)?, py_float(key(tap, "exit_mm")?)?);
        let pilot = nz(_number(get(tap, "pilot_mm")), Some(0.0)).unwrap();
        let pitch = _number(get(tap, "pitch_mm"));
        let tool_d = _number(get(get(path, "tool"), "diameter_mm"));
        let major = nz(nz(_number_f(major_mm), tool_d), Some(pilot)).unwrap();
        let minor_min = match pitch {
            Some(p) if p != 0.0 && major > p => ext_minor_band(major, p)?.0,
            _ => pilot,
        };
        let min_d = ((if pilot > 0.0 { minor_min.min(pilot) } else { minor_min }) - 0.15).max(0.0);
        let max_d = major.max(pilot) + 0.15;
        if moves.is_empty() {
            let fallback_r = if pilot > 0.0 { pilot.min(minor_min) / 2.0 } else { minor_min / 2.0 };
            return Ok((allowed, (exit_mm, entry_mm), fallback_r));
        }
        let first = loc(frame, &v3_of(key(&moves[0], "position")?)?);
        let xy: V2 = [first[0], first[1]];
        let (mut entry_top, mut exit_bottom) = (entry_mm, exit_mm);
        let mut cad_radii: Vec<f64> = vec![];
        let mut cyl_ends: Vec<f64> = vec![];
        let add = |set: &mut Vec<f64>, z: f64| {
            if !set.contains(&z) {
                set.push(z);
            }
        };

        let coaxial = |centre: &V3, axis: &V3, f_low: f64, f_high: f64| -> bool {
            let a_local = loc(frame, axis);
            let a_norm = np_norm(&a_local);
            if a_norm <= EPS || ((a_local[2]).abs() / a_norm - 1.0).abs() >= 2e-4 {
                return false;
            }
            let a_unit = [a_local[0] / a_norm, a_local[1] / a_norm, a_local[2] / a_norm];
            let c_local = loc(frame, centre);
            let h_mid = 0.5 * (f_low + f_high);
            let t = (h_mid - c_local[2]) / a_unit[2];
            let axis_xy = [c_local[0] + t * a_unit[0], c_local[1] + t * a_unit[1]];
            np_norm(&[axis_xy[0] - xy[0], axis_xy[1] - xy[1]]) < 0.05
        };
        let range_of = |face: &Value| -> ScResult<(usize, usize)> { Ok((usize_of(key(face, "start")?)?, usize_of(key(face, "end")?)?)) };
        let low_min = |s: usize, e: usize| np_min(&self.low[s..e]);
        let high_max = |s: usize, e: usize| np_max(&self.high[s..e]);
        let radii = |s: usize, e: usize| -> Vec<[f64; 3]> {
            self.uv[s..e].iter().map(|t| [0, 1, 2].map(|k| norm2(&[t[k][0] - xy[0], t[k][1] - xy[1]]))).collect()
        };

        // Pass 1: coaxial hole cylinders (iterate to fixed point for multi-segment coaxial walls).
        let mut matched_cyls: IndexSet<usize> = IndexSet::new();
        let mut changed = true;
        while changed {
            changed = false;
            for (index, face) in faces.iter().enumerate() {
                if matched_cyls.contains(&index) || !has(face, "cylinder") {
                    continue;
                }
                let (start, end) = range_of(face)?;
                if end <= start {
                    continue;
                }
                let cylinder = key(face, "cylinder")?;
                let (centre, axis, radius) = (v3_of(idx(cylinder, 0)?)?, v3_of(idx(cylinder, 1)?)?, py_float(idx(cylinder, 2)?)?);
                if !(min_d <= 2.0 * radius && 2.0 * radius <= max_d) {
                    continue;
                }
                let f_low = low_min(start, end);
                let f_high = high_max(start, end);
                if f_high >= exit_bottom - 0.05 && f_low <= entry_top + 0.05 && coaxial(&centre, &axis, f_low, f_high) {
                    allowed[start..end].iter_mut().for_each(|a| *a = true);
                    matched_cyls.insert(index);
                    cad_radii.push(radius);
                    entry_top = entry_top.max(f_high);
                    exit_bottom = exit_bottom.min(f_low);
                    add(&mut cyl_ends, f_low);
                    add(&mut cyl_ends, f_high);
                    changed = true;
                }
            }
        }

        // Pass 2: coaxial outward-flaring entry/exit chamfer cones and fillet tori.
        let mut entry_anchors: Vec<f64> = vec![];
        add(&mut entry_anchors, entry_mm);
        add(&mut entry_anchors, entry_top);
        for &z in &cyl_ends {
            if (z - entry_top).abs() <= 0.1 || (z - entry_mm).abs() <= 0.1 {
                add(&mut entry_anchors, z);
            }
        }
        let mut exit_anchors: Vec<f64> = vec![];
        add(&mut exit_anchors, exit_mm);
        add(&mut exit_anchors, exit_bottom);
        for &z in &cyl_ends {
            if (z - exit_bottom).abs() <= 0.1 || (z - exit_mm).abs() <= 0.1 {
                add(&mut exit_anchors, z);
            }
        }
        let mut rim_entry_levels: Vec<f64> = vec![];
        let mut rim_exit_levels: Vec<f64> = vec![];
        let geom_of = |face: &Value| -> Option<Value> {
            let g = get(face, "cone");
            if truthy(g) {
                return Some(g.clone());
            }
            let g = get(face, "torus");
            if g.is_null() { None } else { Some(g.clone()) }
        };
        for face in faces {
            let geom = match geom_of(face) {
                Some(g) => g,
                None => continue,
            };
            let (start, end) = range_of(face)?;
            if end <= start {
                continue;
            }
            let (centre, axis) = (v3_of(idx(&geom, 0)?)?, v3_of(idx(&geom, 1)?)?);
            let f_low = low_min(start, end);
            let f_high = high_max(start, end);
            if !coaxial(&centre, &axis, f_low, f_high) {
                continue;
            }
            let f_h = &self.h[start..end];
            let r_vert = radii(start, end);
            let r_min = np_min(&r_vert.iter().flatten().cloned().collect::<Vec<_>>());
            if !(min_d / 2.0 - 0.05 <= r_min && r_min <= max_d / 2.0 + 0.05) {
                continue;
            }
            let tol = 0.01f64.min(((f_high - f_low) * 0.25).max(1e-6));
            let mut lows = vec![];
            let mut highs = vec![];
            for (hs, rs) in f_h.iter().zip(&r_vert) {
                for k in 0..3 {
                    if hs[k] <= f_low + tol {
                        lows.push(rs[k]);
                    }
                    if hs[k] >= f_high - tol {
                        highs.push(rs[k]);
                    }
                }
            }
            let r_low = np_mean(&lows);
            let r_high = np_mean(&highs);
            let at_entry = entry_anchors.iter().any(|a| (f_high - a).abs() <= 0.05 || (f_low - a).abs() <= 0.05) && r_high > r_low + 1e-4;
            let at_exit = exit_anchors.iter().any(|a| (f_low - a).abs() <= 0.05 || (f_high - a).abs() <= 0.05) && r_low > r_high + 1e-4;
            if at_entry {
                allowed[start..end].iter_mut().for_each(|a| *a = true);
                entry_top = entry_top.max(f_high);
                add(&mut rim_entry_levels, f_high);
            } else if at_exit {
                allowed[start..end].iter_mut().for_each(|a| *a = true);
                exit_bottom = exit_bottom.min(f_low);
                add(&mut rim_exit_levels, f_low);
            }
        }

        // Pass 3: horizontal entry/exit planes; clamp tap_span to exact matched plane triangle heights near the hole.
        let mut entry_levels: Vec<f64> = vec![];
        for z in [entry_mm, entry_top].iter().chain(rim_entry_levels.iter()) {
            add(&mut entry_levels, *z);
        }
        for &z in &cyl_ends {
            if (z - entry_top).abs() <= 0.1 || (z - entry_mm).abs() <= 0.1 {
                add(&mut entry_levels, z);
            }
        }
        let mut exit_levels: Vec<f64> = vec![];
        for z in [exit_mm, exit_bottom].iter().chain(rim_exit_levels.iter()) {
            add(&mut exit_levels, *z);
        }
        for &z in &cyl_ends {
            if (z - exit_bottom).abs() <= 0.1 || (z - exit_mm).abs() <= 0.1 {
                add(&mut exit_levels, z);
            }
        }
        let all_radii = radii(0, n);
        let near_xy: Vec<bool> = all_radii.iter().map(|r| np_min(r) <= max_d / 2.0 + 0.5).collect();
        for &z in &entry_levels {
            let mut best: Option<f64> = None;
            for i in 0..n {
                let plane = (self.low[i] - z).abs() < 1e-3 && (self.high[i] - z).abs() < 1e-3;
                if plane {
                    allowed[i] = true;
                    if near_xy[i] {
                        best = Some(best.map_or(self.high[i], |b| np_max(&[b, self.high[i]])));
                    }
                }
            }
            if let Some(b) = best {
                entry_top = entry_top.max(b);
            }
        }
        for &z in &exit_levels {
            let mut best: Option<f64> = None;
            for i in 0..n {
                let plane = (self.low[i] - z).abs() < 1e-3 && (self.high[i] - z).abs() < 1e-3;
                if plane {
                    allowed[i] = true;
                    if near_xy[i] {
                        best = Some(best.map_or(self.low[i], |b| np_min(&[b, self.low[i]])));
                    }
                }
            }
            if let Some(b) = best {
                exit_bottom = exit_bottom.min(b);
            }
        }

        // Pass 4: non-coaxial faces that directly intersect a matched pilot cylinder within the hole span (#2243).
        if !matched_cyls.is_empty() && !cad_radii.is_empty() && n > 0 {
            let r_all = &all_radii;
            let (r_lo, r_hi) = (np_min(&cad_radii) - 0.05, np_max(&cad_radii) + 0.05);
            let annulus_r = max_d / 2.0 + 0.05;
            for (index, face) in faces.iter().enumerate() {
                if matched_cyls.contains(&index) {
                    continue;
                }
                let (start, end) = range_of(face)?;
                if end <= start {
                    continue;
                }
                let f_low = low_min(start, end);
                let f_high = high_max(start, end);
                if f_high < exit_bottom - 0.05 || f_low > entry_top + 0.05 {
                    continue;
                }
                if let Some(geom) = geom_of(face) {
                    if coaxial(&v3_of(idx(&geom, 0)?)?, &v3_of(idx(&geom, 1)?)?, f_low, f_high) {
                        continue;
                    }
                }
                let f_r = &r_all[start..end];
                let f_h = &self.h[start..end];
                let on_rim: Vec<[bool; 3]> = f_r
                    .iter()
                    .zip(f_h)
                    .map(|(r, hs)| [0, 1, 2].map(|k| r[k] >= r_lo && r[k] <= r_hi && hs[k] >= exit_bottom - 0.05 && hs[k] <= entry_top + 0.05))
                    .collect();
                if !on_rim.iter().flatten().any(|&b| b) {
                    continue;
                }
                for i in start..end {
                    if self.low[i] <= entry_top + 0.05 && self.high[i] >= exit_bottom - 0.05 {
                        allowed[i] = true;
                    }
                }
                // For a cross-axis curved face touching the exit rim, extend exit_bottom across the curved saddle drop
                // in the thread annulus only when the pilot core (r < r_lo) is open air.
                let touches = on_rim.iter().zip(f_h).any(|(o, hs)| (0..3).any(|k| o[k] && hs[k] <= exit_bottom + 0.5));
                if touches {
                    let mut drop_h: Option<f64> = None;
                    let drop_limit = exit_bottom - max_d / 2.0;
                    if has(face, "cylinder") {
                        let cylinder = key(face, "cylinder")?;
                        let (cyl_c, cyl_a, cyl_r) = (v3_of(idx(cylinder, 0)?)?, v3_of(idx(cylinder, 1)?)?, py_float(idx(cylinder, 2)?)?);
                        let a_local = loc(frame, &cyl_a);
                        let a_norm = np_norm(&a_local);
                        if a_norm > EPS && a_local[2].abs() / a_norm < 0.95 && cyl_r > EPS && f_low < exit_bottom - 1e-4 {
                            // Analytical chord drop from pilot radius to major radius.
                            let a_unit = [a_local[0] / a_norm, a_local[1] / a_norm, a_local[2] / a_norm];
                            let c_local = loc(frame, &cyl_c);
                            let diff = sub3(&[xy[0], xy[1], exit_bottom], &c_local);
                            let perp = cross3(&a_unit, &[0.0, 0.0, 1.0]);
                            let p_norm = np_norm(&perp);
                            let offset_e = if p_norm > EPS {
                                sc_np::np_dot(&diff, &[perp[0] / p_norm, perp[1] / p_norm, perp[2] / p_norm]).abs()
                            } else {
                                0.0
                            };
                            let r_near = (offset_e + np_max(&cad_radii)).min(cyl_r);
                            let r_far = (offset_e + max_d / 2.0).min(cyl_r);
                            let chord_drop = (cyl_r * cyl_r - r_near * r_near).max(0.0).sqrt() - (cyl_r * cyl_r - r_far * r_far).max(0.0).sqrt();
                            if chord_drop > 1e-4 {
                                drop_h = Some(drop_limit.max(exit_bottom - chord_drop - 0.02));
                            }
                        }
                    } else if has(face, "torus") || has(face, "cone") {
                        let mut near: Vec<f64> = vec![];
                        for (offset, i) in (start..end).enumerate() {
                            if np_min(&f_r[offset]) <= annulus_r && self.low[i] < exit_bottom && self.low[i] >= drop_limit {
                                near.push(self.low[i]);
                            }
                        }
                        if !near.is_empty() {
                            drop_h = Some(drop_limit.max(np_min(&near)));
                        }
                    }
                    if let Some(drop_h) = drop_h {
                        if drop_h < exit_bottom {
                            let core_blocked = (0..n).any(|i| {
                                np_min(&r_all[i]) < r_lo && self.high[i] >= drop_h - 0.01 && self.low[i] <= exit_bottom + 0.05
                            });
                            if !core_blocked {
                                exit_bottom = exit_bottom.min(drop_h);
                                for i in start..end {
                                    if self.low[i] <= entry_top + 0.05 && self.high[i] >= exit_bottom - 0.05 {
                                        allowed[i] = true;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        let clearance_r = if !cad_radii.is_empty() {
            if pilot > 0.0 { (pilot / 2.0).min(np_min(&cad_radii)) } else { np_min(&cad_radii) }
        } else if pilot > 0.0 {
            pilot.min(minor_min) / 2.0
        } else {
            minor_min / 2.0
        };
        Ok((allowed, (exit_bottom, entry_top), clearance_r))
    }

    // py: backend/app/services/milling_program_check.py::_SetupSurface.thread_surfaces @ 3268cc3dcf17
    /// Triangles on the coaxial tapped hole wall, entry/exit chamfer cones, or entry/exit planes.
    pub fn thread_surfaces(&self, faces: &[Value], frame: &Frame, path: &Value, tap: &Value, major_mm: Option<f64>) -> ScResult<Vec<bool>> {
        Ok(self._thread_region(faces, frame, path, tap, major_mm)?.0)
    }

    /// Exact pure-f64 3D R*-tree + stack-allocated 2D geometry implementation of `nearest`,
    /// reusing prebuilt `SegmentBoxes` across all tool pieces of a sweep.
    pub fn nearest_indexed(
        &self,
        segments: &[Seg],
        seg_boxes: &SegmentBoxes,
        low: f64,
        high: f64,
        radius: f64,
        base: f64,
        ignore: Option<&[bool]>,
    ) -> ScResult<Option<(f64, usize, Pt)>> {
        if radius <= 0.0 || segments.is_empty() || self.uv.is_empty() {
            return Ok(None);
        }
        if self.non_finite_tris.is_empty() && (low >= self.max_z || high <= self.min_z) {
            return Ok(None);
        }
        if !seg_boxes.overall.iter().all(|v| v.is_finite()) {
            return Ok(None);
        }
        let pad = radius + 1e-9;
        let q = AABB::from_corners(
            [seg_boxes.overall[0] - pad, seg_boxes.overall[1] - pad, low],
            [seg_boxes.overall[2] + pad, seg_boxes.overall[3] + pad, high],
        );

        let mut best: Option<(f64, usize, V2)> = None;
        let mut eval_tri = |i: usize| {
            if self.high[i] <= low || self.low[i] >= high {
                return;
            }
            if let Some(mask) = ignore {
                if mask[i] {
                    return;
                }
            }
            let max_possible_top = self.high[i].min(high);
            if max_possible_top <= base {
                return;
            }
            let cur_max_r = match best {
                Some((bd, _, _)) => {
                    if max_possible_top - base < bd {
                        return;
                    }
                    // Any triangle farther than `radius - bd` cannot achieve depth >= bd.
                    (radius - bd + 1e-12).max(0.0)
                }
                None => radius,
            };
            if !tri_within_radius_fast(&self.uv[i], &self.tri_aabbs[i], segments, seg_boxes, cur_max_r) {
                return;
            }
            let (ring, count) = clip_band_one(&self.uv[i], &self.h[i], low, high);
            if count < 2 {
                return;
            }
            let mut top = f64::NEG_INFINITY;
            for k in 0..count {
                if ring[k][2] > top {
                    top = ring[k][2];
                }
            }
            let z_overlap = top - base;
            if z_overlap <= 0.0 {
                return;
            }
            if let Some((bd, _, _)) = best {
                if z_overlap < bd {
                    return;
                }
            }
            // Match `band_geoms` polygon vs polyline area threshold exactly.
            let mut area = 0.0;
            for k in 0..5 {
                let next = ring[(k + 1) % 5];
                area += ring[k][0] * next[1] - next[0] * ring[k][1];
            }
            let is_poly = (area.abs() / 2.0) > 1e-9;
            let mut verts = [[0.0; 2]; 5];
            let mut piece_aabb = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
            for k in 0..count {
                let v = [ring[k][0], ring[k][1]];
                verts[k] = v;
                piece_aabb[0] = piece_aabb[0].min(v[0]);
                piece_aabb[1] = piece_aabb[1].min(v[1]);
                piece_aabb[2] = piece_aabb[2].max(v[0]);
                piece_aabb[3] = piece_aabb[3].max(v[1]);
            }
            let mut min_d2 = f64::INFINITY;
            let mut closest_pt = [0.0, 0.0];
            seg_boxes.for_each_near(&piece_aabb, cur_max_r, |j| {
                let (d2, pt) = poly_seg_dist2_closest(&verts, count, is_poly, &segments[j]);
                if d2 < min_d2 {
                    min_d2 = d2;
                    closest_pt = pt;
                    if min_d2 == 0.0 {
                        return true;
                    }
                }
                false
            });
            if !min_d2.is_finite() {
                return;
            }
            let d = min_d2.sqrt();
            if d >= radius {
                return;
            }
            let depth = (radius - d).min(z_overlap);
            if depth <= 0.0 {
                return;
            }
            match best {
                None => best = Some((depth, i, closest_pt)),
                Some((bd, bi, _)) if depth > bd || (depth == bd && i < bi) => {
                    best = Some((depth, i, closest_pt));
                }
                _ => {}
            }
        };

        for entry in self.tri_tree.locate_in_envelope_intersecting(&q) {
            eval_tri(entry.index);
        }
        for &i in &self.non_finite_tris {
            eval_tri(i);
        }
        Ok(best.map(|(depth, tri, pt)| (depth, tri, (pt[0], pt[1]))))
    }

    // py: backend/app/services/milling_program_check.py::_SetupSurface.nearest @ 8e6ddebb4cb6
    /// (the depth, the triangle, the point) of the deepest triangle piece between the heights low and high that is
    /// nearer to the path (``segments``: 2D segments) than ``radius``, else None. The depth is the smaller of the
    /// overlap across (radius less the distance) and the overlap up (the top of the piece less ``base``).
    pub fn nearest(&mut self, segments: &[Seg], low: f64, high: f64, radius: f64, base: f64, ignore: Option<&[bool]>)
        -> ScResult<Option<(f64, usize, Pt)>> {
        if !a2_trace()
            && !A2_OFF.load(std::sync::atomic::Ordering::Relaxed)
            && !A3_OFF.load(std::sync::atomic::Ordering::Relaxed)
        {
            let seg_boxes = SegmentBoxes::new(segments);
            return self.nearest_indexed(segments, &seg_boxes, low, high, radius, base, ignore);
        }
        if radius <= 0.0 {
            return Ok(None);
        }
        let entry = self._tree(low)?;
        let (tree, indices) = (&entry.0, &entry.1);
        let tree = match tree {
            Some(t) => t,
            None => return Ok(None),
        };
        let filter = |found: Vec<usize>, this: &Self| -> Vec<usize> {
            let found: Vec<usize> = found.into_iter().filter(|&i| this.high[i] > low && this.low[i] < high).collect();
            match ignore {
                Some(mask) => found.into_iter().filter(|&i| !mask[i]).collect(),
                None => found,
            }
        };
        let mut whole: Option<Geom> = None;
        let mut pair_inputs: Vec<usize> = vec![];
        let mut found: Vec<usize>;
        if segments.len() > WHOLE_PATH_SEGMENTS {
            // A long sweep: one query with the whole path, prepared, not one query for each segment (d2o#2060).
            let path = multi_segments(segments)?;
            // The box of the path, widened by the radius.
            let (x0, y0, x1, y1) = path.bounds()?;
            let bx = shapely::box_(x0 - radius, y0 - radius, x1 + radius, y1 + radius, true)?;
            found = np_unique(tree.query(&bx, None)?.into_iter().map(|i| indices[i]).collect());
            found = filter(found, self);
            if !found.is_empty() && !A2_OFF.load(std::sync::atomic::Ordering::Relaxed) {
                // A2 (Rust only): drop a triangle only when its box is more than radius + 1e-9 from the box of every
                // segment. A box gap is never more than the true distance, so each triangle that the prepared
                // dwithin keeps stays. The triangle box is the box of its three corners: the GEOS envelope of its
                // polygon, and never smaller than the envelope of an edge-on segment or point.
                let boxes = SegmentBoxes::new(segments);
                let limit = radius + 1e-9;
                let before = found.len() as u64;
                let mut dropped: Vec<usize> = vec![];
                found.retain(|&i| {
                    let t = &self.uv[i];
                    let b = [t[0][0].min(t[1][0]).min(t[2][0]), t[0][1].min(t[1][1]).min(t[2][1]),
                             t[0][0].max(t[1][0]).max(t[2][0]), t[0][1].max(t[1][1]).max(t[2][1])];
                    let keep = boxes.near(&b, limit);
                    if !keep {
                        dropped.push(i);
                    }
                    keep
                });
                if a2_trace() && !dropped.is_empty() {
                    let prepared = shapely::Prepared::new(&path)?;
                    let wrong = try_filter(dropped, |&i| prepared.dwithin(&self.geoms[i], radius))?.len() as u64;
                    NEAREST_BOX_COUNTS[2].fetch_add(wrong, std::sync::atomic::Ordering::Relaxed);
                }
                NEAREST_BOX_COUNTS[0].fetch_add(before, std::sync::atomic::Ordering::Relaxed);
                NEAREST_BOX_COUNTS[1].fetch_add(found.len() as u64, std::sync::atomic::Ordering::Relaxed);
                if !A3_OFF.load(std::sync::atomic::Ordering::Relaxed) {
                    // A3 (Rust only): drop a triangle only when the true distance proves it farther than the limit from
                    // every segment; the margin 1e-7 x the part size sends each near case to GEOS.
                    let limit3 = radius + (1e-7 * self._size).max(1e-9);
                    let mut dropped3: Vec<usize> = vec![];
                    found.retain(|&i| {
                        let t = &self.uv[i];
                        let b = [t[0][0].min(t[1][0]).min(t[2][0]), t[0][1].min(t[1][1]).min(t[2][1]),
                                 t[0][0].max(t[1][0]).max(t[2][0]), t[0][1].max(t[1][1]).max(t[2][1])];
                        let keep = !boxes.far(segments, t, &b, limit3);
                        if !keep {
                            dropped3.push(i);
                        }
                        keep
                    });
                    if a2_trace() && !dropped3.is_empty() {
                        let prepared = shapely::Prepared::new(&path)?;
                        let wrong = try_filter(dropped3, |&i| prepared.dwithin(&self.geoms[i], radius))?.len() as u64;
                        NEAREST_BOX_COUNTS[2].fetch_add(wrong, std::sync::atomic::Ordering::Relaxed);
                    }
                }
                NEAREST_BOX_COUNTS[3].fetch_add(found.len() as u64, std::sync::atomic::Ordering::Relaxed);
            }
            if !found.is_empty() {
                // shapely.prepare(whole): the prepared predicate, as Python calls it.
                let prepared = shapely::Prepared::new(&path)?;
                found = try_filter(found, |&i| prepared.dwithin(&self.geoms[i], radius))?;
            }
            if found.is_empty() {
                return Ok(None);
            }
            whole = Some(path);
        } else {
            let lines: Vec<Geometry> = segments.iter().map(|s| Geometry::line_string(&[pt(&s[0]), pt(&s[1])])).collect::<ScResult<_>>()?;
            let pairs = tree.query_many(&lines, Some(Predicate::DWithin(radius)))?;
            if pairs.is_empty() {
                return Ok(None);
            }
            found = np_unique(pairs.iter().map(|&(_, i)| indices[i]).collect());
            pair_inputs = pairs.iter().map(|&(i, _)| i).collect();
        }
        found = filter(found, self);
        if found.is_empty() {
            return Ok(None);
        }
        let points: Vec<[V2; 3]> = found.iter().map(|&i| self.uv[i]).collect();
        let heights: Vec<[f64; 3]> = found.iter().map(|&i| self.h[i]).collect();
        let (polygon, count) = clip_band(&points, &heights, low, high);
        let keep: Vec<usize> = (0..count.len()).filter(|&k| count[k] >= 2).collect();
        if keep.is_empty() {
            return Ok(None);
        }
        let found: Vec<usize> = keep.iter().map(|&k| found[k]).collect();
        let polygon: Vec<[V3; 5]> = keep.iter().map(|&k| polygon[k]).collect();
        let kept_counts: Vec<usize> = keep.iter().map(|&k| count[k]).collect();
        let geoms = band_geoms(&polygon, &kept_counts)?;
        let tops: Vec<f64> = polygon.iter().map(|ring| np_max(&ring.iter().map(|p| p[2]).collect::<Vec<_>>())).collect();
        let path = match whole {
            Some(p) => p,
            None => {
                let used = np_unique(pair_inputs);
                multi_segments(&used.iter().map(|&i| segments[i]).collect::<Vec<_>>())?
            }
        };
        let distances: Vec<f64> = geoms.iter().map(|g| g.distance(&path)).collect::<ScResult<_>>()?;
        let owners = &found;
        let depths: Vec<f64> = distances.iter().zip(&tops).map(|(d, t)| np_min(&[radius - d, t - base])).collect();
        let best = np_argmax(&depths);
        if distances[best] >= radius || depths[best] <= 0.0 {
            return Ok(None);
        }
        let point = shortest_line_start(&path, &geoms[best])?;
        Ok(Some((depths[best], owners[best], point)))
    }
}

// py: backend/app/services/milling_program_check.py::_arc_points @ 6cf302dace78
/// Sample an arc within ``ARC_CHORD_MM`` of its curve: the points after the start, (n, 3), in the move frame. A helix
/// keeps its height change.
pub fn _arc_points(start: &V3, mv: &Value, frame: &Frame) -> ScResult<Vec<V3>> {
    let end = v3_of(key(mv, "position")?)?;
    let centre = {
        let c = get(mv, "arc_center");
        if truthy(c) { v3_of(c)? } else { end }
    };
    let (a, b, c) = (loc(frame, start), loc(frame, &end), loc(frame, &centre));
    let r = py_hypot(a[0] - c[0], a[1] - c[1]);
    if r <= EPS {
        return Ok(vec![end]);
    }
    let (t0, t1) = ((a[1] - c[1]).atan2(a[0] - c[0]), (b[1] - c[1]).atan2(b[0] - c[0]));
    let direction = get(mv, "arc_direction");
    let mut clockwise = sc_py::py_lower(&if truthy(direction) { py_str(direction) } else { "ccw".to_string() }) == "cw";
    // G17 directions follow the projected part XY basis, which can differ from the tool-axis sign.
    let orientation = frame[0][0] * frame[1][1] - frame[0][1] * frame[1][0];
    if orientation < 0.0 {
        clockwise = !clockwise;
    }
    let tau = 2.0 * std::f64::consts::PI;
    let mut sweep = if clockwise { py_fmod(t0 - t1, tau) } else { py_fmod(t1 - t0, tau) };
    if sweep <= EPS {
        sweep = tau;
    }
    // A fixed angle can cut across an outside profile. The asin form avoids cancellation for a large radius.
    let chord_angle = 4.0 * (1.0f64.min(ARC_CHORD_MM / (2.0 * r))).sqrt().asin();
    let count = ((sweep / ARC_STEP_DEG.to_radians().min(chord_angle)).ceil() as i64).max(1);
    let sign = if clockwise { -1.0 } else { 1.0 };
    let mut out = Vec::with_capacity(count as usize);
    for step in 1..=count {
        let t = t0 + sign * sweep * step as f64 / count as f64;
        let local = [c[0] + r * t.cos(), c[1] + r * t.sin(), a[2] + (b[2] - a[2]) * step as f64 / count as f64];
        out.push(world(&local, frame));
    }
    Ok(out)
}

/// One sweep of ``sweeps`` / ``ball_sweeps``: runs of segments of one kind at one tip height.
#[derive(Clone, Debug)]
pub struct Sweep {
    pub key: (String, f64),
    pub kind: String,
    pub h: f64,
    /// ``ball_sweeps`` only: the highest tip of the band.
    pub h_clear: Option<f64>,
    pub coords: Vec<Seg>,
    /// ``shapely.linestrings(coords)``.
    pub segments: Vec<Geom>,
}

/// The moves with a position (no dwell), and all their points in the frame with the kind (rapid) of each segment.
fn sweep_points(path: &Value, frame: &Frame) -> ScResult<Option<(Vec<V3>, Vec<bool>)>> {
    let moves: Vec<&Value> = items_if_list(get(path, "moves"))
        .iter()
        .filter(|m| is_dict(m) && !py_eq(get(m, "type"), &json!("dwell")) && truthy(get(m, "position")))
        .collect();
    if moves.is_empty() {
        return Ok(None);
    }
    let mut points: Vec<V3> = vec![v3_of(key(moves[0], "position")?)?];
    let mut rapid: Vec<bool> = vec![];
    let mut previous = points[0];
    for mv in &moves[1..] {
        let kind = py_str(get(mv, "type"));
        let is_rapid = kind == "rapid" || kind == "retract";
        let chunk = if py_eq(get(mv, "type"), &json!("arc")) { _arc_points(&previous, mv, frame)? } else { vec![v3_of(key(mv, "position")?)?] };
        for _ in 0..chunk.len() {
            rapid.push(is_rapid);
        }
        previous = *chunk.last().unwrap_or(&previous);
        points.extend(chunk);
    }
    let local: Vec<V3> = points.iter().map(|p| loc(frame, p)).collect();
    Ok(Some((local, rapid)))
}

/// The segments of ``sweeps`` after the straight rapid rises: (start, stop, rapid) with the 1 µm end of a point.
fn sweep_segments(local: &[V3], rapid: &[bool]) -> (Vec<V3>, Vec<V3>, Vec<bool>, Vec<Seg>) {
    let mut starts = vec![];
    let mut stops = vec![];
    let mut kinds = vec![];
    for i in 0..local.len() - 1 {
        let (start, stop) = (local[i], local[i + 1]);
        // Straight up from where the tool is: through the room that it cut itself.
        // `np.hypot`: the C library hypot, the same as `f64::hypot` (not `py_hypot`).
        #[allow(clippy::disallowed_methods)] // numpy np.hypot is the C library hypot
        let up = rapid[i] && stop[2] > start[2] && (stop[0] - start[0]).hypot(stop[1] - start[1]) <= 1e-6;
        if !up {
            starts.push(start);
            stops.push(stop);
            kinds.push(rapid[i]);
        }
    }
    let pairs: Vec<Seg> = starts
        .iter()
        .zip(&stops)
        .map(|(a, b)| {
            // A point is a segment of 1 µm: GEOS measures distances to it as to the point.
            // `np.hypot`: the C library hypot (`f64::hypot`).
            #[allow(clippy::disallowed_methods)] // numpy np.hypot is the C library hypot
            let short = (b[0] - a[0]).hypot(b[1] - a[1]) <= 1e-6;
            [[a[0], a[1]], [if short { b[0] + 1e-6 } else { b[0] }, b[1]]]
        })
        .collect();
    (starts, stops, kinds, pairs)
}

/// The run bounds of ``sweeps``: a new run where the kind or the key changes.
fn sweep_runs(rapid: &[bool], keys: &[f64]) -> Vec<(usize, usize)> {
    let mut bounds = vec![0usize];
    for i in 1..keys.len() {
        if rapid[i] != rapid[i - 1] || keys[i] != keys[i - 1] {
            bounds.push(i);
        }
    }
    bounds.push(keys.len());
    bounds.windows(2).map(|w| (w[0], w[1])).collect()
}

fn finish_sweeps(result: Vec<(Sweep, Vec<Vec<Seg>>)>, build_geoms: bool) -> ScResult<Vec<Sweep>> {
    result
        .into_iter()
        .map(|(mut sweep, parts)| {
            sweep.coords = parts.into_iter().flatten().collect();
            if build_geoms {
                sweep.segments = sweep.coords.iter().map(seg_line).collect::<ScResult<_>>()?;
            }
            Ok(sweep)
        })
        .collect()
}

fn sweeps_inner(path: &Value, frame: &Frame, build_geoms: bool) -> ScResult<Vec<Sweep>> {
    let (local, rapid) = match sweep_points(path, frame)? {
        Some(v) => v,
        None => return Ok(vec![]),
    };
    let first = local[0];
    let h0 = py_round(first[2], 4);
    let mut result: Vec<(Sweep, Vec<Vec<Seg>>)> = vec![(
        Sweep { key: ("rapid".into(), h0), kind: "rapid".into(), h: h0, h_clear: None, coords: vec![], segments: vec![] },
        vec![vec![[[first[0], first[1]], [first[0] + 1e-6, first[1]]]]],
    )];
    if local.len() > 1 {
        let (starts, stops, kinds, pairs) = sweep_segments(&local, &rapid);
        // `np.round(heights, 4)`: numpy rounding, not the Python `round`.
        let keys: Vec<f64> = starts.iter().zip(&stops).map(|(a, b)| sc_np::np_round(a[2].min(b[2]), 4)).collect();
        for (low, high) in sweep_runs(&kinds, &keys) {
            if high <= low {
                continue;
            }
            let kind = if kinds[low] { "rapid" } else { "cut" };
            let k = (kind.to_string(), keys[low]);
            let last = result.last_mut().unwrap();
            if last.0.key == k {
                last.1.push(pairs[low..high].to_vec());
            } else {
                result.push((
                    Sweep { key: k, kind: kind.into(), h: keys[low], h_clear: None, coords: vec![], segments: vec![] },
                    vec![pairs[low..high].to_vec()],
                ));
            }
        }
    }
    finish_sweeps(result, build_geoms)
}

// py: backend/app/services/milling_program_check.py::sweeps @ 42dcc441db02
/// The moves of one toolpath as sweeps: runs of segments of one kind (cut or rapid) at one tip height (the lowest
/// point of each segment). The tool comes down to the first position from above.
pub fn sweeps(path: &Value, frame: &Frame) -> ScResult<Vec<Sweep>> {
    sweeps_inner(path, frame, true)
}

fn ball_sweeps_inner(path: &Value, frame: &Frame, build_geoms: bool) -> ScResult<Vec<Sweep>> {
    let (local, rapid) = match sweep_points(path, frame)? {
        Some(v) => v,
        None => return Ok(vec![]),
    };
    let first = local[0];
    let h0 = py_round(first[2], 4);
    let mut result: Vec<(Sweep, Vec<Vec<Seg>>)> = vec![(
        Sweep { key: ("rapid".into(), h0), kind: "rapid".into(), h: h0, h_clear: Some(h0), coords: vec![], segments: vec![] },
        vec![vec![[[first[0], first[1]], [first[0] + 1e-6, first[1]]]]],
    )];
    if local.len() > 1 {
        let (starts, stops, kinds, pairs) = sweep_segments(&local, &rapid);
        let lows: Vec<f64> = starts.iter().zip(&stops).map(|(a, b)| a[2].min(b[2])).collect();
        let highs: Vec<f64> = starts.iter().zip(&stops).map(|(a, b)| a[2].max(b[2])).collect();
        let keys: Vec<f64> = lows
            .iter()
            .zip(&kinds)
            .map(|(l, r)| if *r { sc_np::np_round(*l, 4) } else { (l / BALL_BAND_MM).floor() * BALL_BAND_MM })
            .collect();
        for (low, high) in sweep_runs(&kinds, &keys) {
            if high <= low {
                continue;
            }
            let kind = if kinds[low] { "rapid" } else { "cut" };
            let k = (kind.to_string(), keys[low]);
            // The lowest tip of the band: the shank and the holder are never checked above where they are.
            let floor = np_min(&lows[low..high]);
            let top = np_max(&highs[low..high]);
            let last = result.last_mut().unwrap();
            if last.0.key == k {
                last.1.push(pairs[low..high].to_vec());
                last.0.h = last.0.h.min(floor);
                last.0.h_clear = Some(last.0.h_clear.unwrap().max(top));
            } else {
                result.push((
                    Sweep { key: k, kind: kind.into(), h: floor, h_clear: Some(top), coords: vec![], segments: vec![] },
                    vec![pairs[low..high].to_vec()],
                ));
            }
        }
    }
    finish_sweeps(result, build_geoms)
}

// py: backend/app/services/milling_program_check.py::ball_sweeps @ 995efdfea1c1
/// The moves of a ball end mill path as sweeps (d2o#2123 follow-up): the cuts go in height bands of
/// ``BALL_BAND_MM``. ``h`` is the lowest tip of the band and ``h_clear`` the highest tip.
pub fn ball_sweeps(path: &Value, frame: &Frame) -> ScResult<Vec<Sweep>> {
    ball_sweeps_inner(path, frame, true)
}

/// A dict keyed by a float (Python ``dict[float, ...]``), in insertion order.
#[derive(Clone, Debug, Default)]
pub struct FloatMap<T> {
    pub items: Vec<(f64, T)>,
}

impl<T> FloatMap<T> {
    pub fn setdefault(&mut self, k: f64, default: impl FnOnce() -> T) -> &mut T {
        let at = match self.items.iter().position(|(key, _)| *key == k) {
            Some(i) => i,
            None => {
                self.items.push((k, default()));
                self.items.len() - 1
            }
        };
        &mut self.items[at].1
    }
    pub fn is_empty(&self) -> bool {
        self.items.is_empty()
    }
}

/// The ball centres of the ball end mill paths by ball radius (world).
pub type BallCentres = FloatMap<Vec<Vec<V3>>>;

/// The (start, end) triangle range of a mesh face dict.
fn face_range(face: &Value) -> ScResult<(usize, usize)> {
    Ok((usize_of(key(face, "start")?)?, usize_of(key(face, "end")?)?))
}

/// The ids of the face check rows made by one of ``by``.
fn made_ids(face_rows: Option<&[Value]>, by: &[&str]) -> IndexSet<String> {
    face_rows
        .unwrap_or(&[])
        .iter()
        .filter(|row| by.iter().any(|b| py_eq(get(row, "by"), &json!(b))) && py_eq(get(row, "status"), &json!("made")))
        .map(|row| py_str(get(row, "id")))
        .collect()
}

/// The faces that the left sort keeps: sorted by the points, most first (stable), the first 20.
fn sorted_left(by_face: &IndexMap<String, i64>) -> Value {
    let mut items: Vec<(&String, &i64)> = by_face.iter().collect();
    items.sort_by(|a, b| b.1.cmp(a.1));
    Value::Array(items.into_iter().take(20).map(|(f, c)| json!({"face": f, "points": c})).collect())
}

// py: backend/app/services/milling_program_check.py::_ball_left @ 664431030157
/// The 3D surface faces (face check rows ``by: "surface"``) against the ball centres of the ball end mill paths
/// (d2o#2123 follow-up): each face point is within ``LEFT_MM`` of a ball, or within ``CORNER_RATIO`` × the ball radius
/// at an inside corner that the ball rounds. The result goes into ``left`` (the dict of ``_left_material``).
pub fn _ball_left(left: Option<&mut Value>, vertices: &[V3], triangles: &[[usize; 3]], mesh_faces: &[Value],
                  matched: &IndexMap<usize, String>, face_rows: Option<&[Value]>, ball_centres: &BallCentres) -> ScResult<()> {
    let left = match left {
        Some(l) => l,
        None => return Ok(()),
    };
    let made = made_ids(face_rows, &["surface"]);
    let faces: Vec<(usize, &Value)> =
        mesh_faces.iter().enumerate().filter(|(i, _)| matched.get(i).map_or(false, |m| made.contains(m))).collect();
    if faces.is_empty() {
        return Ok(());
    }
    let mut points: Vec<V3> = vec![];
    let mut owners: Vec<String> = vec![];
    for (index, face) in &faces {
        let (start, end) = face_range(face)?;
        let corners: Vec<[V3; 3]> = triangles[start..end].iter().map(|t| [vertices[t[0]], vertices[t[1]], vertices[t[2]]]).collect();
        // The corners and the centre of each triangle (the mesh is within ``MESH_MM`` of the face).
        let mut sample: Vec<V3> = corners.iter().flat_map(|c| c.iter().cloned()).collect();
        sample.extend(corners.iter().map(|c| [0, 1, 2].map(|k| (c[0][k] + c[1][k] + c[2][k]) / 3.0)));
        for _ in 0..sample.len() {
            owners.push(matched[index].clone());
        }
        points.extend(sample);
    }
    let mut reached = vec![false; points.len()];
    let mut corner = vec![false; points.len()];
    for (radius, groups) in &ball_centres.items {
        let centres: Vec<V3> = groups.iter().filter(|g| !g.is_empty()).flatten().cloned().collect();
        let gap = crate::milling_ball_path::ball_coverage(&points, &centres, *radius);
        for i in 0..points.len() {
            reached[i] |= gap[i] <= LEFT_MM;
            corner[i] |= gap[i] <= CORNER_RATIO * radius;
        }
    }
    let corners: Vec<bool> = (0..points.len()).map(|i| !reached[i] && corner[i]).collect();
    let stays: Vec<bool> = (0..points.len()).map(|i| !reached[i] && !corner[i]).collect();
    let mut by_face: IndexMap<String, i64> = IndexMap::new();
    for i in 0..points.len() {
        if stays[i] {
            *by_face.entry(owners[i].clone()).or_insert(0) += 1;
        }
    }
    let corner_count = corners.iter().filter(|&&c| c).count() as i64;
    let stay_count = stays.iter().filter(|&&c| c).count() as i64;
    left["ball"] = json!({"faces": faces.len(), "points": points.len(), "corner_points": corner_count, "left_points": stay_count});
    left["points"] = json!(py_int_of(or(get(left, "points"), &json!(0)))? + points.len() as i64);
    left["corner_points"] = json!(py_int_of(or(get(left, "corner_points"), &json!(0)))? + corner_count);
    if stay_count > 0 {
        let mut merged: IndexMap<String, i64> = IndexMap::new();
        for item in as_list(get(left, "left")) {
            merged.insert(py_str(key(item, "face")?), py_int_of(key(item, "points")?)?);
        }
        for (face, count) in &by_face {
            *merged.entry(face.clone()).or_insert(0) += count;
        }
        left["left"] = sorted_left(&merged);
        left["left_points"] = json!(py_int_of(or(get(left, "left_points"), &json!(0)))? + stay_count);
        if !truthy(get(left, "first")) {
            let first = points[stays.iter().position(|&s| s).unwrap()];
            left["first"] = json!([r3(first[0]), r3(first[1]), r3(first[2])]);
        }
    }
    Ok(())
}

// py: backend/app/services/milling_program_check.py::turned_envelope @ 89ca08c51603
/// Points of the turned shape of a part milled after turning: at each place along the turning axis, the largest
/// radius of the part there, turned round the axis (rims and end faces as discs) (#1694 route 6).
pub fn turned_envelope(vertices: &[V3], axis: &str, centre: &[f64], step: f64) -> ScResult<Vec<V3>> {
    let index = "xyz"
        .find(&sc_py::py_lower(axis))
        .ok_or_else(|| ScError::value_error("substring not found"))?;
    let others: Vec<usize> = (0..3).filter(|&i| i != index).collect();
    let t: Vec<f64> = vertices.iter().map(|v| v[index]).collect();
    // `np.hypot`: the C library hypot (`f64::hypot`).
    #[allow(clippy::disallowed_methods)] // numpy np.hypot is the C library hypot
    let radial: Vec<f64> =
        vertices.iter().map(|v| (v[others[0]] - centre[others[0]]).hypot(v[others[1]] - centre[others[1]])).collect();
    if t.is_empty() {
        return Ok(vec![]);
    }
    let (t_min, t_max) = (np_min(&t), np_max(&t));
    let mut edges = np_arange(t_min, t_max + step, step);
    if edges.len() < 2 {
        edges = vec![t_min, t_max + step];
    }
    let nbins = edges.len() - 1;
    let mut radius = vec![0.0; nbins];
    for (value, r) in t.iter().zip(&radial) {
        // ``np.searchsorted(edges, t, side="right") - 1``, clipped to the bins.
        let position = edges.partition_point(|&e| e <= *value) as i64 - 1;
        let bin = position.clamp(0, nbins as i64 - 1) as usize;
        radius[bin] = np_max(&[radius[bin], *r]);
    }
    for i in 0..radius.len() {
        if radius[i] <= 0.0 {
            radius[i] = radius[i.saturating_sub(1)].max(radius[(i + 1).min(radius.len() - 1)]);
        }
    }
    let mut points: Vec<V3> = vec![];
    let tau = 2.0 * std::f64::consts::PI;
    let mut rings = |position: f64, outer: f64, inner: f64, points: &mut Vec<V3>| {
        for ring in np_arange(outer, inner - step / 2.0, -step) {
            let ring = ring.max(0.0);
            let count = ((tau * ring.max(step) / step).ceil() as i64).max(6) as usize;
            for k in 0..count {
                let angle = tau * k as f64 / count as f64;
                let mut disc = [0.0; 3];
                disc[index] = position;
                disc[others[0]] = centre[others[0]] + ring * angle.cos();
                disc[others[1]] = centre[others[1]] + ring * angle.sin();
                points.push(disc);
            }
        }
    };
    for (i, &r) in radius.iter().enumerate() {
        // The rim at both ends of each bin: the round side of the shape.
        rings(edges[i], r, r, &mut points);
        rings(edges[i + 1], r, r, &mut points);
        // A face where the radius changes (a shoulder) and at both ends: filled from the smaller radius out.
        let before = if i > 0 { radius[i - 1] } else { 0.0 };
        if (r - before).abs() > step / 2.0 {
            rings(edges[i], r.max(before), r.min(before), &mut points);
        }
    }
    rings(*edges.last().unwrap(), *radius.last().unwrap(), 0.0, &mut points);
    Ok(points)
}

/// The cells of one segment window of ``_Stock``: rows r0..r1, columns c0..c1, and the mask of the cells in reach.
#[derive(Clone, Debug)]
pub struct Window {
    pub r0: usize,
    pub r1: usize,
    pub c0: usize,
    pub c1: usize,
    pub mask: Vec<bool>,
}

/// The cache key of ``_Stock._windows``: (radius, coords bytes).
type WindowKey = (u64, Vec<u64>);

/// The stock of one setup as the height of its top in a grid of the setup plane: the stock box, less the columns
/// that the cuts of the setup cleared. A cell is at most ``GRID_MAX_MM`` and at least ``GRID_MIN_MM``.
pub struct _Stock {
    pub top: Option<f64>,
    pub bottom: f64,
    pub cell: f64,
    pub origin: V2,
    /// The grid, rows × columns.
    pub height: Vec<f64>,
    pub shape: [usize; 2],
    pub _window_cache: IndexMap<WindowKey, (Rc<Vec<Window>>, usize)>,
    pub _window_cache_bytes: usize,
}

impl _Stock {
    // py: backend/app/services/milling_program_check.py::_Stock.__init__ @ 19d22504939a
    pub fn __init__(box_: Option<&Value>, frame: &Frame, envelope: Option<&[V3]>, spacing: f64) -> ScResult<_Stock> {
        let mut stock = _Stock {
            top: None,
            bottom: 0.0,
            cell: 0.0,
            origin: [0.0, 0.0],
            height: vec![],
            shape: [0, 0],
            _window_cache: IndexMap::new(),
            _window_cache_bytes: 0,
        };
        let box_ = match box_ {
            Some(b) if truthy(b) => b,
            _ => return Ok(stock),
        };
        let mut corners: Vec<V3> = vec![];
        for x in ["min", "max"] {
            for y in ["min", "max"] {
                for z in ["min", "max"] {
                    let p = [
                        py_float(key(box_, &format!("x_{x}"))?)?,
                        py_float(key(box_, &format!("y_{y}"))?)?,
                        py_float(key(box_, &format!("z_{z}"))?)?,
                    ];
                    corners.push(loc(frame, &p));
                }
            }
        }
        let low = [np_min(&corners.iter().map(|c| c[0]).collect::<Vec<_>>()), np_min(&corners.iter().map(|c| c[1]).collect::<Vec<_>>())];
        let high = [np_max(&corners.iter().map(|c| c[0]).collect::<Vec<_>>()), np_max(&corners.iter().map(|c| c[1]).collect::<Vec<_>>())];
        let zs: Vec<f64> = corners.iter().map(|c| c[2]).collect();
        stock.top = Some(np_max(&zs));
        stock.bottom = np_min(&zs);
        stock.cell = ((high[0] - low[0]).max(high[1] - low[1]) / GRID_CELLS).max(GRID_MIN_MM).min(GRID_MAX_MM);
        stock.origin = low;
        let counts = [
            (((high[0] - low[0]) / stock.cell).ceil() as i64).max(1) as usize,
            (((high[1] - low[1]) / stock.cell).ceil() as i64).max(1) as usize,
        ];
        stock.shape = counts;
        stock.height = vec![stock.top.unwrap(); counts[0] * counts[1]];
        if let Some(envelope) = envelope.filter(|e| !e.is_empty()) {
            // The turned shape: the top of each cell is the highest envelope point over it; a cell with no point has no
            // stock.
            stock.height = vec![stock.bottom; counts[0] * counts[1]];
            for p in envelope {
                let l = loc(frame, p);
                let (ci, cj) = (((l[0] - low[0]) / stock.cell).floor() as i64, ((l[1] - low[1]) / stock.cell).floor() as i64);
                if ci >= 0 && cj >= 0 && (ci as usize) < counts[0] && (cj as usize) < counts[1] {
                    let at = ci as usize * counts[1] + cj as usize;
                    stock.height[at] = np_max(&[stock.height[at], l[2]]);
                }
            }
            // Each cell takes the highest point within ``spacing`` (a square maximum filter, one axis at a time).
            let reach = if spacing > 0.0 { (spacing / stock.cell).ceil() as usize } else { 0 };
            for axis in 0..2 {
                let mut grown = stock.height.clone();
                let n = counts[axis];
                for shift in 1..=reach {
                    if shift >= n {
                        break;
                    }
                    for i in 0..counts[0] {
                        for j in 0..counts[1] {
                            let along = if axis == 0 { i } else { j };
                            let at = i * counts[1] + j;
                            let other = |k: usize| if axis == 0 { k * counts[1] + j } else { i * counts[1] + k };
                            if along >= shift {
                                grown[at] = np_max(&[grown[at], stock.height[other(along - shift)]]);
                            }
                        }
                    }
                    for i in 0..counts[0] {
                        for j in 0..counts[1] {
                            let along = if axis == 0 { i } else { j };
                            let at = i * counts[1] + j;
                            let other = |k: usize| if axis == 0 { k * counts[1] + j } else { i * counts[1] + k };
                            if along + shift < n {
                                grown[at] = np_max(&[grown[at], stock.height[other(along + shift)]]);
                            }
                        }
                    }
                }
                stock.height = grown;
            }
            stock.top = Some(np_max(&stock.height));
        }
        Ok(stock)
    }

    // py: backend/app/services/milling_program_check.py::_Stock._windows @ 343eeecf2a69
    /// Reuse the exact windows and masks of repeated paths at different heights.
    pub fn _windows(&mut self, coords: &[Seg], radius: f64) -> Rc<Vec<Window>> {
        let bytes: Vec<u64> = coords.iter().flat_map(|s| [s[0][0], s[0][1], s[1][0], s[1][1]]).map(f64::to_bits).collect();
        let k: WindowKey = (radius.to_bits(), bytes);
        if let Some((cached, size)) = self._window_cache.shift_remove(&k) {
            self._window_cache.insert(k, (cached.clone(), size));
            return cached;
        }
        let windows = self._uncached_windows(coords, radius);
        let mut size = coords.len() * 4 * 8;
        for window in &windows {
            size += window.mask.len() + 256;
        }
        let windows = Rc::new(windows);
        if size <= GRID_WINDOW_CACHE_BYTES {
            while !self._window_cache.is_empty() && self._window_cache_bytes + size > GRID_WINDOW_CACHE_BYTES {
                if let Some((_, (_, removed))) = self._window_cache.shift_remove_index(0) {
                    self._window_cache_bytes -= removed;
                }
            }
            self._window_cache.insert(k, (windows.clone(), size));
            self._window_cache_bytes += size;
        }
        windows
    }

    // py: backend/app/services/milling_program_check.py::_Stock._uncached_windows @ 644c4fb03ab9
    /// For each segment: (cell slices, mask of the cells whose centre is within ``radius`` of it).
    pub fn _uncached_windows(&self, coords: &[Seg], radius: f64) -> Vec<Window> {
        let size = [self.shape[0] as i64, self.shape[1] as i64];
        let mut out = vec![];
        for s in coords {
            let ([ax, ay], [bx, by]) = (s[0], s[1]);
            let lo = [
                (((ax.min(bx) - radius - self.origin[0]) / self.cell).floor() as i64).clamp(0, size[0]),
                (((ay.min(by) - radius - self.origin[1]) / self.cell).floor() as i64).clamp(0, size[1]),
            ];
            let hi = [
                (((ax.max(bx) + radius - self.origin[0]) / self.cell).ceil() as i64).clamp(0, size[0]),
                (((ay.max(by) + radius - self.origin[1]) / self.cell).ceil() as i64).clamp(0, size[1]),
            ];
            if hi[0] <= lo[0] || hi[1] <= lo[1] {
                continue;
            }
            let (du, dv) = (bx - ax, by - ay);
            let length = du * du + dv * dv;
            let use_sq = radius.is_finite() && radius >= 0.0 && radius < 1e150;
            let r2 = radius * radius;
            let mut mask = Vec::with_capacity(((hi[0] - lo[0]) * (hi[1] - lo[1])) as usize);
            for i in lo[0]..hi[0] {
                let u = self.origin[0] + (i as f64 + 0.5) * self.cell;
                for j in lo[1]..hi[1] {
                    let v = self.origin[1] + (j as f64 + 0.5) * self.cell;
                    let (pu, pv) = (u - ax, v - ay);
                    let along = if length > EPS { ((pu * du + pv * dv) / length).clamp(0.0, 1.0) } else { 0.0 };
                    let ex = pu - along * du;
                    let ey = pv - along * dv;
                    let inside = if use_sq {
                        ex * ex + ey * ey <= r2
                    } else {
                        ex.hypot(ey) <= radius
                    };
                    mask.push(inside);
                }
            }
            out.push(Window { r0: lo[0] as usize, r1: hi[0] as usize, c0: lo[1] as usize, c1: hi[1] as usize, mask });
        }
        out
    }

    // py: backend/app/services/milling_program_check.py::_Stock.clear @ 55105976b3ca
    pub fn clear(&mut self, h: f64, coords: &[Seg], radius: f64) {
        if self.top.is_none() {
            return;
        }
        let columns = self.shape[1];
        for window in self._windows(coords, radius).iter() {
            let width = window.c1 - window.c0;
            for i in window.r0..window.r1 {
                for j in window.c0..window.c1 {
                    if window.mask[(i - window.r0) * width + (j - window.c0)] {
                        let at = i * columns + j;
                        self.height[at] = np_min(&[self.height[at], h]);
                    }
                }
            }
        }
    }

    // py: backend/app/services/milling_program_check.py::_Stock.left @ ad4dfe4214fc
    /// (the area in mm², a point) of the stock higher than ``height`` within ``radius`` of the segments; None when
    /// there is none. A cell counts when its centre is a cell inside the radius (the grid step is not stock).
    pub fn left(&mut self, coords: &[Seg], radius: f64, height: f64) -> Option<(f64, V2)> {
        let top = self.top?;
        if height >= top - TOUCH_MM {
            return None;
        }
        // A column cleared down to the stock bottom has no stock left in it.
        let limit = height.max(self.bottom) + TOUCH_MM;
        let (mut count, mut place): (i64, Option<V2>) = (0, None);
        let columns = self.shape[1];
        let cell = self.cell;
        for window in self._windows(coords, radius - cell).iter() {
            let width = window.c1 - window.c0;
            for i in window.r0..window.r1 {
                for j in window.c0..window.c1 {
                    if window.mask[(i - window.r0) * width + (j - window.c0)] && self.height[i * columns + j] > limit {
                        count += 1;
                        if place.is_none() {
                            place = Some([self.origin[0] + (i as f64 + 0.5) * cell, self.origin[1] + (j as f64 + 0.5) * cell]);
                        }
                    }
                }
            }
        }
        if count == 0 {
            None
        } else {
            Some((count as f64 * cell * cell, place.unwrap()))
        }
    }
}

/// The ``surfaces`` dict of ``check_program``: the setup surfaces of one mesh by tool axis, and under "drop" the drop
/// surfaces of the ball end mill paths by tool axis.
#[derive(Default)]
pub struct SurfaceCache {
    pub drop: Vec<(Vec<f64>, Rc<crate::milling_ball_path::DropSurface>)>,
    pub setups: Vec<(Vec<f64>, Rc<RefCell<_SetupSurface>>)>,
}

/// The keyword arguments of ``check_program`` (with the Python defaults in ``Default``).
pub struct CheckArgs<'a> {
    pub records: &'a IndexMap<String, Value>,
    pub stock_box: Option<&'a Value>,
    pub round_stock: bool,
    pub turn_axis: Option<&'a str>,
    pub record_faces: Option<&'a [Value]>,
    pub face_rows: Option<&'a [Value]>,
    pub frame_offset: [f64; 3],
    pub complete: bool,
    pub mesh: Option<&'a PartMesh>,
    pub surfaces: Option<&'a mut SurfaceCache>,
    pub below_top_only: bool,
    pub cutter_below_top: bool,
}

impl<'a> CheckArgs<'a> {
    pub fn new(records: &'a IndexMap<String, Value>, stock_box: Option<&'a Value>) -> Self {
        CheckArgs {
            records,
            stock_box,
            round_stock: false,
            turn_axis: None,
            record_faces: None,
            face_rows: None,
            frame_offset: [0.0, 0.0, 0.0],
            complete: true,
            mesh: None,
            surfaces: None,
            below_top_only: false,
            cutter_below_top: false,
        }
    }
}

/// A cut footprint (the tip height, the cutter radius, the segments).
pub type Footprint = (f64, f64, Vec<Seg>);

fn axis_of(value: &Value) -> ScResult<Vec<f64>> {
    // A dict gives no items: setup_frame then raises the ValueError of an empty argmax (Python: float(key)), no stop.
    items_if_list(value).iter().map(py_float).collect()
}

fn ext_ball_gouges(drop: &crate::milling_ball_path::DropSurface, moves: &[Value], frame: &Frame, radius: f64, limit: f64) -> ScResult<Vec<Value>> {
    crate::milling_ball_path::gouges(drop, moves, frame, radius, limit)
}

// py: backend/app/services/milling_program_check.py::check_program @ 6399327703e0
/// The checks ``stock_vs_step`` and ``collisions`` of one part's program.
///
/// ``part``: the part solid in the frame of the moves; ``setups``: ``[{"axis": tool axis, "toolpaths": [...]}]`` in the
/// order of machining; ``records``: the tool assembly records by id; ``record_faces`` and ``face_rows``: the part record
/// faces and the face check rows; ``complete``: every step has its toolpath; ``mesh``: the ``part_mesh`` of ``part``;
/// ``surfaces``: keeps the setup surfaces of that mesh by tool axis; ``below_top_only`` and ``cutter_below_top``: the
/// part check of the price program (d2o#2060).
pub fn check_program(part: &CqShape, setups: &[Value], mut args: CheckArgs) -> ScResult<Value> {
    let started = MonotonicTimer::now();
    let owned_mesh;
    let (vertices, triangles, mesh_faces) = match args.mesh {
        Some(m) => (&m.0, &m.1, &m.2),
        None => {
            owned_mesh = part_mesh(part, MESH_MM, None)?;
            (&owned_mesh.0, &owned_mesh.1, &owned_mesh.2)
        }
    };
    let (gouge_limit, touch_limit) = (GOUGE_MM + MESH_MM, TOUCH_MM + MESH_MM);
    let matched = match_faces(mesh_faces, args.record_faces.unwrap_or(&[]), &args.frame_offset)?;
    let mut face_of = vec![0usize; triangles.len()];
    for (index, face) in mesh_faces.iter().enumerate() {
        let (start, end) = face_range(face)?;
        for slot in &mut face_of[start.min(triangles.len())..end.min(triangles.len())] {
            *slot = index;
        }
    }
    let place = |frame: &Frame, u: f64, v: f64, h: f64| -> Value {
        let p = world(&[u, v, h], frame);
        json!([r3(p[0]), r3(p[1]), r3(p[2])])
    };
    let (mut gouges, mut hits, mut unsupported, mut assumed): (Vec<Value>, Vec<Value>, Vec<String>, Vec<String>) = (vec![], vec![], vec![], vec![]);
    // The drop surfaces of the ball end mill paths by tool axis, and the ball centres of each ball radius (world).
    let mut local_cache = SurfaceCache::default();
    let keep_surfaces = args.surfaces.is_some();
    let cache: &mut SurfaceCache = match args.surfaces.as_mut() {
        Some(c) => c,
        None => &mut local_cache,
    };
    let mut ball_centres: BallCentres = FloatMap::default();
    let mut timing: IndexMap<&str, f64> = IndexMap::new();
    timing.insert("mesh", started.elapsed().as_secs_f64());
    timing.insert("part", 0.0);
    timing.insert("stock", 0.0);
    timing.insert("left", 0.0);
    let mut footprints: Vec<Vec<Footprint>> = vec![];
    let mut frames: Vec<Frame> = vec![];
    let (mut envelope, mut spacing): (Option<Vec<V3>>, f64) = (None, 0.0);
    if let (true, Some(turn_axis), Some(stock_box)) = (args.round_stock, args.turn_axis, args.stock_box) {
        if !turn_axis.is_empty() && "xyz".contains(&sc_py::py_lower(turn_axis)) && truthy(stock_box) && !vertices.is_empty() {
            // The axis passes through the centre of the round stock box.
            let mut centre = vec![];
            let mut spans = vec![];
            for k in ["x", "y", "z"] {
                let (lo, hi) = (py_float(key(stock_box, &format!("{k}_min"))?)?, py_float(key(stock_box, &format!("{k}_max"))?)?);
                centre.push((lo + hi) / 2.0);
                spans.push(hi - lo);
            }
            let span = np_max(&spans);
            spacing = (span / 300.0).max(0.1).min(0.5);
            envelope = Some(turned_envelope(vertices, turn_axis, &centre, spacing)?);
        }
    }
    for (setup_index, setup) in setups.iter().enumerate().map(|(i, s)| (i + 1, s)) {
        let axis = axis_of(key(setup, "axis")?)?;
        let frame = setup_frame(&axis)?;
        frames.push(frame);
        let skey: Vec<f64> = axis.iter().map(|v| py_round(*v, 6)).collect();
        let found_surface = if keep_surfaces { cache.setups.iter().find(|(k, _)| *k == skey).map(|(_, s)| s.clone()) } else { None };
        let surface = match found_surface {
            Some(s) => s,
            None => {
                let s = Rc::new(RefCell::new(_SetupSurface::__init__(vertices, triangles, &frame)?));
                if keep_surfaces {
                    cache.setups.push((skey.clone(), s.clone()));
                }
                s
            }
        };
        // After turning, the stock is the turned shape (``turned_envelope``); a setup starts from the material that
        // the earlier setups left (``start_box``, d2o#2128), else from the stock box.
        let start_box = get(setup, "start_box");
        let stock_source = if truthy(start_box) { Some(start_box) } else { args.stock_box };
        let mut stock = _Stock::__init__(stock_source, &frame, envelope.as_deref(), spacing)?;
        let mut cuts: Vec<Footprint> = vec![];
        for path in as_list(get(setup, "toolpaths")) {
            let tool = {
                let t = get(path, "tool");
                if truthy(t) { t.clone() } else { json!({}) }
            };
            let name = {
                let n = or(get(&tool, "catalog_id"), get(&tool, "label"));
                if truthy(n) { py_str(n) } else { "a tool".to_string() }
            };
            let is_tap = py_eq(get(&tool, "tool_type"), &json!("tap"));
            let is_drill = py_eq(get(&tool, "tool_type"), &json!("drill"));
            let is_thread_mill = py_eq(get(&tool, "tool_type"), &json!("thread_mill"));
            let record_key = {
                let c = get(&tool, "catalog_id");
                if truthy(c) { py_str(c) } else { String::new() }
            };
            let tapping = if is_tap { Some(get(path, "tapping")) } else { None };
            let (profile, missing) = match tool_profile(&tool, args.records.get(&record_key), tapping) {
                Ok(v) => v,
                Err(error) if is_value_error(&error) => {
                    let operation = get(path, "operation");
                    let operation = if truthy(operation) { py_str(operation) } else { "a step".to_string() };
                    unsupported.push(format!("Setup {setup_index}, {operation}: {}", error.message()));
                    continue;
                }
                Err(error) => return Err(error),
            };
            for item in missing {
                if !assumed.contains(&item) {
                    assumed.push(item);
                }
            }
            let cutter_radii: Vec<f64> = profile.iter().filter(|p| p.4 == "cutter").map(|p| p.3).collect();
            if cutter_radii.is_empty() {
                return Err(ScError::value_error("max() arg is an empty sequence"));
            }
            let cutter = np_max(&cutter_radii);
            // The cutter clears the column at its full radius above the point, the cone or the arc that is narrower.
            let cone = match profile.iter().find(|p| p.4 == "cutter" && p.2.min(p.3) >= cutter - EPS) {
                Some(p) => p.0,
                None => {
                    if profile[0].2 < profile[0].3 - EPS { profile[0].1 } else { 0.0 }
                }
            };
            let tap = if is_tap && truthy(get(path, "tapping")) { Some(get(path, "tapping")) } else { None };
            let thread_mill_meta = if is_thread_mill && truthy(get(path, "thread_milling")) {
                Some(get(path, "thread_milling"))
            } else {
                None
            };
            let (thread_faces, tap_span, tap_clearance_r) = match (tap, thread_mill_meta) {
                (Some(tap), _) => {
                    let (faces, span, r) = surface.borrow()._thread_region(mesh_faces, &frame, path, tap, Some(2.0 * cutter))?;
                    (Some(faces), Some(span), r)
                }
                (None, Some(tm)) => {
                    let entry_mm = _number(get(tm, "entry_mm")).unwrap_or(0.0);
                    let depth_mm = _number(get(tm, "depth_mm")).unwrap_or(0.0);
                    let exit_mm = _number(get(tm, "exit_mm")).unwrap_or(entry_mm - depth_mm);
                    let major_mm = _number(get(tm, "major_dia_mm")).or_else(|| {
                        crate::milling_tapping::thread_size(&json!({
                            "size": get(tm, "spec"),
                            "pitch": get(tm, "pitch_mm"),
                        }))
                        .0
                    });
                    let region_spec = json!({
                        "entry_mm": num_f(entry_mm),
                        "exit_mm": num_f(exit_mm),
                        "pilot_mm": get(tm, "pilot_mm").clone(),
                        "pitch_mm": get(tm, "pitch_mm").clone(),
                    });
                    let (faces, span, r) = surface.borrow()._thread_region(
                        mesh_faces,
                        &frame,
                        path,
                        &region_spec,
                        major_mm.or(Some(2.0 * cutter)),
                    )?;
                    (Some(faces), Some(span), r)
                }
                (None, None) => (None, None, 0.0),
            };
            let ball = py_str(or(get(&tool, "tool_type"), &json!(""))) == "ball_endmill";
            let mut ceiling = f64::INFINITY;
            let moves: Vec<Value> = {
                let m = get(path, "moves");
                if truthy(m) { as_list(m).to_vec() } else { vec![] }
            };
            if ball {
                // A ball end mill path (d2o#2123 follow-up): the ball against the part by the drop cutter on this mesh
                // (exact, ``milling_ball_path.gouges``), the shank and the holder in height bands (``ball_sweeps``).
                let clock = MonotonicTimer::now();
                let drop = match cache.drop.iter().find(|(k, _)| *k == skey).map(|(_, d)| d.clone()) {
                    Some(d) => d,
                    None => {
                        let d = Rc::new(crate::milling_ball_path::DropSurface::__init__(vertices, triangles, &frame));
                        cache.drop.push((skey.clone(), d.clone()));
                        d
                    }
                };
                for found in ext_ball_gouges(&drop, &moves, &frame, cutter, gouge_limit)? {
                    let point = v3_of(key(&found, "at_local")?)?;
                    gouges.push(json!({"setup": setup_index, "operation": get(path, "operation"), "tool": name, "move": "cut",
                                       "tip_height_mm": r3(point[2]), "tool_part": "cutter",
                                       "depth_mm": r3(py_float(key(&found, "depth_mm")?)?), "at_mm": place(&frame, point[0], point[1], point[2]),
                                       "target": "part", "face": Value::Null}));
                    break;
                }
                let centres = crate::milling_ball_path::path_centres(&moves, &frame, cutter, None)?;
                ball_centres.setdefault(py_round(cutter, 6), Vec::new).push(centres);
                *timing.get_mut("part").unwrap() += clock.elapsed().as_secs_f64();
                let s = surface.borrow();
                ceiling = (if s.high.is_empty() { f64::NEG_INFINITY } else { np_max(&s.high) })
                    .max(stock.top.unwrap_or(f64::NEG_INFINITY));
            }
            let path_sweeps = if ball { ball_sweeps_inner(path, &frame, false)? } else { sweeps_inner(path, &frame, false)? };
            let use_fast_nearest = !a2_trace()
                && !A2_OFF.load(std::sync::atomic::Ordering::Relaxed)
                && !A3_OFF.load(std::sync::atomic::Ordering::Relaxed);
            for sweep in &path_sweeps {
                let (h, rapid) = (sweep.h, sweep.kind == "rapid");
                let segments = &sweep.coords;
                let seg_boxes = if use_fast_nearest { Some(SegmentBoxes::new(segments)) } else { None };
                if args.below_top_only && args.stock_box.is_none() {
                    let pieces: Vec<&Piece> =
                        if rapid || args.cutter_below_top { profile.iter().collect() } else { profile.iter().filter(|p| p.4 != "cutter").collect() };
                    let width = pieces.iter().map(|p| p.2.max(p.3)).fold(None, |a: Option<f64>, b| Some(a.map_or(b, |a| np_max(&[a, b])))).unwrap_or(0.0);
                    let top = surface.borrow_mut().local_top(&sweep.coords, width)?;
                    if !pieces.iter().any(|p| h + p.0 < top + TOUCH_MM) {
                        continue;
                    }
                }
                let mut where_ = JsonMap::new();
                where_.insert("setup".into(), json!(setup_index));
                where_.insert("operation".into(), get(path, "operation").clone());
                where_.insert("tool".into(), json!(name));
                where_.insert("move".into(), json!(sweep.kind));
                where_.insert("tip_height_mm".into(), json!(r3(h)));
                for &(z0, z1, r0, r1, part_name) in &profile {
                    let cutting = part_name == "cutter" && !rapid;
                    if ball && (cutting || h + z0 > ceiling + TOUCH_MM) {
                        // The ball against the part: checked exactly above. A tool part above all the part and the
                        // stock meets nothing.
                        continue;
                    }
                    // One proven overcut already rejects this program; only further cutter/part intersections cannot
                    // change that verdict.
                    if cutting && !gouges.is_empty() {
                        continue;
                    }
                    let limit = if cutting { gouge_limit } else { touch_limit };
                    let mut touched = false;
                    // A DIN 371 reinforced tap shank whose flutes cover the thread depth reaches entry_mm at its
                    // flute/shank junction (#2220).
                    let tap_shank_clear = match tap {
                        Some(tap) => part_name == "shank" && !rapid && h + z0 >= py_float(key(tap, "entry_mm")?)? - touch_limit,
                        None => false,
                    };
                    // A cone in slices, each with its smaller radius (never a cut that is not there).
                    let slices = if (r1 - r0).abs() < EPS {
                        1
                    } else {
                        (((z1 - z0) / ((z1 - z0) / 8.0).max(0.5)).ceil() as i64).max(1)
                    };
                    for index in 0..slices {
                        let a = z0 + (z1 - z0) * index as f64 / slices as f64;
                        let b = z0 + (z1 - z0) * (index + 1) as f64 / slices as f64;
                        let radius = (r0 + (r1 - r0) * index as f64 / slices as f64).min(r0 + (r1 - r0) * (index + 1) as f64 / slices as f64);
                        // The floor under the tip is not in the cutter: the band starts GOUGE_MM above the tip, the same
                        // at the foot of each cutter piece (fork PT-008024).
                        let clock = MonotonicTimer::now();
                        // The full diameter of a drill stops at the flat floor of a blind hole, where its point starts. The
                        // top of the point only touches that floor: the rounding of the tip height must not make it a cut.
                        let point_top = cutting && is_drill && index == slices - 1 && r1 > r0 + EPS;
                        let (low, high) = (
                            h + if a <= EPS || (cutting && index == 0) { a + GOUGE_MM } else { a },
                            h + b - if point_top { POINT_TOP_MM } else { 0.0 },
                        );
                        let mut bands: Vec<(f64, f64, f64, Option<&[bool]>)> = vec![(low, high, radius, None)];
                        if tap.is_some() && cutting {
                            // The specified thread authorizes its annulus inside that hole only.
                            let (lower, upper) = tap_span.unwrap();
                            let inside = (low.max(lower - EPS), high.min(upper + EPS));
                            bands = vec![
                                (low, high.min(lower - EPS), radius, None),
                                (inside.0, inside.1, radius.min(tap_clearance_r), None),
                                (inside.0, inside.1, radius, thread_faces.as_deref()),
                                (low.max(upper + EPS), high, radius, None),
                            ];
                        } else if thread_mill_meta.is_some() && cutting {
                            // Helical thread milling orbits inside the coaxial pilot cylinder to cut the thread
                            // annulus; authorize only the coaxial thread hole faces inside `tap_span`, while
                            // strictly checking below `lower` (including any blind hole floor at `z == lower`
                            // when the tip penetrates below `lower`) and all non-hole geometry with `ignore = None`.
                            let (lower, upper) = tap_span.unwrap();
                            let inside = (low.max(lower - EPS), high.min(upper + EPS));
                            bands = vec![
                                (low, high.min(lower - EPS), radius, None),
                                (inside.0, inside.1, radius, thread_faces.as_deref()),
                                (low.max(upper + EPS), high, radius, None),
                            ];
                            if low < lower - EPS {
                                bands.insert(1, (low, high.min(lower + EPS), radius.min(tap_clearance_r), None));
                            }
                        } else if tap_shank_clear {
                            let (lower, upper) = tap_span.unwrap();
                            let boundary = upper + touch_limit;
                            bands = vec![
                                (low.max(lower - EPS), high.min(boundary), radius, thread_faces.as_deref()),
                                (low.max(boundary), high, radius, None),
                            ];
                        }
                        let mut found = None;
                        let rad_add = f64::from_bits(CHECK_RADIUS_ADD.load(std::sync::atomic::Ordering::Relaxed));
                        for (lo, hi, rad, ignore) in bands {
                            if lo < hi {
                                let hit = if let Some(ref sb) = seg_boxes {
                                    surface.borrow().nearest_indexed(segments, sb, lo, hi, rad - limit + rad_add, h + a, ignore)?
                                } else {
                                    surface.borrow_mut().nearest(segments, lo, hi, rad - limit + rad_add, h + a, ignore)?
                                };
                                if let Some(contact) = hit {
                                    found = Some(contact);
                                    break;
                                }
                            }
                        }
                        *timing.get_mut("part").unwrap() += clock.elapsed().as_secs_f64();
                        if let Some((depth, triangle, point)) = found {
                            let mut entry = where_.clone();
                            entry.insert("tool_part".into(), json!(part_name));
                            entry.insert("depth_mm".into(), json!(r3(depth)));
                            entry.insert("at_mm".into(), place(&frame, point.0, point.1, h));
                            entry.insert("face".into(), matched.get(&face_of[triangle]).map_or(Value::Null, |f| json!(f)));
                            entry.insert("target".into(), json!("part"));
                            if cutting {
                                gouges.push(Value::Object(entry));
                            } else {
                                hits.push(Value::Object(entry));
                            }
                            touched = true;
                        }
                    }
                    // A rapid meets the stock with any tool part, a cut with the shank or the holder only.
                    if !cutting && !touched && stock.top.is_some() {
                        let clock = MonotonicTimer::now();
                        let stock_z = if tap_shank_clear { (h + z0).max(tap_span.unwrap().1) } else { h + z0 };
                        let rest = stock.left(&sweep.coords, r0.max(r1) - TOUCH_MM, stock_z);
                        *timing.get_mut("stock").unwrap() += clock.elapsed().as_secs_f64();
                        if let Some((area, at)) = rest {
                            let mut entry = where_.clone();
                            entry.insert("tool_part".into(), json!(part_name));
                            entry.insert("target".into(), json!("stock"));
                            entry.insert("area_mm2".into(), json!(py_round(area, 2)));
                            entry.insert("at_mm".into(), place(&frame, at[0], at[1], h));
                            hits.push(Value::Object(entry));
                        }
                    }
                }
                if !rapid && tap.is_none() {
                    // The cutter clears the column above its tip; a drill point or a chamfer cone only above its cone.
                    // A ball path band clears only above its highest tip (``h_clear``).
                    let clock = MonotonicTimer::now();
                    let clear = sweep.h_clear.unwrap_or(h);
                    stock.clear(clear + cone, &sweep.coords, cutter);
                    *timing.get_mut("stock").unwrap() += clock.elapsed().as_secs_f64();
                    cuts.push((if ball { clear + cone } else { h }, cutter, sweep.coords.clone()));
                }
            }
        }
        footprints.push(cuts);
    }
    let mut left: Option<Value> = None;
    // After turning, only the faces of a planned milling step are the program's faces (#1694 route 6).
    let filtered: Vec<Value>;
    let rows: Option<&[Value]> = if args.round_stock {
        filtered = args.face_rows.unwrap_or(&[]).iter().filter(|row| truthy(get(row, "operation_id"))).cloned().collect();
        Some(&filtered)
    } else {
        args.face_rows
    };
    if a2_trace() {
        A2_LOG.lock().unwrap_or_else(|e| e.into_inner()).push(json!({"gouges": gouges, "hits": hits}));
    }
    if args.complete && unsupported.is_empty() && gouges.is_empty() {
        let clock = MonotonicTimer::now();
        let mut found = _left_material(vertices, triangles, mesh_faces, &frames, &footprints, args.stock_box, &matched, rows, Some(&ball_centres), None)?;
        _ball_left(Some(&mut found), vertices, triangles, mesh_faces, &matched, rows, &ball_centres)?;
        left = Some(found);
        timing.insert("left", clock.elapsed().as_secs_f64());
    }
    let mut seconds = JsonMap::new();
    seconds.insert("total".into(), json!(py_round(started.elapsed().as_secs_f64(), 2)));
    for (k, v) in &timing {
        seconds.insert((*k).into(), json!(py_round(*v, 2)));
    }
    let seconds = Value::Object(seconds);
    let limits = json!({"gouge_mm": GOUGE_MM, "left_mm": LEFT_MM, "touch_mm": TOUCH_MM, "mesh_mm": MESH_MM});
    let mut stock_check = _stock_vs_step(&gouges, left.as_ref(), &unsupported, args.complete, &limits, &seconds, args.round_stock)?;
    if !gouges.is_empty() {
        stock_check["gouges_complete"] = json!(false);
    }
    let collision = _collisions(&hits, &unsupported, args.round_stock, &assumed, &seconds)?;
    Ok(json!({"stock_vs_step": stock_check, "collisions": collision}))
}

/// The lazily built geometry of one coverage cut: its segments, the merged path and the search tree.
pub struct CutGeom {
    pub coords: Vec<Seg>,
    pub lines: Vec<Geom>,
    pub path: Option<Geom>,
    pub tree: Option<StrTree>,
}

/// Final surface coverage, independent of the chronological stock and collision checks.
///
/// For an identical XY sweep and radius, its deepest cut includes every shallower cut's coverage. Retain that cut only
/// here. Every physical move still has its collision check.
pub struct _CoverageCuts {
    pub cuts: Vec<Footprint>,
    pub heights: Vec<f64>,
    pub _geometry: IndexMap<usize, Rc<RefCell<CutGeom>>>,
    pub _cached_segments: usize,
    pub buffers: IndexMap<usize, Geom>,
    pub regions: IndexMap<usize, Option<Geom>>,
}

/// ``bisect_right(heights, x)``.
fn bisect_right(heights: &[f64], x: f64) -> usize {
    heights.partition_point(|&h| !(x < h))
}

impl _CoverageCuts {
    // py: backend/app/services/milling_program_check.py::_CoverageCuts.__init__ @ 89243ff9e757
    pub fn __init__(cuts: &[Footprint]) -> _CoverageCuts {
        let mut unique: IndexMap<WindowKey, Footprint> = IndexMap::new();
        for (height, radius, coords) in cuts {
            let bytes: Vec<u64> = coords.iter().flat_map(|s| [s[0][0], s[0][1], s[1][0], s[1][1]]).map(f64::to_bits).collect();
            let k = (radius.to_bits(), bytes);
            let replace = match unique.get(&k) {
                None => true,
                Some(previous) => *height < previous.0,
            };
            if replace {
                unique.insert(k, (*height, *radius, coords.clone()));
            }
        }
        let mut cuts: Vec<Footprint> = unique.into_values().collect();
        cuts.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        let heights = cuts.iter().map(|c| c.0).collect();
        _CoverageCuts { cuts, heights, _geometry: IndexMap::new(), _cached_segments: 0, buffers: IndexMap::new(), regions: IndexMap::new() }
    }

    // py: backend/app/services/milling_program_check.py::_CoverageCuts.geometry @ 2bcac8c5efa6
    /// Build segment geometry lazily, with a bounded per-setup cache.
    pub fn geometry(&mut self, index: usize) -> ScResult<Rc<RefCell<CutGeom>>> {
        if let Some(value) = self._geometry.shift_remove(&index) {
            self._geometry.insert(index, value.clone());
            return Ok(value);
        }
        let coords = self.cuts[index].2.clone();
        let count = coords.len();
        let value = Rc::new(RefCell::new(CutGeom { lines: coords.iter().map(seg_line).collect::<ScResult<_>>()?, coords, path: None, tree: None }));
        if count <= 50_000 {
            while !self._geometry.is_empty() && (self._cached_segments + count > 50_000 || self._geometry.len() >= 32) {
                if let Some((_, removed)) = self._geometry.shift_remove_index(0) {
                    self._cached_segments -= removed.borrow().lines.len();
                }
            }
            self._geometry.insert(index, value.clone());
            self._cached_segments += count;
        }
        Ok(value)
    }

    // py: backend/app/services/milling_program_check.py::_CoverageCuts.covers_box @ 2d55ba86fe90
    /// Prove a projected bounding rectangle with straight cutter strips (a conservative proof, no polygon).
    pub fn covers_box(&self, low: V2, high: V2, height: f64) -> bool {
        let count = bisect_right(&self.heights, height + LEFT_MM);
        self._covers_box_count(low, high, count)
    }

    // py: backend/app/services/milling_program_check.py::_CoverageCuts._covers_box_count @ 115023911553
    pub fn _covers_box_count(&self, low: V2, high: V2, count: usize) -> bool {
        if count == 0 || count > 128 || self.cuts[..count].iter().map(|c| c.2.len()).sum::<usize>() > 20_000 {
            return false;
        }
        for (along, across) in [(0usize, 1usize), (1, 0)] {
            let mut intervals: Vec<(f64, f64)> = vec![];
            for (_, radius, coords) in &self.cuts[..count] {
                for s in coords {
                    let spans = s[0][along].min(s[1][along]) <= low[along] && s[0][along].max(s[1][along]) >= high[along];
                    if !spans {
                        continue;
                    }
                    let bottom = s[0][across].max(s[1][across]) - (radius + LEFT_MM);
                    let top = s[0][across].min(s[1][across]) + (radius + LEFT_MM);
                    if bottom <= top {
                        intervals.push((bottom, top));
                    }
                }
            }
            intervals.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            let mut reached = low[across];
            for (bottom, top) in intervals {
                if top < reached {
                    continue;
                }
                if bottom > reached {
                    break;
                }
                reached = reached.max(top);
                if reached >= high[across] {
                    return true;
                }
            }
        }
        false
    }

    // py: backend/app/services/milling_program_check.py::_CoverageCuts.path @ 98ebedd7c181
    /// The merged line set of the cut (adjacent segments merged before a buffer).
    pub fn path(geometry: &Rc<RefCell<CutGeom>>) -> ScResult<Geom> {
        if geometry.borrow().path.is_none() {
            let merged = linemerge(&*multi_segments(&geometry.borrow().coords)?)?;
            geometry.borrow_mut().path = Some(merged);
        }
        Ok(geometry.borrow().path.clone().unwrap())
    }

    // py: backend/app/services/milling_program_check.py::_CoverageCuts.region @ 52f2eb7c2e87
    /// A conservative region reached by cuts below every point of a face (an optimization, not a gate).
    pub fn region(&mut self, height: f64) -> ScResult<Option<Geom>> {
        let count = bisect_right(&self.heights, height + LEFT_MM);
        self._region_count(count)
    }

    // py: backend/app/services/milling_program_check.py::_CoverageCuts._region_count @ 8ea9e1ca0dbb
    pub fn _region_count(&mut self, count: usize) -> ScResult<Option<Geom>> {
        if count == 0 || count > 64 || self.cuts[..count].iter().map(|c| c.2.len()).sum::<usize>() > 20_000 {
            return Ok(None);
        }
        if let Some(region) = self.regions.shift_remove(&count) {
            self.regions.insert(count, region.clone());
            return Ok(region);
        }
        for index in 0..count {
            if !self.buffers.contains_key(&index) {
                let radius = self.cuts[index].1;
                let reach = radius + LEFT_MM;
                let angle = 2.0 * (ARC_CHORD_MM / (2.0 * reach)).min(1.0).sqrt().asin();
                let resolution = ((std::f64::consts::PI / (4.0 * angle)).ceil() as i64).max(4);
                if resolution > 1024 {
                    return Ok(None);
                }
                let geometry = self.geometry(index)?;
                let buffer = rc(Self::path(&geometry)?.buffer(reach, (resolution) as i32, Cap::Round, Join::Round, 5.0)?);
                self.buffers.insert(index, buffer);
            }
        }
        let region = geo::unary_union(&(0..count).map(|i| self.buffers[&i].clone()).collect::<Vec<_>>())?;
        self.regions.insert(count, Some(region.clone()));
        if self.regions.len() > 8 {
            self.regions.shift_remove_index(0);
        }
        Ok(Some(region))
    }

    // py: backend/app/services/milling_program_check.py::_CoverageCuts.coverage_height @ ffcdc67265ac
    /// The lowest point height above which the complete projection is covered.
    pub fn coverage_height(&mut self, low: V2, high: V2, domain: Option<&Geom>, ceiling: f64) -> ScResult<Option<f64>> {
        let mut seen: Vec<f64> = vec![];
        for &height in &self.heights.clone() {
            if seen.contains(&height) {
                continue;
            }
            seen.push(height);
            let threshold = height - LEFT_MM;
            if threshold > ceiling {
                break;
            }
            let count = bisect_right(&self.heights, height);
            if self._covers_box_count(low, high, count) {
                return Ok(Some(threshold));
            }
            if let Some(domain) = domain {
                if let Some(region) = self._region_count(count)? {
                    if region.covers(domain)? {
                        return Ok(Some(threshold));
                    }
                }
            }
        }
        Ok(None)
    }

    // py: backend/app/services/milling_program_check.py::_CoverageCuts.distances @ 55a432c08fd7
    /// Indices and exact distances to the nearby segments, without a full path scan.
    pub fn distances(&mut self, index: usize, xy: &[V2], limit: f64) -> ScResult<(Vec<usize>, Vec<f64>)> {
        let points: Vec<Geometry> = xy.iter().map(|p| Geometry::point(p[0], p[1])).collect::<ScResult<_>>()?;
        let geometry = self.geometry(index)?;
        if geometry.borrow().lines.len() <= 8 {
            let path = Self::path(&geometry)?;
            let distances: Vec<f64> = points.iter().map(|p| path.distance(p)).collect::<ScResult<_>>()?;
            let keep: Vec<usize> = (0..distances.len()).filter(|&i| distances[i] <= limit).collect();
            let kept = keep.iter().map(|&i| distances[i]).collect();
            return Ok((keep, kept));
        }
        if geometry.borrow().tree.is_none() {
            let lines = geometry.borrow().lines.clone();
            geometry.borrow_mut().tree = Some(str_tree(&lines)?);
        }
        let g = geometry.borrow();
        let pairs = g.tree.as_ref().unwrap().query_nearest(&points, Some(limit), false, false)?;
        Ok((pairs.iter().map(|p| p.0).collect(), pairs.iter().map(|p| p.2).collect()))
    }
}

/// The corners of the triangles of a mesh face.
fn face_corners(vertices: &[V3], triangles: &[[usize; 3]], face: &Value) -> ScResult<Vec<[V3; 3]>> {
    let (start, end) = face_range(face)?;
    Ok(triangles[start..end].iter().map(|t| [vertices[t[0]], vertices[t[1]], vertices[t[2]]]).collect())
}

/// ``shapely.union_all(shapely.convex_hull(shapely.multipoints(local[:, :, :2])))``.
fn hull_domain(local: &[[V3; 3]]) -> ScResult<Geom> {
    let hulls: Vec<Geometry> = local
        .iter()
        .map(|t| Geometry::multi_point(&t.iter().map(|p| (p[0], p[1])).collect::<Vec<_>>())?.convex_hull())
        .collect::<ScResult<_>>()?;
    Ok(rc(shapely::unary_union(&hulls)?))
}

fn local_corners(corners: &[[V3; 3]], frame: &Frame) -> Vec<[V3; 3]> {
    corners.iter().map(|t| [loc(frame, &t[0]), loc(frame, &t[1]), loc(frame, &t[2])]).collect()
}

fn xy_box(local: &[[V3; 3]]) -> (V2, V2) {
    let xs: Vec<f64> = local.iter().flat_map(|t| t.iter().map(|p| p[0])).collect();
    let ys: Vec<f64> = local.iter().flat_map(|t| t.iter().map(|p| p[1])).collect();
    ([np_min(&xs), np_min(&ys)], [np_max(&xs), np_max(&ys)])
}

// py: backend/app/services/milling_program_check.py::_proved_faces @ 32cb533eb33b
/// Prove that whole projected faces lie in cutting regions; sample every other face.
///
/// A cut must be below the lowest vertex of the entire face in its setup. The projected triangle hulls include every
/// projected surface point, including cylindrical faces that project to lines.
pub fn _proved_faces(vertices: &[V3], triangles: &[[usize; 3]], faces: &[(usize, &Value)], frames: &[Frame],
                     coverage: &mut [_CoverageCuts], stock_box: Option<&Value>) -> ScResult<IndexSet<usize>> {
    let mut proved: IndexSet<usize> = IndexSet::new();
    let mut opposite: Vec<(usize, usize)> = vec![];
    for i in 0..frames.len() {
        for j in i + 1..frames.len() {
            let w = &frames[j][2];
            if frames[i][0] == frames[j][0] && frames[i][1] == frames[j][1] && frames[i][2] == [-w[0], -w[1], -w[2]] {
                opposite.push((i, j));
            }
        }
    }
    for (index, face) in faces {
        let index = *index;
        let corners = face_corners(vertices, triangles, face)?;
        let count = corners.len();
        let all: Vec<V3> = corners.iter().flatten().cloned().collect();
        let low: V3 = [0, 1, 2].map(|k| np_min(&all.iter().map(|p| p[k]).collect::<Vec<_>>()));
        let high: V3 = [0, 1, 2].map(|k| np_max(&all.iter().map(|p| p[k]).collect::<Vec<_>>()));
        if let Some(stock_box) = stock_box.filter(|b| truthy(b)) {
            let mut on_side = false;
            'outer: for (axis, name) in ["x", "y", "z"].iter().enumerate() {
                for side in ["min", "max"] {
                    let v = py_float(key(stock_box, &format!("{name}_{side}"))?)?;
                    if low[axis] >= v - LEFT_MM && high[axis] <= v + LEFT_MM {
                        on_side = true;
                        break 'outer;
                    }
                }
            }
            if on_side {
                proved.insert(index);
                continue;
            }
        }
        for (frame, cuts) in frames.iter().zip(coverage.iter_mut()) {
            let local = local_corners(&corners, frame);
            let bottom = np_min(&local.iter().flat_map(|t| t.iter().map(|p| p[2])).collect::<Vec<_>>());
            let (lo, hi) = xy_box(&local);
            if cuts.covers_box(lo, hi, bottom) {
                proved.insert(index);
                break;
            }
            if count > 4096 {
                continue;
            }
            let region = match cuts.region(bottom)? {
                Some(r) => r,
                None => continue,
            };
            let domain = hull_domain(&local)?;
            if region.covers(&domain)? {
                proved.insert(index);
                break;
            }
        }
        if proved.contains(&index) {
            continue;
        }
        for &(first, second) in &opposite {
            let local = local_corners(&corners, &frames[first]);
            let (lo, hi) = xy_box(&local);
            let domain = if count <= 4096 { Some(hull_domain(&local)?) } else { None };
            let zs: Vec<f64> = local.iter().flat_map(|t| t.iter().map(|p| p[2])).collect();
            let upper = match coverage[first].coverage_height(lo, hi, domain.as_ref(), np_max(&zs))? {
                Some(u) => u,
                None => continue,
            };
            let lower = coverage[second].coverage_height(lo, hi, domain.as_ref(), -np_min(&zs))?;
            // The first setup covers w >= upper; the opposite setup covers w <= -lower.
            if let Some(lower) = lower {
                if upper <= -lower {
                    proved.insert(index);
                    break;
                }
            }
        }
    }
    Ok(proved)
}

// py: backend/app/services/milling_program_check.py::_left_material @ 7d5e96166b8e
/// The points of the program faces that no cut reaches (``LEFT_MM``), less the accepted inside corners. A ball end
/// mill reaches a point within ``LEFT_MM`` of the ball (``ball_centres``).
///
/// ``work_limit`` (the review's fast check, d2o#2163): when the sample points × the cut segments are more, the distance
/// loop does not run; the result has ``skipped: "size"`` and ``work`` and no verdict.
pub fn _left_material(vertices: &[V3], triangles: &[[usize; 3]], mesh_faces: &[Value], frames: &[Frame],
                      footprints: &[Vec<Footprint>], stock_box: Option<&Value>, matched: &IndexMap<usize, String>,
                      face_rows: Option<&[Value]>, ball_centres: Option<&BallCentres>, work_limit: Option<f64>) -> ScResult<Value> {
    let made = made_ids(face_rows, &PROGRAM_FACES);
    let faces: Vec<(usize, &Value)> =
        mesh_faces.iter().enumerate().filter(|(i, _)| matched.get(i).map_or(false, |m| made.contains(m))).collect();
    let mut coverage: Vec<_CoverageCuts> = footprints.iter().map(|cuts| _CoverageCuts::__init__(cuts)).collect();
    let proved = _proved_faces(vertices, triangles, &faces, frames, &mut coverage, stock_box)?;
    let mut proved_ids: Vec<String> = proved.iter().map(|i| matched[i].clone()).collect();
    proved_ids.sort();
    let mut details = JsonMap::new();
    details.insert("method".into(), json!("regions_and_indexed_samples"));
    details.insert("proved_faces".into(), json!(proved_ids));
    details.insert("input_sweeps".into(), json!(footprints.iter().map(|c| c.len()).sum::<usize>()));
    details.insert("coverage_sweeps".into(), json!(coverage.iter().map(|c| c.cuts.len()).sum::<usize>()));
    let span = if vertices.is_empty() {
        0.0
    } else {
        np_max(&[0, 1, 2].map(|k| {
            let values: Vec<f64> = vertices.iter().map(|v| v[k]).collect();
            np_max(&values) - np_min(&values)
        }))
    };
    let step = (span / SAMPLES_ACROSS).max(SAMPLE_MIN_MM).min(SAMPLE_MAX_MM);
    let mut points: Vec<V3> = vec![];
    let mut owners: Vec<String> = vec![];
    for (index, face) in &faces {
        if proved.contains(index) {
            continue;
        }
        let (start, end) = face_range(face)?;
        for triangle in &triangles[start..end] {
            // The step along the longest edge and the step across the triangle.
            let corners = [vertices[triangle[0]], vertices[triangle[1]], vertices[triangle[2]]];
            let edges = [(0usize, 1usize), (1, 2), (2, 0)];
            let lengths: Vec<f64> = edges.iter().map(|e| np_norm(&sub3(&corners[e.1], &corners[e.0]))).collect();
            let (first, second) = edges[np_argmax(&lengths)];
            let (a, b) = (corners[first], corners[second]);
            let c = corners[3 - first - second];
            let base = sub3(&b, &a);
            let length = np_norm(&base);
            let ca = sub3(&c, &a);
            let height = if length != 0.0 { np_norm(&cross3(&base, &ca)) / length } else { 0.0 };
            let (along, across) = (((length / step).ceil() as i64).max(1), ((height / step).ceil() as i64).max(1));
            for row in 0..=across {
                let v = row as f64 / across as f64;
                let count = (along as f64 * (1.0 - row as f64 / across as f64) + 1e-9).floor() as i64 + 1;
                for k in 0..count {
                    let u = k as f64 / along as f64;
                    points.push([0, 1, 2].map(|i| a[i] + u * base[i] + v * ca[i]));
                    owners.push(matched[index].clone());
                }
            }
        }
    }
    let matched_values: IndexSet<&String> = matched.values().collect();
    if points.is_empty() {
        let both = made.iter().filter(|m| matched_values.contains(m)).count();
        let mut out = JsonMap::new();
        out.insert("points".into(), json!(0));
        out.insert("faces".into(), json!(faces.len()));
        out.insert("unmatched".into(), json!(made.len() as i64 - both as i64));
        out.insert("left".into(), json!([]));
        out.insert("corner_points".into(), json!(0));
        out.extend(details);
        return Ok(Value::Object(out));
    }
    if let Some(work_limit) = work_limit {
        let segments: usize = footprints.iter().flat_map(|cuts| cuts.iter().map(|c| c.2.len())).sum();
        let work = points.len() as f64 * segments as f64;
        if work > work_limit {
            let mut out = JsonMap::new();
            out.insert("points".into(), json!(points.len()));
            out.insert("faces".into(), json!(faces.len()));
            out.insert("skipped".into(), json!("size"));
            out.insert("work".into(), json!(work as i64));
            out.insert("left".into(), json!([]));
            out.extend(details);
            return Ok(Value::Object(out));
        }
    }
    let mut reached = vec![false; points.len()];
    if let Some(stock_box) = stock_box.filter(|b| truthy(b)) {
        let low = [py_float(key(stock_box, "x_min")?)?, py_float(key(stock_box, "y_min")?)?, py_float(key(stock_box, "z_min")?)?];
        let high = [py_float(key(stock_box, "x_max")?)?, py_float(key(stock_box, "y_max")?)?, py_float(key(stock_box, "z_max")?)?];
        for (i, p) in points.iter().enumerate() {
            reached[i] |= (0..3).any(|k| (p[k] - low[k]).abs() <= LEFT_MM) || (0..3).any(|k| (p[k] - high[k]).abs() <= LEFT_MM);
        }
    }
    let mut corner = vec![f64::INFINITY; points.len()];
    // Preserve the point-distance predicates for faces with no whole-region proof (exact distances).
    let locals: Vec<Vec<V3>> = frames.iter().map(|frame| points.iter().map(|p| loc(frame, p)).collect()).collect();
    for pass_name in ["reach", "corner"] {
        for (local, cuts) in locals.iter().zip(coverage.iter_mut()) {
            for index in 0..cuts.cuts.len() {
                let (height, radius) = (cuts.cuts[index].0, cuts.cuts[index].1);
                let limit = if pass_name == "reach" { radius + LEFT_MM } else { radius * (1.0 + CORNER_RATIO) };
                let mut min_x = f64::INFINITY;
                let mut min_y = f64::INFINITY;
                let mut max_x = f64::NEG_INFINITY;
                let mut max_y = f64::NEG_INFINITY;
                for s in &cuts.cuts[index].2 {
                    for p in [s[0], s[1]] {
                        if p[0] < min_x { min_x = p[0]; }
                        if p[0] > max_x { max_x = p[0]; }
                        if p[1] < min_y { min_y = p[1]; }
                        if p[1] > max_y { max_y = p[1]; }
                    }
                }
                let low = [min_x - limit, min_y - limit];
                let high = [max_x + limit, max_y + limit];
                let indices: Vec<usize> = (0..points.len())
                    .filter(|&i| {
                        let p = &local[i];
                        !reached[i] && p[2] >= height - LEFT_MM && p[0] >= low[0] && p[0] <= high[0] && p[1] >= low[1] && p[1] <= high[1]
                    })
                    .collect();
                if indices.is_empty() {
                    continue;
                }
                let xy: Vec<V2> = indices.iter().map(|&i| [local[i][0], local[i][1]]).collect();
                let (found, distances) = cuts.distances(index, &xy, limit)?;
                let selected: Vec<usize> = found.iter().map(|&k| indices[k]).collect();
                if pass_name == "reach" {
                    for (s, d) in selected.iter().zip(&distances) {
                        if d - radius <= LEFT_MM {
                            reached[*s] = true;
                        }
                    }
                } else {
                    for (s, d) in selected.iter().zip(&distances) {
                        corner[*s] = np_min(&[corner[*s], (d - radius) / radius]);
                    }
                }
            }
        }
    }
    if let Some(ball_centres) = ball_centres {
        for (radius, groups) in &ball_centres.items {
            let todo: Vec<usize> = (0..points.len()).filter(|&i| !reached[i]).collect();
            let found: Vec<V3> = groups.iter().filter(|g| !g.is_empty()).flatten().cloned().collect();
            if todo.is_empty() || !groups.iter().any(|g| !g.is_empty()) {
                continue;
            }
            let sample: Vec<V3> = todo.iter().map(|&i| points[i]).collect();
            let gap = crate::milling_ball_path::ball_coverage(&sample, &found, *radius);
            for (k, &i) in todo.iter().enumerate() {
                if gap[k] <= LEFT_MM {
                    reached[i] = true;
                }
                corner[i] = np_min(&[corner[i], gap[k] / radius]);
            }
        }
    }
    let corners: Vec<bool> = (0..points.len()).map(|i| !reached[i] && corner[i] <= CORNER_RATIO).collect();
    let left: Vec<bool> = (0..points.len()).map(|i| !reached[i] && !corners[i]).collect();
    let mut by_face: IndexMap<String, i64> = IndexMap::new();
    for i in 0..points.len() {
        if left[i] {
            *by_face.entry(owners[i].clone()).or_insert(0) += 1;
        }
    }
    let unmatched = made.iter().filter(|m| !matched_values.contains(m)).count();
    let first = left.iter().position(|&l| l).map(|i| json!([r3(points[i][0]), r3(points[i][1]), r3(points[i][2])])).unwrap_or(Value::Null);
    let mut out = JsonMap::new();
    out.insert("points".into(), json!(points.len()));
    out.insert("faces".into(), json!(faces.len()));
    out.insert("step_mm".into(), json!(r3(step)));
    out.insert("unmatched".into(), json!(unmatched));
    out.insert("corner_points".into(), json!(corners.iter().filter(|&&c| c).count()));
    out.insert("left".into(), sorted_left(&by_face));
    out.insert("left_points".into(), json!(left.iter().filter(|&&l| l).count()));
    out.insert("first".into(), first);
    out.extend(details);
    Ok(Value::Object(out))
}

/// Python ``f"{x:g}"`` of a number value.
fn g(value: &Value) -> ScResult<String> {
    py_format("g", py_float(value)?)
}

// py: backend/app/services/milling_program_check.py::_stock_vs_step @ 7a4754e7b66b
pub fn _stock_vs_step(gouges: &[Value], left: Option<&Value>, unsupported: &[String], complete: bool, limits: &Value,
                      seconds: &Value, round_stock: bool) -> ScResult<Value> {
    let mut base = JsonMap::new();
    base.insert("method".into(), json!("geometry"));
    base.insert("limits".into(), limits.clone());
    base.insert("seconds".into(), seconds.clone());
    if !gouges.is_empty() {
        let mut worst = &gouges[0];
        for item in gouges {
            if py_float(key(item, "depth_mm")?)? > py_float(key(worst, "depth_mm")?)? {
                worst = item;
            }
        }
        let face = get(worst, "face");
        let face_text = if truthy(face) { format!(" (face {})", py_str(key(worst, "face")?)) } else { String::new() };
        let at = key(worst, "at_mm")?;
        let reason = format!(
            "Setup {}, {}: the {} of {} cuts {} mm into the part{} at X {} Y {} Z {}.",
            py_str(key(worst, "setup")?),
            py_str(key(worst, "operation")?),
            py_str(key(worst, "tool_part")?),
            py_str(key(worst, "tool")?),
            g(key(worst, "depth_mm")?)?,
            face_text,
            g(idx(at, 0)?)?,
            g(idx(at, 1)?)?,
            g(idx(at, 2)?)?
        );
        base.insert("result".into(), json!("fail"));
        base.insert("gouges".into(), json!(gouges.len()));
        base.insert("worst".into(), worst.clone());
        if let Some(left) = left.filter(|l| truthy(l)) {
            base.insert("left".into(), left.clone());
        }
        base.insert("reason".into(), json!(reason));
        return Ok(Value::Object(base));
    }
    if !unsupported.is_empty() {
        base.insert("result".into(), json!("not_checked"));
        base.insert("reason".into(), json!(unsupported[0]));
        base.insert("unsupported".into(), json!(unsupported.iter().take(10).collect::<Vec<_>>()));
        return Ok(Value::Object(base));
    }
    if !complete {
        base.insert("result".into(), json!("not_checked"));
        base.insert("reason".into(), json!("No cut goes into the part. The material left is checked when every step has its toolpath."));
        return Ok(Value::Object(base));
    }
    let left = left.ok_or_else(|| ScError::type_error("'NoneType' object has no attribute 'get'"))?;
    if truthy(get(left, "unmatched")) {
        base.insert("result".into(), json!("not_checked"));
        base.insert("left".into(), left.clone());
        base.insert("reason".into(), json!(format!("{} faces of the part record have no face in the part solid.", py_str(key(left, "unmatched")?))));
        return Ok(Value::Object(base));
    }
    if truthy(get(left, "left_points")) {
        let face = idx(key(left, "left")?, 0)?;
        base.insert("result".into(), json!("fail"));
        base.insert("left".into(), left.clone());
        base.insert(
            "reason".into(),
            json!(format!(
                "Material stays on face {} ({} points more than {} mm from a cut).",
                py_str(key(face, "face")?),
                py_str(key(face, "points")?),
                py_format("g", LEFT_MM)?
            )),
        );
        return Ok(Value::Object(base));
    }
    base.insert("result".into(), json!("pass"));
    base.insert("left".into(), left.clone());
    Ok(Value::Object(base))
}

// py: backend/app/services/milling_program_check.py::_collisions @ b58c7b8e4238
pub fn _collisions(hits: &[Value], unsupported: &[String], round_stock: bool, assumed: &[String], seconds: &Value) -> ScResult<Value> {
    let mut base = JsonMap::new();
    base.insert("method".into(), json!("geometry"));
    base.insert("seconds".into(), seconds.clone());
    if !assumed.is_empty() {
        base.insert("assumed".into(), json!(assumed));
    }
    if !hits.is_empty() {
        let first = &hits[0];
        let target = if py_eq(key(first, "target")?, &json!("part")) { "the part" } else { "the stock" };
        let verb = if py_eq(key(first, "move")?, &json!("rapid")) { "moves into" } else { "meets" };
        let at = key(first, "at_mm")?;
        let reason = format!(
            "Setup {}, {}: the {} of {} {} {} at X {} Y {} Z {}.",
            py_str(key(first, "setup")?),
            py_str(key(first, "operation")?),
            py_str(key(first, "tool_part")?),
            py_str(key(first, "tool")?),
            verb,
            target,
            g(idx(at, 0)?)?,
            g(idx(at, 1)?)?,
            g(idx(at, 2)?)?
        );
        base.insert("result".into(), json!("fail"));
        base.insert("hits".into(), json!(hits.iter().take(20).collect::<Vec<_>>()));
        base.insert("count".into(), json!(hits.len()));
        base.insert("reason".into(), json!(reason));
        return Ok(Value::Object(base));
    }
    if !unsupported.is_empty() {
        base.insert("result".into(), json!("not_checked"));
        base.insert("reason".into(), json!(unsupported[0]));
        return Ok(Value::Object(base));
    }
    base.insert("result".into(), json!("pass"));
    if round_stock {
        base.insert("stock_model".into(), json!("turned_shape_box"));
    }
    Ok(Value::Object(base))
}

#[cfg(test)]
mod nearest_indexed_tests {
    use super::*;

    fn cylinder_mesh(radius: f64, z0: f64, z1: f64, n_sides: usize) -> (Vec<V3>, Vec<[usize; 3]>) {
        let mut verts = Vec::with_capacity(n_sides * 2 + 2);
        let mut tris = Vec::with_capacity(n_sides * 3);
        for i in 0..n_sides {
            let a = 2.0 * std::f64::consts::PI * (i as f64) / (n_sides as f64);
            verts.push([radius * a.cos(), radius * a.sin(), z0]);
            verts.push([radius * a.cos(), radius * a.sin(), z1]);
        }
        // Horizontal floor center vertex + sloped ledge triangle.
        let floor_center = verts.len();
        verts.push([0.0, 0.0, z0]);
        for i in 0..n_sides {
            let j = (i + 1) % n_sides;
            let b0 = 2 * i;
            let t0 = 2 * i + 1;
            let b1 = 2 * j;
            let t1 = 2 * j + 1;
            // Vertical cylinder wall triangles (project to 0-area 2D segments!).
            tris.push([b0, b1, t1]);
            tris.push([b0, t1, t0]);
            // Horizontal floor triangles at z0.
            tris.push([floor_center, b0, b1]);
        }
        (verts, tris)
    }

    #[test]
    fn nearest_indexed_matches_legacy_on_vertical_cylinder_and_floor() {
        let (verts, tris) = cylinder_mesh(10.0, -50.0, 0.0, 64);
        let frame: Frame = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let mut surface = _SetupSurface::__init__(&verts, &tris, &frame).unwrap();

        // Circular helical orbit of radius 4.0 mm with 80 segments (> WHOLE_PATH_SEGMENTS).
        let n_seg = 80;
        let orbit_r = 4.0;
        let mut segs: Vec<Seg> = Vec::with_capacity(n_seg);
        for i in 0..n_seg {
            let a0 = 2.0 * std::f64::consts::PI * (i as f64) / (n_seg as f64);
            let a1 = 2.0 * std::f64::consts::PI * ((i + 1) as f64) / (n_seg as f64);
            segs.push([
                [orbit_r * a0.cos(), orbit_r * a0.sin()],
                [orbit_r * a1.cos(), orbit_r * a1.sin()],
            ]);
        }
        let seg_boxes = SegmentBoxes::new(&segs);

        // 1. Safe cutter (radius 5.95 < 10.0 - 4.0 = 6.0): must report None on vertical walls.
        let fast_safe = surface.nearest_indexed(&segs, &seg_boxes, -45.0, -10.0, 5.95, -45.0, None).unwrap();
        assert!(fast_safe.is_none(), "expected no hit for clear cutter, got {fast_safe:?}");

        // 2. Overcutting cutter (radius 6.15 > 6.0): must detect exact ~0.15 mm gouge against vertical cylinder wall.
        let fast_hit = surface.nearest_indexed(&segs, &seg_boxes, -45.0, -10.0, 6.15, -45.0, None).unwrap();
        let (depth, tri, pt) = fast_hit.expect("expected vertical wall gouge hit");
        assert!((depth - 0.15).abs() < 0.02, "expected ~0.15 mm gouge depth, got {depth}");
        assert!(tri < tris.len());
        let pt_r = (pt.0 * pt.0 + pt.1 * pt.1).sqrt();
        assert!((pt_r - orbit_r).abs() < 0.05, "closest point must lie on orbit, got r={pt_r}");

        // 3. Above part (low >= max_z): must short-circuit to None.
        let fast_above = surface.nearest_indexed(&segs, &seg_boxes, 1.0, 20.0, 20.0, 1.0, None).unwrap();
        assert!(fast_above.is_none());

        // 4. Compare directly against legacy GEOS path (via A2_OFF) for exact parity.
        A2_OFF.store(true, std::sync::atomic::Ordering::Relaxed);
        let legacy_safe = surface.nearest(&segs, -45.0, -10.0, 5.95, -45.0, None).unwrap();
        let legacy_hit = surface.nearest(&segs, -45.0, -10.0, 6.15, -45.0, None).unwrap();
        A2_OFF.store(false, std::sync::atomic::Ordering::Relaxed);
        assert!(legacy_safe.is_none());
        let (leg_depth, _, _) = legacy_hit.expect("legacy expected hit");
        assert!((depth - leg_depth).abs() < 1e-6, "fast depth {depth} vs legacy {leg_depth}");
    }
}
