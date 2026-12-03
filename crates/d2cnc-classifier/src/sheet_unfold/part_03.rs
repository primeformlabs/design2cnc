//! Part 03 of `classifier/sheet_unfold.py` (25 functions).

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;

use d2cnc_clipper::{
    Area as clipper_area, Path as ClipperPath, Paths as ClipperPaths, Pyclipper, PyclipperOffset,
    CT_DIFFERENCE, CT_UNION, ET_CLOSEDPOLYGON, JT_MITER, PFT_NONZERO, PT_CLIP, PT_SUBJECT,
};
use sc_py::{py_round, IndexMap, PyFloat};

use crate::mesh2d::SCALE;

use super::*;

// py: classifier/sheet_unfold.py::_rectilinear_union_from_boxes @ 6a5361996a33
pub fn _rectilinear_union_from_boxes(boxes: &[(f64, f64, f64, f64)]) -> Option<Vec<[f64; 2]>> {
    if boxes.is_empty() {
        return None;
    }

    let mut x_set: BTreeSet<PyFloat> = BTreeSet::new();
    let mut y_set: BTreeSet<PyFloat> = BTreeSet::new();
    for &b in boxes {
        x_set.insert(PyFloat(py_round(b.0, 6)));
        x_set.insert(PyFloat(py_round(b.2, 6)));
        y_set.insert(PyFloat(py_round(b.1, 6)));
        y_set.insert(PyFloat(py_round(b.3, 6)));
    }
    let xs: Vec<f64> = x_set.into_iter().map(|v| v.0).collect();
    let ys: Vec<f64> = y_set.into_iter().map(|v| v.0).collect();
    if xs.len() < 2 || ys.len() < 2 {
        return None;
    }

    let covered = |x0: f64, y0: f64, x1: f64, y1: f64| -> bool {
        let (cx, cy) = ((x0 + x1) * 0.5, (y0 + y1) * 0.5);
        boxes
            .iter()
            .any(|b| b.0 - 1e-9 <= cx && cx <= b.2 + 1e-9 && b.1 - 1e-9 <= cy && cy <= b.3 + 1e-9)
    };

    type PtKey = (PyFloat, PyFloat);
    let pt_key = |x: f64, y: f64| -> PtKey { (PyFloat(py_round(x, 6)), PyFloat(py_round(y, 6))) };

    let mut graph: BTreeMap<PtKey, Vec<PtKey>> = BTreeMap::new();
    for &y in &ys {
        for index in 0..(xs.len() - 1) {
            let (x0, x1) = (xs[index], xs[index + 1]);
            if x1 - x0 <= 1e-12 {
                continue;
            }
            let below = if y > ys[0] - 1e-9 {
                covered(x0, y - 1e-3, x1, y)
            } else {
                false
            };
            let above = if y < ys[ys.len() - 1] + 1e-9 {
                covered(x0, y, x1, y + 1e-3)
            } else {
                false
            };
            if below && !above {
                graph.entry(pt_key(x1, y)).or_default().push(pt_key(x0, y));
            } else if above && !below {
                graph.entry(pt_key(x0, y)).or_default().push(pt_key(x1, y));
            }
        }
    }

    for &x in &xs {
        for index in 0..(ys.len() - 1) {
            let (y0, y1) = (ys[index], ys[index + 1]);
            if y1 - y0 <= 1e-12 {
                continue;
            }
            let left = if x > xs[0] - 1e-9 {
                covered(x - 1e-3, y0, x, y1)
            } else {
                false
            };
            let right = if x < xs[xs.len() - 1] + 1e-9 {
                covered(x, y0, x + 1e-3, y1)
            } else {
                false
            };
            if left && !right {
                graph.entry(pt_key(x, y0)).or_default().push(pt_key(x, y1));
            } else if right && !left {
                graph.entry(pt_key(x, y1)).or_default().push(pt_key(x, y0));
            }
        }
    }

    if graph.is_empty() {
        return None;
    }

    let start = *graph.keys().min_by(|a, b| (a.1, a.0).cmp(&(b.1, b.0)))?;
    let mut ring: Vec<[f64; 2]> = Vec::new();
    let mut current = start;
    let mut prev: Option<PtKey> = None;
    let max_steps = graph.len() * 4 + 8;
    let mut closed = false;
    for _ in 0..max_steps {
        ring.push([(current.0).0, (current.1).0]);
        let options = match graph.get(&current) {
            Some(v) if !v.is_empty() => v.clone(),
            _ => return None,
        };
        let nxt = if let Some(pr) = prev {
            let incoming = ((current.0).0 - (pr.0).0, (current.1).0 - (pr.1).0);
            let mut sorted_opts = options;
            sorted_opts.sort_by(|&a, &b| {
                let key = |cand: PtKey| -> (PyFloat, PyFloat) {
                    let outgoing = ((cand.0).0 - (current.0).0, (cand.1).0 - (current.1).0);
                    let cross = incoming.0 * outgoing.1 - incoming.1 * outgoing.0;
                    let dot = incoming.0 * outgoing.0 + incoming.1 * outgoing.1;
                    (PyFloat(-cross), PyFloat(-dot))
                };
                key(a).cmp(&key(b))
            });
            sorted_opts[0]
        } else {
            options[0]
        };
        if let Some(list) = graph.get_mut(&current) {
            if let Some(pos) = list.iter().position(|&item| item == nxt) {
                list.remove(pos);
            }
            if list.is_empty() {
                graph.remove(&current);
            }
        }
        prev = Some(current);
        current = nxt;
        if current == start {
            closed = true;
            break;
        }
    }
    if !closed {
        return None;
    }

    let deduped = _dedupe_ring(&ring);
    let cleaned = _simplify_outer_ring(&deduped, 1e-6, 0.02);
    if cleaned.len() >= 4 {
        Some(cleaned)
    } else {
        None
    }
}

// py: classifier/sheet_unfold.py::_outline_covers_polygons @ 9bfb896975eb
pub fn _outline_covers_polygons(
    outline: &[[f64; 2]],
    polygons: &[Vec<[f64; 2]>],
    tol: f64,
) -> bool {
    if outline.len() < 3 || polygons.is_empty() {
        return false;
    }
    let outer = _aabb(outline);
    for poly in polygons {
        if poly.len() < 3 {
            continue;
        }
        let b = _aabb(poly);
        if b.0 < outer.0 - tol || b.1 < outer.1 - tol || b.2 > outer.2 + tol || b.3 > outer.3 + tol
        {
            return false;
        }
        for point in poly {
            if _point_near_or_in_polygon((point[0], point[1]), outline, tol) {
                continue;
            }
            return false;
        }
    }
    true
}

// py: classifier/sheet_unfold.py::_point_near_or_in_polygon @ 3b58939c81fe
pub fn _point_near_or_in_polygon(point: (f64, f64), poly: &[[f64; 2]], tol: f64) -> bool {
    if _point_in_polygon(point, poly) {
        return true;
    }
    let (px, py) = point;
    let count = poly.len();
    for index in 0..count {
        let (ax, ay) = (poly[index][0], poly[index][1]);
        let (bx, by) = (poly[(index + 1) % count][0], poly[(index + 1) % count][1]);
        if _distance_point_to_segment_2d(px, py, ax, ay, bx, by) <= tol {
            return true;
        }
    }
    false
}

// py: classifier/sheet_unfold.py::_distance_point_to_segment_2d @ 0e37291ff664
pub fn _distance_point_to_segment_2d(px: f64, py: f64, ax: f64, ay: f64, bx: f64, by: f64) -> f64 {
    let (abx, aby) = (bx - ax, by - ay);
    let length2 = abx * abx + aby * aby;
    if length2 <= 1e-18 {
        return sc_py::py_hypot(px - ax, py - ay);
    }
    let t = (((px - ax) * abx + (py - ay) * aby) / length2).clamp(0.0, 1.0);
    sc_py::py_hypot(px - (ax + t * abx), py - (ay + t * aby))
}

// py: classifier/sheet_unfold.py::_merge_near_boxes @ e55496454ed9
pub fn _merge_near_boxes(boxes: &[(f64, f64, f64, f64)], gap: f64) -> Vec<(f64, f64, f64, f64)> {
    if boxes.is_empty() {
        return Vec::new();
    }
    let mut expanded: Vec<(f64, f64, f64, f64)> = boxes
        .iter()
        .map(|b| (b.0 - gap, b.1 - gap, b.2 + gap, b.3 + gap))
        .collect();
    let mut changed = true;
    while changed {
        changed = false;
        let mut next_boxes: Vec<(f64, f64, f64, f64)> = Vec::new();
        for b in expanded {
            let mut absorbed = false;
            for existing in &mut next_boxes {
                if b.0 <= existing.2 + 1e-9
                    && existing.0 <= b.2 + 1e-9
                    && b.1 <= existing.3 + 1e-9
                    && existing.1 <= b.3 + 1e-9
                {
                    *existing = (
                        existing.0.min(b.0),
                        existing.1.min(b.1),
                        existing.2.max(b.2),
                        existing.3.max(b.3),
                    );
                    absorbed = true;
                    changed = true;
                    break;
                }
            }
            if !absorbed {
                next_boxes.push(b);
            }
        }
        expanded = next_boxes;
    }
    expanded
        .into_iter()
        .filter(|b| b.2 - b.0 > 2.0 * gap && b.3 - b.1 > 2.0 * gap)
        .map(|b| (b.0 + gap, b.1 + gap, b.2 - gap, b.3 - gap))
        .collect()
}

// py: classifier/sheet_unfold.py::_apply_flange_outer_notches @ ece5ce302bb9
pub fn _apply_flange_outer_notches(
    outline: &[[f64; 2]],
    flanges: &[Vec<[f64; 2]>],
) -> Vec<[f64; 2]> {
    let mut result = outline.to_vec();
    for flange in flanges {
        if _is_nearly_aa_rectangle(flange, 0.35) {
            continue;
        }
        if flange.len() > 24 {
            continue;
        }
        let b = _aabb(flange);
        let rect_area = _aabb_area(b).max(1e-9);
        let missing = rect_area - _polygon_area(flange).abs();
        if missing < 0.01 * rect_area || missing > 0.35 * rect_area {
            continue;
        }
        let rect = vec![[b.0, b.1], [b.2, b.1], [b.2, b.3], [b.0, b.3]];
        let Some(notch) = _boolean_difference_polygons(&rect, flange) else {
            continue;
        };
        for piece in notch {
            if piece.len() > 24 {
                continue;
            }
            if _is_corner_miter_triangle(&piece, b) {
                continue;
            }
            if let Some(cut) = _boolean_difference_polygons(&result, &piece) {
                if cut.first().map(|c| c.len() >= 3).unwrap_or(false) {
                    if let Some(best) =
                        sc_py::py_max_by_key(cut, |p| PyFloat(_polygon_area(p).abs()))
                    {
                        result = best;
                    }
                }
            }
        }
    }
    result
}

// py: classifier/sheet_unfold.py::_is_corner_miter_triangle @ 44919875dece
pub fn _is_corner_miter_triangle(piece: &[[f64; 2]], flange_box: (f64, f64, f64, f64)) -> bool {
    let cleaned = _dedupe_ring(piece);
    if cleaned.len() < 3 || cleaned.len() > 4 {
        return false;
    }
    let area = _polygon_area(&cleaned).abs();
    let box_area = _aabb_area(flange_box).max(1e-9);
    if area > 0.2 * box_area {
        return false;
    }
    let piece_box = _aabb(&cleaned);
    let width = piece_box.2 - piece_box.0;
    let height = piece_box.3 - piece_box.1;
    if width <= 1e-9 || height <= 1e-9 {
        return true;
    }
    let aspect = width.max(height) / width.min(height);
    if aspect > 2.5 {
        return false;
    }
    let corners = [
        (flange_box.0, flange_box.1),
        (flange_box.2, flange_box.1),
        (flange_box.2, flange_box.3),
        (flange_box.0, flange_box.3),
    ];
    corners.iter().any(|&(cx, cy)| {
        cleaned
            .iter()
            .any(|pt| sc_py::py_hypot(pt[0] - cx, pt[1] - cy) <= 0.75)
    })
}

// py: classifier/sheet_unfold.py::_clipper_paths @ d21f3e89b821
pub fn _clipper_paths(polygons: &[&[[f64; 2]]]) -> ClipperPaths {
    let mut paths: ClipperPaths = Vec::new();
    for poly in polygons {
        let cleaned = _ensure_ccw(&_dedupe_ring(poly));
        if cleaned.len() >= 3 {
            let path: ClipperPath = cleaned
                .iter()
                .map(|p| {
                    [
                        py_round(p[0] * SCALE, 0) as i64,
                        py_round(p[1] * SCALE, 0) as i64,
                    ]
                })
                .collect();
            paths.push(path);
        }
    }
    paths
}

// py: classifier/sheet_unfold.py::_clipper_offset @ ac3df397d28f
pub fn _clipper_offset(paths: &ClipperPaths, distance_mm: f64) -> ClipperPaths {
    let mut offset = PyclipperOffset::new(10.0, 0.25);
    let _ = offset.AddPaths(paths, JT_MITER, ET_CLOSEDPOLYGON);
    offset.Execute(distance_mm * SCALE).unwrap_or_default()
}

// py: classifier/sheet_unfold.py::_outer_loops @ e1a53829bce2
pub fn _outer_loops(paths: &ClipperPaths) -> Vec<Vec<[f64; 2]>> {
    paths
        .iter()
        .filter(|path| path.len() >= 3 && clipper_area(path) > 0.0)
        .map(|path| {
            path.iter()
                .map(|p| [(p[0] as f64) / SCALE, (p[1] as f64) / SCALE])
                .collect()
        })
        .collect()
}

// py: classifier/sheet_unfold.py::_boolean_difference_polygons @ b28ca354e619
pub fn _boolean_difference_polygons(
    subject: &[[f64; 2]],
    tool: &[[f64; 2]],
) -> Option<Vec<Vec<[f64; 2]>>> {
    let first = _clipper_paths(&[subject]);
    let second = _clipper_paths(&[tool]);
    if first.is_empty() || second.is_empty() {
        return None;
    }
    let mut clipper = Pyclipper::new();
    let _ = clipper.AddPaths(&first, PT_SUBJECT, true);
    let _ = clipper.AddPaths(&second, PT_CLIP, true);
    let mut cut = clipper
        .Execute(CT_DIFFERENCE, PFT_NONZERO, PFT_NONZERO)
        .unwrap_or_default();
    if !cut.is_empty() {
        let eroded = _clipper_offset(&cut, -0.025);
        cut = _clipper_offset(&eroded, 0.025);
    }
    let loops = _outer_loops(&cut);
    if loops.is_empty() {
        None
    } else {
        Some(loops)
    }
}

// py: classifier/sheet_unfold.py::_snap_to_rectilinear_grid @ 7d173a691dc5
pub fn _snap_to_rectilinear_grid(
    outer: &[[f64; 2]],
    polygons: &[Vec<[f64; 2]>],
    tol: f64,
) -> Vec<[f64; 2]> {
    let mut x_set: BTreeSet<PyFloat> = BTreeSet::new();
    let mut y_set: BTreeSet<PyFloat> = BTreeSet::new();
    for poly in polygons {
        let b = _aabb(poly);
        x_set.insert(PyFloat(py_round(b.0, 6)));
        x_set.insert(PyFloat(py_round(b.2, 6)));
        y_set.insert(PyFloat(py_round(b.1, 6)));
        y_set.insert(PyFloat(py_round(b.3, 6)));
    }
    if x_set.is_empty() || y_set.is_empty() {
        return outer.to_vec();
    }
    let xs: Vec<f64> = x_set.into_iter().map(|v| v.0).collect();
    let ys: Vec<f64> = y_set.into_iter().map(|v| v.0).collect();

    let snap = |value: f64, grid: &[f64]| -> f64 {
        let nearest = *grid
            .iter()
            .min_by(|a, b| PyFloat((**a - value).abs()).cmp(&PyFloat((**b - value).abs())))
            .unwrap();
        if (nearest - value).abs() <= tol {
            nearest
        } else {
            value
        }
    };

    outer
        .iter()
        .map(|point| [snap(point[0], &xs), snap(point[1], &ys)])
        .collect()
}

// py: classifier/sheet_unfold.py::_boolean_union_polygons @ ccb014baeee1
pub fn _boolean_union_polygons(polygons: &[Vec<[f64; 2]>]) -> Option<Vec<[f64; 2]>> {
    let slices: Vec<&[[f64; 2]]> = polygons.iter().map(|p| p.as_slice()).collect();
    let paths = _clipper_paths(&slices);
    if paths.is_empty() {
        return None;
    }
    let mut clipper = Pyclipper::new();
    let inflated = _clipper_offset(&paths, 0.175);
    let _ = clipper.AddPaths(&inflated, PT_SUBJECT, true);
    let union = clipper
        .Execute(CT_UNION, PFT_NONZERO, PFT_NONZERO)
        .unwrap_or_default();
    let loops = _outer_loops(&_clipper_offset(&union, -0.175));
    sc_py::py_max_by_key(loops, |p| PyFloat(_polygon_area(p).abs()))
}

// py: classifier/sheet_unfold.py::_inflate_quad @ 83a58524fdfa
pub fn _inflate_quad(quad: &[[f64; 2]], amount: f64) -> Vec<[f64; 2]> {
    if quad.len() < 4 || amount <= 0.0 {
        return quad.to_vec();
    }
    let (p0, p1, t1, t0) = (quad[0], quad[1], quad[2], quad[3]);
    let mid_p = ((p0[0] + p1[0]) * 0.5, (p0[1] + p1[1]) * 0.5);
    let mid_t = ((t0[0] + t1[0]) * 0.5, (t0[1] + t1[1]) * 0.5);
    let direction = (mid_t.0 - mid_p.0, mid_t.1 - mid_p.1);
    let length = sc_py::py_hypot(direction.0, direction.1);
    if length < 1e-12 {
        return quad.to_vec();
    }
    let unit = (direction.0 / length, direction.1 / length);
    let shift = |point: [f64; 2], scale: f64| -> [f64; 2] {
        [point[0] + unit.0 * scale, point[1] + unit.1 * scale]
    };
    vec![
        shift(p0, -amount),
        shift(p1, -amount),
        shift(t1, amount),
        shift(t0, amount),
    ]
}

// py: classifier/sheet_unfold.py::_centerline_between_flanges @ 4f989f4f65b2
pub fn _centerline_between_flanges(
    parent_poly: &[[f64; 2]],
    child_poly: &[[f64; 2]],
    span_a: [f64; 2],
    span_b: [f64; 2],
    outward: (f64, f64),
) -> Option<Vec<[f64; 2]>> {
    let parent_clip = _clip_polygon_to_segment_span(parent_poly, span_a, span_b);
    let child_clip = _clip_polygon_to_segment_span(child_poly, span_a, span_b);
    if parent_clip.len() < 3 || child_clip.len() < 3 {
        return None;
    }

    let midpoint_at = |anchor: [f64; 2]| -> Option<[f64; 2]> {
        let mut best: Option<[f64; 2]> = None;
        let mut best_gap: Option<f64> = None;
        for sign in [1.0, -1.0] {
            let direction = (outward.0 * sign, outward.1 * sign);
            let parent_edge = *sc_py::py_max_by_key(parent_clip.iter(), |p| {
                PyFloat(_dot2((p[0], p[1]), direction))
            })?;
            let child_edge = *child_clip.iter().min_by(|a, b| {
                PyFloat(_dot2((a[0], a[1]), direction))
                    .cmp(&PyFloat(_dot2((b[0], b[1]), direction)))
            })?;
            let gap = _dot2((child_edge[0], child_edge[1]), direction)
                - _dot2((parent_edge[0], parent_edge[1]), direction);
            if gap > 1e-6 && best_gap.map(|bg| gap < bg).unwrap_or(true) {
                best_gap = Some(gap);
                best = Some([
                    (parent_edge[0] + child_edge[0]) * 0.5,
                    (parent_edge[1] + child_edge[1]) * 0.5,
                ]);
            }
        }
        let best_pt = best?;
        let delta =
            _dot2((best_pt[0], best_pt[1]), outward) - _dot2((anchor[0], anchor[1]), outward);
        Some(_add2(anchor, _scale2(outward, delta)))
    };

    let start = midpoint_at(span_a)?;
    let end = midpoint_at(span_b)?;
    Some(vec![start, end])
}

// py: classifier/sheet_unfold.py::_shorten_segment_2d @ 24488851e152
pub fn _shorten_segment_2d(p0: [f64; 2], p1: [f64; 2], amount: f64) -> ([f64; 2], [f64; 2]) {
    let dx = p1[0] - p0[0];
    let dy = p1[1] - p0[1];
    let length = sc_py::py_hypot(dx, dy);
    if amount <= 0.0 || length < 2.0 * amount + 1e-9 {
        return (p0, p1);
    }
    let (ux, uy) = (dx / length, dy / length);
    (
        [p0[0] + ux * amount, p0[1] + uy * amount],
        [p1[0] - ux * amount, p1[1] - uy * amount],
    )
}

// py: classifier/sheet_unfold.py::_contour_changed @ 276575586efb
pub fn _contour_changed(before: &[[f64; 2]], after: &[[f64; 2]]) -> bool {
    let area_before = _polygon_area(before).abs();
    (area_before - _polygon_area(after).abs()).abs() > (area_before * 1e-6).max(1e-6)
}

// py: classifier/sheet_unfold.py::_clip_polygon_to_segment_span @ 8d28b154e450
pub fn _clip_polygon_to_segment_span(poly: &[[f64; 2]], a: [f64; 2], b: [f64; 2]) -> Vec<[f64; 2]> {
    let axis = _unit2((b[0] - a[0], b[1] - a[1]));
    if axis.0.abs() + axis.1.abs() < 1e-12 {
        return poly.to_vec();
    }
    let normal = (-axis.1, axis.0);
    let line_low = ((a[0], a[1]), (a[0] + normal.0, a[1] + normal.1));
    let line_high = ((b[0], b[1]), (b[0] + normal.0, b[1] + normal.1));
    let mid = ((a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5);

    let side_of = |line: ((f64, f64), (f64, f64)), point: (f64, f64)| -> f64 {
        let ((lx0, ly0), (lx1, ly1)) = line;
        (lx1 - lx0) * (point.1 - ly0) - (ly1 - ly0) * (point.0 - lx0)
    };

    let keep_low = side_of(line_low, mid);
    let keep_high = side_of(line_high, mid);
    let clipped = _clip_polygon_keep_side(poly, line_low, keep_low);
    if clipped.len() < 3 {
        return poly.to_vec();
    }
    let clipped2 = _clip_polygon_keep_side(&clipped, line_high, keep_high);
    if clipped2.len() >= 3 {
        clipped2
    } else {
        poly.to_vec()
    }
}

// py: classifier/sheet_unfold.py::_point_in_polygon @ e73ebde403c3
pub fn _point_in_polygon(point: (f64, f64), poly: &[[f64; 2]]) -> bool {
    let (x, y) = point;
    let n = poly.len();
    if n == 0 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (xi, yi) = (poly[i][0], poly[i][1]);
        let (xj, yj) = (poly[j][0], poly[j][1]);
        if (yi > y) != (yj > y) {
            let denom = if yj - yi != 0.0 { yj - yi } else { 1e-15 };
            let x_intersect = (xj - xi) * (y - yi) / denom + xi;
            if x < x_intersect {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

// py: classifier/sheet_unfold.py::_segments_properly_intersect @ 4b577c932d9a
pub fn _segments_properly_intersect(
    p1: [f64; 2],
    p2: [f64; 2],
    p3: [f64; 2],
    p4: [f64; 2],
    tol: f64,
) -> bool {
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| -> f64 {
        (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    };
    let d1 = cross(p3, p4, p1);
    let d2 = cross(p3, p4, p2);
    let d3 = cross(p1, p2, p3);
    let d4 = cross(p1, p2, p4);
    ((d1 > tol && d2 < -tol) || (d1 < -tol && d2 > tol))
        && ((d3 > tol && d4 < -tol) || (d3 < -tol && d4 > tol))
}

// py: classifier/sheet_unfold.py::_segment_is_safe_relief @ 1c9f6ae5da55
pub fn _segment_is_safe_relief(
    a: [f64; 2],
    b: [f64; 2],
    material_polys: &[Vec<[f64; 2]>],
    samples: usize,
) -> bool {
    for poly in material_polys {
        let n = poly.len();
        if n < 3 {
            continue;
        }
        for i in 0..n {
            let (c, d) = (poly[i], poly[(i + 1) % n]);
            if _segments_properly_intersect(a, b, c, d, 1e-6) {
                return false;
            }
        }
    }
    for step in 1..samples {
        let t = (step as f64) / (samples as f64);
        let point = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t);
        for poly in material_polys {
            if poly.len() >= 3 && _point_in_polygon(point, poly) {
                return false;
            }
        }
    }
    true
}

// py: classifier/sheet_unfold.py::_chain_looks_like_u_slot @ 5f4fdcbb7942
pub fn _chain_looks_like_u_slot(
    inner_points: &[[f64; 2]],
    mouth_point: [f64; 2],
    incoming_dir: &str,
) -> bool {
    if inner_points.len() < 4 {
        return false;
    }
    if incoming_dir == "h" {
        let depths: Vec<f64> = inner_points
            .iter()
            .map(|p| (p[1] - mouth_point[1]).abs())
            .collect();
        let max_depth = depths.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        if max_depth < 2.0 {
            return false;
        }
        let threshold = max_depth - (max_depth * 0.18).max(1.0);
        let floor: Vec<[f64; 2]> = inner_points
            .iter()
            .zip(depths.iter())
            .filter(|(_, &d)| d >= threshold)
            .map(|(&p, _)| p)
            .collect();
        if floor.len() < 3 {
            return false;
        }
        let max_x = floor.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max);
        let min_x = floor.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
        let span = max_x - min_x;
        return span >= (max_depth * 0.1).max(1.5);
    }
    if incoming_dir == "v" {
        let depths: Vec<f64> = inner_points
            .iter()
            .map(|p| (p[0] - mouth_point[0]).abs())
            .collect();
        let max_depth = depths.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        if max_depth < 2.0 {
            return false;
        }
        let threshold = max_depth - (max_depth * 0.18).max(1.0);
        let floor: Vec<[f64; 2]> = inner_points
            .iter()
            .zip(depths.iter())
            .filter(|(_, &d)| d >= threshold)
            .map(|(&p, _)| p)
            .collect();
        if floor.len() < 3 {
            return false;
        }
        let max_y = floor.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max);
        let min_y = floor.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
        let span = max_y - min_y;
        return span >= (max_depth * 0.1).max(1.5);
    }
    false
}

// py: classifier/sheet_unfold.py::_normalize_edge_u_slots @ f6892efa777a
pub fn _normalize_edge_u_slots(
    poly: &[[f64; 2]],
    min_depth: f64,
    max_mouth: f64,
    min_rim_edge: f64,
) -> (Vec<[f64; 2]>, i64) {
    let cleaned = _dedupe_ring(poly);
    if cleaned.len() < 8 {
        return (cleaned, 0);
    }

    let aa_dir = |a: [f64; 2], b: [f64; 2]| -> Option<&'static str> {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        if dx.abs() <= 1e-9 && dy.abs() <= 1e-9 {
            return None;
        }
        if dx.abs() <= 1e-9 {
            return Some("v");
        }
        if dy.abs() <= 1e-9 {
            return Some("h");
        }
        None
    };

    let chain_indices = |start: usize, end: usize, count: usize| -> Vec<usize> {
        let mut indices = vec![start];
        let mut cur = start;
        while cur != end {
            cur = (cur + 1) % count;
            indices.push(cur);
            if indices.len() > count {
                return Vec::new();
            }
        }
        indices
    };

    let count = cleaned.len();
    let min_y = cleaned.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
    let max_y = cleaned
        .iter()
        .map(|p| p[1])
        .fold(f64::NEG_INFINITY, f64::max);

    let mut level_len: BTreeMap<PyFloat, f64> = BTreeMap::new();
    for index in 0..count {
        let a_pt = cleaned[index];
        let b_pt = cleaned[(index + 1) % count];
        if aa_dir(a_pt, b_pt) != Some("h") {
            continue;
        }
        let span = (b_pt[0] - a_pt[0]).abs();
        if span < 5.0 {
            continue;
        }
        let key = PyFloat(py_round(a_pt[1], 3));
        *level_len.entry(key).or_insert(0.0) += span;
    }
    let mut rim_ys: Vec<f64> = Vec::new();
    let mut rim_seen: BTreeSet<PyFloat> = BTreeSet::new();
    for y in [py_round(min_y, 6), py_round(max_y, 6)] {
        if rim_seen.insert(PyFloat(y)) {
            rim_ys.push(y);
        }
    }
    for (&y_k, &length) in &level_len {
        let y = y_k.0;
        let near_extreme = (y - min_y).abs() <= 3.0 || (y - max_y).abs() <= 3.0;
        if (near_extreme && length >= min_rim_edge) || length >= 50.0 {
            if rim_seen.insert(PyFloat(y)) {
                rim_ys.push(y);
            }
        }
    }

    let mut slots: Vec<(usize, usize)> = Vec::new();
    let mut covered: BTreeSet<usize> = BTreeSet::new();

    for rim_y in rim_ys {
        for start in 0..count {
            if covered.contains(&start) {
                continue;
            }
            let a_pt = cleaned[start];
            let prev = cleaned[(start + count - 1) % count];
            if aa_dir(prev, a_pt) != Some("h") {
                continue;
            }
            if (a_pt[1] - rim_y).abs() > 0.5 {
                continue;
            }
            let mut best: Option<(usize, Vec<usize>)> = None;
            let step_limit = (count - 1).min(96);
            for step in 2..step_limit {
                let idx = (start + step) % count;
                let nxt = cleaned[(idx + 1) % count];
                if aa_dir(cleaned[idx], nxt) != Some("h") {
                    continue;
                }
                let e_pt = cleaned[idx];
                if (e_pt[1] - a_pt[1]).abs() > 0.35 {
                    continue;
                }
                let mouth_span = (e_pt[0] - a_pt[0]).abs();
                if mouth_span < 1.5 || mouth_span > max_mouth {
                    continue;
                }
                let chain_idx = chain_indices(start, idx, count);
                let max_chain = 48usize.max((mouth_span * 8.0) as usize + 24);
                if chain_idx.len() < 6 || chain_idx.len() > max_chain {
                    continue;
                }
                let inner: Vec<[f64; 2]> = chain_idx[1..chain_idx.len() - 1]
                    .iter()
                    .map(|&i| cleaned[i])
                    .collect();
                if !_chain_looks_like_u_slot(&inner, a_pt, "h") {
                    continue;
                }
                let depth = inner
                    .iter()
                    .map(|p| (p[1] - a_pt[1]).abs())
                    .fold(f64::NEG_INFINITY, f64::max);
                if depth < min_depth {
                    continue;
                }
                let ring_frac = (chain_idx.len() as f64) / (count.max(1) as f64);
                if depth > (mouth_span * 5.0).max(80.0) {
                    continue;
                }
                if ring_frac > 0.45 && depth > (mouth_span * 3.0).max(35.0) {
                    continue;
                }
                if best
                    .as_ref()
                    .map(|b| chain_idx.len() < b.1.len())
                    .unwrap_or(true)
                {
                    best = Some((idx, chain_idx));
                }
            }
            let Some((end, chain_idx)) = best else {
                continue;
            };
            if chain_idx.iter().any(|i| covered.contains(i)) {
                continue;
            }
            for i in chain_idx {
                covered.insert(i);
            }
            slots.push((start, end));
        }
    }

    if slots.is_empty() {
        return (cleaned, 0);
    }

    let mut slot_by_start: IndexMap<usize, usize> = IndexMap::new();
    let mut used: BTreeSet<usize> = BTreeSet::new();
    for &(start, end) in &slots {
        slot_by_start.insert(start, end);
        for i in chain_indices(start, end, count) {
            used.insert(i);
        }
    }

    let mut rebuilt: Vec<[f64; 2]> = Vec::new();
    let mut normalized: i64 = 0;

    for (index, &point) in cleaned.iter().enumerate() {
        if used.contains(&index) && !slot_by_start.contains_key(&index) {
            continue;
        }
        let Some(&end) = slot_by_start.get(&index) else {
            rebuilt.push(point);
            continue;
        };
        let chain_idx = chain_indices(index, end, count);
        let a_pt = cleaned[index];
        let e_pt = cleaned[end];
        let inner: Vec<[f64; 2]> = chain_idx[1..chain_idx.len() - 1]
            .iter()
            .map(|&i| cleaned[i])
            .collect();
        let mouth_left = a_pt[0].min(e_pt[0]);
        let mouth_right = a_pt[0].max(e_pt[0]);
        let mouth_y = a_pt[1];
        let depths: Vec<f64> = inner.iter().map(|p| (p[1] - mouth_y).abs()).collect();
        let max_depth = depths.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let floor_band = ((mouth_right - mouth_left) * 0.55).max(0.75);
        let floor: Vec<[f64; 2]> = inner
            .iter()
            .zip(depths.iter())
            .filter(|(_, &d)| d >= max_depth - floor_band)
            .map(|(&p, _)| p)
            .collect();
        if floor.len() < 3 {
            for &i in &chain_idx {
                rebuilt.push(cleaned[i]);
            }
            continue;
        }

        let wall_x_from_mouth = |mouth_x: f64, side: &str| -> f64 {
            let pts: Vec<[f64; 2]> = if side == "left" {
                inner.clone()
            } else {
                inner.iter().copied().rev().collect()
            };
            if pts.is_empty() {
                return mouth_x;
            }
            let p0 = pts[0];
            if (p0[1] - mouth_y).abs() <= 1.0 && (p0[0] - mouth_x).abs() > 0.35 {
                if side == "left" && p0[0] > mouth_x {
                    return p0[0];
                }
                if side == "right" && p0[0] < mouth_x {
                    return p0[0];
                }
            }
            if pts.len() >= 2 && (p0[0] - mouth_x).abs() <= 0.25 && (p0[1] - mouth_y).abs() <= 2.0 {
                let p1 = pts[1];
                if (p1[1] - p0[1]).abs() <= 0.35 && (p1[0] - mouth_x).abs() > 0.35 {
                    if side == "left" && p1[0] > mouth_x {
                        return p1[0];
                    }
                    if side == "right" && p1[0] < mouth_x {
                        return p1[0];
                    }
                }
            }
            mouth_x
        };

        let mut left_x = wall_x_from_mouth(mouth_left, "left");
        let mut right_x = wall_x_from_mouth(mouth_right, "right");
        let core: Vec<[f64; 2]> = inner
            .iter()
            .copied()
            .filter(|p| (p[1] - mouth_y).abs() > 2.0)
            .collect();
        if core.len() >= 2 {
            let cmin = core.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
            let cmax = core.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max);
            left_x = left_x.min(cmin);
            right_x = right_x.max(cmax);
        }
        if right_x - left_x < 1.5 {
            left_x = mouth_left;
            right_x = mouth_right;
        }
        let radius = 0.5 * (right_x - left_x);
        if radius < 0.75 {
            for &i in &chain_idx {
                rebuilt.push(cleaned[i]);
            }
            continue;
        }
        let deepest =
            *sc_py::py_max_by_key(inner.iter(), |p| PyFloat((p[1] - mouth_y).abs())).unwrap();
        let sign = if deepest[1] > mouth_y { 1.0 } else { -1.0 };
        let center_x = 0.5 * (left_x + right_x);
        let center_y = mouth_y + sign * (max_depth - radius);
        let (start_x, end_x, angles): (f64, f64, Vec<f64>) = if a_pt[0] <= e_pt[0] {
            (
                left_x,
                right_x,
                (0..17).map(|i| PI * (1.0 - (i as f64) / 16.0)).collect(),
            )
        } else {
            (
                right_x,
                left_x,
                (0..17).map(|i| PI * ((i as f64) / 16.0)).collect(),
            )
        };
        let arc_pts: Vec<[f64; 2]> = angles
            .iter()
            .map(|&theta| {
                [
                    center_x + radius * theta.cos(),
                    center_y + sign * radius * theta.sin(),
                ]
            })
            .collect();
        rebuilt.push([start_x, mouth_y]);
        rebuilt.push([start_x, center_y]);
        rebuilt.extend(arc_pts);
        rebuilt.push([end_x, center_y]);
        rebuilt.push([end_x, mouth_y]);
        normalized += 1;
    }

    let cleaned_ring = _dedupe_ring(&rebuilt);
    let (cleaned_ring, nib_count) = _remove_rim_ba_nibs(&cleaned_ring, 5.0, 2.0, 25.0);
    let (cleaned_ring, step_count) = _flatten_rim_ba_step_bumps(&cleaned_ring, 4.0, 8.0);
    (cleaned_ring, normalized + nib_count + step_count)
}

// py: classifier/sheet_unfold.py::_flatten_rim_ba_step_bumps @ bdd418b1525b
pub fn _flatten_rim_ba_step_bumps(
    poly: &[[f64; 2]],
    max_bump_width: f64,
    max_bump_extra: f64,
) -> (Vec<[f64; 2]>, i64) {
    let mut cleaned = _dedupe_ring(poly);
    if cleaned.len() < 10 {
        return (cleaned, 0);
    }

    let aa_dir = |a: [f64; 2], b: [f64; 2]| -> Option<&'static str> {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        if dx.abs() <= 1e-9 && dy.abs() <= 1e-9 {
            return None;
        }
        if dx.abs() <= 1e-9 {
            return Some("v");
        }
        if dy.abs() <= 1e-9 {
            return Some("h");
        }
        None
    };

    let min_y = cleaned.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
    let max_y = cleaned
        .iter()
        .map(|p| p[1])
        .fold(f64::NEG_INFINITY, f64::max);
    let mut removed: i64 = 0;
    for _ in 0..8 {
        let count = cleaned.len();
        let mut found: Option<(usize, usize, f64)> = None;
        for start in 0..count {
            let a_pt = cleaned[start];
            if (a_pt[1] - min_y).abs() > 3.0 && (a_pt[1] - max_y).abs() > 3.0 {
                continue;
            }
            let prev = cleaned[(start + count - 1) % count];
            if aa_dir(prev, a_pt) != Some("h") {
                continue;
            }
            let mut idxs = vec![start];
            let mut cur = start;
            let mut peak_y = a_pt[1];
            let mut ledge_idx: Option<usize> = None;
            for _step in 1..10 {
                cur = (cur + 1) % count;
                idxs.push(cur);
                let pt = cleaned[cur];
                if (pt[1] - a_pt[1]).abs() > (peak_y - a_pt[1]).abs() {
                    peak_y = pt[1];
                }
                let nxt = cleaned[(cur + 1) % count];
                if aa_dir(pt, nxt) == Some("h") && (nxt[0] - pt[0]).abs() >= 10.0 {
                    let dy = (pt[1] - a_pt[1]).abs();
                    if (2.0..=30.0).contains(&dy) && dy + 0.5 < (peak_y - a_pt[1]).abs() {
                        ledge_idx = Some(cur);
                        break;
                    }
                }
            }
            let Some(li) = ledge_idx else {
                continue;
            };
            if idxs.len() < 4 {
                continue;
            }
            let xs: Vec<f64> = idxs.iter().map(|&i| cleaned[i][0]).collect();
            let x_span = xs.iter().copied().fold(f64::NEG_INFINITY, f64::max)
                - xs.iter().copied().fold(f64::INFINITY, f64::min);
            if x_span > max_bump_width + (cleaned[li][0] - a_pt[0]).abs() {
                let peak_points: Vec<[f64; 2]> = idxs
                    .iter()
                    .map(|&i| cleaned[i])
                    .filter(|p| ((p[1] - a_pt[1]).abs() - (peak_y - a_pt[1]).abs()).abs() <= 0.75)
                    .collect();
                if peak_points.is_empty() {
                    continue;
                }
                let pmax = peak_points
                    .iter()
                    .map(|p| p[0])
                    .fold(f64::NEG_INFINITY, f64::max);
                let pmin = peak_points
                    .iter()
                    .map(|p| p[0])
                    .fold(f64::INFINITY, f64::min);
                if pmax - pmin > max_bump_width {
                    continue;
                }
            }
            let extra = (peak_y - cleaned[li][1]).abs();
            if extra < 0.75 || extra > max_bump_extra {
                continue;
            }
            found = Some((start, li, cleaned[li][1]));
            break;
        }
        let Some((start, ledge_idx, ledge_y)) = found else {
            break;
        };
        let ledge_x = cleaned[ledge_idx][0];
        let mouth_x = cleaned[start][0];
        let mut new_ring: Vec<[f64; 2]> = Vec::new();
        let mut idx = 0;
        while idx < count {
            if idx == start {
                new_ring.push(cleaned[start]);
                new_ring.push([mouth_x, ledge_y]);
                new_ring.push([ledge_x, ledge_y]);
                idx = if ledge_idx > start {
                    ledge_idx + 1
                } else {
                    count
                };
                continue;
            }
            if start < ledge_idx && start < idx && idx < ledge_idx {
                idx += 1;
                continue;
            }
            if ledge_idx < start && (idx > start || idx < ledge_idx) {
                idx += 1;
                continue;
            }
            new_ring.push(cleaned[idx]);
            idx += 1;
        }
        cleaned = _dedupe_ring(&new_ring);
        removed += 1;
    }
    (cleaned, removed)
}

// py: classifier/sheet_unfold.py::_remove_rim_ba_nibs @ 10fe396df920
pub fn _remove_rim_ba_nibs(
    poly: &[[f64; 2]],
    max_width: f64,
    min_depth: f64,
    max_depth: f64,
) -> (Vec<[f64; 2]>, i64) {
    let mut cleaned = _dedupe_ring(poly);
    if cleaned.len() < 8 {
        return (cleaned, 0);
    }

    let aa_dir = |a: [f64; 2], b: [f64; 2]| -> Option<&'static str> {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        if dx.abs() <= 1e-9 && dy.abs() <= 1e-9 {
            return None;
        }
        if dx.abs() <= 1e-9 {
            return Some("v");
        }
        if dy.abs() <= 1e-9 {
            return Some("h");
        }
        None
    };

    let min_y = cleaned.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
    let max_y = cleaned
        .iter()
        .map(|p| p[1])
        .fold(f64::NEG_INFINITY, f64::max);
    let on_rim = |y: f64| -> bool { (y - min_y).abs() <= 3.0 || (y - max_y).abs() <= 3.0 };

    let mut removed: i64 = 0;
    for _ in 0..16 {
        let count = cleaned.len();
        let mut found: Option<(usize, usize)> = None;
        for start in 0..count {
            let a_pt = cleaned[start];
            if !on_rim(a_pt[1]) {
                continue;
            }
            let prev = cleaned[(start + count - 1) % count];
            if aa_dir(prev, a_pt) != Some("h") {
                continue;
            }
            let mut idxs = vec![start];
            let mut cur = start;
            let mut returned = false;
            for step in 1..8 {
                cur = (cur + 1) % count;
                idxs.push(cur);
                if (cleaned[cur][1] - a_pt[1]).abs() <= 0.5 && step >= 3 {
                    let nxt = cleaned[(cur + 1) % count];
                    if aa_dir(cleaned[cur], nxt) == Some("h")
                        || (cleaned[cur][1] - nxt[1]).abs() <= 0.5
                    {
                        returned = true;
                        break;
                    }
                }
            }
            if !returned {
                continue;
            }
            let end = *idxs.last().unwrap();
            if end == start || idxs.len() < 4 {
                continue;
            }
            let width = (cleaned[end][0] - a_pt[0]).abs();
            if width < 0.4 || width > max_width {
                continue;
            }
            let inner: Vec<[f64; 2]> = idxs[1..idxs.len() - 1]
                .iter()
                .map(|&i| cleaned[i])
                .collect();
            if inner.is_empty() {
                continue;
            }
            let depth = inner
                .iter()
                .map(|p| (p[1] - a_pt[1]).abs())
                .fold(f64::NEG_INFINITY, f64::max);
            if depth < min_depth || depth > max_depth {
                continue;
            }
            let deep: Vec<[f64; 2]> = inner
                .iter()
                .copied()
                .filter(|p| (p[1] - a_pt[1]).abs() >= depth - 0.75)
                .collect();
            if deep.len() >= 3 {
                let dmax = deep.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max);
                let dmin = deep.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
                if dmax - dmin >= (width * 0.45).max(1.5) {
                    continue;
                }
            }
            found = Some((start, end));
            break;
        }
        let Some((start, end)) = found else {
            break;
        };
        let mut new_ring: Vec<[f64; 2]> = Vec::new();
        let mut idx = 0;
        while idx < count {
            if idx == start {
                new_ring.push(cleaned[start]);
                new_ring.push(cleaned[end]);
                idx = if end > start { end + 1 } else { count };
                continue;
            }
            if start < end && start < idx && idx < end {
                idx += 1;
                continue;
            }
            if end < start && (idx > start || idx < end) {
                idx += 1;
                continue;
            }
            new_ring.push(cleaned[idx]);
            idx += 1;
        }
        cleaned = _dedupe_ring(&new_ring);
        removed += 1;
    }
    (cleaned, removed)
}
