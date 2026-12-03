//! Part 04 of `classifier/sheet_unfold.py` (25 functions).

use std::collections::BTreeSet;

use sc_py::{py_round, IndexMap, JsonMap, PyFloat, Value};

use super::*;

// py: classifier/sheet_unfold.py::_apply_safe_open_corner_diagonals @ 9f46de2eea0a
pub fn _apply_safe_open_corner_diagonals(
    poly: &[[f64; 2]],
    flange_polygons: &[Vec<[f64; 2]>],
    bend_outline_rects: &[Vec<[f64; 2]>],
    min_depth: f64,
    max_depth: f64,
) -> (Vec<[f64; 2]>, i64) {
    let mut cleaned = _dedupe_ring(poly);
    if cleaned.len() < 5 {
        return (cleaned, 0);
    }

    let material_polys: Vec<Vec<[f64; 2]>> = flange_polygons
        .iter()
        .chain(bend_outline_rects.iter())
        .filter(|p| p.len() >= 3)
        .cloned()
        .collect();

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

    let seg_len = |a: [f64; 2], b: [f64; 2]| -> f64 { sc_py::py_hypot(b[0] - a[0], b[1] - a[1]) };

    let mut relief_count: i64 = 0;
    for _ in 0..32 {
        let count = cleaned.len();
        if count < 5 {
            break;
        }
        let area = _polygon_area(&cleaned);
        let ccw = area >= 0.0;
        let long_min = max_depth * 1.5;

        let edge_len = |i: usize| -> f64 { seg_len(cleaned[i], cleaned[(i + 1) % count]) };
        let is_long = |i: usize| -> bool {
            edge_len(i) >= long_min && aa_dir(cleaned[i], cleaned[(i + 1) % count]).is_some()
        };
        let is_short = |i: usize| -> bool { edge_len(i) <= max_depth };

        let mut applied = false;
        for start in 0..count {
            let prev_edge = (start + count - 1) % count;
            if !(is_long(prev_edge) && is_short(start)) {
                continue;
            }
            let mut idx = start;
            let mut end: Option<usize> = None;
            for _step in 0..(count - 1) {
                if is_long(idx) {
                    end = Some(idx);
                    break;
                }
                if !is_short(idx) {
                    end = None;
                    break;
                }
                idx = (idx + 1) % count;
                if idx == start {
                    break;
                }
            }
            let Some(end) = end else {
                continue;
            };
            if end == start {
                continue;
            }

            let mut chain_idx = vec![start];
            let mut cur = start;
            while cur != end {
                cur = (cur + 1) % count;
                chain_idx.push(cur);
                if chain_idx.len() > count {
                    chain_idx.clear();
                    break;
                }
            }
            if chain_idx.len() < 4 {
                continue;
            }

            let a_pt = cleaned[start];
            let e_pt = cleaned[end];
            let incoming_dir = aa_dir(cleaned[prev_edge], a_pt);
            let outgoing_dir = aa_dir(e_pt, cleaned[(end + 1) % count]);
            let Some(inc_dir) = incoming_dir else {
                continue;
            };
            if incoming_dir != outgoing_dir {
                continue;
            }
            let same_wall = (inc_dir == "v" && (a_pt[0] - e_pt[0]).abs() <= 1e-6)
                || (inc_dir == "h" && (a_pt[1] - e_pt[1]).abs() <= 1e-6);
            if !same_wall {
                continue;
            }

            let inner_points: Vec<[f64; 2]> = chain_idx[1..chain_idx.len() - 1]
                .iter()
                .map(|&index| cleaned[index])
                .collect();
            if inner_points.is_empty() {
                continue;
            }
            if _chain_looks_like_u_slot(&inner_points, a_pt, inc_dir) {
                continue;
            }
            let tips_raw: Vec<[f64; 2]> = if inc_dir == "v" {
                let projected_mid = (a_pt[1] + e_pt[1]) * 0.5;
                let deepest_point =
                    *sc_py::py_max_by_key(inner_points.iter(), |p| PyFloat((p[0] - a_pt[0]).abs()))
                        .unwrap();
                let depth_sign = if deepest_point[0] > a_pt[0] {
                    1.0
                } else {
                    -1.0
                };
                let mut depth_set: BTreeSet<PyFloat> = BTreeSet::new();
                for pt in &inner_points {
                    depth_set.insert(PyFloat(py_round((pt[0] - a_pt[0]).abs(), 6)));
                }
                depth_set
                    .into_iter()
                    .rev()
                    .map(|d| [a_pt[0] + depth_sign * d.0, projected_mid])
                    .collect()
            } else {
                let projected_mid = (a_pt[0] + e_pt[0]) * 0.5;
                let deepest_point =
                    *sc_py::py_max_by_key(inner_points.iter(), |p| PyFloat((p[1] - a_pt[1]).abs()))
                        .unwrap();
                let depth_sign = if deepest_point[1] > a_pt[1] {
                    1.0
                } else {
                    -1.0
                };
                let mut depth_set: BTreeSet<PyFloat> = BTreeSet::new();
                for pt in &inner_points {
                    depth_set.insert(PyFloat(py_round((pt[1] - a_pt[1]).abs(), 6)));
                }
                depth_set
                    .into_iter()
                    .rev()
                    .map(|d| [projected_mid, a_pt[1] + depth_sign * d.0])
                    .collect()
            };
            let tips: Vec<[f64; 2]> = tips_raw
                .into_iter()
                .filter(|&tip| {
                    (tip[0] - a_pt[0]).abs().max((tip[1] - a_pt[1]).abs()) >= min_depth
                        && aa_dir(a_pt, tip).is_none()
                        && aa_dir(tip, e_pt).is_none()
                        && _segment_is_safe_relief(a_pt, tip, &material_polys, 9)
                        && _segment_is_safe_relief(tip, e_pt, &material_polys, 9)
                })
                .collect();
            if tips.is_empty() {
                continue;
            }
            let tip = tips[0];

            if seg_len(a_pt, e_pt) < min_depth {
                continue;
            }

            let mut has_concave = false;
            for k in 1..(chain_idx.len() - 1) {
                let p_prev = cleaned[chain_idx[k - 1]];
                let p_cur = cleaned[chain_idx[k]];
                let p_next = cleaned[chain_idx[k + 1]];
                let (ux, uy) = (p_cur[0] - p_prev[0], p_cur[1] - p_prev[1]);
                let (vx, vy) = (p_next[0] - p_cur[0], p_next[1] - p_cur[1]);
                let cross = ux * vy - uy * vx;
                if if ccw { cross < 0.0 } else { cross > 0.0 } {
                    has_concave = true;
                    break;
                }
            }
            if !has_concave {
                continue;
            }

            let used: BTreeSet<usize> = chain_idx.into_iter().collect();
            let mut rebuilt: Vec<[f64; 2]> = Vec::new();
            for (i, &point) in cleaned.iter().enumerate() {
                if i == start {
                    rebuilt.push(a_pt);
                    rebuilt.push(tip);
                    rebuilt.push(e_pt);
                    continue;
                }
                if used.contains(&i) {
                    continue;
                }
                rebuilt.push(point);
            }
            cleaned = _dedupe_ring(&rebuilt);
            relief_count += 1;
            applied = true;
            break;
        }

        if !applied {
            break;
        }
    }

    (cleaned, relief_count)
}

// py: classifier/sheet_unfold.py::_square_cap_side_exterior_junctions @ a3894cb5a06d
pub fn _square_cap_side_exterior_junctions(
    poly: &[[f64; 2]],
    flange_polygons: &[Vec<[f64; 2]>],
    tol: f64,
) -> (Vec<[f64; 2]>, i64) {
    let mut cleaned = _dedupe_ring(poly);
    if cleaned.len() < 4 || flange_polygons.len() < 2 {
        return (cleaned, 0);
    }

    let (min_x, min_y, max_x, max_y) = _aabb(&cleaned);
    let blank_w = max_x - min_x;
    let blank_h = max_y - min_y;
    if blank_w < 1.0 || blank_h < 1.0 {
        return (cleaned, 0);
    }

    let boxes: Vec<(f64, f64, f64, f64)> = flange_polygons.iter().map(|f| _aabb(f)).collect();
    let orientations: Vec<&'static str> = flange_polygons
        .iter()
        .map(|f| _flange_orientation(f))
        .collect();

    let near = |a: [f64; 2], b: [f64; 2]| -> bool {
        (a[0] - b[0]).abs() <= tol && (a[1] - b[1]).abs() <= tol
    };
    let is_aa = |a: [f64; 2], b: [f64; 2]| -> bool {
        (a[0] - b[0]).abs() <= 1e-6 || (a[1] - b[1]).abs() <= 1e-6
    };

    let mut junctions: Vec<([f64; 2], [f64; 2], [f64; 2])> = Vec::new();
    let corner_specs = [
        ("bottom", max_y, min_x, "left"),
        ("bottom", max_y, max_x, "right"),
        ("top", min_y, min_x, "left"),
        ("top", min_y, max_x, "right"),
    ];
    for (cap_edge, cap_y, side_x, side) in corner_specs {
        let mut cap_candidates: Vec<(usize, (f64, f64, f64, f64))> = Vec::new();
        for (index, (&b, &orient)) in boxes.iter().zip(orientations.iter()).enumerate() {
            if orient != "horizontal" {
                continue;
            }
            let cap_span = b.2 - b.0;
            if cap_span > blank_w * 0.92 {
                continue;
            }
            if cap_edge == "bottom" && (b.3 - cap_y).abs() > tol {
                continue;
            }
            if cap_edge == "top" && (b.1 - cap_y).abs() > tol {
                continue;
            }
            cap_candidates.push((index, b));
        }
        let cap_idx: Option<usize> = if cap_candidates.len() == 1 {
            Some(cap_candidates[0].0)
        } else if !cap_candidates.is_empty() {
            cap_candidates
                .iter()
                .min_by(|a, b| {
                    let da = ((if cap_edge == "top" { a.1 .1 } else { a.1 .3 }) - cap_y).abs();
                    let db = ((if cap_edge == "top" { b.1 .1 } else { b.1 .3 }) - cap_y).abs();
                    PyFloat(da).cmp(&PyFloat(db))
                })
                .map(|x| x.0)
        } else {
            None
        };

        let mut side_candidates: Vec<(usize, (f64, f64, f64, f64))> = Vec::new();
        for (index, (&b, &orient)) in boxes.iter().zip(orientations.iter()).enumerate() {
            if orient != "vertical" {
                continue;
            }
            if side == "left" && (b.0 - side_x).abs() > tol {
                continue;
            }
            if side == "right" && (b.2 - side_x).abs() > tol {
                continue;
            }
            side_candidates.push((index, b));
        }
        let Some(cap_idx) = cap_idx else {
            continue;
        };
        if side_candidates.is_empty() {
            continue;
        }
        let cap_box = boxes[cap_idx];
        let mut side_idx = if cap_edge == "bottom" {
            let target_y = cap_box.1;
            let best = sc_py::py_max_by_key(side_candidates.iter(), |c| PyFloat(c.1 .3))
                .unwrap()
                .0;
            if (boxes[best].3 - target_y).abs() > 25.0 {
                side_candidates
                    .iter()
                    .min_by(|a, b| {
                        PyFloat((a.1 .3 - target_y).abs()).cmp(&PyFloat((b.1 .3 - target_y).abs()))
                    })
                    .unwrap()
                    .0
            } else {
                best
            }
        } else {
            let target_y = cap_box.3;
            let best = side_candidates
                .iter()
                .min_by(|a, b| PyFloat(a.1 .1).cmp(&PyFloat(b.1 .1)))
                .unwrap()
                .0;
            if (boxes[best].1 - target_y).abs() > 25.0 {
                side_candidates
                    .iter()
                    .min_by(|a, b| {
                        PyFloat((a.1 .1 - target_y).abs()).cmp(&PyFloat((b.1 .1 - target_y).abs()))
                    })
                    .unwrap()
                    .0
            } else {
                best
            }
        };
        let side_box = boxes[side_idx];
        let _ = &mut side_idx;
        let max_off = (tol * 4.0).max(3.0);
        if side == "left" && (cap_box.0 - side_x).abs() > max_off {
            continue;
        }
        if side == "right" && (cap_box.2 - side_x).abs() > max_off {
            continue;
        }
        let (cap_corner_raw, side_y, side_point_raw) = if side == "left" {
            let cc = [
                cap_box.0,
                if cap_edge == "bottom" {
                    cap_box.3
                } else {
                    cap_box.1
                },
            ];
            let sy = if cap_edge == "bottom" {
                side_box.3
            } else {
                side_box.1
            };
            (cc, sy, [side_box.0, sy])
        } else {
            let cc = [
                cap_box.2,
                if cap_edge == "bottom" {
                    cap_box.3
                } else {
                    cap_box.1
                },
            ];
            let sy = if cap_edge == "bottom" {
                side_box.3
            } else {
                side_box.1
            };
            (cc, sy, [side_box.2, sy])
        };
        let cap_corner = [
            py_round(cap_corner_raw[0], 6),
            py_round(cap_corner_raw[1], 6),
        ];
        let knee = [py_round(cap_corner_raw[0], 6), py_round(side_y, 6)];
        let side_point = [
            py_round(side_point_raw[0], 6),
            py_round(side_point_raw[1], 6),
        ];
        if near(cap_corner, side_point) || near(knee, side_point) {
            continue;
        }
        junctions.push((cap_corner, knee, side_point));
    }

    let mut squared: i64 = 0;
    for (cap_corner, knee, side_point) in junctions {
        let count = cleaned.len();
        let cap_index = cleaned.iter().position(|&pt| near(pt, cap_corner));
        let side_index = cleaned.iter().position(|&pt| near(pt, side_point));
        let (Some(cap_index), Some(side_index)) = (cap_index, side_index) else {
            continue;
        };
        if cap_index == side_index {
            continue;
        }

        let chain_indices = |start: usize, end: usize| -> Vec<usize> {
            if start <= end {
                (start..=end).collect()
            } else {
                (start..count).chain(0..=end).collect()
            }
        };

        let diagonal_count = |indices: &[usize]| -> usize {
            indices
                .windows(2)
                .filter(|w| !is_aa(cleaned[w[0]], cleaned[w[1]]))
                .count()
        };

        let chain_length = |indices: &[usize]| -> f64 {
            indices
                .windows(2)
                .map(|w| {
                    sc_py::py_hypot(
                        cleaned[w[1]][0] - cleaned[w[0]][0],
                        cleaned[w[1]][1] - cleaned[w[0]][1],
                    )
                })
                .sum()
        };

        let forward_chain = chain_indices(cap_index, side_index);
        let backward_chain = chain_indices(side_index, cap_index);
        let forward_diags = diagonal_count(&forward_chain);
        let backward_diags = diagonal_count(&backward_chain);
        if forward_diags == 0 && backward_diags == 0 {
            continue;
        }
        let (from_index, to_index, chain) = if forward_diags > 0
            && (backward_diags == 0 || forward_chain.len() <= backward_chain.len())
        {
            (cap_index, side_index, forward_chain)
        } else if backward_diags > 0 {
            (side_index, cap_index, backward_chain)
        } else {
            continue;
        };
        if chain.len() > 6 || chain_length(&chain) > 35.0 {
            continue;
        }

        let interior: BTreeSet<usize> = chain[1..chain.len() - 1].iter().copied().collect();
        let mut rebuilt: Vec<[f64; 2]> = Vec::new();
        for (index, &point) in cleaned.iter().enumerate() {
            if interior.contains(&index) {
                continue;
            }
            if index == from_index {
                rebuilt.push(point);
                rebuilt.push(knee);
                rebuilt.push(if from_index == side_index {
                    cap_corner
                } else {
                    side_point
                });
                continue;
            }
            if index == to_index && rebuilt.last().map(|&p| near(p, point)).unwrap_or(false) {
                continue;
            }
            rebuilt.push(point);
        }
        let candidate = _dedupe_ring(&rebuilt);
        if !_outline_covers_polygons(&candidate, flange_polygons, 0.5) {
            continue;
        }
        cleaned = candidate;
        squared += 1;
    }

    (cleaned, squared)
}

// py: classifier/sheet_unfold.py::_collapse_micro_corner_stairs @ ebbcc5715d60
pub fn _collapse_micro_corner_stairs(
    poly: &[[f64; 2]],
    flange_polygons: &[Vec<[f64; 2]>],
    max_step: f64,
) -> (Vec<[f64; 2]>, i64) {
    let mut cleaned = _dedupe_ring(poly);
    if cleaned.len() < 6 {
        return (cleaned, 0);
    }

    let max_micro = max_step * 1.35;

    let aa_dir = |a: [f64; 2], b: [f64; 2]| -> Option<&'static str> {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let el = sc_py::py_hypot(dx, dy);
        if el <= 1e-9 {
            return None;
        }
        let aa_tol = (el * 0.01).max(0.12);
        if dx.abs() <= aa_tol {
            return Some("v");
        }
        if dy.abs() <= aa_tol {
            return Some("h");
        }
        None
    };

    let seg_len = |a: [f64; 2], b: [f64; 2]| -> f64 { sc_py::py_hypot(b[0] - a[0], b[1] - a[1]) };

    type StairKey = (PyFloat, PyFloat, PyFloat, PyFloat);

    let find_stair = |ring: &[[f64; 2]],
                      skip_keys: &BTreeSet<StairKey>|
     -> Option<(usize, usize, [f64; 2], [f64; 2])> {
        let count = ring.len();
        for i in 0..count {
            let p0 = ring[i];
            let p1 = ring[(i + 1) % count];
            let Some(d0) = aa_dir(p0, p1) else {
                continue;
            };
            if seg_len(p0, p1) < max_step * 2.0 {
                continue;
            }
            let mut idxs = vec![i, (i + 1) % count];
            let mut cur = (i + 1) % count;
            let mut last_dir = d0;
            let mut ok = true;
            let mut collinear_exit = false;
            let mut turned = false;
            let mut broke = false;
            for _step in 0..8 {
                let nxt = (cur + 1) % count;
                let el = seg_len(ring[cur], ring[nxt]);
                if el <= 1e-9 {
                    idxs.push(nxt);
                    cur = nxt;
                    continue;
                }
                let Some(d) = aa_dir(ring[cur], ring[nxt]) else {
                    ok = false;
                    broke = true;
                    break;
                };
                if el >= max_step * 2.0 && d != d0 && d != last_dir && turned {
                    idxs.push(nxt);
                    broke = true;
                    break;
                }
                if el >= max_step * 2.0 && d != d0 && d == last_dir && turned {
                    collinear_exit = true;
                    broke = true;
                    break;
                }
                idxs.push(nxt);
                if el > max_micro && !(d == d0 && el >= max_step * 2.0 && !turned) {
                    ok = false;
                    broke = true;
                    break;
                }
                if d != d0 {
                    turned = true;
                }
                cur = nxt;
                last_dir = d;
            }
            if !broke {
                ok = false;
            }
            if !ok || !turned || idxs.len() < 4 {
                continue;
            }

            let (end_idx, exit_pt, d_exit, stair_pts, micro) = if collinear_exit {
                let end_idx = cur;
                let exit_pt = ring[end_idx];
                let d_exit = Some(last_dir);
                let stair_pts: Vec<[f64; 2]> = idxs.iter().map(|&j| ring[j]).collect();
                let mut micro: Vec<[f64; 2]> = idxs[1..].iter().map(|&j| ring[j]).collect();
                if micro.is_empty() {
                    micro = stair_pts.clone();
                }
                (end_idx, exit_pt, d_exit, stair_pts, micro)
            } else {
                let end_idx = *idxs.last().unwrap();
                let exit_prev = ring[idxs[idxs.len() - 2]];
                let exit_pt = ring[end_idx];
                let d_exit = aa_dir(exit_prev, exit_pt);
                if d_exit.is_none() || seg_len(exit_prev, exit_pt) < max_step * 2.0 {
                    continue;
                }
                let stair_pts: Vec<[f64; 2]> =
                    idxs[..idxs.len() - 1].iter().map(|&j| ring[j]).collect();
                let mut micro: Vec<[f64; 2]> =
                    idxs[1..idxs.len() - 1].iter().map(|&j| ring[j]).collect();
                if micro.is_empty() {
                    micro = stair_pts.clone();
                }
                (end_idx, exit_pt, d_exit, stair_pts, micro)
            };

            if d_exit.is_none() || d_exit == Some(d0) {
                continue;
            }

            let has_micro = (1..stair_pts.len().saturating_sub(1).max(1)).any(|k| {
                k + 1 < stair_pts.len() && seg_len(stair_pts[k], stair_pts[k + 1]) <= max_micro
            });
            if !has_micro {
                continue;
            }

            let key: StairKey = (
                PyFloat(py_round(ring[i][0], 3)),
                PyFloat(py_round(ring[i][1], 3)),
                PyFloat(py_round(ring[end_idx][0], 3)),
                PyFloat(py_round(ring[end_idx][1], 3)),
            );
            if skip_keys.contains(&key) {
                continue;
            }

            let xs: Vec<f64> = micro.iter().map(|p| p[0]).collect();
            let (primary, alternate) = if d0 == "v" {
                let sx_max = stair_pts
                    .iter()
                    .map(|p| p[0])
                    .fold(f64::NEG_INFINITY, f64::max);
                let sx_min = stair_pts.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
                if sx_max - sx_min > max_micro {
                    continue;
                }
                let primary = [p0[0], exit_pt[1]];
                let min_xs = xs.iter().copied().fold(f64::INFINITY, f64::min);
                let max_xs = xs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                let outer_x = if min_xs < p0[0] - 1e-6 {
                    min_xs
                } else if max_xs > p0[0] + 1e-6 {
                    max_xs
                } else {
                    p0[0]
                };
                (primary, [outer_x, exit_pt[1]])
            } else {
                let sy_max = stair_pts
                    .iter()
                    .map(|p| p[1])
                    .fold(f64::NEG_INFINITY, f64::max);
                let sy_min = stair_pts.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
                if sy_max - sy_min > max_micro {
                    continue;
                }
                let primary = [exit_pt[0], p0[1]];
                let min_xs = xs.iter().copied().fold(f64::INFINITY, f64::min);
                let max_xs = xs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                let outer_x = if max_xs > exit_pt[0] + 1e-6 {
                    max_xs
                } else if min_xs < exit_pt[0] - 1e-6 {
                    min_xs
                } else {
                    exit_pt[0]
                };
                (primary, [outer_x, p0[1]])
            };
            return Some((i, end_idx, primary, alternate));
        }
        None
    };

    let mut collapsed: i64 = 0;
    let mut skipped: BTreeSet<StairKey> = BTreeSet::new();
    for _ in 0..32 {
        let Some((start, end_idx, primary, alternate)) = find_stair(&cleaned, &skipped) else {
            break;
        };
        let key: StairKey = (
            PyFloat(py_round(cleaned[start][0], 3)),
            PyFloat(py_round(cleaned[start][1], 3)),
            PyFloat(py_round(cleaned[end_idx][0], 3)),
            PyFloat(py_round(cleaned[end_idx][1], 3)),
        );
        let count = cleaned.len();
        let mut applied = false;
        for corner in [primary, alternate] {
            let mut new_ring: Vec<[f64; 2]> = Vec::new();
            let mut idx = 0;
            while idx < count {
                if idx == start {
                    new_ring.push(cleaned[start]);
                    new_ring.push(corner);
                    let end_pt = cleaned[end_idx];
                    let succ = cleaned[(end_idx + 1) % count];
                    let stub = seg_len(corner, end_pt);
                    let skip_end = stub <= max_micro
                        && aa_dir(corner, end_pt).is_some()
                        && aa_dir(corner, succ) == aa_dir(corner, end_pt);
                    if !skip_end {
                        new_ring.push(end_pt);
                    }
                    idx = if end_idx > start { end_idx + 1 } else { count };
                    continue;
                }
                if start < end_idx && start < idx && idx < end_idx {
                    idx += 1;
                    continue;
                }
                if end_idx < start && (idx > start || idx < end_idx) {
                    idx += 1;
                    continue;
                }
                new_ring.push(cleaned[idx]);
                idx += 1;
            }
            let candidate = _dedupe_ring(&new_ring);
            if candidate.len() < 4 {
                continue;
            }
            if !flange_polygons.is_empty() {
                let mut lost = false;
                for fp in flange_polygons {
                    for pt in fp {
                        if _point_near_or_in_polygon((pt[0], pt[1]), &cleaned, 1.25)
                            && !_point_near_or_in_polygon((pt[0], pt[1]), &candidate, 1.25)
                        {
                            lost = true;
                            break;
                        }
                    }
                    if lost {
                        break;
                    }
                }
                if lost {
                    continue;
                }
            }
            cleaned = candidate;
            collapsed += 1;
            applied = true;
            break;
        }
        if !applied {
            skipped.insert(key);
        }
    }
    (cleaned, collapsed)
}

// py: classifier/sheet_unfold.py::_simplify_outer_ring @ b708a6b275b2
pub fn _simplify_outer_ring(poly: &[[f64; 2]], min_edge: f64, collinear_tol: f64) -> Vec<[f64; 2]> {
    let mut cleaned = _dedupe_ring(poly);
    if cleaned.len() < 4 {
        return cleaned;
    }

    let extent_tol = (min_edge * 0.25).max(1e-6);

    let on_extent = |point: [f64; 2], b: (f64, f64, f64, f64)| -> bool {
        (point[0] - b.0).abs() <= extent_tol
            || (point[0] - b.2).abs() <= extent_tol
            || (point[1] - b.1).abs() <= extent_tol
            || (point[1] - b.3).abs() <= extent_tol
    };

    let almost_collinear = |a: [f64; 2], b: [f64; 2], c: [f64; 2]| -> bool {
        let ab = (b[0] - a[0], b[1] - a[1]);
        let bc = (c[0] - b[0], c[1] - b[1]);
        let ab_len = sc_py::py_hypot(ab.0, ab.1);
        let bc_len = sc_py::py_hypot(bc.0, bc.1);
        if ab_len < 1e-12 || bc_len < 1e-12 {
            return true;
        }
        let cross = (ab.0 * bc.1 - ab.1 * bc.0).abs() / (ab_len * bc_len);
        let dot = (ab.0 * bc.0 + ab.1 * bc.1) / (ab_len * bc_len);
        cross <= collinear_tol && dot > 0.98
    };

    let mut changed = true;
    while changed && cleaned.len() >= 4 {
        changed = false;
        let mut next_poly: Vec<[f64; 2]> = Vec::new();
        let count = cleaned.len();
        let b = _aabb(&cleaned);
        for (index, &point) in cleaned.iter().enumerate() {
            let prev = cleaned[(index + count - 1) % count];
            let nxt = cleaned[(index + 1) % count];
            let edge_prev = sc_py::py_hypot(point[0] - prev[0], point[1] - prev[1]);
            let edge_next = sc_py::py_hypot(nxt[0] - point[0], nxt[1] - point[1]);
            if on_extent(point, b) {
                next_poly.push(point);
                continue;
            }
            if (edge_prev < min_edge && edge_next < min_edge) || almost_collinear(prev, point, nxt)
            {
                changed = true;
                continue;
            }
            if edge_prev < min_edge || edge_next < min_edge {
                if almost_collinear(prev, point, nxt)
                    || edge_prev < min_edge * 0.5
                    || edge_next < min_edge * 0.5
                {
                    changed = true;
                    continue;
                }
            }
            next_poly.push(point);
        }
        if next_poly.len() < 3 {
            break;
        }
        cleaned = next_poly;
    }
    cleaned
}

// py: classifier/sheet_unfold.py::_dedupe_ring @ 535d6c421061
pub fn _dedupe_ring(poly: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let mut cleaned: Vec<[f64; 2]> = Vec::new();
    for point in poly {
        let rounded = [py_round(point[0], 6), py_round(point[1], 6)];
        if cleaned.last().copied() != Some(rounded) {
            cleaned.push(rounded);
        }
    }
    if cleaned.len() >= 2 && cleaned.first() == cleaned.last() {
        cleaned.pop();
    }
    cleaned
}

// py: classifier/sheet_unfold.py::_ensure_ccw @ 3df4c26cca02
pub fn _ensure_ccw(poly: &[[f64; 2]]) -> Vec<[f64; 2]> {
    if poly.len() < 3 {
        return poly.to_vec();
    }
    if _polygon_area(poly) >= 0.0 {
        poly.to_vec()
    } else {
        poly.iter().copied().rev().collect()
    }
}

// py: classifier/sheet_unfold.py::_convex_hull @ 9e82a4da8222
pub fn _convex_hull(points: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let mut uniq_set: BTreeSet<(PyFloat, PyFloat)> = BTreeSet::new();
    for &(x, y) in points {
        uniq_set.insert((PyFloat(py_round(x, 9)), PyFloat(py_round(y, 9))));
    }
    let unique: Vec<(f64, f64)> = uniq_set.into_iter().map(|(x, y)| (x.0, y.0)).collect();
    if unique.len() <= 1 {
        return unique;
    }
    let mut lower: Vec<(f64, f64)> = Vec::new();
    for &point in &unique {
        while lower.len() >= 2
            && _cross2(lower[lower.len() - 2], lower[lower.len() - 1], point) <= 0.0
        {
            lower.pop();
        }
        lower.push(point);
    }
    let mut upper: Vec<(f64, f64)> = Vec::new();
    for &point in unique.iter().rev() {
        while upper.len() >= 2
            && _cross2(upper[upper.len() - 2], upper[upper.len() - 1], point) <= 0.0
        {
            upper.pop();
        }
        upper.push(point);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

// py: classifier/sheet_unfold.py::_flange_overlap_warning @ baabc1bd3ca6
pub fn _flange_overlap_warning(flanges: &[Vec<[f64; 2]>]) -> bool {
    let boxes: Vec<(f64, f64, f64, f64)> = flanges.iter().map(|poly| _aabb(poly)).collect();
    for (index, &first) in boxes.iter().enumerate() {
        for &second in &boxes[index + 1..] {
            if _aabb_overlap_area(first, second) > 1.0
                && _aabb_overlap_area(first, second)
                    > 0.15 * _aabb_area(first).min(_aabb_area(second))
            {
                return true;
            }
        }
    }
    false
}

// py: classifier/sheet_unfold.py::_aabb @ ff04c9298572
pub fn _aabb(poly: &[[f64; 2]]) -> (f64, f64, f64, f64) {
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for p in poly {
        if p[0] < min_x {
            min_x = p[0];
        }
        if p[0] > max_x {
            max_x = p[0];
        }
        if p[1] < min_y {
            min_y = p[1];
        }
        if p[1] > max_y {
            max_y = p[1];
        }
    }
    (min_x, min_y, max_x, max_y)
}

// py: classifier/sheet_unfold.py::_aabb_area @ a5f82f27a710
pub fn _aabb_area(b: (f64, f64, f64, f64)) -> f64 {
    (b.2 - b.0).max(0.0) * (b.3 - b.1).max(0.0)
}

// py: classifier/sheet_unfold.py::_aabb_overlap_area @ d207679f17f5
pub fn _aabb_overlap_area(first: (f64, f64, f64, f64), second: (f64, f64, f64, f64)) -> f64 {
    let x0 = first.0.max(second.0);
    let y0 = first.1.max(second.1);
    let x1 = first.2.min(second.2);
    let y1 = first.3.min(second.3);
    (x1 - x0).max(0.0) * (y1 - y0).max(0.0)
}

// py: classifier/sheet_unfold.py::_polygon_area @ cd5394655079
pub fn _polygon_area(points: &[[f64; 2]]) -> f64 {
    let n = points.len();
    if n == 0 {
        return 0.0;
    }
    let mut total = 0.0;
    for i in 0..n {
        let first = points[i];
        let second = points[(i + 1) % n];
        total += first[0] * second[1] - second[0] * first[1];
    }
    0.5 * total
}

// py: classifier/sheet_unfold.py::_polygon_centroid @ 9a8aae31bb93
pub fn _polygon_centroid(points: &[[f64; 2]]) -> (f64, f64) {
    if points.is_empty() {
        return (0.0, 0.0);
    }
    let n = points.len() as f64;
    let sx: f64 = points.iter().map(|p| p[0]).sum();
    let sy: f64 = points.iter().map(|p| p[1]).sum();
    (sx / n, sy / n)
}

// py: classifier/sheet_unfold.py::_dot @ 1df1ad35d3f9
pub fn _dot(first: (f64, f64, f64), second: (f64, f64, f64)) -> f64 {
    first.0 * second.0 + first.1 * second.1 + first.2 * second.2
}

// py: classifier/sheet_unfold.py::_dot2 @ 7d090b84a522
pub fn _dot2(first: (f64, f64), second: (f64, f64)) -> f64 {
    first.0 * second.0 + first.1 * second.1
}

// py: classifier/sheet_unfold.py::_cross @ 7f0ffd4b7d65
pub fn _cross(first: (f64, f64, f64), second: (f64, f64, f64)) -> (f64, f64, f64) {
    (
        first.1 * second.2 - first.2 * second.1,
        first.2 * second.0 - first.0 * second.2,
        first.0 * second.1 - first.1 * second.0,
    )
}

// py: classifier/sheet_unfold.py::_cross2 @ c2f7d89b062a
pub fn _cross2(origin: (f64, f64), first: (f64, f64), second: (f64, f64)) -> f64 {
    (first.0 - origin.0) * (second.1 - origin.1) - (first.1 - origin.1) * (second.0 - origin.0)
}

// py: classifier/sheet_unfold.py::_unit @ f0f7dc70c7de
pub fn _unit(vector: (f64, f64, f64)) -> (f64, f64, f64) {
    let length = _dot(vector, vector).sqrt();
    if length > 1e-12 {
        (vector.0 / length, vector.1 / length, vector.2 / length)
    } else {
        (1.0, 0.0, 0.0)
    }
}

// py: classifier/sheet_unfold.py::_compute_bend_metadata @ 047949f6689e
pub fn _compute_bend_metadata(
    bends: &[JsonMap<String, Value>],
    bend_lines: &[JsonMap<String, Value>],
    flange_polygons: &[Vec<[f64; 2]>],
    flange_face_ids: &[i64],
    internal_contours: &[Vec<[f64; 2]>],
    side_map: Option<&IndexMap<i64, i64>>,
) -> JsonMap<String, Value> {
    let mut metadata_by_id = JsonMap::new();

    let mut face_to_flange: IndexMap<i64, &Vec<[f64; 2]>> = IndexMap::new();
    for (i, &face_id) in flange_face_ids.iter().enumerate() {
        if i < flange_polygons.len() {
            face_to_flange.insert(face_id, &flange_polygons[i]);
        }
    }

    let resolve_panel = |panel_val: Option<&Value>| -> Option<i64> {
        let raw = val_to_i64(panel_val?)?;
        let mapped = side_map.and_then(|m| m.get(&raw).copied()).unwrap_or(raw);
        if face_to_flange.contains_key(&mapped) {
            return Some(mapped);
        }
        if face_to_flange.contains_key(&raw) {
            return Some(raw);
        }
        Some(mapped)
    };

    let mut panel_bend_lines: IndexMap<i64, Vec<&JsonMap<String, Value>>> = IndexMap::new();
    for bend in bends {
        let bend_id = bend.get("id");
        let Some(line) = bend_lines.iter().find(|bl| bl.get("id") == bend_id) else {
            continue;
        };
        for key in ["fixed_panel_id", "moving_panel_id"] {
            if let Some(resolved) = resolve_panel(bend.get(key)) {
                panel_bend_lines.entry(resolved).or_default().push(line);
            }
        }
    }

    for bend in bends {
        let Some(bend_id) = map_str(bend, "id").filter(|s| !s.is_empty()) else {
            continue;
        };
        let bend_id_val = bend.get("id");
        let Some(bend_line) = bend_lines.iter().find(|bl| bl.get("id") == bend_id_val) else {
            continue;
        };

        let start = bend_line
            .get("dfm_start")
            .and_then(val_pt2)
            .or_else(|| bend_line.get("start").and_then(val_pt2))
            .unwrap_or([0.0, 0.0]);
        let end = bend_line
            .get("dfm_end")
            .and_then(val_pt2)
            .or_else(|| bend_line.get("end").and_then(val_pt2))
            .unwrap_or([0.0, 0.0]);

        let bend_vec = [end[0] - start[0], end[1] - start[1]];
        let bend_length = (bend_vec[0] * bend_vec[0] + bend_vec[1] * bend_vec[1]).sqrt();
        if bend_length < 1e-9 {
            continue;
        }

        let fixed_id = resolve_panel(bend.get("fixed_panel_id"));
        let moving_id = resolve_panel(bend.get("moving_panel_id"));

        let mut flange_length_fixed: Option<f64> = None;
        let mut flange_length_moving: Option<f64> = None;

        if let Some(fid) = fixed_id {
            if let Some(poly) = face_to_flange.get(&fid) {
                let others: Vec<&JsonMap<String, Value>> = panel_bend_lines
                    .get(&fid)
                    .map(|v| {
                        v.iter()
                            .copied()
                            .filter(|line| line.get("id") != bend_id_val)
                            .collect()
                    })
                    .unwrap_or_default();
                flange_length_fixed = _compute_flange_length(poly, start, end, Some(&others));
            }
        }

        if let Some(mid) = moving_id {
            if let Some(poly) = face_to_flange.get(&mid) {
                let others: Vec<&JsonMap<String, Value>> = panel_bend_lines
                    .get(&mid)
                    .map(|v| {
                        v.iter()
                            .copied()
                            .filter(|line| line.get("id") != bend_id_val)
                            .collect()
                    })
                    .unwrap_or_default();
                flange_length_moving = _compute_flange_length(poly, start, end, Some(&others));
            }
        }

        let mut nearby_holes: Vec<(usize, f64)> = Vec::new();
        for (hole_idx, hole_contour) in internal_contours.iter().enumerate() {
            if _contour_is_bend_relief(hole_contour, start, end, 120.0, 1.5) {
                continue;
            }
            if let Some(min_dist) = _min_distance_polygon_to_segment(hole_contour, start, end) {
                if min_dist < 50.0 {
                    nearby_holes.push((hole_idx, py_round(min_dist, 6)));
                }
            }
        }
        nearby_holes.sort_by(|a, b| PyFloat(a.1).cmp(&PyFloat(b.1)));
        let nearby_json: Vec<Value> = nearby_holes
            .into_iter()
            .take(5)
            .map(|(contour_index, distance_mm)| {
                serde_json::json!({
                    "contour_index": contour_index,
                    "distance_mm": distance_mm,
                })
            })
            .collect();

        let mut entry = JsonMap::new();
        entry.insert(
            "flange_length_fixed_mm".to_string(),
            flange_length_fixed
                .map(|v| Value::from(py_round(v, 6)))
                .unwrap_or(Value::Null),
        );
        entry.insert(
            "flange_length_moving_mm".to_string(),
            flange_length_moving
                .map(|v| Value::from(py_round(v, 6)))
                .unwrap_or(Value::Null),
        );
        entry.insert("nearby_holes".to_string(), Value::Array(nearby_json));
        metadata_by_id.insert(bend_id, Value::Object(entry));
    }

    metadata_by_id
}

// py: classifier/sheet_unfold.py::_compute_flange_length @ ee6ea8b9cd22
pub fn _compute_flange_length(
    flange_poly: &[[f64; 2]],
    bend_start: [f64; 2],
    bend_end: [f64; 2],
    other_bend_lines: Option<&[&JsonMap<String, Value>]>,
) -> Option<f64> {
    if flange_poly.len() < 3 {
        return None;
    }

    let bx = bend_end[0] - bend_start[0];
    let by = bend_end[1] - bend_start[1];
    let length = sc_py::py_hypot(bx, by);
    if length < 1e-9 {
        return None;
    }

    let centroid = _polygon_centroid(flange_poly);
    let mut side_sign = bx * (centroid.1 - bend_start[1]) - by * (centroid.0 - bend_start[0]);
    if side_sign.abs() < 1e-9 {
        side_sign = 1.0;
    }

    let mut max_dist = 0.0_f64;
    for point in flange_poly {
        let cross = bx * (point[1] - bend_start[1]) - by * (point[0] - bend_start[0]);
        if cross * side_sign <= 1e-6 {
            continue;
        }
        max_dist = max_dist.max(cross.abs() / length);
    }

    if max_dist <= 1e-6 {
        return None;
    }

    let mut clamp = max_dist;
    for other in other_bend_lines.unwrap_or(&[]) {
        let other_start = other
            .get("dfm_start")
            .and_then(val_pt2)
            .or_else(|| other.get("start").and_then(val_pt2));
        let other_end = other
            .get("dfm_end")
            .and_then(val_pt2)
            .or_else(|| other.get("end").and_then(val_pt2));
        let (Some(os), Some(oe)) = (other_start, other_end) else {
            continue;
        };
        let ox = oe[0] - os[0];
        let oy = oe[1] - os[1];
        let other_len = sc_py::py_hypot(ox, oy);
        if other_len < 1e-9 {
            continue;
        }
        if (bx * ox + by * oy).abs() / (length * other_len) < 0.95 {
            continue;
        }
        let mid = ((os[0] + oe[0]) * 0.5, (os[1] + oe[1]) * 0.5);
        let cross = bx * (mid.1 - bend_start[1]) - by * (mid.0 - bend_start[0]);
        if cross * side_sign <= 1e-6 {
            continue;
        }
        clamp = clamp.min(cross.abs() / length);
    }

    if clamp > 1e-6 {
        Some(clamp)
    } else {
        None
    }
}

// py: classifier/sheet_unfold.py::_contour_area @ 4a0a261efc9c
pub fn _contour_area(contour: &[[f64; 2]]) -> f64 {
    if contour.len() < 3 {
        return 0.0;
    }
    let mut area = 0.0;
    let n = contour.len();
    for (index, point) in contour.iter().enumerate() {
        let nxt = contour[(index + 1) % n];
        area += point[0] * nxt[1] - nxt[0] * point[1];
    }
    area.abs() * 0.5
}

// py: classifier/sheet_unfold.py::_contour_is_bend_relief @ 77a29d79d157
pub fn _contour_is_bend_relief(
    contour: &[[f64; 2]],
    seg_start: [f64; 2],
    seg_end: [f64; 2],
    max_area_mm2: f64,
    touch_tol_mm: f64,
) -> bool {
    if _contour_area(contour) > max_area_mm2 {
        return false;
    }
    let min_dist = _min_distance_polygon_to_segment(contour, seg_start, seg_end);
    min_dist.map(|d| d < touch_tol_mm).unwrap_or(false)
}

// py: classifier/sheet_unfold.py::_min_distance_polygon_to_segment @ 414dff85875d
pub fn _min_distance_polygon_to_segment(
    contour: &[[f64; 2]],
    seg_start: [f64; 2],
    seg_end: [f64; 2],
) -> Option<f64> {
    if contour.is_empty() {
        return None;
    }
    let mut min_dist = f64::INFINITY;
    for &point in contour {
        min_dist = min_dist.min(_point_to_segment_distance(point, seg_start, seg_end));
    }
    let n = contour.len();
    for (index, &point) in contour.iter().enumerate() {
        let nxt = contour[(index + 1) % n];
        min_dist = min_dist.min(_segment_to_segment_distance(point, nxt, seg_start, seg_end));
    }
    if min_dist < f64::INFINITY {
        Some(min_dist)
    } else {
        None
    }
}

// py: classifier/sheet_unfold.py::_min_distance_contour_to_segment @ ace221c68338
pub fn _min_distance_contour_to_segment(
    contour: &[[f64; 2]],
    seg_start: [f64; 2],
    seg_end: [f64; 2],
) -> Option<f64> {
    _min_distance_polygon_to_segment(contour, seg_start, seg_end)
}

// py: classifier/sheet_unfold.py::_segment_to_segment_distance @ c3248db1b71a
pub fn _segment_to_segment_distance(a1: [f64; 2], a2: [f64; 2], b1: [f64; 2], b2: [f64; 2]) -> f64 {
    let candidates = [
        _point_to_segment_distance(a1, b1, b2),
        _point_to_segment_distance(a2, b1, b2),
        _point_to_segment_distance(b1, a1, a2),
        _point_to_segment_distance(b2, a1, a2),
    ];
    candidates.into_iter().fold(f64::INFINITY, f64::min)
}
