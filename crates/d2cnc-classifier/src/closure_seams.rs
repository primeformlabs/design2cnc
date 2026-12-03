//! Closure seams of a bent sheet part (step-classifier#58).

use std::collections::BTreeSet;

use sc_py::{
    py_min_by_key, py_round, py_sorted_by_key, py_sum_f64, IndexMap, JsonMap, PyFloat, Value,
};

use crate::models::{FaceFeature, StepGeometry};

pub const CLOSURE_SEAMS_VERSION: &str = "closure-seams/v1";
pub const CAPABILITY: &str = "closure_seams_v1";
pub const DEFAULT_MAX_GAP_FACTOR: f64 = 1.5;
pub const DEFAULT_MIN_OVERLAP_MM: f64 = 5.0;
// math.cos(math.radians(10.0))
pub const PARALLEL_COS: f64 = 0.984807753012208;

#[derive(Debug, Clone)]
pub struct FreeEdge {
    pub edge: i64,
    pub flange: i64,
    pub skin: i64,
    pub cut: i64,
    pub faces: BTreeSet<i64>,
    pub start: (f64, f64, f64),
    pub end: (f64, f64, f64),
    pub direction: (f64, f64, f64),
    pub low: (f64, f64, f64),
    pub high: (f64, f64, f64),
}

#[derive(Debug, Clone)]
pub struct SeamCandidate {
    pub edges: (i64, i64),
    pub flanges: (i64, i64),
    pub gap: f64,
    pub overlap: (f64, f64),
}

// py: classifier/closure_seams.py::find_closure_seams @ bed9d2792552
pub fn find_closure_seams(
    geometry: &StepGeometry,
    pairs: &[JsonMap<String, Value>],
    thickness: Option<f64>,
    body_id: i64,
    max_gap_factor: f64,
    min_overlap_mm: f64,
) -> Vec<JsonMap<String, Value>> {
    let Some(thickness) = thickness else {
        return Vec::new();
    };
    if thickness <= 0.0 {
        return Vec::new();
    }
    let faces = &geometry.face_features;
    let flange_of = _flanges(geometry, pairs, body_id);
    if flange_of.is_empty() {
        return Vec::new();
    }
    let mut bend_faces: BTreeSet<i64> = BTreeSet::new();
    for pair in pairs {
        if pair.get("kind").and_then(|v| v.as_str()) != Some("plane") {
            for key in ["first", "second"] {
                if let Some(id) = pair.get(key).and_then(|v| v.as_i64()) {
                    bend_faces.insert(id);
                }
            }
        }
    }
    let (connected, bend_axes) = _bend_links(geometry, &flange_of, pairs);
    let free = _free_edges(geometry, &flange_of, &bend_faces, min_overlap_mm);
    let max_gap = thickness * max_gap_factor;
    let candidates = _candidates(&free, &connected, max_gap, min_overlap_mm);
    let groups = _group(&candidates);
    let mut result: Vec<JsonMap<String, Value>> = groups
        .iter()
        .map(|group| _seam_payload(group, &free, faces, &bend_axes))
        .collect();
    result = py_sorted_by_key(
        result,
        |seam| {
            seam.get("edge_ids")
                .and_then(|v| v.as_array())
                .and_then(|sides| {
                    sides
                        .iter()
                        .filter_map(|s| s.as_array())
                        .flat_map(|arr| arr.iter().filter_map(|e| e.as_i64()))
                        .min()
                })
                .unwrap_or(i64::MAX)
        },
        false,
    );
    let mut out = Vec::with_capacity(result.len());
    for (idx, seam) in result.into_iter().enumerate() {
        let mut ordered = JsonMap::new();
        ordered.insert("id".to_string(), Value::String(format!("seam-{}", idx + 1)));
        for (k, v) in seam {
            ordered.insert(k, v);
        }
        out.push(ordered);
    }
    out
}

// py: classifier/closure_seams.py::_flanges @ 8c14bc0108d3
pub fn _flanges(
    geometry: &StepGeometry,
    pairs: &[JsonMap<String, Value>],
    body_id: i64,
) -> IndexMap<i64, i64> {
    let faces = &geometry.face_features;
    let mut parent: IndexMap<i64, i64> = IndexMap::new();

    fn find(parent: &mut IndexMap<i64, i64>, mut item: i64) -> i64 {
        while parent[&item] != item {
            let grand = parent[&parent[&item]];
            parent.insert(item, grand);
            item = grand;
        }
        item
    }

    for pair in pairs {
        if pair.get("kind").and_then(|v| v.as_str()) != Some("plane") {
            continue;
        }
        let Some(first) = pair.get("first").and_then(|v| v.as_i64()) else {
            continue;
        };
        let Some(second) = pair.get("second").and_then(|v| v.as_i64()) else {
            continue;
        };
        if faces[first as usize].body_id != body_id || faces[second as usize].body_id != body_id {
            continue;
        }
        if !_faces_overlap(geometry, first, second) {
            continue;
        }
        for item in [first, second] {
            parent.entry(item).or_insert(item);
        }
        let r1 = find(&mut parent, first);
        let r2 = find(&mut parent, second);
        let (low, high) = if r1 <= r2 { (r1, r2) } else { (r2, r1) };
        parent.insert(high, low);
    }
    let keys: Vec<i64> = parent.keys().copied().collect();
    let mut out = IndexMap::with_capacity(keys.len());
    for face in keys {
        let root = find(&mut parent, face);
        out.insert(face, root);
    }
    out
}

// py: classifier/closure_seams.py::_faces_overlap @ 47192ba9e69a
pub fn _faces_overlap(geometry: &StepGeometry, first: i64, second: i64) -> bool {
    let Some(normal) = geometry.face_features[first as usize].normal else {
        return false;
    };
    let helper = if normal.0.abs() < 0.9 {
        (1.0, 0.0, 0.0)
    } else {
        (0.0, 1.0, 0.0)
    };
    let Some(u) = _unit(_cross(normal, helper)) else {
        return false;
    };
    let v = _cross(normal, u);
    let mut spans: Vec<[(f64, f64); 2]> = Vec::with_capacity(2);
    for face in [first, second] {
        let mut points: Vec<(f64, f64, f64)> = Vec::new();
        if let Some(edge_ids) = geometry.face_edges.get(&face) {
            for &edge in edge_ids {
                points.extend(_edge_points(geometry, edge));
            }
        }
        if points.is_empty() {
            return false;
        }
        let span_u = points
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &pt| {
                let val = _dot(pt, u);
                (lo.min(val), hi.max(val))
            });
        let span_v = points
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &pt| {
                let val = _dot(pt, v);
                (lo.min(val), hi.max(val))
            });
        spans.push([span_u, span_v]);
    }
    let tolerance = 1e-6;
    spans[0]
        .iter()
        .zip(spans[1].iter())
        .all(|(a, b)| a.1.min(b.1) - a.0.max(b.0) > tolerance)
}

// py: classifier/closure_seams.py::_edge_points @ b84c380e66d0
pub fn _edge_points(geometry: &StepGeometry, edge_id: i64) -> Vec<(f64, f64, f64)> {
    let edge = &geometry.edge_features[edge_id as usize];
    let mut points: Vec<(f64, f64, f64)> = edge
        .vertex_ids
        .iter()
        .filter_map(|index| geometry.vertex_points.get(index).copied())
        .collect();
    points.push(edge.center);
    points
}

// py: classifier/closure_seams.py::_bend_links @ a61e1f43889d
pub fn _bend_links(
    geometry: &StepGeometry,
    flange_of: &IndexMap<i64, i64>,
    pairs: &[JsonMap<String, Value>],
) -> (BTreeSet<(i64, i64)>, IndexMap<i64, Vec<(f64, f64, f64)>>) {
    let mut neighbours: IndexMap<i64, BTreeSet<i64>> = IndexMap::new();
    for &(first, second) in &geometry.face_adjacency {
        neighbours.entry(first).or_default().insert(second);
        neighbours.entry(second).or_default().insert(first);
    }
    let mut connected: BTreeSet<(i64, i64)> = BTreeSet::new();
    let mut axes: IndexMap<i64, Vec<(f64, f64, f64)>> = IndexMap::new();
    for pair in pairs {
        if pair.get("kind").and_then(|v| v.as_str()) == Some("plane") {
            continue;
        }
        let Some(m0) = pair.get("first").and_then(|v| v.as_i64()) else {
            continue;
        };
        let Some(m1) = pair.get("second").and_then(|v| v.as_i64()) else {
            continue;
        };
        let mut touched: BTreeSet<i64> = BTreeSet::new();
        for member in [m0, m1] {
            if let Some(nbrs) = neighbours.get(&member) {
                for &face in nbrs {
                    if let Some(&flange) = flange_of.get(&face) {
                        touched.insert(flange);
                    }
                }
            }
        }
        let axis = geometry.face_features[m0 as usize].axis_direction;
        for &flange in &touched {
            if let Some(ax) = axis {
                axes.entry(flange).or_default().push(ax);
            }
        }
        for &first in &touched {
            for &second in &touched {
                if first < second {
                    connected.insert((first, second));
                }
            }
        }
    }
    // A zero-radius bend: skins of two flanges touch directly.
    for &(first, second) in &geometry.face_adjacency {
        if let (Some(&a), Some(&b)) = (flange_of.get(&first), flange_of.get(&second)) {
            if a != b {
                connected.insert((a.min(b), a.max(b)));
            }
        }
    }
    (connected, axes)
}

// py: classifier/closure_seams.py::_free_edges @ 8e64c47c5553
pub fn _free_edges(
    geometry: &StepGeometry,
    flange_of: &IndexMap<i64, i64>,
    bend_faces: &BTreeSet<i64>,
    min_length: f64,
) -> IndexMap<i64, FreeEdge> {
    let mut result: IndexMap<i64, FreeEdge> = IndexMap::new();
    for edge in &geometry.edge_features {
        if edge.curve_type != "line" || edge.face_ids.len() != 2 || edge.length < min_length {
            continue;
        }
        let skins: Vec<i64> = edge
            .face_ids
            .iter()
            .copied()
            .filter(|face| flange_of.contains_key(face))
            .collect();
        let cuts: Vec<i64> = edge
            .face_ids
            .iter()
            .copied()
            .filter(|face| !flange_of.contains_key(face) && !bend_faces.contains(face))
            .collect();
        if skins.len() != 1 || cuts.len() != 1 {
            continue;
        }
        let points: Vec<(f64, f64, f64)> = edge
            .vertex_ids
            .iter()
            .filter_map(|index| geometry.vertex_points.get(index).copied())
            .collect();
        if points.len() != 2 {
            continue;
        }
        let (start, end) = (points[0], points[1]);
        let Some(direction) = _unit(_sub(end, start)) else {
            continue;
        };
        let low = (start.0.min(end.0), start.1.min(end.1), start.2.min(end.2));
        let high = (start.0.max(end.0), start.1.max(end.1), start.2.max(end.2));
        result.insert(
            edge.index,
            FreeEdge {
                edge: edge.index,
                flange: flange_of[&skins[0]],
                skin: skins[0],
                cut: cuts[0],
                faces: edge.face_ids.iter().copied().collect(),
                start,
                end,
                direction,
                low,
                high,
            },
        );
    }
    result
}

// py: classifier/closure_seams.py::_candidates @ 2cc4c594165c
pub fn _candidates(
    free: &IndexMap<i64, FreeEdge>,
    connected: &BTreeSet<(i64, i64)>,
    max_gap: f64,
    min_overlap: f64,
) -> Vec<SeamCandidate> {
    let items: Vec<&FreeEdge> = py_sorted_by_key(
        free.values().collect::<Vec<_>>(),
        |item| PyFloat(item.low.0),
        false,
    );
    let mut found: Vec<SeamCandidate> = Vec::new();
    for (position, first) in items.iter().enumerate() {
        for second in &items[position + 1..] {
            if second.low.0 > first.high.0 + max_gap {
                break;
            }
            if first.flange == second.flange {
                continue;
            }
            if second.low.1 > first.high.1 + max_gap
                || first.low.1 > second.high.1 + max_gap
                || second.low.2 > first.high.2 + max_gap
                || first.low.2 > second.high.2 + max_gap
            {
                continue;
            }
            let key = (
                first.flange.min(second.flange),
                first.flange.max(second.flange),
            );
            if connected.contains(&key) || !first.faces.is_disjoint(&second.faces) {
                continue;
            }
            if _dot(first.direction, second.direction).abs() < PARALLEL_COS {
                continue;
            }
            let Some(overlap) = _overlap(first, second) else {
                continue;
            };
            if overlap.1 - overlap.0 < min_overlap {
                continue;
            }
            let gap = _segment_distance(first.start, first.end, second.start, second.end);
            if gap > max_gap {
                continue;
            }
            found.push(SeamCandidate {
                edges: (first.edge, second.edge),
                flanges: key,
                gap,
                overlap,
            });
        }
    }
    found
}

// py: classifier/closure_seams.py::_overlap @ 575987f73ff2
pub fn _overlap(first: &FreeEdge, second: &FreeEdge) -> Option<(f64, f64)> {
    let direction = first.direction;
    let origin = first.start;
    let f_end = _dot(_sub(first.end, origin), direction);
    let first_span = if 0.0 <= f_end {
        (0.0, f_end)
    } else {
        (f_end, 0.0)
    };
    let s0 = _dot(_sub(second.start, origin), direction);
    let s1 = _dot(_sub(second.end, origin), direction);
    let second_span = if s0 <= s1 { (s0, s1) } else { (s1, s0) };
    let low = first_span.0.max(second_span.0);
    let high = first_span.1.min(second_span.1);
    if high > low {
        Some((low, high))
    } else {
        None
    }
}

// py: classifier/closure_seams.py::_group @ efa8061cccc7
pub fn _group(candidates: &[SeamCandidate]) -> Vec<Vec<SeamCandidate>> {
    let mut by_flanges: IndexMap<(i64, i64), Vec<SeamCandidate>> = IndexMap::new();
    for candidate in candidates {
        by_flanges
            .entry(candidate.flanges)
            .or_default()
            .push(candidate.clone());
    }
    let mut keys: Vec<(i64, i64)> = by_flanges.keys().copied().collect();
    keys.sort();
    let mut groups: Vec<Vec<SeamCandidate>> = Vec::new();
    for key in keys {
        let mut remaining = by_flanges.shift_remove(&key).unwrap_or_default();
        while !remaining.is_empty() {
            let first = remaining.remove(0);
            let mut edges: BTreeSet<i64> = BTreeSet::new();
            edges.insert(first.edges.0);
            edges.insert(first.edges.1);
            let mut group = vec![first];
            let mut changed = true;
            while changed {
                changed = false;
                let mut next_remaining = Vec::with_capacity(remaining.len());
                for candidate in remaining {
                    if edges.contains(&candidate.edges.0) || edges.contains(&candidate.edges.1) {
                        edges.insert(candidate.edges.0);
                        edges.insert(candidate.edges.1);
                        group.push(candidate);
                        changed = true;
                    } else {
                        next_remaining.push(candidate);
                    }
                }
                remaining = next_remaining;
            }
            groups.push(group);
        }
    }
    groups
}

// py: classifier/closure_seams.py::_seam_payload @ e1a200ff06d6
pub fn _seam_payload(
    group: &[SeamCandidate],
    free: &IndexMap<i64, FreeEdge>,
    faces: &[FaceFeature],
    bend_axes: &IndexMap<i64, Vec<(f64, f64, f64)>>,
) -> JsonMap<String, Value> {
    let best = py_min_by_key(group.iter(), |item| {
        (
            PyFloat(item.gap),
            PyFloat(-(item.overlap.1 - item.overlap.0)),
            item.edges,
        )
    })
    .expect("group is non-empty");
    let (first_flange, second_flange) = best.flanges;
    let mut sides: IndexMap<i64, BTreeSet<i64>> = IndexMap::new();
    sides.insert(first_flange, BTreeSet::new());
    sides.insert(second_flange, BTreeSet::new());
    for candidate in group {
        for edge in [candidate.edges.0, candidate.edges.1] {
            sides.entry(free[&edge].flange).or_default().insert(edge);
        }
    }
    let ordered: Vec<BTreeSet<i64>> = py_sorted_by_key(
        sides.into_values().collect::<Vec<_>>(),
        |s| s.iter().next().copied().unwrap_or(i64::MAX),
        false,
    );
    let first = &free[&best.edges.0];
    let second = &free[&best.edges.1];
    let (low, high) = best.overlap;
    let middle = (low + high) / 2.0;
    let point_a = _add(first.start, _scale(first.direction, middle));
    let point_b = _closest_on_line(point_a, second.start, second.direction);
    let midpoint = vec![
        py_round((point_a.0 + point_b.0) / 2.0, 6) + 0.0,
        py_round((point_a.1 + point_b.1) / 2.0, 6) + 0.0,
        py_round((point_a.2 + point_b.2) / 2.0, 6) + 0.0,
    ];
    let direction = _canonical(first.direction);
    let edge_ids: Vec<Vec<i64>> = ordered
        .iter()
        .map(|side| side.iter().copied().collect())
        .collect();
    let face_ids: Vec<Vec<i64>> = ordered
        .iter()
        .map(|side| {
            let set: BTreeSet<i64> = side.iter().map(|edge| free[edge].cut).collect();
            set.into_iter().collect()
        })
        .collect();
    let mut out = JsonMap::new();
    out.insert(
        "kind".to_string(),
        Value::String(_kind(direction, faces, first, second, bend_axes).to_string()),
    );
    out.insert("edge_ids".to_string(), serde_json::json!(edge_ids));
    out.insert("face_ids".to_string(), serde_json::json!(face_ids));
    out.insert(
        "gap_mm".to_string(),
        serde_json::json!(py_round(best.gap, 6)),
    );
    out.insert(
        "length_mm".to_string(),
        serde_json::json!(py_round(high - low, 6)),
    );
    out.insert("midpoint_mm".to_string(), serde_json::json!(midpoint));
    out.insert(
        "direction".to_string(),
        serde_json::json!([
            py_round(direction.0, 9) + 0.0,
            py_round(direction.1, 9) + 0.0,
            py_round(direction.2, 9) + 0.0,
        ]),
    );
    out
}

// py: classifier/closure_seams.py::_kind @ 5f5e19d9d117
pub fn _kind(
    direction: (f64, f64, f64),
    faces: &[FaceFeature],
    first: &FreeEdge,
    second: &FreeEdge,
    bend_axes: &IndexMap<i64, Vec<(f64, f64, f64)>>,
) -> &'static str {
    let normal_a = faces[first.skin as usize].normal;
    let normal_b = faces[second.skin as usize].normal;
    if let (Some(na), Some(nb)) = (normal_a, normal_b) {
        if _dot(na, nb).abs() >= PARALLEL_COS {
            return "edge_to_edge";
        }
    }
    for flange in [first.flange, second.flange] {
        if let Some(axes) = bend_axes.get(&flange) {
            if axes
                .iter()
                .any(|&axis| _dot(direction, axis).abs() >= PARALLEL_COS)
            {
                return "edge_to_face";
            }
        }
    }
    "corner"
}

fn dist3(a: (f64, f64, f64), b: (f64, f64, f64)) -> f64 {
    // Python math.dist (CPython vector_norm), not sqrt(dx*dx + dy*dy + dz*dz).
    sc_py::py_dist(&[a.0, a.1, a.2], &[b.0, b.1, b.2])
}

// py: classifier/closure_seams.py::_segment_distance @ 29a456858497
pub fn _segment_distance(
    p1: (f64, f64, f64),
    q1: (f64, f64, f64),
    p2: (f64, f64, f64),
    q2: (f64, f64, f64),
) -> f64 {
    let d1 = _sub(q1, p1);
    let d2 = _sub(q2, p2);
    let r = _sub(p1, p2);
    let a = _dot(d1, d1);
    let e = _dot(d2, d2);
    let f = _dot(d2, r);
    let epsilon = 1e-12;
    let (s, t) = if a <= epsilon && e <= epsilon {
        return dist3(p1, p2);
    } else if a <= epsilon {
        (0.0, _clamp(f / e))
    } else {
        let c = _dot(d1, r);
        if e <= epsilon {
            (_clamp(-c / a), 0.0)
        } else {
            let b = _dot(d1, d2);
            let denominator = a * e - b * b;
            let mut s = if denominator > epsilon {
                _clamp((b * f - c * e) / denominator)
            } else {
                0.0
            };
            let mut t = (b * s + f) / e;
            if t < 0.0 {
                t = 0.0;
                s = _clamp(-c / a);
            } else if t > 1.0 {
                t = 1.0;
                s = _clamp((b - c) / a);
            }
            (s, t)
        }
    };
    dist3(_add(p1, _scale(d1, s)), _add(p2, _scale(d2, t)))
}

// py: classifier/closure_seams.py::_closest_on_line @ b4db712a7ff3
pub fn _closest_on_line(
    point: (f64, f64, f64),
    origin: (f64, f64, f64),
    direction: (f64, f64, f64),
) -> (f64, f64, f64) {
    _add(
        origin,
        _scale(direction, _dot(_sub(point, origin), direction)),
    )
}

// py: classifier/closure_seams.py::_canonical @ 2ac132dd573d
pub fn _canonical(vector: (f64, f64, f64)) -> (f64, f64, f64) {
    for value in [vector.0, vector.1, vector.2] {
        if value.abs() > 1e-9 {
            return if value < 0.0 {
                (-vector.0, -vector.1, -vector.2)
            } else {
                vector
            };
        }
    }
    vector
}

// py: classifier/closure_seams.py::_clamp @ b4444e49e67b
pub fn _clamp(value: f64) -> f64 {
    1.0_f64.min(0.0_f64.max(value))
}

// py: classifier/closure_seams.py::_dot @ 84d6dbbe5e8f
pub fn _dot(first: (f64, f64, f64), second: (f64, f64, f64)) -> f64 {
    py_sum_f64(
        [first.0 * second.0, first.1 * second.1, first.2 * second.2],
        0.0,
    )
}

// py: classifier/closure_seams.py::_sub @ afa085c3df9e
pub fn _sub(first: (f64, f64, f64), second: (f64, f64, f64)) -> (f64, f64, f64) {
    (first.0 - second.0, first.1 - second.1, first.2 - second.2)
}

// py: classifier/closure_seams.py::_add @ cd65ed82f0d7
pub fn _add(first: (f64, f64, f64), second: (f64, f64, f64)) -> (f64, f64, f64) {
    (first.0 + second.0, first.1 + second.1, first.2 + second.2)
}

// py: classifier/closure_seams.py::_scale @ 608bae53f6c3
pub fn _scale(vector: (f64, f64, f64), factor: f64) -> (f64, f64, f64) {
    (vector.0 * factor, vector.1 * factor, vector.2 * factor)
}

// py: classifier/closure_seams.py::_cross @ 49ed36c68d04
pub fn _cross(first: (f64, f64, f64), second: (f64, f64, f64)) -> (f64, f64, f64) {
    (
        first.1 * second.2 - first.2 * second.1,
        first.2 * second.0 - first.0 * second.2,
        first.0 * second.1 - first.1 * second.0,
    )
}

// py: classifier/closure_seams.py::_unit @ 24da1b5d77d8
pub fn _unit(vector: (f64, f64, f64)) -> Option<(f64, f64, f64)> {
    let length = _dot(vector, vector).sqrt();
    if length > 1e-12 {
        Some((vector.0 / length, vector.1 / length, vector.2 / length))
    } else {
        None
    }
}
