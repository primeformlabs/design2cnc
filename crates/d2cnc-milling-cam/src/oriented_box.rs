//! 1:1 Rust port of `backend/app/services/oriented_box.py` (131 lines, 7 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! Port notes:
//! - A numpy dot product or matrix-vector product is the sequential sum of the products (as `sc_np::np_dot`);
//!   numpy calls BLAS for them, which can sum in another order. A column mean (`mean(axis=0)`) is the sequential
//!   sum of the rows, as numpy reduces a C-ordered array along axis 0.
//! - `np.linalg.eigh` of the 3 x 3 scatter matrix is a private cyclic Jacobi solver (`_eigh3`): the eigenvalues
//!   are the same within rounding, an eigenvector can differ in the last bits and in its sign (LAPACK chooses the
//!   sign). The sides of a box do not change with the sign; its frame does.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;

pub type Vec3 = [f64; 3];
pub type Frame = [Vec3; 3];

/// A rectangle in the plane: `length` >= `width`; `axis` is the unit direction of the length.
#[derive(Clone, Debug, PartialEq)]
pub struct Rectangle {
    pub center: (f64, f64),
    pub axis: (f64, f64),
    pub length: f64,
    pub width: f64,
}

/// Two face normals are square to each other within this cosine (about 0.06 degrees).
pub const SQUARE_COSINE: f64 = 1e-3;

fn dot3(a: &Vec3, b: &Vec3) -> f64 {
    let mut acc = 0.0;
    for i in 0..3 {
        acc += a[i] * b[i];
    }
    acc
}

fn norm3(a: &Vec3) -> f64 {
    sc_np::norm(a)
}

fn cross3(a: &Vec3, b: &Vec3) -> Vec3 {
    sc_np::np_cross(*a, *b)
}

fn ptp(values: &[f64]) -> f64 {
    sc_np::np_ptp(values)
}

// py: backend/app/services/oriented_box.py::convex_hull_2d @ 58f708b409c9
pub fn convex_hull_2d(points: &[[f64; 2]]) -> Vec<[f64; 2]> {
    // np.unique(np.round(points, 6), axis=0): the distinct rows in lexicographic order.
    let mut rows: Vec<[f64; 2]> =
        points.iter().map(|p| [sc_np::np_round(p[0], 6), sc_np::np_round(p[1], 6)]).collect();
    rows.sort_by(|a, b| PyFloat(a[0]).cmp(&PyFloat(b[0])).then(PyFloat(a[1]).cmp(&PyFloat(b[1]))));
    let mut unique: Vec<[f64; 2]> = Vec::with_capacity(rows.len());
    for row in rows {
        if unique.last().map_or(true, |last| !(last[0] == row[0] && last[1] == row[1])) {
            unique.push(row);
        }
    }
    if unique.len() < 3 {
        return unique;
    }
    let first: Vec<f64> = unique.iter().map(|p| p[0]).collect();
    let second: Vec<f64> = unique.iter().map(|p| p[1]).collect();
    let order = sc_np::np_lexsort(&[&second, &first]);
    let ordered: Vec<[f64; 2]> = order.iter().map(|index| unique[*index]).collect();
    let half = |sequence: &mut dyn Iterator<Item = [f64; 2]>| -> Vec<[f64; 2]> {
        let mut chain: Vec<[f64; 2]> = Vec::new();
        for point in sequence {
            while chain.len() >= 2 {
                let (a, b) = (chain[chain.len() - 2], chain[chain.len() - 1]);
                if (b[0] - a[0]) * (point[1] - a[1]) - (b[1] - a[1]) * (point[0] - a[0]) > 1e-12 {
                    break;
                }
                chain.pop();
            }
            chain.push(point);
        }
        chain
    };
    let lower = half(&mut ordered.iter().copied());
    let upper = half(&mut ordered.iter().rev().copied());
    let mut hull: Vec<[f64; 2]> = lower[..lower.len() - 1].to_vec();
    hull.extend_from_slice(&upper[..upper.len() - 1]);
    hull
}

// py: backend/app/services/oriented_box.py::min_area_rectangle @ 4fab0e46cb20
pub fn min_area_rectangle(points: &[[f64; 2]]) -> Option<Rectangle> {
    let hull = convex_hull_2d(points);
    if hull.len() < 3 {
        return None;
    }
    let n = hull.len();
    let raw: Vec<[f64; 2]> =
        (0..n).map(|i| [hull[(i + 1) % n][0] - hull[i][0], hull[(i + 1) % n][1] - hull[i][1]]).collect();
    #[allow(clippy::disallowed_methods)] // numpy np.hypot is the C library hypot
    let lengths: Vec<f64> = raw.iter().map(|e| e[0].hypot(e[1])).collect();
    let edges: Vec<[f64; 2]> = raw
        .iter()
        .zip(&lengths)
        .filter(|(_, length)| **length > 1e-9)
        .map(|(e, length)| [e[0] / length, e[1] / length])
        .collect();
    let mut best: Option<(f64, Rectangle)> = None;
    for [ux, uy] in edges {
        let along: Vec<f64> = hull.iter().map(|p| 0.0 + p[0] * ux + p[1] * uy).collect();
        let across: Vec<f64> = hull.iter().map(|p| 0.0 + p[0] * -uy + p[1] * ux).collect();
        let (a_max, a_min) = (sc_np::np_max(&along), sc_np::np_min(&along));
        let (c_max, c_min) = (sc_np::np_max(&across), sc_np::np_min(&across));
        let (span_u, span_v) = (a_max - a_min, c_max - c_min);
        let area = span_u * span_v;
        if best.as_ref().map_or(true, |(best_area, _)| area < best_area - 1e-9) {
            let (mid_u, mid_v) = ((a_max + a_min) / 2.0, (c_max + c_min) / 2.0);
            let center = (mid_u * ux - mid_v * uy, mid_u * uy + mid_v * ux);
            let axis = if span_u >= span_v { (ux, uy) } else { (-uy, ux) };
            best = Some((
                area,
                Rectangle { center, axis, length: py_max2(span_u, span_v), width: py_min2(span_u, span_v) },
            ));
        }
    }
    best.map(|(_, rectangle)| rectangle)
}

// py: backend/app/services/oriented_box.py::_unit @ 9468550c72f7
pub fn _unit(vector: &Vec3) -> Option<Vec3> {
    let norm = norm3(vector);
    if norm > 1e-9 && norm.is_finite() {
        Some([vector[0] / norm, vector[1] / norm, vector[2] / norm])
    } else {
        None
    }
}

// py: backend/app/services/oriented_box.py::_plane_basis @ a70ec81c3e9f
pub fn _plane_basis(normal: &Vec3) -> (Vec3, Vec3) {
    let helper = if normal[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
    let mut first = cross3(normal, &helper);
    let length = norm3(&first);
    for value in first.iter_mut() {
        *value /= length;
    }
    (first, cross3(normal, &first))
}

// py: backend/app/services/oriented_box.py::_frame_sides @ 722bfd358dfa
pub fn _frame_sides(cloud: &[Vec3], frame: &Frame) -> Vec<f64> {
    let sides: Vec<f64> =
        frame.iter().map(|axis| ptp(&cloud.iter().map(|p| dot3(p, axis)).collect::<Vec<f64>>())).collect();
    py_sorted_by_key(sides, |side| PyFloat(*side), true)
}

// py: backend/app/services/oriented_box.py::oriented_box @ 10d97a897177
/// Python default: `directions=()`.
pub fn oriented_box(points: &[Vec3], directions: &[Vec3]) -> Option<Vec<f64>> {
    oriented_frame(points, directions).map(|found| found.1)
}

/// `np.linalg.eigh` of a symmetric 3 x 3 matrix: (eigenvalues ascending, eigenvectors as rows), cyclic Jacobi.
fn _eigh3(matrix: [[f64; 3]; 3]) -> ([f64; 3], Frame) {
    let mut a = matrix;
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _sweep in 0..64 {
        let off = a[0][1] * a[0][1] + a[0][2] * a[0][2] + a[1][2] * a[1][2];
        if off <= 1e-300 {
            break;
        }
        for (p, q) in [(0usize, 1usize), (0, 2), (1, 2)] {
            if a[p][q] == 0.0 {
                continue;
            }
            let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
            let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
            let t = if theta == 0.0 { 1.0 } else { t };
            let c = 1.0 / (t * t + 1.0).sqrt();
            let s = t * c;
            for k in 0..3 {
                let (akp, akq) = (a[k][p], a[k][q]);
                a[k][p] = c * akp - s * akq;
                a[k][q] = s * akp + c * akq;
            }
            for k in 0..3 {
                let (apk, aqk) = (a[p][k], a[q][k]);
                a[p][k] = c * apk - s * aqk;
                a[q][k] = s * apk + c * aqk;
            }
            for k in 0..3 {
                let (vkp, vkq) = (v[k][p], v[k][q]);
                v[k][p] = c * vkp - s * vkq;
                v[k][q] = s * vkp + c * vkq;
            }
        }
    }
    let mut order = [0usize, 1, 2];
    order.sort_by(|i, j| PyFloat(a[*i][*i]).cmp(&PyFloat(a[*j][*j])));
    let values = [a[order[0]][order[0]], a[order[1]][order[1]], a[order[2]][order[2]]];
    let rows = order.map(|column| [v[0][column], v[1][column], v[2][column]]);
    (values, rows)
}

// py: backend/app/services/oriented_box.py::oriented_frame @ 5d603c885a27
/// Python default: `directions=()`.
pub fn oriented_frame(points: &[Vec3], directions: &[Vec3]) -> Option<(Frame, Vec<f64>)> {
    let cloud: Vec<Vec3> = points.iter().filter(|p| p.iter().all(|value| value.is_finite())).copied().collect();
    if cloud.len() < 4 {
        return None;
    }
    let mut normals: Vec<Vec3> = Vec::new();
    for raw in directions {
        if let Some(unit) = _unit(raw) {
            if !normals.iter().any(|known| dot3(&unit, known).abs() > 1.0 - 1e-6) {
                normals.push(unit);
            }
        }
    }
    let mut frames: Vec<Frame> = vec![[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]];
    for (index, first) in normals.iter().enumerate() {
        for second in &normals[index + 1..] {
            if dot3(first, second).abs() <= SQUARE_COSINE {
                let projection = dot3(second, first);
                let mut second = [second[0] - projection * first[0], second[1] - projection * first[1], second[2] - projection * first[2]];
                let length = norm3(&second);
                for value in second.iter_mut() {
                    *value /= length;
                }
                frames.push([*first, second, cross3(first, &second)]);
            }
        }
    }
    if frames.len() == 1 {
        let mut mean = [0.0f64; 3];
        for point in &cloud {
            for k in 0..3 {
                mean[k] += point[k];
            }
        }
        for k in 0..3 {
            mean[k] /= cloud.len() as f64;
        }
        let centred: Vec<Vec3> = cloud.iter().map(|p| [p[0] - mean[0], p[1] - mean[1], p[2] - mean[2]]).collect();
        let mut scatter = [[0.0f64; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                let mut acc = 0.0;
                for p in &centred {
                    acc += p[i] * p[j];
                }
                scatter[i][j] = acc;
            }
        }
        let (_, vectors) = _eigh3(scatter);
        let mut candidates: Vec<Vec3> = normals.clone();
        candidates.extend(vectors);
        for normal in candidates {
            let (first, second) = _plane_basis(&normal);
            let flat: Vec<[f64; 2]> = cloud.iter().map(|p| [dot3(p, &first), dot3(p, &second)]).collect();
            if let Some(rectangle) = min_area_rectangle(&flat) {
                let along = [
                    rectangle.axis.0 * first[0] + rectangle.axis.1 * second[0],
                    rectangle.axis.0 * first[1] + rectangle.axis.1 * second[1],
                    rectangle.axis.0 * first[2] + rectangle.axis.1 * second[2],
                ];
                frames.push([along, cross3(&normal, &along), normal]);
            }
        }
    }
    let candidates: Vec<(Frame, Vec<f64>)> = frames.iter().map(|frame| (*frame, _frame_sides(&cloud, frame))).collect();
    let mut best: Option<(Frame, Vec<f64>)> = None;
    for candidate in candidates {
        let volume = candidate.1[0] * candidate.1[1] * candidate.1[2];
        match &best {
            Some(current) if !(volume < current.1[0] * current.1[1] * current.1[2]) => {}
            _ => best = Some(candidate),
        }
    }
    best
}
