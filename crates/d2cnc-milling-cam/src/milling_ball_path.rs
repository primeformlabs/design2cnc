//! 1:1 Rust port of `backend/app/services/milling_ball_path.py` (829 lines, 35 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! w2 notes: the numpy arrays are plain vectors (a row of an (n, 2) array is `[f64; 2]`, of (n, 3) `[f64; 3]`, a
//! triangle `[[f64; 3]; 3]`, a boolean mask `Vec<bool>`). Each numpy expression is computed element by element in the
//! same order of operations; `np.maximum` and the reductions keep NaN as numpy does (`npmax`). The shapely calls of
//! `row_lines` and `footprint` are the `shared::shapely` calls (`Region` is `shared::shapely::Geometry`).
//! The numpy matrix products and norms are the pure Rust `sc_np` calls (`Array2::matvec`, `linalg::norm`): the
//! release compare allows 1e-6 relative, so the last bit of a BLAS order is no fault (PLAN.md "Floating-point rules").
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_surface_finish::{buffer, parts_of, Region};
use crate::shared::prelude::*;
use crate::shared::shapely::{self, Cap, Geometry, Join};
#[cfg(not(target_arch = "wasm32"))]
use rayon::prelude::*;
use std::collections::HashSet;
use std::sync::{Arc, Mutex};

pub type V2 = [f64; 2];
pub type V3 = [f64; 3];
pub type Tri = [V3; 3];

pub const SAMPLE_MM: f64 = 0.5;
pub const REFINE_MM: f64 = 0.005;
pub const LEAVE_MM: f64 = 0.005;
pub const REFINE_LEVELS: usize = 7;
pub const SIMPLIFY_MM: f64 = 0.005;
pub const RULED_ASPECT_MIN: f64 = 2.5;
pub const RULED_NORMAL_MAX: f64 = 0.05;
pub const RULED_Z_SPREAD_MAX: f64 = 0.25;
pub const RULED_SLICE_FRACTIONS: [f64; 7] = [0.10, 0.25, 0.40, 0.50, 0.60, 0.75, 0.90];
pub const RULED_CROSS_REFINE_LEVELS: usize = 12;
pub const SEMI_STOCK_MM: f64 = 0.2;
pub const SEMI_STEP_RATIO: f64 = 2.0;
pub const GRID_MM: f64 = 2.0;
pub const OWN_MM: f64 = 1e-6;
pub const EPS: f64 = 1e-9;
pub const REACH_SAMPLES: usize = 16;
pub const REACH_CELL_SHARE: f64 = 1.0 / 16.0;
pub const REACH_CELLS: usize = 20000;
pub const REACH_GROUP_SHARE: f64 = 1.0 / 128.0;
pub const REACH_PIECES: usize = 4_000_000;
pub const PATH_WORK_LIMIT: i64 = 150_000_000;

/// `np.maximum(a, b)`: NaN when one of them is NaN.
fn npmax(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else if b > a {
        b
    } else {
        a
    }
}

/// `np.minimum(a, b)`: NaN when one of them is NaN.
fn npmin(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else if b < a {
        b
    } else {
        a
    }
}

/// `array.max()` of a non-empty list (NaN propagates).
fn np_max_of(values: impl IntoIterator<Item = f64>) -> f64 {
    let mut it = values.into_iter();
    let first = it.next().unwrap_or(f64::NAN);
    it.fold(first, npmax)
}

/// `array.min()` of a non-empty list (NaN propagates).
fn np_min_of(values: impl IntoIterator<Item = f64>) -> f64 {
    let mut it = values.into_iter();
    let first = it.next().unwrap_or(f64::NAN);
    it.fold(first, npmin)
}

/// Python `math.ceil` of a finite float.
fn ceil_i(x: f64) -> i64 {
    x.ceil() as i64
}

/// `np.linalg.norm(x, axis=1)` of a 2D or 3D difference: `sqrt(add.reduce(x * x))`, the squares added in order with
/// no FMA (numpy reduces a short axis in order).
fn norm2(a: &V2) -> f64 {
    (a[0] * a[0] + a[1] * a[1]).sqrt()
}
fn norm3(a: &V3) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}

/// `m @ v` (= `v @ m.T`) of one 1-D vector: exact row dot products with zero heap allocation.
#[inline]
pub fn mat_vec<const K: usize>(m: &[[f64; K]; K], v: &[f64; K]) -> [f64; K] {
    let mut out = [0.0; K];
    for i in 0..K {
        let mut acc = 0.0;
        for j in 0..K {
            acc += m[i][j] * v[j];
        }
        out[i] = acc;
    }
    out
}

/// `v @ m` of one 1-D vector: exact column dot products (`m.T @ v`) with zero heap allocation.
#[inline]
pub fn vec_mat<const K: usize>(v: &[f64; K], m: &[[f64; K]; K]) -> [f64; K] {
    let mut out = [0.0; K];
    for j in 0..K {
        let mut acc = 0.0;
        for i in 0..K {
            acc += m[i][j] * v[i];
        }
        out[j] = acc;
    }
    out
}

/// The squared distance from one point to one 2D box (one element of `_box_distance2`).
fn box_d2(point: &V2, lo: &V2, hi: &V2) -> f64 {
    let dx = npmax(npmax(lo[0] - point[0], point[0] - hi[0]), 0.0);
    let dy = npmax(npmax(lo[1] - point[1], point[1] - hi[1]), 0.0);
    dx * dx + dy * dy
}

/// `np.unique(values)` of integers: sorted, each once.
fn unique_i64(mut values: Vec<i64>) -> Vec<i64> {
    values.sort_unstable();
    values.dedup();
    values
}

/// `_Buckets`: a grid index of 2D boxes (`GRID_MM` cells) with the highest point of the items of each cell.
#[derive(Clone, Debug, Default)]
pub struct _Buckets {
    pub count: usize,
    pub origin: V2,
    pub shape: [i64; 2],
    pub keys: Vec<i64>,
    pub owner: Vec<i64>,
    pub starts: Vec<i64>,
    pub cell_top: Vec<f64>,
}

impl _Buckets {
    // py: backend/app/services/milling_ball_path.py::_Buckets.__init__ @ 3024e7bea3df
    pub fn __init__(lo: &[V2], hi: &[V2], top: Option<&[f64]>) -> _Buckets {
        let count = lo.len();
        let origin = if count > 0 {
            [np_min_of(lo.iter().map(|p| p[0])), np_min_of(lo.iter().map(|p| p[1]))]
        } else {
            [0.0, 0.0]
        };
        if count == 0 {
            return _Buckets {
                count,
                origin,
                shape: [1, 1],
                keys: vec![],
                owner: vec![],
                starts: vec![0, 0],
                cell_top: vec![f64::NEG_INFINITY],
            };
        }
        let cell = |p: &V2, k: usize| ((p[k] - origin[k]) / GRID_MM).floor() as i64;
        let cells_lo: Vec<[i64; 2]> = lo.iter().map(|p| [cell(p, 0), cell(p, 1)]).collect();
        let cells_hi: Vec<[i64; 2]> = hi.iter().map(|p| [cell(p, 0), cell(p, 1)]).collect();
        let shape = [
            cells_hi.iter().map(|c| c[0]).max().unwrap_or(0) + 1,
            cells_hi.iter().map(|c| c[1]).max().unwrap_or(0) + 1,
        ];
        // The cells of each box, as one flat key: i + j * nx.
        let mut pairs: Vec<(i64, i64)> = Vec::new();
        for (index, (a, b)) in cells_lo.iter().zip(&cells_hi).enumerate() {
            let width = b[0] - a[0] + 1;
            let total = width * (b[1] - a[1] + 1);
            for offset in 0..total.max(0) {
                let i = a[0] + offset.rem_euclid(width);
                let j = a[1] + offset.div_euclid(width);
                pairs.push((i + j * shape[0], index as i64));
            }
        }
        pairs.sort_by_key(|item| item.0); // stable, as argsort(kind="stable")
        let keys: Vec<i64> = pairs.iter().map(|item| item.0).collect();
        let owner: Vec<i64> = pairs.iter().map(|item| item.1).collect();
        // The first entry of each cell (dense, one row of cells is one slice of ``owner``).
        let cells = (shape[0] * shape[1]) as usize;
        let mut starts = Vec::with_capacity(cells + 1);
        let mut at = 0usize;
        for c in 0..=cells as i64 {
            while at < keys.len() && keys[at] < c {
                at += 1;
            }
            starts.push(at as i64);
        }
        let mut cell_top = vec![f64::NEG_INFINITY; cells];
        if let Some(top) = top {
            for (key, item) in keys.iter().zip(&owner) {
                let slot = &mut cell_top[*key as usize];
                *slot = npmax(*slot, top[*item as usize]);
            }
        }
        _Buckets { count, origin, shape, keys, owner, starts, cell_top }
    }

    // py: backend/app/services/milling_ball_path.py::_Buckets._cells @ a5ef79cb095f
    pub fn _cells(&self, low: &V2, high: &V2) -> Option<(Vec<i64>, Vec<i64>)> {
        let lo = [
            (((low[0] - self.origin[0]) / GRID_MM).floor() as i64).max(0),
            (((low[1] - self.origin[1]) / GRID_MM).floor() as i64).max(0),
        ];
        let hi = [
            (((high[0] - self.origin[0]) / GRID_MM).floor() as i64).min(self.shape[0] - 1),
            (((high[1] - self.origin[1]) / GRID_MM).floor() as i64).min(self.shape[1] - 1),
        ];
        if hi[0] < lo[0] || hi[1] < lo[1] {
            return None;
        }
        // np.meshgrid (xy indexing) then ravel: j outer, i inner.
        let (mut ii, mut jj) = (Vec::new(), Vec::new());
        for j in lo[1]..=hi[1] {
            for i in lo[0]..=hi[0] {
                ii.push(i);
                jj.push(j);
            }
        }
        Some((ii, jj))
    }

    // py: backend/app/services/milling_ball_path.py::_Buckets._items @ 0a6c9dd34a44
    pub fn _items(&self, cells: &[i64]) -> Vec<i64> {
        let mut found = Vec::new();
        for cell in cells {
            let (first, last) = (self.starts[*cell as usize], self.starts[*cell as usize + 1]);
            for index in first..last {
                found.push(self.owner[index as usize]);
            }
        }
        if found.is_empty() {
            return vec![];
        }
        unique_i64(found)
    }

    // py: backend/app/services/milling_ball_path.py::_Buckets.find @ 004027a5ee54
    pub fn find(&self, low: &V2, high: &V2) -> Vec<i64> {
        if self.count == 0 {
            return vec![];
        }
        let (ii, jj) = match self._cells(low, high) {
            Some(found) => found,
            None => return vec![],
        };
        let cells: Vec<i64> = ii.iter().zip(&jj).map(|(i, j)| i + j * self.shape[0]).collect();
        self._items(&cells)
    }

    // py: backend/app/services/milling_ball_path.py::_Buckets.near @ 10a490fda080
    pub fn near(&self, points: &[V2], radius: f64, best: &[f64]) -> Vec<i64> {
        if self.count == 0 {
            return vec![];
        }
        let low = [np_min_of(points.iter().map(|p| p[0])) - radius, np_min_of(points.iter().map(|p| p[1])) - radius];
        let high = [np_max_of(points.iter().map(|p| p[0])) + radius, np_max_of(points.iter().map(|p| p[1])) + radius];
        let (ii, jj) = match self._cells(&low, &high) {
            Some(found) => found,
            None => return vec![],
        };
        let r2 = radius * radius;
        let mut keep = Vec::new();
        for (i, j) in ii.iter().zip(&jj) {
            let cell = i + j * self.shape[0];
            let top = self.cell_top[cell as usize];
            if !top.is_finite() {
                continue;
            }
            let lo = [self.origin[0] + (*i as f64) * GRID_MM, self.origin[1] + (*j as f64) * GRID_MM];
            let hi = [lo[0] + GRID_MM, lo[1] + GRID_MM];
            let hit = points.iter().zip(best).any(|(point, b)| {
                let d2 = box_d2(point, &lo, &hi);
                let lift = top + npmax(r2 - d2, 0.0).sqrt();
                d2 <= r2 && lift > b - OWN_MM
            });
            if hit {
                keep.push(cell);
            }
        }
        self._items(&keep)
    }
}

/// `DropSurface`: the part triangles in one setup frame (u, v along the plane, h along the tool axis).
#[derive(Debug, Default)]
pub struct DropSurface {
    pub tri: Vec<Tri>,
    pub tri_top: Vec<f64>,
    pub lo: Vec<V2>,
    pub hi: Vec<V2>,
    pub normal: Vec<V3>,
    pub plane: Vec<f64>,
    pub facet: Vec<bool>,
    pub inverse: Vec<[[f64; 2]; 2]>,
    pub slope: Vec<f64>,
    pub facets: Vec<usize>,
    pub facet_index: _Buckets,
    pub points: Vec<V3>,
    pub point_index: _Buckets,
    pub _corner_tris: (Vec<usize>, Vec<usize>),
    pub _edge_pairs: Vec<[usize; 2]>,
    pub _edge_owners: Vec<usize>,
    pub edges: Vec<[usize; 2]>,
    pub edge_start: Vec<V3>,
    pub edge_dir: Vec<V3>,
    pub edge_len: Vec<f64>,
    pub edge_flat: Vec<f64>,
    pub edge_lo: Vec<V2>,
    pub edge_hi: Vec<V2>,
    pub edge_top: Vec<f64>,
    pub edge_index: _Buckets,
    pub triangle_index: _Buckets,
    /// `_targets` (Python keys it by `id(target)` and checks `is`; the port keeps the mask itself).
    pub _targets: Mutex<Vec<(Vec<bool>, Arc<Vec<bool>>, Arc<Vec<bool>>)>>,
}

/// Lexicographic order of float rows as numpy sorts a structured view (equal values compare equal).
fn row_order(a: &[f64], b: &[f64]) -> std::cmp::Ordering {
    for (x, y) in a.iter().zip(b) {
        match x.partial_cmp(y) {
            Some(std::cmp::Ordering::Equal) | None => continue,
            Some(order) => return order,
        }
    }
    std::cmp::Ordering::Equal
}

impl DropSurface {
    // py: backend/app/services/milling_ball_path.py::DropSurface.__init__ @ 46616ecb81dc
    pub fn __init__(vertices: &[V3], triangles: &[[usize; 3]], frame: &[V3; 3]) -> DropSurface {
        // `vertices @ frame.T`: each row is `sc_np::Array2::matvec` of the frame.
        let local: Vec<V3> = vertices.iter().map(|v| mat_vec(frame, v)).collect();
        let tri: Vec<Tri> = triangles.iter().map(|t| [local[t[0]], local[t[1]], local[t[2]]]).collect();
        let n = tri.len();
        let lo: Vec<V2> = tri
            .iter()
            .map(|t| [np_min_of(t.iter().map(|p| p[0])), np_min_of(t.iter().map(|p| p[1]))])
            .collect();
        let hi: Vec<V2> = tri
            .iter()
            .map(|t| [np_max_of(t.iter().map(|p| p[0])), np_max_of(t.iter().map(|p| p[1]))])
            .collect();
        let mut normal: Vec<V3> = Vec::with_capacity(n);
        let mut good: Vec<bool> = Vec::with_capacity(n);
        for t in &tri {
            let a = [t[1][0] - t[0][0], t[1][1] - t[0][1], t[1][2] - t[0][2]];
            let b = [t[2][0] - t[0][0], t[2][1] - t[0][1], t[2][2] - t[0][2]];
            let mut c = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
            let size = norm3(&c);
            let ok = size > 1e-14;
            if ok {
                c = [c[0] / size, c[1] / size, c[2] / size];
            } else {
                c = [0.0, 0.0, 0.0];
            }
            // The side of the triangle that faces the spindle: the ball rests on it from above.
            if c[2] < 0.0 {
                c = [c[0] * -1.0, c[1] * -1.0, c[2] * -1.0];
            }
            normal.push(c);
            good.push(ok);
        }
        let plane: Vec<f64> =
            normal.iter().zip(&tri).map(|(nv, t)| nv[0] * t[0][0] + nv[1] * t[0][1] + nv[2] * t[0][2]).collect();
        let mut facet = Vec::with_capacity(n);
        let mut inverse = Vec::with_capacity(n);
        for (index, t) in tri.iter().enumerate() {
            let e1 = [t[1][0] - t[0][0], t[1][1] - t[0][1]];
            let e2 = [t[2][0] - t[0][0], t[2][1] - t[0][1]];
            let det = e1[0] * e2[1] - e1[1] * e2[0];
            facet.push(good[index] && normal[index][2] > 1e-9 && det.abs() > 1e-14);
            let safe = if det.abs() > 1e-14 { det } else { 1.0 };
            // (s, t) of a point q in the plane: q - a = s e1 + t e2.
            inverse.push([[e2[1] / safe, -e2[0] / safe], [-e1[1] / safe, e1[0] / safe]]);
        }
        // `np.hypot`: numpy uses the C library hypot, the same as `f64::hypot` (not `py_hypot`).
        #[allow(clippy::disallowed_methods)] // numpy np.hypot is the C library hypot
        let slope: Vec<f64> = normal.iter().map(|nv| nv[0].hypot(nv[1])).collect();
        let tri_top: Vec<f64> = tri.iter().map(|t| npmax(npmax(t[0][2], t[1][2]), t[2][2])).collect();
        let facets: Vec<usize> = (0..n).filter(|i| facet[*i]).collect();
        let facet_index = _Buckets::__init__(
            &facets.iter().map(|i| lo[*i]).collect::<Vec<_>>(),
            &facets.iter().map(|i| hi[*i]).collect::<Vec<_>>(),
            Some(&facets.iter().map(|i| tri_top[*i]).collect::<Vec<_>>()),
        );
        // The corners and the edges, each once (the same point of two faces is one corner).
        let flat: Vec<V3> = tri
            .iter()
            .flat_map(|t| t.iter().map(|p| [sc_np::np_round(p[0], 9), sc_np::np_round(p[1], 9), sc_np::np_round(p[2], 9)]))
            .collect();
        let mut order: Vec<usize> = (0..flat.len()).collect();
        order.sort_by(|a, b| row_order(&flat[*a], &flat[*b]));
        let mut points: Vec<V3> = Vec::new();
        let mut inverse_points = vec![0usize; flat.len()];
        for index in &order {
            let row = flat[*index];
            if points.last().map_or(true, |last| row_order(last, &row) != std::cmp::Ordering::Equal) {
                points.push(row);
            }
            inverse_points[*index] = points.len() - 1;
        }
        let point_index = _Buckets::__init__(
            &points.iter().map(|p| [p[0], p[1]]).collect::<Vec<_>>(),
            &points.iter().map(|p| [p[0], p[1]]).collect::<Vec<_>>(),
            Some(&points.iter().map(|p| p[2]).collect::<Vec<_>>()),
        );
        let corner = |t: usize, k: usize| inverse_points[3 * t + k];
        let mut all_pairs: Vec<[usize; 2]> = Vec::with_capacity(3 * n);
        for (a, b) in [(0, 1), (1, 2), (2, 0)] {
            for t in 0..n {
                let (x, y) = (corner(t, a), corner(t, b));
                all_pairs.push(if x <= y { [x, y] } else { [y, x] });
            }
        }
        // The triangles of each corner and each edge (``drop`` with ``target``).
        let corner_tris = (inverse_points.clone(), (0..n).flat_map(|t| [t, t, t]).collect::<Vec<_>>());
        let edge_owners: Vec<usize> = (0..3).flat_map(|_| 0..n).collect();
        let mut pairs = all_pairs.clone();
        pairs.sort();
        pairs.dedup();
        pairs.retain(|pair| pair[0] != pair[1]);
        let mut edges = Vec::new();
        let (mut edge_start, mut edge_dir, mut edge_len, mut edge_lo, mut edge_hi, mut edge_top) =
            (Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new());
        for pair in &pairs {
            let (start, stop) = (points[pair[0]], points[pair[1]]);
            let d = [stop[0] - start[0], stop[1] - start[1], stop[2] - start[2]];
            let length = norm3(&d);
            let scale = if length > 1e-12 { length } else { 1.0 };
            let direction = [d[0] / scale, d[1] / scale, d[2] / scale];
            // A vertical edge: the ball rests on its upper corner.
            if !(length > 1e-12 && 1.0 - direction[2] * direction[2] > 1e-12) {
                continue;
            }
            edges.push(*pair);
            edge_start.push(start);
            edge_dir.push(direction);
            edge_len.push(length);
            edge_lo.push([npmin(start[0], stop[0]), npmin(start[1], stop[1])]);
            edge_hi.push([npmax(start[0], stop[0]), npmax(start[1], stop[1])]);
            edge_top.push(npmax(start[2], stop[2]));
        }
        let edge_flat: Vec<f64> = edge_dir.iter().map(|d: &V3| 1.0 - d[2] * d[2]).collect();
        let edge_index = _Buckets::__init__(&edge_lo, &edge_hi, Some(&edge_top));
        let triangle_index = _Buckets::__init__(&lo, &hi, None);
        DropSurface {
            tri,
            tri_top,
            lo,
            hi,
            normal,
            plane,
            facet,
            inverse,
            slope,
            facets,
            facet_index,
            points,
            point_index,
            _corner_tris: corner_tris,
            _edge_pairs: all_pairs,
            _edge_owners: edge_owners,
            edges,
            edge_start,
            edge_dir,
            edge_len,
            edge_flat,
            edge_lo,
            edge_hi,
            edge_top,
            edge_index,
            triangle_index,
            _targets: Mutex::new(Vec::new()),
        }
    }

    // py: backend/app/services/milling_ball_path.py::DropSurface.candidates @ 661bdfdf5295
    pub fn candidates(&self, low: &V2, high: &V2) -> Vec<i64> {
        self.triangle_index.find(low, high)
    }

    /// Cached `(corner_mask, edge_mask)` as `Arc<Vec<bool>>` for zero-clone parallel reads.
    pub fn target_masks_arc(&self, target: &[bool]) -> (Arc<Vec<bool>>, Arc<Vec<bool>>) {
        {
            let guard = self._targets.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(found) = guard.iter().find(|item| item.0.as_slice() == target) {
                return (Arc::clone(&found.1), Arc::clone(&found.2));
            }
        }
        let mut corners = vec![false; self.points.len()];
        let (corner, owner) = &self._corner_tris;
        for (c, o) in corner.iter().zip(owner) {
            if target[*o] {
                corners[*c] = true;
            }
        }
        let mine: Vec<[usize; 2]> = self
            ._edge_pairs
            .iter()
            .zip(&self._edge_owners)
            .filter(|(_, o)| target[**o])
            .map(|(pair, _)| *pair)
            .collect();
        let edges = if !mine.is_empty() && !self.edges.is_empty() {
            _rows_in(&self.edges, &mine)
        } else {
            vec![false; self.edges.len()]
        };
        let corners_arc = Arc::new(corners);
        let edges_arc = Arc::new(edges);
        let mut guard = self._targets.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(found) = guard.iter().find(|item| item.0.as_slice() == target) {
            return (Arc::clone(&found.1), Arc::clone(&found.2));
        }
        guard.push((target.to_vec(), Arc::clone(&corners_arc), Arc::clone(&edges_arc)));
        (corners_arc, edges_arc)
    }

    // py: backend/app/services/milling_ball_path.py::DropSurface._target_masks @ 059c79f7eed6
    pub fn _target_masks(&self, target: &[bool]) -> (Vec<bool>, Vec<bool>) {
        let (c, e) = self.target_masks_arc(target);
        ((*c).clone(), (*e).clone())
    }

    fn drop_batch(
        &self,
        chunk: &[V2],
        radius: f64,
        r2: f64,
        target: Option<&[bool]>,
        corner_mask: Option<&[bool]>,
        edge_mask: Option<&[bool]>,
    ) -> (Vec<f64>, Vec<f64>) {
        let count = chunk.len();
        let mut best = vec![f64::NEG_INFINITY; count];
        let mut mine = vec![f64::NEG_INFINITY; count];

        // 1. Corners: near pass for tight lower bound, then full radius pass.
        for reach in [0.25 * radius, radius] {
            let pool = if reach < radius {
                let mut min_x = f64::INFINITY;
                let mut min_y = f64::INFINITY;
                let mut max_x = f64::NEG_INFINITY;
                let mut max_y = f64::NEG_INFINITY;
                for p in chunk {
                    min_x = npmin(min_x, p[0]);
                    min_y = npmin(min_y, p[1]);
                    max_x = npmax(max_x, p[0]);
                    max_y = npmax(max_y, p[1]);
                }
                self.point_index.find(&[min_x - reach, min_y - reach], &[max_x + reach, max_y + reach])
            } else {
                self.point_index.near(chunk, radius, &best)
            };
            if pool.is_empty() {
                continue;
            }
            for (pi, point) in chunk.iter().enumerate() {
                let mut b = best[pi];
                let mut m = mine[pi];
                let px = point[0];
                let py = point[1];
                for &k in &pool {
                    let ki = k as usize;
                    let q = self.points[ki];
                    let dx = px - q[0];
                    let dy = py - q[1];
                    let d2 = dx * dx + dy * dy;
                    if d2 <= r2 {
                        let z = q[2] + (r2 - d2).sqrt();
                        b = npmax(b, z);
                        if let Some(mask) = corner_mask {
                            if mask[ki] {
                                m = npmax(m, z);
                            }
                        }
                    }
                }
                best[pi] = b;
                mine[pi] = m;
            }
        }

        // 2. Edges: inline contact evaluation without temporary pair vectors.
        let pool = self.edge_index.near(chunk, radius, &best);
        if !pool.is_empty() {
            for (pi, point) in chunk.iter().enumerate() {
                let mut b = best[pi];
                let mut m = mine[pi];
                let px = point[0];
                let py = point[1];
                for &k in &pool {
                    let e = k as usize;
                    let d2 = box_d2(point, &self.edge_lo[e], &self.edge_hi[e]);
                    if d2 > r2 {
                        continue;
                    }
                    let bound = self.edge_top[e] + npmax(r2 - d2, 0.0).sqrt();
                    if bound <= b - OWN_MM {
                        continue;
                    }
                    let p1 = self.edge_start[e];
                    let d = self.edge_dir[e];
                    let a2 = self.edge_flat[e];
                    let wu = px - p1[0];
                    let wv = py - p1[1];
                    let kv = wu * d[0] + wv * d[1];
                    let c0 = wu * wu + wv * wv - kv * kv - r2;
                    let kd = kv * d[2];
                    let disc = kd * kd - a2 * c0;
                    if disc >= 0.0 {
                        let s = (kd + disc.sqrt()) / a2;
                        let along = kv + s * d[2];
                        if along >= -1e-9 && along <= self.edge_len[e] + 1e-9 {
                            let z = p1[2] + s;
                            b = npmax(b, z);
                            if let Some(mask) = edge_mask {
                                if mask[e] {
                                    m = npmax(m, z);
                                }
                            }
                        }
                    }
                }
                best[pi] = b;
                mine[pi] = m;
            }
        }

        // 3. Faces: inline contact evaluation without temporary pair vectors.
        let pool = self.facet_index.near(chunk, radius, &best);
        if !pool.is_empty() {
            for (pi, point) in chunk.iter().enumerate() {
                let mut b = best[pi];
                let mut m = mine[pi];
                let px = point[0];
                let py = point[1];
                for &k in &pool {
                    let t = self.facets[k as usize];
                    let margin = radius * self.slope[t] + 1e-9;
                    let d2 = box_d2(point, &self.lo[t], &self.hi[t]);
                    if d2 > margin * margin {
                        continue;
                    }
                    let bound = self.tri_top[t] + npmax(r2 - d2, 0.0).sqrt();
                    if bound <= b - OWN_MM {
                        continue;
                    }
                    let n = self.normal[t];
                    let corner = self.tri[t][0];
                    let qu = px - radius * n[0] - corner[0];
                    let qv = py - radius * n[1] - corner[1];
                    let inv = self.inverse[t];
                    let s = inv[0][0] * qu + inv[0][1] * qv;
                    let w = inv[1][0] * qu + inv[1][1] * qv;
                    if s >= -1e-9 && w >= -1e-9 && s + w <= 1.0 + 1e-9 {
                        let zc = (self.plane[t] + radius - n[0] * px - n[1] * py) / n[2];
                        b = npmax(b, zc);
                        if let Some(mask) = target {
                            if mask[t] {
                                m = npmax(m, zc);
                            }
                        }
                    }
                }
                best[pi] = b;
                mine[pi] = m;
            }
        }

        (best, mine)
    }

    pub fn drop_with_masks(
        &self,
        points: &[V2],
        radius: f64,
        target: Option<&[bool]>,
        corner_mask: Option<&[bool]>,
        edge_mask: Option<&[bool]>,
        parallel: bool,
    ) -> (Vec<f64>, Vec<f64>) {
        if points.is_empty() || self.tri.is_empty() {
            return (vec![f64::NEG_INFINITY; points.len()], vec![f64::NEG_INFINITY; points.len()]);
        }
        let r2 = radius * radius;
        let batches = _batches(points, None, None);
        #[cfg(not(target_arch = "wasm32"))]
        if parallel && batches.len() >= 4 {
            let results: Vec<(Vec<f64>, Vec<f64>)> = batches
                .par_iter()
                .map(|&(start, stop)| {
                    self.drop_batch(&points[start..stop], radius, r2, target, corner_mask, edge_mask)
                })
                .collect();
            let mut heights = Vec::with_capacity(points.len());
            let mut own = Vec::with_capacity(points.len());
            for (b, m) in results {
                heights.extend(b);
                own.extend(m);
            }
            return (heights, own);
        }
        #[cfg(target_arch = "wasm32")]
        let _ = parallel;
        let mut heights = vec![f64::NEG_INFINITY; points.len()];
        let mut own = vec![f64::NEG_INFINITY; points.len()];
        for (start, stop) in batches {
            let (best, mine) = self.drop_batch(&points[start..stop], radius, r2, target, corner_mask, edge_mask);
            heights[start..stop].copy_from_slice(&best);
            own[start..stop].copy_from_slice(&mine);
        }
        (heights, own)
    }

    // py: backend/app/services/milling_ball_path.py::DropSurface.drop @ 78dd2bc73d70
    pub fn drop(&self, points: &[V2], radius: f64, target: Option<&[bool]>) -> (Vec<f64>, Vec<f64>) {
        if points.is_empty() || self.tri.is_empty() {
            return (vec![f64::NEG_INFINITY; points.len()], vec![f64::NEG_INFINITY; points.len()]);
        }
        let masks = target.map(|t| self.target_masks_arc(t));
        let (cm, em) = match &masks {
            Some((c, e)) => (Some(c.as_slice()), Some(e.as_slice())),
            None => (None, None),
        };
        self.drop_with_masks(points, radius, target, cm, em, true)
    }

    // py: backend/app/services/milling_ball_path.py::DropSurface._edge_contacts @ 88cbedacaa5e
    pub fn _edge_contacts(&self, xy: &[V2], e: &[usize], r2: f64) -> (Vec<f64>, Vec<bool>) {
        let (mut z, mut ok) = (Vec::with_capacity(e.len()), Vec::with_capacity(e.len()));
        for (point, edge) in xy.iter().zip(e) {
            let (p1, d, a2) = (self.edge_start[*edge], self.edge_dir[*edge], self.edge_flat[*edge]);
            let (wu, wv) = (point[0] - p1[0], point[1] - p1[1]);
            let k = wu * d[0] + wv * d[1];
            let c0 = wu * wu + wv * wv - k * k - r2;
            let kd = k * d[2];
            let disc = kd * kd - a2 * c0;
            let mut good = disc >= 0.0;
            let s = (k * d[2] + npmax(disc, 0.0).sqrt()) / a2;
            let along = k + s * d[2];
            good = good && (along >= -1e-9) && (along <= self.edge_len[*edge] + 1e-9);
            z.push(p1[2] + s);
            ok.push(good);
        }
        (z, ok)
    }

    // py: backend/app/services/milling_ball_path.py::DropSurface._face_contacts @ 34e1f3330bb0
    pub fn _face_contacts(&self, xy: &[V2], t: &[usize], radius: f64) -> (Vec<f64>, Vec<bool>) {
        let (mut z, mut ok) = (Vec::with_capacity(t.len()), Vec::with_capacity(t.len()));
        for (point, index) in xy.iter().zip(t) {
            let n = self.normal[*index];
            let (x, y) = (point[0], point[1]);
            let zc = (self.plane[*index] + radius - n[0] * x - n[1] * y) / n[2];
            let corner = self.tri[*index][0];
            let (qu, qv) = (x - radius * n[0] - corner[0], y - radius * n[1] - corner[1]);
            let inverse = self.inverse[*index];
            let s = inverse[0][0] * qu + inverse[0][1] * qv;
            let w = inverse[1][0] * qu + inverse[1][1] * qv;
            z.push(zc);
            ok.push(s >= -1e-9 && w >= -1e-9 && s + w <= 1.0 + 1e-9);
        }
        (z, ok)
    }

    // py: backend/app/services/milling_ball_path.py::DropSurface.distance @ 757ef6c278bf
    pub fn distance(&self, centres: &[V3], reach: f64) -> Vec<f64> {
        let eval_one = |centre: &V3| -> f64 {
            let pool = self.candidates(&[centre[0] - reach, centre[1] - reach], &[centre[0] + reach, centre[1] + reach]);
            if pool.is_empty() {
                return reach;
            }
            let tris: Vec<Tri> = pool.iter().map(|k| self.tri[*k as usize]).collect();
            let nearest = np_min_of(_triangle_distance(centre, &tris));
            // Python min(found, nearest): the first unless the second is smaller.
            if nearest < reach {
                nearest
            } else {
                reach
            }
        };
        #[cfg(not(target_arch = "wasm32"))]
        {
            if centres.len() >= 64 {
                return centres.par_iter().map(eval_one).collect();
            }
        }
        centres.iter().map(eval_one).collect()
    }
}

// py: backend/app/services/milling_ball_path.py::_batches @ 52337ed8dc27
pub fn _batches(points: &[V2], size: Option<usize>, span: Option<f64>) -> Vec<(usize, usize)> {
    let size = size.unwrap_or(24);
    let span = span.unwrap_or(4.0);
    let mut found = Vec::new();
    let mut start = 0usize;
    while start < points.len() {
        let stop = (start + size).min(points.len());
        let piece = &points[start..stop];
        // np.maximum.accumulate of the widest offset; searchsorted(side="right"): the count <= span.
        let mut wide = f64::NEG_INFINITY;
        let mut within = 0usize;
        for (index, p) in piece.iter().enumerate() {
            let offset = npmax((p[0] - piece[0][0]).abs(), (p[1] - piece[0][1]).abs());
            wide = if index == 0 { offset } else { npmax(wide, offset) };
            if wide <= span {
                within = index + 1;
            }
        }
        let stop = start + within.max(1);
        found.push((start, stop));
        start = stop;
    }
    found
}

// py: backend/app/services/milling_ball_path.py::_group_max @ 5d1022c35428
pub fn _group_max(p: &[usize], z: &[f64], count: usize) -> Vec<f64> {
    let mut out = vec![f64::NEG_INFINITY; count];
    let mut index = 0;
    while index < p.len() {
        let mut end = index + 1;
        let mut value = z[index];
        while end < p.len() && p[end] == p[index] {
            value = npmax(value, z[end]);
            end += 1;
        }
        out[p[index]] = value;
        index = end;
    }
    out
}

// py: backend/app/services/milling_ball_path.py::_box_distance2 @ b28b63238b7d
pub fn _box_distance2(points: &[V2], lo: &[V2], hi: &[V2]) -> Vec<Vec<f64>> {
    points.iter().map(|point| lo.iter().zip(hi).map(|(l, h)| box_d2(point, l, h)).collect()).collect()
}

// py: backend/app/services/milling_ball_path.py::_rows_in @ 9698c92414a4
pub fn _rows_in(rows: &[[usize; 2]], wanted: &[[usize; 2]]) -> Vec<bool> {
    let largest = rows.iter().chain(wanted).flat_map(|r| [r[0], r[1]]).max().unwrap_or(0);
    let scale = largest as i64 + 1;
    let keys: HashSet<i64> = wanted.iter().map(|w| w[0] as i64 * scale + w[1] as i64).collect();
    rows.iter().map(|r| keys.contains(&(r[0] as i64 * scale + r[1] as i64))).collect()
}

// py: backend/app/services/milling_ball_path.py::_triangle_distance @ 743fce3a3855
pub fn _triangle_distance(point: &V3, tri: &[Tri]) -> Vec<f64> {
    let sub = |x: &V3, y: &V3| [x[0] - y[0], x[1] - y[1], x[2] - y[2]];
    let dot = |x: &V3, y: &V3| x[0] * y[0] + x[1] * y[1] + x[2] * y[2];
    let along = |base: &V3, share: f64, dir: &V3| [base[0] + share * dir[0], base[1] + share * dir[1], base[2] + share * dir[2]];
    let nan_to_num = |x: f64| {
        if x.is_nan() {
            0.0
        } else if x == f64::INFINITY {
            f64::MAX
        } else if x == f64::NEG_INFINITY {
            f64::MIN
        } else {
            x
        }
    };
    let mut out = Vec::with_capacity(tri.len());
    for t in tri {
        let (a, b, c) = (t[0], t[1], t[2]);
        let (ab, ac, ap) = (sub(&b, &a), sub(&c, &a), sub(point, &a));
        let (d1, d2) = (dot(&ab, &ap), dot(&ac, &ap));
        let bp = sub(point, &b);
        let (d3, d4) = (dot(&ab, &bp), dot(&ac, &bp));
        let cp = sub(point, &c);
        let (d5, d6) = (dot(&ab, &cp), dot(&ac, &cp));
        let vc = d1 * d4 - d3 * d2;
        let vb = d5 * d2 - d1 * d6;
        let va = d3 * d6 - d5 * d4;
        let closest = if d1 <= 0.0 && d2 <= 0.0 {
            a
        } else if d3 >= 0.0 && d4 <= d3 {
            b
        } else if d6 >= 0.0 && d5 <= d6 {
            c
        } else if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
            along(&a, d1 / (d1 - d3), &ab)
        } else if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
            along(&a, d2 / (d2 - d6), &ac)
        } else if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
            along(&b, (d4 - d3) / ((d4 - d3) + (d5 - d6)), &sub(&c, &b))
        } else {
            let denominator = va + vb + vc;
            let (v, w) = (vb / denominator, vc / denominator);
            let rest = [
                a[0] + v * ab[0] + w * ac[0],
                a[1] + v * ab[1] + w * ac[1],
                a[2] + v * ab[2] + w * ac[2],
            ];
            [nan_to_num(rest[0]), nan_to_num(rest[1]), nan_to_num(rest[2])]
        };
        out.push(norm3(&sub(&closest, point)));
    }
    out
}

// py: backend/app/services/milling_ball_path.py::row_lines @ 492a4682af2c
pub fn row_lines(region: &Geometry, along: usize, step: f64) -> ScResult<Vec<Vec<Vec<V2>>>> {
    if region.is_empty()? {
        return Ok(vec![]);
    }
    let (x0, y0, x1, y1) = region.bounds()?;
    let (low, high) = if along == 0 { (y0, y1) } else { (x0, x1) };
    let (first, last) = if along == 0 { (x0 - 1.0, x1 + 1.0) } else { (y0 - 1.0, y1 + 1.0) };
    let count = 1i64.max(ceil_i((high - low) / step - 1e-9));
    let build_row = |index: i64| -> ScResult<Vec<Vec<V2>>> {
        let at = low + (high - low) * index as f64 / count as f64;
        let line = Geometry::line_string(&if along == 0 { [(first, at), (last, at)] } else { [(at, first), (at, last)] })?;
        let found = region.intersection(&line)?;
        let mut pieces: Vec<Vec<V2>> = Vec::new();
        for piece in parts_of(&found)? {
            if piece.geom_type() != "LineString" || piece.length()? <= 1e-6 {
                continue;
            }
            let mut coords: Vec<V2> = piece.coords()?.into_iter().map(|(x, y)| [x, y]).collect();
            if coords[coords.len() - 1][along] < coords[0][along] {
                coords.reverse();
            }
            pieces.push(coords);
        }
        pieces.sort_by(|a, b| PyFloat(a[0][along]).cmp(&PyFloat(b[0][along])));
        Ok(pieces)
    };
    #[cfg(not(target_arch = "wasm32"))]
    if count >= 16 {
        return (0..=count).into_par_iter().map(build_row).collect();
    }
    (0..=count).map(build_row).collect()
}

// py: backend/app/services/milling_ball_path.py::sampled @ e0dbb0cb57f2
pub fn sampled(points: &[V2], spacing: f64) -> Vec<V2> {
    let mut out: Vec<V2> = points.iter().take(1).copied().collect();
    for (a, b) in points.iter().zip(points.iter().skip(1)) {
        let d = [b[0] - a[0], b[1] - a[1]];
        let count = 1i64.max(ceil_i(sc_np::norm(&d) / spacing - 1e-9));
        for i in 1..=count {
            let share = i as f64 / count as f64;
            out.push([a[0] + share * d[0], a[1] + share * d[1]]);
        }
    }
    out
}

fn refined_with_masks(
    surface: &DropSurface,
    points: Vec<V2>,
    radius: f64,
    target: Option<&[bool]>,
    corner_mask: Option<&[bool]>,
    edge_mask: Option<&[bool]>,
    heights: Vec<f64>,
    own: Vec<f64>,
    parallel_drop: bool,
) -> (Vec<V2>, Vec<f64>, Vec<f64>) {
    let (mut points, mut heights, mut own) = (points, heights, own);
    let mut fresh = vec![true; points.len().saturating_sub(1)];
    for _ in 0..REFINE_LEVELS {
        if points.len() < 2 || !fresh.iter().any(|x| *x) {
            break;
        }
        let todo: Vec<usize> = (0..fresh.len()).filter(|i| fresh[*i]).collect();
        let middle: Vec<V2> = todo
            .iter()
            .map(|i| [(points[*i][0] + points[i + 1][0]) / 2.0, (points[*i][1] + points[i + 1][1]) / 2.0])
            .collect();
        let (found, mine) = surface.drop_with_masks(&middle, radius, target, corner_mask, edge_mask, parallel_drop);
        let mut split = Vec::with_capacity(todo.len());
        for (k, i) in todo.iter().enumerate() {
            let chord = (heights[*i] + heights[i + 1]) / 2.0;
            let finite = found[k].is_finite() && chord.is_finite();
            let d = [points[i + 1][0] - points[*i][0], points[i + 1][1] - points[*i][1]];
            let dxy = norm2(&d);
            let dz = if finite { heights[i + 1] - heights[*i] } else { 0.0 };
            let seg3 = (dxy * dxy + dz * dz).sqrt();
            let cos_slope = if seg3 > 1e-12 { dxy / seg3 } else { 1.0 };
            let gap = if finite { (found[k] - chord) * cos_slope } else { 0.0 };
            let mut s = finite && (gap > REFINE_MM || gap < -LEAVE_MM);
            // A segment with one end in no contact: its middle shows where the contact ends.
            s = s || (heights[*i].is_finite() != heights[i + 1].is_finite());
            s = s && dxy > 1e-3;
            split.push(s);
        }
        if !split.iter().any(|x| *x) {
            break;
        }
        let at: Vec<usize> = todo.iter().zip(&split).filter(|(_, s)| **s).map(|(i, _)| i + 1).collect();
        let values: Vec<usize> = (0..todo.len()).filter(|k| split[*k]).collect();
        let (mut new_points, mut new_heights, mut new_own) = (
            Vec::with_capacity(points.len() + at.len()),
            Vec::with_capacity(points.len() + at.len()),
            Vec::with_capacity(points.len() + at.len()),
        );
        let mut next = 0usize;
        for index in 0..points.len() {
            if next < at.len() && at[next] == index {
                let k = values[next];
                new_points.push(middle[k]);
                new_heights.push(found[k]);
                new_own.push(mine[k]);
                next += 1;
            }
            new_points.push(points[index]);
            new_heights.push(heights[index]);
            new_own.push(own[index]);
        }
        points = new_points;
        heights = new_heights;
        own = new_own;
        // The two halves of each split segment are the segments of the next level.
        let mut marks = vec![false; points.len() - 1];
        for (n, a) in at.iter().enumerate() {
            let new = a + n;
            marks[new - 1] = true;
            marks[new] = true;
        }
        fresh = marks;
    }
    (points, heights, own)
}

// py: backend/app/services/milling_ball_path.py::refined @ 18759b541be0
pub fn refined(
    surface: &DropSurface,
    points: Vec<V2>,
    radius: f64,
    target: Option<&[bool]>,
    heights: Vec<f64>,
    own: Vec<f64>,
) -> (Vec<V2>, Vec<f64>, Vec<f64>) {
    let masks = target.map(|t| surface.target_masks_arc(t));
    let (cm, em) = match &masks {
        Some((c, e)) => (Some(c.as_slice()), Some(e.as_slice())),
        None => (None, None),
    };
    refined_with_masks(surface, points, radius, target, cm, em, heights, own, true)
}

// py: backend/app/services/milling_ball_path.py::simplified @ 34dc8474e74f
pub fn simplified(points: &[V3]) -> Vec<V3> {
    if points.len() <= 2 {
        return points.to_vec();
    }
    let tol2 = SIMPLIFY_MM * SIMPLIFY_MM;
    let mut keep = vec![0usize];
    let mut anchor = 0usize;
    while anchor < points.len() - 1 {
        let mut end = anchor + 1;
        let mut probe = anchor + 2;
        while probe < points.len() {
            let (a, b) = (points[anchor], points[probe]);
            let span = &points[anchor + 1..probe];
            let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let len2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
            if len2 <= 1e-24 {
                break;
            }
            let off_chord = span.iter().any(|s| {
                let as_ = [s[0] - a[0], s[1] - a[1], s[2] - a[2]];
                let t = ((as_[0] * ab[0] + as_[1] * ab[1] + as_[2] * ab[2]) / len2).clamp(0.0, 1.0);
                let dx = as_[0] - t * ab[0];
                let dy = as_[1] - t * ab[1];
                let dz = as_[2] - t * ab[2];
                dx * dx + dy * dy + dz * dz > tol2
            });
            if off_chord {
                break;
            }
            end = probe;
            probe += 1;
        }
        keep.push(end);
        anchor = end;
    }
    keep.iter().map(|i| points[*i]).collect()
}

// py: backend/app/services/milling_ball_path.py::runs @ 2e46f835d5f6
pub fn runs(mask: &[bool]) -> Vec<(usize, usize)> {
    let mut found = Vec::new();
    let mut start: Option<usize> = None;
    for (index, value) in mask.iter().enumerate() {
        if *value && start.is_none() {
            start = Some(index);
        } else if !*value && start.is_some() {
            found.push((start.unwrap(), index));
            start = None;
        }
    }
    if let Some(start) = start {
        found.push((start, mask.len()));
    }
    found
}

/// Detect whether the triangles selected by `mask` form an elongated 1D-extruded / ruled surface
/// along X (`0`) or Y (`1`). Returns `Some((ruling_axis, ruling_min, ruling_max))` when the 2D
/// aspect ratio is at least `RULED_ASPECT_MIN` and the area-weighted normal component along the
/// long axis is at most `RULED_NORMAL_MAX`.
pub fn ruled_axis(surface: &DropSurface, mask: &[bool]) -> Option<(usize, f64, f64)> {
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut sum_nx = 0.0;
    let mut sum_ny = 0.0;
    let mut sum_area2 = 0.0;
    let mut count = 0usize;
    for (t, m) in surface.tri.iter().zip(mask) {
        if !*m {
            continue;
        }
        count += 1;
        for p in t {
            min_x = npmin(min_x, p[0]);
            max_x = npmax(max_x, p[0]);
            min_y = npmin(min_y, p[1]);
            max_y = npmax(max_y, p[1]);
        }
        let a = [t[1][0] - t[0][0], t[1][1] - t[0][1], t[1][2] - t[0][2]];
        let b = [t[2][0] - t[0][0], t[2][1] - t[0][1], t[2][2] - t[0][2]];
        let cx = (a[1] * b[2] - a[2] * b[1]).abs();
        let cy = (a[2] * b[0] - a[0] * b[2]).abs();
        let cz = (a[0] * b[1] - a[1] * b[0]).abs();
        sum_nx += cx;
        sum_ny += cy;
        sum_area2 += (cx * cx + cy * cy + cz * cz).sqrt();
    }
    if count == 0 || sum_area2 <= 1e-12 {
        return None;
    }
    let dx = max_x - min_x;
    let dy = max_y - min_y;
    let (ruling, span_long, span_short, n_long, r_lo, r_hi) = if dx >= dy {
        (0usize, dx, dy, sum_nx, min_x, max_x)
    } else {
        (1usize, dy, dx, sum_ny, min_y, max_y)
    };
    if span_long <= 1e-3 || span_long < RULED_ASPECT_MIN * span_short.max(1e-6) {
        return None;
    }
    if n_long > RULED_NORMAL_MAX * sum_area2 {
        return None;
    }
    Some((ruling, r_lo, r_hi))
}

/// Build 3D arc-length-spaced longitudinal lines along the ruling axis for a verified 1D-extruded
/// region component. Returns `Ok(None)` if the region is not cross-section invariant or if
/// longitudinal passes would not reduce row count relative to cross-rastering.
fn ruled_longitudinal_lines(
    surface: &DropSurface,
    part: &Geometry,
    step: f64,
    radius: f64,
    target: &[bool],
    cm: &[bool],
    em: &[bool],
    part_mask: &[bool],
) -> ScResult<Option<Vec<Vec<Vec<V2>>>>> {
    let (ruling, tri_r_lo, tri_r_hi) = match ruled_axis(surface, part_mask) {
        Some(found) => found,
        None => return Ok(None),
    };
    if tri_r_hi - tri_r_lo < 2.0 * step || step <= 1e-9 {
        return Ok(None);
    }
    let (x0, y0, x1, y1) = part.bounds()?;
    let across = 1 - ruling;
    let (across_lo, across_hi) = if across == 0 { (x0, x1) } else { (y0, y1) };
    let (ruling_lo, ruling_hi) = if ruling == 0 { (x0, x1) } else { (y0, y1) };
    if across_hi - across_lo <= 1e-9 || ruling_hi - ruling_lo <= 1e-9 {
        return Ok(None);
    }
    let cross_count = 1usize.max(ceil_i((ruling_hi - ruling_lo) / step - 1e-9) as usize);

    // Sample K interior cross-sections strictly inside the target triangles' ruling extent
    // (avoiding buffered end caps) to verify cross-section invariance and capture exact 3D profile.
    let k_slices = RULED_SLICE_FRACTIONS.len();
    let slice_vs: Vec<f64> =
        RULED_SLICE_FRACTIONS.iter().map(|&f| tri_r_lo + f * (tri_r_hi - tri_r_lo)).collect();

    let init_spacing = SAMPLE_MM.min(0.5 * step).max(0.05);
    let init_n = 2usize.max(ceil_i((across_hi - across_lo) / init_spacing - 1e-9) as usize);
    let mut us: Vec<f64> =
        (0..=init_n).map(|i| across_lo + (across_hi - across_lo) * (i as f64) / (init_n as f64)).collect();

    let make_pt = |u: f64, v: f64| -> V2 { if across == 0 { [u, v] } else { [v, u] } };
    let eval_slices = |coords: &[f64]| -> (Vec<Vec<f64>>, Vec<Vec<bool>>) {
        let mut pts = Vec::with_capacity(k_slices * coords.len());
        for &v in &slice_vs {
            for &u in coords {
                pts.push(make_pt(u, v));
            }
        }
        let (h_all, o_all) = surface.drop_with_masks(&pts, radius, Some(target), Some(cm), Some(em), true);
        let mut heights = Vec::with_capacity(k_slices);
        let mut mines = Vec::with_capacity(k_slices);
        let m = coords.len();
        for k in 0..k_slices {
            let base = k * m;
            let hs = h_all[base..base + m].to_vec();
            let ms: Vec<bool> = o_all[base..base + m]
                .iter()
                .zip(&hs)
                .map(|(o, h)| o.is_finite() && *o >= h - OWN_MM)
                .collect();
            heights.push(hs);
            mines.push(ms);
        }
        (heights, mines)
    };

    let (mut heights, mut mines) = eval_slices(&us);
    let ds_limit = (0.25 * step).min(0.25).max(0.02);
    let tol_refine = REFINE_MM.min(LEAVE_MM);
    let mut fresh = vec![true; us.len().saturating_sub(1)];

    for _ in 0..RULED_CROSS_REFINE_LEVELS {
        if us.len() < 2 || us.len() >= 4096 || !fresh.iter().any(|&x| x) {
            break;
        }
        let todo: Vec<usize> = (0..fresh.len()).filter(|&i| fresh[i] && (us[i + 1] - us[i]) > 1e-4).collect();
        if todo.is_empty() {
            break;
        }
        let mids: Vec<f64> = todo.iter().map(|&i| 0.5 * (us[i] + us[i + 1])).collect();
        let (mid_h, mid_m) = eval_slices(&mids);

        let mut split = Vec::with_capacity(todo.len());
        for (idx, &i) in todo.iter().enumerate() {
            let du = us[i + 1] - us[i];
            let mut need = false;
            for k in 0..k_slices {
                let m0 = mines[k][i];
                let m1 = mines[k][i + 1];
                let mm = mid_m[k][idx];
                if m0 != m1 || m0 != mm {
                    need = true;
                    break;
                }
                if !m0 && !m1 && !mm {
                    continue;
                }
                let h0 = heights[k][i];
                let h1 = heights[k][i + 1];
                let hm = mid_h[k][idx];
                if h0.is_finite() != h1.is_finite() || !hm.is_finite() {
                    need = true;
                    break;
                }
                if h0.is_finite() && h1.is_finite() {
                    let dz = h1 - h0;
                    let seg3 = (du * du + dz * dz).sqrt();
                    if seg3 > ds_limit {
                        need = true;
                        break;
                    }
                    let cos_slope = if seg3 > 1e-12 { du / seg3 } else { 1.0 };
                    let gap = ((hm - 0.5 * (h0 + h1)) * cos_slope).abs();
                    if gap > tol_refine {
                        need = true;
                        break;
                    }
                }
            }
            split.push(need);
        }
        if !split.iter().any(|&x| x) {
            break;
        }

        let at: Vec<usize> = todo.iter().zip(&split).filter(|(_, &s)| s).map(|(&i, _)| i + 1).collect();
        let vals: Vec<usize> = (0..todo.len()).filter(|&idx| split[idx]).collect();
        let new_len = us.len() + at.len();
        let mut new_us = Vec::with_capacity(new_len);
        let mut new_h: Vec<Vec<f64>> = (0..k_slices).map(|_| Vec::with_capacity(new_len)).collect();
        let mut new_m: Vec<Vec<bool>> = (0..k_slices).map(|_| Vec::with_capacity(new_len)).collect();
        let mut next = 0usize;
        for index in 0..us.len() {
            if next < at.len() && at[next] == index {
                let idx = vals[next];
                new_us.push(mids[idx]);
                for k in 0..k_slices {
                    new_h[k].push(mid_h[k][idx]);
                    new_m[k].push(mid_m[k][idx]);
                }
                next += 1;
            }
            new_us.push(us[index]);
            for k in 0..k_slices {
                new_h[k].push(heights[k][index]);
                new_m[k].push(mines[k][index]);
            }
        }
        us = new_us;
        heights = new_h;
        mines = new_m;

        let mut marks = vec![false; us.len() - 1];
        for (n, &a) in at.iter().enumerate() {
            let pos = a + n;
            marks[pos - 1] = true;
            marks[pos] = true;
        }
        fresh = marks;
    }

    // Verify cross-section invariance across the K slices (rejects cones, tapers, twisted/freeform faces).
    let active_slices = (0..k_slices).filter(|&k| mines[k].iter().any(|&m| m)).count();
    if active_slices < 2 {
        return Ok(None);
    }
    let n_u = us.len();
    for j in 0..n_u {
        let mut z_min = f64::INFINITY;
        let mut z_max = f64::NEG_INFINITY;
        let mut hits = 0usize;
        let mut slope_cos_min = 1.0_f64;
        for k in 0..k_slices {
            if mines[k][j] && heights[k][j].is_finite() {
                let z = heights[k][j];
                z_min = npmin(z_min, z);
                z_max = npmax(z_max, z);
                hits += 1;
                // Local cos(slope) from adjacent finite samples on slice k so normal offset is measured.
                let mut best_c = 1.0_f64;
                if j > 0 && heights[k][j - 1].is_finite() {
                    let du = us[j] - us[j - 1];
                    let dz = z - heights[k][j - 1];
                    let s3 = (du * du + dz * dz).sqrt();
                    if s3 > 1e-12 {
                        best_c = best_c.min(du / s3);
                    }
                }
                if j + 1 < n_u && heights[k][j + 1].is_finite() {
                    let du = us[j + 1] - us[j];
                    let dz = heights[k][j + 1] - z;
                    let s3 = (du * du + dz * dz).sqrt();
                    if s3 > 1e-12 {
                        best_c = best_c.min(du / s3);
                    }
                }
                slope_cos_min = slope_cos_min.min(best_c);
            }
        }
        if hits >= 2 {
            let spread_perp = (z_max - z_min) * slope_cos_min;
            if spread_perp > RULED_Z_SPREAD_MAX {
                return Ok(None);
            }
        }
    }

    // Build 3D arc-length-spaced cross-section coordinates across all target runs,
    // including concave-curvature compensation so concave fillets also maintain uniform scallop height.
    let any_mine: Vec<bool> = (0..n_u).map(|j| (0..k_slices).any(|k| mines[k][j])).collect();
    let mut pass_us: Vec<f64> = Vec::new();
    for (first, end) in runs(&any_mine) {
        let len = end - first;
        if len == 0 {
            continue;
        }
        if len == 1 {
            pass_us.push(us[first]);
            continue;
        }
        let mut cum_s = vec![0.0_f64; len];
        let mut prev_alpha: Vec<Option<f64>> = vec![None; k_slices];
        for off in 0..(len - 1) {
            let j = first + off;
            let du = us[j + 1] - us[j];
            let mut seg_ds = du;
            for k in 0..k_slices {
                if mines[k][j] && mines[k][j + 1] && heights[k][j].is_finite() && heights[k][j + 1].is_finite() {
                    let dz = heights[k][j + 1] - heights[k][j];
                    let ds_c = (du * du + dz * dz).sqrt();
                    let alpha = dz.atan2(du);
                    let ds_eff = match prev_alpha[k] {
                        Some(pa) if alpha > pa => {
                            // Concave upward curvature (z'' > 0): ds_surf = ds_c + R * d_alpha,
                            // scallop height is governed by geometric mean sqrt(ds_c * ds_surf).
                            let d_alpha = (alpha - pa).min(std::f64::consts::FRAC_PI_2);
                            (ds_c * (ds_c + radius * d_alpha)).sqrt()
                        }
                        _ => ds_c,
                    };
                    prev_alpha[k] = Some(alpha);
                    if ds_eff > seg_ds {
                        seg_ds = ds_eff;
                    }
                } else {
                    prev_alpha[k] = None;
                }
            }
            cum_s[off + 1] = cum_s[off] + seg_ds;
        }

        let total_s = cum_s[len - 1];
        if total_s <= 1e-9 {
            pass_us.push(us[first]);
            continue;
        }
        // Tiny 0.01 mm 3D arc-length inset at boundaries bordering !any_mine avoids OWN_MM seam chatter
        // while adding < 0.01 mm worst-case boundary gap (<< LEFT_MM = 0.05 mm).
        let inset_lo = if first > 0 { 0.01_f64.min(0.1 * total_s) } else { 0.0 };
        let inset_hi = if end < n_u { 0.01_f64.min(0.1 * total_s) } else { 0.0 };
        let s_start = inset_lo;
        let s_end = (total_s - inset_hi).max(s_start);
        let s_span = s_end - s_start;
        let count = if s_span <= 1e-9 {
            0usize
        } else {
            1usize.max(ceil_i(s_span / step - 1e-9) as usize)
        };
        let interp_u = |target_s: f64| -> f64 {
            let pos = cum_s.partition_point(|&s| s < target_s);
            if pos == 0 {
                us[first]
            } else if pos >= len {
                us[end - 1]
            } else {
                let s0 = cum_s[pos - 1];
                let s1 = cum_s[pos];
                let frac = if (s1 - s0) > 1e-12 { (target_s - s0) / (s1 - s0) } else { 0.0 };
                us[first + pos - 1] + frac * (us[first + pos] - us[first + pos - 1])
            }
        };
        for m in 0..=count {
            let target_s = if count == 0 { s_start } else { s_start + s_span * (m as f64) / (count as f64) };
            pass_us.push(interp_u(target_s));
        }
    }

    if pass_us.is_empty() || pass_us.len() >= cross_count {
        return Ok(None);
    }

    let (first_r, last_r) = (ruling_lo - 1.0, ruling_hi + 1.0);
    let build_row = |at: f64| -> ScResult<Vec<Vec<V2>>> {
        let line = Geometry::line_string(&if ruling == 0 {
            [(first_r, at), (last_r, at)]
        } else {
            [(at, first_r), (at, last_r)]
        })?;
        let found = part.intersection(&line)?;
        let mut pieces: Vec<Vec<V2>> = Vec::new();
        for piece in parts_of(&found)? {
            if piece.geom_type() != "LineString" || piece.length()? <= 1e-6 {
                continue;
            }
            let mut coords: Vec<V2> = piece.coords()?.into_iter().map(|(x, y)| [x, y]).collect();
            if coords[coords.len() - 1][ruling] < coords[0][ruling] {
                coords.reverse();
            }
            pieces.push(coords);
        }
        pieces.sort_by(|a, b| PyFloat(a[0][ruling]).cmp(&PyFloat(b[0][ruling])));
        Ok(pieces)
    };
    #[cfg(not(target_arch = "wasm32"))]
    if pass_us.len() >= 16 {
        let rows: ScResult<Vec<Vec<Vec<V2>>>> = pass_us.par_iter().map(|&at| build_row(at)).collect();
        return Ok(Some(rows?));
    }
    let rows: ScResult<Vec<Vec<Vec<V2>>>> = pass_us.iter().map(|&at| build_row(at)).collect();
    Ok(Some(rows?))
}

// py: backend/app/services/milling_ball_path.py::surface_rows @ 116b044177f1
pub fn surface_rows(
    surface: &DropSurface,
    region: &Region,
    along: usize,
    step: f64,
    radius: f64,
    target: &[bool],
) -> ScResult<Vec<Vec<V3>>> {
    if region.is_empty()? {
        return Ok(Vec::new());
    }
    let (corner_mask, edge_mask) = surface.target_masks_arc(target);
    let cm = corner_mask.as_slice();
    let em = edge_mask.as_slice();
    let eval_row = |(index, row): (usize, &Vec<Vec<V2>>)| -> Vec<Vec<V3>> {
        let mut found: Vec<Vec<V3>> = Vec::new();
        for line in row {
            let points = sampled(line, SAMPLE_MM);
            let (heights, own) = surface.drop_with_masks(&points, radius, Some(target), Some(cm), Some(em), false);
            let (points, heights, own) =
                refined_with_masks(surface, points, radius, Some(target), Some(cm), Some(em), heights, own, false);
            let mine: Vec<bool> =
                own.iter().zip(&heights).map(|(o, h)| o.is_finite() && *o >= h - OWN_MM).collect();
            for (first, end) in runs(&mine) {
                if end - first < 2 {
                    continue;
                }
                found.push((first..end).map(|i| [points[i][0], points[i][1], heights[i]]).collect());
            }
        }
        if index % 2 == 1 {
            found = found
                .into_iter()
                .rev()
                .map(|mut piece| {
                    piece.reverse();
                    piece
                })
                .collect();
        }
        found
    };

    let region_parts = parts_of(region)?;
    let poly_parts: Vec<Geometry> = region_parts
        .into_iter()
        .filter(|g| matches!(g.geom_type(), "Polygon" | "MultiPolygon"))
        .collect();
    let components: Vec<&Geometry> = if poly_parts.is_empty() {
        vec![region]
    } else {
        poly_parts.iter().collect()
    };

    let mut pieces = Vec::new();
    for part in &components {
        let local_mask_storage: Option<Vec<bool>> = if components.len() > 1 {
            let (bx0, by0, bx1, by1) = part.bounds()?;
            Some(
                (0..target.len())
                    .map(|i| {
                        target[i]
                            && surface.hi[i][0] >= bx0
                            && surface.lo[i][0] <= bx1
                            && surface.hi[i][1] >= by0
                            && surface.lo[i][1] <= by1
                    })
                    .collect(),
            )
        } else {
            None
        };
        let part_mask: &[bool] = local_mask_storage.as_deref().unwrap_or(target);
        let rows = match ruled_longitudinal_lines(surface, part, step, radius, target, cm, em, part_mask)? {
            Some(longitudinal) => longitudinal,
            None => row_lines(part, along, step)?,
        };
        if rows.is_empty() {
            continue;
        }
        #[cfg(not(target_arch = "wasm32"))]
        let per_row: Vec<Vec<Vec<V3>>> = if rows.len() >= 4 {
            rows.par_iter().enumerate().map(eval_row).collect()
        } else {
            rows.iter().enumerate().map(eval_row).collect()
        };
        #[cfg(target_arch = "wasm32")]
        let per_row: Vec<Vec<Vec<V3>>> = rows.iter().enumerate().map(eval_row).collect();
        for found in per_row {
            pieces.extend(found);
        }
    }
    Ok(pieces)
}

// py: backend/app/services/milling_ball_path.py::_cell_tops @ e0bc4858b4a4
pub fn _cell_tops(keys: &[i64], values: &[f64]) -> Vec<usize> {
    // np.lexsort((-values, keys)): by key, then by -value; stable.
    let mut order: Vec<usize> = (0..keys.len()).collect();
    order.sort_by(|a, b| keys[*a].cmp(&keys[*b]).then(PyFloat(-values[*a]).cmp(&PyFloat(-values[*b]))));
    let mut found = Vec::new();
    for (n, index) in order.iter().enumerate() {
        if n == 0 || keys[*index] != keys[order[n - 1]] {
            found.push(*index);
        }
    }
    found
}

// py: backend/app/services/milling_ball_path.py::_small_triangles @ 899998c64848
pub fn _small_triangles(tri: Vec<Tri>, side: f64) -> Option<Vec<Tri>> {
    let mut done: Vec<Vec<Tri>> = Vec::new();
    let mut tri = tri;
    let mut broke = false;
    for _ in 0..12 {
        let wide = |t: &Tri| {
            let dx = np_max_of(t.iter().map(|p| p[0])) - np_min_of(t.iter().map(|p| p[0]));
            let dy = np_max_of(t.iter().map(|p| p[1])) - np_min_of(t.iter().map(|p| p[1]));
            npmax(dx, dy) > side
        };
        let (big, small): (Vec<Tri>, Vec<Tri>) = tri.into_iter().partition(|t| wide(t));
        done.push(small);
        tri = big;
        if tri.is_empty() {
            broke = true;
            break;
        }
        if done.iter().map(|item| item.len()).sum::<usize>() + 4 * tri.len() > REACH_PIECES {
            return None;
        }
        let half = |x: &V3, y: &V3| [(x[0] + y[0]) / 2.0, (x[1] + y[1]) / 2.0, (x[2] + y[2]) / 2.0];
        let mut next: Vec<Tri> = Vec::with_capacity(4 * tri.len());
        let mids: Vec<(V3, V3, V3)> = tri.iter().map(|t| (half(&t[0], &t[1]), half(&t[1], &t[2]), half(&t[2], &t[0]))).collect();
        for (t, (ab, _, ca)) in tri.iter().zip(&mids) {
            next.push([t[0], *ab, *ca]);
        }
        for (t, (ab, bc, _)) in tri.iter().zip(&mids) {
            next.push([*ab, t[1], *bc]);
        }
        for (t, (_, bc, ca)) in tri.iter().zip(&mids) {
            next.push([*ca, *bc, t[2]]);
        }
        for (ab, bc, ca) in &mids {
            next.push([*ab, *bc, *ca]);
        }
        tri = next;
    }
    if !broke && !tri.is_empty() {
        return None;
    }
    Some(done.into_iter().flatten().collect())
}

// py: backend/app/services/milling_ball_path.py::reaches_none @ 779a33f4fff9
pub fn reaches_none(surface: &DropSurface, low: &V2, high: &V2, radius: f64, target: &[bool]) -> bool {
    let rows: Vec<usize> = (0..target.len()).filter(|i| target[*i]).collect();
    if rows.is_empty() {
        return true;
    }
    let (low, high) = (*low, *high);
    let picks: Vec<usize> = sc_np::np_linspace(0.0, (rows.len() - 1) as f64, rows.len().min(REACH_SAMPLES), true)
        .iter()
        .map(|x| rows[*x as i64 as usize])
        .filter(|pick| surface.facet[*pick])
        .collect();
    if !picks.is_empty() {
        let centres: Vec<V2> = picks
            .iter()
            .map(|pick| {
                let t = &surface.tri[*pick];
                let n = surface.normal[*pick];
                [(t[0][0] + t[1][0] + t[2][0]) / 3.0 + radius * n[0], (t[0][1] + t[1][1] + t[2][1]) / 3.0 + radius * n[1]]
            })
            .collect();
        let (heights, own) = surface.drop(&centres, radius, Some(target));
        if own.iter().zip(&heights).any(|(o, h)| o.is_finite() && *o >= h - OWN_MM) {
            return false;
        }
    }
    let r2 = radius * radius;
    let grid = REACH_GROUP_SHARE * radius;
    // The target triangles in small groups (by the grid cell of their centre): the box and the highest point of each.
    let tri = match _small_triangles(rows.iter().map(|r| surface.tri[*r]).collect(), 2.0 * grid) {
        Some(tri) => tri,
        None => return false,
    };
    let t_lo: Vec<V2> =
        tri.iter().map(|t| [np_min_of(t.iter().map(|p| p[0])), np_min_of(t.iter().map(|p| p[1]))]).collect();
    let t_hi: Vec<V2> =
        tri.iter().map(|t| [np_max_of(t.iter().map(|p| p[0])), np_max_of(t.iter().map(|p| p[1]))]).collect();
    let t_top: Vec<f64> = tri.iter().map(|t| np_max_of(t.iter().map(|p| p[2]))).collect();
    let key: Vec<i64> = tri
        .iter()
        .map(|t| {
            let mx = (t[0][0] + t[1][0] + t[2][0]) / 3.0;
            let my = (t[0][1] + t[1][1] + t[2][1]) / 3.0;
            let cx = ((mx - low[0]) / grid).floor() as i64;
            let cy = ((my - low[1]) / grid).floor() as i64;
            cx * 1_000_003 + cy
        })
        .collect();
    let distinct = unique_i64(key.clone());
    let group: Vec<usize> = key.iter().map(|k| distinct.binary_search(k).unwrap()).collect();
    let count = group.iter().max().copied().unwrap_or(0) + 1;
    let mut g_lo = vec![[f64::INFINITY; 2]; count];
    let mut g_hi = vec![[f64::NEG_INFINITY; 2]; count];
    let mut g_top = vec![f64::NEG_INFINITY; count];
    for (index, g) in group.iter().enumerate() {
        for k in 0..2 {
            g_lo[*g][k] = npmin(g_lo[*g][k], t_lo[index][k]);
            g_hi[*g][k] = npmax(g_hi[*g][k], t_hi[index][k]);
        }
        g_top[*g] = npmax(g_top[*g], t_top[index]);
    }
    // The pieces of each group (``members``), for the groups near the radius: there the group box is too coarse.
    let mut order: Vec<usize> = (0..group.len()).collect();
    order.sort_by_key(|i| group[*i]);
    let mut starts = Vec::with_capacity(count + 1);
    let mut at = 0usize;
    for g in 0..=count {
        while at < order.len() && group[order[at]] < g {
            at += 1;
        }
        starts.push(at);
    }
    let band = 5.0 * grid;
    // The highest mesh corner of each small grid cell near the box (a part of the corners: still a lower bound).
    let mut q: Vec<V3> = surface
        .points
        .iter()
        .filter(|p| {
            p[0] >= low[0] - radius && p[1] >= low[1] - radius && p[0] <= high[0] + radius && p[1] <= high[1] + radius
        })
        .copied()
        .collect();
    if !q.is_empty() {
        let keys: Vec<i64> = q
            .iter()
            .map(|p| {
                let cx = ((p[0] - low[0]) / grid).floor() as i64;
                let cy = ((p[1] - low[1]) / grid).floor() as i64;
                cx * 1_000_003 + cy
            })
            .collect();
        let values: Vec<f64> = q.iter().map(|p| p[2]).collect();
        q = _cell_tops(&keys, &values).iter().map(|i| q[*i]).collect();
    }
    let size = if 4.0 * grid > radius / 2.0 { 4.0 * grid } else { radius / 2.0 };
    let smallest = REACH_CELL_SHARE * radius;
    let nx = 1i64.max(ceil_i((high[0] - low[0]) / size));
    let ny = 1i64.max(ceil_i((high[1] - low[1]) / size));
    let mut stack: Vec<(V2, f64)> = Vec::new();
    for i in 0..nx {
        for j in 0..ny {
            stack.push(([low[0] + i as f64 * size, low[1] + j as f64 * size], size));
        }
    }
    let mut done = 0usize;
    while let Some((corner, side)) = stack.pop() {
        done += 1;
        if done > REACH_CELLS {
            return false;
        }
        let top = [corner[0] + side, corner[1] + side];
        // The distance from the cell box to each group box (at most the distance to its triangles). A cell farther than
        // the radius less 0.01 mm from every group is outside the rows (the footprint grown by that much).
        #[allow(clippy::disallowed_methods)] // numpy np.hypot is the C library hypot
        let box_gap = |lo: &V2, hi: &V2| {
            let gx = npmax(npmax(lo[0] - top[0], corner[0] - hi[0]), 0.0);
            let gy = npmax(npmax(lo[1] - top[1], corner[1] - hi[1]), 0.0);
            // `np.hypot`: the C library hypot, the same as `f64::hypot`.
            gx.hypot(gy)
        };
        let d: Vec<f64> = (0..count).map(|g| box_gap(&g_lo[g], &g_hi[g])).collect();
        let deep: Vec<bool> = d.iter().map(|x| *x <= radius - 0.01 - band).collect();
        let edge: Vec<usize> = (0..count).filter(|g| d[*g] <= radius && !deep[*g]).collect();
        let mut heights: Vec<f64> =
            (0..count).filter(|g| deep[*g]).map(|g| g_top[g] + npmax(r2 - d[g] * d[g], 0.0).sqrt()).collect();
        let mut inside = deep.iter().any(|x| *x);
        if !edge.is_empty() {
            let mut any_close = false;
            for g in &edge {
                for member in &order[starts[*g]..starts[g + 1]] {
                    let e = box_gap(&t_lo[*member], &t_hi[*member]);
                    if e <= radius {
                        heights.push(t_top[*member] + npmax(r2 - e * e, 0.0).sqrt());
                    }
                    if e <= radius - 0.01 {
                        any_close = true;
                    }
                }
            }
            inside = inside || any_close;
        }
        if !inside {
            continue;
        }
        let upper = np_max_of(heights.iter().copied());
        let mut lower = f64::NEG_INFINITY;
        if !q.is_empty() {
            let mut near_values = Vec::new();
            for p in &q {
                let fx = npmax((p[0] - corner[0]).abs(), (p[0] - top[0]).abs());
                let fy = npmax((p[1] - corner[1]).abs(), (p[1] - top[1]).abs());
                let f2 = fx * fx + fy * fy;
                if f2 <= r2 {
                    near_values.push(p[2] + (r2 - f2).sqrt());
                }
            }
            if !near_values.is_empty() {
                lower = np_max_of(near_values);
            }
        }
        if upper >= lower - OWN_MM - 1e-6 {
            // A triangle under the whole cell: the ball over a point of the cell is at least the radius above it.
            let pool: Vec<usize> = surface.facet_index.find(&corner, &top).iter().map(|k| surface.facets[*k as usize]).collect();
            if !pool.is_empty() {
                let corners = [corner, [top[0], corner[1]], [corner[0], top[1]], top];
                let mut lows = Vec::new();
                for t in &pool {
                    let base = surface.tri[*t][0];
                    let inverse = surface.inverse[*t];
                    let under = corners.iter().all(|c| {
                        let rel = [c[0] - base[0], c[1] - base[1]];
                        let s = inverse[0][0] * rel[0] + inverse[0][1] * rel[1];
                        let w = inverse[1][0] * rel[0] + inverse[1][1] * rel[1];
                        s >= 0.0 && w >= 0.0 && s + w <= 1.0
                    });
                    if under {
                        let n = surface.normal[*t];
                        let z = corners.iter().map(|c| (surface.plane[*t] - n[0] * c[0] - n[1] * c[1]) / n[2]);
                        lows.push(np_min_of(z));
                    }
                }
                if !lows.is_empty() {
                    let found = np_max_of(lows) + radius;
                    if found > lower {
                        lower = found;
                    }
                }
            }
        }
        if upper < lower - OWN_MM - 1e-6 {
            continue;
        }
        let half = side / 2.0;
        if half < smallest - 1e-12 {
            return false;
        }
        stack.push((corner, half));
        stack.push(([corner[0] + half, corner[1] + 0.0], half));
        stack.push(([corner[0] + 0.0, corner[1] + half], half));
        stack.push(([corner[0] + half, corner[1] + half], half));
    }
    true
}

// py: backend/app/services/milling_ball_path.py::path_work @ b32b20165eb5
pub fn path_work(surface: &DropSurface, low: &V2, high: &V2, step: f64, radius: f64) -> i64 {
    let area = npmax(high[0] - low[0], 1e-6) * npmax(high[1] - low[1], 1e-6);
    let points = area / (step.max(1e-6) * SAMPLE_MM);
    let inside = surface
        .tri
        .iter()
        .filter(|t| {
            let cx = (t[0][0] + t[1][0] + t[2][0]) / 3.0;
            let cy = (t[0][1] + t[1][1] + t[2][1]) / 3.0;
            cx >= low[0] && cy >= low[1] && cx <= high[0] && cy <= high[1]
        })
        .count() as f64;
    let share = inside * (2.0 * radius).powi(2) / area;
    (points * if 1.0 > share { 1.0 } else { share }) as i64
}

// py: backend/app/services/milling_ball_path.py::link_points @ 7254ad66bfd7
pub fn link_points(surface: &DropSurface, a: &[f64], b: &[f64], radius: f64) -> Option<Vec<V3>> {
    let points = sampled(&[[a[0], a[1]], [b[0], b[1]]], SAMPLE_MM);
    let (heights, own) = surface.drop(&points, radius, None);
    if !heights.iter().all(|h| h.is_finite()) {
        return None;
    }
    let (points, heights, _) = refined(surface, points, radius, None, heights, own);
    if !heights.iter().all(|h| h.is_finite()) {
        return None;
    }
    let n = points.len();
    if n < 2 {
        return Some(vec![]);
    }
    let full: Vec<V3> = (0..n).map(|i| [points[i][0], points[i][1], heights[i]]).collect();
    let simp = simplified(&full);
    if simp.len() <= 2 {
        return Some(vec![]);
    }
    Some(simp[1..simp.len() - 1].to_vec())
}

// py: backend/app/services/milling_ball_path.py::material_layers @ dd2b91d11c51
pub fn material_layers(centres: &[f64], tops: &[f64], radius: f64, depth: f64) -> Vec<(f64, Vec<(usize, usize)>)> {
    let tips: Vec<f64> = centres.iter().map(|c| c - radius).collect();
    let deepest: Vec<f64> = tops.iter().zip(&tips).map(|(t, tip)| t - tip).collect();
    if !tops.iter().any(|t| t.is_finite()) || !deepest.iter().filter(|x| x.is_finite()).any(|x| *x > depth + 1e-6) {
        return vec![];
    }
    // np.nanmax of the finite tops.
    let top = tops.iter().filter(|t| t.is_finite()).copied().fold(f64::NEG_INFINITY, f64::max);
    let mut layers = Vec::new();
    let mut level = top - depth;
    let lowest = np_min_of(tips.iter().copied());
    while level > lowest + 1e-6 {
        let mask: Vec<bool> = tops.iter().zip(&tips).map(|(t, tip)| *t > level + 1e-6 && *tip < level - 1e-6).collect();
        let found: Vec<(usize, usize)> = runs(&mask).into_iter().filter(|item| item.1 - item.0 >= 1).collect();
        if !found.is_empty() {
            layers.push((level, found));
        }
        level -= depth;
    }
    layers
}

/// Python slice bounds `[start:end]` of a list of `count`.
fn slice_bounds(start: i64, end: i64, count: usize) -> (usize, usize) {
    let n = count as i64;
    let fix = |x: i64| if x < 0 { (x + n).max(0) } else { x.min(n) };
    let (a, b) = (fix(start), fix(end));
    (a as usize, b.max(a) as usize)
}

// py: backend/app/services/milling_ball_path.py::triangle_faces @ 799626a5db9f
pub fn triangle_faces(mesh_faces: &[Value], count: usize) -> ScResult<Vec<i64>> {
    let mut owner = vec![0i64; count];
    for (index, face) in mesh_faces.iter().enumerate() {
        let map = as_dict(face).ok_or_else(|| ScError::type_error("face is no dict"))?;
        let start = py_int_of(map.get("start").ok_or_else(|| ScError::key_error("'start'"))?)?;
        let end = py_int_of(map.get("end").ok_or_else(|| ScError::key_error("'end'"))?)?;
        let (a, b) = slice_bounds(start, end, count);
        for slot in &mut owner[a..b] {
            *slot = index as i64;
        }
    }
    Ok(owner)
}

// py: backend/app/services/milling_ball_path.py::footprint @ 9587613b7648
pub fn footprint(surface: &DropSurface, mask: &[bool]) -> ScResult<Region> {
    let tri: Vec<[V2; 3]> = surface
        .tri
        .iter()
        .zip(mask)
        .filter(|(_, m)| **m)
        .map(|(t, _)| [[t[0][0], t[0][1]], [t[1][0], t[1][1]], [t[2][0], t[2][1]]])
        .collect();
    if tri.is_empty() {
        return Geometry::empty_polygon();
    }
    let area = |t: &[V2; 3]| {
        ((t[1][0] - t[0][0]) * (t[2][1] - t[0][1]) - (t[2][0] - t[0][0]) * (t[1][1] - t[0][1])).abs() / 2.0
    };
    let mut shapes: Vec<Geometry> = Vec::new();
    for t in tri.iter().filter(|t| area(t) > 1e-10) {
        shapes.push(Geometry::polygon(&[(t[0][0], t[0][1]), (t[1][0], t[1][1]), (t[2][0], t[2][1])], &[])?);
    }
    // A face seen edge-on (a wall) has no area: the segments of its triangles, a hair wide.
    for t in tri.iter().filter(|t| area(t) <= 1e-10) {
        // `shapely.buffer(shapely.linestrings(flat), 1e-3)`: the function default is 8 segments a quarter.
        let line = Geometry::line_string(&[(t[0][0], t[0][1]), (t[1][0], t[1][1]), (t[2][0], t[2][1])])?;
        shapes.push(line.buffer(1e-3, 8, Cap::Round, Join::Round, 5.0)?);
    }
    buffer(&buffer(&shapely::unary_union(&shapes)?, 1e-4)?, -1e-4)
}

// py: backend/app/services/milling_ball_path.py::row_direction @ 11b4dbfb9bd5
pub fn row_direction(surface: &DropSurface, mask: &[bool]) -> usize {
    let tri: Vec<&Tri> = surface.tri.iter().zip(mask).filter(|(_, m)| **m).map(|(t, _)| t).collect();
    if tri.is_empty() {
        return 0;
    }
    let (mut xs, mut ys) = (Vec::with_capacity(tri.len()), Vec::with_capacity(tri.len()));
    for t in &tri {
        let a = [t[1][0] - t[0][0], t[1][1] - t[0][1], t[1][2] - t[0][2]];
        let b = [t[2][0] - t[0][0], t[2][1] - t[0][1], t[2][2] - t[0][2]];
        xs.push((a[1] * b[2] - a[2] * b[1]).abs());
        ys.push((a[2] * b[0] - a[0] * b[2]).abs());
    }
    if sc_np::np_sum(&ys) <= sc_np::np_sum(&xs) + 1e-9 {
        0
    } else {
        1
    }
}

// py: backend/app/services/milling_ball_path.py::path_centres @ 2f0ab440adb1
pub fn path_centres(moves: &[Value], frame: &[V3; 3], radius: f64, spacing: Option<f64>) -> ScResult<Vec<V3>> {
    let spacing = spacing.unwrap_or(0.1);
    let mut points: Vec<V3> = Vec::new();
    let mut previous: Option<V3> = None;
    let axis = frame[2];
    for item in moves {
        let position = vec3_of(get(item, "position"))?;
        let kind = py_str(get(item, "type"));
        if let Some(prev) = previous {
            if ["feed", "plunge", "arc"].contains(&kind.as_str()) {
                let d = [position[0] - prev[0], position[1] - prev[1], position[2] - prev[2]];
                let count = 1i64.max(ceil_i(sc_np::norm(&d) / spacing));
                for i in 0..=count {
                    let share = i as f64 / count as f64;
                    points.push([
                        prev[0] + share * d[0] + radius * axis[0],
                        prev[1] + share * d[1] + radius * axis[1],
                        prev[2] + share * d[2] + radius * axis[2],
                    ]);
                }
            }
        }
        previous = Some(position);
    }
    Ok(points)
}

/// `np.asarray(value, float)` of a 3D position.
fn vec3_of(value: &Value) -> ScResult<V3> {
    // A dict gives no items: Python's np.asarray raises an exception (no stop), as the Err below.
    let items = items_if_list(value);
    if items.len() != 3 {
        return Err(ScError::value_error("the position is no 3D point"));
    }
    Ok([py_float(&items[0])?, py_float(&items[1])?, py_float(&items[2])?])
}

// py: backend/app/services/milling_ball_path.py::gouges @ e251e7c7e633
pub fn gouges(surface: &DropSurface, moves: &[Value], frame: &[V3; 3], radius: f64, limit: f64) -> ScResult<Vec<Value>> {
    let mut samples: Vec<Vec<V3>> = Vec::new();
    let mut previous: Option<V3> = None;
    for item in moves {
        let world = vec3_of(get(item, "position"))?;
        // `position @ frame.T` of one 1-D position.
        let position = mat_vec(frame, &world);
        let kind = py_str(get(item, "type"));
        if let Some(prev) = previous {
            if ["feed", "plunge", "arc"].contains(&kind.as_str()) {
                if kind == "plunge" || sc_np::norm(&[position[0] - prev[0], position[1] - prev[1]]) <= 1e-9 {
                    // Straight down: the drop height is the highest contact on the whole vertical line.
                    samples.push(vec![if position[2] <= prev[2] { position } else { prev }]);
                } else {
                    // The end, the middle and points ``SAMPLE_MM`` apart (the start is the end of the move before).
                    let d = [position[0] - prev[0], position[1] - prev[1], position[2] - prev[2]];
                    let count = 2i64.max(ceil_i(sc_np::norm(&d) / SAMPLE_MM));
                    let first = if samples.is_empty() { 0 } else { 1 };
                    samples.push(
                        (first..=count)
                            .map(|i| {
                                let share = i as f64 / count as f64;
                                [prev[0] + share * d[0], prev[1] + share * d[1], prev[2] + share * d[2]]
                            })
                            .collect(),
                    );
                }
            }
        }
        previous = Some(position);
    }
    if samples.is_empty() {
        return Ok(vec![]);
    }
    let points: Vec<V3> = samples.into_iter().flatten().collect();
    let centres: Vec<V3> = points.iter().map(|p| [p[0] + 0.0, p[1] + 0.0, p[2] + radius]).collect();
    let (found, _) = surface.drop(&centres.iter().map(|c| [c[0], c[1]]).collect::<Vec<_>>(), radius, None);
    let flagged: Vec<usize> = (0..centres.len())
        .filter(|i| {
            let gap = found[*i] - centres[*i][2];
            gap.is_finite() && gap > limit
        })
        .collect();
    if flagged.is_empty() {
        return Ok(vec![]);
    }
    let distances = surface.distance(&flagged.iter().map(|i| centres[*i]).collect::<Vec<_>>(), radius + 1.0);
    let mut result = Vec::new();
    for (index, distance) in flagged.iter().zip(&distances) {
        let depth = radius - distance;
        if depth > limit {
            let p = points[*index];
            result.push(json!({"depth_mm": num_f(py_round(depth, 4)), "at_local": [num_f(p[0]), num_f(p[1]), num_f(p[2])]}));
        }
    }
    Ok(result)
}

// py: backend/app/services/milling_ball_path.py::ball_coverage @ 768fe538d9f3
pub fn ball_coverage(points: &[V3], centres: &[V3], radius: f64) -> Vec<f64> {
    if centres.is_empty() {
        return vec![f64::INFINITY; points.len()];
    }
    // cKDTree(centres).query(points, k=1): exact 3D Euclidean nearest neighbor via R*-tree.
    // For tiny inputs, linear scan avoids tree build overhead; for dense 3D meshes / ball paths,
    // R*-tree turns O(N * M) billions of iterations into O((N + M) log M) milliseconds.
    if points.len().saturating_mul(centres.len()) <= 64_000 {
        return points
            .iter()
            .map(|p| {
                let mut best = f64::INFINITY;
                for c in centres {
                    let d = norm3(&[p[0] - c[0], p[1] - c[1], p[2] - c[2]]);
                    if d < best {
                        best = d;
                    }
                }
                best - radius
            })
            .collect();
    }
    let finite_centres: Vec<[f64; 3]> = centres
        .iter()
        .copied()
        .filter(|c| c[0].is_finite() && c[1].is_finite() && c[2].is_finite())
        .collect();
    if finite_centres.is_empty() {
        return vec![f64::INFINITY; points.len()];
    }
    let tree: rstar::RTree<[f64; 3]> = rstar::RTree::bulk_load(finite_centres);
    let query_one = |p: &V3| -> f64 {
        if !(p[0].is_finite() && p[1].is_finite() && p[2].is_finite()) {
            return f64::INFINITY;
        }
        match tree.nearest_neighbor(p) {
            Some(c) => norm3(&[p[0] - c[0], p[1] - c[1], p[2] - c[2]]) - radius,
            None => f64::INFINITY,
        }
    };
    #[cfg(not(target_arch = "wasm32"))]
    if points.len() >= 128 {
        return points.par_iter().map(query_one).collect();
    }
    points.iter().map(query_one).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    const ID_FRAME: [V3; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

    /// Build a triangulated grid surface `z = f(u, v)` for `(u, v)` in `[u0, u1] x [v0, v1]`.
    fn grid_mesh<F: Fn(f64, f64) -> f64>(
        u0: f64,
        u1: f64,
        nu: usize,
        v0: f64,
        v1: f64,
        nv: usize,
        z_fn: F,
    ) -> (Vec<V3>, Vec<[usize; 3]>) {
        let mut verts = Vec::with_capacity((nu + 1) * (nv + 1));
        for j in 0..=nv {
            let v = v0 + (v1 - v0) * (j as f64) / (nv as f64);
            for i in 0..=nu {
                let u = u0 + (u1 - u0) * (i as f64) / (nu as f64);
                verts.push([u, v, z_fn(u, v)]);
            }
        }
        let mut tris = Vec::with_capacity(2 * nu * nv);
        let row = nu + 1;
        for j in 0..nv {
            for i in 0..nu {
                let a = j * row + i;
                let b = a + 1;
                let c = a + row;
                let d = c + 1;
                tris.push([a, b, d]);
                tris.push([a, d, c]);
            }
        }
        (verts, tris)
    }

    /// Build a triangulated Y-extruded arch of radius `arch_r` spanning angles `[-max_deg, +max_deg]`
    /// and length `[y0, y1]`, optionally with flat floor flanges at both sides.
    fn extruded_arch_mesh(
        arch_r: f64,
        max_deg: f64,
        n_arc: usize,
        y0: f64,
        y1: f64,
        ny: usize,
        along_x: bool,
    ) -> (Vec<V3>, Vec<[usize; 3]>) {
        let max_rad = max_deg.to_radians();
        let mut verts = Vec::with_capacity((n_arc + 1) * (ny + 1));
        for j in 0..=ny {
            let long = y0 + (y1 - y0) * (j as f64) / (ny as f64);
            for i in 0..=n_arc {
                let theta = -max_rad + 2.0 * max_rad * (i as f64) / (n_arc as f64);
                let across = arch_r * theta.sin();
                let z = arch_r * theta.cos();
                if along_x {
                    verts.push([long, across, z]);
                } else {
                    verts.push([across, long, z]);
                }
            }
        }
        let mut tris = Vec::with_capacity(2 * n_arc * ny);
        let row = n_arc + 1;
        for j in 0..ny {
            for i in 0..n_arc {
                let a = j * row + i;
                let b = a + 1;
                let c = a + row;
                let d = c + 1;
                tris.push([a, b, d]);
                tris.push([a, d, c]);
            }
        }
        (verts, tris)
    }

    fn moves_from_pieces(pieces: &[Vec<V3>], radius: f64) -> Vec<Value> {
        let mut moves = Vec::new();
        for piece in pieces {
            let simp = simplified(piece);
            if simp.len() < 2 {
                continue;
            }
            let s0 = simp[0];
            moves.push(json!({"type": "rapid", "position": [s0[0], s0[1], 100.0]}));
            moves.push(json!({"type": "plunge", "position": [s0[0], s0[1], s0[2] - radius]}));
            for p in &simp[1..] {
                moves.push(json!({"type": "feed", "position": [p[0], p[1], p[2] - radius]}));
            }
            let sl = simp[simp.len() - 1];
            moves.push(json!({"type": "retract", "position": [sl[0], sl[1], 100.0]}));
        }
        moves
    }

    fn sample_mesh_points(verts: &[V3], tris: &[[usize; 3]]) -> Vec<V3> {
        let mut pts = Vec::with_capacity(tris.len() * 4);
        for t in tris {
            let (a, b, c) = (verts[t[0]], verts[t[1]], verts[t[2]]);
            pts.push(a);
            pts.push(b);
            pts.push(c);
            pts.push([(a[0] + b[0] + c[0]) / 3.0, (a[1] + b[1] + c[1]) / 3.0, (a[2] + b[2] + c[2]) / 3.0]);
        }
        pts
    }

    fn point_to_polyline_dist(p: V3, poly: &[V3]) -> f64 {
        let mut best = f64::INFINITY;
        for seg in poly.windows(2) {
            let (a, b) = (seg[0], seg[1]);
            let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let ap = [p[0] - a[0], p[1] - a[1], p[2] - a[2]];
            let len2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
            let t = if len2 > 1e-24 {
                ((ap[0] * ab[0] + ap[1] * ab[1] + ap[2] * ab[2]) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let d = norm3(&[ap[0] - t * ab[0], ap[1] - t * ab[1], ap[2] - t * ab[2]]);
            if d < best {
                best = d;
            }
        }
        best
    }

    #[test]
    fn chordal_simplification_compacts_smooth_3d_arc_within_tolerance() {
        // Dense 180-point semicircular ball-center arc (R_eff = 21.44 mm, slopes up to 87 deg).
        let r_eff = 21.44;
        let max_rad = 87.0_f64.to_radians();
        let n = 400usize;
        let dense: Vec<V3> = (0..=n)
            .map(|i| {
                let th = -max_rad + 2.0 * max_rad * (i as f64) / (n as f64);
                [r_eff * th.sin(), 0.0, r_eff * th.cos()]
            })
            .collect();
        let simp = simplified(&dense);
        // With SIMPLIFY_MM = 0.005 mm on R=21.44 mm, chord length ~ 2*sqrt(2*21.44*0.005) ~ 0.93 mm
        // across ~65 mm arc length -> ~70 segments vs 400 dense points (and vs ~230 at 0.0005 mm).
        assert!(
            simp.len() <= 90,
            "expected <= 90 simplified points at 5um 3D tolerance, got {}",
            simp.len()
        );
        let max_err = dense.iter().map(|&p| point_to_polyline_dist(p, &simp)).fold(0.0_f64, f64::max);
        assert!(
            max_err <= SIMPLIFY_MM + 1e-9,
            "max 3D chordal error {max_err:.6} exceeded SIMPLIFY_MM ({SIMPLIFY_MM})"
        );
    }

    #[test]
    fn ruled_axis_detects_extruded_and_rejects_non_ruled() {
        // Y-extruded arch: 22.8 mm wide x 200 mm long.
        let (v_y, t_y) = extruded_arch_mesh(11.44, 87.0, 48, -100.0, 100.0, 20, false);
        let s_y = DropSurface::__init__(&v_y, &t_y, &ID_FRAME);
        let m_y = vec![true; t_y.len()];
        let r_y = ruled_axis(&s_y, &m_y);
        assert_eq!(r_y.map(|x| x.0), Some(1), "Y-extruded arch should detect ruling axis Y (1)");

        // X-extruded arch: 200 mm long x 22.8 mm wide.
        let (v_x, t_x) = extruded_arch_mesh(11.44, 87.0, 48, -100.0, 100.0, 20, true);
        let s_x = DropSurface::__init__(&v_x, &t_x, &ID_FRAME);
        let m_x = vec![true; t_x.len()];
        let r_x = ruled_axis(&s_x, &m_x);
        assert_eq!(r_x.map(|x| x.0), Some(0), "X-extruded arch should detect ruling axis X (0)");

        // Non-ruled spherical dome (1:1 aspect ratio).
        let (v_d, t_d) = grid_mesh(-15.0, 15.0, 24, -15.0, 15.0, 24, |x, y| {
            let r2 = x * x + y * y;
            (900.0 - r2).max(0.0).sqrt()
        });
        let s_d = DropSurface::__init__(&v_d, &t_d, &ID_FRAME);
        assert!(ruled_axis(&s_d, &vec![true; t_d.len()]).is_none(), "dome must not be classified as ruled");

        // Elongated wavy surface along Y (high |ny| -> non-ruled).
        let (v_w, t_w) = grid_mesh(-10.0, 10.0, 12, -100.0, 100.0, 80, |x, y| {
            10.0 - 0.05 * x * x + 4.0 * (y * std::f64::consts::TAU / 40.0).sin()
        });
        let s_w = DropSurface::__init__(&v_w, &t_w, &ID_FRAME);
        assert!(
            ruled_axis(&s_w, &vec![true; t_w.len()]).is_none(),
            "wavy surface along Y must not be classified as ruled"
        );
    }

    #[test]
    fn y_extruded_steep_arch_compacts_longitudinally_with_full_coverage_and_zero_gouge() {
        let radius = 10.0;
        let step = 1.0; // SCALLOP_MM = 0.0125 mm for R = 10 mm
        let (verts, tris) = extruded_arch_mesh(11.44, 87.0, 72, -100.0, 100.0, 16, false);
        let surface = DropSurface::__init__(&verts, &tris, &ID_FRAME);
        let target = vec![true; tris.len()];
        let fp = footprint(&surface, &target).expect("footprint");
        let region = buffer(&fp, radius - 0.01).expect("buffer");
        let along = row_direction(&surface, &target);
        assert_eq!(along, 0, "original row_direction picks cross-profile X (0)");

        let pieces = surface_rows(&surface, &region, along, step, radius, &target).expect("surface_rows");
        assert!(!pieces.is_empty());

        // Verify passes run longitudinally along Y (constant X per pass) and collapse the entire
        // 200 mm straight body of every pass into a single feed segment (with refinement only on the
        // two end roll-overs).
        let mut interior_segments = 0usize;
        for piece in &pieces {
            let dx = piece.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max)
                - piece.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
            assert!(dx < 1e-6, "longitudinal Y pass should have constant X, got dx={dx}");
            let simp = simplified(piece);
            // Count simplified vertices strictly inside the straight extruded body (-99 < y < 99).
            let inner = simp.iter().filter(|p| p[1] > -99.0 && p[1] < 99.0).count();
            interior_segments += inner;
        }
        assert!(
            pieces.len() < 90,
            "expected < 90 longitudinal passes (vs ~220 cross rows), got {}",
            pieces.len()
        );
        assert!(
            interior_segments <= pieces.len() * 2,
            "expected straight extruded body to collapse to <= 2 interior points/pass, got {interior_segments} across {} passes",
            pieces.len()
        );

        // Verify zero gouges (limit = 0.012 mm = GOUGE_MM + MESH_MM) and full ball coverage (<= 0.05 mm).
        let moves = moves_from_pieces(&pieces, radius);
        let found_gouges = gouges(&surface, &moves, &ID_FRAME, radius, 0.012).expect("gouges");
        assert!(found_gouges.is_empty(), "expected zero gouges, found {found_gouges:?}");

        let centres = path_centres(&moves, &ID_FRAME, radius, Some(0.25)).expect("path_centres");
        let check_pts = sample_mesh_points(&verts, &tris);
        let gaps = ball_coverage(&check_pts, &centres, radius);
        let max_gap = gaps.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        assert!(
            max_gap <= 0.030,
            "expected uniform scallop coverage <= 0.030 mm (LEFT_MM=0.05), got {max_gap:.5} mm"
        );
    }

    #[test]
    fn x_extruded_steep_arch_compacts_longitudinally_with_full_coverage_and_zero_gouge() {
        let radius = 10.0;
        let step = 1.0;
        let (verts, tris) = extruded_arch_mesh(11.44, 87.0, 72, -100.0, 100.0, 16, true);
        let surface = DropSurface::__init__(&verts, &tris, &ID_FRAME);
        let target = vec![true; tris.len()];
        let fp = footprint(&surface, &target).expect("footprint");
        let region = buffer(&fp, radius - 0.01).expect("buffer");
        let along = row_direction(&surface, &target);

        let pieces = surface_rows(&surface, &region, along, step, radius, &target).expect("surface_rows");
        assert!(!pieces.is_empty());
        assert!(pieces.len() < 90, "expected < 90 longitudinal X passes, got {}", pieces.len());
        for piece in &pieces {
            let dy = piece.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max)
                - piece.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
            assert!(dy < 1e-6, "longitudinal X pass should have constant Y, got dy={dy}");
        }

        let moves = moves_from_pieces(&pieces, radius);
        let found_gouges = gouges(&surface, &moves, &ID_FRAME, radius, 0.012).expect("gouges");
        assert!(found_gouges.is_empty(), "expected zero gouges, found {found_gouges:?}");

        let centres = path_centres(&moves, &ID_FRAME, radius, Some(0.25)).expect("path_centres");
        let check_pts = sample_mesh_points(&verts, &tris);
        let gaps = ball_coverage(&check_pts, &centres, radius);
        let max_gap = gaps.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        assert!(max_gap <= 0.030, "expected coverage <= 0.030 mm, got {max_gap:.5} mm");
    }

    #[test]
    fn y_extruded_concave_fillet_maintains_uniform_scallop_coverage() {
        // Concave trough of radius rho = 12.0 mm machined by R = 10.0 mm ball (step = 1.0 mm).
        // Without concave curvature compensation, ball-center arc-length step = 1.0 mm leaves
        // ~0.075 mm cusp (> LEFT_MM = 0.05 mm). With compensation, cusp stays <= 0.025 mm.
        let radius = 10.0;
        let step = 1.0;
        let rho = 12.0;
        let max_rad = 65.0_f64.to_radians();
        let n_arc = 64usize;
        let ny = 12usize;
        let mut verts = Vec::with_capacity((n_arc + 1) * (ny + 1));
        for j in 0..=ny {
            let y = -80.0 + 160.0 * (j as f64) / (ny as f64);
            for i in 0..=n_arc {
                let th = -max_rad + 2.0 * max_rad * (i as f64) / (n_arc as f64);
                verts.push([rho * th.sin(), y, -rho * th.cos()]);
            }
        }
        let mut tris = Vec::with_capacity(2 * n_arc * ny);
        let row = n_arc + 1;
        for j in 0..ny {
            for i in 0..n_arc {
                let a = j * row + i;
                let b = a + 1;
                let c = a + row;
                let d = c + 1;
                tris.push([a, b, d]);
                tris.push([a, d, c]);
            }
        }
        let surface = DropSurface::__init__(&verts, &tris, &ID_FRAME);
        let target = vec![true; tris.len()];
        let fp = footprint(&surface, &target).expect("footprint");
        let region = buffer(&fp, radius - 0.01).expect("buffer");
        let along = row_direction(&surface, &target);

        let pieces = surface_rows(&surface, &region, along, step, radius, &target).expect("surface_rows");
        assert!(!pieces.is_empty());
        assert!(
            pieces.len() < 80,
            "expected longitudinal passes (< 80 vs ~180 cross rows), got {}",
            pieces.len()
        );
        for piece in &pieces {
            let dx = piece.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max)
                - piece.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
            assert!(dx < 1e-6, "longitudinal concave pass should have constant X, got dx={dx}");
        }

        let moves = moves_from_pieces(&pieces, radius);
        let found_gouges = gouges(&surface, &moves, &ID_FRAME, radius, 0.012).expect("gouges");
        assert!(found_gouges.is_empty(), "expected zero gouges, found {found_gouges:?}");

        let centres = path_centres(&moves, &ID_FRAME, radius, Some(0.25)).expect("path_centres");
        let check_pts = sample_mesh_points(&verts, &tris);
        let gaps = ball_coverage(&check_pts, &centres, radius);
        let max_gap = gaps.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        assert!(
            max_gap <= 0.035,
            "concave fillet coverage {max_gap:.5} mm must stay well below LEFT_MM=0.05 mm"
        );
    }

    #[test]
    fn tapered_cone_rejects_longitudinal_and_falls_back_to_cross_raster() {
        // Tapered half-cone along Y: radius grows from 10 mm at y=-80 to 16 mm at y=+80 (slope 3.75%,
        // |ny| ~ 0.037 <= 0.05, aspect ratio > 4:1, but cross-section shifts laterally by 6 mm!).
        // Cross-section invariance MUST reject longitudinal mode and fall back to cross-rastering.
        let radius = 10.0;
        let step = 1.5;
        let max_rad = 80.0_f64.to_radians();
        let n_arc = 40usize;
        let ny = 24usize;
        let mut verts = Vec::with_capacity((n_arc + 1) * (ny + 1));
        for j in 0..=ny {
            let frac = (j as f64) / (ny as f64);
            let y = -80.0 + 160.0 * frac;
            let r = 10.0 + 6.0 * frac;
            for i in 0..=n_arc {
                let th = -max_rad + 2.0 * max_rad * (i as f64) / (n_arc as f64);
                verts.push([r * th.sin(), y, r * th.cos()]);
            }
        }
        let mut tris = Vec::with_capacity(2 * n_arc * ny);
        let row = n_arc + 1;
        for j in 0..ny {
            for i in 0..n_arc {
                let a = j * row + i;
                let b = a + 1;
                let c = a + row;
                let d = c + 1;
                tris.push([a, b, d]);
                tris.push([a, d, c]);
            }
        }
        let surface = DropSurface::__init__(&verts, &tris, &ID_FRAME);
        let target = vec![true; tris.len()];
        let fp = footprint(&surface, &target).expect("footprint");
        let region = buffer(&fp, radius - 0.01).expect("buffer");
        let along = row_direction(&surface, &target);

        let pieces = surface_rows(&surface, &region, along, step, radius, &target).expect("surface_rows");
        assert!(!pieces.is_empty());
        // Cross-raster along X means each piece has constant Y (dy ~ 0).
        let cross_passes = pieces
            .iter()
            .filter(|piece| {
                let dy = piece.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max)
                    - piece.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
                dy < 1e-6
            })
            .count();
        assert_eq!(
            cross_passes,
            pieces.len(),
            "tapered cone must fall back to cross-rastering (constant Y per row)"
        );

        let moves = moves_from_pieces(&pieces, radius);
        let found_gouges = gouges(&surface, &moves, &ID_FRAME, radius, 0.012).expect("gouges");
        assert!(found_gouges.is_empty(), "expected zero gouges, found {found_gouges:?}");

        let centres = path_centres(&moves, &ID_FRAME, radius, Some(0.25)).expect("path_centres");
        let check_pts = sample_mesh_points(&verts, &tris);
        let gaps = ball_coverage(&check_pts, &centres, radius);
        let max_gap = gaps.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        assert!(max_gap <= 0.050, "tapered cone coverage {max_gap:.5} mm must be <= LEFT_MM=0.05 mm");
    }

    #[test]
    fn link_points_simplifies_smooth_surface_links_without_gouging() {
        let radius = 10.0;
        let (verts, tris) = extruded_arch_mesh(11.44, 87.0, 72, -100.0, 100.0, 8, false);
        let surface = DropSurface::__init__(&verts, &tris, &ID_FRAME);
        // Link straight along the flat crest of the extruded arch (constant Z -> should simplify to 0 interior pts).
        let flat_link = link_points(&surface, &[0.0, -50.0], &[0.0, 50.0], radius).expect("flat link");
        assert!(
            flat_link.is_empty(),
            "constant-Z longitudinal link should simplify to 0 interior points, got {}",
            flat_link.len()
        );
        // Link across a curved section of the arch (must simplify significantly and not gouge).
        let curved_link = link_points(&surface, &[-5.0, 0.0], &[5.0, 0.0], radius).expect("curved link");
        assert!(!curved_link.is_empty(), "curved link across arch crown needs interior points");
        assert!(curved_link.len() < 20, "curved link should be compact (< 20 pts), got {}", curved_link.len());
        let (h_a, _) = surface.drop(&[[-5.0, 0.0], [5.0, 0.0]], radius, None);
        let mut poly = vec![[-5.0, 0.0, h_a[0]]];
        poly.extend(curved_link);
        poly.push([5.0, 0.0, h_a[1]]);
        let moves = moves_from_pieces(&[poly], radius);
        let found_gouges = gouges(&surface, &moves, &ID_FRAME, radius, 0.012).expect("gouges");
        assert!(found_gouges.is_empty(), "simplified link must not gouge: {found_gouges:?}");
    }
}
