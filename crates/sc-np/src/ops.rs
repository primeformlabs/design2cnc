//! Core NumPy array operations matching `numpy==2.2.6` semantics (see rust/PLAN.md section 8).

use crate::array2d::{Array2, Array2i};
use std::cmp::Ordering;

pub const PI: f64 = std::f64::consts::PI;
pub const INF: f64 = f64::INFINITY;

/// NumPy pairwise summation base block size (matches NumPy's `pairwise_sum_DOUBLE`).
const PAIRWISE_BLOCK: usize = 128;

// ---------------------------------------------------------------------------
// Pairwise summation & reductions
// ---------------------------------------------------------------------------

fn pairwise_sum_slice(xs: &[f64]) -> f64 {
    let n = xs.len();
    if n == 0 {
        return 0.0;
    }
    if n < 8 {
        let mut res = 0.0;
        for &v in xs {
            res += v;
        }
        return res;
    }
    if n <= PAIRWISE_BLOCK {
        // 8-way unrolled base case matching NumPy's `pairwise_sum_DOUBLE`.
        let mut r0 = xs[0];
        let mut r1 = xs[1];
        let mut r2 = xs[2];
        let mut r3 = xs[3];
        let mut r4 = xs[4];
        let mut r5 = xs[5];
        let mut r6 = xs[6];
        let mut r7 = xs[7];
        let mut i = 8;
        while i + 8 <= n {
            r0 += xs[i];
            r1 += xs[i + 1];
            r2 += xs[i + 2];
            r3 += xs[i + 3];
            r4 += xs[i + 4];
            r5 += xs[i + 5];
            r6 += xs[i + 6];
            r7 += xs[i + 7];
            i += 8;
        }
        let mut res = ((r0 + r1) + (r2 + r3)) + ((r4 + r5) + (r6 + r7));
        while i < n {
            res += xs[i];
            i += 1;
        }
        res
    } else {
        // Divide at power-of-two midpoint matching NumPy's `n2 = n / 2; n2 -= n2 % 8;`
        let mut n2 = n / 2;
        n2 -= n2 % 8;
        pairwise_sum_slice(&xs[..n2]) + pairwise_sum_slice(&xs[n2..])
    }
}

/// `np.sum(a)` using NumPy's pairwise summation algorithm.
pub fn np_sum(a: &[f64]) -> f64 {
    pairwise_sum_slice(a)
}

/// `np.mean(a)` using NumPy's pairwise summation algorithm.
pub fn np_mean(a: &[f64]) -> f64 {
    if a.is_empty() {
        return f64::NAN;
    }
    pairwise_sum_slice(a) / (a.len() as f64)
}

/// `np.median(a)`
pub fn np_median(a: &[f64]) -> f64 {
    if a.is_empty() {
        return f64::NAN;
    }
    if a.iter().any(|x| x.is_nan()) {
        return f64::NAN;
    }
    let mut s = a.to_vec();
    s.sort_by(f64::total_cmp);
    let n = s.len();
    if n % 2 == 1 {
        s[n / 2]
    } else {
        0.5 * (s[n / 2 - 1] + s[n / 2])
    }
}

/// `np.prod(a)`
pub fn np_prod(a: &[f64]) -> f64 {
    let mut acc = 1.0;
    for &v in a {
        acc *= v;
    }
    acc
}

/// `np.prod(a)` for integers.
pub fn np_prod_i64(a: &[i64]) -> i64 {
    let mut acc = 1i64;
    for &v in a {
        acc *= v;
    }
    acc
}

/// `np.cumsum(a)`
pub fn np_cumsum(a: &[f64]) -> Vec<f64> {
    let mut out = Vec::with_capacity(a.len());
    let mut acc = 0.0;
    for &v in a {
        acc += v;
        out.push(acc);
    }
    out
}

/// `np.cumsum(a)` for `i64`.
pub fn np_cumsum_i64(a: &[i64]) -> Vec<i64> {
    let mut out = Vec::with_capacity(a.len());
    let mut acc = 0i64;
    for &v in a {
        acc += v;
        out.push(acc);
    }
    out
}

/// `np.diff(a)`
pub fn np_diff(a: &[f64]) -> Vec<f64> {
    if a.len() < 2 {
        return Vec::new();
    }
    a.windows(2).map(|w| w[1] - w[0]).collect()
}

/// `np.min(a)`
pub fn np_min(a: &[f64]) -> f64 {
    assert!(
        !a.is_empty(),
        "zero-size array to reduction operation minimum"
    );
    let mut best = a[0];
    for &v in &a[1..] {
        if v.is_nan() {
            return f64::NAN;
        }
        if v < best {
            best = v;
        }
    }
    best
}

/// `np.max(a)`
pub fn np_max(a: &[f64]) -> f64 {
    assert!(
        !a.is_empty(),
        "zero-size array to reduction operation maximum"
    );
    let mut best = a[0];
    for &v in &a[1..] {
        if v.is_nan() {
            return f64::NAN;
        }
        if v > best {
            best = v;
        }
    }
    best
}

/// `np.ptp(a)` (`max - min`).
pub fn np_ptp(a: &[f64]) -> f64 {
    np_max(a) - np_min(a)
}

/// `np.ptp(a, axis=0)` on a 2-D array.
pub fn np_ptp_axis0(a: &Array2) -> Vec<f64> {
    (0..a.cols).map(|c| np_ptp(&a.col(c))).collect()
}

/// `np.ptp(a, axis=1)` on a 2-D array.
pub fn np_ptp_axis1(a: &Array2) -> Vec<f64> {
    (0..a.rows).map(|r| np_ptp(a.row(r))).collect()
}

/// `np.argmin(a)` — first index wins on ties (matching NumPy).
pub fn np_argmin(a: &[f64]) -> usize {
    assert!(!a.is_empty(), "attempt to get argmin of an empty sequence");
    let mut best_idx = 0;
    let mut best_val = a[0];
    if best_val.is_nan() {
        return 0;
    }
    for (i, &v) in a.iter().enumerate().skip(1) {
        if v.is_nan() {
            return i;
        }
        if v < best_val {
            best_val = v;
            best_idx = i;
        }
    }
    best_idx
}

/// `np.argmax(a)` — first index wins on ties (matching NumPy).
pub fn np_argmax(a: &[f64]) -> usize {
    assert!(!a.is_empty(), "attempt to get argmax of an empty sequence");
    let mut best_idx = 0;
    let mut best_val = a[0];
    if best_val.is_nan() {
        return 0;
    }
    for (i, &v) in a.iter().enumerate().skip(1) {
        if v.is_nan() {
            return i;
        }
        if v > best_val {
            best_val = v;
            best_idx = i;
        }
    }
    best_idx
}

// ---------------------------------------------------------------------------
// Rounding & tolerance
// ---------------------------------------------------------------------------

/// `np.round(x, decimals)` = `rint(x * 10^n) / 10^n` (see rust/PLAN.md section 8).
pub fn np_round(x: f64, decimals: i32) -> f64 {
    if !x.is_finite() {
        return x;
    }
    if decimals == 0 {
        return x.round_ties_even();
    }
    if decimals > 0 {
        let factor = 10.0_f64.powi(decimals);
        (x * factor).round_ties_even() / factor
    } else {
        let factor = 10.0_f64.powi(-decimals);
        (x / factor).round_ties_even() * factor
    }
}

pub fn np_round_slice(a: &[f64], decimals: i32) -> Vec<f64> {
    a.iter().map(|&x| np_round(x, decimals)).collect()
}

/// `np.allclose(a, b, rtol=1e-5, atol=1e-8)`.
pub fn np_allclose(a: &[f64], b: &[f64], rtol: f64, atol: f64) -> bool {
    if a.len() != b.len() {
        return false;
    }
    for (&x, &y) in a.iter().zip(b.iter()) {
        if x.is_nan() || y.is_nan() {
            return false;
        }
        if x == y {
            continue;
        }
        if x.is_infinite() || y.is_infinite() {
            return false;
        }
        if (x - y).abs() > atol + rtol * y.abs() {
            return false;
        }
    }
    true
}

pub fn np_allclose_default(a: &[f64], b: &[f64]) -> bool {
    np_allclose(a, b, 1e-5, 1e-8)
}

// ---------------------------------------------------------------------------
// Constructors & stacking
// ---------------------------------------------------------------------------

pub fn np_array(xs: &[f64]) -> Vec<f64> {
    xs.to_vec()
}

pub fn np_asarray(xs: &[f64]) -> Vec<f64> {
    xs.to_vec()
}

pub fn np_zeros(n: usize) -> Vec<f64> {
    vec![0.0; n]
}

pub fn np_zeros_2d(rows: usize, cols: usize) -> Array2 {
    Array2::zeros(rows, cols)
}

pub fn np_ones(n: usize) -> Vec<f64> {
    vec![1.0; n]
}

pub fn np_ones_2d(rows: usize, cols: usize) -> Array2 {
    Array2::ones(rows, cols)
}

pub fn np_full(n: usize, val: f64) -> Vec<f64> {
    vec![val; n]
}

pub fn np_full_2d(rows: usize, cols: usize, val: f64) -> Array2 {
    Array2::full(rows, cols, val)
}

pub fn np_empty(n: usize) -> Vec<f64> {
    vec![0.0; n]
}

pub fn np_eye(n: usize) -> Array2 {
    Array2::eye(n)
}

/// `np.arange(start, stop, step)` for `f64`.
pub fn np_arange(start: f64, stop: f64, step: f64) -> Vec<f64> {
    if step == 0.0 || (step > 0.0 && start >= stop) || (step < 0.0 && start <= stop) {
        return Vec::new();
    }
    let count = ((stop - start) / step).ceil().max(0.0) as usize;
    (0..count).map(|i| start + (i as f64) * step).collect()
}

/// `np.arange(start, stop, step)` for `i64`.
pub fn np_arange_i64(start: i64, stop: i64, step: i64) -> Vec<i64> {
    if step == 0 || (step > 0 && start >= stop) || (step < 0 && start <= stop) {
        return Vec::new();
    }
    let mut out = Vec::new();
    let mut v = start;
    if step > 0 {
        while v < stop {
            out.push(v);
            v += step;
        }
    } else {
        while v > stop {
            out.push(v);
            v += step;
        }
    }
    out
}

/// `np.linspace(start, stop, num, endpoint=true)`.
pub fn np_linspace(start: f64, stop: f64, num: usize, endpoint: bool) -> Vec<f64> {
    if num == 0 {
        return Vec::new();
    }
    if num == 1 {
        return vec![start];
    }
    let div = if endpoint {
        (num - 1) as f64
    } else {
        num as f64
    };
    let step = (stop - start) / div;
    let mut out = Vec::with_capacity(num);
    for i in 0..num {
        if endpoint && i == num - 1 {
            out.push(stop);
        } else {
            out.push(start + (i as f64) * step);
        }
    }
    out
}

/// `np.concatenate(arrays)` for 1-D slices.
pub fn np_concatenate(arrays: &[&[f64]]) -> Vec<f64> {
    let total: usize = arrays.iter().map(|a| a.len()).sum();
    let mut out = Vec::with_capacity(total);
    for a in arrays {
        out.extend_from_slice(a);
    }
    out
}

/// `np.r_[a, b]` shorthand for 1-D concatenation.
pub fn np_r_(arrays: &[&[f64]]) -> Vec<f64> {
    np_concatenate(arrays)
}

/// `np.stack(rows, axis=0)` -> `Array2`.
pub fn np_stack(rows: &[&[f64]]) -> Array2 {
    let r = rows.len();
    let c = rows.first().map_or(0, |v| v.len());
    let mut data = Vec::with_capacity(r * c);
    for row in rows {
        assert_eq!(row.len(), c);
        data.extend_from_slice(row);
    }
    Array2 {
        rows: r,
        cols: c,
        data,
    }
}

/// `np.column_stack(cols)` -> `Array2` (`len(col)` rows x `cols.len()` cols).
pub fn np_column_stack(cols: &[&[f64]]) -> Array2 {
    let nc = cols.len();
    let nr = cols.first().map_or(0, |v| v.len());
    let mut out = Array2::zeros(nr, nc);
    for (c, col) in cols.iter().enumerate() {
        assert_eq!(col.len(), nr);
        for (r, &val) in col.iter().enumerate() {
            out.set(r, c, val);
        }
    }
    out
}

/// `np.vstack(mats)` -> `Array2`.
pub fn np_vstack(mats: &[&Array2]) -> Array2 {
    let cols = mats.first().map_or(0, |m| m.cols);
    let rows: usize = mats.iter().map(|m| m.rows).sum();
    let mut data = Vec::with_capacity(rows * cols);
    for m in mats {
        assert_eq!(m.cols, cols);
        data.extend_from_slice(&m.data);
    }
    Array2 { rows, cols, data }
}

/// `np.meshgrid(x, y, indexing="ij")` returning `(X, Y)` each of shape `(x.len(), y.len())`.
pub fn np_meshgrid_ij(x: &[f64], y: &[f64]) -> (Array2, Array2) {
    let nr = x.len();
    let nc = y.len();
    let mut gx = Array2::zeros(nr, nc);
    let mut gy = Array2::zeros(nr, nc);
    for i in 0..nr {
        for j in 0..nc {
            gx.set(i, j, x[i]);
            gy.set(i, j, y[j]);
        }
    }
    (gx, gy)
}

/// `np.meshgrid(x, y, indexing="ij")` for `i64` coordinate grids.
pub fn np_meshgrid_ij_i64(x: &[i64], y: &[i64]) -> (Array2i, Array2i) {
    let nr = x.len();
    let nc = y.len();
    let mut gx = vec![0i64; nr * nc];
    let mut gy = vec![0i64; nr * nc];
    for i in 0..nr {
        for j in 0..nc {
            gx[i * nc + j] = x[i];
            gy[i * nc + j] = y[j];
        }
    }
    (Array2i::new(nr, nc, gx), Array2i::new(nr, nc, gy))
}

/// `np.meshgrid(x, y, indexing="xy")` returning `(X, Y)` each of shape `(y.len(), x.len())`.
pub fn np_meshgrid_xy(x: &[f64], y: &[f64]) -> (Array2, Array2) {
    let nr = y.len();
    let nc = x.len();
    let mut gx = Array2::zeros(nr, nc);
    let mut gy = Array2::zeros(nr, nc);
    for i in 0..nr {
        for j in 0..nc {
            gx.set(i, j, x[j]);
            gy.set(i, j, y[i]);
        }
    }
    (gx, gy)
}

/// `np.roll(a, shift)` for 1-D slice.
pub fn np_roll<T: Clone>(a: &[T], shift: isize) -> Vec<T> {
    let n = a.len();
    if n == 0 {
        return Vec::new();
    }
    let s = shift.rem_euclid(n as isize) as usize;
    let mut out = Vec::with_capacity(n);
    out.extend_from_slice(&a[n - s..]);
    out.extend_from_slice(&a[..n - s]);
    out
}

/// `np.roll(a, shift, axis=0)` for 2-D array.
pub fn np_roll_rows(a: &Array2, shift: isize) -> Array2 {
    if a.rows == 0 {
        return a.clone();
    }
    let s = shift.rem_euclid(a.rows as isize) as usize;
    let mut data = Vec::with_capacity(a.data.len());
    for r in 0..a.rows {
        let src = (r + a.rows - s) % a.rows;
        data.extend_from_slice(a.row(src));
    }
    Array2 {
        rows: a.rows,
        cols: a.cols,
        data,
    }
}

/// `np.repeat(a, repeats)` where each `a[i]` is repeated `repeats[i]` times.
pub fn np_repeat<T: Clone>(a: &[T], repeats: &[usize]) -> Vec<T> {
    assert_eq!(a.len(), repeats.len());
    let total: usize = repeats.iter().sum();
    let mut out = Vec::with_capacity(total);
    for (val, &cnt) in a.iter().zip(repeats.iter()) {
        for _ in 0..cnt {
            out.push(val.clone());
        }
    }
    out
}

// ---------------------------------------------------------------------------
// Elementwise math, boolean ops & indexing
// ---------------------------------------------------------------------------

pub fn np_abs(a: &[f64]) -> Vec<f64> {
    a.iter().map(|x| x.abs()).collect()
}

pub fn np_sqrt(a: &[f64]) -> Vec<f64> {
    a.iter().map(|x| x.sqrt()).collect()
}

pub fn np_cbrt(x: f64) -> f64 {
    x.cbrt()
}

pub fn np_ceil(x: f64) -> f64 {
    x.ceil()
}

pub fn np_sign(x: f64) -> f64 {
    if x.is_nan() {
        f64::NAN
    } else if x > 0.0 {
        1.0
    } else if x < 0.0 {
        -1.0
    } else {
        0.0
    }
}

pub fn np_cos(a: &[f64]) -> Vec<f64> {
    a.iter().map(|x| x.cos()).collect()
}

pub fn np_sin(a: &[f64]) -> Vec<f64> {
    a.iter().map(|x| x.sin()).collect()
}

pub fn np_arctan2(y: &[f64], x: &[f64]) -> Vec<f64> {
    y.iter()
        .zip(x.iter())
        .map(|(&yi, &xi)| yi.atan2(xi))
        .collect()
}

/// `np.hypot(x, y)` (scalar and vector).
#[inline]
#[allow(clippy::disallowed_methods)] // numpy np.hypot is the C library hypot
pub fn np_hypot_scalar(x: f64, y: f64) -> f64 {
    x.hypot(y)
}

#[allow(clippy::disallowed_methods)] // numpy np.hypot is the C library hypot
pub fn np_hypot(x: &[f64], y: &[f64]) -> Vec<f64> {
    x.iter()
        .zip(y.iter())
        .map(|(&xi, &yi)| xi.hypot(yi))
        .collect()
}

/// `np.mod(a, b)` matching NumPy float remainder (same sign as divisor `b`).
pub fn np_mod_scalar(a: f64, b: f64) -> f64 {
    if b == 0.0 {
        return f64::NAN;
    }
    let mut r = a % b;
    if r != 0.0 && ((r < 0.0) != (b < 0.0)) {
        r += b;
    }
    r
}

pub fn np_mod(a: &[f64], b: f64) -> Vec<f64> {
    a.iter().map(|&x| np_mod_scalar(x, b)).collect()
}

pub fn np_subtract(a: &[f64], b: &[f64]) -> Vec<f64> {
    a.iter().zip(b.iter()).map(|(&x, &y)| x - y).collect()
}

pub fn np_maximum(a: &[f64], b: &[f64]) -> Vec<f64> {
    a.iter()
        .zip(b.iter())
        .map(|(&x, &y)| {
            if x.is_nan() || y.is_nan() {
                f64::NAN
            } else if x >= y {
                x
            } else {
                y
            }
        })
        .collect()
}

pub fn np_minimum(a: &[f64], b: &[f64]) -> Vec<f64> {
    a.iter()
        .zip(b.iter())
        .map(|(&x, &y)| {
            if x.is_nan() || y.is_nan() {
                f64::NAN
            } else if x <= y {
                x
            } else {
                y
            }
        })
        .collect()
}

#[inline]
pub fn np_clip_scalar(x: f64, lo: f64, hi: f64) -> f64 {
    if x.is_nan() {
        f64::NAN
    } else if x < lo {
        lo
    } else if x > hi {
        hi
    } else {
        x
    }
}

pub fn np_clip(a: &[f64], lo: f64, hi: f64) -> Vec<f64> {
    a.iter().map(|&x| np_clip_scalar(x, lo, hi)).collect()
}

pub fn np_where<T: Clone>(cond: &[bool], x: &[T], y: &[T]) -> Vec<T> {
    cond.iter()
        .zip(x.iter().zip(y.iter()))
        .map(|(&c, (xi, yi))| if c { xi.clone() } else { yi.clone() })
        .collect()
}

pub fn np_any(mask: &[bool]) -> bool {
    mask.iter().any(|&b| b)
}

pub fn np_all(mask: &[bool]) -> bool {
    mask.iter().all(|&b| b)
}

pub fn np_logical_and(a: &[bool], b: &[bool]) -> Vec<bool> {
    a.iter().zip(b.iter()).map(|(&x, &y)| x && y).collect()
}

pub fn np_isfinite(a: &[f64]) -> Vec<bool> {
    a.iter().map(|x| x.is_finite()).collect()
}

pub fn np_count_nonzero(mask: &[bool]) -> usize {
    mask.iter().filter(|&&b| b).count()
}

pub fn np_nonzero(mask: &[bool]) -> Vec<usize> {
    mask.iter()
        .enumerate()
        .filter_map(|(i, &b)| if b { Some(i) } else { None })
        .collect()
}

pub fn np_flatnonzero(mask: &[bool]) -> Vec<usize> {
    np_nonzero(mask)
}

/// `np.unravel_index(flat_idx, (rows, cols))`
pub fn np_unravel_index(flat_idx: usize, shape: (usize, usize)) -> (usize, usize) {
    (flat_idx / shape.1, flat_idx % shape.1)
}

/// `np.take_along_axis(arr, indices, axis=1)` on a 2-D array.
pub fn np_take_along_axis1(arr: &Array2, indices: &[Vec<usize>]) -> Array2 {
    assert_eq!(arr.rows, indices.len());
    let cols = indices.first().map_or(0, Vec::len);
    let mut out = Array2::zeros(arr.rows, cols);
    for r in 0..arr.rows {
        let row = arr.row(r);
        for (c, &idx) in indices[r].iter().enumerate() {
            out.set(r, c, row[idx]);
        }
    }
    out
}

/// No-op scope matching `with np.errstate(divide="ignore", invalid="ignore"):`
/// (Rust IEEE-754 floats never raise floating-point exceptions).
pub fn np_errstate_ignore<R>(f: impl FnOnce() -> R) -> R {
    f()
}

// ---------------------------------------------------------------------------
// Sorting, uniqueness, searching, unwrap, interp
// ---------------------------------------------------------------------------

fn cmp_f64_numpy(a: f64, b: f64) -> Ordering {
    match (a.is_nan(), b.is_nan()) {
        (true, true) => Ordering::Equal,
        (true, false) => Ordering::Greater,
        (false, true) => Ordering::Less,
        (false, false) => {
            if a < b {
                Ordering::Less
            } else if a > b {
                Ordering::Greater
            } else {
                Ordering::Equal
            }
        }
    }
}

/// `np.sort(a)`
pub fn np_sort(a: &[f64]) -> Vec<f64> {
    let mut out = a.to_vec();
    out.sort_by(|&x, &y| cmp_f64_numpy(x, y));
    out
}

/// `np.argsort(a)` (stable first-index tie rule).
pub fn np_argsort(a: &[f64]) -> Vec<usize> {
    let mut idx: Vec<usize> = (0..a.len()).collect();
    idx.sort_by(|&i, &j| cmp_f64_numpy(a[i], a[j]).then_with(|| i.cmp(&j)));
    idx
}

/// `np.argsort(a)` for `i64`.
pub fn np_argsort_i64(a: &[i64]) -> Vec<usize> {
    let mut idx: Vec<usize> = (0..a.len()).collect();
    idx.sort_by(|&i, &j| a[i].cmp(&a[j]).then_with(|| i.cmp(&j)));
    idx
}

/// `np.lexsort(keys)`: last key in `keys` is the primary sort key (matching NumPy!),
/// stable first-index tie rule.
pub fn np_lexsort(keys: &[&[f64]]) -> Vec<usize> {
    if keys.is_empty() {
        return Vec::new();
    }
    let n = keys[0].len();
    let mut idx: Vec<usize> = (0..n).collect();
    idx.sort_by(|&i, &j| {
        for key in keys.iter().rev() {
            let ord = cmp_f64_numpy(key[i], key[j]);
            if ord != Ordering::Equal {
                return ord;
            }
        }
        i.cmp(&j)
    });
    idx
}

/// `np.unique(a)` returning sorted unique values.
pub fn np_unique(a: &[f64]) -> Vec<f64> {
    let sorted = np_sort(a);
    let mut out: Vec<f64> = Vec::with_capacity(sorted.len());
    for v in sorted {
        let same_as_last = out
            .last()
            .is_some_and(|&prev| (prev.is_nan() && v.is_nan()) || (prev == v));
        if !same_as_last {
            out.push(v);
        }
    }
    out
}

/// `np.unique(a)` for `i64`.
pub fn np_unique_i64(a: &[i64]) -> Vec<i64> {
    let mut out = a.to_vec();
    out.sort();
    out.dedup();
    out
}

/// `np.searchsorted(a, v, side="left")` for `i64`.
pub fn np_searchsorted_i64(a: &[i64], v: &[i64], right: bool) -> Vec<usize> {
    v.iter()
        .map(|&target| {
            if right {
                a.partition_point(|&x| x <= target)
            } else {
                a.partition_point(|&x| x < target)
            }
        })
        .collect()
}

/// `np.searchsorted(a, v, side="left")` for `f64`.
pub fn np_searchsorted(a: &[f64], v: &[f64], right: bool) -> Vec<usize> {
    v.iter()
        .map(|&target| {
            if right {
                a.partition_point(|&x| x <= target)
            } else {
                a.partition_point(|&x| x < target)
            }
        })
        .collect()
}

/// `np.unwrap(p, discont=pi, period=2*pi)` matching NumPy's phase unwrapping.
pub fn np_unwrap(p: &[f64]) -> Vec<f64> {
    if p.len() < 2 {
        return p.to_vec();
    }
    let period = 2.0 * PI;
    let discont = PI;
    let mut out = Vec::with_capacity(p.len());
    out.push(p[0]);
    let mut offset = 0.0;
    for i in 1..p.len() {
        let dd = p[i] - p[i - 1];
        let mut ddmod = np_mod_scalar(dd + PI, period) - PI;
        if ddmod == -PI && dd > 0.0 {
            ddmod = PI;
        }
        let ph_correct = if dd.abs() < discont { 0.0 } else { ddmod - dd };
        offset += ph_correct;
        out.push(p[i] + offset);
    }
    out
}

/// `np.interp(x, xp, fp)` piecewise linear 1-D interpolation (clamped at ends).
pub fn np_interp(x: &[f64], xp: &[f64], fp: &[f64]) -> Vec<f64> {
    assert_eq!(xp.len(), fp.len());
    assert!(!xp.is_empty());
    x.iter()
        .map(|&xi| {
            if xi <= xp[0] {
                return fp[0];
            }
            let last = xp.len() - 1;
            if xi >= xp[last] {
                return fp[last];
            }
            let hi = xp.partition_point(|&v| v < xi);
            if xp[hi] == xi {
                return fp[hi];
            }
            let lo = hi - 1;
            let t = (xi - xp[lo]) / (xp[hi] - xp[lo]);
            fp[lo] + t * (fp[hi] - fp[lo])
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Vectors & einsum
// ---------------------------------------------------------------------------

/// `np.dot(a, b)` in NumPy left-to-right order.
pub fn np_dot(a: &[f64], b: &[f64]) -> f64 {
    assert_eq!(a.len(), b.len());
    let mut acc = 0.0;
    for i in 0..a.len() {
        acc += a[i] * b[i];
    }
    acc
}

/// `np.cross(a, b)` for 3-D vectors.
#[inline]
pub fn np_cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// `np.cross(a, b)` for 2-D vectors (returns scalar z component).
#[inline]
pub fn np_cross2(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

/// Batch `np.cross(a, b)` for two Nx3 matrices.
pub fn np_cross_rows(a: &Array2, b: &Array2) -> Array2 {
    assert_eq!(a.cols, 3);
    assert_eq!(b.cols, 3);
    assert_eq!(a.rows, b.rows);
    let mut out = Array2::zeros(a.rows, 3);
    for r in 0..a.rows {
        let ra = a.row(r);
        let rb = b.row(r);
        let c = np_cross([ra[0], ra[1], ra[2]], [rb[0], rb[1], rb[2]]);
        out.set(r, 0, c[0]);
        out.set(r, 1, c[1]);
        out.set(r, 2, c[2]);
    }
    out
}

/// `np.einsum("ij,ij->i", a, b)` — row-wise dot product.
pub fn np_einsum_ij_ij_i(a: &Array2, b: &Array2) -> Vec<f64> {
    assert_eq!(a.shape(), b.shape());
    let mut out = Vec::with_capacity(a.rows);
    for i in 0..a.rows {
        out.push(np_dot(a.row(i), b.row(i)));
    }
    out
}

/// `np.einsum("nmj,mj->nm", rel, ab)` where `rel` has shape `(n, m, j)` stored row-major
/// and `ab` has shape `(m, j)`.
pub fn np_einsum_nmj_mj_nm(rel: &[f64], n: usize, m: usize, j: usize, ab: &Array2) -> Array2 {
    assert_eq!(rel.len(), n * m * j);
    assert_eq!(ab.shape(), (m, j));
    let mut out = Array2::zeros(n, m);
    for ni in 0..n {
        for mi in 0..m {
            let base = (ni * m + mi) * j;
            let acc = np_dot(&rel[base..base + j], ab.row(mi));
            out.set(ni, mi, acc);
        }
    }
    out
}

/// `np.polyval(p, x)` using Horner's method (matching NumPy: `p[0]` is highest degree).
pub fn np_polyval_scalar(p: &[f64], x: f64) -> f64 {
    let mut acc = 0.0;
    for &coeff in p {
        acc = acc * x + coeff;
    }
    acc
}

pub fn np_polyval(p: &[f64], xs: &[f64]) -> Vec<f64> {
    xs.iter().map(|&x| np_polyval_scalar(p, x)).collect()
}
