//! Pure-Rust linear algebra and polynomial fitting matching NumPy (`np.linalg.*`, `np.polyfit`)
//! with zero BLAS/LAPACK dependencies (see rust/PLAN.md D6 & section 8).

use crate::array2d::Array2;

/// `np.linalg.norm(v)` (Euclidean 2-norm).
pub fn norm(v: &[f64]) -> f64 {
    let mut sum_sq = 0.0;
    for &x in v {
        sum_sq += x * x;
    }
    sum_sq.sqrt()
}

/// `np.linalg.norm(a, axis=1)` for a 2-D array.
pub fn norm_axis1(a: &Array2) -> Vec<f64> {
    (0..a.rows).map(|r| norm(a.row(r))).collect()
}

/// `np.linalg.det(a)` via Gaussian elimination with partial pivoting.
pub fn det(a: &Array2) -> f64 {
    assert_eq!(a.rows, a.cols, "det requires a square matrix");
    let n = a.rows;
    if n == 0 {
        return 1.0;
    }
    let mut m = a.clone();
    let mut sign = 1.0;
    for col in 0..n {
        let mut pivot_row = col;
        let mut max_val = m.get(col, col).abs();
        for r in (col + 1)..n {
            let v = m.get(r, col).abs();
            if v > max_val {
                max_val = v;
                pivot_row = r;
            }
        }
        if max_val == 0.0 {
            return 0.0;
        }
        if pivot_row != col {
            for c in 0..n {
                let tmp = m.get(col, c);
                m.set(col, c, m.get(pivot_row, c));
                m.set(pivot_row, c, tmp);
            }
            sign = -sign;
        }
        let piv = m.get(col, col);
        for r in (col + 1)..n {
            let factor = m.get(r, col) / piv;
            for c in (col + 1)..n {
                let v = m.get(r, c) - factor * m.get(col, c);
                m.set(r, c, v);
            }
        }
    }
    let mut prod = sign;
    for i in 0..n {
        prod *= m.get(i, i);
    }
    prod
}

/// `np.linalg.solve(a, b)` via Gaussian elimination with partial pivoting.
pub fn solve(a: &Array2, b: &[f64]) -> Result<Vec<f64>, String> {
    if a.rows != a.cols || a.rows != b.len() {
        return Err("linalg.solve dimension mismatch".into());
    }
    let n = a.rows;
    let mut m = a.clone();
    let mut rhs = b.to_vec();

    for col in 0..n {
        let mut pivot_row = col;
        let mut max_val = m.get(col, col).abs();
        for r in (col + 1)..n {
            let v = m.get(r, col).abs();
            if v > max_val {
                max_val = v;
                pivot_row = r;
            }
        }
        if max_val == 0.0 {
            return Err("Singular matrix".into());
        }
        if pivot_row != col {
            for c in col..n {
                let tmp = m.get(col, c);
                m.set(col, c, m.get(pivot_row, c));
                m.set(pivot_row, c, tmp);
            }
            rhs.swap(col, pivot_row);
        }
        let piv = m.get(col, col);
        for r in (col + 1)..n {
            let factor = m.get(r, col) / piv;
            for c in (col + 1)..n {
                let v = m.get(r, c) - factor * m.get(col, c);
                m.set(r, c, v);
            }
            rhs[r] -= factor * rhs[col];
        }
    }

    let mut x = vec![0.0; n];
    for i in (0..n).rev() {
        let mut acc = rhs[i];
        for c in (i + 1)..n {
            acc -= m.get(i, c) * x[c];
        }
        x[i] = acc / m.get(i, i);
    }
    Ok(x)
}

/// `np.linalg.inv(a)`: LAPACK `dgesv(A, I)` in the operation order of OpenBLAS (numpy's LAPACK).
///
/// LU with partial pivoting in the left-looking order of OpenBLAS `getf2` (each column: earlier row
/// swaps, unit-lower forward solve, update by dot products, pivot = first largest |value|, scale by the
/// reciprocal of the pivot), then `getrs`: row swaps of the identity, unit-lower solve, upper solve that
/// multiplies by the reciprocal of each diagonal value. For axis-permutation frames this gives the numpy
/// result bit for bit, the signs of zeros included (the old Gauss-Jordan order gave +0.0 where numpy gives
/// -0.0, which changed DIRECTION('',(0.,1.,0.)) to (0.,1.,-0.) in as_made_part.step). General matrices can
/// still differ in the last bits (OpenBLAS kernels).
pub fn inv(a: &Array2) -> Result<Array2, String> {
    if a.rows != a.cols {
        return Err("linalg.inv requires a square matrix".into());
    }
    let n = a.rows;
    let dot = |x: &[f64], y: &[f64]| -> f64 {
        let mut s = 0.0;
        for (u, v) in x.iter().zip(y) {
            s += u * v;
        }
        s
    };
    // lu[i][j] holds L (below the diagonal, unit diagonal implied) and U.
    let mut lu: Vec<Vec<f64>> = (0..n)
        .map(|i| (0..n).map(|j| a.get(i, j)).collect())
        .collect();
    let mut ipiv = vec![0usize; n];
    for j in 0..n {
        let mut b: Vec<f64> = (0..n).map(|i| lu[i][j]).collect();
        for i in 0..j {
            let p = ipiv[i];
            if p != i {
                b.swap(i, p);
            }
        }
        for i in 1..j {
            let row: Vec<f64> = lu[i][..i].to_vec();
            b[i] -= dot(&row, &b[..i]);
        }
        for i in j..n {
            let row: Vec<f64> = lu[i][..j].to_vec();
            b[i] -= dot(&row, &b[..j]);
        }
        let mut p = j;
        let mut max_val = b[j].abs();
        for (i, v) in b.iter().enumerate().skip(j + 1) {
            if v.abs() > max_val {
                max_val = v.abs();
                p = i;
            }
        }
        ipiv[j] = p;
        if p != j {
            b.swap(j, p);
            for k in 0..j {
                let t = lu[j][k];
                lu[j][k] = lu[p][k];
                lu[p][k] = t;
            }
        }
        if b[j] == 0.0 {
            return Err("Singular matrix".into());
        }
        let r = 1.0 / b[j];
        for v in b.iter_mut().skip(j + 1) {
            *v *= r;
        }
        for (i, v) in b.into_iter().enumerate() {
            lu[i][j] = v;
        }
    }
    let mut x: Vec<Vec<f64>> = (0..n)
        .map(|i| (0..n).map(|k| if i == k { 1.0 } else { 0.0 }).collect())
        .collect();
    for (j, &p) in ipiv.iter().enumerate() {
        if p != j {
            x.swap(j, p);
        }
    }
    for c in 0..n {
        for i in 0..n {
            let row: Vec<f64> = lu[i][..i].to_vec();
            let col: Vec<f64> = (0..i).map(|k| x[k][c]).collect();
            x[i][c] -= dot(&row, &col);
        }
        for k in (0..n).rev() {
            x[k][c] *= 1.0 / lu[k][k];
            let xk = x[k][c];
            for i in 0..k {
                x[i][c] -= xk * lu[i][k];
            }
        }
    }
    let mut out = Array2::eye(n);
    for (i, row) in x.iter().enumerate() {
        for (j, &v) in row.iter().enumerate() {
            out.set(i, j, v);
        }
    }
    Ok(out)
}

/// `np.linalg.svd(a, full_matrices=False)` using one-sided Jacobi SVD.
///
/// Returns `(U, S, Vt)` where `U` is `m x k`, `S` has length `k = min(m, n)` sorted descending,
/// and `Vt` is `k x n`, satisfying `A ≈ U * diag(S) * Vt`.
pub fn svd(a: &Array2) -> (Array2, Vec<f64>, Array2) {
    let m = a.rows;
    let n = a.cols;
    if m < n {
        // Compute SVD of A^T and transpose back so m >= n for one-sided Jacobi.
        let (ut, s, vt) = svd(&a.transpose());
        return (vt.transpose(), s, ut.transpose());
    }
    let k = n;
    let mut b = a.clone(); // m x n, columns will converge to U * S
    let mut v = Array2::eye(n); // n x n right singular vectors

    let max_sweeps = 64;
    let eps = 1e-15;
    for _sweep in 0..max_sweeps {
        let mut converged = true;
        for p in 0..n {
            for q in (p + 1)..n {
                let mut app = 0.0;
                let mut aqq = 0.0;
                let mut apq = 0.0;
                for i in 0..m {
                    let bp = b.get(i, p);
                    let bq = b.get(i, q);
                    app += bp * bp;
                    aqq += bq * bq;
                    apq += bp * bq;
                }
                if apq.abs() <= eps * (app * aqq).sqrt() {
                    continue;
                }
                converged = false;
                let tau = (aqq - app) / (2.0 * apq);
                let t = if tau >= 0.0 {
                    1.0 / (tau + (1.0 + tau * tau).sqrt())
                } else {
                    -1.0 / (-tau + (1.0 + tau * tau).sqrt())
                };
                let c = 1.0 / (1.0 + t * t).sqrt();
                let s = t * c;

                for i in 0..m {
                    let bp = b.get(i, p);
                    let bq = b.get(i, q);
                    b.set(i, p, c * bp - s * bq);
                    b.set(i, q, s * bp + c * bq);
                }
                for i in 0..n {
                    let vp = v.get(i, p);
                    let vq = v.get(i, q);
                    v.set(i, p, c * vp - s * vq);
                    v.set(i, q, s * vp + c * vq);
                }
            }
        }
        if converged {
            break;
        }
    }

    let mut singular: Vec<(f64, usize)> = (0..k)
        .map(|j| {
            let mut s2 = 0.0;
            for i in 0..m {
                let val = b.get(i, j);
                s2 += val * val;
            }
            (s2.sqrt(), j)
        })
        .collect();
    singular.sort_by(|a, b| b.0.total_cmp(&a.0));

    let mut u_out = Array2::zeros(m, k);
    let mut s_out = Vec::with_capacity(k);
    let mut vt_out = Array2::zeros(k, n);

    for (new_idx, &(sigma, old_idx)) in singular.iter().enumerate() {
        s_out.push(sigma);
        if sigma > 0.0 {
            for i in 0..m {
                u_out.set(i, new_idx, b.get(i, old_idx) / sigma);
            }
        }
        for i in 0..n {
            vt_out.set(new_idx, i, v.get(i, old_idx));
        }
    }

    (u_out, s_out, vt_out)
}

/// `np.polyfit(x, y, deg)` via Householder QR least squares on the Vandermonde matrix.
///
/// Returns polynomial coefficients highest power first (`[c_deg, ..., c_1, c_0]`),
/// matching `numpy.polyfit`.
pub fn polyfit(x: &[f64], y: &[f64], deg: usize) -> Result<Vec<f64>, String> {
    let m = x.len();
    let n = deg + 1;
    if m != y.len() || m == 0 {
        return Err("polyfit requires non-empty x and y of equal length".into());
    }
    // Build Vandermonde matrix A (m x n) with column j = x^(deg - j)
    let mut a = Array2::zeros(m, n);
    let mut rhs = y.to_vec();
    for i in 0..m {
        let mut p = 1.0;
        for col in (0..n).rev() {
            a.set(i, col, p);
            p *= x[i];
        }
    }

    // Column scaling (matches NumPy's `polyfit` column norm scaling for conditioning)
    let mut col_scales = vec![1.0; n];
    for c in 0..n {
        let mut s2 = 0.0;
        for r in 0..m {
            let v = a.get(r, c);
            s2 += v * v;
        }
        let scale = s2.sqrt();
        if scale > 0.0 {
            col_scales[c] = scale;
            for r in 0..m {
                a.set(r, c, a.get(r, c) / scale);
            }
        }
    }

    // Householder QR reduction
    let k_max = m.min(n);
    for k in 0..k_max {
        let mut norm_sq = 0.0;
        for r in k..m {
            let v = a.get(r, k);
            norm_sq += v * v;
        }
        let norm_x = norm_sq.sqrt();
        if norm_x == 0.0 {
            continue;
        }
        let x0 = a.get(k, k);
        let alpha = if x0 >= 0.0 { -norm_x } else { norm_x };
        let mut v = vec![0.0; m - k];
        v[0] = x0 - alpha;
        for r in (k + 1)..m {
            v[r - k] = a.get(r, k);
        }
        let v_norm_sq: f64 = v.iter().map(|&z| z * z).sum();
        if v_norm_sq == 0.0 {
            continue;
        }
        let beta = 2.0 / v_norm_sq;

        // Apply reflector to A[k..m, k..n]
        for c in k..n {
            let mut dot = 0.0;
            for r in k..m {
                dot += v[r - k] * a.get(r, c);
            }
            for r in k..m {
                a.set(r, c, a.get(r, c) - beta * dot * v[r - k]);
            }
        }
        // Apply reflector to rhs[k..m]
        let mut dot_b = 0.0;
        for r in k..m {
            dot_b += v[r - k] * rhs[r];
        }
        for r in k..m {
            rhs[r] -= beta * dot_b * v[r - k];
        }
    }

    // Back-substitution on upper triangular R
    let mut coeffs = vec![0.0; n];
    for i in (0..k_max).rev() {
        let mut acc = rhs[i];
        for c in (i + 1)..n {
            acc -= a.get(i, c) * coeffs[c];
        }
        let diag = a.get(i, i);
        coeffs[i] = if diag.abs() > 1e-15 { acc / diag } else { 0.0 };
    }
    for c in 0..n {
        coeffs[c] /= col_scales[c];
    }
    Ok(coeffs)
}

#[cfg(test)]
mod inv_numpy_order_tests {
    use super::*;

    #[test]
    fn axis_frame_matches_numpy_signed_zeros() {
        // work-lathe #801 part_frame.source_to_canonical; numpy 1.x (OpenBLAS) inv gives these signs.
        let m = [
            [0.0, 0.0, -1.0, 867.5],
            [1.0, -0.0, 0.0, -2208.253175473],
            [-0.0, -1.0, -0.0, 10.0],
            [0.0, 0.0, 0.0, 1.0],
        ];
        let mut a = Array2::eye(4);
        for (i, row) in m.iter().enumerate() {
            for (j, &v) in row.iter().enumerate() {
                a.set(i, j, v);
            }
        }
        let r = inv(&a).unwrap();
        let want: [[f64; 4]; 4] = [
            [0.0, 1.0, 0.0, 2208.253175473],
            [-0.0, -0.0, -1.0, 10.0],
            [-1.0, -0.0, -0.0, 867.5],
            [0.0, 0.0, 0.0, 1.0],
        ];
        for i in 0..4 {
            for j in 0..4 {
                assert_eq!(r.get(i, j).to_bits(), want[i][j].to_bits(), "({i},{j})");
            }
        }
    }
}
