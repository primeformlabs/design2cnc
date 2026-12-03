//! Pure-Rust 3D linear algebra and geometric utility functions.

use d2cnc_cad::types::{BoundingBox, Vec3};

pub const IDENTITY_MAT4: [[f64; 4]; 4] = [
    [1.0, 0.0, 0.0, 0.0],
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
];

#[inline]
pub fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
pub fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
pub fn scale(a: Vec3, s: f64) -> Vec3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

#[inline]
pub fn neg(a: Vec3) -> Vec3 {
    [-a[0], -a[1], -a[2]]
}

#[inline]
pub fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
pub fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
pub fn norm_sq(a: Vec3) -> f64 {
    dot(a, a)
}

#[inline]
pub fn norm(a: Vec3) -> f64 {
    norm_sq(a).sqrt()
}

#[inline]
pub fn dist_sq(a: Vec3, b: Vec3) -> f64 {
    norm_sq(sub(a, b))
}

#[inline]
pub fn dist(a: Vec3, b: Vec3) -> f64 {
    dist_sq(a, b).sqrt()
}

#[inline]
pub fn unit(a: Vec3) -> Option<Vec3> {
    let l = norm(a);
    (l.is_finite() && l > 1e-15).then(|| [a[0] / l, a[1] / l, a[2] / l])
}

/// Canonicalize a unit axis direction so `v` and `-v` map to a deterministic representative.
#[inline]
pub fn canonical_axis(v: Vec3) -> Option<Vec3> {
    let u = unit(v)?;
    for c in u {
        if c.abs() > 1e-6 {
            return Some(if c < 0.0 { neg(u) } else { u });
        }
    }
    Some(u)
}

/// Canonical point on an infinite line `(origin, unit_dir)` closest to the world origin.
#[inline]
pub fn canonical_line_origin(origin: Vec3, unit_dir: Vec3) -> Vec3 {
    sub(origin, scale(unit_dir, dot(origin, unit_dir)))
}

/// Perpendicular distance from `point` to the infinite line `(line_origin, unit_dir)`.
#[inline]
pub fn point_to_line_distance(point: Vec3, line_origin: Vec3, unit_dir: Vec3) -> f64 {
    let d = sub(point, line_origin);
    let along = dot(d, unit_dir);
    norm(sub(d, scale(unit_dir, along)))
}

/// Reflect a 3D point across the plane passing through `plane_origin` with unit normal `plane_normal`.
#[inline]
pub fn reflect_point(point: Vec3, plane_origin: Vec3, plane_normal: Vec3) -> Vec3 {
    let signed = dot(sub(point, plane_origin), plane_normal);
    sub(point, scale(plane_normal, 2.0 * signed))
}

/// Reflect a 3D direction vector across the plane with unit normal `plane_normal`.
#[inline]
pub fn reflect_vector(v: Vec3, plane_normal: Vec3) -> Vec3 {
    sub(v, scale(plane_normal, 2.0 * dot(v, plane_normal)))
}

/// Row-major 4x4 reflection matrix across `(plane_origin, plane_normal)`.
pub fn reflection_matrix(plane_origin: Vec3, plane_normal: Vec3) -> [[f64; 4]; 4] {
    let n = unit(plane_normal).unwrap_or([1.0, 0.0, 0.0]);
    let d = dot(plane_origin, n);
    [
        [
            1.0 - 2.0 * n[0] * n[0],
            -2.0 * n[0] * n[1],
            -2.0 * n[0] * n[2],
            2.0 * d * n[0],
        ],
        [
            -2.0 * n[1] * n[0],
            1.0 - 2.0 * n[1] * n[1],
            -2.0 * n[1] * n[2],
            2.0 * d * n[1],
        ],
        [
            -2.0 * n[2] * n[0],
            -2.0 * n[2] * n[1],
            1.0 - 2.0 * n[2] * n[2],
            2.0 * d * n[2],
        ],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

/// Build a row-major 4x4 homogeneous transform from orthonormal basis columns `[x, y, z]` and origin.
pub fn frame_matrix(origin: Vec3, x: Vec3, y: Vec3, z: Vec3) -> [[f64; 4]; 4] {
    [
        [x[0], y[0], z[0], origin[0]],
        [x[1], y[1], z[1], origin[1]],
        [x[2], y[2], z[2], origin[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

/// Multiply two row-major 4x4 matrices.
pub fn mul_mat4(a: &[[f64; 4]; 4], b: &[[f64; 4]; 4]) -> [[f64; 4]; 4] {
    let mut out = [[0.0; 4]; 4];
    for i in 0..4 {
        for j in 0..4 {
            out[i][j] = (0..4).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    out
}

/// Inverse of an orthogonal (rigid or reflection) row-major 4x4 matrix.
pub fn invert_orthogonal_mat4(m: &[[f64; 4]; 4]) -> [[f64; 4]; 4] {
    let t = [m[0][3], m[1][3], m[2][3]];
    let mut out = IDENTITY_MAT4;
    for i in 0..3 {
        for j in 0..3 {
            out[i][j] = m[j][i];
        }
        out[i][3] = -(out[i][0] * t[0] + out[i][1] * t[1] + out[i][2] * t[2]);
    }
    out
}

/// Apply row-major 4x4 matrix to a 3D point.
#[inline]
pub fn transform_point(m: &[[f64; 4]; 4], p: Vec3) -> Vec3 {
    [
        m[0][0] * p[0] + m[0][1] * p[1] + m[0][2] * p[2] + m[0][3],
        m[1][0] * p[0] + m[1][1] * p[1] + m[1][2] * p[2] + m[1][3],
        m[2][0] * p[0] + m[2][1] * p[1] + m[2][2] * p[2] + m[2][3],
    ]
}

/// Apply upper 3x3 of row-major 4x4 matrix to a 3D direction.
#[inline]
pub fn transform_dir(m: &[[f64; 4]; 4], v: Vec3) -> Vec3 {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

/// Determinant of upper-left 3x3 block of a row-major 4x4 matrix.
#[inline]
pub fn det_3x3(m: &[[f64; 4]; 4]) -> f64 {
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
}

/// Build an arbitrary deterministic orthonormal basis `(u, v)` perpendicular to unit vector `n`.
pub fn orthonormal_basis(n: Vec3) -> (Vec3, Vec3) {
    let n = unit(n).unwrap_or([0.0, 0.0, 1.0]);
    let reference = if n[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let u = unit(cross(reference, n)).unwrap_or([1.0, 0.0, 0.0]);
    let v = cross(n, u);
    (u, v)
}

/// Project an AABB onto a unit axis, returning `[min, max]`.
#[inline]
pub fn project_bbox(bbox: &BoundingBox, axis: Vec3) -> [f64; 2] {
    let mut lo = 0.0;
    let mut hi = 0.0;
    for i in 0..3 {
        let a = bbox.min[i] * axis[i];
        let b = bbox.max[i] * axis[i];
        lo += a.min(b);
        hi += a.max(b);
    }
    [lo, hi]
}

/// Exact minimum Euclidean distance between two axis-aligned bounding boxes (0 if overlapping).
#[inline]
pub fn aabb_distance(a: &BoundingBox, b: &BoundingBox) -> f64 {
    let mut sum_sq = 0.0;
    for i in 0..3 {
        let d = if a.max[i] < b.min[i] {
            b.min[i] - a.max[i]
        } else if b.max[i] < a.min[i] {
            a.min[i] - b.max[i]
        } else {
            0.0
        };
        sum_sq += d * d;
    }
    sum_sq.sqrt()
}

/// Exact minimum Euclidean distance from a point to an AABB.
#[inline]
pub fn point_to_aabb_dist_sq(p: Vec3, bbox: &BoundingBox) -> f64 {
    let mut sum_sq = 0.0;
    for i in 0..3 {
        let d = if p[i] < bbox.min[i] {
            bbox.min[i] - p[i]
        } else if p[i] > bbox.max[i] {
            p[i] - bbox.max[i]
        } else {
            0.0
        };
        sum_sq += d * d;
    }
    sum_sq
}

/// Compute eigenvalues and right-handed orthonormal eigenvectors of a 3x3 symmetric matrix
/// using deterministic Jacobi rotations (always converges for real symmetric 3x3 tensors).
pub fn symmetric_eigen_3x3(mat: [[f64; 3]; 3]) -> ([f64; 3], [Vec3; 3]) {
    let mut a = mat;
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

    for _ in 0..50 {
        let mut p = 0;
        let mut q = 1;
        let mut max_off = a[0][1].abs();
        if a[0][2].abs() > max_off {
            max_off = a[0][2].abs();
            p = 0;
            q = 2;
        }
        if a[1][2].abs() > max_off {
            max_off = a[1][2].abs();
            p = 1;
            q = 2;
        }
        if max_off < 1e-15 {
            break;
        }
        let app = a[p][p];
        let aqq = a[q][q];
        let apq = a[p][q];
        let tau = (aqq - app) / (2.0 * apq);
        let t = if tau >= 0.0 {
            1.0 / (tau + (1.0 + tau * tau).sqrt())
        } else {
            -1.0 / (-tau + (1.0 + tau * tau).sqrt())
        };
        let c = 1.0 / (1.0 + t * t).sqrt();
        let s = t * c;

        a[p][p] = app - t * apq;
        a[q][q] = aqq + t * apq;
        a[p][q] = 0.0;
        a[q][p] = 0.0;
        let r = 3 - p - q;
        let arp = a[r][p];
        let arq = a[r][q];
        a[r][p] = c * arp - s * arq;
        a[p][r] = a[r][p];
        a[r][q] = s * arp + c * arq;
        a[q][r] = a[r][q];

        for row in &mut v {
            let vip = row[p];
            let viq = row[q];
            row[p] = c * vip - s * viq;
            row[q] = s * vip + c * viq;
        }
    }

    let vals = [a[0][0], a[1][1], a[2][2]];
    let mut order = [0usize, 1, 2];
    order.sort_by(|&i, &j| vals[i].total_cmp(&vals[j]));

    let mut axes = order.map(|col| {
        let vec = [v[0][col], v[1][col], v[2][col]];
        canonical_axis(vec).unwrap_or([1.0, 0.0, 0.0])
    });
    // Guarantee right-handed orthonormal frame.
    let x = unit(axes[0]).unwrap_or([1.0, 0.0, 0.0]);
    let y = unit(sub(axes[1], scale(x, dot(axes[1], x)))).unwrap_or_else(|| orthonormal_basis(x).0);
    let z = cross(x, y);
    axes = [x, y, z];

    ([vals[order[0]], vals[order[1]], vals[order[2]]], axes)
}

/// Closest point on triangle `(a, b, c)` to point `p` (Ericson, Real-Time Collision Detection).
pub fn closest_point_on_triangle(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Vec3 {
    let ab = sub(b, a);
    let ac = sub(c, a);
    let ap = sub(p, a);
    let d1 = dot(ab, ap);
    let d2 = dot(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }

    let bp = sub(p, b);
    let d3 = dot(ab, bp);
    let d4 = dot(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }

    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return add(a, scale(ab, v));
    }

    let cp = sub(p, c);
    let d5 = dot(ab, cp);
    let d6 = dot(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }

    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return add(a, scale(ac, w));
    }

    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return add(b, scale(sub(c, b), w));
    }

    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    add(a, add(scale(ab, v), scale(ac, w)))
}

/// Quantize a floating-point measurement to integer buckets of size `step` for canonical signatures.
#[inline]
pub fn quantize(val: f64, step: f64) -> i64 {
    if !val.is_finite() || step <= 0.0 {
        return 0;
    }
    (val / step).round() as i64
}
