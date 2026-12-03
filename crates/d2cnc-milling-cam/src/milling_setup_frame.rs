//! 1:1 Rust port of `backend/app/services/milling_setup_frame.py` (24 lines, 3 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! `setup_plane` gives the cadquery `Plane` as its frame (origin, xDir, yDir, zDir): the six planes are on the
//! axes, so the frame is exact numbers (cadquery normalizes xDir and the normal, and yDir = zDir x xDir).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;

/// `FACE_AXES`.
pub const FACE_AXES: [(&str, (&str, &str, &str, i64)); 6] = [
    (">Z", ("x", "y", "z", 1)),
    ("<Z", ("x", "y", "z", -1)),
    (">X", ("y", "z", "x", 1)),
    ("<X", ("y", "z", "x", -1)),
    (">Y", ("x", "z", "y", 1)),
    ("<Y", ("x", "z", "y", -1)),
];

/// A cadquery `Plane` as (origin, xDir, yDir, zDir).
pub type PlaneFrame = ([f64; 3], [f64; 3], [f64; 3], [f64; 3]);

/// Tolerance (~1°) for a non-cardinal vector to lie in a principal plane (XY, XZ, or YZ).
pub const INDEXED_PLANE_DOT_TOL: f64 = 0.0175;
/// Dot threshold (~1°) below which a direction is genuinely off-cardinal.
const CARDINAL_DOT_TOL: f64 = 0.99985;

fn fmt_angle_deg(deg: f64) -> String {
    let rounded = (deg * 2.0).round() / 2.0;
    let normalized = if rounded <= -180.0 {
        180.0
    } else if rounded > 180.0 {
        rounded - 360.0
    } else if rounded.abs() < 1e-6 {
        0.0
    } else {
        rounded
    };
    let sign = if normalized >= 0.0 { "+" } else { "-" };
    let mag = normalized.abs();
    if (mag - mag.round()).abs() < 1e-6 {
        format!("{sign}{}", mag.round() as i64)
    } else {
        format!("{sign}{mag:.1}")
    }
}

/// Canonical indexed setup selector for a single-axis rotated approach vector (e.g. `@Z+120`, `@Z-120`, `@Y+45`).
/// Returns `None` for cardinal axes (handled by `>X/<X/>Y/<Y/>Z/<Z`) or compound 3D angles.
pub fn indexed_face_selector(approach_dir: [f64; 3]) -> Option<String> {
    let len = (approach_dir[0] * approach_dir[0]
        + approach_dir[1] * approach_dir[1]
        + approach_dir[2] * approach_dir[2])
        .sqrt();
    if !len.is_finite() || len <= 1e-6 {
        return None;
    }
    let d = [approach_dir[0] / len, approach_dir[1] / len, approach_dir[2] / len];
    if d[0].abs() >= CARDINAL_DOT_TOL || d[1].abs() >= CARDINAL_DOT_TOL || d[2].abs() >= CARDINAL_DOT_TOL {
        return None;
    }
    if d[2].abs() <= INDEXED_PLANE_DOT_TOL {
        // In XY plane (rotation around Z), measured clockwise/CCW from +Y
        let deg = d[0].atan2(d[1]).to_degrees();
        Some(format!("@Z{}", fmt_angle_deg(deg)))
    } else if d[1].abs() <= INDEXED_PLANE_DOT_TOL {
        // In XZ plane (rotation around Y), measured from +Z
        let deg = d[0].atan2(d[2]).to_degrees();
        Some(format!("@Y{}", fmt_angle_deg(deg)))
    } else if d[0].abs() <= INDEXED_PLANE_DOT_TOL {
        // In YZ plane (rotation around X), measured from +Z
        let deg = d[1].atan2(d[2]).to_degrees();
        Some(format!("@X{}", fmt_angle_deg(deg)))
    } else {
        None
    }
}

/// Parse an indexed face selector (`@Z+120`, `@Z-120`, `@Y+45`, `@X-30`) into `(rot_axis, angle_deg, approach_dir)`.
pub fn parse_indexed_face(selector: &str) -> Option<(char, f64, [f64; 3])> {
    let rest = selector.strip_prefix('@')?;
    let mut chars = rest.chars();
    let rot_axis = chars.next()?.to_ascii_uppercase();
    if !matches!(rot_axis, 'X' | 'Y' | 'Z') {
        return None;
    }
    let deg_str = chars.as_str();
    let deg: f64 = deg_str.parse().ok()?;
    if !deg.is_finite() {
        return None;
    }
    let rad = deg.to_radians();
    let (s, c) = (rad.sin(), rad.cos());
    let dir = match rot_axis {
        'Z' => [s, c, 0.0],
        'Y' => [s, 0.0, c],
        'X' => [0.0, s, c],
        _ => return None,
    };
    Some((rot_axis, deg, dir))
}

pub fn is_indexed_face(selector: &str) -> bool {
    parse_indexed_face(selector).is_some()
}

pub fn opposite_indexed_face(selector: &str) -> Option<String> {
    let (_, _, dir) = parse_indexed_face(selector)?;
    indexed_face_selector([-dir[0], -dir[1], -dir[2]])
}

/// Right-handed orthonormal basis `(u_dir, v_dir, w_dir)` for an indexed setup selector,
/// where `w_dir` is the outward tool approach direction (`u_dir × v_dir == w_dir`).
pub fn indexed_basis(selector: &str) -> Option<([f64; 3], [f64; 3], [f64; 3])> {
    let (rot_axis, deg, w) = parse_indexed_face(selector)?;
    let rad = deg.to_radians();
    let (s, c) = (rad.sin(), rad.cos());
    let (u, v) = match rot_axis {
        // u = [-cos, sin, 0], v = [0, 0, 1] => u x v = [sin, cos, 0] = w
        'Z' => ([-c, s, 0.0], [0.0, 0.0, 1.0]),
        // u = [cos, 0, -sin], v = [0, 1, 0] => u x v = [sin, 0, cos] = w
        'Y' => ([c, 0.0, -s], [0.0, 1.0, 0.0]),
        // u = [1, 0, 0], v = [0, cos, -sin] => u x v = [0, sin, cos] = w
        'X' => ([1.0, 0.0, 0.0], [0.0, c, -s]),
        _ => return None,
    };
    Some((u, v, w))
}

/// Projected bounding dimensions `(size_u, size_v, size_w)` of a `(length, width, height)` workpiece
/// in an indexed setup frame.
pub fn indexed_projected_dims(selector: &str, length: f64, width: f64, height: f64) -> Option<(f64, f64, f64)> {
    let (u, v, w) = indexed_basis(selector)?;
    let proj = |a: [f64; 3]| a[0].abs() * length + a[1].abs() * width + a[2].abs() * height;
    Some((proj(u), proj(v), proj(w)))
}

/// Human-readable label for an indexed setup selector (e.g. `@Z+120` -> `"Indexed +120°"`).
pub fn indexed_face_label(selector: &str) -> Option<String> {
    let (_axis, deg, _) = parse_indexed_face(selector)?;
    Some(format!("Indexed {}°", fmt_angle_deg(deg)))
}

// py: backend/app/services/milling_setup_frame.py::face_axes @ 5a2434e64e20
pub fn face_axes(selector: &str) -> ScResult<(String, String, String, i64)> {
    match FACE_AXES.iter().find(|(key, _)| *key == selector) {
        Some((_, (u, v, normal, sign))) => Ok((u.to_string(), v.to_string(), normal.to_string(), *sign)),
        None => Err(ScError::value_error("The Milling setup requires one of the six cardinal faces.")),
    }
}

// py: backend/app/services/milling_setup_frame.py::profile_coordinates @ c444c659f8f7
pub fn profile_coordinates(point: &IndexMap<String, f64>, selector: &str) -> ScResult<(f64, f64, f64)> {
    let (u, v, normal, sign) = face_axes(selector)?;
    let read = |key: &str| point.get(key).copied().ok_or_else(|| ScError::key_error(format!("'{key}'")));
    Ok((read(&u)?, read(&v)?, sign as f64 * read(&normal)?))
}

// py: backend/app/services/milling_setup_frame.py::setup_plane @ 6cc23fb177c7
pub fn setup_plane(selector: &str) -> ScResult<PlaneFrame> {
    let (u, _, normal, sign) = face_axes(selector)?;
    let vector = |axis: &str, value: f64| -> [f64; 3] {
        let mut out = [0.0; 3];
        for (index, key) in ["x", "y", "z"].iter().enumerate() {
            if *key == axis {
                out[index] = value;
            }
        }
        out
    };
    let x_dir = vector(&u, 1.0);
    let z_dir = vector(&normal, sign as f64);
    // cadquery Plane: yDir = zDir.cross(xDir).normalized()
    let y_dir = [
        z_dir[1] * x_dir[2] - z_dir[2] * x_dir[1],
        z_dir[2] * x_dir[0] - z_dir[0] * x_dir[2],
        z_dir[0] * x_dir[1] - z_dir[1] * x_dir[0],
    ];
    Ok(([0.0, 0.0, 0.0], x_dir, y_dir, z_dir))
}
