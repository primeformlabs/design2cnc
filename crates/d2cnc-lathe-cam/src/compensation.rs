use std::f64::consts::PI;
use std::sync::LazyLock;

use regex::Regex;

use sc_py::{py_min_by_key, py_round, py_sum_f64, JsonMap, PyFloat, Value};

static ISO_NOSE_RE: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"^[CDRSTVW][A-Z]{3}\d{4}(\d{2})(?:-[A-Z0-9]+)?$").unwrap());

// py: lathe_cam/compensation.py::parse_iso_nose_radius_mm @ bb707cef012e
pub fn parse_iso_nose_radius_mm(insert_code: Option<&str>) -> Option<f64> {
    let code = insert_code?;
    if code.is_empty() {
        return None;
    }
    let upper = code.to_uppercase();
    let caps = ISO_NOSE_RE.captures(&upper)?;
    let code_num: i64 = caps.get(1)?.as_str().parse().ok()?;
    if matches!(code_num, 2 | 4 | 8 | 12 | 16) {
        Some(code_num as f64 / 10.0)
    } else {
        None
    }
}

// py: lathe_cam/compensation.py::compensate_profile_points @ 927e5567b1db
pub fn compensate_profile_points(
    profile_points: &[JsonMap<String, Value>],
    nose_radius_mm: f64,
    side: &str,
    tool_reference: &str,
) -> Vec<JsonMap<String, Value>> {
    if nose_radius_mm <= 1e-9 || profile_points.len() < 2 {
        return profile_points.to_vec();
    }
    let _ = tool_reference;

    let pts: Vec<(f64, f64)> = profile_points
        .iter()
        .map(|p| {
            let x = p.get("x_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
            let z = p.get("z_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
            (x / 2.0, z)
        })
        .collect();
    let sign = if side == "od" { 1.0 } else { -1.0 };
    let r = nose_radius_mm;

    let mut seg_dirs: Vec<(f64, f64)> = Vec::with_capacity(pts.len() - 1);
    let mut seg_normals: Vec<(f64, f64)> = Vec::with_capacity(pts.len() - 1);
    for i in 0..pts.len() - 1 {
        let (r0, z0) = pts[i];
        let (r1, z1) = pts[i + 1];
        let dr = r1 - r0;
        let dz = z1 - z0;
        let length = sc_py::py_hypot(dr, dz);
        if length < 1e-12 {
            seg_dirs.push((0.0, 0.0));
            seg_normals.push((sign, 0.0));
            continue;
        }
        let ux = dr / length;
        let uz = dz / length;
        let mut nx = -uz * sign;
        let mut nz = ux * sign;
        if side == "od" && nx < 0.0 {
            nx = -nx;
            nz = -nz;
        }
        if side == "id" && nx > 0.0 {
            nx = -nx;
            nz = -nz;
        }
        seg_dirs.push((ux, uz));
        seg_normals.push((nx, nz));
    }

    let mut offset_pts: Vec<(f64, f64)> = Vec::new();
    let (r0, z0) = pts[0];
    let (n0x, n0z) = seg_normals[0];
    offset_pts.push((r0 + n0x * r, z0 + n0z * r));

    for i in 1..pts.len() - 1 {
        let n_a = seg_normals[i - 1];
        let n_b = seg_normals[i];
        let d_a = seg_dirs[i - 1];
        let d_b = seg_dirs[i];
        let (pr, pz) = pts[i];

        let cross = d_a.0 * d_b.1 - d_a.1 * d_b.0;
        let dot = (n_a.0 * n_b.0 + n_a.1 * n_b.1).clamp(-1.0, 1.0);
        let ang = dot.acos();

        let p_a = (pr + n_a.0 * r, pz + n_a.1 * r);
        let p_b = (pr + n_b.0 * r, pz + n_b.1 * r);
        let hit = _line_intersect(p_a, d_a, p_b, d_b);
        let convex = cross * sign <= 1e-9;

        if convex && ang > 1e-3 {
            let start_ang = n_a.1.atan2(n_a.0);
            let end_ang = n_b.1.atan2(n_b.0);
            let mut delta = end_ang - start_ang;
            while delta > PI {
                delta -= 2.0 * PI;
            }
            while delta < -PI {
                delta += 2.0 * PI;
            }
            let steps = ((delta.abs() / (PI / 8.0)).ceil() as usize).max(2);
            for s in 0..=steps {
                let t = (s as f64) / (steps as f64);
                let a = start_ang + delta * t;
                offset_pts.push((pr + a.cos() * r, pz + a.sin() * r));
            }
        } else if let Some(h) = hit {
            offset_pts.push(h);
        } else {
            let nx = n_a.0 + n_b.0;
            let nz = n_a.1 + n_b.1;
            let nl_raw = sc_py::py_hypot(nx, nz);
            let nl = if nl_raw == 0.0 { 1.0 } else { nl_raw };
            offset_pts.push((pr + nx / nl * r, pz + nz / nl * r));
        }
    }

    let (rn, zn) = pts[pts.len() - 1];
    let (nnx, nnz) = seg_normals[seg_normals.len() - 1];
    offset_pts.push((rn + nnx * r, zn + nnz * r));

    let mut cleaned: Vec<JsonMap<String, Value>> = Vec::new();
    for (rr, zz) in offset_pts {
        let clamped_r = if rr > 0.0 { rr } else { 0.0 };
        let x_val = py_round(clamped_r * 2.0, 4);
        let z_val = py_round(zz, 4);
        if let Some(last) = cleaned.last() {
            let lx = last.get("x_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
            let lz = last.get("z_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
            if (lx - x_val).abs() < 1e-4 && (lz - z_val).abs() < 1e-4 {
                continue;
            }
        }
        let mut pt = JsonMap::new();
        pt.insert("x_mm".to_string(), Value::from(x_val));
        pt.insert("z_mm".to_string(), Value::from(z_val));
        cleaned.push(pt);
    }

    if cleaned.len() >= 2 {
        cleaned
    } else {
        profile_points.to_vec()
    }
}

// py: lathe_cam/compensation.py::_line_intersect @ b7631f7fe6d8
pub fn _line_intersect(
    p: (f64, f64),
    d: (f64, f64),
    q: (f64, f64),
    e: (f64, f64),
) -> Option<(f64, f64)> {
    let (dx, dz) = d;
    let (ex, ez) = e;
    let den = dx * ez - dz * ex;
    if den.abs() < 1e-12 {
        return None;
    }
    let qx = q.0 - p.0;
    let qz = q.1 - p.1;
    let t = (qx * ez - qz * ex) / den;
    Some((p.0 + t * dx, p.1 + t * dz))
}

// py: lathe_cam/compensation.py::compensation_is_uniform_x_shift @ e59a72d0ebfa
pub fn compensation_is_uniform_x_shift(
    contour: &[JsonMap<String, Value>],
    compensated: &[JsonMap<String, Value>],
    z_tol_mm: f64,
    x_spread_tol_mm: f64,
) -> bool {
    if contour.len() < 2 || compensated.len() < 2 {
        return false;
    }
    let mut dx_vals: Vec<f64> = Vec::with_capacity(contour.len());
    for c in contour {
        let cx = c.get("x_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let cz = c.get("z_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let Some(nearest) = py_min_by_key(compensated.iter(), |p| {
            let px = p.get("x_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
            let pz = p.get("z_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
            PyFloat((pz - cz).abs() + 0.01 * (px - cx).abs())
        }) else {
            return false;
        };
        let nx = nearest.get("x_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let nz = nearest.get("z_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        if (nz - cz).abs() > z_tol_mm {
            return false;
        }
        dx_vals.push(nx - cx);
    }
    if dx_vals.is_empty() {
        return false;
    }
    let max_dx = dx_vals.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let min_dx = dx_vals.iter().copied().fold(f64::INFINITY, f64::min);
    let mean_dx = py_sum_f64(dx_vals.iter().copied(), 0.0) / (dx_vals.len() as f64);
    max_dx - min_dx <= x_spread_tol_mm && mean_dx.abs() > 0.05
}

// py: lathe_cam/compensation.py::compensation_metadata @ 8bbbf471d03d
pub fn compensation_metadata(
    nose_radius_mm: f64,
    coordinate_frame: &str,
    orientation: &str,
    tool_reference: &str,
) -> JsonMap<String, Value> {
    let notes = if coordinate_frame == "compensated_tool_reference" {
        "Engine generates nose-centre path (circle tangent to finished contour) under G40; not a uniform diameter shift."
    } else {
        "Programmed contour coordinates (no nose offset applied)."
    };
    let mut out = JsonMap::new();
    out.insert("owner".to_string(), Value::String("engine".to_string()));
    out.insert("posted_comp".to_string(), Value::String("G40".to_string()));
    out.insert(
        "coordinate_frame".to_string(),
        Value::String(coordinate_frame.to_string()),
    );
    out.insert(
        "tool_reference".to_string(),
        Value::String(tool_reference.to_string()),
    );
    out.insert("nose_radius_mm".to_string(), Value::from(nose_radius_mm));
    out.insert(
        "orientation".to_string(),
        Value::String(orientation.to_string()),
    );
    out.insert("notes".to_string(), Value::String(notes.to_string()));
    out
}
