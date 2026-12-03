//! Conservative continuous-cutter contact proof, independent of target surfaces.
//!
//! Each helical cell lies in the endpoint convex hull plus the proven interpolation
//! error cube. Expanded supporting half-spaces enclose that Minkowski sum. Tool-
//! derived radial and angular bounds tighten the enclosure without using the STEP.
//! Disjoint angular cells permit grouped Boolean comparisons. Their summed target
//! intersection bounds possible continuous loss, including intended surface contact.
//! This proof solid is NEVER used as a stock-removal cutter.
//! Ported 1:1 from `lathe_cam/contact_enclosure.py`.

use sc_np::{det, norm, np_cross, np_dot, solve, Array2};
use sc_occ::gp::{gp_Ax2, gp_Dir, gp_Pnt};
use sc_occ::BRep::BRep_Builder;
use sc_occ::BRepBuilderAPI::{
    BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeSolid, BRepBuilderAPI_Sewing,
};
use sc_occ::BRepCheck::BRepCheck_Analyzer;
use sc_occ::BRepLib::breplib;
use sc_occ::BRepPrimAPI::BRepPrimAPI_MakeCylinder;
use sc_occ::TopoDS::{topods, TopoDS_Compound, TopoDS_Shape};
use sc_py::{py_ceil, py_format, JsonMap, PyFormatValue, ScError, ScResult, Value};

use crate::intended_contact::radial_model;
use crate::intermediate::_cylinder;
use crate::thread_sweep::{
    _boolean, _cut, common_volume, sweep_error_bound, wire, ProtectedWindow,
};

fn fmt_9g(val: f64) -> String {
    py_format(".9g", PyFormatValue::Float(val)).unwrap_or_else(|_| format!("{val}"))
}

fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn endpoints_val(a: [f64; 3], b: [f64; 3]) -> Value {
    Value::Array(vec![
        Value::Array(vec![
            Value::from(a[0]),
            Value::from(a[1]),
            Value::from(a[2]),
        ]),
        Value::Array(vec![
            Value::from(b[0]),
            Value::from(b[1]),
            Value::from(b[2]),
        ]),
    ])
}

// py: lathe_cam/contact_enclosure.py::enclosure @ 768ea910aaa5
pub fn enclosure(
    poly: &[(f64, f64)],
    a: [f64; 3],
    b: [f64; 3],
    profile_error: f64,
) -> ScResult<TopoDS_Shape> {
    let angle = (b[2] - a[2]).abs();
    let error = sweep_error_bound(poly, a, b, angle)? + profile_error + 1e-7;
    let mut points: Vec<[f64; 3]> = Vec::with_capacity(2 * poly.len());
    for [z, r, degrees] in [a, b] {
        let theta = degrees.to_radians();
        for &(dz, dr) in poly {
            let xyz = [(r + dr) * theta.cos(), (r + dr) * theta.sin(), z + dz];
            points.push(xyz);
        }
    }
    let mut planes: Vec<([f64; 3], f64)> = Vec::new();
    let n_pts = points.len();
    for i in 0..n_pts {
        for j in (i + 1)..n_pts {
            for k in (j + 1)..n_pts {
                let mut normal = np_cross(sub3(points[j], points[i]), sub3(points[k], points[i]));
                let n_norm = norm(&normal);
                if n_norm < 1e-12 {
                    continue;
                }
                normal = [normal[0] / n_norm, normal[1] / n_norm, normal[2] / n_norm];
                let mut offset = -np_dot(&normal, &points[i]);
                let mut max_v = f64::NEG_INFINITY;
                let mut min_v = f64::INFINITY;
                for p in &points {
                    let v = np_dot(p, &normal) + offset;
                    if v > max_v {
                        max_v = v;
                    }
                    if v < min_v {
                        min_v = v;
                    }
                }
                if max_v <= 1e-10 {
                    // already outward
                } else if min_v >= -1e-10 {
                    normal = [-normal[0], -normal[1], -normal[2]];
                    offset = -offset;
                } else {
                    continue;
                }
                if planes
                    .iter()
                    .any(|&(n, d)| norm(&sub3(normal, n)) < 1e-9 && (offset - d).abs() < 1e-8)
                {
                    continue;
                }
                planes.push((normal, offset));
            }
        }
    }
    // Expanding every supporting half-space contains the endpoint convex hull
    // plus the error cube. Extra space is conservative; no target is involved.
    let expanded: Vec<([f64; 3], f64)> = planes
        .into_iter()
        .map(|(n, d)| (n, d - error * (n[0].abs() + n[1].abs() + n[2].abs())))
        .collect();
    let mut vertices: Vec<[f64; 3]> = Vec::new();
    let n_exp = expanded.len();
    for i in 0..n_exp {
        for j in (i + 1)..n_exp {
            for k in (j + 1)..n_exp {
                let n0 = expanded[i].0;
                let n1 = expanded[j].0;
                let n2 = expanded[k].0;
                let matrix = Array2::from_rows(&[n0.to_vec(), n1.to_vec(), n2.to_vec()]);
                if det(&matrix).abs() < 1e-12 {
                    continue;
                }
                let rhs = [-expanded[i].1, -expanded[j].1, -expanded[k].1];
                let Ok(sol) = solve(&matrix, &rhs) else {
                    continue;
                };
                let point = [sol[0], sol[1], sol[2]];
                if expanded
                    .iter()
                    .all(|&(n, d)| np_dot(&n, &point) + d <= 1e-10)
                    && !vertices.iter().any(|&p| norm(&sub3(point, p)) < 1e-10)
                {
                    vertices.push(point);
                }
            }
        }
    }

    let mut sewing = BRepBuilderAPI_Sewing::new(1e-8);
    for &(normal, offset) in &expanded {
        let mut face_points: Vec<[f64; 3]> = vertices
            .iter()
            .copied()
            .filter(|p| (np_dot(&normal, p) + offset).abs() < 1e-9)
            .collect();
        if face_points.len() < 3 {
            continue;
        }
        let inv_len = 1.0 / (face_points.len() as f64);
        let mut center = [0.0; 3];
        for p in &face_points {
            center[0] += p[0] * inv_len;
            center[1] += p[1] * inv_len;
            center[2] += p[2] * inv_len;
        }
        let mut u = sub3(face_points[0], center);
        let u_norm = norm(&u);
        u = [u[0] / u_norm, u[1] / u_norm, u[2] / u_norm];
        let v = np_cross(normal, u);
        face_points.sort_by(|p, q| {
            let dp = sub3(*p, center);
            let dq = sub3(*q, center);
            let ap = np_dot(&dp, &v).atan2(np_dot(&dp, &u));
            let aq = np_dot(&dq, &v).atan2(np_dot(&dq, &u));
            ap.total_cmp(&aq)
        });
        let w = wire(&face_points)?;
        let mut mk_face = BRepBuilderAPI_MakeFace::from_wire(&w, false)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let f = mk_face
            .Face()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        sewing
            .Add(&f)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    }
    sewing
        .Perform()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let sewed = sewing
        .SewedShape()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let shell = topods::Shell(&sewed).map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let mut mk_solid =
        BRepBuilderAPI_MakeSolid::new(&shell).map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let mut solid = mk_solid
        .Solid()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let oriented =
        breplib::OrientClosedSolid(&mut solid).map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let valid = BRepCheck_Analyzer::new(&solid)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?
        .IsValid();
    if !oriented || !valid {
        return Err(ScError::ValueError(
            "Invalid conservative cell enclosure".to_string(),
        ));
    }

    // Profile uncertainty enlarges the radial envelope, too.
    let rs: Vec<f64> = [a, b]
        .iter()
        .flat_map(|pt| poly.iter().map(move |&(_z, r)| pt[1] + r))
        .collect();
    let zs: Vec<f64> = [a, b]
        .iter()
        .flat_map(|pt| poly.iter().map(move |&(z, _r)| pt[0] + z))
        .collect();
    let r_min = rs.iter().copied().fold(f64::INFINITY, f64::min);
    let r_max = rs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let z_min = zs.iter().copied().fold(f64::INFINITY, f64::min);
    let z_max = zs.iter().copied().fold(f64::NEG_INFINITY, f64::max);

    let solid = if profile_error != 0.0 {
        let outer = _cut(
            &_cylinder(r_max + profile_error, z_min - 1.0, z_max + 1.0)?,
            &_cylinder(r_min - profile_error, z_min - 2.0, z_max + 2.0)?,
        )?;
        _boolean("common", &solid, &outer)?
    } else {
        radial_model(&solid, poly, [a, b], 0.0)?
    };

    // Cells occupy disjoint angular interiors. This permits a compound common
    // to measure their union without double-counting or overlapping solids.
    let theta = a[2].min(b[2]).to_radians();
    let z_dir = gp_Dir::new(0.0, 0.0, 1.0).map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let x_dir = gp_Dir::new(theta.cos(), theta.sin(), 0.0)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let axis = gp_Ax2::new_with_vx(&gp_Pnt::new(0.0, 0.0, z_min - 1.0), &z_dir, &x_dir)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let mut mk_wedge = BRepPrimAPI_MakeCylinder::new_angle(
        &axis,
        r_max + profile_error + 1.0,
        z_max - z_min + 2.0,
        angle.to_radians(),
    )
    .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let wedge = mk_wedge
        .Shape()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    _boolean("common", &solid, &wedge)
}

// py: lathe_cam/contact_enclosure.py::verify @ cd4a064993ae
#[allow(clippy::too_many_arguments)]
pub fn verify(
    poly: &[(f64, f64)],
    ends: [[f64; 3]; 2],
    original: &TopoDS_Shape,
    step: f64,
    volume_tol: f64,
    profile_error: f64,
    mut progress: Option<&mut dyn FnMut(&str)>,
    batch_size: usize,
) -> ScResult<JsonMap<String, Value>> {
    let total = (ends[1][2] - ends[0][2]).abs();
    if !(total > 0.0 && total <= 120.000001)
        || !(step > 0.0 && step <= 15.0)
        || !(volume_tol > 0.0 && volume_tol <= 1e-6)
    {
        return Err(ScError::ValueError(
            "Unsupported contact proof angle, step or volume budget".to_string(),
        ));
    }
    let n = py_ceil(total / step - 1e-8)?.max(1) as usize;
    if !profile_error.is_finite() || profile_error < 0.0 || poly.len() > 64 {
        return Err(ScError::ValueError(
            "Unsupported profile uncertainty or contact proof work budget".to_string(),
        ));
    }
    let mut windows = ProtectedWindow::__init__(original, 2.0)?;
    let mut result = JsonMap::new();
    result.insert("ok".to_string(), Value::Bool(false));
    result.insert(
        "method".to_string(),
        Value::String("continuous cutter enclosure / unchanged STEP intersection".to_string()),
    );
    result.insert("possible_loss_bound_mm3".to_string(), Value::from(0.0));
    result.insert("volume_limit_mm3".to_string(), Value::from(volume_tol));
    result.insert("cells".to_string(), Value::from(0_i64));
    result.insert("minimum_step_deg".to_string(), Value::from(step));

    let mut possible_loss = 0.0_f64;
    let mut cells_count: i64 = 0;
    let mut min_step = step;

    #[allow(clippy::too_many_arguments)]
    fn cell(
        poly: &[(f64, f64)],
        a: [f64; 3],
        b: [f64; 3],
        depth: usize,
        total: f64,
        volume_tol: f64,
        profile_error: f64,
        windows: &mut ProtectedWindow,
        possible_loss: &mut f64,
        cells_count: &mut i64,
        min_step: &mut f64,
        result: &mut JsonMap<String, Value>,
        progress: &mut Option<&mut dyn FnMut(&str)>,
    ) -> bool {
        let shape = match enclosure(poly, a, b, profile_error) {
            Ok(s) => s,
            Err(exc) => {
                let mut fc = JsonMap::new();
                fc.insert("endpoints".to_string(), endpoints_val(a, b));
                fc.insert(
                    "issue".to_string(),
                    Value::String(exc.message().to_string()),
                );
                result.insert("failed_cell".to_string(), Value::Object(fc));
                return false;
            }
        };
        let protected = match windows.get(&shape, 0.0) {
            Ok(p) => p,
            Err(exc) => {
                let mut fc = JsonMap::new();
                fc.insert("endpoints".to_string(), endpoints_val(a, b));
                fc.insert(
                    "issue".to_string(),
                    Value::String(exc.message().to_string()),
                );
                result.insert("failed_cell".to_string(), Value::Object(fc));
                return false;
            }
        };
        let loss = match protected {
            None => 0.0,
            Some(ref p) => match common_volume(p, &shape) {
                Ok(v) => v,
                Err(exc) => {
                    let mut fc = JsonMap::new();
                    fc.insert("endpoints".to_string(), endpoints_val(a, b));
                    fc.insert(
                        "issue".to_string(),
                        Value::String(exc.message().to_string()),
                    );
                    result.insert("failed_cell".to_string(), Value::Object(fc));
                    return false;
                }
            },
        };
        let angle = (b[2] - a[2]).abs();
        let budget = volume_tol * angle / total;
        if loss <= budget {
            *possible_loss += loss;
            *cells_count += 1;
            *min_step = (*min_step).min(angle);
            result.insert(
                "possible_loss_bound_mm3".to_string(),
                Value::from(*possible_loss),
            );
            result.insert("cells".to_string(), Value::from(*cells_count));
            result.insert("minimum_step_deg".to_string(), Value::from(*min_step));
            if let Some(cb) = progress.as_mut() {
                cb(&format!(
                    "Contact enclosure: {} cells; possible loss {} mm3",
                    *cells_count,
                    fmt_9g(*possible_loss),
                ));
            }
            return true;
        }
        if depth == 4 {
            let mut fc = JsonMap::new();
            fc.insert("endpoints".to_string(), endpoints_val(a, b));
            fc.insert("possible_loss_mm3".to_string(), Value::from(loss));
            fc.insert("budget_mm3".to_string(), Value::from(budget));
            result.insert("failed_cell".to_string(), Value::Object(fc));
            return false;
        }
        let middle = [
            (a[0] + b[0]) / 2.0,
            (a[1] + b[1]) / 2.0,
            (a[2] + b[2]) / 2.0,
        ];
        cell(
            poly,
            a,
            middle,
            depth + 1,
            total,
            volume_tol,
            profile_error,
            windows,
            possible_loss,
            cells_count,
            min_step,
            result,
            progress,
        ) && cell(
            poly,
            middle,
            b,
            depth + 1,
            total,
            volume_tol,
            profile_error,
            windows,
            possible_loss,
            cells_count,
            min_step,
            result,
            progress,
        )
    }

    let step_batch = batch_size.max(1);
    let mut begin = 0usize;
    while begin < n {
        let mut compound = TopoDS_Compound::new();
        let builder = BRep_Builder::new();
        if let Err(exc) = builder.MakeCompound(&mut compound) {
            let mut fc = JsonMap::new();
            fc.insert("issue".to_string(), Value::String(exc.to_string()));
            result.insert("failed_cell".to_string(), Value::Object(fc));
            return Ok(result);
        }
        let end_idx = n.min(begin + step_batch);
        let mut intervals: Vec<([f64; 3], [f64; 3])> = Vec::with_capacity(end_idx - begin);
        let batch_loss: Result<f64, ScError> = (|| {
            for i in begin..end_idx {
                let t0 = (i as f64) / (n as f64);
                let t1 = ((i + 1) as f64) / (n as f64);
                let a = [
                    ends[0][0] + (ends[1][0] - ends[0][0]) * t0,
                    ends[0][1] + (ends[1][1] - ends[0][1]) * t0,
                    ends[0][2] + (ends[1][2] - ends[0][2]) * t0,
                ];
                let b = [
                    ends[0][0] + (ends[1][0] - ends[0][0]) * t1,
                    ends[0][1] + (ends[1][1] - ends[0][1]) * t1,
                    ends[0][2] + (ends[1][2] - ends[0][2]) * t1,
                ];
                intervals.push((a, b));
                let enc = enclosure(poly, a, b, profile_error)?;
                builder
                    .Add(&mut compound, &enc)
                    .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            }
            let protected = windows.get(&compound, 0.0)?;
            match protected {
                None => Ok(0.0),
                Some(ref p) => common_volume(p, &compound),
            }
        })();
        let loss = match batch_loss {
            Ok(v) => v,
            Err(exc) => {
                let mut fc = JsonMap::new();
                fc.insert(
                    "issue".to_string(),
                    Value::String(exc.message().to_string()),
                );
                result.insert("failed_cell".to_string(), Value::Object(fc));
                return Ok(result);
            }
        };
        let budget = volume_tol * (intervals.len() as f64) / (n as f64);
        if loss <= budget {
            possible_loss += loss;
            cells_count += intervals.len() as i64;
            result.insert(
                "possible_loss_bound_mm3".to_string(),
                Value::from(possible_loss),
            );
            result.insert("cells".to_string(), Value::from(cells_count));
            if let Some(cb) = progress.as_mut() {
                cb(&format!(
                    "Contact enclosure: {} cells; possible loss {} mm3",
                    cells_count,
                    fmt_9g(possible_loss),
                ));
            }
        } else {
            for (a, b) in intervals {
                if !cell(
                    poly,
                    a,
                    b,
                    0,
                    total,
                    volume_tol,
                    profile_error,
                    &mut windows,
                    &mut possible_loss,
                    &mut cells_count,
                    &mut min_step,
                    &mut result,
                    &mut progress,
                ) {
                    return Ok(result);
                }
            }
        }
        begin += step_batch;
    }

    result.insert("ok".to_string(), Value::Bool(possible_loss <= volume_tol));
    Ok(result)
}
