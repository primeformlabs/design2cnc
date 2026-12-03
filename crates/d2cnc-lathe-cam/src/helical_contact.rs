//! Continuous cylindrical helical V-flank bound.
//!
//! Sampled edge fits do not certify the unsampled surface. A B-spline face is
//! bounded only through its positive-weight control net and the circular-segment
//! sagitta of each local support window. A missing bound fails closed. A positive
//! bound is not exact contact. The possible volume of that bound is accepted only
//! when it is within the unchanged 1e-6 mm³ gate.
//! Ported 1:1 from `lathe_cam/helical_contact.py`.

use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::sync::{Mutex, OnceLock};

use d2cnc_classifier::models::StepGeometry;
use sc_occ::BRepAdaptor::BRepAdaptor_Surface;
use sc_occ::BRepTools::breptools;
use sc_occ::GeomAbs::{GeomAbs_BSplineSurface, GeomAbs_Cylinder, GeomAbs_Plane};
use sc_occ::TopAbs::TopAbs_FACE;
use sc_occ::TopExp::topexp;
use sc_occ::TopTools::TopTools_IndexedMapOfShape;
use sc_occ::TopoDS::{topods, TopoDS_Face};
use sc_py::{py_round0, JsonMap, PyFloat, ScError, ScResult, Value};

use crate::volume_check::ACCEPTANCE_MM3;

#[derive(Debug, Clone)]
pub struct CachedPatch {
    pub samples: Vec<(f64, f64, f64)>,
    pub span: f64,
    pub sagitta: f64,
    pub area: f64,
}

#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
struct WindowCacheKey {
    u_degree: i64,
    v_degree: i64,
    u_knots: Vec<PyFloat>,
    v_knots: Vec<PyFloat>,
    poles: Vec<([PyFloat; 3], PyFloat)>,
}

fn window_cache() -> &'static Mutex<BTreeMap<WindowCacheKey, Vec<CachedPatch>>> {
    static CACHE: OnceLock<Mutex<BTreeMap<WindowCacheKey, Vec<CachedPatch>>>> = OnceLock::new();
    CACHE.get_or_init(|| Mutex::new(BTreeMap::new()))
}

#[derive(Debug, Clone)]
pub enum FacePoleInfo {
    Cylinder {
        radius: f64,
        origin: [f64; 3],
        direction: [f64; 3],
    },
    Plane {
        origin: [f64; 3],
        normal: [f64; 3],
    },
    BSpline {
        poles: Vec<Vec<([f64; 3], f64)>>,
        u_degree: i64,
        v_degree: i64,
        u_knots: Vec<f64>,
        v_knots: Vec<f64>,
    },
    Unsupported,
}

// py: lathe_cam/helical_contact.py::_unit @ dd4b239231e6
pub fn _unit(vector: [f64; 3]) -> ScResult<[f64; 3]> {
    let norm = (vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2]).sqrt();
    if norm <= 0.0 || !vector.iter().all(|v| v.is_finite()) {
        return Err(ScError::ValueError(
            "finite helical frame required".to_string(),
        ));
    }
    Ok([vector[0] / norm, vector[1] / norm, vector[2] / norm])
}

// py: lathe_cam/helical_contact.py::unwrap_cylindrical @ d9c96ef18d7e
pub fn unwrap_cylindrical(
    point: [f64; 3],
    origin: [f64; 3],
    axis: [f64; 3],
    radial: [f64; 3],
) -> ScResult<(f64, f64, f64)> {
    let a = _unit(axis)?;
    let u = _unit(radial)?;
    if (a[0] * u[0] + a[1] * u[1] + a[2] * u[2]).abs() > 1e-9 {
        return Err(ScError::ValueError(
            "orthonormal helical frame required".to_string(),
        ));
    }
    let v = [
        a[1] * u[2] - a[2] * u[1],
        a[2] * u[0] - a[0] * u[2],
        a[0] * u[1] - a[1] * u[0],
    ];
    let rel = [
        point[0] - origin[0],
        point[1] - origin[1],
        point[2] - origin[2],
    ];
    let z = rel[0] * a[0] + rel[1] * a[1] + rel[2] * a[2];
    let x = rel[0] * u[0] + rel[1] * u[1] + rel[2] * u[2];
    let y = rel[0] * v[0] + rel[1] * v[1] + rel[2] * v[2];
    Ok((sc_py::py_hypot(x, y), y.atan2(x), z))
}

// py: lathe_cam/helical_contact.py::circular_segment_sagitta @ 81ac812c1638
pub fn circular_segment_sagitta(radius_mm: f64, span_rad: f64) -> ScResult<Option<f64>> {
    // Inward depth of the chord of a circular arc. Not a cutter dimension.
    if !radius_mm.is_finite() || !span_rad.is_finite() || radius_mm < 0.0 || span_rad < 0.0 {
        return Err(ScError::ValueError(
            "finite nonnegative radius and span required".to_string(),
        ));
    }
    if span_rad >= PI {
        return Ok(None);
    }
    Ok(Some(radius_mm * (1.0 - (span_rad / 2.0).cos())))
}

// py: lathe_cam/helical_contact.py::shell_volume_mm3 @ 6e3f03b998a0
pub fn shell_volume_mm3(area_mm2: Option<f64>, error_bound_mm: Option<f64>) -> Option<f64> {
    let area = area_mm2?;
    let err = error_bound_mm?;
    if !area.is_finite() || area < 0.0 || !err.is_finite() || err < 0.0 {
        return None;
    }
    Some(area * err)
}

// py: lathe_cam/helical_contact.py::contact_status @ 17461b5c68d0
pub fn contact_status(
    error_bound_mm: Option<f64>,
    possible_volume_mm3: Option<f64>,
) -> JsonMap<String, Value> {
    // Positive error is a bound. Exact contact requires a zero bound.
    let (Some(err), Some(vol)) = (error_bound_mm, possible_volume_mm3) else {
        let mut out = JsonMap::new();
        out.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        out.insert("exact_contact".to_string(), Value::Bool(false));
        out.insert("within_volume_gate".to_string(), Value::Bool(false));
        out.insert(
            "reason".to_string(),
            Value::String("continuous_helical_error_bound_unknown".to_string()),
        );
        out.insert("limit_mm3".to_string(), Value::from(ACCEPTANCE_MM3));
        return out;
    };
    if err < 0.0 || vol < 0.0 {
        let mut out = JsonMap::new();
        out.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        out.insert("exact_contact".to_string(), Value::Bool(false));
        out.insert("within_volume_gate".to_string(), Value::Bool(false));
        out.insert(
            "reason".to_string(),
            Value::String("continuous_helical_error_bound_unknown".to_string()),
        );
        out.insert("limit_mm3".to_string(), Value::from(ACCEPTANCE_MM3));
        return out;
    }
    let exact = err == 0.0;
    let within = vol <= ACCEPTANCE_MM3;
    let mut out = JsonMap::new();
    out.insert(
        "status".to_string(),
        Value::String(if within { "accepted" } else { "unresolved" }.to_string()),
    );
    out.insert("exact_contact".to_string(), Value::Bool(exact));
    out.insert("within_volume_gate".to_string(), Value::Bool(within));
    out.insert(
        "reason".to_string(),
        Value::String(
            if within {
                "bounded_helical_contact"
            } else {
                "continuous_helical_error_volume_exceeds_acceptance"
            }
            .to_string(),
        ),
    );
    out.insert("limit_mm3".to_string(), Value::from(ACCEPTANCE_MM3));
    out
}

// py: lathe_cam/helical_contact.py::_unwrap_chain @ 3d845cbb3f5f
pub fn _unwrap_chain(thetas: &[f64]) -> Vec<f64> {
    let mut chain = Vec::with_capacity(thetas.len());
    if thetas.is_empty() {
        return chain;
    }
    chain.push(thetas[0]);
    for &theta in &thetas[1..] {
        let mut delta = theta - *chain.last().unwrap();
        while delta > PI {
            delta -= 2.0 * PI;
        }
        while delta < -PI {
            delta += 2.0 * PI;
        }
        chain.push(*chain.last().unwrap() + delta);
    }
    chain
}

fn unresolved_ruled(reason: &str) -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    out.insert(
        "status".to_string(),
        Value::String("unresolved".to_string()),
    );
    out.insert("continuous_error_bound_mm".to_string(), Value::Null);
    out.insert("possible_volume_mm3".to_string(), Value::Null);
    out.insert("exact_contact".to_string(), Value::Bool(false));
    out.insert("reason".to_string(), Value::String(reason.to_string()));
    out
}

// py: lathe_cam/helical_contact.py::bound_ruled_helix @ 6e5c5632006a
pub fn bound_ruled_helix(
    samples: &[(f64, f64, f64)],
    signed_lead_mm: f64,
    degree: i64,
) -> JsonMap<String, Value> {
    // Bound one ordered control chain against a straight ruled helicoid.
    //
    // samples are (radius, theta, z). The lead is the measured screw lead; it is
    // not adjusted to hide residual. Local support is `degree + 1` poles.
    if degree < 1 || samples.len() < (degree as usize) + 1 {
        return unresolved_ruled("helical_control_window_unresolved");
    }
    if !signed_lead_mm.is_finite() || signed_lead_mm == 0.0 {
        return unresolved_ruled("helical_lead_unresolved");
    }
    let radii: Vec<f64> = samples.iter().map(|s| s.0).collect();
    let thetas: Vec<f64> = samples.iter().map(|s| s.1).collect();
    let zs: Vec<f64> = samples.iter().map(|s| s.2).collect();
    if radii.iter().any(|&r| r <= 0.0 || !r.is_finite())
        || thetas.iter().chain(zs.iter()).any(|v| !v.is_finite())
    {
        return unresolved_ruled("helical_control_window_unresolved");
    }
    let chain = _unwrap_chain(&thetas);
    let slope = signed_lead_mm / (2.0 * PI);
    let max_r = radii.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let min_r = radii.iter().copied().fold(f64::INFINITY, f64::min);
    let window = (degree as usize) + 1;

    if max_r - min_r <= 1e-8 {
        let intercept = zs
            .iter()
            .zip(chain.iter())
            .map(|(&z, &theta)| z - slope * theta)
            .sum::<f64>()
            / (chain.len() as f64);
        let residual = zs
            .iter()
            .zip(chain.iter())
            .map(|(&z, &theta)| (z - (intercept + slope * theta)).abs())
            .fold(0.0_f64, f64::max);
        let radial_slope = 0.0_f64;
        let mut span = 0.0_f64;
        for index in 0..=(chain.len() - window) {
            span = span.max((chain[index + window - 1] - chain[index]).abs());
        }
        let Ok(Some(sagitta)) = circular_segment_sagitta(max_r, span) else {
            return unresolved_ruled("local_helical_window_not_convex");
        };
        let error = residual + sagitta;
        let ruling = (0..chain.len() - 1)
            .map(|index| max_r * (chain[index + 1] - chain[index]).abs())
            .fold(0.0_f64, f64::max);
        let volume = shell_volume_mm3(Some(max_r * span * ruling.max(1e-12)), Some(error));
        let mut out = contact_status(Some(error), volume);
        out.insert("continuous_error_bound_mm".to_string(), Value::from(error));
        out.insert(
            "possible_volume_mm3".to_string(),
            volume.map(Value::from).unwrap_or(Value::Null),
        );
        out.insert("residual_mm".to_string(), Value::from(residual));
        out.insert("sagitta_mm".to_string(), Value::from(sagitta));
        out.insert("angular_span_rad".to_string(), Value::from(span));
        out.insert("signed_lead_mm".to_string(), Value::from(signed_lead_mm));
        out.insert("radial_slope".to_string(), Value::from(radial_slope));
        out.insert("intercept_mm".to_string(), Value::from(intercept));
        return out;
    }

    // Best intercept and radial slope of a straight flank. Lead stays fixed.
    let rhs: Vec<f64> = zs
        .iter()
        .zip(chain.iter())
        .map(|(&z, &theta)| z - slope * theta)
        .collect();
    // Solve least squares for intercept and dz/dr. A singular fit fails closed.
    let s11 = radii.len() as f64;
    let s1r: f64 = radii.iter().sum();
    let srr: f64 = radii.iter().map(|&r| r * r).sum();
    let t1: f64 = rhs.iter().sum();
    let tr: f64 = radii.iter().zip(rhs.iter()).map(|(&r, &b)| r * b).sum();
    let det = s11 * srr - s1r * s1r;
    if det.abs() <= 1e-12 {
        return unresolved_ruled("helical_flank_fit_unresolved");
    }
    let intercept = (t1 * srr - s1r * tr) / det;
    let radial_slope = (s11 * tr - s1r * t1) / det;
    let residual = radii
        .iter()
        .zip(chain.iter())
        .zip(zs.iter())
        .map(|((&r, &theta), &z)| (z - (intercept + radial_slope * r + slope * theta)).abs())
        .fold(0.0_f64, f64::max);
    let mut span = 0.0_f64;
    for index in 0..=(chain.len() - window) {
        span = span.max((chain[index + window - 1] - chain[index]).abs());
    }
    let Ok(Some(sagitta)) = circular_segment_sagitta(max_r, span) else {
        return unresolved_ruled("local_helical_window_not_convex");
    };
    let error = residual + sagitta;
    // The local window lies in a sector. Its area is at most the unrolled
    // rectangle of that sector times the longest control edge, which contains
    // the convex hull of a locally supported patch.
    let mut ruling = 0.0_f64;
    for index in 0..(samples.len() - 1) {
        let step = sc_py::py_hypot(radii[index + 1] - radii[index], zs[index + 1] - zs[index]);
        ruling = ruling
            .max(step)
            .max(max_r * (chain[index + 1] - chain[index]).abs());
    }
    let area = max_r * span * ruling.max(1e-12);
    let volume = shell_volume_mm3(Some(area), Some(error));
    let mut out = contact_status(Some(error), volume);
    out.insert("continuous_error_bound_mm".to_string(), Value::from(error));
    out.insert(
        "possible_volume_mm3".to_string(),
        volume.map(Value::from).unwrap_or(Value::Null),
    );
    out.insert("residual_mm".to_string(), Value::from(residual));
    out.insert("sagitta_mm".to_string(), Value::from(sagitta));
    out.insert("angular_span_rad".to_string(), Value::from(span));
    out.insert("signed_lead_mm".to_string(), Value::from(signed_lead_mm));
    out.insert("radial_slope".to_string(), Value::from(radial_slope));
    out.insert("intercept_mm".to_string(), Value::from(intercept));
    out
}

fn unresolved_cutter(reason: &str, tip_flat_mm: Option<f64>) -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    out.insert(
        "status".to_string(),
        Value::String("unresolved".to_string()),
    );
    out.insert("continuous_error_bound_mm".to_string(), Value::Null);
    out.insert("possible_volume_mm3".to_string(), Value::Null);
    out.insert("exact_contact".to_string(), Value::Bool(false));
    out.insert("reason".to_string(), Value::String(reason.to_string()));
    out.insert(
        "tip_flat_mm".to_string(),
        tip_flat_mm.map(Value::from).unwrap_or(Value::Null),
    );
    out
}

// py: lathe_cam/helical_contact.py::cutter_motion_bound @ ccfbe3ee9fd2
pub fn cutter_motion_bound(
    polygon: &[(f64, f64)],
    start: [f64; 3],
    end: [f64; 3],
) -> JsonMap<String, Value> {
    // Chord bound of the declared cutter. Uncertainty is not added to the polygon.
    //
    // start/end are (z, radius, phase_deg). The polygon is the actual tip flat
    // and flanks. Measurement uncertainty is ignored here on purpose.
    if polygon.len() < 3 {
        return unresolved_cutter("declared_cutter_motion_unresolved", None);
    }
    if !polygon.iter().all(|&(z, r)| z.is_finite() && r.is_finite())
        || !start.iter().chain(end.iter()).all(|v| v.is_finite())
    {
        return unresolved_cutter("declared_cutter_motion_unresolved", None);
    }
    let tip = polygon.iter().map(|pt| pt.1).fold(f64::INFINITY, f64::min);
    let flat: Vec<f64> = polygon
        .iter()
        .filter(|pt| (pt.1 - tip).abs() <= 1e-9)
        .map(|pt| pt.0)
        .collect();
    let tip_flat = if flat.len() >= 2 {
        let max_f = flat.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let min_f = flat.iter().copied().fold(f64::INFINITY, f64::min);
        Some(max_f - min_f)
    } else {
        None
    };
    let Some(tip_flat_val) = tip_flat.filter(|&tf| tf >= 0.0) else {
        return unresolved_cutter("declared_cutter_tip_flat_unresolved", tip_flat);
    };
    let span = (end[2] - start[2]).to_radians().abs();
    let mut radius = 0.0_f64;
    for pose in [start, end] {
        for pt in polygon {
            radius = radius.max((pose[1] + pt.1).abs());
        }
    }
    let Ok(Some(sagitta)) = circular_segment_sagitta(radius, span) else {
        return unresolved_cutter("local_helical_window_not_convex", Some(tip_flat_val));
    };
    let n = polygon.len();
    let perimeter: f64 = (0..n)
        .map(|i| {
            let a = polygon[i];
            let b = polygon[(i + 1) % n];
            sc_py::py_hypot(b.0 - a.0, b.1 - a.1)
        })
        .sum();
    let path = (radius * span).max(sc_py::py_hypot(radius * span, end[0] - start[0]));
    let volume = shell_volume_mm3(Some(perimeter * path), Some(sagitta));
    let mut out = contact_status(Some(sagitta), volume);
    out.insert(
        "continuous_error_bound_mm".to_string(),
        Value::from(sagitta),
    );
    out.insert(
        "possible_volume_mm3".to_string(),
        volume.map(Value::from).unwrap_or(Value::Null),
    );
    out.insert("tip_flat_mm".to_string(), Value::from(tip_flat_val));
    out.insert("angular_span_rad".to_string(), Value::from(span));
    out
}

// py: lathe_cam/helical_contact.py::partition_cutter_motion @ 0b28c443780b
pub fn partition_cutter_motion(
    polygon: &[(f64, f64)],
    start: [f64; 3],
    end: [f64; 3],
) -> JsonMap<String, Value> {
    // Split a lead-locked cutter move at the convexity limit.
    //
    // Z, radius and phase are linear between the declared ends. A window whose
    // phase span reaches π is divided at the midpoint of that phase. Volumes add.
    // Measurement uncertainty is not an input. A window that cannot be split
    // fails closed.
    let mut pending: Vec<([f64; 3], [f64; 3])> = vec![(start, end)];
    let mut windows: Vec<JsonMap<String, Value>> = Vec::new();
    let mut seen: usize = 0;
    while let Some((current_start, current_end)) = pending.pop() {
        seen += 1;
        if seen > 4096 {
            return _unresolved("local_helical_window_not_convex");
        }
        let span = (current_end[2] - current_start[2]).to_radians().abs();
        if span >= PI {
            let middle = [
                0.5 * (current_start[0] + current_end[0]),
                0.5 * (current_start[1] + current_end[1]),
                0.5 * (current_start[2] + current_end[2]),
            ];
            if (middle[2] - current_start[2]).to_radians().abs() >= span - 1e-15 {
                return _unresolved("local_helical_window_not_convex");
            }
            pending.push((middle, current_end));
            pending.push((current_start, middle));
            continue;
        }
        let mut bound = cutter_motion_bound(polygon, current_start, current_end);
        if bound
            .get("continuous_error_bound_mm")
            .and_then(Value::as_f64)
            .is_none()
        {
            bound.insert(
                "windows".to_string(),
                Value::Array(windows.into_iter().map(Value::Object).collect()),
            );
            return bound;
        }
        bound.insert(
            "z_mm".to_string(),
            Value::Array(vec![
                Value::from(current_start[0]),
                Value::from(current_end[0]),
            ]),
        );
        bound.insert(
            "radius_mm".to_string(),
            Value::Array(vec![
                Value::from(current_start[1]),
                Value::from(current_end[1]),
            ]),
        );
        bound.insert(
            "phase_deg".to_string(),
            Value::Array(vec![
                Value::from(current_start[2]),
                Value::from(current_end[2]),
            ]),
        );
        windows.push(bound);
    }
    if windows.is_empty() {
        return _unresolved("declared_cutter_motion_unresolved");
    }
    let error = windows
        .iter()
        .filter_map(|w| w.get("continuous_error_bound_mm").and_then(Value::as_f64))
        .fold(f64::NEG_INFINITY, f64::max);
    let volume: f64 = windows
        .iter()
        .filter_map(|w| w.get("possible_volume_mm3").and_then(Value::as_f64))
        .sum();
    let max_span = windows
        .iter()
        .filter_map(|w| w.get("angular_span_rad").and_then(Value::as_f64))
        .fold(f64::NEG_INFINITY, f64::max);
    let tip_flat_mm = windows[0]
        .get("tip_flat_mm")
        .cloned()
        .unwrap_or(Value::Null);
    let window_count = windows.len() as i64;
    let mut out = contact_status(Some(error), Some(volume));
    out.insert("continuous_error_bound_mm".to_string(), Value::from(error));
    out.insert("possible_volume_mm3".to_string(), Value::from(volume));
    out.insert(
        "windows".to_string(),
        Value::Array(windows.into_iter().map(Value::Object).collect()),
    );
    out.insert("window_count".to_string(), Value::from(window_count));
    out.insert("angular_span_rad".to_string(), Value::from(max_span));
    out.insert("tip_flat_mm".to_string(), tip_flat_mm);
    out
}

// py: lathe_cam/helical_contact.py::_certify_windows @ a2ce93b57a36
pub fn _certify_windows(patches: &[CachedPatch], signed_lead_mm: f64) -> JsonMap<String, Value> {
    // Fit one fixed lead to windows that already span less than π.
    let samples: Vec<(f64, f64, f64)> = patches
        .iter()
        .flat_map(|patch| patch.samples.iter().copied())
        .collect();
    let Some(model) = fit_ruled_helicoid(&samples, signed_lead_mm) else {
        return _unresolved("helical_flank_fit_unresolved");
    };
    let mut windows: Vec<JsonMap<String, Value>> = Vec::with_capacity(patches.len());
    for patch in patches {
        let residual = _axial_residual(&patch.samples, model);
        let error = residual + patch.sagitta;
        let volume = shell_volume_mm3(Some(patch.area), Some(error));
        let mut row = contact_status(Some(error), volume);
        row.insert("continuous_error_bound_mm".to_string(), Value::from(error));
        row.insert(
            "possible_volume_mm3".to_string(),
            volume.map(Value::from).unwrap_or(Value::Null),
        );
        row.insert("residual_mm".to_string(), Value::from(residual));
        row.insert("sagitta_mm".to_string(), Value::from(patch.sagitta));
        row.insert("angular_span_rad".to_string(), Value::from(patch.span));
        row.insert("area_mm2".to_string(), Value::from(patch.area));
        row.insert("radial_slope".to_string(), Value::from(model.1));
        row.insert("intercept_mm".to_string(), Value::from(model.0));
        row.insert("signed_lead_mm".to_string(), Value::from(signed_lead_mm));
        windows.push(row);
    }
    if windows.is_empty()
        || windows.iter().any(|w| {
            w.get("continuous_error_bound_mm")
                .and_then(Value::as_f64)
                .is_none()
        })
    {
        return _unresolved("continuous_helical_error_bound_unknown");
    }
    let error = windows
        .iter()
        .filter_map(|w| w.get("continuous_error_bound_mm").and_then(Value::as_f64))
        .fold(f64::NEG_INFINITY, f64::max);
    let volume: f64 = windows
        .iter()
        .filter_map(|w| w.get("possible_volume_mm3").and_then(Value::as_f64))
        .sum();
    let max_residual = windows
        .iter()
        .filter_map(|w| w.get("residual_mm").and_then(Value::as_f64))
        .fold(f64::NEG_INFINITY, f64::max);
    let max_sagitta = windows
        .iter()
        .filter_map(|w| w.get("sagitta_mm").and_then(Value::as_f64))
        .fold(f64::NEG_INFINITY, f64::max);
    let max_span = windows
        .iter()
        .filter_map(|w| w.get("angular_span_rad").and_then(Value::as_f64))
        .fold(f64::NEG_INFINITY, f64::max);
    let radial_slope = windows[0]["radial_slope"].clone();
    let intercept_mm = windows[0]["intercept_mm"].clone();
    let window_count = windows.len() as i64;

    let mut out = contact_status(Some(error), Some(volume));
    out.insert("continuous_error_bound_mm".to_string(), Value::from(error));
    out.insert("possible_volume_mm3".to_string(), Value::from(volume));
    out.insert(
        "windows".to_string(),
        Value::Array(windows.into_iter().map(Value::Object).collect()),
    );
    out.insert("window_count".to_string(), Value::from(window_count));
    out.insert("residual_mm".to_string(), Value::from(max_residual));
    out.insert("sagitta_mm".to_string(), Value::from(max_sagitta));
    out.insert("radial_slope".to_string(), radial_slope);
    out.insert("intercept_mm".to_string(), intercept_mm);
    out.insert("signed_lead_mm".to_string(), Value::from(signed_lead_mm));
    out.insert("angular_span_rad".to_string(), Value::from(max_span));
    out
}

// py: lathe_cam/helical_contact.py::_unresolved @ ff3577abb6ac
pub fn _unresolved(reason: &str) -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    out.insert(
        "status".to_string(),
        Value::String("unresolved".to_string()),
    );
    out.insert("exact_contact".to_string(), Value::Bool(false));
    out.insert("within_volume_gate".to_string(), Value::Bool(false));
    out.insert("continuous_error_bound_mm".to_string(), Value::Null);
    out.insert("possible_volume_mm3".to_string(), Value::Null);
    out.insert("reason".to_string(), Value::String(reason.to_string()));
    out.insert("limit_mm3".to_string(), Value::from(ACCEPTANCE_MM3));
    out.insert("windows".to_string(), Value::Array(Vec::new()));
    out
}

// py: lathe_cam/helical_contact.py::_insert_knot @ 94cc4e5403b3
pub fn _insert_knot(
    rows: &[Vec<[f64; 3]>],
    weights: &[Vec<f64>],
    knots: &[f64],
    degree: usize,
    value: f64,
) -> Option<(Vec<Vec<[f64; 3]>>, Vec<Vec<f64>>, Vec<f64>)> {
    // Boehm insertion in Cartesian homogeneous coordinates. Geometry is unchanged.
    if rows.is_empty() {
        return None;
    }
    let count = rows[0].len();
    if knots.len() != count + degree + 1
        || rows.len() != weights.len()
        || rows
            .iter()
            .zip(weights.iter())
            .any(|(row, wrow)| row.len() != count || wrow.len() != count)
    {
        return None;
    }
    if !(knots[degree] < value && value < knots[count]) {
        return None;
    }
    let mut span = degree;
    while !(knots[span] <= value && value < knots[span + 1]) {
        span += 1;
        if span >= count {
            return None;
        }
    }
    let mut new_rows: Vec<Vec<[f64; 3]>> = Vec::with_capacity(rows.len());
    let mut new_weights: Vec<Vec<f64>> = Vec::with_capacity(weights.len());
    for (row, wrow) in rows.iter().zip(weights.iter()) {
        let homogeneous: Vec<[f64; 4]> = row
            .iter()
            .zip(wrow.iter())
            .map(|(point, &weight)| {
                [
                    point[0] * weight,
                    point[1] * weight,
                    point[2] * weight,
                    weight,
                ]
            })
            .collect();
        let mut updated: Vec<[f64; 4]> = vec![[0.0; 4]; count + 1];
        for index in 0..=(span - degree) {
            updated[index] = homogeneous[index];
        }
        for index in (span - degree + 1)..=span {
            let denominator = knots[index + degree] - knots[index];
            let alpha = if denominator == 0.0 {
                0.0
            } else {
                (value - knots[index]) / denominator
            };
            let previous = homogeneous[index - 1];
            let current = homogeneous[index];
            updated[index] = [
                (1.0 - alpha) * previous[0] + alpha * current[0],
                (1.0 - alpha) * previous[1] + alpha * current[1],
                (1.0 - alpha) * previous[2] + alpha * current[2],
                (1.0 - alpha) * previous[3] + alpha * current[3],
            ];
        }
        for index in (span + 1)..=(count) {
            updated[index] = homogeneous[index - 1];
        }
        let mut cartesian: Vec<[f64; 3]> = Vec::with_capacity(count + 1);
        let mut carried: Vec<f64> = Vec::with_capacity(count + 1);
        for [xw, yw, zw, weight] in updated {
            if weight <= 0.0 || !weight.is_finite() {
                return None;
            }
            cartesian.push([xw / weight, yw / weight, zw / weight]);
            carried.push(weight);
        }
        new_rows.push(cartesian);
        new_weights.push(carried);
    }
    let mut new_knots = Vec::with_capacity(knots.len() + 1);
    new_knots.extend_from_slice(&knots[..=span]);
    new_knots.push(value);
    new_knots.extend_from_slice(&knots[span + 1..]);
    Some((new_rows, new_weights, new_knots))
}

// py: lathe_cam/helical_contact.py::_bezier_spans @ ed89c5bdc76d
pub fn _bezier_spans(
    mut rows: Vec<Vec<[f64; 3]>>,
    mut weights: Vec<Vec<f64>>,
    mut knots: Vec<f64>,
    degree: usize,
) -> Option<Vec<(Vec<Vec<[f64; 3]>>, Vec<Vec<f64>>)>> {
    // Raise each interior knot to multiplicity `degree`. The surface is the same curve.
    let mut index = 0;
    let mut distinct: Vec<(f64, usize)> = Vec::new();
    while index < knots.len() {
        let mut end = index;
        while end < knots.len() && knots[end] == knots[index] {
            end += 1;
        }
        distinct.push((knots[index], end - index));
        index = end;
    }
    if distinct.is_empty()
        || distinct[0].1 < degree + 1
        || distinct[distinct.len() - 1].1 < degree + 1
    {
        return None;
    }
    if distinct.len() >= 2 {
        for &(value, multiplicity) in &distinct[1..distinct.len() - 1] {
            if multiplicity > degree {
                return None;
            }
            for _ in 0..(degree - multiplicity) {
                let inserted = _insert_knot(&rows, &weights, &knots, degree, value)?;
                rows = inserted.0;
                weights = inserted.1;
                knots = inserted.2;
            }
        }
    }
    if rows.is_empty() || rows[0].is_empty() {
        return None;
    }
    let num_spans = (rows[0].len() - 1) / degree;
    let mut spans = Vec::with_capacity(num_spans);
    for span_index in 0..num_spans {
        let start = span_index * degree;
        spans.push((
            rows.iter()
                .map(|row| row[start..start + degree + 1].to_vec())
                .collect(),
            weights
                .iter()
                .map(|wrow| wrow[start..start + degree + 1].to_vec())
                .collect(),
        ));
    }
    Some(spans)
}

// py: lathe_cam/helical_contact.py::_split_bezier @ 108be492194f
pub fn _split_bezier(
    rows: &[Vec<[f64; 3]>],
    weights: &[Vec<f64>],
    parameter: f64,
) -> Option<(
    (Vec<Vec<[f64; 3]>>, Vec<Vec<f64>>),
    (Vec<Vec<[f64; 3]>>, Vec<Vec<f64>>),
)> {
    // de Casteljau along each row. Both children are the same point set as the parent.
    if !(0.0 < parameter && parameter < 1.0) {
        return None;
    }
    let mut left_rows: Vec<Vec<[f64; 3]>> = Vec::with_capacity(rows.len());
    let mut right_rows: Vec<Vec<[f64; 3]>> = Vec::with_capacity(rows.len());
    let mut left_weights: Vec<Vec<f64>> = Vec::with_capacity(rows.len());
    let mut right_weights: Vec<Vec<f64>> = Vec::with_capacity(rows.len());

    let cartesian = |controls: &[[f64; 4]]| -> Option<(Vec<[f64; 3]>, Vec<f64>)> {
        let mut points = Vec::with_capacity(controls.len());
        let mut carried = Vec::with_capacity(controls.len());
        for &[xw, yw, zw, weight] in controls {
            if weight <= 0.0 || !weight.is_finite() {
                return None;
            }
            points.push([xw / weight, yw / weight, zw / weight]);
            carried.push(weight);
        }
        Some((points, carried))
    };

    for (row, wrow) in rows.iter().zip(weights.iter()) {
        let mut layers: Vec<Vec<[f64; 4]>> = vec![row
            .iter()
            .zip(wrow.iter())
            .map(|(point, &weight)| {
                [
                    point[0] * weight,
                    point[1] * weight,
                    point[2] * weight,
                    weight,
                ]
            })
            .collect()];
        for _ in 1..row.len() {
            let previous = layers.last().unwrap();
            let mut next = Vec::with_capacity(previous.len() - 1);
            for index in 0..(previous.len() - 1) {
                next.push([
                    (1.0 - parameter) * previous[index][0] + parameter * previous[index + 1][0],
                    (1.0 - parameter) * previous[index][1] + parameter * previous[index + 1][1],
                    (1.0 - parameter) * previous[index][2] + parameter * previous[index + 1][2],
                    (1.0 - parameter) * previous[index][3] + parameter * previous[index + 1][3],
                ]);
            }
            layers.push(next);
        }
        let left_ctrl: Vec<[f64; 4]> = layers.iter().map(|layer| layer[0]).collect();
        let right_ctrl: Vec<[f64; 4]> = layers
            .iter()
            .rev()
            .map(|layer| *layer.last().unwrap())
            .collect();
        let left = cartesian(&left_ctrl)?;
        let right = cartesian(&right_ctrl)?;
        left_rows.push(left.0);
        left_weights.push(left.1);
        right_rows.push(right.0);
        right_weights.push(right.1);
    }
    Some(((left_rows, left_weights), (right_rows, right_weights)))
}

// py: lathe_cam/helical_contact.py::_prepare_frame @ 7584b2298ac9
pub fn _prepare_frame(
    origin: [f64; 3],
    axis: [f64; 3],
    radial: [f64; 3],
) -> ScResult<([f64; 3], [f64; 3], [f64; 3], [f64; 3])> {
    let axial = _unit(axis)?;
    let across = _unit(radial)?;
    if (axial[0] * across[0] + axial[1] * across[1] + axial[2] * across[2]).abs() > 1e-9 {
        return Err(ScError::ValueError(
            "orthonormal helical frame required".to_string(),
        ));
    }
    let around = [
        axial[1] * across[2] - axial[2] * across[1],
        axial[2] * across[0] - axial[0] * across[2],
        axial[0] * across[1] - axial[1] * across[0],
    ];
    Ok((origin, axial, across, around))
}

// py: lathe_cam/helical_contact.py::_project_cylindrical @ e161b64a84e8
pub fn _project_cylindrical(
    point: [f64; 3],
    frame: &([f64; 3], [f64; 3], [f64; 3], [f64; 3]),
) -> (f64, f64, f64) {
    let (origin, axial, across, around) = frame;
    let relative = [
        point[0] - origin[0],
        point[1] - origin[1],
        point[2] - origin[2],
    ];
    let height = relative[0] * axial[0] + relative[1] * axial[1] + relative[2] * axial[2];
    let horizontal = relative[0] * across[0] + relative[1] * across[1] + relative[2] * across[2];
    let vertical = relative[0] * around[0] + relative[1] * around[1] + relative[2] * around[2];
    (
        sc_py::py_hypot(horizontal, vertical),
        vertical.atan2(horizontal),
        height,
    )
}

// py: lathe_cam/helical_contact.py::_cylindrical_rows @ a595985e25a0
pub fn _cylindrical_rows(
    rows: &[Vec<[f64; 3]>],
    origin: [f64; 3],
    axis: [f64; 3],
    radial: [f64; 3],
    theta_start: &[f64],
    frame: Option<&([f64; 3], [f64; 3], [f64; 3], [f64; 3])>,
) -> ScResult<Option<Vec<Vec<(f64, f64, f64)>>>> {
    let owned_frame;
    let frame = match frame {
        Some(f) => f,
        None => {
            owned_frame = _prepare_frame(origin, axis, radial)?;
            &owned_frame
        }
    };
    let mut converted: Vec<Vec<(f64, f64, f64)>> = Vec::with_capacity(rows.len());
    for (row, &start) in rows.iter().zip(theta_start.iter()) {
        let mut chain: Vec<(f64, f64, f64)> = Vec::with_capacity(row.len());
        let mut previous: Option<f64> = None;
        for &point in row {
            let (radius, mut theta, height) = _project_cylindrical(point, frame);
            if radius <= 1e-12 {
                return Ok(None);
            }
            if let Some(prev) = previous {
                let mut delta = theta - prev;
                while delta > PI {
                    delta -= 2.0 * PI;
                }
                while delta < -PI {
                    delta += 2.0 * PI;
                }
                if delta.abs() >= PI - 1e-12 {
                    return Ok(None);
                }
                theta = prev + delta;
            } else {
                let turns = py_round0((start - theta) / (2.0 * PI))? as f64;
                theta += 2.0 * PI * turns;
            }
            previous = Some(theta);
            chain.push((radius, theta, height));
        }
        let deltas: Vec<f64> = chain.windows(2).map(|w| w[1].1 - w[0].1).collect();
        if !deltas.is_empty() && deltas.iter().any(|&step| step * deltas[0] < -1e-12) {
            return Ok(None);
        }
        converted.push(chain);
    }
    Ok(Some(converted))
}

// py: lathe_cam/helical_contact.py::_patch_span @ 5fff1099700b
pub fn _patch_span(cylindrical: &[Vec<(f64, f64, f64)>]) -> Option<f64> {
    let mut min_t = f64::INFINITY;
    let mut max_t = f64::NEG_INFINITY;
    let mut any = false;
    for row in cylindrical {
        for &sample in row {
            any = true;
            min_t = min_t.min(sample.1);
            max_t = max_t.max(sample.1);
        }
    }
    if !any {
        return None;
    }
    Some(max_t - min_t)
}

// py: lathe_cam/helical_contact.py::_split_parameter @ 45befd238580
pub fn _split_parameter(cylindrical: &[Vec<(f64, f64, f64)>]) -> Option<f64> {
    // Parameter where the control angle crosses the midpoint of this window.
    let row = sc_py::py_max_by_key(cylindrical.iter(), |r| {
        PyFloat((r.last().unwrap().1 - r[0].1).abs())
    })?;
    let start = row[0].1;
    let end = row.last()?.1;
    if (end - start).abs() <= 1e-15 {
        return None;
    }
    let target = start + 0.5 * (end - start);
    let denom = (row.len() - 1) as f64;
    for index in 0..(row.len() - 1) {
        let left = row[index].1;
        let right = row[index + 1].1;
        if (left - target) * (right - target) <= 0.0 && left != right {
            return Some(((index as f64) + (target - left) / (right - left)) / denom);
        }
    }
    None
}

// py: lathe_cam/helical_contact.py::fit_ruled_helicoid @ f802deffc826
pub fn fit_ruled_helicoid(
    samples: &[(f64, f64, f64)],
    signed_lead_mm: f64,
) -> Option<(f64, f64, f64)> {
    // Fixed lead. Intercept and radial slope are fit; they are not a tolerance.
    if samples.is_empty() || !signed_lead_mm.is_finite() || signed_lead_mm == 0.0 {
        return None;
    }
    let slope = signed_lead_mm / (2.0 * PI);
    let radii: Vec<f64> = samples.iter().map(|s| s.0).collect();
    if radii.iter().any(|&r| r <= 0.0 || !r.is_finite()) {
        return None;
    }
    let heights: Vec<f64> = samples.iter().map(|s| s.2 - slope * s.1).collect();
    let max_r = radii.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let min_r = radii.iter().copied().fold(f64::INFINITY, f64::min);
    if max_r - min_r <= 1e-8 {
        return Some((
            heights.iter().sum::<f64>() / (heights.len() as f64),
            0.0,
            slope,
        ));
    }
    let weight = samples.len() as f64;
    let radius_sum: f64 = radii.iter().sum();
    let radius_square: f64 = radii.iter().map(|&r| r * r).sum();
    let height_sum: f64 = heights.iter().sum();
    let mixed: f64 = radii.iter().zip(heights.iter()).map(|(&r, &h)| r * h).sum();
    let determinant = weight * radius_square - radius_sum * radius_sum;
    if determinant.abs() <= 1e-12 {
        return None;
    }
    let intercept = (height_sum * radius_square - radius_sum * mixed) / determinant;
    let radial_slope = (weight * mixed - radius_sum * height_sum) / determinant;
    Some((intercept, radial_slope, slope))
}

// py: lathe_cam/helical_contact.py::_axial_residual @ a69f782f1c56
pub fn _axial_residual(samples: &[(f64, f64, f64)], model: (f64, f64, f64)) -> f64 {
    let (intercept, radial_slope, slope) = model;
    samples
        .iter()
        .map(|&(radius, theta, height)| {
            (height - (intercept + radial_slope * radius + slope * theta)).abs()
        })
        .fold(0.0_f64, f64::max)
}

// py: lathe_cam/helical_contact.py::_patch_area_mm2 @ 9e2441dff72e
pub fn _patch_area_mm2(
    cylindrical: &[Vec<(f64, f64, f64)>],
    u_degree: usize,
    v_degree: usize,
) -> Option<f64> {
    // Derivative bound of a tensor-product Bézier patch. An upper area, not a fit.
    if u_degree < 1 || v_degree < 1 || cylindrical.is_empty() {
        return None;
    }
    let mut u_edge = 0.0_f64;
    let mut v_edge = 0.0_f64;
    for row in cylindrical {
        for pair in row.windows(2) {
            let (left, right) = (pair[0], pair[1]);
            let d = sc_py::py_hypot_n(&[
                right.0 - left.0,
                right.2 - left.2,
                left.0 * (right.1 - left.1).abs(),
            ]);
            v_edge = v_edge.max(d);
        }
    }
    for index in 0..cylindrical[0].len() {
        for r_idx in 0..(cylindrical.len() - 1) {
            let left = cylindrical[r_idx][index];
            let right = cylindrical[r_idx + 1][index];
            let d = sc_py::py_hypot_n(&[
                right.0 - left.0,
                right.2 - left.2,
                left.0 * (right.1 - left.1).abs(),
            ]);
            u_edge = u_edge.max(d);
        }
    }
    if u_edge <= 0.0 || v_edge <= 0.0 {
        return None;
    }
    Some(((u_degree as f64) * u_edge) * ((v_degree as f64) * v_edge))
}

// py: lathe_cam/helical_contact.py::bound_bspline_flank @ b330470797d0
#[allow(clippy::too_many_arguments)]
pub fn bound_bspline_flank(
    poles: &[Vec<([f64; 3], f64)>],
    weights: Option<&[Vec<f64>]>,
    u_knots: &[f64],
    v_knots: &[f64],
    u_degree: i64,
    v_degree: i64,
    origin: [f64; 3],
    axis: [f64; 3],
    radial: [f64; 3],
    signed_lead_mm: f64,
) -> ScResult<JsonMap<String, Value>> {
    // Partition one B-spline flank into convex helical windows.
    //
    // Window edges come from the knot vector and from the control angle: a support
    // whose unwrapped span reaches π is split where that angle crosses its midpoint.
    // Knot insertion and de Casteljau do not move the surface. A window that cannot
    // be given a span below π fails closed. Measurement data is not an input.
    if u_degree < 1 || v_degree < 1 {
        return Ok(_unresolved("helical_control_window_unresolved"));
    }
    let frame = _prepare_frame(origin, axis, radial)?;
    let geometry_key = WindowCacheKey {
        u_degree,
        v_degree,
        u_knots: u_knots.iter().copied().map(PyFloat).collect(),
        v_knots: v_knots.iter().copied().map(PyFloat).collect(),
        poles: poles
            .iter()
            .flat_map(|row| {
                row.iter()
                    .map(|&(pt, w)| ([PyFloat(pt[0]), PyFloat(pt[1]), PyFloat(pt[2])], PyFloat(w)))
            })
            .collect(),
    };
    if let Some(cached) = window_cache().lock().unwrap().get(&geometry_key).cloned() {
        return Ok(_certify_windows(&cached, signed_lead_mm));
    }

    let mut rows: Vec<Vec<[f64; 3]>> = poles
        .iter()
        .map(|row| row.iter().map(|&(pt, _)| pt).collect())
        .collect();
    let mut carried: Vec<Vec<f64>> = match weights {
        Some(w) => w.to_vec(),
        None => poles
            .iter()
            .map(|row| row.iter().map(|&(_, w)| w).collect())
            .collect(),
    };
    if carried
        .iter()
        .flat_map(|row| row.iter())
        .any(|&w| w <= 0.0 || !w.is_finite())
    {
        return Ok(_unresolved("nonpositive_spline_weight"));
    }

    let probe = match _cylindrical_rows(
        &rows,
        origin,
        axis,
        radial,
        &vec![0.0; rows.len()],
        Some(&frame),
    ) {
        Ok(v) => v,
        Err(ScError::ValueError(_)) => {
            return Ok(_unresolved("helical_frame_or_lead_unresolved"));
        }
        Err(e) => return Err(e),
    };
    let Some(probe) = probe else {
        return Ok(_unresolved("local_helical_window_not_convex"));
    };

    let travel_v = probe
        .iter()
        .map(|row| (row.last().unwrap().1 - row[0].1).abs())
        .fold(0.0_f64, f64::max);
    let ncols = probe[0].len();
    let travel_u = (0..ncols)
        .map(|c| (probe[probe.len() - 1][c].1 - probe[0][c].1).abs())
        .fold(0.0_f64, f64::max);

    let mut u_deg = u_degree as usize;
    let mut v_deg = v_degree as usize;
    let mut knots = v_knots.to_vec();
    let mut degree = v_deg;
    if travel_u > travel_v {
        let nrows = rows.len();
        let nc = rows[0].len();
        rows = (0..nc)
            .map(|c| (0..nrows).map(|r| rows[r][c]).collect())
            .collect();
        carried = (0..nc)
            .map(|c| (0..nrows).map(|r| carried[r][c]).collect())
            .collect();
        knots = u_knots.to_vec();
        degree = u_deg;
        std::mem::swap(&mut u_deg, &mut v_deg);
    }

    let Some(spans) = _bezier_spans(rows, carried, knots, degree) else {
        return Ok(_unresolved("helical_control_window_unresolved"));
    };
    if spans.is_empty() {
        return Ok(_unresolved("helical_control_window_unresolved"));
    }

    let mut patches: Vec<(Vec<Vec<[f64; 3]>>, Vec<Vec<f64>>, Vec<f64>)> = Vec::new();
    let mut theta_cursor: Option<Vec<f64>> = None;
    for (patch_rows, patch_weights) in spans {
        let theta_start = theta_cursor
            .clone()
            .unwrap_or_else(|| vec![0.0; patch_rows.len()]);
        let Some(cylindrical) = _cylindrical_rows(
            &patch_rows,
            origin,
            axis,
            radial,
            &theta_start,
            Some(&frame),
        )?
        else {
            return Ok(_unresolved("local_helical_window_not_convex"));
        };
        theta_cursor = Some(
            cylindrical
                .iter()
                .map(|row| row.last().unwrap().1)
                .collect(),
        );
        let starts: Vec<f64> = cylindrical.iter().map(|row| row[0].1).collect();
        patches.push((patch_rows, patch_weights, starts));
    }

    let mut broke = false;
    for _generation in 0..48 {
        let mut samples: Vec<(f64, f64, f64)> = Vec::new();
        let mut prepared: Vec<Vec<Vec<(f64, f64, f64)>>> = Vec::with_capacity(patches.len());
        for (patch_rows, _patch_weights, theta0) in &patches {
            let Some(cylindrical) =
                _cylindrical_rows(patch_rows, origin, axis, radial, theta0, Some(&frame))?
            else {
                return Ok(_unresolved("local_helical_window_not_convex"));
            };
            for row in &cylindrical {
                samples.extend_from_slice(row);
            }
            prepared.push(cylindrical);
        }
        let Some(model) = fit_ruled_helicoid(&samples, signed_lead_mm) else {
            return Ok(_unresolved("helical_flank_fit_unresolved"));
        };
        let global_residual = _axial_residual(&samples, model);
        let mut refined: Vec<(Vec<Vec<[f64; 3]>>, Vec<Vec<f64>>, Vec<f64>)> = Vec::new();
        let mut pending = false;
        for ((patch_rows, patch_weights, theta0), cylindrical) in
            patches.into_iter().zip(prepared.iter())
        {
            let span = _patch_span(cylindrical);
            let radius = cylindrical
                .iter()
                .flat_map(|row| row.iter())
                .map(|s| s.0)
                .fold(f64::NEG_INFINITY, f64::max);
            let sagitta = match span {
                None => None,
                Some(sp) => circular_segment_sagitta(radius, sp.max(0.0))?,
            };
            let invalid = span.is_none() || sagitta.is_none();
            let sharpen = sagitta.is_some_and(|sg| global_residual > 0.0 && sg > global_residual);
            if !invalid && !sharpen {
                refined.push((patch_rows, patch_weights, theta0));
                continue;
            }
            let parameter = _split_parameter(cylindrical);
            let children =
                parameter.and_then(|param| _split_bezier(&patch_rows, &patch_weights, param));
            let Some((left_child, right_child)) = children else {
                return Ok(_unresolved("local_helical_window_not_convex"));
            };
            let mut child_start = theta0;
            for (child_rows, child_weights) in [left_child, right_child] {
                let Some(child_cylindrical) = _cylindrical_rows(
                    &child_rows,
                    origin,
                    axis,
                    radial,
                    &child_start,
                    Some(&frame),
                )?
                else {
                    return Ok(_unresolved("local_helical_window_not_convex"));
                };
                let child_span = _patch_span(&child_cylindrical);
                if child_span.is_none()
                    || span.is_none()
                    || child_span.unwrap() >= span.unwrap() - 1e-15
                {
                    return Ok(_unresolved("local_helical_window_not_convex"));
                }
                let child_starts: Vec<f64> = child_cylindrical.iter().map(|r| r[0].1).collect();
                child_start = child_cylindrical
                    .iter()
                    .map(|r| r.last().unwrap().1)
                    .collect();
                refined.push((child_rows, child_weights, child_starts));
            }
            pending = true;
        }
        patches = refined;
        if !pending {
            broke = true;
            break;
        }
    }
    if !broke {
        for (patch_rows, _patch_weights, theta0) in &patches {
            let cylindrical =
                _cylindrical_rows(patch_rows, origin, axis, radial, theta0, Some(&frame))?;
            let span = cylindrical.as_deref().and_then(_patch_span);
            let bad = match (cylindrical.as_deref(), span) {
                (Some(cyl), Some(sp)) => {
                    let max_r = cyl
                        .iter()
                        .flat_map(|r| r.iter())
                        .map(|s| s.0)
                        .fold(f64::NEG_INFINITY, f64::max);
                    circular_segment_sagitta(max_r, sp.max(0.0))?.is_none()
                }
                _ => true,
            };
            if bad {
                return Ok(_unresolved("local_helical_window_not_convex"));
            }
        }
    }

    let mut stored: Vec<CachedPatch> = Vec::with_capacity(patches.len());
    for (patch_rows, _patch_weights, theta0) in &patches {
        let Some(cylindrical) =
            _cylindrical_rows(patch_rows, origin, axis, radial, theta0, Some(&frame))?
        else {
            return Ok(_unresolved("local_helical_window_not_convex"));
        };
        let Some(span) = _patch_span(&cylindrical) else {
            return Ok(_unresolved("local_helical_window_not_convex"));
        };
        let radius = cylindrical
            .iter()
            .flat_map(|row| row.iter())
            .map(|s| s.0)
            .fold(f64::NEG_INFINITY, f64::max);
        let Some(sagitta) = circular_segment_sagitta(radius, span.max(0.0))? else {
            return Ok(_unresolved("local_helical_window_not_convex"));
        };
        let Some(area) = _patch_area_mm2(&cylindrical, u_deg, v_deg) else {
            return Ok(_unresolved("helical_control_window_unresolved"));
        };
        let flat_samples: Vec<(f64, f64, f64)> = cylindrical
            .into_iter()
            .flat_map(|row| row.into_iter())
            .collect();
        stored.push(CachedPatch {
            samples: flat_samples,
            span,
            sagitta,
            area,
        });
    }
    window_cache()
        .lock()
        .unwrap()
        .insert(geometry_key, stored.clone());
    Ok(_certify_windows(&stored, signed_lead_mm))
}

// py: lathe_cam/helical_contact.py::_face_poles @ 2686101032c2
pub fn _face_poles(face: &TopoDS_Face) -> ScResult<FacePoleInfo> {
    let surface =
        BRepAdaptor_Surface::new(face).map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let kind = surface.GetType();
    if kind == GeomAbs_Cylinder {
        let cylinder = surface
            .Cylinder()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let center = cylinder.Location();
        let direction = cylinder.Axis().Direction();
        return Ok(FacePoleInfo::Cylinder {
            radius: cylinder.Radius(),
            origin: [center.X(), center.Y(), center.Z()],
            direction: [direction.X(), direction.Y(), direction.Z()],
        });
    }
    if kind == GeomAbs_Plane {
        let plane = surface
            .Plane()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let loc = plane.Location();
        let dir = plane.Axis().Direction();
        return Ok(FacePoleInfo::Plane {
            origin: [loc.X(), loc.Y(), loc.Z()],
            normal: [dir.X(), dir.Y(), dir.Z()],
        });
    }
    if kind != GeomAbs_BSplineSurface {
        return Ok(FacePoleInfo::Unsupported);
    }
    let spline = surface
        .BSpline()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let nu = spline.NbUPoles();
    let nv = spline.NbVPoles();
    let mut poles: Vec<Vec<([f64; 3], f64)>> = Vec::with_capacity(nu as usize);
    for u in 1..=nu {
        let mut row: Vec<([f64; 3], f64)> = Vec::with_capacity(nv as usize);
        for v in 1..=nv {
            let pole = spline
                .Pole(u, v)
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            let weight = spline
                .Weight(u, v)
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            row.push(([pole.X(), pole.Y(), pole.Z()], weight));
        }
        poles.push(row);
    }
    let mut u_knots = Vec::new();
    for index in 1..=spline.NbUKnots() {
        let k = spline
            .UKnot(index)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let m = spline
            .UMultiplicity(index)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        for _ in 0..m {
            u_knots.push(k);
        }
    }
    let mut v_knots = Vec::new();
    for index in 1..=spline.NbVKnots() {
        let k = spline
            .VKnot(index)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let m = spline
            .VMultiplicity(index)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        for _ in 0..m {
            v_knots.push(k);
        }
    }
    Ok(FacePoleInfo::BSpline {
        poles,
        u_degree: i64::from(spline.UDegree()),
        v_degree: i64::from(spline.VDegree()),
        u_knots,
        v_knots,
    })
}

fn vec3_from_opt(v: Option<&Value>) -> Option<[f64; 3]> {
    let arr = v?.as_array()?;
    if arr.len() != 3 {
        return None;
    }
    Some([arr[0].as_f64()?, arr[1].as_f64()?, arr[2].as_f64()?])
}

fn elements_to_value(elements: &JsonMap<String, Value>) -> Value {
    Value::Object(elements.clone())
}

// py: lathe_cam/helical_contact.py::bound_imported_screw @ ee386818a7b2
pub fn bound_imported_screw(
    geometry: &StepGeometry,
    screw: &JsonMap<String, Value>,
) -> ScResult<JsonMap<String, Value>> {
    // Bound the screw's own faces. Cutter dimensions are not an input.
    let lead = screw.get("signed_lead_mm").and_then(Value::as_f64);
    let origin = vec3_from_opt(screw.get("axis_origin"));
    let axis = vec3_from_opt(screw.get("axis_direction"));
    let (Some(origin), Some(axis), Some(lead)) = (origin, axis, lead) else {
        let mut out = JsonMap::new();
        out.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        out.insert("exact_contact".to_string(), Value::Bool(false));
        out.insert("continuous_error_bound_mm".to_string(), Value::Null);
        out.insert("possible_volume_mm3".to_string(), Value::Null);
        out.insert(
            "reason".to_string(),
            Value::String("helical_frame_or_lead_unresolved".to_string()),
        );
        out.insert("elements".to_string(), Value::Object(JsonMap::new()));
        return Ok(out);
    };
    if !lead.is_finite() || lead == 0.0 {
        let mut out = JsonMap::new();
        out.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        out.insert("exact_contact".to_string(), Value::Bool(false));
        out.insert("continuous_error_bound_mm".to_string(), Value::Null);
        out.insert("possible_volume_mm3".to_string(), Value::Null);
        out.insert(
            "reason".to_string(),
            Value::String("helical_frame_or_lead_unresolved".to_string()),
        );
        out.insert("elements".to_string(), Value::Object(JsonMap::new()));
        return Ok(out);
    }

    let radial = if axis[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let shape = geometry
        .shape_ref()
        .ok_or_else(|| ScError::ValueError("geometry shape missing".to_string()))?;
    let mut faces = TopTools_IndexedMapOfShape::new();
    topexp::MapShapes(shape, TopAbs_FACE, &mut faces)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;

    let mut elements = JsonMap::new();
    for k in [
        "root",
        "flank_positive",
        "flank_negative",
        "crest",
        "entry",
        "exit",
    ] {
        elements.insert(k.to_string(), Value::Null);
    }
    let mut face_bounds: Vec<JsonMap<String, Value>> = Vec::new();
    let face_ids: Vec<i64> = screw
        .get("face_ids")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(Value::as_i64).collect())
        .unwrap_or_default();

    let unresolved_with =
        |reason: &str, elements: &JsonMap<String, Value>| -> JsonMap<String, Value> {
            let mut out = JsonMap::new();
            out.insert(
                "status".to_string(),
                Value::String("unresolved".to_string()),
            );
            out.insert("exact_contact".to_string(), Value::Bool(false));
            out.insert("continuous_error_bound_mm".to_string(), Value::Null);
            out.insert("possible_volume_mm3".to_string(), Value::Null);
            out.insert("reason".to_string(), Value::String(reason.to_string()));
            out.insert("elements".to_string(), elements_to_value(elements));
            out
        };

    for fid in face_ids {
        if fid < 0 || fid >= i64::from(faces.Size()) {
            return Ok(unresolved_with(
                "helical_face_identity_unresolved",
                &elements,
            ));
        }
        let face_shape = faces
            .FindKey((fid + 1) as i32)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let face =
            topods::Face(&face_shape).map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let info = _face_poles(&face)?;
        match info {
            FacePoleInfo::Plane {
                origin: plane_origin,
                normal,
            } => {
                let n = _unit(normal)?;
                let direction = _unit(axis)?;
                let alignment =
                    (n[0] * direction[0] + n[1] * direction[1] + n[2] * direction[2]).abs();
                if alignment <= 0.99 {
                    return Ok(unresolved_with("thread_end_plane_unresolved", &elements));
                }
                let z = (plane_origin[0] - origin[0]) * direction[0]
                    + (plane_origin[1] - origin[1]) * direction[1]
                    + (plane_origin[2] - origin[2]) * direction[2];
                let z_min = screw.get("z_min_mm").and_then(Value::as_f64).unwrap_or(z);
                let z_max = screw.get("z_max_mm").and_then(Value::as_f64).unwrap_or(z);
                let slot = if z <= (z_min + z_max) / 2.0 {
                    "entry"
                } else {
                    "exit"
                };
                let mut entry = JsonMap::new();
                entry.insert("status".to_string(), Value::String("accepted".to_string()));
                entry.insert("exact_contact".to_string(), Value::Bool(true));
                entry.insert("continuous_error_bound_mm".to_string(), Value::from(0.0));
                entry.insert("possible_volume_mm3".to_string(), Value::from(0.0));
                entry.insert("within_volume_gate".to_string(), Value::Bool(true));
                entry.insert(
                    "reason".to_string(),
                    Value::String("bounded_helical_contact".to_string()),
                );
                entry.insert("z_mm".to_string(), Value::from(z));
                elements.insert(slot.to_string(), Value::Object(entry));
            }
            FacePoleInfo::Cylinder {
                radius,
                origin: cyl_origin,
                direction: cyl_dir,
            } => {
                let direction = _unit(axis)?;
                let c0 = cyl_dir[1] * direction[2] - cyl_dir[2] * direction[1];
                let c1 = cyl_dir[2] * direction[0] - cyl_dir[0] * direction[2];
                let c2 = cyl_dir[0] * direction[1] - cyl_dir[1] * direction[0];
                let tilt = (c0 * c0 + c1 * c1 + c2 * c2).sqrt();
                if tilt > 1e-8 {
                    return Ok(unresolved_with("helical_cylinder_not_coaxial", &elements));
                }
                let rel = [
                    cyl_origin[0] - origin[0],
                    cyl_origin[1] - origin[1],
                    cyl_origin[2] - origin[2],
                ];
                let along = rel[0] * direction[0] + rel[1] * direction[1] + rel[2] * direction[2];
                let rel_sq = rel[0] * rel[0] + rel[1] * rel[1] + rel[2] * rel[2];
                let offset = (rel_sq - along * along).max(0.0).sqrt();
                let (u0, u1, v0, v1) = breptools::UVBounds(&face)
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?;
                let area = (radius * (u1 - u0) * (v1 - v0)).abs();
                let volume = shell_volume_mm3(Some(area), Some(offset));
                let mut verdict = contact_status(Some(offset), volume);
                verdict.insert("continuous_error_bound_mm".to_string(), Value::from(offset));
                verdict.insert(
                    "possible_volume_mm3".to_string(),
                    volume.map(Value::from).unwrap_or(Value::Null),
                );
                verdict.insert("radius_mm".to_string(), Value::from(radius));
                let screw_r = screw
                    .get("radius_mm")
                    .and_then(Value::as_f64)
                    .unwrap_or(radius);
                let key = if radius >= screw_r { "crest" } else { "root" };
                elements.insert(key.to_string(), Value::Object(verdict.clone()));
                face_bounds.push(verdict);
            }
            FacePoleInfo::Unsupported => {
                return Ok(unresolved_with("helical_surface_unsupported", &elements));
            }
            FacePoleInfo::BSpline {
                poles,
                u_degree,
                v_degree,
                u_knots,
                v_knots,
            } => {
                let bound = bound_bspline_flank(
                    &poles, None, &u_knots, &v_knots, u_degree, v_degree, origin, axis, radial,
                    lead,
                )?;
                if bound
                    .get("continuous_error_bound_mm")
                    .and_then(Value::as_f64)
                    .is_none()
                {
                    let reason = bound
                        .get("reason")
                        .and_then(Value::as_str)
                        .unwrap_or("continuous_helical_error_bound_unknown");
                    let mut out = unresolved_with(reason, &elements);
                    out.insert(
                        "measurement_uncertainty_mm".to_string(),
                        screw.get("fit_residual_mm").cloned().unwrap_or(Value::Null),
                    );
                    return Ok(out);
                }
                let mut stored = JsonMap::new();
                for (k, v) in &bound {
                    if k != "windows" {
                        stored.insert(k.clone(), v.clone());
                    }
                }
                face_bounds.push(stored.clone());

                let raw_radii: Vec<f64> = poles
                    .iter()
                    .flat_map(|row| row.iter().map(|&(pt, _)| pt[0]))
                    .collect();
                // Radius is recovered in the screw frame, not from the raw Cartesian pole.
                let pole_pts: Vec<Vec<[f64; 3]>> = poles
                    .iter()
                    .map(|row| row.iter().map(|&(pt, _)| pt).collect())
                    .collect();
                let cylindrical = _cylindrical_rows(
                    &pole_pts,
                    origin,
                    axis,
                    radial,
                    &vec![0.0; poles.len()],
                    None,
                )?;
                let radii: Vec<f64> = match cylindrical {
                    Some(cyl) => cyl.iter().flat_map(|row| row.iter().map(|s| s.0)).collect(),
                    None => raw_radii,
                };
                let slope = bound["radial_slope"].as_f64().unwrap_or(0.0);
                let mut key = if slope.abs() < 1e-6 {
                    "crest"
                } else if slope > 0.0 {
                    "flank_positive"
                } else {
                    "flank_negative"
                };
                let max_r = radii.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                let min_r = radii.iter().copied().fold(f64::INFINITY, f64::min);
                if max_r - min_r <= 1e-6 {
                    let mean_r = radii.iter().sum::<f64>() / (radii.len() as f64);
                    let screw_r = screw
                        .get("radius_mm")
                        .and_then(Value::as_f64)
                        .unwrap_or(0.0);
                    key = if mean_r >= screw_r { "crest" } else { "root" };
                }
                elements.insert(key.to_string(), Value::Object(stored));
            }
        }
    }

    if face_bounds.is_empty() {
        return Ok(unresolved_with(
            "helical_face_identity_unresolved",
            &elements,
        ));
    }
    let required = [
        "root",
        "flank_positive",
        "flank_negative",
        "crest",
        "entry",
        "exit",
    ];
    let missing: Vec<&str> = required
        .iter()
        .copied()
        .filter(|&name| {
            elements
                .get(name)
                .and_then(Value::as_object)
                .and_then(|m| m.get("status"))
                .and_then(Value::as_str)
                != Some("accepted")
        })
        .collect();
    let error = face_bounds
        .iter()
        .filter_map(|item| {
            item.get("continuous_error_bound_mm")
                .and_then(Value::as_f64)
        })
        .fold(f64::NEG_INFINITY, f64::max);
    let volume: f64 = face_bounds
        .iter()
        .filter_map(|item| item.get("possible_volume_mm3").and_then(Value::as_f64))
        .sum();
    let verdict = contact_status(Some(error), Some(volume));
    let within_gate = verdict
        .get("within_volume_gate")
        .and_then(Value::as_bool)
        .unwrap_or(false);
    let mut common = verdict;
    common.insert("continuous_error_bound_mm".to_string(), Value::from(error));
    common.insert("possible_volume_mm3".to_string(), Value::from(volume));
    common.insert("elements".to_string(), Value::Object(elements));
    common.insert("signed_lead_mm".to_string(), Value::from(lead));
    common.insert(
        "handedness".to_string(),
        Value::String(if lead > 0.0 { "right" } else { "left" }.to_string()),
    );
    common.insert(
        "phase_z_mm".to_string(),
        screw.get("z_min_mm").cloned().unwrap_or(Value::Null),
    );
    common.insert(
        "measurement_uncertainty_mm".to_string(),
        screw.get("fit_residual_mm").cloned().unwrap_or(Value::Null),
    );
    if !within_gate {
        return Ok(common);
    }
    if !missing.is_empty() {
        common.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        common.insert("exact_contact".to_string(), Value::Bool(false));
        common.insert("within_volume_gate".to_string(), Value::Bool(false));
        common.insert(
            "reason".to_string(),
            Value::String(format!(
                "helical_element_bound_missing:{}",
                missing.join(",")
            )),
        );
        return Ok(common);
    }
    Ok(common)
}
