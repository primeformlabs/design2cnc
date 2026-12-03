//! Continuous radial half-space proof for intended coaxial cylinder contact.
//!
//! Every other original face must retain the ordinary interpolation-error margin.
//! No target subtraction, relaxed gouge threshold, or sampled-contact approval.
//! Unsupported flank contact fails closed.
//! Ported 1:1 from `lathe_cam/intended_contact.py`.

use std::collections::BTreeSet;
use std::f64::consts::PI;

use sc_occ::gp::gp_Pnt;
use sc_occ::BRep::BRep_Tool;
use sc_occ::BRepAdaptor::{BRepAdaptor_Curve, BRepAdaptor_Surface};
use sc_occ::BRepCheck::BRepCheck_Analyzer;
use sc_occ::BRepOffsetAPI::BRepOffsetAPI_ThruSections;
use sc_occ::GeomAbs::{
    GeomAbs_BSplineCurve, GeomAbs_BSplineSurface, GeomAbs_BezierCurve, GeomAbs_Circle,
    GeomAbs_Cylinder, GeomAbs_Ellipse, GeomAbs_Line, GeomAbs_Plane, GeomAbs_Sphere,
};
use sc_occ::TopAbs::{TopAbs_EDGE, TopAbs_FACE, TopAbs_Orientation, TopAbs_VERTEX};
use sc_occ::TopExp::TopExp_Explorer;
use sc_occ::TopoDS::{topods, TopoDS_Edge, TopoDS_Face, TopoDS_Shape};
use sc_py::{py_format, py_round, JsonMap, PyFloat, PyFormatValue, ScError, ScResult, Value};

use crate::intermediate::{_bounds, _cylinder};
use crate::thread_sweep::{
    _boolean, _cut, _subdivisions, common_volume, distance, screw_sweep, sweep_error_bound, wire,
};
use crate::volume_check::{
    boolean_op, diagnostics_bounded, shape_is_empty, BooleanOpResult, VolumeUnresolved,
    ACCEPTANCE_MM3, CONSTRUCTION_HARMLESS_ALERTS,
};

pub const ASSOCIATION_SEMANTICS: &str = "radial-association/v3-contact-certificate";

fn fmt_g(val: f64) -> String {
    py_format("g", PyFormatValue::Float(val)).unwrap_or_else(|_| format!("{val}"))
}

fn fmt_12g(val: f64) -> String {
    py_format(".12g", PyFormatValue::Float(val)).unwrap_or_else(|_| format!("{val}"))
}

fn value_truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().is_some_and(|x| x != 0.0),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    }
}

// py: lathe_cam/intended_contact.py::smooth_distance_proxy @ 8e9e0200941c
pub fn smooth_distance_proxy(
    polygon: &[(f64, f64)],
    endpoints: [[f64; 3]; 2],
    step_deg: f64,
    precision: f64,
) -> ScResult<(TopoDS_Shape, f64)> {
    // Low-face OCC section approximation with an explicit precision criterion.
    let count = _subdivisions(endpoints[1][2] - endpoints[0][2], step_deg)?;
    let mut loft = BRepOffsetAPI_ThruSections::new(true, false, precision);
    loft.CheckCompatibility(false);
    for i in 0..=count {
        let t = (i as f64) / (count as f64);
        let z = endpoints[0][0] + t * (endpoints[1][0] - endpoints[0][0]);
        let r = endpoints[0][1] + t * (endpoints[1][1] - endpoints[0][1]);
        let angle = endpoints[0][2] + t * (endpoints[1][2] - endpoints[0][2]);
        let theta = angle.to_radians();
        let pts: Vec<[f64; 3]> = polygon
            .iter()
            .map(|&(dz, dr)| [(r + dr) * theta.cos(), (r + dr) * theta.sin(), z + dz])
            .collect();
        let w = wire(&pts)?;
        loft.AddWire(&w)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    }
    loft.Build()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    if !loft.IsDone() {
        return Err(ScError::ValueError(
            "Smooth contact-distance proxy failed".to_string(),
        ));
    }
    let shape = loft
        .Shape()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    if !BRepCheck_Analyzer::new(&shape)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?
        .IsValid()
    {
        return Err(ScError::ValueError(
            "Smooth contact-distance proxy failed".to_string(),
        ));
    }
    Ok((shape, precision))
}

// py: lathe_cam/intended_contact.py::certify @ f72ed3ad32c7
#[allow(clippy::too_many_arguments)]
pub fn certify(
    original: &TopoDS_Shape,
    cutter: &TopoDS_Shape,
    polygon: &[(f64, f64)],
    endpoints: [[f64; 3]; 2],
    error_bound: f64,
    profile_error: f64,
    volume_tol: f64,
    mut progress: Option<&mut dyn FnMut(&str)>,
    distance_proxy: Option<&TopoDS_Shape>,
    distance_proxy_error: f64,
) -> ScResult<JsonMap<String, Value>> {
    let radii: Vec<f64> = endpoints
        .iter()
        .flat_map(|p| polygon.iter().map(move |&(_z, r)| p[1] + r))
        .collect();
    let mut proof = JsonMap::new();
    proof.insert("ok".to_string(), Value::Bool(false));
    proof.insert(
        "method".to_string(),
        Value::String("continuous coaxial cylinder half-space / other-face separation".to_string()),
    );
    proof.insert("contact_faces".to_string(), Value::Array(Vec::new()));
    proof.insert(
        "radially_separated_faces".to_string(),
        Value::Array(Vec::new()),
    );
    proof.insert("box_separated_faces".to_string(), Value::Array(Vec::new()));
    proof.insert("unresolved_faces".to_string(), Value::Array(Vec::new()));
    proof.insert("error_bound_mm".to_string(), Value::from(error_bound));

    if !distance_proxy_error.is_finite()
        || distance_proxy_error < 0.0
        || (distance_proxy.is_none() && distance_proxy_error != 0.0)
    {
        return Ok(proof);
    }
    let min_radii = radii.iter().copied().fold(f64::INFINITY, f64::min);
    let max_radii = radii.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    if radii.is_empty() || min_radii <= 0.0 || !radii.iter().all(|r| r.is_finite()) {
        return Ok(proof);
    }

    let mut contact_faces: Vec<Value> = Vec::new();
    let mut radially_separated_faces: Vec<Value> = Vec::new();
    let mut box_separated_faces: Vec<Value> = Vec::new();
    let mut unresolved_faces: Vec<Value> = Vec::new();
    let mut proxy_calls: i64 = 0;

    let mut explorer = TopExp_Explorer::new(original, TopAbs_FACE)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let mut index: i64 = 0;
    let mut loss_bound = 0.0_f64;
    let cb = _bounds(cutter)?;
    let cutter_bounds = [cb.0, cb.1, cb.2, cb.3, cb.4, cb.5];
    let zs: Vec<f64> = endpoints
        .iter()
        .flat_map(|p| polygon.iter().map(move |&(z, _r)| p[0] + z))
        .collect();

    while explorer.More() {
        let cur = explorer
            .Current()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let face = topods::Face(&cur).map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let surface =
            BRepAdaptor_Surface::new(&face).map_err(|e| ScError::RuntimeError(e.to_string()))?;
        // OCC bounding boxes enclose the trimmed shapes. Their distance is a
        // conservative lower bound; only separated faces bypass exact extrema.
        // This does not approve contact or discard any face within sweep error.
        let fb = _bounds(&face)?;
        let face_bounds = [fb.0, fb.1, fb.2, fb.3, fb.4, fb.5];
        let mut gap_sq = 0.0_f64;
        for i in 0..3 {
            let d = (0.0_f64)
                .max(face_bounds[i] - cutter_bounds[i + 3])
                .max(cutter_bounds[i] - face_bounds[i + 3]);
            gap_sq += d * d;
        }
        let gap = gap_sq.sqrt();
        if gap > error_bound + 1e-7 {
            let mut row = JsonMap::new();
            row.insert("face_id".to_string(), Value::from(index));
            row.insert(
                "clearance_lower_bound_mm".to_string(),
                Value::from(gap - 1e-7),
            );
            box_separated_faces.push(Value::Object(row));
            explorer.Next();
            index += 1;
            continue;
        }

        let mut separated = false;
        let surf_type = surface.GetType();
        if surf_type == GeomAbs_BSplineSurface {
            // Positive rational B-spline bases form a convex combination of
            // poles. The largest pole radius therefore encloses the complete
            // surface, including unsampled points and trimmed boundaries.
            let spline = surface
                .BSpline()
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let nu = spline.NbUPoles();
            let nv = spline.NbVPoles();
            let mut weights_ok = true;
            let mut upper = f64::NEG_INFINITY;
            for u in 1..=nu {
                for v in 1..=nv {
                    let w = spline
                        .Weight(u, v)
                        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                    if !w.is_finite() || w <= 0.0 {
                        weights_ok = false;
                        break;
                    }
                    let p = spline
                        .Pole(u, v)
                        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                    upper = upper.max(sc_py::py_hypot(p.X(), p.Y()));
                }
                if !weights_ok {
                    break;
                }
            }
            if weights_ok && upper.is_finite() && min_radii - profile_error > upper + 1e-7 {
                separated = true;
                let mut row = JsonMap::new();
                row.insert("face_id".to_string(), Value::from(index));
                row.insert("radial_upper_bound_mm".to_string(), Value::from(upper));
                radially_separated_faces.push(Value::Object(row));
            }
        }
        if surf_type == GeomAbs_Cylinder {
            let cylinder = surface
                .Cylinder()
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let axis = cylinder.Axis();
            // Bound imported-frame floating-point displacement analytically.
            // Its possible loss consumes the unchanged volume budget; it is
            // never hidden in a larger clearance/contact tolerance.
            let adir = axis.Direction();
            let tilt = sc_py::py_hypot(adir.X(), adir.Y());
            if tilt < 1e-12 {
                let radius = cylinder.Radius();
                let aloc = axis.Location();
                let max_dz = zs
                    .iter()
                    .map(|&z| (z - aloc.Z()).abs())
                    .fold(0.0_f64, f64::max);
                let offset =
                    sc_py::py_hypot(aloc.X(), aloc.Y()) + tilt * sc_py::py_hypot(max_radii, max_dz);
                // Radial intervals give a conservative lower distance bound
                // for coaxial cylinders regardless of their trimmed edges.
                // Include the complete ruled-sweep error in the cutter interval;
                // only a gap still larger than that error bypasses OCC extrema.
                let cutter_interval = (
                    (0.0_f64).max(min_radii - profile_error - error_bound),
                    max_radii + profile_error + error_bound,
                );
                let cylinder_interval = ((0.0_f64).max(radius - offset), radius + offset);
                let radial_gap = (0.0_f64)
                    .max(cutter_interval.0 - cylinder_interval.1)
                    .max(cylinder_interval.0 - cutter_interval.1);
                if radial_gap > error_bound + 1e-7 {
                    separated = true;
                    let mut row = JsonMap::new();
                    row.insert("face_id".to_string(), Value::from(index));
                    row.insert(
                        "radial_clearance_lower_bound_mm".to_string(),
                        Value::from(radial_gap),
                    );
                    radially_separated_faces.push(Value::Object(row));
                }
                let mut intrusion = f64::INFINITY;
                if !separated && face.Orientation() == TopAbs_Orientation::TopAbs_FORWARD {
                    intrusion = (0.0_f64).max(radius - (min_radii - profile_error - offset));
                } else if !separated && face.Orientation() == TopAbs_Orientation::TopAbs_REVERSED {
                    intrusion = (0.0_f64).max(max_radii + profile_error + offset - radius);
                }
                // A full cylindrical shell bounds loss even at trimmed edges.
                let bounds = _bounds(&face)?;
                let shell_loss = if !separated && intrusion.is_finite() {
                    2.0 * PI
                        * (radius + intrusion)
                        * intrusion
                        * (bounds.5 - bounds.2 + 2.0 * offset)
                } else {
                    f64::INFINITY
                };
                let contact_bounded = !separated && loss_bound + shell_loss <= volume_tol;
                if contact_bounded {
                    separated = true;
                    loss_bound += shell_loss;
                    let mut row = JsonMap::new();
                    row.insert("face_id".to_string(), Value::from(index));
                    row.insert("radius_mm".to_string(), Value::from(radius));
                    row.insert(
                        "radial_range_mm".to_string(),
                        Value::Array(vec![Value::from(min_radii), Value::from(max_radii)]),
                    );
                    row.insert(
                        "possible_loss_bound_mm3".to_string(),
                        Value::from(shell_loss),
                    );
                    contact_faces.push(Value::Object(row));
                }
            }
        }
        if !separated {
            if let Some(cb) = progress.as_mut() {
                cb(&format!(
                    "Intended contact: distance to target face {index} ({}) started",
                    surf_type as i32
                ));
            }
            let source = distance_proxy.unwrap_or(cutter);
            let raw_dist = distance(source, &face, None, None, None)?;
            let clearance = (0.0_f64).max(raw_dist - distance_proxy_error);
            if distance_proxy.is_some() {
                proxy_calls += 1;
                proof.insert(
                    "smooth_proxy_distance_calls".to_string(),
                    Value::from(proxy_calls),
                );
                proof.insert(
                    "smooth_proxy_error_mm".to_string(),
                    Value::from(distance_proxy_error),
                );
            }
            if let Some(cb) = progress.as_mut() {
                cb(&format!(
                    "Intended contact: target face {index} clearance {} mm",
                    fmt_12g(clearance)
                ));
            }
            if clearance <= error_bound {
                let mut row = JsonMap::new();
                row.insert("face_id".to_string(), Value::from(index));
                row.insert("clearance_mm".to_string(), Value::from(clearance));
                unresolved_faces.push(Value::Object(row));
            }
        }
        explorer.Next();
        index += 1;
    }

    let ok = !contact_faces.is_empty() && unresolved_faces.is_empty();
    proof.insert("contact_faces".to_string(), Value::Array(contact_faces));
    proof.insert(
        "radially_separated_faces".to_string(),
        Value::Array(radially_separated_faces),
    );
    proof.insert(
        "box_separated_faces".to_string(),
        Value::Array(box_separated_faces),
    );
    proof.insert(
        "unresolved_faces".to_string(),
        Value::Array(unresolved_faces),
    );
    proof.insert(
        "possible_loss_bound_mm3".to_string(),
        Value::from(loss_bound),
    );
    proof.insert("volume_limit_mm3".to_string(), Value::from(volume_tol));
    proof.insert("ok".to_string(), Value::Bool(ok));
    Ok(proof)
}

// py: lathe_cam/intended_contact.py::refine @ 0b652a6ac687
#[allow(clippy::too_many_arguments)]
pub fn refine(
    original: &TopoDS_Shape,
    polygon: &[(f64, f64)],
    endpoints: [[f64; 3]; 2],
    mut angular_step: f64,
    profile_error: f64,
    volume_tol: f64,
    fixtures: &[TopoDS_Shape],
    mut progress: Option<&mut dyn FnMut(&str)>,
) -> ScResult<(Option<TopoDS_Shape>, JsonMap<String, Value>)> {
    // Refine only a failed contact segment; every new sweep is rechecked.
    let mut attempts: Vec<Value> = Vec::new();
    // Contact candidates usually need two halvings before the ruled-chord error
    // is below a real flank clearance. Construct that conservative subdivision
    // directly; only the final candidate needs an expensive face certificate.
    angular_step /= 2.0;
    for _ in 0..4 {
        angular_step /= 2.0;
        if let Some(cb) = progress.as_mut() {
            cb(&format!(
                "Refining intended contact at {} degrees",
                fmt_g(angular_step)
            ));
        }
        let mut bound =
            sweep_error_bound(polygon, endpoints[0], endpoints[1], angular_step)? + profile_error;
        let cutter = screw_sweep(polygon, endpoints[0], endpoints[1], angular_step, None)?;
        // The holder is unchanged; cutter fixture clearance must be rechecked.
        let mut fix_failed = false;
        for f in fixtures {
            if common_volume(&cutter, f)? > volume_tol
                || distance(&cutter, f, None, None, None)? <= bound
            {
                fix_failed = true;
                break;
            }
        }
        if fix_failed {
            let mut out = JsonMap::new();
            out.insert("ok".to_string(), Value::Bool(false));
            out.insert(
                "reason".to_string(),
                Value::String("Refined cutter fixture clearance failed".to_string()),
            );
            out.insert("attempts".to_string(), Value::Array(attempts));
            return Ok((None, out));
        }
        let (proxy, proxy_error) = smooth_distance_proxy(polygon, endpoints, angular_step, 1e-7)?;
        bound += proxy_error;
        let proof = certify(
            original,
            &cutter,
            polygon,
            endpoints,
            bound,
            profile_error,
            volume_tol,
            progress
                .as_mut()
                .map(|cb| &mut **cb as &mut dyn FnMut(&str)),
            Some(&proxy),
            proxy_error,
        )?;
        let mut att = JsonMap::new();
        att.insert("angular_step_deg".to_string(), Value::from(angular_step));
        att.insert("proof".to_string(), Value::Object(proof.clone()));
        attempts.push(Value::Object(att));
        if proof.get("ok").and_then(Value::as_bool).unwrap_or(false) {
            let mut out = JsonMap::new();
            out.insert("ok".to_string(), Value::Bool(true));
            out.insert("angular_step_deg".to_string(), Value::from(angular_step));
            out.insert("error_bound_mm".to_string(), Value::from(bound));
            out.insert(
                "stock_model".to_string(),
                Value::String(
                    "OCC smooth section loft at declared approximation precision".to_string(),
                ),
            );
            out.insert("proof".to_string(), Value::Object(proof));
            out.insert("attempts".to_string(), Value::Array(attempts));
            return Ok((Some(proxy), out));
        }
        // Exact contact on an unsupported surface cannot be cured by rounding.
        let exact_hit = proof
            .get("unresolved_faces")
            .and_then(Value::as_array)
            .is_some_and(|faces| {
                faces.iter().any(|f| {
                    f.as_object()
                        .and_then(|m| m.get("clearance_mm"))
                        .and_then(Value::as_f64)
                        .is_some_and(|c| c <= 1e-12)
                })
            });
        if exact_hit {
            break;
        }
    }
    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(false));
    out.insert(
        "reason".to_string(),
        Value::String("Unsupported contact or unresolved continuous clearance".to_string()),
    );
    out.insert("attempts".to_string(), Value::Array(attempts));
    Ok((None, out))
}

// py: lathe_cam/intended_contact.py::_radial_annulus @ aec09a4111f6
pub fn _radial_annulus(
    polygon: &[(f64, f64)],
    endpoints: [[f64; 3]; 2],
    radial_padding_mm: f64,
) -> ScResult<TopoDS_Shape> {
    let mut r_min = f64::INFINITY;
    let mut r_max = f64::NEG_INFINITY;
    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    for p in endpoints {
        for &(z, r) in polygon {
            let rv = p[1] + r;
            let zv = p[0] + z;
            r_min = r_min.min(rv);
            r_max = r_max.max(rv);
            z_min = z_min.min(zv);
            z_max = z_max.max(zv);
        }
    }
    let pad = (0.0_f64).max(radial_padding_mm);
    _cut(
        &_cylinder(r_max + pad, z_min - 1.0, z_max + 1.0)?,
        &_cylinder((0.0_f64).max(r_min - pad), z_min - 2.0, z_max + 2.0)?,
    )
}

// py: lathe_cam/intended_contact.py::radial_model @ 2d0a43d4298b
pub fn radial_model(
    cutter: &TopoDS_Shape,
    polygon: &[(f64, f64)],
    endpoints: [[f64; 3]; 2],
    radial_padding_mm: f64,
) -> ScResult<TopoDS_Shape> {
    // Remove chord artifacts outside the TOOL's exact continuous radial bounds.
    // This is a bounded nominal sweep, not an exact helicoidal solid. The original
    // loft still supplies all continuous-clearance proofs. Final stock comparison
    // exposes residual model material; no STEP geometry participates in this cut.
    let ann = _radial_annulus(polygon, endpoints, radial_padding_mm)?;
    _boolean("common", cutter, &ann)
}

// py: lathe_cam/intended_contact.py::radial_removal_model @ 52922e24b1e1
pub fn radial_removal_model(
    cutter: &TopoDS_Shape,
    polygon: &[(f64, f64)],
    endpoints: [[f64; 3]; 2],
    error_bound_mm: f64,
) -> ScResult<TopoDS_Shape> {
    // Nominal stock removal expanded by the proved segment error bound.
    // Clearance and gouge limits stay on the unexpanded nominal model; only the
    // executable removal volume grows to cover chord undershoot inside the band.
    radial_model(cutter, polygon, endpoints, error_bound_mm)
}

// py: lathe_cam/intended_contact.py::_annulus_band @ 731fcb5b82ae
pub fn _annulus_band(
    polygon: &[(f64, f64)],
    endpoints: [[f64; 3]; 2],
    radial_padding_mm: f64,
) -> (f64, f64, f64, f64) {
    let pad = (0.0_f64).max(radial_padding_mm);
    let mut r_min = f64::INFINITY;
    let mut r_max = f64::NEG_INFINITY;
    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    for p in endpoints {
        for &(z, r) in polygon {
            let rv = p[1] + r;
            let zv = p[0] + z;
            r_min = r_min.min(rv);
            r_max = r_max.max(rv);
            z_min = z_min.min(zv);
            z_max = z_max.max(zv);
        }
    }
    (
        (0.0_f64).max(r_min - pad),
        r_max + pad,
        z_min - 1.0,
        z_max + 1.0,
    )
}

// py: lathe_cam/intended_contact.py::_vertex_points @ 252aa1de6bb6
pub fn _vertex_points(shape: &TopoDS_Shape, limit: usize) -> ScResult<Vec<(f64, f64, f64)>> {
    if shape_is_empty(Some(shape))? {
        return Ok(Vec::new());
    }
    let mut rows: Vec<(f64, f64, f64)> = Vec::new();
    let mut seen: BTreeSet<(PyFloat, PyFloat, PyFloat)> = BTreeSet::new();
    let mut exp = TopExp_Explorer::new(shape, TopAbs_VERTEX)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    while exp.More() && rows.len() < limit {
        let cur = exp
            .Current()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let v = topods::Vertex(&cur).map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let p = BRep_Tool::Pnt(&v).map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let key = (
            PyFloat(py_round(p.X(), 9)),
            PyFloat(py_round(p.Y(), 9)),
            PyFloat(py_round(p.Z(), 9)),
        );
        if seen.insert(key) {
            rows.push((p.X(), p.Y(), p.Z()));
        }
        exp.Next();
    }
    Ok(rows)
}

// py: lathe_cam/intended_contact.py::_open_band_vertex_count @ c73388061723
pub fn _open_band_vertex_count(
    shape: &TopoDS_Shape,
    r_lo: f64,
    r_hi: f64,
    z_lo: f64,
    z_hi: f64,
    eps: f64,
) -> ScResult<usize> {
    let mut count = 0usize;
    for (x, y, z) in _vertex_points(shape, 2000)? {
        let r = sc_py::py_hypot(x, y);
        if z_lo - eps <= z && z <= z_hi + eps && r_lo + eps < r && r < r_hi - eps {
            count += 1;
        }
    }
    Ok(count)
}

// py: lathe_cam/intended_contact.py::_clamp @ d079f993b2b2
pub fn _clamp(value: f64, lo: f64, hi: f64) -> f64 {
    if value < lo {
        lo
    } else if value > hi {
        hi
    } else {
        value
    }
}

// py: lathe_cam/intended_contact.py::_xy_r_extent @ be09e1da6ba6
pub fn _xy_r_extent(xmin: f64, ymin: f64, xmax: f64, ymax: f64) -> (f64, f64) {
    let mut r_max = 0.0_f64;
    for x in [xmin, xmax] {
        for y in [ymin, ymax] {
            r_max = r_max.max(sc_py::py_hypot(x, y));
        }
    }
    (
        sc_py::py_hypot(_clamp(0.0, xmin, xmax), _clamp(0.0, ymin, ymax)),
        r_max,
    )
}

// py: lathe_cam/intended_contact.py::_pnt_radius @ 467e2757d928
pub fn _pnt_radius(point: &gp_Pnt) -> f64 {
    sc_py::py_hypot(point.X(), point.Y())
}

// py: lathe_cam/intended_contact.py::_edge_r_max_upper @ c9f7ceaaf5d3
pub fn _edge_r_max_upper(edge: &TopoDS_Edge) -> ScResult<Option<f64>> {
    let curve = BRepAdaptor_Curve::new(edge).map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let kind = curve.GetType();
    if kind == GeomAbs_Line {
        let p0 = curve
            .Value(curve.FirstParameter())
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let p1 = curve
            .Value(curve.LastParameter())
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        return Ok(Some(_pnt_radius(&p0).max(_pnt_radius(&p1))));
    }
    if kind == GeomAbs_Circle {
        let circle = curve
            .Circle()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let loc = circle.Location();
        return Ok(Some(sc_py::py_hypot(loc.X(), loc.Y()) + circle.Radius()));
    }
    if kind == GeomAbs_Ellipse {
        let ellipse = curve
            .Ellipse()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let loc = ellipse.Location();
        return Ok(Some(
            sc_py::py_hypot(loc.X(), loc.Y()) + ellipse.MajorRadius().max(ellipse.MinorRadius()),
        ));
    }
    if kind == GeomAbs_BSplineCurve {
        let geom = curve
            .BSpline()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let poles = geom.NbPoles();
        if geom.IsRational() {
            for i in 1..=poles {
                let w = geom
                    .Weight(i)
                    .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                if !(w > 0.0 && w.is_finite()) {
                    return Ok(None);
                }
            }
        }
        let mut r_max = f64::NEG_INFINITY;
        for i in 1..=poles {
            let p = geom
                .Pole(i)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            r_max = r_max.max(_pnt_radius(&p));
        }
        return Ok(if r_max.is_finite() { Some(r_max) } else { None });
    }
    if kind == GeomAbs_BezierCurve {
        let geom = curve
            .Bezier()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let poles = geom.NbPoles();
        if geom.IsRational() {
            for i in 1..=poles {
                let w = geom
                    .Weight(i)
                    .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                if !(w > 0.0 && w.is_finite()) {
                    return Ok(None);
                }
            }
        }
        let mut r_max = f64::NEG_INFINITY;
        for i in 1..=poles {
            let p = geom
                .Pole(i)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            r_max = r_max.max(_pnt_radius(&p));
        }
        return Ok(if r_max.is_finite() { Some(r_max) } else { None });
    }
    Ok(None)
}

// py: lathe_cam/intended_contact.py::_face_r_max_upper @ 4bdee51631e2
pub fn _face_r_max_upper(face: &TopoDS_Face) -> ScResult<Option<f64>> {
    let surface =
        BRepAdaptor_Surface::new(face).map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let kind = surface.GetType();
    if kind == GeomAbs_Plane {
        let mut values: Vec<f64> = Vec::new();
        let mut edges = TopExp_Explorer::new(face, TopAbs_EDGE)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        while edges.More() {
            let cur = edges
                .Current()
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let edge = topods::Edge(&cur).map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let Some(bound) = _edge_r_max_upper(&edge)? else {
                return Ok(None);
            };
            values.push(bound);
            edges.Next();
        }
        return Ok(values.into_iter().reduce(f64::max));
    }
    if kind == GeomAbs_Cylinder {
        let cylinder = surface
            .Cylinder()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let axis = cylinder.Axis();
        let adir = axis.Direction();
        if sc_py::py_hypot(adir.X(), adir.Y()) >= 1e-12 {
            return Ok(None);
        }
        let loc = axis.Location();
        return Ok(Some(cylinder.Radius() + sc_py::py_hypot(loc.X(), loc.Y())));
    }
    if kind == GeomAbs_Sphere {
        let sph = surface
            .Sphere()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let loc = sph.Location();
        return Ok(Some(sc_py::py_hypot(loc.X(), loc.Y()) + sph.Radius()));
    }
    if kind == GeomAbs_BSplineSurface {
        let spline = surface
            .BSpline()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let nu = spline.NbUPoles();
        let nv = spline.NbVPoles();
        let mut r_max = f64::NEG_INFINITY;
        for u in 1..=nu {
            for v in 1..=nv {
                let w = spline
                    .Weight(u, v)
                    .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                if !w.is_finite() || w <= 0.0 {
                    return Ok(None);
                }
                let p = spline
                    .Pole(u, v)
                    .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                r_max = r_max.max(_pnt_radius(&p));
            }
        }
        return Ok(if r_max.is_finite() { Some(r_max) } else { None });
    }
    Ok(None)
}

// py: lathe_cam/intended_contact.py::_radial_enclosure @ 85c8e18998f9
pub fn _radial_enclosure(shape: &TopoDS_Shape) -> ScResult<JsonMap<String, Value>> {
    // Conservative cylindrical enclosure. Overlap with a band is not disjointness.
    // r_min_lower is the AABB-to-origin distance. r_max_upper is a face-analytic
    // bound when every face can be bounded, otherwise the AABB corner radius.
    // Vertex or mesh samples are never used as a whole-shape exclusion.
    if shape_is_empty(Some(shape))? {
        let mut out = JsonMap::new();
        out.insert("empty".to_string(), Value::Bool(true));
        out.insert("r_min_lower".to_string(), Value::Null);
        out.insert("r_max_upper".to_string(), Value::from(0.0));
        out.insert("z_min".to_string(), Value::Null);
        out.insert("z_max".to_string(), Value::Null);
        out.insert("aabb".to_string(), Value::Null);
        out.insert("analytic_r_max".to_string(), Value::Bool(true));
        return Ok(out);
    }
    let (xmin, ymin, zmin, xmax, ymax, zmax) = _bounds(shape)?;
    let (r_min, aabb_r_max) = _xy_r_extent(xmin, ymin, xmax, ymax);
    let mut analytic: Vec<f64> = Vec::new();
    let mut complete = true;
    let mut faces = TopExp_Explorer::new(shape, TopAbs_FACE)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    while faces.More() {
        let cur = faces
            .Current()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let face = topods::Face(&cur).map_err(|e| ScError::RuntimeError(e.to_string()))?;
        match _face_r_max_upper(&face)? {
            Some(bound) => analytic.push(bound),
            None => {
                complete = false;
                break;
            }
        }
        faces.Next();
    }
    let has_analytic = complete && !analytic.is_empty();
    let mut r_max = if has_analytic {
        analytic.into_iter().reduce(f64::max).unwrap_or(aabb_r_max)
    } else {
        aabb_r_max
    };
    if has_analytic {
        r_max = r_max.min(aabb_r_max);
    }
    let mut out = JsonMap::new();
    out.insert("empty".to_string(), Value::Bool(false));
    out.insert("r_min_lower".to_string(), Value::from(r_min));
    out.insert("r_max_upper".to_string(), Value::from(r_max));
    out.insert("z_min".to_string(), Value::from(zmin));
    out.insert("z_max".to_string(), Value::from(zmax));
    out.insert(
        "aabb".to_string(),
        Value::Array(vec![
            Value::from(xmin),
            Value::from(ymin),
            Value::from(zmin),
            Value::from(xmax),
            Value::from(ymax),
            Value::from(zmax),
        ]),
    );
    out.insert("analytic_r_max".to_string(), Value::Bool(has_analytic));
    Ok(out)
}

// py: lathe_cam/intended_contact.py::_open_band_disjoint_enclosure @ 62778b25cac1
pub fn _open_band_disjoint_enclosure(
    enclosure: &JsonMap<String, Value>,
    r_lo: f64,
    r_hi: f64,
    z_lo: f64,
    z_hi: f64,
    eps: f64,
) -> bool {
    // True only when the whole enclosure cannot meet the open tool band.
    if enclosure
        .get("empty")
        .and_then(Value::as_bool)
        .unwrap_or(false)
    {
        return true;
    }
    let z_min = enclosure
        .get("z_min")
        .and_then(Value::as_f64)
        .unwrap_or(f64::INFINITY);
    let z_max = enclosure
        .get("z_max")
        .and_then(Value::as_f64)
        .unwrap_or(f64::NEG_INFINITY);
    let r_min_lower = enclosure
        .get("r_min_lower")
        .and_then(Value::as_f64)
        .unwrap_or(f64::INFINITY);
    let r_max_upper = enclosure
        .get("r_max_upper")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    if z_max < z_lo - eps || z_min > z_hi + eps {
        return true;
    }
    if r_max_upper <= r_lo + eps {
        return true;
    }
    if r_min_lower >= r_hi - eps {
        return true;
    }
    false
}

// py: lathe_cam/intended_contact.py::_aabb_strictly_separated @ 52fd082dd134
pub fn _aabb_strictly_separated(a: &TopoDS_Shape, b: &TopoDS_Shape, gap: f64) -> ScResult<bool> {
    if shape_is_empty(Some(a))? || shape_is_empty(Some(b))? {
        return Ok(true);
    }
    let aa_t = _bounds(a)?;
    let bb_t = _bounds(b)?;
    let aa = [aa_t.0, aa_t.1, aa_t.2, aa_t.3, aa_t.4, aa_t.5];
    let bb = [bb_t.0, bb_t.1, bb_t.2, bb_t.3, bb_t.4, bb_t.5];
    Ok((0..3).any(|i| aa[i + 3] + gap < bb[i] || bb[i + 3] + gap < aa[i]))
}

// py: lathe_cam/intended_contact.py::_enclosures_disjoint @ e8a808e7e3eb
pub fn _enclosures_disjoint(
    a: &JsonMap<String, Value>,
    b: &JsonMap<String, Value>,
    eps: f64,
) -> bool {
    if a.get("empty").and_then(Value::as_bool).unwrap_or(false)
        || b.get("empty").and_then(Value::as_bool).unwrap_or(false)
    {
        return true;
    }
    let az_min = a
        .get("z_min")
        .and_then(Value::as_f64)
        .unwrap_or(f64::INFINITY);
    let az_max = a
        .get("z_max")
        .and_then(Value::as_f64)
        .unwrap_or(f64::NEG_INFINITY);
    let bz_min = b
        .get("z_min")
        .and_then(Value::as_f64)
        .unwrap_or(f64::INFINITY);
    let bz_max = b
        .get("z_max")
        .and_then(Value::as_f64)
        .unwrap_or(f64::NEG_INFINITY);
    if az_max < bz_min - eps || bz_max < az_min - eps {
        return true;
    }
    let ar_min = a
        .get("r_min_lower")
        .and_then(Value::as_f64)
        .unwrap_or(f64::INFINITY);
    let ar_max = a.get("r_max_upper").and_then(Value::as_f64).unwrap_or(0.0);
    let br_min = b
        .get("r_min_lower")
        .and_then(Value::as_f64)
        .unwrap_or(f64::INFINITY);
    let br_max = b.get("r_max_upper").and_then(Value::as_f64).unwrap_or(0.0);
    if ar_max <= br_min + eps || br_max <= ar_min + eps {
        return true;
    }
    false
}

// py: lathe_cam/intended_contact.py::contact_result_is_current @ caaca59a68ee
pub fn contact_result_is_current(result: Option<&Value>) -> bool {
    result
        .and_then(Value::as_object)
        .and_then(|m| m.get("contact_association_revision"))
        .and_then(Value::as_str)
        == Some(ASSOCIATION_SEMANTICS)
}

// py: lathe_cam/intended_contact.py::historical_contact_requires_revalidation @ 6c7785cf0e3a
pub fn historical_contact_requires_revalidation(result: Option<&Value>) -> bool {
    // Stored contact/removal certificates without the current association revision.
    let Some(map) = result.and_then(Value::as_object) else {
        return false;
    };
    let claimed = map.get("intended_contact_proofs").is_some_and(value_truthy)
        || map.get("contact_stock_model").is_some_and(value_truthy)
        || map
            .get("finished_thread_geometry_verified")
            .is_some_and(value_truthy);
    if !claimed {
        return false;
    }
    !contact_result_is_current(result)
}

// py: lathe_cam/intended_contact.py::label_thread_execution_revalidation @ 02ba4ee6064a
pub fn label_thread_execution_revalidation(threading: &mut Value) -> Value {
    // Keep historical artifacts; they are not current contact or removal passes.
    let Some(map) = threading.as_object_mut() else {
        return threading.clone();
    };
    map.insert(
        "status".to_string(),
        Value::String("inputs_changed".to_string()),
    );
    map.insert("simulation_eligible".to_string(), Value::Bool(false));
    map.insert("teaching_nc_eligible".to_string(), Value::Bool(false));
    map.insert("complete_part_verified".to_string(), Value::Bool(false));
    map.insert(
        "verification_revalidation_required".to_string(),
        Value::Bool(true),
    );
    map.insert(
        "contact_certificates_current".to_string(),
        Value::Bool(false),
    );
    map.insert(
        "current_contact_association_revision".to_string(),
        Value::String(ASSOCIATION_SEMANTICS.to_string()),
    );
    let issue = format!(
        "Contact approval and accepted-removal certificates require revalidation with {ASSOCIATION_SEMANTICS}. Historical artifacts are preserved and are not current passes."
    );
    if let Some(regions) = map.get_mut("regions").and_then(Value::as_array_mut) {
        for row_val in regions {
            let Some(row) = row_val.as_object_mut() else {
                continue;
            };
            row.insert(
                "status".to_string(),
                Value::String("inputs_changed".to_string()),
            );
            row.insert("simulation_eligible".to_string(), Value::Bool(false));
            row.insert("teaching_nc_eligible".to_string(), Value::Bool(false));
            row.insert("thread_finished".to_string(), Value::Bool(false));
            row.insert(
                "verification_revalidation_required".to_string(),
                Value::Bool(true),
            );
            row.insert(
                "contact_certificates_current".to_string(),
                Value::Bool(false),
            );
            let issues_entry = row
                .entry("issues".to_string())
                .or_insert_with(|| Value::Array(Vec::new()));
            if let Some(arr) = issues_entry.as_array_mut() {
                let issue_val = Value::String(issue.clone());
                if !arr.contains(&issue_val) {
                    arr.push(issue_val);
                }
            }
            if let Some(replay) = row.get_mut("replay").and_then(Value::as_object_mut) {
                replay.insert(
                    "contact_certificates_current".to_string(),
                    Value::Bool(false),
                );
                replay.insert(
                    "verification_revalidation_required".to_string(),
                    Value::Bool(true),
                );
            }
            if let Some(finishing) = row.get_mut("finishing").and_then(Value::as_object_mut) {
                finishing.insert(
                    "contact_certificates_current".to_string(),
                    Value::Bool(false),
                );
                finishing.insert(
                    "verification_revalidation_required".to_string(),
                    Value::Bool(true),
                );
                if let Some(freplay) = finishing.get_mut("replay").and_then(Value::as_object_mut) {
                    freplay.insert(
                        "contact_certificates_current".to_string(),
                        Value::Bool(false),
                    );
                    freplay.insert(
                        "verification_revalidation_required".to_string(),
                        Value::Bool(true),
                    );
                }
            }
        }
    }
    threading.clone()
}

// py: lathe_cam/intended_contact.py::_resolved_common @ 233a2327c894
pub fn _resolved_common(
    a: &TopoDS_Shape,
    b: &TopoDS_Shape,
    label: &str,
) -> Result<(Option<TopoDS_Shape>, f64, BooleanOpResult), VolumeUnresolved> {
    // Common Boolean that never turns an unresolved or invalid result into 0.
    let op = boolean_op(
        "common",
        a,
        &[b],
        true,
        true,
        Some(CONSTRUCTION_HARMLESS_ALERTS),
    )
    .map_err(|e| VolumeUnresolved::__init__(e.message().to_string(), None, None, None))?;
    if op.status != "resolved" {
        let reasons = if op.reasons.is_empty() {
            vec!["unresolved".to_string()]
        } else {
            op.reasons.clone()
        };
        let msg = format!("Thread {label} unresolved: {}", reasons.join(", "));
        return Err(VolumeUnresolved::__init__(
            msg,
            Some(reasons),
            Some(op.alerts.clone()),
            op.volume.clone(),
        ));
    }
    let Some(shape) = op.shape.clone() else {
        return Ok((None, 0.0, op));
    };
    let is_empty = shape_is_empty(Some(&shape))
        .map_err(|e| VolumeUnresolved::__init__(e.message().to_string(), None, None, None))?;
    if is_empty {
        return Ok((None, 0.0, op));
    }
    let volume = op.volume.clone().unwrap_or_default();
    let Some(mm3) = volume.get("abs_mm3").and_then(Value::as_f64) else {
        let reasons: Vec<String> = volume
            .get("reasons")
            .and_then(Value::as_array)
            .map(|a| {
                a.iter()
                    .filter_map(|v| v.as_str().map(ToString::to_string))
                    .collect()
            })
            .filter(|v: &Vec<String>| !v.is_empty())
            .unwrap_or_else(|| vec!["volume_unavailable".to_string()]);
        return Err(VolumeUnresolved::__init__(
            format!("Thread {label} volume unavailable"),
            Some(reasons),
            Some(op.alerts.clone()),
            Some(volume),
        ));
    };
    if mm3 <= ACCEPTANCE_MM3 {
        return Ok((Some(shape), 0.0, op));
    }
    Ok((Some(shape), mm3, op))
}

// py: lathe_cam/intended_contact.py::radial_association @ 0ac1e5ef336d
pub fn radial_association(
    original: &TopoDS_Shape,
    cutter: &TopoDS_Shape,
    polygon: &[(f64, f64)],
    endpoints: [[f64; 3]; 2],
    contact_certificate: Option<&JsonMap<String, Value>>,
    volume_tol: f64,
) -> Result<JsonMap<String, Value>, VolumeUnresolved> {
    let (r_lo, r_hi, z_lo, z_hi) = _annulus_band(polygon, endpoints, 0.0);
    let mut band = JsonMap::new();
    band.insert("r_lo_mm".to_string(), Value::from(r_lo));
    band.insert("r_hi_mm".to_string(), Value::from(r_hi));
    band.insert("z_lo_mm".to_string(), Value::from(z_lo));
    band.insert("z_hi_mm".to_string(), Value::from(z_hi));

    let annulus = _radial_annulus(polygon, endpoints, 0.0)
        .map_err(|e| VolumeUnresolved::__init__(e.message().to_string(), None, None, None))?;
    let (target_opt, target_mm3, _a1) = _resolved_common(original, &annulus, "original_annulus")?;
    if target_opt.is_none() || target_mm3 <= ACCEPTANCE_MM3 {
        let original_enc = _radial_enclosure(original)
            .map_err(|e| VolumeUnresolved::__init__(e.message().to_string(), None, None, None))?;
        if _open_band_disjoint_enclosure(&original_enc, r_lo, r_hi, z_lo, z_hi, 1e-9) {
            let mut operands = JsonMap::new();
            operands.insert("original_annulus_mm3".to_string(), Value::from(0.0));
            let mut out = JsonMap::new();
            out.insert("status".to_string(), Value::String("resolved".to_string()));
            out.insert("mm3".to_string(), Value::from(0.0));
            out.insert("order".to_string(), Value::String("A".to_string()));
            out.insert(
                "evidence".to_string(),
                Value::String("original_does_not_occupy_open_tool_band".to_string()),
            );
            out.insert(
                "association_semantics".to_string(),
                Value::String(ASSOCIATION_SEMANTICS.to_string()),
            );
            out.insert("band".to_string(), Value::Object(band));
            out.insert("operands".to_string(), Value::Object(operands));
            return Ok(out);
        }
        let in_band = _open_band_vertex_count(original, r_lo, r_hi, z_lo, z_hi, 1e-9)
            .map_err(|e| VolumeUnresolved::__init__(e.message().to_string(), None, None, None))?;
        let reason = if in_band > 0 {
            "original_annulus_empty_with_open_band_vertices"
        } else {
            "original_annulus_empty_without_conservative_exclusion"
        };
        let mut vol = JsonMap::new();
        vol.insert("abs_mm3".to_string(), Value::from(0.0));
        vol.insert(
            "open_band_vertices".to_string(),
            Value::from(in_band as i64),
        );
        vol.insert("enclosure".to_string(), Value::Object(original_enc));
        vol.insert("band".to_string(), Value::Object(band));
        return Err(VolumeUnresolved::__init__(
            "original \u{2229} annulus empty without a conservative whole-shape exclusion from the open tool band",
            Some(vec![reason.to_string()]),
            None,
            Some(vol),
        ));
    }

    let target = target_opt.unwrap();
    let (_a2_shape, gouge_mm3, _a2) =
        _resolved_common(&target, cutter, "associated_target_cutter")?;
    if gouge_mm3 > ACCEPTANCE_MM3 {
        let mut operands = JsonMap::new();
        operands.insert("original_annulus_mm3".to_string(), Value::from(target_mm3));
        operands.insert("associated_mm3".to_string(), Value::from(gouge_mm3));
        let mut out = JsonMap::new();
        out.insert("status".to_string(), Value::String("resolved".to_string()));
        out.insert("mm3".to_string(), Value::from(gouge_mm3));
        out.insert("order".to_string(), Value::String("A".to_string()));
        out.insert(
            "evidence".to_string(),
            Value::String("associated_positive_volume".to_string()),
        );
        out.insert(
            "association_semantics".to_string(),
            Value::String(ASSOCIATION_SEMANTICS.to_string()),
        );
        out.insert("band".to_string(), Value::Object(band));
        out.insert("operands".to_string(), Value::Object(operands));
        return Ok(out);
    }

    let bounded = diagnostics_bounded(Some(cutter))
        .map_err(|e| VolumeUnresolved::__init__(e.message().to_string(), None, None, None))?;
    let empty_cutter = shape_is_empty(Some(cutter))
        .map_err(|e| VolumeUnresolved::__init__(e.message().to_string(), None, None, None))?;
    if !bounded || empty_cutter {
        let mut vol = JsonMap::new();
        vol.insert("original_annulus_mm3".to_string(), Value::from(target_mm3));
        vol.insert("band".to_string(), Value::Object(band));
        return Err(VolumeUnresolved::__init__(
            "associated common is empty on a cutter too heavy to confirm with a bounded raw common",
            Some(vec!["associated_empty_unconfirmed_heavy_cutter".to_string()]),
            None,
            Some(vol),
        ));
    }

    let (raw_shape_opt, raw_mm3, _raw) = _resolved_common(original, cutter, "raw_original_cutter")?;
    if raw_shape_opt.is_none() || raw_mm3 <= ACCEPTANCE_MM3 {
        let aabb_sep = _aabb_strictly_separated(original, cutter, 1e-9)
            .map_err(|e| VolumeUnresolved::__init__(e.message().to_string(), None, None, None))?;
        if aabb_sep {
            let mut operands = JsonMap::new();
            operands.insert("original_annulus_mm3".to_string(), Value::from(target_mm3));
            operands.insert("associated_mm3".to_string(), Value::from(0.0));
            operands.insert("raw_mm3".to_string(), Value::from(0.0));
            let mut out = JsonMap::new();
            out.insert("status".to_string(), Value::String("resolved".to_string()));
            out.insert("mm3".to_string(), Value::from(0.0));
            out.insert("order".to_string(), Value::String("A".to_string()));
            out.insert(
                "evidence".to_string(),
                Value::String("original_cutter_aabb_separated".to_string()),
            );
            out.insert(
                "association_semantics".to_string(),
                Value::String(ASSOCIATION_SEMANTICS.to_string()),
            );
            out.insert("band".to_string(), Value::Object(band));
            out.insert("operands".to_string(), Value::Object(operands));
            return Ok(out);
        }
        let orig_enc = _radial_enclosure(original)
            .map_err(|e| VolumeUnresolved::__init__(e.message().to_string(), None, None, None))?;
        let cut_enc = _radial_enclosure(cutter)
            .map_err(|e| VolumeUnresolved::__init__(e.message().to_string(), None, None, None))?;
        if _enclosures_disjoint(&orig_enc, &cut_enc, 1e-9) {
            let mut operands = JsonMap::new();
            operands.insert("original_annulus_mm3".to_string(), Value::from(target_mm3));
            operands.insert("associated_mm3".to_string(), Value::from(0.0));
            operands.insert("raw_mm3".to_string(), Value::from(0.0));
            let mut out = JsonMap::new();
            out.insert("status".to_string(), Value::String("resolved".to_string()));
            out.insert("mm3".to_string(), Value::from(0.0));
            out.insert("order".to_string(), Value::String("A".to_string()));
            out.insert(
                "evidence".to_string(),
                Value::String("original_cutter_enclosures_disjoint".to_string()),
            );
            out.insert(
                "association_semantics".to_string(),
                Value::String(ASSOCIATION_SEMANTICS.to_string()),
            );
            out.insert("band".to_string(), Value::Object(band));
            out.insert("operands".to_string(), Value::Object(operands));
            return Ok(out);
        }
        let empty_cert = JsonMap::new();
        let certificate = contact_certificate
            .and_then(|c| c.get("proof").and_then(Value::as_object))
            .or(contact_certificate)
            .unwrap_or(&empty_cert);
        let possible_loss = certificate
            .get("possible_loss_bound_mm3")
            .filter(|v| !v.is_boolean())
            .and_then(Value::as_f64);
        let certificate_bounds_contact = certificate.get("ok").is_some_and(value_truthy)
            && certificate.get("contact_faces").is_some_and(value_truthy)
            && !certificate
                .get("unresolved_faces")
                .is_some_and(value_truthy)
            && possible_loss.is_some_and(|p| p.is_finite() && (0.0..=volume_tol).contains(&p));
        if certificate_bounds_contact {
            let mut operands = JsonMap::new();
            operands.insert("original_annulus_mm3".to_string(), Value::from(target_mm3));
            operands.insert("associated_mm3".to_string(), Value::from(0.0));
            operands.insert("raw_mm3".to_string(), Value::from(0.0));
            let mut out = JsonMap::new();
            out.insert("status".to_string(), Value::String("resolved".to_string()));
            out.insert("mm3".to_string(), Value::from(0.0));
            out.insert("order".to_string(), Value::String("A".to_string()));
            out.insert(
                "evidence".to_string(),
                Value::String("continuous_contact_certificate_bounds_empty_common".to_string()),
            );
            out.insert(
                "association_semantics".to_string(),
                Value::String(ASSOCIATION_SEMANTICS.to_string()),
            );
            out.insert("band".to_string(), Value::Object(band));
            out.insert(
                "possible_loss_bound_mm3".to_string(),
                Value::from(possible_loss.unwrap()),
            );
            out.insert("operands".to_string(), Value::Object(operands));
            return Ok(out);
        }
        let mut vol = JsonMap::new();
        vol.insert("original_annulus_mm3".to_string(), Value::from(target_mm3));
        vol.insert("associated_mm3".to_string(), Value::from(0.0));
        vol.insert("raw_mm3".to_string(), Value::from(0.0));
        vol.insert("band".to_string(), Value::Object(band));
        return Err(VolumeUnresolved::__init__(
            "associated and raw commons are empty without an independent whole-shape exclusion",
            Some(vec![
                "associated_empty_raw_common_empty_unenclosed".to_string()
            ]),
            None,
            Some(vol),
        ));
    }

    let raw_shape = raw_shape_opt.unwrap();
    let raw_enc = _radial_enclosure(&raw_shape)
        .map_err(|e| VolumeUnresolved::__init__(e.message().to_string(), None, None, None))?;
    let in_band = _open_band_vertex_count(&raw_shape, r_lo, r_hi, z_lo, z_hi, 1e-9)
        .map_err(|e| VolumeUnresolved::__init__(e.message().to_string(), None, None, None))?;
    if in_band > 0 {
        let mut vol = JsonMap::new();
        vol.insert("abs_mm3".to_string(), Value::from(raw_mm3));
        vol.insert(
            "open_band_vertices".to_string(),
            Value::from(in_band as i64),
        );
        vol.insert("enclosure".to_string(), Value::Object(raw_enc));
        vol.insert("band".to_string(), Value::Object(band));
        vol.insert("original_annulus_mm3".to_string(), Value::from(target_mm3));
        vol.insert("associated_mm3".to_string(), Value::from(0.0));
        return Err(VolumeUnresolved::__init__(
            "associated common is empty while unclipped original \u{2229} cutter occupies the open tool band",
            Some(vec!["associated_empty_raw_common_in_open_tool_band".to_string()]),
            None,
            Some(vol),
        ));
    }
    if _open_band_disjoint_enclosure(&raw_enc, r_lo, r_hi, z_lo, z_hi, 1e-9) {
        let mut operands = JsonMap::new();
        operands.insert("original_annulus_mm3".to_string(), Value::from(target_mm3));
        operands.insert("associated_mm3".to_string(), Value::from(0.0));
        operands.insert("raw_mm3".to_string(), Value::from(raw_mm3));
        let mut out = JsonMap::new();
        out.insert("status".to_string(), Value::String("resolved".to_string()));
        out.insert("mm3".to_string(), Value::from(0.0));
        out.insert("order".to_string(), Value::String("A".to_string()));
        out.insert(
            "evidence".to_string(),
            Value::String("raw_common_volume_outside_open_tool_band".to_string()),
        );
        out.insert(
            "association_semantics".to_string(),
            Value::String(ASSOCIATION_SEMANTICS.to_string()),
        );
        out.insert("band".to_string(), Value::Object(band));
        out.insert("raw_mm3".to_string(), Value::from(raw_mm3));
        out.insert("operands".to_string(), Value::Object(operands));
        return Ok(out);
    }
    let mut vol = JsonMap::new();
    vol.insert("abs_mm3".to_string(), Value::from(raw_mm3));
    vol.insert(
        "open_band_vertices".to_string(),
        Value::from(in_band as i64),
    );
    vol.insert("enclosure".to_string(), Value::Object(raw_enc));
    vol.insert("band".to_string(), Value::Object(band));
    vol.insert("original_annulus_mm3".to_string(), Value::from(target_mm3));
    vol.insert("associated_mm3".to_string(), Value::from(0.0));
    Err(VolumeUnresolved::__init__(
        "associated common is empty while raw original \u{2229} cutter is not conservatively excluded from the open tool band",
        Some(vec![
            "associated_empty_raw_common_not_excluded_from_open_tool_band".to_string(),
        ]),
        None,
        Some(vol),
    ))
}

// py: lathe_cam/intended_contact.py::radial_model_common @ aaf7c94dc1d2
pub fn radial_model_common(
    original: &TopoDS_Shape,
    cutter: &TopoDS_Shape,
    polygon: &[(f64, f64)],
    endpoints: [[f64; 3]; 2],
    contact_certificate: Option<&JsonMap<String, Value>>,
    volume_tol: f64,
) -> Result<f64, VolumeUnresolved> {
    // Measure associated gouge or raise VolumeUnresolved. Never invent a zero.
    let report = radial_association(
        original,
        cutter,
        polygon,
        endpoints,
        contact_certificate,
        volume_tol,
    )?;
    Ok(report.get("mm3").and_then(Value::as_f64).unwrap_or(0.0))
}

// py: lathe_cam/intended_contact.py::production_contact_decision @ b0647720c518
pub fn production_contact_decision(
    original: &TopoDS_Shape,
    cutter: &TopoDS_Shape,
    polygon: &[(f64, f64)],
    endpoints: [[f64; 3]; 2],
    volume_tol: f64,
) -> JsonMap<String, Value> {
    // Replay contact-acceptance gate. Unresolved association cannot approve.
    let report = match radial_association(original, cutter, polygon, endpoints, None, volume_tol) {
        Ok(r) => r,
        Err(exc) => {
            let mut out = JsonMap::new();
            out.insert("contact_accepted".to_string(), Value::Bool(false));
            out.insert("accepted_removal".to_string(), Value::Bool(false));
            out.insert(
                "finished_thread_geometry_verified".to_string(),
                Value::Bool(false),
            );
            out.insert("unresolved".to_string(), Value::Bool(true));
            out.insert(
                "reasons".to_string(),
                Value::Array(exc.reasons.into_iter().map(Value::String).collect()),
            );
            out.insert(
                "alerts".to_string(),
                Value::Array(exc.alerts.into_iter().map(Value::String).collect()),
            );
            out.insert(
                "volume".to_string(),
                exc.volume.map(Value::Object).unwrap_or(Value::Null),
            );
            out.insert("error".to_string(), Value::String(exc.message));
            out.insert(
                "association_semantics".to_string(),
                Value::String(ASSOCIATION_SEMANTICS.to_string()),
            );
            out.insert("mm3".to_string(), Value::Null);
            out.insert("evidence".to_string(), Value::Null);
            return out;
        }
    };
    let gouge = report.get("mm3").and_then(Value::as_f64).unwrap_or(0.0);
    let accepted =
        report.get("status").and_then(Value::as_str) == Some("resolved") && gouge <= volume_tol;
    let mut out = JsonMap::new();
    out.insert("contact_accepted".to_string(), Value::Bool(accepted));
    out.insert("accepted_removal".to_string(), Value::Bool(accepted));
    out.insert(
        "finished_thread_geometry_verified".to_string(),
        Value::Bool(false),
    );
    out.insert("unresolved".to_string(), Value::Bool(false));
    out.insert("gouge_mm3".to_string(), Value::from(gouge));
    out.insert(
        "evidence".to_string(),
        report.get("evidence").cloned().unwrap_or(Value::Null),
    );
    out.insert("report".to_string(), Value::Object(report));
    out.insert("mm3".to_string(), Value::from(gouge));
    out.insert(
        "association_semantics".to_string(),
        Value::String(ASSOCIATION_SEMANTICS.to_string()),
    );
    out
}
