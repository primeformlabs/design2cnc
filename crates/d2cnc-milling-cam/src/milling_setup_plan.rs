//! 1:1 Rust port of `backend/app/services/milling_setup_plan.py` (790 lines, 40 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! The setups of a milled part, from its features (#670, docs/MILLING_SETUP_PLAN.md).
//!
//! Port notes:
//! - A setup face is an index into `FACES`; a set of faces (`_Requirement.directions`) is a bit mask of these
//!   indices. Python iterates its frozensets in hash order; every use here gives the same result in any order, so
//!   the port iterates in the `FACES` order.
//! - `planes` are references into the `faces` list (`_planes`), so `other is not plane` is a pointer test.
//! - Where Python calls `.get` on a value that is truthy but no dict (bad record data), Python raises
//!   AttributeError; the port reads such a value as an empty dict.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use std::borrow::Cow;
use std::cell::RefCell;
use std::collections::HashMap;

use crate::shared::prelude::*;

pub const FACES: [&str; 6] = [">Z", "<Z", ">X", "<X", ">Y", "<Y"];
pub const OPPOSITE: [(&str, &str); 6] = [(">Z", "<Z"), ("<Z", ">Z"), (">X", "<X"), ("<X", ">X"), (">Y", "<Y"), ("<Y", ">Y")];
pub const METHOD: &str = "minimum_cover_v1";
pub const FALLBACK_METHOD: &str = "axis_fallback";
// Geometry tolerances of the B-rep data (mm), not machine limits.
pub const POSITION_TOLERANCE_MM: f64 = 0.05;
pub const MIN_FLOOR_AREA_MM2: f64 = 4.0;
// A cylinder axis this close to a cardinal axis is drilled along it (cos 1°).
pub const CARDINAL_AXIS_DOT: f64 = 0.99985;

/// `OPPOSITE[face]` (None when the face is no setup face: Python raises KeyError).
pub fn opposite(face: &str) -> Option<&'static str> {
    OPPOSITE.iter().find(|(a, _)| *a == face).map(|(_, b)| *b)
}

/// `FACES.index(face)` (None when the face is no setup face).
pub fn face_index(face: &str) -> Option<usize> {
    FACES.iter().position(|item| *item == face)
}

fn _faces_of(mask: u8) -> impl Iterator<Item = usize> {
    (0..6).filter(move |index| mask & (1 << index) != 0)
}

fn _mask_of(faces: &[usize]) -> u8 {
    faces.iter().fold(0u8, |mask, face| mask | (1 << face))
}

/// `itertools.combinations(range(n), k)` in its order.
fn _combinations(items: &[usize], k: usize) -> Vec<Vec<usize>> {
    let n = items.len();
    let mut out = Vec::new();
    if k > n {
        return out;
    }
    let mut indices: Vec<usize> = (0..k).collect();
    loop {
        out.push(indices.iter().map(|&i| items[i]).collect());
        let mut i = k;
        let mut found = false;
        while i > 0 {
            i -= 1;
            if indices[i] != i + n - k {
                found = true;
                break;
            }
        }
        if !found {
            return out;
        }
        indices[i] += 1;
        for j in i + 1..k {
            indices[j] = indices[j - 1] + 1;
        }
    }
}

/// `d[key]` (KeyError when the dict has no key).
fn _item<'a>(d: &'a Value, key: &str) -> ScResult<&'a Value> {
    match d {
        Value::Object(map) => map.get(key).ok_or_else(|| ScError::key_error(py_repr(&Value::from(key)))),
        _ => Err(ScError::type_error(format!("'{}' object is not subscriptable", py_repr(d)))),
    }
}

/// `float(dims[key])`.
fn _dim(dims: &Value, key: &str) -> ScResult<f64> {
    py_float(_item(dims, key)?)
}

/// `value or {}` followed by `isinstance(..., dict)`: true for a dict and for a falsy value.
fn _dict_or_empty(value: &Value) -> bool {
    !truthy(value) || is_dict(value)
}

/// The items of Python `for item in value` on a JSON value (a list, the characters of a str, the keys of a dict).
fn _py_iter(value: &Value) -> Vec<Value> {
    match value {
        Value::Array(items) => items.clone(),
        Value::String(text) => text.chars().map(|c| Value::String(c.to_string())).collect(),
        Value::Object(map) => map.keys().map(|k| Value::String(k.clone())).collect(),
        _ => Vec::new(),
    }
}

fn _xyz(axis: &str) -> usize {
    match axis {
        "x" => 0,
        "y" => 1,
        _ => 2,
    }
}

// py: backend/app/services/milling_setup_plan.py::_number @ 53ec0bf2d114
pub fn _number(value: &Value) -> Option<f64> {
    if value.is_boolean() {
        return None;
    }
    let number = py_float(value).ok()?;
    if number.is_finite() {
        Some(number)
    } else {
        None
    }
}

// py: backend/app/services/milling_setup_plan.py::_face @ 28ab59eaaf76
pub fn _face(axis: &str, sign: f64) -> String {
    format!("{}{}", if sign > 0.0 { ">" } else { "<" }, axis.to_uppercase())
}

// py: backend/app/services/milling_setup_plan.py::face_coordinates @ da5c8e410797
/// SubCAD's (cx, cy) of a part point on the setup face `selector`; `origin` is the stock centre.
pub fn face_coordinates(point: &Value, selector: &str, origin: &Value) -> ScResult<(f64, f64)> {
    let mut values = [0.0f64; 3];
    for (index, key) in ["x", "y", "z"].iter().enumerate() {
        values[index] = py_float(_item(point, key)?)? - py_float(_item(origin, key)?)?;
    }
    if let Some((u, v, _)) = crate::milling_setup_frame::indexed_basis(selector) {
        let cx = values[0] * u[0] + values[1] * u[1] + values[2] * u[2];
        let cy = values[0] * v[0] + values[1] * v[1] + values[2] * v[2];
        return Ok((cx, cy));
    }
    let (x, y, z) = (values[0], values[1], values[2]);
    let letter = selector.chars().nth(1).ok_or_else(|| ScError::index_error("string index out of range"))?;
    match letter.to_lowercase().to_string().as_str() {
        "z" => Ok((x, y)),
        "x" => Ok((y, z)),
        "y" => Ok((x, z)),
        other => Err(ScError::key_error(py_repr(&Value::from(other)))),
    }
}

// py: backend/app/services/milling_setup_plan.py::_unit_vector @ 8a0b351e2f41
pub fn _unit_vector(axis: &Value) -> Option<(f64, f64, f64)> {
    let values = match axis {
        Value::Object(_) => (
            or_num(_number(get(axis, "x")), Some(0.0)).unwrap(),
            or_num(_number(get(axis, "y")), Some(0.0)).unwrap(),
            or_num(_number(get(axis, "z")), Some(0.0)).unwrap(),
        ),
        Value::Array(items) if items.len() == 3 => {
            let parsed: Vec<Option<f64>> = items.iter().map(_number).collect();
            if parsed.iter().any(|item| item.is_none()) {
                return None;
            }
            (parsed[0].unwrap(), parsed[1].unwrap(), parsed[2].unwrap())
        }
        _ => return None,
    };
    let size = (values.0 * values.0 + values.1 * values.1 + values.2 * values.2).sqrt();
    if size > 0.0 {
        Some((values.0 / size, values.1 / size, values.2 / size))
    } else {
        None
    }
}

// py: backend/app/services/milling_setup_plan.py::_cardinal_axis @ 0b64522ad1cd
pub fn _cardinal_axis(axis: &Value) -> Option<(&'static str, f64)> {
    let unit = _unit_vector(axis)?;
    let unit = [unit.0, unit.1, unit.2];
    let index = py_max_by_key(0..3usize, |idx| PyFloat(unit[*idx].abs())).unwrap();
    if unit[index].abs() < CARDINAL_AXIS_DOT {
        return None;
    }
    Some((["x", "y", "z"][index], 1.0f64.copysign(unit[index])))
}

// py: backend/app/services/milling_setup_plan.py::_transverse @ 091a9a366021
pub fn _transverse(axis: &str) -> ScResult<(&'static str, &'static str)> {
    match axis {
        "x" => Ok(("y", "z")),
        "y" => Ok(("x", "z")),
        "z" => Ok(("x", "y")),
        other => Err(ScError::key_error(py_repr(&Value::from(other)))),
    }
}

// py: backend/app/services/milling_setup_plan.py::_planes @ 4966f1fc3ad8
pub fn _planes(faces: &[Value]) -> Vec<&Value> {
    faces
        .iter()
        .filter(|face| {
            is_dict(face)
                && get_str(face, "type") == Some("plane")
                && str_in(get(face, "axis"), &["x", "y", "z"])
                && _number(get(face, "coordinate")).is_some()
        })
        .collect()
}

// py: backend/app/services/milling_setup_plan.py::_point_in_polygon @ 0aff9c8c47af
pub fn _point_in_polygon(u: f64, v: f64, polygon: &[(f64, f64)]) -> bool {
    let mut inside = false;
    let n = polygon.len();
    for (index, &(u1, v1)) in polygon.iter().enumerate() {
        let (u2, v2) = polygon[(index + n - 1) % n];
        if (v1 > v) != (v2 > v) {
            let dv = v2 - v1;
            let dv = if dv != 0.0 || dv.is_nan() { dv } else { 1e-12 };
            if u < (u2 - u1) * (v - v1) / dv + u1 {
                inside = !inside;
            }
        }
    }
    inside
}

// py: backend/app/services/milling_setup_plan.py::_loop_polygon @ e2c771e07524
pub fn _loop_polygon(loop_: &Value, axis: &str) -> ScResult<Option<Vec<(f64, f64)>>> {
    let points = match get(loop_, "points_3d") {
        Value::Array(points) if points.len() >= 3 => points,
        _ => return Ok(None),
    };
    let (first, second) = _transverse(axis)?;
    let (first, second) = (_xyz(first), _xyz(second));
    // point[index]: a list index (IndexError), a str character (IndexError), a dict key (KeyError, not caught).
    fn at(point: &Value, index: usize) -> ScResult<Option<Value>> {
        match point {
            Value::Array(items) => Ok(items.get(index).cloned()),
            Value::String(text) => Ok(text.chars().nth(index).map(|c| Value::String(c.to_string()))),
            Value::Object(_) => Err(ScError::key_error(index.to_string())),
            _ => Ok(None), // TypeError: not subscriptable (caught)
        }
    }
    let mut out = Vec::with_capacity(points.len());
    for point in points {
        let a = match at(point, first)? {
            Some(a) => a,
            None => return Ok(None),
        };
        let a = match py_float(&a) {
            Ok(a) => a,
            Err(_) => return Ok(None),
        };
        let b = match at(point, second)? {
            Some(b) => b,
            None => return Ok(None),
        };
        let b = match py_float(&b) {
            Ok(b) => b,
            Err(_) => return Ok(None),
        };
        out.push((a, b));
    }
    Ok(Some(out))
}

fn _polygon_area_2d(polygon: &[(f64, f64)]) -> f64 {
    if polygon.len() < 3 {
        return 0.0;
    }
    let n = polygon.len();
    let mut sum = 0.0;
    for i in 0..n {
        let (x1, y1) = polygon[i];
        let (x2, y2) = polygon[(i + 1) % n];
        sum += x1 * y2 - x2 * y1;
    }
    0.5 * sum.abs()
}

// py: backend/app/services/milling_setup_plan.py::_plane_covers @ 91f098a70a79
/// The plane's material covers the point (u, v) of its own plane; None without outlines.
pub fn _plane_covers(plane: &Value, u: f64, v: f64) -> ScResult<Option<bool>> {
    let box_ = get(plane, "bbox");
    let axis = py_str(_item(plane, "axis")?);
    let (first, second) = _transverse(&axis)?;
    let limits: Vec<Option<f64>> = [first, second]
        .iter()
        .flat_map(|name| ["min", "max"].map(|side| _number(get(box_, &format!("{name}_{side}")))))
        .collect();
    if limits.iter().all(|item| item.is_some()) {
        let l: Vec<f64> = limits.iter().map(|item| item.unwrap()).collect();
        if !(l[0] - POSITION_TOLERANCE_MM <= u
            && u <= l[1] + POSITION_TOLERANCE_MM
            && l[2] - POSITION_TOLERANCE_MM <= v
            && v <= l[3] + POSITION_TOLERANCE_MM)
        {
            return Ok(Some(false));
        }
    }
    let mut polygons = Vec::new();
    for loop_ in items_if_list(get(plane, "loops")).iter().filter(|item| is_dict(item)) {
        if let Some(polygon) = _loop_polygon(loop_, &axis)? {
            if !polygon.is_empty() {
                polygons.push(polygon);
            }
        }
    }
    if polygons.is_empty() {
        return Ok(None);
    }
    // Always treat the largest-area loop as the outer boundary (B-rep loop order is not guaranteed).
    let outer_idx = polygons
        .iter()
        .enumerate()
        .max_by(|(_, a), (_, b)| _polygon_area_2d(a).partial_cmp(&_polygon_area_2d(b)).unwrap_or(std::cmp::Ordering::Equal))
        .map(|(i, _)| i)
        .unwrap_or(0);
    let outer = &polygons[outer_idx];
    let in_inner = polygons
        .iter()
        .enumerate()
        .any(|(i, hole)| i != outer_idx && _point_in_polygon(u, v, hole));
    Ok(Some(_point_in_polygon(u, v, outer) && !in_inner))
}

/// 3D plane loop containment test for both cardinal and angled planes using `loops[*].points_3d`.
/// Returns `Some(true)` if `hit` lies inside the outer loop and outside all inner hole loops,
/// `Some(false)` if outside the outer loop or inside an inner hole loop, and `None` without loops.
fn _plane_covers_3d(plane: &Value, hit: [f64; 3], normal: [f64; 3]) -> Option<bool> {
    let ref_axis = if normal[2].abs() < 0.9 { [0.0, 0.0, 1.0] } else { [1.0, 0.0, 0.0] };
    let ux = normal[1] * ref_axis[2] - normal[2] * ref_axis[1];
    let uy = normal[2] * ref_axis[0] - normal[0] * ref_axis[2];
    let uz = normal[0] * ref_axis[1] - normal[1] * ref_axis[0];
    let u_len = (ux * ux + uy * uy + uz * uz).sqrt();
    if u_len <= 1e-9 {
        return None;
    }
    let u_hat = [ux / u_len, uy / u_len, uz / u_len];
    let v_hat = [
        normal[1] * u_hat[2] - normal[2] * u_hat[1],
        normal[2] * u_hat[0] - normal[0] * u_hat[2],
        normal[0] * u_hat[1] - normal[1] * u_hat[0],
    ];
    let project = |p: [f64; 3]| -> (f64, f64) { (_dot3(p, u_hat), _dot3(p, v_hat)) };
    let mut polygons: Vec<Vec<(f64, f64)>> = Vec::new();
    for loop_ in items_if_list(get(plane, "loops")).iter().filter(|item| is_dict(item)) {
        let Some(Value::Array(pts)) = Some(get(loop_, "points_3d")) else { continue };
        if pts.len() < 3 {
            continue;
        }
        let mut poly = Vec::with_capacity(pts.len());
        let mut ok = true;
        for pt in pts {
            match _point3(pt) {
                Some(p) => poly.push(project(p)),
                None => {
                    ok = false;
                    break;
                }
            }
        }
        if ok && poly.len() >= 3 {
            polygons.push(poly);
        }
    }
    if polygons.is_empty() {
        return None;
    }
    let (hu, hv) = project(hit);
    let outer_idx = polygons
        .iter()
        .enumerate()
        .max_by(|(_, a), (_, b)| _polygon_area_2d(a).partial_cmp(&_polygon_area_2d(b)).unwrap_or(std::cmp::Ordering::Equal))
        .map(|(i, _)| i)
        .unwrap_or(0);
    let outer = &polygons[outer_idx];
    let in_inner = polygons
        .iter()
        .enumerate()
        .any(|(i, hole)| i != outer_idx && _point_in_polygon(hu, hv, hole));
    Some(_point_in_polygon(hu, hv, outer) && !in_inner)
}

/// A feature for the setup planner. `directions` is a bit mask of the `FACES` indices.
#[derive(Debug, Clone)]
pub struct _Requirement {
    pub id: String,
    pub kind: String,
    pub label: String,
    pub directions: u8,
    pub indexed_directions: Vec<String>,
    pub approach_planes: IndexMap<String, f64>,
    pub toleranced: bool,
    pub thread: bool,
    pub through: Option<bool>,
    pub far_end_open: Option<bool>,
    pub far_clearance_mm: Option<f64>,
    pub note: Value,
    pub axial_range: Value,
}

impl _Requirement {
    // py: backend/app/services/milling_setup_plan.py::_Requirement.__init__ @ 31115f8c7fdc
    /// Python defaults: `toleranced=False`, `thread=False`, `through=None`, `note=None`, `axial_range=None`.
    /// A direction that is no setup face is not kept (every caller gives setup faces only).
    pub fn __init__(
        id: String,
        kind: String,
        label: String,
        directions: &[String],
        toleranced: bool,
        thread: bool,
        through: Option<bool>,
        note: Value,
        axial_range: Value,
    ) -> Self {
        let mask = directions.iter().filter_map(|face| face_index(face)).fold(0u8, |mask, face| mask | (1 << face));
        let indexed_directions: Vec<String> = directions
            .iter()
            .filter(|face| crate::milling_setup_frame::is_indexed_face(face))
            .cloned()
            .collect();
        _Requirement {
            id,
            kind,
            label,
            directions: mask,
            indexed_directions,
            approach_planes: IndexMap::new(),
            toleranced,
            thread,
            through,
            far_end_open: None,
            far_clearance_mm: None,
            note,
            axial_range,
        }
    }
}

fn _point3(value: &Value) -> Option<[f64; 3]> {
    match value {
        Value::Object(_) => Some([
            _number(get(value, "x"))?,
            _number(get(value, "y"))?,
            _number(get(value, "z"))?,
        ]),
        Value::Array(items) if items.len() == 3 => Some([
            _number(&items[0])?,
            _number(&items[1])?,
            _number(&items[2])?,
        ]),
        _ => None,
    }
}

fn _bbox3(face: &Value) -> Option<([f64; 3], [f64; 3])> {
    let b = get(face, "bbox");
    if !is_dict(b) {
        return None;
    }
    let lo = [_number(get(b, "x_min"))?, _number(get(b, "y_min"))?, _number(get(b, "z_min"))?];
    let hi = [_number(get(b, "x_max"))?, _number(get(b, "y_max"))?, _number(get(b, "z_max"))?];
    Some((lo, hi))
}

fn _dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn _cyl_axial_span_3d(face: &Value, axis: [f64; 3], fallback_diam: f64) -> Option<(f64, f64, [f64; 3])> {
    let analytic = get(face, "analytic_geometry");
    let origin = _point3(get(analytic, "axis_origin_mm"));
    let diam = _number(get(face, "diameter"))
        .or_else(|| _number(get(analytic, "radius_mm")).map(|r| r * 2.0))
        .or_else(|| _number(get(analytic, "major_radius_mm")).map(|r| r * 2.0))
        .or_else(|| _number(get(analytic, "major_diameter_mm")))
        .unwrap_or(fallback_diam);
    let radius = diam * 0.5;
    let span_from_v = |orig: [f64; 3], dir: [f64; 3], v0: f64, v1: f64| -> (f64, f64, [f64; 3]) {
        let sign = if _dot3(dir, axis) >= 0.0 { 1.0 } else { -1.0 };
        let t0 = _dot3(orig, axis) + sign * v0;
        let t1 = _dot3(orig, axis) + sign * v1;
        let (lo, hi) = if t0 <= t1 { (t0, t1) } else { (t1, t0) };
        let mid_shift = 0.5 * (v0 + v1);
        let mid = [
            orig[0] + mid_shift * dir[0],
            orig[1] + mid_shift * dir[1],
            orig[2] + mid_shift * dir[2],
        ];
        (lo, hi, mid)
    };
    let mid_in_bbox = |mid: [f64; 3], margin: f64| -> bool {
        match _bbox3(face) {
            Some((blo, bhi)) => {
                mid[0] >= blo[0] - margin
                    && mid[0] <= bhi[0] + margin
                    && mid[1] >= blo[1] - margin
                    && mid[1] <= bhi[1] + margin
                    && mid[2] >= blo[2] - margin
                    && mid[2] <= bhi[2] + margin
            }
            None => true,
        }
    };
    if let Some(orig) = origin {
        let dir = _unit_vector(get(analytic, "axis_direction"))
            .or_else(|| _unit_vector(get(face, "axis")))
            .map(|(x, y, z)| [x, y, z])
            .unwrap_or(axis);

        // Priority 1: exact signed axial parameter span along `axis_direction` from `axis_origin_mm`.
        let v_range: Vec<Option<f64>> = as_list(get(analytic, "v_range_mm")).iter().map(_number).collect();
        if v_range.len() == 2 && v_range[0].is_some() && v_range[1].is_some() {
            return Some(span_from_v(orig, dir, v_range[0].unwrap(), v_range[1].unwrap()));
        }

        // Priority 2 (backward-compatible self-heal for cached v15 payloads & synthetic tests):
        // v15 `brep_feature_extractor` stores `axial_range_mm` as world coordinates projected onto
        // `face.axis_name` (`origin[c] + dir[c] * v`). Unproject back to `v` when `|dir[c]| > 0.05`
        // and sanity-check `mid` against `face.bbox`; otherwise fall through to bbox + area path.
        let axial: Vec<Option<f64>> = as_list(get(analytic, "axial_range_mm")).iter().map(_number).collect();
        if axial.len() == 2 && axial[0].is_some() && axial[1].is_some() {
            let (a_raw, b_raw) = (axial[0].unwrap(), axial[1].unwrap());
            let margin = radius + 1.0;
            if let Some(coord_idx) = get_str(face, "axis_name").and_then(|name| match name {
                "x" => Some(0usize),
                "y" => Some(1usize),
                "z" => Some(2usize),
                _ => None,
            }) {
                if dir[coord_idx].abs() > 0.05 {
                    let v0 = (a_raw - orig[coord_idx]) / dir[coord_idx];
                    let v1 = (b_raw - orig[coord_idx]) / dir[coord_idx];
                    let (lo, hi, mid) = span_from_v(orig, dir, v0, v1);
                    if mid_in_bbox(mid, margin) {
                        return Some((lo, hi, mid));
                    }
                }
            } else {
                // Synthetic unit tests without `axis_name` pass relative `v` offsets directly.
                let (lo, hi, mid) = span_from_v(orig, dir, a_raw, b_raw);
                if mid_in_bbox(mid, margin) {
                    return Some((lo, hi, mid));
                }
            }
        }
    }
    let (lo, hi) = _bbox3(face)?;
    let mid = [(lo[0] + hi[0]) * 0.5, (lo[1] + hi[1]) * 0.5, (lo[2] + hi[2]) * 0.5];
    let area = _number(get(face, "area")).unwrap_or(0.0);
    let span_frac = (_number(get(face, "angular_span_deg")).unwrap_or(360.0) / 360.0).clamp(0.05, 1.0);
    let length = if area > 0.0 && diam > 0.0 {
        area / (std::f64::consts::PI * diam * span_frac)
    } else if let Some(l) = _number(get(face, "length")).filter(|l| *l > 0.0) {
        l
    } else {
        let ext = [hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]];
        let proj = (ext[0] * axis[0]).abs() + (ext[1] * axis[1]).abs() + (ext[2] * axis[2]).abs();
        (proj - diam * (1.0 - (axis[0].abs().max(axis[1].abs()).max(axis[2].abs())))).max(0.1)
    };
    let t_mid = _dot3(mid, axis);
    let half = length * 0.5;
    Some((t_mid - half, t_mid + half, mid))
}

/// 3D access check for a non-cardinal single-axis indexed hole (e.g. ±120° radial holes around Z).
/// Returns indexed approach selectors (`@Z+120`, etc.), exact 3D axial span, and outer approach planes.
/// Compound 3D angles (not lying in XY, XZ, or YZ) stay blocked.
fn indexed_hole_access(hole: &Value, faces: &[Value]) -> ScResult<Value> {
    let Some((ax, ay, az)) = _unit_vector(get(hole, "axis")) else {
        return Ok(json!({"directions": [], "note": "The hole axis is not parallel to a machine axis. A 3-axis setup cannot drill it."}));
    };
    let a_hat = [ax, ay, az];
    let Some(pos_sel) = crate::milling_setup_frame::indexed_face_selector(a_hat) else {
        return Ok(json!({"directions": [], "note": "The hole is at a compound 3D angle and cannot be drilled in a single-axis indexed setup."}));
    };
    let Some(neg_sel) = crate::milling_setup_frame::indexed_face_selector([-ax, -ay, -az]) else {
        return Ok(json!({"directions": [], "note": "The hole is at a compound 3D angle and cannot be drilled in a single-axis indexed setup."}));
    };

    let ids_source = or(get(hole, "source_face_ids"), &NONE);
    let ids_values = if truthy(ids_source) { _py_iter(ids_source) } else { vec![get(hole, "face_id").clone()] };
    let ids: IndexSet<String> = ids_values.iter().filter(|value| truthy(value)).map(py_str).collect();
    let in_ids = |face: &Value| ids.contains(&py_str(get(face, "id")));
    let diameter = match _number(get(hole, "diameter")).filter(|d| *d > 0.0) {
        Some(d) => d,
        None => return Ok(json!({"directions": [], "note": "The angled hole has no diameter."})),
    };
    let radius = diameter / 2.0;
    let disc_area = std::f64::consts::PI * radius * radius;
    let own: Vec<&Value> = faces
        .iter()
        .filter(|face| is_dict(face) && in_ids(face) && get_str(face, "type") == Some("cylinder"))
        .collect();
    let mut ranges: Vec<(f64, f64)> = Vec::new();
    let mut ref_mid: Option<[f64; 3]> = None;
    for face in &own {
        if let Some((lo, hi, mid)) = _cyl_axial_span_3d(face, a_hat, diameter) {
            ranges.push((lo, hi));
            if ref_mid.is_none() {
                ref_mid = Some(mid);
            }
        }
    }
    let Some(origin) = ref_mid.or_else(|| _point3(get(hole, "center"))) else {
        return Ok(json!({"directions": [], "note": "The angled hole has no B-rep cylinder range."}));
    };
    if ranges.is_empty() {
        return Ok(json!({"directions": [], "note": "The angled hole has no B-rep cylinder range."}));
    }
    let low = ranges.iter().map(|r| r.0).fold(f64::INFINITY, f64::min);
    let high = ranges.iter().map(|r| r.1).fold(f64::NEG_INFINITY, f64::max);
    // Point on the hole axis line at scalar axial coordinate `t`
    let t_origin = _dot3(origin, a_hat);
    let axis_point = |t: f64| -> [f64; 3] {
        let dt = t - t_origin;
        [origin[0] + dt * a_hat[0], origin[1] + dt * a_hat[1], origin[2] + dt * a_hat[2]]
    };

    // Extend across any abutting equal-or-larger coaxial counterbore cylinders or entry cones/countersinks
    let mut coaxial_spans: Vec<(f64, f64)> = Vec::new();
    for face in faces {
        if !is_dict(face) || in_ids(face) {
            continue;
        }
        let ftype = get_str(face, "type");
        let is_internal_cyl = ftype == Some("cylinder") && get_str(face, "material_side") == Some("internal");
        let is_internal_cone = ftype == Some("cone") && get_str(face, "material_side") != Some("external");
        if !is_internal_cyl && !is_internal_cone {
            continue;
        }
        let Some((ox, oy, oz)) = _unit_vector(get(face, "axis")) else { continue };
        if _dot3([ox, oy, oz], a_hat).abs() < 0.999 {
            continue;
        }
        let other_diam = _number(get(face, "diameter"))
            .or_else(|| _number(get(get(face, "analytic_geometry"), "radius_mm")).map(|r| r * 2.0))
            .or_else(|| _number(get(get(face, "analytic_geometry"), "major_radius_mm")).map(|r| r * 2.0))
            .unwrap_or(0.0);
        if is_internal_cyl && other_diam + POSITION_TOLERANCE_MM < diameter {
            continue;
        }
        if is_internal_cone && other_diam > 0.0 && other_diam + POSITION_TOLERANCE_MM < diameter {
            continue;
        }
        let span_opt = _cyl_axial_span_3d(face, a_hat, other_diam.max(diameter)).or_else(|| {
            let (blo, bhi) = _bbox3(face)?;
            let mid = [(blo[0] + bhi[0]) * 0.5, (blo[1] + bhi[1]) * 0.5, (blo[2] + bhi[2]) * 0.5];
            let mut t_lo = f64::INFINITY;
            let mut t_hi = f64::NEG_INFINITY;
            for xi in [blo[0], bhi[0]] {
                for yi in [blo[1], bhi[1]] {
                    for zi in [blo[2], bhi[2]] {
                        let p = _dot3([xi, yi, zi], a_hat);
                        t_lo = t_lo.min(p);
                        t_hi = t_hi.max(p);
                    }
                }
            }
            Some((t_lo, t_hi, mid))
        });
        let Some((a, b, mid)) = span_opt else { continue };
        let rel = [mid[0] - origin[0], mid[1] - origin[1], mid[2] - origin[2]];
        let along = _dot3(rel, a_hat);
        let perp_sq = (_dot3(rel, rel) - along * along).max(0.0);
        if perp_sq.sqrt() > 0.25 {
            continue;
        }
        coaxial_spans.push((a, b));
    }
    let mut open_low = low;
    let mut open_high = high;
    let seam_tol = 0.5; // allows saddle-curve overlap on cylindrical rims
    loop {
        let mut changed = false;
        for &(a, b) in &coaxial_spans {
            if a <= open_high + seam_tol && b > open_high + POSITION_TOLERANCE_MM {
                open_high = b;
                changed = true;
            }
            if b >= open_low - seam_tol && a < open_low - POSITION_TOLERANCE_MM {
                open_low = a;
                changed = true;
            }
        }
        if !changed {
            break;
        }
    }

    let closed_end = |end: f64| -> bool {
        let p_end = axis_point(end);
        for face in faces {
            if !is_dict(face) || in_ids(face) || get_str(face, "type") != Some("plane") {
                continue;
            }
            let Some((nx, ny, nz)) = _unit_vector(get(face, "normal")).or_else(|| _unit_vector(get(face, "outward_normal"))) else {
                continue;
            };
            let n = [nx, ny, nz];
            if _dot3(n, a_hat).abs() < 0.999 {
                continue;
            }
            let Some(center) = _point3(get(face, "center")) else { continue };
            let t_face = _dot3(center, a_hat);
            if (t_face - end).abs() > 0.25 {
                continue;
            }
            let rel = [center[0] - p_end[0], center[1] - p_end[1], center[2] - p_end[2]];
            let along = _dot3(rel, a_hat);
            let perp = (_dot3(rel, rel) - along * along).max(0.0).sqrt();
            if perp > radius + POSITION_TOLERANCE_MM {
                continue;
            }
            // A true blind hole floor lies inside the hole cross-section and covers the centerline.
            // A larger outer/entry face perpendicular to the angled hole has an inner loop or area >> disc_area.
            if let Some(area) = _number(get(face, "area")) {
                if area < 0.85 * disc_area || area > 1.35 * disc_area {
                    continue;
                }
            }
            if let Some((blo, bhi)) = _bbox3(face) {
                let mut max_r = 0.0f64;
                for xi in [blo[0], bhi[0]] {
                    for yi in [blo[1], bhi[1]] {
                        for zi in [blo[2], bhi[2]] {
                            let d = [xi - p_end[0], yi - p_end[1], zi - p_end[2]];
                            let a_proj = _dot3(d, a_hat);
                            let r_perp = (_dot3(d, d) - a_proj * a_proj).max(0.0).sqrt();
                            if r_perp > max_r {
                                max_r = r_perp;
                            }
                        }
                    }
                }
                // A square bbox around a circle of radius R has corner distance sqrt(2) * R.
                if max_r > std::f64::consts::SQRT_2 * (radius + POSITION_TOLERANCE_MM) + 0.25 {
                    continue;
                }
            }
            if _plane_covers_3d(face, p_end, n) == Some(false) {
                continue;
            }
            return true;
        }
        false
    };

    let blocked_ray = |effective_end: f64, sign: i64| -> (bool, f64) {
        let sign_f = sign as f64;
        let dir = [sign_f * a_hat[0], sign_f * a_hat[1], sign_f * a_hat[2]];
        let p_end = axis_point(effective_end);
        // Track the outer boundary coordinate of the part along `a_hat` at this end
        let mut outer_bound = effective_end;
        let mut is_blocked = false;

        // 1. Check external cylinders perpendicular to `a_hat` (e.g. outer OD of a circular hub)
        for face in faces {
            if !is_dict(face) || in_ids(face) {
                continue;
            }
            if get_str(face, "type") != Some("cylinder") || get_str(face, "material_side") != Some("external") {
                continue;
            }
            let Some((cx_a, cy_a, cz_a)) = _unit_vector(get(face, "axis")) else { continue };
            let c_axis = [cx_a, cy_a, cz_a];
            if _dot3(c_axis, a_hat).abs() > 0.02 {
                continue;
            }
            let analytic = get(face, "analytic_geometry");
            let cyl_r = _number(get(analytic, "radius_mm"))
                .or_else(|| _number(get(face, "diameter")).map(|d| d * 0.5))
                .unwrap_or(0.0);
            if cyl_r <= 0.0 {
                continue;
            }
            let Some(cyl_o) = _point3(get(analytic, "axis_origin_mm")).or_else(|| _point3(get(face, "center"))) else {
                continue;
            };
            let Some((blo, bhi)) = _bbox3(face) else { continue };
            // Check axial range of the external cylinder covers the hole point along `c_axis`
            let mut c_lo = f64::INFINITY;
            let mut c_hi = f64::NEG_INFINITY;
            for xi in [blo[0], bhi[0]] {
                for yi in [blo[1], bhi[1]] {
                    for zi in [blo[2], bhi[2]] {
                        let proj = _dot3([xi, yi, zi], c_axis);
                        c_lo = c_lo.min(proj);
                        c_hi = c_hi.max(proj);
                    }
                }
            }
            let h_c = _dot3(p_end, c_axis);
            if h_c < c_lo - POSITION_TOLERANCE_MM || h_c > c_hi + POSITION_TOLERANCE_MM {
                continue;
            }
            // Transverse vector perpendicular to both `c_axis` and `a_hat`
            let w_vec = [
                c_axis[1] * a_hat[2] - c_axis[2] * a_hat[1],
                c_axis[2] * a_hat[0] - c_axis[0] * a_hat[2],
                c_axis[0] * a_hat[1] - c_axis[1] * a_hat[0],
            ];
            let rel = [p_end[0] - cyl_o[0], p_end[1] - cyl_o[1], p_end[2] - cyl_o[2]];
            let offset = _dot3(rel, w_vec).abs();
            if offset >= cyl_r - POSITION_TOLERANCE_MM {
                continue;
            }
            let delta = (cyl_r * cyl_r - offset * offset).max(0.0).sqrt();
            let t_cyl = _dot3(cyl_o, a_hat);
            let wall = t_cyl + sign_f * delta;
            let hit_pt = axis_point(wall);
            let in_box = hit_pt[0] >= blo[0] - 0.5
                && hit_pt[0] <= bhi[0] + 0.5
                && hit_pt[1] >= blo[1] - 0.5
                && hit_pt[1] <= bhi[1] + 0.5
                && hit_pt[2] >= blo[2] - 0.5
                && hit_pt[2] <= bhi[2] + 0.5;
            if !in_box {
                continue;
            }
            let beyond = (wall - effective_end) * sign_f;
            if beyond > 0.6 {
                is_blocked = true;
            } else if beyond >= -0.6 {
                // Hole breaks right out of this outer cylinder; snap approach plane to exact OD
                if (wall - outer_bound) * sign_f > 0.0 {
                    outer_bound = wall;
                }
            }
        }

        // 2. Check planes beyond `effective_end` along `dir`
        for face in faces {
            if !is_dict(face) || in_ids(face) || get_str(face, "type") != Some("plane") {
                continue;
            }
            let Some((nx, ny, nz)) = _unit_vector(get(face, "normal")).or_else(|| _unit_vector(get(face, "outward_normal"))) else {
                continue;
            };
            let n = [nx, ny, nz];
            let denom = _dot3(n, dir);
            if denom.abs() < 0.05 {
                continue;
            }
            let Some(center) = _point3(get(face, "center")) else { continue };
            let Some((blo, bhi)) = _bbox3(face) else { continue };
            let dist = _dot3([center[0] - p_end[0], center[1] - p_end[1], center[2] - p_end[2]], n) / denom;
            if dist <= 0.6 {
                continue;
            }
            let hit = [p_end[0] + dist * dir[0], p_end[1] + dist * dir[1], p_end[2] + dist * dir[2]];
            if hit[0] >= blo[0] - POSITION_TOLERANCE_MM
                && hit[0] <= bhi[0] + POSITION_TOLERANCE_MM
                && hit[1] >= blo[1] - POSITION_TOLERANCE_MM
                && hit[1] <= bhi[1] + POSITION_TOLERANCE_MM
                && hit[2] >= blo[2] - POSITION_TOLERANCE_MM
                && hit[2] <= bhi[2] + POSITION_TOLERANCE_MM
            {
                // Check polygon loops for BOTH cardinal and non-cardinal planes so openings/holes
                // pierced through an angled or flat entry face do not falsely block the ray.
                if let Some((card_ax, _)) = _cardinal_axis(get(face, "normal")) {
                    if let Ok((first, second)) = _transverse(card_ax) {
                        let u_hit = hit[_xyz(first)];
                        let v_hit = hit[_xyz(second)];
                        if _plane_covers(face, u_hit, v_hit).ok().flatten() == Some(false) {
                            continue;
                        }
                    }
                } else if _plane_covers_3d(face, hit, n) == Some(false) {
                    continue;
                }
                // If an oblique entry face has no loop polygons and faces outward along `dir`,
                // the cylinder's centerline span can stop short of the elliptical mouth by up to
                // `radius * tan(theta)` — treat that face as the entry plane, not blocking material.
                let has_loops = items_if_list(get(face, "loops")).iter().any(|l| {
                    is_dict(l) && matches!(get(l, "points_3d"), Value::Array(pts) if pts.len() >= 3)
                });
                if !has_loops && denom > 0.05 {
                    let oblique_slack = radius * (1.0 - denom * denom).max(0.0).sqrt() / denom.max(0.1) + 0.6;
                    if dist <= oblique_slack {
                        let wall = effective_end + sign_f * dist;
                        if (wall - outer_bound) * sign_f > 0.0 {
                            outer_bound = wall;
                        }
                        continue;
                    }
                }
                is_blocked = true;
            }
        }

        (is_blocked, outer_bound)
    };

    let far_end_clearance_3d = |effective_end: f64, sign: i64| -> Option<f64> {
        let sign_f = sign as f64;
        let dir = [sign_f * a_hat[0], sign_f * a_hat[1], sign_f * a_hat[2]];
        let p_end = axis_point(effective_end);
        let mut min_clear = f64::INFINITY;
        for face in faces {
            if !is_dict(face) || in_ids(face) {
                continue;
            }
            let ftype = get_str(face, "type");
            if ftype == Some("cylinder") {
                let Some((cx_a, cy_a, cz_a)) = _unit_vector(get(face, "axis")) else { continue };
                let c_axis = [cx_a, cy_a, cz_a];
                let analytic = get(face, "analytic_geometry");
                let cyl_r = _number(get(analytic, "radius_mm"))
                    .or_else(|| _number(get(face, "diameter")).map(|d| d * 0.5))
                    .unwrap_or(0.0);
                if cyl_r <= 0.0 {
                    continue;
                }
                if _dot3(c_axis, a_hat).abs() > 0.999 && get_str(face, "material_side") == Some("internal") {
                    if cyl_r * 2.0 < diameter - POSITION_TOLERANCE_MM {
                        if let Some((a, b, mid)) = _cyl_axial_span_3d(face, a_hat, cyl_r * 2.0) {
                            let rel = [mid[0] - origin[0], mid[1] - origin[1], mid[2] - origin[2]];
                            let along = _dot3(rel, a_hat);
                            let perp = (_dot3(rel, rel) - along * along).max(0.0).sqrt();
                            if perp <= 0.25 {
                                let abuts = if sign > 0 {
                                    a <= effective_end + POSITION_TOLERANCE_MM && b > effective_end + POSITION_TOLERANCE_MM
                                } else {
                                    b >= effective_end - POSITION_TOLERANCE_MM && a < effective_end - POSITION_TOLERANCE_MM
                                };
                                if abuts {
                                    return None;
                                }
                            }
                        }
                    }
                    continue;
                }
                if _dot3(c_axis, a_hat).abs() > 0.02 {
                    continue;
                }
                let Some(cyl_o) = _point3(get(analytic, "axis_origin_mm")).or_else(|| _point3(get(face, "center"))) else {
                    continue;
                };
                let Some((blo, bhi)) = _bbox3(face) else { continue };
                let mut c_lo = f64::INFINITY;
                let mut c_hi = f64::NEG_INFINITY;
                for xi in [blo[0], bhi[0]] {
                    for yi in [blo[1], bhi[1]] {
                        for zi in [blo[2], bhi[2]] {
                            let proj = _dot3([xi, yi, zi], c_axis);
                            c_lo = c_lo.min(proj);
                            c_hi = c_hi.max(proj);
                        }
                    }
                }
                let h_c = _dot3(p_end, c_axis);
                if h_c < c_lo - POSITION_TOLERANCE_MM || h_c > c_hi + POSITION_TOLERANCE_MM {
                    continue;
                }
                let w_vec = [
                    c_axis[1] * a_hat[2] - c_axis[2] * a_hat[1],
                    c_axis[2] * a_hat[0] - c_axis[0] * a_hat[2],
                    c_axis[0] * a_hat[1] - c_axis[1] * a_hat[0],
                ];
                let rel = [p_end[0] - cyl_o[0], p_end[1] - cyl_o[1], p_end[2] - cyl_o[2]];
                let offset = _dot3(rel, w_vec).abs();
                if offset >= cyl_r - POSITION_TOLERANCE_MM {
                    continue;
                }
                let delta = (cyl_r * cyl_r - offset * offset).max(0.0).sqrt();
                let t_cyl = _dot3(cyl_o, a_hat);
                let wall = t_cyl + sign_f * delta;
                let beyond = (wall - effective_end) * sign_f;
                if beyond > 0.6 {
                    let hit_pt = axis_point(wall);
                    let in_box = hit_pt[0] >= blo[0] - 0.5
                        && hit_pt[0] <= bhi[0] + 0.5
                        && hit_pt[1] >= blo[1] - 0.5
                        && hit_pt[1] <= bhi[1] + 0.5
                        && hit_pt[2] >= blo[2] - 0.5
                        && hit_pt[2] <= bhi[2] + 0.5;
                    if in_box {
                        min_clear = min_clear.min(beyond);
                    }
                }
            } else if ftype == Some("plane") {
                let Some((nx, ny, nz)) = _unit_vector(get(face, "normal")).or_else(|| _unit_vector(get(face, "outward_normal"))) else {
                    continue;
                };
                let n = [nx, ny, nz];
                let denom = _dot3(n, dir);
                if denom.abs() < 0.05 {
                    continue;
                }
                let Some(center) = _point3(get(face, "center")) else { continue };
                let Some((blo, bhi)) = _bbox3(face) else { continue };
                let dist = _dot3([center[0] - p_end[0], center[1] - p_end[1], center[2] - p_end[2]], n) / denom;
                if dist < -POSITION_TOLERANCE_MM {
                    continue;
                }
                let hit = [p_end[0] + dist * dir[0], p_end[1] + dist * dir[1], p_end[2] + dist * dir[2]];
                if hit[0] >= blo[0] - POSITION_TOLERANCE_MM
                    && hit[0] <= bhi[0] + POSITION_TOLERANCE_MM
                    && hit[1] >= blo[1] - POSITION_TOLERANCE_MM
                    && hit[1] <= bhi[1] + POSITION_TOLERANCE_MM
                    && hit[2] >= blo[2] - POSITION_TOLERANCE_MM
                    && hit[2] <= bhi[2] + POSITION_TOLERANCE_MM
                {
                    if _plane_covers_3d(face, hit, n) == Some(false) {
                        continue;
                    }
                    if dist <= 0.6 {
                        if denom < -0.5 {
                            return None;
                        }
                        continue;
                    }
                    min_clear = min_clear.min(dist);
                }
            }
        }
        if min_clear.is_finite() && min_clear > POSITION_TOLERANCE_MM {
            Some(min_clear)
        } else {
            None
        }
    };

    let mut directions: Vec<Value> = Vec::new();
    let mut approach_planes = Dict::new();
    let mut notes: Vec<String> = Vec::new();
    let mut cavity_open_ends = 0usize;
    let mut cavity_clearance: Option<f64> = None;
    for (end, open_end, sign, sel) in [
        (high, open_high, 1i64, &pos_sel),
        (low, open_low, -1i64, &neg_sel),
    ] {
        let extended = (open_end - end) * (sign as f64) > POSITION_TOLERANCE_MM;
        if (!extended && closed_end(end)) || (extended && closed_end(open_end)) {
            continue;
        }
        let (is_blocked, outer_bound) = blocked_ray(open_end, sign);
        if is_blocked {
            if let Some(clear) = far_end_clearance_3d(open_end, sign) {
                cavity_open_ends += 1;
                cavity_clearance = Some(cavity_clearance.map_or(clear, |prev| py_min2(prev, clear)));
            }
            notes.push(format!("Material covers the {sel} end of the hole."));
            continue;
        }
        directions.push(Value::String(sel.clone()));
        approach_planes.insert(sel.clone(), num_f(py_round(outer_bound, 4)));
    }
    if directions.is_empty() {
        notes.push("No open end of the angled hole can be reached along its axis.".to_string());
    }
    let far_end_open = directions.len() == 2 || (directions.len() == 1 && cavity_open_ends == 1);
    let note = notes.join(" ");
    let mut out = json!({
        "directions": directions,
        "indexed": true,
        "axial_range_mm": [num_f(py_round(low, 4)), num_f(py_round(high, 4))],
        "approach_planes": Value::Object(approach_planes),
        "far_end_open": far_end_open,
        "note": if note.is_empty() { Value::Null } else { Value::String(note) }
    });
    if let Some(clear) = cavity_clearance.filter(|_| far_end_open && directions.len() == 1) {
        if let Value::Object(map) = &mut out {
            map.insert("far_clearance_mm".into(), num_f(py_round(clear, 4)));
        }
    }
    Ok(out)
}

// py: backend/app/services/milling_setup_plan.py::hole_access @ 3677a352c833
/// The open, reachable ends of a hole from its B-rep cylinder faces and the planes around it.
pub fn hole_access(hole: &Value, faces: &[Value]) -> ScResult<Value> {
    let cardinal = _cardinal_axis(get(hole, "axis"));
    let axis = match cardinal {
        None => {
            return indexed_hole_access(hole, faces);
        }
        Some((axis, _)) => axis,
    };
    let ids_source = or(get(hole, "source_face_ids"), &NONE);
    let ids_values = if truthy(ids_source) { _py_iter(ids_source) } else { vec![get(hole, "face_id").clone()] };
    let ids: IndexSet<String> = ids_values.iter().filter(|value| truthy(value)).map(py_str).collect();
    let in_ids = |face: &Value| ids.contains(&py_str(get(face, "id")));
    let own: Vec<&Value> = faces
        .iter()
        .filter(|face| is_dict(face) && in_ids(face) && matches!(get_str(face, "type"), Some("cylinder" | "cone")))
        .collect();
    let mut ranges: Vec<(f64, f64)> = Vec::new();
    for face in &own {
        let analytic = get(face, "analytic_geometry");
        let values: Vec<Option<f64>> = as_list(get(analytic, "axial_range_mm")).iter().map(_number).collect();
        if values.len() == 2 && values.iter().all(|item| item.is_some()) {
            let (a, b) = (values[0].unwrap(), values[1].unwrap());
            ranges.push(if b < a { (b, a) } else { (a, b) });
        }
    }
    let center = get(hole, "center");
    let diameter = _number(get(hole, "diameter"));
    let (first, second) = _transverse(axis)?;
    let (u, v) = (_number(get(center, first)), _number(get(center, second)));
    if ranges.is_empty() || !num_truthy(diameter) || u.is_none() || v.is_none() {
        return Ok(json!({"directions": null, "note": "The hole has no B-rep cylinder range."}));
    }
    let (diameter, u, v) = (diameter.unwrap(), u.unwrap(), v.unwrap());
    let low = ranges[1..].iter().fold(ranges[0].0, |acc, item| py_min2(acc, item.0));
    let high = ranges[1..].iter().fold(ranges[0].1, |acc, item| py_max2(acc, item.1));
    let radius = diameter / 2.0 + POSITION_TOLERANCE_MM;
    let disc_area = std::f64::consts::PI * (diameter / 2.0).powf(2.0);

    let closed = |end: f64| -> bool {
        for face in faces {
            if !is_dict(face) || in_ids(face) || !is_dict(get(face, "bbox")) {
                continue;
            }
            let box_ = get(face, "bbox");
            let (lo, hi) = (_number(get(box_, &format!("{axis}_min"))), _number(get(box_, &format!("{axis}_max"))));
            let limits: Vec<Option<f64>> = [first, second]
                .iter()
                .flat_map(|name| ["min", "max"].map(|side| _number(get(box_, &format!("{name}_{side}")))))
                .collect();
            if lo.is_none() || hi.is_none() || limits.iter().any(|item| item.is_none()) {
                continue;
            }
            let (lo, hi) = (lo.unwrap(), hi.unwrap());
            let limits: Vec<f64> = limits.iter().map(|item| item.unwrap()).collect();
            if py_min2((lo - end).abs(), (hi - end).abs()) > POSITION_TOLERANCE_MM {
                continue;
            }
            // A face inside the hole at this end that crosses the hole axis is the hole floor (plane or drill point).
            // The box of a round floor is the square round the hole circle: the test is the square, not the circle
            // (d2o#2060). A cylinder is never a floor (0.0.126.0, a Ø25 mm bore in five segments).
            let kind = get(face, "type");
            if kind.as_str() == Some("cylinder") {
                continue;
            }
            let middles = [u, u, v, v];
            if !(limits.iter().zip(middles.iter()).all(|(limit, middle)| (limit - middle).abs() <= radius)
                && limits[0] <= u
                && u <= limits[1]
                && limits[2] <= v
                && v <= limits[3])
            {
                continue;
            }
            let span = py_max2(limits[1] - limits[0], limits[3] - limits[2]);
            let area = _number(get(face, "area"));
            if kind.as_str() == Some("plane") {
                // Only a plane square to the hole axis sitting at `end` that actually covers the hole
                // centerline (never an annular ring or pierced face) can close the hole.
                let face_axis = get(face, "axis");
                if !face_axis.is_null() && face_axis.as_str() != Some(axis) {
                    continue;
                }
                if (lo - end).abs() > POSITION_TOLERANCE_MM || (hi - end).abs() > POSITION_TOLERANCE_MM {
                    continue;
                }
                if _plane_covers(face, u, v).ok().flatten() == Some(false) {
                    continue;
                }
                return true;
            }
            if kind.as_str() == Some("cone") {
                // Never mark open entry/exit chamfers or non-coaxial tapered outer faces as closed floors (#2220).
                if !get(face, "axis").is_null() {
                    match _cardinal_axis(get(face, "axis")) {
                        Some(cone_axis) if cone_axis.0 == axis => {}
                        _ => continue,
                    }
                }
                if let Some(area) = area {
                    if area < 0.5 * disc_area {
                        continue;
                    }
                } else if span > diameter + 0.02 {
                    continue;
                }
                return true;
            }
            // Curved/freeform edge blends at a radial hole mouth have small ring area or flare wider than the hole;
            // a true closed spherical/curved blind bottom covers at least the hole cross-section.
            if let Some(area) = area {
                if area < 0.85 * disc_area {
                    continue;
                }
            } else if span > diameter + 0.02 {
                continue;
            }
            return true;
        }
        false
    };

    let blocked = |end: f64, sign: i64| -> ScResult<bool> {
        let sign_f = sign as f64;
        let rim_r = (diameter * 0.5 - 0.25).max(0.0);
        let rim_pts: Vec<(f64, f64)> = if rim_r > POSITION_TOLERANCE_MM {
            (0..8)
                .map(|k| {
                    let theta = (k as f64) * std::f64::consts::FRAC_PI_4;
                    (u + rim_r * theta.cos(), v + rim_r * theta.sin())
                })
                .collect()
        } else {
            Vec::new()
        };
        for plane in _planes(faces) {
            if _item(plane, "axis")?.as_str() != Some(axis) {
                continue;
            }
            let coordinate = py_float(_item(plane, "coordinate")?)?;
            if (coordinate - end) * sign_f <= POSITION_TOLERANCE_MM {
                continue;
            }
            if _plane_covers(plane, u, v)? == Some(true) {
                return Ok(true);
            }
            // A full coaxial annular roof plane overhanging the hole rim (e.g. a narrower upper
            // bore step or retaining lip) leaves centerline (u, v) open while blocking a 3-axis
            // tool of diameter `diameter` from approaching along `sign`.
            if !rim_pts.is_empty() {
                let mut all_rim_covered = true;
                for &(pu, pv) in &rim_pts {
                    if _plane_covers(plane, pu, pv)? != Some(true) {
                        all_rim_covered = false;
                        break;
                    }
                }
                if all_rim_covered {
                    return Ok(true);
                }
            }
        }
        // A narrower coaxial internal cylinder along the approach path (e.g. a Ø35/Ø37 neck above a
        // Ø47 bearing bore, or a Ø47 retaining lip in front of a Ø49.5 internal snap-ring groove)
        // physically prevents a straight 3-axis cutter from reaching this bore from `sign`.
        for face in faces {
            if !is_dict(face) || in_ids(face) {
                continue;
            }
            if get_str(face, "type") != Some("cylinder") || get_str(face, "material_side") != Some("internal") {
                continue;
            }
            if _cardinal_axis(get(face, "axis")).map(|c| c.0) != Some(axis) {
                continue;
            }
            let analytic = get(face, "analytic_geometry");
            let other_diam = _number(get(face, "diameter"))
                .or_else(|| _number(get(analytic, "radius_mm")).map(|r| r * 2.0));
            let Some(other_diam) = other_diam else { continue };
            if other_diam >= diameter - 0.15 {
                continue;
            }
            let (cu, cv) = match get(analytic, "axis_origin_mm") {
                Value::Array(items) if items.len() == 3 => (_number(&items[_xyz(first)]), _number(&items[_xyz(second)])),
                _ => {
                    let c = get(face, "center");
                    (_number(get(c, first)), _number(get(c, second)))
                }
            };
            let (Some(cu), Some(cv)) = (cu, cv) else { continue };
            if (cu - u).abs() > POSITION_TOLERANCE_MM || (cv - v).abs() > POSITION_TOLERANCE_MM {
                continue;
            }
            let axial: Vec<Option<f64>> = as_list(get(analytic, "axial_range_mm")).iter().map(_number).collect();
            let span = if axial.len() == 2 && axial.iter().all(|item| item.is_some()) {
                let (a, b) = (axial[0].unwrap(), axial[1].unwrap());
                Some((py_min2(a, b), py_max2(a, b)))
            } else {
                let b = get(face, "bbox");
                match (_number(get(b, &format!("{axis}_min"))), _number(get(b, &format!("{axis}_max")))) {
                    (Some(a), Some(b)) => Some((py_min2(a, b), py_max2(a, b))),
                    _ => None,
                }
            };
            if let Some((a, b)) = span {
                let lies_ahead = if sign > 0 {
                    b > end + POSITION_TOLERANCE_MM && a >= end - POSITION_TOLERANCE_MM
                } else {
                    a < end - POSITION_TOLERANCE_MM && b <= end + POSITION_TOLERANCE_MM
                };
                if lies_ahead {
                    return Ok(true);
                }
            }
        }
        // An external cylinder perpendicular to the hole axis (e.g. the opposite OD wall of a turned sleeve)
        // blocks drilling a single-wall radial hole from across the opposite curved wall (#2236).
        let coord = |name: &str| if name == first { u } else { v };
        for face in faces {
            if !is_dict(face) || in_ids(face) {
                continue;
            }
            if get_str(face, "type") != Some("cylinder") || get_str(face, "material_side") != Some("external") {
                continue;
            }
            let c_axis = match _cardinal_axis(get(face, "axis")) {
                Some(card) if card.0 != axis => card.0,
                _ => continue,
            };
            let w_axis = ["x", "y", "z"].into_iter().find(|name| *name != axis && *name != c_axis).unwrap();
            let analytic = get(face, "analytic_geometry");
            let cyl_r = or_num(
                _number(get(analytic, "radius_mm")),
                Some(or_num(_number(get(face, "diameter")), Some(0.0)).unwrap() / 2.0),
            )
            .unwrap();
            if !num_truthy(Some(cyl_r)) || cyl_r <= 0.0 {
                continue;
            }
            let origin = get(analytic, "axis_origin_mm");
            let (c_along, c_w) = match origin {
                Value::Array(items) if items.len() == 3 => (_number(&items[_xyz(axis)]), _number(&items[_xyz(w_axis)])),
                _ => {
                    let cyl_c = get(face, "center");
                    (_number(get(cyl_c, axis)), _number(get(cyl_c, w_axis)))
                }
            };
            let (c_along, c_w) = match (c_along, c_w) {
                (Some(a), Some(b)) => (a, b),
                _ => continue,
            };
            let axial: Vec<Option<f64>> = as_list(get(analytic, "axial_range_mm")).iter().map(_number).collect();
            let box_ = get(face, "bbox");
            let (z_lo, z_hi) = if axial.len() == 2 && axial.iter().all(|item| item.is_some()) {
                let (a, b) = (axial[0].unwrap(), axial[1].unwrap());
                if b < a {
                    (b, a)
                } else {
                    (a, b)
                }
            } else {
                match (_number(get(box_, &format!("{c_axis}_min"))), _number(get(box_, &format!("{c_axis}_max")))) {
                    (Some(a), Some(b)) => (a, b),
                    _ => continue,
                }
            };
            let (h_c, h_w) = (coord(c_axis), coord(w_axis));
            if !(z_lo - POSITION_TOLERANCE_MM <= h_c && h_c <= z_hi + POSITION_TOLERANCE_MM) {
                continue;
            }
            let offset = (h_w - c_w).abs();
            if offset >= cyl_r - POSITION_TOLERANCE_MM {
                continue;
            }
            let delta = py_max2(cyl_r * cyl_r - offset * offset, 0.0).sqrt();
            let wall = c_along + sign_f * delta;
            if (wall - end) * sign_f <= POSITION_TOLERANCE_MM {
                continue;
            }
            let (b_lo, b_hi) = (_number(get(box_, &format!("{axis}_min"))), _number(get(box_, &format!("{axis}_max"))));
            if let (Some(b_lo), Some(b_hi)) = (b_lo, b_hi) {
                if !(b_lo - POSITION_TOLERANCE_MM <= wall && wall <= b_hi + POSITION_TOLERANCE_MM) {
                    continue;
                }
            }
            // If this end of the hole opens directly into a flat outward-facing face along `sign`
            // (e.g. a top slot floor milled into a cylinder, PT-008951 F22 opening into F15/F17),
            // the cylinder surface at `(u, v)` was milled away unless an inward-facing overhang sits
            // strictly between `end` and `wall` at `(u, v)`.
            let sign_prefix = if sign > 0 { "+" } else { "-" };
            let opp_prefix = if sign > 0 { "-" } else { "+" };
            let opens_into_outward_plane = _planes(faces).into_iter().any(|plane| {
                if _item(plane, "axis").ok().and_then(|v| v.as_str()) != Some(axis) {
                    return false;
                }
                let side_str = py_str(or(or(get(plane, "outward_side"), get(plane, "side")), &json!("")));
                if !side_str.starts_with(sign_prefix) {
                    return false;
                }
                let Some(coord_p) = _number(get(plane, "coordinate")) else {
                    return false;
                };
                if (coord_p - end).abs() > POSITION_TOLERANCE_MM {
                    return false;
                }
                let pb = get(plane, "bbox");
                let (Some(u0), Some(u1), Some(v0), Some(v1)) = (
                    _number(get(pb, &format!("{first}_min"))),
                    _number(get(pb, &format!("{first}_max"))),
                    _number(get(pb, &format!("{second}_min"))),
                    _number(get(pb, &format!("{second}_max"))),
                ) else {
                    return false;
                };
                u0 - radius <= u && u <= u1 + radius && v0 - radius <= v && v <= v1 + radius
            });
            if opens_into_outward_plane {
                let (span_lo, span_hi) = (py_min2(end, wall), py_max2(end, wall));
                let has_overhang_between = faces.iter().any(|other| {
                    if !is_dict(other) || in_ids(other) || std::ptr::eq(other, face) {
                        return false;
                    }
                    let okind = get_str(other, "type").unwrap_or("");
                    if okind == "plane" {
                        if get_str(other, "axis") != Some(axis) {
                            return false;
                        }
                        let oside = py_str(or(or(get(other, "outward_side"), get(other, "side")), &json!("")));
                        if !oside.starts_with(opp_prefix) {
                            return false;
                        }
                        let Some(oc) = _number(get(other, "coordinate")) else {
                            return false;
                        };
                        if !(span_lo + POSITION_TOLERANCE_MM < oc && oc < span_hi - POSITION_TOLERANCE_MM) {
                            return false;
                        }
                        return _plane_covers(other, u, v).ok().flatten() == Some(true);
                    }
                    if matches!(okind, "cylinder" | "cone" | "torus" | "sphere" | "freeform") {
                        if get_str(other, "material_side") == Some("external") && okind == "cylinder" {
                            return false;
                        }
                        let ob = get(other, "bbox");
                        let (Some(a0), Some(a1), Some(u0), Some(u1), Some(v0), Some(v1)) = (
                            _number(get(ob, &format!("{axis}_min"))),
                            _number(get(ob, &format!("{axis}_max"))),
                            _number(get(ob, &format!("{first}_min"))),
                            _number(get(ob, &format!("{first}_max"))),
                            _number(get(ob, &format!("{second}_min"))),
                            _number(get(ob, &format!("{second}_max"))),
                        ) else {
                            return false;
                        };
                        let overlaps_span = a1 > span_lo + POSITION_TOLERANCE_MM && a0 < span_hi - POSITION_TOLERANCE_MM;
                        let covers_uv = u0 - POSITION_TOLERANCE_MM <= u
                            && u <= u1 + POSITION_TOLERANCE_MM
                            && v0 - POSITION_TOLERANCE_MM <= v
                            && v <= v1 + POSITION_TOLERANCE_MM;
                        return overlaps_span && covers_uv;
                    }
                    false
                });
                if !has_overhang_between {
                    continue;
                }
            }
            return Ok(true);
        }
        Ok(false)
    };

    // A stepped/counterbored hole's inner bore (e.g. a Ø14.5 mm inner step behind a Ø16 mm outer
    // radial counterbore) or chamfered/countersunk cross-hole is accessible along its axis through
    // any abutting equal-or-larger coaxial internal cylinder or entry cone/countersink. Extend each
    // end across coaxial counterbores/cones before testing external wall obstruction so an outer
    // cylindrical rim already broken by the counterbore or entry chamfer does not falsely block it.
    let mut coaxial_spans: Vec<(f64, f64)> = Vec::new();
    for face in faces {
        if !is_dict(face) || in_ids(face) {
            continue;
        }
        let ftype = get_str(face, "type");
        let is_internal_cyl = ftype == Some("cylinder") && get_str(face, "material_side") == Some("internal");
        let is_internal_cone = ftype == Some("cone") && get_str(face, "material_side") != Some("external");
        if !is_internal_cyl && !is_internal_cone {
            continue;
        }
        if _cardinal_axis(get(face, "axis")).map(|c| c.0) != Some(axis) {
            continue;
        }
        let analytic = get(face, "analytic_geometry");
        let other_diam = _number(get(face, "diameter"))
            .or_else(|| _number(get(analytic, "radius_mm")).map(|r| r * 2.0))
            .or_else(|| _number(get(analytic, "major_radius_mm")).map(|r| r * 2.0))
            .or_else(|| {
                if is_internal_cone {
                    let b = get(face, "bbox");
                    let d1 = _number(get(b, &format!("{first}_max"))).zip(_number(get(b, &format!("{first}_min")))).map(|(hi, lo)| hi - lo);
                    let d2 = _number(get(b, &format!("{second}_max"))).zip(_number(get(b, &format!("{second}_min")))).map(|(hi, lo)| hi - lo);
                    match (d1, d2) {
                        (Some(a), Some(b)) => Some(py_max2(a, b)),
                        (a, b) => a.or(b),
                    }
                } else {
                    None
                }
            });
        let Some(other_diam) = other_diam else { continue };
        if other_diam + POSITION_TOLERANCE_MM < diameter {
            continue;
        }
        let (cu, cv) = match get(analytic, "axis_origin_mm") {
            Value::Array(items) if items.len() == 3 => (_number(&items[_xyz(first)]), _number(&items[_xyz(second)])),
            _ => {
                let c = get(face, "center");
                (_number(get(c, first)), _number(get(c, second)))
            }
        };
        let (Some(cu), Some(cv)) = (cu, cv) else { continue };
        if (cu - u).abs() > POSITION_TOLERANCE_MM || (cv - v).abs() > POSITION_TOLERANCE_MM {
            continue;
        }
        let axial: Vec<Option<f64>> = as_list(get(analytic, "axial_range_mm")).iter().map(_number).collect();
        let span = if axial.len() == 2 && axial.iter().all(|item| item.is_some()) {
            let (a, b) = (axial[0].unwrap(), axial[1].unwrap());
            if b < a { (b, a) } else { (a, b) }
        } else {
            let b = get(face, "bbox");
            match (_number(get(b, &format!("{axis}_min"))), _number(get(b, &format!("{axis}_max")))) {
                (Some(a), Some(b)) if b >= a => (a, b),
                (Some(a), Some(b)) => (b, a),
                _ => continue,
            }
        };
        coaxial_spans.push(span);
    }
    let mut open_low = low;
    let mut open_high = high;
    loop {
        let mut changed = false;
        for &(a, b) in &coaxial_spans {
            if a <= open_high + POSITION_TOLERANCE_MM && b > open_high + POSITION_TOLERANCE_MM {
                open_high = b;
                changed = true;
            }
            if b >= open_low - POSITION_TOLERANCE_MM && a < open_low - POSITION_TOLERANCE_MM {
                open_low = a;
                changed = true;
            }
        }
        if !changed {
            break;
        }
    }

    // When an open (unclosed) hole end is blocked externally by a far wall (e.g. a radial cross-hole
    // breaking into an internal bore inside a flanged shaft), verify it is not capped by a planar
    // shoulder or narrower coaxial step at `effective_end`, and return the open cavity clearance to
    // the nearest solid wall along `sign`.
    let far_end_clearance = |effective_end: f64, sign: i64| -> ScResult<Option<f64>> {
        let sign_f = sign as f64;
        let opp_prefix = if sign > 0 { "-" } else { "+" };
        let rim_r = (diameter / 2.0) * 0.85;
        let mut rim_pts = Vec::with_capacity(9);
        rim_pts.push((u, v));
        for k in 0..8 {
            let theta = (k as f64) * std::f64::consts::FRAC_PI_4;
            rim_pts.push((u + rim_r * theta.cos(), v + rim_r * theta.sin()));
        }

        let mut min_clear = f64::INFINITY;
        for plane in _planes(faces) {
            if _item(plane, "axis")?.as_str() != Some(axis) {
                continue;
            }
            let coord = py_float(_item(plane, "coordinate")?)?;
            let dist = (coord - effective_end) * sign_f;
            if dist.abs() <= POSITION_TOLERANCE_MM {
                let side_str = py_str(or(or(get(plane, "outward_side"), get(plane, "side")), &json!("")));
                // A plane facing into the hole (-sign) or with unknown orientation that covers the
                // centerline or hole rim right at effective_end is a blind floor / annular shoulder.
                if side_str.is_empty() || side_str.starts_with(opp_prefix) {
                    for &(pu, pv) in &rim_pts {
                        if _plane_covers(plane, pu, pv)? == Some(true) {
                            return Ok(None);
                        }
                    }
                }
                continue;
            }
            if dist > POSITION_TOLERANCE_MM {
                let mut covers = false;
                for &(pu, pv) in &rim_pts {
                    if _plane_covers(plane, pu, pv)? == Some(true) {
                        covers = true;
                        break;
                    }
                }
                if covers {
                    min_clear = min_clear.min(dist);
                }
            }
        }

        let coord_of = |name: &str| if name == first { u } else { v };
        for face in faces {
            if !is_dict(face) || in_ids(face) || get_str(face, "type") != Some("cylinder") {
                continue;
            }
            let Some((c_axis, _)) = _cardinal_axis(get(face, "axis")) else { continue };
            let analytic = get(face, "analytic_geometry");
            let cyl_r = or_num(
                _number(get(analytic, "radius_mm")),
                Some(or_num(_number(get(face, "diameter")), Some(0.0)).unwrap() / 2.0),
            )
            .unwrap();
            if !num_truthy(Some(cyl_r)) || cyl_r <= 0.0 {
                continue;
            }
            if c_axis == axis {
                // Reject narrower coaxial internal cylinders abutting effective_end along sign (stepped shoulder).
                if get_str(face, "material_side") == Some("internal") && cyl_r * 2.0 < diameter - POSITION_TOLERANCE_MM {
                    let (cu, cv) = match get(analytic, "axis_origin_mm") {
                        Value::Array(items) if items.len() == 3 => (_number(&items[_xyz(first)]), _number(&items[_xyz(second)])),
                        _ => {
                            let c = get(face, "center");
                            (_number(get(c, first)), _number(get(c, second)))
                        }
                    };
                    if let (Some(cu), Some(cv)) = (cu, cv) {
                        if (cu - u).abs() <= POSITION_TOLERANCE_MM && (cv - v).abs() <= POSITION_TOLERANCE_MM {
                            let axial: Vec<Option<f64>> = as_list(get(analytic, "axial_range_mm")).iter().map(_number).collect();
                            let span = if axial.len() == 2 && axial.iter().all(|item| item.is_some()) {
                                let (a, b) = (axial[0].unwrap(), axial[1].unwrap());
                                Some((py_min2(a, b), py_max2(a, b)))
                            } else {
                                let b = get(face, "bbox");
                                match (_number(get(b, &format!("{axis}_min"))), _number(get(b, &format!("{axis}_max")))) {
                                    (Some(a), Some(b)) => Some((py_min2(a, b), py_max2(a, b))),
                                    _ => None,
                                }
                            };
                            if let Some((a, b)) = span {
                                let abuts = if sign > 0 {
                                    a <= effective_end + POSITION_TOLERANCE_MM && b > effective_end + POSITION_TOLERANCE_MM
                                } else {
                                    b >= effective_end - POSITION_TOLERANCE_MM && a < effective_end - POSITION_TOLERANCE_MM
                                };
                                if abuts {
                                    return Ok(None);
                                }
                            }
                        }
                    }
                }
                continue;
            }
            // Perpendicular cylinder (internal bore far wall or external OD wall).
            let w_axis = ["x", "y", "z"].into_iter().find(|name| *name != axis && *name != c_axis).unwrap();
            let origin = get(analytic, "axis_origin_mm");
            let (c_along, c_w) = match origin {
                Value::Array(items) if items.len() == 3 => (_number(&items[_xyz(axis)]), _number(&items[_xyz(w_axis)])),
                _ => {
                    let cyl_c = get(face, "center");
                    (_number(get(cyl_c, axis)), _number(get(cyl_c, w_axis)))
                }
            };
            let (Some(c_along), Some(c_w)) = (c_along, c_w) else { continue };
            let axial: Vec<Option<f64>> = as_list(get(analytic, "axial_range_mm")).iter().map(_number).collect();
            let box_ = get(face, "bbox");
            let (z_lo, z_hi) = if axial.len() == 2 && axial.iter().all(|item| item.is_some()) {
                let (a, b) = (axial[0].unwrap(), axial[1].unwrap());
                (py_min2(a, b), py_max2(a, b))
            } else {
                match (_number(get(box_, &format!("{c_axis}_min"))), _number(get(box_, &format!("{c_axis}_max")))) {
                    (Some(a), Some(b)) => (py_min2(a, b), py_max2(a, b)),
                    _ => continue,
                }
            };
            let (h_c, h_w) = (coord_of(c_axis), coord_of(w_axis));
            if !(z_lo - POSITION_TOLERANCE_MM <= h_c && h_c <= z_hi + POSITION_TOLERANCE_MM) {
                continue;
            }
            let offset = (h_w - c_w).abs();
            if offset >= cyl_r - POSITION_TOLERANCE_MM {
                continue;
            }
            let delta = py_max2(cyl_r * cyl_r - offset * offset, 0.0).sqrt();
            let wall = c_along + sign_f * delta;
            let dist = (wall - effective_end) * sign_f;
            if dist <= POSITION_TOLERANCE_MM {
                continue;
            }
            let (b_lo, b_hi) = (_number(get(box_, &format!("{axis}_min"))), _number(get(box_, &format!("{axis}_max"))));
            if let (Some(b_lo), Some(b_hi)) = (b_lo, b_hi) {
                if !(b_lo - POSITION_TOLERANCE_MM <= wall && wall <= b_hi + POSITION_TOLERANCE_MM) {
                    continue;
                }
            }
            min_clear = min_clear.min(dist);
        }

        if min_clear.is_finite() && min_clear > POSITION_TOLERANCE_MM {
            Ok(Some(min_clear))
        } else {
            Ok(None)
        }
    };

    let mut directions: Vec<Value> = Vec::new();
    let mut notes: Vec<String> = Vec::new();
    let mut cavity_open_ends = 0usize;
    let mut cavity_clearance: Option<f64> = None;
    for (end, sign) in [(high, 1i64), (low, -1i64)] {
        let effective_end = if sign > 0 { open_high } else { open_low };
        let extended = (effective_end - end) * (sign as f64) > POSITION_TOLERANCE_MM;
        if (!extended && closed(end)) || (extended && closed(effective_end)) {
            continue;
        }
        if blocked(effective_end, sign)? {
            if let Some(clear) = far_end_clearance(effective_end, sign)? {
                cavity_open_ends += 1;
                cavity_clearance = Some(cavity_clearance.map_or(clear, |prev| py_min2(prev, clear)));
            }
            notes.push(format!(
                "Material covers the {}{} end of the hole.",
                if sign > 0 { "+" } else { "-" },
                axis.to_uppercase()
            ));
            continue;
        }
        directions.push(Value::String(_face(axis, sign as f64)));
    }
    if directions.is_empty() {
        notes.push("No open end of the hole can be reached along its axis.".to_string());
    }
    let far_end_open = directions.len() == 2 || (directions.len() == 1 && cavity_open_ends == 1);
    let note = notes.join(" ");
    let mut out = json!({
        "directions": directions,
        "axial_range_mm": [num_f(py_round(low, 4)), num_f(py_round(high, 4))],
        "axis": axis,
        "far_end_open": far_end_open,
        "note": if note.is_empty() { Value::Null } else { Value::String(note) }
    });
    if let Some(clear) = cavity_clearance.filter(|_| far_end_open && directions.len() == 1) {
        if let Value::Object(map) = &mut out {
            map.insert("far_clearance_mm".into(), num_f(py_round(clear, 4)));
        }
    }
    Ok(out)
}

// py: backend/app/services/milling_setup_plan.py::_square_planes @ 3cd2b92a83f4
/// The planes square to their machine axis (a plane at an angle carries the axis nearest to its normal).
pub fn _square_planes(faces: &[Value]) -> Vec<&Value> {
    let mut found = Vec::new();
    for plane in _planes(faces) {
        let normal = if is_dict(get(plane, "normal")) { _cardinal_axis(get(plane, "normal")) } else { None };
        if get(plane, "normal").is_null() || normal.map_or(false, |n| get_str(plane, "axis") == Some(n.0)) {
            found.push(plane);
        }
    }
    found
}

// py: backend/app/services/milling_setup_plan.py::circle_points @ 22a4e134d236
/// Points (u, v) on the circle of `radius` round `centre`; with `box_` (u min, u max, v min, v max) only the
/// points inside it (the arc of an open groove). Python defaults: `box=None`, `count=24`.
pub fn circle_points(centre: (f64, f64), radius: f64, box_: Option<[f64; 4]>, count: Option<i64>) -> Vec<(f64, f64)> {
    let count = count.unwrap_or(24);
    let pi = std::f64::consts::PI;
    let points: Vec<(f64, f64)> = (0..count.max(0))
        .map(|index| {
            let angle = 2.0 * pi * index as f64 / count as f64;
            (centre.0 + radius * angle.cos(), centre.1 + radius * angle.sin())
        })
        .collect();
    let Some(b) = box_ else { return points };
    points
        .into_iter()
        .filter(|&(u, v)| {
            b[0] - POSITION_TOLERANCE_MM <= u
                && u <= b[1] + POSITION_TOLERANCE_MM
                && b[2] - POSITION_TOLERANCE_MM <= v
                && v <= b[3] + POSITION_TOLERANCE_MM
        })
        .collect()
}

// py: backend/app/services/milling_setup_plan.py::path_blocked @ 2bb0f07d9ac2
/// Part material on the way of a tool along `axis` from the `sign` side down to `far` (d2o#1934). A plane with no
/// outline covers nothing (missing data never blocks).
pub fn path_blocked(planes: &[&Value], axis: &str, sign: i64, far: f64, points: &[(f64, f64)]) -> ScResult<bool> {
    for plane in planes {
        if get(plane, "axis").as_str() != Some(axis) {
            continue;
        }
        let coordinate = _number(get(plane, "coordinate"));
        let Some(coordinate) = coordinate else { continue };
        if (coordinate - far) * sign as f64 <= POSITION_TOLERANCE_MM {
            continue;
        }
        for &(u, v) in points {
            if _plane_covers(plane, u, v)? == Some(true) {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

// py: backend/app/services/milling_setup_plan.py::groove_directions @ 5dd6b7f661b4
/// The setups along the axis of a semi-cylindrical groove from which an end mill on a circular path reaches it
/// (d2o#1934). None when the record has no axis, radius or range, or when no setup reaches it.
pub fn groove_directions(groove: &Value, faces: &[Value]) -> ScResult<Option<Vec<String>>> {
    let cardinal = _cardinal_axis(get(groove, "axis"));
    let radius = or_num(
        _number(get(groove, "radius")),
        Some(or_num(_number(get(groove, "diameter")), Some(0.0)).unwrap() / 2.0),
    )
    .unwrap();
    let (centre, box_) = (get(groove, "center"), get(groove, "bbox"));
    let Some(cardinal) = cardinal else { return Ok(None) };
    if radius <= 0.0 || !_dict_or_empty(centre) || !_dict_or_empty(box_) {
        return Ok(None);
    }
    let axis = cardinal.0;
    let (first, second) = _transverse(axis)?;
    let values: Vec<Option<f64>> = [axis, first, second]
        .iter()
        .flat_map(|name| ["min", "max"].map(|side| _number(get(box_, &format!("{name}_{side}")))))
        .collect();
    let middle = (_number(get(centre, first)), _number(get(centre, second)));
    if values.iter().any(|item| item.is_none()) || middle.0.is_none() || middle.1.is_none() {
        return Ok(None);
    }
    let values: Vec<f64> = values.iter().map(|item| item.unwrap()).collect();
    // Just inside the groove wall: the path of the outer edge of the end mill.
    let points = circle_points(
        (middle.0.unwrap(), middle.1.unwrap()),
        radius - py_min2(0.5, radius / 4.0),
        Some([values[2], values[3], values[4], values[5]]),
        None,
    );
    if points.is_empty() {
        return Ok(None);
    }
    let planes = _square_planes(faces);
    let mut found = Vec::new();
    for (sign, far) in [(1i64, values[0]), (-1i64, values[1])] {
        if !path_blocked(&planes, axis, sign, far, &points)? {
            found.push(_face(axis, sign as f64));
        }
    }
    Ok(if found.is_empty() { None } else { Some(found) })
}

// py: backend/app/services/milling_setup_plan.py::groove_open_side @ b45e6f5fc991
/// The setup face across the axis of a half-open groove on its open side. None: not such a groove, or no record
/// data.
pub fn groove_open_side(groove: &Value) -> ScResult<Option<String>> {
    let cardinal = _cardinal_axis(get(groove, "axis"));
    let radius = or_num(
        or_num(_number(get(groove, "radius")), _number(get(get(groove, "analytic_geometry"), "radius_mm"))),
        Some(or_num(_number(get(groove, "diameter")), Some(0.0)).unwrap() / 2.0),
    )
    .unwrap();
    let box_ = get(groove, "bbox");
    let Some(cardinal) = cardinal else { return Ok(None) };
    if radius <= 0.0 || !_dict_or_empty(box_) {
        return Ok(None);
    }
    let centre_dict = get(groove, "center");
    let origin_arr = as_list(get(get(groove, "analytic_geometry"), "axis_origin_mm"));
    let axis_coord = |name: &str| -> Option<f64> {
        if _dict_or_empty(centre_dict) {
            if let Some(v) = _number(get(centre_dict, name)) {
                return Some(v);
            }
        }
        if origin_arr.len() == 3 {
            let idx = match name {
                "x" => 0,
                "y" => 1,
                _ => 2,
            };
            return _number(&origin_arr[idx]);
        }
        None
    };
    let mut found = Vec::new();
    let (a, b) = _transverse(cardinal.0)?;
    for name in [a, b] {
        let (middle, low, high) = (
            axis_coord(name),
            _number(get(box_, &format!("{name}_min"))),
            _number(get(box_, &format!("{name}_max"))),
        );
        let (Some(middle), Some(low), Some(high)) = (middle, low, high) else { return Ok(None) };
        if (low - middle).abs() <= POSITION_TOLERANCE_MM && (high - middle - radius).abs() <= POSITION_TOLERANCE_MM {
            found.push(_face(name, -1.0));
        } else if (high - middle).abs() <= POSITION_TOLERANCE_MM && (middle - low - radius).abs() <= POSITION_TOLERANCE_MM
        {
            found.push(_face(name, 1.0));
        }
    }
    Ok(if found.len() == 1 { Some(found.remove(0)) } else { None })
}

/// For an open semi-cylindrical groove (`angular_span_deg <= 190°`), returns `Some((open_face, depth_from_open_face))`
/// when the open cardinal face returned by [`groove_open_side`] is unobstructed above the groove (d2o#2321,
/// e.g. PT-013120 1.2 mm deep semicircular R1.2 vent grooves on the `+Z` end face milled straight down with a
/// ball-nose end mill instead of sideways along the 23.1 mm flange).
pub fn groove_open_approach(groove: &Value, faces: &[Value], dims: &Value) -> ScResult<Option<(String, f64)>> {
    if let Some(span) = _number(get(groove, "angular_span_deg")) {
        if span > 190.0 + 1e-6 {
            return Ok(None);
        }
    }
    let Some(open_face) = groove_open_side(groove)? else {
        return Ok(None);
    };
    let Some(cyl_axis) = _cardinal_axis(get(groove, "axis")).map(|(a, _)| a) else {
        return Ok(None);
    };
    let open_sign: i64 = if open_face.starts_with('>') { 1 } else { -1 };
    let open_axis = match open_face.chars().nth(1).map(|c| c.to_ascii_lowercase()) {
        Some('x') => "x",
        Some('y') => "y",
        Some('z') => "z",
        _ => return Ok(None),
    };
    let box_ = get(groove, "bbox");
    let (Some(o_min), Some(o_max)) = (
        _number(get(box_, &format!("{open_axis}_min"))),
        _number(get(box_, &format!("{open_axis}_max"))),
    ) else {
        return Ok(None);
    };
    let (mouth, bottom) = if open_sign > 0 { (o_max, o_min) } else { (o_min, o_max) };
    let (u_axis, v_axis) = _transverse(open_axis)?;
    let (Some(u_min), Some(u_max), Some(v_min), Some(v_max)) = (
        _number(get(box_, &format!("{u_axis}_min"))),
        _number(get(box_, &format!("{u_axis}_max"))),
        _number(get(box_, &format!("{v_axis}_min"))),
        _number(get(box_, &format!("{v_axis}_max"))),
    ) else {
        return Ok(None);
    };
    let u_mid = (u_min + u_max) / 2.0;
    let v_mid = (v_min + v_max) / 2.0;
    let mut points = Vec::with_capacity(5);
    for k in 0..5 {
        let t = 0.1 + 0.2 * k as f64;
        if cyl_axis == u_axis {
            points.push((u_min + (u_max - u_min) * t, v_mid));
        } else {
            points.push((u_mid, v_min + (v_max - v_min) * t));
        }
    }
    let planes = _square_planes(faces);
    if path_blocked(&planes, open_axis, open_sign, mouth, &points)? {
        return Ok(None);
    }
    let groove_depth = (mouth - bottom).abs();
    let part_end = _number(get(dims, &format!("{open_axis}_{}", if open_sign > 0 { "max" } else { "min" })));
    let mut required_depth = groove_depth;
    if let Some(part_end) = part_end {
        let from_part_end = (part_end - bottom).abs();
        let mouth_recess = (part_end - mouth).abs();
        if mouth_recess <= POSITION_TOLERANCE_MM {
            required_depth = from_part_end;
        } else if !planes.is_empty() && is_dict(dims) && truthy(dims) {
            let radius = or_num(
                or_num(_number(get(groove, "radius")), _number(get(get(groove, "analytic_geometry"), "radius_mm"))),
                Some(or_num(_number(get(groove, "diameter")), Some(0.0)).unwrap() / 2.0),
            )
            .unwrap_or(groove_depth);
            let center_pt = json!({
                u_axis: num_f(u_mid),
                v_axis: num_f(v_mid),
                open_axis: num_f(mouth),
            });
            let region = radius + 2.0;
            let top = local_top_depth(&planes, &open_face, dims, &center_pt, region, None)?;
            let top_depth = top.map_or(mouth_recess, |t| py_min2(t, mouth_recess));
            required_depth = py_max2(from_part_end - top_depth, groove_depth);
        } else {
            required_depth = from_part_end;
        }
    }
    Ok(Some((open_face, py_round(py_max2(required_depth, 0.05), 4))))
}

// py: backend/app/services/milling_setup_plan.py::_fallback_hole_directions @ 714e9594f5fa
/// The old rule for a part record without B-rep faces: Z holes from the top, through holes from both ends.
pub fn _fallback_hole_directions(hole: &Value, dims: &Value) -> ScResult<Vec<String>> {
    let cardinal = _cardinal_axis(get(hole, "axis"));
    let Some((axis, sign)) = cardinal else {
        let axis_values = if is_dict(get(hole, "axis")) { get(hole, "axis") } else { &NONE };
        if or_num(_number(get(axis_values, "z")), Some(0.0)).unwrap().abs() >= 0.75 || !truthy(axis_values) {
            return Ok(vec![">Z".to_string()]);
        }
        return Ok(Vec::new());
    };
    let key = match axis {
        "x" => "length",
        "y" => "width",
        _ => "height",
    };
    let extent = _dim(dims, key)?;
    let depth = or_num(_number(get(hole, "depth")), Some(extent)).unwrap();
    let through = match get(hole, "through") {
        Value::Bool(flag) => *flag,
        _ => depth >= extent - 0.1,
    };
    if axis == "z" {
        return Ok(if through { vec![">Z".into(), "<Z".into()] } else { vec![">Z".into()] });
    }
    Ok(if through { vec![_face(axis, 1.0), _face(axis, -1.0)] } else { vec![_face(axis, sign)] })
}

// py: backend/app/services/milling_setup_plan.py::_extreme_planes @ 6ae9d3621d33
pub fn _extreme_planes<'a>(planes: &[&'a Value], axis: &str, value: f64) -> ScResult<Vec<&'a Value>> {
    let mut found = Vec::new();
    for plane in planes {
        if _item(plane, "axis")?.as_str() == Some(axis)
            && (py_float(_item(plane, "coordinate")?)? - value).abs() <= POSITION_TOLERANCE_MM
        {
            found.push(*plane);
        }
    }
    Ok(found)
}

// py: backend/app/services/milling_setup_plan.py::_area @ b1a607bbcfa9
/// Python `sum(...)` of the plane areas: the int 0 for no planes, else a float.
pub fn _area(planes: &[&Value]) -> Value {
    if planes.is_empty() {
        return num_i(0);
    }
    let mut total = 0.0f64;
    for plane in planes {
        total += or_num(_number(get(plane, "area")), Some(0.0)).unwrap();
    }
    num_f(total)
}

/// Python `round(value, ndigits)` of an int or a float value (an int stays an int).
fn _round_value(value: &Value, ndigits: i32) -> Value {
    if is_int(value) {
        value.clone()
    } else {
        num_f(py_round(value.as_f64().unwrap_or(0.0), ndigits))
    }
}

// py: backend/app/services/milling_setup_plan.py::_setup_facts @ 0b35a70a5eb9
pub fn _setup_facts(face: &str, planes: &[&Value], dims: &Value) -> ScResult<Value> {
    let axis = face.chars().nth(1).map(|c| c.to_lowercase().to_string()).unwrap_or_default();
    let (toward, away) = if face.starts_with('>') {
        (format!("{axis}_max"), format!("{axis}_min"))
    } else {
        (format!("{axis}_min"), format!("{axis}_max"))
    };
    let machined = _area(&_extreme_planes(planes, &axis, _dim(dims, &toward)?)?);
    let seat = _area(&_extreme_planes(planes, &axis, _dim(dims, &away)?)?);
    let mut jaws: Vec<(f64, &str)> = Vec::new();
    for other in ["x", "y", "z"] {
        if other == axis {
            continue;
        }
        let low = _extreme_planes(planes, other, _dim(dims, &format!("{other}_min"))?)?;
        let high = _extreme_planes(planes, other, _dim(dims, &format!("{other}_max"))?)?;
        if !low.is_empty() && !high.is_empty() {
            jaws.push((py_min2(py_float(&_area(&low))?, py_float(&_area(&high))?), other));
        }
    }
    let jaw_axis = py_max_by_key(jaws.iter(), |item| (PyFloat(item.0), item.1)).map(|item| item.1);
    let holding = if py_float(&seat)? > 0.0 && jaw_axis.is_some() { "vise" } else { "needs_fixture" };
    Ok(json!({"machined_face_area_mm2": _round_value(&machined, 3), "seat_area_mm2": _round_value(&seat, 3),
        "jaw_axis": jaw_axis, "holding": holding}))
}

// py: backend/app/services/milling_setup_plan.py::_order @ b168196fe2d9
/// `selection` and the result are `FACES` indices; `facts` is indexed by face; `fixed` counts by face.
/// Python default: `first=None`.
pub fn _order(selection: &[usize], facts: &[Value], fixed: &[i64; 6], first: Option<&str>) -> ScResult<Vec<usize>> {
    // The first setup machines the largest flat face: that face is the seat or datum of the next one. `first`: the
    // face that must be the first setup (the grip stock is under it, machining_plan "Grip stock").
    let mut keyed = Vec::with_capacity(selection.len());
    for &face in selection {
        let area = py_float(_item(&facts[face], "machined_face_area_mm2")?)?;
        keyed.push(((Some(FACES[face]) != first, PyFloat(-area), -fixed[face], face), face));
    }
    Ok(py_sorted_by_key(keyed, |item| item.0, false).into_iter().map(|item| item.1).collect())
}

// py: backend/app/services/milling_setup_plan.py::_cover_count @ 76dc4f1cbf72
pub fn _cover_count(requirements: &[&_Requirement], selection: &[usize]) -> i64 {
    if requirements.is_empty() {
        return 0;
    }
    for size in 1..=selection.len() {
        for subset in _combinations(selection, size) {
            let mask = _mask_of(&subset);
            if requirements.iter().all(|requirement| requirement.directions & mask != 0) {
                return size as i64;
            }
        }
    }
    selection.len() as i64
}

// py: backend/app/services/milling_setup_plan.py::feature_reach @ 167886bb06be
/// From the plane of the setup face to the far end of a hole along its axis (mm): how deep its tool goes.
/// None without the B-rep range of the hole.
pub fn feature_reach(requirement: &_Requirement, face: &str, dims: &Value) -> ScResult<Option<f64>> {
    let span = &requirement.axial_range;
    if !truthy(span) || as_list(span).len() != 2 || face_index(face).is_none() {
        return Ok(None);
    }
    let axis = face[1..2].to_lowercase();
    let plane = if face.starts_with('>') { _dim(dims, &format!("{axis}_max"))? } else { _dim(dims, &format!("{axis}_min"))? };
    let ends = as_list(span);
    let mut best = (py_float(&ends[0])? - plane).abs();
    best = py_max2(best, (py_float(&ends[1])? - plane).abs());
    Ok(Some(best))
}

// py: backend/app/services/milling_setup_plan.py::local_top_depth @ 6a57d5087456
/// The depth below the plane of the setup face of the highest part face that looks toward the setup inside the
/// circle of the radius round the point (Rajesh 2026-10-26). None: no such face in the circle. `faces`: also
/// inspect external non-planar faces (#2231). Python default: `faces=None`.
pub fn local_top_depth(
    planes: &[&Value],
    face: &str,
    dims: &Value,
    center: &Value,
    radius: f64,
    faces: Option<&[Value]>,
) -> ScResult<Option<f64>> {
    let axis = face.chars().nth(1).map(|c| c.to_lowercase().to_string()).unwrap_or_default();
    let positive = face.starts_with('>');
    let side = format!("{}{}", if positive { "+" } else { "-" }, axis.to_uppercase());
    let top_key = if positive { format!("{axis}_max") } else { format!("{axis}_min") };
    let top = _dim(dims, &top_key)?;
    let (first, second) = _transverse(&axis)?;
    let (u, v) = (_number(get(center, first)), _number(get(center, second)));
    let (Some(u), Some(v)) = (u, v) else { return Ok(None) };
    let mut best: Option<f64> = None;
    for plane in planes {
        if _item(plane, "axis")?.as_str() != Some(axis.as_str())
            || get_str(plane, "outward_side") != Some(side.as_str())
            || !is_dict(get(plane, "bbox"))
        {
            continue;
        }
        let box_ = get(plane, "bbox");
        let limits: Vec<Option<f64>> = [first, second]
            .iter()
            .flat_map(|name| ["min", "max"].map(|end| _number(get(box_, &format!("{name}_{end}")))))
            .collect();
        if limits.iter().any(|item| item.is_none()) {
            continue;
        }
        let l: Vec<f64> = limits.iter().map(|item| item.unwrap()).collect();
        let du = py_max2(py_max2(l[0] - u, 0.0), u - l[1]);
        let dv = py_max2(py_max2(l[2] - v, 0.0), v - l[3]);
        if py_hypot(du, dv) > radius {
            continue;
        }
        let depth = (top - py_float(_item(plane, "coordinate")?)?).abs();
        best = Some(match best {
            None => depth,
            Some(b) => py_min2(b, depth),
        });
    }
    for item in faces.unwrap_or(&[]) {
        if !is_dict(item)
            || get_str(item, "material_side") == Some("internal")
            || !is_dict(get(item, "bbox"))
        {
            continue;
        }
        // Skip planes already handled in the parallel-plane loop above (same axis + outward_side).
        if get_str(item, "type") == Some("plane")
            && get_str(item, "axis") == Some(axis.as_str())
            && get_str(item, "outward_side") == Some(side.as_str())
        {
            continue;
        }
        let box_ = get(item, "bbox");
        let coord = _number(get(box_, &top_key));
        let limits: Vec<Option<f64>> = [first, second]
            .iter()
            .flat_map(|name| ["min", "max"].map(|end| _number(get(box_, &format!("{name}_{end}")))))
            .collect();
        let Some(coord) = coord else { continue };
        if limits.iter().any(|item| item.is_none()) {
            continue;
        }
        let l: Vec<f64> = limits.iter().map(|item| item.unwrap()).collect();
        let du = py_max2(py_max2(l[0] - u, 0.0), u - l[1]);
        let dv = py_max2(py_max2(l[2] - v, 0.0), v - l[3]);
        if py_hypot(du, dv) > radius {
            continue;
        }
        let depth = (top - coord).abs();
        best = Some(match best {
            None => depth,
            Some(b) => py_min2(b, depth),
        });
    }
    Ok(best)
}

/// `reaches(requirement, face)` of `plan_setups`.
pub type Reaches<'a> = &'a dyn Fn(&_Requirement, &str) -> ScResult<bool>;

// py: backend/app/services/milling_setup_plan.py::plan_setups @ ed99f17ff424
/// `reaches(requirement, face)`: a tool that D2O has or can buy reaches the feature from that face. The features
/// that no tool reaches from the selected faces decide first, then the setup count. `first_face`: the face of the
/// first setup when the selection has it. Python defaults: `reaches=None`, `first_face=None`.
pub fn plan_setups(
    requirements: &[_Requirement],
    planes: &[&Value],
    dims: &Value,
    checked_holding: bool,
    reaches: Option<Reaches>,
    first_face: Option<&str>,
) -> ScResult<Value> {
    let reachable: Vec<&_Requirement> = requirements.iter().filter(|r| r.directions != 0).collect();
    let indexed_candidates: Vec<&_Requirement> = requirements
        .iter()
        .filter(|r| r.directions == 0 && !r.indexed_directions.is_empty())
        .collect();
    let known: RefCell<HashMap<(String, String), bool>> = RefCell::new(HashMap::new());

    let reached = |requirement: &_Requirement, face: &str| -> ScResult<bool> {
        let Some(reaches) = reaches else { return Ok(true) };
        let key = (requirement.id.clone(), face.to_string());
        if let Some(found) = known.borrow().get(&key) {
            return Ok(*found);
        }
        let value = reaches(requirement, face)?;
        known.borrow_mut().insert(key, value);
        Ok(value)
    };

    let mut unreachable: Vec<&_Requirement> = requirements
        .iter()
        .filter(|r| r.directions == 0 && r.indexed_directions.is_empty())
        .collect();
    let toleranced: Vec<&_Requirement> = reachable.iter().copied().filter(|r| r.toleranced).collect();
    let mut facts: Vec<Value> = Vec::with_capacity(6);
    for face in FACES {
        facts.push(_setup_facts(face, planes, dims)?);
    }
    type Score = (i64, usize, i64, i64, PyFloat, Vec<usize>);
    let mut best: Option<(Score, Vec<usize>, [i64; 6])> = None;
    let all: Vec<usize> = (0..6).collect();
    for size in 1..=FACES.len() {
        for selection in _combinations(&all, size) {
            let selmask = _mask_of(&selection);
            if !reachable.iter().all(|r| r.directions & selmask != 0) {
                continue;
            }
            let mut fixed = [0i64; 6];
            for requirement in &reachable {
                let options = requirement.directions & selmask;
                if options.count_ones() == 1 {
                    fixed[options.trailing_zeros() as usize] += 1;
                }
            }
            let order = _order(&selection, &facts, &fixed, first_face)?;
            let holding_failures = if checked_holding {
                order[1..].iter().filter(|&&face| get_str(&facts[face], "holding") != Some("vise")).count() as i64
            } else {
                0
            };
            let mut unreached = 0i64;
            if reaches.is_some() {
                for requirement in &reachable {
                    let mut any = false;
                    for face in _faces_of(requirement.directions & selmask) {
                        if reached(requirement, FACES[face])? {
                            any = true;
                            break;
                        }
                    }
                    if !any {
                        unreached += 1;
                    }
                }
            }
            // A feature that a tool reaches only from one face keeps that face (d2o#1934): the features that no
            // tool reaches decide before the setup count.
            let mut seat_total = 0.0f64;
            for &face in &selection {
                seat_total += py_float(_item(&facts[face], "seat_area_mm2")?)?;
            }
            let score: Score = (
                unreached,
                size,
                holding_failures,
                _cover_count(&toleranced, &selection),
                PyFloat(-seat_total),
                selection.clone(),
            );
            if best.as_ref().map_or(true, |b| score < b.0) {
                best = Some((score, order, fixed));
            }
        }
        if best.as_ref().map_or(false, |b| b.0 .0 == 0) {
            break;
        }
    }
    let (order, fixed) = match best {
        Some((_, order, fixed)) => (order, fixed),
        None => (vec![0usize], [0i64; 6]),
    };
    let mut assignments = _assign(&reachable, &order, &fixed, Some(dims), Some(&reached))?;
    let mut setups = Vec::new();
    for (index, &face) in order.iter().enumerate() {
        let rank = index as i64 + 1;
        let mut holding = facts[face].clone();
        if !checked_holding {
            if let Value::Object(map) = &mut holding {
                map.insert("holding".into(), json!("not_checked"));
                map.insert("jaw_axis".into(), Value::Null);
            }
        }
        let feature_ids: Vec<Value> = reachable
            .iter()
            .filter(|r| assignments.get(&r.id).and_then(|v| v.as_str()) == Some(FACES[face]))
            .map(|r| Value::String(r.id.clone()))
            .collect();
        let mut setup = Dict::new();
        setup.insert("face".into(), json!(FACES[face]));
        setup.insert("rank".into(), json!(rank));
        setup.insert("feature_ids".into(), Value::Array(feature_ids));
        if let Value::Object(map) = holding {
            for (key, value) in map {
                setup.insert(key, value);
            }
        }
        if rank == 1 && checked_holding {
            setup.insert("holding".into(), json!("vise"));
            setup.insert("holding_note".into(), json!("The first setup holds the raw stock."));
        }
        setups.push(Value::Object(setup));
    }

    // Plan single-axis indexed setups (e.g. @Z+120, @Z-120) after orthogonal setups.
    // Reuse an already-selected indexed angle whenever possible to minimize total setups.
    let mut order_faces: Vec<String> = order.iter().map(|&face| FACES[face].to_string()).collect();
    let mut indexed_by_face: IndexMap<String, Vec<String>> = IndexMap::new();
    for req in &indexed_candidates {
        let mut passing: Vec<&String> = Vec::new();
        for dir in &req.indexed_directions {
            if reached(req, dir)? {
                passing.push(dir);
            }
        }
        let chosen = if passing.is_empty() {
            // Fall back to the first geometrically open indexed direction so hole_method reports
            // the true missing-tool reason instead of a misleading angle blocker.
            req.indexed_directions.first()
        } else {
            passing
                .iter()
                .copied()
                .find(|dir| indexed_by_face.contains_key(*dir))
                .or_else(|| passing.first().copied())
        };
        if let Some(face) = chosen {
            assignments.insert(req.id.clone(), Value::String(face.clone()));
            indexed_by_face.entry(face.clone()).or_default().push(req.id.clone());
        } else {
            unreachable.push(req);
        }
    }
    let mut indexed_faces: Vec<String> = indexed_by_face.keys().cloned().collect();
    indexed_faces.sort_by(|a, b| {
        let pa = crate::milling_setup_frame::parse_indexed_face(a);
        let pb = crate::milling_setup_frame::parse_indexed_face(b);
        match (pa, pb) {
            (Some((aa, da, _)), Some((ab, db, _))) => aa.cmp(&ab).then_with(|| PyFloat(da.abs()).cmp(&PyFloat(db.abs()))).then_with(|| PyFloat(-da).cmp(&PyFloat(-db))),
            _ => a.cmp(b),
        }
    });
    for face in indexed_faces {
        let rank = setups.len() as i64 + 1;
        order_faces.push(face.clone());
        let fids: Vec<Value> = indexed_by_face
            .get(&face)
            .cloned()
            .unwrap_or_default()
            .into_iter()
            .map(Value::String)
            .collect();
        let mut setup = Dict::new();
        setup.insert("face".into(), json!(face));
        setup.insert("rank".into(), json!(rank));
        setup.insert("feature_ids".into(), Value::Array(fids));
        setup.insert("indexed".into(), json!(true));
        if let Some((rot_axis, deg, dir)) = crate::milling_setup_frame::parse_indexed_face(&face) {
            setup.insert("index_axis".into(), json!(rot_axis.to_string()));
            setup.insert("index_angle_deg".into(), num_f(deg));
            setup.insert("approach_dir".into(), json!([num_f(py_round(dir[0], 6)), num_f(py_round(dir[1], 6)), num_f(py_round(dir[2], 6))]));
            let label = crate::milling_setup_frame::indexed_face_label(&face).unwrap_or_else(|| face.clone());
            setup.insert(
                "holding_note".into(),
                json!(format!("{label} around {rot_axis} (manual indexed setup, ±1° angular tolerance, or 4th-axis rotary table).")),
            );
        }
        setup.insert("holding".into(), json!("needs_fixture"));
        setups.push(Value::Object(setup));
    }

    let mut out = Dict::new();
    out.insert("setups".into(), Value::Array(setups));
    out.insert("assignments".into(), Value::Object(assignments.clone()));
    out.insert("order".into(), Value::Array(order_faces.into_iter().map(Value::String).collect()));
    // The holding facts of every face (d2o#2057): a setup that the milling plan adds later on a face that this plan
    // did not select takes the facts of its face (`added_setup_holding`), so the placement tries the vise first.
    if checked_holding {
        let mut face_facts = Dict::new();
        for (index, face) in FACES.iter().enumerate() {
            face_facts.insert((*face).into(), facts[index].clone());
        }
        out.insert("face_facts".into(), Value::Object(face_facts));
    }
    let order_mask = _mask_of(&order);
    let flip_required = order.iter().any(|&face| {
        let other = face_index(opposite(FACES[face]).unwrap()).unwrap();
        order_mask & (1 << other) != 0
    });
    out.insert("flip_required".into(), json!(flip_required));
    out.insert(
        "unreachable".into(),
        Value::Array(
            unreachable
                .iter()
                .map(|r| {
                    json!({"id": r.id, "kind": r.kind, "label": r.label,
                        "reason": if truthy(&r.note) { r.note.clone() } else { json!("No machine direction can reach this feature.") }})
                })
                .collect(),
        ),
    );
    out.insert("toleranced_feature_ids".into(), Value::Array(toleranced.iter().map(|r| json!(r.id)).collect()));
    let mut features = Vec::new();
    for requirement in requirements {
        let mut item = Dict::new();
        item.insert("id".into(), json!(requirement.id));
        item.insert("kind".into(), json!(requirement.kind));
        item.insert("label".into(), json!(requirement.label));
        let mut all_dirs: Vec<Value> = _faces_of(requirement.directions).map(|face| json!(FACES[face])).collect();
        all_dirs.extend(requirement.indexed_directions.iter().map(|face| json!(face)));
        item.insert("directions".into(), Value::Array(all_dirs));
        item.insert("assigned_face".into(), assignments.get(&requirement.id).cloned().unwrap_or(Value::Null));
        if let Some(through) = requirement.through {
            item.insert("through".into(), json!(through));
        }
        if let Some(far_end_open) = requirement.far_end_open {
            item.insert("far_end_open".into(), json!(far_end_open));
        }
        if let Some(far_clearance) = requirement.far_clearance_mm {
            item.insert("far_clearance_mm".into(), num_f(far_clearance));
        }
        if truthy(&requirement.axial_range) {
            item.insert("axial_range_mm".into(), requirement.axial_range.clone());
        }
        if !requirement.approach_planes.is_empty() {
            let planes_map: Dict = requirement
                .approach_planes
                .iter()
                .map(|(k, v)| (k.clone(), num_f(*v)))
                .collect();
            item.insert("approach_planes".into(), Value::Object(planes_map));
        }
        if truthy(&requirement.note) {
            item.insert("note".into(), requirement.note.clone());
        }
        features.push(Value::Object(item));
    }
    out.insert("features".into(), Value::Array(features));
    Ok(Value::Object(out))
}

// py: backend/app/services/milling_setup_plan.py::_assign @ 356629dffe4d
/// The setup of each feature. A feature with two open directions takes a face that a tool reaches it from, then
/// the face with the smallest reach, then the old order. `order` holds `FACES` indices; `fixed` counts by face.
/// Python defaults: `dims=None`, `reached=None`.
pub fn _assign(
    requirements: &[&_Requirement],
    order: &[usize],
    fixed: &[i64; 6],
    dims: Option<&Value>,
    reached: Option<Reaches>,
) -> ScResult<Dict> {
    let selected = _mask_of(order);
    let mut rank = [0usize; 6];
    for (index, &face) in order.iter().enumerate() {
        rank[face] = index;
    }
    let toleranced: Vec<&&_Requirement> = requirements.iter().filter(|r| r.toleranced).collect();
    let mut common: Option<usize> = None;
    if !toleranced.is_empty() {
        let shared = toleranced.iter().fold(0b111111u8, |mask, r| mask & (r.directions & selected));
        common = py_min_by_key(_faces_of(shared), |&face| (-fixed[face], rank[face]));
    }
    let z_faces: Vec<usize> = order.iter().copied().filter(|&face| face <= 1).collect();
    let use_dims = dims.map_or(false, truthy);
    let mut assignments = Dict::new();
    for requirement in requirements {
        let mut keyed = Vec::new();
        for face in _faces_of(requirement.directions & selected) {
            let not_reached = match reached {
                Some(reached) => !reached(requirement, FACES[face])?,
                None => false,
            };
            let reach = if use_dims {
                py_round(or_num(feature_reach(requirement, FACES[face], dims.unwrap())?, Some(0.0)).unwrap(), 3)
            } else {
                0.0
            };
            keyed.push(((not_reached, PyFloat(reach), -fixed[face], rank[face]), face));
        }
        let options: Vec<usize> = py_sorted_by_key(keyed, |item| item.0, false).into_iter().map(|item| item.1).collect();
        let has = |face: usize| options.contains(&face);
        let choice: &str = if requirement.kind == "outside_profile" && !z_faces.is_empty() {
            // The outside profile is cut from +Z when the plan has it; the outline is then in the
            // part frame without the mirror of the <Z face.
            if has(0) {
                ">Z"
            } else {
                FACES[*z_faces.last().unwrap()]
            }
        } else if requirement.kind == "stock_thickness" && z_faces.len() == 2 {
            "both"
        } else if requirement.toleranced && common.map_or(false, |face| has(face)) {
            FACES[common.unwrap()]
        } else if requirement.thread && has(0) {
            ">Z"
        } else {
            FACES[*options.first().ok_or_else(|| ScError::index_error("list index out of range"))?]
        };
        assignments.insert(requirement.id.clone(), json!(choice));
    }
    Ok(assignments)
}

// py: backend/app/services/milling_setup_plan.py::_floor_samples @ 581c7734948e
/// Points on the plane (a 5 x 5 grid of its box, kept when they lie on the face itself).
pub fn _floor_samples(plane: &Value) -> ScResult<Vec<(f64, f64)>> {
    let box_ = get(plane, "bbox");
    let (first, second) = _transverse(&py_str(_item(plane, "axis")?))?;
    let limits: Vec<Option<f64>> = [first, second]
        .iter()
        .flat_map(|name| ["min", "max"].map(|side| _number(get(box_, &format!("{name}_{side}")))))
        .collect();
    if limits.iter().any(|item| item.is_none()) {
        return Ok(Vec::new());
    }
    let l: Vec<f64> = limits.iter().map(|item| item.unwrap()).collect();
    let mut points = Vec::with_capacity(25);
    for i in 0..5 {
        for j in 0..5 {
            points.push((l[0] + (l[1] - l[0]) * i as f64 / 4.0, l[2] + (l[3] - l[2]) * j as f64 / 4.0));
        }
    }
    // Inset the edge points so that a point on the outline counts as on the face, clamping to
    // 25% of the span so narrow flats and thin O-ring groove floors do not invert.
    let du_step = py_min2(0.5, (l[1] - l[0]) * 0.25);
    let dv_step = py_min2(0.5, (l[3] - l[2]) * 0.25);
    let inset: Vec<(f64, f64)> = points
        .iter()
        .map(|&(u, v)| {
            let du = if u == l[0] {
                du_step
            } else if u == l[1] {
                -du_step
            } else {
                0.0
            };
            let dv = if v == l[2] {
                dv_step
            } else if v == l[3] {
                -dv_step
            } else {
                0.0
            };
            (u + du, v + dv)
        })
        .collect();
    let mut on_face = Vec::new();
    for point in inset {
        if _plane_covers(plane, point.0, point.1)? != Some(false) {
            on_face.push(point);
        }
    }
    // For narrow annular faces (e.g. O-ring groove floors) where the coarse 5x5 grid misses the ring,
    // sample midpoints between the outer and inner loop vertices (or nudged inward from the outer loop).
    if on_face.is_empty() {
        let axis = py_str(_item(plane, "axis")?);
        let mut polygons = Vec::new();
        for loop_ in items_if_list(get(plane, "loops")).iter().filter(|item| is_dict(item)) {
            if let Some(poly) = _loop_polygon(loop_, &axis)? {
                if poly.len() >= 3 {
                    polygons.push(poly);
                }
            }
        }
        if !polygons.is_empty() {
            let outer_idx = polygons
                .iter()
                .enumerate()
                .max_by(|(_, a), (_, b)| _polygon_area_2d(a).partial_cmp(&_polygon_area_2d(b)).unwrap_or(std::cmp::Ordering::Equal))
                .map(|(i, _)| i)
                .unwrap_or(0);
            let outer = &polygons[outer_idx];
            let (cu, cv) = (0.5 * (l[0] + l[1]), 0.5 * (l[2] + l[3]));
            let step = (outer.len() / 16).max(1);
            for i in (0..outer.len()).step_by(step) {
                let (u0, v0) = outer[i];
                let (du, dv) = (cu - u0, cv - v0);
                let dist = py_hypot(du, dv);
                if dist <= 1e-6 {
                    continue;
                }
                for frac in [0.02, 0.05, 0.1, 0.2] {
                    let cand = (u0 + du * frac, v0 + dv * frac);
                    if _plane_covers(plane, cand.0, cand.1)? == Some(true) {
                        on_face.push(cand);
                        break;
                    }
                }
            }
        }
    }
    Ok(on_face)
}

// py: backend/app/services/milling_setup_plan.py::floor_reach @ 3c8871cf43a0
/// "full", "partial" or "none": how much of a floor no plane covers on the side it faces.
pub fn floor_reach(plane: &Value, planes: &[&Value]) -> ScResult<&'static str> {
    let sign = if py_str(or(get(plane, "outward_side"), &json!(""))).starts_with('+') { 1.0 } else { -1.0 };
    let axis = _item(plane, "axis")?;
    let coordinate = py_float(_item(plane, "coordinate")?)?;
    let mut beyond = Vec::new();
    for other in planes {
        if std::ptr::eq(*other, plane) || !py_eq(_item(other, "axis")?, axis) {
            continue;
        }
        if (py_float(_item(other, "coordinate")?)? - coordinate) * sign > POSITION_TOLERANCE_MM {
            beyond.push(*other);
        }
    }
    let samples = _floor_samples(plane)?;
    if samples.is_empty() {
        return Ok("full");
    }
    let mut free = Vec::with_capacity(samples.len());
    for &(u, v) in &samples {
        let mut covered = false;
        for other in &beyond {
            if _plane_covers(other, u, v)? == Some(true) {
                covered = true;
                break;
            }
        }
        free.push(!covered);
    }
    Ok(if free.iter().all(|f| *f) {
        "full"
    } else if free.iter().any(|f| *f) {
        "partial"
    } else {
        "none"
    })
}

// py: backend/app/services/milling_setup_plan.py::floor_access @ 7087e087e879
/// A floor is reachable from the side it faces when a point of it has no plane beyond it.
pub fn floor_access(plane: &Value, planes: &[&Value]) -> ScResult<bool> {
    Ok(floor_reach(plane, planes)? != "none") // py-suspect-ok
}

// py: backend/app/services/milling_setup_plan.py::_floor_requirements @ bb3c670c8838
pub fn _floor_requirements(planes: &[&Value], dims: &Value) -> ScResult<Vec<_Requirement>> {
    _floor_requirements_with_faces(planes, dims, &[])
}

/// True when a `±Z` plane is the top or bottom flat side wall of a horizontal (X- or Y-axis) internal obround
/// slot/through-pocket (e.g. PT-008767 F28/F30/F32/F34/F36/F38/F40/F42 inside `through-pocket-F11-1..4`), which is
/// machined from `±X` or `±Y` rather than being a Z-axis undercut.
fn is_side_slot_wall(plane: &Value, all_faces: &[Value]) -> bool {
    let pbox = get(plane, "bbox");
    let (Some(px0), Some(px1), Some(py0), Some(py1), Some(pz)) = (
        _number(get(pbox, "x_min")),
        _number(get(pbox, "x_max")),
        _number(get(pbox, "y_min")),
        _number(get(pbox, "y_max")),
        _number(get(plane, "coordinate")),
    ) else {
        return false;
    };
    for face in all_faces {
        if !is_dict(face)
            || get_str(face, "type") != Some("cylinder")
            || get_str(face, "material_side") != Some("internal")
        {
            continue;
        }
        let Some((cyl_axis, _)) = _cardinal_axis(get(face, "axis")) else { continue };
        if cyl_axis != "x" && cyl_axis != "y" {
            continue;
        }
        let cbox = get(face, "bbox");
        let (Some(cx0), Some(cx1), Some(cy0), Some(cy1), Some(cz0), Some(cz1)) = (
            _number(get(cbox, "x_min")),
            _number(get(cbox, "x_max")),
            _number(get(cbox, "y_min")),
            _number(get(cbox, "y_max")),
            _number(get(cbox, "z_min")),
            _number(get(cbox, "z_max")),
        ) else {
            continue;
        };
        let touches_z = (pz - cz0).abs() <= POSITION_TOLERANCE_MM || (pz - cz1).abs() <= POSITION_TOLERANCE_MM;
        if !touches_z {
            continue;
        }
        let same_axial = if cyl_axis == "x" {
            (px0 - cx0).abs() <= POSITION_TOLERANCE_MM
                && (px1 - cx1).abs() <= POSITION_TOLERANCE_MM
                && py0 <= cy1 + POSITION_TOLERANCE_MM
                && cy0 <= py1 + POSITION_TOLERANCE_MM
        } else {
            (py0 - cy0).abs() <= POSITION_TOLERANCE_MM
                && (py1 - cy1).abs() <= POSITION_TOLERANCE_MM
                && px0 <= cx1 + POSITION_TOLERANCE_MM
                && cx0 <= px1 + POSITION_TOLERANCE_MM
        };
        if same_axial {
            return true;
        }
    }
    false
}

pub fn _floor_requirements_with_faces(planes: &[&Value], dims: &Value, all_faces: &[Value]) -> ScResult<Vec<_Requirement>> {
    let mut floors = Vec::new();
    for plane in planes {
        let side = get(plane, "outward_side");
        if _item(plane, "axis")?.as_str() != Some("z")
            || !str_in(side, &["+Z", "-Z"])
            || or_num(_number(get(plane, "area")), Some(0.0)).unwrap() < MIN_FLOOR_AREA_MM2
        {
            continue;
        }
        let coordinate = py_float(_item(plane, "coordinate")?)?;
        if py_min2((coordinate - _dim(dims, "z_max")?).abs(), (coordinate - _dim(dims, "z_min")?).abs())
            <= POSITION_TOLERANCE_MM
        {
            continue;
        }
        let face = if side.as_str() == Some("+Z") { ">Z" } else { "<Z" };
        if !all_faces.is_empty() && is_side_slot_wall(plane, all_faces) {
            continue;
        }
        let reachable = floor_access(plane, planes)?;
        floors.push(_Requirement::__init__(
            format!("floor:{}", py_str(get(plane, "id"))),
            "floor".into(),
            format!("{} floor face at Z {} mm", if face == ">Z" { "Upward" } else { "Downward" }, fmt_g(coordinate)),
            &if reachable { vec![face.to_string()] } else { Vec::new() },
            false,
            false,
            None,
            if reachable {
                Value::Null
            } else {
                json!("Material covers this face on the side it faces: an undercut. A 3-axis setup cannot reach it.")
            },
            Value::Null,
        ));
    }
    Ok(floors)
}

// py: backend/app/services/milling_setup_plan.py::build_requirements @ 9cbd609f5527
/// The planner requirements. `countersinks` maps a hole key to its countersinks (centre points).
/// Python defaults: `countersinks=None`, `thread_keys=None`, `toleranced_keys=None`, `extra=None`.
pub fn build_requirements(
    holes: &[(String, Value)],
    faces: &[Value],
    dims: &Value,
    countersinks: Option<&Value>,
    thread_keys: Option<&IndexSet<String>>,
    toleranced_keys: Option<&IndexSet<String>>,
    extra: Option<&[Value]>,
) -> ScResult<(Vec<_Requirement>, &'static str)> {
    let planes = _planes(faces);
    let has_brep = faces.iter().any(|face| {
        is_dict(face)
            && (get_str(face, "type") == Some("cylinder")
                || (get_str(face, "type") == Some("cone")
                    && (truthy(get(get(face, "analytic_geometry"), "axial_range_mm"))
                        || truthy(get(get(face, "analytic_geometry"), "v_range_mm")))))
    });
    let has_normals = planes.iter().any(|plane| truthy(get(plane, "outward_normal")));
    // The hole test needs the B-rep cylinders only; the floor test also needs the outward normals (v8). A part with
    // no holes needs no cylinder: its B-rep planes give the setups and their holding (#1694 wire EDM route).
    let method = if has_brep || (!planes.is_empty() && holes.is_empty()) { METHOD } else { FALLBACK_METHOD };
    let mut requirements: Vec<_Requirement> = Vec::new();
    for (key, hole) in holes {
        let access = if method == METHOD { hole_access(hole, faces)? } else { json!({"directions": null}) };
        let mut note = get(&access, "note").clone();
        let mut directions: Vec<String> = match get(&access, "directions") {
            Value::Null => {
                note = Value::Null;
                _fallback_hole_directions(hole, dims)?
            }
            other => as_list(other).iter().map(py_str).collect(),
        };
        // Both ends open: a through hole, before a countersink keeps one of the two directions.
        let through = directions.len() == 2;
        let far_end_open = through || truthy(get(&access, "far_end_open"));
        let far_clearance_mm = _number(get(&access, "far_clearance_mm"));
        let mut cs_sides: Vec<String> = Vec::new();
        for countersink in as_list(get(countersinks.unwrap_or(&NONE), key)) {
            let side = _countersink_face(countersink, hole, &access)?;
            if let Some(side) = side.filter(|s| !s.is_empty()) {
                if !cs_sides.contains(&side) {
                    cs_sides.push(side);
                }
            }
        }
        if cs_sides.len() == 1 {
            // Single-end countersink: prefer drilling from that setup so the cone is concentric with the hole.
            let side = &cs_sides[0];
            directions.retain(|face| face == side);
            if directions.is_empty() {
                note = json!("The countersink is at an end of the hole that a setup cannot reach.");
            }
        } else if cs_sides.len() >= 2 {
            // Double-ended countersinks on a through hole: retain all reachable countersink ends
            // instead of intersecting opposite ends to empty.
            let reachable: Vec<String> = directions.iter().filter(|face| cs_sides.contains(face)).cloned().collect();
            if reachable.is_empty() {
                directions.clear();
                note = json!("The countersink is at an end of the hole that a setup cannot reach.");
            } else {
                directions = reachable;
            }
        }
        let diameter = or_num(_number(get(hole, "diameter")), Some(0.0)).unwrap();
        let mut req = _Requirement::__init__(
            key.clone(),
            "hole".into(),
            format!("D{} mm hole", fmt_g(diameter)),
            &directions,
            toleranced_keys.map_or(false, |keys| keys.contains(key)),
            thread_keys.map_or(false, |keys| keys.contains(key)),
            Some(through),
            note,
            get(&access, "axial_range_mm").clone(),
        );
        req.far_end_open = Some(far_end_open);
        req.far_clearance_mm = far_clearance_mm;
        if let Some(planes_obj) = as_dict(get(&access, "approach_planes")) {
            for (k, v) in planes_obj {
                if let Some(coord) = _number(v) {
                    req.approach_planes.insert(k.clone(), coord);
                }
            }
        }
        requirements.push(req);
    }
    if method == METHOD && has_normals {
        requirements.extend(_floor_requirements_with_faces(&planes, dims, faces)?);
    }
    for item in extra.unwrap_or(&[]) {
        let id = py_str(_item(item, "id")?);
        let kind = py_str(_item(item, "kind")?);
        let label = if truthy(get(item, "label")) { py_str(get(item, "label")) } else { id.clone() };
        let directions: Vec<String> = as_list(get(item, "directions"))
            .iter()
            .filter(|face| face.as_str().map_or(false, |f| face_index(f).is_some()))
            .map(py_str)
            .collect();
        requirements.push(_Requirement::__init__(
            id,
            kind,
            label,
            &directions,
            false,
            false,
            None,
            get(item, "note").clone(),
            get(item, "axial_range_mm").clone(),
        ));
    }
    Ok((requirements, method))
}

// py: backend/app/services/milling_setup_plan.py::_countersink_face @ 32bdaf24068d
pub fn _countersink_face(countersink: &Value, hole: &Value, access: &Value) -> ScResult<Option<String>> {
    let cardinal = _cardinal_axis(get(hole, "axis"));
    let Some((axis, _)) = cardinal else { return Ok(None) };
    if let Some(open_side) = get_str(countersink, "open_side") {
        let trimmed = open_side.trim();
        if trimmed.len() == 2 && trimmed[1..2].eq_ignore_ascii_case(axis) {
            if trimmed.starts_with('+') {
                return Ok(Some(_face(axis, 1.0)));
            } else if trimmed.starts_with('-') {
                return Ok(Some(_face(axis, -1.0)));
            }
        }
    }
    let point = if is_dict(get(countersink, "center")) { Some(get(countersink, "center")) } else { None };
    let Some(point) = point else { return Ok(None) };
    let value = _number(get(point, axis));
    let span = get(access, "axial_range_mm");
    let Some(value) = value else { return Ok(None) };
    let (low, high) = if truthy(span) {
        let items = as_list(span);
        if items.len() != 2 {
            return Err(ScError::value_error("not enough values to unpack (expected 2)"));
        }
        (py_float(&items[0])?, py_float(&items[1])?)
    } else {
        let center = or_num(_number(get(get(hole, "center"), axis)), Some(0.0)).unwrap();
        if (value - center).abs() <= POSITION_TOLERANCE_MM {
            return Ok(None);
        }
        return Ok(Some(_face(axis, value - center)));
    };
    Ok(Some(_face(axis, if (value - high).abs() <= (value - low).abs() { 1.0 } else { -1.0 })))
}

// py: backend/app/services/milling_setup_plan.py::added_setup_holding @ 9538f6cc401f
/// The holding of a setup that the milling plan adds after the setup plan: the facts of its face, else
/// "not_checked" (a plan without the B-rep planes) (d2o#2057).
pub fn added_setup_holding(setup_plan: &Value, face: &str) -> Value {
    let facts = get(get(setup_plan, "face_facts"), face);
    if is_dict(facts) {
        facts.clone()
    } else {
        json!({"holding": "not_checked"})
    }
}

// py: backend/app/services/milling_setup_plan.py::_step_value @ f8c44e69080e
/// One field of a plan step or of a program step. The port passes a plan step (`MachiningPlanOperation`) as its
/// dict (`to_dict`), so both are dicts here.
pub fn _step_value<'a>(operation: &'a Value, key: &str) -> &'a Value {
    get(operation, key) // py-suspect-ok
}

// py: backend/app/services/milling_setup_plan.py::step_setup_rank @ c3a9e2b0a063
/// The setup rank of a milling step: `params.setup_rank` of a plan step, `setup_rank` of a program step.
pub fn step_setup_rank(operation: &Value) -> Option<i64> {
    let params = _step_value(operation, "params");
    let mut value = if is_dict(params) { get(params, "setup_rank") } else { &NONE };
    if value.is_null() {
        value = _step_value(operation, "setup_rank");
    }
    _rank(value)
}

// py: backend/app/services/milling_setup_plan.py::setups_with_steps @ e9271ed306d8
/// The setups of a milling plan that have a milling step: the one rule of the route plan, the price and the
/// release. Python defaults: `ready_only=True`, `not_ready=frozenset()`.
pub fn setups_with_steps<'a>(
    setups: Option<&'a [Value]>,
    operations: &[Value],
    ready_only: bool,
    not_ready: &IndexSet<String>,
) -> Vec<&'a Value> {
    let mut ranks: IndexSet<i64> = IndexSet::new();
    for operation in operations {
        let kind = py_str(or(_step_value(operation, "operation_type"), &json!("")));
        if kind.starts_with("turn_") || kind == "final_step_geometry" {
            continue;
        }
        if ready_only
            && (_step_value(operation, "status").as_str() != Some("ready")
                || not_ready.contains(&py_str(_step_value(operation, "id"))))
        {
            continue;
        }
        if let Some(rank) = step_setup_rank(operation) {
            ranks.insert(rank);
        }
    }
    setups
        .unwrap_or(&[])
        .iter()
        .filter(|setup| is_dict(setup) && _rank(get(setup, "rank")).map_or(false, |rank| ranks.contains(&rank)))
        .collect()
}

// py: backend/app/services/milling_setup_plan.py::_rank @ 4445628a575e
/// Python `int(value)`, None on TypeError or ValueError.
pub fn _rank(value: &Value) -> Option<i64> {
    py_int_of(value).ok() // py-suspect-ok
}

// py: backend/app/services/milling_setup_plan.py::milling_setup_plan @ 87781a1f171a
/// Python defaults: `countersinks=None`, `thread_keys=None`, `toleranced_keys=None`, `extra=None`, `reaches=None`,
/// `first_face=None`.
pub fn milling_setup_plan(
    holes: &[(String, Value)],
    faces: &Value,
    dims: &Value,
    countersinks: Option<&Value>,
    thread_keys: Option<&IndexSet<String>>,
    toleranced_keys: Option<&IndexSet<String>>,
    extra: Option<&[Value]>,
    reaches: Option<Reaches>,
    first_face: Option<&str>,
) -> ScResult<Value> {
    let all = as_list(faces);
    let faces: Cow<[Value]> = if all.iter().all(is_dict) {
        Cow::Borrowed(all)
    } else {
        Cow::Owned(all.iter().filter(|face| is_dict(face)).cloned().collect())
    };
    let (requirements, method) =
        build_requirements(holes, &faces, dims, countersinks, thread_keys, toleranced_keys, extra)?;
    let plan = plan_setups(&requirements, &_planes(&faces), dims, method == METHOD, reaches, first_face)?;
    let mut out = Dict::new();
    out.insert("method".into(), json!(method));
    if let Value::Object(map) = plan {
        for (key, value) in map {
            out.insert(key, value);
        }
    }
    Ok(Value::Object(out))
}

// py: backend/app/services/milling_setup_plan.py::toleranced_hole_keys @ 33cc4898bb23
/// Holes with a tolerance answer, bound by diameter, axis and position (as the hole finishing plan).
pub fn toleranced_hole_keys(
    geometry: &Value,
    cfg: &Value,
    node_id: Option<&str>,
    holes: &[(String, Value)],
) -> ScResult<IndexSet<String>> {
    use crate::feature_tolerances::{active_answers, block_for_node, features_by_id};
    let node = node_id.filter(|id| !id.is_empty()).unwrap_or("__body__");
    let (features, answers) = match block_for_node(geometry, node) {
        Ok(block) => (features_by_id(&block), active_answers(cfg, &block)),
        Err(_) => return Ok(IndexSet::new()),
    };
    let mut keys = IndexSet::new();
    for entry in answers.values() {
        let spec = if is_dict(entry) { get(entry, "spec") } else { &NONE };
        if !is_dict(spec) || !str_in(get(spec, "type"), &["geometric", "fit", "plus_minus"]) {
            continue;
        }
        let feature_key = py_str(or(get(entry, "feature_id"), &json!("")));
        let feature = features.get(&feature_key).unwrap_or(&NONE);
        let signature = get(feature, "signature");
        let nominal = get(feature, "nominal");
        let point = match as_dict(signature).and_then(|map| map.get("centroid")) {
            Some(point) => point,
            None => get(signature, "axis_point"),
        };
        let direction = get(signature, "axis_direction");
        let diameter = _number(get(nominal, "diameter_mm"));
        let (Value::Array(point), Value::Array(direction)) = (point, direction) else { continue };
        if !num_truthy(diameter) || point.len() != 3 || direction.len() != 3 {
            continue;
        }
        let diameter = diameter.unwrap();
        let cardinal = _cardinal_axis(&json!({"x": direction[0], "y": direction[1], "z": direction[2]}));
        let Some((axis, _)) = cardinal else { continue };
        for (key, hole) in holes {
            let hole_axis = _cardinal_axis(get(hole, "axis"));
            let center = get(hole, "center");
            if hole_axis.map_or(true, |h| h.0 != axis)
                || (or_num(_number(get(hole, "diameter")), Some(0.0)).unwrap() - diameter).abs() > 0.01
            {
                continue;
            }
            let (a, b) = _transverse(axis)?;
            let mut all = true;
            for name in [a, b] {
                let here = or_num(_number(get(center, name)), Some(0.0)).unwrap();
                if (here - py_float(&point[_xyz(name)])?).abs() > 0.01 {
                    all = false;
                    break;
                }
            }
            if all {
                keys.insert(key.clone());
            }
        }
    }
    Ok(keys)
}

#[cfg(test)]
mod pt008767_setup_plan_tests {
    use super::*;

    #[test]
    fn local_top_depth_sees_perpendicular_base_flange_and_floor_reqs_skip_through_slot_walls() {
        // PT-008767 upright flange X in [0, 15], Z in [0, 90]; protruding base flange X in [0, 140], Z in [0, 15].
        let faces = vec![
            json!({
                "id": "F15", "type": "plane", "axis": "z", "outward_side": "+Z", "coordinate": 15.0,
                "normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "area": 11000.0,
                "bbox": {"x_min": 15.0, "x_max": 140.0, "y_min": 0.0, "y_max": 120.0, "z_min": 15.0, "z_max": 15.0}
            }),
            json!({
                "id": "F22", "type": "plane", "axis": "x", "outward_side": "-X", "coordinate": 0.0,
                "normal": {"x": -1.0, "y": 0.0, "z": 0.0}, "area": 10000.0,
                "bbox": {"x_min": 0.0, "x_max": 0.0, "y_min": 0.0, "y_max": 120.0, "z_min": 0.0, "z_max": 90.0}
            }),
            // Through-slot along X at Y in [12.5, 27.5], Z in [30.5, 39.5]: flat top/bottom walls F28 (+Z at 30.5)
            // and F30 (-Z at 39.5) tangent to X-axis internal obround cylinder F29.
            json!({
                "id": "F28", "type": "plane", "axis": "z", "outward_side": "+Z", "coordinate": 30.5,
                "normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "area": 90.0,
                "bbox": {"x_min": 0.0, "x_max": 15.0, "y_min": 17.0, "y_max": 23.0, "z_min": 30.5, "z_max": 30.5}
            }),
            json!({
                "id": "F30", "type": "plane", "axis": "z", "outward_side": "-Z", "coordinate": 39.5,
                "normal": {"x": 0.0, "y": 0.0, "z": -1.0}, "area": 90.0,
                "bbox": {"x_min": 0.0, "x_max": 15.0, "y_min": 17.0, "y_max": 23.0, "z_min": 39.5, "z_max": 39.5}
            }),
            json!({
                "id": "F29", "type": "cylinder", "material_side": "internal", "diameter": 9.0,
                "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "area": 212.0,
                "bbox": {"x_min": 0.0, "x_max": 15.0, "y_min": 12.5, "y_max": 17.0, "z_min": 30.5, "z_max": 39.5}
            }),
        ];

        let dims = json!({
            "x_min": 0.0, "x_max": 140.0,
            "y_min": 0.0, "y_max": 120.0,
            "z_min": 0.0, "z_max": 90.0,
        });
        let plane_refs = _square_planes(&faces);

        // Approaching from >X at (Y=20, Z=35) with holder clearance radius 25 mm (reaches base flange at Z=15):
        // perpendicular flange F15 extends to X=140 -> local_top_depth must be 0.0 mm below X=140
        // (so total reach to X=0 is 140 mm, NOT 15 mm!).
        let top_pos_x = local_top_depth(&plane_refs, ">X", &dims, &json!({"y": 20.0, "z": 35.0}), 25.0, Some(&faces)).unwrap();
        assert!(
            top_pos_x.map_or(false, |d| d <= 0.5),
            "expected >X local_top_depth to see base flange at X=140 (depth ~0 below X_max), got {top_pos_x:?}"
        );

        // Approaching from <X at (Y=20, Z=35) with clearance radius 25 mm: flat back F22 at X=0 -> 0.0 mm below X_min
        // (so total reach to X=15 is 15 mm!).
        let top_neg_x = local_top_depth(&plane_refs, "<X", &dims, &json!({"y": 20.0, "z": 35.0}), 25.0, Some(&faces)).unwrap();
        assert!(
            top_neg_x.map_or(false, |d| d <= 0.5),
            "expected <X local_top_depth ~0 below X_min, got {top_neg_x:?}"
        );

        // _floor_requirements_with_faces must skip F28/F30 (through-slot flat walls tangent to F29)
        // so they produce ZERO false-positive undercut requirements!
        let reqs = _floor_requirements_with_faces(&plane_refs, &dims, &faces).unwrap();
        let f28_or_f30_req = reqs.iter().any(|r| r.id == "floor:F28" || r.id == "floor:F30");
        assert!(!f28_or_f30_req, "through-slot flat walls F28/F30 must not become Z-floor requirements");
        assert!(
            reqs.iter().all(|r| r.note.is_null()),
            "through-slot flat walls must not trigger undercut warnings"
        );
    }

    #[test]
    fn through_countersink_cone_access_and_open_side_pick_wide_mouth_setup() {
        // PT-008787: 2 mm plate at z in [-2, 0] with boss reaching z = -17.
        // Through-countersink cone opens wide (Ø8 mm) toward -Z (<Z) and narrows to Ø4 mm at z = 0 (>Z).
        let faces = vec![
            json!({
                "id": "F7", "type": "cone", "material_side": "internal", "axis_name": "z",
                "axis": {"x": 0.0, "y": 0.0, "z": -1.0}, "open_side": "-Z",
                "analytic_geometry": {
                    "minor_diameter_mm": 4.0, "major_diameter_mm": 8.0, "included_angle_deg": 90.0,
                    "axial_range_mm": [-2.0, 0.0]
                },
                "bbox": {"x_min": 31.88, "x_max": 39.88, "y_min": 11.74, "y_max": 15.74, "z_min": -2.0, "z_max": 0.0}
            }),
            json!({
                "id": "F8", "type": "cone", "material_side": "internal", "axis_name": "z",
                "axis": {"x": 0.0, "y": 0.0, "z": -1.0}, "open_side": "-Z",
                "analytic_geometry": {
                    "minor_diameter_mm": 4.0, "major_diameter_mm": 8.0, "included_angle_deg": 90.0,
                    "axial_range_mm": [-2.0, 0.0]
                },
                "bbox": {"x_min": 31.88, "x_max": 39.88, "y_min": 15.74, "y_max": 19.74, "z_min": -2.0, "z_max": 0.0}
            }),
        ];
        let hole = json!({
            "feature_id": "F7", "face_id": "F7", "source_face_ids": ["F7", "F8"],
            "diameter": 4.0, "depth": 2.0, "axis": {"x": 0.0, "y": 0.0, "z": -1.0},
            "center": {"x": 35.88, "y": 15.74, "z": -1.0}, "source": "through_countersink"
        });
        let access = hole_access(&hole, &faces).unwrap();
        let dirs: Vec<String> = as_list(get(&access, "directions")).iter().map(py_str).collect();
        assert!(dirs.contains(&">Z".to_string()) && dirs.contains(&"<Z".to_string()), "expected both ends open, got {dirs:?}");
        assert_eq!(get(&access, "axial_range_mm"), &json!([-2.0, 0.0]));

        let csk = json!({
            "id": "countersink-face-7", "linked_hole_id": "F7", "open_side": "-Z",
            "center": {"x": 35.88, "y": 15.74, "z": -1.0}
        });
        assert_eq!(_countersink_face(&csk, &hole, &access).unwrap(), Some("<Z".to_string()));
    }

    #[test]
    fn angled_hole_on_angled_entry_face_and_chamfered_cross_hole_are_reachable_while_undercut_stays_blocked() {
        // 1. PT-009227 (#2303): 45° angled hole perpendicular to a large angled entry face (with inner hole loop).
        let inv_s2 = std::f64::consts::FRAC_1_SQRT_2;
        let angled_hole = json!({
            "feature_id": "H_ang", "face_id": "F_cyl", "source_face_ids": ["F_cyl"],
            "diameter": 6.0, "depth": 15.0,
            "axis": {"x": inv_s2, "y": 0.0, "z": inv_s2},
            "center": {"x": 5.0, "y": 10.0, "z": 5.0}
        });
        let angled_faces = vec![
            json!({
                "id": "F_cyl", "type": "cylinder", "material_side": "internal", "diameter": 6.0,
                "axis": {"x": inv_s2, "y": 0.0, "z": inv_s2},
                "analytic_geometry": {
                    "axis_origin_mm": [5.0, 10.0, 5.0],
                    "axis_direction": [inv_s2, 0.0, inv_s2],
                    "radius_mm": 3.0,
                    "axial_range_mm": [-7.5, 7.5]
                },
                "bbox": {"x_min": -3.0, "x_max": 13.0, "y_min": 7.0, "y_max": 13.0, "z_min": -3.0, "z_max": 13.0}
            }),
            // Large angled entry face at t = +7.5 perpendicular to the hole (area 400 >> disc_area 28.3)
            json!({
                "id": "F_entry", "type": "plane", "normal": {"x": inv_s2, "y": 0.0, "z": inv_s2},
                "center": {"x": 5.0 + 7.5 * inv_s2, "y": 10.0, "z": 5.0 + 7.5 * inv_s2},
                "area": 400.0,
                "bbox": {"x_min": 0.0, "x_max": 25.0, "y_min": 0.0, "y_max": 20.0, "z_min": 0.0, "z_max": 25.0}
            }),
            // Back solid plane blocking the negative end
            json!({
                "id": "F_back", "type": "plane", "axis": "z", "coordinate": -10.0,
                "normal": {"x": 0.0, "y": 0.0, "z": -1.0}, "center": {"x": 0.0, "y": 10.0, "z": -10.0},
                "area": 600.0,
                "bbox": {"x_min": -20.0, "x_max": 20.0, "y_min": 0.0, "y_max": 20.0, "z_min": -10.0, "z_max": -10.0}
            }),
        ];
        let ang_access = hole_access(&angled_hole, &angled_faces).unwrap();
        let ang_dirs: Vec<String> = as_list(get(&ang_access, "directions")).iter().map(py_str).collect();
        assert!(
            !ang_dirs.is_empty(),
            "45° angled hole opening on large angled entry face must be reachable, got: {ang_access}"
        );

        // 2. PT-009199 (#2303): Radial cross-hole breaking through external cylinder OD via entry chamfer cone.
        let cross_hole = json!({
            "feature_id": "H_rad", "face_id": "F_rad", "source_face_ids": ["F_rad"],
            "diameter": 6.0, "depth": 10.0,
            "axis": {"x": 1.0, "y": 0.0, "z": 0.0},
            "center": {"x": 14.0, "y": 0.0, "z": 10.0}
        });
        let cross_faces = vec![
            json!({
                "id": "F_rad", "type": "cylinder", "material_side": "internal", "diameter": 6.0,
                "axis": {"x": 1.0, "y": 0.0, "z": 0.0},
                "analytic_geometry": {"axis_origin_mm": [14.0, 0.0, 10.0], "radius_mm": 3.0, "axial_range_mm": [10.0, 18.5]},
                "bbox": {"x_min": 10.0, "x_max": 18.5, "y_min": -3.0, "y_max": 3.0, "z_min": 7.0, "z_max": 13.0}
            }),
            // Entry chamfer cone bridging from x=18.5 out to the Ø40 OD at x=20.0
            json!({
                "id": "F_cone", "type": "cone", "material_side": "internal",
                "axis": {"x": 1.0, "y": 0.0, "z": 0.0},
                "center": {"x": 19.25, "y": 0.0, "z": 10.0},
                "analytic_geometry": {"axis_origin_mm": [19.25, 0.0, 10.0], "major_radius_mm": 4.5, "axial_range_mm": [18.5, 20.0]},
                "bbox": {"x_min": 18.5, "x_max": 20.0, "y_min": -4.5, "y_max": 4.5, "z_min": 5.5, "z_max": 14.5}
            }),
            // External cylinder OD R=20 around Z axis (opposite -X wall at x=-20 blocks -X, +X is open via F_cone)
            json!({
                "id": "F_od", "type": "cylinder", "material_side": "external", "diameter": 40.0,
                "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
                "analytic_geometry": {"axis_origin_mm": [0.0, 0.0, 0.0], "radius_mm": 20.0, "axial_range_mm": [0.0, 20.0]},
                "bbox": {"x_min": -20.0, "x_max": 20.0, "y_min": -20.0, "y_max": 20.0, "z_min": 0.0, "z_max": 20.0}
            }),
        ];
        let cross_access = hole_access(&cross_hole, &cross_faces).unwrap();
        let cross_dirs: Vec<String> = as_list(get(&cross_access, "directions")).iter().map(py_str).collect();
        assert_eq!(cross_dirs, vec![">X".to_string()], "chamfered radial cross-hole must open on >X and stay blocked on <X: {cross_access}");

        // 3. Annular O-ring groove floor (inner loop listed BEFORE outer loop!) -> open ("full"),
        //    whereas a truly covered internal undercut groove behind a solid top plane stays "none".
        let make_circle_3d = |r: f64, z: f64| -> Vec<Value> {
            (0..24)
                .map(|i| {
                    let a = 2.0 * std::f64::consts::PI * (i as f64) / 24.0;
                    json!([r * a.cos(), r * a.sin(), z])
                })
                .collect()
        };
        let oring_floor = json!({
            "id": "F_oring", "type": "plane", "axis": "z", "coordinate": 18.0, "outward_side": "+Z",
            "normal": {"x": 0.0, "y": 0.0, "z": 1.0},
            "bbox": {"x_min": -20.0, "x_max": 20.0, "y_min": -20.0, "y_max": 20.0, "z_min": 18.0, "z_max": 18.0},
            // Inner loop intentionally first to test area-based outer loop detection!
            "loops": [
                {"points_3d": make_circle_3d(18.5, 18.0)},
                {"points_3d": make_circle_3d(20.0, 18.0)}
            ]
        });
        let top_with_groove_opening = json!({
            "id": "F_top", "type": "plane", "axis": "z", "coordinate": 20.0, "outward_side": "+Z",
            "normal": {"x": 0.0, "y": 0.0, "z": 1.0},
            "bbox": {"x_min": -30.0, "x_max": 30.0, "y_min": -30.0, "y_max": 30.0, "z_min": 20.0, "z_max": 20.0},
            "loops": [
                {"points_3d": [[-30.0, -30.0, 20.0], [30.0, -30.0, 20.0], [30.0, 30.0, 20.0], [-30.0, 30.0, 20.0]]},
                {"points_3d": make_circle_3d(20.0, 20.0)}
            ]
        });
        let solid_ceiling = json!({
            "id": "F_ceil", "type": "plane", "axis": "z", "coordinate": 20.0, "outward_side": "+Z",
            "normal": {"x": 0.0, "y": 0.0, "z": 1.0},
            "bbox": {"x_min": -30.0, "x_max": 30.0, "y_min": -30.0, "y_max": 30.0, "z_min": 20.0, "z_max": 20.0},
            "loops": [
                {"points_3d": [[-30.0, -30.0, 20.0], [30.0, -30.0, 20.0], [30.0, 30.0, 20.0], [-30.0, 30.0, 20.0]]}
            ]
        });
        assert_eq!(floor_reach(&oring_floor, &[&oring_floor, &top_with_groove_opening]).unwrap(), "full");
        assert_eq!(floor_reach(&oring_floor, &[&oring_floor, &solid_ceiling]).unwrap(), "none");

        // 4. Double-ended countersunk through-hole must NOT collapse directions to empty in build_requirements.
        let thru_hole = json!({
            "feature_id": "H_thru", "face_id": "F10", "source_face_ids": ["F10"],
            "diameter": 6.0, "depth": 20.0,
            "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 0.0, "y": 0.0, "z": 10.0}
        });
        let thru_faces = vec![json!({
            "id": "F10", "type": "cylinder", "material_side": "internal", "diameter": 6.0,
            "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
            "analytic_geometry": {"axis_origin_mm": [0.0, 0.0, 10.0], "radius_mm": 3.0, "axial_range_mm": [0.0, 20.0]},
            "bbox": {"x_min": -3.0, "x_max": 3.0, "y_min": -3.0, "y_max": 3.0, "z_min": 0.0, "z_max": 20.0}
        })];
        let csks = json!({
            "H_thru": [
                {"id": "countersink-face-11", "open_side": "+Z", "center": {"x": 0.0, "y": 0.0, "z": 20.0}},
                {"id": "countersink-face-12", "open_side": "-Z", "center": {"x": 0.0, "y": 0.0, "z": 0.0}}
            ]
        });
        let dims = json!({"x_min": -20.0, "x_max": 20.0, "y_min": -20.0, "y_max": 20.0, "z_min": 0.0, "z_max": 20.0, "length": 40.0, "width": 40.0, "height": 20.0});
        let (reqs, _) = build_requirements(&[("H_thru".to_string(), thru_hole)], &thru_faces, &dims, Some(&csks), None, None, None).unwrap();
        assert_eq!(reqs.len(), 1);
        assert_ne!(reqs[0].directions, 0, "double-ended countersunk through-hole must remain reachable");
        assert_eq!(reqs[0].directions, (1 << 0) | (1 << 1), "both >Z and <Z must stay available");
    }

    #[test]
    fn non_cardinal_rim_holes_resolve_exact_axial_span_for_v_range_and_legacy_v15() {
        // Issue #2312 (PT-011784 receiver): Ø220 x 25 mm circular hub (z in [223.5, 248.5]) with 6 blind
        // Ø8 x 15 mm radial rim holes at ±45°, ±135°, and ±15° around Z (r = 95 -> 110 mm, z = 234 mm).
        let od_face = json!({
            "id": "F1", "type": "cylinder", "material_side": "external",
            "axis_name": "z", "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
            "center": {"x": 0.0, "y": 0.0, "z": 223.5},
            "diameter": 220.0, "length": 25.0, "angular_span_deg": 360.0,
            "analytic_geometry": {
                "radius_mm": 110.0,
                "axis_origin_mm": [0.0, 0.0, 223.5],
                "axis_direction": [0.0, 0.0, 1.0],
                "axial_range_mm": [223.5, 248.5]
            },
            "bbox": {"x_min": -110.0, "x_max": 110.0, "y_min": -110.0, "y_max": 110.0, "z_min": 223.5, "z_max": 248.5}
        });
        let z_mid = 234.0f64;
        let r_floor = 95.0f64;
        let r_od = 110.0f64;
        let hole_r = 4.0f64;
        let disc_area = std::f64::consts::PI * hole_r * hole_r;
        let cyl_area = std::f64::consts::PI * 8.0 * 15.0;

        let cases: &[(&str, &str, f64, &str)] = &[
            ("F8", "F23", 45.0_f64.to_radians(), "@Z+45"),
            ("F10", "F27", 135.0_f64.to_radians(), "@Z-45"),
            ("F13", "F30", (-45.0_f64).to_radians(), "@Z+135"),
            ("F14", "F31", (-15.0_f64).to_radians(), "@Z+105"),
            ("F15", "F32", 15.0_f64.to_radians(), "@Z+75"),
            ("F16", "F33", (-135.0_f64).to_radians(), "@Z-135"),
        ];

        for &use_v_range in &[true, false] {
            for &(cyl_id, floor_id, theta, expected_sel) in cases {
                let (dx, dy) = (theta.cos(), theta.sin());
                let (ox, oy) = (r_floor * dx, r_floor * dy);
                let (ex, ey) = (r_od * dx, r_od * dy);
                let (ax0, ax1) = if ox <= ex { (ox, ex) } else { (ex, ox) };
                let x_lo = ox.min(ex) - hole_r * dy.abs();
                let x_hi = ox.max(ex) + hole_r * dy.abs();
                let y_lo = oy.min(ey) - hole_r * dx.abs();
                let y_hi = oy.max(ey) + hole_r * dx.abs();

                let mut analytic = json!({
                    "radius_mm": hole_r,
                    "axis_origin_mm": [ox, oy, z_mid],
                    "axis_direction": [dx, dy, 0.0],
                    "axial_range_mm": [ax0, ax1]
                });
                if use_v_range {
                    analytic["v_range_mm"] = json!([0.0, 15.0]);
                }

                let cyl_face = json!({
                    "id": cyl_id, "type": "cylinder", "material_side": "internal",
                    "axis_name": "x",
                    "axis": {"x": dx, "y": dy, "z": 0.0},
                    "center": {"x": ox, "y": oy, "z": z_mid},
                    "diameter": 8.0, "length": 16.2, "angular_span_deg": 360.0,
                    "area": cyl_area,
                    "analytic_geometry": analytic,
                    "bbox": {
                        "x_min": x_lo, "x_max": x_hi,
                        "y_min": y_lo, "y_max": y_hi,
                        "z_min": z_mid - hole_r, "z_max": z_mid + hole_r
                    }
                });
                let floor_face = json!({
                    "id": floor_id, "type": "plane",
                    "normal": {"x": dx, "y": dy, "z": 0.0},
                    "center": {"x": ox, "y": oy, "z": z_mid},
                    "area": disc_area,
                    "bbox": {
                        "x_min": ox - hole_r * dy.abs(), "x_max": ox + hole_r * dy.abs(),
                        "y_min": oy - hole_r * dx.abs(), "y_max": oy + hole_r * dx.abs(),
                        "z_min": z_mid - hole_r, "z_max": z_mid + hole_r
                    }
                });
                let hole = json!({
                    "feature_id": cyl_id, "face_id": cyl_id, "source_face_ids": [cyl_id],
                    "diameter": 8.0, "depth": 15.0,
                    "axis": {"x": dx, "y": dy, "z": 0.0},
                    "center": {"x": ox, "y": oy, "z": z_mid}
                });

                let faces = vec![od_face.clone(), cyl_face, floor_face];
                let access = hole_access(&hole, &faces).unwrap();
                let dirs: Vec<String> = as_list(get(&access, "directions")).iter().map(py_str).collect();
                assert_eq!(
                    dirs,
                    vec![expected_sel.to_string()],
                    "{cyl_id} (use_v_range={use_v_range}) expected [{expected_sel}], got {access}"
                );
                assert!(
                    get(&access, "note").is_null(),
                    "{cyl_id} (use_v_range={use_v_range}) expected no error note, got {access}"
                );
                let span = as_list(get(&access, "axial_range_mm"));
                assert_eq!(span.len(), 2);
                let lo = _number(&span[0]).unwrap();
                let hi = _number(&span[1]).unwrap();
                assert!(
                    (lo - 95.0).abs() < 1e-3 && (hi - 110.0).abs() < 1e-3,
                    "{cyl_id} (use_v_range={use_v_range}) expected axial_range_mm [95, 110], got [{lo}, {hi}]"
                );
                let approach = _number(get(get(&access, "approach_planes"), expected_sel)).unwrap();
                assert!(
                    (approach - 110.0).abs() < 1e-3,
                    "{cyl_id} (use_v_range={use_v_range}) expected approach_plane 110.0, got {approach}"
                );
                assert!(
                    ((approach - lo) - 15.0).abs() < 1e-3,
                    "{cyl_id} (use_v_range={use_v_range}) expected reach_mm 15.0, got {}",
                    approach - lo
                );
            }
        }
    }

    #[test]
    fn yz_plane_angled_hole_resolves_for_v_range_and_legacy_v15_fallback() {
        // YZ-plane 45° blind radial hole (dx == 0) on an X-axis external cylinder OD (R = 110 mm).
        // Under v15, `axis_name` defaulted to "x" and `axial_range_mm` collapsed to [x, x] = [10.0, 10.0].
        let inv_s2 = std::f64::consts::FRAC_1_SQRT_2;
        let x_pos = 10.0f64;
        let r_floor = 95.0f64;
        let r_od = 110.0f64;
        let hole_r = 4.0f64;
        let oy = r_floor * inv_s2;
        let oz = r_floor * inv_s2;
        let ey = r_od * inv_s2;
        let ez = r_od * inv_s2;
        let cyl_area = std::f64::consts::PI * 8.0 * 15.0;
        let disc_area = std::f64::consts::PI * hole_r * hole_r;

        let od_face = json!({
            "id": "F_od", "type": "cylinder", "material_side": "external",
            "axis_name": "x", "axis": {"x": 1.0, "y": 0.0, "z": 0.0},
            "center": {"x": 0.0, "y": 0.0, "z": 0.0},
            "diameter": 220.0, "length": 25.0, "angular_span_deg": 360.0,
            "analytic_geometry": {
                "radius_mm": 110.0,
                "axis_origin_mm": [0.0, 0.0, 0.0],
                "axis_direction": [1.0, 0.0, 0.0],
                "axial_range_mm": [0.0, 25.0]
            },
            "bbox": {"x_min": 0.0, "x_max": 25.0, "y_min": -110.0, "y_max": 110.0, "z_min": -110.0, "z_max": 110.0}
        });
        let floor_face = json!({
            "id": "F_floor", "type": "plane",
            "normal": {"x": 0.0, "y": inv_s2, "z": inv_s2},
            "center": {"x": x_pos, "y": oy, "z": oz},
            "area": disc_area,
            "bbox": {
                "x_min": x_pos - hole_r, "x_max": x_pos + hole_r,
                "y_min": oy - hole_r * inv_s2, "y_max": oy + hole_r * inv_s2,
                "z_min": oz - hole_r * inv_s2, "z_max": oz + hole_r * inv_s2
            }
        });
        let hole = json!({
            "feature_id": "F_yz", "face_id": "F_yz", "source_face_ids": ["F_yz"],
            "diameter": 8.0, "depth": 15.0,
            "axis": {"x": 0.0, "y": inv_s2, "z": inv_s2},
            "center": {"x": x_pos, "y": oy, "z": oz}
        });

        for &use_v_range in &[true, false] {
            let mut analytic = json!({
                "radius_mm": hole_r,
                "axis_origin_mm": [x_pos, oy, oz],
                "axis_direction": [0.0, inv_s2, inv_s2],
                "axial_range_mm": [x_pos, x_pos]
            });
            if use_v_range {
                analytic["v_range_mm"] = json!([0.0, 15.0]);
            }
            let cyl_face = json!({
                "id": "F_yz", "type": "cylinder", "material_side": "internal",
                "axis_name": "x",
                "axis": {"x": 0.0, "y": inv_s2, "z": inv_s2},
                "center": {"x": x_pos, "y": oy, "z": oz},
                "diameter": 8.0, "length": 8.0, "angular_span_deg": 360.0,
                "area": cyl_area,
                "analytic_geometry": analytic,
                "bbox": {
                    "x_min": x_pos - hole_r, "x_max": x_pos + hole_r,
                    "y_min": oy - hole_r * inv_s2, "y_max": ey + hole_r * inv_s2,
                    "z_min": oz - hole_r * inv_s2, "z_max": ez + hole_r * inv_s2
                }
            });

            let faces = vec![od_face.clone(), cyl_face, floor_face.clone()];
            let access = hole_access(&hole, &faces).unwrap();
            let dirs: Vec<String> = as_list(get(&access, "directions")).iter().map(py_str).collect();
            assert_eq!(dirs.len(), 1, "YZ-plane hole (use_v_range={use_v_range}) expected 1 open direction, got {access}");
            assert!(
                get(&access, "note").is_null(),
                "YZ-plane hole (use_v_range={use_v_range}) expected no error note, got {access}"
            );
            let span = as_list(get(&access, "axial_range_mm"));
            let lo = _number(&span[0]).unwrap();
            let hi = _number(&span[1]).unwrap();
            assert!(
                (lo - 95.0).abs() < 0.05 && (hi - 110.0).abs() < 0.05,
                "YZ-plane hole (use_v_range={use_v_range}) expected axial_range_mm [95, 110], got [{lo}, {hi}]"
            );
            let sel = &dirs[0];
            let approach = _number(get(get(&access, "approach_planes"), sel)).unwrap();
            assert!(
                (approach - 110.0).abs() < 0.05,
                "YZ-plane hole (use_v_range={use_v_range}) expected approach_plane 110.0, got {approach}"
            );
        }
    }
}
