//! 1:1 Rust port of `backend/app/services/machining_frame.py` (447 lines, 18 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! The machining frame of a part: the frame square to its faces in which D2O mills it (#683).
//!
//! Port notes:
//! - Rotation rows are `Rows` ([[f64; 3]; 3]). A numpy matrix product or dot product is the sequential sum of the
//!   products (numpy calls BLAS); `np.linalg.det` is the cofactor sum (only its sign is read).
//! - `rotated_shape` takes the cadquery shape of `milling_surface_extraction` (`CqShape`); it needs the `occt`
//!   feature.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use std::borrow::Cow;

use crate::machining_source_analysis::{_analysis_digest, current_part_analysis};
use crate::part_record_store::{compact_analysis, full_analysis};
use crate::shared::prelude::*;

pub type V3 = [f64; 3];
pub type Rows = [[f64; 3]; 3];

pub const FRAME_KEY: &str = "frame";
pub const SCHEMA: i64 = 1;
pub const RULE: i64 = 5;
pub const KEPT_FILE_AXES_RULE: i64 = 3;
pub const IDENTITY: Rows = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
const _PERPENDICULAR_DOT: f64 = 0.0175;
const _CARDINAL_DOT: f64 = 0.99985;
/// `math.radians(0.8)`.
fn _orthogonal_tol_rad() -> f64 {
    0.8f64.to_radians()
}
/// `math.radians(0.05)`.
fn _min_turn_rad() -> f64 {
    0.05f64.to_radians()
}
pub const SQUARE_FACE_COSINE: f64 = 1.0 - 1e-6;

fn dot3(a: &V3, b: &V3) -> f64 {
    let mut acc = 0.0;
    for i in 0..3 {
        acc += a[i] * b[i];
    }
    acc
}

fn matvec(m: &Rows, v: &V3) -> V3 {
    [dot3(&m[0], v), dot3(&m[1], v), dot3(&m[2], v)]
}

fn matmul(a: &Rows, b: &Rows) -> Rows {
    let mut out = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            let mut acc = 0.0;
            for k in 0..3 {
                acc += a[i][k] * b[k][j];
            }
            out[i][j] = acc;
        }
    }
    out
}

fn det3(m: &Rows) -> f64 {
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
}

fn flat9(m: &Rows) -> Vec<f64> {
    m.iter().flat_map(|row| row.iter().copied()).collect()
}

/// `np.allclose(np.abs(rows), np.round(np.abs(rows)), atol=1e-9)`.
fn quarter_turn(m: &Rows) -> bool {
    let abs: Vec<f64> = flat9(m).iter().map(|v| v.abs()).collect();
    let rounded: Vec<f64> = abs.iter().map(|v| sc_np::np_round(*v, 0)).collect();
    sc_np::np_allclose(&abs, &rounded, 1e-5, 1e-9)
}

pub fn rows_value(m: &Rows) -> Value {
    json!(m.iter().map(|row| row.iter().map(|v| num_f(*v)).collect::<Vec<_>>()).collect::<Vec<_>>())
}

/// Rotation rows of a stored value (`np.asarray(stored, dtype=float)` of shape 3 x 3).
pub fn rows_of(value: &Value) -> Option<Rows> {
    let rows = items_if_list(value);
    if rows.len() != 3 {
        return None;
    }
    let mut out = [[0.0; 3]; 3];
    for (i, row) in rows.iter().enumerate() {
        let items = items_if_list(row);
        if items.len() != 3 {
            return None;
        }
        for (j, item) in items.iter().enumerate() {
            out[i][j] = py_float(item).ok()?;
        }
    }
    Some(out)
}

// py: backend/app/services/machining_frame.py::_unit_vec @ 0070eeb19ba5
pub fn _unit_vec(raw: &Value) -> Option<V3> {
    let values: Vec<&Value> = if let Some(map) = as_dict(raw) {
        ["x", "y", "z"].iter().map(|k| map.get(*k).unwrap_or(&NONE)).collect()
    } else if is_list(raw) && as_list(raw).len() == 3 {
        as_list(raw).iter().collect()
    } else {
        return None;
    };
    let mut vec = [0.0; 3];
    for (index, value) in values.iter().enumerate() {
        vec[index] = py_float(value).ok()?;
    }
    _unit_of(vec)
}

/// The unit vector of three floats (`_unit_vec` after the float conversion).
fn _unit_of(vec: V3) -> Option<V3> {
    if !vec.iter().all(|v| v.is_finite()) {
        return None;
    }
    let norm = py_sum_f64(vec.iter().map(|v| v * v), 0.0).sqrt();
    if norm > 1e-9 {
        Some([vec[0] / norm, vec[1] / norm, vec[2] / norm])
    } else {
        None
    }
}

// py: backend/app/services/machining_frame.py::turned_radial_rotation @ 16158c095a52
pub fn turned_radial_rotation(analysis: &Value, turn_axis: &str) -> ScResult<Option<Rows>> {
    let pi = std::f64::consts::PI;
    let (u_axis, v_axis) = match turn_axis {
        "z" => ("x", "y"),
        "x" => ("y", "z"),
        "y" => ("z", "x"),
        _ => return Ok(None),
    };
    let index = |key: &str| ["x", "y", "z"].iter().position(|k| *k == key).unwrap();
    let (t_idx, u_idx, v_idx) = (index(turn_axis), index(u_axis), index(v_axis));

    let mut hole_angles: Vec<f64> = Vec::new();
    let mut has_off_axis_hole = false;
    let mut collect_hole_vec = |raw: &Value, hole_angles: &mut Vec<f64>| -> ScResult<()> {
        let vec = match _unit_vec(raw) {
            Some(vec) if !(vec[t_idx].abs() > _PERPENDICULAR_DOT) => vec,
            _ => return Ok(()),
        };
        let (du, dv) = (vec[u_idx], vec[v_idx]);
        if py_hypot(du, dv) < 0.9 {
            return Ok(());
        }
        hole_angles.push(sc_py::py_mod_f64(dv.atan2(du), pi / 2.0)?);
        if du.abs() < _CARDINAL_DOT && dv.abs() < _CARDINAL_DOT {
            has_off_axis_hole = true;
        }
        Ok(())
    };
    let empty = json!({});
    let features = if is_dict(get(analysis, "machining_features")) { get(analysis, "machining_features") } else { &empty };
    for bucket in [get(analysis, "holes"), get(features, "holes")] {
        for hole in items_if_list(bucket) {
            if is_dict(hole) {
                collect_hole_vec(get(hole, "axis"), &mut hole_angles)?;
            }
        }
    }
    for face in items_if_list(get(analysis, "faces")) {
        if !is_dict(face) {
            continue;
        }
        if get_str(face, "type") == Some("cylinder") && get_str(face, "material_side") == Some("internal") {
            collect_hole_vec(get(face, "axis"), &mut hole_angles)?;
        }
    }

    if hole_angles.is_empty() || !has_off_axis_hole {
        return Ok(None);
    }

    let mut all_angles = hole_angles.clone();
    // Include planar side flats/keyway walls parallel to the turning axis.
    for face in items_if_list(get(analysis, "faces")) {
        if !is_dict(face) || get_str(face, "type") != Some("plane") {
            continue;
        }
        let area = get(face, "area");
        if !area.is_null() {
            if let Ok(value) = py_float(area) {
                if value < 1.0 {
                    continue;
                }
            }
        }
        let vec = match _unit_vec(or(get(face, "outward_normal"), get(face, "normal"))) {
            Some(vec) if !(vec[t_idx].abs() > _PERPENDICULAR_DOT) => vec,
            _ => continue,
        };
        let (du, dv) = (vec[u_idx], vec[v_idx]);
        if py_hypot(du, dv) >= 0.9 {
            all_angles.push(sc_py::py_mod_f64(dv.atan2(du), pi / 2.0)?);
        }
    }

    let cos4 = py_sum_f64(all_angles.iter().map(|a| (4.0 * a).cos()), 0.0);
    let sin4 = py_sum_f64(all_angles.iter().map(|a| (4.0 * a).sin()), 0.0);
    if py_hypot(cos4, sin4) < 1e-6 {
        return Ok(None);
    }
    let theta = sin4.atan2(cos4) / 4.0; // smallest angle in (-pi/4, pi/4]
    if theta.abs() <= _min_turn_rad() {
        return Ok(None);
    }
    for a in &all_angles {
        let diff = (4.0 * (a - theta)).sin().atan2((4.0 * (a - theta)).cos()).abs() / 4.0;
        if diff > _orthogonal_tol_rad() {
            return Ok(None);
        }
    }

    let (c, s) = (theta.cos(), theta.sin());
    let mut rows = [[0.0; 3]; 3];
    rows[t_idx][t_idx] = 1.0;
    rows[u_idx][u_idx] = c;
    rows[u_idx][v_idx] = s;
    rows[v_idx][u_idx] = -s;
    rows[v_idx][v_idx] = c;
    Ok(Some(rows))
}

// py: backend/app/services/machining_frame.py::frame_rotation @ c67d127f660f
pub fn frame_rotation(analysis: &Value) -> ScResult<Option<Rows>> {
    Ok(frame_decision(analysis)?.map(|decision| decision.0))
}

// py: backend/app/services/machining_frame.py::frame_decision @ 1c6a4412fde4
/// (rotation rows, tilted); None: the file axes.
pub fn frame_decision(analysis: &Value) -> ScResult<Option<(Rows, bool)>> {
    use crate::oriented_box::oriented_frame;
    use crate::part_size::{_axis_sides, _turned, face_cloud, SMALLER_SHARE};

    if !is_dict(analysis) {
        return Ok(None);
    }
    if let Some(turned) = _turned(analysis)? {
        let radial = turned_radial_rotation(analysis, &turned.0)?;
        let flat = _turned_flat_rotation(&turned.0, &turned.2);
        let rows = match (radial, flat) {
            (Some(radial), Some(flat)) => Some(matmul(&flat, &radial)),
            (Some(radial), None) => Some(radial),
            (None, Some(flat)) => Some(flat),
            (None, None) => None,
        };
        return Ok(rows.map(|rows| (rows, false)));
    }
    let axis_sides = _axis_sides(get(analysis, "bounding_box"));
    let cloud = match &axis_sides {
        Some(sides) => face_cloud(analysis, sides)?,
        None => None,
    };
    let found = cloud.as_ref().and_then(|(points, directions)| oriented_frame(points, directions));
    if let (Some(found), Some(sides)) = (&found, &axis_sides) {
        let product = 1.0 * found.1[0] * found.1[1] * found.1[2];
        if product < SMALLER_SHARE * (1.0 * sides[0] * sides[1] * sides[2]) {
            let vertices = &cloud.as_ref().unwrap().0;
            let ptp = |axis: &V3| -> f64 {
                let values: Vec<f64> = vertices.iter().map(|p| dot3(p, axis)).collect();
                sc_np::np_ptp(&values)
            };
            let sorted = py_sorted_by_key(found.0.iter().copied(), |axis| PyFloat(-ptp(axis)), false);
            let mut rows: Rows = [sorted[0], sorted[1], sorted[2]];
            if det3(&rows) < 0.0 {
                rows[2] = [-rows[2][0], -rows[2][1], -rows[2][2]];
            }
            if !quarter_turn(&rows) {
                // The face frame in the order and sense of the file axes; the squared part then lies flat.
                if let Some(untilted) = _untilt(&rows) {
                    return Ok(Some((untilted, true)));
                }
                return Ok(Some((rows, false)));
            }
        }
    }
    if let Some(square) = tilt_rotation(analysis, found.as_ref().map(|found| &found.0))? {
        return Ok(Some((square, true)));
    }
    let axis_sides = match axis_sides {
        Some(sides) => sides,
        None => return Ok(None),
    };
    Ok(flat_rotation(&axis_sides).map(|rows| (rows, false)))
}

// py: backend/app/services/machining_frame.py::square_face_area @ 57ce374d2358
pub fn square_face_area(analysis: &Value, rows: &Rows) -> f64 {
    let mut total = 0.0;
    for face in items_if_list(get(analysis, "faces")) {
        if !is_dict(face) || get_str(face, "type") != Some("plane") {
            continue;
        }
        let normal = match _unit_vec(or(get(face, "normal"), get(face, "outward_normal"))) {
            Some(normal) => normal,
            None => continue,
        };
        let product = matvec(rows, &normal);
        let largest = sc_np::np_max(&product.iter().map(|v| v.abs()).collect::<Vec<f64>>());
        if largest < SQUARE_FACE_COSINE {
            continue;
        }
        let area = match get(face, "area") {
            value if truthy(value) => py_float(value).unwrap_or(0.0),
            _ => 0.0,
        };
        total += if area.is_finite() && area > 0.0 { area } else { 0.0 };
    }
    total
}

// py: backend/app/services/machining_frame.py::_untilt @ 42d1c304fe75
pub fn _untilt(rows: &Rows) -> Option<Rows> {
    let frame = rows;
    let order: Vec<usize> = (0..3)
        .map(|axis| {
            let column: Vec<f64> = (0..3).map(|row| frame[row][axis].abs()).collect();
            sc_np::np_argmax(&column)
        })
        .collect();
    let mut sorted = order.clone();
    sorted.sort();
    if sorted != vec![0, 1, 2] {
        return None;
    }
    let mut result = [[0.0; 3]; 3];
    for axis in 0..3 {
        let sign = if frame[order[axis]][axis] >= 0.0 { 1.0 } else { -1.0 };
        for k in 0..3 {
            result[axis][k] = frame[order[axis]][k] * sign;
        }
    }
    if det3(&result) < 0.0 {
        return None;
    }
    Some(result)
}

// py: backend/app/services/machining_frame.py::_turn_onto @ 1939c93d9400
pub fn _turn_onto(direction: &V3, target: &V3) -> Rows {
    let cross = sc_np::np_cross(*direction, *target);
    let (sine, cosine) = (sc_np::norm(&cross), dot3(direction, target));
    if sine < 1e-12 {
        return IDENTITY;
    }
    let skew: Rows = [[0.0, -cross[2], cross[1]], [cross[2], 0.0, -cross[0]], [-cross[1], cross[0], 0.0]];
    let square = matmul(&skew, &skew);
    let factor = (1.0 - cosine) / (sine * sine);
    let mut out = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            out[i][j] = (IDENTITY[i][j] + skew[i][j]) + square[i][j] * factor;
        }
    }
    out
}

// py: backend/app/services/machining_frame.py::tilted_turning_axis @ 6e999edaf70a
pub fn tilted_turning_axis(analysis: &Value) -> ScResult<Option<V3>> {
    use crate::turned_features::{_cylinder_axis, _cylinder_center, turning_axis, AXIS_TOLERANCE_MM};

    if turning_axis(analysis, None)?.is_some() {
        return Ok(None);
    }
    let faces: Vec<&Value> = items_if_list(get(analysis, "faces"))
        .iter()
        .filter(|face| is_dict(face) && get_str(face, "type") == Some("cylinder") && get_str(face, "material_side") == Some("external"))
        .collect();
    let candidates: Vec<&Value> = items_if_list(get(analysis, "excluded_hole_candidates"))
        .iter()
        .filter(|item| is_dict(item) && get_str(item, "material_side") == Some("external"))
        .collect();
    for least in [359.0f64, 180.0] {
        let mut groups: Vec<(f64, V3, V3)> = Vec::new();
        let source = if !faces.is_empty() { &faces } else { &candidates };
        for item in source {
            let raw = get(item, "angular_span_deg");
            let span = if !raw.is_null() {
                match py_float(raw) {
                    Ok(span) => span,
                    Err(_) => continue,
                }
            } else if get(item, "partial_cylinder") == &Value::Bool(false) {
                360.0
            } else {
                0.0
            };
            let direction = _cylinder_axis(item).and_then(_unit_of);
            let centre = _cylinder_center(item);
            let (direction, centre) = match (direction, centre) {
                (Some(d), Some(c)) if !(span < least) => (d, c),
                _ => continue,
            };
            let largest = sc_np::np_max(&direction.iter().map(|v| v.abs()).collect::<Vec<f64>>());
            if largest >= SQUARE_FACE_COSINE {
                continue;
            }
            let weight = match get(item, "area") {
                value if truthy(value) => match py_float(value) {
                    Ok(area) if area != 0.0 => area,
                    Ok(_) => 1.0,
                    Err(_) => 1.0,
                },
                _ => 1.0,
            };
            let mut joined = false;
            for group in groups.iter_mut() {
                let offset = [centre[0] - group.2[0], centre[1] - group.2[1], centre[2] - group.2[2]];
                let along = dot3(&offset, &group.1);
                let lateral = [offset[0] - along * group.1[0], offset[1] - along * group.1[1], offset[2] - along * group.1[2]];
                if dot3(&direction, &group.1).abs() >= SQUARE_FACE_COSINE && sc_np::norm(&lateral) <= AXIS_TOLERANCE_MM {
                    group.0 += weight;
                    joined = true;
                    break;
                }
            }
            if !joined {
                groups.push((weight, direction, centre));
            }
        }
        if !groups.is_empty() {
            let mut best = &groups[0];
            for group in &groups[1..] {
                if group.0 > best.0 {
                    best = group;
                }
            }
            return Ok(Some(best.1));
        }
    }
    Ok(None)
}

// py: backend/app/services/machining_frame.py::tilt_rotation @ c9c4380f9985
/// Python default: `face_frame=None`.
pub fn tilt_rotation(analysis: &Value, face_frame: Option<&Rows>) -> ScResult<Option<Rows>> {
    let mut options: Vec<Rows> = Vec::new();
    if let Some(face_frame) = face_frame {
        if let Some(rows) = _untilt(face_frame) {
            options.push(rows);
        }
    }
    let direction = tilted_turning_axis(analysis)?;
    if let Some(direction) = direction {
        let nearest = sc_np::np_argmax(&direction.iter().map(|v| v.abs()).collect::<Vec<f64>>());
        let mut target = [0.0; 3];
        target[nearest] = if direction[nearest] > 0.0 { 1.0 } else { -1.0 };
        options.push(_turn_onto(&direction, &target));
    }
    if options.is_empty() {
        return Ok(None);
    }
    let file_area = square_face_area(analysis, &IDENTITY);
    let mut best = options[0];
    let mut best_key = square_face_area(analysis, &best);
    for rows in &options[1..] {
        let key = square_face_area(analysis, rows);
        if key > best_key {
            best = *rows;
            best_key = key;
        }
    }
    let best_area = square_face_area(analysis, &best);
    if best_area <= file_area && !(direction.is_some() && best_area == file_area && file_area == 0.0) {
        return Ok(None);
    }
    if sc_np::np_allclose(&flat9(&best), &flat9(&IDENTITY), 1e-5, 1e-12) {
        return Ok(None);
    }
    Ok(Some(best))
}

// py: backend/app/services/machining_frame.py::settled_rotation @ dbf0cbc7d74a
pub fn settled_rotation(tilt: &Rows, square: Option<&Rows>) -> Rows {
    match square {
        Some(square) => matmul(square, tilt),
        None => *tilt,
    }
}

/// Lay a flat turned disc/flange onto Z when its symmetry axis (`"x"` or `"y"`) is its shortest dimension.
/// Long shafts (`length >= diameter`, or symmetry axis `"z"`) stay untouched.
fn _turned_flat_rotation(turn_axis: &str, turned_box: &Value) -> Option<Rows> {
    use crate::part_size::_axis_sides;
    let turn_idx = match turn_axis {
        "x" => 0usize,
        "y" => 1usize,
        _ => return None,
    };
    let sides = _axis_sides(turned_box)?;
    let mut thin = 0usize;
    for index in 1..3 {
        if sides[index] < sides[thin] {
            thin = index;
        }
    }
    if thin != turn_idx {
        return None;
    }
    flat_rotation(&sides)
}

// py: backend/app/services/machining_frame.py::flat_rotation @ 183dfe1232ab
pub fn flat_rotation(axis_sides: &[f64]) -> Option<Rows> {
    use crate::part_size::SMALLER_SHARE;

    let mut thin = 0usize;
    for index in 1..3 {
        if axis_sides[index] < axis_sides[thin] {
            thin = index;
        }
    }
    if thin == 2 || axis_sides[thin] >= SMALLER_SHARE * axis_sides[2] {
        return None;
    }
    let others = py_sorted_by_key((0..3).filter(|index| *index != thin), |index| PyFloat(-axis_sides[*index]), false);
    let (first, second) = (others[0], others[1]);
    let mut rows = [[0.0; 3]; 3];
    rows[0][first] = 1.0;
    rows[1][second] = 1.0;
    rows[2][thin] = 1.0;
    if det3(&rows) < 0.0 {
        rows[2] = [-rows[2][0], -rows[2][1], -rows[2][2]];
    }
    Some(rows)
}

// py: backend/app/services/machining_frame.py::rotated_shape @ 3c2c50c1cd84
pub fn rotated_shape(
    shape: &crate::milling_surface_extraction::CqShape,
    rotation: &Rows,
) -> ScResult<crate::milling_surface_extraction::CqShape> {
    #[cfg(feature = "solidcore")]
    {
        use d2cnc_cad::sc_occ::gp::gp_Trsf;
        use d2cnc_cad::sc_occ::BRepBuilderAPI::BRepBuilderAPI_Transform;
        let occ = |error: d2cnc_cad::sc_occ::OccError| ScError::RuntimeError(format!("{error:?}"));
        let wrapped = shape.wrapped.as_ref().ok_or_else(|| ScError::RuntimeError("the shape has no OCCT shape".into()))?;
        let mut trsf = gp_Trsf::new();
        let [r0, r1, r2] = rotation;
        trsf.SetValues(r0[0], r0[1], r0[2], 0.0, r1[0], r1[1], r1[2], 0.0, r2[0], r2[1], r2[2], 0.0).map_err(occ)?;
        let mut builder = BRepBuilderAPI_Transform::new(wrapped, &trsf, true).map_err(occ)?;
        let turned = builder.Shape().map_err(occ)?;
        Ok(crate::milling_surface_extraction::CqShape { wrapped: Some(turned), ..Default::default() })
    }
    #[cfg(not(feature = "solidcore"))]
    {
        Err(ScError::RuntimeError("needs the occt feature".into()))
    }
}

/// `powder_geometry_nodes.STOCK_FRAME_SCHEMA`.
const STOCK_FRAME_SCHEMA: i64 = 1;

// py: backend/app/services/machining_frame.py::frame_record @ be73389f80d1
/// Python default: `analysis=None`.
pub fn frame_record(rotation: Option<&Rows>, analysis: Option<&Value>) -> ScResult<Value> {
    let (rotation, analysis) = match (rotation, analysis) {
        (Some(rotation), Some(analysis)) if !analysis.is_null() => (rotation, analysis),
        _ => return Ok(json!({"schema": SCHEMA, "rule": RULE, "rotation": Value::Null})),
    };
    // Stored with each face list once; the digest is of the whole analysis (``part_record_store``).
    let analysis = full_analysis(analysis);
    Ok(json!({"schema": SCHEMA, "rule": RULE, "rotation": rows_value(rotation), "analysis": compact_analysis(&analysis).into_owned(),
              "analysis_sha256": crate::hooks::digest(&analysis)?}))
}

/// `int(frame.get("rule") or 1)`.
fn rule_of(frame: &Value) -> ScResult<i64> {
    let rule = get(frame, "rule");
    if truthy(rule) {
        py_int_of(rule)
    } else {
        Ok(1)
    }
}

// py: backend/app/services/machining_frame.py::has_frame_decision @ 882f75dbe77f
pub fn has_frame_decision(record: &Value) -> ScResult<bool> {
    let frame = get(record, FRAME_KEY);
    if !is_dict(frame) || !py_eq(get(frame, "schema"), &json!(SCHEMA)) {
        return Ok(false);
    }
    Ok(truthy(get(frame, "rotation")) || rule_of(frame)? >= KEPT_FILE_AXES_RULE)
}

// py: backend/app/services/machining_frame.py::outdated_decision @ 80a2adab266d
pub fn outdated_decision(record: &Value) -> ScResult<bool> {
    let frame = get(record, FRAME_KEY);
    if !has_frame_decision(record)? || rule_of(frame)? >= RULE {
        return Ok(false);
    }
    let stored = get(frame, "rotation");
    let stored_rows = if truthy(stored) {
        match rows_of(stored) {
            Some(rows) => Some(rows),
            None => return Ok(false),
        }
    } else {
        None
    };
    let decision = frame_decision(get(record, "analysis"))?;
    if matches!(decision, Some((_, true))) {
        return Ok(stored_rows.map_or(true, |rows| quarter_turn(&rows)));
    }
    // Rule 5+: flat turned discs/flanges with symmetry axis X or Y now lay flat onto Z.
    match (stored_rows, decision) {
        (None, Some(_)) => Ok(true),
        (Some(stored), Some((desired, _))) => {
            Ok(!sc_np::np_allclose(&flat9(&stored), &flat9(&desired), 1e-5, 1e-9))
        }
        _ => Ok(false),
    }
}

// py: backend/app/services/machining_frame.py::current_frame @ 86a1300498c9
pub fn current_frame(record: &Value) -> ScResult<Option<Value>> {
    let frame = get(record, FRAME_KEY);
    if !has_frame_decision(record)? || !truthy(get(frame, "rotation")) {
        return Ok(None);
    }
    let analysis = get(frame, "analysis");
    if !is_dict(analysis) || !py_eq(get(frame, "analysis_sha256"), &json!(_analysis_digest(analysis, None)?)) {
        return Ok(None);
    }
    // `whole is analysis`: the same object (`Cow::Borrowed`) keeps the frame as it is.
    let whole = match full_analysis(analysis) {
        Cow::Borrowed(_) => return Ok(Some(frame.clone())),
        Cow::Owned(whole) => whole,
    };
    // The stored analysis that is replaced is not copied.
    let mut out = as_dict(frame).map(|map| crate::part_record_store::copy_except(map, &["analysis"])).unwrap_or_default();
    out.insert("analysis".into(), whole);
    Ok(Some(Value::Object(out)))
}

// py: backend/app/services/machining_frame.py::to_part_matrix @ 675652cb3845
pub fn to_part_matrix(rotation: Option<&Rows>) -> Vec<f64> {
    let rows = rotation.unwrap_or(&IDENTITY);
    // Column-major of the inverse (the transpose): column j of the inverse is row j of the rotation.
    let mut out: Vec<f64> = Vec::with_capacity(16);
    for row in rows {
        out.extend_from_slice(row);
        out.push(0.0);
    }
    out.extend_from_slice(&[0.0, 0.0, 0.0, 1.0]);
    out
}

// py: backend/app/services/machining_frame.py::machining_box @ b1392b7dc847
pub fn machining_box(geometry: &Value, node_id: Option<&Value>) -> ScResult<Option<Value>> {
    let node = node_id.filter(|id| !id.is_null()).map(py_str);
    let empty = json!({});
    let geometry = if geometry.is_null() { &empty } else { geometry };
    let record = match current_part_analysis(geometry, node.as_deref(), None, None)? {
        Some(record) => record,
        None => return Ok(None),
    };
    let frame = current_frame(&record)?;
    let source = frame.as_ref().unwrap_or(&record);
    let analysis = or(get(source, "analysis"), &empty);
    let b = or(get(analysis, "bounding_box"), &empty);
    let read = |key: &str| -> Option<f64> { as_dict(b).and_then(|map| map.get(key)).and_then(|v| py_float(v).ok()) };
    let mut low = [0.0; 3];
    let mut high = [0.0; 3];
    for (index, key) in ["x", "y", "z"].iter().enumerate() {
        match read(&format!("{key}_min")) {
            Some(value) => low[index] = value,
            None => return Ok(None),
        }
    }
    for (index, key) in ["x", "y", "z"].iter().enumerate() {
        match read(&format!("{key}_max")) {
            Some(value) => high[index] = value,
            None => return Ok(None),
        }
    }
    let sides: Vec<f64> = (0..3).map(|index| high[index] - low[index]).collect();
    if !sides.iter().all(|side| side.is_finite() && *side > 0.0) {
        return Ok(None);
    }
    let rotation: Value = match &frame {
        Some(frame) => get(frame, "rotation").clone(),
        None => rows_value(&IDENTITY),
    };
    let centre: Vec<f64> = (0..3).map(|index| (low[index] + high[index]) / 2.0).collect();
    let mut matrix: Vec<Value> = Vec::new();
    for row in 0..3 {
        let mut items: Vec<Value> = as_list(&as_list(&rotation).get(row).cloned().unwrap_or(Value::Null)).to_vec();
        items.push(num_f(-centre[row]));
        matrix.push(Value::Array(items));
    }
    matrix.push(json!([0.0, 0.0, 0.0, 1.0]));
    Ok(Some(json!({
        "width": num_f(sides[0]), "height": num_f(sides[1]), "depth": num_f(sides[2]),
        "stock_frame": {"schema": STOCK_FRAME_SCHEMA, "source": if frame.is_some() { "part_faces" } else { "part_step_axes" },
                        "units": "mm", "assembly_to_stock": matrix,
                        "finished_bounds_mm": {"min": sides.iter().map(|s| num_f(-s / 2.0)).collect::<Vec<_>>(),
                                               "max": sides.iter().map(|s| num_f(s / 2.0)).collect::<Vec<_>>()}},
    })))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn turned_cylinder_analysis(axis: &str, diameter: f64, length: f64, extra_holes: Vec<Value>) -> Value {
        let r = diameter / 2.0;
        let h = length / 2.0;
        let (x_ext, y_ext, z_ext, axis_vec) = match axis {
            "x" => (h, r, r, json!({"x": 1.0, "y": 0.0, "z": 0.0})),
            "y" => (r, h, r, json!({"x": 0.0, "y": 1.0, "z": 0.0})),
            "z" => (r, r, h, json!({"x": 0.0, "y": 0.0, "z": 1.0})),
            _ => unreachable!(),
        };
        let area = std::f64::consts::PI * diameter * length;
        let end_area = std::f64::consts::PI * r * r;
        let bbox = json!({
            "x_min": -x_ext, "x_max": x_ext,
            "y_min": -y_ext, "y_max": y_ext,
            "z_min": -z_ext, "z_max": z_ext,
            "width": 2.0 * x_ext, "height": 2.0 * y_ext, "depth": 2.0 * z_ext,
        });
        let cyl = json!({
            "id": "F1",
            "type": "cylinder",
            "material_side": "external",
            "axis_name": axis,
            "axis": axis_vec,
            "center": {"x": 0.0, "y": 0.0, "z": 0.0},
            "diameter": diameter,
            "angular_span_deg": 360.0,
            "area": area,
            "bbox": bbox,
        });
        let mut neg_normal = json!({"x": 0.0, "y": 0.0, "z": 0.0});
        let mut pos_normal = json!({"x": 0.0, "y": 0.0, "z": 0.0});
        neg_normal[axis] = json!(-1.0);
        pos_normal[axis] = json!(1.0);
        let end_lo = json!({
            "id": "F2", "type": "plane", "normal": neg_normal, "outward_normal": neg_normal,
            "area": end_area, "center": {"x": 0.0, "y": 0.0, "z": 0.0},
        });
        let end_hi = json!({
            "id": "F3", "type": "plane", "normal": pos_normal, "outward_normal": pos_normal,
            "area": end_area, "center": {"x": 0.0, "y": 0.0, "z": 0.0},
        });
        json!({
            "bounding_box": bbox,
            "faces": [cyl, end_lo, end_hi],
            "excluded_hole_candidates": [cyl],
            "holes": extra_holes,
        })
    }

    fn rotated_extents(rows: &Rows, extents: V3) -> V3 {
        let mut out = [0.0; 3];
        for i in 0..3 {
            out[i] = rows[i][0].abs() * extents[0] + rows[i][1].abs() * extents[1] + rows[i][2].abs() * extents[2];
        }
        out
    }

    #[test]
    fn flat_disc_on_y_axis_rotates_thin_axis_to_z() {
        // Reproduces PT-004767: Ø320 × 25 mm flat circular disc lying in X-Z plane (symmetry axis Y).
        let analysis = turned_cylinder_analysis("y", 320.0, 25.0, vec![]);
        let (rows, tilted) = frame_decision(&analysis).unwrap().expect("flat disc on Y must rotate onto Z");
        assert!(!tilted);
        assert!((det3(&rows) - 1.0).abs() < 1e-9, "rotation must be right-handed, det={}", det3(&rows));
        let dims = rotated_extents(&rows, [320.0, 25.0, 320.0]);
        assert!((dims[0] - 320.0).abs() < 1e-6);
        assert!((dims[1] - 320.0).abs() < 1e-6);
        assert!((dims[2] - 25.0).abs() < 1e-6);
    }

    #[test]
    fn flat_disc_on_x_axis_rotates_thin_axis_to_z() {
        let analysis = turned_cylinder_analysis("x", 320.0, 25.0, vec![]);
        let (rows, tilted) = frame_decision(&analysis).unwrap().expect("flat disc on X must rotate onto Z");
        assert!(!tilted);
        assert!((det3(&rows) - 1.0).abs() < 1e-9);
        let dims = rotated_extents(&rows, [25.0, 320.0, 320.0]);
        assert!((dims[0] - 320.0).abs() < 1e-6);
        assert!((dims[1] - 320.0).abs() < 1e-6);
        assert!((dims[2] - 25.0).abs() < 1e-6);
    }

    #[test]
    fn flat_disc_with_off_axis_radial_hole_composes_radial_and_flat_rotations() {
        let theta = 30.0_f64.to_radians();
        // Radial hole perpendicular to Y in the X-Z plane at 30 deg.
        let hole_axis = [theta.sin(), 0.0, theta.cos()];
        let analysis = turned_cylinder_analysis(
            "y",
            320.0,
            25.0,
            vec![json!({"id": "H1", "axis": {"x": hole_axis[0], "y": hole_axis[1], "z": hole_axis[2]}})],
        );
        let (rows, tilted) = frame_decision(&analysis).unwrap().expect("flat disc with radial hole must rotate");
        assert!(!tilted);
        assert!((det3(&rows) - 1.0).abs() < 1e-9);
        // Symmetry axis Y maps to ±Z.
        let mapped_y = matvec(&rows, &[0.0, 1.0, 0.0]);
        assert!(mapped_y[2].abs() > 0.9999, "Y symmetry axis should map to Z, got {mapped_y:?}");
        // Off-axis radial hole aligns onto a horizontal cardinal axis (±X or ±Y).
        let mapped_hole = matvec(&rows, &hole_axis);
        assert!(mapped_hole[2].abs() < 1e-6, "radial hole must remain horizontal, got {mapped_hole:?}");
        assert!(
            mapped_hole[0].abs() > 0.9999 || mapped_hole[1].abs() > 0.9999,
            "radial hole should align with cardinal X or Y, got {mapped_hole:?}"
        );
    }

    #[test]
    fn flat_disc_already_on_z_axis_keeps_file_axes() {
        let analysis = turned_cylinder_analysis("z", 320.0, 25.0, vec![]);
        assert!(frame_decision(&analysis).unwrap().is_none());
    }

    #[test]
    fn long_turned_shafts_stay_unflipped() {
        for axis in ["x", "y", "z"] {
            let analysis = turned_cylinder_analysis(axis, 30.0, 200.0, vec![]);
            assert!(
                frame_decision(&analysis).unwrap().is_none(),
                "long shaft along {axis} should not be rotated by flat_rotation"
            );
        }
    }

    #[test]
    fn outdated_decision_flags_rule_4_flat_disc_record() {
        let analysis = turned_cylinder_analysis("y", 320.0, 25.0, vec![]);
        let rule4 = json!({
            "analysis": analysis,
            "frame": {"schema": SCHEMA, "rule": 4, "rotation": null},
        });
        assert!(outdated_decision(&rule4).unwrap());
        let rule5 = json!({
            "analysis": analysis,
            "frame": {"schema": SCHEMA, "rule": RULE, "rotation": null},
        });
        assert!(!outdated_decision(&rule5).unwrap());
    }
}
