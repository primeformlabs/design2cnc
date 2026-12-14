//! 1:1 Rust port of `backend/app/services/face_steps.py`: the milling plan step that makes each plane and round
//! face of a part, by the B-rep edges (the face check names it).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! Port notes:
//! - `plan` is the dict of the plan (`MachiningGeometryPlan.to_dict`): `operations` (each step as
//!   `MachiningPlanOperation.to_dict`) and `stock`. A step dict with no `status` is "ready" (the dataclass default).
//! - Python sets of edge and face ids iterate in hash order. The port iterates them in insertion order. Only the
//!   floor of a blind hole whose edges touch two hole steps can see the difference (Python is not deterministic
//!   there either).
//! - The step numbers of a `through-...-F<n>-<k>` id: an id with digits that are no ASCII digits is read as a large
//!   number (Python `int` reads every Unicode digit).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use std::sync::OnceLock;

use regex::Regex;

use crate::shared::prelude::*;

pub const TOLERANCE_MM: f64 = 0.05;
pub const STOCK: &str = "stock";
// The parameter of a step that the plan adds for faces with no other step (milling_face_gaps, d2o#1934).
pub const GAP_STEP: &str = "gap_step";

/// A normal is across the tool axis when its part along the axis is this small (about 1 degree, as in face_check).
pub fn ACROSS() -> f64 {
    (1.0 - 0.99985f64.powf(2.0)).sqrt()
}

// Python `re.match` with `$`: the end of the text, or before a newline at the end.
fn FACE_ID() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"^F\d+\n?\z").unwrap())
}

fn THROUGH() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"^through-[a-z_]+-(F\d+)-(\d+)\n?\z").unwrap())
}

fn FLOOR() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"^(?:pocket|slot|step|recess)-(F\d+)\n?\z").unwrap())
}

type Faces<'a> = IndexMap<String, &'a Value>;
type EdgeFaces = IndexMap<String, IndexSet<String>>;

/// `float(point[index])` of a point list (IndexError when it is too short).
fn _at(items: &[Value], index: usize) -> ScResult<f64> {
    py_float(items.get(index).ok_or_else(|| ScError::index_error("list index out of range"))?)
}

/// The edge ids of a list of outline segments (`{str(s.get("edge_id")) for s in segments if dict and edge_id}`).
fn _segment_edges(segments: &[Value]) -> IndexSet<String> {
    segments
        .iter()
        .filter(|segment| is_dict(segment) && truthy(get(segment, "edge_id")))
        .map(|segment| py_str(get(segment, "edge_id")))
        .collect()
}

/// `getattr(step, "status", "ready")` of a step dict.
fn _status(step: &Value) -> &Value {
    static READY: OnceLock<Value> = OnceLock::new();
    match as_dict(step).and_then(|map| map.get("status")) {
        Some(value) => value,
        None => READY.get_or_init(|| json!("ready")),
    }
}

// py: backend/app/services/face_steps.py::_number @ 53ec0bf2d114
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

// py: backend/app/services/face_steps.py::_value @ 2d0e9327aa12
/// A number, or infinity when there is none (0.0 is a number).
pub fn _value(value: &Value) -> f64 {
    _number(value).unwrap_or(f64::INFINITY) // py-suspect-ok
}

// py: backend/app/services/face_steps.py::_selector @ eb27981b469f
pub fn _selector(value: &Value) -> Option<(&'static str, i64)> {
    let text = sc_py::py_lower(sc_py::py_strip(&py_str(or(value, &json!(""))), None));
    let chars: Vec<char> = text.chars().collect();
    if chars.len() == 2 && "<>".contains(chars[0]) && "xyz".contains(chars[1]) {
        let axis = match chars[1] {
            'x' => "x",
            'y' => "y",
            _ => "z",
        };
        return Some((axis, if chars[0] == '>' { 1 } else { -1 }));
    }
    None
}

// py: backend/app/services/face_steps.py::_cardinal @ c75000780696
pub fn _cardinal(value: &Value) -> Option<&'static str> {
    if let Some(text) = value.as_str() {
        return match text {
            "x" => Some("x"),
            "y" => Some("y"),
            "z" => Some("z"),
            _ => None,
        };
    }
    if !is_dict(value) {
        return None;
    }
    let values: Vec<f64> = ["x", "y", "z"].iter().map(|key| or_num(_number(get(value, key)), Some(0.0)).unwrap()).collect();
    let size = py_sum_f64(values.iter().map(|item| item * item), 0.0).sqrt();
    if size <= 0.0 {
        return None;
    }
    let index = py_max_by_key(0..3usize, |item| PyFloat(values[*item].abs())).unwrap();
    if values[index].abs() / size >= 0.99985 {
        Some(["x", "y", "z"][index])
    } else {
        None
    }
}

// py: backend/app/services/face_steps.py::_plane_normal_axis @ 671211119692
pub fn _plane_normal_axis(face: &Value) -> Option<&'static str> {
    if get_str(face, "type") != Some("plane") {
        return None;
    }
    let axis = get(face, "axis");
    _cardinal(or(get(face, "normal"), get(face, "outward_normal"))).or_else(|| {
        if get(face, "normal").is_null() {
            match axis.as_str() {
                Some("x") => Some("x"),
                Some("y") => Some("y"),
                Some("z") => Some("z"),
                _ => None,
            }
        } else {
            None
        }
    })
}

// py: backend/app/services/face_steps.py::_loop_edges @ e23f2c825bfc
pub fn _loop_edges(face: &Value) -> IndexSet<String> {
    let mut found = IndexSet::new();
    for loop_ in items_if_list(get(face, "loops")).iter().filter(|item| is_dict(item)) {
        for edge in as_list(get(loop_, "edge_ids")) {
            if truthy(edge) {
                found.insert(py_str(edge));
            }
        }
    }
    found
}

// py: backend/app/services/face_steps.py::_on_outline @ 9514fccbd410
/// A wall along the tool axis that lies on the outline: a cylinder on one of its circles, or a plane on one of its
/// lines (the outline seen along the tool axis).
pub fn _on_outline(face: &Value, segments: &[Value], axis: &str) -> ScResult<bool> {
    let segments: Vec<&Value> = segments.iter().filter(|segment| is_dict(segment)).collect();
    if get_str(face, "type") == Some("cylinder") && _cardinal(get(face, "axis")) == Some(axis) {
        for segment in &segments {
            if get_str(segment, "type") != Some("line")
                && _on_cylinder(face, as_list(get(segment, "points_3d")), Some(false))?
            {
                return Ok(true);
            }
        }
        return Ok(false);
    }
    if get_str(face, "type") != Some("plane") {
        return Ok(false);
    }
    let normal = _plane_normal_axis(face);
    let coordinate = _number(get(face, "coordinate"));
    let (Some(normal), Some(coordinate)) = (normal, coordinate) else { return Ok(false) };
    if normal == axis {
        return Ok(false);
    }
    let other = ["x", "y", "z"].into_iter().find(|key| *key != axis && *key != normal).unwrap();
    let index = ["x", "y", "z"].iter().position(|key| *key == normal).unwrap();
    let other_index = ["x", "y", "z"].iter().position(|key| *key == other).unwrap();
    let box_ = get(face, "bbox");
    let (low, high) = (_number(get(box_, &format!("{other}_min"))), _number(get(box_, &format!("{other}_max"))));
    for segment in &segments {
        let points: Vec<&Vec<Value>> = as_list(get(segment, "points_3d"))
            .iter()
            .filter_map(|point| match point {
                Value::Array(items) if items.len() == 3 => Some(items),
                _ => None,
            })
            .collect();
        if points.len() < 2 {
            continue;
        }
        let is_line = get_str(segment, "type") == Some("line");
        if is_line {
            let mut on_line = true;
            for point in &points {
                if (py_float(&point[index])? - coordinate).abs() > TOLERANCE_MM {
                    on_line = false;
                    break;
                }
            }
            if on_line {
                if let (Some(low), Some(high)) = (low, high) {
                    let mut values = Vec::with_capacity(points.len());
                    for point in &points {
                        values.push(py_float(&point[other_index])?);
                    }
                    let least = values[1..].iter().fold(values[0], |acc, item| py_min2(acc, *item));
                    let most = values[1..].iter().fold(values[0], |acc, item| py_max2(acc, *item));
                    if least < high - TOLERANCE_MM && most > low + TOLERANCE_MM {
                        return Ok(true);
                    }
                }
            }
        } else if let (Some(low), Some(high)) = (low, high) {
            // Also check straight sub-spans within polyline / tessellated outline segments.
            for pair in points.windows(2) {
                if (py_float(&pair[0][index])? - coordinate).abs() <= TOLERANCE_MM
                    && (py_float(&pair[1][index])? - coordinate).abs() <= TOLERANCE_MM
                {
                    let a = py_float(&pair[0][other_index])?;
                    let b = py_float(&pair[1][other_index])?;
                    if py_min2(a, b) < high - TOLERANCE_MM && py_max2(a, b) > low + TOLERANCE_MM {
                        return Ok(true);
                    }
                }
            }
        }
    }
    Ok(false)
}

// py: backend/app/services/face_steps.py::_point_segments @ 1bf22e408f2e
/// The lines of an outline that has points and no segments (`profile-silhouette`, #1536), with their part
/// coordinates. Its points are about the centre of the part box, as the other outlines.
pub fn _point_segments(profile: &Value, box_: &Value) -> ScResult<Vec<Value>> {
    let points: Vec<&Vec<Value>> = as_list(get(get(profile, "profile"), "points"))
        .iter()
        .filter_map(|point| match point {
            Value::Array(items) if items.len() >= 2 => Some(items),
            _ => None,
        })
        .collect();
    let centre: Vec<f64> = ["x", "y"]
        .iter()
        .map(|key| (_value(get(box_, &format!("{key}_min"))) + _value(get(box_, &format!("{key}_max")))) / 2.0)
        .collect();
    if points.len() < 3 || !centre.iter().all(|value| value.is_finite()) {
        return Ok(Vec::new());
    }
    let mut corners = Vec::with_capacity(points.len());
    for point in &points {
        corners.push(vec![py_float(&point[0])? + centre[0], py_float(&point[1])? + centre[1], 0.0]);
    }
    let n = corners.len();
    Ok((0..n)
        .map(|index| {
            let previous = &corners[(index + n - 1) % n];
            let corner = &corners[index];
            json!({"type": "line", "points_3d": [
                previous.iter().map(|v| num_f(*v)).collect::<Vec<_>>(),
                corner.iter().map(|v| num_f(*v)).collect::<Vec<_>>()]})
        })
        .collect())
}

// py: backend/app/services/face_steps.py::_on_cylinder @ 3f63645fa524
/// Every point lies on the cylinder surface (radius, and with `span` the axial range). Python default: `span=True`.
pub fn _on_cylinder(face: &Value, points: &[Value], span: Option<bool>) -> ScResult<bool> {
    let span = span.unwrap_or(true);
    let geometry = get(face, "analytic_geometry");
    let (origin, direction) = (get(geometry, "axis_origin_mm"), get(geometry, "axis_direction"));
    let radius = or_num(
        _number(get(geometry, "radius_mm")),
        Some(or_num(_number(get(face, "diameter")), Some(0.0)).unwrap() / 2.0),
    )
    .unwrap();
    let (Value::Array(origin), Value::Array(direction)) = (origin, direction) else { return Ok(false) };
    if !(radius > 0.0) {
        return Ok(false);
    }
    let mut squares = Vec::with_capacity(direction.len());
    for item in direction {
        squares.push(py_float(item)?.powf(2.0));
    }
    let size = py_sum_f64(squares, 0.0).sqrt();
    let size = if size != 0.0 { size } else { 1.0 };
    let mut axis = Vec::with_capacity(direction.len());
    for item in direction {
        axis.push(py_float(item)? / size);
    }
    // Prefer exact signed `v_range_mm` along `axis_direction` from `axis_origin_mm` when available.
    let v_values = as_list(get(geometry, "v_range_mm"));
    let v_range: Option<(f64, f64)> = if span && v_values.len() == 2 {
        let (a, b) = (py_float(&v_values[0])?, py_float(&v_values[1])?);
        Some(if b < a { (b, a) } else { (a, b) })
    } else {
        None
    };
    // sorted(geometry.get("axial_range_mm") or []): only a range of two values is read.
    let axial_values = as_list(get(geometry, "axial_range_mm"));
    let axial: Option<(f64, f64)> = if span && v_range.is_none() && axial_values.len() == 2 {
        let (a, b) = (py_float(&axial_values[0])?, py_float(&axial_values[1])?);
        Some(if b < a { (b, a) } else { (a, b) })
    } else {
        None
    };
    let axis_at = |index: usize| -> ScResult<f64> {
        axis.get(index).copied().ok_or_else(|| ScError::index_error("list index out of range"))
    };
    let mut count = 0;
    for point in points {
        let point = match point {
            Value::Array(items) if items.len() == 3 => items,
            _ => return Ok(false),
        };
        let mut delta = [0.0f64; 3];
        for index in 0..3 {
            delta[index] = py_float(&point[index])? - _at(origin, index)?;
        }
        let mut terms = [0.0f64; 3];
        for index in 0..3 {
            terms[index] = delta[index] * axis_at(index)?;
        }
        let along = py_sum_f64(terms, 0.0);
        let radial = py_max2(py_sum_f64(delta.iter().map(|item| item * item), 0.0) - along * along, 0.0).sqrt();
        if (radial - radius).abs() > TOLERANCE_MM {
            return Ok(false);
        }
        if let Some((low, high)) = v_range {
            if !(low - TOLERANCE_MM <= along && along <= high + TOLERANCE_MM) {
                return Ok(false);
            }
        } else if let Some((low, high)) = axial {
            // The axial range is along the axis line, from the origin or as a coordinate, in either direction.
            let mut parts = [0.0f64; 3];
            for index in 0..3 {
                parts[index] = _at(origin, index)? * axis_at(index)?;
            }
            let position = along + py_sum_f64(parts, 0.0);
            if ![position, -position, along, -along]
                .iter()
                .any(|value| low - TOLERANCE_MM <= *value && *value <= high + TOLERANCE_MM)
            {
                return Ok(false);
            }
        }
        count += 1;
    }
    Ok(count >= 2)
}

// py: backend/app/services/face_steps.py::_edge_faces @ ce07ab35dd25
/// Edge id → the faces on it: the planes by their loops, a cylinder by the circle edges on its surface.
pub fn _edge_faces(part: &Value, faces: &Faces) -> ScResult<EdgeFaces> {
    let mut edges: EdgeFaces = IndexMap::new();
    let mut circles: IndexMap<String, &[Value]> = IndexMap::new();
    for (face_id, face) in faces {
        for loop_ in items_if_list(get(face, "loops")) {
            if !is_dict(loop_) {
                continue;
            }
            for edge in as_list(get(loop_, "edge_ids")) {
                edges.entry(py_str(edge)).or_default().insert(face_id.clone());
            }
            for segment in items_if_list(get(loop_, "segments")) {
                if is_dict(segment) && get_str(segment, "type") != Some("line") && truthy(get(segment, "edge_id")) {
                    circles.entry(py_str(get(segment, "edge_id"))).or_insert(as_list(get(segment, "points_3d")));
                }
            }
        }
    }
    for profile in items_if_list(get(part, "profiles")) {
        for segment in items_if_list(get(get(profile, "profile"), "segments")) {
            if is_dict(segment) && get_str(segment, "type") != Some("line") && truthy(get(segment, "edge_id")) {
                circles.entry(py_str(get(segment, "edge_id"))).or_insert(as_list(get(segment, "points_3d")));
            }
        }
    }
    let cylinders: Vec<&String> =
        faces.iter().filter(|(_, face)| get_str(face, "type") == Some("cylinder")).map(|(id, _)| id).collect();
    for (edge, points) in &circles {
        for face_id in &cylinders {
            if _on_cylinder(faces[face_id.as_str()], points, None)? {
                edges.entry(edge.clone()).or_default().insert((*face_id).clone());
            }
        }
    }
    // Also merge `sheet_topology.edge_faces` for cylinder faces so internal fillet cylinders whose ends
    // meet non-planar faces (zero circular edges on planar faces, e.g. PT-008767 F1/F3/F7/F8) still enter
    // `edges` / `testable` and participate in floor-fillet wall bridging.
    let cylinder_set: IndexSet<&str> = cylinders.iter().map(|id| id.as_str()).collect();
    if let Some(edge_map) = as_dict(get(get(part, "sheet_topology"), "edge_faces")) {
        for (edge_id, owners) in edge_map {
            for owner in as_list(owners) {
                let fid = py_str(owner);
                if cylinder_set.contains(fid.as_str()) {
                    edges.entry(edge_id.clone()).or_default().insert(fid);
                }
            }
        }
    }
    Ok(edges)
}

// py: backend/app/services/face_steps.py::_is_wall @ aac4f19cbcc5
/// Along the tool axis: a plane whose normal is across it, or a round face parallel to it.
pub fn _is_wall(face: &Value, axis: &str) -> bool {
    if get_str(face, "type") == Some("plane") {
        // A plane along the tool axis: its normal is across the axis (also a wall at an angle, #683).
        let normal = or(get(face, "normal"), get(face, "outward_normal"));
        if is_dict(normal) {
            let values: Vec<f64> =
                ["x", "y", "z"].iter().map(|key| or_num(_number(get(normal, key)), Some(0.0)).unwrap()).collect();
            let size = py_sum_f64(values.iter().map(|item| item * item), 0.0).sqrt();
            let index = ["x", "y", "z"].iter().position(|key| *key == axis).unwrap_or(2);
            return size > 0.0 && values[index].abs() / size <= ACROSS();
        }
        let named_axis = _plane_normal_axis(face);
        return named_axis.map_or(false, |named| named != axis);
    }
    if get_str(face, "type") == Some("cylinder") {
        return _cardinal(get(face, "axis")) == Some(axis);
    }
    false
}

/// Read `plan["coverage"]["extruded_profile_faces"]` as `{face_id -> cardinal axis}`.
fn _extruded_axes(plan: &Value) -> IndexMap<String, &'static str> {
    let mut out = IndexMap::new();
    if let Some(map) = as_dict(get(get(plan, "coverage"), "extruded_profile_faces")) {
        for (face_id, info) in map {
            if let Some(axis) = _cardinal(get(info, "axis")) {
                out.insert(face_id.clone(), axis);
            }
        }
    }
    out
}

/// Merge `part["sheet_topology"]["edge_faces"]` into `edges`, scoped strictly to faces listed in `extruded`.
fn _merge_extruded_topology_edges(
    part: &Value,
    faces: &Faces,
    extruded: &IndexMap<String, &'static str>,
    edges: &mut EdgeFaces,
) {
    if extruded.is_empty() {
        return;
    }
    if let Some(edge_map) = as_dict(get(get(part, "sheet_topology"), "edge_faces")) {
        for (edge_id, owners) in edge_map {
            for owner in as_list(owners) {
                let fid = py_str(owner);
                if extruded.contains_key(&fid) && faces.contains_key(&fid) {
                    edges.entry(edge_id.clone()).or_default().insert(fid);
                }
            }
        }
    }
}

/// True when `face_id` is a vertical extruded profile wall along `axis` in `extruded`.
fn _is_extruded_wall(
    face_id: &str,
    face: &Value,
    axis: &str,
    extruded: &IndexMap<String, &'static str>,
) -> bool {
    get_str(face, "type") == Some("freeform") && extruded.get(face_id).copied() == Some(axis)
}

// py: backend/app/services/face_steps.py::milling_face_steps @ 55ba40560df0
/// Face id → the id of the first plan step that makes it (see the module text). `plan` is the plan dict.
pub fn milling_face_steps(part: &Value, plan: &Value) -> ScResult<Dict> {
    let mut faces: Faces = IndexMap::new();
    for face in items_if_list(get(part, "faces")) {
        if is_dict(face) && truthy(get(face, "id")) {
            faces.insert(py_str(_key(face, "id")?), face);
        }
    }
    if faces.is_empty() {
        return Ok(Dict::new());
    }
    let box_ = get(part, "bounding_box");
    let extruded = _extruded_axes(plan);
    let mut edges = _edge_faces(part, &faces)?;
    _merge_extruded_topology_edges(part, &faces, &extruded, &mut edges);
    let mut profiles: IndexMap<String, &Value> = IndexMap::new();
    for item in items_if_list(get(part, "profiles")) {
        if is_dict(item) {
            profiles.insert(py_str(get(item, "id")), item);
        }
    }
    let mut named = Dict::new();
    // Planar walls touched by multiple `level_rough` setups (e.g. opposite/orthogonal setups around
    // a central shaft like PT-009869 F2..F5/F12): record each ready half-space cut `(axis, up, level, step_id)`.
    let mut partial_level_walls: IndexMap<String, Vec<(&'static str, i64, f64, String)>> = IndexMap::new();

    fn claim(named: &mut Dict, faces: &Faces, face_id: &str, step_id: &str) {
        if faces.contains_key(face_id) && !named.contains_key(face_id) {
            named.insert(face_id.to_string(), json!(step_id));
        }
    }

    /// The walls on these edges: on the tool side of `level` (a floor and its walls, a kept region), or on the far
    /// side (the outside profile and a through opening, cut down from the reference face).
    fn walls(
        named: &mut Dict,
        partial_level_walls: Option<&mut IndexMap<String, Vec<(&'static str, i64, f64, String)>>>,
        faces: &Faces,
        edges: &EdgeFaces,
        extruded: &IndexMap<String, &'static str>,
        allow_extruded: bool,
        edge_ids: &IndexSet<String>,
        axis: &'static str,
        sign: i64,
        level: Option<f64>,
        toward_tool: bool,
        step_id: &str,
    ) {
        let mut partial = partial_level_walls;
        for edge in edge_ids {
            let Some(owners) = edges.get(edge.as_str()) else { continue };
            for face_id in owners {
                let face = faces[face_id.as_str()];
                if !_is_wall(face, axis) && !(allow_extruded && _is_extruded_wall(face_id, face, axis, extruded)) {
                    continue;
                }
                if let Some(level) = level {
                    let face_box = get(face, "bbox");
                    let (low, high) =
                        (_number(get(face_box, &format!("{axis}_min"))), _number(get(face_box, &format!("{axis}_max"))));
                    let (Some(low), Some(high)) = (low, high) else { continue };
                    let up = if toward_tool { sign } else { -sign };
                    if (up > 0 && low < level - TOLERANCE_MM) || (up < 0 && high > level + TOLERANCE_MM) {
                        if let Some(ref mut map) = partial {
                            if get_str(face, "type") == Some("plane") {
                                map.entry(face_id.clone()).or_default().push((axis, up, level, step_id.to_string()));
                            }
                        }
                        continue;
                    }
                }
                claim(named, faces, face_id, step_id);
            }
        }
    }

    fn level_of(faces: &Faces, face_id: Option<&str>, axis: &str) -> Option<f64> {
        let face = faces.get(face_id.unwrap_or("")).copied().unwrap_or(&NONE);
        if _plane_normal_axis(face) == Some(axis) {
            _number(get(face, "coordinate"))
        } else {
            None
        }
    }

    fn segment_level(segments: &[Value], axis: &str) -> ScResult<Option<f64>> {
        let index = ["x", "y", "z"].iter().position(|key| *key == axis).unwrap_or(2);
        let mut values = Vec::new();
        for segment in segments.iter().filter(|segment| is_dict(segment)) {
            for point in as_list(get(segment, "points_3d")) {
                if let Value::Array(items) = point {
                    if items.len() == 3 {
                        values.push(py_float(&items[index])?);
                    }
                }
            }
        }
        if values.is_empty() {
            return Ok(None);
        }
        let most = values[1..].iter().fold(values[0], |acc, item| py_max2(acc, *item));
        let least = values[1..].iter().fold(values[0], |acc, item| py_min2(acc, *item));
        Ok(if most - least <= TOLERANCE_MM { Some(py_sum_f64(values.iter().copied(), 0.0) / values.len() as f64) } else { None })
    }

    // The outside profile steps: (step, tool axis, side, outline segments, cut depth).
    let mut envelopes: Vec<(String, &'static str, i64, Option<Vec<Value>>, Option<f64>)> = Vec::new();
    // A step that names its own faces (a semi-cylindrical groove: `source_face_ids`) names them first: an earlier
    // level roughing step claims the walls of its floor, a groove along the tool axis too (PT-003646 F9).
    let operations = as_list(get(plan, "operations"));
    let ordered = py_sorted_by_key(
        operations.iter(),
        |item| get_str(item, "operation_type") != Some("semi_cylindrical_groove"),
        false,
    );
    for step in ordered {
        if _status(step).as_str() != Some("ready") {
            continue;
        }
        let params = get(step, "params");
        let Some((axis, sign)) = _selector(get(params, "face_selector")) else { continue };
        let kind = get(step, "operation_type").as_str().unwrap_or("");
        let step_id = py_str(get(step, "id"));
        let feature_ids = as_list(get(step, "feature_ids"));
        if truthy(get(params, GAP_STEP)) {
            // A step for the faces that no other step makes (milling_face_gaps, d2o#1934): its own faces only. A 3D
            // surface step of them is named by the face check (`surface`).
            if kind != "surface_finish" {
                for feature in feature_ids {
                    claim(&mut named, &faces, &py_str(feature), &step_id);
                }
            }
            continue;
        }
        if kind == "semi_cylindrical_groove" {
            // A groove or a half-open bore on a circular path along the tool axis (d2o#1934): its cylinders, and the
            // step face at its far end that faces the tool and shares an edge with it (a counterbore floor).
            let cylinders: Vec<String> =
                as_list(get(params, "source_face_ids")).iter().filter(|face| truthy(face)).map(py_str).collect();
            for face_id in &cylinders {
                claim(&mut named, &faces, face_id, &step_id);
            }
            let mut ends = Vec::with_capacity(cylinders.len());
            for face_id in &cylinders {
                let face = faces.get(face_id.as_str()).copied().unwrap_or(&NONE);
                let bbox = match as_dict(face).and_then(|map| map.get("bbox")) {
                    Some(bbox) if !is_dict(bbox) => {
                        return Err(ScError::AttributeError(format!(
                            "'{}' object has no attribute 'get'",
                            if bbox.is_null() { "NoneType" } else { "object" }
                        )))
                    }
                    Some(bbox) => bbox,
                    None => &NONE,
                };
                ends.push(_number(get(bbox, &format!("{axis}_{}", if sign > 0 { "min" } else { "max" }))));
            }
            let side_char = if sign > 0 { "+" } else { "-" };
            let face_list: Vec<(String, &Value)> = faces.iter().map(|(id, face)| (id.clone(), *face)).collect();
            for (face_id, face) in face_list {
                let coordinate = _number(get(face, "coordinate"));
                let side = py_str(or(get(face, "outward_side"), &json!("")));
                if named.contains_key(&face_id)
                    || _plane_normal_axis(face) != Some(axis)
                    || coordinate.is_none()
                    || side.chars().take(1).collect::<String>() != side_char
                {
                    continue;
                }
                let coordinate = coordinate.unwrap();
                let mut shared: IndexSet<&String> = IndexSet::new();
                for edge in _loop_edges(face) {
                    if let Some(owners) = edges.get(edge.as_str()) {
                        shared.extend(owners.iter());
                    }
                }
                if cylinders.iter().zip(ends.iter()).any(|(cylinder, end)| {
                    shared.contains(cylinder) && end.map_or(false, |end| (coordinate - end).abs() <= TOLERANCE_MM)
                }) {
                    claim(&mut named, &faces, &face_id, &step_id);
                }
            }
            continue;
        }
        let mut floors: Vec<String> = Vec::new();
        // (edges, level, toward the tool): the walls on these edges, on that side of the level.
        let mut outlines: Vec<(IndexSet<String>, Option<f64>, bool)> = Vec::new();
        for feature in feature_ids {
            let text = py_str(feature);
            let through = THROUGH().captures(&text);
            if FACE_ID().is_match(&text) {
                floors.push(text.clone());
            } else if let Some(floor) = FLOOR().captures(&text) {
                floors.push(floor[1].to_string());
            } else if let Some(through) = through {
                // A through opening in the reference face: the walls of that loop, below the face.
                let reference = through[1].to_string();
                let reference_face = faces.get(reference.as_str()).copied().unwrap_or(&NONE);
                let loops: Vec<&Value> = items_if_list(get(reference_face, "loops")).iter().filter(|l| is_dict(l)).collect();
                // The number in the id counts the openings of the part (`brep_pockets.through_openings`), not the
                // loops of the face: the loop is the one with the edges of the step's outline (d2o#2124). No outline
                // edges: the number as the loop, as before.
                let outline = _segment_edges(as_list(get(get(params, "profile"), "segments")));
                let index: usize = through[2].parse().unwrap_or(usize::MAX);
                let mut chosen: Vec<&Value> = if !outline.is_empty() {
                    loops
                        .iter()
                        .copied()
                        .filter(|loop_| {
                            as_list(get(loop_, "edge_ids")).iter().any(|edge| outline.contains(&py_str(edge)))
                        })
                        .collect()
                } else {
                    Vec::new()
                };
                if chosen.is_empty() {
                    chosen = if 0 < index && index < loops.len() {
                        vec![loops[index]]
                    } else {
                        loops.iter().skip(1).copied().collect()
                    };
                }
                // The walls are on the inner side of the mouth face, whichever side the tool comes from (PT-007777).
                let mouth = py_str(or(get(reference_face, "outward_side"), &json!("")));
                let edge_ids: IndexSet<String> =
                    chosen.iter().flat_map(|loop_| as_list(get(loop_, "edge_ids")).iter().map(py_str)).collect();
                let inner = mouth.chars().take(1).collect::<String>() == if sign > 0 { "-" } else { "+" };
                outlines.push((edge_ids, level_of(&faces, Some(&reference), axis), inner));
            } else if text.starts_with("profile-") {
                let profile = profiles.get(text.as_str()).copied().unwrap_or(&NONE);
                let mut segments: Vec<Value> = as_list(get(get(profile, "profile"), "segments")).to_vec();
                if segments.is_empty() && axis == "z" {
                    let source = if truthy(profile) { profile.clone() } else { json!({"profile": get(params, "profile")}) };
                    segments = _point_segments(&source, box_)?;
                }
                if kind == "finish_envelope" {
                    envelopes.push((step_id.clone(), axis, sign, Some(segments.clone()), _number(get(params, "depth"))));
                }
                outlines.push((_segment_edges(&segments), segment_level(&segments, axis)?, false));
            }
        }
        if kind == "finish_envelope" && outlines.is_empty() && profiles.is_empty() {
            // A rectangle profile and no profile record (a shaft milled from a block): the sides of the part box.
            envelopes.push((step_id.clone(), axis, sign, None, _number(get(params, "depth"))));
        }
        if kind == "finish_envelope" && outlines.is_empty() {
            // No profile named: the outer profile of the end face on the setup side.
            let end = _number(get(box_, &if sign > 0 { format!("{axis}_max") } else { format!("{axis}_min") }));
            for (profile_id, profile) in &profiles {
                let reference = profile_id.strip_prefix("profile-").unwrap_or("");
                let level = level_of(&faces, Some(reference), axis);
                let (Some(end), Some(level)) = (end, level) else { continue };
                if (level - end).abs() > TOLERANCE_MM {
                    continue;
                }
                let segments: Vec<Value> = as_list(get(get(profile, "profile"), "segments")).to_vec();
                envelopes.push((step_id.clone(), axis, sign, Some(segments.clone()), _number(get(params, "depth"))));
                outlines.push((_segment_edges(&segments), Some(end), false));
            }
        }
        if kind == "face_mill" {
            let end = _number(get(box_, &if sign > 0 { format!("{axis}_max") } else { format!("{axis}_min") }));
            for (face_id, face) in &faces {
                let coordinate = _number(get(face, "coordinate"));
                if get_str(face, "type") == Some("plane") && _plane_normal_axis(face) == Some(axis) {
                    if let (Some(end), Some(coordinate)) = (end, coordinate) {
                        if (coordinate - end).abs() <= TOLERANCE_MM {
                            claim(&mut named, &faces, face_id, &step_id);
                        }
                    }
                }
            }
        }
        if kind == "profile_pocket" && truthy(get(params, "pockets")) {
            // Raised housing / multi-pocket open relief step: claim planar floors at the relief floor
            // level and their adjacent vertical housing walls above that floor.
            let end = _number(get(box_, &if sign > 0 { format!("{axis}_max") } else { format!("{axis}_min") }));
            let relief_depth = _number(get(params, "relief_depth"))
                .or_else(|| as_list(get(params, "pockets")).iter().filter_map(|p| _number(get(p, "depth"))).reduce(py_max2));
            let base_height = _number(get(params, "base_height"));
            let floor_coord = match (end, relief_depth, base_height, _number(get(box_, &format!("{axis}_min")))) {
                (_, _, Some(bh), Some(lo)) if sign > 0 => Some(lo + bh),
                (Some(top), Some(d), _, _) => Some(top - sign as f64 * d),
                _ => None,
            };
            if let Some(fc) = floor_coord {
                let side_char = if sign > 0 { "+" } else { "-" };
                for (face_id, face) in &faces {
                    if _plane_normal_axis(face) == Some(axis)
                        && py_str(or(get(face, "outward_side"), &json!(""))).starts_with(side_char)
                        && _number(get(face, "coordinate")).map_or(false, |c| (c - fc).abs() <= TOLERANCE_MM)
                    {
                        floors.push(face_id.clone());
                    }
                }
            }
            // Also claim vertical housing walls that bound the non-open side(s) of each relief pocket
            // rectangle even when the pocket bottoms out onto a curved/cylindrical barrel instead of a
            // flat planar floor (e.g. PT-010000 hose_adaptor F11 bounded by op15_prismatic_housing_profile).
            if let (Some(top), Ok((first, second))) = (end, crate::milling_setup_plan::_transverse(axis)) {
                let c_u = (_value(get(box_, &format!("{first}_min"))) + _value(get(box_, &format!("{first}_max")))) / 2.0;
                let c_v = (_value(get(box_, &format!("{second}_min"))) + _value(get(box_, &format!("{second}_max")))) / 2.0;
                if c_u.is_finite() && c_v.is_finite() {
                    let pockets_list = as_list(get(params, "pockets"));
                    for p in pockets_list {
                        let (Some(cx), Some(cy), Some(plen), Some(pwid)) = (
                            _number(get(p, "cx")),
                            _number(get(p, "cy")),
                            _number(get(p, "length")),
                            _number(get(p, "width")),
                        ) else {
                            continue;
                        };
                        let Some(pdepth) = _number(get(p, "depth")).or(relief_depth) else { continue };
                        let (u0, u1) = (c_u + cx - plen / 2.0, c_u + cx + plen / 2.0);
                        let (v0, v1) = (c_v + cy - pwid / 2.0, c_v + cy + pwid / 2.0);
                        let (a_lo, a_hi) = if sign > 0 { (top - pdepth, top) } else { (top, top + pdepth) };
                        let open: IndexSet<String> = as_list(get(p, "open_sides"))
                            .iter()
                            .filter_map(|v| v.as_str().map(|s| s.trim().to_ascii_lowercase()))
                            .collect();
                        for (face_id, face) in &faces {
                            if named.contains_key(face_id.as_str())
                                || get_str(face, "type") != Some("plane")
                                || !_is_wall(face, axis)
                            {
                                continue;
                            }
                            let Some(n_axis) = _plane_normal_axis(face) else { continue };
                            let Some(coord) = _number(get(face, "coordinate")) else { continue };
                            let oside = py_str(or(get(face, "outward_side"), &json!("")));
                            let fbox = get(face, "bbox");
                            let (Some(fa_lo), Some(fa_hi)) = (
                                _number(get(fbox, &format!("{axis}_min"))),
                                _number(get(fbox, &format!("{axis}_max"))),
                            ) else {
                                continue;
                            };
                            if fa_lo < a_lo - 0.2 || fa_hi > a_hi + 0.2 {
                                continue;
                            }
                            let wall_matches = if n_axis == first {
                                let (Some(fv0), Some(fv1)) = (
                                    _number(get(fbox, &format!("{second}_min"))),
                                    _number(get(fbox, &format!("{second}_max"))),
                                ) else {
                                    continue;
                                };
                                let v_overlaps = fv0 < v1 - TOLERANCE_MM && fv1 > v0 + TOLERANCE_MM;
                                v_overlaps
                                    && ((oside.starts_with('+')
                                        && !open.contains(&format!("-{first}"))
                                        && (coord - u0).abs() <= 0.15)
                                        || (oside.starts_with('-')
                                            && !open.contains(&format!("+{first}"))
                                            && (coord - u1).abs() <= 0.15))
                            } else if n_axis == second {
                                let (Some(fu0), Some(fu1)) = (
                                    _number(get(fbox, &format!("{first}_min"))),
                                    _number(get(fbox, &format!("{first}_max"))),
                                ) else {
                                    continue;
                                };
                                let u_overlaps = fu0 < u1 - TOLERANCE_MM && fu1 > u0 + TOLERANCE_MM;
                                u_overlaps
                                    && ((oside.starts_with('+')
                                        && !open.contains(&format!("-{second}"))
                                        && (coord - v0).abs() <= 0.15)
                                        || (oside.starts_with('-')
                                            && !open.contains(&format!("+{second}"))
                                            && (coord - v1).abs() <= 0.15))
                            } else {
                                false
                            };
                            if wall_matches {
                                claim(&mut named, &faces, face_id, &step_id);
                            }
                        }
                    }
                }
            }
        }
        if kind == "level_rough" {
            for level in items_if_list(get(params, "levels")) {
                if is_dict(level) && FACE_ID().is_match(&py_str(or(get(level, "id"), &json!("")))) {
                    let fid = py_str(get(level, "id"));
                    let flat_on_axis = faces
                        .get(fid.as_str())
                        .map_or(true, |face| _plane_normal_axis(face) == Some(axis));
                    if flat_on_axis {
                        floors.push(fid);
                    }
                }
            }
            for region in items_if_list(get(params, "keep")) {
                if is_dict(region) {
                    let segments = as_list(get(region, "segments"));
                    outlines.push((_segment_edges(segments), segment_level(segments, axis)?, true));
                }
            }
        }
        if kind == "level_rough" || kind == "profile_pocket_exact" {
            // The other pieces of a floor (a floor split by holes or a rib): the planes that face the same side at the
            // same level.
            for face_id in floors.clone() {
                let floor = faces.get(face_id.as_str()).copied().unwrap_or(&NONE);
                let (level, side) = (level_of(&faces, Some(&face_id), axis), get(floor, "outward_side"));
                let Some(level) = level else { continue };
                let added: Vec<String> = faces
                    .iter()
                    .filter(|(other, face)| {
                        !floors.contains(other)
                            && !named.contains_key(other.as_str())
                            && _plane_normal_axis(face) == Some(axis)
                            && py_eq(get(face, "outward_side"), side)
                            && _number(get(face, "coordinate")).map_or(false, |c| (c - level).abs() <= TOLERANCE_MM)
                    })
                    .map(|(other, _)| other.clone())
                    .collect();
                floors.extend(added);
            }
        }
        for face_id in &floors {
            claim(&mut named, &faces, face_id, &step_id);
            if let Some(face) = faces.get(face_id.as_str()) {
                if kind != "finish_envelope" {
                    let level = level_of(&faces, Some(face_id), axis);
                    let floor_edges = _loop_edges(face);
                    walls(
                        &mut named,
                        if kind == "level_rough" { Some(&mut partial_level_walls) } else { None },
                        &faces,
                        &edges,
                        &extruded,
                        false,
                        &floor_edges,
                        axis,
                        sign,
                        level,
                        true,
                        &step_id,
                    );
                    // For `level_rough` and `profile_pocket`, also credit planar vertical walls separated
                    // from the floor only by an internal root fillet cylinder or small chamfer/bevel running
                    // perpendicular to the tool axis (e.g. PT-008767 F11 sitting above floor F15 across root
                    // fillets F26/F27), so flat walls are never misrouted to 3D ball-end-mill surfacing.
                    if kind == "level_rough" || kind == "profile_pocket" {
                        let mut root_bridges: IndexSet<String> = IndexSet::new();
                        for edge_id in &floor_edges {
                            if let Some(owners) = edges.get(edge_id.as_str()) {
                                for owner in owners {
                                    if let Some(owner_face) = faces.get(owner.as_str()) {
                                        let is_root_fillet = get_str(owner_face, "type") == Some("cylinder")
                                            && get_str(owner_face, "material_side") == Some("internal")
                                            && _cardinal(get(owner_face, "axis")).is_some_and(|ax| ax != axis);
                                        let is_root_chamfer = get_str(owner_face, "type") == Some("plane")
                                            && !_is_wall(owner_face, axis)
                                            && _plane_normal_axis(owner_face) != Some(axis);
                                        if is_root_fillet || is_root_chamfer {
                                            root_bridges.insert(owner.clone());
                                        }
                                    }
                                }
                            }
                        }
                        if !root_bridges.is_empty() {
                            let mut bridged_edges: IndexSet<String> = IndexSet::new();
                            for (edge_id, owners) in &edges {
                                if owners.iter().any(|o| root_bridges.contains(o)) {
                                    bridged_edges.insert(edge_id.clone());
                                }
                            }
                            for edge_id in &bridged_edges {
                                let Some(owners) = edges.get(edge_id.as_str()) else { continue };
                                for owner in owners {
                                    let Some(owner_face) = faces.get(owner.as_str()) else { continue };
                                    if get_str(owner_face, "type") != Some("plane") || !_is_wall(owner_face, axis) {
                                        continue;
                                    }
                                    if let Some(lvl) = level {
                                        let fbox = get(owner_face, "bbox");
                                        let (Some(low), Some(high)) = (
                                            _number(get(fbox, &format!("{axis}_min"))),
                                            _number(get(fbox, &format!("{axis}_max"))),
                                        ) else {
                                            continue;
                                        };
                                        if (sign > 0 && low < lvl - TOLERANCE_MM) || (sign < 0 && high > lvl + TOLERANCE_MM) {
                                            if kind == "level_rough" {
                                                partial_level_walls
                                                    .entry(owner.clone())
                                                    .or_default()
                                                    .push((axis, sign, lvl, step_id.clone()));
                                            }
                                            continue;
                                        }
                                    }
                                    claim(&mut named, &faces, owner, &step_id);
                                }
                            }
                        }
                    }
                }
            }
        }
        // Only allow `finish_envelope` without an explicit partial depth to claim extruded profile walls
        // directly by shared outline edge; partial-depth/two-sided envelopes enforce Z-reach below.
        let allow_extruded_on_outline = kind == "finish_envelope" && _number(get(params, "depth")).is_none();
        for (edge_ids, level, toward_tool) in &outlines {
            walls(
                &mut named,
                None,
                &faces,
                &edges,
                &extruded,
                allow_extruded_on_outline,
                edge_ids,
                axis,
                sign,
                *level,
                *toward_tool,
                &step_id,
            );
        }
    }
    // Multi-setup continuous walls (e.g. end-block shoulders around a central shaft milled from
    // `>Z`, `<Z`, `>Y`, `<Y` level-roughing steps on PT-009869/PT-009870): claim the wall if the union
    // of ready `level_rough` half-space cuts covers 100% of the face's interior sample points.
    for (face_id, cuts) in &partial_level_walls {
        if named.contains_key(face_id.as_str()) || cuts.len() < 2 {
            continue;
        }
        let Some(&face) = faces.get(face_id.as_str()) else { continue };
        let Some(normal_axis) = _plane_normal_axis(face) else { continue };
        let Ok((first, second)) = crate::milling_setup_plan::_transverse(normal_axis) else { continue };
        let Ok(samples) = crate::milling_setup_plan::_floor_samples(face) else { continue };
        if samples.is_empty() {
            continue;
        }
        let all_covered = samples.iter().all(|&(u, v)| {
            cuts.iter().any(|&(cut_axis, up, level, _)| {
                let coord = if cut_axis == first {
                    u
                } else if cut_axis == second {
                    v
                } else {
                    return false;
                };
                (up > 0 && coord >= level - TOLERANCE_MM) || (up < 0 && coord <= level + TOLERANCE_MM)
            })
        });
        if all_covered {
            claim(&mut named, &faces, face_id, &cuts[0].3);
        }
    }
    // A wall on the outline of the outside profile that shares no edge with it: the profile step makes it when it
    // lies within the cut depth from the end of the part on its side. A two-sided profile makes a wall that spans
    // both cuts together (d2o#1934: the end faces of a shaft milled from a block).
    let mut cut_from: IndexMap<(&str, i64), f64> = IndexMap::new();
    for (_step, axis, sign, _segments, depth) in &envelopes {
        if let Some(depth) = depth {
            cut_from.insert((*axis, *sign), *depth);
        }
    }
    for (step_id, axis, sign, segments, depth) in &envelopes {
        let (axis, sign) = (*axis, *sign);
        let end = _number(get(box_, &if sign > 0 { format!("{axis}_max") } else { format!("{axis}_min") }));
        let other_end = _number(get(box_, &if sign > 0 { format!("{axis}_min") } else { format!("{axis}_max") }));
        let other_depth = cut_from.get(&(axis, -sign)).copied();
        for (face_id, face) in &faces {
            let is_extruded = _is_extruded_wall(face_id, face, axis, &extruded);
            if named.contains_key(face_id.as_str()) || (!_is_wall(face, axis) && !is_extruded) {
                continue;
            }
            match segments {
                None => {
                    if !is_extruded {
                        // The rectangle: a plane at an end of the part box across the tool axis.
                        let normal = _plane_normal_axis(face);
                        let coordinate = _number(get(face, "coordinate"));
                        let (Some(normal), Some(coordinate)) = (normal, coordinate) else { continue };
                        if !["min", "max"]
                            .iter()
                            .any(|side| (coordinate - _value(get(box_, &format!("{normal}_{side}")))).abs() <= TOLERANCE_MM)
                        {
                            continue;
                        }
                    }
                }
                Some(segments) => {
                    if !is_extruded && !_on_outline(face, segments, axis)? {
                        continue;
                    }
                }
            }
            let face_box = get(face, "bbox");
            let (low, high) = (_number(get(face_box, &format!("{axis}_min"))), _number(get(face_box, &format!("{axis}_max"))));
            if let (Some(end), Some(depth), Some(low), Some(high)) = (end, *depth, low, high) {
                let reach = if sign > 0 { end - low } else { high - end };
                let both = match (other_depth, other_end) {
                    (Some(other_depth), Some(other_end)) => (end - other_end).abs() <= depth + other_depth + TOLERANCE_MM,
                    _ => false,
                };
                if reach > depth + TOLERANCE_MM && !both {
                    continue;
                }
            }
            claim(&mut named, &faces, face_id, step_id);
        }
    }
    // The floor of a blind hole or bore: an inside plane square to the hole that shares the hole's edge is made by
    // the step of the hole (its cylinder is a feature of a drill or bore step).
    let mut hole_steps: IndexMap<String, String> = IndexMap::new();
    for step in operations {
        if _status(step).as_str() != Some("ready")
            || !str_in(get(step, "operation_type"), &["drill", "side_drill", "bore", "side_bore_rough", "side_bore_finish"])
        {
            continue;
        }
        for feature in as_list(get(step, "feature_ids")) {
            let text = py_str(feature);
            if FACE_ID().is_match(&text) {
                hole_steps.insert(text, py_str(get(step, "id")));
            }
        }
    }
    for (face_id, face) in &faces {
        if named.contains_key(face_id.as_str()) || get_str(face, "type") != Some("plane") {
            continue;
        }
        let normal = _plane_normal_axis(face);
        let coordinate = _number(get(face, "coordinate"));
        let (Some(normal), Some(coordinate)) = (normal, coordinate) else { continue };
        if ["min", "max"]
            .iter()
            .any(|side| (coordinate - _value(get(box_, &format!("{normal}_{side}")))).abs() <= TOLERANCE_MM)
        {
            continue;
        }
        // A floor is bounded by the hole only (a disc, or the ring of a counterbore): every edge is on a hole of a
        // step.
        let mut loop_edges = _loop_edges(face);
        if loop_edges.is_empty() {
            loop_edges.insert(String::new());
        }
        let mut holes_on_edges: Vec<&String> = Vec::new();
        for edge in &loop_edges {
            let hole = edges.get(edge.as_str()).and_then(|owners| {
                owners.iter().find(|other| {
                    hole_steps.contains_key(other.as_str()) && _cardinal(get(faces[other.as_str()], "axis")) == Some(normal)
                })
            });
            match hole {
                None => {
                    holes_on_edges.clear();
                    break;
                }
                Some(hole) => holes_on_edges.push(hole),
            }
        }
        if let Some(last) = holes_on_edges.last() {
            let step_id = hole_steps[last.as_str()].clone();
            claim(&mut named, &faces, face_id, &step_id);
        }
    }
    // An end of the part that is the stock surface: no cleanup on that side (`datums`: a sheet or plate as bought,
    // a face that no setup needs is not faced, docs/MILLING_SETUP_PLAN.md).
    let datums = get(get(plan, "stock"), "datums");
    for (key, side) in [("top_cleanup_depth_mm", "max"), ("bottom_cleanup_depth_mm", "min")] {
        let depth = _number(get(datums, key));
        let end = _number(get(box_, &format!("z_{side}")));
        let (Some(depth), Some(end)) = (depth, end) else { continue };
        if depth > TOLERANCE_MM {
            continue;
        }
        for (face_id, face) in &faces {
            let coordinate = _number(get(face, "coordinate"));
            if _plane_normal_axis(face) == Some("z") && coordinate.map_or(false, |c| (c - end).abs() <= TOLERANCE_MM) {
                claim(&mut named, &faces, face_id, STOCK);
            }
        }
    }
    Ok(named)
}

/// `d[key]` (KeyError when the dict has no key).
fn _key<'a>(d: &'a Value, key: &str) -> ScResult<&'a Value> {
    as_dict(d).and_then(|map| map.get(key)).ok_or_else(|| ScError::key_error(py_repr(&Value::from(key))))
}

// py: backend/app/services/face_steps.py::face_step_names @ 2de4c9d828a6
/// (face id → step id or `STOCK`, the faces with edge data): a face with no edge data cannot be named, so the face
/// check keeps its verdict (missing data never blocks).
pub fn face_step_names(part: &Value, plan: &Value) -> ScResult<(Dict, IndexSet<String>)> {
    let mut faces: Faces = IndexMap::new();
    for face in items_if_list(get(part, "faces")) {
        if is_dict(face) && truthy(get(face, "id")) {
            faces.insert(py_str(_key(face, "id")?), face);
        }
    }
    let mut testable: IndexSet<String> =
        faces.iter().filter(|(_, face)| !_loop_edges(face).is_empty()).map(|(id, _)| id.clone()).collect();
    let extruded = _extruded_axes(plan);
    let mut edges = _edge_faces(part, &faces)?;
    _merge_extruded_topology_edges(part, &faces, &extruded, &mut edges);
    for owners in edges.values() {
        for face_id in owners {
            testable.insert(face_id.clone());
        }
    }
    for face_id in extruded.keys() {
        if faces.contains_key(face_id.as_str()) {
            testable.insert(face_id.clone());
        }
    }
    Ok((milling_face_steps(part, plan)?, testable))
}

#[cfg(test)]
mod extruded_profile_tests {
    use super::*;

    fn sample_cycloid_part() -> Value {
        json!({
            "bounding_box": {"x_min": -56.0, "x_max": 56.0, "y_min": -56.0, "y_max": 56.0, "z_min": 0.0, "z_max": 8.0},
            "faces": [
                {"id": "F1", "type": "freeform", "bbox": {"x_min": -56.0, "x_max": 56.0, "y_min": -56.0, "y_max": 56.0, "z_min": 0.0, "z_max": 8.0}},
                {"id": "F2", "type": "plane", "axis": "z", "coordinate": 0.0, "outward_side": "-Z", "normal": {"x": 0.0, "y": 0.0, "z": -1.0}, "loops": [{"edge_ids": ["E3"]}]},
                {"id": "F3", "type": "plane", "axis": "z", "coordinate": 8.0, "outward_side": "+Z", "normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "loops": [{"edge_ids": ["E2"]}]},
            ],
            "sheet_topology": {
                "edge_faces": {
                    "E2": ["F1", "F3"],
                    "E3": ["F1", "F2"],
                }
            },
            "profiles": [
                {"id": "profile-F3", "profile": {"segments": [{"type": "curve_tessellated", "edge_id": "E2", "points_3d": [[56.0, 0.0, 8.0], [0.0, 56.0, 8.0]]}]}}
            ]
        })
    }

    #[test]
    fn extruded_profile_claimed_by_ready_envelope_and_rejected_when_unavailable_or_shallow() {
        let part = sample_cycloid_part();

        // 1. Two-sided grip-stock finish_envelope (7.0 + 2.0 >= 8.0): F1 claimed by op50_final_envelope
        let plan_ready = json!({
            "stock": {"length": 120.0, "width": 120.0, "height": 14.0},
            "coverage": {"extruded_profile_faces": {"F1": {"axis": "z", "concave_radius_mm": 4.6366, "surface_kind": "bspline"}}},
            "operations": [
                {"id": "op50_final_envelope", "operation_type": "finish_envelope", "status": "ready", "feature_ids": ["profile-F3"], "params": {"face_selector": ">Z", "depth": 7.0}},
                {"id": "op50_final_envelope_grip_side", "operation_type": "finish_envelope", "status": "ready", "feature_ids": ["profile-F3"], "params": {"face_selector": "<Z", "depth": 2.0}},
            ]
        });
        let (steps, testable) = face_step_names(&part, &plan_ready).unwrap();
        assert!(testable.contains("F1"));
        assert_eq!(steps.get("F1").and_then(Value::as_str), Some("op50_final_envelope"));

        // 2. Unavailable finish_envelope: F1 is testable and NOT claimed
        let plan_unavail = json!({
            "stock": {"length": 120.0, "width": 120.0, "height": 14.0},
            "coverage": {"extruded_profile_faces": {"F1": {"axis": "z", "concave_radius_mm": 0.2, "surface_kind": "bspline"}}},
            "operations": [
                {"id": "op50_final_envelope", "operation_type": "finish_envelope", "status": "unavailable", "feature_ids": ["profile-F3"], "params": {"face_selector": ">Z"}},
            ]
        });
        let (steps_unavail, testable_unavail) = face_step_names(&part, &plan_unavail).unwrap();
        assert!(testable_unavail.contains("F1"));
        assert!(!steps_unavail.contains_key("F1"));

        // 3. Single-sided shallow finish_envelope (depth 4.0 < height 8.0, no second side): F1 NOT claimed
        let plan_shallow = json!({
            "stock": {"length": 120.0, "width": 120.0, "height": 14.0},
            "coverage": {"extruded_profile_faces": {"F1": {"axis": "z", "concave_radius_mm": 4.6366, "surface_kind": "bspline"}}},
            "operations": [
                {"id": "op50_final_envelope", "operation_type": "finish_envelope", "status": "ready", "feature_ids": ["profile-F3"], "params": {"face_selector": ">Z", "depth": 4.0}},
            ]
        });
        let (steps_shallow, _) = face_step_names(&part, &plan_shallow).unwrap();
        assert!(!steps_shallow.contains_key("F1"));
    }

    #[test]
    fn deep_internal_fillet_cylinders_enter_testable_and_level_rough_claims_fillet_bridged_wall() {
        let part = json!({
            "bounding_box": {"x_min": 0.0, "x_max": 140.0, "y_min": 0.0, "y_max": 120.0, "z_min": 0.0, "z_max": 90.0},
            "faces": [
                {"id": "F1", "type": "cylinder", "material_side": "internal", "diameter": 4.0, "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "bbox": {"x_min": 15.0, "x_max": 17.0, "y_min": 38.0, "y_max": 40.0, "z_min": 20.0, "z_max": 86.4}},
                {"id": "F11", "type": "plane", "axis": "x", "coordinate": 15.0, "outward_side": "+X", "normal": {"x": 1.0, "y": 0.0, "z": 0.0}, "bbox": {"x_min": 15.0, "x_max": 15.0, "y_min": 0.0, "y_max": 120.0, "z_min": 20.0, "z_max": 90.0}, "loops": [{"edge_ids": ["E_F11_F26", "E_F11_F1"]}]},
                {"id": "F15", "type": "plane", "axis": "z", "coordinate": 15.0, "outward_side": "+Z", "normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "bbox": {"x_min": 20.0, "x_max": 140.0, "y_min": 0.0, "y_max": 120.0, "z_min": 15.0, "z_max": 15.0}, "loops": [{"edge_ids": ["E_F15_F26"]}]},
                {"id": "F26", "type": "cylinder", "material_side": "internal", "diameter": 10.0, "axis": {"x": 0.0, "y": 1.0, "z": 0.0}, "bbox": {"x_min": 15.0, "x_max": 20.0, "y_min": 0.0, "y_max": 38.0, "z_min": 15.0, "z_max": 20.0}}
            ],
            "sheet_topology": {
                "edge_faces": {
                    "E_F11_F26": ["F11", "F26"],
                    "E_F15_F26": ["F15", "F26"],
                    "E_F11_F1": ["F11", "F1"]
                }
            }
        });
        let plan = json!({
            "stock": {"length": 144.0, "width": 124.0, "height": 94.0},
            "operations": [
                {"id": "op14_level_rough_1", "operation_type": "level_rough", "status": "ready", "feature_ids": ["F15"], "params": {"face_selector": ">Z", "floor": 15.0}}
            ]
        });

        let (steps, testable) = face_step_names(&part, &plan).unwrap();
        // F1 has no planar circular loops, only sheet_topology.edge_faces -> must enter testable and stay unclaimed
        assert!(testable.contains("F1"), "internal fillet cylinder F1 must enter testable");
        assert!(!steps.contains_key("F1"), "unmachined deep fillet F1 must not be claimed");
        // F11 sits above F15 separated only by Y-axis floor fillet F26 -> credited to op14_level_rough_1
        assert_eq!(steps.get("F15").and_then(Value::as_str), Some("op14_level_rough_1"));
        assert_eq!(steps.get("F11").and_then(Value::as_str), Some("op14_level_rough_1"));
    }
}
