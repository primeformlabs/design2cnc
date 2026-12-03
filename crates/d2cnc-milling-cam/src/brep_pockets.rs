//! 1:1 Rust port of `backend/app/services/brep_pockets.py` (367 lines, 11 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! Differences from Python:
//! * `missing_openings` keeps the stub signature (no `ScResult`): a Python exception in it is a panic here.
//! * The face, loop and segment records are dicts in every caller; a record that is no dict reads as empty here
//!   (Python stops with `AttributeError`).
//! * The edge table keys are the extractor edge ids (str): an edge id that is no str finds no faces, as in Python.
//! * `str.isdigit()` of the id number accepts ASCII digits only (the ids carry ASCII numbers).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;
use crate::shared::shapely::{Cap, Geometry, Join};
use std::cell::OnceCell;
use std::collections::BTreeSet;

/// A Python number in arithmetic (`a - b`, `abs(a)`): an int, a float or a bool; anything else is a TypeError.
fn arith(v: &Value) -> ScResult<f64> {
    match v {
        Value::Number(number) => Ok(number.as_f64().unwrap_or(0.0)),
        Value::Bool(flag) => Ok(if *flag { 1.0 } else { 0.0 }),
        _ => Err(ScError::type_error(format!("unsupported operand type(s): {}", py_repr(v)))),
    }
}

/// `seq[index]` of a list (a negative index counts from the end).
fn item(v: &Value, index: i64) -> ScResult<&Value> {
    let Value::Array(items) = v else {
        return Err(ScError::type_error(format!("{} is not subscriptable", py_repr(v))));
    };
    let position = if index < 0 { items.len() as i64 + index } else { index };
    if position < 0 || position as usize >= items.len() {
        return Err(ScError::IndexError("list index out of range".into()));
    }
    Ok(&items[position as usize])
}

/// `d[key]` of a dict.
fn key_of<'a>(v: &'a Value, key: &str) -> ScResult<&'a Value> {
    as_dict(v).and_then(|map| map.get(key)).ok_or_else(|| ScError::key_error(py_repr(&json!(key))))
}

/// `x or {}` / `x or []`: the value when it is truthy, else Null (which reads as empty).
fn or_empty(v: &Value) -> &Value {
    if truthy(v) { v } else { &NONE }
}

/// `edge_faces.get(edge_id, [])`: the face ids of an edge (the table keys are str).
fn faces_of<'a>(edge_faces: &'a Value, edge_id: &Value) -> &'a [Value] {
    match edge_id.as_str() {
        Some(key) => as_list(get(edge_faces, key)),
        None => &[],
    }
}

/// `{str(face.get("id")): face for face in faces}`.
fn faces_by_id(faces: &[Value]) -> IndexMap<String, Value> {
    let mut by_id: IndexMap<String, Value> = IndexMap::new();
    for face in faces {
        by_id.insert(py_str(get(face, "id")), face.clone());
    }
    by_id
}

/// `max(loops, key=lambda loop: _number(loop.get("area")) or 0.0)`: the index of the first largest loop.
fn outer_index(loops: &[Value]) -> usize {
    let area = |loop_: &Value| _number(get(loop_, "area")).unwrap_or(0.0);
    let mut best = 0;
    for index in 1..loops.len() {
        if area(&loops[index]) > area(&loops[best]) {
            best = index;
        }
    }
    best
}

/// The shoelace sum of a point loop over 2 (`signed_area`).
fn signed_area(points: &[Value]) -> ScResult<f64> {
    let mut total = 0.0;
    for index in 0..points.len() {
        let first = &points[index];
        let last = &points[(index + 1) % points.len()];
        total += arith(item(first, 0)?)? * arith(item(last, 1)?)? - arith(item(last, 0)?)? * arith(item(first, 1)?)?;
    }
    Ok(total / 2.0)
}

/// `max(point[i] for point in points) - min(point[i] for point in points)`.
fn extent(points: &[Value], index: i64) -> ScResult<f64> {
    let values: Vec<f64> = points.iter().map(|point| item(point, index).and_then(arith)).collect::<ScResult<_>>()?;
    let high = values[1..].iter().fold(values[0], |a, b| py_max2(a, *b));
    let low = values[1..].iter().fold(values[0], |a, b| py_min2(a, *b));
    Ok(high - low)
}

/// `min(values)` / `max(values)` of a list of floats (the first extreme).
fn low_of(values: &[f64]) -> f64 {
    values[1..].iter().fold(values[0], |a, b| py_min2(a, *b))
}

fn high_of(values: &[f64]) -> f64 {
    values[1..].iter().fold(values[0], |a, b| py_max2(a, *b))
}

const SIDES: [&str; 6] = ["+X", "-X", "+Y", "-Y", "+Z", "-Z"];
const SAMPLED_NOTE: &str = "Curved pocket boundaries use sampled points. The requested tolerance needs verification.";

/// (axis letter, sign) of an outward side such as "+X".
fn side_axis(side: &str) -> (String, i64) {
    let mut chars = side.chars();
    let first = chars.next().unwrap_or('+');
    let letter = chars.next().map(|c| c.to_lowercase().to_string()).unwrap_or_default();
    (letter, if first == '+' { 1 } else { -1 })
}

/// The axis letter in capitals of an outward side ("X" of "+X").
fn side_letter(side: &str) -> String {
    side.chars().nth(1).map(|c| c.to_string()).unwrap_or_default()
}

// py: backend/app/services/brep_pockets.py::_number @ d22a6cb08552
pub fn _number(value: &Value) -> Option<f64> {
    if matches!(value, Value::Bool(_)) {
        return None;
    }
    let value = py_float(value).ok()?;
    if value.is_finite() { Some(value) } else { None }
}

// py: backend/app/services/brep_pockets.py::_wall_end @ defeb2293101
pub fn _wall_end(wall: &Value, axis: &str, sign: i64, coordinate: f64, segment: &Value, winding: i64) -> ScResult<Option<f64>> {
    let sign_f = sign as f64;
    let bbox = or_empty(get(wall, "bbox"));
    let end = _number(get(bbox, &format!("{axis}_{}", if sign > 0 { "max" } else { "min" })));
    let Some(end) = end else { return Ok(None) };
    if sign_f * (end - coordinate) < 0.5 {
        return Ok(None);
    }
    let kind = get(wall, "type");
    if py_eq(kind, &json!("plane")) {
        let normal = or_empty(get(wall, "outward_normal"));
        if _number(get(normal, axis)).unwrap_or(0.0).abs() > 1e-5 {
            return Ok(None);
        }
        let points = as_list(or_empty(get(segment, "points")));
        if points.len() < 2 {
            return Ok(None);
        }
        let (first, last) = (&points[0], &points[points.len() - 1]);
        let du = arith(item(last, 0)?)? - arith(item(first, 0)?)?;
        let dv = arith(item(last, 1)?)? - arith(item(first, 1)?)?;
        let size = py_hypot(du, dv);
        let (u, v) = match axis {
            "x" => ("y", "z"),
            "y" => ("x", "z"),
            "z" => ("x", "y"),
            _ => return Err(ScError::key_error(py_repr(&json!(axis)))),
        };
        // A pocket wall looks into the floor boundary. An outside wall looks away from it.
        let inward = winding as f64
            * (-dv * _number(get(normal, u)).unwrap_or(0.0) + du * _number(get(normal, v)).unwrap_or(0.0));
        if size <= 1e-8 || inward / size < 0.999 {
            return Ok(None);
        }
    } else if py_eq(kind, &json!("cylinder")) {
        let direction = or_empty(get(wall, "axis"));
        let values: Vec<f64> = ["x", "y", "z"].iter().map(|key| _number(get(direction, key)).unwrap_or(0.0)).collect();
        let size = py_sum_f64(values.iter().map(|value| value * value), 0.0).sqrt();
        if !py_eq(get(wall, "material_side"), &json!("internal")) || size <= 0.0 {
            return Ok(None);
        }
        let along = or(get(direction, axis), &json!(0.0)).clone();
        if arith(&along)?.abs() / size < 0.99985 {
            return Ok(None);
        }
    } else {
        // Tapered and filleted walls need a separate profile and access proof.
        return Ok(None);
    }
    Ok(Some(sign_f * end))
}

/// B-rep bounding-box tolerance (mm) for distinguishing protruding island walls (+sign) from floor holes/recesses (-sign).
pub const ISLAND_HEIGHT_TOLERANCE_MM: f64 = 0.05;

// py: backend/app/services/brep_pockets.py::_is_protruding_island @ 123a3b137e08
/// True when an inner loop on a pocket floor bounds material rising above the floor (+sign into the cavity).
///
/// Holes, counterbores, and deeper sub-pockets cut into a pocket floor are also inner loops of the floor plane,
/// but their adjacent faces extend below the floor (-sign) and must not be treated as protruding islands (#2220).
pub fn _is_protruding_island(floor: &Value, loop_: &Value, axis: &str, sign: i64, coordinate: f64,
                             by_id: &IndexMap<String, Value>, edge_faces: &Value) -> bool {
    let floor_id = py_str(get(floor, "id"));
    let mut edge_ids: Vec<Value> = Vec::new();
    let mut add = |edge_id: &Value| {
        if !edge_ids.iter().any(|seen| py_eq(seen, edge_id)) {
            edge_ids.push(edge_id.clone());
        }
    };
    for segment in items_if_list(or_empty(get(loop_, "segments"))) {
        if is_dict(segment) && !get(segment, "edge_id").is_null() {
            add(get(segment, "edge_id"));
        }
    }
    for edge_id in as_list(or_empty(get(loop_, "edge_ids"))) {
        if !edge_id.is_null() {
            add(edge_id);
        }
    }
    let mut saw_adjacent = false;
    for edge_id in &edge_ids {
        for identifier in faces_of(edge_faces, edge_id) {
            let face_id = py_str(identifier);
            if face_id == floor_id || !by_id.contains_key(&face_id) {
                continue;
            }
            let wall = &by_id[&face_id];
            let bbox = or_empty(get(wall, "bbox"));
            let end = _number(get(bbox, &format!("{axis}_{}", if sign > 0 { "max" } else { "min" })));
            let Some(end) = end else { return true };
            saw_adjacent = true;
            if sign as f64 * (end - coordinate) > ISLAND_HEIGHT_TOLERANCE_MM {
                return true;
            }
        }
    }
    // Only drop the loop when topology confirmed its adjacent faces do not rise above the floor.
    !saw_adjacent
}

/// The walls of a floor loop: for each segment the one wall face next to it (a str id other than ``face_id``).
fn adjacent_walls<'a>(segment: &Value, face_id: &str, by_id: &'a IndexMap<String, Value>, edge_faces: &Value) -> Vec<&'a Value> {
    faces_of(edge_faces, get(segment, "edge_id"))
        .iter()
        .filter_map(|identifier| identifier.as_str())
        .filter(|identifier| *identifier != face_id && by_id.contains_key(*identifier))
        .map(|identifier| &by_id[identifier])
        .collect()
}

// py: backend/app/services/brep_pockets.py::enclosed_floor_features @ b87ed91d4a75
pub fn enclosed_floor_features(faces: &[Value], topology: &Value) -> ScResult<(Vec<Value>, Vec<Value>)> {
    let by_id = faces_by_id(faces);
    let edge_faces = or_empty(get(topology, "edge_faces"));
    let (mut pockets, mut slots): (Vec<Value>, Vec<Value>) = (Vec::new(), Vec::new());
    for floor in faces {
        if !py_eq(get(floor, "type"), &json!("plane")) || _number(get(floor, "area")).unwrap_or(0.0) < 4.0 {
            continue;
        }
        let side_value = get(floor, "outward_side");
        let Some(side) = side_value.as_str().filter(|side| SIDES.contains(side)) else { continue };
        let (axis, sign) = side_axis(side);
        let normal = or_empty(get(floor, "outward_normal"));
        if _number(get(normal, &axis)).unwrap_or(0.0).abs() < 0.99985 {
            continue;
        }
        let coordinate = _number(get(floor, "coordinate"));
        let loops = as_list(or_empty(get(floor, "loops")));
        let Some(coordinate) = coordinate.filter(|_| !loops.is_empty()) else { continue };
        let outer_at = outer_index(loops);
        let outer = &loops[outer_at];
        let points = as_list(or_empty(get(outer, "points")));
        let segments = as_list(or_empty(get(outer, "segments")));
        if points.len() < 3 || segments.is_empty() {
            continue;
        }
        let area = signed_area(points)?;
        if area.abs() <= 1e-8 {
            continue;
        }
        let winding: i64 = if area > 0.0 { 1 } else { -1 };
        let floor_id = py_str(get(floor, "id"));
        let mut wall_ids: BTreeSet<String> = BTreeSet::new();
        let mut ends: Vec<f64> = Vec::new();
        for segment in segments {
            let adjacent = adjacent_walls(segment, &floor_id, &by_id, edge_faces);
            let mut candidates: Vec<(&Value, f64)> = Vec::new();
            for wall in adjacent {
                if let Some(end) = _wall_end(wall, &axis, sign, coordinate, segment, winding)? {
                    candidates.push((wall, end));
                }
            }
            if candidates.len() != 1 {
                break;
            }
            let (wall, end) = candidates[0];
            wall_ids.insert(py_str(key_of(wall, "id")?));
            ends.push(end);
        }
        if ends.len() != segments.len() {
            continue;
        }
        if wall_ids.len() == 1 {
            let only = wall_ids.iter().next().cloned().unwrap_or_default();
            let wall = by_id.get(&only).ok_or_else(|| ScError::key_error(py_repr(&json!(only))))?;
            if py_eq(get(wall, "type"), &json!("cylinder")) {
                continue; // A circular blind-hole floor already belongs to the hole feature.
            }
        }
        let length = extent(points, 0)?;
        let width = extent(points, 1)?;
        if py_min2(length, width) <= 0.0 {
            continue;
        }
        let kind = if py_max2(length, width) / py_min2(length, width) >= 3.0 { "slot" } else { "pocket" };
        let mut island_loops: Vec<&Value> = Vec::new();
        for (index, loop_) in loops.iter().enumerate() {
            if index != outer_at && _is_protruding_island(floor, loop_, &axis, sign, coordinate, &by_id, edge_faces) {
                island_loops.push(loop_);
            }
        }
        let sampled = std::iter::once(outer)
            .chain(island_loops.iter().copied())
            .flat_map(|loop_| as_list(or_empty(get(loop_, "segments"))).iter())
            .any(|segment| !py_eq(get(segment, "type"), &json!("line")));
        let floor_key = key_of(floor, "id")?;
        let min_end = low_of(&ends);
        let islands: Vec<Value> = island_loops
            .iter()
            .map(|loop_| {
                json!({"type": "polygon", "points": or(get(loop_, "points"), &json!([])).clone(),
                       "segments": or(get(loop_, "segments"), &json!([])).clone()})
            })
            .collect();
        let feature = json!({
            "id": format!("{kind}-{}", py_str(floor_key)), "type": kind, "source_region_id": floor_key.clone(),
            "side": side, "face_selector": format!("{}{}", if sign > 0 { ">" } else { "<" }, side_letter(side)),
            "length": num_f(py_round(length, 3)), "width": num_f(py_round(width, 3)),
            "depth": num_f(py_round(min_end - sign as f64 * coordinate, 3)), "floor_coordinate_mm": num_f(coordinate),
            "center": get(floor, "center").clone(), "bbox": get(floor, "bbox").clone(),
            "profile": {"type": "polygon", "points": Value::Array(points.to_vec()), "segments": Value::Array(segments.to_vec())},
            "islands": islands,
            "confidence": if sampled { "inferred" } else { "exact" },
            "coverage_note": if sampled { json!(SAMPLED_NOTE) } else { Value::Null },
            "boundary_check": {"status": "enclosed", "method": "brep_adjacent_walls_v1",
                "wall_face_ids": wall_ids.iter().cloned().collect::<Vec<String>>(), "mouth_coordinate_mm": num_f(sign as f64 * min_end)},
        });
        if kind == "slot" { slots.push(feature) } else { pockets.push(feature) }
    }
    Ok((pockets, slots))
}

// py: backend/app/services/brep_pockets.py::_loop_walls @ 290bc9fb6ade
/// (wall ids, wall ends) of a loop whose walls all go into the material from ``face`` (sign: the side the walls
/// go to), else None.
pub fn _loop_walls(face: &Value, loop_: &Value, axis: &str, sign: i64, coordinate: f64, by_id: &IndexMap<String, Value>,
                   edge_faces: &Value) -> ScResult<Option<(BTreeSet<String>, Vec<f64>)>> {
    let points = as_list(or_empty(get(loop_, "points")));
    let segments = as_list(or_empty(get(loop_, "segments")));
    if points.len() < 3 || segments.is_empty() {
        return Ok(None);
    }
    let area = signed_area(points)?;
    if area.abs() <= 1e-8 {
        return Ok(None);
    }
    let winding: i64 = if area > 0.0 { 1 } else { -1 };
    let face_id = py_str(get(face, "id"));
    let mut wall_ids: BTreeSet<String> = BTreeSet::new();
    let mut ends: Vec<f64> = Vec::new();
    for segment in segments {
        let adjacent = adjacent_walls(segment, &face_id, by_id, edge_faces);
        let mut candidates: Vec<(&Value, f64)> = Vec::new();
        for wall in adjacent {
            if let Some(end) = _wall_end(wall, axis, sign, coordinate, segment, winding)? {
                candidates.push((wall, end));
            }
        }
        if candidates.len() != 1 {
            return Ok(None);
        }
        wall_ids.insert(py_str(key_of(candidates[0].0, "id")?));
        ends.push(candidates[0].1);
    }
    Ok(Some((wall_ids, ends)))
}

// py: backend/app/services/brep_pockets.py::_level @ 1e4f658fc2a7
/// The coordinate of a plane face, else infinity. A face at 0 is a level: never ``or`` it (PT-002424 in its flat
/// frame lost its two through slots, #1521).
pub fn _level(face: &Value) -> f64 {
    // py-suspect-ok
    _number(get(face, "coordinate")).unwrap_or(f64::INFINITY)
}

/// The two coordinate columns of each axis on its plane.
pub const AXES_2D: [(&str, (usize, usize)); 3] = [("x", (1, 2)), ("y", (0, 2)), ("z", (0, 1))];
/// The column of an opening must be empty this far inside its outline (mm): a face on the outline is a wall, not a ceiling.
pub const COLUMN_INSET_MM: f64 = 0.5;

// py: backend/app/services/brep_pockets.py::_projected @ 40c086ac37e9
pub fn _projected(points: &Value, axis: &str) -> ScResult<Vec<(f64, f64)>> {
    let (first, second) = AXES_2D
        .iter()
        .find(|(key, _)| *key == axis)
        .map(|(_, columns)| *columns)
        .ok_or_else(|| ScError::key_error(py_repr(&json!(axis))))?;
    let mut out: Vec<(f64, f64)> = Vec::new();
    for point in as_list(points) {
        if let Value::Array(items) = point {
            if items.len() == 3 {
                out.push((py_float(&items[first])?, py_float(&items[second])?));
            }
        }
    }
    Ok(out)
}

// py: backend/app/services/brep_pockets.py::neighbour_faces @ 494f6029111c
/// The faces that share an edge with each face: the edge table, else the adjacency table of the record (a curved
/// face keeps no loop edges).
pub fn neighbour_faces(topology: &Value) -> IndexMap<String, IndexSet<String>> {
    let mut found: IndexMap<String, IndexSet<String>> = IndexMap::new();
    if let Some(table) = as_dict(or_empty(get(topology, "edge_faces"))) {
        for identifiers in table.values() {
            let names: Vec<String> = as_list(or_empty(identifiers)).iter().map(py_str).collect();
            for name in &names {
                let entry = found.entry(name.clone()).or_default();
                for other in &names {
                    if other != name {
                        entry.insert(other.clone());
                    }
                }
            }
        }
    }
    if let Some(table) = as_dict(or_empty(get(topology, "adjacent_faces"))) {
        for (name, others) in table {
            for other in items_if_list(or_empty(others)) {
                let other = if is_dict(other) { get(other, "face_id") } else { other };
                if other.is_null() {
                    continue;
                }
                let other = py_str(other);
                found.entry(name.clone()).or_default().insert(other.clone());
                found.entry(other).or_default().insert(name.clone());
            }
        }
    }
    found
}

/// `Polygon(points)`.
fn polygon(points: &[(f64, f64)], holes: &[Vec<(f64, f64)>]) -> ScResult<Geometry> {
    Geometry::polygon(points, holes)
}

// py: backend/app/services/brep_pockets.py::_open_exit @ ce056c8376d9
/// An opening whose walls end at more than one level (PT-007777: a 24 mm slot through the bed deck, whose mouth is
/// the bottom face, comes out into a 5 mm recess where two of its walls go on up to the top face): it is open beyond
/// its nearest wall end (``exit_level``) when
///
/// - each wall that ends there meets a plane facing the other way at that level (the floor of the recess beside it),
///   and
/// - no other face of the part lies inside the column of the outline past the mouth (no ceiling, no bridge and no
///   island in it; a face on the outline is a wall).
///
/// Then an end mill cuts the outline from either side through the whole column, as for an opening with one exit.
pub fn _open_exit<'a>(face: &Value, loop_: &Value, wall_ids: &BTreeSet<String>, axis: &str, walk: i64, exit_level: f64,
                      faces: &[Value], by_id: &IndexMap<String, Value>,
                      neighbours_of: &dyn Fn() -> &'a IndexMap<String, IndexSet<String>>) -> ScResult<bool> {
    let outline = _projected(or_empty(get(loop_, "points_3d")), axis)?;
    if outline.len() < 3 {
        return Ok(false);
    }
    let column = polygon(&outline, &[])?.make_valid()?.buffer(-COLUMN_INSET_MM, 16, Cap::Round, Join::Round, 5.0)?;
    if column.is_empty()? {
        return Ok(false);
    }
    let opposite = format!("{}{}", if walk > 0 { "+" } else { "-" }, axis.to_uppercase());
    for wall_id in wall_ids {
        let wall = by_id.get(wall_id).ok_or_else(|| ScError::key_error(py_repr(&json!(wall_id))))?;
        let bbox = or_empty(get(wall, "bbox"));
        let far = _number(get(bbox, &format!("{axis}_{}", if walk > 0 { "max" } else { "min" })));
        let Some(far) = far.filter(|far| (far - exit_level).abs() <= 0.5) else { continue };
        let neighbours = neighbours_of();
        let met = neighbours.get(wall_id).map_or(false, |names| {
            names.iter().any(|identifier| {
                by_id.get(identifier).map_or(false, |other| {
                    py_eq(get(other, "type"), &json!("plane"))
                        && py_eq(get(other, "outward_side"), &json!(opposite))
                        && (_level(other) - exit_level).abs() <= 0.5
                })
            })
        });
        if !met {
            return Ok(false);
        }
    }
    let (low_u, low_v, high_u, high_v) = column.bounds()?;
    let mut skip: BTreeSet<String> = wall_ids.clone();
    skip.insert(py_str(get(face, "id")));
    for other in faces {
        if skip.contains(&py_str(get(other, "id"))) {
            continue;
        }
        let loops: Vec<&Value> = items_if_list(or_empty(get(other, "loops"))).iter().filter(|entry| is_dict(entry)).collect();
        let mut points: Vec<(f64, f64)> = Vec::new();
        for entry in &loops {
            points.extend(_projected(or_empty(get(entry, "points_3d")), axis)?);
        }
        if points.is_empty() {
            continue;
        }
        let us: Vec<f64> = points.iter().map(|point| point.0).collect();
        let vs: Vec<f64> = points.iter().map(|point| point.1).collect();
        if high_of(&us) < low_u || low_of(&us) > high_u || high_of(&vs) < low_v || low_of(&vs) > high_v {
            continue;
        }
        let across = py_eq(get(other, "type"), &json!("plane"))
            && _number(get(or_empty(get(other, "outward_normal")), axis)).unwrap_or(0.0).abs() >= 0.99985;
        if across {
            // A plane across the axis: its area (less its holes) inside the column is material there.
            let mut rings: Vec<Vec<(f64, f64)>> = Vec::new();
            for entry in &loops {
                let ring = _projected(or_empty(get(entry, "points_3d")), axis)?;
                if ring.len() >= 3 {
                    rings.push(ring);
                }
            }
            let mut keyed: Vec<(PyFloat, Vec<(f64, f64)>)> = Vec::new();
            for ring in rings {
                keyed.push((PyFloat(polygon(&ring, &[])?.area()?.abs()), ring));
            }
            let rings: Vec<Vec<(f64, f64)>> =
                py_sorted_by_key(keyed, |entry| entry.0, true).into_iter().map(|entry| entry.1).collect();
            if !rings.is_empty() && polygon(&rings[0], &rings[1..])?.make_valid()?.intersection(&column)?.area()? > 1e-3 {
                return Ok(false);
            }
        }
        for point in &points {
            if column.contains(&Geometry::point(point.0, point.1)?)? {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// `{identifier for segment in loop.segments for identifier in edge_faces[segment.edge_id] if identifier != face_id}`
/// == ``wall_ids`` (an identifier that is no str is never one of the str wall ids).
fn loop_has_walls(loop_: &Value, face_id: &str, edge_faces: &Value, wall_ids: &BTreeSet<String>) -> bool {
    let mut names: BTreeSet<String> = BTreeSet::new();
    for segment in as_list(or_empty(get(loop_, "segments"))) {
        for identifier in faces_of(edge_faces, get(segment, "edge_id")) {
            match identifier.as_str() {
                Some(name) if name == face_id => {}
                Some(name) => {
                    names.insert(name.to_string());
                }
                None => return false,
            }
        }
    }
    &names == wall_ids
}

// py: backend/app/services/brep_pockets.py::through_openings @ 57b1f273829c
/// Openings through the part (#1493): an inner loop of a plane face whose walls go into the material and end at an
/// inner loop of the opposite face with the same walls, or at more than one level into an empty column
/// (``_open_exit``). It has no floor, so ``enclosed_floor_features`` cannot find it. A loop of round walls only is a
/// hole (the hole features). Each opening once, from its + side face when both sides find it.
pub fn through_openings(faces: &[Value], topology: &Value) -> ScResult<(Vec<Value>, Vec<Value>)> {
    let by_id = faces_by_id(faces);
    let edge_faces = or_empty(get(topology, "edge_faces"));
    let mut found: IndexMap<BTreeSet<String>, Value> = IndexMap::new();
    let table: OnceCell<IndexMap<String, IndexSet<String>>> = OnceCell::new();
    let neighbours_of = || table.get_or_init(|| neighbour_faces(topology));
    let ordered = py_sorted_by_key(
        faces.iter(),
        |face| if py_str(or(get(face, "outward_side"), &json!(""))).starts_with('+') { 0 } else { 1 },
        false,
    );
    for face in ordered {
        let side_value = get(face, "outward_side");
        if !py_eq(get(face, "type"), &json!("plane")) {
            continue;
        }
        let Some(side) = side_value.as_str().filter(|side| SIDES.contains(side)) else { continue };
        let (axis, sign) = side_axis(side);
        if _number(get(or_empty(get(face, "outward_normal")), &axis)).unwrap_or(0.0).abs() < 0.99985 {
            continue;
        }
        let coordinate = _number(get(face, "coordinate"));
        let loops = as_list(or_empty(get(face, "loops")));
        let Some(coordinate) = coordinate.filter(|_| loops.len() >= 2) else { continue };
        let outer_at = outer_index(loops);
        for (index, loop_) in loops.iter().enumerate() {
            if index == outer_at {
                continue;
            }
            let Some((wall_ids, ends)) = _loop_walls(face, loop_, &axis, -sign, coordinate, &by_id, edge_faces)? else {
                continue;
            };
            if found.contains_key(&wall_ids)
                || wall_ids.iter().all(|name| by_id.get(name).map_or(false, |wall| py_eq(get(wall, "type"), &json!("cylinder"))))
            {
                continue;
            }
            // The walls go in the -sign direction: ends are -sign × level, and the nearest end is the exit. Before, the
            // exit of a loop in a minus face had the wrong sign, so no opening was found from a -X, -Y or -Z face.
            let exit_level = -(sign as f64) * low_of(&ends);
            if (exit_level - coordinate).abs() < 0.5 {
                continue;
            }
            let opposite = format!("{}{}", if sign > 0 { "-" } else { "+" }, side_letter(side));
            let through = high_of(&ends) - low_of(&ends) <= 0.5
                && faces.iter().any(|other| {
                    let other_id = py_str(get(other, "id"));
                    py_eq(get(other, "type"), &json!("plane"))
                        && py_eq(get(other, "outward_side"), &json!(opposite))
                        && (_level(other) - exit_level).abs() <= 0.5
                        && as_list(or_empty(get(other, "loops")))
                            .iter()
                            .any(|other_loop| loop_has_walls(other_loop, &other_id, edge_faces, &wall_ids))
                });
            if !through && !_open_exit(face, loop_, &wall_ids, &axis, -sign, exit_level, faces, &by_id, &neighbours_of)? {
                continue;
            }
            let points = as_list(or_empty(get(loop_, "points")));
            let corners = as_list(or_empty(get(loop_, "points_3d")));
            let length = extent(points, 0)?;
            let width = extent(points, 1)?;
            if py_min2(length, width) <= 0.0 || corners.is_empty() {
                continue;
            }
            let (low, high) = if exit_level < coordinate { (exit_level, coordinate) } else { (coordinate, exit_level) };
            let mut bbox = JsonMap::new();
            for (position, key) in ["x", "y", "z"].iter().enumerate() {
                for end in ["min", "max"] {
                    let value = if *key == axis {
                        if end == "min" { low } else { high }
                    } else {
                        let values: Vec<f64> =
                            corners.iter().map(|point| item(point, position as i64).and_then(py_float)).collect::<ScResult<_>>()?;
                        if end == "min" { low_of(&values) } else { high_of(&values) }
                    };
                    bbox.insert(format!("{key}_{end}"), num_f(value));
                }
            }
            let mut centre = JsonMap::new();
            for key in ["x", "y", "z"] {
                let low_value = bbox[&format!("{key}_min")].as_f64().unwrap_or(0.0);
                let high_value = bbox[&format!("{key}_max")].as_f64().unwrap_or(0.0);
                centre.insert(key.to_string(), num_f((low_value + high_value) / 2.0));
            }
            let kind = if py_max2(length, width) / py_min2(length, width) >= 3.0 { "slot" } else { "pocket" };
            let segments = or(get(loop_, "segments"), &json!([])).clone();
            let sampled = as_list(&segments).iter().any(|segment| !py_eq(get(segment, "type"), &json!("line")));
            let face_key = key_of(face, "id")?;
            let feature = json!({
                "id": format!("through-{kind}-{}-{}", py_str(face_key), found.len() + 1), "type": kind, "through": true,
                "source_region_id": face_key.clone(), "side": side,
                "face_selector": format!("{}{}", if sign > 0 { ">" } else { "<" }, side_letter(side)),
                "length": num_f(py_round(length, 3)), "width": num_f(py_round(width, 3)), "depth": num_f(py_round(high - low, 3)),
                "floor_coordinate_mm": num_f(exit_level), "through_range_mm": [num_f(low), num_f(high)],
                "center": Value::Object(centre), "bbox": Value::Object(bbox),
                "profile": {"type": "polygon", "points": Value::Array(points.to_vec()), "segments": segments},
                "islands": [], "confidence": if sampled { "inferred" } else { "exact" },
                "coverage_note": if sampled { json!(SAMPLED_NOTE) } else { Value::Null },
                "boundary_check": {"status": "enclosed", "method": "brep_through_walls_v1",
                    "wall_face_ids": wall_ids.iter().cloned().collect::<Vec<String>>(), "mouth_coordinate_mm": num_f(coordinate)},
            });
            found.insert(wall_ids, feature);
        }
    }
    let pockets: Vec<Value> = found.values().filter(|entry| py_eq(&entry["type"], &json!("pocket"))).cloned().collect();
    let slots: Vec<Value> = found.values().filter(|entry| py_eq(&entry["type"], &json!("slot"))).cloned().collect();
    Ok((pockets, slots))
}

// py: backend/app/services/brep_pockets.py::missing_openings @ 126e36d6b33f
// py-suspect-ok: the body is in openings_not_stored; this wrapper keeps the stub signature.
/// (pockets, slots): the openings through the part (``through_openings``) whose walls no stored pocket or slot has.
/// A stored part record keeps the features of the rule of its time; the plan reads the new openings from its faces and
/// topology, so no part needs a new analysis. A new id that a stored feature has takes the next free number.
pub fn missing_openings(pockets: &Value, slots: &Value, faces: &Value, topology: &Value) -> (Vec<Value>, Vec<Value>) {
    match openings_not_stored(pockets, slots, faces, topology) {
        Ok(late) => late,
        Err(error) => panic!("missing_openings: {error:?}"),
    }
}

/// The body of `missing_openings` with the Python exceptions as errors.
fn openings_not_stored(pockets: &Value, slots: &Value, faces: &Value, topology: &Value) -> ScResult<(Vec<Value>, Vec<Value>)> {
    let stored: Vec<&Value> = as_list(or_empty(pockets))
        .iter()
        .chain(items_if_list(or_empty(slots)).iter())
        .filter(|entry| is_dict(entry))
        .collect();
    let known: Vec<BTreeSet<String>> = stored
        .iter()
        .map(|entry| {
            as_list(or_empty(get(or_empty(get(entry, "boundary_check")), "wall_face_ids"))).iter().map(py_str).collect()
        })
        .collect();
    let mut taken: IndexSet<String> = stored.iter().map(|entry| py_str(get(entry, "id"))).collect();
    if !truthy(faces) || !truthy(topology) {
        return Ok((Vec::new(), Vec::new()));
    }
    let (found_pockets, found_slots) = through_openings(as_list(faces), topology)?;
    let mut late: (Vec<Value>, Vec<Value>) = (Vec::new(), Vec::new());
    for (bucket_index, items) in [found_pockets, found_slots].into_iter().enumerate() {
        for mut entry in items {
            let walls: BTreeSet<String> = as_list(&entry["boundary_check"]["wall_face_ids"]).iter().map(py_str).collect();
            if known.contains(&walls) {
                continue;
            }
            let identifier = py_str(&entry["id"]);
            let (stem, number) = match identifier.rfind('-') {
                Some(at) => (identifier[..at].to_string(), identifier[at + 1..].to_string()),
                None => (String::new(), identifier.clone()),
            };
            let mut count: i64 = if !number.is_empty() && number.chars().all(|c| c.is_ascii_digit()) {
                number.parse::<i64>().map_err(|_| ScError::value_error(format!("invalid literal for int(): {number}")))?
            } else {
                1
            };
            while taken.contains(&py_str(&entry["id"])) {
                count += 1;
                entry["id"] = Value::String(format!("{stem}-{count}"));
            }
            taken.insert(py_str(&entry["id"]));
            if bucket_index == 0 { late.0.push(entry) } else { late.1.push(entry) }
        }
    }
    Ok(late)
}

/// Extract deduplicated pocket & open-slot prototypes (including compound pockets with contained
/// floor holes, corner fillets, islands, and mirror-climb awareness) from a Layer 2 [`d2cnc_mfg_model::MfgPartModel`].
pub fn pocket_prototypes_from_mfg_model(
    model: &d2cnc_mfg_model::MfgPartModel,
) -> Vec<crate::mfg_model_bridge::PrototypeMachiningSpec> {
    crate::mfg_model_bridge::build_milling_dedup_plan(model)
        .prototypes
        .into_iter()
        .filter(|p| p.kind_tag == "pocket" || p.kind_tag == "open_slot")
        .collect()
}

/// Extract `Contains` parent-before-child machining precedence edges originating from pockets or
/// open slots (e.g., rough parent pocket before drilling floor holes or finishing corner fillets).
pub fn pocket_precedence_from_mfg_model(
    model: &d2cnc_mfg_model::MfgPartModel,
) -> Vec<crate::mfg_model_bridge::PrecedenceEdge> {
    crate::mfg_model_bridge::build_milling_dedup_plan(model)
        .precedence_edges
        .into_iter()
        .filter(|e| e.parent_kind == "pocket" || e.parent_kind == "open_slot")
        .collect()
}
