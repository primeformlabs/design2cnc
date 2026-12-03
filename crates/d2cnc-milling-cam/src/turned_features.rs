//! 1:1 Rust port of `backend/app/services/turned_features.py` (1182 lines, 29 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! The features that the lathe makes on a turned part, for milling after turning (d2o#1350).
//!
//! Port notes:
//! - The turning axis centre (`dict[str, float]`) is a dict `Value` of floats, as `on_axis` reads it.
//! - A feature box (`_box`) is `FBox`: x_min, x_max, y_min, y_max, z_min, z_max (the key order of the Python dict).
//! - A bore keyway volume has the infinite ends along the axis, so it is a `Keyway` struct, not a `Value`.
//! - A Python set of face ids is an `IndexSet<String>`; the callers read only its membership.
//! - `x ** 2` and `x ** 0.5` are `powf` (C `pow`, as CPython); `math.hypot` is `py_hypot`.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;

pub type V3 = [f64; 3];
/// x_min, x_max, y_min, y_max, z_min, z_max.
pub type FBox = [f64; 6];
pub type P2 = (f64, f64);

pub const AXIS_TOLERANCE_MM: f64 = 0.05;
pub const TURNED_LISTS: [&str; 8] =
    ["holes", "top_holes", "side_bores", "side_holes", "counterbores", "countersinks", "threads", "cylindrical_grooves"];
pub const SIDE_FLATS: &str = "turned_side_flats";
pub const ANALYTIC_FACES: [&str; 5] = ["plane", "cylinder", "cone", "sphere", "torus"];
pub const PROFILES: &str = "turned_profiles";
pub const PROFILE_MIN_AREA_MM2: f64 = 1.0;
pub const SECTION_POINTS: usize = 360;
pub const LUG_TOUCH_MM: f64 = 0.05;
pub const LUG_CIRCLE_POINTS: usize = 96;
pub const LUG_OUTLINE_CLEARANCE_MM: f64 = 1.0;
pub const LUG_TOOL_ROOM_MM: f64 = 6.5;
pub const LUG_CORE_OVERLAP_MM: f64 = 0.5;

/// `"xyz".index(key)`.
pub fn kidx(key: &str) -> usize {
    match key {
        "x" => 0,
        "y" => 1,
        _ => 2,
    }
}

pub fn bmin(b: &FBox, key: &str) -> f64 {
    b[2 * kidx(key)]
}

pub fn bmax(b: &FBox, key: &str) -> f64 {
    b[2 * kidx(key) + 1]
}

/// The keys of `"xyz"` other than `axis`.
pub fn lateral_keys(axis: &str) -> Vec<&'static str> {
    ["x", "y", "z"].into_iter().filter(|key| *key != axis).collect()
}

/// `centre[key]` (KeyError when the key is missing).
fn cen(centre: &Value, key: &str) -> ScResult<f64> {
    match as_dict(centre).and_then(|map| map.get(key)) {
        Some(value) => py_float(value),
        None => Err(ScError::key_error(format!("'{key}'"))),
    }
}

/// `float(centre.get(key, 0.0))`.
fn cen0(centre: &Value, key: &str) -> ScResult<f64> {
    match as_dict(centre).and_then(|map| map.get(key)) {
        Some(value) => py_float(value),
        None => Ok(0.0),
    }
}

/// `float(item.get(key) or 0)`.
fn float_or0(value: &Value) -> ScResult<f64> {
    if truthy(value) {
        py_float(value)
    } else {
        Ok(0.0)
    }
}

/// `x / 2` of a Python value (`(face.get("diameter") or 0) / 2`): a number, else TypeError.
fn half_of(value: &Value) -> ScResult<f64> {
    if !truthy(value) {
        return Ok(0.0);
    }
    if is_number(value) {
        return Ok(py_float(value)? / 2.0);
    }
    Err(ScError::type_error("unsupported operand type(s) for /"))
}

/// `geometry.get("radius_mm") or face.get("radius") or ((face.get("diameter") or 0) / 2)`.
fn radius_value(geometry: &Value, face: &Value) -> ScResult<Value> {
    let first = or(get(geometry, "radius_mm"), get(face, "radius"));
    if truthy(first) {
        return Ok(first.clone());
    }
    Ok(num_f(half_of(get(face, "diameter"))?))
}

fn analytic_geometry(item: &Value) -> &Value {
    static EMPTY: std::sync::OnceLock<Value> = std::sync::OnceLock::new();
    let geometry = get(item, "analytic_geometry");
    if is_dict(geometry) {
        geometry
    } else {
        EMPTY.get_or_init(|| json!({}))
    }
}

/// `str(face["id"])` (KeyError when the face has no id).
fn id_of(face: &Value) -> ScResult<String> {
    match as_dict(face).and_then(|map| map.get("id")) {
        Some(value) => Ok(py_str(value)),
        None => Err(ScError::key_error("'id'")),
    }
}

fn py_min_f(values: impl IntoIterator<Item = f64>) -> ScResult<f64> {
    let mut iter = values.into_iter();
    let first = iter.next().ok_or_else(|| ScError::value_error("min() arg is an empty sequence"))?;
    Ok(iter.fold(first, py_min2))
}

fn py_max_f(values: impl IntoIterator<Item = f64>) -> ScResult<f64> {
    let mut iter = values.into_iter();
    let first = iter.next().ok_or_else(|| ScError::value_error("max() arg is an empty sequence"))?;
    Ok(iter.fold(first, py_max2))
}

fn json_box(b: &FBox) -> Value {
    let mut map = Dict::new();
    for (index, key) in ["x_min", "x_max", "y_min", "y_max", "z_min", "z_max"].iter().enumerate() {
        map.insert(key.to_string(), num_f(b[index]));
    }
    Value::Object(map)
}

// py: backend/app/services/turned_features.py::_vector @ da9622f79a5c
pub fn _vector(value: &Value) -> Option<V3> {
    if let Some(map) = as_dict(value) {
        let mut out = [0.0; 3];
        for (index, key) in ["x", "y", "z"].iter().enumerate() {
            out[index] = py_float(map.get(*key)?).ok()?;
        }
        return Some(out);
    }
    let items = as_list(value);
    if is_list(value) && items.len() == 3 {
        let mut out = [0.0; 3];
        for index in 0..3 {
            out[index] = py_float(&items[index]).ok()?;
        }
        return Some(out);
    }
    None
}

// py: backend/app/services/turned_features.py::_along @ 1de875b7d857
pub fn _along(vector: Option<V3>, axis: &str) -> bool {
    let vector = match vector {
        Some(v) => v,
        None => return false,
    };
    let length = py_sum_f64(vector.iter().map(|value| value * value), 0.0).powf(0.5);
    length > 0.0 && vector[kidx(axis)].abs() / length >= 1.0 - 1e-6
}

// py: backend/app/services/turned_features.py::_lateral @ 9449b6bca071
pub fn _lateral(centre: V3, axis: &str) -> P2 {
    let values: Vec<f64> = (0..3).filter(|index| ["x", "y", "z"][*index] != axis).map(|index| centre[index]).collect();
    (values[0], values[1])
}

// py: backend/app/services/turned_features.py::_cylinder_weight @ 4b5d1efd8c0a
pub fn _cylinder_weight(item: &Value, axis: &str) -> f64 {
    for key in ["area"] {
        if let Ok(value) = float_or0(get(item, key)) {
            if value > 0.0 {
                return value;
            }
        }
    }
    let geometry = analytic_geometry(item);
    let diameter = (|| -> ScResult<f64> {
        let first = float_or0(get(item, "diameter"))?;
        if first != 0.0 {
            return Ok(first);
        }
        Ok(2.0 * float_or0(or(get(geometry, "radius_mm"), get(item, "radius")))?)
    })()
    .unwrap_or(0.0);
    let mut length = float_or0(get(item, "length")).unwrap_or(0.0);
    if length <= 0.0 {
        if let Some(b) = _box(item) {
            length = py_max2(bmax(&b, axis) - bmin(&b, axis), 0.0);
        }
    }
    py_max2(length * (if diameter != 0.0 { diameter } else { 1.0 }), 1.0)
}

/// `tuple(round(value / AXIS_TOLERANCE_MM) for value in lateral)`.
fn lateral_key(lateral: P2) -> ScResult<(i64, i64)> {
    Ok((py_round0(lateral.0 / AXIS_TOLERANCE_MM)?, py_round0(lateral.1 / AXIS_TOLERANCE_MM)?))
}

fn axis_result(axis: &str, key: (i64, i64)) -> (String, Value) {
    let lateral = lateral_keys(axis);
    let mut centre = Dict::new();
    centre.insert(lateral[0].to_string(), num_f(key.0 as f64 * AXIS_TOLERANCE_MM));
    centre.insert(lateral[1].to_string(), num_f(key.1 as f64 * AXIS_TOLERANCE_MM));
    (axis.to_string(), Value::Object(centre))
}

// py: backend/app/services/turned_features.py::turning_axis @ b5e560ac53b4
/// Python default: `prefer=None`. The result is (axis letter, the lateral centre as a dict of floats).
pub fn turning_axis(analysis: &Value, prefer: Option<&str>) -> ScResult<Option<(String, Value)>> {
    let mut votes: Vec<((&'static str, (i64, i64)), i64)> = Vec::new();
    for item in items_if_list(get(analysis, "excluded_hole_candidates")) {
        if !is_dict(item) || get_str(item, "material_side") != Some("external") {
            continue;
        }
        match float_or0(get(item, "angular_span_deg")) {
            Ok(span) if span < 359.0 => continue,
            Ok(_) => {}
            Err(_) => continue,
        }
        let (direction, centre) = (_vector(get(item, "axis")), _vector(get(item, "center")));
        let centre = match centre {
            Some(c) => c,
            None => continue,
        };
        for axis in ["x", "y", "z"] {
            if prefer.map_or(true, |p| axis == p) && _along(direction, axis) {
                let key = lateral_key(_lateral(centre, axis))?;
                match votes.iter_mut().find(|(k, _)| *k == (axis, key)) {
                    Some(entry) => entry.1 += 1,
                    None => votes.push(((axis, key), 1)),
                }
            }
        }
    }
    if !votes.is_empty() {
        // Counter.most_common(1): the first key of the largest count.
        let mut best = &votes[0];
        for entry in &votes[1..] {
            if entry.1 > best.1 {
                best = entry;
            }
        }
        let ((axis, key), _) = *best;
        return Ok(Some(axis_result(axis, key)));
    }

    // Fallback: external cylindrical faces (keyway-interrupted cylinders >= 180°), weighted by area / axial span.
    let mut seen_ids: IndexSet<String> = IndexSet::new();
    let mut candidates: Vec<&Value> = Vec::new();
    for face in items_if_list(get(analysis, "faces")) {
        if is_dict(face) && get_str(face, "type") == Some("cylinder") && get_str(face, "material_side") == Some("external") {
            if !get(face, "id").is_null() {
                seen_ids.insert(py_str(get(face, "id")));
            }
            candidates.push(face);
        }
    }
    for item in items_if_list(get(analysis, "excluded_hole_candidates")) {
        if !is_dict(item) || get_str(item, "material_side") != Some("external") {
            continue;
        }
        let face_id = if !get(item, "face_id").is_null() { get(item, "face_id") } else { get(item, "id") };
        if !face_id.is_null() && seen_ids.contains(&py_str(face_id)) {
            continue;
        }
        candidates.push(item);
    }

    let mut weighted: Vec<((&'static str, (i64, i64)), f64)> = Vec::new();
    let mut coaxial_spans: Vec<((&'static str, (i64, i64), i64), [f64; 2])> = Vec::new();
    for item in candidates {
        let geometry = analytic_geometry(item);
        let direction = _vector(get(item, "axis")).or_else(|| _vector(get(geometry, "axis_direction")));
        let centre = _vector(get(geometry, "center"))
            .or_else(|| _vector(get(item, "center")))
            .or_else(|| _vector(get(geometry, "axis_origin_mm")));
        let centre = match centre {
            Some(c) => c,
            None => continue,
        };
        let raw_span = get(item, "angular_span_deg");
        let mut span = if raw_span.is_null() { None } else { py_float(raw_span).ok() };
        if span.is_none() && get(item, "partial_cylinder") == &Value::Bool(false) {
            span = Some(360.0);
        }
        let span = match span {
            Some(s) if !(s <= 0.0) => s,
            _ => continue,
        };
        let diameter = (|| -> ScResult<f64> {
            let first = float_or0(get(item, "diameter"))?;
            if first != 0.0 {
                return Ok(first);
            }
            Ok(2.0 * float_or0(or(get(geometry, "radius_mm"), get(item, "radius")))?)
        })()
        .unwrap_or(0.0);
        for axis in ["x", "y", "z"] {
            if prefer.map_or(true, |p| axis == p) && _along(direction, axis) {
                let key = lateral_key(_lateral(centre, axis))?;
                let weight = _cylinder_weight(item, axis);
                if span >= 180.0 {
                    match weighted.iter_mut().find(|(k, _)| *k == (axis, key)) {
                        Some(entry) => entry.1 = entry.1 + weight,
                        None => weighted.push(((axis, key), 0.0 + weight)),
                    }
                } else if prefer.is_some() && diameter > 0.0 {
                    let bucket_key = (axis, key, py_round0(diameter * 10.0)?);
                    let index = match coaxial_spans.iter().position(|(k, _)| *k == bucket_key) {
                        Some(index) => index,
                        None => {
                            coaxial_spans.push((bucket_key, [0.0, 0.0]));
                            coaxial_spans.len() - 1
                        }
                    };
                    coaxial_spans[index].1[0] += span;
                    coaxial_spans[index].1[1] += weight;
                }
            }
        }
    }
    if weighted.is_empty() && prefer.is_some() {
        for ((axis, key, _diam), [total_span, total_weight]) in &coaxial_spans {
            if *total_span >= 180.0 {
                match weighted.iter_mut().find(|(k, _)| *k == (*axis, *key)) {
                    Some(entry) => entry.1 = entry.1 + total_weight,
                    None => weighted.push(((*axis, *key), 0.0 + total_weight)),
                }
            }
        }
    }
    if weighted.is_empty() {
        return Ok(None);
    }
    // max(weighted, key=weighted.__getitem__): the first key of the largest weight.
    let mut best = &weighted[0];
    for entry in &weighted[1..] {
        if entry.1 > best.1 {
            best = entry;
        }
    }
    let ((axis, key), _) = *best;
    Ok(Some(axis_result(axis, key)))
}

// py: backend/app/services/turned_features.py::_cylinder_center @ ad5ecc074404
pub fn _cylinder_center(item: &Value) -> Option<V3> {
    let geometry = analytic_geometry(item);
    _vector(get(geometry, "center"))
        .or_else(|| _vector(get(item, "center")))
        .or_else(|| _vector(get(geometry, "axis_origin_mm")))
}

// py: backend/app/services/turned_features.py::_cylinder_axis @ 8afff20fe1ce
pub fn _cylinder_axis(item: &Value) -> Option<V3> {
    let geometry = analytic_geometry(item);
    _vector(get(item, "axis")).or_else(|| _vector(get(geometry, "axis_direction")))
}

// py: backend/app/services/turned_features.py::_cardinal_axis @ bd711e077486
// py-suspect-ok
pub fn _cardinal_axis(vector: Option<V3>) -> Option<String> {
    ["x", "y", "z"].into_iter().find(|axis| _along(vector, axis)).map(str::to_string)
}

// py: backend/app/services/turned_features.py::on_axis @ 401593d955f3
pub fn on_axis(item: &Value, axis: &str, centre: &Value) -> bool {
    if !is_dict(item) || !_along(_cylinder_axis(item), axis) {
        return false;
    }
    let point = match _cylinder_center(item) {
        Some(p) => p,
        None => return false,
    };
    as_dict(centre).map_or(true, |map| {
        map.iter().all(|(key, value)| {
            let value = py_float(value).unwrap_or(f64::NAN);
            (point[kidx(key)] - value).abs() <= AXIS_TOLERANCE_MM
        })
    })
}

// py: backend/app/services/turned_features.py::without_turned @ 37495be72355
pub fn without_turned(analysis: &Value, axis: &str, centre: &Value) -> (Value, Vec<String>) {
    let mut removed: Vec<String> = Vec::new();
    let mut keep = |bucket: &str, items: &[Value], removed: &mut Vec<String>| -> Vec<Value> {
        let mut kept = Vec::new();
        for item in items {
            if on_axis(item, axis, centre) {
                let name = or(or(or(get(item, "id"), get(item, "face_id")), get(item, "thread_id")), &Value::Null);
                let text = if truthy(name) { py_str(name) } else { String::new() };
                removed.push(format!("{bucket}:{text}"));
            } else {
                kept.push(item.clone());
            }
        }
        kept
    };
    let mut changed = as_dict(analysis).cloned().unwrap_or_default();
    for bucket in TURNED_LISTS {
        if let Some(Value::Array(items)) = changed.get(bucket) {
            let items = items.clone();
            let kept = keep(bucket, &items, &mut removed);
            changed.insert(bucket.to_string(), Value::Array(kept));
        }
    }
    if let Some(Value::Object(features)) = changed.get("machining_features") {
        let mut features = features.clone();
        for bucket in TURNED_LISTS {
            if let Some(Value::Array(items)) = features.get(bucket) {
                let items = items.clone();
                let kept = keep(&format!("machining_features.{bucket}"), &items, &mut removed);
                features.insert(bucket.to_string(), Value::Array(kept));
            }
        }
        changed.insert("machining_features".to_string(), Value::Object(features));
    }
    (Value::Object(changed), removed)
}

// py: backend/app/services/turned_features.py::_box @ 4dafd48b91d4
pub fn _box(item: &Value) -> Option<FBox> {
    let b = if is_dict(item) { get(item, "bbox") } else { &Value::Null };
    let map = as_dict(b)?;
    let mut out = [0.0; 6];
    for (index, key) in ["x_min", "x_max", "y_min", "y_max", "z_min", "z_max"].iter().enumerate() {
        out[index] = py_float(map.get(*key)?).ok()?;
    }
    Some(out)
}

// py: backend/app/services/turned_features.py::_pocket_volume @ ca4991ebef28
pub fn _pocket_volume(pocket: &Value, faces: &[&Value]) -> Option<FBox> {
    let mut b = _box(pocket)?;
    let side_value = get(pocket, "side");
    let side = if truthy(side_value) { py_str(side_value) } else { String::new() };
    let mut chars = side.chars();
    let sign = chars.next();
    let rest: String = chars.collect::<String>().to_lowercase();
    if !matches!(sign, Some('+') | Some('-')) || !["x", "y", "z"].contains(&rest.as_str()) {
        return Some(b);
    }
    let key = rest.as_str();
    if bmax(&b, key) - bmin(&b, key) > AXIS_TOLERANCE_MM {
        return Some(b);
    }
    let ends: Vec<f64> =
        faces.iter().filter_map(|face| _box(face)).flat_map(|found| [bmin(&found, key), bmax(&found, key)]).collect();
    if ends.is_empty() {
        return Some(b);
    }
    let index = kidx(key);
    if sign == Some('+') {
        b[2 * index + 1] = py_max2(b[2 * index + 1], py_max_f(ends.iter().copied()).unwrap());
    } else {
        b[2 * index] = py_min2(b[2 * index], py_min_f(ends.iter().copied()).unwrap());
    }
    Some(b)
}

/// A bore keyway volume of `bore_keyways`: the pocket box across the axis, infinite along it.
#[derive(Clone, Debug)]
pub struct Keyway {
    pub id: Value,
    pub bounds: FBox,
}

// py: backend/app/services/turned_features.py::bore_keyways @ 3a7c10edd2e8
pub fn bore_keyways(analysis: &Value, axis: &str, centre: &Value, bores: &[Value]) -> ScResult<Vec<Keyway>> {
    let lateral = lateral_keys(axis);
    let mut radii = Vec::new();
    for bore in bores {
        if is_dict(bore) && truthy(get(bore, "diameter")) {
            radii.push(py_float(get(bore, "diameter"))? / 2.0);
        }
    }
    if radii.is_empty() {
        return Ok(Vec::new());
    }
    let radius = py_max_f(radii)?;
    let mut keyways = Vec::new();
    for pocket in as_list(get(analysis, "pockets")) {
        let b = match _box(pocket) {
            Some(b) => b,
            None => continue,
        };
        let mut terms = Vec::new();
        for key in &lateral {
            let c = cen(centre, key)?;
            terms.push(py_max2(py_max2(bmin(&b, key) - c, c - bmax(&b, key)), 0.0).powf(2.0));
        }
        let nearest = py_sum_f64(terms, 0.0).powf(0.5);
        if nearest <= radius + AXIS_TOLERANCE_MM {
            let mut bounds = b;
            let index = kidx(axis);
            bounds[2 * index] = f64::NEG_INFINITY;
            bounds[2 * index + 1] = f64::INFINITY;
            keyways.push(Keyway { id: get(pocket, "id").clone(), bounds });
        }
    }
    Ok(keyways)
}

// py: backend/app/services/turned_features.py::_inside @ 75934933f5cf
pub fn _inside(b: &FBox, volume: &FBox) -> bool {
    ["x", "y", "z"].iter().all(|key| {
        bmin(volume, key) - AXIS_TOLERANCE_MM <= bmin(b, key) && bmax(b, key) <= bmax(volume, key) + AXIS_TOLERANCE_MM
    })
}

// py: backend/app/services/turned_features.py::without_keyways @ 192dc94da274
pub fn without_keyways(analysis: &Value, keyways: &[Keyway]) -> (Value, Vec<String>) {
    if keyways.is_empty() {
        return (analysis.clone(), Vec::new());
    }
    let ids: Vec<&Value> = {
        let mut out: Vec<&Value> = Vec::new();
        for keyway in keyways {
            if !out.iter().any(|known| py_eq(known, &keyway.id)) {
                out.push(&keyway.id);
            }
        }
        out
    };
    let has_id = |value: &Value| ids.iter().any(|id| py_eq(id, value));
    // {face.get("id"): _box(face)}: the last face of an id wins.
    let mut faces: Vec<(Value, Option<FBox>)> = Vec::new();
    for face in items_if_list(get(analysis, "faces")) {
        if !is_dict(face) {
            continue;
        }
        let id = get(face, "id").clone();
        let b = _box(face);
        match faces.iter_mut().find(|(known, _)| py_eq(known, &id)) {
            Some(entry) => entry.1 = b,
            None => faces.push((id, b)),
        }
    }
    let inside: Vec<Value> = faces
        .iter()
        .filter(|(_, b)| matches!(b, Some(b) if keyways.iter().any(|keyway| _inside(b, &keyway.bounds))))
        .map(|(id, _)| id.clone())
        .collect();
    let mut id_names: Vec<String> = ids.iter().map(|id| py_str(id)).collect();
    id_names.sort();
    let mut inside_names: Vec<String> = inside.iter().map(py_str).collect();
    inside_names.sort();
    let mut removed: Vec<String> = id_names.iter().map(|name| format!("pockets:{name}")).collect();
    removed.extend(inside_names.iter().map(|name| format!("faces:{name}")));
    let in_inside = |region: &Value| inside.iter().any(|face| py_eq(face, region));
    let kept_level = |level: &Value| -> bool {
        let regions = as_list(get(level, "region_ids"));
        regions.is_empty() || !regions.iter().all(|region| in_inside(region))
    };
    let mut changed = as_dict(analysis).cloned().unwrap_or_default();
    changed.insert(
        "pockets".to_string(),
        Value::Array(as_list(get(analysis, "pockets")).iter().filter(|item| !has_id(get(item, "id"))).cloned().collect()),
    );
    for bucket in ["planar_levels"] {
        if let Some(Value::Array(levels)) = changed.get(bucket) {
            let kept: Vec<Value> = levels.iter().filter(|level| !is_dict(level) || kept_level(level)).cloned().collect();
            changed.insert(bucket.to_string(), Value::Array(kept));
        }
    }
    if let Some(Value::Object(features)) = changed.get("machining_features") {
        let mut features = features.clone();
        if let Some(Value::Array(pockets)) = features.get("pockets") {
            let kept: Vec<Value> = pockets.iter().filter(|item| !has_id(get(item, "id"))).cloned().collect();
            features.insert("pockets".to_string(), Value::Array(kept));
        }
        if let Some(Value::Array(levels)) = features.get("planar_levels") {
            let kept: Vec<Value> = levels.iter().filter(|level| !is_dict(level) || kept_level(level)).cloned().collect();
            features.insert("planar_levels".to_string(), Value::Array(kept));
        }
        changed.insert("machining_features".to_string(), Value::Object(features));
    }
    (Value::Object(changed), removed)
}

// py: backend/app/services/turned_features.py::analytic_box @ 9d13a701eed4
pub fn analytic_box(analysis: &Value) -> Option<Value> {
    let boxes: Vec<FBox> = items_if_list(get(analysis, "faces"))
        .iter()
        .filter(|face| is_dict(face) && str_in(get(face, "type"), &ANALYTIC_FACES))
        .filter_map(_box)
        .collect();
    let recorded = if is_dict(get(analysis, "bounding_box")) { Some(get(analysis, "bounding_box")) } else { None };
    let recorded = match recorded {
        Some(r) if !boxes.is_empty() => r,
        _ => return None,
    };
    let mut union = [0.0f64; 6];
    for index in 0..6 {
        let values = boxes.iter().map(|b| b[index]);
        union[index] = if index % 2 == 0 { py_min_f(values).unwrap() } else { py_max_f(values).unwrap() };
    }
    let rec = |key: &str| -> ScResult<f64> {
        match as_dict(recorded).and_then(|map| map.get(key)) {
            Some(value) => py_float(value),
            None => Err(ScError::key_error(format!("'{key}'"))),
        }
    };
    let checks = (|| -> ScResult<(bool, bool)> {
        let mut smaller = false;
        for key in ["x", "y", "z"] {
            if bmin(&union, key) > rec(&format!("{key}_min"))? + AXIS_TOLERANCE_MM
                || bmax(&union, key) < rec(&format!("{key}_max"))? - AXIS_TOLERANCE_MM
            {
                smaller = true;
                break;
            }
        }
        let mut inside = true;
        for key in ["x", "y", "z"] {
            if !(bmin(&union, key) >= rec(&format!("{key}_min"))? - AXIS_TOLERANCE_MM
                && bmax(&union, key) <= rec(&format!("{key}_max"))? + AXIS_TOLERANCE_MM)
            {
                inside = false;
                break;
            }
        }
        Ok((smaller, inside))
    })();
    let (smaller, inside) = checks.ok()?;
    if !(smaller && inside) {
        return None;
    }
    let mut out = as_dict(recorded).cloned().unwrap_or_default();
    for (index, key) in ["x_min", "x_max", "y_min", "y_max", "z_min", "z_max"].iter().enumerate() {
        out.insert(key.to_string(), num_f(union[index]));
    }
    out.insert("width".into(), num_f(union[1] - union[0]));
    out.insert("height".into(), num_f(union[3] - union[2]));
    out.insert("depth".into(), num_f(union[5] - union[4]));
    Some(Value::Object(out))
}

// py: backend/app/services/turned_features.py::bore_radius @ b2a2003d6cd0
pub fn bore_radius(analysis: &Value, axis: &str, centre: &Value, span: (f64, f64)) -> ScResult<f64> {
    let keys = lateral_keys(axis);
    let mut radii = vec![0.0f64];
    for face in items_if_list(get(analysis, "faces")) {
        if !is_dict(face)
            || get_str(face, "type") != Some("cylinder")
            || get_str(face, "material_side") != Some("internal")
            || !_along(_cylinder_axis(face), axis)
        {
            continue;
        }
        let b = match _box(face) {
            Some(b) => b,
            None => continue,
        };
        let geometry = analytic_geometry(face);
        let point = _cylinder_center(face);
        let radius = radius_value(geometry, face)?;
        let point = match point {
            Some(p)
                if truthy(&radius)
                    && !(bmin(&b, axis) > span.1 - AXIS_TOLERANCE_MM || bmax(&b, axis) < span.0 + AXIS_TOLERANCE_MM) =>
            {
                p
            }
            _ => continue,
        };
        let mut offsets = Vec::new();
        for key in &keys {
            offsets.push(point[kidx(key)] - cen0(centre, key)?);
        }
        let offset = py_hypot_n(&offsets);
        if offset <= AXIS_TOLERANCE_MM {
            radii.push(py_float(&radius)?);
        }
    }
    py_max_f(radii)
}

/// One plane of `split_hole_floors`: (id, axis, coordinate, side, box).
type FloorPlane = (String, String, f64, String, FBox);
/// One hole of `split_hole_floors`: (axis, centre, diameter, wall ends along the axis, wall ids).
type FloorHole = (String, V3, f64, Vec<f64>, IndexSet<String>);

// py: backend/app/services/turned_features.py::split_hole_floors @ 7ca25cb31659
pub fn split_hole_floors(analysis: &Value) -> ScResult<IndexSet<String>> {
    if !is_dict(analysis) {
        return Ok(IndexSet::new());
    }
    let faces: Vec<&Value> = items_if_list(get(analysis, "faces"))
        .iter()
        .filter(|face| is_dict(face) && truthy(get(face, "id")) && _box(face).is_some())
        .collect();
    if faces.is_empty() {
        return Ok(IndexSet::new());
    }
    let mut by_id: IndexMap<String, &Value> = IndexMap::new();
    for face in &faces {
        by_id.insert(id_of(face)?, face);
    }
    let mut planes: Vec<FloorPlane> = Vec::new();
    for face in &faces {
        if get_str(face, "type") != Some("plane") {
            continue;
        }
        let axis_value = get(face, "axis");
        let mut plane_axis = if truthy(axis_value) { py_str(axis_value).to_lowercase() } else { String::new() };
        if !["x", "y", "z"].contains(&plane_axis.as_str()) {
            plane_axis = _cardinal_axis(_vector(get(face, "outward_normal")).or_else(|| _vector(get(face, "normal"))))
                .unwrap_or_default();
        }
        if !["x", "y", "z"].contains(&plane_axis.as_str()) {
            continue;
        }
        let b = match _box(face) {
            Some(b) => b,
            None => continue,
        };
        let coord = if !get(face, "coordinate").is_null() {
            match py_float(get(face, "coordinate")) {
                Ok(value) => value,
                Err(error) if matches!(error, ScError::TypeError(_) | ScError::ValueError(_)) => continue,
                Err(error) => return Err(error),
            }
        } else {
            0.5 * (bmin(&b, &plane_axis) + bmax(&b, &plane_axis))
        };
        if (bmax(&b, &plane_axis) - bmin(&b, &plane_axis)).abs() > AXIS_TOLERANCE_MM {
            continue;
        }
        let side_value = get(face, "outward_side");
        let side = if truthy(side_value) { py_str(side_value) } else { String::new() };
        planes.push((id_of(face)?, plane_axis, coord, side, b));
    }
    if planes.is_empty() {
        return Ok(IndexSet::new());
    }

    let mut candidates: Vec<FloorHole> = Vec::new();
    let empty = json!({});
    let features = if is_dict(get(analysis, "machining_features")) { get(analysis, "machining_features") } else { &empty };
    for bucket in ["holes", "top_holes", "side_holes", "side_bores", "counterbores"] {
        let items: Vec<&Value> = items_if_list(get(analysis, bucket)).iter().chain(items_if_list(get(features, bucket))).collect();
        for item in items {
            if !is_dict(item) {
                continue;
            }
            let h_axis = _cardinal_axis(_cylinder_axis(item));
            let centre = _cylinder_center(item);
            let diameter = (|| -> ScResult<f64> {
                let first = float_or0(get(item, "diameter"))?;
                if first != 0.0 {
                    return Ok(first);
                }
                Ok(2.0 * float_or0(get(item, "radius"))?)
            })()
            .unwrap_or(0.0);
            let (h_axis, centre) = match (h_axis, centre) {
                (Some(a), Some(c)) if !(diameter <= 0.0) => (a, c),
                _ => continue,
            };
            let source = get(item, "source_face_ids");
            let fallback = [get(item, "face_id").clone()];
            let wall_ids: &[Value] = if truthy(source) { as_list(source) } else { &fallback };
            let walls: IndexSet<String> = wall_ids.iter().filter(|fid| truthy(fid)).map(py_str).collect();
            let mut boxes: Vec<FBox> =
                walls.iter().filter_map(|fid| by_id.get(fid)).filter_map(|face| _box(face)).collect();
            if boxes.is_empty() {
                if let Some(ibox) = _box(item) {
                    boxes = vec![ibox];
                }
            }
            if boxes.is_empty() {
                continue;
            }
            let ends: Vec<f64> = boxes.iter().flat_map(|b| [bmin(b, &h_axis), bmax(b, &h_axis)]).collect();
            candidates.push((h_axis, centre, diameter, ends, walls));
        }
    }

    // Group internal cylinder faces by (axis, lateral centre, diameter) to catch holes split across symmetry planes.
    let mut cyl_groups: Vec<((String, i64, i64, i64), Vec<(&Value, V3, f64, FBox)>)> = Vec::new();
    for face in &faces {
        if get_str(face, "type") != Some("cylinder") || get_str(face, "material_side") != Some("internal") {
            continue;
        }
        let h_axis = _cardinal_axis(_cylinder_axis(face));
        let centre = _cylinder_center(face);
        let geometry = analytic_geometry(face);
        let diameter = (|| -> ScResult<f64> {
            let first = float_or0(get(face, "diameter"))?;
            if first != 0.0 {
                return Ok(first);
            }
            Ok(2.0 * float_or0(or(get(geometry, "radius_mm"), get(face, "radius")))?)
        })()
        .unwrap_or(0.0);
        let b = _box(face);
        let (h_axis, centre, b) = match (h_axis, centre, b) {
            (Some(a), Some(c), Some(b)) if !(diameter <= 0.0) => (a, c, b),
            _ => continue,
        };
        let lat = _lateral(centre, &h_axis);
        let key = (
            h_axis.clone(),
            py_round0(lat.0 / AXIS_TOLERANCE_MM)?,
            py_round0(lat.1 / AXIS_TOLERANCE_MM)?,
            py_round0(diameter / AXIS_TOLERANCE_MM)?,
        );
        match cyl_groups.iter_mut().find(|(k, _)| *k == key) {
            Some(entry) => entry.1.push((face, centre, diameter, b)),
            None => cyl_groups.push((key, vec![(face, centre, diameter, b)])),
        }
    }
    for ((h_axis, _u, _v, _d), group) in &cyl_groups {
        let mut total_span = 0.0;
        let mut full_any = false;
        for (face, _c, _diam, _b) in group {
            let full = get(face, "partial_cylinder") == &Value::Bool(false);
            if full {
                full_any = true;
            }
            let span_value = get(face, "angular_span_deg");
            let span = if truthy(span_value) { py_float(span_value) } else { Ok(if full { 360.0 } else { 0.0 }) };
            if let Ok(span) = span {
                total_span += span;
            }
        }
        if !full_any && total_span < 330.0 {
            continue;
        }
        let centre = group[0].1;
        let diameter = group[0].2;
        let mut walls: IndexSet<String> = IndexSet::new();
        for (face, ..) in group {
            walls.insert(id_of(face)?);
        }
        let ends: Vec<f64> = group.iter().flat_map(|(.., b)| [bmin(b, h_axis), bmax(b, h_axis)]).collect();
        candidates.push((h_axis.clone(), centre, diameter, ends, walls));
    }

    let mut found: IndexSet<String> = IndexSet::new();
    let tol = 2.0 * AXIS_TOLERANCE_MM;
    for (h_axis, centre, diameter, ends, walls) in &candidates {
        let across = lateral_keys(h_axis);
        let cu = centre[kidx(across[0])];
        let cv = centre[kidx(across[1])];
        let radius = diameter / 2.0;
        for end in ends {
            let mut matching: Vec<(String, Vec<(String, FBox)>)> = Vec::new();
            for (fid, p_axis, coord, side, b) in &planes {
                if p_axis != h_axis || walls.contains(fid) || (coord - end).abs() > AXIS_TOLERANCE_MM {
                    continue;
                }
                let (u0, u1) = (bmin(b, across[0]), bmax(b, across[0]));
                let (v0, v1) = (bmin(b, across[1]), bmax(b, across[1]));
                if u0 >= cu - radius - tol && u1 <= cu + radius + tol && v0 >= cv - radius - tol && v1 <= cv + radius + tol {
                    match matching.iter_mut().find(|(s, _)| s == side) {
                        Some(entry) => entry.1.push((fid.clone(), *b)),
                        None => matching.push((side.clone(), vec![(fid.clone(), *b)])),
                    }
                }
            }
            for (_, pieces) in &matching {
                let u_min = py_min_f(pieces.iter().map(|(_, b)| bmin(b, across[0])))?;
                let u_max = py_max_f(pieces.iter().map(|(_, b)| bmax(b, across[0])))?;
                let v_min = py_min_f(pieces.iter().map(|(_, b)| bmin(b, across[1])))?;
                let v_max = py_max_f(pieces.iter().map(|(_, b)| bmax(b, across[1])))?;
                if ((u_max - u_min) - diameter).abs() <= tol
                    && ((v_max - v_min) - diameter).abs() <= tol
                    && ((u_min + u_max) / 2.0 - cu).abs() <= tol
                    && ((v_min + v_max) / 2.0 - cv).abs() <= tol
                {
                    found.extend(pieces.iter().map(|(fid, _)| fid.clone()));
                }
            }
        }
    }
    Ok(found)
}

// py: backend/app/services/turned_features.py::side_flats @ fde004aba189
pub fn side_flats(analysis: &Value, axis: &str, centre: &Value, excluded: &IndexSet<String>) -> ScResult<Vec<Value>> {
    let mut flats = Vec::new();
    for face in items_if_list(get(analysis, "faces")) {
        if !is_dict(face) || get_str(face, "type") != Some("plane") || !str_in(get(face, "axis"), &["x", "y", "z"]) {
            continue;
        }
        let key = py_str(get(face, "axis"));
        let side_value = get(face, "outward_side");
        let side = if truthy(side_value) { py_str(side_value) } else { String::new() };
        let coordinate = get(face, "coordinate");
        let first = side.chars().next();
        let rest: String = side.chars().skip(1).collect::<String>().to_lowercase();
        let in_excluded = get(face, "id").as_str().map_or(false, |id| excluded.contains(id));
        if key == axis || in_excluded || !matches!(first, Some('+') | Some('-')) || rest != key {
            continue;
        }
        let offset = (|| -> ScResult<Option<f64>> {
            let offset = py_float(coordinate)? - cen(centre, &key)?;
            if float_or0(get(face, "area"))? < 4.0 || offset.abs() <= AXIS_TOLERANCE_MM {
                return Ok(None);
            }
            Ok(Some(offset))
        })();
        let offset = match offset {
            Ok(Some(offset)) => offset,
            Ok(None) => continue,
            Err(error) if matches!(error, ScError::TypeError(_) | ScError::ValueError(_) | ScError::KeyError(_)) => continue,
            Err(error) => return Err(error),
        };
        if let Some(b) = _box(face) {
            if offset.abs() <= bore_radius(analysis, axis, centre, (bmin(&b, axis), bmax(&b, axis)))? + AXIS_TOLERANCE_MM {
                continue;
            }
        }
        if (offset > 0.0) == (first == Some('+')) {
            let face_selector = format!("{}{}", if first == Some('+') { ">" } else { "<" }, key.to_uppercase());
            flats.push(json!({"id": py_str(get(face, "id")), "face": face_selector}));
        }
    }
    Ok(flats)
}

// py: backend/app/services/turned_features.py::_unit @ 017694f40554
pub fn _unit(vector: Option<V3>) -> Option<V3> {
    let vector = vector?;
    let length = py_sum_f64(vector.iter().map(|value| value * value), 0.0).powf(0.5);
    if length > 0.0 {
        Some([vector[0] / length, vector[1] / length, vector[2] / length])
    } else {
        None
    }
}

/// `zip(points, points[1:] + points[:1])`.
fn ring_pairs(points: &[P2]) -> impl Iterator<Item = (P2, P2)> + '_ {
    let n = points.len();
    (0..n).map(move |index| (points[index], points[(index + 1) % n]))
}

// py: backend/app/services/turned_features.py::_area @ cb0a8fdb5e52
pub fn _area(points: &[P2]) -> f64 {
    py_sum_f64(ring_pairs(points).map(|(a, b)| a.0 * b.1 - b.0 * a.1), 0.0).abs() / 2.0
}

// py: backend/app/services/turned_features.py::_clip @ e9943c643d9c
pub fn _clip(points: &[P2], normal: P2, offset: f64) -> Vec<P2> {
    let mut kept: Vec<P2> = Vec::new();
    let n = points.len();
    for index in 0..n {
        let current = points[index];
        let previous = points[(index + n - 1) % n];
        let inside_now = normal.0 * current.0 + normal.1 * current.1 <= offset + 1e-9;
        let inside_before = normal.0 * previous.0 + normal.1 * previous.1 <= offset + 1e-9;
        if inside_now != inside_before {
            let a = normal.0 * previous.0 + normal.1 * previous.1 - offset;
            let b = normal.0 * current.0 + normal.1 * current.1 - offset;
            let share = a / (a - b);
            kept.push((previous.0 + (current.0 - previous.0) * share, previous.1 + (current.1 - previous.1) * share));
        }
        if inside_now {
            kept.push(current);
        }
    }
    kept
}

// py: backend/app/services/turned_features.py::_circle @ feef8d5038db
/// Python default: `centre=(0.0, 0.0)`.
pub fn _circle(radius: f64, centre: P2) -> Vec<P2> {
    let pi = std::f64::consts::PI;
    (0..SECTION_POINTS)
        .map(|k| {
            let angle = 2.0 * pi * k as f64 / SECTION_POINTS as f64;
            (centre.0 + radius * angle.cos(), centre.1 + radius * angle.sin())
        })
        .collect()
}

// py: backend/app/services/turned_features.py::_distance_to_edges @ c43224fac05c
pub fn _distance_to_edges(points: &[P2]) -> f64 {
    let mut best = f64::INFINITY;
    for (a, b) in ring_pairs(points) {
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let length = (dx * dx + dy * dy).powf(0.5);
        if length > 0.0 {
            best = py_min2(best, (a.0 * dy - a.1 * dx).abs() / length);
        }
    }
    best
}

/// One face of a zone of `turned_profiles` (a disc or a flat; a flat narrower than its chord becomes a slot).
#[derive(Clone, Debug)]
pub struct ProfileItem {
    uid: usize,
    id: String,
    ids: Vec<String>,
    kind: &'static str,
    span: (f64, f64),
    centre: P2,
    radius: f64,
    normal: P2,
    distance: f64,
    along: P2,
    width: [f64; 2],
    cardinal: Option<String>,
}

fn r4(value: f64) -> Value {
    num_f(py_round(value, 4))
}

/// `{**base, key: value, ...}`: an existing key keeps its place.
fn merged(base: &Value, pairs: Vec<(&str, Value)>) -> Value {
    let mut map = as_dict(base).cloned().unwrap_or_default();
    for (key, value) in pairs {
        map.insert(key.to_string(), value);
    }
    Value::Object(map)
}

/// The two corners of a box across the axis (`lateral(tuple(box[f"{key}_{side}"] if key != axis else 0.0 ...))`).
fn box_corners(b: &FBox, axis: &str, lateral: &dyn Fn(V3) -> P2) -> Vec<P2> {
    (0..2)
        .map(|end| {
            let mut corner = [0.0; 3];
            for (k, key) in ["x", "y", "z"].iter().enumerate() {
                corner[k] = if *key != axis { b[2 * k + end] } else { 0.0 };
            }
            lateral(corner)
        })
        .collect()
}

fn selector_of(side: &str) -> String {
    let chars: Vec<char> = side.chars().collect();
    format!("{}{}", if chars[0] == '+' { ">" } else { "<" }, chars[1].to_uppercase())
}

fn centre_dict(keys: &[&str], origin: P2) -> Value {
    let mut map = Dict::new();
    map.insert(keys[0].to_string(), num_f(origin.0));
    map.insert(keys[1].to_string(), num_f(origin.1));
    Value::Object(map)
}

// py: backend/app/services/turned_features.py::turned_profiles @ b3dae046b09e
pub fn turned_profiles(analysis: &Value, axis: &str, centre: &Value, excluded: &IndexSet<String>) -> ScResult<Vec<Value>> {
    let pi = std::f64::consts::PI;
    let keys = lateral_keys(axis);
    let index = kidx(axis);
    let origin = (cen0(centre, keys[0])?, cen0(centre, keys[1])?);
    let empty = json!({});
    let features = if is_dict(get(analysis, "machining_features")) { get(analysis, "machining_features") } else { &empty };
    let faces: Vec<&Value> =
        items_if_list(get(analysis, "faces")).iter().filter(|face| is_dict(face) && _box(face).is_some()).collect();
    let mut pockets: Vec<FBox> = Vec::new();
    for kind in ["pockets", "slots"] {
        for pocket in items_if_list(get(analysis, kind)).iter().chain(items_if_list(get(features, kind))) {
            if is_dict(pocket) {
                if let Some(b) = _pocket_volume(pocket, &faces) {
                    pockets.push(b);
                }
            }
        }
    }
    let face_values: Vec<Value> = faces.iter().map(|face| (*face).clone()).collect();
    let holes: Vec<Value> = as_list(get(analysis, "holes")).iter().chain(as_list(get(features, "holes"))).cloned().collect();
    let floors = crate::hole_floors::all_hole_floors(&face_values, &holes);
    let mut excluded: IndexSet<String> = excluded.clone();
    excluded.extend(floors);
    excluded.extend(split_hole_floors(analysis)?);
    let extent = if !faces.is_empty() {
        (
            py_min_f(faces.iter().map(|face| bmin(&_box(face).unwrap(), axis)))?,
            py_max_f(faces.iter().map(|face| bmax(&_box(face).unwrap(), axis)))?,
        )
    } else {
        (0.0, 0.0)
    };
    let lateral = |point: V3| -> P2 { (point[kidx(keys[0])] - origin.0, point[kidx(keys[1])] - origin.1) };

    let mut turned_cylinders: Vec<((f64, f64), f64)> = Vec::new();
    let mut items: Vec<ProfileItem> = Vec::new();
    let mut uid = 0usize;
    let blank = |uid: usize, id: String, kind: &'static str, span: (f64, f64)| ProfileItem {
        uid,
        id: id.clone(),
        ids: vec![id],
        kind,
        span,
        centre: (0.0, 0.0),
        radius: 0.0,
        normal: (0.0, 0.0),
        distance: 0.0,
        along: (0.0, 0.0),
        width: [0.0, 0.0],
        cardinal: None,
    };
    for face in &faces {
        let b = _box(face).unwrap();
        let span = (bmin(&b, axis), bmax(&b, axis));
        if excluded.contains(&py_str(get(face, "id"))) || pockets.iter().any(|pocket| _inside(&b, pocket)) {
            continue;
        }
        if get_str(face, "type") == Some("cylinder")
            && get_str(face, "material_side") == Some("external")
            && _along(_cylinder_axis(face), axis)
        {
            let geometry = analytic_geometry(face);
            let radius = radius_value(geometry, face)?;
            let point = match _cylinder_center(face) {
                Some(p) if truthy(&radius) => p,
                _ => continue,
            };
            let offset = lateral(point);
            if py_hypot(offset.0, offset.1) <= AXIS_TOLERANCE_MM {
                turned_cylinders.push((span, py_float(&radius)?));
            } else {
                uid += 1;
                let mut item = blank(uid, id_of(face)?, "disc", span);
                item.centre = offset;
                item.radius = py_float(&radius)?;
                items.push(item);
            }
        } else if get_str(face, "type") == Some("plane") && float_or0(get(face, "area"))? >= PROFILE_MIN_AREA_MM2 {
            let normal = _unit(_vector(get(face, "outward_normal")).or_else(|| _vector(get(face, "normal"))));
            let point = _vector(get(face, "center"));
            let (normal, point) = match (normal, point) {
                (Some(n), Some(p)) if !(n[index].abs() > 1e-3) => (n, p),
                _ => continue,
            };
            let across = (normal[kidx(keys[0])], normal[kidx(keys[1])]);
            let size = py_hypot(across.0, across.1);
            let across = (across.0 / size, across.1 / size);
            let distance = across.0 * lateral(point).0 + across.1 * lateral(point).1;
            if distance > py_max2(AXIS_TOLERANCE_MM, bore_radius(analysis, axis, centre, span)? + AXIS_TOLERANCE_MM) {
                // The floor across its normal: from the projections of its box corners on the floor direction.
                let along = (-across.1, across.0);
                let corners = box_corners(&b, axis, &lateral);
                let width = py_sorted_by_key(corners.iter().map(|(u, v)| along.0 * u + along.1 * v), |w| PyFloat(*w), false);
                let cardinal = (0..3)
                    .find(|i| normal[*i].abs() >= 1.0 - 1e-6)
                    .map(|i| format!("{}{}", if normal[i] > 0.0 { "+" } else { "-" }, ["x", "y", "z"][i]));
                uid += 1;
                let mut item = blank(uid, id_of(face)?, "flat", span);
                item.normal = across;
                item.distance = distance;
                item.along = along;
                item.width = [width[0], width[1]];
                item.cardinal = cardinal;
                items.push(item);
            }
        }
    }
    // Merge adjacent coplanar flats split across a symmetry plane before flat-vs-slot classification (#2242).
    let other_items: Vec<ProfileItem> = items.iter().filter(|entry| entry.kind != "flat").cloned().collect();
    let mut merged_flats: Vec<ProfileItem> = items.iter().filter(|entry| entry.kind == "flat").cloned().collect();
    let mut changed = true;
    while changed {
        changed = false;
        let mut next_flats: Vec<ProfileItem> = Vec::new();
        let mut used_idx: IndexSet<usize> = IndexSet::new();
        for i in 0..merged_flats.len() {
            if used_idx.contains(&i) {
                continue;
            }
            let mut cur = merged_flats[i].clone();
            for j in i + 1..merged_flats.len() {
                if used_idx.contains(&j) {
                    continue;
                }
                let second = &merged_flats[j];
                let dot = cur.normal.0 * second.normal.0 + cur.normal.1 * second.normal.1;
                if dot >= 1.0 - 1e-5
                    && (cur.distance - second.distance).abs() <= AXIS_TOLERANCE_MM
                    && (cur.span.0 - second.span.0).abs() <= AXIS_TOLERANCE_MM
                    && (cur.span.1 - second.span.1).abs() <= AXIS_TOLERANCE_MM
                    && cur.width[0] <= second.width[1] + AXIS_TOLERANCE_MM
                    && second.width[0] <= cur.width[1] + AXIS_TOLERANCE_MM
                {
                    cur.ids.extend(second.ids.iter().cloned());
                    cur.span = (py_min2(cur.span.0, second.span.0), py_max2(cur.span.1, second.span.1));
                    cur.width = [py_min2(cur.width[0], second.width[0]), py_max2(cur.width[1], second.width[1])];
                    used_idx.insert(j);
                    changed = true;
                }
            }
            next_flats.push(cur);
        }
        merged_flats = next_flats;
    }
    let mut items: Vec<ProfileItem> = other_items;
    items.extend(merged_flats);
    // A flat narrower than the chord of the turned circle there is a slot floor, cut between its walls.
    let mut slots: Vec<ProfileItem> = Vec::new();
    let flats_now: Vec<ProfileItem> = items.iter().filter(|entry| entry.kind == "flat").cloned().collect();
    for item in flats_now {
        let radii: Vec<f64> = turned_cylinders
            .iter()
            .filter(|(span, _)| span.0 < item.span.1 - AXIS_TOLERANCE_MM && span.1 > item.span.0 + AXIS_TOLERANCE_MM)
            .map(|(_, radius)| *radius)
            .collect();
        if radii.is_empty() || item.distance >= py_max_f(radii.iter().copied())? {
            continue;
        }
        let largest = py_max_f(radii.iter().copied())?;
        let chord = 2.0 * (largest.powf(2.0) - item.distance.powf(2.0)).sqrt();
        if item.width[1] - item.width[0] < chord - 0.5 {
            if let Some(position) = items.iter().position(|entry| entry.uid == item.uid) {
                items.remove(position);
            }
            slots.push(ProfileItem { kind: "slot", radius: largest, ..item });
        }
    }
    // The faces whose axial ranges overlap make one zone.
    let mut zones: Vec<Vec<ProfileItem>> = Vec::new();
    for item in py_sorted_by_key(items.iter().cloned(), |entry| PyFloat(entry.span.0), false) {
        let joins = match zones.last() {
            Some(zone) => item.span.0 < py_max_f(zone.iter().map(|entry| entry.span.1))? - AXIS_TOLERANCE_MM,
            None => false,
        };
        if joins {
            zones.last_mut().unwrap().push(item);
        } else {
            zones.push(vec![item]);
        }
    }
    let mut found: Vec<Value> = Vec::new();
    for (number, zone) in zones.iter().enumerate().map(|(i, zone)| (i + 1, zone)) {
        let low = py_min_f(zone.iter().map(|item| item.span.0))?;
        let high = py_max_f(zone.iter().map(|item| item.span.1))?;
        let length = high - low;
        if length <= AXIS_TOLERANCE_MM {
            continue;
        }
        let overlapping: Vec<f64> = turned_cylinders
            .iter()
            .filter(|(span, _)| span.0 < high - AXIS_TOLERANCE_MM && span.1 > low + AXIS_TOLERANCE_MM)
            .map(|(_, radius)| *radius)
            .collect();
        let mut shape = _circle(1e4, (0.0, 0.0));
        for item in zone {
            if item.kind == "flat" {
                shape = _clip(&shape, item.normal, item.distance);
            } else {
                let disc = _circle(item.radius, item.centre);
                for (a, b) in ring_pairs(&disc).collect::<Vec<_>>() {
                    // The inside of the disc is on the left of each edge (counter-clockwise points).
                    let edge = (b.1 - a.1, a.0 - b.0);
                    let size = py_hypot(edge.0, edge.1);
                    shape = _clip(&shape, (edge.0 / size, edge.1 / size), (edge.0 * a.0 + edge.1 * a.1) / size);
                }
            }
        }
        if shape.len() < 3 {
            continue;
        }
        // The lathe turns the zone to its turned diameter, else round the farthest point of the shape.
        let radius = if !overlapping.is_empty() {
            py_max_f(overlapping.iter().copied())?
        } else {
            py_max_f(shape.iter().map(|point| py_hypot(point.0, point.1)))?
        };
        if radius > 1e3 {
            continue;
        }
        let mut circle = _circle(radius, (0.0, 0.0));
        for (a, b) in ring_pairs(&shape).collect::<Vec<_>>() {
            let edge = (b.1 - a.1, a.0 - b.0);
            let size = py_hypot(edge.0, edge.1);
            if size > 1e-9 {
                circle = _clip(&circle, (edge.0 / size, edge.1 / size), (edge.0 * a.0 + edge.1 * a.1) / size);
            }
        }
        let section = circle;
        let removed = _area(&_circle(radius, (0.0, 0.0))) - _area(&section);
        if removed <= 1e-3 {
            continue;
        }
        // The milled outline: the edges of the section inside the turned circle (an edge on the circle is turned).
        let limit = radius * (pi / SECTION_POINTS as f64).cos() - 1e-3;
        let milled = py_sum_f64(
            ring_pairs(&section)
                .filter(|(a, b)| py_hypot((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0) < limit)
                .map(|(a, b)| py_hypot(b.0 - a.0, b.1 - a.1)),
            0.0,
        );
        // The faces of the zone: its walls, the chamfers of a disc, and the end planes of the zone outside the section.
        let mut walls: Vec<String> = zone.iter().flat_map(|item| item.ids.iter().cloned()).collect();
        for face in &faces {
            let b = _box(face).unwrap();
            let name = py_str(get(face, "id"));
            if walls.contains(&name) || excluded.contains(&name) {
                continue;
            }
            let normal = _unit(
                _vector(get(face, "outward_normal"))
                    .or_else(|| _vector(get(face, "normal")))
                    .or_else(|| _vector(get(face, "axis"))),
            );
            let point = _cylinder_center(face);
            let inside_zone =
                bmin(&b, axis) >= low - AXIS_TOLERANCE_MM - 1.0 && bmax(&b, axis) <= high + AXIS_TOLERANCE_MM + 1.0;
            let (normal, point) = match (normal, point) {
                (Some(n), Some(p)) if inside_zone => (n, p),
                _ => continue,
            };
            let lat = lateral(point);
            if get_str(face, "type") == Some("cone")
                && normal[index].abs() >= 1.0 - 1e-6
                && py_hypot(lat.0, lat.1) > AXIS_TOLERANCE_MM
            {
                walls.push(id_of(face)?);
            } else if get_str(face, "type") == Some("plane")
                && normal[index].abs() >= 1.0 - 1e-6
                && py_min2((bmin(&b, axis) - low).abs(), (bmax(&b, axis) - high).abs()) <= 1.0 + AXIS_TOLERANCE_MM
                && keys.iter().zip([origin.0, origin.1]).all(|(key, shift)| {
                    py_max2((bmin(&b, key) - shift).abs(), (bmax(&b, key) - shift).abs()) <= radius + AXIS_TOLERANCE_MM
                })
            {
                walls.push(id_of(face)?);
            }
        }
        let spans: Vec<FBox> =
            faces.iter().filter(|face| walls.contains(&py_str(get(face, "id")))).filter_map(|face| _box(face)).collect();
        let low = py_min_f(spans.iter().map(|b| bmin(b, axis)))?;
        let high = py_max_f(spans.iter().map(|b| bmax(b, axis)))?;
        let length = high - low;
        let inner = _distance_to_edges(&section);

        let clear = |start: f64, stop: f64| -> bool {
            for (span, cylinder) in &turned_cylinders {
                if span.0 < stop - AXIS_TOLERANCE_MM && span.1 > start + AXIS_TOLERANCE_MM && *cylinder > inner + AXIS_TOLERANCE_MM {
                    return false;
                }
            }
            for other in &items {
                if !zone.iter().any(|entry| entry.uid == other.uid)
                    && other.span.0 < stop - AXIS_TOLERANCE_MM
                    && other.span.1 > start + AXIS_TOLERANCE_MM
                {
                    return false;
                }
            }
            true
        };
        let upper = axis.to_uppercase();
        let ends: Vec<(String, f64)> = [
            (format!(">{upper}"), extent.1 - low, clear(high, extent.1)),
            (format!("<{upper}"), high - extent.0, clear(extent.0, low)),
        ]
        .into_iter()
        .filter(|(_, _, ok)| *ok)
        .map(|(selector, depth, _)| (selector, depth))
        .collect();
        let record = json!({
            "id": format!("turned-profile-{number}"), "faces": walls, "axis": axis,
            "centre": centre_dict(&keys, origin), "span": [r4(low), r4(high)],
            "length": r4(length), "turned_radius": r4(radius), "removed_area_mm2": r4(removed),
            "volume_mm3": num_f(py_round(removed * length, 3)), "outline_mm": r4(milled),
            "section": section.iter().map(|(u, v)| json!([r4(u + origin.0), r4(v + origin.1)])).collect::<Vec<_>>(),
        });
        if !ends.is_empty() {
            let mut best = &ends[0];
            for pair in &ends[1..] {
                if pair.1 < best.1 {
                    best = pair;
                }
            }
            let (selector, depth) = best.clone();
            found.push(merged(&record, vec![("approach", json!("end")), ("face_selector", json!(selector)), ("depth", r4(depth))]));
            continue;
        }
        if zone.iter().any(|item| item.kind != "flat" || item.cardinal.is_none()) {
            found.push(merged(
                &record,
                vec![("approach", json!("none")), ("face_selector", json!(format!(">{upper}"))), ("depth", r4(extent.1 - low))],
            ));
            continue;
        }
        // Side milling: each flat from its own normal, the segment of the turned circle that it cuts off.
        for item in zone {
            let segment = _clip(&_circle(radius, (0.0, 0.0)), (-item.normal.0, -item.normal.1), -item.distance);
            let area = _area(&segment);
            if area <= 1e-3 {
                continue;
            }
            let chord = 2.0 * py_max2(radius * radius - item.distance.powf(2.0), 0.0).sqrt();
            let side = item.cardinal.clone().unwrap();
            // A flat with a wall at both ends along the axis takes no end mill longer than the flat (PT-003602).
            let closed = item.span.0 > extent.0 + AXIS_TOLERANCE_MM && item.span.1 < extent.1 - AXIS_TOLERANCE_MM;
            let mut pairs: Vec<(&str, Value)> = vec![
                ("id", json!(format!("turned-profile-{number}-{}", item.id))),
                ("faces", json!(item.ids.clone())),
                ("approach", json!("side")),
                ("kind", json!("flat")),
                ("floor_mm", r4(item.distance)),
                ("cut_span", json!([r4(item.span.0), r4(item.span.1)])),
                ("normal", json!([num_f(py_round(item.normal.0, 6)), num_f(py_round(item.normal.1, 6))])),
            ];
            if closed {
                pairs.push(("max_tool_diameter", r4(item.span.1 - item.span.0)));
            }
            pairs.extend(vec![
                ("face_selector", json!(selector_of(&side))),
                ("depth", r4(radius - item.distance)),
                ("removed_area_mm2", r4(area)),
                ("volume_mm3", num_f(py_round(area * (item.span.1 - item.span.0), 3))),
                ("outline_mm", r4(chord)),
                ("length", r4(item.span.1 - item.span.0)),
            ]);
            found.push(merged(&record, pairs));
        }
    }
    for (number, item) in slots.iter().enumerate().map(|(i, item)| (i + 1, item)) {
        let side = match &item.cardinal {
            Some(side) => side.clone(),
            None => continue,
        };
        let (low_width, high_width) = (item.width[0], item.width[1]);
        let ((nu, nv), (tu, tv)) = (item.normal, item.along);
        let mut region = _clip(&_circle(item.radius, (0.0, 0.0)), (-nu, -nv), -item.distance);
        region = _clip(&_clip(&region, (-tu, -tv), -low_width), (tu, tv), high_width);
        let area = if region.len() >= 3 { _area(&region) } else { 0.0 };
        if area <= 1e-3 {
            continue;
        }
        let depth = item.radius - item.distance;
        let length = item.span.1 - item.span.0;
        let mut walls: Vec<String> = item.ids.clone();
        let mut round_ends: IndexSet<String> = IndexSet::new();
        for face in &faces {
            let normal = _unit(_vector(get(face, "outward_normal")).or_else(|| _vector(get(face, "normal"))));
            let (point, b) = (_vector(get(face, "center")), _box(face));
            let name = py_str(get(face, "id"));
            if get_str(face, "type") == Some("cylinder") && b.is_some() && !walls.contains(&name) {
                // Round axial end of the slot (a keyway cut by an end mill, PT-008592).
                let end = _round_slot_end(face, &b.unwrap(), index, &keys, item, &lateral, (low_width, high_width), axis);
                if let Some(end) = end {
                    walls.push(id_of(face)?);
                    round_ends.insert(end);
                }
                continue;
            }
            let (normal, point, b) = match (normal, point, b) {
                (Some(n), Some(p), Some(b)) if get_str(face, "type") == Some("plane") && !walls.contains(&name) => (n, p, b),
                _ => continue,
            };
            if normal[index].abs() <= 1e-3
                && (normal[kidx(keys[0])] * nu + normal[kidx(keys[1])] * nv).abs() <= 1e-3
                && bmin(&b, axis) >= item.span.0 - AXIS_TOLERANCE_MM
                && bmax(&b, axis) <= item.span.1 + AXIS_TOLERANCE_MM
            {
                let offset = tu * lateral(point).0 + tv * lateral(point).1;
                if py_min2((offset - low_width).abs(), (offset - high_width).abs()) <= AXIS_TOLERANCE_MM {
                    walls.push(id_of(face)?);
                }
            } else if normal[index].abs() >= 1.0 - 1e-3
                && py_min2((bmin(&b, axis) - item.span.0).abs(), (bmax(&b, axis) - item.span.1).abs()) <= AXIS_TOLERANCE_MM
                && (bmax(&b, axis) - bmin(&b, axis)).abs() <= AXIS_TOLERANCE_MM
            {
                // Closed axial end wall of the slot/keyway (#2218): sits inside the slot cross-section at an end.
                let corners = box_corners(&b, axis, &lateral);
                let w_proj: Vec<f64> = corners.iter().map(|(u, v)| tu * u + tv * v).collect();
                let n_proj: Vec<f64> = corners.iter().map(|(u, v)| nu * u + nv * v).collect();
                if py_min_f(w_proj.iter().copied())? >= low_width - AXIS_TOLERANCE_MM
                    && py_max_f(w_proj.iter().copied())? <= high_width + AXIS_TOLERANCE_MM
                    && py_min_f(n_proj.iter().copied())? >= item.distance - AXIS_TOLERANCE_MM
                    && py_max_f(n_proj.iter().copied())? <= item.radius + AXIS_TOLERANCE_MM
                {
                    walls.push(id_of(face)?);
                }
            }
        }
        let mut out = Dict::new();
        out.insert("id".into(), json!(format!("turned-slot-{number}-{}", item.id)));
        out.insert("kind".into(), json!("slot"));
        out.insert("faces".into(), json!(walls));
        out.insert("axis".into(), json!(axis));
        if !round_ends.is_empty() {
            let mut sorted: Vec<String> = round_ends.iter().cloned().collect();
            sorted.sort();
            out.insert("round_ends".into(), json!(sorted));
        }
        out.insert("centre".into(), centre_dict(&keys, origin));
        out.insert("span".into(), json!([r4(item.span.0), r4(item.span.1)]));
        out.insert("length".into(), r4(length));
        out.insert("turned_radius".into(), r4(item.radius));
        out.insert("width".into(), r4(high_width - low_width));
        out.insert("removed_area_mm2".into(), r4(area));
        out.insert("volume_mm3".into(), num_f(py_round(area * length, 3)));
        out.insert("outline_mm".into(), r4(high_width - low_width + 2.0 * depth));
        out.insert("section".into(), json!([]));
        out.insert("floor_mm".into(), r4(item.distance));
        out.insert("width_range".into(), json!([r4(low_width), r4(high_width)]));
        // A slot takes no end mill wider than the slot.
        out.insert("max_tool_diameter".into(), r4(high_width - low_width));
        out.insert("along".into(), json!([num_f(py_round(item.along.0, 6)), num_f(py_round(item.along.1, 6))]));
        out.insert("normal".into(), json!([num_f(py_round(item.normal.0, 6)), num_f(py_round(item.normal.1, 6))]));
        out.insert("approach".into(), json!("side"));
        out.insert("face_selector".into(), json!(selector_of(&side)));
        out.insert("depth".into(), r4(depth));
        found.push(Value::Object(out));
    }
    Ok(found)
}

// py: backend/app/services/turned_features.py::_round_slot_end @ 4ff0708ce5cb
pub fn _round_slot_end(
    face: &Value,
    b: &FBox,
    index: usize,
    keys: &[&str],
    item: &ProfileItem,
    lateral: &dyn Fn(V3) -> P2,
    width: (f64, f64),
    axis: &str,
) -> Option<String> {
    let direction = _unit(_cylinder_axis(face))?;
    if direction[index].abs() > 1e-3 {
        return None;
    }
    let ((nu, nv), (tu, tv)) = (item.normal, item.along);
    if ((direction[kidx(keys[0])] * nu + direction[kidx(keys[1])] * nv).abs() - 1.0).abs() > 1e-3 {
        return None;
    }
    let half = (width.1 - width.0) / 2.0;
    let corners = box_corners(b, axis, lateral);
    let w_proj: Vec<f64> = corners.iter().map(|(u, v)| tu * u + tv * v).collect();
    if (py_min_f(w_proj.iter().copied()).ok()? - width.0).abs() > AXIS_TOLERANCE_MM
        || (py_max_f(w_proj.iter().copied()).ok()? - width.1).abs() > AXIS_TOLERANCE_MM
    {
        return None;
    }
    if (bmax(b, axis) - bmin(b, axis) - half).abs() > AXIS_TOLERANCE_MM {
        return None;
    }
    if (bmax(b, axis) - item.span.1).abs() <= AXIS_TOLERANCE_MM {
        return Some("high".into());
    }
    if (bmin(b, axis) - item.span.0).abs() <= AXIS_TOLERANCE_MM {
        return Some("low".into());
    }
    None
}

// py: backend/app/services/turned_features.py::_lateral_points @ 00b98f0e921b
pub fn _lateral_points(face: &Value, axis: &str, keys: &[&str], origin: P2) -> ScResult<Vec<P2>> {
    let pi = std::f64::consts::PI;
    let index = [kidx(keys[0]), kidx(keys[1])];
    let mut points: Vec<P2> = Vec::new();
    for lp in items_if_list(get(face, "loops")) {
        if !is_dict(lp) {
            continue;
        }
        for point in as_list(get(lp, "points_3d")) {
            let items = as_list(point);
            if is_list(point) && items.len() == 3 {
                points.push((py_float(&items[index[0]])? - origin.0, py_float(&items[index[1]])? - origin.1));
            }
        }
    }
    if !points.is_empty() || get_str(face, "type") != Some("cylinder") {
        return Ok(points);
    }
    let geometry = analytic_geometry(face);
    let (origin_point, b) = (_vector(get(geometry, "axis_origin_mm")), _box(face));
    let radius = match float_or0(or(get(geometry, "radius_mm"), get(face, "radius"))) {
        Ok(radius) => radius,
        Err(_) => return Ok(Vec::new()),
    };
    let (origin_point, b) = match (origin_point, b) {
        (Some(p), Some(b)) if !(radius <= 0.0) => (p, b),
        _ => return Ok(Vec::new()),
    };
    let centre = (origin_point[index[0]] - origin.0, origin_point[index[1]] - origin.1);
    let mut found = Vec::new();
    for step in 0..64 {
        let angle = 2.0 * pi * step as f64 / 64.0;
        let (u, v) = (centre.0 + radius * angle.cos(), centre.1 + radius * angle.sin());
        if bmin(&b, keys[0]) - LUG_TOUCH_MM <= u + origin.0
            && u + origin.0 <= bmax(&b, keys[0]) + LUG_TOUCH_MM
            && bmin(&b, keys[1]) - LUG_TOUCH_MM <= v + origin.1
            && v + origin.1 <= bmax(&b, keys[1]) + LUG_TOUCH_MM
        {
            found.push((u, v));
        }
    }
    Ok(found)
}

/// shapely `geometry.buffer(distance)` with its defaults (16 segments, round caps and joins).
fn sbuffer(geometry: &shapely::Geometry, distance: f64) -> ScResult<shapely::Geometry> {
    geometry.buffer(distance, 16, shapely::Cap::Round, shapely::Join::Round, 5.0)
}

/// `MultiPoint(points).convex_hull`.
fn hull_of(points: &[P2]) -> ScResult<shapely::Geometry> {
    shapely::Geometry::multi_point(points)?.convex_hull()
}

/// One lug of `lug_pockets`.
struct Lug {
    faces: Vec<String>,
    hull: shapely::Geometry,
    span: (f64, f64),
}

// py: backend/app/services/turned_features.py::lug_pockets @ 9cbf929b396a
pub fn lug_pockets(analysis: &Value, axis: &str, centre: &Value, excluded: &IndexSet<String>) -> ScResult<Vec<Value>> {
    let pi = std::f64::consts::PI;
    let keys = lateral_keys(axis);
    let index = kidx(axis);
    let origin = (cen0(centre, keys[0])?, cen0(centre, keys[1])?);
    let empty = json!({});
    let features = if is_dict(get(analysis, "machining_features")) { get(analysis, "machining_features") } else { &empty };
    let faces: Vec<&Value> =
        items_if_list(get(analysis, "faces")).iter().filter(|face| is_dict(face) && _box(face).is_some()).collect();
    let mut by_id: IndexMap<String, &Value> = IndexMap::new();
    for face in &faces {
        by_id.insert(py_str(get(face, "id")), face);
    }
    let mut pockets: Vec<FBox> = Vec::new();
    for kind in ["pockets", "slots"] {
        for pocket in items_if_list(get(analysis, kind)).iter().chain(items_if_list(get(features, kind))) {
            if is_dict(pocket) {
                if let Some(b) = _pocket_volume(pocket, &faces) {
                    pockets.push(b);
                }
            }
        }
    }
    let face_values: Vec<Value> = faces.iter().map(|face| (*face).clone()).collect();
    let holes: Vec<Value> = as_list(get(analysis, "holes")).iter().chain(as_list(get(features, "holes"))).cloned().collect();
    let mut excluded: IndexSet<String> = excluded.clone();
    excluded.extend(crate::hole_floors::all_hole_floors(&face_values, &holes));
    excluded.extend(split_hole_floors(analysis)?);
    let mut points_of: IndexMap<String, Vec<P2>> = IndexMap::new();
    for face in &faces {
        points_of.insert(py_str(get(face, "id")), _lateral_points(face, axis, &keys, origin)?);
    }
    let axis_offset = |point: V3| py_hypot(point[kidx(keys[0])] - origin.0, point[kidx(keys[1])] - origin.1);

    let radius_of = |face: &Value| -> ScResult<f64> {
        let b = _box(face).unwrap();
        let geometry = analytic_geometry(face);
        let point = _vector(get(geometry, "axis_origin_mm"));
        let round_axis = str_in(get(face, "type"), &["cylinder", "cone", "sphere", "torus"])
            && matches!(point, Some(p) if axis_offset(p) <= AXIS_TOLERANCE_MM);
        let points = &points_of[&py_str(get(face, "id"))];
        if round_axis || points.is_empty() {
            return py_max_f(
                keys.iter()
                    .zip([origin.0, origin.1])
                    .map(|(key, shift)| py_max2((bmin(&b, key) - shift).abs(), (bmax(&b, key) - shift).abs())),
            );
        }
        py_max_f(points.iter().map(|(u, v)| py_hypot(*u, *v)))
    };

    // The side faces along the axis, beside it.
    let mut sides: Vec<String> = Vec::new();
    for face in &faces {
        let name = py_str(get(face, "id"));
        let b = _box(face).unwrap();
        if excluded.contains(&name) || pockets.iter().any(|pocket| _inside(&b, pocket)) || points_of[&name].len() < 2 {
            continue;
        }
        if get_str(face, "type") == Some("plane") {
            let normal = _unit(_vector(get(face, "outward_normal")).or_else(|| _vector(get(face, "normal"))));
            match normal {
                Some(n) if !(n[index].abs() > 1e-3) && !(float_or0(get(face, "area"))? < PROFILE_MIN_AREA_MM2) => {}
                _ => continue,
            }
        } else if get_str(face, "type") == Some("cylinder") {
            let geometry = analytic_geometry(face);
            let point = _vector(get(geometry, "axis_origin_mm"));
            if get_str(face, "material_side") != Some("external")
                || !_along(_cylinder_axis(face), axis)
                || point.map_or(true, |p| axis_offset(p) <= AXIS_TOLERANCE_MM)
            {
                continue;
            }
        } else {
            continue;
        }
        sides.push(name);
    }
    // The lugs: the side faces that touch, by the boxes of their points across the axis.
    let mut groups: Vec<(Vec<String>, Vec<[f64; 4]>)> = Vec::new();
    for name in &sides {
        let points = &points_of[name];
        let us: Vec<f64> = points.iter().map(|(u, _)| *u).collect();
        let vs: Vec<f64> = points.iter().map(|(_, v)| *v).collect();
        let b = [py_min_f(us.iter().copied())?, py_min_f(vs.iter().copied())?, py_max_f(us.iter().copied())?, py_max_f(vs.iter().copied())?];
        let touches = |group: &(Vec<String>, Vec<[f64; 4]>)| {
            group.1.iter().any(|other| {
                b[0] <= other[2] + LUG_TOUCH_MM
                    && other[0] <= b[2] + LUG_TOUCH_MM
                    && b[1] <= other[3] + LUG_TOUCH_MM
                    && other[1] <= b[3] + LUG_TOUCH_MM
            })
        };
        let mut merged_group = (vec![name.clone()], vec![b]);
        let mut kept = Vec::new();
        for group in groups.drain(..) {
            if touches(&group) {
                merged_group.0.extend(group.0);
                merged_group.1.extend(group.1);
            } else {
                kept.push(group);
            }
        }
        groups = kept;
        groups.push(merged_group);
    }
    let origin_point = shapely::Geometry::point(0.0, 0.0)?;
    let mut lugs: Vec<Lug> = Vec::new();
    for (names, _boxes) in &groups {
        let points: Vec<P2> = names.iter().flat_map(|name| points_of[name].iter().copied()).collect();
        let hull = hull_of(&points)?;
        if hull.geom_type() != "Polygon" || hull.area()? <= 1e-2 || sbuffer(&hull, AXIS_TOLERANCE_MM)?.contains(&origin_point)? {
            continue;
        }
        let middle = hull.centroid()?;
        let (mx, my) = (middle.x()?, middle.y()?);
        let mut outward = true;
        for name in names {
            let face = by_id[name];
            if get_str(face, "type") != Some("plane") {
                continue;
            }
            let normal = _unit(_vector(get(face, "outward_normal")).or_else(|| _vector(get(face, "normal"))))
                .ok_or_else(|| ScError::type_error("'NoneType' object is not subscriptable"))?;
            let face_points = &points_of[name];
            let count = face_points.len() as f64;
            let mid = (
                py_sum_f64(face_points.iter().map(|(u, _)| *u), 0.0) / count,
                py_sum_f64(face_points.iter().map(|(_, v)| *v), 0.0) / count,
            );
            let across = (normal[kidx(keys[0])], normal[kidx(keys[1])]);
            if across.0 * (mid.0 - mx) + across.1 * (mid.1 - my) <= 0.0 {
                outward = false;
                break;
            }
        }
        let exterior = shapely::Geometry::linear_ring(&hull.exterior_coords()?)?;
        let mut not_convex = false;
        if outward {
            for point in &points {
                if exterior.distance(&shapely::Geometry::point(point.0, point.1)?)? > LUG_TOUCH_MM {
                    not_convex = true;
                    break;
                }
            }
        }
        if !outward || not_convex {
            continue; // a pocket (its walls face into it) or a lug that is not convex: not this rule
        }
        let spans: Vec<FBox> = names.iter().map(|name| _box(by_id[name]).unwrap()).collect();
        let mut sorted_names = names.clone();
        sorted_names.sort();
        lugs.push(Lug {
            faces: sorted_names,
            hull,
            span: (py_min_f(spans.iter().map(|b| bmin(b, axis)))?, py_max_f(spans.iter().map(|b| bmax(b, axis)))?),
        });
    }
    if lugs.is_empty() {
        return Ok(Vec::new());
    }
    // One floor for all lugs of the same band.
    let mut bands: Vec<((f64, f64), Vec<&Lug>)> = Vec::new();
    for lug in &lugs {
        let key = (py_round(lug.span.0, 3), py_round(lug.span.1, 3));
        match bands.iter_mut().find(|(k, _)| k.0 == key.0 && k.1 == key.1) {
            Some(entry) => entry.1.push(lug),
            None => bands.push((key, vec![lug])),
        }
    }
    let mut turned: Vec<f64> = Vec::new();
    for face in &faces {
        if get_str(face, "type") == Some("cylinder")
            && get_str(face, "material_side") == Some("external")
            && _along(_cylinder_axis(face), axis)
            && radius_of(face)? > 0.0
        {
            let point = _vector(get(or(get(face, "analytic_geometry"), &empty), "axis_origin_mm"));
            if let Some(point) = point {
                if axis_offset(point) <= AXIS_TOLERANCE_MM {
                    turned.push(radius_of(face)?);
                }
            }
        }
    }
    let record_box = or(get(analysis, "bounding_box"), &empty);
    let middle_uv = (|| -> ScResult<(f64, f64)> {
        let read = |key: &str| -> ScResult<f64> {
            match as_dict(record_box).and_then(|map| map.get(key)) {
                Some(value) => py_float(value),
                None => Err(ScError::key_error(format!("'{key}'"))),
            }
        };
        Ok((
            (read(&format!("{}_min", keys[0]))? + read(&format!("{}_max", keys[0]))?) / 2.0,
            (read(&format!("{}_min", keys[1]))? + read(&format!("{}_max", keys[1]))?) / 2.0,
        ))
    })();
    let middle_uv = match middle_uv {
        Ok(value) => value,
        Err(error) if matches!(error, ScError::KeyError(_) | ScError::TypeError(_) | ScError::ValueError(_)) => {
            return Ok(Vec::new())
        }
        Err(error) => return Err(error),
    };
    let mut taken_ids: IndexSet<String> = IndexSet::new();
    for kind in ["pockets", "slots"] {
        for item in items_if_list(get(analysis, kind)).iter().chain(items_if_list(get(features, kind))) {
            if is_dict(item) {
                taken_ids.insert(py_str(get(item, "id")));
            }
        }
    }
    let mut found: Vec<Value> = Vec::new();
    for ((low, high), band) in &bands {
        let (low, high) = (*low, *high);
        let mut band_faces: Vec<String> = Vec::new();
        for lug in band {
            for name in &lug.faces {
                if !band_faces.contains(name) {
                    band_faces.push(name.clone());
                }
            }
        }
        let islands: Vec<&shapely::Geometry> = band.iter().map(|lug| &lug.hull).collect();
        let mut reach_values = Vec::new();
        for lug in band {
            for point in lug.hull.exterior_coords()? {
                reach_values.push(py_hypot(point.0, point.1));
            }
        }
        let reach = py_max_f(reach_values)?;
        let mut nearest_values = Vec::new();
        for lug in band {
            nearest_values.push(lug.hull.distance(&origin_point)?);
        }
        let nearest = py_min_f(nearest_values)?;
        let mut floor: Option<(f64, f64, f64, String)> = None;
        for (sign, level, top) in [(1.0f64, low, high), (-1.0, high, low)] {
            for face in &faces {
                let normal = _unit(_vector(get(face, "outward_normal")).or_else(|| _vector(get(face, "normal"))));
                let ring = &points_of[&py_str(get(face, "id"))];
                let normal = match normal {
                    Some(n)
                        if get_str(face, "type") == Some("plane")
                            && !((n[index] - sign).abs() > 1e-6)
                            && ring.len() >= 3
                            && !((bmin(&_box(face).unwrap(), axis) - level).abs() > AXIS_TOLERANCE_MM) =>
                    {
                        n
                    }
                    _ => continue,
                };
                let ring_hull = sbuffer(&hull_of(ring)?, LUG_TOUCH_MM)?;
                let mut all = true;
                for hull in &islands {
                    if !ring_hull.intersects(hull)? {
                        all = false;
                        break;
                    }
                }
                if all {
                    floor = Some((sign, level, top, py_str(get(face, "id"))));
                    break;
                }
            }
            if floor.is_some() {
                break;
            }
        }
        let (sign, level, top, floor_id) = match floor {
            Some(floor) => floor,
            None => continue,
        };
        // Beyond the floor toward the tool: the lug tops, else only the turned core inside the lugs.
        let (mut core, mut clash) = (0.0f64, false);
        for face in &faces {
            let (name, b) = (py_str(get(face, "id")), _box(face).unwrap());
            let beyond = if sign > 0.0 {
                bmax(&b, axis) > level + AXIS_TOLERANCE_MM
            } else {
                bmin(&b, axis) < level - AXIS_TOLERANCE_MM
            };
            if !beyond || band_faces.contains(&name) || name == floor_id {
                continue;
            }
            let ring = &points_of[&name];
            if get_str(face, "type") == Some("plane")
                && !ring.is_empty()
                && (bmax(&b, axis) - bmin(&b, axis)).abs() <= AXIS_TOLERANCE_MM
            {
                let ring_points = shapely::Geometry::multi_point(ring)?;
                let mut top_of_lug = false;
                for hull in &islands {
                    if sbuffer(hull, LUG_TOUCH_MM)?.contains(&ring_points)? {
                        top_of_lug = true;
                        break;
                    }
                }
                if top_of_lug {
                    continue; // the top of a lug
                }
            }
            let distance = radius_of(face)?;
            if distance >= nearest - AXIS_TOLERANCE_MM {
                clash = true;
                break;
            }
            core = py_max2(core, distance);
        }
        if clash || taken_ids.contains(&format!("pocket-{floor_id}")) {
            continue;
        }
        let step = 2.0 * pi / LUG_CIRCLE_POINTS as f64;
        let flat = |u: f64, v: f64| -> Value {
            json!([num_f(py_round(origin.0 + u - middle_uv.0, 4)), num_f(py_round(origin.1 + v - middle_uv.1, 4))])
        };
        let circle = |radius: f64, outside: bool| -> Vec<Value> {
            // An island circle has each chord outside its circle, a wall circle has each chord inside it.
            let radius = if outside { radius / (step / 2.0).cos() } else { radius };
            (0..LUG_CIRCLE_POINTS)
                .map(|item| flat(radius * (step * item as f64).cos(), radius * (step * item as f64).sin()))
                .collect()
        };
        let mut lug_shapes: Vec<Value> = Vec::new();
        for hull in &islands {
            let coords = hull.exterior_coords()?;
            let points: Vec<Value> = coords[..coords.len() - 1].iter().map(|(u, v)| flat(*u, *v)).collect();
            lug_shapes.push(json!({"type": "polygon", "points": points, "segments": []}));
        }
        let upper = axis.to_uppercase();
        let side = format!("{}{}", if sign > 0.0 { "+" } else { "-" }, upper);
        let selector = format!("{}{}", if sign > 0.0 { ">" } else { "<" }, upper);
        let mut sorted_band_faces = band_faces.clone();
        sorted_band_faces.sort();
        let lug_faces: Vec<Value> = band.iter().map(|lug| json!(lug.faces)).collect();

        let pocket = |name: String, outline: f64, island_shapes: Vec<Value>, note: &str| -> Value {
            let mut lateral_box = Dict::new();
            for (key, shift) in keys.iter().zip([origin.0, origin.1]) {
                for end in ["min", "max"] {
                    let value = shift + if end == "max" { outline } else { -outline };
                    lateral_box.insert(format!("{key}_{end}"), num_f(py_round(value, 4)));
                }
            }
            let mut bbox = lateral_box;
            bbox.insert(format!("{axis}_min"), num_f(level));
            bbox.insert(format!("{axis}_max"), num_f(level));
            let mut center = Dict::new();
            center.insert(axis.to_string(), num_f(level));
            center.insert(keys[0].to_string(), num_f(origin.0));
            center.insert(keys[1].to_string(), num_f(origin.1));
            json!({
                "id": name, "type": "pocket", "source_region_id": floor_id, "side": side, "face_selector": selector,
                "length": num_f(py_round(2.0 * outline, 4)), "width": num_f(py_round(2.0 * outline, 4)),
                "depth": num_f(py_round((top - level).abs(), 4)),
                "floor_coordinate_mm": num_f(level),
                "center": Value::Object(center),
                "bbox": Value::Object(bbox),
                "profile": {"type": "polygon", "points": circle(outline, false), "segments": []}, "islands": island_shapes,
                "confidence": "inferred", "coverage_note": note,
                "boundary_check": {"status": "enclosed", "method": "turned_lugs_v1", "wall_face_ids": sorted_band_faces,
                                   "mouth_coordinate_mm": num_f(top)},
                "turned_lugs": {"core_radius_mm": num_f(py_round(core, 4)), "outline_radius_mm": num_f(py_round(outline, 4)),
                                "lugs": lug_faces},
            })
        };
        // Outside the lugs: the ring round the lugs and between them, with a wall far enough out for a large end mill.
        let mut reach_and_turned = vec![reach];
        reach_and_turned.extend(turned.iter().copied());
        let outline = py_max2(py_max_f(reach_and_turned)? + LUG_OUTLINE_CLEARANCE_MM, reach + LUG_TOOL_ROOM_MM);
        let mut outer_islands = lug_shapes.clone();
        outer_islands.push(json!({"type": "polygon", "segments": [], "points": circle(nearest, true)}));
        found.push(pocket(
            format!("pocket-{floor_id}"),
            outline,
            outer_islands,
            "The lugs on the end face are islands in a pocket round them, cut from that end after turning.",
        ));
        if nearest - core > AXIS_TOLERANCE_MM {
            // Inside the lugs: the groove between the turned core and the lugs, with a small end mill.
            let mut inner_islands = lug_shapes.clone();
            if core > 0.0 {
                inner_islands.push(json!({"type": "polygon", "segments": [], "points": circle(core, true)}));
            }
            let inner = pocket(
                format!("pocket-{floor_id}-core"),
                nearest + LUG_CORE_OVERLAP_MM,
                inner_islands,
                "The groove between the turned core and the lugs on the end face, cut from that end after turning.",
            );
            found.push(merged(
                &inner,
                vec![
                    ("reach_top_mm", num_f(top)),
                    ("rest_from_diameter", num_f(py_round(2.0 * (nearest + LUG_CORE_OVERLAP_MM - core), 4))),
                ],
            ));
        }
    }
    Ok(found)
}

// py: backend/app/services/turned_features.py::geometry_without_turned @ 587e2d8f1370
/// Python default: `prefer=None`. Returns (document, turning axis, removed names).
pub fn geometry_without_turned(
    geometry: &Value,
    node_id: Option<&str>,
    prefer: Option<&str>,
) -> ScResult<(Value, Option<(String, Value)>, Vec<String>)> {
    use crate::machining_frame::{current_frame, FRAME_KEY};
    use crate::machining_source_analysis::{_analysis_digest, current_part_analysis, PART_RECORDS};
    let record = match current_part_analysis(geometry, node_id, None, None)?.map(std::borrow::Cow::into_owned) {
        Some(record) => record,
        None => return Ok((geometry.clone(), None, Vec::new())),
    };
    let framed = current_frame(&record)?;
    let source = match &framed {
        Some(framed) => get(framed, "analysis").clone(),
        None => get(&record, "analysis").clone(),
    };
    let mut found = turning_axis(&source, prefer)?;
    if found.is_none() && prefer.is_some() {
        found = turning_axis(&source, None)?;
    }
    let (axis, centre) = match &found {
        Some(found) => found.clone(),
        None => return Ok((geometry.clone(), None, Vec::new())),
    };
    let (analysis, mut removed) = without_turned(&source, &axis, &centre);
    let empty = json!({});
    let features = if is_dict(get(&source, "machining_features")) { get(&source, "machining_features") } else { &empty };
    let bores: Vec<Value> = ["holes", "top_holes"]
        .iter()
        .flat_map(|bucket| as_list(get(&source, bucket)).iter().chain(as_list(get(features, bucket))))
        .filter(|item| on_axis(item, &axis, &centre))
        .cloned()
        .collect();
    let keyways = bore_keyways(&analysis, &axis, &centre, &bores)?;
    let (mut analysis, keyway_names) = without_keyways(&analysis, &keyways);
    removed.extend(keyway_names.iter().cloned());
    if let Some(b) = analytic_box(&analysis) {
        analysis = merged(&analysis, vec![("bounding_box", b)]);
        removed.push("bounding_box:analytic_faces".into());
    }
    let mut keyway_faces: IndexSet<String> = keyway_names
        .iter()
        .filter(|name| name.starts_with("faces:"))
        .map(|name| name.splitn(2, ':').nth(1).unwrap_or("").to_string())
        .collect();
    let lugs = lug_pockets(&analysis, &axis, &centre, &keyway_faces)?;
    if !lugs.is_empty() {
        let features = if is_dict(get(&analysis, "machining_features")) { get(&analysis, "machining_features").clone() } else { json!({}) };
        let mut pockets: Vec<Value> = as_list(get(&analysis, "pockets")).to_vec();
        pockets.extend(lugs.iter().cloned());
        let mut feature_pockets: Vec<Value> = as_list(get(&features, "pockets")).to_vec();
        feature_pockets.extend(lugs.iter().cloned());
        let features = merged(&features, vec![("pockets", Value::Array(feature_pockets))]);
        analysis = merged(&analysis, vec![("pockets", Value::Array(pockets)), ("machining_features", features)]);
        removed.extend(lugs.iter().map(|pocket| format!("lugs:{}", py_str(get(pocket, "id")))));
        for pocket in &lugs {
            for face in as_list(get_path(pocket, &["boundary_check", "wall_face_ids"])) {
                keyway_faces.insert(py_str(face));
            }
        }
    }
    let flats = side_flats(&analysis, &axis, &centre, &keyway_faces)?;
    if !flats.is_empty() {
        analysis = merged(&analysis, vec![(SIDE_FLATS, Value::Array(flats.clone()))]);
        removed.extend(flats.iter().map(|flat| format!("flats:{}{}", py_str(get(flat, "id")), py_str(get(flat, "face")))));
    }
    let profiles = turned_profiles(&analysis, &axis, &centre, &keyway_faces)?;
    if !profiles.is_empty() {
        analysis = merged(&analysis, vec![(PROFILES, Value::Array(profiles.clone()))]);
        removed.extend(profiles.iter().map(|profile| format!("profile:{}", py_str(get(profile, "id")))));
    }
    if removed.is_empty() {
        return Ok((geometry.clone(), found, Vec::new()));
    }
    let mut records = as_dict(get(geometry, PART_RECORDS)).cloned().unwrap_or_default();
    let key = records
        .iter()
        .find(|(_, value)| crate::part_record_store::same_record(value, &record))
        .map(|(name, _)| name.clone())
        .ok_or_else(|| ScError::Custom { kind: "StopIteration".into(), message: String::new() })?;
    let digest = _analysis_digest(&analysis, None)?;
    let updated = match &framed {
        Some(framed) => {
            let frame = merged(framed, vec![("analysis", analysis.clone()), ("analysis_sha256", json!(digest))]);
            merged(&record, vec![(FRAME_KEY, frame)])
        }
        None => merged(&record, vec![("analysis", analysis.clone()), ("analysis_sha256", json!(digest))]),
    };
    records.insert(key, updated);
    Ok((merged(geometry, vec![(PART_RECORDS, Value::Object(records))]), found, removed))
}
