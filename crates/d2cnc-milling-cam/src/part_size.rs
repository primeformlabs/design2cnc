//! 1:1 Rust port of `backend/app/services/part_size.py` (257 lines, 10 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! The size of each part as the customer reads it: the sides of its smallest box (QA 2026-10-22).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::oriented_box::oriented_box;
use crate::shared::prelude::*;
use crate::turned_features::{analytic_box, on_axis, turning_axis};

pub const SIZES_KEY: &str = "part_sizes";
pub const SCHEMA: i64 = 3;
pub const SMALLER_SHARE: f64 = 0.98;
pub const COVER_TOLERANCE_MM: f64 = 0.05;
pub const COVER_TOLERANCE_SHARE: f64 = 0.005;
pub const MAX_DIRECTIONS: usize = 24;
pub const SAME_DIRECTION: f64 = 1.0 - 1e-6;

/// (points, directions) of `face_cloud`.
pub type FaceCloud = (Vec<[f64; 3]>, Vec<[f64; 3]>);

// py: backend/app/services/part_size.py::_number @ d4d9fe37d859
pub fn _number(value: &Value) -> Option<f64> {
    let number = py_float(value).ok()?;
    if number.is_finite() {
        Some(number)
    } else {
        None
    }
}

// py: backend/app/services/part_size.py::_axis_sides @ 6b45ff32930c
pub fn _axis_sides(b: &Value) -> Option<Vec<f64>> {
    if !is_dict(b) {
        return None;
    }
    let mut sides: Vec<Option<f64>> = ["width", "height", "depth"].iter().map(|key| _number(get(b, key))).collect();
    if sides.iter().any(Option::is_none) {
        sides = ["x", "y", "z"]
            .iter()
            .map(|axis| {
                match (_number(get(b, &format!("{axis}_min"))), _number(get(b, &format!("{axis}_max")))) {
                    (Some(low), Some(high)) => Some(high - low),
                    _ => None,
                }
            })
            .collect();
    }
    if sides.iter().any(|side| side.map_or(true, |s| s <= 0.0)) {
        return None;
    }
    Some(sides.into_iter().map(Option::unwrap).collect())
}

// py: backend/app/services/part_size.py::_close @ 1eb666d88b39
pub fn _close(value: f64, target: f64) -> bool {
    (value - target).abs() <= py_max2(COVER_TOLERANCE_MM, COVER_TOLERANCE_SHARE * target)
}

// py: backend/app/services/part_size.py::_across_axis @ 1291869985cf
pub fn _across_axis(analysis: &Value, axis: &str, b: &Value) -> Value {
    let lateral: Vec<&str> = ["x", "y", "z"].into_iter().filter(|key| *key != axis).collect();
    let mut low: IndexMap<&str, f64> = lateral.iter().map(|key| (*key, f64::INFINITY)).collect();
    let mut high: IndexMap<&str, f64> = lateral.iter().map(|key| (*key, f64::NEG_INFINITY)).collect();
    let mut reach = |key: &str, start: Option<f64>, end: Option<f64>| {
        if let (Some(start), Some(end)) = (start, end) {
            let (l, h) = (low[key], high[key]);
            low.insert(lateral.iter().find(|k| **k == key).copied().unwrap(), py_min2(l, start));
            high.insert(lateral.iter().find(|k| **k == key).copied().unwrap(), py_max2(h, end));
        }
    };
    for face in items_if_list(get(analysis, "faces")) {
        if !is_dict(face) {
            continue;
        }
        let kind = get(face, "type");
        if kind.as_str() == Some("plane") {
            for lp in items_if_list(get(face, "loops")) {
                let points = if is_dict(lp) { get(lp, "points_3d") } else { &NONE };
                for point in as_list(points) {
                    let items = as_list(point);
                    if is_list(point) && items.len() == 3 {
                        for key in &lateral {
                            let value = _number(&items[crate::turned_features::kidx(key)]);
                            reach(key, value, value);
                        }
                    }
                }
            }
        } else if kind.as_str() == Some("cylinder")
            && get_str(face, "material_side") == Some("external")
            && get_str(face, "axis_name") == Some(axis)
        {
            let empty = json!({});
            let centre = if is_dict(get(face, "center")) { get(face, "center") } else { &empty };
            let radius = or_num(_number(get(face, "diameter")), Some(0.0)).unwrap() / 2.0;
            for key in &lateral {
                let middle = _number(get(centre, key));
                if let Some(middle) = middle {
                    if radius > 0.0 {
                        reach(key, Some(middle - radius), Some(middle + radius));
                    }
                }
            }
        } else if str_in(kind, &["sphere", "torus"]) && is_dict(get(face, "bbox")) {
            for key in &lateral {
                let bbox = get(face, "bbox");
                reach(key, _number(get(bbox, &format!("{key}_min"))), _number(get(bbox, &format!("{key}_max"))));
            }
        }
    }
    let mut limited = as_dict(b).cloned().unwrap_or_default();
    let result = (|| -> ScResult<()> {
        let read = |map: &Dict, key: &str| -> ScResult<f64> {
            match map.get(key) {
                Some(value) => py_float(value),
                None => Err(ScError::key_error(format!("'{key}'"))),
            }
        };
        let original = as_dict(b).cloned().unwrap_or_default();
        for key in &lateral {
            if low[key] < high[key] {
                let start = py_max2(low[key], read(&original, &format!("{key}_min"))?);
                limited.insert(format!("{key}_min"), num_f(start));
                let end = py_min2(high[key], read(&original, &format!("{key}_max"))?);
                limited.insert(format!("{key}_max"), num_f(end));
            }
        }
        let mut sizes = Vec::new();
        for (name, key) in [("width", "x"), ("height", "y"), ("depth", "z")] {
            sizes.push((name, read(&limited, &format!("{key}_max"))? - read(&limited, &format!("{key}_min"))?));
        }
        for (name, size) in sizes {
            limited.insert(name.to_string(), num_f(size));
        }
        Ok(())
    })();
    match result {
        Ok(()) => Value::Object(limited),
        Err(_) => b.clone(),
    }
}

// py: backend/app/services/part_size.py::_turned @ 7f205baf4ac4
/// (turning axis, its lateral centre, the part's box) of a turned part.
pub fn _turned(analysis: &Value) -> ScResult<Option<(String, Value, Value)>> {
    let found = turning_axis(analysis, None)?;
    let b = match analytic_box(analysis) {
        Some(b) => b,
        None => get(analysis, "bounding_box").clone(),
    };
    let (axis, centre) = match found {
        Some(found) if _axis_sides(&b).is_some() => found,
        _ => return Ok(None),
    };
    let b = _across_axis(analysis, &axis, &b);
    let centred = (|| -> ScResult<bool> {
        let read = |key: &str| -> ScResult<f64> {
            match as_dict(&b).and_then(|map| map.get(key)) {
                Some(value) => py_float(value),
                None => Err(ScError::key_error(format!("'{key}'"))),
            }
        };
        for (key, value) in as_dict(&centre).into_iter().flatten() {
            let value = py_float(value)?;
            let (low, high) = (read(&format!("{key}_min"))?, read(&format!("{key}_max"))?);
            if !(((low + high) / 2.0 - value).abs()
                <= py_max2(COVER_TOLERANCE_MM, COVER_TOLERANCE_SHARE * (high - low)))
            {
                return Ok(false);
            }
        }
        Ok(true)
    })();
    let centred = match centred {
        Ok(centred) => centred,
        Err(error) if matches!(error, ScError::KeyError(_) | ScError::TypeError(_) | ScError::ValueError(_)) => {
            return Ok(None)
        }
        Err(error) => return Err(error),
    };
    Ok(if centred && _axis_sides(&b).is_some() { Some((axis, centre, b)) } else { None })
}

// py: backend/app/services/part_size.py::round_size @ 7b851dc2b322
pub fn round_size(analysis: &Value) -> ScResult<Option<Value>> {
    if !is_dict(analysis) {
        return Ok(None);
    }
    let (axis, centre, b) = match _turned(analysis)? {
        Some(turned) => turned,
        None => return Ok(None),
    };
    let diameters: Vec<f64> = as_list(get(analysis, "excluded_hole_candidates"))
        .iter()
        .filter(|item| {
            is_dict(item)
                && get_str(item, "material_side") == Some("external")
                && or_num(_number(get(item, "angular_span_deg")), Some(0.0)).unwrap() >= 359.0
                && on_axis(item, &axis, &centre)
        })
        .map(|item| or_num(_number(get(item, "diameter")), Some(0.0)).unwrap())
        .collect();
    let diameter = diameters.iter().copied().fold(None, |best: Option<f64>, d| Some(best.map_or(d, |b| py_max2(b, d)))).unwrap_or(0.0);
    let sides: IndexMap<&str, f64> = ["x", "y", "z"].into_iter().zip(_axis_sides(&b).unwrap_or_default()).collect();
    let side = |key: &str| -> ScResult<f64> { sides.get(key).copied().ok_or_else(|| ScError::key_error(format!("'{key}'"))) };
    if diameter <= 0.0 {
        return Ok(None);
    }
    for key in ["x", "y", "z"] {
        if key != axis && !_close(side(key)?, diameter) {
            return Ok(None);
        }
    }
    Ok(Some(json!({"diameter": num_f(py_round(diameter, 3)), "length": num_f(py_round(side(&axis)?, 3))})))
}

fn rounded_desc(values: &[f64]) -> Vec<f64> {
    py_sorted_by_key(values.iter().copied(), |side| PyFloat(*side), true).into_iter().map(|side| py_round(side, 3)).collect()
}

// py: backend/app/services/part_size.py::oriented_part_sides @ 122ce081ad19
pub fn oriented_part_sides(analysis: &Value) -> ScResult<Option<Vec<f64>>> {
    if !is_dict(analysis) {
        return Ok(None);
    }
    let turned = _turned(analysis)?;
    let axis_sides = match &turned {
        Some(turned) => _axis_sides(&turned.2),
        None => _axis_sides(get(analysis, "bounding_box")),
    };
    let axis_sides = match axis_sides {
        Some(sides) => sides,
        None => return Ok(None),
    };
    let fallback = if turned.is_some() { Some(rounded_desc(&axis_sides)) } else { None };
    let (points, directions) = match face_cloud(analysis, &axis_sides)? {
        Some(cloud) => cloud,
        None => return Ok(fallback),
    };
    let sides = oriented_box(&points, &directions);
    let axis_sorted = py_sorted_by_key(axis_sides.iter().copied(), |side| PyFloat(*side), true);
    let product = 1.0 * axis_sorted[0] * axis_sorted[1] * axis_sorted[2];
    match sides {
        Some(sides) if !sides.is_empty() && !(sides[0] * sides[1] * sides[2] >= SMALLER_SHARE * product) => {
            Ok(Some(sides.iter().map(|side| py_round(*side, 3)).collect()))
        }
        _ => Ok(Some(axis_sorted.iter().map(|side| py_round(*side, 3)).collect())),
    }
}

// py: backend/app/services/part_size.py::face_cloud @ b77dbf193260
pub fn face_cloud(analysis: &Value, axis_sides: &[f64]) -> ScResult<Option<FaceCloud>> {
    let mut points: Vec<[f64; 3]> = Vec::new();
    let mut planes: Vec<(f64, [f64; 3])> = Vec::new();
    for face in items_if_list(get(analysis, "faces")) {
        if !is_dict(face) || get_str(face, "type") != Some("plane") {
            continue;
        }
        let loops: Vec<&Value> = items_if_list(get(face, "loops")).iter().filter(|lp| is_dict(lp)).collect();
        // The outer loop holds the face's inner loops: it alone reaches the hull of the face.
        let mut outer: Option<&Value> = None;
        let mut best = 0.0;
        for lp in &loops {
            let area = or_num(_number(get(lp, "area")), Some(0.0)).unwrap();
            if outer.is_none() || area > best {
                outer = Some(lp);
                best = area;
            }
        }
        if let Some(outer) = outer {
            for point in as_list(get(outer, "points_3d")) {
                let items = as_list(point);
                if is_list(point) && items.len() == 3 {
                    points.push([py_float(&items[0])?, py_float(&items[1])?, py_float(&items[2])?]);
                }
            }
        }
        let empty = json!({});
        let normal = if is_dict(get(face, "normal")) { get(face, "normal") } else { &empty };
        let vector = [
            or_num(_number(get(normal, "x")), Some(0.0)).unwrap(),
            or_num(_number(get(normal, "y")), Some(0.0)).unwrap(),
            or_num(_number(get(normal, "z")), Some(0.0)).unwrap(),
        ];
        if vector.iter().any(|value| *value != 0.0) {
            planes.push((or_num(_number(get(face, "area")), Some(0.0)).unwrap(), vector));
        }
    }
    if points.len() < 4 {
        return Ok(None);
    }
    // The face loops must reach every side of the part: a part with a curved side has no box here.
    let spans: Vec<f64> = (0..3)
        .map(|axis| {
            let high = points[1..].iter().fold(points[0][axis], |acc, p| py_max2(acc, p[axis]));
            let low = points[1..].iter().fold(points[0][axis], |acc, p| py_min2(acc, p[axis]));
            high - low
        })
        .collect();
    if !spans.iter().zip(axis_sides).all(|(span, side)| _close(*span, *side)) {
        return Ok(None);
    }
    let mut groups: Vec<(f64, [f64; 3])> = Vec::new();
    for (area, vector) in planes {
        let size = py_sum_f64(vector.iter().map(|value| value * value), 0.0).sqrt();
        let unit = [vector[0] / size, vector[1] / size, vector[2] / size];
        let group = groups.iter_mut().find(|item| {
            py_sum_f64(unit.iter().zip(item.1.iter()).map(|(a, b)| a * b), 0.0).abs() >= SAME_DIRECTION
        });
        match group {
            Some(group) => group.0 += area,
            None => groups.push((area, unit)),
        }
    }
    let ordered = py_sorted_by_key(groups, |item| PyFloat(-item.0), false);
    Ok(Some((points, ordered.into_iter().take(MAX_DIRECTIONS).map(|(_, vector)| vector).collect())))
}

// py: backend/app/services/part_size.py::with_missing_part_sizes @ 7a78a09cac2d
pub fn with_missing_part_sizes(geometry: &Value) -> ScResult<Value> {
    let sha = get(geometry, "step_sha256");
    let empty = json!({});
    let current = if is_dict(get(geometry, SIZES_KEY)) { get(geometry, SIZES_KEY) } else { &empty };
    let known: IndexSet<String> = if py_eq(get(current, "source_sha256"), sha) && py_eq(get(current, "schema"), &json!(SCHEMA)) {
        as_dict(get(current, "parts")).map(|parts| parts.keys().cloned().collect()).unwrap_or_default()
    } else {
        IndexSet::new()
    };
    let single = !crate::step_sorter_parts::is_multi_part(geometry);
    let mut geometry = geometry.clone();
    for key in crate::machining_source_analysis::part_keys(&geometry) {
        let record = crate::machining_source_analysis::current_part_analysis(&geometry, Some(&key), None, None)?
            .map(std::borrow::Cow::into_owned);
        if let Some(record) = record {
            if !known.contains(&py_str(get(&record, "node_id"))) {
                geometry = with_part_size(&geometry, &record, single);
            }
        }
    }
    Ok(geometry)
}

// py: backend/app/services/part_size.py::with_part_size @ 390cd8341ca8
pub fn with_part_size(geometry: &Value, record: &Value, single: bool) -> Value {
    let sha = get(geometry, "step_sha256").clone();
    let empty = json!({});
    let current = if is_dict(get(geometry, SIZES_KEY)) { get(geometry, SIZES_KEY) } else { &empty };
    let same = py_eq(get(current, "source_sha256"), &sha) && py_eq(get(current, "schema"), &json!(SCHEMA));
    let mut parts = if same { as_dict(get(current, "parts")).cloned().unwrap_or_default() } else { Dict::new() };
    let mut rounds = if same { as_dict(get(current, "round")).cloned().unwrap_or_default() } else { Dict::new() };
    // A size must never stop the part record from being stored.
    let attempt = (|| -> ScResult<(Option<Vec<f64>>, Option<Value>)> {
        let sides = oriented_part_sides(get(record, "analysis"))?;
        let circle = if sides.as_ref().map_or(false, |s| !s.is_empty()) { round_size(get(record, "analysis"))? } else { None };
        Ok((sides, circle))
    })();
    let (sides, circle) = attempt.unwrap_or((None, None));
    let key = py_str(get(record, "node_id"));
    match sides {
        Some(sides) if !sides.is_empty() => {
            parts.insert(key.clone(), json!(sides.iter().map(|s| num_f(*s)).collect::<Vec<_>>()));
        }
        _ => {
            parts.shift_remove(&key);
        }
    }
    match circle {
        Some(circle) if truthy(&circle) => {
            rounds.insert(key.clone(), circle);
        }
        _ => {
            rounds.shift_remove(&key);
        }
    }
    let mut out = as_dict(geometry).cloned().unwrap_or_default();
    out.insert(
        SIZES_KEY.to_string(),
        json!({"schema": SCHEMA, "source_sha256": sha, "single": single, "parts": Value::Object(parts),
               "round": Value::Object(rounds)}),
    );
    Value::Object(out)
}
