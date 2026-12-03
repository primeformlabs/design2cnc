//! 1:1 Rust port of `backend/app/services/sheet_feature_classification.py` (151 lines, 4 functions in the scope:
//! partial lines). Reference: Python as merged into claude/rust-modules. Keep the Python function names and their
//! order. Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! Port notes:
//! - `other is not face` (object identity) is `std::ptr::eq`: the face is an item of `faces` in every caller.
//! - `_coaxial_overlap` raises an IndexError (outside its `try`) when an axial range has fewer than two values, as
//!   Python does; so `closed_cylinder_faces` and `classify_cylindrical_hole_candidates` return `ScResult`.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;

pub const FULL_CYLINDER_MIN_SPAN_DEG: f64 = 330.0;

// py: backend/app/services/sheet_feature_classification.py::_number @ 0e517b90004b
/// `float(value)`, None for None and for a value that `float` does not take.
pub fn _number(value: &Value) -> Option<f64> {
    // py-suspect-ok
    if value.is_null() {
        return None;
    }
    py_float(value).ok()
}

/// `a[key]` of `first.get("analytic_geometry") or {}`: a KeyError or a TypeError is None.
fn floats_of(a: &Value, key: &str) -> Option<Vec<f64>> {
    let items = match as_dict(a).and_then(|map| map.get(key))? {
        Value::Array(items) => items,
        // A string iterates its characters: `float` of each one-character text.
        Value::String(text) => {
            return text.chars().map(|ch| py_float(&Value::String(ch.to_string())).ok()).collect();
        }
        // A dict iterates its keys.
        Value::Object(map) => return map.keys().map(|name| py_float(&Value::String(name.clone())).ok()).collect(),
        _ => return None,
    };
    items.iter().map(|value| py_float(value).ok()).collect()
}

// py: backend/app/services/sheet_feature_classification.py::_coaxial_overlap @ 8b29dbcb2754
/// Both faces lie on one cylinder: same radius, same axis line, and overlapping axial ranges.
pub fn _coaxial_overlap(first: &Value, second: &Value) -> ScResult<bool> {
    let geometry = |face: &Value| -> Value {
        let value = get(face, "analytic_geometry");
        if truthy(value) {
            value.clone()
        } else {
            json!({})
        }
    };
    let (a, b) = (geometry(first), geometry(second));
    let radius = |g: &Value| -> Option<f64> { as_dict(g).and_then(|map| map.get("radius_mm")).and_then(|v| py_float(v).ok()) };
    let parsed = (|| -> Option<_> {
        let radius_a = radius(&a)?;
        let radius_b = radius(&b)?;
        let direction = floats_of(&a, "axis_direction")?;
        let other_direction = floats_of(&b, "axis_direction")?;
        let origin = floats_of(&a, "axis_origin_mm")?;
        let other_origin = floats_of(&b, "axis_origin_mm")?;
        let range_a = py_sorted_by_key(floats_of(&a, "axial_range_mm")?, |v| PyFloat(*v), false);
        let range_b = py_sorted_by_key(floats_of(&b, "axial_range_mm")?, |v| PyFloat(*v), false);
        Some((radius_a, radius_b, direction, other_direction, origin, other_origin, range_a, range_b))
    })();
    let Some((radius_a, radius_b, direction, other_direction, origin, other_origin, range_a, range_b)) = parsed else {
        return Ok(false);
    };
    if (radius_a - radius_b).abs() > 0.01 || direction.len() != 3 || other_direction.len() != 3 {
        return Ok(false);
    }
    let dot: f64 = direction.iter().zip(other_direction.iter()).fold(0.0, |sum, (x, y)| sum + x * y);
    if dot.abs() < 0.999 {
        return Ok(false);
    }
    let offset: Vec<f64> = other_origin.iter().zip(origin.iter()).map(|(other, own)| other - own).collect();
    let along: f64 = offset.iter().zip(direction.iter()).fold(0.0, |sum, (x, y)| sum + x * y);
    let off_axis: f64 = offset
        .iter()
        .zip(direction.iter())
        .fold(0.0, |sum, (value, axis)| {
            let d = value - along * axis;
            sum + d * d
        });
    if off_axis > 0.01 * 0.01 {
        return Ok(false);
    }
    let index = |range: &[f64], at: usize| -> ScResult<f64> {
        range.get(at).copied().ok_or_else(|| ScError::index_error("list index out of range"))
    };
    let (a0, a1, b0, b1) = (index(&range_a, 0)?, index(&range_a, 1)?, index(&range_b, 0)?, index(&range_b, 1)?);
    let overlap = py_min2(a1, b1) - py_max2(a0, b0);
    Ok(overlap >= 0.5 * py_min2(a1 - a0, b1 - b0) - 0.01)
}

// py: backend/app/services/sheet_feature_classification.py::closed_cylinder_faces @ 8846120048db
/// The internal faces that close one full bore with `face`, or None.
///
/// A STEP writer stores a full bore as two (or more) partial cylinder faces, for example two 180° halves. One half
/// alone is not a hole and not a groove (PT-000796, #563). `face` None is `Value::Null`.
pub fn closed_cylinder_faces(face: &Value, faces: &[Value]) -> ScResult<Option<Vec<Value>>> {
    if !truthy(face) || get_str(face, "type") != Some("cylinder") || get_str(face, "material_side") != Some("internal") {
        return Ok(None);
    }
    let mut members: Vec<Value> = vec![face.clone()];
    for other in faces {
        if std::ptr::eq(other, face)
            || !is_dict(other)
            || get_str(other, "type") != Some("cylinder")
            || get_str(other, "material_side") != Some("internal")
            || py_eq(get(other, "id"), get(face, "id"))
        {
            continue;
        }
        if _coaxial_overlap(face, other)? {
            members.push(other.clone());
        }
    }
    let span = members.iter().fold(0.0, |sum, item| sum + _number(get(item, "angular_span_deg")).unwrap_or(0.0));
    Ok(if members.len() > 1 && span >= FULL_CYLINDER_MIN_SPAN_DEG { Some(members) } else { None })
}

/// `{**base, key: value, ...}`: an existing key keeps its place, a new key goes at the end.
fn with_keys(base: &Value, extra: Vec<(&str, Value)>) -> Value {
    let mut out = as_dict(base).cloned().unwrap_or_default();
    for (key, value) in extra {
        out.insert(key.to_string(), value);
    }
    Value::Object(out)
}

/// `sorted(float(value) for value in item["analytic_geometry"]["axial_range_mm"])`.
fn axial_range(item: &Value) -> ScResult<Vec<f64>> {
    let key = |value: &Value, name: &str| -> ScResult<Value> {
        match value {
            Value::Object(map) => map.get(name).cloned().ok_or_else(|| ScError::key_error(py_repr(&json!(name)))),
            _ => Err(ScError::type_error("'NoneType' object is not subscriptable")),
        }
    };
    let range = key(&key(item, "analytic_geometry")?, "axial_range_mm")?;
    let values: Vec<f64> = match &range {
        Value::Array(items) => items.iter().map(py_float).collect::<ScResult<_>>()?,
        _ => return Err(ScError::type_error("object is not iterable")),
    };
    Ok(py_sorted_by_key(values, |v| PyFloat(*v), false))
}

// py: backend/app/services/sheet_feature_classification.py::classify_cylindrical_hole_candidates @ 8d8559c61533
/// Separate closed cylindrical cut features from bends and edge rounds.
///
/// The legacy STEP parser called every cylindrical face a hole. A sheet-metal bend, fillet, corner relief, and a
/// drilled bore can therefore arrive in the same `geometry.holes` list. The B-Rep face span and oriented normal are
/// stable topology evidence that downstream route/replay code can share.
///
/// Candidates without matching B-Rep face evidence are retained for ordinary feature review, but are marked
/// unverified and cannot prove a final replay. `faces`: Python default None (an empty list).
pub fn classify_cylindrical_hole_candidates(holes: &[Value], faces: &[Value]) -> ScResult<Value> {
    let mut face_by_id: IndexMap<String, &Value> = IndexMap::new();
    for face in faces {
        if is_dict(face) && truthy(get(face, "id")) {
            face_by_id.insert(py_str(get(face, "id")), face);
        }
    }
    let mut accepted: Vec<Value> = Vec::new();
    let mut excluded: Vec<Value> = Vec::new();
    let mut unverified: Vec<Value> = Vec::new();

    for (index, candidate) in holes.iter().enumerate().map(|(i, c)| (i + 1, c)) {
        if !is_dict(candidate) {
            continue;
        }
        let mut candidate = candidate.clone();
        let raw_face_id = {
            let own = get(&candidate, "face_id");
            if truthy(own) {
                own.clone()
            } else if truthy(get(&candidate, "source_face_id")) {
                get(&candidate, "source_face_id").clone()
            } else {
                json!("")
            }
        };
        let face_id = py_str(&raw_face_id);
        let face: Option<&Value> = face_by_id.get(&face_id).copied();
        let face_or = face.unwrap_or(&NONE);
        let mut angular_span = _number(get(face_or, "angular_span_deg"));
        if angular_span.is_none() {
            angular_span = _number(get(&candidate, "angular_span_deg"));
        }
        let mut partial = get(face_or, "partial_cylinder").clone();
        if partial.is_null() {
            partial = get(&candidate, "partial_cylinder").clone();
        }

        let joined = closed_cylinder_faces(face_or, faces)?.filter(|members| !members.is_empty());
        if let Some(joined) = &joined {
            let ranges: Vec<Vec<f64>> = joined.iter().map(axial_range).collect::<ScResult<_>>()?;
            let first = |range: &Vec<f64>, at: usize| -> ScResult<f64> {
                range.get(at).copied().ok_or_else(|| ScError::index_error("list index out of range"))
            };
            let mut starts: Vec<f64> = Vec::new();
            let mut ends: Vec<f64> = Vec::new();
            for range in &ranges {
                starts.push(first(range, 0)?);
                ends.push(first(range, 1)?);
            }
            let start = starts[1..].iter().fold(starts[0], |best, v| py_min2(best, *v));
            let end = ends[1..].iter().fold(ends[0], |best, v| py_max2(best, *v));
            let ids: Vec<Value> = joined.iter().map(|item| json!(py_str(get(item, "id")))).collect();
            candidate = with_keys(&candidate, vec![("depth", num_f(py_round(end - start, 3))), ("source_face_ids", json!(ids))]);
            // The parser centre is the cylinder origin, which bores on one axis share. Any point of the axis is a
            // valid centre: use the middle of this bore, so each bore keeps its own place.
            let axis_name = get(face_or, "axis_name");
            if str_in(axis_name, &["x", "y", "z"]) && is_dict(get(&candidate, "center")) {
                let center = with_keys(get(&candidate, "center"),
                    vec![(axis_name.as_str().unwrap(), num_f(py_round((start + end) / 2.0, 4)))]);
                candidate = with_keys(&candidate, vec![("center", center)]);
            }
            angular_span = Some(360.0);
            partial = Value::Bool(false);
        }

        let material_side = {
            let own = get(face_or, "material_side");
            if truthy(own) {
                own.clone()
            } else {
                get(&candidate, "material_side").clone()
            }
        };
        // A bend face is a partial cylinder (D2O does not detect bends, #196).
        let reason: Option<&str> = if py_eq(&material_side, &json!("external")) {
            Some("external_cylindrical_surface")
        } else if partial == Value::Bool(true) {
            Some("partial_cylindrical_surface")
        } else if angular_span.is_some_and(|span| span < FULL_CYLINDER_MIN_SPAN_DEG) {
            Some("partial_cylindrical_surface")
        } else {
            None
        };

        let feature_id = if !face_id.is_empty() {
            face_id.clone()
        } else if truthy(get(&candidate, "id")) {
            py_str(get(&candidate, "id"))
        } else {
            format!("hole-candidate-{index}")
        };
        let mut extra: Vec<(&str, Value)> = vec![
            ("feature_id", json!(feature_id)),
            ("angular_span_deg", angular_span.map(|span| num_f(py_round(span, 3))).unwrap_or(Value::Null)),
        ];
        if truthy(&material_side) {
            extra.push(("material_side", material_side.clone()));
        }
        let enriched = with_keys(&candidate, extra);
        if let Some(reason) = reason {
            excluded.push(with_keys(&enriched, vec![
                ("classification", json!("non_hole_cylindrical_surface")),
                ("classification_reason", json!(reason)),
            ]));
            continue;
        }

        let face_type = get(face_or, "type");
        let face_type = if truthy(face_type) { py_str(face_type).to_lowercase() } else { String::new() };
        let has_face_evidence =
            truthy(face_or) && face_type == "cylinder" && !py_eq(&material_side, &json!("unverified"));
        let classified = with_keys(&enriched, vec![
            ("classification", json!(if has_face_evidence { "closed_cylindrical_hole" } else { "unverified_cylindrical_hole" })),
            ("classification_reason", json!(if has_face_evidence {
                if joined.is_some() { "joined_coaxial_brep_faces" } else { "full_cylinder_brep_face" }
            } else {
                "missing_brep_face_evidence"
            })),
            ("partial_cylinder", if has_face_evidence { Value::Bool(false) } else { get(&candidate, "partial_cylinder").clone() }),
        ]);
        accepted.push(classified.clone());
        if !has_face_evidence {
            unverified.push(classified);
        }
    }

    let raw_candidate_count = holes.iter().filter(|item| is_dict(item)).count();
    Ok(json!({
        "holes": accepted.clone(),
        "excluded": excluded.clone(),
        "unverified": unverified.clone(),
        "raw_candidate_count": raw_candidate_count,
        "closed_hole_count": accepted.len(),
        "excluded_non_hole_count": excluded.len(),
        "unverified_hole_count": unverified.len(),
    }))
}
