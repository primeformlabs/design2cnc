//! 1:1 Rust port of `backend/app/services/part_record_store.py` (166 lines, 6 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! Port notes:
//! - "The same object" of Python is `Cow::Borrowed`; a new dict is `Cow::Owned`.
//! - `_face_rows`, `compact_analysis` and `compact_record` are not in the scope lines: `machining_source_analysis`
//!   calls them, so they are ported here with their markers. Python finds a region in `faces` by object identity
//!   first; the port finds the first face with the same `id` that is equal to the region (the same face content, so
//!   the whole analysis and its digest do not change).
//! - `full_record` keeps no memo of the last records (Python keeps 16, keyed on `id(record)`, only for speed).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use std::borrow::Cow;

use crate::shared::prelude::*;

pub const ANALYSIS_REF: &str = "$analysis";
pub const FACE_ROWS: &str = "$faces";

// py: backend/app/services/part_record_store.py::_is_ref @ 541a648ce74b
pub fn _is_ref(value: &Value) -> bool {
    // py-suspect-ok
    matches!(value, Value::Object(map) if map.len() == 1 && is_str(get(value, ANALYSIS_REF)))
}

// py: backend/app/services/part_record_store.py::_is_rows @ 93e44ab6665b
pub fn _is_rows(value: &Value) -> bool {
    // py-suspect-ok
    matches!(value, Value::Object(map) if map.len() == 1 && is_list(get(value, FACE_ROWS)))
}

// py: backend/app/services/part_record_store.py::is_compact @ f1b00ce7bb5b
/// The analysis has a marker: a reader needs `full_analysis`.
pub fn is_compact(analysis: &Value) -> bool {
    if !is_dict(analysis) {
        return false;
    }
    if _is_rows(get(analysis, "planar_regions")) {
        return true;
    }
    match get(analysis, "machining_features") {
        Value::Object(features) => features.values().any(_is_ref),
        _ => false,
    }
}

// py: backend/app/services/part_record_store.py::_face_rows @ 45b6b3f035b2
/// `{"$faces": [...]}` when every region is an item of `faces`, else None.
pub fn _face_rows(regions: &Value, faces: &Value) -> Option<Value> {
    let (regions, faces) = match (regions, faces) {
        (Value::Array(regions), Value::Array(faces)) if !regions.is_empty() && !faces.is_empty() => (regions, faces),
        _ => return None,
    };
    let mut by_id: Vec<(&Value, Vec<usize>)> = Vec::new();
    for (index, face) in faces.iter().enumerate() {
        if is_dict(face) {
            let id = get(face, "id");
            match by_id.iter_mut().find(|(key, _)| py_eq(key, id)) {
                Some((_, rows)) => rows.push(index),
                None => by_id.push((id, vec![index])),
            }
        }
    }
    let mut rows: Vec<Value> = Vec::with_capacity(regions.len());
    for region in regions {
        let id = if is_dict(region) { get(region, "id") } else { &NONE };
        let candidates = by_id.iter().find(|(key, _)| py_eq(key, id)).map(|(_, rows)| rows.as_slice()).unwrap_or(&[]);
        let index = candidates.iter().copied().find(|candidate| py_eq(&faces[*candidate], region))?;
        rows.push(Value::from(index as i64));
    }
    Some(json!({FACE_ROWS: rows}))
}

// py: backend/app/services/part_record_store.py::compact_analysis @ 889bf4206365
/// The stored form of an analysis; the same object when it has nothing to share or is compact already.
pub fn compact_analysis(analysis: &Value) -> Cow<'_, Value> {
    if !is_dict(analysis) || is_compact(analysis) {
        return Cow::Borrowed(analysis);
    }
    let mut out: Option<Dict> = None;
    if let Some(rows) = _face_rows(get(analysis, "planar_regions"), get(analysis, "faces")) {
        let mut copy = as_dict(analysis).cloned().unwrap();
        copy.insert("planar_regions".into(), rows);
        out = Some(copy);
    }
    if let Value::Object(features) = get(analysis, "machining_features") {
        let map = as_dict(analysis).unwrap();
        let shared: Vec<&String> = features
            .iter()
            .filter(|(key, value)| {
                key.as_str() != "machining_features"
                    && map.contains_key(key.as_str())
                    && (is_list(value) || is_dict(value))
                    && truthy(value)
                    && py_eq(value, &map[key.as_str()])
            })
            .map(|(key, _)| key)
            .collect();
        if !shared.is_empty() {
            let mut copy = out.take().unwrap_or_else(|| map.clone());
            let mut compacted = Dict::new();
            for (key, value) in features {
                let item = if shared.contains(&key) { json!({ANALYSIS_REF: key}) } else { value.clone() };
                compacted.insert(key.clone(), item);
            }
            copy.insert("machining_features".into(), Value::Object(compacted));
            out = Some(copy);
        }
    }
    match out {
        None => Cow::Borrowed(analysis),
        Some(out) => Cow::Owned(Value::Object(out)),
    }
}

/// `isinstance(row, int)` (a bool is an int) and its value.
fn int_row(row: &Value) -> Option<i64> {
    match row {
        Value::Bool(b) => Some(i64::from(*b)),
        Value::Number(n) if n.is_i64() || n.is_u64() => n.as_i64(),
        _ => None,
    }
}

/// A copy of a dict with a Null in place of each `skip` key: the caller puts the new value in that place.
pub fn copy_except(map: &Dict, skip: &[&str]) -> Dict {
    map.iter()
        .map(|(key, value)| (key.clone(), if skip.contains(&key.as_str()) { Value::Null } else { value.clone() }))
        .collect()
}

// py: backend/app/services/part_record_store.py::_expanded @ bd2890ccd46f
pub fn _expanded(analysis: &Value) -> Option<Value> {
    // `dict(analysis)`: the fields that are replaced below are not copied. A feature marker that names
    // `machining_features` itself reads the stored value, so that field is then copied.
    let regions = get(analysis, "planar_regions");
    let features_replaced = match get(analysis, "machining_features") {
        Value::Object(features) => {
            !features.values().any(|value| _is_ref(value) && get_str(value, ANALYSIS_REF) == Some("machining_features"))
        }
        _ => false,
    };
    let mut skip: Vec<&str> = Vec::new();
    if _is_rows(regions) {
        skip.push("planar_regions");
    }
    if features_replaced {
        skip.push("machining_features");
    }
    let mut out = match analysis {
        Value::Object(map) => copy_except(map, &skip),
        _ => Dict::new(),
    };
    if _is_rows(regions) {
        let faces = get(analysis, "faces");
        let rows = as_list(get(regions, FACE_ROWS));
        let faces = match faces {
            Value::Array(faces) => faces,
            _ => return None,
        };
        let mut picked = Vec::with_capacity(rows.len());
        for row in rows {
            match int_row(row) {
                Some(index) if 0 <= index && (index as usize) < faces.len() => picked.push(faces[index as usize].clone()),
                _ => return None,
            }
        }
        out.insert("planar_regions".into(), Value::Array(picked));
    }
    if let Value::Object(features) = get(analysis, "machining_features") {
        if features.values().any(|value| _is_ref(value) && !out.contains_key(get_str(value, ANALYSIS_REF).unwrap())) {
            return None;
        }
        let mut expanded = Dict::new();
        for (key, value) in features {
            let value = if _is_ref(value) { out[get_str(value, ANALYSIS_REF).unwrap()].clone() } else { value.clone() };
            expanded.insert(key.clone(), value);
        }
        out.insert("machining_features".into(), Value::Object(expanded));
    }
    Some(Value::Object(out))
}

// py: backend/app/services/part_record_store.py::full_analysis @ f4b7397e57b6
/// The whole analysis: the same object for an analysis with no marker. A marker that does not resolve gives the
/// stored value, whose digest then does not match: the record is not current and the part is analysed again.
pub fn full_analysis(analysis: &Value) -> Cow<'_, Value> {
    if !is_compact(analysis) {
        return Cow::Borrowed(analysis);
    }
    match _expanded(analysis) {
        Some(out) if truthy(&out) => Cow::Owned(out),
        _ => Cow::Borrowed(analysis),
    }
}

// py: backend/app/services/part_record_store.py::compact_record @ 2118c7d87b6a
/// The stored form of a part record (its analysis and its frame analysis).
pub fn compact_record(record: &Value) -> Cow<'_, Value> {
    if !is_dict(record) {
        return Cow::Borrowed(record);
    }
    let analysis = compact_analysis(get(record, "analysis"));
    let frame = get(record, "frame");
    let framed = if is_dict(frame) { Some(compact_analysis(get(frame, "analysis"))) } else { None };
    let frame_same = match &framed {
        None => true,
        Some(framed) => matches!(framed, Cow::Borrowed(_)),
    };
    if matches!(analysis, Cow::Borrowed(_)) && frame_same {
        return Cow::Borrowed(record);
    }
    let mut out = as_dict(record).cloned().unwrap();
    out.insert("analysis".into(), analysis.into_owned());
    if let (Value::Object(frame_map), Some(framed)) = (frame, framed) {
        if frame_map.contains_key("analysis") {
            let mut copy = frame_map.clone();
            copy.insert("analysis".into(), framed.into_owned());
            out.insert("frame".into(), Value::Object(copy));
        }
    }
    Cow::Owned(Value::Object(out))
}

// py: backend/app/services/part_record_store.py::full_record @ 7512d028985a
/// The part record with its whole analysis and frame analysis; the same object for a record with no marker.
pub fn full_record(record: &Value) -> Cow<'_, Value> {
    if !is_dict(record) {
        return Cow::Borrowed(record);
    }
    let frame = get(record, "frame");
    if !is_compact(get(record, "analysis")) && !(is_dict(frame) && is_compact(get(frame, "analysis"))) {
        return Cow::Borrowed(record);
    }
    // The fields that are replaced are not copied (a Null keeps their place in the key order).
    let mut out = copy_except(as_dict(record).unwrap(), &["analysis", "frame"]);
    out.insert("analysis".into(), full_analysis(get(record, "analysis")).into_owned());
    match frame {
        Value::Object(frame_map) if frame_map.contains_key("analysis") => {
            let mut framed = copy_except(frame_map, &["analysis"]);
            framed.insert("analysis".into(), full_analysis(get(frame, "analysis")).into_owned());
            out.insert("frame".into(), Value::Object(framed));
        }
        // A stored `frame` that is not replaced is copied as it is.
        _ if out.contains_key("frame") => {
            out.insert("frame".into(), frame.clone());
        }
        _ => {}
    }
    Cow::Owned(Value::Object(out))
}

// py: backend/app/services/part_record_store.py::same_record @ b285711d2b28
/// `record` (as `current_part_analysis` gives it) is the stored record `stored`. Python `stored is record` is the
/// same reference here.
pub fn same_record(stored: &Value, record: &Value) -> bool {
    if std::ptr::eq(stored, record) {
        return true;
    }
    is_dict(stored)
        && is_dict(record)
        && ["node_id", "source_sha256", "analysis_sha256"].iter().all(|name| py_eq(get(stored, name), get(record, name)))
        && py_eq(&_frame_sha(stored), &_frame_sha(record))
}

// py: backend/app/services/part_record_store.py::_frame_sha @ 4cf9141997c8
/// `(frame["rotation"], frame["analysis_sha256"])` of a record with a frame, else None. The tuple is a list here.
pub fn _frame_sha(record: &Value) -> Value {
    let frame = get(record, "frame");
    if is_dict(frame) {
        Value::Array(vec![get(frame, "rotation").clone(), get(frame, "analysis_sha256").clone()])
    } else {
        Value::Null
    }
}
