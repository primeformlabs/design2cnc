//! The STEP faces that the fold-side check of a bend plan needs, stored with the blank.

use std::collections::BTreeSet;

use sc_py::{IndexMap, JsonMap, Value};

use crate::models::FaceFeature;

pub const FOLD_FACES_KEY: &str = "fold_faces";

// py: classifier/fold_faces.py::_face_id @ 6ff4eba4d423
pub fn _face_id(value: Option<&Value>) -> Option<i64> {
    let v = value?;
    match v {
        Value::Number(n) => {
            if let Some(i) = n.as_i64() {
                Some(i)
            } else if let Some(u) = n.as_u64() {
                i64::try_from(u).ok()
            } else if let Some(f) = n.as_f64() {
                if f.is_finite() {
                    Some(f.trunc() as i64)
                } else {
                    None
                }
            } else {
                None
            }
        }
        Value::Bool(b) => Some(i64::from(*b)),
        Value::String(s) => s.trim().parse::<i64>().ok(),
        _ => None,
    }
}

fn value_as_key_string(v: &Value) -> String {
    match v {
        Value::String(s) => s.clone(),
        Value::Number(n) => n.to_string(),
        Value::Bool(b) => if *b { "True" } else { "False" }.to_string(),
        Value::Null => "None".to_string(),
        other => other.to_string(),
    }
}

// py: classifier/fold_faces.py::needed_face_ids @ cd3f901c3366
pub fn needed_face_ids(blank: &JsonMap<String, Value>) -> BTreeSet<i64> {
    let pattern = blank.get("flat_pattern").and_then(|v| v.as_object());
    let mut aliases: IndexMap<String, Value> = IndexMap::new();
    if let Some(pat) = pattern {
        if let Some(raw_aliases) = pat.get("panel_id_aliases").and_then(|v| v.as_object()) {
            for (key, value) in raw_aliases {
                aliases.insert(key.clone(), value.clone());
            }
        }
    }
    let mut needed: BTreeSet<i64> = BTreeSet::new();
    if let Some(bends) = blank.get("bends").and_then(|v| v.as_array()) {
        for bend in bends {
            let Some(bend_obj) = bend.as_object() else {
                continue;
            };
            let mut values: Vec<Option<&Value>> = vec![
                bend_obj.get("fixed_panel_id"),
                bend_obj.get("moving_panel_id"),
            ];
            if let Some(seg_ids) = bend_obj
                .get("segment_moving_panel_ids")
                .and_then(|v| v.as_array())
            {
                for item in seg_ids {
                    values.push(Some(item));
                }
            }
            for val in values {
                let alias_val = val.and_then(|v| {
                    if v.is_null() {
                        None
                    } else {
                        aliases.get(&value_as_key_string(v))
                    }
                });
                for candidate in [val, alias_val] {
                    if let Some(face) = _face_id(candidate) {
                        needed.insert(face);
                    }
                }
            }
        }
    }
    needed
}

// py: classifier/fold_faces.py::stored_face_ids @ d394baafe09a
pub fn stored_face_ids(blank: &JsonMap<String, Value>) -> BTreeSet<i64> {
    let mut stored: BTreeSet<i64> = BTreeSet::new();
    for list_key in ["panels", FOLD_FACES_KEY] {
        if let Some(items) = blank.get(list_key).and_then(|v| v.as_array()) {
            for item in items {
                let Some(obj) = item.as_object() else {
                    continue;
                };
                let has_center = obj.get("center").is_some_and(|v| !v.is_null());
                let has_normal = obj.get("normal").is_some_and(|v| !v.is_null());
                if has_center && has_normal {
                    if let Some(face) = _face_id(obj.get("id")) {
                        stored.insert(face);
                    }
                }
            }
        }
    }
    stored
}

// py: classifier/fold_faces.py::missing_face_ids @ d9865914d76e
pub fn missing_face_ids(blank: &JsonMap<String, Value>) -> BTreeSet<i64> {
    let needed = needed_face_ids(blank);
    let stored = stored_face_ids(blank);
    needed.difference(&stored).copied().collect()
}

// py: classifier/fold_faces.py::face_payload @ 3dbcf636595d
pub fn face_payload(face: &FaceFeature) -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    out.insert("id".to_string(), Value::from(face.index));
    out.insert(
        "center".to_string(),
        serde_json::json!([face.center.0, face.center.1, face.center.2]),
    );
    let normal_vec: Vec<f64> = if let Some(n) = face.oriented_normal.or(face.normal) {
        vec![n.0, n.1, n.2]
    } else {
        Vec::new()
    };
    out.insert("normal".to_string(), serde_json::json!(normal_vec));
    out
}

// py: classifier/fold_faces.py::add_fold_faces @ aadb023d2175
pub fn add_fold_faces(blank: &mut JsonMap<String, Value>, face_features: &[FaceFeature]) -> usize {
    let missing = missing_face_ids(blank);
    let mut by_index: IndexMap<i64, &FaceFeature> = IndexMap::new();
    if !missing.is_empty() {
        for face in face_features {
            by_index.insert(face.index, face);
        }
    }
    let mut added: Vec<Value> = Vec::new();
    for face in &missing {
        if let Some(f) = by_index.get(face) {
            added.push(Value::Object(face_payload(f)));
        }
    }
    let added_len = added.len();
    let mut combined: Vec<Value> = blank
        .get(FOLD_FACES_KEY)
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    combined.extend(added);
    blank.insert(FOLD_FACES_KEY.to_string(), Value::Array(combined));
    added_len
}
