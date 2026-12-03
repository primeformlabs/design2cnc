//! Tapers in a turned part: Morse tapers and other taper bores (step-classifier#139, #219).
//! Ported 1:1 from `lathe_cam/taper_features.py`.

use sc_py::{py_max_by_key, py_round, py_sort_by_key, BTreeSet, IndexSet, JsonMap, PyFloat, Value};

// Gauge diameter at the socket mouth (mm) and taper ratio 1:x (DIN 228-1 / ISO 296).
pub const MORSE_TAPERS: [(&str, (f64, f64)); 7] = [
    ("MT0", (9.045, 19.212)),
    ("MT1", (12.065, 20.047)),
    ("MT2", (17.780, 20.020)),
    ("MT3", (23.825, 19.922)),
    ("MT4", (31.267, 19.254)),
    ("MT5", (44.399, 19.002)),
    ("MT6", (63.348, 19.180)),
];

// Metric tapers (ISO 296): taper 1:20, the designation is the gauge diameter.
pub const METRIC_TAPERS: [(&str, (f64, f64)); 7] = [
    ("ME4", (4.0, 20.0)),
    ("ME6", (6.0, 20.0)),
    ("ME80", (80.0, 20.0)),
    ("ME100", (100.0, 20.0)),
    ("ME120", (120.0, 20.0)),
    ("ME160", (160.0, 20.0)),
    ("ME200", (200.0, 20.0)),
];

pub const TAPER_DIAMETER_MATCH_MM: f64 = 0.05;
pub const TAPER_RATIO_MATCH: f64 = 0.01;
pub const TAPER_BORE_MAX_ANGLE_DEG: f64 = 60.0;
pub const SOCKET_MOUTH_MM: f64 = 3.0;

fn extract_two_points_zr(feature: &JsonMap<String, Value>) -> Option<((f64, f64), (f64, f64))> {
    let points = feature.get("points_zr")?.as_array()?;
    if points.len() != 2 {
        return None;
    }
    let p0 = points[0].as_array()?;
    let p1 = points[1].as_array()?;
    if p0.len() != 2 || p1.len() != 2 {
        return None;
    }
    Some((
        (p0[0].as_f64()?, p0[1].as_f64()?),
        (p1[0].as_f64()?, p1[1].as_f64()?),
    ))
}

fn value_is_truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().is_some_and(|x| x != 0.0),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    }
}

fn is_number_not_bool(v: Option<&Value>) -> Option<f64> {
    match v {
        Some(Value::Number(n)) => n.as_f64(),
        _ => None,
    }
}

// py: lathe_cam/taper_features.py::_match @ 5daa4ca3120a
pub fn _match<'a>(
    table: &'a [(&'a str, (f64, f64))],
    mouth: f64,
    ratio: f64,
) -> Option<(&'a str, f64, f64)> {
    for &(name, (gauge, x)) in table {
        if (mouth - gauge).abs() <= TAPER_DIAMETER_MATCH_MM
            && (ratio * x - 1.0).abs() <= TAPER_RATIO_MATCH
        {
            return Some((name, gauge, x));
        }
    }
    None
}

// py: lathe_cam/taper_features.py::taper_standard @ 5a60a6964267
pub fn taper_standard(large: f64, small: f64, length: f64) -> Option<JsonMap<String, Value>> {
    if length < 1e-6 || large - small < 1e-6 {
        return None;
    }
    let ratio = (large - small) / length;
    if let Some((name, gauge, _x)) = _match(&MORSE_TAPERS, large, ratio) {
        let mut out = JsonMap::new();
        out.insert("designation".to_string(), Value::String(name.to_string()));
        out.insert(
            "standard".to_string(),
            Value::String("DIN 228-1".to_string()),
        );
        out.insert("gauge_diameter_mm".to_string(), Value::from(gauge));
        let morse_number: i64 = name[2..].parse().unwrap_or(0);
        out.insert("morse_number".to_string(), Value::from(morse_number));
        return Some(out);
    }
    if let Some((name, gauge, _x)) = _match(&METRIC_TAPERS, large, ratio) {
        let mut out = JsonMap::new();
        out.insert("designation".to_string(), Value::String(name.to_string()));
        out.insert(
            "standard".to_string(),
            Value::String("ISO 296 metric".to_string()),
        );
        out.insert("gauge_diameter_mm".to_string(), Value::from(gauge));
        return Some(out);
    }
    None
}

// py: lathe_cam/taper_features.py::_opened_mouth @ 7f391a9c633e
pub fn _opened_mouth(large: f64, small: f64, ratio: f64) -> Option<JsonMap<String, Value>> {
    for &(name, (gauge, x)) in &MORSE_TAPERS {
        let depth = (large - gauge) / ratio;
        if (ratio * x - 1.0).abs() <= TAPER_RATIO_MATCH
            && small < gauge
            && depth > 0.0
            && depth <= SOCKET_MOUTH_MM
        {
            let mut out = JsonMap::new();
            out.insert("designation".to_string(), Value::String(name.to_string()));
            out.insert(
                "standard".to_string(),
                Value::String("DIN 228-1".to_string()),
            );
            out.insert("gauge_diameter_mm".to_string(), Value::from(gauge));
            let morse_number: i64 = name[2..].parse().unwrap_or(0);
            out.insert("morse_number".to_string(), Value::from(morse_number));
            out.insert(
                "gauge_depth_mm".to_string(),
                Value::from(py_round(depth, 6)),
            );
            return Some(out);
        }
    }
    None
}

// py: lathe_cam/taper_features.py::taper_shank @ a7c82ab19d05
pub fn taper_shank(feature: &JsonMap<String, Value>) -> Option<JsonMap<String, Value>> {
    if feature.get("side").and_then(Value::as_str) != Some("od")
        || feature.get("kind").and_then(Value::as_str) != Some("taper")
        || feature.get("profile_kind").and_then(Value::as_str) == Some("arc")
    {
        return None;
    }
    let ((z0, r0), (z1, r1)) = extract_two_points_zr(feature)?;
    let length = (z1 - z0).abs();
    let large = 2.0 * r0.max(r1);
    let small = 2.0 * r0.min(r1);
    let mut found = taper_standard(large, small, length)?;
    found.insert(
        "large_diameter_mm".to_string(),
        Value::from(py_round(large, 6)),
    );
    found.insert(
        "small_diameter_mm".to_string(),
        Value::from(py_round(small, 6)),
    );
    found.insert("length_mm".to_string(), Value::from(py_round(length, 6)));
    found.insert(
        "taper_ratio".to_string(),
        Value::from(py_round(length / (large - small), 4)),
    );
    Some(found)
}

// py: lathe_cam/taper_features.py::taper_socket @ 41bcfcd40f8f
pub fn taper_socket(feature: &JsonMap<String, Value>) -> Option<JsonMap<String, Value>> {
    let kind = feature.get("kind").and_then(Value::as_str);
    if feature.get("side").and_then(Value::as_str) != Some("id")
        || !matches!(kind, Some("taper" | "chamfer"))
        || feature.get("profile_kind").and_then(Value::as_str) == Some("arc")
    {
        return None;
    }
    let ((z0, r0), (z1, r1)) = extract_two_points_zr(feature)?;
    let length = (z1 - z0).abs();
    let large = 2.0 * r0.max(r1);
    let small = 2.0 * r0.min(r1);
    if length < 1e-6 || large - small < 1e-6 {
        return None;
    }
    let ratio = (large - small) / length;
    let angle = (2.0 * ((large - small) / 2.0).atan2(length)).to_degrees();
    let mut values = JsonMap::new();
    values.insert(
        "large_diameter_mm".to_string(),
        Value::from(py_round(large, 6)),
    );
    values.insert(
        "small_diameter_mm".to_string(),
        Value::from(py_round(small, 6)),
    );
    values.insert("length_mm".to_string(), Value::from(py_round(length, 6)));
    values.insert(
        "included_angle_deg".to_string(),
        Value::from(py_round(angle, 6)),
    );
    values.insert(
        "taper_ratio".to_string(),
        Value::from(py_round(1.0 / ratio, 4)),
    );
    values.insert(
        "method".to_string(),
        Value::String("taper_boring".to_string()),
    );
    let found = taper_standard(large, small, length).or_else(|| _opened_mouth(large, small, ratio));
    if let Some(found_map) = found {
        let out_kind = if found_map.contains_key("morse_number") {
            "morse_taper"
        } else {
            "taper_bore"
        };
        values.insert("kind".to_string(), Value::String(out_kind.to_string()));
        for (k, v) in found_map {
            values.insert(k, v);
        }
        return Some(values);
    }
    if angle >= TAPER_BORE_MAX_ANGLE_DEG {
        return None;
    }
    values.insert("kind".to_string(), Value::String("taper_bore".to_string()));
    Some(values)
}

// py: lathe_cam/taper_features.py::standard_features @ e99c99da753a
pub fn standard_features(
    features: Option<&[Value]>,
    deviations: Option<&[Value]>,
) -> Vec<JsonMap<String, Value>> {
    let mut rows: Vec<&JsonMap<String, Value>> = Vec::new();
    for f in features.unwrap_or(&[]) {
        let Some(map) = f.as_object() else {
            continue;
        };
        let has_covered = map.get("covered_by").is_some_and(value_is_truthy);
        let has_designation = map.get("designation").is_some_and(Value::is_string);
        let has_standard = map.get("standard").is_some_and(value_is_truthy);
        let has_z = is_number_not_bool(map.get("z_from_mm")).is_some()
            && is_number_not_bool(map.get("z_to_mm")).is_some();
        let side = map.get("side").and_then(Value::as_str);
        let kind = map.get("kind").and_then(Value::as_str);
        let side_kind_ok = (side == Some("id")
            && matches!(kind, Some("morse_taper" | "taper_bore")))
            || (side == Some("od") && kind == Some("taper"));
        if has_covered && has_designation && has_standard && has_z && side_kind_ok {
            rows.push(map);
        }
    }

    py_sort_by_key(
        &mut rows,
        |f| {
            let side = f
                .get("side")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            let designation = f
                .get("designation")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            let z_from = is_number_not_bool(f.get("z_from_mm")).unwrap_or(0.0);
            (side, designation, PyFloat(z_from))
        },
        false,
    );

    let mut groups: Vec<Vec<&JsonMap<String, Value>>> = Vec::new();
    for row in rows {
        let merge = if let Some(last_group) = groups.last() {
            if let Some(last) = last_group.last() {
                let last_side = last.get("side").and_then(Value::as_str);
                let row_side = row.get("side").and_then(Value::as_str);
                let last_des = last.get("designation").and_then(Value::as_str);
                let row_des = row.get("designation").and_then(Value::as_str);
                let last_z_to = is_number_not_bool(last.get("z_to_mm")).unwrap_or(0.0);
                let row_z_from = is_number_not_bool(row.get("z_from_mm")).unwrap_or(0.0);
                last_side == Some("id")
                    && row_side == Some("id")
                    && last_des == row_des
                    && (last_z_to - row_z_from).abs() < 1e-5
            } else {
                false
            }
        } else {
            false
        };
        if merge {
            if let Some(last_group) = groups.last_mut() {
                last_group.push(row);
            }
        } else {
            groups.push(vec![row]);
        }
    }

    let mut sorted_devs: Vec<&Value> = deviations.unwrap_or(&[]).iter().collect();
    py_sort_by_key(
        &mut sorted_devs,
        |c| {
            let has_faces = c
                .as_object()
                .and_then(|m| m.get("face_ids"))
                .is_some_and(value_is_truthy);
            !has_faces
        },
        false,
    );

    let mut out = Vec::new();
    for group in groups {
        let Some(&main) = py_max_by_key(group.iter(), |f| {
            let z_to = is_number_not_bool(f.get("z_to_mm")).unwrap_or(0.0);
            let z_from = is_number_not_bool(f.get("z_from_mm")).unwrap_or(0.0);
            PyFloat(z_to - z_from)
        }) else {
            continue;
        };
        let lo = is_number_not_bool(group[0].get("z_from_mm")).unwrap_or(0.0);
        let hi = is_number_not_bool(group[group.len() - 1].get("z_to_mm")).unwrap_or(0.0);
        let main_side = main.get("side").and_then(Value::as_str).unwrap_or("");
        let main_designation = main
            .get("designation")
            .and_then(Value::as_str)
            .unwrap_or("");
        let main_standard = main.get("standard").cloned().unwrap_or(Value::Null);

        let large_diameter_mm = group
            .iter()
            .map(|f| {
                f.get("large_diameter_mm")
                    .filter(|v| value_is_truthy(v))
                    .and_then(Value::as_f64)
                    .unwrap_or(0.0)
            })
            .fold(f64::NEG_INFINITY, f64::max);
        let small_diameter_mm = group
            .iter()
            .map(|f| {
                f.get("small_diameter_mm")
                    .filter(|v| value_is_truthy(v))
                    .and_then(Value::as_f64)
                    .unwrap_or(f64::INFINITY)
            })
            .fold(f64::INFINITY, f64::min);

        let feature_ids: Vec<Value> = group
            .iter()
            .map(|f| f.get("feature_id").cloned().unwrap_or(Value::Null))
            .collect();
        let mut face_id_set: BTreeSet<i64> = BTreeSet::new();
        for f in &group {
            if let Some(arr) = f.get("face_ids").and_then(Value::as_array) {
                for id in arr {
                    if let Some(i) = id.as_i64() {
                        face_id_set.insert(i);
                    }
                }
            }
        }
        let mut covered_set: IndexSet<String> = IndexSet::new();
        for f in &group {
            if let Some(arr) = f.get("covered_by").and_then(Value::as_array) {
                for op in arr {
                    if let Some(s) = op.as_str() {
                        covered_set.insert(s.to_string());
                    }
                }
            }
        }

        let mut item = JsonMap::new();
        item.insert(
            "kind".to_string(),
            Value::String(if main_side == "id" {
                "taper_bore".to_string()
            } else {
                "taper".to_string()
            }),
        );
        item.insert("side".to_string(), Value::String(main_side.to_string()));
        item.insert(
            "designation".to_string(),
            Value::String(main_designation.to_string()),
        );
        item.insert("standard".to_string(), main_standard);
        item.insert(
            "gauge_diameter_mm".to_string(),
            main.get("gauge_diameter_mm")
                .cloned()
                .unwrap_or(Value::Null),
        );
        item.insert(
            "large_diameter_mm".to_string(),
            Value::from(large_diameter_mm),
        );
        item.insert(
            "small_diameter_mm".to_string(),
            Value::from(small_diameter_mm),
        );
        let init_len = py_round(hi - lo, 6);
        item.insert("length_mm".to_string(), Value::from(init_len));
        item.insert("z_from_mm".to_string(), Value::from(lo));
        item.insert("z_to_mm".to_string(), Value::from(hi));
        item.insert(
            "feature_id".to_string(),
            main.get("feature_id").cloned().unwrap_or(Value::Null),
        );
        item.insert("feature_ids".to_string(), Value::Array(feature_ids));
        item.insert(
            "face_ids".to_string(),
            Value::Array(face_id_set.iter().copied().map(Value::from).collect()),
        );
        item.insert(
            "covered_by".to_string(),
            Value::Array(covered_set.into_iter().map(Value::String).collect()),
        );

        // A part change and its deviation are one change: the first one that ends the socket counts.
        for change in &sorted_devs {
            let Some(cmap) = change.as_object() else {
                continue;
            };
            if cmap.get("kind").and_then(Value::as_str) != Some("socket_standard_depth")
                || main_side != "id"
                || cmap.get("designation").and_then(Value::as_str) != Some(main_designation)
            {
                continue;
            }
            let (Some(cz_from), Some(cz_to)) = (
                is_number_not_bool(cmap.get("z_from_mm")),
                is_number_not_bool(cmap.get("z_to_mm")),
            ) else {
                continue;
            };
            let made = if (cz_to - hi).abs() < 1e-5 {
                Some((lo, cz_from))
            } else if (cz_from - lo).abs() < 1e-5 {
                Some((cz_to, hi))
            } else {
                None
            };
            if let Some((m0, m1)) = made {
                item.insert("modelled_length_mm".to_string(), Value::from(init_len));
                item.insert("length_mm".to_string(), Value::from(py_round(m1 - m0, 6)));
                item.insert("z_from_mm".to_string(), Value::from(m0));
                item.insert("z_to_mm".to_string(), Value::from(m1));
                if let Some(made_small) = cmap.get("made_small_diameter_mm") {
                    item.insert("small_diameter_mm".to_string(), made_small.clone());
                }
                if let Some(arr) = cmap.get("face_ids").and_then(Value::as_array) {
                    for id in arr {
                        if let Some(i) = id.as_i64() {
                            face_id_set.insert(i);
                        }
                    }
                }
                item.insert(
                    "face_ids".to_string(),
                    Value::Array(face_id_set.iter().copied().map(Value::from).collect()),
                );
                break;
            }
        }

        let depth = group
            .iter()
            .map(|f| {
                f.get("gauge_depth_mm")
                    .filter(|v| value_is_truthy(v))
                    .and_then(Value::as_f64)
                    .unwrap_or(0.0)
            })
            .fold(0.0_f64, f64::max);
        if depth != 0.0 {
            item.insert("gauge_depth_mm".to_string(), Value::from(depth));
        }
        out.push(item);
    }
    out
}
