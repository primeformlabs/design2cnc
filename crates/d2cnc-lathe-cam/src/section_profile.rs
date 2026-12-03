//! Half-section of the finished part for the lathe HMI (section_profile_v1).
//! Ported 1:1 from `lathe_cam/section_profile.py`.

use sc_py::{py_round, py_sort_by_key, IndexMap, IndexSet, JsonMap, PyFloat, Value};

pub const TOL: f64 = 1e-6;
pub const DRILL_KINDS: [&str; 3] = ["drill", "ream", "center_drill"];
pub const _GEOMETRY: [&str; 4] = ["z_from_mm", "z_to_mm", "diameter_mm", "diameter_to_mm"];

// py: lathe_cam/section_profile.py::_r6 @ 507cf6204cb3
pub fn _r6(value: f64) -> f64 {
    let value = py_round(value, 6);
    if value == 0.0 {
        0.0
    } else {
        value
    }
}

// py: lathe_cam/section_profile.py::_section @ 8fad8ae3cecd
pub fn _section(
    a: (f64, f64),
    b: (f64, f64),
    kind: &str,
    thread: Option<String>,
) -> JsonMap<String, Value> {
    let (high, low) = if a.0 >= b.0 { (a, b) } else { (b, a) };
    let diameter = 2.0 * high.1;
    let diameter_to = 2.0 * low.1;
    let mut out = JsonMap::new();
    out.insert("z_from_mm".to_string(), Value::from(_r6(high.0)));
    out.insert("z_to_mm".to_string(), Value::from(_r6(low.0)));
    out.insert("diameter_mm".to_string(), Value::from(_r6(diameter)));
    out.insert(
        "diameter_to_mm".to_string(),
        if (diameter - diameter_to).abs() < TOL {
            Value::Null
        } else {
            Value::from(_r6(diameter_to))
        },
    );
    out.insert("kind".to_string(), Value::String(kind.to_string()));
    out.insert(
        "thread".to_string(),
        thread.map(Value::String).unwrap_or(Value::Null),
    );
    out.insert("tip_angle_deg".to_string(), Value::Null);
    out.insert("tip_end".to_string(), Value::Null);
    out
}

// py: lathe_cam/section_profile.py::_at @ 8f561d399a5a
pub fn _at(section: &JsonMap<String, Value>, z: f64) -> f64 {
    let z0 = section["z_from_mm"].as_f64().unwrap_or(0.0);
    let z1 = section["z_to_mm"].as_f64().unwrap_or(0.0);
    let d0 = section["diameter_mm"].as_f64().unwrap_or(0.0);
    let d1 = section
        .get("diameter_to_mm")
        .and_then(Value::as_f64)
        .unwrap_or(d0);
    if (z0 - z1).abs() < TOL {
        d0
    } else {
        d0 + (d1 - d0) * (z0 - z) / (z0 - z1)
    }
}

// py: lathe_cam/section_profile.py::_clip @ 9c39c99f46e7
pub fn _clip(
    section: &JsonMap<String, Value>,
    z_from: f64,
    z_to: f64,
) -> Option<JsonMap<String, Value>> {
    let sec_from = section["z_from_mm"].as_f64().unwrap_or(0.0);
    let sec_to = section["z_to_mm"].as_f64().unwrap_or(0.0);
    let high = sec_from.min(z_from);
    let low = sec_to.max(z_to);
    if high - low <= TOL {
        return None;
    }
    let mut piece = section.clone();
    let kind = section.get("kind").and_then(Value::as_str).unwrap_or("");
    let rebuilt = _section(
        (high, _at(section, high) / 2.0),
        (low, _at(section, low) / 2.0),
        kind,
        None,
    );
    for k in _GEOMETRY {
        if let Some(v) = rebuilt.get(k) {
            piece.insert(k.to_string(), v.clone());
        }
    }
    if piece.get("tip_end").and_then(Value::as_str) == Some("to") && low > sec_to + TOL {
        piece.insert("tip_angle_deg".to_string(), Value::Null);
        piece.insert("tip_end".to_string(), Value::Null);
    }
    if piece.get("tip_end").and_then(Value::as_str) == Some("from") && high < sec_from - TOL {
        piece.insert("tip_angle_deg".to_string(), Value::Null);
        piece.insert("tip_end".to_string(), Value::Null);
    }
    Some(piece)
}

// py: lathe_cam/section_profile.py::_replace @ dd47784f4ac8
pub fn _replace<F>(
    sections: &[JsonMap<String, Value>],
    z_from: f64,
    z_to: f64,
    mut make: F,
) -> Vec<JsonMap<String, Value>>
where
    F: FnMut(JsonMap<String, Value>) -> Option<JsonMap<String, Value>>,
{
    let mut out = Vec::new();
    for section in sections {
        for (hi, lo, inside) in [
            (f64::INFINITY, z_from, false),
            (z_from, z_to, true),
            (z_to, f64::NEG_INFINITY, false),
        ] {
            let Some(piece) = _clip(section, hi, lo) else {
                continue;
            };
            let next = if inside { make(piece) } else { Some(piece) };
            if let Some(kept) = next {
                out.push(kept);
            }
        }
    }
    out
}

// py: lathe_cam/section_profile.py::_thread_zones @ 95246c89f0d2
pub fn _thread_zones(
    threads: &[JsonMap<String, Value>],
    side: &str,
) -> Vec<(f64, f64, Option<String>)> {
    let mut zones = Vec::new();
    for thread in threads {
        if thread.get("side").and_then(Value::as_str) != Some(side) {
            continue;
        }
        let designation = thread
            .get("spec")
            .and_then(Value::as_object)
            .and_then(|s| s.get("designation"))
            .and_then(Value::as_str)
            .map(ToString::to_string);
        let z_start = thread["z_start"].as_f64().unwrap_or(0.0);
        let z_end = thread["z_end"].as_f64().unwrap_or(0.0);
        let (low, high) = if z_start <= z_end {
            (z_start, z_end)
        } else {
            (z_end, z_start)
        };
        zones.push((high, low, designation));
    }
    zones
}

fn parse_points_zr(feature: &JsonMap<String, Value>) -> Vec<(f64, f64)> {
    feature
        .get("points_zr")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(|p| {
                    let a = p.as_array()?;
                    if a.len() >= 2 {
                        Some((a[0].as_f64()?, a[1].as_f64()?))
                    } else {
                        None
                    }
                })
                .collect()
        })
        .unwrap_or_default()
}

// py: lathe_cam/section_profile.py::_outside @ a3652142be15
pub fn _outside(
    features: &[JsonMap<String, Value>],
    threads: &[JsonMap<String, Value>],
) -> Vec<JsonMap<String, Value>> {
    let mut sections: Vec<JsonMap<String, Value>> = Vec::new();
    for feature in features {
        let points = parse_points_zr(feature);
        if feature.get("side").and_then(Value::as_str) != Some("od")
            || feature.get("kind").and_then(Value::as_str) == Some("groove")
            || points.len() < 2
        {
            continue;
        }
        let first = points[0];
        let last = points[points.len() - 1];
        if (first.0 - last.0).abs() > TOL {
            sections.push(_section(first, last, "turn", None));
        }
    }
    for groove in features {
        if groove.get("kind").and_then(Value::as_str) != Some("groove")
            || groove.get("side").and_then(Value::as_str) != Some("od")
        {
            continue;
        }
        let z0 = groove["z0_mm"].as_f64().unwrap_or(0.0);
        let z1 = groove["z1_mm"].as_f64().unwrap_or(0.0);
        let z_from = z0.max(z1);
        let z_to = z0.min(z1);
        let radius = groove["radius_mm"].as_f64().unwrap_or(0.0);
        let floor = _section((z_from, radius), (z_to, radius), "groove", None);
        sections = _replace(&sections, z_from, z_to, |_| None);
        sections.push(floor);
    }
    for (z_from, z_to, designation) in _thread_zones(threads, "od") {
        sections = _replace(&sections, z_from, z_to, |mut piece| {
            if piece.get("kind").and_then(Value::as_str) == Some("turn") {
                piece.insert("kind".to_string(), Value::String("thread".to_string()));
                piece.insert(
                    "thread".to_string(),
                    designation
                        .clone()
                        .map(Value::String)
                        .unwrap_or(Value::Null),
                );
            }
            Some(piece)
        });
    }
    py_sort_by_key(
        &mut sections,
        |s| PyFloat(-s["z_from_mm"].as_f64().unwrap_or(0.0)),
        false,
    );
    sections
}

// py: lathe_cam/section_profile.py::_hole_kind @ 77f1dc328be1
pub fn _hole_kind(
    feature: &JsonMap<String, Value>,
    rows: &IndexMap<String, &JsonMap<String, Value>>,
    operations: &IndexMap<String, &JsonMap<String, Value>>,
) -> &'static str {
    if feature.get("kind").and_then(Value::as_str) == Some("centre_hole") {
        return "centre";
    }
    let fid = feature
        .get("feature_id")
        .and_then(Value::as_str)
        .unwrap_or("");
    let mut kinds: IndexSet<&str> = IndexSet::new();
    if let Some(row) = rows.get(fid) {
        if let Some(covered) = row.get("covered_by").and_then(Value::as_array) {
            for o in covered {
                if let Some(oid) = o.as_str() {
                    if let Some(op) = operations.get(oid) {
                        if let Some(k) = op.get("kind").and_then(Value::as_str) {
                            kinds.insert(k);
                        }
                    }
                }
            }
        }
    }
    if !kinds.is_empty() && kinds.iter().all(|k| DRILL_KINDS.contains(k)) {
        "drill"
    } else {
        "bore"
    }
}

// py: lathe_cam/section_profile.py::_inside @ e55418e480b7
pub fn _inside(
    features: &[JsonMap<String, Value>],
    threads: &[JsonMap<String, Value>],
    rows: &IndexMap<String, &JsonMap<String, Value>>,
    operations: &IndexMap<String, &JsonMap<String, Value>>,
) -> Vec<JsonMap<String, Value>> {
    let mut holes: Vec<JsonMap<String, Value>> = Vec::new();
    for feature in features {
        if !matches!(
            feature.get("kind").and_then(Value::as_str),
            Some("bore" | "centre_hole")
        ) {
            continue;
        }
        let points = parse_points_zr(feature);
        let kind = _hole_kind(feature, rows, operations);
        let mut sections: Vec<JsonMap<String, Value>> = Vec::new();
        let mut tips: Vec<((f64, f64), f64, (f64, f64), (f64, f64))> = Vec::new();
        for pair in points.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            if (a.0 - b.0).abs() <= TOL {
                continue;
            }
            if a.1.min(b.1) <= TOL {
                let rim = if a.1 > b.1 { a } else { b };
                let angle = py_round((2.0 * rim.1.atan2((a.0 - b.0).abs())).to_degrees(), 3);
                tips.push((rim, angle, a, b));
                continue;
            }
            sections.push(_section(a, b, kind, None));
        }
        for (rim, angle, a, b) in tips {
            let rim_z = _r6(rim.0);
            let found_idx = sections.iter().position(|s| {
                (s["z_to_mm"].as_f64().unwrap_or(0.0) - rim_z).abs() < 1e-5
                    || (s["z_from_mm"].as_f64().unwrap_or(0.0) - rim_z).abs() < 1e-5
            });
            if let Some(idx) = found_idx {
                let tip_end =
                    if (sections[idx]["z_to_mm"].as_f64().unwrap_or(0.0) - rim_z).abs() < 1e-5 {
                        "to"
                    } else {
                        "from"
                    };
                sections[idx].insert("tip_end".to_string(), Value::String(tip_end.to_string()));
                sections[idx].insert("tip_angle_deg".to_string(), Value::from(angle));
            } else {
                let mut neighbour = _section(a, b, kind, None);
                let min_pt = if a.1 <= b.1 { a } else { b };
                let tip_end = if min_pt.0 < rim.0 { "to" } else { "from" };
                neighbour.insert("tip_end".to_string(), Value::String(tip_end.to_string()));
                neighbour.insert("tip_angle_deg".to_string(), Value::from(angle));
                sections.push(neighbour);
            }
        }
        holes.extend(sections);
    }
    for (z_from, z_to, designation) in _thread_zones(threads, "id") {
        holes = _replace(&holes, z_from, z_to, |mut piece| {
            piece.insert(
                "thread".to_string(),
                designation
                    .clone()
                    .map(Value::String)
                    .unwrap_or(Value::Null),
            );
            Some(piece)
        });
    }
    py_sort_by_key(
        &mut holes,
        |s| {
            (
                PyFloat(-s["z_from_mm"].as_f64().unwrap_or(0.0)),
                PyFloat(-s["diameter_mm"].as_f64().unwrap_or(0.0)),
            )
        },
        false,
    );
    holes
}

// py: lathe_cam/section_profile.py::build @ ba3ce31fe477
pub fn build(
    features: &[JsonMap<String, Value>],
    threads: &[JsonMap<String, Value>],
    result_features: &[JsonMap<String, Value>],
    operations: &[JsonMap<String, Value>],
) -> Option<JsonMap<String, Value>> {
    let mut zs: Vec<f64> = Vec::new();
    for f in features {
        for p in parse_points_zr(f) {
            zs.push(p.0);
        }
    }
    if zs.is_empty() {
        return None;
    }
    let front = zs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let rear = zs.iter().copied().fold(f64::INFINITY, f64::min);

    let mut rows: IndexMap<String, &JsonMap<String, Value>> = IndexMap::new();
    for f in result_features {
        if let Some(fid) = f.get("feature_id").and_then(Value::as_str) {
            rows.insert(fid.to_string(), f);
        }
    }
    let mut ops: IndexMap<String, &JsonMap<String, Value>> = IndexMap::new();
    for o in operations {
        if let Some(oid) = o.get("op_id").and_then(Value::as_str) {
            ops.insert(oid.to_string(), o);
        }
    }

    let mut outside = _outside(features, threads);
    if outside.is_empty()
        || (outside[0]["z_from_mm"].as_f64().unwrap_or(0.0) - front).abs() > 1e-5
        || (outside[outside.len() - 1]["z_to_mm"]
            .as_f64()
            .unwrap_or(0.0)
            - rear)
            .abs()
            > 1e-5
        || outside.windows(2).any(|w| {
            (w[0]["z_to_mm"].as_f64().unwrap_or(0.0) - w[1]["z_from_mm"].as_f64().unwrap_or(0.0))
                .abs()
                > 1e-5
        })
    {
        return None;
    }
    let mut inside = _inside(features, threads, &rows, &ops);
    for section in outside.iter_mut().chain(inside.iter_mut()) {
        let zf = section["z_from_mm"].as_f64().unwrap_or(0.0);
        let zt = section["z_to_mm"].as_f64().unwrap_or(0.0);
        section.insert("z_from_mm".to_string(), Value::from(_r6(zf - front)));
        section.insert("z_to_mm".to_string(), Value::from(_r6(zt - front)));
    }
    let mut out = JsonMap::new();
    out.insert("length_mm".to_string(), Value::from(_r6(front - rear)));
    out.insert(
        "outside".to_string(),
        Value::Array(outside.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "inside".to_string(),
        Value::Array(inside.into_iter().map(Value::Object).collect()),
    );
    Some(out)
}
