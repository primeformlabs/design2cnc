//! Recognize countersinks that connect the two skins of a sheet.

use std::collections::{BTreeMap, BTreeSet};

use indexmap::IndexMap;
use sc_py::{py_round, JsonMap, Value};

use crate::feature_register::{_Context, _countersink_features, _part_frame};
use crate::manufacturing::_holes;
use crate::models::StepGeometry;
use crate::profile_geometry::{dot, unit};

fn vec3_from_value(v: Option<&Value>) -> Option<(f64, f64, f64)> {
    let arr = v?.as_array()?;
    if arr.len() != 3 {
        return None;
    }
    Some((arr[0].as_f64()?, arr[1].as_f64()?, arr[2].as_f64()?))
}

fn dist2d(a: (f64, f64), b: (f64, f64)) -> f64 {
    sc_py::py_hypot(a.0 - b.0, a.1 - b.1)
}

// py: classifier/sheet_countersinks.py::sheet_countersinks @ fbf42f3c2ddc
pub fn sheet_countersinks(
    geometry: &StepGeometry,
    pairs: &[JsonMap<String, Value>],
    thickness: Option<f64>,
) -> Vec<JsonMap<String, Value>> {
    let Some(thickness) = thickness else {
        return Vec::new();
    };
    if thickness <= 0.0 {
        return Vec::new();
    }

    let holes = _holes(geometry);
    let mut by_id: IndexMap<String, &JsonMap<String, Value>> = IndexMap::new();
    for hole in &holes {
        if let Some(id) = hole.get("id").and_then(Value::as_str) {
            by_id.insert(id.to_string(), hole);
        }
    }
    let ctx = _Context::__init__(geometry, _part_frame(geometry));
    let excluded: BTreeSet<i64> = BTreeSet::new();
    let candidates: Vec<JsonMap<String, Value>> = _countersink_features(&ctx, &holes, &excluded)
        .into_iter()
        .filter(|row| {
            let Some(nominal) = row.get("nominal").and_then(Value::as_object) else {
                return false;
            };
            let Some(angle) = nominal.get("angle_deg").and_then(Value::as_f64) else {
                return false;
            };
            let Some(depth) = nominal.get("depth_mm").and_then(Value::as_f64) else {
                return false;
            };
            (60.0..=130.0).contains(&angle) && depth <= thickness + 1e-4
        })
        .collect();

    let mut neighbours: BTreeMap<i64, BTreeSet<i64>> = BTreeMap::new();
    for &(first, second) in &geometry.face_adjacency {
        neighbours.entry(first).or_default().insert(second);
        neighbours.entry(second).or_default().insert(first);
    }

    let mut plane_pairs: Vec<(i64, i64)> = Vec::new();
    for p in pairs {
        if p.get("kind").and_then(Value::as_str) == Some("plane") {
            if let (Some(first), Some(second)) = (
                p.get("first").and_then(Value::as_i64),
                p.get("second").and_then(Value::as_i64),
            ) {
                plane_pairs.push((first, second));
            }
        }
    }

    let mut cones_by_hole: IndexMap<String, BTreeSet<i64>> = IndexMap::new();
    for row in &candidates {
        if let Some(hole_id) = row.get("hole_id").and_then(Value::as_str) {
            let entry = cones_by_hole.entry(hole_id.to_string()).or_default();
            if let Some(fids) = row.get("face_ids").and_then(Value::as_array) {
                for fid in fids {
                    if let Some(id) = fid.as_i64() {
                        entry.insert(id);
                    }
                }
            }
        }
    }

    let mut result: Vec<JsonMap<String, Value>> = Vec::new();
    for row in candidates {
        let Some(hole_id) = row.get("hole_id").and_then(Value::as_str) else {
            continue;
        };
        let Some(hole) = by_id.get(hole_id).copied() else {
            continue;
        };
        let Some(axis_raw) = vec3_from_value(hole.get("axis_direction")) else {
            continue;
        };
        let Some(axis) = unit(axis_raw) else {
            continue;
        };
        let Some(cone) = row
            .get("face_ids")
            .and_then(Value::as_array)
            .and_then(|a| a.first())
            .and_then(Value::as_i64)
        else {
            continue;
        };
        let mut hole_faces: BTreeSet<i64> = BTreeSet::new();
        if let Some(arr) = hole.get("cylindrical_face_ids").and_then(Value::as_array) {
            for v in arr {
                if let Some(id) = v.as_i64() {
                    hole_faces.insert(id);
                }
            }
        }
        if hole_faces.is_empty() {
            if let Some(id) = hole.get("cylindrical_face_id").and_then(Value::as_i64) {
                hole_faces.insert(id);
            }
        }
        let mut wall_faces = hole_faces.clone();
        if let Some(cones) = cones_by_hole.get(hole_id) {
            wall_faces.extend(cones.iter().copied());
        }

        let mut matched = false;
        for &(first, second) in &plane_pairs {
            for (near, far) in [(first, second), (second, first)] {
                let normal_value = geometry
                    .face_features
                    .get(near as usize)
                    .and_then(|f| f.normal);
                let normal = normal_value.and_then(unit);
                let cone_has_near = neighbours
                    .get(&cone)
                    .map(|s| s.contains(&near))
                    .unwrap_or(false);
                let wall_has_far = wall_faces.iter().any(|face| {
                    neighbours
                        .get(face)
                        .map(|s| s.contains(&far))
                        .unwrap_or(false)
                });
                if let Some(n) = normal {
                    if dot(axis, n).abs() >= 1.0 - 1e-6 && cone_has_near && wall_has_far {
                        let mut out_row = row.clone();
                        out_row.insert(
                            "hole_face_ids".to_string(),
                            Value::Array(hole_faces.iter().map(|&id| Value::from(id)).collect()),
                        );
                        out_row.insert("panel_face_id".to_string(), Value::from(near));
                        out_row.insert("opposite_face_id".to_string(), Value::from(far));
                        result.push(out_row);
                        matched = true;
                        break;
                    }
                }
            }
            if matched {
                break;
            }
        }
    }
    result
}

// py: classifier/sheet_countersinks.py::prepare_cut_contours @ c0bf7ba837d3
pub fn prepare_cut_contours(
    pattern: &mut JsonMap<String, Value>,
    countersinks: &[JsonMap<String, Value>],
) -> Option<Vec<JsonMap<String, Value>>> {
    let loops_len = pattern
        .get("internal_contours")
        .and_then(Value::as_array)
        .map(|a| a.len())
        .unwrap_or(0);
    let sources_len = pattern
        .get("internal_contour_sources")
        .and_then(Value::as_array)
        .map(|a| a.len())
        .unwrap_or(0);
    if loops_len != sources_len {
        return None;
    }

    let loops_snapshot: Vec<Vec<(f64, f64)>> = pattern
        .get("internal_contours")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .map(|loop_v| {
                    loop_v
                        .as_array()
                        .map(|pts| {
                            pts.iter()
                                .filter_map(|p| {
                                    let pa = p.as_array()?;
                                    Some((pa.first()?.as_f64()?, pa.get(1)?.as_f64()?))
                                })
                                .collect()
                        })
                        .unwrap_or_default()
                })
                .collect()
        })
        .unwrap_or_default();

    let source_walls: Vec<BTreeSet<i64>> = pattern
        .get("internal_contour_sources")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .map(|src| {
                    src.as_object()
                        .and_then(|o| o.get("wall_face_ids"))
                        .and_then(Value::as_array)
                        .map(|a| a.iter().filter_map(Value::as_i64).collect())
                        .unwrap_or_default()
                })
                .collect()
        })
        .unwrap_or_default();

    let mut groups: IndexMap<String, Vec<&JsonMap<String, Value>>> = IndexMap::new();
    for row in countersinks {
        let hole_id = row
            .get("hole_id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        groups.entry(hole_id).or_default().push(row);
    }

    struct PendingChange<'a> {
        index: usize,
        circle: Value,
        faces: BTreeSet<i64>,
        rows: Vec<&'a JsonMap<String, Value>>,
        center: (f64, f64),
        hole_id: String,
    }

    let mut changes: Vec<PendingChange<'_>> = Vec::new();
    let mut used_indexes: BTreeSet<usize> = BTreeSet::new();

    for (hole_id, rows) in groups {
        let mut faces: BTreeSet<i64> = BTreeSet::new();
        for row in &rows {
            if let Some(a) = row.get("face_ids").and_then(Value::as_array) {
                for v in a {
                    if let Some(id) = v.as_i64() {
                        faces.insert(id);
                    }
                }
            }
            if let Some(a) = row.get("hole_face_ids").and_then(Value::as_array) {
                for v in a {
                    if let Some(id) = v.as_i64() {
                        faces.insert(id);
                    }
                }
            }
        }
        let indexes: Vec<usize> = source_walls
            .iter()
            .enumerate()
            .filter_map(|(i, sw)| {
                if faces.iter().any(|f| sw.contains(f)) {
                    Some(i)
                } else {
                    None
                }
            })
            .collect();
        if indexes.len() != 1 {
            return None;
        }
        let index = indexes[0];
        if used_indexes.contains(&index) {
            return None;
        }
        used_indexes.insert(index);
        let points = &loops_snapshot[index];
        if points.len() < 8 {
            return None;
        }
        let x0 = points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
        let x1 = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
        let y0 = points.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
        let y1 = points.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
        let center = ((x0 + x1) / 2.0, (y0 + y1) / 2.0);
        let radius = ((x1 - x0) + (y1 - y0)) / 4.0;
        let tolerance = 0.01_f64.max(radius * 0.005);
        if points
            .iter()
            .any(|&point| (dist2d(point, center) - radius).abs() > tolerance)
        {
            return None;
        }
        let diameter = rows[0]
            .get("nominal")
            .and_then(Value::as_object)
            .and_then(|n| n.get("hole_diameter_mm"))
            .and_then(Value::as_f64)?;
        let mut possible: Vec<f64> = vec![diameter];
        for row in &rows {
            if let Some(maj) = row
                .get("nominal")
                .and_then(Value::as_object)
                .and_then(|n| n.get("major_diameter_mm"))
                .and_then(Value::as_f64)
            {
                possible.push(maj);
            }
        }
        if !possible
            .iter()
            .any(|&size| (2.0 * radius - size).abs() <= 2.0 * tolerance)
        {
            return None;
        }
        let mut circle_pts: Vec<Value> = Vec::with_capacity(64);
        for i in 0..64 {
            let theta = 2.0 * std::f64::consts::PI * (i as f64) / 64.0;
            let cx = py_round(center.0 + diameter / 2.0 * theta.cos(), 6);
            let cy = py_round(center.1 + diameter / 2.0 * theta.sin(), 6);
            circle_pts.push(Value::Array(vec![Value::from(cx), Value::from(cy)]));
        }
        changes.push(PendingChange {
            index,
            circle: Value::Array(circle_pts),
            faces,
            rows,
            center,
            hole_id,
        });
    }

    let mut annotations: Vec<JsonMap<String, Value>> = Vec::new();
    for ch in changes {
        if let Some(loops_arr) = pattern
            .get_mut("internal_contours")
            .and_then(Value::as_array_mut)
        {
            if ch.index < loops_arr.len() {
                loops_arr[ch.index] = ch.circle;
            }
        }
        if let Some(curves_arr) = pattern
            .get_mut("internal_contour_curves")
            .and_then(Value::as_array_mut)
        {
            if ch.index < curves_arr.len() {
                if let Some(d_val) = ch
                    .rows
                    .first()
                    .and_then(|r| r.get("pilot_diameter_mm"))
                    .and_then(Value::as_f64)
                    .filter(|d| *d > 1e-6)
                {
                    curves_arr[ch.index] = crate::contour_curves::contour_curve_to_value(
                        &crate::contour_curves::ContourCurve::Circle {
                            center: [ch.center.0, ch.center.1],
                            radius: d_val * 0.5,
                        },
                    );
                } else {
                    curves_arr[ch.index] = Value::Null;
                }
            }
        }
        if let Some(sources_arr) = pattern
            .get_mut("internal_contour_sources")
            .and_then(Value::as_array_mut)
        {
            if let Some(src_obj) = sources_arr.get_mut(ch.index).and_then(Value::as_object_mut) {
                let mut merged: BTreeSet<i64> = src_obj
                    .get("wall_face_ids")
                    .and_then(Value::as_array)
                    .map(|a| a.iter().filter_map(Value::as_i64).collect())
                    .unwrap_or_default();
                merged.extend(ch.faces.iter().copied());
                src_obj.insert(
                    "wall_face_ids".to_string(),
                    Value::Array(merged.into_iter().map(Value::from).collect()),
                );
            }
        }
        for row in ch.rows {
            let mut ann = JsonMap::new();
            ann.insert("hole_id".to_string(), Value::String(ch.hole_id.clone()));
            ann.insert("contour_index".to_string(), Value::from(ch.index as i64));
            ann.insert(
                "center".to_string(),
                Value::Array(vec![
                    Value::from(py_round(ch.center.0, 6)),
                    Value::from(py_round(ch.center.1, 6)),
                ]),
            );
            ann.insert(
                "face_ids".to_string(),
                row.get("face_ids").cloned().unwrap_or(Value::Array(vec![])),
            );
            ann.insert(
                "panel_face_id".to_string(),
                row.get("panel_face_id").cloned().unwrap_or(Value::Null),
            );
            if let Some(nom) = row.get("nominal").and_then(Value::as_object) {
                for (k, v) in nom {
                    ann.insert(k.clone(), v.clone());
                }
            }
            annotations.push(ann);
        }
    }

    let validation = pattern
        .entry("validation".to_string())
        .or_insert_with(|| Value::Object(JsonMap::new()));
    if let Some(val_obj) = validation.as_object_mut() {
        val_obj.insert(
            "countersink_cut_contours".to_string(),
            Value::String("minor_hole_diameters".to_string()),
        );
    }
    Some(annotations)
}
