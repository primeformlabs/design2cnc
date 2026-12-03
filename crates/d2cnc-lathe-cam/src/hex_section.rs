//! A regular hex section on round stock (step-classifier#223).
//!
//! The lathe cannot turn six flats. It turns the hex section to its across-corners diameter, and
//! the VMC mills the six flats after turning (the milling handoff). The turning target of such a
//! part is the revolution of its section at a hex corner: that section is a section of the part,
//! so a revolution that holds the part holds it too (`section_target.turning_target_loops`).

use std::collections::BTreeSet;
use std::f64::consts::PI;

use d2cnc_classifier::models::{FaceFeature, StepGeometry};
use sc_occ::BRepBndLib::brepbndlib;
use sc_occ::Bnd::Bnd_Box;
use sc_occ::TopAbs::TopAbs_FACE;
use sc_occ::TopExp::topexp;
use sc_occ::TopTools::TopTools_IndexedMapOfShape;
use sc_py::{py_round, py_sum_f64, IndexMap, IndexSet, JsonMap, ScError, ScResult, Value};

/// A plane is parallel to the spindle axis when its normal has no Z part (within this value).
pub const AXIS_TOL: f64 = 1e-8;

fn ieee_remainder(x: f64, y: f64) -> f64 {
    x - (x / y).round_ties_even() * y
}

fn value_to_i64(v: &Value) -> Option<i64> {
    v.as_i64()
        .or_else(|| v.as_u64().and_then(|u| i64::try_from(u).ok()))
}

fn value_to_f64(v: &Value) -> Option<f64> {
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

fn get_i64_list(map: &JsonMap<String, Value>, key: &str) -> Vec<i64> {
    match map.get(key) {
        Some(Value::Array(arr)) => arr.iter().filter_map(value_to_i64).collect(),
        _ => Vec::new(),
    }
}

fn get_str_list(map: &JsonMap<String, Value>, key: &str) -> Vec<String> {
    match map.get(key) {
        Some(Value::Array(arr)) => arr
            .iter()
            .filter_map(|v| v.as_str().map(ToString::to_string))
            .collect(),
        _ => Vec::new(),
    }
}

fn get_f64_list(map: &JsonMap<String, Value>, key: &str) -> Vec<f64> {
    match map.get(key) {
        Some(Value::Array(arr)) => arr.iter().filter_map(value_to_f64).collect(),
        _ => Vec::new(),
    }
}

fn sorted_pair(first: i64, second: i64) -> (i64, i64) {
    if first <= second {
        (first, second)
    } else {
        (second, first)
    }
}

// py: lathe_cam/hex_section.py::_flat @ e5693cb511fb
pub fn _flat(face: &FaceFeature) -> Option<(f64, f64)> {
    if face.surface_type != "plane" {
        return None;
    }
    let normal = face.normal?;
    if normal.2.abs() > AXIS_TOL {
        return None;
    }
    let (mut nx, mut ny) = (normal.0, normal.1);
    let norm = sc_py::py_hypot(nx, ny);
    let mut distance = (face.center.0 * nx + face.center.1 * ny) / norm;
    if distance.abs() < 1e-6 {
        return None;
    }
    if distance < 0.0 {
        nx = -nx;
        ny = -ny;
        distance = -distance;
    }
    Some((ny.atan2(nx), distance))
}

// py: lathe_cam/hex_section.py::_z_range @ d9f1e3b32bdc
pub fn _z_range(geometry: &StepGeometry, face_ids: &[i64]) -> ScResult<(f64, f64)> {
    let shape = geometry
        .shape_ref()
        .ok_or_else(|| ScError::ValueError("geometry.shape is None".to_string()))?;
    let mut faces = TopTools_IndexedMapOfShape::new();
    topexp::MapShapes(shape, TopAbs_FACE, &mut faces)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
    for &fid in face_ids {
        let mut box_ = Bnd_Box::new();
        let face_shape = faces
            .FindKey((fid + 1) as i32)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        brepbndlib::AddOptimal_with(&face_shape, &mut box_, false, false)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let (_x0, _y0, z0, _x1, _y1, z1) = box_
            .Get()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        low = low.min(z0);
        high = high.max(z1);
    }
    Ok((low, high))
}

// py: lathe_cam/hex_section.py::regular_hex_sections @ 0f6ed5ca3045
pub fn regular_hex_sections(
    geometry: &StepGeometry,
    features: &[JsonMap<String, Value>],
) -> ScResult<Vec<JsonMap<String, Value>>> {
    if !features
        .iter()
        .any(|feature| feature.get("kind").and_then(Value::as_str) == Some("flat"))
    {
        return Ok(Vec::new());
    }
    let mut by_id: IndexMap<i64, &FaceFeature> = IndexMap::new();
    for face in &geometry.face_features {
        by_id.insert(face.index, face);
    }
    let mut flats: Vec<(&JsonMap<String, Value>, i64, f64, f64)> = Vec::new();
    for feature in features {
        let faces = get_i64_list(feature, "source_face_ids");
        if feature.get("kind").and_then(Value::as_str) != Some("flat")
            || faces.len() != 1
            || !by_id.contains_key(&faces[0])
        {
            continue;
        }
        let measured = _flat(by_id[&faces[0]]);
        if let Some((angle, distance)) = measured {
            flats.push((feature, faces[0], angle, distance));
        }
    }
    let mut out: Vec<JsonMap<String, Value>> = Vec::new();
    let mut used: IndexSet<i64> = IndexSet::new();
    for &(_feature, fid, angle, apothem) in &flats {
        if used.contains(&fid) {
            continue;
        }
        let tolerance = (1e-6_f64).max(apothem * 1e-7);
        let mut group: Vec<(&JsonMap<String, Value>, i64, f64, f64)> = Vec::new();
        for k in 0..6 {
            let want = angle + (k as f64) * PI / 3.0;
            let matched = flats.iter().copied().find(|f| {
                !used.contains(&f.1)
                    && (f.3 - apothem).abs() <= tolerance
                    && ieee_remainder(f.2 - want, 2.0 * PI).abs() <= 1e-6
            });
            match matched {
                None => break,
                Some(m) => group.push(m),
            }
        }
        let unique_fids: IndexSet<i64> = group.iter().map(|g| g.1).collect();
        if group.len() != 6 || unique_fids.len() != 6 {
            continue;
        }
        for g in &group {
            used.insert(g.1);
        }
        let mut face_ids: Vec<i64> = group.iter().map(|g| g.1).collect();
        face_ids.sort();
        let (low, high) = _z_range(geometry, &face_ids)?;
        let start = group
            .iter()
            .map(|g| ieee_remainder(g.2, 2.0 * PI))
            .fold(f64::INFINITY, f64::min);
        let mut feature_ids: Vec<Value> = Vec::with_capacity(group.len());
        for g in &group {
            let fid_val =
                g.0.get("feature_id")
                    .ok_or_else(|| ScError::KeyError("feature_id".to_string()))?;
            feature_ids.push(fid_val.clone());
        }
        let corner_angles_rad: Vec<Value> = (0..6)
            .map(|k| Value::from(start + PI / 6.0 + (k as f64) * PI / 3.0))
            .collect();
        let mut row = JsonMap::new();
        row.insert("feature_ids".to_string(), Value::Array(feature_ids));
        row.insert(
            "face_ids".to_string(),
            Value::Array(face_ids.into_iter().map(Value::from).collect()),
        );
        row.insert("across_flats_mm".to_string(), Value::from(2.0 * apothem));
        row.insert(
            "across_corners_mm".to_string(),
            Value::from(4.0 * apothem / 3.0_f64.sqrt()),
        );
        row.insert("z_from_mm".to_string(), Value::from(low));
        row.insert("z_to_mm".to_string(), Value::from(high));
        row.insert("length_mm".to_string(), Value::from(high - low));
        row.insert("normal_angle_rad".to_string(), Value::from(start));
        row.insert(
            "corner_angles_rad".to_string(),
            Value::Array(corner_angles_rad),
        );
        out.push(row);
    }
    // Six small corner chamfers can have normals 60 degrees apart, just like
    // the six main sides. Both sets then describe the same axial section, not
    // two hexagons. Require the faces to alternate around the boundary before
    // treating two groups as competitors. If neither set is dominant, keep the
    // individual flats and do not claim that either set proves a hexagon.
    let adjacency: IndexSet<(i64, i64)> = geometry
        .face_adjacency
        .iter()
        .map(|&(first, second)| sorted_pair(first, second))
        .collect();
    let mut discard: IndexSet<usize> = IndexSet::new();
    let mut related: IndexMap<usize, BTreeSet<String>> = IndexMap::new();
    for (index, row) in out.iter().enumerate() {
        let ids: BTreeSet<String> = get_str_list(row, "feature_ids").into_iter().collect();
        related.insert(index, ids);
    }
    for i in 0..out.len() {
        for j in (i + 1)..out.len() {
            let first = &out[i];
            let second = &out[j];
            let first_z_from = first.get("z_from_mm").and_then(value_to_f64).unwrap_or(0.0);
            let second_z_from = second
                .get("z_from_mm")
                .and_then(value_to_f64)
                .unwrap_or(0.0);
            let first_z_to = first.get("z_to_mm").and_then(value_to_f64).unwrap_or(0.0);
            let second_z_to = second.get("z_to_mm").and_then(value_to_f64).unwrap_or(0.0);
            let first_angle = first
                .get("normal_angle_rad")
                .and_then(value_to_f64)
                .unwrap_or(0.0);
            let second_angle = second
                .get("normal_angle_rad")
                .and_then(value_to_f64)
                .unwrap_or(0.0);
            if (first_z_from - second_z_from).abs() > 1e-6
                || (first_z_to - second_z_to).abs() > 1e-6
                || (ieee_remainder(first_angle - second_angle, PI / 3.0).abs() - PI / 6.0).abs()
                    > 1e-6
            {
                continue;
            }
            let first_faces = get_i64_list(first, "face_ids");
            let second_faces = get_i64_list(second, "face_ids");
            let mut alternating = first_faces.iter().all(|&face| {
                second_faces
                    .iter()
                    .filter(|&&other| adjacency.contains(&sorted_pair(face, other)))
                    .count()
                    >= 2
            });
            alternating &= second_faces.iter().all(|&face| {
                first_faces
                    .iter()
                    .filter(|&&other| adjacency.contains(&sorted_pair(face, other)))
                    .count()
                    >= 2
            });
            if !alternating {
                continue;
            }
            let first_area = py_sum_f64(first_faces.iter().map(|face| by_id[face].area), 0.0);
            let second_area = py_sum_f64(second_faces.iter().map(|face| by_id[face].area), 0.0);
            let first_fids = get_str_list(first, "feature_ids");
            let second_fids = get_str_list(second, "feature_ids");
            if first_area > 2.0 * second_area {
                discard.insert(j);
                if let Some(set) = related.get_mut(&i) {
                    set.extend(second_fids);
                }
            } else if second_area > 2.0 * first_area {
                discard.insert(i);
                if let Some(set) = related.get_mut(&j) {
                    set.extend(first_fids);
                }
            } else {
                discard.insert(i);
                discard.insert(j);
            }
        }
    }
    let mut groups: Vec<JsonMap<String, Value>> = Vec::new();
    for (index, row) in out.into_iter().enumerate() {
        if discard.contains(&index) {
            continue;
        }
        let mut ids = related.shift_remove(&index).unwrap_or_default();
        let mut faces: IndexSet<i64> = IndexSet::new();
        for feature in features {
            let matches_id = feature
                .get("feature_id")
                .and_then(Value::as_str)
                .map(|fid| ids.contains(fid))
                .unwrap_or(false);
            if matches_id {
                for face in get_i64_list(feature, "source_face_ids") {
                    faces.insert(face);
                }
            }
        }
        let row_z_from = row.get("z_from_mm").and_then(value_to_f64).unwrap_or(0.0);
        let row_z_to = row.get("z_to_mm").and_then(value_to_f64).unwrap_or(0.0);
        // An end shoulder with a complete ring of blends belongs to the hex,
        // not to a separate milled slot. Keep it as an engine feature, but link
        // it to the group for the customer description.
        for feature in features {
            let normal = get_f64_list(feature, "normal");
            let origin = get_f64_list(feature, "origin");
            let source: IndexSet<i64> = get_i64_list(feature, "source_face_ids")
                .into_iter()
                .collect();
            let raw_fid = feature
                .get("feature_id")
                .and_then(Value::as_str)
                .unwrap_or("");
            let floor_id = raw_fid.strip_prefix("mill:").unwrap_or(raw_fid);
            let is_digit = !floor_id.is_empty() && floor_id.chars().all(|c| c.is_ascii_digit());
            if feature.get("kind").and_then(Value::as_str) != Some("slot_floor")
                || normal.len() != 3
                || origin.len() != 3
                || (normal[2].abs() - 1.0).abs() > AXIS_TOL
                || !is_digit
            {
                continue;
            }
            let floor_num: i64 = match floor_id.parse() {
                Ok(n) => n,
                Err(_) => continue,
            };
            let blends: Vec<i64> = source.into_iter().filter(|&s| s != floor_num).collect();
            let all_cyl_adj = blends.len() >= 6
                && blends.iter().all(|&face| {
                    by_id
                        .get(&face)
                        .map(|f| {
                            f.surface_type == "cylinder"
                                && faces
                                    .iter()
                                    .any(|&flat| adjacency.contains(&sorted_pair(face, flat)))
                        })
                        .unwrap_or(false)
                });
            if all_cyl_adj {
                let max_radius = blends
                    .iter()
                    .map(|face| by_id[face].radius.unwrap_or(0.0))
                    .fold(f64::NEG_INFINITY, f64::max);
                if (origin[2] - row_z_from)
                    .abs()
                    .min((origin[2] - row_z_to).abs())
                    <= max_radius + 1e-6
                {
                    if let Some(fid) = feature.get("feature_id").and_then(Value::as_str) {
                        ids.insert(fid.to_string());
                    }
                }
            }
        }
        let mut group_row = row;
        let presentation_ids: Vec<Value> = ids.into_iter().map(Value::from).collect();
        group_row.insert(
            "presentation_feature_ids".to_string(),
            Value::Array(presentation_ids),
        );
        groups.push(group_row);
    }
    Ok(groups)
}

// py: lathe_cam/hex_section.py::handoff_values @ bf007b9c3648
pub fn handoff_values(
    hexes: &[JsonMap<String, Value>],
) -> ScResult<IndexMap<String, JsonMap<String, Value>>> {
    let mut values: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    for hexagon in hexes {
        let pres = get_str_list(hexagon, "presentation_feature_ids");
        let fids = get_str_list(hexagon, "feature_ids");
        let group = if !pres.is_empty() { pres } else { fids.clone() };
        let across_flats = hexagon
            .get("across_flats_mm")
            .and_then(value_to_f64)
            .ok_or_else(|| ScError::KeyError("across_flats_mm".to_string()))?;
        let across_corners = hexagon
            .get("across_corners_mm")
            .and_then(value_to_f64)
            .ok_or_else(|| ScError::KeyError("across_corners_mm".to_string()))?;
        let length = hexagon
            .get("length_mm")
            .and_then(value_to_f64)
            .ok_or_else(|| ScError::KeyError("length_mm".to_string()))?;
        let z_from = hexagon
            .get("z_from_mm")
            .and_then(value_to_f64)
            .ok_or_else(|| ScError::KeyError("z_from_mm".to_string()))?;
        let z_to = hexagon
            .get("z_to_mm")
            .and_then(value_to_f64)
            .ok_or_else(|| ScError::KeyError("z_to_mm".to_string()))?;
        let mut row = JsonMap::new();
        row.insert(
            "hex_feature_ids".to_string(),
            Value::Array(fids.iter().cloned().map(Value::from).collect()),
        );
        row.insert(
            "across_flats_mm".to_string(),
            Value::from(py_round(across_flats, 6)),
        );
        row.insert(
            "across_corners_mm".to_string(),
            Value::from(py_round(across_corners, 6)),
        );
        row.insert("length_mm".to_string(), Value::from(py_round(length, 6)));
        row.insert("z0_mm".to_string(), Value::from(py_round(z_from, 6)));
        row.insert("z1_mm".to_string(), Value::from(py_round(z_to, 6)));
        row.insert(
            "turned_diameter_mm".to_string(),
            Value::from(py_round(across_corners, 6)),
        );
        let group_arr = Value::Array(group.iter().cloned().map(Value::from).collect());
        for feature_id in &group {
            let mut entry = JsonMap::new();
            entry.insert("hex_group_feature_ids".to_string(), group_arr.clone());
            entry.insert(
                "hex_group_across_flats_mm".to_string(),
                Value::from(py_round(across_flats, 6)),
            );
            entry.insert(
                "hex_group_length_mm".to_string(),
                Value::from(py_round(length, 6)),
            );
            values.insert(feature_id.clone(), entry);
        }
        for feature_id in &fids {
            let entry = values.entry(feature_id.clone()).or_default();
            for (k, v) in &row {
                entry.insert(k.clone(), v.clone());
            }
        }
    }
    Ok(values)
}
