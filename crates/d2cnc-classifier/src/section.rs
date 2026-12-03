//! Conservative stock-section recognition from nominal face topology.

use std::collections::{BTreeMap, BTreeSet};

use sc_py::{py_round, py_sum_f64, JsonMap, PyFloat, Value};

use crate::boundary_extent::boundary_interval;
use crate::models::{FaceFeature, StepGeometry};
use crate::profile_geometry::{
    axis_candidates, cross, dot, face_interval, line_distance, parallel, sub,
};
use crate::unfold_test::{_dominant_thickness_cluster, _thickness_pairs};

// A rolled angle with a sharp inside corner (d2o#1754): the wall is at least 5 % of the longer leg
// and at most 25 % of the shorter leg (EN 10056-1 and IS 808 angles: 20x20x3 to 250x250x35, unequal
// 200x100x10). A thinner L is bent sheet drawn with a zero bend radius; a thicker L is a block.
pub const SHARP_ANGLE_MIN_WALL_TO_LONG_LEG: f64 = 0.05;
pub const SHARP_ANGLE_MAX_WALL_TO_SHORT_LEG: f64 = 0.25;

// An angle has 6 profile planes and 2 end planes; a channel 8 and 2.
pub const SHORT_SECTION_MAX_PLANES: usize = 12;

fn vec3_to_val(v: (f64, f64, f64)) -> Value {
    Value::Array(vec![Value::from(v.0), Value::from(v.1), Value::from(v.2)])
}

// py: classifier/section.py::_skin_groups @ ba8a089d3d3b
pub fn _skin_groups<'a>(faces: &'a [FaceFeature], surface_type: &str) -> Vec<Vec<&'a FaceFeature>> {
    let mut groups: Vec<Vec<&'a FaceFeature>> = Vec::new();
    for face in faces {
        if face.surface_type != surface_type
            || face.axis_direction.is_none()
            || face.axis_origin.is_none()
            || face.radius.unwrap_or(0.0) == 0.0
        {
            continue;
        }
        let f_dir = face.axis_direction.unwrap();
        let f_orig = face.axis_origin.unwrap();
        let matched = groups.iter_mut().find(|g| {
            let g0 = g[0];
            let Some(g_orig) = g0.axis_origin else {
                return false;
            };
            parallel(face.axis_direction, g0.axis_direction)
                && line_distance(f_orig, g_orig, f_dir) <= 1e-4
                && (surface_type != "torus"
                    || (dot(sub(f_orig, g_orig), f_dir).abs() <= 1e-4
                        && (face.angular_span.unwrap_or(0.0) - g0.angular_span.unwrap_or(0.0))
                            .abs()
                            <= 1e-4))
        });
        if let Some(m) = matched {
            m.push(face);
        } else {
            groups.push(vec![face]);
        }
    }
    groups
}

// py: classifier/section.py::_tube_pair @ e58c5273a2c2
pub fn _tube_pair(group: &[&FaceFeature]) -> Option<(f64, f64, f64)> {
    let mut radii_set: BTreeSet<PyFloat> = BTreeSet::new();
    for f in group {
        radii_set.insert(PyFloat(py_round(f.radius?, 6)));
    }
    let radii: Vec<f64> = radii_set.into_iter().map(|r| r.0).collect();
    if radii.len() != 2 {
        return None;
    }
    let inside = radii[0];
    let outside = radii[1];
    let wall = outside - inside;
    if inside <= 0.0 || wall <= 0.0 || wall > (0.2 * outside).min(6.0) + 1e-6 {
        return None;
    }
    Some((inside, outside, wall))
}

// py: classifier/section.py::_full_tube @ bb17e08a272e
pub fn _full_tube(group: &[&FaceFeature]) -> Option<(f64, f64, f64)> {
    let pair = _tube_pair(group)?;
    let tau = 2.0 * std::f64::consts::PI;
    for radius in [pair.0, pair.1] {
        let span_sum = py_sum_f64(
            group.iter().filter_map(|f| {
                if (f.radius.unwrap_or(0.0) - radius).abs() <= 1e-5 {
                    Some(f.angular_span.unwrap_or(0.0))
                } else {
                    None
                }
            }),
            0.0,
        );
        if (span_sum - tau).abs() > 0.02 {
            return None;
        }
    }
    // An open bore requires opposed material sides, not two exterior cylinders.
    let inside_ok = group
        .iter()
        .filter(|f| (f.radius.unwrap_or(0.0) - pair.0).abs() <= 1e-5)
        .all(|f| f.orientation == 1);
    let outside_ok = group
        .iter()
        .filter(|f| (f.radius.unwrap_or(0.0) - pair.1).abs() <= 1e-5)
        .all(|f| f.orientation == 0);
    if !inside_ok || !outside_ok {
        return None;
    }
    Some(pair)
}

// py: classifier/section.py::_feature_rows @ 36321cc85bf4
pub fn _feature_rows(
    _geometry: &StepGeometry,
    faces: &[FaceFeature],
    axis: (f64, f64, f64),
    extent: (f64, f64),
    od: Option<f64>,
) -> Option<(Vec<JsonMap<String, Value>>, Vec<JsonMap<String, Value>>)> {
    let mut holes: Vec<JsonMap<String, Value>> = Vec::new();
    let mut copes: Vec<JsonMap<String, Value>> = Vec::new();
    for group in _skin_groups(faces, "cylinder") {
        if !group.iter().all(|f| f.orientation == 1) {
            return None;
        }
        let radii: BTreeSet<PyFloat> = group
            .iter()
            .filter_map(|f| f.radius.map(|r| PyFloat(py_round(r, 5))))
            .collect();
        if radii.len() != 1 {
            return None;
        }
        let face = group[0];
        let diameter = 2.0 * face.radius?;
        let position = dot(face.center, axis);
        let at_end = (position - extent.0).abs().min((position - extent.1).abs())
            <= (diameter / 2.0).max(1e-5);
        let mut fids: Vec<i64> = group.iter().map(|f| f.index).collect();
        fids.sort();
        let mut row = JsonMap::new();
        row.insert(
            "face_ids".to_string(),
            Value::Array(fids.into_iter().map(Value::from).collect()),
        );
        row.insert("diameter_mm".to_string(), Value::from(diameter));
        row.insert(
            "axis_origin".to_string(),
            face.axis_origin.map(vec3_to_val).unwrap_or(Value::Null),
        );
        row.insert(
            "axis_direction".to_string(),
            face.axis_direction.map(vec3_to_val).unwrap_or(Value::Null),
        );
        // The hole centre along the stock, from the start of the length (d2o#1754).
        row.insert("position_mm".to_string(), Value::from(position - extent.0));
        let alignment = dot(face.axis_direction?, axis).abs();
        if let Some(od_val) = od {
            if at_end && alignment < 1.0 - 1e-6 && (diameter - od_val).abs() <= 1.0 + 1e-6 {
                copes.push(row);
                continue;
            }
        }
        if alignment > 1e-6 {
            return None;
        }
        holes.push(row);
    }
    Some((holes, copes))
}

// py: classifier/section.py::_closed_four_corner_ring @ 071450ed9c93
pub fn _closed_four_corner_ring(
    geometry: &StepGeometry,
    profile: &[FaceFeature],
    plane_pairs: &[JsonMap<String, Value>],
) -> bool {
    if plane_pairs.len() != 4 {
        return false;
    }
    let faces: BTreeMap<i64, &FaceFeature> = profile.iter().map(|f| (f.index, f)).collect();
    let mut paired: BTreeSet<i64> = BTreeSet::new();
    for p in plane_pairs {
        for k in ["first", "second"] {
            if let Some(idx) = p.get(k).and_then(Value::as_i64) {
                paired.insert(idx);
            }
        }
    }
    let mut normals: Vec<(f64, f64, f64)> = Vec::new();
    for p in plane_pairs {
        let Some(fid) = p.get("first").and_then(Value::as_i64) else {
            return false;
        };
        let Some(n) = faces.get(&fid).and_then(|f| f.normal) else {
            return false;
        };
        if !normals.iter().any(|&other| parallel(Some(n), Some(other))) {
            normals.push(n);
        }
    }
    if normals.len() != 2 || dot(normals[0], normals[1]).abs() > 1e-6 {
        return false;
    }
    // Each skin must form its own closed loop. Corner cylinders may join planes.
    let mut graph: BTreeMap<i64, BTreeSet<i64>> =
        faces.keys().map(|&i| (i, BTreeSet::new())).collect();
    for &(a, b) in &geometry.face_adjacency {
        if graph.contains_key(&a) && graph.contains_key(&b) {
            graph.get_mut(&a).unwrap().insert(b);
            graph.get_mut(&b).unwrap().insert(a);
        }
    }
    let mut seen: BTreeSet<i64> = BTreeSet::new();
    let mut loops: Vec<BTreeSet<i64>> = Vec::new();
    for &start in &paired {
        if seen.contains(&start) {
            continue;
        }
        let mut stack = vec![start];
        let mut component: BTreeSet<i64> = BTreeSet::new();
        while let Some(current) = stack.pop() {
            if component.insert(current) {
                if let Some(nbrs) = graph.get(&current) {
                    for &nbr in nbrs {
                        if !component.contains(&nbr) {
                            stack.push(nbr);
                        }
                    }
                }
            }
        }
        seen.extend(component.iter().copied());
        let paired_count = component.iter().filter(|id| paired.contains(id)).count();
        if paired_count == 4
            && component
                .iter()
                .all(|id| graph.get(id).map(|s| s.len()).unwrap_or(0) == 2)
        {
            loops.push(component);
        }
    }
    loops.len() == 2
}

// py: classifier/section.py::_concave_corner @ 62d093e93cea
pub fn _concave_corner(a: &FaceFeature, b: &FaceFeature) -> Option<bool> {
    let na = a.oriented_normal?;
    let nb = b.oriented_normal?;
    Some(dot(sub(b.center, a.center), na) > 1e-6 && dot(sub(a.center, b.center), nb) > 1e-6)
}

// py: classifier/section.py::_open_rolled_kind @ f9e004e9e30c
pub fn _open_rolled_kind(
    geometry: &StepGeometry,
    profile: &[FaceFeature],
    plane_pairs: &[JsonMap<String, Value>],
    cylinder_pairs: &[JsonMap<String, Value>],
    wall: Option<f64>,
    size: Option<&[f64]>,
) -> Option<&'static str> {
    if !matches!(plane_pairs.len(), 2 | 3) || !cylinder_pairs.is_empty() {
        return None;
    }
    let mut paired: BTreeSet<i64> = BTreeSet::new();
    for p in plane_pairs {
        for k in ["first", "second"] {
            if let Some(idx) = p.get(k).and_then(Value::as_i64) {
                paired.insert(idx);
            }
        }
    }
    let faces: BTreeMap<i64, &FaceFeature> = profile.iter().map(|f| (f.index, f)).collect();
    let links: BTreeSet<(i64, i64)> = geometry
        .face_adjacency
        .iter()
        .map(|&(a, b)| if a <= b { (a, b) } else { (b, a) })
        .collect();
    let roots_count = profile
        .iter()
        .filter(|f| {
            if f.surface_type != "cylinder" || f.orientation != 1 {
                return false;
            }
            let adj_paired = paired
                .iter()
                .filter(|&&i| {
                    let key = if i <= f.index {
                        (i, f.index)
                    } else {
                        (f.index, i)
                    };
                    links.contains(&key)
                })
                .count();
            adj_paired == 2
        })
        .count();
    let corners: Vec<(i64, i64)> = links
        .iter()
        .copied()
        .filter(|&(a, b)| {
            if !paired.contains(&a) || !paired.contains(&b) {
                return false;
            }
            let (Some(fa), Some(fb)) = (faces.get(&a), faces.get(&b)) else {
                return false;
            };
            let (Some(na), Some(nb)) = (fa.normal, fb.normal) else {
                return false;
            };
            dot(na, nb).abs() < 1e-6
        })
        .collect();
    let mut sharp_roots = 0usize;
    for &(a, b) in &corners {
        let Some(is_concave) = _concave_corner(faces[&a], faces[&b]) else {
            return None;
        };
        if is_concave {
            sharp_roots += 1;
        }
    }
    let heels = corners.len() - sharp_roots;
    if sharp_roots > 0 {
        let wall_val = wall.filter(|&w| w != 0.0)?;
        let sz = size.filter(|s| !s.is_empty())?;
        let min_sz = sz.iter().copied().fold(f64::INFINITY, f64::min);
        let max_sz = sz.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        if plane_pairs.len() != 2
            || min_sz <= 0.0
            || wall_val < SHARP_ANGLE_MIN_WALL_TO_LONG_LEG * max_sz - 1e-9
            || wall_val > SHARP_ANGLE_MAX_WALL_TO_SHORT_LEG * min_sz + 1e-9
        {
            return None;
        }
    }
    if roots_count + sharp_roots != plane_pairs.len() - 1 || heels != plane_pairs.len() - 1 {
        return None;
    }
    Some(if plane_pairs.len() == 2 {
        "angle"
    } else {
        "channel"
    })
}

// py: classifier/section.py::_short_open_section_faces @ 1abfa196fe23
pub fn _short_open_section_faces(geometry: &StepGeometry, axis: (f64, f64, f64)) -> bool {
    let mut planes = 0usize;
    for face in &geometry.face_features {
        if face.surface_type == "plane" && face.normal.is_some() {
            planes += 1;
        } else if face.surface_type == "cylinder" {
            if let Some(dir) = face.axis_direction {
                if !parallel(Some(dir), Some(axis)) && dot(dir, axis).abs() > 1e-6 {
                    return false;
                }
            } else {
                return false;
            }
        } else {
            return false;
        }
    }
    planes <= SHORT_SECTION_MAX_PLANES
}

// py: classifier/section.py::_skin_sides @ 9970bf92fcef
pub fn _skin_sides(
    group: &[&FaceFeature],
    pair: (f64, f64, f64),
) -> (BTreeSet<i64>, BTreeSet<i64>) {
    let inner: BTreeSet<i64> = group
        .iter()
        .filter(|f| (f.radius.unwrap_or(0.0) - pair.0).abs() <= 1e-5)
        .map(|f| f.index)
        .collect();
    let outer: BTreeSet<i64> = group
        .iter()
        .filter(|f| (f.radius.unwrap_or(0.0) - pair.1).abs() <= 1e-5)
        .map(|f| f.index)
        .collect();
    (inner, outer)
}

// py: classifier/section.py::_ends_bridge_skins @ c7e0b202eb36
pub fn _ends_bridge_skins(
    geometry: &StepGeometry,
    ends: &[FaceFeature],
    skin_pairs: &[(BTreeSet<i64>, BTreeSet<i64>)],
) -> bool {
    let mut neighbors: BTreeMap<i64, BTreeSet<i64>> = ends
        .iter()
        .map(|end| (end.index, BTreeSet::new()))
        .collect();
    for &(a, b) in &geometry.face_adjacency {
        if let Some(set) = neighbors.get_mut(&a) {
            set.insert(b);
        }
        if let Some(set) = neighbors.get_mut(&b) {
            set.insert(a);
        }
    }
    for edge in &geometry.edge_features {
        for &fid in &edge.face_ids {
            if let Some(set) = neighbors.get_mut(&fid) {
                for &other in &edge.face_ids {
                    if other != fid {
                        set.insert(other);
                    }
                }
            }
        }
    }
    neighbors.values().all(|adjacent| {
        skin_pairs.iter().any(|(inner, outer)| {
            adjacent.iter().any(|id| inner.contains(id))
                && adjacent.iter().any(|id| outer.contains(id))
        })
    })
}

// py: classifier/section.py::section_profile_evidence @ b9cc589b0084
pub fn section_profile_evidence(geometry: &StepGeometry) -> Option<JsonMap<String, Value>> {
    if geometry.body_count != 1 || geometry.face_features.is_empty() {
        return None;
    }
    if let Some(bent) = _bent_tube(geometry) {
        return Some(bent);
    }
    let total_area = py_sum_f64(geometry.face_features.iter().map(|f| f.area), 0.0);
    if total_area <= 0.0 {
        return None;
    }
    for axis in axis_candidates(geometry) {
        // The profile faces are walls along the axis and must hold 95 % of the area: an axis whose
        // walls together hold less cannot pass, so no face span is measured for it.
        let walls = py_sum_f64(
            geometry.face_features.iter().filter_map(|f| {
                let is_wall = (f.surface_type == "plane"
                    && f.normal
                        .map(|n| dot(n, axis).abs() <= 1e-6)
                        .unwrap_or(false))
                    || (f.surface_type == "cylinder" && parallel(f.axis_direction, Some(axis)));
                if is_wall {
                    Some(f.area)
                } else {
                    None
                }
            }),
            0.0,
        );
        let short_candidate = _short_open_section_faces(geometry, axis);
        if walls / total_area < 0.95 - 1e-9 && !short_candidate {
            continue;
        }
        let Some(extent) = boundary_interval(geometry, axis, None) else {
            continue;
        };
        let length = extent.1 - extent.0;
        if length <= 0.0 {
            continue;
        }
        let mut profile: Vec<FaceFeature> = Vec::new();
        let mut ends: Vec<FaceFeature> = Vec::new();
        let mut other: Vec<FaceFeature> = Vec::new();
        for face in &geometry.face_features {
            let span = face_interval(geometry, face, axis);
            let covers = span
                .map(|s| s.1 - s.0 >= 0.9 * length - 1e-5)
                .unwrap_or(false);
            let longitudinal = (face.surface_type == "plane"
                && face
                    .normal
                    .map(|n| dot(n, axis).abs() <= 1e-6)
                    .unwrap_or(false))
                || (face.surface_type == "cylinder" && parallel(face.axis_direction, Some(axis)));
            if longitudinal && covers {
                profile.push(face.clone());
            } else if face.surface_type == "plane"
                && face
                    .normal
                    .map(|n| dot(n, axis).abs() > 1e-6)
                    .unwrap_or(false)
                && span.map(|s| s.1 - s.0 <= 0.5 * length).unwrap_or(false)
                && (dot(face.center, axis) - extent.0)
                    .abs()
                    .min((dot(face.center, axis) - extent.1).abs())
                    <= 0.25 * length
            {
                ends.push(face.clone());
            } else {
                other.push(face.clone());
            }
        }
        let coverage = py_sum_f64(profile.iter().map(|f| f.area), 0.0) / total_area;
        let short = coverage < 0.95 - 1e-9;
        if short && !short_candidate {
            continue;
        }
        let mut kind: Option<&'static str> = None;
        let mut od: Option<f64> = None;
        let mut wall: Option<f64> = None;
        let mut size: Vec<f64> = Vec::new();
        let mut skin_pairs: Vec<(BTreeSet<i64>, BTreeSet<i64>)> = Vec::new();
        let groups = _skin_groups(&profile, "cylinder");
        if groups.len() == 1 && profile.iter().all(|f| f.surface_type == "cylinder") {
            if let Some(tube) = _full_tube(&groups[0]) {
                let outside = tube.1;
                wall = Some(tube.2);
                od = Some(2.0 * outside);
                kind = Some("round_tube");
                size = vec![2.0 * outside, 2.0 * outside];
                skin_pairs.push(_skin_sides(&groups[0], tube));
            }
        }
        if kind.is_none() {
            let raw_pairs = _thickness_pairs(&profile, 1e-6);
            // Plane pairs must bound material, rather than opposite cavity walls.
            let by_id: BTreeMap<i64, &FaceFeature> = profile.iter().map(|f| (f.index, f)).collect();
            let filtered_pairs: Vec<JsonMap<String, Value>> = raw_pairs
                .into_iter()
                .filter(|p| {
                    if p.get("kind").and_then(Value::as_str) != Some("plane") {
                        return true;
                    }
                    let (Some(i1), Some(i2)) = (
                        p.get("first").and_then(Value::as_i64),
                        p.get("second").and_then(Value::as_i64),
                    ) else {
                        return false;
                    };
                    let (Some(&f1), Some(&f2)) = (by_id.get(&i1), by_id.get(&i2)) else {
                        return false;
                    };
                    let (Some(n1), Some(n2)) = (f1.oriented_normal, f2.oriented_normal) else {
                        return false;
                    };
                    dot(n1, n2) < -0.999 && dot(sub(f2.center, f1.center), n1) < 0.0
                })
                .collect();
            let cluster = _dominant_thickness_cluster(&filtered_pairs);
            let planar: Vec<JsonMap<String, Value>> = cluster
                .iter()
                .filter(|p| p.get("kind").and_then(Value::as_str) == Some("plane"))
                .cloned()
                .collect();
            let cylindrical: Vec<JsonMap<String, Value>> = cluster
                .iter()
                .filter(|p| p.get("kind").and_then(Value::as_str) == Some("cylinder"))
                .cloned()
                .collect();
            if planar.is_empty() {
                continue;
            }
            skin_pairs = planar
                .iter()
                .filter_map(|p| {
                    let a = p.get("first")?.as_i64()?;
                    let b = p.get("second")?.as_i64()?;
                    let mut s1 = BTreeSet::new();
                    s1.insert(a);
                    let mut s2 = BTreeSet::new();
                    s2.insert(b);
                    Some((s1, s2))
                })
                .collect();
            wall = Some(
                py_sum_f64(
                    cluster
                        .iter()
                        .map(|p| p.get("thickness").and_then(Value::as_f64).unwrap_or(0.0)),
                    0.0,
                ) / (cluster.len() as f64),
            );
            // Align the transverse size with the side normals, independent of placement.
            let first_id = planar[0].get("first").and_then(Value::as_i64).unwrap_or(0);
            let Some(f0_normal) = by_id.get(&first_id).and_then(|f| f.normal) else {
                continue;
            };
            let frame = [f0_normal, cross(axis, f0_normal)];
            size = frame
                .iter()
                .filter_map(|&direction| {
                    boundary_interval(geometry, direction, None).map(|(a, b)| b - a)
                })
                .collect();
            if _closed_four_corner_ring(geometry, &profile, &planar) {
                kind = Some(if size.len() >= 2 && (size[0] - size[1]).abs() <= 1e-4 {
                    "square_hollow_section"
                } else {
                    "rectangular_hollow_section"
                });
            } else {
                kind =
                    _open_rolled_kind(geometry, &profile, &planar, &cylindrical, wall, Some(&size));
            }
        }
        let Some(kind_str) = kind else {
            continue;
        };
        if size.is_empty() {
            continue;
        }
        // Angles and channels are cut to any length (cleats, d2o#1754), but not thinner than the wall
        // (a thinner slice is a flat profile). Tubes keep the four-to-one length rule.
        if matches!(kind_str, "angle" | "channel") {
            if length < wall.unwrap_or(0.0) - 1e-6 {
                continue;
            }
        } else {
            let max_size = size.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            if short || length / max_size < 4.0 - 1e-6 {
                continue;
            }
        }
        if !_ends_bridge_skins(geometry, &ends, &skin_pairs) {
            continue;
        }
        if other.iter().any(|f| f.surface_type != "cylinder") {
            continue;
        }
        let Some((holes, copes)) = _feature_rows(geometry, &other, axis, extent, od) else {
            continue;
        };
        let mut profile_ids: Vec<i64> = profile.iter().map(|f| f.index).collect();
        profile_ids.sort();
        let mut end_ids: Vec<i64> = ends.iter().map(|f| f.index).collect();
        end_ids.sort();

        let mut out = JsonMap::new();
        out.insert("kind".to_string(), Value::String(kind_str.to_string()));
        out.insert(
            "od_mm".to_string(),
            od.map(Value::from).unwrap_or(Value::Null),
        );
        out.insert(
            "size_mm".to_string(),
            Value::Array(size.into_iter().map(Value::from).collect()),
        );
        out.insert(
            "wall_mm".to_string(),
            wall.map(Value::from).unwrap_or(Value::Null),
        );
        out.insert("length_mm".to_string(), Value::from(length));
        out.insert(
            "copes".to_string(),
            Value::Array(copes.into_iter().map(Value::Object).collect()),
        );
        out.insert(
            "holes".to_string(),
            Value::Array(holes.into_iter().map(Value::Object).collect()),
        );
        out.insert("bends".to_string(), Value::Array(vec![]));
        out.insert("axis_direction".to_string(), vec3_to_val(axis));
        out.insert(
            "profile_face_ids".to_string(),
            Value::Array(profile_ids.into_iter().map(Value::from).collect()),
        );
        out.insert(
            "end_face_ids".to_string(),
            Value::Array(end_ids.into_iter().map(Value::from).collect()),
        );
        out.insert("profile_area_coverage".to_string(), Value::from(coverage));
        out.insert("confidence".to_string(), Value::from(0.99));
        out.insert(
            "method".to_string(),
            Value::String("constant_section_profile".to_string()),
        );
        return Some(out);
    }
    None
}

// py: classifier/section.py::_bent_tube @ 86cb45f9f822
pub fn _bent_tube(geometry: &StepGeometry) -> Option<JsonMap<String, Value>> {
    let torus_groups = _skin_groups(&geometry.face_features, "torus");
    if torus_groups.is_empty() {
        return None;
    }
    let mut bends: Vec<JsonMap<String, Value>> = Vec::new();
    let mut skins: BTreeSet<i64> = BTreeSet::new();
    let mut walls: Vec<f64> = Vec::new();
    let mut diameters: Vec<f64> = Vec::new();
    let mut length = 0.0_f64;
    let mut tube_groups: Vec<(Vec<&FaceFeature>, Option<(f64, f64)>)> = Vec::new();
    let mut feature_groups: Vec<Vec<&FaceFeature>> = Vec::new();
    let mut skin_pairs: Vec<(BTreeSet<i64>, BTreeSet<i64>)> = Vec::new();
    let tau = 2.0 * std::f64::consts::PI;

    for group in torus_groups {
        let pair = _tube_pair(&group)?;
        let major = group[0].angular_span?; // geometry_loader stores torus major radius here.
        if major == 0.0 || major <= pair.1 {
            return None;
        }
        let (inside, outside, wall) = pair;
        skin_pairs.push(_skin_sides(&group, pair));
        let inner_area = py_sum_f64(
            group
                .iter()
                .filter(|f| (f.radius.unwrap_or(0.0) - inside).abs() <= 1e-5)
                .map(|f| f.area),
            0.0,
        );
        let outer_area = py_sum_f64(
            group
                .iter()
                .filter(|f| (f.radius.unwrap_or(0.0) - outside).abs() <= 1e-5)
                .map(|f| f.area),
            0.0,
        );
        let a0 = inner_area / (tau * major * inside);
        let a1 = outer_area / (tau * major * outside);
        if (a0 - a1).abs() > 0.03 || !(a0 > 0.0 && a0 < tau - 0.01) {
            return None;
        }
        let mut fids: Vec<i64> = group.iter().map(|f| f.index).collect();
        fids.sort();
        let mut bend = JsonMap::new();
        bend.insert(
            "face_ids".to_string(),
            Value::Array(fids.into_iter().map(Value::from).collect()),
        );
        bend.insert("centerline_radius_mm".to_string(), Value::from(major));
        bend.insert(
            "angle_degrees".to_string(),
            Value::from(((a0 + a1) / 2.0).to_degrees()),
        );
        bend.insert(
            "axis_direction".to_string(),
            group[0]
                .axis_direction
                .map(vec3_to_val)
                .unwrap_or(Value::Null),
        );
        bends.push(bend);
        length += major * (a0 + a1) / 2.0;
        walls.push(wall);
        diameters.push(2.0 * outside);
        for f in &group {
            skins.insert(f.index);
        }
    }

    for group in _skin_groups(&geometry.face_features, "cylinder") {
        let Some(pair) = _full_tube(&group) else {
            feature_groups.push(group);
            continue;
        };
        let (inside, outside, wall) = pair;
        skin_pairs.push(_skin_sides(&group, pair));
        let l0 = py_sum_f64(
            group
                .iter()
                .filter(|f| (f.radius.unwrap_or(0.0) - inside).abs() <= 1e-5)
                .map(|f| f.area),
            0.0,
        ) / (tau * inside);
        let l1 = py_sum_f64(
            group
                .iter()
                .filter(|f| (f.radius.unwrap_or(0.0) - outside).abs() <= 1e-5)
                .map(|f| f.area),
            0.0,
        ) / (tau * outside);
        if (l0 - l1).abs() > wall.max(0.01) {
            return None;
        }
        let dir = group[0].axis_direction?;
        let spans: Vec<(f64, f64)> = group
            .iter()
            .filter_map(|f| face_interval(geometry, f, dir))
            .collect();
        let extent = if spans.is_empty() {
            None
        } else {
            let lo = spans.iter().map(|s| s.0).fold(f64::INFINITY, f64::min);
            let hi = spans.iter().map(|s| s.1).fold(f64::NEG_INFINITY, f64::max);
            Some((lo, hi))
        };
        length += match extent {
            Some((lo, hi)) => hi - lo,
            None => (l0 + l1) / 2.0,
        };
        walls.push(wall);
        diameters.push(2.0 * outside);
        for f in &group {
            skins.insert(f.index);
        }
        tube_groups.push((group, extent));
    }

    if tube_groups.is_empty() {
        return None;
    }
    let min_wall = walls.iter().copied().fold(f64::INFINITY, f64::min);
    let max_wall = walls.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let min_dia = diameters.iter().copied().fold(f64::INFINITY, f64::min);
    let max_dia = diameters.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    if max_wall - min_wall > 0.03 * min_wall || max_dia - min_dia > 0.01 {
        return None;
    }

    let mut holes: Vec<JsonMap<String, Value>> = Vec::new();
    let mut copes: Vec<JsonMap<String, Value>> = Vec::new();
    let links: BTreeSet<(i64, i64)> = geometry
        .face_adjacency
        .iter()
        .map(|&(a, b)| if a <= b { (a, b) } else { (b, a) })
        .collect();
    for features in &feature_groups {
        let f_dir = features[0].axis_direction?;
        let local = tube_groups.iter().find(|(group, extent)| {
            if extent.is_none() {
                return false;
            }
            let Some(g_dir) = group[0].axis_direction else {
                return false;
            };
            dot(g_dir, f_dir).abs() < 1.0 - 1e-6
                && features.iter().any(|f| {
                    group.iter().any(|skin| {
                        let key = if f.index <= skin.index {
                            (f.index, skin.index)
                        } else {
                            (skin.index, f.index)
                        };
                        links.contains(&key)
                    })
                })
        })?;
        let (group, extent_opt) = local;
        let extent = (*extent_opt)?;
        let owned_features: Vec<FaceFeature> = features.iter().map(|&f| f.clone()).collect();
        let (h, c) = _feature_rows(
            geometry,
            &owned_features,
            group[0].axis_direction?,
            extent,
            Some(diameters[0]),
        )?;
        holes.extend(h);
        copes.extend(c);
    }

    let feature_ids: BTreeSet<i64> = feature_groups
        .iter()
        .flat_map(|g| g.iter().map(|f| f.index))
        .collect();
    let remainder: Vec<FaceFeature> = geometry
        .face_features
        .iter()
        .filter(|f| !skins.contains(&f.index))
        .cloned()
        .collect();
    if remainder
        .iter()
        .any(|f| f.surface_type != "plane" && !feature_ids.contains(&f.index))
    {
        return None;
    }
    let end_planes: Vec<FaceFeature> = remainder
        .iter()
        .filter(|f| f.surface_type == "plane")
        .cloned()
        .collect();
    if !_ends_bridge_skins(geometry, &end_planes, &skin_pairs) {
        return None;
    }
    let skin_area = py_sum_f64(
        geometry
            .face_features
            .iter()
            .filter(|f| skins.contains(&f.index))
            .map(|f| f.area),
        0.0,
    );
    let total_area = py_sum_f64(geometry.face_features.iter().map(|f| f.area), 0.0);
    let coverage = skin_area / total_area;
    if coverage < 0.95 || length / max_dia < 4.0 {
        return None;
    }

    let mut end_ids: Vec<i64> = end_planes.iter().map(|f| f.index).collect();
    end_ids.sort();
    let mut out = JsonMap::new();
    out.insert("kind".to_string(), Value::String("bent_tube".to_string()));
    out.insert("od_mm".to_string(), Value::from(diameters[0]));
    out.insert(
        "size_mm".to_string(),
        Value::Array(vec![Value::from(diameters[0]), Value::from(diameters[0])]),
    );
    out.insert(
        "wall_mm".to_string(),
        Value::from(py_sum_f64(walls.iter().copied(), 0.0) / (walls.len() as f64)),
    );
    out.insert("length_mm".to_string(), Value::from(length));
    out.insert(
        "copes".to_string(),
        Value::Array(copes.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "holes".to_string(),
        Value::Array(holes.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "bends".to_string(),
        Value::Array(bends.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "profile_face_ids".to_string(),
        Value::Array(skins.into_iter().map(Value::from).collect()),
    );
    out.insert(
        "end_face_ids".to_string(),
        Value::Array(end_ids.into_iter().map(Value::from).collect()),
    );
    out.insert("profile_area_coverage".to_string(), Value::from(coverage));
    out.insert("confidence".to_string(), Value::from(0.99));
    out.insert(
        "method".to_string(),
        Value::String("constant_wall_bent_tube".to_string()),
    );
    Some(out)
}

// py: classifier/section.py::section_manufacturing_plan @ 7cc31748fc6a
pub fn section_manufacturing_plan(evidence: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    let mut op1 = JsonMap::new();
    op1.insert("id".to_string(), Value::String("S1".to_string()));
    op1.insert(
        "operation".to_string(),
        Value::String("cut_to_length".to_string()),
    );
    op1.insert(
        "processes".to_string(),
        Value::Array(vec![
            Value::String("saw".to_string()),
            Value::String("tube_laser".to_string()),
        ]),
    );
    op1.insert(
        "length_mm".to_string(),
        evidence.get("length_mm").cloned().unwrap_or(Value::Null),
    );
    let mut operations: Vec<Value> = vec![Value::Object(op1)];

    for (name, ev_key) in [("cope", "copes"), ("holes", "holes"), ("bend", "bends")] {
        let rows = evidence.get(ev_key).and_then(Value::as_array);
        if let Some(arr) = rows {
            if !arr.is_empty() {
                let mut op = JsonMap::new();
                op.insert(
                    "id".to_string(),
                    Value::String(format!("S{}", operations.len() + 1)),
                );
                op.insert("operation".to_string(), Value::String(name.to_string()));
                let procs = if name == "holes" {
                    vec![
                        Value::String("drill".to_string()),
                        Value::String("tube_laser".to_string()),
                    ]
                } else {
                    vec![Value::String(name.to_string())]
                };
                op.insert("processes".to_string(), Value::Array(procs));
                op.insert("features".to_string(), Value::Array(arr.clone()));
                operations.push(Value::Object(op));
            }
        }
    }

    let mut out = JsonMap::new();
    out.insert(
        "selected_family".to_string(),
        Value::String("section".to_string()),
    );
    out.insert(
        "routing_evidence".to_string(),
        Value::String("strong".to_string()),
    );
    out.insert(
        "summary".to_string(),
        Value::String(
            "Routing evidence for the Section flow; machinability is decided by that flow's CAM."
                .to_string(),
        ),
    );
    out.insert("section".to_string(), Value::Object(evidence.clone()));
    out.insert("operations".to_string(), Value::Array(operations));
    out.insert("issues".to_string(), Value::Array(vec![]));
    out.insert(
        "assumptions".to_string(),
        Value::Array(vec![Value::String(
            "The STEP geometry defines nominal dimensions.".to_string(),
        )]),
    );
    out
}
