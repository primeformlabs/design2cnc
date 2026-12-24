//! Manufacturing-family evidence, never a CAM coverage certificate.

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::f64::consts::PI;

use sc_py::{py_round, JsonMap, PyFloat, Value};

use crate::lathe_cam_bridge;
use crate::models::{FaceFeature, StepGeometry};

fn dot3(a: (f64, f64, f64), b: (f64, f64, f64)) -> f64 {
    a.0 * b.0 + a.1 * b.1 + a.2 * b.2
}

fn cyl_rz(p: (f64, f64, f64), origin: (f64, f64, f64), axis: (f64, f64, f64)) -> (f64, f64) {
    let v = (p.0 - origin.0, p.1 - origin.1, p.2 - origin.2);
    let z = dot3(v, axis);
    let r0 = v.0 - z * axis.0;
    let r1 = v.1 - z * axis.1;
    let r2 = v.2 - z * axis.2;
    ((r0 * r0 + r1 * r1 + r2 * r2).sqrt(), z)
}

fn face_sample_points(geometry: &StepGeometry, face: &FaceFeature) -> Vec<(f64, f64, f64)> {
    let mut pts = Vec::new();
    if let Some(edge_ids) = geometry.face_edges.get(&face.index) {
        let mut seen_v = BTreeSet::new();
        for &eid in edge_ids {
            if let Some(ef) = geometry.edge_features.get(eid as usize) {
                for &vid in &ef.vertex_ids {
                    if seen_v.insert(vid) {
                        if let Some(&p) = geometry.vertex_points.get(&vid) {
                            pts.push(p);
                        }
                    }
                }
            }
        }
    }
    pts.push(face.center);
    pts
}

/// Expand a detected modeled-thread group's helical face set across `face_adjacency` to claim
/// adjacent `bspline`/`other` helical faces (such as a swept thread's 4th crest/runout surface
/// whose boundary edges have < 0.75 turns or tapered runout) that lie strictly inside the
/// thread's local cylindrical `(r, z)` envelope, bridging across tiny radial start/end cap planes.
///
/// Returns only the newly discovered `bspline`/`other` face IDs not already listed in `group`.
pub fn modeled_thread_group_bspline_faces(
    geometry: &StepGeometry,
    group: &[JsonMap<String, Value>],
) -> Vec<i64> {
    if group.is_empty() {
        return Vec::new();
    }
    let Some(origin) = group[0].get("axis_origin").and_then(val_pt3) else {
        return Vec::new();
    };
    let Some(raw_axis) = group[0].get("axis_direction").and_then(val_pt3) else {
        return Vec::new();
    };
    let axis_len = (raw_axis.0 * raw_axis.0 + raw_axis.1 * raw_axis.1 + raw_axis.2 * raw_axis.2).sqrt();
    if axis_len < 1e-9 {
        return Vec::new();
    }
    let axis = (
        raw_axis.0 / axis_len,
        raw_axis.1 / axis_len,
        raw_axis.2 / axis_len,
    );
    let lead = group
        .iter()
        .filter_map(|e| {
            e.get("measured_lead_mm")
                .or_else(|| e.get("lead_mm"))
                .or_else(|| e.get("measured_pitch_mm"))
                .and_then(val_f64)
        })
        .find(|&v| v > 1e-6)
        .unwrap_or(0.0);
    if lead <= 0.0 {
        return Vec::new();
    }

    let faces: BTreeMap<i64, &FaceFeature> = geometry
        .face_features
        .iter()
        .map(|f| (f.index, f))
        .collect();
    let mut neighbors: BTreeMap<i64, BTreeSet<i64>> = BTreeMap::new();
    for &(a, b) in &geometry.face_adjacency {
        neighbors.entry(a).or_default().insert(b);
        neighbors.entry(b).or_default().insert(a);
    }

    let mut owned: BTreeSet<i64> = BTreeSet::new();
    for e in group {
        if let Some(arr) = e.get("face_ids").and_then(Value::as_array) {
            for v in arr {
                if let Some(fid) = v.as_i64() {
                    owned.insert(fid);
                }
            }
        }
    }
    let mut bspline_cluster: BTreeSet<i64> = owned
        .iter()
        .copied()
        .filter(|fid| {
            faces
                .get(fid)
                .is_some_and(|f| matches!(f.surface_type.as_str(), "bspline" | "other"))
        })
        .collect();
    if bspline_cluster.is_empty() {
        return Vec::new();
    }

    let mut r_min = f64::INFINITY;
    let mut r_max = 0.0_f64;
    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    for e in group {
        if let Some(r) = e.get("radius_mm").and_then(val_f64) {
            r_min = r_min.min(r);
            r_max = r_max.max(r);
        }
        if let Some(zlo) = e.get("z_min_mm").and_then(val_f64) {
            z_min = z_min.min(zlo);
        }
        if let Some(zhi) = e.get("z_max_mm").and_then(val_f64) {
            z_max = z_max.max(zhi);
        }
    }
    for &fid in &bspline_cluster {
        if let Some(&f) = faces.get(&fid) {
            for p in face_sample_points(geometry, f) {
                let (r, z) = cyl_rz(p, origin, axis);
                r_min = r_min.min(r);
                r_max = r_max.max(r);
                z_min = z_min.min(z);
                z_max = z_max.max(z);
            }
        }
    }
    if !r_min.is_finite() || !z_min.is_finite() || !z_max.is_finite() {
        return Vec::new();
    }

    let r_pad = (1.5 * lead).max(0.5);
    let z_pad = (2.0 * lead).max(1.0);
    let r_lo = (r_min - r_pad).max(0.0);
    let r_hi = r_max + r_pad;
    let z_lo = z_min - z_pad;
    let z_hi = z_max + z_pad;

    let in_envelope = |f: &FaceFeature| -> bool {
        let pts = face_sample_points(geometry, f);
        pts.iter().all(|&p| {
            let (r, z) = cyl_rz(p, origin, axis);
            r >= r_lo - 1e-4 && r <= r_hi + 1e-4 && z >= z_lo - 1e-4 && z <= z_hi + 1e-4
        })
    };

    let cap_area_limit = (lead * lead * 1.5).max(0.25);
    let is_small_cap = |f: &FaceFeature| -> bool {
        f.surface_type == "plane"
            && f.area <= cap_area_limit
            && f.normal.is_some_and(|n| dot3(n, axis).abs() <= 0.15)
            && in_envelope(f)
    };

    let mut visited: BTreeSet<i64> = bspline_cluster.clone();
    let mut queue: VecDeque<i64> = bspline_cluster.iter().copied().collect();
    let mut extra_bsplines: BTreeSet<i64> = BTreeSet::new();

    while let Some(cur) = queue.pop_front() {
        let Some(adj) = neighbors.get(&cur) else {
            continue;
        };
        for &nid in adj {
            if !visited.insert(nid) {
                continue;
            }
            let Some(&nf) = faces.get(&nid) else {
                continue;
            };
            if matches!(nf.surface_type.as_str(), "bspline" | "other") && in_envelope(nf) {
                bspline_cluster.insert(nid);
                if !owned.contains(&nid) {
                    extra_bsplines.insert(nid);
                }
                queue.push_back(nid);
            } else if is_small_cap(nf) {
                // Bridge across tiny radial thread start/end closure caps to reach an adjacent
                // helical crest/runout B-spline face on the same thread.
                queue.push_back(nid);
            }
        }
    }

    extra_bsplines.into_iter().collect()
}

/// Collect every face ID belonging to a detected modeled-thread group: its directly detected
/// helical faces, adjacent helical/runout B-spline faces within its cylindrical envelope, and
/// tiny radial start/end closure cap planes adjacent to that thread cluster.
pub fn modeled_thread_group_all_faces(
    geometry: &StepGeometry,
    group: &[JsonMap<String, Value>],
) -> BTreeSet<i64> {
    let mut all: BTreeSet<i64> = BTreeSet::new();
    if group.is_empty() {
        return all;
    }
    for e in group {
        if let Some(arr) = e.get("face_ids").and_then(Value::as_array) {
            for v in arr {
                if let Some(fid) = v.as_i64() {
                    all.insert(fid);
                }
            }
        }
    }
    for fid in modeled_thread_group_bspline_faces(geometry, group) {
        all.insert(fid);
    }

    let Some(origin) = group[0].get("axis_origin").and_then(val_pt3) else {
        return all;
    };
    let Some(raw_axis) = group[0].get("axis_direction").and_then(val_pt3) else {
        return all;
    };
    let axis_len = (raw_axis.0 * raw_axis.0 + raw_axis.1 * raw_axis.1 + raw_axis.2 * raw_axis.2).sqrt();
    if axis_len < 1e-9 {
        return all;
    }
    let axis = (
        raw_axis.0 / axis_len,
        raw_axis.1 / axis_len,
        raw_axis.2 / axis_len,
    );
    let lead = group
        .iter()
        .filter_map(|e| {
            e.get("measured_lead_mm")
                .or_else(|| e.get("lead_mm"))
                .or_else(|| e.get("measured_pitch_mm"))
                .and_then(val_f64)
        })
        .find(|&v| v > 1e-6)
        .unwrap_or(0.0);
    if lead <= 0.0 {
        return all;
    }

    let faces: BTreeMap<i64, &FaceFeature> = geometry
        .face_features
        .iter()
        .map(|f| (f.index, f))
        .collect();
    let mut neighbors: BTreeMap<i64, BTreeSet<i64>> = BTreeMap::new();
    for &(a, b) in &geometry.face_adjacency {
        neighbors.entry(a).or_default().insert(b);
        neighbors.entry(b).or_default().insert(a);
    }
    let helices: BTreeSet<i64> = all
        .iter()
        .copied()
        .filter(|fid| {
            faces
                .get(fid)
                .is_some_and(|f| matches!(f.surface_type.as_str(), "bspline" | "other"))
        })
        .collect();
    let mut r_min = f64::INFINITY;
    let mut r_max = 0.0_f64;
    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    for &fid in &helices {
        if let Some(&f) = faces.get(&fid) {
            for p in face_sample_points(geometry, f) {
                let (r, z) = cyl_rz(p, origin, axis);
                r_min = r_min.min(r);
                r_max = r_max.max(r);
                z_min = z_min.min(z);
                z_max = z_max.max(z);
            }
        }
    }
    if r_min.is_finite() && z_min.is_finite() && z_max.is_finite() {
        let r_pad = (1.5 * lead).max(0.5);
        let z_pad = (2.0 * lead).max(1.0);
        let r_lo = (r_min - r_pad).max(0.0);
        let r_hi = r_max + r_pad;
        let z_lo = z_min - z_pad;
        let z_hi = z_max + z_pad;
        let cap_area_limit = (lead * lead * 1.5).max(0.25);
        for (&fid, &f) in &faces {
            if all.contains(&fid) || f.surface_type != "plane" || f.area > cap_area_limit {
                continue;
            }
            if !f.normal.is_some_and(|n| dot3(n, axis).abs() <= 0.15) {
                continue;
            }
            let Some(adj) = neighbors.get(&fid) else {
                continue;
            };
            if adj.is_disjoint(&helices) {
                continue;
            }
            let pts = face_sample_points(geometry, f);
            if pts.iter().all(|&p| {
                let (r, z) = cyl_rz(p, origin, axis);
                r >= r_lo - 1e-4 && r <= r_hi + 1e-4 && z >= z_lo - 1e-4 && z <= z_hi + 1e-4
            }) {
                all.insert(fid);
            }
        }
    }
    all
}

fn val_pt3(val: &Value) -> Option<(f64, f64, f64)> {
    let arr = val.as_array()?;
    if arr.len() != 3 {
        return None;
    }
    Some((arr[0].as_f64()?, arr[1].as_f64()?, arr[2].as_f64()?))
}

fn val_f64(val: &Value) -> Option<f64> {
    val.as_f64().or_else(|| val.as_i64().map(|i| i as f64))
}

// py: classifier/threaded_turning.py::threaded_turning_evidence @ ff25684fd81e
pub fn threaded_turning_evidence(geometry: &StepGeometry) -> Option<JsonMap<String, Value>> {
    let threads = lathe_cam_bridge().detect_modeled_threads(geometry);
    if geometry.body_count != 1 || threads.is_empty() {
        return None;
    }
    let origin = threads[0].get("axis_origin").and_then(val_pt3)?;
    let direction = threads[0].get("axis_direction").and_then(val_pt3)?;

    let parallel = |vector: Option<(f64, f64, f64)>| -> bool {
        match vector {
            Some(v) => (v.0 * direction.0 + v.1 * direction.1 + v.2 * direction.2).abs() >= 0.99999,
            None => false,
        }
    };

    let coaxial = |point: Option<(f64, f64, f64)>, vector: Option<(f64, f64, f64)>| -> bool {
        let Some(pt) = point else {
            return false;
        };
        if !parallel(vector) {
            return false;
        }
        let delta = [pt.0 - origin.0, pt.1 - origin.1, pt.2 - origin.2];
        let axial = delta[0] * direction.0 + delta[1] * direction.1 + delta[2] * direction.2;
        let perp_sq = (delta[0] - axial * direction.0).powi(2)
            + (delta[1] - axial * direction.1).powi(2)
            + (delta[2] - axial * direction.2).powi(2);
        perp_sq.sqrt() <= 0.01
    };

    let mut thread_faces: BTreeSet<i64> = BTreeSet::new();
    for t in &threads {
        if let Some(arr) = t.get("face_ids").and_then(Value::as_array) {
            for v in arr {
                if let Some(fid) = v.as_i64() {
                    thread_faces.insert(fid);
                }
            }
        }
    }
    for group in lathe_cam_bridge().thread_extraction_groups(&threads) {
        for fid in modeled_thread_group_bspline_faces(geometry, &group) {
            thread_faces.insert(fid);
        }
    }

    let coaxial_cyl_ids: BTreeSet<i64> = geometry
        .face_features
        .iter()
        .filter(|f| f.surface_type == "cylinder" && coaxial(f.axis_origin, f.axis_direction))
        .map(|f| f.index)
        .collect();
    let allowed_neighbors: BTreeSet<i64> = thread_faces.union(&coaxial_cyl_ids).copied().collect();

    let thread_end_cap = |face: &FaceFeature| -> bool {
        let neighbors: BTreeSet<i64> = geometry
            .face_adjacency
            .iter()
            .filter_map(|&(a, b)| {
                if a == face.index {
                    Some(b)
                } else if b == face.index {
                    Some(a)
                } else {
                    None
                }
            })
            .collect();
        if neighbors.intersection(&thread_faces).count() < 2
            || !neighbors.is_subset(&allowed_neighbors)
        {
            return false;
        }
        let z = (face.center.0 - origin.0) * direction.0
            + (face.center.1 - origin.1) * direction.1
            + (face.center.2 - origin.2) * direction.2;
        threads.iter().any(|t| {
            let t_fids: BTreeSet<i64> = t
                .get("face_ids")
                .and_then(Value::as_array)
                .map(|arr| arr.iter().filter_map(Value::as_i64).collect())
                .unwrap_or_default();
            if neighbors.is_disjoint(&t_fids) {
                return false;
            }
            let pitch = t.get("measured_pitch_mm").and_then(val_f64).unwrap_or(0.0);
            let z_min = t.get("z_min_mm").and_then(val_f64).unwrap_or(0.0);
            let z_max = t.get("z_max_mm").and_then(val_f64).unwrap_or(0.0);
            face.area <= pitch * pitch && (z - z_min).abs().min((z - z_max).abs()) <= pitch / 2.0
        })
    };

    let mut conflicts: Vec<i64> = Vec::new();
    let mut cylinders: Vec<&FaceFeature> = Vec::new();
    let mut caps: Vec<i64> = Vec::new();

    for face in &geometry.face_features {
        if matches!(face.surface_type.as_str(), "cylinder" | "cone" | "torus") {
            if coaxial(face.axis_origin, face.axis_direction) {
                if face.surface_type == "cylinder" {
                    cylinders.push(face);
                }
                continue;
            }
        } else if face.surface_type == "plane" && parallel(face.normal) {
            continue;
        } else if face.surface_type == "plane" && thread_end_cap(face) {
            caps.push(face.index);
            continue;
        } else if face.surface_type == "bspline" && thread_faces.contains(&face.index) {
            continue;
        }
        conflicts.push(face.index);
    }

    let all_threads_coaxial = threads.iter().all(|t| {
        coaxial(
            t.get("axis_origin").and_then(val_pt3),
            t.get("axis_direction").and_then(val_pt3),
        )
    });
    let broad_cylinders: Vec<&FaceFeature> = cylinders
        .iter()
        .copied()
        .filter(|f| f.angular_span.unwrap_or(0.0) >= PI - 0.01)
        .collect();
    let broad_radii: BTreeSet<PyFloat> = broad_cylinders
        .iter()
        .map(|f| PyFloat(py_round(f.radius.unwrap_or(0.0), 2)))
        .collect();
    let cyl_area: f64 = cylinders.iter().map(|f| f.area).sum();
    let supported = conflicts.is_empty()
        && all_threads_coaxial
        && broad_cylinders.len() >= 2
        && broad_radii.len() >= 2
        && cyl_area / geometry.surface_area.unwrap_or(0.0).max(1e-12) >= 0.05;

    let mut out = JsonMap::new();
    out.insert("recognized".to_string(), Value::Bool(supported));
    out.insert(
        "confidence".to_string(),
        if supported {
            Value::from(0.9)
        } else {
            Value::Null
        },
    );
    out.insert(
        "method".to_string(),
        Value::String("coaxial_body_and_modeled_helices".to_string()),
    );
    out.insert(
        "axis".to_string(),
        serde_json::json!({
            "origin": threads[0].get("axis_origin").cloned().unwrap_or(Value::Null),
            "direction": threads[0].get("axis_direction").cloned().unwrap_or(Value::Null),
        }),
    );
    out.insert(
        "coaxial_cylinder_face_ids".to_string(),
        serde_json::json!(cylinders.iter().map(|f| f.index).collect::<Vec<_>>()),
    );
    out.insert(
        "thread_termination_face_ids".to_string(),
        serde_json::json!(caps),
    );
    out.insert(
        "conflicting_or_unresolved_face_ids".to_string(),
        serde_json::json!(conflicts),
    );
    out.insert(
        "all_threads_coaxial".to_string(),
        Value::Bool(all_threads_coaxial),
    );
    out.insert(
        "threads".to_string(),
        Value::Array(threads.into_iter().map(Value::Object).collect()),
    );
    out.insert("cam_coverage_verified".to_string(), Value::Bool(false));
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::models::{EdgeFeature, FaceFeature, StepGeometry};
    use std::path::PathBuf;

    fn dummy_face(index: i64, surface_type: &str, center: (f64, f64, f64), area: f64, normal: Option<(f64, f64, f64)>) -> FaceFeature {
        FaceFeature {
            index,
            surface_type: surface_type.to_string(),
            area,
            center,
            orientation: 0,
            normal,
            oriented_normal: normal,
            axis_origin: None,
            axis_direction: None,
            radius: None,
            angular_span: None,
            body_id: 0,
            concave: None,
            extrusion_direction: None,
        }
    }

    fn dummy_edge(index: i64, curve_type: &str, length: f64, face_ids: Vec<i64>, vertex_ids: Vec<i64>) -> EdgeFeature {
        EdgeFeature {
            index,
            curve_type: curve_type.to_string(),
            length,
            center: (0.0, 0.0, 0.0),
            orientation: 0,
            vertex_ids,
            face_ids,
            radius: None,
            body_ids: vec![0],
            curve_origin: None,
            curve_x_direction: None,
            curve_y_direction: None,
            parameter_range: None,
            minor_radius: None,
            convexity: None,
            dihedral_deg: None,
        }
    }

    #[test]
    fn pt015181_modeled_thread_group_claims_adjacent_bspline_and_cap_without_swallowing_distant_bspline() {
        // Reproduces PT-015181 off-axis M4x0.7 modeled internal thread at (-19, 0, -3.9):
        // faces 33, 34, 35 are directly detected by helical edges; face 32 is the tiny radial
        // start/end closure cap; face 31 is the 4th helical B-spline face inside the M4 hole
        // envelope adjacent to 32/33; face 99 is an unrelated B-spline far outside the thread.
        let mut geom = StepGeometry::new(PathBuf::from("pt015181.step"), "pt015181.step".to_string());
        geom.face_features = vec![
            dummy_face(31, "bspline", (-17.2, 0.0, -4.1), 4.0, None),
            dummy_face(32, "plane", (-17.15, 0.0, -4.16), 0.20, Some((0.0, 1.0, 0.0))),
            dummy_face(33, "bspline", (-17.1, 0.1, -4.1), 8.0, None),
            dummy_face(34, "bspline", (-17.0, 0.0, -4.1), 6.0, None),
            dummy_face(35, "bspline", (-17.1, -0.1, -4.1), 10.2, None),
            dummy_face(99, "bspline", (10.0, 15.0, -4.1), 12.0, None),
        ];
        geom.face_adjacency = vec![(31, 32), (32, 33), (33, 34), (34, 35), (35, 99)];
        geom.vertex_points.insert(1, (-17.25, 0.1, -4.4));
        geom.vertex_points.insert(2, (-17.0, -0.1, -3.9));
        geom.vertex_points.insert(3, (10.0, 15.0, -4.1));
        geom.edge_features = vec![
            dummy_edge(0, "bspline", 2.0, vec![31, 32], vec![1, 2]),
            dummy_edge(1, "bspline", 5.0, vec![99], vec![3]),
        ];
        geom.face_edges.insert(31, vec![0]);
        geom.face_edges.insert(99, vec![1]);

        let group: Vec<JsonMap<String, Value>> = vec![serde_json::from_value(serde_json::json!({
            "axis_origin": [-19.0, 0.0, -3.9],
            "axis_direction": [0.0, 0.0, 1.0],
            "measured_lead_mm": 0.7,
            "radius_mm": 1.85,
            "z_min_mm": -0.525,
            "z_max_mm": 0.0,
            "face_ids": [33, 34, 35],
        }))
        .unwrap()];

        let extra = modeled_thread_group_bspline_faces(&geom, &group);
        assert_eq!(extra, vec![31], "must claim adjacent 4th helical bspline 31 only");

        let all = modeled_thread_group_all_faces(&geom, &group);
        assert_eq!(
            all,
            BTreeSet::from([31, 32, 33, 34, 35]),
            "must claim all 5 modeled-thread faces (including cap 32 and bspline 31) and exclude unrelated face 99"
        );
    }
}
