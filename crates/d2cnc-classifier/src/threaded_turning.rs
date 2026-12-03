//! Manufacturing-family evidence, never a CAM coverage certificate.

use std::collections::BTreeSet;
use std::f64::consts::PI;

use sc_py::{py_round, JsonMap, PyFloat, Value};

use crate::lathe_cam_bridge;
use crate::models::{FaceFeature, StepGeometry};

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
