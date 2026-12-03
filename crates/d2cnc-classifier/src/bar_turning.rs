//! Polygon stock with coaxial bore/thread evidence, independent of CAM capability.

use std::collections::{BTreeMap, BTreeSet};

use sc_py::{py_sum_f64, JsonMap, Value};

use crate::boundary_extent::boundary_interval;
use crate::milling_fallback::{_azimuth, _cross, _normalize};
use crate::models::{AxisCandidate, FaceFeature, StepGeometry};
use crate::spin_test::{_bounds_diagonal, _same_axis};
use crate::threaded_turning::threaded_turning_evidence;

fn vec3_from_val(v: Option<&Value>) -> Option<(f64, f64, f64)> {
    let a = v?.as_array()?;
    if a.len() != 3 {
        return None;
    }
    Some((a[0].as_f64()?, a[1].as_f64()?, a[2].as_f64()?))
}

fn vec3_to_val(v: (f64, f64, f64)) -> Value {
    Value::Array(vec![Value::from(v.0), Value::from(v.1), Value::from(v.2)])
}

// py: classifier/bar_turning.py::stock_bar_evidence @ e7dc7957da7a
pub fn stock_bar_evidence(
    geometry: &StepGeometry,
    threaded: Option<Option<&JsonMap<String, Value>>>,
) -> Option<JsonMap<String, Value>> {
    let owned_threaded;
    let threaded_ref: Option<&JsonMap<String, Value>> = match threaded {
        None => {
            owned_threaded = threaded_turning_evidence(geometry);
            owned_threaded.as_ref()
        }
        Some(given) => given,
    };
    let threads: Vec<JsonMap<String, Value>> = threaded_ref
        .and_then(|t| t.get("threads"))
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let mut evidence = bar_turning_evidence(geometry, &threads)?;
    if evidence.get("stock_form_hint").and_then(Value::as_str) == Some("hex_bar") {
        let exact = _exact_stock_flats(geometry, &evidence);
        evidence.insert("inherited_flats_exact".to_string(), Value::Bool(exact));
    }
    Some(evidence)
}

// py: classifier/bar_turning.py::_exact_stock_flats @ e1701c0db704
pub fn _exact_stock_flats(geometry: &StepGeometry, evidence: &JsonMap<String, Value>) -> bool {
    let normals: Vec<(f64, f64, f64)> = evidence
        .get("stock_section_normals")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(|v| vec3_from_val(Some(v))).collect())
        .unwrap_or_default();
    let Some(apothem) = evidence.get("stock_apothem_mm").and_then(Value::as_f64) else {
        return false;
    };
    let Some(origin) = evidence
        .get("axis")
        .and_then(Value::as_object)
        .and_then(|a| vec3_from_val(a.get("origin")))
    else {
        return false;
    };
    let tolerance = 1e-6_f64.max(apothem * 1e-7);
    let by_id: BTreeMap<i64, &FaceFeature> = geometry
        .face_features
        .iter()
        .map(|face| (face.index, face))
        .collect();
    let flat_face_ids: Vec<i64> = evidence
        .get("flat_face_ids")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(Value::as_i64).collect())
        .unwrap_or_default();
    for face_id in flat_face_ids {
        let Some(&face) = by_id.get(&face_id) else {
            return false;
        };
        let Some(normal) = face.oriented_normal.or(face.normal) else {
            return false;
        };
        let matching = normals
            .iter()
            .find(|&&n| n.0 * normal.0 + n.1 * normal.1 + n.2 * normal.2 > 1.0 - 1e-10);
        let distance = (face.center.0 - origin.0) * normal.0
            + (face.center.1 - origin.1) * normal.1
            + (face.center.2 - origin.2) * normal.2;
        if matching.is_none() || (distance - apothem).abs() > tolerance {
            return false;
        }
    }
    true
}

// py: classifier/bar_turning.py::bar_turning_evidence @ 43d3144df018
pub fn bar_turning_evidence(
    geometry: &StepGeometry,
    threads: &[JsonMap<String, Value>],
) -> Option<JsonMap<String, Value>> {
    let tolerance = (_bounds_diagonal(geometry) * 1e-5).max(1e-8);
    let mut axes: Vec<AxisCandidate> = Vec::new();
    for face in &geometry.face_features {
        if face.surface_type == "cylinder"
            && face.orientation == 1
            && face.axis_origin.is_some()
            && face.axis_direction.is_some()
            && face.angular_span.unwrap_or(0.0) >= std::f64::consts::PI - 0.01
        {
            axes.push(AxisCandidate {
                label: format!("bore face {}", face.index),
                score: face.area,
                origin: face.axis_origin,
                direction: face.axis_direction,
            });
        }
    }
    for thread in threads {
        if thread.get("side").and_then(Value::as_str) == Some("internal") {
            axes.push(AxisCandidate {
                label: "modeled thread".to_string(),
                score: 0.0,
                origin: vec3_from_val(thread.get("axis_origin")),
                direction: vec3_from_val(thread.get("axis_direction")),
            });
        }
    }
    if axes.is_empty() {
        return None;
    }
    let mut adjacency: BTreeMap<i64, BTreeSet<i64>> = BTreeMap::new();
    for &(first, second) in &geometry.face_adjacency {
        adjacency.entry(first).or_default().insert(second);
        adjacency.entry(second).or_default().insert(first);
    }
    axes.sort_by(|a, b| (-a.score).total_cmp(&(-b.score)));
    for axis in &axes {
        if let Some(evidence) = _polygon_stock(geometry, axis, threads, tolerance, &adjacency) {
            return Some(evidence);
        }
    }
    None
}

// py: classifier/bar_turning.py::_polygon_stock @ 91277712c145
pub fn _polygon_stock(
    geometry: &StepGeometry,
    axis: &AxisCandidate,
    threads: &[JsonMap<String, Value>],
    tolerance: f64,
    adjacency: &BTreeMap<i64, BTreeSet<i64>>,
) -> Option<JsonMap<String, Value>> {
    let dot = |a: (f64, f64, f64), b: (f64, f64, f64)| -> f64 { a.0 * b.0 + a.1 * b.1 + a.2 * b.2 };
    let axis_origin = axis.origin?;
    let axis_direction = axis.direction?;

    let mut thread_faces: BTreeSet<i64> = BTreeSet::new();
    for thread in threads {
        let cand = AxisCandidate {
            label: String::new(),
            score: 0.0,
            origin: vec3_from_val(thread.get("axis_origin")),
            direction: vec3_from_val(thread.get("axis_direction")),
        };
        if _same_axis(axis, &cand, tolerance) {
            if let Some(fids) = thread.get("face_ids").and_then(Value::as_array) {
                for v in fids {
                    if let Some(idx) = v.as_i64() {
                        thread_faces.insert(idx);
                    }
                }
            }
        }
    }

    // Thread termination checks alone need these full face scans.
    let mut coaxial_faces: BTreeSet<i64> = BTreeSet::new();
    let mut end_planes: BTreeSet<i64> = BTreeSet::new();
    if !thread_faces.is_empty() {
        for face in &geometry.face_features {
            if face.surface_type == "cylinder" {
                let cand = AxisCandidate {
                    label: String::new(),
                    score: 0.0,
                    origin: face.axis_origin,
                    direction: face.axis_direction,
                };
                if _same_axis(axis, &cand, tolerance) {
                    coaxial_faces.insert(face.index);
                }
            }
            if face.surface_type == "plane" {
                if let Some(normal) = face.normal {
                    if dot(normal, axis_direction).abs() >= 1.0 - 1e-5 {
                        end_planes.insert(face.index);
                    }
                }
            }
        }
    }

    struct Cluster {
        normal: (f64, f64, f64),
        distance: f64,
        faces: Vec<i64>,
        area: f64,
    }

    let mut termination_faces: Vec<i64> = Vec::new();
    let mut clusters: Vec<Cluster> = Vec::new();
    let mut caps: Vec<i64> = Vec::new();
    let mut bore_ids: Vec<i64> = Vec::new();

    for face in &geometry.face_features {
        if thread_faces.contains(&face.index) {
            continue;
        }
        if matches!(face.surface_type.as_str(), "cylinder" | "cone" | "torus") {
            let cand = AxisCandidate {
                label: String::new(),
                score: 0.0,
                origin: face.axis_origin,
                direction: face.axis_direction,
            };
            if _same_axis(axis, &cand, tolerance) {
                if face.surface_type == "cylinder" && face.orientation == 1 {
                    bore_ids.push(face.index);
                }
                continue;
            }
        }
        let normal = face.oriented_normal.or(face.normal);
        let empty_set: BTreeSet<i64> = BTreeSet::new();
        let neighbors = if !thread_faces.is_empty() {
            adjacency.get(&face.index).unwrap_or(&empty_set)
        } else {
            &empty_set
        };
        let neighbors_hit_thread = neighbors.iter().any(|n| thread_faces.contains(n));
        let neighbors_subset = neighbors.iter().all(|n| {
            thread_faces.contains(n) || coaxial_faces.contains(n) || end_planes.contains(n)
        });
        if face.surface_type == "plane" && neighbors_hit_thread && neighbors_subset {
            let z = dot(
                (
                    face.center.0 - axis_origin.0,
                    face.center.1 - axis_origin.1,
                    face.center.2 - axis_origin.2,
                ),
                axis_direction,
            );
            let is_term = threads.iter().any(|thread| {
                let tfids: BTreeSet<i64> = thread
                    .get("face_ids")
                    .and_then(Value::as_array)
                    .map(|a| a.iter().filter_map(Value::as_i64).collect())
                    .unwrap_or_default();
                if !neighbors.iter().any(|n| tfids.contains(n)) {
                    return false;
                }
                let pitch = thread
                    .get("measured_pitch_mm")
                    .and_then(Value::as_f64)
                    .unwrap_or(0.0);
                let z_min = thread
                    .get("z_min_mm")
                    .and_then(Value::as_f64)
                    .unwrap_or(0.0);
                let z_max = thread
                    .get("z_max_mm")
                    .and_then(Value::as_f64)
                    .unwrap_or(0.0);
                face.area <= pitch * pitch
                    && (z - z_min).abs().min((z - z_max).abs()) <= pitch / 2.0
            });
            if is_term {
                termination_faces.push(face.index);
                continue;
            }
        }
        if face.surface_type != "plane" {
            return None;
        }
        let Some(normal) = normal else {
            return None;
        };
        let alignment = dot(normal, axis_direction).abs();
        if alignment >= 1.0 - 1e-5 {
            caps.push(face.index);
            continue;
        }
        if alignment > 1e-5 {
            return None;
        }
        let distance = dot(
            (
                face.center.0 - axis_origin.0,
                face.center.1 - axis_origin.1,
                face.center.2 - axis_origin.2,
            ),
            normal,
        );
        // Defer containment until every face and the stock section pass.
        // Full geometry bounds below also include all vertices.
        if distance <= tolerance {
            return None;
        }
        if let Some(cluster) = clusters.iter_mut().find(|row| {
            dot(row.normal, normal) >= 1.0 - 1e-5 && (row.distance - distance).abs() <= tolerance
        }) {
            cluster.faces.push(face.index);
            cluster.area += face.area;
        } else {
            clusters.push(Cluster {
                normal,
                distance,
                faces: vec![face.index],
                area: face.area,
            });
            if clusters.len() > 12 {
                return None;
            }
        }
    }

    let count = clusters.len();
    // Four-sided blocks with holes retain their prismatic routing.
    if !(5..=12).contains(&count)
        || caps.len() < 2
        || (bore_ids.is_empty() && thread_faces.is_empty())
    {
        return None;
    }
    let mut angles: Vec<f64> = clusters
        .iter()
        .map(|row| _azimuth(row.normal, axis_direction))
        .collect();
    angles.sort_by(|a, b| a.total_cmp(b));
    let tau = 2.0 * std::f64::consts::PI;
    let spacing = tau / (count as f64);
    let max_angle_dev = 3.0_f64.to_radians();
    for index in 0..count {
        let diff = (angles[(index + 1) % count] - angles[index]).rem_euclid(tau);
        if (diff - spacing).abs() > max_angle_dev {
            return None;
        }
    }
    let mean_distance = py_sum_f64(clusters.iter().map(|row| row.distance), 0.0) / (count as f64);
    let mean_area = py_sum_f64(clusters.iter().map(|row| row.area), 0.0) / (count as f64);
    for row in &clusters {
        if (row.distance - mean_distance).abs() > tolerance.max(mean_distance * 0.02)
            || (row.area - mean_area).abs() > mean_area * 0.25
        {
            return None;
        }
    }
    for row in &clusters {
        let bounds = boundary_interval(geometry, row.normal, None)?;
        let plane_position = dot(axis_origin, row.normal) + row.distance;
        if bounds.1 > plane_position + tolerance {
            return None;
        }
    }

    // The accepted planes can differ by 2% in distance and 3 degrees in angle.
    // Bound the geometry against equally spaced normals of an actual regular
    // section; neither mean nor maximum measured plane distance guarantees this.
    let first_normal = clusters[0].normal;
    let proj = dot(first_normal, axis_direction);
    let x_axis = _normalize((
        first_normal.0 - proj * axis_direction.0,
        first_normal.1 - proj * axis_direction.1,
        first_normal.2 - proj * axis_direction.2,
    ));
    let y_axis = _normalize(_cross(axis_direction, x_axis));
    let mut stock_normals: Vec<(f64, f64, f64)> = Vec::with_capacity(count);
    for index in 0..count {
        let theta = (index as f64) * spacing;
        let c = theta.cos();
        let s = theta.sin();
        stock_normals.push((
            c * x_axis.0 + s * y_axis.0,
            c * x_axis.1 + s * y_axis.1,
            c * x_axis.2 + s * y_axis.2,
        ));
    }
    let mut stock_apothem = 0.0_f64;
    for &normal in &stock_normals {
        let bounds = boundary_interval(geometry, normal, None)?;
        stock_apothem = stock_apothem.max(bounds.1 - dot(axis_origin, normal));
    }
    let axial_bounds = boundary_interval(geometry, axis_direction, None)?;

    let mut flat_face_ids: Vec<i64> = clusters
        .iter()
        .flat_map(|row| row.faces.iter().copied())
        .collect();
    flat_face_ids.sort();
    bore_ids.sort();
    termination_faces.sort();

    let mut axis_map = JsonMap::new();
    axis_map.insert("origin".to_string(), vec3_to_val(axis_origin));
    axis_map.insert("direction".to_string(), vec3_to_val(axis_direction));

    let mut out = JsonMap::new();
    out.insert(
        "stock_form_hint".to_string(),
        Value::String(if count == 6 { "hex_bar" } else { "polygon_bar" }.to_string()),
    );
    out.insert("flat_count".to_string(), Value::from(count as i64));
    out.insert("stock_apothem_mm".to_string(), Value::from(stock_apothem));
    out.insert(
        "stock_section_normals".to_string(),
        Value::Array(stock_normals.into_iter().map(vec3_to_val).collect()),
    );
    out.insert(
        "stock_axial_length_mm".to_string(),
        Value::from(axial_bounds.1 - axial_bounds.0),
    );
    out.insert("axis".to_string(), Value::Object(axis_map));
    out.insert(
        "flat_face_ids".to_string(),
        Value::Array(flat_face_ids.into_iter().map(Value::from).collect()),
    );
    out.insert(
        "axial_bore_face_ids".to_string(),
        Value::Array(bore_ids.into_iter().map(Value::from).collect()),
    );
    out.insert(
        "thread_face_ids".to_string(),
        Value::Array(thread_faces.into_iter().map(Value::from).collect()),
    );
    out.insert(
        "thread_termination_face_ids".to_string(),
        Value::Array(termination_faces.into_iter().map(Value::from).collect()),
    );
    out.insert("confidence".to_string(), Value::from(0.90));
    out.insert(
        "method".to_string(),
        Value::String("regular_polygon_stock_with_coaxial_bore_or_thread".to_string()),
    );
    out.insert("cam_coverage_verified".to_string(), Value::Bool(false));
    Some(out)
}
