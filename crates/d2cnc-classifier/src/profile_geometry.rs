//! Pure measurements of imported face and edge data (no OCC dependency).

use sc_py::{py_sorted_by_key, py_sum_f64, IndexMap, PyFloat};

use crate::boundary_extent::boundary_interval;
use crate::models::{EdgeFeature, FaceFeature, StepGeometry};

// py: classifier/profile_geometry.py::dot @ 8e450e5d8d2a
pub fn dot(a: (f64, f64, f64), b: (f64, f64, f64)) -> f64 {
    py_sum_f64([a.0 * b.0, a.1 * b.1, a.2 * b.2], 0.0)
}

// py: classifier/profile_geometry.py::sub @ 568066b99efb
pub fn sub(a: (f64, f64, f64), b: (f64, f64, f64)) -> (f64, f64, f64) {
    (a.0 - b.0, a.1 - b.1, a.2 - b.2)
}

// py: classifier/profile_geometry.py::unit @ 89772bd6806b
pub fn unit(a: (f64, f64, f64)) -> Option<(f64, f64, f64)> {
    let length = dot(a, a).sqrt();
    if length > 1e-12 {
        Some((a.0 / length, a.1 / length, a.2 / length))
    } else {
        None
    }
}

// py: classifier/profile_geometry.py::cross @ d0231225d585
pub fn cross(a: (f64, f64, f64), b: (f64, f64, f64)) -> (f64, f64, f64) {
    (
        a.1 * b.2 - a.2 * b.1,
        a.2 * b.0 - a.0 * b.2,
        a.0 * b.1 - a.1 * b.0,
    )
}

// py: classifier/profile_geometry.py::parallel @ aa681849d188
pub fn parallel(a: Option<(f64, f64, f64)>, b: Option<(f64, f64, f64)>) -> bool {
    match (a, b) {
        (Some(va), Some(vb)) => dot(va, vb).abs() >= 1.0 - 1e-6,
        _ => false,
    }
}

// py: classifier/profile_geometry.py::line_distance @ befe46d8ee4b
pub fn line_distance(a: (f64, f64, f64), b: (f64, f64, f64), axis: (f64, f64, f64)) -> f64 {
    let delta = sub(a, b);
    let proj = dot(delta, axis);
    (0.0_f64.max(dot(delta, delta) - proj * proj)).sqrt()
}

/// O(1) lookup of an `EdgeFeature` by its canonical index, avoiding rebuilding an `IndexMap`
/// across all edges on every face query.
#[inline]
pub fn edge_by_index(geometry: &StepGeometry, edge_id: i64) -> Option<&EdgeFeature> {
    if edge_id >= 0 {
        if let Some(edge) = geometry.edge_features.get(edge_id as usize) {
            if edge.index == edge_id {
                return Some(edge);
            }
        }
    }
    geometry.edge_features.iter().find(|e| e.index == edge_id)
}

// py: classifier/profile_geometry.py::edges_by_index @ 5ddee6b0c393
pub fn edges_by_index(geometry: &StepGeometry) -> IndexMap<i64, &EdgeFeature> {
    let mut map = IndexMap::with_capacity(geometry.edge_features.len());
    for e in &geometry.edge_features {
        map.insert(e.index, e);
    }
    map
}

// py: classifier/profile_geometry.py::face_points @ 4637f1b43e08
pub fn face_points(geometry: &StepGeometry, face: &FaceFeature) -> Vec<(f64, f64, f64)> {
    let mut out = Vec::new();
    if let Some(edge_ids) = geometry.face_edges.get(&face.index) {
        for &e in edge_ids {
            if let Some(edge) = edge_by_index(geometry, e) {
                for v in &edge.vertex_ids {
                    if let Some(&pt) = geometry.vertex_points.get(v) {
                        out.push(pt);
                    }
                }
            }
        }
    }
    out
}

// py: classifier/profile_geometry.py::points @ 68541285f0e5
pub fn points(geometry: &StepGeometry) -> Vec<(f64, f64, f64)> {
    if !geometry.vertex_points.is_empty() {
        return geometry.vertex_points.values().copied().collect();
    }
    if let (Some(bmin), Some(bmax)) = (geometry.bounds_min, geometry.bounds_max) {
        let mut out = Vec::with_capacity(8);
        for x in [bmin.0, bmax.0] {
            for y in [bmin.1, bmax.1] {
                for z in [bmin.2, bmax.2] {
                    out.push((x, y, z));
                }
            }
        }
        return out;
    }
    Vec::new()
}

// py: classifier/profile_geometry.py::interval @ 5ed964973d6f
pub fn interval(pts: &[(f64, f64, f64)], axis: (f64, f64, f64)) -> Option<(f64, f64)> {
    if pts.is_empty() {
        return None;
    }
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for &p in pts {
        let val = dot(p, axis);
        if val < lo {
            lo = val;
        }
        if val > hi {
            hi = val;
        }
    }
    Some((lo, hi))
}

// py: classifier/profile_geometry.py::face_interval @ 9af45db6fea8
pub fn face_interval(
    geometry: &StepGeometry,
    face: &FaceFeature,
    axis: (f64, f64, f64),
) -> Option<(f64, f64)> {
    let span = boundary_interval(geometry, axis, Some(face));
    if let Some((lo, hi)) = span {
        if hi - lo > 1e-8 {
            return Some((lo, hi));
        }
    }
    if face.surface_type == "cylinder" && parallel(face.axis_direction, Some(axis)) {
        if let (Some(radius), Some(angular_span)) = (face.radius, face.angular_span) {
            if radius != 0.0 && angular_span != 0.0 {
                let length = face.area / (radius * angular_span);
                let mid = dot(face.center, axis);
                return Some((mid - length / 2.0, mid + length / 2.0));
            }
        }
    }
    span
}

// py: classifier/profile_geometry.py::transverse_frame @ 4c43546cd967
pub fn transverse_frame(axis: (f64, f64, f64)) -> ((f64, f64, f64), (f64, f64, f64)) {
    let ref_v = if axis.0.abs() < 0.9 {
        (1.0, 0.0, 0.0)
    } else {
        (0.0, 1.0, 0.0)
    };
    let first = unit(cross(axis, ref_v)).unwrap_or((1.0, 0.0, 0.0));
    (first, cross(axis, first))
}

// py: classifier/profile_geometry.py::axis_candidates @ 0d9f83fc651f
pub fn axis_candidates(geometry: &StepGeometry) -> Vec<(f64, f64, f64)> {
    let mut candidates: Vec<(f64, f64, f64)> = Vec::new();
    let mut add = |direction: (f64, f64, f64)| {
        if let Some(dir) = unit(direction) {
            if !candidates
                .iter()
                .any(|&other| parallel(Some(dir), Some(other)))
            {
                candidates.push(dir);
            }
        }
    };
    for face in &geometry.face_features {
        if face.surface_type == "cylinder" {
            if let Some(axis_dir) = face.axis_direction {
                add(axis_dir);
            }
        }
    }
    for edge in &geometry.edge_features {
        if edge.curve_type == "line" && edge.vertex_ids.len() == 2 {
            if let (Some(&p0), Some(&p1)) = (
                geometry.vertex_points.get(&edge.vertex_ids[0]),
                geometry.vertex_points.get(&edge.vertex_ids[1]),
            ) {
                if let Some(dir) = unit(sub(p1, p0)) {
                    add(dir);
                }
            }
        }
    }
    let mut normals: Vec<(f64, f64, f64)> = Vec::new();
    let sorted_faces: Vec<&FaceFeature> = py_sorted_by_key(
        geometry.face_features.iter().collect::<Vec<_>>(),
        |f| PyFloat(f.area),
        true,
    );
    for face in sorted_faces {
        if face.surface_type == "plane" {
            if let Some(n) = face.normal {
                if !normals.iter().any(|&other| parallel(Some(n), Some(other))) {
                    normals.push(n);
                    if normals.len() == 12 {
                        break;
                    }
                }
            }
        }
    }
    for (i, &first) in normals.iter().enumerate() {
        for &second in &normals[i + 1..] {
            if let Some(dir) = unit(cross(first, second)) {
                add(dir);
            }
        }
    }
    candidates
}
