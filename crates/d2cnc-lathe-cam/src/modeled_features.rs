//! Measured helical boundaries and annular reliefs; no machining approval.
//! Ported 1:1 from `lathe_cam/modeled_features.py`.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;

use d2cnc_classifier::boundary_extent::boundary_interval;
use d2cnc_classifier::models::{AxisCandidate, FaceFeature, StepGeometry};
use d2cnc_classifier::spin_test::_same_axis;
use sc_py::{py_round, JsonMap, Value};

use crate::thread_extraction::_groups;

fn dot3(a: (f64, f64, f64), b: (f64, f64, f64)) -> f64 {
    a.0 * b.0 + a.1 * b.1 + a.2 * b.2
}

fn tuple3_field(m: &JsonMap<String, Value>, key: &str) -> (f64, f64, f64) {
    let arr = m
        .get(key)
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[]);
    (
        arr.first().and_then(Value::as_f64).unwrap_or(0.0),
        arr.get(1).and_then(Value::as_f64).unwrap_or(0.0),
        arr.get(2).and_then(Value::as_f64).unwrap_or(0.0),
    )
}

// py: lathe_cam/modeled_features.py::thread_termination_faces @ 7aaec685c614
pub fn thread_termination_faces(
    geometry: &StepGeometry,
    threads: &[JsonMap<String, Value>],
) -> Vec<i64> {
    // Small radial closure planes bounded by a helix and its coaxial stock.
    //
    // A pocket has separate rising walls. They cannot be swallowed by this rule.
    // End shoulders may bound a clipped helical tooth, but side planes may not.
    let faces: BTreeMap<i64, &FaceFeature> = geometry
        .face_features
        .iter()
        .map(|f| (f.index, f))
        .collect();
    let mut neighbors: BTreeMap<i64, BTreeSet<i64>> =
        faces.keys().map(|&i| (i, BTreeSet::new())).collect();
    for &(a, b) in &geometry.face_adjacency {
        if let Some(s) = neighbors.get_mut(&a) {
            s.insert(b);
        }
        if let Some(s) = neighbors.get_mut(&b) {
            s.insert(a);
        }
    }
    let mut result: BTreeSet<i64> = BTreeSet::new();
    for group in _groups(threads) {
        let t = &group[0];
        let axis = tuple3_field(t, "axis_direction");
        let origin = tuple3_field(t, "axis_origin");
        let lead = t
            .get("measured_lead_mm")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        let mut owned: BTreeSet<i64> = group
            .iter()
            .flat_map(|e| {
                e.get("face_ids")
                    .and_then(Value::as_array)
                    .into_iter()
                    .flat_map(|arr| arr.iter().filter_map(Value::as_i64))
            })
            .collect();
        for fid in d2cnc_classifier::threaded_turning::modeled_thread_group_bspline_faces(
            geometry, &group,
        ) {
            owned.insert(fid);
        }
        let helices: BTreeSet<i64> = owned
            .iter()
            .copied()
            .filter(|i| {
                faces
                    .get(i)
                    .is_some_and(|f| matches!(f.surface_type.as_str(), "bspline" | "other"))
            })
            .collect();
        let end_lo = group
            .iter()
            .filter_map(|e| e.get("z_min_mm").and_then(Value::as_f64))
            .fold(f64::INFINITY, f64::min);
        let end_hi = group
            .iter()
            .filter_map(|e| e.get("z_max_mm").and_then(Value::as_f64))
            .fold(f64::NEG_INFINITY, f64::max);
        let ends = [end_lo, end_hi];

        let stock = |f: &FaceFeature| -> bool {
            if f.surface_type == "plane" {
                return f.normal.is_some_and(|n| dot3(n, axis).abs() > 1.0 - 1e-7);
            }
            if f.surface_type != "cylinder" {
                return false;
            }
            let (Some(fo), Some(fd)) = (f.axis_origin, f.axis_direction) else {
                return false;
            };
            if dot3(fd, axis).abs() < 1.0 - 1e-7 {
                return false;
            }
            let v = (fo.0 - origin.0, fo.1 - origin.1, fo.2 - origin.2);
            let z = dot3(v, axis);
            let r0 = v.0 - z * axis.0;
            let r1 = v.1 - z * axis.1;
            let r2 = v.2 - z * axis.2;
            r0 * r0 + r1 * r1 + r2 * r2 < 1e-8
        };

        for f in faces.values() {
            if f.surface_type != "plane"
                || f.normal.is_none()
                || f.area > lead * lead
                || dot3(f.normal.unwrap(), axis).abs() > 1e-7
            {
                continue;
            }
            let adjacent = &neighbors[&f.index];
            if adjacent.is_disjoint(&helices)
                || !adjacent
                    .iter()
                    .all(|i| owned.contains(i) || stock(faces[i]))
            {
                continue;
            }
            let Some(span) = boundary_interval(geometry, axis, Some(f)) else {
                continue;
            };
            if span.1 - span.0 > lead + 1e-4 {
                continue;
            }
            let z = (f.center.0 - origin.0) * axis.0
                + (f.center.1 - origin.1) * axis.1
                + (f.center.2 - origin.2) * axis.2;
            if (z - ends[0]).abs().min((z - ends[1]).abs()) <= lead {
                result.insert(f.index);
            }
        }
    }
    result.into_iter().collect()
}

// py: lathe_cam/modeled_features.py::axial_reliefs @ efa378d57d00
pub fn axial_reliefs(
    geometry: &StepGeometry,
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
) -> Vec<JsonMap<String, Value>> {
    // Full coaxial OD or ID ring between two annular shoulders.
    let candidate = AxisCandidate {
        label: String::new(),
        score: 0.0,
        origin: Some(origin),
        direction: Some(axis),
    };
    let faces: BTreeMap<i64, &FaceFeature> = geometry
        .face_features
        .iter()
        .map(|f| (f.index, f))
        .collect();
    let mut neighbors: BTreeMap<i64, BTreeSet<i64>> =
        faces.keys().map(|&i| (i, BTreeSet::new())).collect();
    for &(a, b) in &geometry.face_adjacency {
        if let Some(s) = neighbors.get_mut(&a) {
            s.insert(b);
        }
        if let Some(s) = neighbors.get_mut(&b) {
            s.insert(a);
        }
    }
    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    for f in faces.values() {
        let Some(f_radius) = f.radius.filter(|&r| r != 0.0) else {
            continue;
        };
        let Some(f_concave) = f.concave else {
            continue;
        };
        let f_cand = AxisCandidate {
            label: String::new(),
            score: 0.0,
            origin: f.axis_origin,
            direction: f.axis_direction,
        };
        if f.surface_type != "cylinder"
            || f.angular_span.unwrap_or(0.0) < 2.0 * PI - 1e-6
            || !_same_axis(&candidate, &f_cand, 1e-5)
        {
            continue;
        }
        let shoulders: Vec<&FaceFeature> = neighbors[&f.index]
            .iter()
            .filter_map(|i| {
                let nf = faces[i];
                if nf.surface_type == "plane"
                    && nf.normal.is_some_and(|n| dot3(n, axis).abs() > 1.0 - 1e-7)
                {
                    Some(nf)
                } else {
                    None
                }
            })
            .collect();
        if shoulders.len() != 2 {
            continue;
        }
        let mut shallower: Vec<bool> = Vec::with_capacity(2);
        let mut adjacent_radii: Vec<f64> = Vec::new();
        for shoulder in &shoulders {
            let radii: Vec<f64> = neighbors[&shoulder.index]
                .iter()
                .filter(|&&i| i != f.index)
                .filter_map(|i| {
                    let nf = faces[i];
                    let r = nf.radius.filter(|&rv| rv != 0.0)?;
                    let nf_cand = AxisCandidate {
                        label: String::new(),
                        score: 0.0,
                        origin: nf.axis_origin,
                        direction: nf.axis_direction,
                    };
                    if nf.surface_type == "cylinder"
                        && nf.concave == Some(f_concave)
                        && _same_axis(&candidate, &nf_cand, 1e-5)
                        && (if f_concave {
                            r < f_radius - 1e-5
                        } else {
                            r > f_radius + 1e-5
                        })
                    {
                        Some(r)
                    } else {
                        None
                    }
                })
                .collect();
            shallower.push(!radii.is_empty());
            adjacent_radii.extend(radii);
        }
        if !shallower.iter().all(|&b| b) {
            continue;
        }
        let Some((low, high)) = boundary_interval(geometry, axis, Some(f)) else {
            continue;
        };
        let base = dot3(origin, axis);
        let mut src_ids = vec![f.index];
        src_ids.extend(shoulders.iter().map(|s| s.index));
        src_ids.sort();
        let depth = adjacent_radii
            .iter()
            .map(|&r| (f_radius - r).abs())
            .fold(f64::INFINITY, f64::min);

        let mut row = JsonMap::new();
        row.insert(
            "feature_id".to_string(),
            Value::String(format!("relief:{}", f.index)),
        );
        row.insert(
            "kind".to_string(),
            Value::String("relief_groove".to_string()),
        );
        row.insert(
            "side".to_string(),
            Value::String(if f_concave { "id" } else { "od" }.to_string()),
        );
        row.insert(
            "source_face_ids".to_string(),
            Value::Array(src_ids.into_iter().map(Value::from).collect()),
        );
        row.insert("width_mm".to_string(), Value::from(py_round(high - low, 6)));
        row.insert(
            "diameter_mm".to_string(),
            Value::from(py_round(2.0 * f_radius, 6)),
        );
        row.insert("depth_mm".to_string(), Value::from(py_round(depth, 6)));
        row.insert(
            "axial_range_mm".to_string(),
            Value::Array(vec![
                Value::from(py_round(low - base, 6)),
                Value::from(py_round(high - base, 6)),
            ]),
        );
        row.insert("status".to_string(), Value::String("measured".to_string()));
        row.insert("part_change_approved".to_string(), Value::Bool(false));
        rows.push(row);
    }
    rows
}
