//! Complete face partition for a turned body with off-axis holes (step-classifier#205).

use std::collections::BTreeSet;
use std::f64::consts::PI;

use sc_py::{py_round, JsonMap, Value};

use crate::lathe_cam_bridge;
use crate::models::{AxisCandidate, FaceFeature, StepGeometry};
use crate::spin_test::{_axis_candidates, _same_axis};

pub const VERSION: &str = "revolved_faces_and_off_axis_holes/v1";

fn val_pt3(val: &Value) -> Option<(f64, f64, f64)> {
    let arr = val.as_array()?;
    if arr.len() != 3 {
        return None;
    }
    Some((arr[0].as_f64()?, arr[1].as_f64()?, arr[2].as_f64()?))
}

// py: classifier/cross_hole_routing.py::cross_hole_routing_evidence @ 94aa96a49d6a
pub fn cross_hole_routing_evidence(
    geometry: &StepGeometry,
    threads: &[JsonMap<String, Value>],
) -> Option<JsonMap<String, Value>> {
    if geometry.shape.is_none() || geometry.body_count != 1 {
        return None;
    }
    let mut helix_ids: BTreeSet<i64> = BTreeSet::new();
    for t in threads {
        if let Some(arr) = t.get("face_ids").and_then(Value::as_array) {
            for v in arr {
                if let Some(fid) = v.as_i64() {
                    helix_ids.insert(fid);
                }
            }
        }
    }
    let caps: BTreeSet<i64> = if !threads.is_empty() {
        lathe_cam_bridge()
            .thread_termination_faces(geometry, threads)
            .into_iter()
            .collect()
    } else {
        BTreeSet::new()
    };
    let holes: Vec<&FaceFeature> = geometry
        .face_features
        .iter()
        .filter(|f| {
            f.surface_type == "cylinder"
                && f.orientation == 1
                && f.axis_origin.is_some()
                && f.axis_direction.is_some()
                && f.radius.map(|r| r != 0.0).unwrap_or(false)
        })
        .collect();

    for axis in _axis_candidates(geometry) {
        if axis.score <= 0.0 {
            continue;
        }
        let axis_origin = axis.origin.unwrap_or((0.0, 0.0, 0.0));
        let axis_dir = axis.direction.unwrap_or((0.0, 0.0, 1.0));
        let same = |f: &FaceFeature| -> bool {
            f.axis_origin.is_some()
                && f.axis_direction.is_some()
                && _same_axis(
                    &axis,
                    &AxisCandidate {
                        label: String::new(),
                        score: 0.0,
                        origin: f.axis_origin,
                        direction: f.axis_direction,
                    },
                    1e-5,
                )
        };
        if !threads.is_empty() && !threads.iter().all(|t| same_thread(&axis, t)) {
            continue;
        }
        let off_axis: Vec<&FaceFeature> = holes.iter().copied().filter(|f| !same(f)).collect();
        if off_axis.is_empty() {
            continue;
        }
        let off_ids: BTreeSet<i64> = off_axis.iter().map(|f| f.index).collect();
        let hole_axes: Vec<AxisCandidate> = off_axis
            .iter()
            .map(|f| AxisCandidate {
                label: String::new(),
                score: 0.0,
                origin: f.axis_origin,
                direction: f.axis_direction,
            })
            .collect();
        let mut body: Vec<&FaceFeature> = Vec::new();
        let mut unknown: Vec<i64> = Vec::new();
        for f in &geometry.face_features {
            if helix_ids.contains(&f.index) || caps.contains(&f.index) || off_ids.contains(&f.index)
            {
                continue;
            }
            if f.surface_type == "plane" {
                if let Some(n) = f.normal {
                    if _dot(n, axis_dir).abs() > 1.0 - 1e-7 {
                        continue;
                    }
                }
            }
            if matches!(f.surface_type.as_str(), "cylinder" | "cone" | "torus") && same(f) {
                body.push(f);
                continue;
            }
            if f.surface_type == "sphere" {
                if let Some(ao) = f.axis_origin {
                    if _on_axis(&axis, ao) {
                        body.push(f);
                        continue;
                    }
                }
            }
            if f.surface_type == "cone"
                && f.axis_origin.is_some()
                && f.axis_direction.is_some()
                && hole_axes.iter().any(|h| {
                    _same_axis(
                        h,
                        &AxisCandidate {
                            label: String::new(),
                            score: 0.0,
                            origin: f.axis_origin,
                            direction: f.axis_direction,
                        },
                        1e-5,
                    )
                })
            {
                continue;
            }
            unknown.push(f.index);
        }
        let exterior_any = body.iter().any(|f| {
            f.surface_type == "cylinder"
                && f.orientation == 0
                && f.angular_span.unwrap_or(0.0) >= PI - 0.01
        });
        if !unknown.is_empty() || !exterior_any {
            continue;
        }
        struct HoleLine {
            face_ids: Vec<i64>,
            radius_mm: f64,
            diameter_mm: f64,
            axis_origin: (f64, f64, f64),
            axis_direction: (f64, f64, f64),
            kind: &'static str,
        }
        let mut lines: Vec<HoleLine> = Vec::new();
        for f in off_axis {
            let r = f.radius.unwrap_or(0.0);
            let fo = f.axis_origin.unwrap();
            let fd = f.axis_direction.unwrap();
            if let Some(line) = lines.iter_mut().find(|g| {
                (g.radius_mm - r).abs() <= 1e-6
                    && _same_axis(
                        &AxisCandidate {
                            label: String::new(),
                            score: 0.0,
                            origin: Some(g.axis_origin),
                            direction: Some(g.axis_direction),
                        },
                        &AxisCandidate {
                            label: String::new(),
                            score: 0.0,
                            origin: Some(fo),
                            direction: Some(fd),
                        },
                        1e-5,
                    )
            }) {
                line.face_ids.push(f.index);
            } else {
                let kind = if _dot(fd, axis_dir).abs() < 1.0 - 1e-7 {
                    "cross_hole"
                } else {
                    "axial_hole"
                };
                lines.push(HoleLine {
                    face_ids: vec![f.index],
                    radius_mm: r,
                    diameter_mm: 2.0 * r,
                    axis_origin: fo,
                    axis_direction: fd,
                    kind,
                });
            }
        }
        let body_ids: Vec<i64> = body
            .iter()
            .map(|f| f.index)
            .collect::<BTreeSet<_>>()
            .into_iter()
            .collect();
        let thread_ids: Vec<i64> = helix_ids.union(&caps).copied().collect();
        let holes_json: Vec<Value> = lines
            .into_iter()
            .map(|row| {
                serde_json::json!({
                    "face_ids": row.face_ids,
                    "radius_mm": py_round(row.radius_mm, 6),
                    "diameter_mm": py_round(row.diameter_mm, 6),
                    "axis_origin": [row.axis_origin.0, row.axis_origin.1, row.axis_origin.2],
                    "axis_direction": [row.axis_direction.0, row.axis_direction.1, row.axis_direction.2],
                    "kind": row.kind,
                })
            })
            .collect();
        let mut out = JsonMap::new();
        out.insert("method".to_string(), Value::String(VERSION.to_string()));
        out.insert("confidence".to_string(), Value::from(0.9));
        out.insert(
            "axis".to_string(),
            serde_json::json!({
                "origin": [axis_origin.0, axis_origin.1, axis_origin.2],
                "direction": [axis_dir.0, axis_dir.1, axis_dir.2],
            }),
        );
        out.insert("body_face_ids".to_string(), serde_json::json!(body_ids));
        out.insert("thread_face_ids".to_string(), serde_json::json!(thread_ids));
        out.insert("holes".to_string(), Value::Array(holes_json));
        out.insert("face_partition_complete".to_string(), Value::Bool(true));
        out.insert("cam_coverage_verified".to_string(), Value::Bool(false));
        out.insert(
            "machine_capability_verified".to_string(),
            Value::Bool(false),
        );
        return Some(out);
    }
    None
}

// py: classifier/cross_hole_routing.py::same_thread @ dfde218b6649
pub fn same_thread(axis: &AxisCandidate, thread: &JsonMap<String, Value>) -> bool {
    _same_axis(
        axis,
        &AxisCandidate {
            label: String::new(),
            score: 0.0,
            origin: thread.get("axis_origin").and_then(val_pt3),
            direction: thread.get("axis_direction").and_then(val_pt3),
        },
        1e-5,
    )
}

// py: classifier/cross_hole_routing.py::_dot @ 2262a5241f13
pub fn _dot(a: (f64, f64, f64), b: (f64, f64, f64)) -> f64 {
    a.0 * b.0 + a.1 * b.1 + a.2 * b.2
}

// py: classifier/cross_hole_routing.py::_on_axis @ 5c50de798144
pub fn _on_axis(axis: &AxisCandidate, point: (f64, f64, f64)) -> bool {
    let origin = axis.origin.unwrap_or((0.0, 0.0, 0.0));
    let direction = axis.direction.unwrap_or((0.0, 0.0, 1.0));
    let delta = (point.0 - origin.0, point.1 - origin.1, point.2 - origin.2);
    let along = _dot(delta, direction);
    (_dot(delta, delta) - along * along).max(0.0).sqrt() <= 1e-5
}
