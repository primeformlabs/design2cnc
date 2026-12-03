//! Independent analytic body evidence; never a substitute for whole-solid overlap.

use std::collections::BTreeSet;

use sc_py::{py_round, JsonMap, PyFloat, Value};

use crate::lathe_cam_bridge;
use crate::models::{AxisCandidate, FaceFeature, StepGeometry};
use crate::spin_test::{_axis_candidates, _bounds_diagonal, _same_axis};

fn val_pt3(val: &Value) -> Option<(f64, f64, f64)> {
    let arr = val.as_array()?;
    if arr.len() != 3 {
        return None;
    }
    Some((arr[0].as_f64()?, arr[1].as_f64()?, arr[2].as_f64()?))
}

// py: classifier/coaxial_body.py::coaxial_body_evidence @ 2f976d4094c4
pub fn coaxial_body_evidence(
    geometry: &StepGeometry,
    threads: &[JsonMap<String, Value>],
) -> JsonMap<String, Value> {
    let candidates = _axis_candidates(geometry);
    let tol = (_bounds_diagonal(geometry) * 1e-5).max(1e-8);
    let mut groups: Vec<(f64, AxisCandidate, Vec<&FaceFeature>)> = Vec::new();
    for axis in candidates {
        let faces: Vec<&FaceFeature> = geometry
            .face_features
            .iter()
            .filter(|f| {
                f.surface_type == "cylinder"
                    && f.axis_origin.is_some()
                    && f.axis_direction.is_some()
                    && _same_axis(
                        &axis,
                        &AxisCandidate {
                            label: String::new(),
                            score: 0.0,
                            origin: f.axis_origin,
                            direction: f.axis_direction,
                        },
                        tol,
                    )
            })
            .collect();
        if !faces.is_empty() {
            let area: f64 = faces.iter().map(|f| f.area).sum();
            groups.push((area, axis, faces));
        }
    }
    if groups.is_empty() {
        let mut out = JsonMap::new();
        out.insert(
            "status".to_string(),
            Value::String("not_identified".to_string()),
        );
        out.insert(
            "whole_part_coverage_verified".to_string(),
            Value::Bool(false),
        );
        return out;
    }
    let (_, axis, faces) = sc_py::py_max_by_key(groups, |g| PyFloat(g.0)).unwrap();
    let axis_origin = axis.origin.unwrap_or((0.0, 0.0, 0.0));
    let axis_dir = axis.direction.unwrap_or((0.0, 0.0, 1.0));
    let included: BTreeSet<i64> = faces.iter().map(|f| f.index).collect();
    let mut secondary: Vec<Value> = Vec::new();
    for f in &geometry.face_features {
        if f.surface_type == "cylinder" && !included.contains(&f.index) {
            let mut row = JsonMap::new();
            row.insert("face_ids".to_string(), serde_json::json!([f.index]));
            row.insert(
                "kind".to_string(),
                Value::String(
                    if f.orientation == 1 {
                        "off_axis_hole"
                    } else {
                        "noncoaxial_outer_curve"
                    }
                    .to_string(),
                ),
            );
            row.insert(
                "axis".to_string(),
                serde_json::json!({
                    "origin": f.axis_origin.map(|o| [o.0, o.1, o.2]),
                    "direction": f.axis_direction.map(|d| [d.0, d.1, d.2]),
                }),
            );
            row.insert("radius_mm".to_string(), serde_json::json!(f.radius));
            row.insert(
                "operation".to_string(),
                Value::String(
                    if f.orientation == 1 {
                        "Secondary drilling / hole strategy review"
                    } else {
                        "Secondary contour machining"
                    }
                    .to_string(),
                ),
            );
            row.insert("status".to_string(), Value::String("remaining".to_string()));
            secondary.push(Value::Object(row));
        } else if f.surface_type == "plane" {
            if let Some(n) = f.normal {
                let dot = n.0 * axis_dir.0 + n.1 * axis_dir.1 + n.2 * axis_dir.2;
                if dot.abs() < 1e-5 && f.area >= 1.0 {
                    let mut row = JsonMap::new();
                    row.insert("face_ids".to_string(), serde_json::json!([f.index]));
                    row.insert("kind".to_string(), Value::String("side_flat".to_string()));
                    row.insert(
                        "operation".to_string(),
                        Value::String("Secondary milling".to_string()),
                    );
                    row.insert("status".to_string(), Value::String("remaining".to_string()));
                    secondary.push(Value::Object(row));
                }
            }
        }
    }
    let mut thread_regions: Vec<Value> = Vec::new();
    if !threads.is_empty() {
        for group in lathe_cam_bridge().thread_extraction_groups(threads) {
            if group.is_empty() {
                continue;
            }
            let t = &group[0];
            let t_origin = t.get("axis_origin").and_then(val_pt3);
            let t_dir = t.get("axis_direction").and_then(val_pt3);
            let coaxial = _same_axis(
                &axis,
                &AxisCandidate {
                    label: String::new(),
                    score: 0.0,
                    origin: t_origin,
                    direction: t_dir,
                },
                tol,
            );
            let mut face_ids: BTreeSet<i64> = BTreeSet::new();
            for edge in &group {
                if let Some(arr) = edge.get("face_ids").and_then(Value::as_array) {
                    for v in arr {
                        if let Some(fid) = v.as_i64() {
                            face_ids.insert(fid);
                        }
                    }
                }
            }
            let mut row = JsonMap::new();
            row.insert(
                "face_ids".to_string(),
                serde_json::json!(face_ids.into_iter().collect::<Vec<_>>()),
            );
            row.insert(
                "side".to_string(),
                t.get("side").cloned().unwrap_or(Value::Null),
            );
            row.insert(
                "axis".to_string(),
                serde_json::json!({
                    "origin": t.get("axis_origin").cloned().unwrap_or(Value::Null),
                    "direction": t.get("axis_direction").cloned().unwrap_or(Value::Null),
                }),
            );
            row.insert("coaxial_with_body".to_string(), Value::Bool(coaxial));
            row.insert(
                "operation".to_string(),
                Value::String(
                    if coaxial {
                        "Thread machining (unsupported)"
                    } else {
                        "Secondary thread machining (unsupported)"
                    }
                    .to_string(),
                ),
            );
            row.insert("status".to_string(), Value::String("remaining".to_string()));
            thread_regions.push(Value::Object(row));
        }
    }
    let outlines: Vec<Value> = if geometry.shape.is_some() {
        lathe_cam_bridge()
            .intermediate_outline_evidence(geometry, axis_origin, axis_dir)
            .into_iter()
            .map(Value::Object)
            .collect()
    } else {
        Vec::new()
    };
    let coaxial_area: f64 = faces.iter().map(|f| f.area).sum();
    let radii: Vec<f64> = faces
        .iter()
        .filter_map(|f| f.radius.filter(|&r| r != 0.0))
        .map(|r| PyFloat(py_round(r, 6)))
        .collect::<BTreeSet<PyFloat>>()
        .into_iter()
        .map(|r| r.0)
        .collect();
    let mut out = JsonMap::new();
    out.insert(
        "status".to_string(),
        Value::String("analytic_surfaces_identified".to_string()),
    );
    out.insert(
        "method".to_string(),
        Value::String("grouped_coaxial_cylindrical_surfaces".to_string()),
    );
    out.insert(
        "axis".to_string(),
        serde_json::json!({
            "origin": [axis_origin.0, axis_origin.1, axis_origin.2],
            "direction": [axis_dir.0, axis_dir.1, axis_dir.2],
        }),
    );
    out.insert(
        "coaxial_face_ids".to_string(),
        serde_json::json!(included.into_iter().collect::<Vec<_>>()),
    );
    out.insert(
        "coaxial_surface_area_mm2".to_string(),
        Value::from(coaxial_area),
    );
    out.insert(
        "coaxial_surface_fraction".to_string(),
        Value::from(coaxial_area / geometry.surface_area.unwrap_or(0.0).max(1e-12)),
    );
    out.insert("radii_mm".to_string(), serde_json::json!(radii));
    out.insert("secondary_features".to_string(), Value::Array(secondary));
    out.insert("thread_regions".to_string(), Value::Array(thread_regions));
    out.insert("end_outlines".to_string(), Value::Array(outlines));
    out.insert(
        "whole_part_coverage_verified".to_string(),
        Value::Bool(false),
    );
    out.insert("automatic_family_proof".to_string(), Value::Bool(false));
    out.insert(
        "scope".to_string(),
        Value::String(
            "Measured coaxial surface subset, not a solid with secondary features removed. All secondary features and threads remain in original geometry and complete-part coverage."
                .to_string(),
        ),
    );
    out
}

// py: classifier/coaxial_body.py::reviewed_turning_flow @ 090dee71660e
pub fn reviewed_turning_flow(body: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    let mut remaining: Vec<Value> = Vec::new();
    if let Some(arr) = body.get("secondary_features").and_then(Value::as_array) {
        remaining.extend(arr.iter().cloned());
    }
    if let Some(arr) = body.get("thread_regions").and_then(Value::as_array) {
        remaining.extend(arr.iter().cloned());
    }
    let mut out = JsonMap::new();
    out.insert(
        "routing_evidence".to_string(),
        Value::String("weak".to_string()),
    );
    out.insert(
        "selected_family".to_string(),
        Value::String("turning".to_string()),
    );
    out.insert(
        "basis".to_string(),
        Value::String("human_review".to_string()),
    );
    out.insert(
        "summary".to_string(),
        Value::String(
            "Routing evidence for the Turning flow; machinability is decided by that flow's CAM. Human review selects this flow; execution remains unverified."
                .to_string(),
        ),
    );
    out.insert(
        "operations".to_string(),
        serde_json::json!([
            {
                "sequence": 1,
                "operation": "Review turning setup and coaxial surface candidates",
                "rationale": "Confirm spindle orientation, workholding and access.",
            },
            {
                "sequence": 2,
                "operation": "Plan supported turning preparation",
                "rationale": "Verify an intermediate target and actual cutting before execution.",
            },
            {
                "sequence": 3,
                "operation": "Plan remaining threads and secondary features",
                "rationale": "Preserve noncircular contours and off-axis holes; no whole-part completion claim.",
            },
        ]),
    );
    out.insert("issues".to_string(), Value::Array(Vec::new()));
    out.insert("remaining_operations".to_string(), Value::Array(remaining));
    out.insert(
        "assumptions".to_string(),
        serde_json::json!([
            "Planning proposal only; no toolpath, simulation or machine readiness is approved."
        ]),
    );
    out
}
