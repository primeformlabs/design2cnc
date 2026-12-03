//! Conservative face partition for eccentric and helically featured shafts.

use std::collections::BTreeSet;
use std::f64::consts::PI;

use sc_py::{py_round, IndexMap, JsonMap, Value};

use crate::boundary_extent::boundary_interval;
use crate::lathe_cam_bridge;
use crate::models::{AxisCandidate, FaceFeature, StepGeometry};
use crate::spin_test::{_axis_candidates, _same_axis};

pub const VERSION: &str = "two_journals_complete_face_partition/v2";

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

// py: classifier/shaft_routing.py::_helical_operations @ 9114fd2e97ed
pub fn _helical_operations(
    geometry: &StepGeometry,
    threads: &[JsonMap<String, Value>],
    axis: &AxisCandidate,
) -> Vec<JsonMap<String, Value>> {
    let axis_origin = axis.origin.unwrap_or((0.0, 0.0, 0.0));
    let axis_dir = axis.direction.unwrap_or((0.0, 0.0, 1.0));
    let mut operations: Vec<JsonMap<String, Value>> = Vec::new();
    for group in lathe_cam_bridge().thread_extraction_groups(threads) {
        if group.is_empty() {
            continue;
        }
        let mut bounds: Vec<f64> = Vec::new();
        let mut leads: Vec<f64> = Vec::new();
        let mut hands: BTreeSet<String> = BTreeSet::new();
        let mut face_ids: BTreeSet<i64> = BTreeSet::new();
        let mut edge_ids: Vec<i64> = Vec::new();
        for edge in &group {
            let eo = edge
                .get("axis_origin")
                .and_then(val_pt3)
                .unwrap_or((0.0, 0.0, 0.0));
            let ed = edge
                .get("axis_direction")
                .and_then(val_pt3)
                .unwrap_or((0.0, 0.0, 1.0));
            let shift = (eo.0 - axis_origin.0) * axis_dir.0
                + (eo.1 - axis_origin.1) * axis_dir.1
                + (eo.2 - axis_origin.2) * axis_dir.2;
            let alignment = ed.0 * axis_dir.0 + ed.1 * axis_dir.1 + ed.2 * axis_dir.2;
            for key in ["z_min_mm", "z_max_mm"] {
                if let Some(z) = edge.get(key).and_then(val_f64) {
                    bounds.push(shift + alignment * z);
                }
            }
            if let Some(l) = edge.get("measured_lead_mm").and_then(val_f64) {
                leads.push(l);
            }
            if let Some(h) = edge.get("handedness").and_then(Value::as_str) {
                hands.insert(h.to_string());
            }
            if let Some(arr) = edge.get("face_ids").and_then(Value::as_array) {
                for v in arr {
                    if let Some(fid) = v.as_i64() {
                        face_ids.insert(fid);
                    }
                }
            }
            if let Some(eid) = edge.get("edge_id").and_then(Value::as_i64) {
                edge_ids.push(eid);
            }
        }
        edge_ids.sort();
        // Python math.fsum (exact), not sum(). Finite measured leads: no OverflowError / ValueError.
        let lead = sc_py::py_fsum(leads.iter().copied()).unwrap_or(f64::NAN) / (leads.len() as f64);
        let max_lead = leads.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let min_lead = leads.iter().copied().fold(f64::INFINITY, f64::min);
        let consistent = (max_lead - min_lead) <= (lead * 0.002).max(0.005);
        let caps = lathe_cam_bridge().thread_termination_faces(geometry, &group);
        for &c in &caps {
            face_ids.insert(c);
        }
        let min_b = bounds.iter().copied().fold(f64::INFINITY, f64::min);
        let max_b = bounds.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let mut op = JsonMap::new();
        op.insert(
            "kind".to_string(),
            Value::String("helical_secondary_operation".to_string()),
        );
        op.insert(
            "face_ids".to_string(),
            serde_json::json!(face_ids.into_iter().collect::<Vec<_>>()),
        );
        op.insert("edge_ids".to_string(), serde_json::json!(edge_ids));
        op.insert(
            "thread_termination_face_ids".to_string(),
            serde_json::json!(caps),
        );
        op.insert(
            "axial_range_mm".to_string(),
            serde_json::json!([min_b, max_b]),
        );
        op.insert(
            "lead_mm".to_string(),
            if consistent {
                Value::from(lead)
            } else {
                Value::Null
            },
        );
        op.insert(
            "lead_status".to_string(),
            Value::String(if consistent { "measured" } else { "unresolved" }.to_string()),
        );
        op.insert(
            "handedness".to_string(),
            if hands.len() == 1 {
                Value::String(hands.into_iter().next().unwrap())
            } else {
                Value::Null
            },
        );
        op.insert(
            "form".to_string(),
            Value::String("unresolved_helical_tooth_or_custom_thread".to_string()),
        );
        op.insert("standard".to_string(), Value::Null);
        op.insert(
            "operation".to_string(),
            Value::String("Helical tooth or custom thread machining".to_string()),
        );
        op.insert(
            "capability_status".to_string(),
            Value::String("unsupported".to_string()),
        );
        op.insert(
            "process_gap".to_string(),
            Value::String("qualified_helical_profile_strategy_required".to_string()),
        );
        operations.push(op);
    }
    operations
}

// py: classifier/shaft_routing.py::shaft_routing_evidence @ aa3192e92c78
pub fn shaft_routing_evidence(
    geometry: &StepGeometry,
    threads: &[JsonMap<String, Value>],
) -> Option<JsonMap<String, Value>> {
    if geometry.shape.is_none() || geometry.body_count != 1 {
        return None;
    }
    let exterior: Vec<&FaceFeature> = geometry
        .face_features
        .iter()
        .filter(|f| {
            f.surface_type == "cylinder"
                && f.orientation == 0
                && f.angular_span.unwrap_or(0.0) >= PI
        })
        .collect();
    if exterior.len() < 2 {
        return None;
    }
    if threads.is_empty() {
        let first = exterior[0];
        let reference = AxisCandidate {
            label: String::new(),
            score: 0.0,
            origin: first.axis_origin,
            direction: first.axis_direction,
        };
        if exterior.iter().all(|f| {
            _same_axis(
                &reference,
                &AxisCandidate {
                    label: String::new(),
                    score: 0.0,
                    origin: f.axis_origin,
                    direction: f.axis_direction,
                },
                1e-5,
            )
        }) {
            return None;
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

    for axis in _axis_candidates(geometry) {
        if axis.score <= 0.0 {
            continue;
        }
        let axis_origin = axis.origin.unwrap_or((0.0, 0.0, 0.0));
        let axis_dir = axis.direction.unwrap_or((0.0, 0.0, 1.0));
        let dot =
            |v: (f64, f64, f64)| -> f64 { v.0 * axis_dir.0 + v.1 * axis_dir.1 + v.2 * axis_dir.2 };
        let base = dot(axis_origin);
        let same = |f: &FaceFeature| -> bool {
            _same_axis(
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
        let curves: Vec<&FaceFeature> = geometry
            .face_features
            .iter()
            .filter(|f| matches!(f.surface_type.as_str(), "cylinder" | "cone" | "torus") && same(f))
            .collect();
        let cylinders: Vec<&FaceFeature> = curves
            .iter()
            .copied()
            .filter(|f| {
                f.surface_type == "cylinder"
                    && f.orientation == 0
                    && f.angular_span.unwrap_or(0.0) >= PI
            })
            .collect();
        if cylinders.len() < 2 {
            continue;
        }
        let Some(whole) = boundary_interval(geometry, axis_dir, None) else {
            continue;
        };
        let mut spans: IndexMap<i64, (f64, f64)> = IndexMap::new();
        let mut all_ok = true;
        for &f in &cylinders {
            match boundary_interval(geometry, axis_dir, Some(f)) {
                Some((s0, s1)) => {
                    spans.insert(f.index, (s0 - base, s1 - base));
                }
                None => {
                    all_ok = false;
                    break;
                }
            }
        }
        if !all_ok {
            continue;
        }
        let low = whole.0 - base;
        let high = whole.1 - base;
        let length = high - low;
        let journals: Vec<(&FaceFeature, (f64, f64))> = cylinders
            .iter()
            .copied()
            .filter_map(|f| {
                let s = spans[&f.index];
                let r = f.radius?;
                if r != 0.0 && s.1 - s.0 >= length * 0.1 && length >= 2.5 * r {
                    Some((f, s))
                } else {
                    None
                }
            })
            .collect();
        let mut pairs: Vec<(&FaceFeature, &FaceFeature)> = Vec::new();
        for &(a, sa) in &journals {
            for &(b, sb) in &journals {
                if a.index < b.index
                    && (a.radius.unwrap() - b.radius.unwrap()).abs() < 1e-5
                    && sa.0.min(sb.0) <= low + length * 0.1
                    && sa.1.max(sb.1) >= high - length * 0.1
                    && sa.1.min(sb.1) < sa.0.max(sb.0)
                {
                    pairs.push((a, b));
                }
            }
        }
        if pairs.is_empty() {
            continue;
        }
        let body_ids: BTreeSet<i64> = curves.iter().map(|f| f.index).collect();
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
        if !threads.is_empty()
            && !threads.iter().all(|t| {
                _same_axis(
                    &axis,
                    &AxisCandidate {
                        label: String::new(),
                        score: 0.0,
                        origin: t.get("axis_origin").and_then(val_pt3),
                        direction: t.get("axis_direction").and_then(val_pt3),
                    },
                    1e-5,
                )
            })
        {
            continue;
        }
        let exclude: BTreeSet<i64> = caps.union(&helix_ids).copied().collect();
        let flats = lathe_cam_bridge().recognize_flats_slots_pockets(
            geometry,
            axis_origin,
            axis_dir,
            &exclude,
        );
        let recesses: Vec<JsonMap<String, Value>> = flats
            .into_iter()
            .filter(|f| {
                let kind_ok = matches!(
                    f.get("kind").and_then(Value::as_str),
                    Some("pocket_floor" | "slot_floor" | "keyway")
                );
                let norm_ok = f
                    .get("normal")
                    .and_then(val_pt3)
                    .map(|n| dot(n).abs() < 1e-7)
                    .unwrap_or(false);
                let b_ok = f
                    .get("boundary")
                    .and_then(Value::as_object)
                    .and_then(|b| b.get("ok"))
                    .and_then(Value::as_bool)
                    .unwrap_or(false);
                kind_ok && norm_ok && b_ok
            })
            .collect();
        let mut recess_ids: BTreeSet<i64> = BTreeSet::new();
        for f in &recesses {
            if let Some(arr) = f.get("source_face_ids").and_then(Value::as_array) {
                for v in arr {
                    if let Some(fid) = v.as_i64() {
                        recess_ids.insert(fid);
                    }
                }
            }
        }
        let planes: BTreeSet<i64> = geometry
            .face_features
            .iter()
            .filter(|f| {
                f.surface_type == "plane"
                    && f.normal.map(|n| dot(n).abs() > 1.0 - 1e-7).unwrap_or(false)
            })
            .map(|f| f.index)
            .collect();
        let remaining: Vec<&FaceFeature> = geometry
            .face_features
            .iter()
            .filter(|f| {
                !body_ids.contains(&f.index)
                    && !helix_ids.contains(&f.index)
                    && !caps.contains(&f.index)
                    && !recess_ids.contains(&f.index)
                    && !planes.contains(&f.index)
            })
            .collect();

        let mut discs: Vec<JsonMap<String, Value>> = Vec::new();
        let mut disc_face_ids_all: BTreeSet<i64> = BTreeSet::new();
        if !remaining.is_empty() {
            let outer: Vec<&FaceFeature> = remaining
                .iter()
                .copied()
                .filter(|f| {
                    f.surface_type == "cylinder"
                        && f.orientation == 0
                        && f.axis_direction
                            .map(|ad| dot(ad).abs() > 1.0 - 1e-7)
                            .unwrap_or(false)
                        && f.angular_span.unwrap_or(0.0) >= 2.0 * PI - 1e-6
                })
                .collect();
            if outer.len() != 1 {
                continue;
            }
            let disc = outer[0];
            let disc_origin = disc.axis_origin.unwrap_or((0.0, 0.0, 0.0));
            let disc_dir = disc.axis_direction.unwrap_or((0.0, 0.0, 1.0));
            let disc_axis = AxisCandidate {
                label: String::new(),
                score: 0.0,
                origin: disc.axis_origin,
                direction: disc.axis_direction,
            };
            if remaining.iter().any(|f| {
                !matches!(f.surface_type.as_str(), "cylinder" | "cone")
                    || f.orientation != 0
                    || !_same_axis(
                        &disc_axis,
                        &AxisCandidate {
                            label: String::new(),
                            score: 0.0,
                            origin: f.axis_origin,
                            direction: f.axis_direction,
                        },
                        1e-5,
                    )
            }) {
                continue;
            }
            let delta = (
                disc_origin.0 - axis_origin.0,
                disc_origin.1 - axis_origin.1,
                disc_origin.2 - axis_origin.2,
            );
            let d_dot = dot(delta);
            let offset = (delta.0 * delta.0 + delta.1 * delta.1 + delta.2 * delta.2
                - d_dot * d_dot)
                .max(0.0)
                .sqrt();
            let mut disc_intervals: Vec<(f64, f64)> = Vec::new();
            let mut disc_ok = true;
            for &f in &remaining {
                match boundary_interval(geometry, axis_dir, Some(f)) {
                    Some(s) => disc_intervals.push(s),
                    None => {
                        disc_ok = false;
                        break;
                    }
                }
            }
            if !disc_ok {
                continue;
            }
            let ds0 = disc_intervals
                .iter()
                .map(|s| s.0 - base)
                .fold(f64::INFINITY, f64::min);
            let ds1 = disc_intervals
                .iter()
                .map(|s| s.1 - base)
                .fold(f64::NEG_INFINITY, f64::max);
            let left: Vec<&FaceFeature> = cylinders
                .iter()
                .copied()
                .filter(|f| (spans[&f.index].1 - ds0).abs() < 1e-4)
                .collect();
            let right: Vec<&FaceFeature> = cylinders
                .iter()
                .copied()
                .filter(|f| (spans[&f.index].0 - ds1).abs() < 1e-4)
                .collect();
            if left.is_empty() || right.is_empty() || offset <= 1e-4 || ds0 <= low || ds1 >= high {
                continue;
            }
            let max_lr = left
                .iter()
                .chain(right.iter())
                .filter_map(|f| f.radius)
                .fold(f64::NEG_INFINITY, f64::max);
            let disc_r = disc.radius.unwrap_or(0.0);
            if disc_r <= offset + max_lr + 1e-4 {
                continue;
            }
            let rem_ids: Vec<i64> = remaining
                .iter()
                .map(|f| f.index)
                .collect::<BTreeSet<_>>()
                .into_iter()
                .collect();
            for &id in &rem_ids {
                disc_face_ids_all.insert(id);
            }
            let mut d_op = JsonMap::new();
            d_op.insert(
                "kind".to_string(),
                Value::String("eccentric_disc".to_string()),
            );
            d_op.insert("face_ids".to_string(), serde_json::json!(rem_ids));
            d_op.insert(
                "axis".to_string(),
                serde_json::json!({
                    "origin": [disc_origin.0, disc_origin.1, disc_origin.2],
                    "direction": [disc_dir.0, disc_dir.1, disc_dir.2],
                }),
            );
            d_op.insert("offset_mm".to_string(), Value::from(py_round(offset, 6)));
            d_op.insert(
                "diameter_mm".to_string(),
                Value::from(py_round(2.0 * disc_r, 6)),
            );
            d_op.insert("axial_range_mm".to_string(), serde_json::json!([ds0, ds1]));
            d_op.insert("length_mm".to_string(), Value::from(py_round(ds1 - ds0, 6)));
            d_op.insert(
                "operation".to_string(),
                Value::String("Eccentric turning or contour milling".to_string()),
            );
            d_op.insert(
                "capability_status".to_string(),
                Value::String("unverified".to_string()),
            );
            d_op.insert(
                "process_gap".to_string(),
                Value::String("eccentric_workholding_or_contour_milling".to_string()),
            );
            discs.push(d_op);
        }
        if discs.is_empty() && threads.is_empty() {
            continue;
        }
        let helices = _helical_operations(geometry, threads, &axis);
        let mut region_low = f64::INFINITY;
        let mut region_high = f64::NEG_INFINITY;
        for d in discs.iter().chain(helices.iter()) {
            if let Some(arr) = d.get("axial_range_mm").and_then(Value::as_array) {
                if arr.len() >= 2 {
                    if let (Some(r0), Some(r1)) = (val_f64(&arr[0]), val_f64(&arr[1])) {
                        region_low = region_low.min(r0);
                        region_high = region_high.max(r1);
                    }
                }
            }
        }
        let flanked = pairs.iter().any(|&(a, b)| {
            (spans[&a.index].1 <= region_low + 1e-4 && spans[&b.index].0 >= region_high - 1e-4)
                || (spans[&b.index].1 <= region_low + 1e-4
                    && spans[&a.index].0 >= region_high - 1e-4)
        });
        if !flanked {
            continue;
        }
        let mut operations: Vec<Value> = discs
            .into_iter()
            .chain(helices.into_iter())
            .map(Value::Object)
            .collect();
        for f in &recesses {
            let is_keyway = f.get("kind").and_then(Value::as_str) == Some("keyway");
            let mut op = JsonMap::new();
            op.insert(
                "kind".to_string(),
                Value::String(if is_keyway { "keyway" } else { "side_recess" }.to_string()),
            );
            op.insert(
                "face_ids".to_string(),
                f.get("source_face_ids").cloned().unwrap_or(Value::Null),
            );
            op.insert(
                "operation".to_string(),
                Value::String(
                    if is_keyway {
                        "Mill the keyway"
                    } else {
                        "Mill the side recess"
                    }
                    .to_string(),
                ),
            );
            op.insert(
                "capability_status".to_string(),
                Value::String("unverified".to_string()),
            );
            op.insert(
                "process_gap".to_string(),
                Value::String("secondary_milling".to_string()),
            );
            for k in ["width_mm", "length_mm", "depth_mm"] {
                if let Some(v) = f.get(k) {
                    op.insert(k.to_string(), v.clone());
                }
            }
            operations.push(Value::Object(op));
        }
        let mut partition: BTreeSet<i64> = BTreeSet::new();
        partition.extend(&body_ids);
        partition.extend(&helix_ids);
        partition.extend(&caps);
        partition.extend(&recess_ids);
        partition.extend(&planes);
        partition.extend(&disc_face_ids_all);
        let all_face_ids: BTreeSet<i64> = geometry.face_features.iter().map(|f| f.index).collect();
        if partition != all_face_ids {
            continue;
        }
        let mut journal_ids: BTreeSet<i64> = BTreeSet::new();
        for &(a, b) in &pairs {
            journal_ids.insert(a.index);
            journal_ids.insert(b.index);
        }
        let mut out = JsonMap::new();
        out.insert("method".to_string(), Value::String(VERSION.to_string()));
        out.insert(
            "axis".to_string(),
            serde_json::json!({
                "origin": [axis_origin.0, axis_origin.1, axis_origin.2],
                "direction": [axis_dir.0, axis_dir.1, axis_dir.2],
            }),
        );
        out.insert(
            "journal_face_ids".to_string(),
            serde_json::json!(journal_ids.into_iter().collect::<Vec<_>>()),
        );
        out.insert(
            "coaxial_face_ids".to_string(),
            serde_json::json!(body_ids.into_iter().collect::<Vec<_>>()),
        );
        out.insert(
            "end_and_shoulder_face_ids".to_string(),
            serde_json::json!(planes.into_iter().collect::<Vec<_>>()),
        );
        out.insert(
            "thread_termination_face_ids".to_string(),
            serde_json::json!(caps.into_iter().collect::<Vec<_>>()),
        );
        out.insert("secondary_operations".to_string(), Value::Array(operations));
        out.insert(
            "partition_face_ids".to_string(),
            serde_json::json!(partition.into_iter().collect::<Vec<_>>()),
        );
        out.insert("face_partition_complete".to_string(), Value::Bool(true));
        out.insert(
            "axial_length_mm".to_string(),
            Value::from(py_round(length, 6)),
        );
        out.insert("confidence".to_string(), Value::from(0.9));
        out.insert("cam_coverage_verified".to_string(), Value::Bool(false));
        out.insert(
            "machine_capability_verified".to_string(),
            Value::Bool(false),
        );
        out.insert(
            "scope".to_string(),
            Value::String(
                "Process family only. Original material and all secondary features remain."
                    .to_string(),
            ),
        );
        return Some(out);
    }
    None
}
