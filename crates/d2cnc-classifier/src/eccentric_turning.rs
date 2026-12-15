//! Turned parts whose diameters sit on parallel, slightly offset axes (eccentric turning).
//!
//! A cam or eccentric shaft has every round face parallel to one direction. Most faces share the
//! main (spindle) axis; the eccentric diameters (lobes) share a parallel axis offset by a small
//! distance. A 2-axis lathe turns the main body in the usual setups and turns each offset axis in
//! one more setup that holds the part on that axis (offset soft jaws or an offset fixture).
//!
//! A bore on the main axis with a flat parallel to the axis (a D-bore) cannot be turned: the flat
//! is material inside the bore circle. It is milled on the VMC with the part held vertical.
//!
//! The rule proves a process family from a complete face partition, never CAM or machine
//! capability. Every face must be a main-axis turned face, a face square to the axis, an outer
//! face on one offset axis, or a D-bore face. Any other face rejects the rule.

use std::collections::BTreeSet;
use std::f64::consts::PI;

use sc_py::{py_round, JsonMap, Value};
use serde_json::json;

use crate::boundary_extent::boundary_interval;
use crate::models::{FaceFeature, StepGeometry};

pub const VERSION: &str = "parallel_axis_eccentric_turning_and_d_bore/v1";
/// Offset limit as a fraction of the eccentric diameter's radius.
pub const MAX_OFFSET_RATIO: f64 = 0.5;
const PARALLEL: f64 = 1.0 - 1e-7;
const FULL_TURN: f64 = 2.0 * PI - 1e-6;

type V3 = (f64, f64, f64);

fn dot(a: V3, b: V3) -> f64 {
    a.0 * b.0 + a.1 * b.1 + a.2 * b.2
}

fn unit(v: V3) -> Option<V3> {
    let l = dot(v, v).sqrt();
    if l <= 1e-12 || !l.is_finite() {
        return None;
    }
    Some((v.0 / l, v.1 / l, v.2 / l))
}

fn sub(a: V3, b: V3) -> V3 {
    (a.0 - b.0, a.1 - b.1, a.2 - b.2)
}

fn is_round(f: &FaceFeature) -> bool {
    matches!(f.surface_type.as_str(), "cylinder" | "cone" | "torus")
}

/// Two unit vectors square to `direction`; phase 0 is along the first (world X if possible).
fn frame(d: V3) -> (V3, V3) {
    for seed in [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0)] {
        let k = dot(seed, d);
        let u = (seed.0 - k * d.0, seed.1 - k * d.1, seed.2 - k * d.2);
        if dot(u, u).sqrt() > 0.5 {
            let u = unit(u).expect("non-zero orthogonal projection");
            let v = (
                d.1 * u.2 - d.2 * u.1,
                d.2 * u.0 - d.0 * u.2,
                d.0 * u.1 - d.1 * u.0,
            );
            return (u, v);
        }
    }
    unreachable!("a unit direction is not parallel to both X and Y")
}

fn radial(point: V3, origin: V3, fr: (V3, V3)) -> (f64, f64) {
    let delta = sub(point, origin);
    (dot(delta, fr.0), dot(delta, fr.1))
}

fn phase_deg(u: f64, v: f64) -> f64 {
    py_round(v.atan2(u).to_degrees().rem_euclid(360.0), 3)
}

fn shares_edge(geometry: &StepGeometry, a: i64, b: i64) -> bool {
    let (Some(ea), Some(eb)) = (geometry.face_edges.get(&a), geometry.face_edges.get(&b)) else {
        return false;
    };
    ea.iter().any(|e| eb.contains(e))
}

struct Group<'a> {
    position: (f64, f64),
    faces: Vec<&'a FaceFeature>,
}

// py: classifier/eccentric_turning.py::eccentric_turning_evidence (step-classifier fix/eccentric-turning-d-bore)
pub fn eccentric_turning_evidence(
    geometry: &StepGeometry,
    threads: &[JsonMap<String, Value>],
) -> Option<JsonMap<String, Value>> {
    if geometry.shape.is_none() || geometry.body_count != 1 || !threads.is_empty() {
        return None;
    }
    let faces = &geometry.face_features;
    if faces.iter().any(|f| !is_round(f) && f.surface_type != "plane") {
        return None;
    }
    let round: Vec<&FaceFeature> = faces.iter().filter(|f| is_round(f)).collect();
    if round.len() < 3 {
        return None;
    }
    let mut axes: Vec<(V3, V3)> = Vec::with_capacity(round.len());
    for f in &round {
        axes.push((f.axis_origin?, unit(f.axis_direction?)?));
    }
    let direction = axes[0].1;
    if axes.iter().any(|(_, d)| dot(*d, direction).abs() < PARALLEL) {
        return None;
    }
    let fr = frame(direction);
    let reference = axes[0].0;
    let tolerance = 1e-4;
    // Group the round faces by axis line (the axis position square to the common direction).
    let mut groups: Vec<Group> = Vec::new();
    for (f, (o, _)) in round.iter().zip(&axes) {
        let p = radial(*o, reference, fr);
        match groups
            .iter_mut()
            .find(|g| (g.position.0 - p.0).hypot(g.position.1 - p.1) <= tolerance)
        {
            Some(g) => g.faces.push(f),
            None => groups.push(Group {
                position: p,
                faces: vec![f],
            }),
        }
    }
    if groups.len() < 2 {
        return None;
    }
    // The main axis carries the most round surface area.
    let area = |g: &Group| g.faces.iter().map(|f| f.area).sum::<f64>();
    let main_index = (0..groups.len())
        .max_by(|&a, &b| area(&groups[a]).total_cmp(&area(&groups[b])))?;
    let main = &groups[main_index];
    let main_outer: Vec<&FaceFeature> = main
        .faces
        .iter()
        .copied()
        .filter(|f| {
            f.surface_type == "cylinder"
                && f.orientation == 0
                && f.angular_span.unwrap_or(0.0) >= FULL_TURN
        })
        .collect();
    if main_outer.len() < 2 {
        return None;
    }
    let origin = main.faces[0].axis_origin?;
    let base = dot(origin, direction);
    let (w0, w1) = boundary_interval(geometry, direction, None)?;
    let (low, high) = (w0 - base, w1 - base);
    let span = |f: &FaceFeature| {
        boundary_interval(geometry, direction, Some(f)).map(|(a, b)| (a - base, b - base))
    };

    // Every face on an offset axis must be an outer surface with a small offset.
    let mut setups: Vec<JsonMap<String, Value>> = Vec::new();
    let mut eccentric_ids: BTreeSet<i64> = BTreeSet::new();
    for (gi, group) in groups.iter().enumerate() {
        if gi == main_index {
            continue;
        }
        let (du, dv) = (
            group.position.0 - main.position.0,
            group.position.1 - main.position.1,
        );
        let offset = du.hypot(dv);
        let mut cylinders: Vec<&FaceFeature> = group
            .faces
            .iter()
            .copied()
            .filter(|f| f.surface_type == "cylinder")
            .collect();
        if offset <= 1e-3
            || cylinders.is_empty()
            || group.faces.iter().any(|f| f.orientation != 0)
            || cylinders
                .iter()
                .any(|f| offset > MAX_OFFSET_RATIO * f.radius.unwrap_or(0.0))
        {
            return None;
        }
        let mut spans: Vec<(i64, (f64, f64))> = Vec::new();
        for f in &group.faces {
            spans.push((f.index, span(f)?));
        }
        let span_of = |id: i64| spans.iter().find(|(i, _)| *i == id).map(|(_, s)| *s).unwrap();
        cylinders.sort_by(|a, b| span_of(a.index).0.total_cmp(&span_of(b.index).0));
        let s0 = spans.iter().map(|(_, s)| s.0).fold(f64::INFINITY, f64::min);
        let s1 = spans
            .iter()
            .map(|(_, s)| s.1)
            .fold(f64::NEG_INFINITY, f64::max);
        let phase = phase_deg(du, dv);
        let offset_r = py_round(offset, 6);
        let lobes: Vec<Value> = cylinders
            .iter()
            .map(|f| {
                let s = span_of(f.index);
                json!({
                    "face_id": f.index,
                    "diameter_mm": py_round(2.0 * f.radius.unwrap_or(0.0), 6),
                    "axial_range_mm": [py_round(s.0, 6), py_round(s.1, 6)],
                    "length_mm": py_round(s.1 - s.0, 6),
                    "full_round": f.angular_span.unwrap_or(0.0) >= FULL_TURN,
                    "offset_mm": offset_r,
                    "phase_deg": phase,
                })
            })
            .collect();
        let max_d = cylinders
            .iter()
            .map(|f| 2.0 * f.radius.unwrap_or(0.0))
            .fold(0.0, f64::max);
        let axis_origin = [
            py_round(origin.0 + du * fr.0 .0 + dv * fr.1 .0, 9),
            py_round(origin.1 + du * fr.0 .1 + dv * fr.1 .1, 9),
            py_round(origin.2 + du * fr.0 .2 + dv * fr.1 .2, 9),
        ];
        let mut ids: Vec<i64> = spans.iter().map(|(i, _)| *i).collect();
        ids.sort();
        eccentric_ids.extend(&ids);
        let mut op = JsonMap::new();
        op.insert("kind".into(), json!("eccentric_turning"));
        op.insert("face_ids".into(), json!(ids));
        op.insert(
            "axis".into(),
            json!({"origin": axis_origin, "direction": [direction.0, direction.1, direction.2]}),
        );
        op.insert("offset_mm".into(), json!(offset_r));
        op.insert("phase_deg".into(), json!(phase));
        op.insert(
            "axial_range_mm".into(),
            json!([py_round(s0, 6), py_round(s1, 6)]),
        );
        op.insert("lobes".into(), Value::Array(lobes));
        op.insert("diameter_mm".into(), json!(py_round(max_d, 6)));
        op.insert("length_mm".into(), json!(py_round(s1 - s0, 6)));
        op.insert(
            "turned_envelope_diameter_mm".into(),
            json!(py_round(max_d + 2.0 * offset, 6)),
        );
        op.insert("machine_role".into(), json!("lathe"));
        op.insert(
            "operation".into(),
            json!("Turn the eccentric diameters in an offset setup"),
        );
        op.insert(
            "workholding".into(),
            json!("Hold the part on the offset axis (offset soft jaws or an offset fixture)"),
        );
        op.insert("capability_status".into(), json!("unverified"));
        op.insert("process_gap".into(), json!("eccentric_workholding"));
        setups.push(op);
    }
    let num = |op: &JsonMap<String, Value>, k: &str| op.get(k).and_then(Value::as_f64).unwrap_or(0.0);
    let start = |op: &JsonMap<String, Value>| {
        op.get("axial_range_mm")
            .and_then(|v| v.get(0))
            .and_then(Value::as_f64)
            .unwrap_or(0.0)
    };
    setups.sort_by(|a, b| {
        start(a)
            .total_cmp(&start(b))
            .then(num(a, "phase_deg").total_cmp(&num(b, "phase_deg")))
    });
    let first_phase = setups.first().map(|s| num(s, "phase_deg")).unwrap_or(0.0);
    for s in &mut setups {
        let rel = py_round((num(s, "phase_deg") - first_phase).rem_euclid(360.0), 3);
        s.insert("relative_phase_deg".into(), json!(rel));
    }

    // Faces square to the axis are ends and shoulders; flats parallel to it must be D-bore flats.
    let square: BTreeSet<i64> = faces
        .iter()
        .filter(|f| {
            f.surface_type == "plane"
                && f.normal
                    .and_then(unit)
                    .map_or(false, |n| dot(n, direction).abs() >= PARALLEL)
        })
        .map(|f| f.index)
        .collect();
    let bores: Vec<&FaceFeature> = main
        .faces
        .iter()
        .copied()
        .filter(|f| f.surface_type == "cylinder" && f.orientation != 0)
        .collect();
    let mut d_bores: Vec<JsonMap<String, Value>> = Vec::new();
    let mut used: BTreeSet<i64> = BTreeSet::new();
    let mut milled: BTreeSet<i64> = BTreeSet::new();
    for flat in faces
        .iter()
        .filter(|f| f.surface_type == "plane" && !square.contains(&f.index))
    {
        let normal = unit(flat.normal?)?;
        if dot(normal, direction).abs() > 1e-7 {
            return None;
        }
        let distance = dot(sub(flat.center, origin), normal).abs();
        let flat_span = span(flat)?;
        let bore = bores.iter().copied().find(|b| {
            let Some(bs) = span(b) else { return false };
            distance < b.radius.unwrap_or(0.0) - 1e-4
                && bs.0 - 1e-4 <= flat_span.0
                && flat_span.1 <= bs.1 + 1e-4
                && shares_edge(geometry, b.index, flat.index)
        })?;
        if !used.insert(bore.index) {
            return None;
        }
        let bore_span = span(bore)?;
        let radius = bore.radius.unwrap_or(0.0);
        let open_low = (bore_span.0 - low).abs() < 1e-4;
        let open_high = (bore_span.1 - high).abs() < 1e-4;
        if !open_low && !open_high {
            return None;
        }
        let floor = if open_low { bore_span.1 } else { bore_span.0 };
        let mut floors: Vec<i64> = Vec::new();
        if !(open_low && open_high) {
            for f in faces {
                if square.contains(&f.index)
                    && f.orientation != 0
                    && span(f).map_or(false, |s| (s.0 - floor).abs() < 1e-4)
                    && shares_edge(geometry, f.index, bore.index)
                {
                    floors.push(f.index);
                }
            }
        }
        floors.sort();
        let (u, v) = radial(flat.center, origin, fr);
        let mut ids: BTreeSet<i64> = floors.iter().copied().collect();
        ids.insert(flat.index);
        ids.insert(bore.index);
        milled.extend(&ids);
        let open_end = if open_low && open_high {
            "both"
        } else if open_low {
            "low"
        } else {
            "high"
        };
        let mut op = JsonMap::new();
        op.insert("kind".into(), json!("d_bore"));
        op.insert(
            "face_ids".into(),
            json!(ids.into_iter().collect::<Vec<_>>()),
        );
        op.insert("flat_face_id".into(), json!(flat.index));
        op.insert("bore_face_id".into(), json!(bore.index));
        op.insert("floor_face_ids".into(), json!(floors));
        op.insert(
            "axis".into(),
            json!({"origin": [origin.0, origin.1, origin.2], "direction": [direction.0, direction.1, direction.2]}),
        );
        op.insert("bore_diameter_mm".into(), json!(py_round(2.0 * radius, 6)));
        op.insert("flat_distance_mm".into(), json!(py_round(distance, 6)));
        op.insert(
            "across_flat_mm".into(),
            json!(py_round(radius + distance, 6)),
        );
        op.insert("flat_phase_deg".into(), json!(phase_deg(u, v)));
        op.insert(
            "depth_mm".into(),
            json!(py_round(bore_span.1 - bore_span.0, 6)),
        );
        op.insert("open_end".into(), json!(open_end));
        op.insert(
            "axial_range_mm".into(),
            json!([py_round(bore_span.0, 6), py_round(bore_span.1, 6)]),
        );
        op.insert(
            "max_predrill_diameter_mm".into(),
            json!(py_round(2.0 * distance, 6)),
        );
        op.insert(
            "max_cutter_diameter_mm".into(),
            json!(py_round(radius + distance, 6)),
        );
        op.insert("sharp_internal_corners".into(), json!(true));
        op.insert("machine_role".into(), json!("vmc"));
        op.insert(
            "operation".into(),
            json!("Mill the D-bore with the part vertical (drill under the flat, then mill the D outline)"),
        );
        op.insert("capability_status".into(), json!("unverified"));
        op.insert("process_gap".into(), json!("secondary_milling"));
        d_bores.push(op);
    }
    if setups.is_empty() {
        return None;
    }
    let turned: Vec<i64> = main
        .faces
        .iter()
        .map(|f| f.index)
        .filter(|i| !milled.contains(i))
        .collect::<BTreeSet<_>>()
        .into_iter()
        .collect();
    let mut partition: BTreeSet<i64> = turned.iter().copied().collect();
    partition.extend(&square);
    partition.extend(&milled);
    partition.extend(&eccentric_ids);
    let all: BTreeSet<i64> = faces.iter().map(|f| f.index).collect();
    if partition != all {
        return None;
    }
    let stock = main_outer
        .iter()
        .map(|f| 2.0 * f.radius.unwrap_or(0.0))
        .chain(setups.iter().map(|s| num(s, "turned_envelope_diameter_mm")))
        .fold(0.0, f64::max);
    let n_setups = setups.len();
    let mut operations: Vec<Value> = setups.into_iter().map(Value::Object).collect();
    operations.extend(d_bores.into_iter().map(Value::Object));
    let mut out = JsonMap::new();
    out.insert("method".into(), json!(VERSION));
    out.insert(
        "axis".into(),
        json!({"origin": [origin.0, origin.1, origin.2], "direction": [direction.0, direction.1, direction.2]}),
    );
    out.insert("coaxial_face_ids".into(), json!(turned));
    out.insert(
        "end_and_shoulder_face_ids".into(),
        json!(square.difference(&milled).copied().collect::<Vec<_>>()),
    );
    out.insert("eccentric_setups".into(), json!(n_setups));
    out.insert("secondary_operations".into(), Value::Array(operations));
    out.insert(
        "partition_face_ids".into(),
        json!(partition.into_iter().collect::<Vec<_>>()),
    );
    out.insert("face_partition_complete".into(), json!(true));
    out.insert("axial_length_mm".into(), json!(py_round(high - low, 6)));
    out.insert("stock_diameter_min_mm".into(), json!(py_round(stock, 6)));
    out.insert("confidence".into(), json!(0.9));
    out.insert("cam_coverage_verified".into(), json!(false));
    out.insert("machine_capability_verified".into(), json!(false));
    out.insert(
        "scope".into(),
        json!("Process family only. Workholding on the offset axes and the D-bore milling stay unverified."),
    );
    Some(out)
}
