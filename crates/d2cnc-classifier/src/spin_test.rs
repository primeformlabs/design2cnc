//! Rotational symmetry test via 2D plane-section area overlap (`classifier/spin_test.py`).

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;

use d2cnc_clipper::{
    Area as clipper_area, Path as ClipperPath, Paths as ClipperPaths, Pyclipper, CT_INTERSECTION,
    CT_UNION, PFT_EVENODD, PFT_NONZERO, PT_CLIP, PT_SUBJECT,
};
use sc_np::{norm, np_linspace, np_round_slice, np_unique};
use sc_py::{
    py_format, py_max_by_key, py_min_by_key, py_mod_f64, py_round, py_round0, py_sorted_by_key,
    py_sum_f64, IndexMap, JsonMap, MonotonicDeadline, PyFloat, Value,
};

use crate::debug_log::DebugLog;
use crate::mesh2d::{part_mesh, SCALE};
use crate::models::{AxisCandidate, FaceFeature, StepGeometry, TestResult};

pub const ROTATION_ANGLES_DEGREES: &[f64] = &[29.0, 67.0, 113.0];
pub const MAX_AXIS_CANDIDATES: usize = 5;
// The section arithmetic stops at this budget (the result is then a spin timeout).
pub const SPIN_TIME_BUDGET_SECONDS: f64 = 20.0;
// The overlap is the integral of 2D section overlaps along the axis (classifier.mesh2d).
pub const SPIN_METHOD: &str = "section_rotational_area_overlap";
// Gauss points along the axis: two in each interval between the mesh vertex levels, at most this
// many intervals (more levels: equal intervals).
pub const MAX_SECTION_INTERVALS: usize = 240;
pub const MIN_COAXIAL_CURVE_FRACTION: f64 = 0.5;
// An axis whose overlap at one angle is below this match cannot pass the spin test (_score_axes).
pub const MIN_SPIN_MATCH: f64 = 0.90;
const _PATTERN_LABEL: &str = " | angular_pattern=";

// step-classifier#291: a straight knurl (DIN 82 RAA).
pub const KNURL_PITCH_RANGE_MM: (f64, f64) = (0.3, 3.0);
pub const KNURL_DEPTH_PITCH_RATIO: f64 = 0.5;

pub type AxisLineKey = ([i64; 3], [i64; 3]);
pub type SectionList = Vec<(f64, ClipperPaths, f64)>;
pub type SectionCacheKey = ([u64; 3], [u64; 3]);

fn tuple_bits(v: (f64, f64, f64)) -> [u64; 3] {
    let f = |x: f64| {
        if x == 0.0 {
            0.0_f64.to_bits()
        } else {
            x.to_bits()
        }
    };
    [f(v.0), f(v.1), f(v.2)]
}

fn axis_candidate_to_map(axis: &AxisCandidate) -> JsonMap<String, Value> {
    let mut m = JsonMap::new();
    m.insert("label".to_string(), Value::String(axis.label.clone()));
    m.insert("score".to_string(), serde_json::json!(axis.score));
    m.insert("origin".to_string(), serde_json::json!(axis.origin));
    m.insert("direction".to_string(), serde_json::json!(axis.direction));
    m
}

// py: classifier/spin_test.py::_pattern_angles @ 9197f147ed9d
pub fn _pattern_angles(count: Option<i64>) -> Vec<f64> {
    let Some(count) = count else {
        return ROTATION_ANGLES_DEGREES.to_vec();
    };
    if count < 6 {
        return ROTATION_ANGLES_DEGREES.to_vec();
    }
    let upper = (count - 1).min(3);
    (1..=upper)
        .map(|k| (k as f64) * 360.0 / (count as f64))
        .collect()
}

// py: classifier/spin_test.py::_axis_pattern_count @ 5f9e4ce775cb
pub fn _axis_pattern_count(axis: &AxisCandidate) -> Option<i64> {
    let idx = axis.label.rfind(_PATTERN_LABEL)?;
    let count = &axis.label[idx + _PATTERN_LABEL.len()..];
    if !count.is_empty() && count.chars().all(|c| c.is_ascii_digit()) {
        count.parse::<i64>().ok()
    } else {
        None
    }
}

// py: classifier/spin_test.py::_dot @ 1df1ad35d3f9
pub fn _dot(first: (f64, f64, f64), second: (f64, f64, f64)) -> f64 {
    py_sum_f64(
        [first.0 * second.0, first.1 * second.1, first.2 * second.2],
        0.0,
    )
}

// py: classifier/spin_test.py::_cross @ 7afb6dfb9e62
pub fn _cross(first: (f64, f64, f64), second: (f64, f64, f64)) -> (f64, f64, f64) {
    (
        first.1 * second.2 - first.2 * second.1,
        first.2 * second.0 - first.0 * second.2,
        first.0 * second.1 - first.1 * second.0,
    )
}

// py: classifier/spin_test.py::_angular_repeat_count @ 8d399d42de80
pub fn _angular_repeat_count(angles: &[f64]) -> Option<i64> {
    let mut angles: Vec<f64> = angles.to_vec();
    angles.sort_by(|a, b| PyFloat(*a).cmp(&PyFloat(*b)));
    let size = angles.len();
    if size < 6 {
        return None;
    }
    let two_pi = 2.0 * PI;
    let mut gaps = Vec::with_capacity(size);
    for i in 0..size {
        let diff = angles[(i + 1) % size] - angles[i];
        gaps.push(py_mod_f64(diff, two_pi).unwrap_or(0.0));
    }
    let min_gap = gaps.iter().copied().fold(f64::INFINITY, f64::min);
    for per_sector in 1..=(size / 6) {
        if size % per_sector != 0 {
            continue;
        }
        let count = (size / per_sector) as i64;
        let pitch = two_pi / (count as f64);
        let tolerance = (1e-4_f64).max(pitch * 1e-3);
        if min_gap <= tolerance {
            return None;
        }
        let ok = (0..size).all(|i| {
            let step =
                py_mod_f64(angles[(i + per_sector) % size] - angles[i], two_pi).unwrap_or(0.0);
            (step - pitch).abs() <= tolerance
        });
        if ok {
            return Some(count);
        }
    }
    None
}

// py: classifier/spin_test.py::_axis_line_key @ 8caeb516e210
pub fn _axis_line_key(
    origin: (f64, f64, f64),
    direction: (f64, f64, f64),
    tolerance: f64,
) -> AxisLineKey {
    let sign = [direction.0, direction.1, direction.2]
        .into_iter()
        .find(|x| x.abs() > 1e-7)
        .map_or(1.0, |x| if x > 0.0 { 1.0 } else { -1.0 });
    let d = (sign * direction.0, sign * direction.1, sign * direction.2);
    let axial = _dot(origin, d);
    // Represent rounded direction at 6 decimal places as integer micro-units for exact Eq/Hash/Ord.
    let d_key = [
        py_round0(py_round(d.0, 6) * 1e6).unwrap_or(0),
        py_round0(py_round(d.1, 6) * 1e6).unwrap_or(0),
        py_round0(py_round(d.2, 6) * 1e6).unwrap_or(0),
    ];
    let o_key = [
        py_round0((origin.0 - axial * d.0) / tolerance).unwrap_or(0),
        py_round0((origin.1 - axial * d.1) / tolerance).unwrap_or(0),
        py_round0((origin.2 - axial * d.2) / tolerance).unwrap_or(0),
    ];
    (d_key, o_key)
}

// py: classifier/spin_test.py::_pattern_axes @ 9f21c9ff5f6e
pub fn _pattern_axes(geometry: &StepGeometry, tolerance: f64) -> BTreeSet<AxisLineKey> {
    let mut templates: IndexMap<(i64, String, i64, i64, i64), i64> = IndexMap::new();
    let mut anchors: IndexMap<(AxisLineKey, i64, i64, i64), f64> = IndexMap::new();
    let diag = _bounds_diagonal(geometry);
    let area_tolerance = (diag * diag * 1e-6).max(1e-12);
    for face in &geometry.face_features {
        if (face.surface_type == "cylinder" || face.surface_type == "cone")
            && face.axis_origin.is_some()
            && face.axis_direction.is_some()
        {
            let line = _axis_line_key(
                face.axis_origin.unwrap(),
                face.axis_direction.unwrap(),
                tolerance,
            );
            let r_key = py_round0(face.radius.unwrap_or(0.0) / tolerance).unwrap_or(0);
            *anchors
                .entry((line, face.body_id, face.orientation, r_key))
                .or_insert(0.0) += face.angular_span.unwrap_or(0.0);
        }
        if (face.surface_type == "cylinder" || face.surface_type == "cone")
            && face.angular_span.unwrap_or(0.0) >= 2.0 * PI - 0.01
        {
            continue;
        }
        if !matches!(
            face.surface_type.as_str(),
            "plane" | "cylinder" | "bspline" | "other" | "extrusion"
        ) {
            continue;
        }
        let a_key = py_round0(face.area / area_tolerance).unwrap_or(0);
        let r_key = py_round0(face.radius.unwrap_or(0.0) / tolerance).unwrap_or(0);
        let s_key = py_round0(py_round(face.angular_span.unwrap_or(0.0), 4) * 1e4).unwrap_or(0);
        *templates
            .entry((face.body_id, face.surface_type.clone(), a_key, r_key, s_key))
            .or_insert(0) += 1;
    }
    if !templates.values().any(|&count| count >= 6) {
        return BTreeSet::new();
    }
    anchors
        .into_iter()
        .filter(|&(_, span)| span >= PI - 0.01)
        .map(|((line, _, _, _), _)| line)
        .collect()
}

// py: classifier/spin_test.py::_repeating_pattern @ 931808484c64
pub fn _repeating_pattern(
    geometry: &StepGeometry,
    axis: &AxisCandidate,
) -> Option<JsonMap<String, Value>> {
    let origin = axis.origin?;
    let direction = axis.direction?;
    let diagonal = _bounds_diagonal(geometry);
    let tolerance = (diagonal * 1e-5).max(1e-8);
    let coaxial: Vec<&FaceFeature> = geometry
        .face_features
        .iter()
        .filter(|f| {
            (f.surface_type == "cylinder" || f.surface_type == "cone")
                && f.axis_origin.is_some()
                && f.axis_direction.is_some()
                && _same_axis(
                    axis,
                    &AxisCandidate {
                        label: String::new(),
                        score: 0.0,
                        origin: f.axis_origin,
                        direction: f.axis_direction,
                    },
                    tolerance,
                )
        })
        .collect();

    let mut anchors: IndexMap<(i64, i64, i64), Vec<&FaceFeature>> = IndexMap::new();
    for &face in &coaxial {
        let r_key = py_round0(face.radius.unwrap_or(0.0) / tolerance).unwrap_or(0);
        anchors
            .entry((face.body_id, face.orientation, r_key))
            .or_default()
            .push(face);
    }
    let bodies: BTreeSet<i64> = anchors
        .iter()
        .filter(|(_, faces)| {
            py_sum_f64(faces.iter().map(|f| f.angular_span.unwrap_or(0.0)), 0.0) >= PI - 0.01
        })
        .map(|(&(body_id, _, _), _)| body_id)
        .collect();
    if bodies.is_empty() {
        return None;
    }

    let mut station_spans: IndexMap<(i64, i64, i64, i64), f64> = IndexMap::new();
    for &face in &coaxial {
        let station = _dot(
            (
                face.center.0 - origin.0,
                face.center.1 - origin.1,
                face.center.2 - origin.2,
            ),
            direction,
        );
        let r_key = py_round0(face.radius.unwrap_or(0.0) / tolerance).unwrap_or(0);
        let s_key = py_round0(station / tolerance).unwrap_or(0);
        *station_spans
            .entry((face.body_id, face.orientation, r_key, s_key))
            .or_insert(0.0) += face.angular_span.unwrap_or(0.0);
    }

    let cylinder_key = |face: &FaceFeature| -> Option<(i64, i64, [i64; 3], [i64; 3])> {
        let ad = face.axis_direction?;
        let ao = face.axis_origin?;
        let sign = [ad.0, ad.1, ad.2]
            .into_iter()
            .find(|x| x.abs() > 1e-7)
            .map_or(1.0, |x| if x > 0.0 { 1.0 } else { -1.0 });
        let d = (sign * ad.0, sign * ad.1, sign * ad.2);
        let z = _dot(ao, d);
        Some((
            face.body_id,
            py_round0(face.radius.unwrap_or(0.0) / tolerance).unwrap_or(0),
            [
                py_round0(py_round(d.0, 6) * 1e6).unwrap_or(0),
                py_round0(py_round(d.1, 6) * 1e6).unwrap_or(0),
                py_round0(py_round(d.2, 6) * 1e6).unwrap_or(0),
            ],
            [
                py_round0((ao.0 - z * d.0) / tolerance).unwrap_or(0),
                py_round0((ao.1 - z * d.1) / tolerance).unwrap_or(0),
                py_round0((ao.2 - z * d.2) / tolerance).unwrap_or(0),
            ],
        ))
    };

    let mut internal_spans: IndexMap<Option<(i64, i64, [i64; 3], [i64; 3])>, f64> = IndexMap::new();
    for face in &geometry.face_features {
        if face.surface_type == "cylinder" && face.orientation == 1 {
            *internal_spans.entry(cylinder_key(face)).or_insert(0.0) +=
                face.angular_span.unwrap_or(0.0);
        }
    }

    let reference = py_min_by_key([(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)], |&v| {
        PyFloat(_dot(v, direction).abs())
    })
    .unwrap();
    let u_raw = _cross(direction, reference);
    let u_norm = _dot(u_raw, u_raw).sqrt();
    let u = (u_raw.0 / u_norm, u_raw.1 / u_norm, u_raw.2 / u_norm);
    let v = _cross(direction, u);

    #[derive(Hash, PartialEq, Eq)]
    struct FlankSig {
        body_id: i64,
        surface_type: String,
        area_key: i64,
        radius_key: i64,
        axial_key: i64,
        face_rad_key: i64,
        span_key: i64,
        local_norm: Option<[i64; 3]>,
        local_axis: Option<[i64; 3]>,
        axis_offset: Option<[i64; 3]>,
        edges: Vec<(String, i64)>,
    }

    let mut groups: IndexMap<FlankSig, Vec<(f64, &FaceFeature, f64)>> = IndexMap::new();
    let area_tol = (diagonal * diagonal * 1e-6).max(1e-12);
    let two_pi = 2.0 * PI;

    for face in &geometry.face_features {
        if !bodies.contains(&face.body_id) || face.area <= 0.0 {
            continue;
        }
        let delta = (
            face.center.0 - origin.0,
            face.center.1 - origin.1,
            face.center.2 - origin.2,
        );
        let axial = _dot(delta, direction);
        let radial_raw = (
            delta.0 - axial * direction.0,
            delta.1 - axial * direction.1,
            delta.2 - axial * direction.2,
        );
        let radius = _dot(radial_raw, radial_raw).sqrt();
        if radius <= tolerance {
            continue;
        }
        let radial = (
            radial_raw.0 / radius,
            radial_raw.1 / radius,
            radial_raw.2 / radius,
        );
        let tangent = _cross(direction, radial);

        if face.surface_type == "plane" {
            let Some(normal) = face.oriented_normal.or(face.normal) else {
                continue;
            };
            if _dot(normal, direction).abs() > 0.99999 || _dot(normal, tangent).abs() < 0.01 {
                continue;
            }
        } else if face.surface_type == "cylinder" {
            if face.orientation == 1
                && internal_spans
                    .get(&cylinder_key(face))
                    .copied()
                    .unwrap_or(0.0)
                    >= two_pi - 0.01
            {
                continue;
            }
            if _same_axis(
                axis,
                &AxisCandidate {
                    label: String::new(),
                    score: 0.0,
                    origin: face.axis_origin,
                    direction: face.axis_direction,
                },
                tolerance,
            ) {
                if face.orientation != 0 || face.angular_span.unwrap_or(0.0) >= PI {
                    continue;
                }
                let rk = py_round0(face.radius.unwrap_or(0.0) / tolerance).unwrap_or(0);
                let ak = py_round0(axial / tolerance).unwrap_or(0);
                if station_spans
                    .get(&(face.body_id, 0, rk, ak))
                    .copied()
                    .unwrap_or(0.0)
                    >= two_pi - 0.01
                {
                    continue;
                }
            }
        } else if !matches!(
            face.surface_type.as_str(),
            "bspline" | "other" | "extrusion"
        ) {
            continue;
        }

        let local_vector = |vector: Option<(f64, f64, f64)>| -> Option<[i64; 3]> {
            let vec = vector?;
            let values = [_dot(vec, radial), _dot(vec, tangent), _dot(vec, direction)];
            let sign = values
                .into_iter()
                .find(|x| x.abs() > 1e-5)
                .map_or(1.0, |x| if x > 0.0 { 1.0 } else { -1.0 });
            Some([
                py_round0(py_round(sign * values[0], 4) * 1e4).unwrap_or(0),
                py_round0(py_round(sign * values[1], 4) * 1e4).unwrap_or(0),
                py_round0(py_round(sign * values[2], 4) * 1e4).unwrap_or(0),
            ])
        };

        let mut edge_sigs: Vec<(String, i64)> = geometry
            .face_edges
            .get(&face.index)
            .map(|ids| {
                ids.iter()
                    .map(|&i| {
                        let e = &geometry.edge_features[i as usize];
                        (
                            e.curve_type.clone(),
                            py_round0(e.length / tolerance).unwrap_or(0),
                        )
                    })
                    .collect()
            })
            .unwrap_or_default();
        edge_sigs.sort();

        let axis_offset = if let (Some(ao), Some(ad)) = (face.axis_origin, face.axis_direction) {
            let offset = (
                ao.0 - face.center.0,
                ao.1 - face.center.1,
                ao.2 - face.center.2,
            );
            let along = _dot(offset, ad);
            let perp = (
                offset.0 - along * ad.0,
                offset.1 - along * ad.1,
                offset.2 - along * ad.2,
            );
            Some([
                py_round0(_dot(perp, radial) / tolerance).unwrap_or(0),
                py_round0(_dot(perp, tangent) / tolerance).unwrap_or(0),
                py_round0(_dot(perp, direction) / tolerance).unwrap_or(0),
            ])
        } else {
            None
        };

        let signature = FlankSig {
            body_id: face.body_id,
            surface_type: face.surface_type.clone(),
            area_key: py_round0(face.area / area_tol).unwrap_or(0),
            radius_key: py_round0(radius / tolerance).unwrap_or(0),
            axial_key: py_round0(axial / tolerance).unwrap_or(0),
            face_rad_key: py_round0(face.radius.unwrap_or(0.0) / tolerance).unwrap_or(0),
            span_key: py_round0(py_round(face.angular_span.unwrap_or(0.0), 4) * 1e4).unwrap_or(0),
            local_norm: local_vector(face.oriented_normal.or(face.normal)),
            local_axis: local_vector(face.axis_direction),
            axis_offset,
            edges: edge_sigs,
        };
        let angle = py_mod_f64(_dot(radial, v).atan2(_dot(radial, u)), two_pi).unwrap_or(0.0);
        groups
            .entry(signature)
            .or_default()
            .push((angle, face, radius));
    }

    let mut rings: Vec<(i64, Vec<(f64, &FaceFeature, f64)>)> = Vec::new();
    let mesh_opt = part_mesh(geometry, false);
    let heights_opt: Option<Vec<f64>> = mesh_opt.as_ref().map(|m| {
        let dn = _dot(direction, direction).sqrt();
        let d = if dn > 1e-12 {
            [direction.0 / dn, direction.1 / dn, direction.2 / dn]
        } else {
            [0.0, 0.0, 1.0]
        };
        m.heights(d)
    });
    let mut section_cache: BTreeMap<i64, crate::mesh2d::SectionResult> = BTreeMap::new();
    for (_, mut members) in groups {
        members = py_sorted_by_key(members, |item| PyFloat(item.0), false);
        let angles: Vec<f64> = members.iter().map(|item| item.0).collect();
        if let Some(count) = _angular_repeat_count(&angles) {
            let ring_face_ids: BTreeSet<i64> = members.iter().map(|item| item.1.index).collect();
            let mesh_ctx = match (&mesh_opt, &heights_opt) {
                (Some(m), Some(h)) => Some((m.as_ref(), h.as_slice())),
                _ => None,
            };
            if _is_closed_interior_cutout_ring_with_mesh(
                geometry,
                origin,
                direction,
                &ring_face_ids,
                mesh_ctx,
                &mut section_cache,
            ) {
                continue;
            }
            rings.push((count, members));
        }
    }
    if rings.is_empty() {
        return None;
    }

    let mut counts: IndexMap<i64, f64> = IndexMap::new();
    for (count, ring) in &rings {
        *counts.entry(*count).or_insert(0.0) +=
            py_sum_f64(ring.iter().map(|item| item.1.area), 0.0);
    }
    let count = *py_max_by_key(counts.keys(), |&&n| (PyFloat(counts[&n]), n)).unwrap();

    let mut faces: IndexMap<i64, &FaceFeature> = IndexMap::new();
    let mut radii: Vec<f64> = Vec::new();
    for (n, ring) in &rings {
        if *n == count {
            for item in ring {
                faces.insert(item.1.index, item.1);
                radii.push(item.2);
            }
        }
    }

    let mut points: Vec<(f64, f64, f64)> = Vec::new();
    for &f in faces.values() {
        if let Some(edge_ids) = geometry.face_edges.get(&f.index) {
            for &edge in edge_ids {
                for &vertex in &geometry.edge_features[edge as usize].vertex_ids {
                    if let Some(&pt) = geometry.vertex_points.get(&vertex) {
                        points.push(pt);
                    }
                }
            }
        }
    }

    let axial_points: Vec<f64> = points
        .iter()
        .map(|p| _dot((p.0 - origin.0, p.1 - origin.1, p.2 - origin.2), direction))
        .collect();
    let mut width: Option<f64> = if !axial_points.is_empty() {
        let min_z = axial_points.iter().copied().fold(f64::INFINITY, f64::min);
        let max_z = axial_points
            .iter()
            .copied()
            .fold(f64::NEG_INFINITY, f64::max);
        Some(max_z - min_z)
    } else {
        None
    };
    if width.is_none() {
        let widths: Vec<f64> = faces
            .values()
            .filter_map(|f| {
                if f.surface_type == "cylinder" {
                    let r = f.radius?;
                    let span = f.angular_span?;
                    let ad = f.axis_direction?;
                    if r != 0.0 && span != 0.0 && _dot(ad, direction).abs() > 0.99999 {
                        return Some(f.area / (r * span));
                    }
                }
                None
            })
            .collect();
        width = widths.into_iter().reduce(f64::max);
    }

    let mut diameter = 2.0 * py_sum_f64(radii.iter().copied(), 0.0) / (radii.len() as f64);
    let mut diameter_method = "mean_flank_center_circle";
    let mut radial_depth: Option<f64> = None;
    let mut max_radial_val: f64 = 0.0;
    if !points.is_empty() {
        let mut radial_values: Vec<f64> = Vec::new();
        let pattern_bodies: BTreeSet<i64> = faces.values().map(|f| f.body_id).collect();
        for p in &points {
            let delta = (p.0 - origin.0, p.1 - origin.1, p.2 - origin.2);
            let z = _dot(delta, direction);
            let r2 = py_sum_f64(
                [
                    (delta.0 - z * direction.0).powi(2),
                    (delta.1 - z * direction.1).powi(2),
                    (delta.2 - z * direction.2).powi(2),
                ],
                0.0,
            );
            radial_values.push(r2.sqrt());
        }
        let min_z = axial_points.iter().copied().fold(f64::INFINITY, f64::min);
        let max_z = axial_points
            .iter()
            .copied()
            .fold(f64::NEG_INFINITY, f64::max);
        for &face in &coaxial {
            let z = _dot(
                (
                    face.center.0 - origin.0,
                    face.center.1 - origin.1,
                    face.center.2 - origin.2,
                ),
                direction,
            );
            if pattern_bodies.contains(&face.body_id)
                && face.orientation == 0
                && face.radius.is_some_and(|r| r != 0.0)
                && face.angular_span.unwrap_or(0.0) < PI
                && z >= min_z - tolerance
                && z <= max_z + tolerance
            {
                radial_values.push(face.radius.unwrap());
            }
        }
        let rmin = radial_values.iter().copied().fold(f64::INFINITY, f64::min);
        let rmax = radial_values
            .iter()
            .copied()
            .fold(f64::NEG_INFINITY, f64::max);
        diameter = rmin + rmax;
        radial_depth = Some(rmax - rmin);
        max_radial_val = rmax;
        diameter_method = "mid_tooth_radial_envelope";
    }

    let stations: Vec<f64> = faces
        .values()
        .filter(|f| f.surface_type == "bspline" || f.surface_type == "other")
        .map(|f| {
            _dot(
                (
                    f.center.0 - origin.0,
                    f.center.1 - origin.1,
                    f.center.2 - origin.2,
                ),
                direction,
            )
        })
        .collect();
    let knurl = if let (Some(w), Some(rd)) = (width, radial_depth) {
        if w != 0.0 && !stations.is_empty() {
            let smin = stations.iter().copied().fold(f64::INFINITY, f64::min);
            let smax = stations.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            (smax - smin) > 0.1 * w && rd <= 0.01 * diameter
        } else {
            false
        }
    } else {
        false
    };
    let straight = if knurl || points.is_empty() {
        None
    } else {
        _straight_knurl(
            geometry,
            &faces,
            direction,
            count,
            max_radial_val,
            radial_depth,
            tolerance,
        )
    };
    let kind = if knurl || straight.is_some() {
        "knurl"
    } else {
        "gear_teeth"
    };
    let mut face_ids: Vec<i64> = faces.keys().copied().collect();
    face_ids.sort();
    let min_face = face_ids[0];
    let mut row = JsonMap::new();
    row.insert(
        "id".to_string(),
        Value::String(format!("{kind}:{min_face}")),
    );
    row.insert("kind".to_string(), Value::String(kind.to_string()));
    row.insert("N".to_string(), Value::from(count));
    row.insert(
        "angular_pitch_degrees".to_string(),
        serde_json::json!(360.0 / (count as f64)),
    );
    row.insert(
        "pitch_diameter_estimate_mm".to_string(),
        serde_json::json!(py_round(diameter, 6)),
    );
    row.insert(
        "pitch_diameter_method".to_string(),
        Value::String(diameter_method.to_string()),
    );
    row.insert(
        "face_width_mm".to_string(),
        match width {
            Some(w) => serde_json::json!(py_round(w, 6)),
            None => Value::Null,
        },
    );
    row.insert("face_ids".to_string(), serde_json::json!(face_ids));
    row.insert("axis_origin".to_string(), serde_json::json!(origin));
    row.insert("axis_direction".to_string(), serde_json::json!(direction));
    row.insert(
        "process_gap".to_string(),
        Value::String("hobbing_or_knurling".to_string()),
    );
    row.insert(
        "whole_part_symmetry_verified".to_string(),
        Value::Bool(false),
    );
    if kind == "knurl" {
        row.insert(
            "form".to_string(),
            if straight.is_some() {
                Value::String("straight".to_string())
            } else {
                Value::Null
            },
        );
        row.insert(
            "pitch_mm".to_string(),
            straight
                .as_ref()
                .and_then(|s| s.get("pitch_mm").cloned())
                .unwrap_or(Value::Null),
        );
        row.insert(
            "tooth_depth_mm".to_string(),
            match radial_depth {
                Some(rd) => serde_json::json!(py_round(rd, 6)),
                None => Value::Null,
            },
        );
        row.insert(
            "tip_diameter_mm".to_string(),
            straight
                .as_ref()
                .and_then(|s| s.get("tip_diameter_mm").cloned())
                .unwrap_or(Value::Null),
        );
    }
    Some(row)
}

fn _point_in_polygon(pt: [f64; 2], poly: &[[f64; 2]]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let (px, py) = (pt[0], pt[1]);
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (xi, yi) = (poly[i][0], poly[i][1]);
        let (xj, yj) = (poly[j][0], poly[j][1]);
        if ((yi > py) != (yj > py)) && (px < (xj - xi) * (py - yi) / (yj - yi) + xi) {
            inside = !inside;
        }
        j = i;
    }
    inside
}

fn _loop_bbox(poly: &[[f64; 2]]) -> [f64; 4] {
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for &[x, y] in poly {
        if x < min_x {
            min_x = x;
        }
        if y < min_y {
            min_y = y;
        }
        if x > max_x {
            max_x = x;
        }
        if y > max_y {
            max_y = y;
        }
    }
    [min_x, min_y, max_x, max_y]
}

fn _bbox_contains(outer: [f64; 4], inner: [f64; 4], tol: f64) -> bool {
    outer[0] <= inner[0] + tol
        && outer[1] <= inner[1] + tol
        && outer[2] >= inner[2] - tol
        && outer[3] >= inner[3] - tol
}

fn _face_by_id(geometry: &StepGeometry, face_id: i64) -> Option<&FaceFeature> {
    if face_id >= 0 {
        if let Some(f) = geometry.face_features.get(face_id as usize) {
            if f.index == face_id {
                return Some(f);
            }
        }
    }
    geometry.face_features.iter().find(|f| f.index == face_id)
}

fn _face_axial_midpoint(
    geometry: &StepGeometry,
    face_id: i64,
    dir: (f64, f64, f64),
) -> Option<f64> {
    let mut z_lo = f64::INFINITY;
    let mut z_hi = f64::NEG_INFINITY;
    if let Some(edge_ids) = geometry.face_edges.get(&face_id) {
        for &eid in edge_ids {
            if let Some(edge) = geometry.edge_features.get(eid as usize) {
                for &vid in &edge.vertex_ids {
                    if let Some(&pt) = geometry.vertex_points.get(&vid) {
                        let z = _dot(pt, dir);
                        if z < z_lo {
                            z_lo = z;
                        }
                        if z > z_hi {
                            z_hi = z;
                        }
                    }
                }
            }
        }
    }
    if z_lo.is_finite() && z_hi.is_finite() {
        return Some(0.5 * (z_lo + z_hi));
    }
    _face_by_id(geometry, face_id).map(|f| _dot(f.center, dir))
}

/// Returns `true` when a repeating angular ring of `face_ids` around `(origin, direction)` is
/// proven to belong to closed interior cutouts strictly inside surrounding solid material (such as
/// vent slots, lightening windows, or bolt-circle slots inside an unbroken outer rim) rather than
/// external gear/sprocket/knurl teeth (1 outer boundary loop enclosing the axis), internal
/// gear/spline teeth (1 inner bore loop enclosing the axis), or protruding axial face/dog-clutch
/// teeth (solid islands with even nesting depth).
pub fn _is_closed_interior_cutout_ring(
    geometry: &StepGeometry,
    origin: (f64, f64, f64),
    direction: (f64, f64, f64),
    face_ids: &BTreeSet<i64>,
) -> bool {
    let d_norm = _dot(direction, direction).sqrt();
    if d_norm <= 1e-12 || face_ids.len() < 6 {
        return false;
    }
    let dir = (direction.0 / d_norm, direction.1 / d_norm, direction.2 / d_norm);
    let mesh_opt = part_mesh(geometry, false);
    let heights_opt = mesh_opt
        .as_ref()
        .map(|m| m.heights([dir.0, dir.1, dir.2]));
    let mesh_ctx = match (&mesh_opt, &heights_opt) {
        (Some(m), Some(h)) => Some((m.as_ref(), h.as_slice())),
        _ => None,
    };
    let mut cache: BTreeMap<i64, crate::mesh2d::SectionResult> = BTreeMap::new();
    _is_closed_interior_cutout_ring_with_mesh(geometry, origin, dir, face_ids, mesh_ctx, &mut cache)
}

pub(crate) fn _is_closed_interior_cutout_ring_with_mesh(
    geometry: &StepGeometry,
    origin: (f64, f64, f64),
    direction: (f64, f64, f64),
    face_ids: &BTreeSet<i64>,
    mesh_and_heights: Option<(&crate::mesh2d::PartMesh, &[f64])>,
    section_cache: &mut BTreeMap<i64, crate::mesh2d::SectionResult>,
) -> bool {
    if face_ids.len() < 6 {
        return false;
    }
    let d_norm = _dot(direction, direction).sqrt();
    if d_norm <= 1e-12 {
        return false;
    }
    let dir = (direction.0 / d_norm, direction.1 / d_norm, direction.2 / d_norm);

    if let Some((mesh, heights)) = mesh_and_heights {
        let Some(&first_fid) = face_ids.iter().next() else {
            return false;
        };
        let Some(z_level) = _face_axial_midpoint(geometry, first_fid, dir) else {
            return false;
        };
        if !z_level.is_finite() {
            return false;
        }
        let z_key = py_round0(z_level * 1e4).unwrap_or(0);
        let (loops, chains, loop_faces) = section_cache.entry(z_key).or_insert_with(|| {
            mesh.section(
                [origin.0, origin.1, origin.2],
                [dir.0, dir.1, dir.2],
                z_level,
                Some(heights),
            )
        });

        // Open chains touching the pattern indicate an incomplete slice; fail closed (keep pattern).
        if chains
            .iter()
            .any(|(_, cfaces)| cfaces.iter().any(|f| face_ids.contains(f)))
        {
            return false;
        }

        let matching_indices: Vec<usize> = loop_faces
            .iter()
            .enumerate()
            .filter(|(_, lfaces)| lfaces.iter().any(|f| face_ids.contains(f)))
            .map(|(i, _)| i)
            .collect();

        // External gears, internal gears/splines, sprockets, ratchets, and knurls all place their
        // teeth on a single connected boundary loop (or at most 2 coaxial loops), never >= 6
        // separate closed loops.
        if matching_indices.len() < 6 {
            return false;
        }

        let bboxes: Vec<[f64; 4]> = loops.iter().map(|lp| _loop_bbox(lp)).collect();
        for &idx in &matching_indices {
            let lp = &loops[idx];
            if lp.len() < 3 {
                return false;
            }
            // Internal gear/spline bore loops enclose the rotational axis (0, 0).
            if _point_in_polygon([0.0, 0.0], lp) {
                return false;
            }
            // Count strictly enclosing loops in the 2D section: odd nesting depth means a void
            // hole surrounded on all sides by solid material; even nesting depth means a solid
            // outer boundary or protruding axial tooth island (e.g. dog clutch / face gear).
            let pt = lp[0];
            let mut nesting_depth: usize = 0;
            for other in 0..loops.len() {
                if other == idx {
                    continue;
                }
                if _bbox_contains(bboxes[other], bboxes[idx], 1e-5)
                    && _point_in_polygon(pt, &loops[other])
                {
                    nesting_depth += 1;
                }
            }
            if nesting_depth % 2 == 0 {
                return false;
            }
        }
        return true;
    }

    // Topological fallback when no B-Rep mesh is attached (e.g. face-only synthetic tests):
    // require >= 6 disconnected side-wall components AND an unbroken 360° coaxial outer rim
    // strictly outside the pattern's radial extent at the same axial station.
    let mut adj: BTreeMap<i64, Vec<i64>> = BTreeMap::new();
    let is_wall_face = |fid: i64| -> bool {
        let Some(f) = _face_by_id(geometry, fid) else {
            return false;
        };
        if f.surface_type == "plane"
            && f.normal
                .is_some_and(|n| _dot(n, dir).abs() > 1.0 - 1e-4)
        {
            return false;
        }
        if f.surface_type == "cylinder"
            && f.angular_span.unwrap_or(0.0) >= 2.0 * PI - 0.01
            && f.axis_origin.is_some()
            && f.axis_direction.is_some()
        {
            return false;
        }
        true
    };
    for &(a, b) in &geometry.face_adjacency {
        if is_wall_face(a) && is_wall_face(b) {
            adj.entry(a).or_default().push(b);
            adj.entry(b).or_default().push(a);
        }
    }
    let mut visited: BTreeSet<i64> = BTreeSet::new();
    let mut component_count: usize = 0;
    for &seed in face_ids {
        if visited.contains(&seed) {
            continue;
        }
        component_count += 1;
        let mut stack = vec![seed];
        visited.insert(seed);
        while let Some(curr) = stack.pop() {
            if let Some(nbrs) = adj.get(&curr) {
                for &nxt in nbrs {
                    if visited.insert(nxt) {
                        stack.push(nxt);
                    }
                }
            }
        }
    }
    if component_count < 6 {
        return false;
    }

    let tol = (_bounds_diagonal(geometry) * 1e-4).max(1e-3);
    let mut max_pattern_r: f64 = 0.0;
    let mut z_lo = f64::INFINITY;
    let mut z_hi = f64::NEG_INFINITY;
    for &fid in face_ids {
        if let Some(f) = _face_by_id(geometry, fid) {
            let delta = (
                f.center.0 - origin.0,
                f.center.1 - origin.1,
                f.center.2 - origin.2,
            );
            let z = _dot(delta, dir);
            let r = ((delta.0 - z * dir.0).powi(2)
                + (delta.1 - z * dir.1).powi(2)
                + (delta.2 - z * dir.2).powi(2))
            .sqrt()
                + f.radius.unwrap_or(0.0);
            max_pattern_r = max_pattern_r.max(r);
            let abs_z = _dot(f.center, dir);
            z_lo = z_lo.min(abs_z);
            z_hi = z_hi.max(abs_z);
        }
    }
    let z_mid = 0.5 * (z_lo + z_hi);
    let axis_cand = AxisCandidate {
        label: String::new(),
        score: 0.0,
        origin: Some(origin),
        direction: Some(dir),
    };
    let mut outer_rim_span_by_r: BTreeMap<i64, f64> = BTreeMap::new();
    for f in &geometry.face_features {
        if f.surface_type != "cylinder" || f.orientation != 0 {
            continue;
        }
        let Some(r) = f.radius.filter(|&r| r > max_pattern_r + tol) else {
            continue;
        };
        if !_same_axis(
            &axis_cand,
            &AxisCandidate {
                label: String::new(),
                score: 0.0,
                origin: f.axis_origin,
                direction: f.axis_direction,
            },
            tol,
        ) {
            continue;
        }
        if let Some((flo, fhi)) = crate::profile_geometry::face_interval(geometry, f, dir) {
            if z_mid < flo - tol || z_mid > fhi + tol {
                continue;
            }
        }
        let rk = py_round0(r / tol).unwrap_or(0);
        *outer_rim_span_by_r.entry(rk).or_insert(0.0) += f.angular_span.unwrap_or(0.0);
    }
    outer_rim_span_by_r
        .values()
        .any(|&span| span >= 2.0 * PI - 0.05)
}

// py: classifier/spin_test.py::_straight_knurl @ 4968de2dc5df
pub fn _straight_knurl(
    geometry: &StepGeometry,
    faces: &IndexMap<i64, &FaceFeature>,
    direction: (f64, f64, f64),
    count: i64,
    tip: f64,
    radial_depth: Option<f64>,
    tolerance: f64,
) -> Option<JsonMap<String, Value>> {
    let radial_depth = radial_depth?;
    let flanks: BTreeSet<i64> = faces
        .iter()
        .filter(|(_, f)| f.surface_type == "plane")
        .map(|(&i, _)| i)
        .collect();
    if (flanks.len() as i64) < 2 * count
        || faces
            .values()
            .any(|f| f.surface_type != "plane" && f.surface_type != "cylinder")
    {
        return None;
    }
    if flanks.iter().any(|i| {
        let f = faces[i];
        let n = f.oriented_normal.or(f.normal).unwrap_or((0.0, 0.0, 1.0));
        _dot(n, direction).abs() > 1e-6
    }) {
        return None;
    }
    let adj_count = geometry
        .face_adjacency
        .iter()
        .filter(|&&(a, b)| flanks.contains(&a) && flanks.contains(&b))
        .count() as i64;
    if adj_count < count {
        return None;
    }
    let neighbours: BTreeSet<i64> = geometry
        .face_adjacency
        .iter()
        .filter(|&&(a, b)| flanks.contains(&a) != flanks.contains(&b))
        .map(|&(a, b)| if flanks.contains(&a) { b } else { a })
        .collect();
    let has_tip_cyl = neighbours.iter().any(|&i| {
        let f = &geometry.face_features[i as usize];
        f.surface_type == "cylinder"
            && f.orientation == 0
            && f.radius.is_some_and(|r| (r - tip).abs() <= tolerance)
            && f.axis_direction
                .is_some_and(|ad| (_dot(ad, direction).abs() - 1.0).abs() < 1e-6)
    });
    if !has_tip_cyl {
        return None;
    }
    let pitch = 2.0 * PI * tip / (count as f64);
    if pitch < KNURL_PITCH_RANGE_MM.0 || pitch > KNURL_PITCH_RANGE_MM.1 {
        return None;
    }
    if radial_depth > KNURL_DEPTH_PITCH_RATIO * pitch + tolerance {
        return None;
    }
    let mut out = JsonMap::new();
    out.insert(
        "pitch_mm".to_string(),
        serde_json::json!(py_round(pitch, 6)),
    );
    out.insert(
        "tip_diameter_mm".to_string(),
        serde_json::json!(py_round(2.0 * tip, 6)),
    );
    Some(out)
}

// py: classifier/spin_test.py::_rotational_axis_candidates @ d597fafa74c0
pub fn _rotational_axis_candidates(
    geometry: &StepGeometry,
    mut patterns: Option<&mut Vec<JsonMap<String, Value>>>,
    mut box_rejected: Option<&mut Vec<JsonMap<String, Value>>>,
) -> Vec<AxisCandidate> {
    let curved: Vec<&FaceFeature> = geometry
        .face_features
        .iter()
        .filter(|face| {
            matches!(
                face.surface_type.as_str(),
                "cylinder" | "cone" | "sphere" | "torus"
            ) && face.orientation == 0
                && face.axis_origin.is_some()
                && face.axis_direction.is_some()
        })
        .collect();
    let curved_area = py_sum_f64(curved.iter().map(|face| face.area), 0.0);
    let tolerance = (_bounds_diagonal(geometry) * 1e-5).max(1e-8);
    let pattern_axes = _pattern_axes(geometry, tolerance);
    let mut detected: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    let mut supported: Vec<AxisCandidate> = Vec::new();

    for axis in _axis_candidates(geometry) {
        if axis.score <= 0.0 {
            continue;
        }
        let pattern = if let (Some(orig), Some(dir)) = (axis.origin, axis.direction) {
            if pattern_axes.contains(&_axis_line_key(orig, dir, tolerance)) {
                _repeating_pattern(geometry, &axis)
            } else {
                None
            }
        } else {
            None
        };
        if let Some(pat) = pattern {
            let n_val = pat.get("N").and_then(|v| v.as_i64()).unwrap_or(0);
            let label = format!("{}{}{}", axis.label, _PATTERN_LABEL, n_val);
            detected.insert(label.clone(), pat);
            supported.push(AxisCandidate {
                label,
                score: axis.score,
                origin: axis.origin,
                direction: axis.direction,
            });
            continue;
        }
        let Some(axis_dir) = axis.direction else {
            continue;
        };
        let faces: Vec<&FaceFeature> = curved
            .iter()
            .copied()
            .filter(|face| {
                let d = if face.surface_type == "sphere" {
                    axis.direction
                } else {
                    face.axis_direction
                };
                _same_axis(
                    &axis,
                    &AxisCandidate {
                        label: String::new(),
                        score: 0.0,
                        origin: face.axis_origin,
                        direction: d,
                    },
                    tolerance,
                )
            })
            .collect();
        if py_sum_f64(faces.iter().map(|f| f.area), 0.0) < MIN_COAXIAL_CURVE_FRACTION * curved_area
        {
            continue;
        }
        if !faces.iter().any(|f| f.orientation == 0) {
            continue;
        }
        let has_caps = geometry.face_features.iter().any(|face| {
            face.surface_type == "plane"
                && face
                    .normal
                    .is_some_and(|n| _dot(n, axis_dir).abs() >= 1.0 - 1e-5)
        });
        let broad_wall = py_sum_f64(
            faces
                .iter()
                .filter(|f| f.surface_type == "cylinder" || f.surface_type == "cone")
                .map(|f| f.angular_span.unwrap_or(0.0)),
            0.0,
        ) >= PI - 0.01;
        let rotational_surface = faces
            .iter()
            .any(|f| f.surface_type == "sphere" || f.surface_type == "torus");
        if !has_caps && !broad_wall && !rotational_surface {
            continue;
        }
        supported.push(axis);
    }

    let (mut kept, rejected) = _box_rejected_axes(geometry, &supported);
    if let Some(ref mut br) = box_rejected {
        br.extend(rejected);
    }
    kept = py_sorted_by_key(
        kept,
        |axis| {
            (
                _axis_pattern_count(axis).is_none(),
                PyFloat(-axis.score),
                axis.label.clone(),
            )
        },
        false,
    );
    kept.truncate(MAX_AXIS_CANDIDATES);
    if let Some(ref mut pats) = patterns {
        for axis in &kept {
            if let Some(pat) = detected.get(&axis.label) {
                pats.push(pat.clone());
            }
        }
    }
    kept
}

// py: classifier/spin_test.py::_is_rotational_candidate @ c6e1c76961a5
pub fn _is_rotational_candidate(geometry: &StepGeometry) -> bool {
    !_rotational_axis_candidates(geometry, None, None).is_empty()
}

// py: classifier/spin_test.py::run_spin_test @ b4cd12b59285
pub fn run_spin_test(geometry: &StepGeometry, debug: Option<&mut DebugLog>) -> TestResult {
    let mut manufacturing_features: Vec<JsonMap<String, Value>> = Vec::new();
    let mut box_rejected: Vec<JsonMap<String, Value>> = Vec::new();
    let candidates = _rotational_axis_candidates(
        geometry,
        Some(&mut manufacturing_features),
        Some(&mut box_rejected),
    );
    if candidates.is_empty() && !box_rejected.is_empty() {
        let pct = py_format(".0%", MIN_SPIN_MATCH).unwrap_or_else(|_| "90%".to_string());
        let mut details = JsonMap::new();
        details.insert("best_match".to_string(), Value::Null);
        details.insert(
            "measurement_status".to_string(),
            Value::String("not_evaluated".to_string()),
        );
        details.insert("spin_timeout".to_string(), Value::Bool(false));
        details.insert(
            "manufacturing_features".to_string(),
            serde_json::json!(manufacturing_features),
        );
        details.insert("best_axis".to_string(), Value::Null);
        details.insert("candidates".to_string(), Value::Array(Vec::new()));
        details.insert(
            "non_axisymmetric_features".to_string(),
            Value::Array(Vec::new()),
        );
        details.insert("method".to_string(), Value::String(SPIN_METHOD.to_string()));
        details.insert(
            "skipped".to_string(),
            Value::String("box_overlap_bound".to_string()),
        );
        details.insert(
            "box_rejected_axes".to_string(),
            serde_json::json!(box_rejected),
        );
        details.insert(
            "skip_reason".to_string(),
            Value::String(format!(
                "The bounding box of the part rotated about each axis keeps less than {pct} of the part volume, so no axis can pass. No section was measured."
            )),
        );
        if let Some(dbg) = debug {
            let mut d = JsonMap::new();
            d.insert("passed".to_string(), Value::Bool(false));
            d.insert("best_match".to_string(), Value::Null);
            d.insert(
                "box_rejected_axes".to_string(),
                serde_json::json!(box_rejected),
            );
            dbg.add(
                "spin_test",
                "Skipped rotated-common boolean; the box bound rejects every axis",
                Some(d),
            );
        }
        return TestResult {
            passed: false,
            confidence: 0.0,
            details,
        };
    }
    if candidates.is_empty() {
        let unverified_axes = _axis_candidates(geometry);
        let non_axi = if let Some(first) = unverified_axes.first() {
            let m = axis_candidate_to_map(first);
            _non_axisymmetric_features(geometry, Some(&m))
        } else {
            Vec::new()
        };
        let unverified_json: Vec<Value> = unverified_axes
            .iter()
            .filter(|c| c.score > 0.0)
            .map(|c| {
                let mut m = JsonMap::new();
                m.insert("label".to_string(), Value::String(c.label.clone()));
                m.insert("origin".to_string(), serde_json::json!(c.origin));
                m.insert("direction".to_string(), serde_json::json!(c.direction));
                m.insert("source_weight".to_string(), serde_json::json!(c.score));
                Value::Object(m)
            })
            .collect();
        let mut details = JsonMap::new();
        details.insert("best_match".to_string(), Value::Null);
        details.insert(
            "measurement_status".to_string(),
            Value::String("not_evaluated".to_string()),
        );
        details.insert("spin_timeout".to_string(), Value::Bool(false));
        details.insert(
            "manufacturing_features".to_string(),
            Value::Array(Vec::new()),
        );
        details.insert("best_axis".to_string(), Value::Null);
        details.insert("candidates".to_string(), Value::Array(Vec::new()));
        details.insert(
            "non_axisymmetric_features".to_string(),
            serde_json::json!(non_axi),
        );
        details.insert("method".to_string(), Value::String(SPIN_METHOD.to_string()));
        details.insert(
            "skipped".to_string(),
            Value::String("not_rotational_candidate".to_string()),
        );
        details.insert(
            "axis_candidates_unverified".to_string(),
            Value::Array(unverified_json),
        );
        details.insert(
            "skip_reason".to_string(),
            Value::String(
                "No dominant coaxial curved exterior with cap or broad-wall evidence was identified. No rotational match was measured; No overlap percentage is available; this is not a measured zero.".to_string(),
            ),
        );
        if let Some(dbg) = debug {
            let mut d = JsonMap::new();
            d.insert("passed".to_string(), Value::Bool(false));
            d.insert("best_match".to_string(), Value::Null);
            d.insert("face_count".to_string(), Value::from(geometry.face_count));
            dbg.add(
                "spin_test",
                "Skipped rotated-common boolean; part is not a rotational candidate",
                Some(d),
            );
        }
        return TestResult {
            passed: false,
            confidence: 0.0,
            details,
        };
    }

    let original_volume = geometry.volume.unwrap_or(0.0).max(0.0);
    if geometry.shape.is_none() || original_volume <= 0.0 {
        let mut details = JsonMap::new();
        details.insert("best_match".to_string(), Value::Null);
        details.insert(
            "measurement_status".to_string(),
            Value::String("not_evaluated".to_string()),
        );
        details.insert("spin_timeout".to_string(), Value::Bool(false));
        details.insert(
            "manufacturing_features".to_string(),
            serde_json::json!(manufacturing_features),
        );
        details.insert(
            "reason".to_string(),
            Value::String("missing_solid_or_positive_volume".to_string()),
        );
        details.insert("candidates".to_string(), Value::Array(Vec::new()));
        details.insert("method".to_string(), Value::String(SPIN_METHOD.to_string()));
        return TestResult {
            passed: false,
            confidence: 0.0,
            details,
        };
    }

    let (mut scored, worker_status, worker_error) =
        _measure_axes(geometry, &candidates, SPIN_TIME_BUDGET_SECONDS);
    let extract_tuple3 = |m: &JsonMap<String, Value>, key: &str| -> (PyFloat, PyFloat, PyFloat) {
        let arr = m.get(key).and_then(|v| v.as_array());
        let get = |i: usize| {
            arr.and_then(|a| a.get(i))
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0)
        };
        (PyFloat(get(0)), PyFloat(get(1)), PyFloat(get(2)))
    };
    scored = py_sorted_by_key(
        scored,
        |item| {
            let sc = item.get("score").and_then(|v| v.as_f64()).unwrap_or(-1.0);
            let lbl = item
                .get("label")
                .and_then(|v| v.as_str())
                .unwrap_or("")
                .to_string();
            (
                PyFloat(-sc),
                lbl,
                extract_tuple3(item, "direction"),
                extract_tuple3(item, "origin"),
            )
        },
        false,
    );
    let valid: Vec<&JsonMap<String, Value>> = scored
        .iter()
        .filter(|item| item.get("score").is_some_and(|v| !v.is_null()))
        .collect();
    let best_score = valid
        .first()
        .and_then(|item| item.get("score"))
        .and_then(|v| v.as_f64());
    let fallback_axis_map = axis_candidate_to_map(&candidates[0]);
    let non_axisymmetric = _non_axisymmetric_features(
        geometry,
        Some(valid.first().copied().unwrap_or(&fallback_axis_map)),
    );
    let any_errors = scored.iter().any(|r| {
        r.get("errors")
            .and_then(|v| v.as_array())
            .is_some_and(|a| !a.is_empty())
    });
    let measurement_status = if !valid.is_empty() && worker_status == "timeout" {
        "measured_with_timeout"
    } else if !valid.is_empty() && (worker_error.is_some() || any_errors) {
        "measured_with_failed_candidates"
    } else if !valid.is_empty() {
        "measured"
    } else if worker_status != "completed" {
        worker_status.as_str()
    } else {
        "failed"
    };

    let best_match_val = match best_score {
        Some(s) => serde_json::json!(py_round(s, 6)),
        None => Value::Null,
    };
    let mut details = JsonMap::new();
    details.insert("best_match".to_string(), best_match_val.clone());
    details.insert(
        "measurement_status".to_string(),
        Value::String(measurement_status.to_string()),
    );
    details.insert(
        "time_budget_seconds".to_string(),
        serde_json::json!(SPIN_TIME_BUDGET_SECONDS),
    );
    details.insert(
        "worker_error".to_string(),
        match worker_error {
            Some(ref s) => Value::String(s.clone()),
            None => Value::Null,
        },
    );
    details.insert(
        "reason".to_string(),
        if worker_status == "timeout" {
            Value::String("spin_timeout".to_string())
        } else {
            Value::Null
        },
    );
    details.insert(
        "spin_timeout".to_string(),
        Value::Bool(worker_status == "timeout"),
    );
    details.insert(
        "fallback_policy".to_string(),
        if worker_status == "timeout" {
            Value::String("coaxial_body_or_ambiguous".to_string())
        } else {
            Value::Null
        },
    );
    let unverified_on_timeout: Vec<Value> = if worker_status == "timeout" {
        candidates
            .iter()
            .map(|a| Value::Object(axis_candidate_to_map(a)))
            .collect()
    } else {
        Vec::new()
    };
    details.insert(
        "axis_candidates_unverified".to_string(),
        Value::Array(unverified_on_timeout),
    );
    details.insert(
        "manufacturing_features".to_string(),
        serde_json::json!(manufacturing_features),
    );
    details.insert(
        "best_axis".to_string(),
        match valid.first() {
            Some(&m) => Value::Object(m.clone()),
            None => Value::Null,
        },
    );
    details.insert("candidates".to_string(), serde_json::json!(scored));
    details.insert(
        "non_axisymmetric_features".to_string(),
        serde_json::json!(non_axisymmetric),
    );
    details.insert("method".to_string(), Value::String(SPIN_METHOD.to_string()));
    details.insert(
        "box_rejected_axes".to_string(),
        serde_json::json!(box_rejected),
    );

    let passed = best_score.is_some_and(|s| s >= 0.90);
    let confidence = py_round(best_score.unwrap_or(0.0), 6);
    if let Some(dbg) = debug {
        let mut d = JsonMap::new();
        d.insert("passed".to_string(), Value::Bool(passed));
        d.insert("best_match".to_string(), best_match_val);
        d.insert("candidate_count".to_string(), Value::from(scored.len()));
        d.insert("candidates".to_string(), serde_json::json!(scored));
        dbg.add(
            "spin_test",
            "Compared rotated plane sections along each axis by common area",
            Some(d),
        );
    }
    TestResult {
        passed,
        confidence,
        details,
    }
}

fn json_tuple3(val: Option<&Value>) -> Option<(f64, f64, f64)> {
    let arr = val?.as_array()?;
    if arr.len() < 3 {
        return None;
    }
    Some((arr[0].as_f64()?, arr[1].as_f64()?, arr[2].as_f64()?))
}

// py: classifier/spin_test.py::_non_axisymmetric_features @ ccee048143b4
pub fn _non_axisymmetric_features(
    geometry: &StepGeometry,
    best_axis: Option<&JsonMap<String, Value>>,
) -> Vec<JsonMap<String, Value>> {
    let Some(best_axis) = best_axis else {
        return Vec::new();
    };
    let Some(direction) = json_tuple3(best_axis.get("direction")) else {
        return Vec::new();
    };
    let best_origin = json_tuple3(best_axis.get("origin"));
    let tol = (_bounds_diagonal(geometry) * 1e-5).max(1e-8);
    let mut features: Vec<JsonMap<String, Value>> = Vec::new();

    for face in &geometry.face_features {
        if face.surface_type == "cylinder" {
            if let Some(ad) = face.axis_direction {
                let alignment = _dot(direction, ad).abs();
                let offset = face.axis_origin.is_some()
                    && !_same_axis(
                        &AxisCandidate {
                            label: String::new(),
                            score: 0.0,
                            origin: best_origin,
                            direction: Some(direction),
                        },
                        &AxisCandidate {
                            label: String::new(),
                            score: 0.0,
                            origin: face.axis_origin,
                            direction: face.axis_direction,
                        },
                        tol,
                    );
                if (alignment < 1.0 - 1e-5 || offset) && face.orientation == 1 {
                    let mut m = JsonMap::new();
                    m.insert("face".to_string(), Value::from(face.index));
                    m.insert(
                        "kind".to_string(),
                        Value::String("non_coaxial_internal_cylinder".to_string()),
                    );
                    m.insert(
                        "area".to_string(),
                        serde_json::json!(py_round(face.area, 6)),
                    );
                    m.insert(
                        "axis_origin".to_string(),
                        serde_json::json!(face.axis_origin),
                    );
                    m.insert(
                        "axis_direction".to_string(),
                        serde_json::json!(face.axis_direction),
                    );
                    m.insert(
                        "diameter_mm".to_string(),
                        match face.radius.filter(|&r| r != 0.0) {
                            Some(r) => serde_json::json!(2.0 * r),
                            None => Value::Null,
                        },
                    );
                    features.push(m);
                }
            }
        } else if face.surface_type == "plane" {
            if let Some(normal) = face.normal {
                let alignment = _dot(direction, normal).abs();
                if alignment < 1e-5 {
                    let mut m = JsonMap::new();
                    m.insert("face".to_string(), Value::from(face.index));
                    m.insert(
                        "kind".to_string(),
                        Value::String("axial_side_flat".to_string()),
                    );
                    m.insert(
                        "area".to_string(),
                        serde_json::json!(py_round(face.area, 6)),
                    );
                    features.push(m);
                }
            }
        }
    }
    py_sorted_by_key(
        features,
        |item| {
            (
                item.get("kind")
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .to_string(),
                item.get("face").and_then(|v| v.as_i64()).unwrap_or(0),
            )
        },
        false,
    )
}

// py: classifier/spin_test.py::_axis_candidates @ 24a4c4c89380
pub fn _axis_candidates(geometry: &StepGeometry) -> Vec<AxisCandidate> {
    let center = geometry.center_of_mass.unwrap_or((0.0, 0.0, 0.0));
    let diagonal = _bounds_diagonal(geometry);
    let mut raw: Vec<AxisCandidate> = Vec::new();
    for face in &geometry.face_features {
        if !matches!(
            face.surface_type.as_str(),
            "cylinder" | "cone" | "sphere" | "torus"
        ) || face.axis_origin.is_none()
            || face.axis_direction.is_none()
        {
            continue;
        }
        raw.push(AxisCandidate {
            label: format!("{} face {}", face.surface_type, face.index),
            score: face.area.max(0.0),
            origin: face.axis_origin,
            direction: face.axis_direction,
        });
    }
    for (label, direction) in [
        ("bbox x axis", (1.0, 0.0, 0.0)),
        ("bbox y axis", (0.0, 1.0, 0.0)),
        ("bbox z axis", (0.0, 0.0, 1.0)),
    ] {
        raw.push(AxisCandidate {
            label: label.to_string(),
            score: 0.0,
            origin: Some(center),
            direction: Some(direction),
        });
    }

    let opt_t3 = |opt: Option<(f64, f64, f64)>| -> Vec<PyFloat> {
        match opt {
            Some((x, y, z)) => vec![PyFloat(x), PyFloat(y), PyFloat(z)],
            None => Vec::new(),
        }
    };
    raw = py_sorted_by_key(
        raw,
        |item| {
            (
                PyFloat(-item.score),
                item.label.clone(),
                opt_t3(item.direction),
                opt_t3(item.origin),
            )
        },
        false,
    );

    let mut unique: Vec<AxisCandidate> = Vec::new();
    let tolerance = (diagonal * 1e-5).max(1e-8);
    for candidate in &raw {
        if unique
            .iter()
            .any(|existing| _same_axis(candidate, existing, tolerance))
        {
            continue;
        }
        unique.push(candidate.clone());
    }

    let grouped: Vec<AxisCandidate> = unique
        .into_iter()
        .map(|axis| {
            let total_score = py_sum_f64(
                raw.iter()
                    .filter(|item| _same_axis(&axis, item, tolerance))
                    .map(|item| item.score),
                0.0,
            );
            AxisCandidate {
                label: axis.label,
                score: total_score,
                origin: axis.origin,
                direction: axis.direction,
            }
        })
        .collect();
    py_sorted_by_key(
        grouped,
        |item| {
            (
                PyFloat(-item.score),
                item.label.clone(),
                opt_t3(item.direction),
                opt_t3(item.origin),
            )
        },
        false,
    )
}

// py: classifier/spin_test.py::_same_axis @ 239da816c6af
pub fn _same_axis(first: &AxisCandidate, second: &AxisCandidate, tolerance: f64) -> bool {
    let (Some(fd), Some(sd), Some(fo), Some(so)) = (
        first.direction,
        second.direction,
        first.origin,
        second.origin,
    ) else {
        return false;
    };
    let dot_val = _dot(fd, sd).abs();
    if dot_val < 1.0 - 1e-7 {
        return false;
    }
    let delta = (fo.0 - so.0, fo.1 - so.1, fo.2 - so.2);
    let cr = _cross(delta, fd);
    py_sum_f64([cr.0 * cr.0, cr.1 * cr.1, cr.2 * cr.2], 0.0).sqrt() <= tolerance
}

// py: classifier/spin_test.py::_axis_sections @ 97ea95e5fe97
pub fn _axis_sections(
    geometry: &StepGeometry,
    candidate: &AxisCandidate,
) -> Result<SectionList, String> {
    let mesh =
        part_mesh(geometry, false).ok_or_else(|| "The part has no boundary mesh.".to_string())?;
    let orig_t = candidate.origin.unwrap_or((0.0, 0.0, 0.0));
    let origin = [orig_t.0, orig_t.1, orig_t.2];
    let dir_t = candidate.direction.unwrap_or((0.0, 0.0, 1.0));
    let dir_raw = [dir_t.0, dir_t.1, dir_t.2];
    let dn = norm(&dir_raw);
    let direction = [dir_raw[0] / dn, dir_raw[1] / dn, dir_raw[2] / dn];
    let heights = mesh.heights(direction);
    let low = heights.iter().copied().fold(f64::INFINITY, f64::min);
    let high = heights.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let tolerance = ((high - low) * 1e-7).max(1e-9);
    let scaled: Vec<f64> = heights.iter().map(|&h| h / tolerance).collect();
    let rounded = np_round_slice(&scaled, 0);
    let mut levels: Vec<f64> = np_unique(&rounded)
        .into_iter()
        .map(|v| v * tolerance)
        .collect();
    if levels.len().saturating_sub(1) > MAX_SECTION_INTERVALS {
        levels = np_linspace(low, high, MAX_SECTION_INTERVALS + 1, true);
    }
    let mut sections: SectionList = Vec::new();
    let gauss = 1.0 / 3.0_f64.sqrt();
    for pair in levels.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let half = (b - a) / 2.0;
        let middle = (a + b) / 2.0;
        if half <= tolerance {
            continue;
        }
        for level in [middle - half * gauss, middle + half * gauss] {
            let (loops, _, _) = mesh.section(origin, direction, level, Some(&heights));
            if loops.is_empty() {
                continue;
            }
            let mut clipper = Pyclipper::new();
            for lp in &loops {
                let path: ClipperPath = lp
                    .iter()
                    .map(|&[x, y]| {
                        [
                            py_round0(x * SCALE).unwrap_or(0),
                            py_round0(y * SCALE).unwrap_or(0),
                        ]
                    })
                    .collect();
                if path.len() >= 3 {
                    let _ = clipper.AddPath(&path, PT_SUBJECT, true);
                }
            }
            let clean = clipper
                .Execute(CT_UNION, PFT_EVENODD, PFT_EVENODD)
                .map_err(|e| e.to_string())?;
            let area = py_sum_f64(clean.iter().map(|p| clipper_area(p)), 0.0) / (SCALE * SCALE);
            if area > 0.0 {
                sections.push((half, clean, area));
            }
        }
    }
    if sections.is_empty() {
        return Err("No plane section of the part crosses the axis.".to_string());
    }
    Ok(sections)
}

// py: classifier/spin_test.py::_rotated_common_volume_ratio @ ba71fb4ae094
pub fn _rotated_common_volume_ratio(
    geometry: &StepGeometry,
    candidate: &AxisCandidate,
    angle_degrees: f64,
    cache: &mut IndexMap<SectionCacheKey, SectionList>,
) -> Result<f64, String> {
    let key = (
        tuple_bits(candidate.origin.unwrap_or((0.0, 0.0, 0.0))),
        tuple_bits(candidate.direction.unwrap_or((0.0, 0.0, 1.0))),
    );
    if !cache.contains_key(&key) {
        let secs = _axis_sections(geometry, candidate)?;
        cache.insert(key, secs);
    }
    let sections = &cache[&key];
    let rad = angle_degrees.to_radians();
    let (sin, cos) = rad.sin_cos();
    let mut common = 0.0_f64;
    let mut total = 0.0_f64;
    for (weight, paths, area) in sections {
        let turned: ClipperPaths = paths
            .iter()
            .map(|path| {
                path.iter()
                    .map(|&[x, y]| {
                        let xf = x as f64;
                        let yf = y as f64;
                        [
                            py_round0(xf * cos - yf * sin).unwrap_or(0),
                            py_round0(xf * sin + yf * cos).unwrap_or(0),
                        ]
                    })
                    .collect()
            })
            .collect();
        let mut clipper = Pyclipper::new();
        let _ = clipper.AddPaths(paths, PT_SUBJECT, true);
        let _ = clipper.AddPaths(&turned, PT_CLIP, true);
        let result = clipper
            .Execute(CT_INTERSECTION, PFT_NONZERO, PFT_NONZERO)
            .map_err(|e| e.to_string())?;
        common +=
            weight * py_sum_f64(result.iter().map(|p| clipper_area(p)), 0.0) / (SCALE * SCALE);
        total += weight * area;
    }
    let ratio = common / total;
    if !ratio.is_finite() || ratio < -1e-8 || ratio > 1.0 + 1e-6 {
        return Err("Common-volume ratio is nonfinite or outside physical bounds".to_string());
    }
    Ok(0.0_f64.max(1.0_f64.min(ratio)))
}

// py: classifier/spin_test.py::_measure_axes @ 16a0702995b5
pub fn _measure_axes(
    geometry: &StepGeometry,
    candidates: &[AxisCandidate],
    budget_seconds: f64,
) -> (Vec<JsonMap<String, Value>>, String, Option<String>) {
    let deadline = MonotonicDeadline::after_secs_f64(budget_seconds);
    let mut cache = IndexMap::new();
    match _score_axes(geometry, &mut cache, candidates, None, Some(deadline)) {
        Ok(rows) => (rows, "completed".to_string(), None),
        Err(partial) => {
            let budget_fmt =
                py_format("g", budget_seconds).unwrap_or_else(|_| format!("{budget_seconds}"));
            (
                partial,
                "timeout".to_string(),
                Some(format!(
                    "Spin section budget exceeded ({budget_fmt} seconds)."
                )),
            )
        }
    }
}

// py: classifier/spin_test.py::_convex_hull @ da99d307b5bc
pub fn _convex_hull(points: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let mut uniq: BTreeMap<(PyFloat, PyFloat), (f64, f64)> = BTreeMap::new();
    for &(x, y) in points {
        uniq.entry((PyFloat(x), PyFloat(y))).or_insert((x, y));
    }
    let sorted_pts: Vec<(f64, f64)> = uniq.into_values().collect();
    if sorted_pts.len() < 3 {
        return sorted_pts;
    }
    let turn = |o: (f64, f64), a: (f64, f64), b: (f64, f64)| -> f64 {
        (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
    };
    let mut lower: Vec<(f64, f64)> = Vec::new();
    for &point in &sorted_pts {
        while lower.len() >= 2 && turn(lower[lower.len() - 2], lower[lower.len() - 1], point) <= 0.0
        {
            lower.pop();
        }
        lower.push(point);
    }
    let mut upper: Vec<(f64, f64)> = Vec::new();
    for &point in sorted_pts.iter().rev() {
        while upper.len() >= 2 && turn(upper[upper.len() - 2], upper[upper.len() - 1], point) <= 0.0
        {
            upper.pop();
        }
        upper.push(point);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

// py: classifier/spin_test.py::_polygon_area @ be693fc40b4b
pub fn _polygon_area(polygon: &[(f64, f64)]) -> f64 {
    let n = polygon.len();
    if n < 3 {
        return 0.0;
    }
    let total = py_sum_f64(
        (0..n).map(|i| {
            let a = polygon[i];
            let b = polygon[(i + 1) % n];
            a.0 * b.1 - b.0 * a.1
        }),
        0.0,
    );
    total.abs() / 2.0
}

// py: classifier/spin_test.py::_clip_convex @ 3d83d686a959
pub fn _clip_convex(subject: &[(f64, f64)], clip: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let mut output: Vec<(f64, f64)> = subject.to_vec();
    let cn = clip.len();
    for ci in 0..cn {
        if output.is_empty() {
            break;
        }
        let a = clip[ci];
        let b = clip[(ci + 1) % cn];
        let points = std::mem::take(&mut output);
        let side = |p: (f64, f64)| -> f64 { (b.0 - a.0) * (p.1 - a.1) - (b.1 - a.1) * (p.0 - a.0) };
        let pn = points.len();
        for pi in 0..pn {
            let current = points[pi];
            let following = points[(pi + 1) % pn];
            let sc = side(current);
            let sf = side(following);
            let inside_current = sc >= 0.0;
            let inside_following = sf >= 0.0;
            if inside_current {
                output.push(current);
            }
            if inside_current != inside_following {
                let t = sc / (sc - sf);
                output.push((
                    current.0 + t * (following.0 - current.0),
                    current.1 + t * (following.1 - current.1),
                ));
            }
        }
    }
    output
}

// py: classifier/spin_test.py::box_overlap_bound @ 90f1c388f663
pub fn box_overlap_bound(
    geometry: &StepGeometry,
    axis: &AxisCandidate,
    angle_degrees: f64,
) -> Option<f64> {
    let volume = geometry.volume.unwrap_or(0.0);
    let low = geometry.bounds_min?;
    let high = geometry.bounds_max?;
    let origin = axis.origin?;
    let raw_dir = axis.direction?;
    if volume <= 0.0 {
        return None;
    }
    let length = _dot(raw_dir, raw_dir).sqrt();
    if length <= 0.0 {
        return None;
    }
    let direction = (raw_dir.0 / length, raw_dir.1 / length, raw_dir.2 / length);
    let helper = if direction.0.abs() < 0.9 {
        (1.0, 0.0, 0.0)
    } else {
        (0.0, 1.0, 0.0)
    };
    let u_raw = _cross(direction, helper);
    let u_length = _dot(u_raw, u_raw).sqrt();
    let u = (u_raw.0 / u_length, u_raw.1 / u_length, u_raw.2 / u_length);
    let v = _cross(direction, u);

    let mut corners = Vec::with_capacity(8);
    for x in [low.0, high.0] {
        for y in [low.1, high.1] {
            for z in [low.2, high.2] {
                corners.push((x - origin.0, y - origin.1, z - origin.2));
            }
        }
    }
    let axial: Vec<f64> = corners.iter().map(|&c| _dot(c, direction)).collect();
    let proj: Vec<(f64, f64)> = corners.iter().map(|&c| (_dot(c, u), _dot(c, v))).collect();
    let hull = _convex_hull(&proj);
    if hull.len() < 3 {
        return None;
    }
    let rad = angle_degrees.to_radians();
    let (sin, cos) = rad.sin_cos();
    let rotated: Vec<(f64, f64)> = hull
        .iter()
        .map(|&(x, y)| (x * cos - y * sin, x * sin + y * cos))
        .collect();
    let common = _clip_convex(&rotated, &hull);
    let area = if common.len() >= 3 {
        _polygon_area(&common)
    } else {
        0.0
    };
    let min_a = axial.iter().copied().fold(f64::INFINITY, f64::min);
    let max_a = axial.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    Some(area * (max_a - min_a) / volume)
}

// py: classifier/spin_test.py::_box_rejected_axes @ 37fad411e93b
pub fn _box_rejected_axes(
    geometry: &StepGeometry,
    candidates: &[AxisCandidate],
) -> (Vec<AxisCandidate>, Vec<JsonMap<String, Value>>) {
    let mut kept = Vec::new();
    let mut rejected = Vec::new();
    for axis in candidates {
        let angles = _pattern_angles(_axis_pattern_count(axis));
        let failing: Vec<(f64, f64)> = angles
            .into_iter()
            .filter_map(|angle| {
                let bound = box_overlap_bound(geometry, axis, angle)?;
                if bound < MIN_SPIN_MATCH - 1e-6 {
                    Some((angle, bound))
                } else {
                    None
                }
            })
            .collect();
        if !failing.is_empty() {
            let (angle, bound) = py_min_by_key(failing, |&row| PyFloat(row.1)).unwrap();
            let mut m = JsonMap::new();
            m.insert("label".to_string(), Value::String(axis.label.clone()));
            m.insert("origin".to_string(), serde_json::json!(axis.origin));
            m.insert("direction".to_string(), serde_json::json!(axis.direction));
            m.insert(
                "source_weight".to_string(),
                serde_json::json!(py_round(axis.score, 6)),
            );
            m.insert("angle_degrees".to_string(), serde_json::json!(angle));
            m.insert(
                "overlap_upper_bound".to_string(),
                serde_json::json!(py_round(bound, 6)),
            );
            rejected.push(m);
        } else {
            kept.push(axis.clone());
        }
    }
    (kept, rejected)
}

// py: classifier/spin_test.py::_bounds_diagonal @ 5c34d9f666ed
pub fn _bounds_diagonal(geometry: &StepGeometry) -> f64 {
    let (Some(bmin), Some(bmax)) = (geometry.bounds_min, geometry.bounds_max) else {
        return 1.0;
    };
    py_sum_f64(
        [
            (bmax.0 - bmin.0).powi(2),
            (bmax.1 - bmin.1).powi(2),
            (bmax.2 - bmin.2).powi(2),
        ],
        0.0,
    )
    .sqrt()
}

// py: classifier/spin_test.py::_score_axes @ 7de6db6f5c02
pub fn _score_axes(
    geometry: &StepGeometry,
    cache: &mut IndexMap<SectionCacheKey, SectionList>,
    candidates: &[AxisCandidate],
    mut record: Option<&mut dyn FnMut(&JsonMap<String, Value>)>,
    deadline: Option<MonotonicDeadline>,
) -> Result<Vec<JsonMap<String, Value>>, Vec<JsonMap<String, Value>>> {
    let mut scored: Vec<JsonMap<String, Value>> = Vec::new();
    for candidate in candidates.iter().take(MAX_AXIS_CANDIDATES) {
        if let Some(dl) = deadline {
            if dl.is_expired() {
                return Err(scored);
            }
        }
        let mut overlaps: Vec<Option<f64>> = Vec::new();
        let mut errors: Vec<String> = Vec::new();
        let angles = _pattern_angles(_axis_pattern_count(candidate));
        for &angle in &angles {
            let overlap = match _rotated_common_volume_ratio(geometry, candidate, angle, cache) {
                Ok(v) => Some(v),
                Err(exc) => {
                    let a_fmt = py_format("g", angle).unwrap_or_else(|_| format!("{angle}"));
                    errors.push(format!("{a_fmt} degrees: {exc}"));
                    None
                }
            };
            overlaps.push(overlap);
            if overlap.is_none_or(|v| v < 0.90) {
                break;
            }
        }
        let score: Option<f64> = if !overlaps.is_empty() && errors.is_empty() {
            overlaps.iter().flatten().copied().reduce(f64::min)
        } else {
            None
        };
        let angle_overlaps: Vec<Value> = angles
            .iter()
            .zip(overlaps.iter())
            .map(|(&angle, &value)| {
                let mut entry = JsonMap::new();
                entry.insert("angle_degrees".to_string(), serde_json::json!(angle));
                entry.insert(
                    "overlap".to_string(),
                    match value {
                        Some(v) => serde_json::json!(py_round(v, 6)),
                        None => Value::Null,
                    },
                );
                entry.insert(
                    "status".to_string(),
                    Value::String(
                        if value.is_some() {
                            "measured"
                        } else {
                            "failed"
                        }
                        .to_string(),
                    ),
                );
                Value::Object(entry)
            })
            .collect();
        let mut row = JsonMap::new();
        row.insert("label".to_string(), Value::String(candidate.label.clone()));
        row.insert("origin".to_string(), serde_json::json!(candidate.origin));
        row.insert(
            "direction".to_string(),
            serde_json::json!(candidate.direction),
        );
        row.insert(
            "source_weight".to_string(),
            serde_json::json!(py_round(candidate.score, 6)),
        );
        row.insert("angle_overlaps".to_string(), Value::Array(angle_overlaps));
        row.insert(
            "score".to_string(),
            match score {
                Some(s) => serde_json::json!(py_round(s, 6)),
                None => Value::Null,
            },
        );
        row.insert(
            "measurement_status".to_string(),
            Value::String(
                if !errors.is_empty() {
                    "failed"
                } else {
                    "measured"
                }
                .to_string(),
            ),
        );
        row.insert("errors".to_string(), serde_json::json!(errors));
        if let Some(ref mut cb) = record {
            cb(&row);
        }
        scored.push(row);
        if score.is_some_and(|s| s >= 0.999999) {
            break;
        }
    }
    Ok(scored)
}
