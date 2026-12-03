//! Developable cylindrical/conical skins and their nominal developed blanks.

use std::collections::{BTreeMap, BTreeSet};

use sc_py::{py_round, py_sum_f64, JsonMap, PyFloat, Value};

use crate::models::{FaceFeature, StepGeometry, TestResult};
use crate::profile_geometry::{dot, face_interval, line_distance, parallel};
use crate::unfold_test::{
    _cylinder_thickness_pair, _dominant_thickness_cluster, _thickness_edge_faces, _thickness_pairs,
};

// The skins of a short arc strip are more than half of its surface (``short_arc``).
pub const SHORT_ARC_SKIN_COVERAGE: f64 = 0.5;

// py: classifier/rolled_shell.py::cone_dimensions @ 285c2d561fba
pub fn cone_dimensions(
    geometry: &StepGeometry,
    face: &FaceFeature,
) -> Option<JsonMap<String, Value>> {
    if face.surface_type != "cone" {
        return None;
    }
    let axis_dir = face.axis_direction?;
    let _axis_origin = face.axis_origin?;
    let edge_ids: BTreeSet<i64> = geometry
        .face_edges
        .get(&face.index)
        .map(|v| v.iter().copied().collect())
        .unwrap_or_default();
    let mut circles_set: BTreeSet<(PyFloat, PyFloat)> = BTreeSet::new();
    for e in &geometry.edge_features {
        if edge_ids.contains(&e.index) && e.curve_type == "circle" {
            if let Some(radius) = e.radius {
                circles_set.insert((PyFloat(dot(e.center, axis_dir)), PyFloat(radius)));
            }
        }
    }
    let circles: Vec<(f64, f64)> = circles_set.into_iter().map(|(z, r)| (z.0, r.0)).collect();
    if circles.len() < 2 {
        return None;
    }
    let (low, first) = circles[0];
    let (high, second) = circles[circles.len() - 1];
    if high - low <= 1e-6 {
        return None;
    }
    let slope = (second - first) / (high - low);
    let intercept = first - slope * low;
    if slope.abs() <= 1e-8
        || circles
            .iter()
            .any(|&(z, r)| (r - (slope * z + intercept)).abs() > 1e-4)
    {
        return None;
    }
    let mut out = JsonMap::new();
    out.insert("low".to_string(), Value::from(low));
    out.insert("high".to_string(), Value::from(high));
    out.insert("slope".to_string(), Value::from(slope));
    out.insert("intercept".to_string(), Value::from(intercept));
    Some(out)
}

// py: classifier/rolled_shell.py::cone_thickness_pairs @ 6b1ce8691b45
pub fn cone_thickness_pairs(
    geometry: &StepGeometry,
    tolerance: f64,
) -> Vec<JsonMap<String, Value>> {
    let faces: Vec<(&FaceFeature, JsonMap<String, Value>)> = geometry
        .face_features
        .iter()
        .filter_map(|f| cone_dimensions(geometry, f).map(|d| (f, d)))
        .collect();
    let mut pairs: Vec<JsonMap<String, Value>> = Vec::new();
    for (i, (first, a)) in faces.iter().enumerate() {
        for (second, b) in &faces[i + 1..] {
            if !parallel(first.axis_direction, second.axis_direction) {
                continue;
            }
            let (Some(o1), Some(o2), Some(d1)) =
                (first.axis_origin, second.axis_origin, first.axis_direction)
            else {
                continue;
            };
            if line_distance(o1, o2, d1) > tolerance * 10.0 {
                continue;
            }
            let a_slope = a.get("slope").and_then(Value::as_f64).unwrap_or(0.0);
            let b_slope = b.get("slope").and_then(Value::as_f64).unwrap_or(0.0);
            if (a_slope - b_slope).abs() > 1e-6 || first.orientation == second.orientation {
                continue;
            }
            let a_low = a.get("low").and_then(Value::as_f64).unwrap_or(0.0);
            let a_high = a.get("high").and_then(Value::as_f64).unwrap_or(0.0);
            let b_low = b.get("low").and_then(Value::as_f64).unwrap_or(0.0);
            let b_high = b.get("high").and_then(Value::as_f64).unwrap_or(0.0);
            let overlap = a_high.min(b_high) - a_low.max(b_low);
            if overlap < 0.9 * (a_high - a_low).min(b_high - b_low) {
                continue;
            }
            let a_int = a.get("intercept").and_then(Value::as_f64).unwrap_or(0.0);
            let b_int = b.get("intercept").and_then(Value::as_f64).unwrap_or(0.0);
            let thickness = (a_int - b_int).abs() / sc_py::py_hypot(1.0_f64, a_slope);
            if thickness <= tolerance {
                continue;
            }
            let mut row = JsonMap::new();
            row.insert("first".to_string(), Value::from(first.index));
            row.insert("second".to_string(), Value::from(second.index));
            row.insert("kind".to_string(), Value::String("cone".to_string()));
            row.insert("thickness".to_string(), Value::from(thickness));
            row.insert(
                "weight".to_string(),
                Value::from(first.area.min(second.area)),
            );
            pairs.push(row);
        }
    }
    pairs
}

// py: classifier/rolled_shell.py::rolled_shell_evidence @ c07ca6206411
pub fn rolled_shell_evidence(
    geometry: &StepGeometry,
    short_arc: bool,
) -> Option<JsonMap<String, Value>> {
    if geometry.body_count != 1 || geometry.face_features.is_empty() {
        return None;
    }
    let faces = &geometry.face_features;
    let by_id: BTreeMap<i64, &FaceFeature> = faces.iter().map(|f| (f.index, f)).collect();
    let cylinders: Vec<&FaceFeature> = faces
        .iter()
        .filter(|f| {
            f.surface_type == "cylinder"
                && f.axis_origin.is_some()
                && f.axis_direction.is_some()
                && f.radius.unwrap_or(0.0) != 0.0
                && f.angular_span.unwrap_or(0.0) != 0.0
        })
        .collect();
    let mut pairs = cone_thickness_pairs(geometry, 1e-6);
    for (i, first) in cylinders.iter().enumerate() {
        for second in &cylinders[i + 1..] {
            if first.orientation == second.orientation {
                continue;
            }
            if let Some(pair) = _cylinder_thickness_pair(first, second, 1e-6) {
                pairs.push(pair);
            }
        }
    }
    let pairs = _dominant_thickness_cluster(&pairs);
    let kinds: BTreeSet<&str> = pairs
        .iter()
        .filter_map(|p| p.get("kind").and_then(Value::as_str))
        .collect();
    if pairs.is_empty() || kinds.len() != 1 {
        return None;
    }
    let mut skin_ids: BTreeSet<i64> = BTreeSet::new();
    for p in &pairs {
        for k in ["first", "second"] {
            if let Some(idx) = p.get(k).and_then(Value::as_i64) {
                skin_ids.insert(idx);
            }
        }
    }
    let skin_faces: Vec<&FaceFeature> = skin_ids
        .iter()
        .filter_map(|id| by_id.get(id).copied())
        .collect();
    let total_area = py_sum_f64(faces.iter().map(|f| f.area), 0.0);
    let skin_area = py_sum_f64(skin_faces.iter().map(|f| f.area), 0.0);
    let coverage = skin_area / total_area.max(1e-12);
    let weighted_t = py_sum_f64(
        pairs.iter().map(|p| {
            p.get("thickness").and_then(Value::as_f64).unwrap_or(0.0)
                * p.get("weight").and_then(Value::as_f64).unwrap_or(0.0)
        }),
        0.0,
    );
    let total_w = py_sum_f64(
        pairs
            .iter()
            .map(|p| p.get("weight").and_then(Value::as_f64).unwrap_or(0.0)),
        0.0,
    );
    let thickness = weighted_t / total_w;
    let max_dev = pairs
        .iter()
        .map(|p| (p.get("thickness").and_then(Value::as_f64).unwrap_or(0.0) - thickness).abs())
        .fold(0.0_f64, f64::max);
    let min_cov = if short_arc {
        SHORT_ARC_SKIN_COVERAGE
    } else {
        0.9
    };
    if coverage < min_cov || max_dev > thickness * 0.03 {
        return None;
    }

    let first = skin_faces[0];
    let axis = first.axis_direction?;
    let first_origin = first.axis_origin?;
    for f in &skin_faces {
        if !parallel(f.axis_direction, Some(axis)) {
            return None;
        }
        let Some(fo) = f.axis_origin else {
            return None;
        };
        if line_distance(fo, first_origin, axis) > 1e-4 {
            return None;
        }
    }

    // Remaining surfaces must be measured thickness ribbons (rims or cut walls).
    let rims: Vec<FaceFeature> = faces
        .iter()
        .filter(|f| !skin_ids.contains(&f.index))
        .cloned()
        .collect();
    let rim_ids: BTreeSet<i64> = rims.iter().map(|f| f.index).collect();
    let edge_faces = _thickness_edge_faces(geometry, &skin_ids, Some(thickness));
    if !rim_ids.is_subset(&edge_faces) {
        return None;
    }
    if _thickness_pairs(&rims, 1e-6).iter().any(|p| {
        p.get("kind").and_then(Value::as_str) == Some("plane")
            && (p.get("thickness").and_then(Value::as_f64).unwrap_or(0.0) - thickness).abs()
                <= thickness * 0.03
    }) {
        return None; // Planar skins require the panel/bend graph workflow.
    }

    let pair_kind = pairs[0].get("kind").and_then(Value::as_str).unwrap_or("");
    let developed: JsonMap<String, Value>;
    let minimum_radius: f64;
    if pair_kind == "cylinder" {
        let mut radii_set: BTreeSet<PyFloat> = BTreeSet::new();
        for f in &skin_faces {
            radii_set.insert(PyFloat(py_round(f.radius?, 6)));
        }
        let radii: Vec<f64> = radii_set.into_iter().map(|r| r.0).collect();
        if radii.len() != 2 || radii[0] < 10.0 * thickness - 1e-6 {
            return None;
        }
        let mut spans: Vec<(f64, f64)> = Vec::with_capacity(skin_faces.len());
        for f in &skin_faces {
            spans.push(face_interval(geometry, f, axis)?);
        }
        let low = spans.iter().map(|s| s.0).fold(f64::INFINITY, f64::min);
        let high = spans.iter().map(|s| s.1).fold(f64::NEG_INFINITY, f64::max);
        let height = high - low;
        if height <= 0.0 {
            return None;
        }
        // Cut holes remove skin area. The angular trim still defines the blank.
        let angles: Vec<f64> = radii
            .iter()
            .map(|&r| {
                py_sum_f64(
                    skin_faces.iter().filter_map(|f| {
                        if (f.radius.unwrap_or(0.0) - r).abs() <= 1e-5 {
                            Some(f.angular_span.unwrap_or(0.0))
                        } else {
                            None
                        }
                    }),
                    0.0,
                )
            })
            .collect();
        if spans.iter().any(|s| s.1 - s.0 < 0.9 * height) {
            return None;
        }
        let tau = 2.0 * std::f64::consts::PI;
        if (angles[0] - angles[1]).abs() > 0.01 || !(angles[0] > 0.0 && angles[0] <= tau + 0.01) {
            return None;
        }
        let angle = (angles[0] + angles[1]) / 2.0;
        if coverage < 0.9 && angle >= std::f64::consts::PI {
            return None;
        }
        let neutral_r = (radii[0] + radii[1]) / 2.0;
        let mut dev = JsonMap::new();
        dev.insert("shape".to_string(), Value::String("rectangle".to_string()));
        dev.insert("length_mm".to_string(), Value::from(neutral_r * angle));
        dev.insert("width_mm".to_string(), Value::from(height));
        dev.insert("neutral_radius_mm".to_string(), Value::from(neutral_r));
        dev.insert("sweep_degrees".to_string(), Value::from(angle.to_degrees()));
        developed = dev;
        minimum_radius = radii[0];
    } else {
        if coverage < 0.9 {
            return None;
        }
        let mut dimensions: Vec<JsonMap<String, Value>> = Vec::with_capacity(skin_faces.len());
        for f in &skin_faces {
            dimensions.push(cone_dimensions(geometry, f)?);
        }
        let slope = dimensions[0].get("slope").and_then(Value::as_f64)?;
        let mut intercepts_set: BTreeSet<PyFloat> = BTreeSet::new();
        for d in &dimensions {
            intercepts_set.insert(PyFloat(py_round(
                d.get("intercept").and_then(Value::as_f64)?,
                6,
            )));
        }
        let intercepts: Vec<f64> = intercepts_set.into_iter().map(|v| v.0).collect();
        if intercepts.len() != 2 {
            return None;
        }
        let low = dimensions
            .iter()
            .filter_map(|d| d.get("low").and_then(Value::as_f64))
            .fold(f64::NEG_INFINITY, f64::max);
        let high = dimensions
            .iter()
            .filter_map(|d| d.get("high").and_then(Value::as_f64))
            .fold(f64::INFINITY, f64::min);
        let mean_int = (intercepts[0] + intercepts[1]) / 2.0;
        let radii = [slope * low + mean_int, slope * high + mean_int];
        minimum_radius = (slope * low + intercepts[0]).min(slope * high + intercepts[0]);
        if minimum_radius < 10.0 * thickness - 1e-6 || high <= low {
            return None;
        }
        let angles: Vec<f64> = intercepts
            .iter()
            .map(|&value| {
                py_sum_f64(
                    skin_faces
                        .iter()
                        .zip(dimensions.iter())
                        .filter_map(|(f, d)| {
                            let di = d.get("intercept").and_then(Value::as_f64).unwrap_or(0.0);
                            if (di - value).abs() <= 1e-5 {
                                Some(f.angular_span.unwrap_or(0.0))
                            } else {
                                None
                            }
                        }),
                    0.0,
                )
            })
            .collect();
        let tau = 2.0 * std::f64::consts::PI;
        if (angles[0] - angles[1]).abs() > 0.01 || !(angles[0] > 0.0 && angles[0] <= tau + 0.01) {
            return None;
        }
        let sine = slope.abs() / sc_py::py_hypot(1.0_f64, slope);
        let mut dev = JsonMap::new();
        dev.insert(
            "shape".to_string(),
            Value::String("annular_sector".to_string()),
        );
        dev.insert(
            "inner_radius_mm".to_string(),
            Value::from(radii[0].min(radii[1]) / sine),
        );
        dev.insert(
            "outer_radius_mm".to_string(),
            Value::from(radii[0].max(radii[1]) / sine),
        );
        dev.insert(
            "angle_degrees".to_string(),
            Value::from(((angles[0] + angles[1]) / 2.0 * sine).to_degrees()),
        );
        dev.insert(
            "slant_width_mm".to_string(),
            Value::from((high - low) * sc_py::py_hypot(1.0_f64, slope)),
        );
        developed = dev;
    }

    // Rims must connect to skins. This excludes unrelated planar panels.
    let adjacency: BTreeSet<(i64, i64)> = geometry
        .face_adjacency
        .iter()
        .map(|&(a, b)| if a <= b { (a, b) } else { (b, a) })
        .collect();
    for rim in &rims {
        let connected = skin_ids.iter().any(|&skin| {
            let key = if rim.index <= skin {
                (rim.index, skin)
            } else {
                (skin, rim.index)
            };
            adjacency.contains(&key)
        });
        if !connected {
            return None;
        }
    }

    let mut out = JsonMap::new();
    out.insert("kind".to_string(), Value::String(pair_kind.to_string()));
    out.insert("thickness_mm".to_string(), Value::from(thickness));
    out.insert("skin_area_coverage".to_string(), Value::from(coverage));
    out.insert(
        "thickness_variation".to_string(),
        Value::from(max_dev / thickness),
    );
    out.insert("inside_radius_mm".to_string(), Value::from(minimum_radius));
    out.insert(
        "skin_face_ids".to_string(),
        Value::Array(skin_ids.into_iter().map(Value::from).collect()),
    );
    out.insert(
        "pairs".to_string(),
        Value::Array(pairs.into_iter().map(Value::Object).collect()),
    );
    out.insert("developed_blank".to_string(), Value::Object(developed));
    out.insert(
        "operation".to_string(),
        Value::String("plate_rolling".to_string()),
    );
    out.insert(
        "neutral_surface".to_string(),
        Value::String("mid_thickness".to_string()),
    );
    Some(out)
}

// py: classifier/rolled_shell.py::rolled_unfold_result @ 3afb8651eb97
pub fn rolled_unfold_result(evidence: &JsonMap<String, Value>) -> TestResult {
    let coverage = evidence
        .get("skin_area_coverage")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    let variation = evidence
        .get("thickness_variation")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    let refold = (1.0 - 4.0 * variation).max(0.0);
    let mut details = JsonMap::new();
    details.insert(
        "dominant_thickness".to_string(),
        evidence.get("thickness_mm").cloned().unwrap_or(Value::Null),
    );
    details.insert("thickness_coverage".to_string(), Value::from(coverage));
    details.insert("connected_coverage".to_string(), Value::from(coverage));
    details.insert("thickness_variation".to_string(), Value::from(variation));
    details.insert("refold_match".to_string(), Value::from(refold));
    details.insert("nondevelopable_ratio".to_string(), Value::from(0.0));
    details.insert("bend_pair_count".to_string(), Value::from(0));
    details.insert("sharp_bend_count".to_string(), Value::from(0));
    details.insert("unfold_succeeded".to_string(), Value::Bool(true));
    details.insert("flat_cut_only_supported".to_string(), Value::Bool(false));
    details.insert(
        "reason".to_string(),
        Value::String("rolled_shell_verified".to_string()),
    );
    details.insert(
        "method".to_string(),
        Value::String("coaxial_developable_skin_pairs".to_string()),
    );
    details.insert(
        "pairs".to_string(),
        evidence
            .get("pairs")
            .cloned()
            .unwrap_or(Value::Array(vec![])),
    );
    details.insert("rolled_shell".to_string(), Value::Object(evidence.clone()));
    details.insert(
        "developed_blank".to_string(),
        evidence
            .get("developed_blank")
            .cloned()
            .unwrap_or(Value::Null),
    );
    details.insert(
        "operation_mode".to_string(),
        Value::String("plate_rolling".to_string()),
    );
    TestResult {
        passed: true,
        confidence: (0.8 * coverage + 0.2 * refold).min(0.99),
        details,
    }
}

// py: classifier/rolled_shell.py::rolled_sheet_analysis @ ae3a4678f5be
pub fn rolled_sheet_analysis(evidence: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    // The response exposes the analytic blank. The panel/DXF workflow does not
    // yet export rolling blanks; do not claim that a production DXF exists.
    let mut out = JsonMap::new();
    out.insert("status".to_string(), Value::String("ready".to_string()));
    out.insert(
        "operation_mode".to_string(),
        Value::String("plate_rolling".to_string()),
    );
    out.insert("issues".to_string(), Value::Array(vec![]));
    out.insert("blanks".to_string(), Value::Array(vec![]));
    out.insert("rolled_shell".to_string(), Value::Object(evidence.clone()));
    out.insert(
        "developed_blank".to_string(),
        evidence
            .get("developed_blank")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out
}

// py: classifier/rolled_shell.py::rolled_manufacturing_plan @ fd705a73f0cf
pub fn rolled_manufacturing_plan(evidence: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    let developed_blank = evidence
        .get("developed_blank")
        .cloned()
        .unwrap_or(Value::Null);
    let mut op1 = JsonMap::new();
    op1.insert("id".to_string(), Value::String("R1".to_string()));
    op1.insert(
        "operation".to_string(),
        Value::String("cut_developed_blank".to_string()),
    );
    op1.insert("developed_blank".to_string(), developed_blank.clone());
    let mut op2 = JsonMap::new();
    op2.insert("id".to_string(), Value::String("R2".to_string()));
    op2.insert(
        "operation".to_string(),
        Value::String("plate_rolling".to_string()),
    );
    let mut out = JsonMap::new();
    out.insert(
        "selected_family".to_string(),
        Value::String("sheet_metal".to_string()),
    );
    out.insert(
        "routing_evidence".to_string(),
        Value::String("strong".to_string()),
    );
    out.insert(
        "summary".to_string(),
        Value::String("The part uses plate rolling.".to_string()),
    );
    out.insert("issues".to_string(), Value::Array(vec![]));
    out.insert(
        "operations".to_string(),
        Value::Array(vec![Value::Object(op1), Value::Object(op2)]),
    );
    out.insert("developed_blank".to_string(), developed_blank);
    out.insert(
        "assumptions".to_string(),
        Value::Array(vec![Value::String(
            "Blank dimensions use the neutral surface at half the measured thickness.".to_string(),
        )]),
    );
    out
}
