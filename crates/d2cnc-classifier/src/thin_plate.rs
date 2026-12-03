//! Measured sheet-stock rule shared by the classifier and milling fallback.

use std::collections::BTreeSet;

use sc_py::{JsonMap, Value};

use crate::boundary_extent::boundary_interval;
use crate::models::{FaceFeature, StepGeometry};
use crate::profile_geometry::{cross, dot, sub, transverse_frame, unit};
use crate::unfold_test::flat_cut_only_metrics;

// The flat cut-only route has no thickness limit and no shape ratio (d2o#603, Rajesh 2026-10-19).
// A flat blank is a plate whose measured thickness is smaller than both plate sides: that side is
// its thickness by definition. Whether a laser can cut it (material, thickness, machine) is D2O's
// decision from its machine data (d2o#625); for a part no laser can cut, D2O uses
// ``flat_cut_fallback``. The earlier fixed 12 mm limit and 25 % ratio made a 30 mm plate
// "ambiguous", with no route at all.
pub const FLAT_BLANK_RULE: &str = "thickness_below_both_plate_sides/v1";

// py: classifier/thin_plate.py::measured_thin_plate @ 8f2e01d323a2
pub fn measured_thin_plate(geometry: &StepGeometry, details: &JsonMap<String, Value>) -> bool {
    let has_rolled_shell = match details.get("rolled_shell") {
        Some(Value::Null) | None => false,
        Some(Value::Bool(b)) => *b,
        Some(Value::Object(m)) => !m.is_empty(),
        Some(Value::Array(a)) => !a.is_empty(),
        Some(Value::String(s)) => !s.is_empty(),
        Some(Value::Number(n)) => n.as_f64().unwrap_or(0.0) != 0.0,
    };
    if !flat_cut_only_metrics(details) || has_rolled_shell {
        return false;
    }
    let thickness = details
        .get("dominant_thickness")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    if !(thickness > 0.0) {
        return false;
    }
    // The plate face is a skin of the thickness pair: on a narrow part a flat cut wall can be
    // larger than the skins (step-classifier#328).
    let mut skins: BTreeSet<i64> = BTreeSet::new();
    if let Some(pairs) = details.get("pairs").and_then(Value::as_array) {
        for pair in pairs {
            if let Some(obj) = pair.as_object() {
                for key in ["first", "second"] {
                    if let Some(idx) = obj.get(key).and_then(Value::as_i64) {
                        skins.insert(idx);
                    }
                }
            }
        }
    }
    let mut planes: Vec<&FaceFeature> = geometry
        .face_features
        .iter()
        .filter(|f| {
            f.surface_type == "plane"
                && f.normal.is_some()
                && (skins.is_empty() || skins.contains(&f.index))
        })
        .collect();
    planes.sort_by(|a, b| b.area.total_cmp(&a.area));

    for face in planes.into_iter().take(1) {
        let has_edges = geometry
            .face_edges
            .get(&face.index)
            .map(|e| !e.is_empty())
            .unwrap_or(false);
        if has_edges || geometry.shape.is_some() {
            let normal = face.normal.unwrap();
            let mut frame = transverse_frame(normal);
            // Use a boundary direction so placement cannot enlarge the plate width.
            let edge_ids: BTreeSet<i64> = geometry
                .face_edges
                .get(&face.index)
                .map(|v| v.iter().copied().collect())
                .unwrap_or_default();
            let mut sorted_edges: Vec<_> = geometry.edge_features.iter().collect();
            sorted_edges.sort_by(|a, b| b.length.total_cmp(&a.length));
            for edge in sorted_edges {
                if !edge_ids.contains(&edge.index)
                    || edge.curve_type != "line"
                    || edge.vertex_ids.len() != 2
                {
                    continue;
                }
                let v0 = geometry.vertex_points.get(&edge.vertex_ids[0]).copied();
                let v1 = geometry.vertex_points.get(&edge.vertex_ids[1]).copied();
                let (Some(p0), Some(p1)) = (v0, v1) else {
                    continue;
                };
                if let Some(direction) = unit(sub(p1, p0)) {
                    if dot(direction, normal).abs() <= 1e-6 {
                        frame = (direction, cross(normal, direction));
                        break;
                    }
                }
            }
            let mut dimensions: Vec<f64> = Vec::new();
            for axis in [frame.0, frame.1] {
                if let Some(s) = boundary_interval(geometry, axis, Some(face)) {
                    dimensions.push(s.1 - s.0);
                }
            }
            if dimensions.len() == 2 {
                let min_dim = dimensions[0].min(dimensions[1]);
                if min_dim > 1e-6 {
                    return thickness < min_dim - 1e-6;
                }
            }
        }
    }
    let (Some(bmin), Some(bmax)) = (geometry.bounds_min, geometry.bounds_max) else {
        return false;
    };
    let mut dimensions = [bmax.0 - bmin.0, bmax.1 - bmin.1, bmax.2 - bmin.2];
    dimensions.sort_by(|a, b| a.total_cmp(b));
    thickness < dimensions[1] - 1e-6
}
