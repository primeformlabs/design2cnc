//! Radial bosses: a cylinder on a radial axis that stands out of the turned body (step-classifier#139).

use std::collections::{BTreeMap, BTreeSet};

use d2cnc_classifier::models::{FaceFeature, StepGeometry};
use sc_py::{py_round, IndexMap, JsonMap, Value};

use crate::milling_features::{_dot, _sub, face_vertices};

pub const AXIS_TOL: f64 = 1e-8;
// A boss is out of the turned body when its top is more than this value outside the body.
pub const PROUD_TOL_MM: f64 = 1e-3;

fn vec3_to_val(p: (f64, f64, f64)) -> Value {
    serde_json::json!([p.0, p.1, p.2])
}

// py: lathe_cam/boss_features.py::_radial @ 14af1d564572
pub fn _radial(p: (f64, f64, f64)) -> f64 {
    sc_py::py_hypot(p.0, p.1)
}

// py: lathe_cam/boss_features.py::recognize_radial_bosses @ cfe2e21d95c4
pub fn recognize_radial_bosses(
    geometry: &StepGeometry,
    exclude_face_ids: &BTreeSet<i64>,
) -> Vec<JsonMap<String, Value>> {
    let faces: IndexMap<i64, &FaceFeature> = geometry
        .face_features
        .iter()
        .map(|f| (f.index, f))
        .collect();
    let mut adjacent: BTreeMap<i64, BTreeSet<i64>> =
        faces.keys().map(|&fid| (fid, BTreeSet::new())).collect();
    for &(a, b) in &geometry.face_adjacency {
        if let Some(s) = adjacent.get_mut(&a) {
            s.insert(b);
        }
        if let Some(s) = adjacent.get_mut(&b) {
            s.insert(a);
        }
    }

    let coaxial_outside = |f: &FaceFeature| -> bool {
        f.surface_type == "cylinder"
            && f.orientation == 0
            && f.radius.is_some_and(|r| r != 0.0)
            && f.axis_direction.is_some_and(|d| d.2.abs() > 1.0 - AXIS_TOL)
            && f.axis_origin
                .is_some_and(|o| sc_py::py_hypot(o.0, o.1) < 1e-6)
    };

    let body: Vec<(&FaceFeature, Vec<f64>)> = faces
        .values()
        .copied()
        .filter(|f| coaxial_outside(f))
        .map(|f| {
            let zs = face_vertices(geometry, f.index)
                .into_iter()
                .map(|p| p.2)
                .collect();
            (f, zs)
        })
        .collect();

    let mut rows = Vec::new();
    for &f in faces.values() {
        if exclude_face_ids.contains(&f.index) || f.surface_type != "cylinder" || f.orientation != 0
        {
            continue;
        }
        let (Some(radius), Some(axis), Some(axis_origin)) = (
            f.radius.filter(|&r| r != 0.0),
            f.axis_direction,
            f.axis_origin,
        ) else {
            continue;
        };
        if axis.2.abs() > AXIS_TOL {
            continue;
        }
        let verts = face_vertices(geometry, f.index);
        if verts.is_empty() {
            continue;
        }
        let caps: Vec<&FaceFeature> = adjacent
            .get(&f.index)
            .into_iter()
            .flatten()
            .filter(|n| !exclude_face_ids.contains(n))
            .filter_map(|n| faces.get(n).copied())
            .filter(|nf| {
                nf.surface_type == "plane"
                    && nf.oriented_normal.is_some_and(|on| {
                        (_dot(on, axis).abs() - 1.0).abs() < 1e-6
                            // The top looks away from the spindle.
                            && _dot(on, (nf.center.0, nf.center.1, 0.0)) > 0.0
                    })
            })
            .collect();
        if caps.len() != 1 {
            continue;
        }
        let cap = caps[0];
        let mut points = verts;
        points.extend(face_vertices(geometry, cap.index));
        let z_mm = _dot(_sub(axis_origin, (0.0, 0.0, 0.0)), (0.0, 0.0, 1.0));
        let top = points
            .iter()
            .map(|&p| _radial(p))
            .fold(f64::NEG_INFINITY, f64::max);
        let covering: Vec<f64> = body
            .iter()
            .filter_map(|(g, zs)| {
                if zs.is_empty() {
                    return None;
                }
                let lo = zs.iter().copied().fold(f64::INFINITY, f64::min);
                let hi = zs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                if lo - 1e-6 <= z_mm && z_mm <= hi + 1e-6 {
                    g.radius
                } else {
                    None
                }
            })
            .collect();
        if covering.is_empty() {
            continue;
        }
        let turned = covering.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        if top <= turned + PROUD_TOL_MM {
            continue;
        }
        let direction = (cap.center.0, cap.center.1);
        // The height is along the boss axis, from the body surface to the top face. The top radius
        // is the farthest point of the boss from the spindle: the stock must reach it.
        let reach = _dot(_sub(cap.center, (0.0, 0.0, z_mm)), axis).abs();
        let mut src = BTreeSet::new();
        src.insert(f.index);
        src.insert(cap.index);
        let adj_sorted: Vec<i64> = adjacent
            .get(&f.index)
            .map(|s| s.iter().copied().collect())
            .unwrap_or_default();

        let mut row = JsonMap::new();
        row.insert(
            "feature_id".to_string(),
            Value::String(format!("boss:{}", f.index)),
        );
        row.insert("kind".to_string(), Value::String("radial_boss".to_string()));
        row.insert(
            "capability".to_string(),
            Value::String("milling_from_block".to_string()),
        );
        row.insert(
            "source_face_ids".to_string(),
            serde_json::json!(src.into_iter().collect::<Vec<_>>()),
        );
        row.insert("adjacent_faces".to_string(), serde_json::json!(adj_sorted));
        row.insert(
            "route_to".to_string(),
            Value::String("cnc_milling".to_string()),
        );
        row.insert(
            "recognition".to_string(),
            Value::String("recognized".to_string()),
        );
        row.insert(
            "diameter_mm".to_string(),
            serde_json::json!(py_round(2.0 * radius, 6)),
        );
        row.insert(
            "height_mm".to_string(),
            serde_json::json!(py_round(reach - turned, 6)),
        );
        row.insert(
            "top_radius_mm".to_string(),
            serde_json::json!(py_round(top, 6)),
        );
        row.insert(
            "turned_diameter_mm".to_string(),
            serde_json::json!(py_round(2.0 * turned, 6)),
        );
        row.insert("z_mm".to_string(), serde_json::json!(py_round(z_mm, 6)));
        row.insert(
            "z0_mm".to_string(),
            serde_json::json!(py_round(z_mm - radius, 6)),
        );
        row.insert(
            "z1_mm".to_string(),
            serde_json::json!(py_round(z_mm + radius, 6)),
        );
        row.insert(
            "angle_deg".to_string(),
            serde_json::json!(py_round(direction.1.atan2(direction.0).to_degrees(), 6)),
        );
        row.insert("axis_origin".to_string(), vec3_to_val(axis_origin));
        row.insert("axis_direction".to_string(), vec3_to_val(axis));
        row.insert("turning_removes".to_string(), Value::Bool(true));
        rows.push(row);
    }
    rows
}

// py: lathe_cam/boss_features.py::boss_blocker_values @ 3d40b62c8c77
pub fn boss_blocker_values(boss: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    let keys = [
        "diameter_mm",
        "height_mm",
        "top_radius_mm",
        "turned_diameter_mm",
        "z_mm",
        "angle_deg",
    ];
    let mut out = JsonMap::new();
    for key in keys {
        if let Some(val) = boss.get(key) {
            out.insert(key.to_string(), val.clone());
        }
    }
    out
}
