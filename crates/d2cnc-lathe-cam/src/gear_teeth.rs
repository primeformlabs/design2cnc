//! External gear teeth: one hand-off feature for the teeth of a gear (step-classifier#338).

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;

use d2cnc_classifier::models::{AxisCandidate, FaceFeature, StepGeometry};
use d2cnc_classifier::spin_test::_repeating_pattern;
use sc_occ::BRepAdaptor::BRepAdaptor_Curve;
use sc_occ::TopAbs::TopAbs_EDGE;
use sc_occ::TopExp::topexp;
use sc_occ::TopTools::TopTools_IndexedMapOfShape;
use sc_occ::TopoDS::topods;
use sc_py::{py_round, IndexMap, JsonMap, PyFloat, ScError, ScResult, Value};

use crate::milling_features::face_vertices;

pub const WIRE_EDM: &str = "wire_edm";
pub const SINKER_EDM: &str = "sinker_edm";
// The external gear cutters of the classifier (classifier.edm_features.EXTERNAL_GEAR_TOOLS).
pub const GEAR_CUTTER_ROUTES: [(&str, &str); 3] = [
    ("hob", "cnc_milling"),
    ("gear_form_cutter", "cnc_milling"),
    ("gear_shaper_cutter", "cnc_milling"),
];
// A tool module matches the tooth module within this fraction (as classifier.edm_features._MATCH_MM).
pub const MODULE_MATCH: f64 = 0.01;
// A gear has at least this many teeth. A ring of fewer congruent faces is a slot or flat pattern.
pub const MIN_TEETH: i64 = 8;
pub const TOL_MM: f64 = 1e-4;
// The turning target tries the half plane through the tip of at most this many teeth (envelope_sections).
pub const ENVELOPE_TEETH: usize = 12;

fn gear_cutter_route(category: &str) -> Option<&'static str> {
    GEAR_CUTTER_ROUTES
        .iter()
        .find(|&&(k, _)| k == category)
        .map(|&(_, v)| v)
}

fn val_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

// py: lathe_cam/gear_teeth.py::_radius @ eab971a3cb34
pub fn _radius(point: (f64, f64, f64)) -> f64 {
    sc_py::py_hypot(point.0, point.1)
}

// py: lathe_cam/gear_teeth.py::_edge_points @ 0ae48e65ccd4
pub fn _edge_points(
    geometry: &StepGeometry,
    face_ids: &BTreeSet<i64>,
    count: usize,
) -> ScResult<Vec<(f64, f64, f64)>> {
    let shape = geometry
        .shape_ref()
        .ok_or_else(|| ScError::ValueError("geometry.shape is None".to_string()))?;
    let mut edges = TopTools_IndexedMapOfShape::new();
    topexp::MapShapes(shape, TopAbs_EDGE, &mut edges)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let mut eids = BTreeSet::new();
    for fid in face_ids {
        if let Some(list) = geometry.face_edges.get(fid) {
            eids.extend(list.iter().copied());
        }
    }
    let size = i64::from(edges.Size());
    let mut points = Vec::new();
    for eid in eids {
        if eid < 0 || eid >= size {
            continue;
        }
        let edge_shape = edges
            .FindKey((eid + 1) as i32)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let edge =
            topods::Edge(&edge_shape).map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let curve = BRepAdaptor_Curve::new(&edge)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let a = curve.FirstParameter();
        let b = curve.LastParameter();
        for k in 0..count {
            let p = curve
                .Value(a + (b - a) * (k as f64) / ((count - 1) as f64))
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            points.push((p.X(), p.Y(), p.Z()));
        }
    }
    Ok(points)
}

// py: lathe_cam/gear_teeth.py::_axial_plane @ e5a6b7c22c8a
pub fn _axial_plane(face: &FaceFeature) -> bool {
    face.surface_type == "plane" && face.normal.is_some_and(|n| n.2.abs() > 1.0 - 1e-8)
}

// py: lathe_cam/gear_teeth.py::_coaxial @ 8d2cb1890ab0
pub fn _coaxial(face: &FaceFeature) -> bool {
    let is_rev = matches!(
        face.surface_type.as_str(),
        "cylinder" | "cone" | "torus" | "sphere"
    );
    if !is_rev {
        return false;
    }
    let Some(origin) = face.axis_origin else {
        return false;
    };
    if sc_py::py_hypot(origin.0, origin.1) >= 1e-6 {
        return false;
    }
    face.surface_type == "sphere" || face.axis_direction.is_some_and(|d| d.2.abs() > 1.0 - 1e-8)
}

// py: lathe_cam/gear_teeth.py::recognize_gear_teeth @ 2a5da41ba5ad
pub fn recognize_gear_teeth(
    geometry: &StepGeometry,
    exclude_face_ids: &BTreeSet<i64>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let has_section_target = geometry
        .runtime_cache
        .lock()
        .is_ok_and(|g| g.contains_key("section_target"));
    if has_section_target {
        return Ok(Vec::new());
    }
    let spindle = AxisCandidate {
        label: "spindle".to_string(),
        score: 0.0,
        origin: Some((0.0, 0.0, 0.0)),
        direction: Some((0.0, 0.0, 1.0)),
    };
    let Some(pattern) = _repeating_pattern(geometry, &spindle) else {
        return Ok(Vec::new());
    };
    if pattern.get("kind").and_then(Value::as_str) != Some("gear_teeth") {
        return Ok(Vec::new());
    }
    let count = pattern.get("N").and_then(Value::as_i64).unwrap_or(0);
    if count < MIN_TEETH {
        return Ok(Vec::new());
    }

    let faces: IndexMap<i64, &FaceFeature> = geometry
        .face_features
        .iter()
        .map(|f| (f.index, f))
        .collect();
    let seeds: BTreeSet<i64> = pattern
        .get("face_ids")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_i64)
        .filter(|fid| faces.contains_key(fid) && !exclude_face_ids.contains(fid))
        .collect();
    // The flanks of gear teeth are curved (an involute, an arc). A ring of plane walls is a slot or spline pattern.
    if seeds.is_empty() || seeds.iter().all(|fid| faces[fid].surface_type == "plane") {
        return Ok(Vec::new());
    }
    let mut points = _edge_points(geometry, &seeds, 9)?;
    if points.is_empty() {
        for &fid in &seeds {
            points.extend(face_vertices(geometry, fid));
        }
    }
    if points.is_empty() {
        return Ok(Vec::new());
    }
    let r_root = points
        .iter()
        .map(|&p| _radius(p))
        .fold(f64::INFINITY, f64::min);
    let r_tip = points
        .iter()
        .map(|&p| _radius(p))
        .fold(f64::NEG_INFINITY, f64::max);
    let z_lo = points.iter().map(|p| p.2).fold(f64::INFINITY, f64::min);
    let z_hi = points.iter().map(|p| p.2).fold(f64::NEG_INFINITY, f64::max);
    if r_tip - r_root <= TOL_MM || z_hi - z_lo <= TOL_MM {
        return Ok(Vec::new());
    }
    // External teeth only: the tips are the largest radius of the part in the tooth band.
    let mut part = r_tip;
    for &fid in faces.keys() {
        for p in face_vertices(geometry, fid) {
            if z_lo - TOL_MM <= p.2 && p.2 <= z_hi + TOL_MM {
                part = part.max(_radius(p));
            }
        }
    }
    if part > r_tip + TOL_MM {
        return Ok(Vec::new());
    }
    let pitch = 2.0 * PI / (count as f64);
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

    let in_band = |fid: i64| -> bool {
        let pts = face_vertices(geometry, fid);
        !pts.is_empty()
            && pts.iter().all(|&p| {
                let r = _radius(p);
                (r_root - TOL_MM..=r_tip + TOL_MM).contains(&r)
                    && (z_lo - TOL_MM..=z_hi + TOL_MM).contains(&p.2)
            })
    };

    let member = |fid: i64| -> bool {
        let face = faces[&fid];
        if exclude_face_ids.contains(&fid) || _axial_plane(face) {
            return false;
        }
        if _coaxial(face) {
            // A tooth root land is narrower than one pitch; a tip land is the turned outside diameter, and a coaxial
            // cone (a tip chamfer) is turned too.
            let span = face.angular_span.filter(|&s| s != 0.0).unwrap_or(2.0 * PI);
            return face.surface_type == "cylinder"
                && span < pitch + 1e-6
                && face.radius.is_some_and(|r| r < r_tip - TOL_MM)
                && in_band(fid);
        }
        in_band(fid)
    };

    let mut region: BTreeSet<i64> = seeds.iter().copied().filter(|&fid| member(fid)).collect();
    let mut pending: Vec<i64> = region.iter().copied().collect();
    while let Some(cur) = pending.pop() {
        if let Some(adj) = adjacent.get(&cur) {
            for &fid in adj {
                if !region.contains(&fid) && member(fid) {
                    region.insert(fid);
                    pending.push(fid);
                }
            }
        }
    }
    if region.is_empty() {
        return Ok(Vec::new());
    }

    let mut tip_candidates = seeds.clone();
    for &fid in &region {
        if let Some(adj) = adjacent.get(&fid) {
            tip_candidates.extend(adj.iter().copied());
        }
    }
    let tips: Vec<i64> = tip_candidates
        .into_iter()
        .filter(|fid| {
            let f = faces[fid];
            let span = f.angular_span.filter(|&s| s != 0.0).unwrap_or(2.0 * PI);
            _coaxial(f)
                && f.radius.is_some_and(|r| (r - r_tip).abs() <= TOL_MM)
                && span < pitch + 1e-6
        })
        .collect();

    // The wire passes along the axis through each gap: no material past the tooth ends above the root circle.
    let mut blocked = false;
    'outer: for &fid in faces.keys() {
        if region.contains(&fid) {
            continue;
        }
        for p in face_vertices(geometry, fid) {
            if _radius(p) > r_root + TOL_MM && !(z_lo - TOL_MM <= p.2 && p.2 <= z_hi + TOL_MM) {
                blocked = true;
                break 'outer;
            }
        }
    }
    let through = !blocked;
    let module = (r_root + r_tip) / (count as f64);

    let mut values = JsonMap::new();
    values.insert("count".to_string(), serde_json::json!(count));
    values.insert(
        "module_estimate_mm".to_string(),
        serde_json::json!(py_round(module, 6)),
    );
    values.insert(
        "tip_diameter_mm".to_string(),
        serde_json::json!(py_round(2.0 * r_tip, 6)),
    );
    values.insert(
        "root_diameter_mm".to_string(),
        serde_json::json!(py_round(2.0 * r_root, 6)),
    );
    values.insert(
        "face_width_mm".to_string(),
        serde_json::json!(py_round(z_hi - z_lo, 6)),
    );
    values.insert("through".to_string(), Value::Bool(through));

    let min_region = *region.iter().next().unwrap();
    let mut row = JsonMap::new();
    row.insert(
        "feature_id".to_string(),
        Value::String(format!("gear_teeth:{min_region}")),
    );
    row.insert("kind".to_string(), Value::String("gear_teeth".to_string()));
    row.insert(
        "capability".to_string(),
        Value::String("gear_teeth".to_string()),
    );
    row.insert("side".to_string(), Value::String("od".to_string()));
    row.insert("location".to_string(), Value::String("od".to_string()));
    row.insert(
        "source_face_ids".to_string(),
        serde_json::json!(region.into_iter().collect::<Vec<_>>()),
    );
    row.insert("tip_face_ids".to_string(), serde_json::json!(tips));
    row.insert(
        "route_to".to_string(),
        Value::String(if through { WIRE_EDM } else { SINKER_EDM }.to_string()),
    );
    row.insert(
        "recognition".to_string(),
        Value::String("candidate".to_string()),
    );
    row.insert(
        "diameter_mm".to_string(),
        serde_json::json!(py_round(2.0 * r_tip, 6)),
    );
    row.insert("z0_mm".to_string(), serde_json::json!(py_round(z_lo, 6)));
    row.insert("z1_mm".to_string(), serde_json::json!(py_round(z_hi, 6)));
    row.insert("handoff_values".to_string(), Value::Object(values.clone()));
    for (k, v) in values {
        row.insert(k, v);
    }
    Ok(vec![row])
}

// py: lathe_cam/gear_teeth.py::gear_teeth_routes @ ee3fc020c68f
pub fn gear_teeth_routes(
    rows: &[JsonMap<String, Value>],
    cutters: &[JsonMap<String, Value>],
) -> Vec<JsonMap<String, Value>> {
    let mut out = Vec::with_capacity(rows.len());
    for row in rows {
        let mut next_row = row.clone();
        if row.get("kind").and_then(Value::as_str) == Some("gear_teeth") && !cutters.is_empty() {
            let module = val_f64(row.get("module_estimate_mm")).filter(|&m| m != 0.0);
            let tool = cutters.iter().find(|c| {
                let Some(cat) = c.get("category").and_then(Value::as_str) else {
                    return false;
                };
                if gear_cutter_route(cat).is_none() {
                    return false;
                }
                let (Some(m), Some(cm)) = (module, val_f64(c.get("module_mm"))) else {
                    return false;
                };
                (cm - m).abs() <= MODULE_MATCH * m.max(1.0)
            });
            if let Some(tool) = tool {
                let cat = tool.get("category").and_then(Value::as_str).unwrap_or("");
                if let Some(route) = gear_cutter_route(cat) {
                    next_row.insert("route_to".to_string(), Value::String(route.to_string()));
                }
                next_row.insert(
                    "route_tool_id".to_string(),
                    tool.get("id").cloned().unwrap_or(Value::Null),
                );
            }
        }
        out.push(next_row);
    }
    out
}

// py: lathe_cam/gear_teeth.py::envelope_sections @ 0608ef2ead4b
pub fn envelope_sections(
    geometry: &StepGeometry,
    rows: &[JsonMap<String, Value>],
) -> Vec<(f64, Vec<i64>)> {
    let faces: BTreeMap<i64, &FaceFeature> = geometry
        .face_features
        .iter()
        .map(|f| (f.index, f))
        .collect();
    let mut out = Vec::new();
    for row in rows {
        if row.get("kind").and_then(Value::as_str) != Some("gear_teeth") {
            continue;
        }
        let tips: Vec<&FaceFeature> = row
            .get("tip_face_ids")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(Value::as_i64)
            .filter_map(|fid| faces.get(&fid).copied())
            .collect();
        let mut found: Vec<(f64, Vec<i64>)> = if !tips.is_empty() {
            tips.into_iter()
                .map(|f| (f.center.1.atan2(f.center.0), vec![f.index]))
                .collect()
        } else {
            // No tip land (a flat tip: GEAR 32): the outer corner line of a tooth is on its tip face and its
            // flank. The section keeps that line (as the corner line of a hex, #223); the other faces heal.
            let mut corners: BTreeMap<PyFloat, (f64, BTreeSet<i64>)> = BTreeMap::new();
            if let Some(arr) = row.get("source_face_ids").and_then(Value::as_array) {
                for v in arr {
                    if let Some(fid) = v.as_i64() {
                        for p in face_vertices(geometry, fid) {
                            let angle_key = PyFloat(py_round(p.1.atan2(p.0), 9));
                            let entry = corners
                                .entry(angle_key)
                                .or_insert_with(|| (_radius(p), BTreeSet::new()));
                            entry.1.insert(fid);
                        }
                    }
                }
            }
            let tip = corners
                .values()
                .map(|(r, _)| *r)
                .fold(None::<f64>, |acc, r| Some(acc.map_or(r, |cur| cur.max(r))));
            if let Some(tip_r) = tip {
                corners
                    .into_iter()
                    .filter_map(|(angle, (radius, ids))| {
                        if tip_r - radius <= TOL_MM {
                            Some((angle.0, ids.into_iter().collect()))
                        } else {
                            None
                        }
                    })
                    .collect()
            } else {
                Vec::new()
            }
        };
        found.sort_by(|a, b| {
            let ka = a.0.rem_euclid(2.0 * PI);
            let kb = b.0.rem_euclid(2.0 * PI);
            ka.total_cmp(&kb)
        });
        // Another handed-off feature (a hole in the web) can cross the half plane of one tooth: some teeth spread
        // round the ring, so that one of them meets only the teeth and turned faces.
        let step = (found.len() / ENVELOPE_TEETH).max(1);
        for item in found.into_iter().step_by(step).take(ENVELOPE_TEETH) {
            out.push(item);
        }
    }
    out
}
