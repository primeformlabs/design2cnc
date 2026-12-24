//! B-rep adjacency based milling candidates, retaining unresolved boundaries.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;
use std::path::PathBuf;

use d2cnc_classifier::boundary_extent::boundary_interval;
use d2cnc_classifier::models::{AxisCandidate, EdgeFeature, FaceFeature, StepGeometry};
use d2cnc_classifier::spin_test::_same_axis;
use sc_occ::BRepAdaptor::BRepAdaptor_Curve;
use sc_occ::BRepAlgoAPI::BRepAlgoAPI_Fuse;
use sc_occ::BRepTools::{breptools, BRepTools_WireExplorer};
use sc_occ::GeomAbs::GeomAbs_CurveType;
use sc_occ::ShapeUpgrade::ShapeUpgrade_UnifySameDomain;
use sc_occ::TopAbs::{TopAbs_FACE, TopAbs_Orientation, TopAbs_WIRE};
use sc_occ::TopExp::{topexp, TopExp_Explorer};
use sc_occ::TopTools::TopTools_IndexedMapOfShape;
use sc_occ::TopoDS::{topods, TopoDS_Shape};
use sc_py::{py_round, py_sorted_by_key, IndexMap, JsonMap, PyFloat, ScError, ScResult, Value};

use crate::gear_teeth::recognize_gear_teeth;
use crate::modeled_features::thread_termination_faces;
use crate::thread_geometry::detect_modeled_threads;

// A bore keyway is EDM work in D2O (step-classifier#211, coordinator 2026-10-27): wire EDM through the bore,
// sinker EDM into a blind end. An owned tool of the request gives the keyway its own process.
pub const WIRE_EDM: &str = "wire_edm";
pub const SINKER_EDM: &str = "sinker_edm";
pub const KEYWAY_TOOL_ROUTES: [(&str, &str); 2] = [
    ("keyway_broach", "broaching"),
    ("slotting_tool", "slotting"),
];
// A tool width matches the keyway width within this value (as classifier.edm_features and D2O).
pub const KEYWAY_MATCH_MM: f64 = 0.01;
// A nut or a ring is not longer than its outside diameter.
pub const SPANNER_RING_MAX_LENGTH_DIAMETERS: f64 = 1.0;

fn keyway_tool_route(category: &str) -> Option<&'static str> {
    KEYWAY_TOOL_ROUTES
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

fn vec3_to_val(p: (f64, f64, f64)) -> Value {
    serde_json::json!([p.0, p.1, p.2])
}

fn vec3_from_val(v: Option<&Value>) -> Option<(f64, f64, f64)> {
    let arr = v?.as_array()?;
    if arr.len() != 3 {
        return None;
    }
    Some((
        val_f64(arr.first())?,
        val_f64(arr.get(1))?,
        val_f64(arr.get(2))?,
    ))
}

fn feature_face_id(row: &JsonMap<String, Value>) -> i64 {
    row.get("feature_id")
        .and_then(Value::as_str)
        .and_then(|s| s.split(':').nth(1))
        .and_then(|s| s.parse::<i64>().ok())
        .unwrap_or(0)
}

fn source_face_ids_vec(row: &JsonMap<String, Value>) -> Vec<i64> {
    row.get("source_face_ids")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(Value::as_i64).collect())
        .unwrap_or_default()
}

fn dist3(a: (f64, f64, f64), b: (f64, f64, f64)) -> f64 {
    // Python math.dist (CPython vector_norm), not sqrt(dx*dx + dy*dy + dz*dz).
    sc_py::py_dist(&[a.0, a.1, a.2], &[b.0, b.1, b.2])
}

// py: lathe_cam/milling_features.py::_dot @ c938bfbf1f0a
pub fn _dot(a: (f64, f64, f64), b: (f64, f64, f64)) -> f64 {
    a.0 * b.0 + a.1 * b.1 + a.2 * b.2
}

// py: lathe_cam/milling_features.py::_sub @ 02d6f11aae32
pub fn _sub(a: (f64, f64, f64), b: (f64, f64, f64)) -> (f64, f64, f64) {
    (a.0 - b.0, a.1 - b.1, a.2 - b.2)
}

// py: lathe_cam/milling_features.py::keyway_route @ 6fe2aff95ef6
pub fn keyway_route(openings: &[i64]) -> &'static str {
    if openings.len() == 2 {
        WIRE_EDM
    } else {
        SINKER_EDM
    }
}

// py: lathe_cam/milling_features.py::keyway_routes @ 53ecd2780e38
pub fn keyway_routes(
    rows: &[JsonMap<String, Value>],
    cutters: &[JsonMap<String, Value>],
) -> Vec<JsonMap<String, Value>> {
    let mut out = Vec::with_capacity(rows.len());
    for row in rows {
        let mut next_row = row.clone();
        if row.get("kind").and_then(Value::as_str) == Some("keyway")
            && row.get("location").and_then(Value::as_str) == Some("bore")
            && !cutters.is_empty()
        {
            let category = if row.get("route_to").and_then(Value::as_str) == Some(WIRE_EDM) {
                "keyway_broach"
            } else {
                "slotting_tool"
            };
            let width = val_f64(row.get("width_mm"));
            let length = val_f64(row.get("length_mm"));
            let tool = cutters.iter().find(|c| {
                if c.get("category").and_then(Value::as_str) != Some(category) {
                    return false;
                }
                let (Some(w), Some(cw)) = (width, val_f64(c.get("width_mm"))) else {
                    return false;
                };
                if (cw - w).abs() > KEYWAY_MATCH_MM {
                    return false;
                }
                match (val_f64(c.get("reach_mm")), length) {
                    (Some(reach), Some(len)) => reach >= len - 1e-6,
                    _ => true,
                }
            });
            if let Some(tool) = tool {
                if let Some(route) = keyway_tool_route(category) {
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

// py: lathe_cam/milling_features.py::face_vertices @ 9e2ed541f922
pub fn face_vertices(geometry: &StepGeometry, face_id: i64) -> Vec<(f64, f64, f64)> {
    let edges: BTreeMap<i64, &EdgeFeature> = geometry
        .edge_features
        .iter()
        .map(|e| (e.index, e))
        .collect();
    let mut ids = BTreeSet::new();
    if let Some(edge_ids) = geometry.face_edges.get(&face_id) {
        for eid in edge_ids {
            if let Some(edge) = edges.get(eid) {
                for &v in &edge.vertex_ids {
                    ids.insert(v);
                }
            }
        }
    }
    ids.into_iter()
        .filter_map(|v| geometry.vertex_points.get(&v).copied())
        .collect()
}

// py: lathe_cam/milling_features.py::ordered_face_boundary @ 5f6a0fe694ef
pub fn ordered_face_boundary(
    geometry: &StepGeometry,
    face_id: i64,
    tolerance_mm: f64,
) -> ScResult<JsonMap<String, Value>> {
    let shape = geometry
        .shape_ref()
        .ok_or_else(|| ScError::ValueError("geometry.shape is None".to_string()))?;
    let mut faces = TopTools_IndexedMapOfShape::new();
    topexp::MapShapes(shape, TopAbs_FACE, &mut faces)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let face_shape = faces
        .FindKey((face_id + 1) as i32)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let face = topods::Face(&face_shape).map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let outer =
        breptools::OuterWire(&face).map_err(|e| ScError::custom("OccError", e.to_string()))?;

    let mut edges_out: Vec<Value> = Vec::new();
    let mut points_out: Vec<Value> = Vec::new();
    let mut max_bound = 0.0_f64;
    let mut holes: i64 = 0;

    let mut wires = TopExp_Explorer::new(&face, TopAbs_WIRE)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    while wires.More() {
        let cur = wires
            .Current()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        if !cur.IsSame(&outer) {
            holes += 1;
        }
        wires.Next();
    }

    let mut explorer = BRepTools_WireExplorer::new(&outer, Some(&face))
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    while explorer.More() {
        let edge = explorer
            .Current()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let curve = BRepAdaptor_Curve::new(&edge)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let a = curve.FirstParameter();
        let b = curve.LastParameter();
        let kind = curve.GetType();
        let (count, bound, name, arc_meta): (
            usize,
            f64,
            &'static str,
            Option<(f64, (f64, f64, f64))>,
        ) = if kind == GeomAbs_CurveType::GeomAbs_Line {
            (1, 0.0, "line", None)
        } else if kind == GeomAbs_CurveType::GeomAbs_Circle {
            let circ = curve
                .Circle()
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            let radius = circ.Radius();
            let step = 2.0 * (1.0 - tolerance_mm / radius).clamp(-1.0, 1.0).acos();
            let count = (((b - a).abs() / step).ceil() as usize).max(1);
            let bound = radius * (1.0 - ((b - a).abs() / (count as f64) / 2.0).cos());
            let loc = circ.Location();
            (
                count,
                bound,
                "arc",
                Some((radius, (loc.X(), loc.Y(), loc.Z()))),
            )
        } else {
            let mut err_obj = JsonMap::new();
            err_obj.insert("ok".to_string(), Value::Bool(false));
            err_obj.insert(
                "reason".to_string(),
                Value::String("planar_boundary_curve_unqualified".to_string()),
            );
            err_obj.insert("inner_wire_count".to_string(), serde_json::json!(holes));
            return Ok(err_obj);
        };
        if count > 10000 {
            let mut err_obj = JsonMap::new();
            err_obj.insert("ok".to_string(), Value::Bool(false));
            err_obj.insert(
                "reason".to_string(),
                Value::String("planar_boundary_sampling_budget".to_string()),
            );
            err_obj.insert("inner_wire_count".to_string(), serde_json::json!(holes));
            return Ok(err_obj);
        }
        let mut xyz: Vec<(f64, f64, f64)> = Vec::with_capacity(count + 1);
        for i in 0..=count {
            let p = curve
                .Value(a + (b - a) * (i as f64) / (count as f64))
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            xyz.push((p.X(), p.Y(), p.Z()));
        }
        if edge.Orientation() == TopAbs_Orientation::TopAbs_REVERSED {
            xyz.reverse();
        }
        let mut item = JsonMap::new();
        item.insert("kind".to_string(), Value::String(name.to_string()));
        item.insert(
            "points".to_string(),
            Value::Array(xyz.iter().map(|&p| vec3_to_val(p)).collect()),
        );
        item.insert(
            "approximation_bound_mm".to_string(),
            serde_json::json!(bound),
        );
        if let Some((radius, center)) = arc_meta {
            item.insert("radius_mm".to_string(), serde_json::json!(radius));
            item.insert("center".to_string(), vec3_to_val(center));
        }
        if bound > max_bound {
            max_bound = bound;
        }
        edges_out.push(Value::Object(item));
        if xyz.len() > 1 {
            for &p in &xyz[..xyz.len() - 1] {
                points_out.push(vec3_to_val(p));
            }
        }
        explorer.Next();
    }

    let mut out = JsonMap::new();
    out.insert(
        "ok".to_string(),
        Value::Bool(!points_out.is_empty() && holes == 0),
    );
    out.insert("edges".to_string(), Value::Array(edges_out));
    out.insert("points".to_string(), Value::Array(points_out));
    out.insert("inner_wire_count".to_string(), serde_json::json!(holes));
    out.insert(
        "approximation_bound_mm".to_string(),
        serde_json::json!(max_bound),
    );
    Ok(out)
}

// py: lathe_cam/milling_features.py::_revolution_target @ a9852ca702c5
pub fn _revolution_target(
    geometry: &StepGeometry,
    spindle_origin: (f64, f64, f64),
    spindle_axis: (f64, f64, f64),
) -> bool {
    let has_section_target = geometry
        .runtime_cache
        .lock()
        .is_ok_and(|g| g.contains_key("section_target"));
    if !has_section_target {
        return false;
    }
    (spindle_origin.0.abs() <= 1e-12
        && spindle_origin.1.abs() <= 1e-12
        && spindle_origin.2.abs() <= 1e-12)
        && (spindle_axis.0.abs() <= 1e-12
            && spindle_axis.1.abs() <= 1e-12
            && (spindle_axis.2 - 1.0).abs() <= 1e-12)
}

/// True when two coaxial internal cylinder faces on the same line belong to separate blind holes
/// facing opposite directions (separated by solid material with a closing flat floor or conical
/// drill tip at the inner end of at least one hole), rather than seam-split or bore-interrupted
/// pieces of one through hole.
fn separated_blind_holes(
    geometry: &StepGeometry,
    faces_by_id: &BTreeMap<i64, &FaceFeature>,
    adj: &BTreeMap<i64, BTreeSet<i64>>,
    a: &FaceFeature,
    b: &FaceFeature,
    axis: (f64, f64, f64),
    origin: (f64, f64, f64),
) -> bool {
    let axial_span = |fid: i64| -> Option<(f64, f64)> {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for p in face_vertices(geometry, fid) {
            let t = _dot(_sub(p, origin), axis);
            lo = lo.min(t);
            hi = hi.max(t);
        }
        (lo.is_finite() && hi.is_finite()).then_some((lo, hi))
    };
    let (Some((a_lo, a_hi)), Some((b_lo, b_hi))) = (axial_span(a.index), axial_span(b.index))
    else {
        return false;
    };
    let (left, left_hi, right, right_lo) = if a_hi < b_lo {
        (a, a_hi, b, b_lo)
    } else if b_hi < a_lo {
        (b, b_hi, a, a_lo)
    } else {
        return false;
    };
    if right_lo - left_hi <= 1e-4 {
        return false;
    }
    let has_inner_cap = |cyl: &FaceFeature, inner_t: f64, into_gap_sign: f64| -> bool {
        let cyl_r = cyl.radius.unwrap_or(0.0);
        let Some(neighbours) = adj.get(&cyl.index) else {
            return false;
        };
        neighbours.iter().any(|nid| {
            if *nid == a.index || *nid == b.index {
                return false;
            }
            let Some(nb) = faces_by_id.get(nid) else {
                return false;
            };
            match nb.surface_type.as_str() {
                "plane" => {
                    let parallel = nb
                        .oriented_normal
                        .is_some_and(|n| _dot(n, axis).abs() > 1.0 - 1e-6);
                    if !parallel {
                        return false;
                    }
                    let t = _dot(_sub(nb.center, origin), axis);
                    if (t - inner_t).abs() > 1e-3 {
                        return false;
                    }
                    let verts = face_vertices(geometry, nb.index);
                    !verts.is_empty()
                        && verts
                            .iter()
                            .all(|&p| _line_offset(origin, axis, p) <= cyl_r + 1e-2)
                }
                "cone" => {
                    let coaxial_cone = nb
                        .axis_direction
                        .is_some_and(|d| _dot(d, axis).abs() > 1.0 - 1e-6)
                        && nb
                            .axis_origin
                            .is_some_and(|o| _line_offset(origin, axis, o) < 1e-4);
                    if !coaxial_cone {
                        return false;
                    }
                    let Some((c_lo, c_hi)) = axial_span(nb.index) else {
                        return false;
                    };
                    if into_gap_sign > 0.0 {
                        c_lo >= inner_t - 1e-3 && c_hi > inner_t + 1e-4 && c_hi <= right_lo + 1e-3
                    } else {
                        c_hi <= inner_t + 1e-3 && c_lo < inner_t - 1e-4 && c_lo >= left_hi - 1e-3
                    }
                }
                _ => false,
            }
        })
    };
    has_inner_cap(left, left_hi, 1.0) || has_inner_cap(right, right_lo, -1.0)
}

/// True when a planar face has no planar walls and every concave rising neighbour (`blends`) is a
/// coaxial internal hole wall (or concentric fillet/chamfer transition) whose axis is perpendicular
/// to the plane — i.e., a flat-bottomed blind hole floor or counterbore annular seat, never a
/// milled flat or slot.
fn is_hole_floor_or_counterbore_seat(
    f_normal: (f64, f64, f64),
    walls: &[&FaceFeature],
    blends: &BTreeSet<i64>,
    faces: &IndexMap<i64, &FaceFeature>,
) -> bool {
    if !walls.is_empty() || blends.is_empty() {
        return false;
    }
    let mut ref_axis: Option<((f64, f64, f64), (f64, f64, f64))> = None;
    let mut has_cylinder = false;
    for bid in blends {
        let Some(b) = faces.get(bid) else {
            return false;
        };
        if b.orientation != 1
            || !matches!(b.surface_type.as_str(), "cylinder" | "cone" | "torus")
        {
            return false;
        }
        let (Some(b_axis), Some(b_orig)) = (b.axis_direction, b.axis_origin) else {
            return false;
        };
        if _dot(b_axis, f_normal).abs() <= 1.0 - 1e-6 {
            return false;
        }
        if b.surface_type == "cylinder" {
            has_cylinder = true;
        }
        match ref_axis {
            None => ref_axis = Some((b_orig, b_axis)),
            Some((r_orig, r_axis)) => {
                if _dot(r_axis, b_axis).abs() <= 1.0 - 1e-6
                    || _line_offset(r_orig, r_axis, b_orig) >= 1e-4
                {
                    return false;
                }
            }
        }
    }
    has_cylinder
}

// py: lathe_cam/milling_features.py::recognize_holes @ ff3d13f68bef
pub fn recognize_holes(
    geometry: &StepGeometry,
    spindle_origin: (f64, f64, f64),
    spindle_axis: (f64, f64, f64),
) -> Vec<JsonMap<String, Value>> {
    if _revolution_target(geometry, spindle_origin, spindle_axis) {
        return Vec::new();
    }
    let faces_by_id: BTreeMap<i64, &FaceFeature> = geometry
        .face_features
        .iter()
        .map(|f| (f.index, f))
        .collect();
    let mut adj: BTreeMap<i64, BTreeSet<i64>> = BTreeMap::new();
    for &(a, b) in &geometry.face_adjacency {
        adj.entry(a).or_default().insert(b);
        adj.entry(b).or_default().insert(a);
    }
    // One hole can be several cylinder faces on one axis line: a seam split, a keyway ledge
    // (PT-002277: the M6 tap drill is 3 faces) or a cross hole through an axial bore. One row.
    // Separate blind opposing holes on the same line (closed by a flat floor or drill-point cone
    // facing solid material between them) remain distinct hole rows.
    let mut groups: Vec<Vec<&FaceFeature>> = Vec::new();
    for f in &geometry.face_features {
        if f.surface_type != "cylinder" || f.orientation != 1 {
            continue;
        }
        let (Some(radius), Some(axis), Some(origin)) = (f.radius, f.axis_direction, f.axis_origin)
        else {
            continue;
        };
        let delta = _sub(origin, spindle_origin);
        let axial = _dot(axis, spindle_axis).abs() > 1.0 - 1e-8;
        let along = _dot(delta, spindle_axis);
        let dx = delta.0 - along * spindle_axis.0;
        let dy = delta.1 - along * spindle_axis.1;
        let dz = delta.2 - along * spindle_axis.2;
        let off = (dx * dx + dy * dy + dz * dz).sqrt();
        if axial && off < 1e-6 {
            continue;
        }
        let found = groups.iter_mut().find(|g| {
            let g0 = g[0];
            let g0_r = g0.radius.unwrap_or(0.0);
            let g0_axis = g0.axis_direction.unwrap_or((0.0, 0.0, 0.0));
            let g0_origin = g0.axis_origin.unwrap_or((0.0, 0.0, 0.0));
            (g0_r - radius).abs() <= 1e-6
                && _dot(g0_axis, axis).abs() > 1.0 - 1e-8
                && _line_offset(g0_origin, g0_axis, origin) < 1e-6
                && !g.iter().any(|member| {
                    separated_blind_holes(
                        geometry,
                        &faces_by_id,
                        &adj,
                        member,
                        f,
                        g0_axis,
                        g0_origin,
                    )
                })
        });
        if let Some(group) = found {
            group.push(f);
        } else {
            groups.push(vec![f]);
        }
    }

    let mut rows = Vec::with_capacity(groups.len());
    for group in groups {
        let f = group[0];
        let axis = f.axis_direction.unwrap_or((0.0, 0.0, 0.0));
        let origin = f.axis_origin.unwrap_or((0.0, 0.0, 0.0));
        let radius = f.radius.unwrap_or(0.0);
        let mut ids: BTreeSet<i64> = group.iter().map(|g| g.index).collect();
        let axial = _dot(axis, spindle_axis).abs() > 1.0 - 1e-8;
        let mut depths: Vec<f64> = Vec::new();
        for g in &group {
            for p in face_vertices(geometry, g.index) {
                depths.push(_dot(_sub(p, origin), axis));
            }
        }
        let mut neighbours = BTreeSet::new();
        for &(a, b) in &geometry.face_adjacency {
            let a_in = ids.contains(&a);
            let b_in = ids.contains(&b);
            if a_in != b_in {
                neighbours.insert(if a_in { b } else { a });
            }
        }
        // Include closing blind-hole bottom floors (flat end disc or coaxial drill-point cone)
        // in the hole's `source_face_ids` so radial blind-hole floors skipped by
        // `is_hole_floor_or_counterbore_seat` are never left unclaimed (d2o#2329).
        if depths.len() >= 2 {
            let lo = depths.iter().copied().fold(f64::INFINITY, f64::min);
            let hi = depths.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let mut closing_caps: Vec<i64> = Vec::new();
            for &nid in &neighbours {
                let Some(nb) = faces_by_id.get(&nid) else {
                    continue;
                };
                let is_cap = match nb.surface_type.as_str() {
                    "plane" => {
                        let parallel = nb
                            .oriented_normal
                            .is_some_and(|n| _dot(n, axis).abs() > 1.0 - 1e-6);
                        let t = _dot(_sub(nb.center, origin), axis);
                        let at_end = (t - lo).abs() <= 1e-3 || (t - hi).abs() <= 1e-3;
                        let verts = face_vertices(geometry, nb.index);
                        parallel
                            && at_end
                            && !verts.is_empty()
                            && verts
                                .iter()
                                .all(|&p| _line_offset(origin, axis, p) <= radius + 1e-2)
                    }
                    "cone" => {
                        let coaxial_cone = nb
                            .axis_direction
                            .is_some_and(|d| _dot(d, axis).abs() > 1.0 - 1e-6)
                            && nb
                                .axis_origin
                                .is_some_and(|o| _line_offset(origin, axis, o) < 1e-4);
                        let verts = face_vertices(geometry, nb.index);
                        let is_bottom_point = nb.orientation == 1
                            && !verts.is_empty()
                            && verts
                                .iter()
                                .all(|&p| _line_offset(origin, axis, p) <= radius + 1e-2);
                        let is_entrance_countersink = !verts.is_empty()
                            && verts.iter().all(|&p| {
                                let r = _line_offset(origin, axis, p);
                                r >= radius - 1e-2 && r <= 2.5 * radius + 1e-2
                            })
                            && (verts
                                .iter()
                                .all(|&p| _dot(_sub(p, origin), axis) >= hi - 1e-2)
                                || verts
                                    .iter()
                                    .all(|&p| _dot(_sub(p, origin), axis) <= lo + 1e-2));
                        coaxial_cone && (is_bottom_point || is_entrance_countersink)
                    }
                    _ => false,
                };
                if is_cap {
                    closing_caps.push(nid);
                }
            }
            if !closing_caps.is_empty() {
                for cap in &closing_caps {
                    ids.insert(*cap);
                    neighbours.remove(cap);
                }
                for &(a, b) in &geometry.face_adjacency {
                    let a_in = ids.contains(&a);
                    let b_in = ids.contains(&b);
                    if a_in != b_in {
                        neighbours.insert(if a_in { b } else { a });
                    }
                }
            }
        }
        let axial_range = if depths.is_empty() {
            Value::Null
        } else {
            let lo = depths.iter().copied().fold(f64::INFINITY, f64::min);
            let hi = depths.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            serde_json::json!([lo, hi])
        };
        let mut row = JsonMap::new();
        row.insert(
            "feature_id".to_string(),
            Value::String(format!("hole:{}", f.index)),
        );
        row.insert(
            "kind".to_string(),
            Value::String(if axial { "axial_hole" } else { "radial_hole" }.to_string()),
        );
        row.insert(
            "capability".to_string(),
            Value::String("indexed_drilling".to_string()),
        );
        row.insert(
            "source_face_ids".to_string(),
            serde_json::json!(ids.into_iter().collect::<Vec<_>>()),
        );
        row.insert(
            "adjacent_faces".to_string(),
            serde_json::json!(neighbours.into_iter().collect::<Vec<_>>()),
        );
        row.insert("axis_origin".to_string(), vec3_to_val(origin));
        row.insert("axis_direction".to_string(), vec3_to_val(axis));
        row.insert("diameter_mm".to_string(), serde_json::json!(2.0 * radius));
        row.insert("axial_range_mm".to_string(), axial_range);
        row.insert(
            "recognition".to_string(),
            Value::String(
                if depths.len() >= 2 {
                    "recognized"
                } else {
                    "unresolved"
                }
                .to_string(),
            ),
        );
        row.insert(
            "access_status".to_string(),
            Value::String("requires_stock_and_fixture_check".to_string()),
        );
        row.insert(
            "termination".to_string(),
            Value::String("unresolved".to_string()),
        );
        rows.push(row);
    }
    rows
}

// py: lathe_cam/milling_features.py::_line_offset @ 88091fac677f
pub fn _line_offset(
    origin: (f64, f64, f64),
    direction: (f64, f64, f64),
    point: (f64, f64, f64),
) -> f64 {
    let v = _sub(point, origin);
    let along = _dot(v, direction);
    (_dot(v, v) - along * along).max(0.0).sqrt()
}

// py: lathe_cam/milling_features.py::recognize_nonturning @ ac2ed126264b
pub fn recognize_nonturning(
    geometry: &StepGeometry,
    spindle_origin: (f64, f64, f64),
    spindle_axis: (f64, f64, f64),
    exclude_face_ids: &BTreeSet<i64>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let teeth = if spindle_axis == (0.0, 0.0, 1.0) && spindle_origin == (0.0, 0.0, 0.0) {
        recognize_gear_teeth(geometry, exclude_face_ids)?
    } else {
        Vec::new()
    };
    let mut toothed: BTreeSet<i64> = BTreeSet::new();
    for t in &teeth {
        for fid in source_face_ids_vec(t) {
            toothed.insert(fid);
        }
    }
    let mut combined_excluded = exclude_face_ids.clone();
    combined_excluded.extend(toothed.iter().copied());
    let mills =
        recognize_flats_slots_pockets(geometry, spindle_axis, spindle_origin, &combined_excluded)?;
    let mut owned = toothed;
    for m in &mills {
        for fid in source_face_ids_vec(m) {
            owned.insert(fid);
        }
    }
    let mut holes: Vec<JsonMap<String, Value>> =
        recognize_holes(geometry, spindle_origin, spindle_axis)
            .into_iter()
            .filter(|h| {
                let fids = source_face_ids_vec(h);
                !fids.iter().all(|fid| owned.contains(fid))
            })
            .collect();
    holes.extend(mills);
    holes.extend(teeth);
    Ok(holes)
}

// py: lathe_cam/milling_features.py::recognize_flats_slots_pockets @ dc0eaf32677a
pub fn recognize_flats_slots_pockets(
    geometry: &StepGeometry,
    spindle_axis: (f64, f64, f64),
    spindle_origin: (f64, f64, f64),
    exclude_face_ids: &BTreeSet<i64>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    if _revolution_target(geometry, spindle_origin, spindle_axis) {
        return Ok(Vec::new());
    }
    let faces: IndexMap<i64, &FaceFeature> = geometry
        .face_features
        .iter()
        .map(|f| (f.index, f))
        .collect();
    let mut excluded = exclude_face_ids.clone();
    // A helical closure is part of its modeled thread, never a milling pocket.
    let helices = detect_modeled_threads(geometry, false)?;
    for fid in thread_termination_faces(geometry, &helices) {
        excluded.insert(fid);
    }
    for group in crate::thread_extraction::_groups(&helices) {
        for fid in d2cnc_classifier::threaded_turning::modeled_thread_group_bspline_faces(
            geometry, &group,
        ) {
            excluded.insert(fid);
        }
    }
    for edge in &helices {
        if let Some(arr) = edge.get("face_ids").and_then(Value::as_array) {
            for v in arr {
                if let Some(fid) = v.as_i64() {
                    if faces.get(&fid).is_some_and(|f| f.surface_type == "bspline") {
                        excluded.insert(fid);
                    }
                }
            }
        }
    }

    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    let mut visited = excluded.clone();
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

    let axial = |p: (f64, f64, f64)| -> f64 { _dot(_sub(p, spindle_origin), spindle_axis) };
    let radial = |p: (f64, f64, f64)| -> (f64, f64, f64) {
        let v = _sub(p, spindle_origin);
        let d = _dot(v, spindle_axis);
        (
            v.0 - d * spindle_axis.0,
            v.1 - d * spindle_axis.1,
            v.2 - d * spindle_axis.2,
        )
    };
    let coaxial = |f: &FaceFeature| -> bool {
        let (Some(axis_dir), Some(axis_orig)) = (f.axis_direction, f.axis_origin) else {
            return false;
        };
        let rad = radial(axis_orig);
        _dot(axis_dir, spindle_axis).abs() > 1.0 - 1e-8 && _dot(rad, rad).sqrt() < 1e-6
    };

    let mut zs: Vec<f64> = geometry.vertex_points.values().map(|&p| axial(p)).collect();
    // Analytic curves can reach beyond their seam vertices. Use the solid
    // bounds for a coordinate spindle axis, including the canonical Z frame.
    let sa = [spindle_axis.0, spindle_axis.1, spindle_axis.2];
    let so = [spindle_origin.0, spindle_origin.1, spindle_origin.2];
    let coordinate = sa.iter().position(|&v| v.abs() > 1.0 - 1e-8);
    if let (Some(coord), Some(bmin), Some(bmax)) =
        (coordinate, geometry.bounds_min, geometry.bounds_max)
    {
        let bmin_a = [bmin.0, bmin.1, bmin.2];
        let bmax_a = [bmax.0, bmax.1, bmax.2];
        zs = vec![
            (bmin_a[coord] - so[coord]) * sa[coord],
            (bmax_a[coord] - so[coord]) * sa[coord],
        ];
    }
    let z_min = zs.iter().copied().fold(f64::INFINITY, f64::min);
    let z_max = zs.iter().copied().fold(f64::NEG_INFINITY, f64::max);

    let rises_from_floor = |fid: i64, floor: &FaceFeature| -> bool {
        let Some(floor_n) = floor.oriented_normal else {
            return false;
        };
        let heights: Vec<f64> = face_vertices(geometry, fid)
            .into_iter()
            .map(|p| _dot(floor_n, _sub(p, floor.center)))
            .collect();
        if heights.is_empty() {
            return false;
        }
        let lo = heights.iter().copied().fold(f64::INFINITY, f64::min);
        let hi = heights.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        lo >= -1e-6 && hi > 1e-7
    };

    let edges_map: BTreeMap<i64, &EdgeFeature> = geometry
        .edge_features
        .iter()
        .map(|e| (e.index, e))
        .collect();

    let turning_end = |f: &FaceFeature| -> bool {
        let Some(n) = f.oriented_normal else {
            return false;
        };
        if _dot(n, spindle_axis).abs() < 1.0 - 1e-8 {
            return false;
        }
        let z = axial(f.center);
        if !zs.is_empty() && ((z - z_min).abs() < 1e-6 || (z - z_max).abs() < 1e-6) {
            return true;
        }
        // Complete circular wires establish an annular shoulder. A recess has
        // non-circular walls or interrupted bore/OD circles instead.
        let boundary_edges: Vec<&EdgeFeature> = geometry
            .face_edges
            .get(&f.index)
            .map(|ids| {
                ids.iter()
                    .filter_map(|eid| edges_map.get(eid).copied())
                    .collect()
            })
            .unwrap_or_default();
        !boundary_edges.is_empty()
            && boundary_edges.iter().all(|e| {
                let rad = radial(e.center);
                e.curve_type == "circle"
                    && _dot(rad, rad).sqrt() < 1e-6
                    && e.radius
                        .is_some_and(|r| (e.length - 2.0 * PI * r).abs() < 1e-5)
            })
    };

    let keyways = _bore_keyways(
        geometry,
        &faces,
        &adjacent,
        &excluded,
        spindle_axis,
        &axial,
        &radial,
        &coaxial,
    )?;
    for k in &keyways {
        for fid in source_face_ids_vec(k) {
            excluded.insert(fid);
            visited.insert(fid);
        }
    }

    let mut turning_shoulders: BTreeSet<i64> = BTreeSet::new();
    for &f in faces.values() {
        if f.surface_type != "plane" || excluded.contains(&f.index) {
            continue;
        }
        let Some(f_normal) = f.oriented_normal else {
            continue;
        };
        if _dot(f_normal, spindle_axis).abs() <= 1.0 - 1e-8 {
            continue;
        }
        let mut outer_circle_lengths: BTreeMap<i64, (f64, f64)> = BTreeMap::new();
        for eid in geometry.face_edges.get(&f.index).into_iter().flatten() {
            let Some(e) = edges_map.get(eid).copied() else {
                continue;
            };
            if e.curve_type != "circle" {
                continue;
            }
            let Some(r) = e.radius else {
                continue;
            };
            for &fid in &e.face_ids {
                if fid == f.index {
                    continue;
                }
                if let Some(n) = faces.get(&fid) {
                    if (n.surface_type == "cylinder" || n.surface_type == "cone")
                        && n.orientation == 0
                        && coaxial(n)
                        && !rises_from_floor(fid, f)
                    {
                        let r_key = (r * 10_000.0).round() as i64;
                        let entry = outer_circle_lengths.entry(r_key).or_insert((r, 0.0));
                        entry.0 = entry.0.max(r);
                        entry.1 += e.length;
                    }
                }
            }
        }
        let full_outer_circle_r = outer_circle_lengths
            .values()
            .filter_map(|&(r, total_len)| {
                if (total_len - 2.0 * PI * r).abs() < 1e-3 {
                    Some(r)
                } else {
                    None
                }
            })
            .fold(None::<f64>, |acc, r| Some(acc.map_or(r, |m| m.max(r))));
        let Some(r_outer) = full_outer_circle_r else {
            continue;
        };
        let max_r_of = |fid: i64| -> Option<f64> {
            face_vertices(geometry, fid)
                .into_iter()
                .map(|p| {
                    let rad = radial(p);
                    _dot(rad, rad).sqrt()
                })
                .fold(None::<f64>, |acc, r| Some(acc.map_or(r, |m| m.max(r))))
        };
        let face_max_r = max_r_of(f.index).unwrap_or(r_outer);
        if (face_max_r - r_outer).abs() >= 1e-4 {
            continue;
        }
        let adj_ids = adjacent.get(&f.index);
        let has_rising_smaller_od = adj_ids.into_iter().flatten().any(|&fid| {
            faces.get(&fid).is_some_and(|n| {
                n.surface_type == "cylinder"
                    && n.orientation == 0
                    && coaxial(n)
                    && n.radius.is_some_and(|r| r < r_outer - 1e-4)
                    && rises_from_floor(fid, f)
            })
        });
        if !has_rising_smaller_od {
            continue;
        }
        let radial_floors: Vec<&FaceFeature> = adj_ids
            .into_iter()
            .flatten()
            .filter_map(|fid| faces.get(fid).copied())
            .filter(|rf| {
                rf.surface_type == "plane"
                    && rf.oriented_normal.is_some_and(|rn| _dot(rn, spindle_axis).abs() < 1e-6)
                    && rises_from_floor(rf.index, f)
                    && max_r_of(rf.index).is_some_and(|r| r < r_outer - 1e-4)
            })
            .collect();
        if radial_floors.is_empty() {
            continue;
        }
        let rising_planar_walls: Vec<&FaceFeature> = adj_ids
            .into_iter()
            .flatten()
            .filter_map(|fid| faces.get(fid).copied())
            .filter(|n| {
                n.surface_type == "plane"
                    && !excluded.contains(&n.index)
                    && n.oriented_normal.is_some_and(|nn| {
                        _dot(nn, f_normal).abs() < 1e-6
                            && _dot(nn, _sub(n.center, f.center)) < -1e-7
                    })
                    && rises_from_floor(n.index, f)
            })
            .collect();
        let all_walls_radial_recess = !rising_planar_walls.is_empty()
            && rising_planar_walls.iter().all(|w| {
                max_r_of(w.index).is_some_and(|r| r < r_outer - 1e-4)
                    && radial_floors.iter().any(|rf| {
                        adjacent
                            .get(&w.index)
                            .is_some_and(|s| s.contains(&rf.index))
                            && rises_from_floor(w.index, rf)
                    })
            });
        if all_walls_radial_recess {
            turning_shoulders.insert(f.index);
        }
    }

    for &f in faces.values() {
        if visited.contains(&f.index)
            || turning_shoulders.contains(&f.index)
            || f.surface_type != "plane"
        {
            continue;
        }
        let Some(f_normal) = f.oriented_normal else {
            continue;
        };
        if turning_end(f) {
            continue;
        }
        let mut group = BTreeSet::new();
        group.insert(f.index);
        let mut pending = vec![f.index];
        while let Some(cur) = pending.pop() {
            if let Some(adj) = adjacent.get(&cur) {
                for &fid in adj {
                    if group.contains(&fid) || excluded.contains(&fid) {
                        continue;
                    }
                    let n = faces[&fid];
                    if n.surface_type == "plane"
                        && n.oriented_normal.is_some_and(|nn| {
                            _dot(nn, f_normal) > 1.0 - 1e-10
                                && _dot(f_normal, _sub(n.center, f.center)).abs() < 1e-7
                        })
                    {
                        group.insert(fid);
                        pending.push(fid);
                    }
                }
            }
        }
        for &fid in &group {
            visited.insert(fid);
        }

        let boundary = if group.len() == 1 {
            ordered_face_boundary(geometry, f.index, 1e-4)?
        } else {
            // Recognition joins only connected coplanar faces. Execution and
            // verification still consume the unchanged original STEP solid.
            let shape = geometry
                .shape_ref()
                .ok_or_else(|| ScError::ValueError("geometry.shape is None".to_string()))?;
            let mut mapped = TopTools_IndexedMapOfShape::new();
            topexp::MapShapes(shape, TopAbs_FACE, &mut mapped)
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            let mut merged: Option<TopoDS_Shape> = None;
            for &fid in &group {
                let s = mapped
                    .FindKey((fid + 1) as i32)
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?;
                merged = match merged {
                    None => Some(s),
                    Some(prev) => {
                        let mut fuse = BRepAlgoAPI_Fuse::new(&prev, &s)
                            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
                        Some(
                            fuse.Shape()
                                .map_err(|e| ScError::custom("OccError", e.to_string()))?,
                        )
                    }
                };
            }
            let merged = merged.unwrap();
            let mut unify = ShapeUpgrade_UnifySameDomain::new(&merged, true, true, false)
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            unify
                .Build()
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            let merged = unify
                .Shape()
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            let mut unified = TopTools_IndexedMapOfShape::new();
            topexp::MapShapes(&merged, TopAbs_FACE, &mut unified)
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            if unified.Size() == 1 {
                let mut tmp = StepGeometry::new(PathBuf::new(), String::new());
                tmp.set_shape(merged);
                ordered_face_boundary(&tmp, 0, 1e-4)?
            } else {
                let mut err_obj = JsonMap::new();
                err_obj.insert("ok".to_string(), Value::Bool(false));
                err_obj.insert(
                    "reason".to_string(),
                    Value::String("coplanar_floor_union_unresolved".to_string()),
                );
                err_obj
            }
        };

        let vertices_val = match boundary.get("points") {
            Some(v) => v.clone(),
            None => Value::Array(
                face_vertices(geometry, f.index)
                    .into_iter()
                    .map(vec3_to_val)
                    .collect(),
            ),
        };

        let mut neighbour_ids = BTreeSet::new();
        for &fid in &group {
            if let Some(adj) = adjacent.get(&fid) {
                for &n in adj {
                    if !group.contains(&n) && !excluded.contains(&n) {
                        neighbour_ids.insert(n);
                    }
                }
            }
        }
        let neighbours: Vec<&FaceFeature> = neighbour_ids.iter().map(|fid| faces[fid]).collect();

        // Cross the concave blends between the floor and its planar walls.
        let mut blends: BTreeSet<i64> = BTreeSet::new();
        let mut blend_pending: Vec<i64> = neighbour_ids.iter().copied().collect();
        while let Some(fid) = blend_pending.pop() {
            let n = faces[&fid];
            if blends.contains(&fid)
                || group.contains(&fid)
                || n.surface_type == "plane"
                || coaxial(n)
            {
                continue;
            }
            if n.orientation != 1 {
                continue;
            }
            if !rises_from_floor(fid, f) {
                continue;
            }
            blends.insert(fid);
            if let Some(adj) = adjacent.get(&fid) {
                for &nxt in adj {
                    if !group.contains(&nxt) && !blends.contains(&nxt) && !excluded.contains(&nxt) {
                        blend_pending.push(nxt);
                    }
                }
            }
        }

        let wall_ids: BTreeSet<i64> = if !blends.is_empty() {
            let mut s = neighbour_ids.clone();
            for &fid in &blends {
                if let Some(adj) = adjacent.get(&fid) {
                    s.extend(adj.iter().copied());
                }
            }
            s.into_iter()
                .filter(|fid| !excluded.contains(fid))
                .collect()
        } else {
            neighbour_ids.clone()
        };

        let walls: Vec<&FaceFeature> = wall_ids
            .iter()
            .filter(|fid| {
                !group.contains(fid)
                    && !blends.contains(fid)
                    && !excluded.contains(fid)
                    && !turning_shoulders.contains(fid)
            })
            .map(|fid| faces[fid])
            .filter(|n| {
                n.surface_type == "plane"
                    && n.oriented_normal.is_some_and(|nn| {
                        _dot(nn, f_normal).abs() < 1e-6
                            && _dot(nn, _sub(n.center, f.center)) < -1e-7
                    })
                    && rises_from_floor(n.index, f)
            })
            .collect();

        let mut kind = if walls.len() >= 3 {
            "pocket_floor"
        } else if walls.len() == 2 {
            "slot_floor"
        } else {
            "flat"
        };
        let is_axial = _dot(f_normal, spindle_axis).abs() > 1.0 - 1e-8;
        let size = if !is_axial {
            _flat_size(
                geometry,
                &faces,
                &group,
                f,
                &neighbour_ids,
                spindle_axis,
                spindle_origin,
                &coaxial,
            )
        } else {
            None
        };

        // Shoulders across the axis and no side walls: a flat that ends at a step (a tang, a drive flat).
        // A recess deeper than it is long between its end walls stays a slot across the part.
        let mut shoulders = BTreeSet::new();
        if let Some(ref sz) = size {
            let depth_mm = val_f64(sz.get("depth_mm"));
            let length_mm = val_f64(sz.get("length_mm"));
            if !walls.is_empty()
                && walls.len() <= 2
                && blends.is_empty()
                && depth_mm.is_some()
                && length_mm.is_some_and(|l| depth_mm.unwrap() < l)
                && walls.iter().all(|n| {
                    n.oriented_normal
                        .is_some_and(|nn| _dot(nn, spindle_axis).abs() > 1.0 - 1e-6)
                })
            {
                kind = "flat";
                shoulders = walls.iter().map(|n| n.index).collect();
            }
        }

        // Only extreme planes and full annuli can be skipped before the wall
        // test. OD contact does not make a recessed end slot a turning shoulder.
        if is_axial && walls.is_empty() && blends.is_empty() {
            continue;
        }
        // Flat-bottomed off-axis blind hole floors and counterbore annular seats have no planar
        // walls and only coaxial internal hole wall(s) rising from them. They belong to their hole
        // feature (recognize_holes), never as separate "flats" or "slots" (PT-012494).
        if is_hole_floor_or_counterbore_seat(f_normal, &walls, &blends, &faces) {
            continue;
        }
        if kind == "flat" && walls.len() + blends.len() >= 3 {
            kind = "pocket_floor";
        }
        let touches_od = neighbour_ids
            .iter()
            .any(|fid| coaxial(faces[fid]) && faces[fid].orientation == 0);
        if is_axial && walls.len() + blends.len() >= 2 && (touches_od || kind == "flat") {
            kind = "slot_floor";
        }

        let mut source = group.clone();
        if kind != "flat" {
            for n in &walls {
                source.insert(n.index);
            }
            for &b in &blends {
                source.insert(b);
            }
            // Annular milled pockets / face O-ring grooves on a side flat contain an inner
            // raised island whose convex curved walls (and connecting planar walls) rise
            // strictly from the pocket floor up to (never above) the outer pocket rim.
            // Claim those strictly-recessed island walls so the pocket handoff is complete
            // without ever swallowing proud radial bosses (d2o#2329).
            let outer_max_h = walls
                .iter()
                .map(|n| n.index)
                .chain(blends.iter().copied())
                .flat_map(|fid| face_vertices(geometry, fid))
                .map(|p| _dot(f_normal, _sub(p, f.center)))
                .fold(0.0_f64, f64::max);
            if outer_max_h > 1e-6 {
                let within_rim = |fid: i64| -> bool {
                    let verts = face_vertices(geometry, fid);
                    !verts.is_empty()
                        && verts
                            .iter()
                            .all(|&p| _dot(f_normal, _sub(p, f.center)) <= outer_max_h + 1e-4)
                };
                let mut island_curved: BTreeSet<i64> = BTreeSet::new();
                for &fid in &neighbour_ids {
                    if source.contains(&fid) || excluded.contains(&fid) {
                        continue;
                    }
                    let n = faces[&fid];
                    if n.surface_type != "plane"
                        && n.orientation == 0
                        && !coaxial(n)
                        && n.axis_direction
                            .is_some_and(|ax| _dot(ax, f_normal).abs() > 1.0 - 1e-6)
                        && rises_from_floor(fid, f)
                        && within_rim(fid)
                    {
                        island_curved.insert(fid);
                    }
                }
                if !island_curved.is_empty() {
                    for &cid in &island_curved {
                        source.insert(cid);
                    }
                    // Also claim straight planar island walls rising from the floor and
                    // adjacent to the convex curved island walls (e.g. stadium O-ring gland).
                    let mut island_adj: BTreeSet<i64> = BTreeSet::new();
                    for &cid in &island_curved {
                        if let Some(adj) = adjacent.get(&cid) {
                            island_adj.extend(adj.iter().copied());
                        }
                    }
                    for &fid in &neighbour_ids {
                        if source.contains(&fid)
                            || excluded.contains(&fid)
                            || !island_adj.contains(&fid)
                        {
                            continue;
                        }
                        let n = faces[&fid];
                        if n.surface_type == "plane"
                            && n.oriented_normal
                                .is_some_and(|nn| _dot(nn, f_normal).abs() < 1e-6)
                            && rises_from_floor(fid, f)
                            && within_rim(fid)
                        {
                            source.insert(fid);
                        }
                    }
                }
            }
        } else {
            for &sh in &shoulders {
                source.insert(sh);
            }
        }

        // Closed end pockets need a wall on every boundary edge. An end slot
        // can instead terminate on the OD, with two walls and an open boundary.
        if is_axial && kind == "pocket_floor" {
            let mut floor_edges = BTreeSet::new();
            for &fid in &group {
                if let Some(eids) = geometry.face_edges.get(&fid) {
                    floor_edges.extend(eids.iter().copied());
                }
            }
            let open_edge = floor_edges.iter().any(|eid| {
                let Some(e) = edges_map.get(eid) else {
                    return false;
                };
                let other: BTreeSet<i64> = e
                    .face_ids
                    .iter()
                    .copied()
                    .filter(|fid| !group.contains(fid) && !excluded.contains(fid))
                    .collect();
                !other.is_empty() && other.is_disjoint(&source)
            });
            if open_edge {
                continue;
            }
        }

        let mut route = "cnc_milling";
        let mut openings: Vec<i64> = Vec::new();
        if (kind == "slot_floor" || kind == "pocket_floor")
            && _dot(f_normal, spindle_axis).abs() < 1e-6
        {
            let mut bore_ids = BTreeSet::new();
            for &fid in &source {
                if let Some(adj) = adjacent.get(&fid) {
                    for &n in adj {
                        if !source.contains(&n) && !excluded.contains(&n) {
                            bore_ids.insert(n);
                        }
                    }
                }
            }
            for bid in bore_ids {
                let bore = faces[&bid];
                if bore.surface_type != "cylinder" || bore.orientation != 1 || !coaxial(bore) {
                    continue;
                }
                let Some(bore_r) = bore.radius else {
                    continue;
                };
                let verts: Vec<(f64, f64, f64)> = source
                    .iter()
                    .flat_map(|&fid| face_vertices(geometry, fid))
                    .collect();
                let bore_verts = face_vertices(geometry, bid);
                if verts.is_empty()
                    || bore_verts.is_empty()
                    || _dot(f_normal, radial(f.center)) >= -1e-7
                {
                    continue;
                }
                let min_r = verts
                    .iter()
                    .map(|&p| {
                        let rad = radial(p);
                        _dot(rad, rad).sqrt()
                    })
                    .fold(f64::INFINITY, f64::min);
                if min_r < bore_r - 1e-5 {
                    continue;
                }
                let floor_z: Vec<f64> = group
                    .iter()
                    .flat_map(|&fid| face_vertices(geometry, fid))
                    .map(axial)
                    .collect();
                let bore_z: Vec<f64> = bore_verts.into_iter().map(axial).collect();
                if floor_z.is_empty() || bore_z.is_empty() {
                    continue;
                }
                let fz_lo = floor_z.iter().copied().fold(f64::INFINITY, f64::min);
                let fz_hi = floor_z.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                let bz_lo = bore_z.iter().copied().fold(f64::INFINITY, f64::min);
                let bz_hi = bore_z.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                let mut found_openings = Vec::new();
                if (fz_lo - bz_lo).abs() < 1e-5 {
                    found_openings.push(-1);
                }
                if (fz_hi - bz_hi).abs() < 1e-5 {
                    found_openings.push(1);
                }
                if !found_openings.is_empty() {
                    openings = found_openings;
                    kind = "keyway";
                    route = keyway_route(&openings);
                    break;
                }
            }
        }

        let mut row = JsonMap::new();
        row.insert(
            "feature_id".to_string(),
            Value::String(format!("mill:{}", f.index)),
        );
        row.insert("kind".to_string(), Value::String(kind.to_string()));
        row.insert(
            "capability".to_string(),
            Value::String("milling_2_5d".to_string()),
        );
        row.insert(
            "source_face_ids".to_string(),
            serde_json::json!(source.into_iter().collect::<Vec<_>>()),
        );
        row.insert(
            "adjacent_faces".to_string(),
            serde_json::json!(neighbours.iter().map(|n| n.index).collect::<Vec<_>>()),
        );
        row.insert("route_to".to_string(), Value::String(route.to_string()));
        row.insert("normal".to_string(), vec3_to_val(f_normal));
        row.insert("origin".to_string(), vec3_to_val(f.center));
        row.insert("boundary_vertices".to_string(), vertices_val);
        row.insert(
            "recognition".to_string(),
            Value::String("candidate".to_string()),
        );
        row.insert(
            "boundary_order".to_string(),
            Value::String("topological_face_wire".to_string()),
        );
        row.insert("boundary".to_string(), Value::Object(boundary));
        row.insert(
            "access_status".to_string(),
            Value::String("requires_stock_and_fixture_check".to_string()),
        );
        row.insert("openings".to_string(), serde_json::json!(openings));
        if route != "cnc_milling" {
            row.insert("location".to_string(), Value::String("bore".to_string()));
        }
        if kind == "flat" {
            if let Some(sz) = size {
                for (k, v) in sz {
                    row.insert(k, v);
                }
            }
        }
        rows.push(row);
    }

    // A wall can also pass the floor test. Prefer the floor which owns the
    // complete recess, then suppress candidates whose floor it already owns.
    // For equal face sets, an end recess uses its axial floor, not a side wall.
    let sorted_rows = py_sorted_by_key(
        rows,
        |r| {
            let is_bore = r.get("location").and_then(Value::as_str) == Some("bore");
            let count = source_face_ids_vec(r).len();
            let k = r.get("kind").and_then(Value::as_str).unwrap_or("");
            let is_end_recess = (k == "slot_floor" || k == "pocket_floor")
                && vec3_from_val(r.get("normal"))
                    .is_some_and(|n| _dot(n, spindle_axis).abs() > 1.0 - 1e-8);
            (is_bore, count, is_end_recess)
        },
        true,
    );
    let mut owned = BTreeSet::new();
    let mut selected = Vec::new();
    for row in sorted_rows {
        let floor = feature_face_id(&row);
        if owned.contains(&floor) {
            continue;
        }
        for fid in source_face_ids_vec(&row) {
            owned.insert(fid);
        }
        selected.push(row);
    }

    for row in &mut selected {
        _name_outside_slot(geometry, &faces, row, spindle_axis, spindle_origin);
        _rectangular_pocket_size(geometry, &faces, row);
        _hex_socket_size(geometry, &faces, row);
    }
    let mut selected = _flat_shoulders(selected, &adjacent, spindle_axis, spindle_origin);
    _across_flats(&mut selected, spindle_axis);
    _spanner_slots(
        geometry,
        &faces,
        &mut selected,
        spindle_axis,
        spindle_origin,
        &coaxial,
    );

    selected.extend(keyways);
    Ok(py_sorted_by_key(selected, |r| feature_face_id(r), false))
}

// py: lathe_cam/milling_features.py::_name_outside_slot @ 8987eec52c31
pub fn _name_outside_slot(
    geometry: &StepGeometry,
    faces: &IndexMap<i64, &FaceFeature>,
    row: &mut JsonMap<String, Value>,
    spindle_axis: (f64, f64, f64),
    spindle_origin: (f64, f64, f64),
) {
    if row.get("kind").and_then(Value::as_str) != Some("pocket_floor") {
        return;
    }
    let Some(row_normal) = vec3_from_val(row.get("normal")) else {
        return;
    };
    if _dot(row_normal, spindle_axis).abs() > 1e-6 {
        return;
    }
    if _rounded_keyway_size(geometry, faces, row, spindle_axis, spindle_origin) {
        return;
    }
    let floor_id = feature_face_id(row);
    let Some(&floor) = faces.get(&floor_id) else {
        return;
    };
    let walls: Vec<&FaceFeature> = source_face_ids_vec(row)
        .into_iter()
        .filter(|&fid| fid != floor.index)
        .filter_map(|fid| faces.get(&fid).copied())
        .collect();
    if walls
        .iter()
        .any(|w| w.surface_type != "plane" || w.oriented_normal.is_none())
    {
        return;
    }
    let sides: Vec<&FaceFeature> = walls
        .iter()
        .copied()
        .filter(|w| _dot(w.oriented_normal.unwrap(), spindle_axis).abs() < 1e-6)
        .collect();
    let ends: Vec<&FaceFeature> = walls
        .iter()
        .copied()
        .filter(|w| _dot(w.oriented_normal.unwrap(), spindle_axis).abs() > 1.0 - 1e-6)
        .collect();
    if sides.len() != 2
        || ends.len() + sides.len() != walls.len()
        || (ends.len() != 1 && ends.len() != 2)
    {
        return;
    }
    if _dot(
        sides[0].oriented_normal.unwrap(),
        sides[1].oriented_normal.unwrap(),
    ) > -1.0 + 1e-6
    {
        return;
    }
    let centre = _sub(floor.center, spindle_origin);
    if _dot(row_normal, centre) <= 0.0 {
        return;
    }
    let width = _dot(
        sides[0].oriented_normal.unwrap(),
        _sub(sides[1].center, sides[0].center),
    )
    .abs();
    let zs: Vec<f64> = face_vertices(geometry, floor.index)
        .into_iter()
        .map(|p| _dot(_sub(p, spindle_origin), spindle_axis))
        .collect();
    let mut tops: Vec<f64> = Vec::new();
    for w in &sides {
        for p in face_vertices(geometry, w.index) {
            let v = _sub(p, spindle_origin);
            let d = _dot(v, spindle_axis);
            tops.push((_dot(v, v) - d * d).max(0.0).sqrt());
        }
    }
    if zs.is_empty() || tops.is_empty() {
        return;
    }
    let z_lo = zs.iter().copied().fold(f64::INFINITY, f64::min);
    let z_hi = zs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let top_max = tops.iter().copied().fold(f64::NEG_INFINITY, f64::max);

    row.insert(
        "kind".to_string(),
        Value::String(
            if ends.len() == 2 {
                "keyway"
            } else {
                "slot_floor"
            }
            .to_string(),
        ),
    );
    row.insert(
        "width_mm".to_string(),
        serde_json::json!(py_round(width, 6)),
    );
    if ends.len() == 2 {
        row.insert("location".to_string(), Value::String("outside".to_string()));
    }
    row.insert(
        "length_mm".to_string(),
        serde_json::json!(py_round(z_hi - z_lo, 6)),
    );
    row.insert(
        "depth_mm".to_string(),
        serde_json::json!(py_round(top_max - _dot(row_normal, centre).abs(), 6)),
    );
    row.insert("z0_mm".to_string(), serde_json::json!(py_round(z_lo, 6)));
    row.insert("z1_mm".to_string(), serde_json::json!(py_round(z_hi, 6)));
}

// py: lathe_cam/milling_features.py::_rounded_keyway_size @ f5043d2fa811
pub fn _rounded_keyway_size(
    geometry: &StepGeometry,
    faces: &IndexMap<i64, &FaceFeature>,
    row: &mut JsonMap<String, Value>,
    axis: (f64, f64, f64),
    origin: (f64, f64, f64),
) -> bool {
    let Some(row_normal) = vec3_from_val(row.get("normal")) else {
        return false;
    };
    let floor_id = feature_face_id(row);
    let Some(&floor) = faces.get(&floor_id) else {
        return false;
    };
    let source_ids = source_face_ids_vec(row);
    // The imported cut can retain tiny transverse seam faces at the rounded ends.
    // Keep them in source_face_ids; they do not replace the two plane walls.
    let walls: Vec<&FaceFeature> = source_ids
        .iter()
        .filter(|&&i| i != floor.index)
        .filter_map(|i| faces.get(i).copied())
        .filter(|f| {
            !(f.surface_type == "plane"
                && f.oriented_normal
                    .is_some_and(|n| _dot(n, axis).abs() > 1.0 - 1e-7)
                && f.area < floor.area * 1e-4)
        })
        .collect();
    let ends: Vec<&FaceFeature> = walls
        .iter()
        .copied()
        .filter(|f| {
            f.surface_type == "cylinder"
                && f.orientation == 1
                && f.axis_direction
                    .is_some_and(|d| _dot(d, row_normal).abs() > 1.0 - 1e-7)
        })
        .collect();
    let sides: Vec<&FaceFeature> = walls
        .iter()
        .copied()
        .filter(|f| {
            f.surface_type == "plane"
                && f.oriented_normal
                    .is_some_and(|n| _dot(n, axis).abs() < 1e-7)
        })
        .collect();
    if ends.len() != 2 || sides.len() != 2 || ends.len() + sides.len() != walls.len() {
        return false;
    }
    if _dot(
        sides[0].oriented_normal.unwrap(),
        sides[1].oriented_normal.unwrap(),
    ) > -1.0 + 1e-7
    {
        return false;
    }
    let width = _dot(
        sides[0].oriented_normal.unwrap(),
        _sub(sides[1].center, sides[0].center),
    )
    .abs();
    if ends.iter().any(|f| {
        !f.radius
            .is_some_and(|r| r != 0.0 && (2.0 * r - width).abs() <= 1e-5)
    }) {
        return false;
    }
    if _dot(row_normal, _sub(floor.center, origin)) <= 0.0 {
        return false;
    }
    let owned: BTreeSet<i64> = source_ids.into_iter().collect();
    let mut neighbors = BTreeSet::new();
    for &(a, b) in &geometry.face_adjacency {
        let a_in = owned.contains(&a);
        let b_in = owned.contains(&b);
        if a_in != b_in {
            neighbors.insert(if a_in { b } else { a });
        }
    }
    let spindle = AxisCandidate {
        label: String::new(),
        score: 0.0,
        origin: Some(origin),
        direction: Some(axis),
    };
    let cylinders: Vec<&FaceFeature> = neighbors
        .into_iter()
        .filter_map(|i| faces.get(&i).copied())
        .filter(|f| {
            f.surface_type == "cylinder"
                && f.orientation == 0
                && _same_axis(
                    &spindle,
                    &AxisCandidate {
                        label: String::new(),
                        score: 0.0,
                        origin: f.axis_origin,
                        direction: f.axis_direction,
                    },
                    1e-5,
                )
        })
        .collect();
    if cylinders.is_empty() {
        return false;
    }
    let mut c_min = f64::INFINITY;
    let mut c_max = f64::NEG_INFINITY;
    for c in &cylinders {
        let Some(r) = c.radius else {
            return false;
        };
        c_min = c_min.min(r);
        c_max = c_max.max(r);
    }
    if c_max - c_min > 1e-5 {
        return false;
    }
    let Some((low, high)) = boundary_interval(geometry, axis, Some(floor)) else {
        return false;
    };
    let base = _dot(origin, axis);
    let depth = cylinders[0].radius.unwrap() - _dot(row_normal, _sub(floor.center, origin));
    if depth <= 0.0 {
        return false;
    }
    row.insert("kind".to_string(), Value::String("keyway".to_string()));
    row.insert("location".to_string(), Value::String("outside".to_string()));
    row.insert(
        "width_mm".to_string(),
        serde_json::json!(py_round(width, 6)),
    );
    row.insert(
        "length_mm".to_string(),
        serde_json::json!(py_round(high - low, 6)),
    );
    row.insert(
        "depth_mm".to_string(),
        serde_json::json!(py_round(depth, 6)),
    );
    row.insert(
        "z0_mm".to_string(),
        serde_json::json!(py_round(low - base, 6)),
    );
    row.insert(
        "z1_mm".to_string(),
        serde_json::json!(py_round(high - base, 6)),
    );
    true
}

// py: lathe_cam/milling_features.py::_bore_keyways @ 0ddb0e209716
#[allow(clippy::too_many_arguments)]
pub fn _bore_keyways(
    geometry: &StepGeometry,
    faces: &IndexMap<i64, &FaceFeature>,
    adjacent: &BTreeMap<i64, BTreeSet<i64>>,
    excluded: &BTreeSet<i64>,
    axis: (f64, f64, f64),
    axial: &dyn Fn((f64, f64, f64)) -> f64,
    radial: &dyn Fn((f64, f64, f64)) -> (f64, f64, f64),
    coaxial: &dyn Fn(&FaceFeature) -> bool,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let mut rows = Vec::new();
    let mut used: BTreeSet<i64> = BTreeSet::new();
    for &floor in faces.values() {
        if excluded.contains(&floor.index)
            || used.contains(&floor.index)
            || floor.surface_type != "plane"
        {
            continue;
        }
        let Some(n) = floor.oriented_normal else {
            continue;
        };
        if _dot(n, axis).abs() > 1e-6 {
            continue;
        }
        let h = -_dot(n, radial(floor.center));
        if h <= 1e-6 {
            continue;
        }
        let sides: Vec<&FaceFeature> = adjacent
            .get(&floor.index)
            .into_iter()
            .flatten()
            .filter(|fid| !excluded.contains(fid))
            .filter_map(|fid| faces.get(fid).copied())
            .filter(|f| {
                f.surface_type == "plane"
                    && f.oriented_normal.is_some_and(|fnorm| {
                        _dot(fnorm, axis).abs() < 1e-6 && _dot(fnorm, n).abs() < 1e-6
                    })
            })
            .collect();
        if sides.len() != 2
            || _dot(
                sides[0].oriented_normal.unwrap(),
                sides[1].oriented_normal.unwrap(),
            ) > -1.0 + 1e-6
        {
            continue;
        }
        let across = sides[0].oriented_normal.unwrap();
        let low = _dot(across, sides[0].center);
        let width = _dot(across, sides[1].center) - low;
        if width <= 1e-6 {
            continue;
        }
        let inside = |fid: i64| -> bool {
            let points = face_vertices(geometry, fid);
            !points.is_empty()
                && points.iter().all(|&p| {
                    let da = _dot(across, p) - low;
                    (-1e-6..=width + 1e-6).contains(&da) && -_dot(n, radial(p)) <= h + 1e-6
                })
        };
        if !inside(sides[0].index) || !inside(sides[1].index) {
            continue;
        }
        let mut region: BTreeSet<i64> = BTreeSet::new();
        region.insert(floor.index);
        region.insert(sides[0].index);
        region.insert(sides[1].index);
        let mut pending: Vec<i64> = region.iter().copied().collect();
        while let Some(cur) = pending.pop() {
            if let Some(adj) = adjacent.get(&cur) {
                for &fid in adj {
                    if region.contains(&fid) || excluded.contains(&fid) {
                        continue;
                    }
                    let f = faces[&fid];
                    if f.surface_type == "plane" && f.oriented_normal.is_some() && inside(fid) {
                        region.insert(fid);
                        pending.push(fid);
                    }
                }
            }
        }
        let mut touching = BTreeSet::new();
        for &fid in &region {
            if let Some(adj) = adjacent.get(&fid) {
                for &t in adj {
                    if !region.contains(&t) {
                        touching.insert(t);
                    }
                }
            }
        }
        let bores: Vec<&FaceFeature> = touching
            .iter()
            .filter(|fid| !excluded.contains(fid))
            .filter_map(|fid| faces.get(fid).copied())
            .filter(|f| {
                f.surface_type == "cylinder"
                    && f.orientation == 1
                    && coaxial(f)
                    && f.radius.is_some_and(|r| r < h - 1e-6 && width < 2.0 * r)
            })
            .collect();
        if bores.is_empty() {
            continue;
        }
        let mut bore = bores[0];
        let mut bore_r = bore.radius.unwrap();
        for &b in &bores[1..] {
            let r = b.radius.unwrap();
            if r > bore_r {
                bore = b;
                bore_r = r;
            }
        }
        let zs: Vec<f64> = face_vertices(geometry, floor.index)
            .into_iter()
            .map(axial)
            .collect();
        if zs.is_empty() {
            continue;
        }
        let z0 = zs.iter().copied().fold(f64::INFINITY, f64::min);
        let z1 = zs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let ends: Vec<&FaceFeature> = region
            .iter()
            .map(|fid| faces[fid])
            .filter(|f| {
                f.oriented_normal
                    .is_some_and(|fnorm| _dot(fnorm, axis).abs() > 1.0 - 1e-6)
            })
            .collect();
        let mut openings = Vec::new();
        for (sign, z) in [(-1_i64, z0), (1_i64, z1)] {
            if !ends.iter().any(|e| (axial(e.center) - z).abs() < 1e-5) {
                openings.push(sign);
            }
        }
        let boundary = ordered_face_boundary(geometry, floor.index, 1e-4)?;
        let boundary_vertices = match boundary.get("points") {
            Some(v) => v.clone(),
            None => Value::Array(
                face_vertices(geometry, floor.index)
                    .into_iter()
                    .map(vec3_to_val)
                    .collect(),
            ),
        };
        let mut row = JsonMap::new();
        row.insert(
            "feature_id".to_string(),
            Value::String(format!("mill:{}", floor.index)),
        );
        row.insert("kind".to_string(), Value::String("keyway".to_string()));
        row.insert("location".to_string(), Value::String("bore".to_string()));
        row.insert(
            "capability".to_string(),
            Value::String("milling_2_5d".to_string()),
        );
        row.insert(
            "source_face_ids".to_string(),
            serde_json::json!(region.iter().copied().collect::<Vec<_>>()),
        );
        row.insert(
            "adjacent_faces".to_string(),
            serde_json::json!(touching.into_iter().collect::<Vec<_>>()),
        );
        row.insert(
            "route_to".to_string(),
            Value::String(keyway_route(&openings).to_string()),
        );
        row.insert("normal".to_string(), vec3_to_val(n));
        row.insert("origin".to_string(), vec3_to_val(floor.center));
        row.insert("boundary_vertices".to_string(), boundary_vertices);
        row.insert(
            "recognition".to_string(),
            Value::String("candidate".to_string()),
        );
        row.insert(
            "boundary_order".to_string(),
            Value::String("topological_face_wire".to_string()),
        );
        row.insert("boundary".to_string(), Value::Object(boundary));
        row.insert(
            "access_status".to_string(),
            Value::String("requires_stock_and_fixture_check".to_string()),
        );
        row.insert("openings".to_string(), serde_json::json!(openings));
        row.insert(
            "width_mm".to_string(),
            serde_json::json!(py_round(width, 6)),
        );
        row.insert(
            "depth_mm".to_string(),
            serde_json::json!(py_round(h - bore_r, 6)),
        );
        row.insert(
            "length_mm".to_string(),
            serde_json::json!(py_round(z1 - z0, 6)),
        );
        row.insert("z0_mm".to_string(), serde_json::json!(py_round(z0, 6)));
        row.insert("z1_mm".to_string(), serde_json::json!(py_round(z1, 6)));
        row.insert(
            "bore_diameter_mm".to_string(),
            serde_json::json!(py_round(2.0 * bore_r, 6)),
        );
        rows.push(row);
        for fid in region {
            used.insert(fid);
        }
    }
    Ok(rows)
}

// py: lathe_cam/milling_features.py::_flat_size @ 57222ea5f9f7
#[allow(clippy::too_many_arguments)]
pub fn _flat_size(
    geometry: &StepGeometry,
    faces: &IndexMap<i64, &FaceFeature>,
    group: &BTreeSet<i64>,
    floor: &FaceFeature,
    neighbour_ids: &BTreeSet<i64>,
    axis: (f64, f64, f64),
    origin: (f64, f64, f64),
    coaxial: &dyn Fn(&FaceFeature) -> bool,
) -> Option<JsonMap<String, Value>> {
    let n = floor.oriented_normal?;
    let offset = _dot(n, _sub(floor.center, origin));
    if offset <= 1e-6 {
        return None;
    }
    let across = (
        axis.1 * n.2 - axis.2 * n.1,
        axis.2 * n.0 - axis.0 * n.2,
        axis.0 * n.1 - axis.1 * n.0,
    );
    let points: Vec<(f64, f64, f64)> = group
        .iter()
        .flat_map(|&fid| face_vertices(geometry, fid))
        .collect();
    if points.is_empty() {
        return None;
    }
    let mut z_lo = f64::INFINITY;
    let mut z_hi = f64::NEG_INFINITY;
    let mut x_lo = f64::INFINITY;
    let mut x_hi = f64::NEG_INFINITY;
    for p in points {
        let z = _dot(_sub(p, origin), axis);
        let x = _dot(p, across);
        z_lo = z_lo.min(z);
        z_hi = z_hi.max(z);
        x_lo = x_lo.min(x);
        x_hi = x_hi.max(x);
    }
    let mut size = JsonMap::new();
    size.insert(
        "length_mm".to_string(),
        serde_json::json!(py_round(z_hi - z_lo, 6)),
    );
    size.insert(
        "width_mm".to_string(),
        serde_json::json!(py_round(x_hi - x_lo, 6)),
    );
    size.insert("z0_mm".to_string(), serde_json::json!(py_round(z_lo, 6)));
    size.insert("z1_mm".to_string(), serde_json::json!(py_round(z_hi, 6)));
    let od_max = neighbour_ids
        .iter()
        .filter_map(|fid| faces.get(fid).copied())
        .filter(|f| f.surface_type == "cylinder" && f.orientation == 0 && coaxial(f))
        .filter_map(|f| f.radius.filter(|&r| r != 0.0))
        .fold(None::<f64>, |acc, r| Some(acc.map_or(r, |cur| cur.max(r))));
    if let Some(max_od) = od_max {
        if max_od > offset {
            size.insert(
                "depth_mm".to_string(),
                serde_json::json!(py_round(max_od - offset, 6)),
            );
        }
    }
    Some(size)
}

// py: lathe_cam/milling_features.py::_flat_shoulders @ 3b9f2c8536b1
pub fn _flat_shoulders(
    rows: Vec<JsonMap<String, Value>>,
    adjacent: &BTreeMap<i64, BTreeSet<i64>>,
    axis: (f64, f64, f64),
    origin: (f64, f64, f64),
) -> Vec<JsonMap<String, Value>> {
    let flat_indices: Vec<usize> = rows
        .iter()
        .enumerate()
        .filter_map(|(idx, r)| {
            if r.get("kind").and_then(Value::as_str) == Some("flat")
                && r.contains_key("z0_mm")
                && vec3_from_val(r.get("normal")).is_some_and(|n| _dot(n, axis).abs() < 1e-6)
            {
                Some(idx)
            } else {
                None
            }
        })
        .collect();

    let mut merge_into: Vec<(usize, i64)> = Vec::new();
    let mut dropped = BTreeSet::new();
    for (idx, row) in rows.iter().enumerate() {
        let floor = feature_face_id(row);
        if row.get("kind").and_then(Value::as_str) == Some("flat")
            && source_face_ids_vec(row).len() == 1
            && vec3_from_val(row.get("normal")).is_some_and(|n| _dot(n, axis).abs() > 1.0 - 1e-8)
        {
            let row_origin = vec3_from_val(row.get("origin")).unwrap_or((0.0, 0.0, 0.0));
            let row_normal = vec3_from_val(row.get("normal")).unwrap_or((0.0, 0.0, 0.0));
            let z = _dot(_sub(row_origin, origin), axis);
            let up = _dot(row_normal, axis) > 0.0;
            let adj_floor = adjacent.get(&floor);
            let owner = flat_indices.iter().copied().find(|&fi| {
                let f = &rows[fi];
                let fid = feature_face_id(f);
                let touches = adj_floor.is_some_and(|s| s.contains(&fid));
                let edge_z = val_f64(f.get(if up { "z0_mm" } else { "z1_mm" }));
                touches && edge_z.is_some_and(|ez| (ez - z).abs() < 1e-6)
            });
            if let Some(owner_idx) = owner {
                merge_into.push((owner_idx, floor));
                dropped.insert(idx);
            }
        }
    }

    let mut rows = rows;
    for (owner_idx, floor) in merge_into {
        let mut s: BTreeSet<i64> = source_face_ids_vec(&rows[owner_idx]).into_iter().collect();
        s.insert(floor);
        rows[owner_idx].insert(
            "source_face_ids".to_string(),
            serde_json::json!(s.into_iter().collect::<Vec<_>>()),
        );
    }
    rows.into_iter()
        .enumerate()
        .filter_map(|(idx, r)| {
            if dropped.contains(&idx) {
                None
            } else {
                Some(r)
            }
        })
        .collect()
}

// py: lathe_cam/milling_features.py::_across_flats @ c59a2f8b0ea0
pub fn _across_flats(rows: &mut [JsonMap<String, Value>], axis: (f64, f64, f64)) {
    let flats: Vec<(usize, (f64, f64, f64), (f64, f64, f64), f64, f64)> = rows
        .iter()
        .enumerate()
        .filter_map(|(idx, r)| {
            if r.get("kind").and_then(Value::as_str) != Some("flat") || !r.contains_key("z0_mm") {
                return None;
            }
            let n = vec3_from_val(r.get("normal"))?;
            if _dot(n, axis).abs() >= 1e-6 {
                return None;
            }
            let o = vec3_from_val(r.get("origin"))?;
            let z0 = val_f64(r.get("z0_mm"))?;
            let z1 = val_f64(r.get("z1_mm"))?;
            Some((idx, n, o, z0, z1))
        })
        .collect();

    for &(ia, na, oa, z0a, z1a) in &flats {
        for &(ib, nb, ob, z0b, z1b) in &flats {
            if ib != ia && _dot(na, nb) < -1.0 + 1e-6 && z1a.min(z1b) - z0a.max(z0b) > 1e-6 {
                let af = py_round(_dot(na, _sub(ob, oa)).abs(), 6);
                rows[ia].insert("across_flats_mm".to_string(), serde_json::json!(af));
            }
        }
    }
}

// py: lathe_cam/milling_features.py::_spanner_slots @ 2e024cfc2e7e
pub fn _spanner_slots(
    geometry: &StepGeometry,
    faces: &IndexMap<i64, &FaceFeature>,
    rows: &mut [JsonMap<String, Value>],
    axis: (f64, f64, f64),
    origin: (f64, f64, f64),
    coaxial: &dyn Fn(&FaceFeature) -> bool,
) {
    let slot_indices: Vec<usize> = rows
        .iter()
        .enumerate()
        .filter_map(|(idx, r)| {
            if r.get("kind").and_then(Value::as_str) == Some("keyway")
                && r.get("location").and_then(Value::as_str) == Some("outside")
            {
                Some(idx)
            } else {
                None
            }
        })
        .collect();
    if slot_indices.len() < 2 {
        return;
    }
    let first = &rows[slot_indices[0]];
    for &idx in &slot_indices {
        let r = &rows[idx];
        for key in ["width_mm", "length_mm", "depth_mm", "z0_mm", "z1_mm"] {
            let (Some(a), Some(b)) = (val_f64(r.get(key)), val_f64(first.get(key))) else {
                return;
            };
            if (a - b).abs() > 1e-4 {
                return;
            }
        }
    }
    let bore = faces.values().any(|f| {
        (f.surface_type == "cylinder" || f.surface_type == "cone")
            && f.orientation == 1
            && coaxial(f)
    });
    let od: Vec<f64> = faces
        .values()
        .filter(|f| f.surface_type == "cylinder" && f.orientation == 0 && coaxial(f))
        .filter_map(|f| f.radius.filter(|&r| r != 0.0))
        .collect();
    let zs: Vec<f64> = geometry
        .vertex_points
        .values()
        .map(|&p| _dot(_sub(p, origin), axis))
        .collect();
    if !bore || od.is_empty() || zs.is_empty() {
        return;
    }
    let max_od = od.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let z_lo = zs.iter().copied().fold(f64::INFINITY, f64::min);
    let z_hi = zs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    if z_hi - z_lo > SPANNER_RING_MAX_LENGTH_DIAMETERS * 2.0 * max_od + 1e-6 {
        return;
    }
    let seed = [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)]
        .into_iter()
        .find(|&v| _dot(v, axis).abs() < 0.9)
        .unwrap();
    let d = _dot(seed, axis);
    let u_raw = _sub(seed, (d * axis.0, d * axis.1, d * axis.2));
    let u_len = _dot(u_raw, u_raw).sqrt();
    let u = (u_raw.0 / u_len, u_raw.1 / u_len, u_raw.2 / u_len);
    let v = (
        axis.1 * u.2 - axis.2 * u.1,
        axis.2 * u.0 - axis.0 * u.2,
        axis.0 * u.1 - axis.1 * u.0,
    );
    let mut angles: Vec<f64> = slot_indices
        .iter()
        .filter_map(|&idx| vec3_from_val(rows[idx].get("normal")))
        .map(|n| _dot(n, v).atan2(_dot(n, u)).to_degrees().rem_euclid(360.0))
        .collect();
    if angles.len() != slot_indices.len() {
        return;
    }
    angles.sort_by(f64::total_cmp);
    let spacing = 360.0 / (slot_indices.len() as f64);
    for i in 0..angles.len() {
        let a = angles[i];
        let b = angles[(i + 1) % angles.len()];
        let gap = (b - a).rem_euclid(360.0);
        if (gap - spacing).abs() > 0.1 {
            return;
        }
    }
    let count = slot_indices.len();
    let spacing_r = py_round(spacing, 6);
    for idx in slot_indices {
        rows[idx].insert(
            "kind".to_string(),
            Value::String("spanner_slot".to_string()),
        );
        rows[idx].insert("count".to_string(), serde_json::json!(count));
        rows[idx].insert("spacing_deg".to_string(), serde_json::json!(spacing_r));
    }
}

// py: lathe_cam/milling_features.py::group_patterns @ dff76aead36f
pub fn group_patterns(
    holes: &[JsonMap<String, Value>],
    tolerance_mm: f64,
) -> Vec<JsonMap<String, Value>> {
    let sorted_holes = py_sorted_by_key(
        holes.iter().collect::<Vec<_>>(),
        |h| {
            h.get("feature_id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string()
        },
        false,
    );
    let mut groups: Vec<(f64, (f64, f64, f64), Vec<Value>)> = Vec::new();
    for h in sorted_holes {
        let diam = val_f64(h.get("diameter_mm")).unwrap_or(0.0);
        let axis = vec3_from_val(h.get("axis_direction")).unwrap_or((0.0, 0.0, 0.0));
        let fid = h.get("feature_id").cloned().unwrap_or(Value::Null);
        if let Some(group) = groups
            .iter_mut()
            .find(|g| (g.0 - diam).abs() <= tolerance_mm && _dot(g.1, axis).abs() > 1.0 - 1e-8)
        {
            group.2.push(fid);
        } else {
            groups.push((diam, axis, vec![fid]));
        }
    }
    groups
        .into_iter()
        .map(|(diam, axis, members)| {
            let mut g = JsonMap::new();
            g.insert("diameter_mm".to_string(), serde_json::json!(diam));
            g.insert("axis_direction".to_string(), vec3_to_val(axis));
            g.insert("members".to_string(), Value::Array(members));
            g
        })
        .collect()
}

// py: lathe_cam/milling_features.py::_rectangular_pocket_size @ f7e01694a317
pub fn _rectangular_pocket_size(
    geometry: &StepGeometry,
    faces: &IndexMap<i64, &FaceFeature>,
    row: &mut JsonMap<String, Value>,
) {
    if row.get("kind").and_then(Value::as_str) != Some("pocket_floor")
        || row.contains_key("width_mm")
    {
        return;
    }
    let Some(row_normal) = vec3_from_val(row.get("normal")) else {
        return;
    };
    let floor_id = feature_face_id(row);
    let Some(&floor) = faces.get(&floor_id) else {
        return;
    };
    let walls: Vec<&FaceFeature> = source_face_ids_vec(row)
        .into_iter()
        .filter(|&fid| fid != floor.index)
        .filter_map(|fid| faces.get(&fid).copied())
        .collect();
    if walls.len() != 4
        || walls
            .iter()
            .any(|w| w.surface_type != "plane" || w.oriented_normal.is_none())
    {
        return;
    }
    let mut pairs = Vec::new();
    for (i, a) in walls.iter().enumerate() {
        for b in &walls[i + 1..] {
            let na = a.oriented_normal.unwrap();
            let nb = b.oriented_normal.unwrap();
            if _dot(na, nb) < -1.0 + 1e-6 {
                pairs.push(_dot(na, _sub(b.center, a.center)).abs());
            }
        }
    }
    let mut heights = Vec::new();
    for w in &walls {
        for p in face_vertices(geometry, w.index) {
            heights.push(_dot(row_normal, _sub(p, floor.center)));
        }
    }
    if pairs.len() != 2 || heights.is_empty() {
        return;
    }
    let p_min = pairs[0].min(pairs[1]);
    let p_max = pairs[0].max(pairs[1]);
    let h_max = heights.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    row.insert(
        "width_mm".to_string(),
        serde_json::json!(py_round(p_min, 6)),
    );
    row.insert(
        "length_mm".to_string(),
        serde_json::json!(py_round(p_max, 6)),
    );
    row.insert(
        "depth_mm".to_string(),
        serde_json::json!(py_round(h_max, 6)),
    );
}

// py: lathe_cam/milling_features.py::_hex_socket_size @ 29d1adeb29db
pub fn _hex_socket_size(
    geometry: &StepGeometry,
    faces: &IndexMap<i64, &FaceFeature>,
    row: &mut JsonMap<String, Value>,
) {
    if row.get("kind").and_then(Value::as_str) != Some("pocket_floor") {
        return;
    }
    let Some(row_normal) = vec3_from_val(row.get("normal")) else {
        return;
    };
    let Some(boundary) = row.get("boundary").and_then(Value::as_object) else {
        return;
    };
    if boundary.get("ok").and_then(Value::as_bool) != Some(true) {
        return;
    }
    let Some(edges) = boundary.get("edges").and_then(Value::as_array) else {
        return;
    };
    let Some(verts_arr) = boundary.get("points").and_then(Value::as_array) else {
        return;
    };
    if edges.len() != 6
        || verts_arr.len() != 6
        || edges
            .iter()
            .any(|e| e.get("kind").and_then(Value::as_str) != Some("line"))
    {
        return;
    }
    let vertices: Vec<(f64, f64, f64)> = verts_arr
        .iter()
        .filter_map(|v| vec3_from_val(Some(v)))
        .collect();
    if vertices.len() != 6 {
        return;
    }
    let floor_id = feature_face_id(row);
    let Some(&floor) = faces.get(&floor_id) else {
        return;
    };
    let walls: Vec<&FaceFeature> = source_face_ids_vec(row)
        .into_iter()
        .filter(|&fid| fid != floor.index)
        .filter_map(|fid| faces.get(&fid).copied())
        .collect();
    if walls.len() != 6
        || walls
            .iter()
            .any(|w| w.surface_type != "plane" || w.oriented_normal.is_none())
    {
        return;
    }
    let lengths: Vec<f64> = (0..6)
        .map(|i| dist3(vertices[i], vertices[(i + 1) % 6]))
        .collect();
    let centre = (
        vertices.iter().map(|p| p.0).sum::<f64>() / 6.0,
        vertices.iter().map(|p| p.1).sum::<f64>() / 6.0,
        vertices.iter().map(|p| p.2).sum::<f64>() / 6.0,
    );
    let radii: Vec<f64> = vertices.iter().map(|&p| dist3(p, centre)).collect();
    let len_min = lengths.iter().copied().fold(f64::INFINITY, f64::min);
    let len_max = lengths.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let rad_min = radii.iter().copied().fold(f64::INFINITY, f64::min);
    let rad_max = radii.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    if len_min <= 1e-6 || len_max - len_min > 1e-5 || rad_max - rad_min > 1e-5 {
        return;
    }
    let mut pairs = Vec::new();
    for (i, a) in walls.iter().enumerate() {
        for b in &walls[i + 1..] {
            let na = a.oriented_normal.unwrap();
            let nb = b.oriented_normal.unwrap();
            if _dot(na, nb) < -1.0 + 1e-6 {
                pairs.push(_dot(na, _sub(b.center, a.center)).abs());
            }
        }
    }
    if pairs.len() != 3 {
        return;
    }
    let pair_min = pairs.iter().copied().fold(f64::INFINITY, f64::min);
    let pair_max = pairs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    if pair_min <= 0.0 || pair_max - pair_min > 1e-5 {
        return;
    }
    let mut heights = Vec::new();
    for w in &walls {
        for p in face_vertices(geometry, w.index) {
            heights.push(_dot(row_normal, _sub(p, floor.center)));
        }
    }
    if heights.is_empty() {
        return;
    }
    let h_max = heights.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    if h_max <= 0.0 {
        return;
    }
    let avg_af = pairs.iter().sum::<f64>() / 3.0;
    row.insert("kind".to_string(), Value::String("hex_socket".to_string()));
    row.insert(
        "across_flats_mm".to_string(),
        serde_json::json!(py_round(avg_af, 6)),
    );
    row.insert(
        "depth_mm".to_string(),
        serde_json::json!(py_round(h_max, 6)),
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    fn face(
        index: i64,
        surface_type: &str,
        orientation: i64,
        center: (f64, f64, f64),
        oriented_normal: Option<(f64, f64, f64)>,
        axis_origin: Option<(f64, f64, f64)>,
        axis_direction: Option<(f64, f64, f64)>,
        radius: Option<f64>,
    ) -> FaceFeature {
        FaceFeature {
            index,
            surface_type: surface_type.to_string(),
            area: 10.0,
            center,
            orientation,
            normal: oriented_normal,
            oriented_normal,
            axis_origin,
            axis_direction,
            radius,
            angular_span: None,
            body_id: 0,
            concave: None,
            extrusion_direction: None,
        }
    }

    fn edge(
        index: i64,
        curve_type: &str,
        length: f64,
        vertex_ids: Vec<i64>,
        center: (f64, f64, f64),
        radius: Option<f64>,
        face_ids: Vec<i64>,
    ) -> EdgeFeature {
        EdgeFeature {
            index,
            curve_type: curve_type.to_string(),
            length,
            center,
            orientation: 0,
            vertex_ids,
            face_ids,
            radius,
            body_ids: vec![0],
            curve_origin: None,
            curve_x_direction: None,
            curve_y_direction: None,
            parameter_range: None,
            minor_radius: None,
            convexity: None,
            dihedral_deg: None,
        }
    }

    #[test]
    fn blind_hole_floor_and_counterbore_seat_are_not_flats() {
        let mut faces: IndexMap<i64, &FaceFeature> = IndexMap::new();
        let hole_cyl = face(
            1,
            "cylinder",
            1,
            (10.0, 0.0, 2.5),
            None,
            Some((10.0, 0.0, 0.0)),
            Some((0.0, 0.0, 1.0)),
            Some(0.8),
        );
        let seam_cyl_b = face(
            2,
            "cylinder",
            1,
            (10.0, 0.0, 2.5),
            None,
            Some((10.0, 0.0, 5.0)),
            Some((0.0, 0.0, -1.0)),
            Some(0.8),
        );
        let non_coaxial_cyl = face(
            3,
            "cylinder",
            1,
            (18.0, 0.0, 2.5),
            None,
            Some((18.0, 0.0, 0.0)),
            Some((0.0, 0.0, 1.0)),
            Some(2.0),
        );
        faces.insert(1, &hole_cyl);
        faces.insert(2, &seam_cyl_b);
        faces.insert(3, &non_coaxial_cyl);

        // Single cylinder blind-hole floor (PT-012494 nose_cap 3x Ø1.6 mm flat-bottom holes)
        let single_blend: BTreeSet<i64> = [1].into_iter().collect();
        assert!(is_hole_floor_or_counterbore_seat(
            (0.0, 0.0, 1.0),
            &[],
            &single_blend,
            &faces
        ));

        // Seam-split coaxial hole cylinder (2 half-cylinders)
        let split_blend: BTreeSet<i64> = [1, 2].into_iter().collect();
        assert!(is_hole_floor_or_counterbore_seat(
            (0.0, 0.0, 1.0),
            &[],
            &split_blend,
            &faces
        ));

        // Two non-coaxial cylinders (e.g. curved-end pocket) must NOT be skipped
        let two_center_blend: BTreeSet<i64> = [1, 3].into_iter().collect();
        assert!(!is_hole_floor_or_counterbore_seat(
            (0.0, 0.0, 1.0),
            &[],
            &two_center_blend,
            &faces
        ));
    }

    #[test]
    fn opposing_blind_radial_holes_stay_separate_while_through_cross_hole_merges() {
        // Build a synthetic Ø48 body (Z=0..40) with two opposing radial holes along X at Z=20:
        // +X hole spans X=10.9..24.0 (closed by flat bottom F2 at X=10.9),
        // -X hole spans X=-24.0..-10.9 (closed by flat bottom F3 at X=-10.9).
        let mut geom = StepGeometry::new(PathBuf::new(), String::new());
        geom.bounds_min = Some((-24.0, -24.0, 0.0));
        geom.bounds_max = Some((24.0, 24.0, 40.0));
        geom.face_features = vec![
            face(
                0,
                "cylinder",
                1,
                (17.45, 0.0, 20.0),
                None,
                Some((0.0, 0.0, 20.0)),
                Some((1.0, 0.0, 0.0)),
                Some(1.65),
            ),
            face(
                1,
                "cylinder",
                1,
                (-17.45, 0.0, 20.0),
                None,
                Some((0.0, 0.0, 20.0)),
                Some((1.0, 0.0, 0.0)),
                Some(1.65),
            ),
            face(
                2,
                "plane",
                0,
                (10.9, 0.0, 20.0),
                Some((1.0, 0.0, 0.0)),
                None,
                None,
                None,
            ),
            face(
                3,
                "plane",
                0,
                (-10.9, 0.0, 20.0),
                Some((-1.0, 0.0, 0.0)),
                None,
                None,
                None,
            ),
        ];
        geom.vertex_points.insert(1, (10.9, 1.65, 20.0));
        geom.vertex_points.insert(2, (24.0, 1.65, 20.0));
        geom.vertex_points.insert(3, (-10.9, 1.65, 20.0));
        geom.vertex_points.insert(4, (-24.0, 1.65, 20.0));
        geom.edge_features = vec![
            edge(0, "line", 13.1, vec![1, 2], (17.45, 1.65, 20.0), None, vec![0]),
            edge(
                1,
                "circle",
                2.0 * PI * 1.65,
                vec![1],
                (10.9, 0.0, 20.0),
                Some(1.65),
                vec![0, 2],
            ),
            edge(2, "line", 13.1, vec![3, 4], (-17.45, 1.65, 20.0), None, vec![1]),
            edge(
                3,
                "circle",
                2.0 * PI * 1.65,
                vec![3],
                (-10.9, 0.0, 20.0),
                Some(1.65),
                vec![1, 3],
            ),
        ];
        geom.face_edges.insert(0, vec![0, 1]);
        geom.face_edges.insert(2, vec![1]);
        geom.face_edges.insert(1, vec![2, 3]);
        geom.face_edges.insert(3, vec![3]);
        geom.face_adjacency = vec![(0, 2), (1, 3)];

        let blind_rows = recognize_holes(&geom, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0));
        assert_eq!(
            blind_rows.len(),
            2,
            "two opposing blind radial holes must stay 2 distinct holes, got: {blind_rows:?}"
        );

        // Now remove the flat bottoms (simulating a through cross-hole crossing an axial bore):
        // the two halves must merge back into 1 cross hole.
        geom.face_adjacency.clear();
        let through_rows = recognize_holes(&geom, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0));
        assert_eq!(
            through_rows.len(),
            1,
            "through cross-hole split by axial bore must merge into 1 row, got: {through_rows:?}"
        );
    }
}
