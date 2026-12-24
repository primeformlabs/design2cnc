//! Manufacturing feature detection and geometry-only operation planning.

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::f64::consts::PI;

use sc_py::{py_round, IndexMap, JsonMap, PyFloat, Value};

use crate::edm::part_extent;
use crate::models::{AxisCandidate, FaceFeature, ProcessFamily, StepGeometry};
use crate::spin_test::{_cross, _same_axis};

pub const GEOMETRY_ONLY_ASSUMPTIONS: [&str; 3] = [
    "Routing evidence covers nominal STEP topology only; the flow's CAM decides machinability.",
    "Tool size, feeds and speeds, cycle time, cost, and production quantity are not inferred.",
    "The operation flow is feature-based and is not a collision-checked toolpath or bend simulation.",
];

fn value_is_truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().map(|f| f != 0.0).unwrap_or(false),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    }
}

// py: classifier/manufacturing.py::detect_manufacturing_features @ cef57ed15395
pub fn detect_manufacturing_features(
    geometry: &StepGeometry,
    exclude_convex_perimeters: bool,
) -> JsonMap<String, Value> {
    let outer_planes = _outer_planar_faces(geometry);
    let pockets = _blind_pockets(geometry, &outer_planes);
    let through_cutouts =
        _through_cutouts(geometry, &outer_planes, &pockets, exclude_convex_perimeters);
    let holes = _holes(geometry);
    let mut sharp_corners: Vec<Value> = Vec::new();
    for feature in pockets.iter().chain(through_cutouts.iter()) {
        if let Some(edge_ids) = feature
            .get("sharp_corner_edge_ids")
            .and_then(Value::as_array)
        {
            for edge_val in edge_ids {
                if let Some(edge_id) = edge_val.as_i64() {
                    let edge = &geometry.edge_features[edge_id as usize];
                    let mut entry = JsonMap::new();
                    entry.insert(
                        "feature_id".to_string(),
                        feature.get("id").cloned().unwrap_or(Value::Null),
                    );
                    entry.insert(
                        "feature_kind".to_string(),
                        feature.get("kind").cloned().unwrap_or(Value::Null),
                    );
                    entry.insert("edge_id".to_string(), Value::from(edge_id));
                    entry.insert("face_ids".to_string(), serde_json::json!(edge.face_ids));
                    entry.insert("vertex_ids".to_string(), serde_json::json!(edge.vertex_ids));
                    sharp_corners.push(Value::Object(entry));
                }
            }
        }
    }
    let unknown_face_ids: Vec<i64> = geometry
        .face_features
        .iter()
        .filter(|face| matches!(face.surface_type.as_str(), "other" | "bspline"))
        .map(|face| face.index)
        .collect();
    let cavities = _closed_internal_cavities(geometry, &outer_planes);
    let mut out = JsonMap::new();
    out.insert(
        "holes".to_string(),
        Value::Array(holes.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "pockets".to_string(),
        Value::Array(pockets.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "through_cutouts".to_string(),
        Value::Array(through_cutouts.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "sharp_internal_corners".to_string(),
        Value::Array(sharp_corners),
    );
    out.insert(
        "closed_internal_cavities".to_string(),
        Value::Array(cavities.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "unknown_face_ids".to_string(),
        serde_json::json!(unknown_face_ids),
    );
    out
}

// py: classifier/manufacturing.py::build_manufacturing_plan @ 826f5c931b13
pub fn build_manufacturing_plan(
    geometry: &StepGeometry,
    family: Option<ProcessFamily>,
    spin_test: Option<&JsonMap<String, Value>>,
    unfold_test: Option<&JsonMap<String, Value>>,
    sheet_metal_analysis: Option<&JsonMap<String, Value>>,
    features: Option<&JsonMap<String, Value>>,
) -> Option<JsonMap<String, Value>> {
    let family = family?;
    let owned_features;
    let features = match features {
        Some(f) => f,
        None => {
            owned_features = detect_manufacturing_features(
                geometry,
                matches!(family, ProcessFamily::TURNING | ProcessFamily::TURN_MILL),
            );
            &owned_features
        }
    };
    let empty_map = JsonMap::new();
    let spin = spin_test.unwrap_or(&empty_map);
    let unfold = unfold_test.unwrap_or(&empty_map);
    let sheet_analysis = sheet_metal_analysis.unwrap_or(&empty_map);

    let manufacturing_features: Vec<Value> = spin
        .get("manufacturing_features")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();

    if family == ProcessFamily::AMBIGUOUS {
        let mut out = JsonMap::new();
        out.insert(
            "routing_evidence".to_string(),
            Value::String("weak".to_string()),
        );
        out.insert(
            "selected_family".to_string(),
            Value::String(family.as_str().to_string()),
        );
        out.insert(
            "summary".to_string(),
            Value::String(
                "Routing evidence for the Ambiguous flow; machinability is decided by that flow's CAM. The geometric evidence does not select a primary flow."
                    .to_string(),
            ),
        );
        out.insert("operations".to_string(), Value::Array(Vec::new()));
        out.insert("issues".to_string(), Value::Array(Vec::new()));
        out.insert(
            "assumptions".to_string(),
            serde_json::json!(GEOMETRY_ONLY_ASSUMPTIONS),
        );
        out.insert(
            "manufacturing_features".to_string(),
            Value::Array(manufacturing_features),
        );
        return Some(out);
    }

    let mut routing_spin = spin.clone();
    let mut knurl_faces: BTreeSet<i64> = BTreeSet::new();
    for feature_val in &manufacturing_features {
        if let Some(feature) = feature_val.as_object() {
            if feature.get("kind").and_then(Value::as_str) == Some("knurl") {
                if let Some(arr) = feature.get("face_ids").and_then(Value::as_array) {
                    for v in arr {
                        if let Some(fid) = v.as_i64() {
                            knurl_faces.insert(fid);
                        }
                    }
                }
            }
        }
    }
    let filtered_non_axi: Vec<Value> = routing_spin
        .get("non_axisymmetric_features")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter(|fv| {
                    fv.as_object()
                        .and_then(|f| f.get("face"))
                        .and_then(Value::as_i64)
                        .map(|fid| !knurl_faces.contains(&fid))
                        .unwrap_or(true)
                })
                .cloned()
                .collect()
        })
        .unwrap_or_default();
    routing_spin.insert(
        "non_axisymmetric_features".to_string(),
        Value::Array(filtered_non_axi),
    );

    let mut issues = _manufacturing_issues(geometry, family, features, &routing_spin, unfold);

    if let Some(shaft_ops) = spin
        .get("shaft_routing_evidence")
        .and_then(Value::as_object)
        .and_then(|s| s.get("secondary_operations"))
        .and_then(Value::as_array)
    {
        for op_val in shaft_ops {
            if let Some(operation) = op_val.as_object() {
                let mut issue = JsonMap::new();
                issue.insert(
                    "id".to_string(),
                    Value::String(format!("shaft:{}", issues.len())),
                );
                issue.insert(
                    "code".to_string(),
                    operation.get("process_gap").cloned().unwrap_or(Value::Null),
                );
                issue.insert("severity".to_string(), Value::String("warning".to_string()));
                let op_name = operation
                    .get("operation")
                    .and_then(Value::as_str)
                    .unwrap_or_default();
                issue.insert(
                    "message".to_string(),
                    Value::String(format!("{op_name} requires a separate capability check.")),
                );
                issue.insert(
                    "consequence".to_string(),
                    Value::String(
                        "The process family does not verify a machining program.".to_string(),
                    ),
                );
                issue.insert(
                    "face_ids".to_string(),
                    operation
                        .get("face_ids")
                        .cloned()
                        .unwrap_or_else(|| Value::Array(Vec::new())),
                );
                issue.insert("edge_ids".to_string(), Value::Array(Vec::new()));
                issue.insert("alternatives".to_string(), Value::Array(Vec::new()));
                // An eccentric setup is lathe work; the process routes keep it off the milling step.
                if let Some(role) = operation.get("machine_role").filter(|v| !v.is_null()) {
                    issue.insert("machine_role".to_string(), role.clone());
                }
                issues.push(issue);
            }
        }
    }

    if family == ProcessFamily::SHEET_METAL {
        let existing_codes: BTreeSet<String> = issues
            .iter()
            .filter_map(|i| i.get("code").and_then(Value::as_str).map(str::to_string))
            .collect();
        if let Some(sheet_issues) = sheet_analysis.get("issues").and_then(Value::as_array) {
            for (offset, sheet_issue_val) in sheet_issues.iter().enumerate() {
                let index = offset + 1;
                let Some(sheet_issue) = sheet_issue_val.as_object() else {
                    continue;
                };
                if let Some(code) = sheet_issue.get("code").and_then(Value::as_str) {
                    if existing_codes.contains(code) {
                        continue;
                    }
                }
                let mut entry = JsonMap::new();
                entry.insert("id".to_string(), Value::String(format!("SM{index}")));
                entry.insert(
                    "code".to_string(),
                    sheet_issue.get("code").cloned().unwrap_or(Value::Null),
                );
                entry.insert(
                    "severity".to_string(),
                    sheet_issue
                        .get("severity")
                        .cloned()
                        .unwrap_or_else(|| Value::String("warning".to_string())),
                );
                entry.insert(
                    "message".to_string(),
                    sheet_issue.get("message").cloned().unwrap_or(Value::Null),
                );
                entry.insert(
                    "consequence".to_string(),
                    Value::String(
                        "A production flat pattern is blocked until this geometry is resolved or manually reviewed."
                            .to_string(),
                    ),
                );
                entry.insert(
                    "face_ids".to_string(),
                    sheet_issue
                        .get("face_ids")
                        .filter(|v| value_is_truthy(v))
                        .cloned()
                        .unwrap_or_else(|| Value::Array(Vec::new())),
                );
                entry.insert(
                    "edge_ids".to_string(),
                    sheet_issue
                        .get("edge_ids")
                        .filter(|v| value_is_truthy(v))
                        .cloned()
                        .unwrap_or_else(|| Value::Array(Vec::new())),
                );
                entry.insert("alternatives".to_string(), Value::Array(Vec::new()));
                issues.push(entry);
            }
        }
    }

    let unknown_face_ids: Vec<i64> = features
        .get("unknown_face_ids")
        .and_then(Value::as_array)
        .map(|a| a.iter().filter_map(Value::as_i64).collect())
        .unwrap_or_default();
    let uncertain = !unknown_face_ids.is_empty();
    let sheet_issue_codes: BTreeSet<String> = sheet_analysis
        .get("issues")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(|v| {
                    v.as_object()
                        .and_then(|o| o.get("code"))
                        .and_then(Value::as_str)
                        .map(str::to_string)
                })
                .collect()
        })
        .unwrap_or_default();
    let only_zero_radius =
        sheet_issue_codes.len() == 1 && sheet_issue_codes.contains("zero_radius_bend");
    let routing_evidence = if sheet_analysis.get("status").and_then(Value::as_str)
        == Some("indeterminate")
        && !only_zero_radius
    {
        "weak"
    } else if !issues.is_empty() {
        "partial"
    } else if uncertain {
        "weak"
    } else {
        "strong"
    };

    let mut summary = format!(
        "Routing evidence for the {} flow; machinability is decided by that flow's CAM.",
        _family_label(family)
    );
    if uncertain {
        summary.push_str(" Freeform or unsupported surfaces limit the routing evidence.");
    }

    let operations = _operation_flow(
        family,
        features,
        spin,
        unfold,
        &issues,
        Some(sheet_analysis),
    );
    let mut assumptions: Vec<String> = GEOMETRY_ONLY_ASSUMPTIONS
        .iter()
        .map(|s| (*s).to_string())
        .collect();
    if uncertain {
        let joined = unknown_face_ids
            .iter()
            .map(i64::to_string)
            .collect::<Vec<_>>()
            .join(", ");
        assumptions.push(format!(
            "Freeform or unsupported surface faces were detected: {joined}."
        ));
    }

    let mut out = JsonMap::new();
    out.insert(
        "routing_evidence".to_string(),
        Value::String(routing_evidence.to_string()),
    );
    out.insert(
        "selected_family".to_string(),
        Value::String(family.as_str().to_string()),
    );
    out.insert("summary".to_string(), Value::String(summary));
    out.insert(
        "operations".to_string(),
        Value::Array(operations.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "issues".to_string(),
        Value::Array(issues.into_iter().map(Value::Object).collect()),
    );
    out.insert("assumptions".to_string(), serde_json::json!(assumptions));
    out.insert(
        "manufacturing_features".to_string(),
        Value::Array(manufacturing_features),
    );
    Some(out)
}

// py: classifier/manufacturing.py::_blind_pockets @ e4847f6af0dd
pub fn _blind_pockets(
    geometry: &StepGeometry,
    outer_planes: &BTreeSet<i64>,
) -> Vec<JsonMap<String, Value>> {
    let neighbors = _face_neighbors(geometry);
    let mut pockets: Vec<JsonMap<String, Value>> = Vec::new();
    let lin_tol = _linear_tolerance(geometry);
    for floor in &geometry.face_features {
        let Some(floor_normal) = floor.normal else {
            continue;
        };
        if floor.surface_type != "plane" || outer_planes.contains(&floor.index) {
            continue;
        }
        let mut planar_walls: Vec<&FaceFeature> = Vec::new();
        if let Some(nbrs) = neighbors.get(&floor.index) {
            for &index in nbrs {
                let f = &geometry.face_features[index as usize];
                if f.surface_type == "plane" {
                    if let Some(wn) = f.normal {
                        if _dot(floor_normal, wn).abs() <= 1e-6 {
                            planar_walls.push(f);
                        }
                    }
                }
            }
        }
        if planar_walls.len() < 3 {
            continue;
        }
        let max_wall_area = planar_walls
            .iter()
            .map(|w| w.area)
            .fold(f64::NEG_INFINITY, f64::max);
        if floor.area <= max_wall_area {
            continue;
        }
        let mut references: IndexMap<i64, &FaceFeature> = IndexMap::new();
        for wall in &planar_walls {
            if let Some(w_nbrs) = neighbors.get(&wall.index) {
                for &candidate_id in w_nbrs {
                    let candidate = &geometry.face_features[candidate_id as usize];
                    let Some(cn) = candidate.normal else {
                        continue;
                    };
                    if candidate.index != floor.index
                        && candidate.surface_type == "plane"
                        && _dot(floor_normal, cn).abs() >= 1.0 - 1e-6
                        && candidate.area > floor.area
                        && outer_planes.contains(&candidate.index)
                        && floor
                            .oriented_normal
                            .map(|on| _dot(_subtract(candidate.center, floor.center), on) > lin_tol)
                            .unwrap_or(true)
                    {
                        references.insert(candidate.index, candidate);
                    }
                }
            }
        }
        if references.is_empty() {
            // The pocket is sunk in the floor of another recess: no wall meets an outer face of
            // the part, and the mouth is that recess floor.
            references = _recess_floor_references(geometry, &neighbors, outer_planes, floor, &planar_walls);
        }
        if references.is_empty() {
            continue;
        }
        let reference = *references
            .values()
            .min_by(|a, b| {
                let da = _dot(_subtract(a.center, floor.center), floor_normal).abs();
                let db = _dot(_subtract(b.center, floor.center), floor_normal).abs();
                PyFloat(da).cmp(&PyFloat(db))
            })
            .unwrap();
        let depth = _dot(_subtract(reference.center, floor.center), floor_normal).abs();
        if depth <= lin_tol {
            continue;
        }
        if let (Some(bmin), Some(bmax)) = (geometry.bounds_min, geometry.bounds_max) {
            let min_dim = (bmax.0 - bmin.0).min(bmax.1 - bmin.1).min(bmax.2 - bmin.2);
            if depth >= min_dim * 0.95 {
                continue;
            }
        }
        let wall_ids: Vec<i64> = planar_walls.iter().map(|w| w.index).collect();
        let wall_set: BTreeSet<i64> = wall_ids.iter().copied().collect();
        let corner_edges = _sharp_edges_between(geometry, &wall_set);
        let mut entry = JsonMap::new();
        entry.insert(
            "id".to_string(),
            Value::String(format!("pocket:{}", floor.index)),
        );
        entry.insert(
            "kind".to_string(),
            Value::String("blind_pocket".to_string()),
        );
        entry.insert("floor_face_id".to_string(), Value::from(floor.index));
        entry.insert(
            "reference_face_id".to_string(),
            Value::from(reference.index),
        );
        entry.insert("wall_face_ids".to_string(), serde_json::json!(wall_ids));
        entry.insert("depth".to_string(), Value::from(py_round(depth, 9)));
        entry.insert(
            "area_ratio".to_string(),
            Value::from(py_round(floor.area / reference.area.max(1e-12), 6)),
        );
        entry.insert(
            "sharp_corner_edge_ids".to_string(),
            serde_json::json!(corner_edges),
        );
        pockets.push(entry);
    }
    pockets
}

/// Mouth faces of a pocket that opens into another recess (no Python counterpart).
///
/// A mouth is a plane on the empty side of the floor, facing the same way as the floor, next to a
/// wall. At least three walls must face the middle of the floor: the side faces of a boss on a
/// recess floor face away from it, and the top of a boss is no mouth. A floor that runs out to an
/// outer face of the part is open: a plate with raised bosses is no pocket.
fn _recess_floor_references<'a>(
    geometry: &'a StepGeometry,
    neighbors: &BTreeMap<i64, BTreeSet<i64>>,
    outer_planes: &BTreeSet<i64>,
    floor: &FaceFeature,
    planar_walls: &[&FaceFeature],
) -> IndexMap<i64, &'a FaceFeature> {
    let mut references: IndexMap<i64, &FaceFeature> = IndexMap::new();
    let Some(up) = floor.oriented_normal else {
        return references;
    };
    if neighbors
        .get(&floor.index)
        .is_some_and(|ids| ids.iter().any(|id| outer_planes.contains(id)))
    {
        return references;
    }
    let lin_tol = _linear_tolerance(geometry);
    let enclosing: Vec<&&FaceFeature> = planar_walls
        .iter()
        .filter(|wall| {
            wall.oriented_normal
                .is_some_and(|n| _dot(_subtract(floor.center, wall.center), n) > lin_tol)
        })
        .collect();
    if enclosing.len() < 3 {
        return references;
    }
    for wall in enclosing {
        for &candidate_id in neighbors.get(&wall.index).into_iter().flatten() {
            let candidate = &geometry.face_features[candidate_id as usize];
            if candidate.index != floor.index
                && candidate.surface_type == "plane"
                && candidate.oriented_normal.is_some_and(|n| _dot(n, up) >= 1.0 - 1e-6)
                && _dot(_subtract(candidate.center, floor.center), up) > lin_tol
            {
                references.insert(candidate.index, candidate);
            }
        }
    }
    references
}

// py: classifier/manufacturing.py::_through_cutouts @ 14092c4f6fb7
pub fn _through_cutouts(
    geometry: &StepGeometry,
    outer_planes: &BTreeSet<i64>,
    pockets: &[JsonMap<String, Value>],
    exclude_convex_perimeters: bool,
) -> Vec<JsonMap<String, Value>> {
    let mut pocket_faces: BTreeSet<i64> = BTreeSet::new();
    for pocket in pockets {
        if let Some(fid) = pocket.get("floor_face_id").and_then(Value::as_i64) {
            pocket_faces.insert(fid);
        }
        if let Some(arr) = pocket.get("wall_face_ids").and_then(Value::as_array) {
            for v in arr {
                if let Some(fid) = v.as_i64() {
                    pocket_faces.insert(fid);
                }
            }
        }
    }
    let candidates: BTreeSet<i64> = geometry
        .face_features
        .iter()
        .filter(|face| {
            face.surface_type == "plane"
                && !outer_planes.contains(&face.index)
                && !pocket_faces.contains(&face.index)
        })
        .map(|face| face.index)
        .collect();
    let neighbors = _face_neighbors(geometry);
    let mut cutouts: Vec<JsonMap<String, Value>> = Vec::new();
    for component in _components(&candidates, &neighbors) {
        if component.len() < 3 {
            continue;
        }
        if exclude_convex_perimeters {
            let mut seen_edges: BTreeSet<i64> = BTreeSet::new();
            let mut has_shared = false;
            let mut all_convex_or_tangent = true;
            for &fid in &component {
                if let Some(eids) = geometry.face_edges.get(&fid) {
                    for &eid in eids {
                        if !seen_edges.insert(eid) {
                            continue;
                        }
                        if let Some(e) = geometry.edge_features.get(eid as usize) {
                            if e.face_ids.len() == 2
                                && e.face_ids.iter().all(|f| component.contains(f))
                            {
                                has_shared = true;
                                if !matches!(e.convexity.as_deref(), Some("convex" | "tangent")) {
                                    all_convex_or_tangent = false;
                                    break;
                                }
                            }
                        }
                    }
                }
                if !all_convex_or_tangent {
                    break;
                }
            }
            if has_shared && all_convex_or_tangent {
                continue;
            }
        }
        let mut adj_set: BTreeSet<i64> = BTreeSet::new();
        for &face_id in &component {
            if let Some(nbrs) = neighbors.get(&face_id) {
                for &neighbor in nbrs {
                    if outer_planes.contains(&neighbor) {
                        adj_set.insert(neighbor);
                    }
                }
            }
        }
        let adjacent_outer: Vec<i64> = adj_set.into_iter().collect();
        let mut parallel_pair: Option<(i64, i64)> = None;
        'pair: for (position, &first) in adjacent_outer.iter().enumerate() {
            for &second in &adjacent_outer[position + 1..] {
                if _parallel_faces(geometry, first, second) {
                    parallel_pair = Some((first, second));
                    break 'pair;
                }
            }
        }
        let Some((p0, p1)) = parallel_pair else {
            continue;
        };
        let wall_ids: Vec<i64> = component.iter().copied().collect();
        let mut entry = JsonMap::new();
        entry.insert(
            "id".to_string(),
            Value::String(format!("through_cutout:{}", wall_ids[0])),
        );
        entry.insert(
            "kind".to_string(),
            Value::String("through_cutout".to_string()),
        );
        entry.insert("wall_face_ids".to_string(), serde_json::json!(wall_ids));
        entry.insert("opening_face_ids".to_string(), serde_json::json!([p0, p1]));
        entry.insert(
            "sharp_corner_edge_ids".to_string(),
            serde_json::json!(_sharp_cutout_edges_with_neighbors(geometry, &component, &neighbors)),
        );
        cutouts.push(entry);
    }
    cutouts
}

/// True when the wall of a hole ends at both sides in a plane that faces away from the hole.
fn _both_ends_open(
    geometry: &StepGeometry,
    group: &[&FaceFeature],
    adjacent: &[i64],
    direction: (f64, f64, f64),
    axial_range: &dyn Fn(&FaceFeature) -> Option<(f64, f64)>,
    tolerance: f64,
) -> bool {
    let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
    for face in group {
        let Some((start, end)) = axial_range(face) else {
            return false;
        };
        let (start, end) = if _dot(face.axis_direction.unwrap(), direction) < 0.0 {
            (-end, -start)
        } else {
            (start, end)
        };
        low = low.min(start);
        high = high.max(end);
    }
    if high - low <= tolerance {
        return false;
    }
    let opens = |position: f64, side: f64| {
        let at_end: Vec<f64> = adjacent
            .iter()
            .map(|&index| &geometry.face_features[index as usize])
            .filter(|f| {
                f.surface_type == "plane"
                    && (_dot(f.center, direction) - position).abs() <= tolerance
            })
            .filter_map(|f| f.oriented_normal.map(|n| _dot(n, direction) * side))
            .filter(|facing| facing.abs() >= 1.0 - 1e-6)
            .collect();
        !at_end.is_empty() && at_end.iter().all(|&facing| facing > 0.0)
    };
    opens(low, -1.0) && opens(high, 1.0)
}

// py: classifier/manufacturing.py::_holes @ ef6bbc121f71
pub fn _holes(geometry: &StepGeometry) -> Vec<JsonMap<String, Value>> {
    let tolerance = _linear_tolerance(geometry);
    let neighbors = _face_neighbors(geometry);
    let mut faces: BTreeMap<i64, &FaceFeature> = BTreeMap::new();
    for face in &geometry.face_features {
        if face.surface_type == "cylinder"
            && face.orientation == 1
            && face.axis_origin.is_some()
            && face.axis_direction.is_some()
            && face.radius.map(|r| r > 0.0).unwrap_or(false)
        {
            faces.insert(face.index, face);
        }
    }

    let axial_range = |face: &FaceFeature| -> Option<(f64, f64)> {
        let dir = face.axis_direction?;
        let mut points: Vec<(f64, f64, f64)> = Vec::new();
        if let Some(edges) = geometry.face_edges.get(&face.index) {
            for &edge in edges {
                for &vertex in &geometry.edge_features[edge as usize].vertex_ids {
                    if let Some(&pt) = geometry.vertex_points.get(&vertex) {
                        points.push(pt);
                    }
                }
            }
        }
        if !points.is_empty() {
            let mut min_v = f64::INFINITY;
            let mut max_v = f64::NEG_INFINITY;
            for pt in points {
                let val = _dot(pt, dir);
                if val < min_v {
                    min_v = val;
                }
                if val > max_v {
                    max_v = val;
                }
            }
            return Some((min_v, max_v));
        }
        if let Some(span) = face.angular_span.filter(|&s| s != 0.0) {
            let height = face.area / (face.radius.unwrap() * span);
            let center = _dot(face.center, dir);
            return Some((center - height / 2.0, center + height / 2.0));
        }
        None
    };

    let complete_face = |face: &FaceFeature| -> bool {
        let r = face.radius.unwrap_or(0.0);
        let circles = geometry
            .face_edges
            .get(&face.index)
            .map(|edges| {
                edges
                    .iter()
                    .filter(|&&e| {
                        let ef = &geometry.edge_features[e as usize];
                        ef.curve_type == "circle" && ef.length >= 2.0 * PI * r * 0.98
                    })
                    .count()
            })
            .unwrap_or(0);
        circles >= 2 || face.angular_span.unwrap_or(0.0) >= 2.0 * PI - 1e-6
    };

    let same_wall = |first: &FaceFeature, second: &FaceFeature| -> bool {
        if first.body_id != second.body_id
            || (first.radius.unwrap_or(0.0) - second.radius.unwrap_or(0.0)).abs() > tolerance
        {
            return false;
        }
        _same_axis(
            &AxisCandidate {
                label: String::new(),
                score: 0.0,
                origin: first.axis_origin,
                direction: first.axis_direction,
            },
            &AxisCandidate {
                label: String::new(),
                score: 0.0,
                origin: second.axis_origin,
                direction: second.axis_direction,
            },
            tolerance,
        )
    };

    let angular_coverage = |group: &[&FaceFeature]| -> bool {
        if group.is_empty() {
            return false;
        }
        if group.iter().any(|f| complete_face(f)) {
            return true;
        }
        let direction = group[0].axis_direction.unwrap();
        let refs = [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)];
        let reference = *refs
            .iter()
            .min_by(|a, b| {
                PyFloat(_dot(**a, direction).abs()).cmp(&PyFloat(_dot(**b, direction).abs()))
            })
            .unwrap();
        let u_raw = _cross(direction, reference);
        let norm = _dot(u_raw, u_raw).sqrt();
        let u = (u_raw.0 / norm, u_raw.1 / norm, u_raw.2 / norm);
        let v = _cross(direction, u);
        let two_pi = 2.0 * PI;
        let mut intervals: Vec<(f64, f64)> = Vec::new();
        for &face in group {
            let span = face.angular_span.unwrap_or(0.0);
            if span <= 0.0 {
                return false;
            }
            let delta = _subtract(face.center, face.axis_origin.unwrap());
            let angle = _dot(delta, v).atan2(_dot(delta, u)).rem_euclid(two_pi);
            let start = (angle - span / 2.0).rem_euclid(two_pi);
            let end = start + span;
            intervals.push((start, end.min(two_pi)));
            if end > two_pi {
                intervals.push((0.0, end - two_pi));
            }
        }
        intervals.sort_by(|a, b| (PyFloat(a.0), PyFloat(a.1)).cmp(&(PyFloat(b.0), PyFloat(b.1))));
        let mut cursor = 0.0_f64;
        for (start, end) in intervals {
            if start > cursor + 1e-6 {
                return false;
            }
            cursor = cursor.max(end);
        }
        cursor >= two_pi - 1e-6
    };

    let full_coverage = |group: &[&FaceFeature]| -> bool {
        let direction = group[0].axis_direction.unwrap();
        let mut ranges: Vec<((f64, f64), &FaceFeature)> = Vec::new();
        for &face in group {
            let Some(mut extent) = axial_range(face) else {
                return group.len() == 1 && complete_face(face);
            };
            if _dot(face.axis_direction.unwrap(), direction) < 0.0 {
                extent = (-extent.1, -extent.0);
            }
            ranges.push((extent, face));
        }
        let mut positions: Vec<f64> = ranges.iter().flat_map(|(ext, _)| [ext.0, ext.1]).collect();
        positions.sort_by(|a, b| PyFloat(*a).cmp(&PyFloat(*b)));
        let mut breaks: Vec<f64> = Vec::new();
        for position in positions {
            if breaks
                .last()
                .map(|&last| position - last > tolerance)
                .unwrap_or(true)
            {
                breaks.push(position);
            }
        }
        if breaks.len() < 2 {
            return false;
        }
        breaks.windows(2).all(|w| {
            let mid = (w[0] + w[1]) / 2.0;
            let active: Vec<&FaceFeature> = ranges
                .iter()
                .filter(|((start, end), _)| start - tolerance <= mid && mid <= end + tolerance)
                .map(|(_, f)| *f)
                .collect();
            angular_coverage(&active)
        })
    };

    let mut wall_neighbors: BTreeMap<i64, BTreeSet<i64>> = BTreeMap::new();
    for (&fid, &face) in &faces {
        if let Some(nbrs) = neighbors.get(&fid) {
            for &neighbor in nbrs {
                if let Some(&nface) = faces.get(&neighbor) {
                    if same_wall(face, nface) {
                        wall_neighbors.entry(fid).or_default().insert(neighbor);
                    }
                }
            }
        }
    }

    let face_keys: BTreeSet<i64> = faces.keys().copied().collect();
    let mut holes: Vec<(i64, JsonMap<String, Value>)> = Vec::new();
    for component in _components(&face_keys, &wall_neighbors) {
        let group: Vec<&FaceFeature> = component.iter().map(|idx| faces[idx]).collect();
        if !full_coverage(&group) {
            continue;
        }
        let representative = group[0];
        let rep_dir = representative.axis_direction.unwrap();
        let mut adj_set: BTreeSet<i64> = BTreeSet::new();
        for &index in &component {
            if let Some(nbrs) = neighbors.get(&index) {
                for &n in nbrs {
                    if !component.contains(&n) {
                        adj_set.insert(n);
                    }
                }
            }
        }
        let adjacent: Vec<i64> = adj_set.into_iter().collect();
        let mut outer_positions: Vec<f64> = adjacent
            .iter()
            .map(|&index| &geometry.face_features[index as usize])
            .filter(|f| {
                f.surface_type == "plane"
                    && f.normal
                        .map(|n| _dot(n, rep_dir).abs() >= 1.0 - 1e-6)
                        .unwrap_or(false)
                    && _face_on_projected_bound(geometry, f, rep_dir, tolerance)
            })
            .map(|f| _dot(f.center, rep_dir))
            .collect();
        outer_positions.sort_by(|a, b| PyFloat(*a).cmp(&PyFloat(*b)));
        // Both ends on the part box (the Python rule), or each end opens through a plane that faces
        // away from the hole: the floor of a pocket, slot, step or counterbore. The floor of a blind
        // hole faces into the hole.
        let through = (outer_positions.len() >= 2
            && (outer_positions[outer_positions.len() - 1] - outer_positions[0]) > tolerance)
            || _both_ends_open(geometry, &group, &adjacent, rep_dir, &axial_range, tolerance);
        let face_ids: Vec<i64> = component.into_iter().collect();
        let first_id = face_ids[0];
        let mut entry = JsonMap::new();
        entry.insert("id".to_string(), Value::String(format!("hole:{first_id}")));
        entry.insert(
            "kind".to_string(),
            Value::String(
                if through {
                    "through_hole"
                } else {
                    "blind_hole"
                }
                .to_string(),
            ),
        );
        entry.insert("cylindrical_face_id".to_string(), Value::from(first_id));
        entry.insert(
            "cylindrical_face_ids".to_string(),
            serde_json::json!(face_ids),
        );
        entry.insert(
            "radius".to_string(),
            serde_json::json!(representative.radius),
        );
        entry.insert("adjacent_face_ids".to_string(), serde_json::json!(adjacent));
        entry.insert(
            "axis_origin".to_string(),
            serde_json::json!(representative.axis_origin.map(|o| [o.0, o.1, o.2])),
        );
        entry.insert(
            "axis_direction".to_string(),
            serde_json::json!(representative.axis_direction.map(|d| [d.0, d.1, d.2])),
        );
        holes.push((first_id, entry));
    }
    holes.sort_by_key(|(id, _)| *id);
    holes.into_iter().map(|(_, m)| m).collect()
}

// py: classifier/manufacturing.py::_manufacturing_issues @ c6612d9d96bf
pub fn _manufacturing_issues(
    geometry: &StepGeometry,
    family: ProcessFamily,
    features: &JsonMap<String, Value>,
    spin_test: &JsonMap<String, Value>,
    unfold_test: &JsonMap<String, Value>,
) -> Vec<JsonMap<String, Value>> {
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    if matches!(
        family,
        ProcessFamily::MILLING | ProcessFamily::MILL_5AXIS | ProcessFamily::TURN_MILL
    ) {
        let mut feature_by_id: IndexMap<String, &JsonMap<String, Value>> = IndexMap::new();
        for key in ["pockets", "through_cutouts"] {
            if let Some(arr) = features.get(key).and_then(Value::as_array) {
                for item_val in arr {
                    if let Some(item) = item_val.as_object() {
                        if let Some(id) = item.get("id").and_then(Value::as_str) {
                            feature_by_id.insert(id.to_string(), item);
                        }
                    }
                }
            }
        }
        let mut edm_sizes: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
        if let Some(corners) = features
            .get("sharp_internal_corners")
            .and_then(Value::as_array)
        {
            for (offset, corner_val) in corners.iter().enumerate() {
                let number = offset + 1;
                let Some(corner) = corner_val.as_object() else {
                    continue;
                };
                let fid = corner
                    .get("feature_id")
                    .and_then(Value::as_str)
                    .unwrap_or_default();
                let Some(&feature) = feature_by_id.get(fid) else {
                    continue;
                };
                let through = feature.get("kind").and_then(Value::as_str) == Some("through_cutout");
                let edm = if through { "Wire EDM" } else { "Sinker EDM" };
                if !edm_sizes.contains_key(fid) {
                    edm_sizes.insert(fid.to_string(), _edm_feature_size(geometry, feature));
                }
                let size_info = &edm_sizes[fid];
                let edge_id = corner.get("edge_id").and_then(Value::as_i64).unwrap_or(0);
                let edge_len = py_round(geometry.edge_features[edge_id as usize].length, 6);
                let mut issue = JsonMap::new();
                issue.insert("id".to_string(), Value::String(format!("M{number}")));
                issue.insert(
                    "code".to_string(),
                    Value::String("sharp_internal_corner".to_string()),
                );
                issue.insert("severity".to_string(), Value::String("warning".to_string()));
                issue.insert("feature_id".to_string(), Value::String(fid.to_string()));
                issue.insert(
                    "kind".to_string(),
                    Value::String(if through { "through" } else { "blind" }.to_string()),
                );
                issue.insert(
                    "method".to_string(),
                    Value::String(if through { "wire_edm" } else { "sinker_edm" }.to_string()),
                );
                issue.insert(
                    "depth_mm".to_string(),
                    size_info.get("depth_mm").cloned().unwrap_or(Value::Null),
                );
                issue.insert("corner_radius_mm".to_string(), Value::from(0.0));
                issue.insert("edge_length_mm".to_string(), Value::from(edge_len));
                issue.insert(
                    "part_extent_mm".to_string(),
                    size_info
                        .get("part_extent_mm")
                        .cloned()
                        .unwrap_or(Value::Null),
                );
                issue.insert(
                    "message".to_string(),
                    Value::String(format!(
                        "A nominally sharp internal corner is present in a {}",
                        if through {
                            "through cutout."
                        } else {
                            "blind pocket."
                        }
                    )),
                );
                issue.insert(
                    "consequence".to_string(),
                    Value::String(
                        "A standard round end mill leaves an inside radius of at least the cutter radius, so milling alone will not exactly match this CAD corner."
                            .to_string(),
                    ),
                );
                issue.insert(
                    "face_ids".to_string(),
                    corner
                        .get("face_ids")
                        .cloned()
                        .unwrap_or_else(|| Value::Array(Vec::new())),
                );
                issue.insert("edge_ids".to_string(), serde_json::json!([edge_id]));
                issue.insert(
                    "alternatives".to_string(),
                    serde_json::json!([
                        {
                            "kind": "design_change",
                            "label": "Accept an internal fillet sized for the eventual cutter.",
                            "applicability": "Use when a radiused corner is functionally acceptable.",
                        },
                        {
                            "kind": "design_change",
                            "label": "Add dog-bone or T-bone relief.",
                            "applicability": "Use when a square mating part must fit the corner.",
                        },
                        {
                            "kind": "secondary_process",
                            "label": format!("Finish the sharp corner with {edm}."),
                            "applicability": format!(
                                "Use when the nominally sharp {} is mandatory.",
                                if through { "through profile" } else { "blind corner" }
                            ),
                        },
                    ]),
                );
                issues.push(issue);
            }
        }
        if let Some(cavities) = features
            .get("closed_internal_cavities")
            .and_then(Value::as_array)
        {
            for (offset, cav_val) in cavities.iter().enumerate() {
                let cavity_number = offset + 1;
                let Some(cavity) = cav_val.as_object() else {
                    continue;
                };
                let mut issue = JsonMap::new();
                issue.insert("id".to_string(), Value::String(format!("C{cavity_number}")));
                issue.insert(
                    "code".to_string(),
                    Value::String("closed_internal_cavity".to_string()),
                );
                issue.insert("severity".to_string(), Value::String("warning".to_string()));
                issue.insert(
                    "message".to_string(),
                    Value::String(
                        "A closed internal cavity has no detected cutter-access opening."
                            .to_string(),
                    ),
                );
                issue.insert(
                    "consequence".to_string(),
                    Value::String(
                        "Conventional milling cannot remove material from a fully enclosed region."
                            .to_string(),
                    ),
                );
                issue.insert(
                    "face_ids".to_string(),
                    cavity
                        .get("face_ids")
                        .cloned()
                        .unwrap_or_else(|| Value::Array(Vec::new())),
                );
                issue.insert(
                    "edge_ids".to_string(),
                    cavity
                        .get("edge_ids")
                        .cloned()
                        .unwrap_or_else(|| Value::Array(Vec::new())),
                );
                issue.insert(
                    "alternatives".to_string(),
                    serde_json::json!([
                        {
                            "kind": "design_change",
                            "label": "Add a machining access opening or split the component.",
                            "applicability": "Use when assembly or sealing permits it.",
                        },
                        {
                            "kind": "secondary_process",
                            "label": "Use an additive or fabricated route for the enclosed geometry.",
                            "applicability": "Use when the closed cavity must be retained.",
                        },
                    ]),
                );
                issues.push(issue);
            }
        }
    }
    if family == ProcessFamily::TURNING
        && spin_test
            .get("non_axisymmetric_features")
            .map(value_is_truthy)
            .unwrap_or(false)
    {
        let mut issue = JsonMap::new();
        issue.insert("id".to_string(), Value::String("T1".to_string()));
        issue.insert(
            "code".to_string(),
            Value::String("non_axisymmetric_turning_feature".to_string()),
        );
        issue.insert("severity".to_string(), Value::String("warning".to_string()));
        issue.insert(
            "message".to_string(),
            Value::String(
                "Non-axisymmetric geometry cannot be produced by turning alone.".to_string(),
            ),
        );
        issue.insert(
            "consequence".to_string(),
            Value::String(
                "A milling or indexed drilling setup is required after turning.".to_string(),
            ),
        );
        issue.insert("face_ids".to_string(), Value::Array(Vec::new()));
        issue.insert("edge_ids".to_string(), Value::Array(Vec::new()));
        issue.insert(
            "alternatives".to_string(),
            serde_json::json!([
                {
                    "kind": "secondary_process",
                    "label": "Use a Turn + Mill route.",
                    "applicability": "Use for off-axis holes, flats, slots, or pockets.",
                }
            ]),
        );
        issues.push(issue);
    }
    let sharp_bend_count = unfold_test
        .get("sharp_bend_count")
        .and_then(Value::as_i64)
        .unwrap_or(0);
    if family == ProcessFamily::SHEET_METAL && sharp_bend_count > 0 {
        let mut issue = JsonMap::new();
        issue.insert("id".to_string(), Value::String("S1".to_string()));
        issue.insert(
            "code".to_string(),
            Value::String("zero_radius_sheet_bend".to_string()),
        );
        issue.insert("severity".to_string(), Value::String("warning".to_string()));
        issue.insert(
            "message".to_string(),
            Value::String(format!(
                "{sharp_bend_count} nominally sharp sheet bend(s) were detected."
            )),
        );
        issue.insert(
            "consequence".to_string(),
            Value::String(
                "Physical sheet forming requires a finite inside bend radius, so a zero-radius CAD bend is not an exact forming result."
                    .to_string(),
            ),
        );
        issue.insert(
            "face_ids".to_string(),
            unfold_test
                .get("sharp_bend_face_ids")
                .filter(|v| v.is_array())
                .cloned()
                .unwrap_or_else(|| Value::Array(Vec::new())),
        );
        issue.insert(
            "edge_ids".to_string(),
            unfold_test
                .get("sharp_bend_edge_ids")
                .filter(|v| v.is_array())
                .cloned()
                .unwrap_or_else(|| Value::Array(Vec::new())),
        );
        issue.insert(
            "alternatives".to_string(),
            serde_json::json!([
                {
                    "kind": "design_change",
                    "label": "Model a finite inside bend radius appropriate to the eventual tooling.",
                    "applicability": "Required for a realistic formed-sheet definition.",
                }
            ]),
        );
        issues.push(issue);
    }
    issues
}

// py: classifier/manufacturing.py::_edm_feature_size @ 678351c2b74c
pub fn _edm_feature_size(
    geometry: &StepGeometry,
    feature: &JsonMap<String, Value>,
) -> JsonMap<String, Value> {
    let faces = &geometry.face_features;
    let (axis, depth) = if feature.get("kind").and_then(Value::as_str) == Some("blind_pocket") {
        let fid = feature
            .get("floor_face_id")
            .and_then(Value::as_i64)
            .unwrap_or(0) as usize;
        let axis = faces[fid].normal;
        let depth = feature.get("depth").and_then(Value::as_f64);
        (axis, depth)
    } else {
        let opening: Vec<usize> = feature
            .get("opening_face_ids")
            .and_then(Value::as_array)
            .map(|a| {
                a.iter()
                    .filter_map(|v| v.as_i64().map(|i| i as usize))
                    .collect()
            })
            .unwrap_or_default();
        let first = &faces[opening[0]];
        let second = &faces[opening[1]];
        let axis = first.normal;
        let mut depth = axis.map(|ax| _dot(_subtract(first.center, second.center), ax).abs());
        if let Some(d) = depth {
            if d <= _linear_tolerance(geometry) {
                depth = None;
            }
        }
        (axis, depth)
    };
    let mut out = JsonMap::new();
    out.insert(
        "depth_mm".to_string(),
        depth
            .map(|d| Value::from(py_round(d, 6)))
            .unwrap_or(Value::Null),
    );
    out.insert(
        "part_extent_mm".to_string(),
        axis.and_then(|ax| part_extent(geometry, Some(ax)))
            .map(Value::Object)
            .unwrap_or(Value::Null),
    );
    out
}

// py: classifier/manufacturing.py::_operation_flow @ 60686dc582f8
pub fn _operation_flow(
    family: ProcessFamily,
    features: &JsonMap<String, Value>,
    spin_test: &JsonMap<String, Value>,
    unfold_test: &JsonMap<String, Value>,
    issues: &[JsonMap<String, Value>],
    sheet_analysis: Option<&JsonMap<String, Value>>,
) -> Vec<JsonMap<String, Value>> {
    let mut operations: Vec<JsonMap<String, Value>> = Vec::new();

    let add = |ops: &mut Vec<JsonMap<String, Value>>,
               operation: String,
               process: &str,
               feature_ids: Vec<Value>,
               rationale: String| {
        let mut entry = JsonMap::new();
        entry.insert("sequence".to_string(), Value::from(ops.len() + 1));
        entry.insert("operation".to_string(), Value::String(operation));
        entry.insert(
            "process_family".to_string(),
            Value::String(process.to_string()),
        );
        entry.insert("feature_ids".to_string(), Value::Array(feature_ids));
        entry.insert("rationale".to_string(), Value::String(rationale));
        ops.push(entry);
    };

    let collect_ids = |key: &str| -> Vec<Value> {
        features
            .get(key)
            .and_then(Value::as_array)
            .map(|arr| {
                arr.iter()
                    .filter_map(|v| v.as_object().and_then(|o| o.get("id")).cloned())
                    .collect()
            })
            .unwrap_or_default()
    };

    let hole_ids = collect_ids("holes");
    let pocket_ids = collect_ids("pockets");
    let cutout_ids = collect_ids("through_cutouts");

    match family {
        ProcessFamily::TURNING => {
            let stock_hint = spin_test.get("stock_form_hint").and_then(Value::as_str);
            let stock = match stock_hint {
                Some("hex_bar") => "hex bar",
                Some("polygon_bar") => "polygon bar",
                _ => "round stock",
            };
            add(
                &mut operations,
                format!("Prepare {stock}"),
                "turning",
                Vec::new(),
                "Use stock around the detected axial features.".to_string(),
            );
            add(
                &mut operations,
                "Face and establish the turning datum".to_string(),
                "turning",
                Vec::new(),
                "Create the axial reference surfaces.".to_string(),
            );
            add(
                &mut operations,
                "Rough and finish rotational surfaces".to_string(),
                "turning",
                Vec::new(),
                "Produce the detected coaxial outer and inner profiles.".to_string(),
            );
            if !hole_ids.is_empty() {
                add(
                    &mut operations,
                    "Drill or bore coaxial holes".to_string(),
                    "turning",
                    hole_ids,
                    "Produce internal cylindrical features aligned with the turning axis."
                        .to_string(),
                );
            }
        }
        ProcessFamily::TURN_MILL => {
            add(
                &mut operations,
                "Prepare round stock".to_string(),
                "turning",
                Vec::new(),
                "Use stock around the rotational base.".to_string(),
            );
            add(
                &mut operations,
                "Face, rough, and finish the rotational base".to_string(),
                "turning",
                Vec::new(),
                "Complete lathe-accessible geometry first.".to_string(),
            );
            if !hole_ids.is_empty() {
                add(
                    &mut operations,
                    "Index and drill non-axisymmetric holes".to_string(),
                    "turn_mill",
                    hole_ids,
                    "Produce holes that require live tooling or a secondary milling setup."
                        .to_string(),
                );
            }
            if !pocket_ids.is_empty() || !cutout_ids.is_empty() {
                let mut combined = pocket_ids;
                combined.extend(cutout_ids);
                add(
                    &mut operations,
                    "Mill pockets, slots, and cutouts".to_string(),
                    "turn_mill",
                    combined,
                    "Produce the remaining non-axisymmetric cuts.".to_string(),
                );
            }
        }
        ProcessFamily::SHEET_METAL => {
            let operation_mode = sheet_analysis
                .and_then(|s| s.get("operation_mode"))
                .and_then(Value::as_str);
            add(
                &mut operations,
                "Cut the flat blank and profile".to_string(),
                "sheet_metal",
                Vec::new(),
                "Create the developable flat pattern.".to_string(),
            );
            if !hole_ids.is_empty() || !cutout_ids.is_empty() {
                let mut combined = hole_ids;
                combined.extend(cutout_ids);
                add(
                    &mut operations,
                    "Cut holes and internal openings".to_string(),
                    "sheet_metal",
                    combined,
                    "Create openings before forming where geometry permits.".to_string(),
                );
            }
            let sheet_empty = sheet_analysis.map(|s| s.is_empty()).unwrap_or(true);
            let bend_pair_count = unfold_test
                .get("bend_pair_count")
                .and_then(Value::as_i64)
                .unwrap_or(0);
            if matches!(operation_mode, Some("bend_only" | "cut_and_bend"))
                || (sheet_empty && bend_pair_count > 0)
            {
                let mut bend_ids: Vec<Value> = Vec::new();
                if let Some(blanks) = sheet_analysis
                    .and_then(|s| s.get("blanks"))
                    .and_then(Value::as_array)
                {
                    for blank in blanks {
                        if let Some(bends) = blank
                            .as_object()
                            .and_then(|b| b.get("bends"))
                            .and_then(Value::as_array)
                        {
                            for bend in bends {
                                if let Some(bid) = bend
                                    .as_object()
                                    .and_then(|b| b.get("id"))
                                    .filter(|v| value_is_truthy(v))
                                {
                                    bend_ids.push(bid.clone());
                                }
                            }
                        }
                    }
                }
                add(
                    &mut operations,
                    "Form the detected bends".to_string(),
                    "sheet_metal",
                    bend_ids,
                    "Create the folded nominal shape; tooling-specific bend order is not inferred."
                        .to_string(),
                );
            }
        }
        ProcessFamily::MILLING => {
            add(
                &mut operations,
                "Prepare rectangular stock".to_string(),
                "milling",
                Vec::new(),
                "Use stock around the detected bounding envelope.".to_string(),
            );
            add(
                &mut operations,
                "Face and establish machining datums".to_string(),
                "milling",
                Vec::new(),
                "Bring the stock to the required envelope and establish references.".to_string(),
            );
            if !hole_ids.is_empty() {
                let through_count = features
                    .get("holes")
                    .and_then(Value::as_array)
                    .map(|arr| {
                        arr.iter()
                            .filter(|item| {
                                item.as_object()
                                    .and_then(|o| o.get("kind"))
                                    .and_then(Value::as_str)
                                    == Some("through_hole")
                            })
                            .count()
                    })
                    .unwrap_or(0);
                let hlen = hole_ids.len();
                add(
                    &mut operations,
                    "Drill cylindrical holes".to_string(),
                    "milling",
                    hole_ids,
                    format!(
                        "Produce {hlen} detected hole(s), including {through_count} through hole(s)."
                    ),
                );
            }
            if !pocket_ids.is_empty() {
                let plen = pocket_ids.len();
                add(
                    &mut operations,
                    "Rough and finish blind pockets".to_string(),
                    "milling",
                    pocket_ids,
                    format!("Remove and finish {plen} detected blind pocket(s)."),
                );
            }
            if !cutout_ids.is_empty() {
                let clen = cutout_ids.len();
                add(
                    &mut operations,
                    "Mill through cutouts".to_string(),
                    "milling",
                    cutout_ids,
                    format!("Produce {clen} detected through cutout(s)."),
                );
            }
        }
        ProcessFamily::MILL_5AXIS => {
            add(
                &mut operations,
                "Prepare billet stock".to_string(),
                "mill_5axis",
                Vec::new(),
                "Use billet or round stock sized around the part envelope for 5-axis workholding."
                    .to_string(),
            );
            add(
                &mut operations,
                "Rough and finish 5-axis indexed and simultaneous surfaces".to_string(),
                "mill_5axis",
                Vec::new(),
                "Machine multi-angle 3+2 features and simultaneous sculpted surfaces on a 5-axis machining center."
                    .to_string(),
            );
        }
        _ => {}
    }

    if let Some(mfeats) = spin_test
        .get("manufacturing_features")
        .and_then(Value::as_array)
    {
        for fval in mfeats {
            let Some(feature) = fval.as_object() else {
                continue;
            };
            let Some(kind) = feature.get("kind").and_then(Value::as_str) else {
                continue;
            };
            if !matches!(kind, "gear_teeth" | "knurl") {
                continue;
            }
            let knurl = kind == "knurl";
            add(
                &mut operations,
                if knurl {
                    "Knurl the grip surface"
                } else {
                    "Hob or cut the gear teeth"
                }
                .to_string(),
                if knurl { "turning" } else { "gear_cutting" },
                vec![feature.get("id").cloned().unwrap_or(Value::Null)],
                if knurl {
                    "Produce the detected knurl pattern."
                } else {
                    "Produce the detected gear teeth with a secondary process."
                }
                .to_string(),
            );
            if let Some(last) = operations.last_mut() {
                last.insert("kind".to_string(), Value::String(kind.to_string()));
                last.insert(
                    "N".to_string(),
                    feature.get("N").cloned().unwrap_or(Value::Null),
                );
                last.insert(
                    "pitch_diameter_estimate_mm".to_string(),
                    feature
                        .get("pitch_diameter_estimate_mm")
                        .cloned()
                        .unwrap_or(Value::Null),
                );
                last.insert(
                    "face_width_mm".to_string(),
                    feature.get("face_width_mm").cloned().unwrap_or(Value::Null),
                );
                last.insert(
                    "process_gap".to_string(),
                    Value::String(
                        if knurl {
                            "knurling"
                        } else {
                            "hobbing_or_gear_cutting"
                        }
                        .to_string(),
                    ),
                );
                if knurl {
                    for key in ["form", "pitch_mm", "tooth_depth_mm"] {
                        last.insert(
                            key.to_string(),
                            feature.get(key).cloned().unwrap_or(Value::Null),
                        );
                    }
                }
            }
        }
    }

    if let Some(sec_ops) = spin_test
        .get("shaft_routing_evidence")
        .and_then(Value::as_object)
        .and_then(|s| s.get("secondary_operations"))
        .and_then(Value::as_array)
    {
        for fval in sec_ops {
            if let Some(feature) = fval.as_object() {
                let op_str = feature
                    .get("operation")
                    .and_then(Value::as_str)
                    .unwrap_or_default()
                    .to_string();
                add(
                    &mut operations,
                    op_str,
                    "secondary",
                    Vec::new(),
                    "Verify the tools, workholding, and machine capability.".to_string(),
                );
                if let Some(last) = operations.last_mut() {
                    for key in ["kind", "face_ids", "capability_status", "process_gap"] {
                        if let Some(v) = feature.get(key) {
                            last.insert(key.to_string(), v.clone());
                        }
                    }
                }
            }
        }
    }

    let mut secondary_set: BTreeSet<String> = BTreeSet::new();
    for issue in issues {
        if let Some(alts) = issue.get("alternatives").and_then(Value::as_array) {
            for alt_val in alts {
                if let Some(alt) = alt_val.as_object() {
                    if alt.get("kind").and_then(Value::as_str) == Some("secondary_process") {
                        if let Some(lbl) = alt.get("label").and_then(Value::as_str) {
                            secondary_set.insert(lbl.to_string());
                        }
                    }
                }
            }
        }
    }
    if !secondary_set.is_empty() {
        let secondary_vec: Vec<String> = secondary_set.into_iter().collect();
        let issue_ids: Vec<Value> = issues
            .iter()
            .map(|i| i.get("id").cloned().unwrap_or(Value::Null))
            .collect();
        add(
            &mut operations,
            "Apply required secondary process".to_string(),
            "secondary",
            issue_ids,
            secondary_vec.join(" "),
        );
    }

    add(
        &mut operations,
        "Deburr and inspect nominal geometry".to_string(),
        family.as_str(),
        Vec::new(),
        "Remove process burrs and verify the completed feature geometry.".to_string(),
    );
    operations
}

// py: classifier/manufacturing.py::_closed_internal_cavities @ 93639209b25d
pub fn _closed_internal_cavities(
    geometry: &StepGeometry,
    outer_planes: &BTreeSet<i64>,
) -> Vec<JsonMap<String, Value>> {
    let neighbors = _face_neighbors(geometry);
    let all_ids: BTreeSet<i64> = (0..geometry.face_features.len() as i64).collect();
    let components = _components(&all_ids, &neighbors);
    if components.len() <= 1 {
        return Vec::new();
    }
    let mut exterior: Vec<&BTreeSet<i64>> = components
        .iter()
        .filter(|comp| !comp.is_disjoint(outer_planes))
        .collect();
    if exterior.is_empty() {
        if let Some(largest) = sc_py::py_max_by_key(components.iter(), |c| {
            let s: f64 = c
                .iter()
                .map(|&idx| geometry.face_features[idx as usize].area)
                .sum();
            PyFloat(s)
        }) {
            exterior.push(largest);
        }
    }
    let mut exterior_faces: BTreeSet<i64> = BTreeSet::new();
    for comp in exterior {
        exterior_faces.extend(comp.iter().copied());
    }
    let mut cavities: Vec<JsonMap<String, Value>> = Vec::new();
    let mut number = 0usize;
    for component in &components {
        if !component.is_disjoint(&exterior_faces) {
            continue;
        }
        number += 1;
        let mut edge_ids: BTreeSet<i64> = BTreeSet::new();
        for &face_id in component {
            if let Some(edges) = geometry.face_edges.get(&face_id) {
                edge_ids.extend(edges.iter().copied());
            }
        }
        let mut entry = JsonMap::new();
        entry.insert(
            "id".to_string(),
            Value::String(format!("closed_cavity:{number}")),
        );
        entry.insert(
            "face_ids".to_string(),
            serde_json::json!(component.iter().copied().collect::<Vec<_>>()),
        );
        entry.insert(
            "edge_ids".to_string(),
            serde_json::json!(edge_ids.into_iter().collect::<Vec<_>>()),
        );
        cavities.push(entry);
    }
    cavities
}

// py: classifier/manufacturing.py::_outer_planar_faces @ 144dd49794a6
pub fn _outer_planar_faces(geometry: &StepGeometry) -> BTreeSet<i64> {
    let tolerance = _linear_tolerance(geometry);
    geometry
        .face_features
        .iter()
        .filter(|face| {
            face.surface_type == "plane"
                && face
                    .normal
                    .map(|n| _face_on_projected_bound(geometry, face, n, tolerance))
                    .unwrap_or(false)
        })
        .map(|face| face.index)
        .collect()
}

// py: classifier/manufacturing.py::_face_on_projected_bound @ f409cc821645
pub fn _face_on_projected_bound(
    geometry: &StepGeometry,
    face: &FaceFeature,
    direction: (f64, f64, f64),
    tolerance: f64,
) -> bool {
    let (Some(bmin), Some(bmax)) = (geometry.bounds_min, geometry.bounds_max) else {
        return false;
    };
    let (low, high) = _projected_bounds(bmin, bmax, direction);
    let value = _dot(face.center, direction);
    (value - low).abs() <= tolerance || (value - high).abs() <= tolerance
}

// py: classifier/manufacturing.py::_projected_bounds @ 21400009c433
pub fn _projected_bounds(
    minimum: (f64, f64, f64),
    maximum: (f64, f64, f64),
    direction: (f64, f64, f64),
) -> (f64, f64) {
    let mut low = f64::INFINITY;
    let mut high = f64::NEG_INFINITY;
    for x in [minimum.0, maximum.0] {
        for y in [minimum.1, maximum.1] {
            for z in [minimum.2, maximum.2] {
                let v = _dot((x, y, z), direction);
                if v < low {
                    low = v;
                }
                if v > high {
                    high = v;
                }
            }
        }
    }
    (low, high)
}

// py: classifier/manufacturing.py::_sharp_edges_between @ a0625d865386
pub fn _sharp_edges_between(geometry: &StepGeometry, wall_ids: &BTreeSet<i64>) -> Vec<i64> {
    if !geometry.face_edges.is_empty() {
        let mut candidate_eids: BTreeSet<i64> = BTreeSet::new();
        for &fid in wall_ids {
            if let Some(eids) = geometry.face_edges.get(&fid) {
                candidate_eids.extend(eids.iter().copied());
            }
        }
        return candidate_eids
            .into_iter()
            .filter_map(|eid| {
                let edge = geometry.edge_features.get(eid as usize)?;
                if edge.index == eid
                    && edge.curve_type == "line"
                    && edge.face_ids.len() == 2
                    && edge.face_ids.iter().all(|fid| wall_ids.contains(fid))
                    && _faces_form_corner(geometry, edge.face_ids[0], edge.face_ids[1], Some(edge))
                {
                    Some(edge.index)
                } else {
                    None
                }
            })
            .collect();
    }
    geometry
        .edge_features
        .iter()
        .filter(|edge| {
            edge.curve_type == "line"
                && edge.face_ids.len() == 2
                && edge.face_ids.iter().all(|fid| wall_ids.contains(fid))
                && _faces_form_corner(geometry, edge.face_ids[0], edge.face_ids[1], Some(edge))
        })
        .map(|edge| edge.index)
        .collect()
}

/// The sharp edges of a cutout that an end mill cannot make (no Python counterpart).
///
/// A square edge between a wall and an open floor is the bottom edge of an end mill that stands on
/// the floor: the floor of a slot or a step that is open to one side. Only an edge between faces
/// that the rest of the cutout closes off (the corner of a window) keeps the cutter radius.
fn _sharp_cutout_edges(geometry: &StepGeometry, component: &BTreeSet<i64>) -> Vec<i64> {
    let neighbors = _face_neighbors(geometry);
    _sharp_cutout_edges_with_neighbors(geometry, component, &neighbors)
}

fn _sharp_cutout_edges_with_neighbors(
    geometry: &StepGeometry,
    component: &BTreeSet<i64>,
    neighbors: &BTreeMap<i64, BTreeSet<i64>>,
) -> Vec<i64> {
    let lin_tol = _linear_tolerance(geometry);
    // Round walls next to the cutout close it too (a D-shaped window), but a hole along the tool
    // axis does not.
    let round: BTreeSet<i64> = component
        .iter()
        .flat_map(|id| neighbors.get(id).into_iter().flatten().copied())
        .filter(|&id| geometry.face_features[id as usize].surface_type != "plane")
        .collect();
    // No face of the cutout stands in front of this face and looks back at it.
    let open = |face: &FaceFeature| -> bool {
        let Some(out) = face.oriented_normal else {
            return false;
        };
        !component.iter().any(|&id| {
            let other = &geometry.face_features[id as usize];
            id != face.index
                && _dot(_subtract(other.center, face.center), out) > lin_tol
                && other.oriented_normal.map_or(true, |n| _dot(n, out) < -1e-6)
        }) && !round.iter().any(|&id| {
            let other = &geometry.face_features[id as usize];
            _dot(_subtract(other.center, face.center), out) > lin_tol
                && other
                    .axis_direction
                    .map_or(true, |axis| _dot(axis, out).abs() < 1.0 - 1e-6)
        })
    };
    _sharp_edges_between(geometry, component)
        .into_iter()
        .filter(|&edge_id| {
            let edge = &geometry.edge_features[edge_id as usize];
            let first = &geometry.face_features[edge.face_ids[0] as usize];
            let second = &geometry.face_features[edge.face_ids[1] as usize];
            let square = match (first.normal, second.normal) {
                (Some(n1), Some(n2)) => _dot(n1, n2).abs() <= 1e-6,
                _ => false,
            };
            !(square && (open(first) || open(second)))
        })
        .collect()
}

// py: classifier/manufacturing.py::_faces_form_corner @ 52d5c4fe02dc
pub fn _faces_form_corner(
    geometry: &StepGeometry,
    first_id: i64,
    second_id: i64,
    edge: Option<&crate::models::EdgeFeature>,
) -> bool {
    let first = &geometry.face_features[first_id as usize];
    let second = &geometry.face_features[second_id as usize];
    if let Some(e) = edge {
        if let Some(conv) = e.convexity.as_deref() {
            if conv != "concave" {
                return false;
            }
        }
    }
    first.surface_type == "plane"
        && second.surface_type == "plane"
        && match (first.normal, second.normal) {
            (Some(n1), Some(n2)) => _dot(n1, n2).abs() < 0.995,
            _ => false,
        }
}

// py: classifier/manufacturing.py::_face_neighbors @ 7ff11472202d
pub fn _face_neighbors(geometry: &StepGeometry) -> BTreeMap<i64, BTreeSet<i64>> {
    let mut neighbors: BTreeMap<i64, BTreeSet<i64>> = BTreeMap::new();
    for &(first, second) in &geometry.face_adjacency {
        neighbors.entry(first).or_default().insert(second);
        neighbors.entry(second).or_default().insert(first);
    }
    neighbors
}

// py: classifier/manufacturing.py::_components @ adebaff45ec9
pub fn _components(
    candidates: &BTreeSet<i64>,
    neighbors: &BTreeMap<i64, BTreeSet<i64>>,
) -> Vec<BTreeSet<i64>> {
    let mut remaining = candidates.clone();
    let mut components: Vec<BTreeSet<i64>> = Vec::new();
    while let Some(&start) = remaining.iter().next() {
        let mut queue: VecDeque<i64> = VecDeque::new();
        queue.push_back(start);
        let mut component: BTreeSet<i64> = BTreeSet::new();
        while let Some(current) = queue.pop_front() {
            if component.contains(&current) || !candidates.contains(&current) {
                continue;
            }
            component.insert(current);
            if let Some(nbrs) = neighbors.get(&current) {
                for &n in nbrs {
                    if candidates.contains(&n) {
                        queue.push_back(n);
                    }
                }
            }
        }
        for id in &component {
            remaining.remove(id);
        }
        components.push(component);
    }
    components
}

// py: classifier/manufacturing.py::_parallel_faces @ 6947b42028ff
pub fn _parallel_faces(geometry: &StepGeometry, first_id: i64, second_id: i64) -> bool {
    let first = &geometry.face_features[first_id as usize];
    let second = &geometry.face_features[second_id as usize];
    match (first.normal, second.normal) {
        (Some(n1), Some(n2)) => _dot(n1, n2).abs() >= 1.0 - 1e-6,
        _ => false,
    }
}

// py: classifier/manufacturing.py::_linear_tolerance @ af0b2a39f1b9
pub fn _linear_tolerance(geometry: &StepGeometry) -> f64 {
    let (Some(bmin), Some(bmax)) = (geometry.bounds_min, geometry.bounds_max) else {
        return 1e-8;
    };
    let diagonal =
        ((bmax.0 - bmin.0).powi(2) + (bmax.1 - bmin.1).powi(2) + (bmax.2 - bmin.2).powi(2)).sqrt();
    (diagonal * 1e-6).max(1e-8)
}

// py: classifier/manufacturing.py::_dot @ 20b1eaabafaf
pub fn _dot(first: (f64, f64, f64), second: (f64, f64, f64)) -> f64 {
    first.0 * second.0 + first.1 * second.1 + first.2 * second.2
}

// py: classifier/manufacturing.py::_subtract @ fbba3bdfd4fe
pub fn _subtract(first: (f64, f64, f64), second: (f64, f64, f64)) -> (f64, f64, f64) {
    (first.0 - second.0, first.1 - second.1, first.2 - second.2)
}

// py: classifier/manufacturing.py::_family_label @ ad15d392739c
pub fn _family_label(family: ProcessFamily) -> &'static str {
    match family {
        ProcessFamily::TURNING => "Turning",
        ProcessFamily::TURN_MILL => "Turn + Mill",
        ProcessFamily::SHEET_METAL => "Sheet Metal",
        ProcessFamily::MILLING => "Milling",
        ProcessFamily::MILL_5AXIS => "5-Axis Milling",
        ProcessFamily::AMBIGUOUS => "Ambiguous",
        ProcessFamily::SECTION => "Section",
    }
}
