//! The laser through profile of a plate and the features that remain for the mill (step-classifier#332).

use std::collections::BTreeSet;
use std::sync::Arc;

use sc_occ::gp::{gp_Dir, gp_Pln, gp_Pnt, gp_Trsf, gp_Vec};
use sc_occ::BRepAdaptor::{BRepAdaptor_Curve, BRepAdaptor_Surface};
use sc_occ::BRepAlgoAPI::{BRepAlgoAPI_Common, BRepAlgoAPI_Fuse};
use sc_occ::BRepBuilderAPI::{BRepBuilderAPI_MakeFace, BRepBuilderAPI_Transform};
use sc_occ::BRepClass::BRepClass_FaceClassifier;
use sc_occ::BRepGProp::brepgprop;
use sc_occ::BRepPrimAPI::BRepPrimAPI_MakePrism;
use sc_occ::BRepTools::{breptools, BRepTools_WireExplorer};
use sc_occ::GProp::GProp_GProps;
use sc_occ::GeomAbs::GeomAbs_CurveType;
use sc_occ::ShapeUpgrade::ShapeUpgrade_UnifySameDomain;
use sc_occ::TopAbs::{TopAbs_FACE, TopAbs_ON, TopAbs_REVERSED, TopAbs_WIRE};
use sc_occ::TopExp::TopExp_Explorer;
use sc_occ::TopTools::TopTools_ListOfShape;
use sc_occ::TopoDS::{topods, TopoDS_Face, TopoDS_Shape};
use sc_py::{py_max_by_key, py_round, py_round0, py_sum_f64, IndexMap, JsonMap, PyFloat, Value};

use crate::boundary_extent::boundary_interval;
use crate::contour_sources::_edge_lookup;
use crate::models::{FaceFeature, StepGeometry};
use crate::profile_geometry::{cross, dot, unit};

pub const THROUGH_PROFILE_VERSION: i64 = 1;
pub const THROUGH_PROFILE_ALGORITHM: &str = "plane_section_union_with_prism_containment/v1";
pub const CAPABILITY: &str = "through_profile_v1";

// Containment of the part in the prism of the profile: the volume of their common part must be the
// part volume to this fraction (Boolean tolerance, not a manufacturing limit).
const _CONTAINMENT_FRACTION: f64 = 1e-4;
// A section just inside a face limit, as a fraction of the plate thickness.
const _INSIDE_LIMIT_FRACTION: f64 = 1e-3;
// Distance (mm) within which a projected wall point is on the profile boundary.
const _ON_BOUNDARY_MM: f64 = 1e-3;

const _ADJ_CACHE_KEY: &str = "_through_profile_adjacency";

/// Canonicalize a plate normal so opposite skin faces (e.g. top `(0, 0, +1)` vs
/// bottom `(0, 0, -1)`) always resolve to the same top-facing viewing direction.
///
/// Prefers `+Z`, then `+Y`, then `+X`.
pub fn canonical_plate_axis(n: (f64, f64, f64)) -> (f64, f64, f64) {
    let flip = if n.2.abs() > 1e-6 {
        n.2 < 0.0
    } else if n.1.abs() > 1e-6 {
        n.1 < 0.0
    } else {
        n.0 < 0.0
    };
    let clean = |v: f64| if v == 0.0 { 0.0 } else { v };
    if flip {
        (clean(-n.0), clean(-n.1), clean(-n.2))
    } else {
        (clean(n.0), clean(n.1), clean(n.2))
    }
}

/// Build an orthonormal, right-handed 2D projection frame `(x_axis, y_axis)` for
/// a plate whose viewing normal is `axis`, guaranteeing `cross(x_axis, y_axis) == +axis`.
///
/// - Near-horizontal plates (`|axis.z| >= 0.9`): projects `+X = (1, 0, 0)` onto the
///   plate plane as `x_axis` and sets `y_axis = cross(axis, x_axis)`. For
///   `axis = (0, 0, +1)` this yields `x = (1, 0, 0)`, `y = (0, 1, 0)` — exact 1:1
///   upright right-reading `(X, Y)` without spurious 90° rotation or mirroring.
/// - Near-vertical / tilted plates (`|axis.z| < 0.9`): projects `+Z = (0, 0, 1)` onto
///   the plate plane as `y_axis` (`+Z` always UP) and sets `x_axis = cross(y_axis, axis)`.
pub fn plate_projection_frame(axis: (f64, f64, f64)) -> ((f64, f64, f64), (f64, f64, f64)) {
    let axis = unit(axis).unwrap_or((0.0, 0.0, 1.0));
    let clean = |v: (f64, f64, f64)| {
        (
            if v.0 == 0.0 { 0.0 } else { v.0 },
            if v.1 == 0.0 { 0.0 } else { v.1 },
            if v.2 == 0.0 { 0.0 } else { v.2 },
        )
    };
    if axis.2.abs() >= 0.9 {
        let ref_x = (1.0, 0.0, 0.0);
        let d = dot(ref_x, axis);
        let proj = (
            ref_x.0 - d * axis.0,
            ref_x.1 - d * axis.1,
            ref_x.2 - d * axis.2,
        );
        let x_axis = unit(proj).unwrap_or((1.0, 0.0, 0.0));
        let y_axis = unit(cross(axis, x_axis)).unwrap_or((0.0, 1.0, 0.0));
        (clean(x_axis), clean(y_axis))
    } else {
        let ref_z = (0.0, 0.0, 1.0);
        let d = dot(ref_z, axis);
        let proj = (
            ref_z.0 - d * axis.0,
            ref_z.1 - d * axis.1,
            ref_z.2 - d * axis.2,
        );
        let y_axis = unit(proj).unwrap_or((0.0, 0.0, 1.0));
        let x_axis = unit(cross(y_axis, axis)).unwrap_or((1.0, 0.0, 0.0));
        (clean(x_axis), clean(y_axis))
    }
}

fn dist2(a: [f64; 2], b: [f64; 2]) -> f64 {
    sc_py::py_hypot(a[0] - b[0], a[1] - b[1])
}

fn dist3(a: (f64, f64, f64), b: (f64, f64, f64)) -> f64 {
    // Python math.dist (CPython vector_norm), not sqrt(dx*dx + dy*dy + dz*dz).
    sc_py::py_dist(&[a.0, a.1, a.2], &[b.0, b.1, b.2])
}

// py: classifier/through_profile.py::through_profile @ 54dac2b97d82
pub fn through_profile(
    geometry: &StepGeometry,
    unfold_details: Option<&JsonMap<String, Value>>,
) -> Option<JsonMap<String, Value>> {
    let empty_details = JsonMap::new();
    let details = unfold_details.unwrap_or(&empty_details);
    let rolled_truthy = details.get("rolled_shell").is_some_and(|v| match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().is_some_and(|f| f != 0.0),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    });
    if geometry.shape.is_none() || geometry.body_count != 1 || rolled_truthy {
        return None;
    }
    let bend_pair_count = details
        .get("bend_pair_count")
        .and_then(|v| v.as_i64())
        .unwrap_or(0);
    let sharp_bend_count = details
        .get("sharp_bend_count")
        .and_then(|v| v.as_i64())
        .unwrap_or(0);
    if bend_pair_count != 0 || sharp_bend_count != 0 {
        return None;
    }
    if details.get("flat_profile_verified") != Some(&Value::Bool(false)) {
        return None;
    }
    let (axis, span, thickness, skins) = _plate(geometry, details)?;
    let (u_dir, v_dir) = plate_projection_frame(axis);
    for direction in [u_dir, v_dir] {
        let side = boundary_interval(geometry, direction, None)?;
        if !(thickness < side.1 - side.0 - 1e-6) {
            return None;
        }
    }

    let mut profile: Option<TopoDS_Face> = None;
    for limits in [false, true] {
        let levels = _section_levels(geometry, axis, span, limits);
        if let Some(candidate) = _profile_face(geometry, axis, span, &levels) {
            if _contains_part(geometry, &candidate, axis, thickness) {
                profile = Some(candidate);
                break;
            }
        }
    }
    let profile = profile?;
    let on_boundary = _boundary_classifier(&profile, axis, span.0);
    let outline = _outline_face(&profile)?;
    let on_outline = _boundary_classifier(&outline, axis, span.0);
    let (walls, residual) = _walls_and_residual_faces(geometry, axis, span, &skins, &on_boundary);
    if residual.is_empty() {
        return None;
    }
    let features = _residual_features(geometry, axis, span, &residual, &walls, &on_outline);
    let pattern = _flat_pattern(geometry, &profile, axis, span.0, &walls)?;
    let sides = _plate_sides(&pattern)?;
    if !(thickness < sides.0.min(sides.1) - 1e-6) {
        return None;
    }
    let mut out = JsonMap::new();
    out.insert("version".to_string(), Value::from(THROUGH_PROFILE_VERSION));
    out.insert(
        "algorithm".to_string(),
        Value::String(THROUGH_PROFILE_ALGORITHM.to_string()),
    );
    out.insert(
        "thickness_mm".to_string(),
        serde_json::json!(py_round(thickness, 6)),
    );
    out.insert(
        "normal".to_string(),
        serde_json::json!([
            py_round(axis.0, 9),
            py_round(axis.1, 9),
            py_round(axis.2, 9),
        ]),
    );
    let skin_ids: Vec<i64> = skins.into_iter().collect();
    let wall_ids: Vec<i64> = walls.into_iter().collect();
    out.insert("skin_face_ids".to_string(), serde_json::json!(skin_ids));
    out.insert(
        "laser_wall_face_ids".to_string(),
        serde_json::json!(wall_ids),
    );
    out.insert(
        "profile".to_string(),
        Value::Object(_profile_summary(&pattern)),
    );
    out.insert("flat_pattern".to_string(), Value::Object(pattern));
    out.insert("residual_features".to_string(), serde_json::json!(features));
    Some(out)
}

// py: classifier/through_profile.py::_plate @ 9710684b05a3
pub fn _plate(
    geometry: &StepGeometry,
    details: &JsonMap<String, Value>,
) -> Option<((f64, f64, f64), (f64, f64), f64, BTreeSet<i64>)> {
    let pairs = details.get("pairs").and_then(|v| v.as_array())?;
    let thickness = details.get("dominant_thickness").and_then(|v| v.as_f64())?;
    if pairs.is_empty()
        || pairs
            .iter()
            .any(|pair| pair.get("kind").and_then(|v| v.as_str()) != Some("plane"))
    {
        return None;
    }
    let first_idx = pairs[0].get("first").and_then(|v| v.as_i64())? as usize;
    let first_normal = geometry.face_features.get(first_idx)?.normal?;
    let axis = canonical_plate_axis(unit(first_normal)?);
    let span = boundary_interval(geometry, axis, None)?;
    if thickness <= 0.0 {
        return None;
    }
    let tolerance = (thickness * 1e-6).max(1e-4);
    if (span.1 - span.0 - thickness).abs() > tolerance {
        return None;
    }
    let mut skins: BTreeSet<i64> = BTreeSet::new();
    let mut has_bottom = false;
    let mut has_top = false;
    for face in &geometry.face_features {
        if face.surface_type != "plane" {
            continue;
        }
        let Some(normal) = face.normal.and_then(unit) else {
            continue;
        };
        if dot(normal, axis).abs() < 1.0 - 1e-6 {
            continue;
        }
        let level = dot(face.center, axis);
        if (level - span.0).abs() <= tolerance {
            skins.insert(face.index);
            has_bottom = true;
        }
        if (level - span.1).abs() <= tolerance {
            skins.insert(face.index);
            has_top = true;
        }
    }
    if has_bottom && has_top {
        Some((axis, span, thickness, skins))
    } else {
        None
    }
}

// py: classifier/through_profile.py::_face_shapes @ 82b58b99d180
pub fn _face_shapes(geometry: &StepGeometry) -> Vec<TopoDS_Face> {
    let mut faces = Vec::new();
    let Some(shape) = geometry.shape_ref() else {
        return faces;
    };
    if let Ok(mut explorer) = TopExp_Explorer::new(shape, TopAbs_FACE) {
        while explorer.More() {
            if let Ok(cur) = explorer.Current() {
                if let Ok(face) = topods::Face(&cur) {
                    faces.push(face);
                }
            }
            explorer.Next();
        }
    }
    faces
}

// py: classifier/through_profile.py::_section_levels @ b759d0aafd40
pub fn _section_levels(
    geometry: &StepGeometry,
    axis: (f64, f64, f64),
    span: (f64, f64),
    limits: bool,
) -> Vec<f64> {
    let mut values: Vec<f64> = vec![span.0, span.1];
    for face in &geometry.face_features {
        if let Some((lo, hi)) = boundary_interval(geometry, axis, Some(face)) {
            values.push(lo.max(span.0).min(span.1));
            values.push(hi.max(span.0).min(span.1));
        }
    }
    values.sort_by(|a, b| PyFloat(*a).cmp(&PyFloat(*b)));
    let tolerance = ((span.1 - span.0) * 1e-6).max(1e-4);
    let mut ordered = vec![values[0]];
    for &value in &values[1..] {
        if value - *ordered.last().unwrap() > tolerance {
            ordered.push(value);
        }
    }
    if let Some(last) = ordered.last_mut() {
        *last = span.1;
    }
    let inside = (span.1 - span.0) * _INSIDE_LIMIT_FRACTION;
    let mut level_set: BTreeSet<PyFloat> = BTreeSet::new();
    for pair in ordered.windows(2) {
        let (low, high) = (pair[0], pair[1]);
        level_set.insert(PyFloat((low + high) / 2.0));
        if limits && high - low > 2.0 * inside {
            level_set.insert(PyFloat(low + inside));
            level_set.insert(PyFloat(high - inside));
        }
    }
    level_set.into_iter().map(|v| v.0).collect()
}

// py: classifier/through_profile.py::_profile_face @ 20545b596c12
pub fn _profile_face(
    geometry: &StepGeometry,
    axis: (f64, f64, f64),
    span: (f64, f64),
    levels: &[f64],
) -> Option<TopoDS_Face> {
    let shape = geometry.shape_ref()?;
    let lows = geometry.bounds_min?;
    let highs = geometry.bounds_max?;
    let reach = dist3(lows, highs) + 1.0;
    let centre = (
        (lows.0 + highs.0) / 2.0,
        (lows.1 + highs.1) / 2.0,
        (lows.2 + highs.2) / 2.0,
    );
    let offset = dot(centre, axis);
    let mut sections: Vec<TopoDS_Shape> = Vec::new();
    let dir = gp_Dir::new(axis.0, axis.1, axis.2).ok()?;
    for &level in levels {
        let point = gp_Pnt::new(
            centre.0 + (level - offset) * axis.0,
            centre.1 + (level - offset) * axis.1,
            centre.2 + (level - offset) * axis.2,
        );
        let plane = gp_Pln::new(&point, &dir);
        let mut mk_face =
            BRepBuilderAPI_MakeFace::from_pln_bounds(&plane, -reach, reach, -reach, reach).ok()?;
        let section_plane = mk_face.Face().ok()?;
        let cut = BRepAlgoAPI_Common::new(shape, &section_plane).ok()?;
        if !cut.IsDone() {
            return None;
        }
        let cut_shape = cut.Shape().ok()?;
        let mut move_trsf = gp_Trsf::new();
        let shift = span.0 - level;
        let vec = gp_Vec::new(shift * axis.0, shift * axis.1, shift * axis.2);
        move_trsf.SetTranslation(&vec).ok()?;
        let mut trsf = BRepBuilderAPI_Transform::new(&cut_shape, &move_trsf, true).ok()?;
        sections.push(trsf.Shape().ok()?);
    }
    if sections.is_empty() {
        return None;
    }
    let mut arguments = TopTools_ListOfShape::new();
    arguments.Append(&sections[0]).ok()?;
    let mut tools = TopTools_ListOfShape::new();
    for s in &sections[1..] {
        tools.Append(s).ok()?;
    }
    let mut fuse = BRepAlgoAPI_Fuse::empty();
    fuse.SetArguments(&arguments);
    fuse.SetTools(&tools);
    fuse.Build().ok()?;
    if !fuse.IsDone() {
        return None;
    }
    let fused = fuse.Shape().ok()?;
    let mut unify = ShapeUpgrade_UnifySameDomain::new(&fused, true, true, false).ok()?;
    unify.Build().ok()?;
    let unified = unify.Shape().ok()?;
    let mut faces: Vec<TopoDS_Face> = Vec::new();
    let mut explorer = TopExp_Explorer::new(&unified, TopAbs_FACE).ok()?;
    while explorer.More() {
        let cur = explorer.Current().ok()?;
        faces.push(topods::Face(&cur).ok()?);
        explorer.Next();
    }
    if faces.len() == 1 {
        Some(faces.remove(0))
    } else {
        None
    }
}

// py: classifier/through_profile.py::_volume @ f24fa5df5197
pub fn _volume(shape: &TopoDS_Shape) -> f64 {
    let mut props = GProp_GProps::new();
    let _ = brepgprop::VolumeProperties(shape, &mut props);
    props.Mass().abs()
}

// py: classifier/through_profile.py::_contains_part @ 242fc0e48dc0
pub fn _contains_part(
    geometry: &StepGeometry,
    profile: &TopoDS_Face,
    axis: (f64, f64, f64),
    thickness: f64,
) -> bool {
    let Some(shape) = geometry.shape_ref() else {
        return false;
    };
    let vec = gp_Vec::new(thickness * axis.0, thickness * axis.1, thickness * axis.2);
    let Ok(mut mk_prism) = BRepPrimAPI_MakePrism::new(profile, &vec, false) else {
        return false;
    };
    let Ok(prism) = mk_prism.Shape() else {
        return false;
    };
    let Ok(common) = BRepAlgoAPI_Common::new(shape, &prism) else {
        return false;
    };
    if !common.IsDone() {
        return false;
    }
    let Ok(common_shape) = common.Shape() else {
        return false;
    };
    let part = _volume(shape);
    part > 0.0 && (_volume(&common_shape) - part).abs() <= part * _CONTAINMENT_FRACTION
}

// py: classifier/through_profile.py::_outline_face @ 052b645f5d00
pub fn _outline_face(profile: &TopoDS_Face) -> Option<TopoDS_Face> {
    let surface = BRepAdaptor_Surface::new(profile).ok()?;
    let pln = surface.Plane().ok()?;
    let outer = breptools::OuterWire(profile).ok()?;
    let mut mk = BRepBuilderAPI_MakeFace::from_pln_wire(&pln, &outer, true).ok()?;
    mk.Face().ok()
}

// py: classifier/through_profile.py::_boundary_classifier @ 61dc0a66723f
pub fn _boundary_classifier<'a>(
    profile: &'a TopoDS_Face,
    axis: (f64, f64, f64),
    level: f64,
) -> impl Fn((f64, f64, f64)) -> bool + 'a {
    move |point: (f64, f64, f64)| -> bool {
        let shift = level - dot(point, axis);
        let moved = gp_Pnt::new(
            point.0 + shift * axis.0,
            point.1 + shift * axis.1,
            point.2 + shift * axis.2,
        );
        BRepClass_FaceClassifier::new(profile, &moved, _ON_BOUNDARY_MM)
            .map(|c| c.State() == TopAbs_ON)
            .unwrap_or(false)
    }
}

// py: classifier/through_profile.py::_face_sample_points @ 7b3213d2036f
pub fn _face_sample_points(geometry: &StepGeometry, face_index: i64) -> Vec<(f64, f64, f64)> {
    let lookup = _edge_lookup(geometry);
    let mut points: Vec<(f64, f64, f64)> = Vec::new();
    if let Some(edge_ids) = geometry.face_edges.get(&face_index) {
        for &edge_id in edge_ids {
            let edge = &geometry.edge_features[edge_id as usize];
            for &vertex in &edge.vertex_ids {
                if let Some(&pt) = geometry.vertex_points.get(&vertex) {
                    points.push(pt);
                }
            }
            if let Some(ref lk) = lookup {
                if let Ok(edge_shape) = lk.FindKey((edge_id + 1) as i32) {
                    if let Ok(occ_edge) = topods::Edge(&edge_shape) {
                        if let Ok(curve) = BRepAdaptor_Curve::new(&occ_edge) {
                            let mid_param = (curve.FirstParameter() + curve.LastParameter()) / 2.0;
                            if let Ok(middle) = curve.Value(mid_param) {
                                points.push((middle.X(), middle.Y(), middle.Z()));
                            }
                        }
                    }
                }
            }
        }
    }
    points
}

// py: classifier/through_profile.py::_straight_wall @ 1a002d7ba655
pub fn _straight_wall(face: &FaceFeature, axis: (f64, f64, f64)) -> bool {
    if face.surface_type == "plane" {
        if let Some(n) = face.normal.and_then(unit) {
            return dot(n, axis).abs() <= 1e-6;
        }
        return false;
    }
    if face.surface_type == "cylinder" {
        if let Some(ad) = face.axis_direction.and_then(unit) {
            return dot(ad, axis).abs() >= 1.0 - 1e-6;
        }
        return false;
    }
    if let Some(ed) = face.extrusion_direction {
        let u = unit(ed).unwrap_or((0.0, 0.0, 0.0));
        return dot(u, axis).abs() >= 1.0 - 1e-6;
    }
    false
}

// py: classifier/through_profile.py::_walls_and_residual_faces @ 164008622685
pub fn _walls_and_residual_faces<F>(
    geometry: &StepGeometry,
    axis: (f64, f64, f64),
    _span: (f64, f64),
    skins: &BTreeSet<i64>,
    on_boundary: &F,
) -> (BTreeSet<i64>, BTreeSet<i64>)
where
    F: Fn((f64, f64, f64)) -> bool,
{
    let mut walls = BTreeSet::new();
    let mut residual = BTreeSet::new();
    for face in &geometry.face_features {
        if skins.contains(&face.index) {
            continue;
        }
        let points = if _straight_wall(face, axis) {
            let all_pts = _face_sample_points(geometry, face.index);
            let start = all_pts.len().saturating_sub(4);
            all_pts[start..].to_vec()
        } else {
            Vec::new()
        };
        if !points.is_empty() && points.iter().all(|&pt| on_boundary(pt)) {
            walls.insert(face.index);
        } else {
            residual.insert(face.index);
        }
    }
    (walls, residual)
}

// py: classifier/through_profile.py::_residual_features @ 8f88a8750715
pub fn _residual_features<F>(
    geometry: &StepGeometry,
    axis: (f64, f64, f64),
    span: (f64, f64),
    residual: &BTreeSet<i64>,
    walls: &BTreeSet<i64>,
    on_outline: &F,
) -> Vec<JsonMap<String, Value>>
where
    F: Fn((f64, f64, f64)) -> bool,
{
    let mut neighbours: IndexMap<i64, BTreeSet<i64>> = IndexMap::new();
    for &(first, second) in &geometry.face_adjacency {
        neighbours.entry(first).or_default().insert(second);
        neighbours.entry(second).or_default().insert(first);
    }
    let (fx, fy) = plate_projection_frame(axis);
    let tolerance = ((span.1 - span.0) * 1e-6).max(1e-4);
    let mut remaining = residual.clone();
    let mut features: Vec<JsonMap<String, Value>> = Vec::new();
    while let Some(&seed) = remaining.iter().next() {
        remaining.remove(&seed);
        let mut group: BTreeSet<i64> = BTreeSet::new();
        group.insert(seed);
        let mut pending = vec![seed];
        while let Some(cur) = pending.pop() {
            if let Some(nbrs) = neighbours.get(&cur) {
                let nexts: Vec<i64> = nbrs
                    .iter()
                    .copied()
                    .filter(|n| remaining.contains(n))
                    .collect();
                for other in nexts {
                    remaining.remove(&other);
                    group.insert(other);
                    pending.push(other);
                }
            }
        }
        let faces: Vec<&FaceFeature> = group
            .iter()
            .map(|&index| &geometry.face_features[index as usize])
            .collect();
        let intervals: Vec<(f64, f64)> = faces
            .iter()
            .filter_map(|&face| boundary_interval(geometry, axis, Some(face)))
            .collect();
        let low = intervals
            .iter()
            .map(|item| item.0)
            .fold(f64::INFINITY, f64::min);
        let high = intervals
            .iter()
            .map(|item| item.1)
            .fold(f64::NEG_INFINITY, f64::max);
        let top = (high - span.1).abs() <= tolerance;
        let bottom = (low - span.0).abs() <= tolerance;
        let side = if top && bottom {
            "both"
        } else if top {
            "top"
        } else if bottom {
            "bottom"
        } else {
            "inside"
        };
        let depth = if side == "top" {
            Some(span.1 - low)
        } else if side == "bottom" {
            Some(high - span.0)
        } else {
            None
        };
        let mut sizes: Vec<Value> = Vec::with_capacity(2);
        for direction in [fx, fy] {
            let extents: Vec<(f64, f64)> = faces
                .iter()
                .filter_map(|&face| boundary_interval(geometry, direction, Some(face)))
                .collect();
            if extents.is_empty() {
                sizes.push(Value::Null);
            } else {
                let lo = extents.iter().map(|e| e.0).fold(f64::INFINITY, f64::min);
                let hi = extents
                    .iter()
                    .map(|e| e.1)
                    .fold(f64::NEG_INFINITY, f64::max);
                sizes.push(serde_json::json!(py_round(hi - lo, 6)));
            }
        }
        let kind = _kind(geometry, &faces, &group, walls, axis, on_outline);
        let face_ids: Vec<i64> = group.iter().copied().collect();
        let mut feature = JsonMap::new();
        feature.insert(
            "id".to_string(),
            Value::String(format!("residual:{}", features.len() + 1)),
        );
        feature.insert("kind".to_string(), Value::String(kind.to_string()));
        feature.insert("face_ids".to_string(), serde_json::json!(face_ids));
        feature.insert("side".to_string(), Value::String(side.to_string()));
        feature.insert(
            "depth_mm".to_string(),
            match depth {
                Some(d) => serde_json::json!(py_round(d, 6)),
                None => Value::Null,
            },
        );
        feature.insert("size_mm".to_string(), Value::Array(sizes));
        if kind == "blind_hole" {
            let max_r = faces
                .iter()
                .filter(|f| f.surface_type == "cylinder")
                .filter_map(|f| f.radius)
                .fold(f64::NEG_INFINITY, f64::max);
            feature.insert(
                "diameter_mm".to_string(),
                serde_json::json!(py_round(2.0 * max_r, 6)),
            );
        }
        features.push(feature);
    }
    features
}

// py: classifier/through_profile.py::_kind @ 44174abbba18
pub fn _kind<F>(
    geometry: &StepGeometry,
    faces: &[&FaceFeature],
    group: &BTreeSet<i64>,
    walls: &BTreeSet<i64>,
    axis: (f64, f64, f64),
    on_outline: &F,
) -> &'static str
where
    F: Fn((f64, f64, f64)) -> bool,
{
    let floors: Vec<&FaceFeature> = faces
        .iter()
        .copied()
        .filter(|face| {
            face.surface_type == "plane"
                && face
                    .normal
                    .and_then(unit)
                    .is_some_and(|n| dot(n, axis).abs() >= 1.0 - 1e-6)
        })
        .collect();
    let straight: Vec<&FaceFeature> = faces
        .iter()
        .copied()
        .filter(|face| _straight_wall(face, axis))
        .collect();
    let touches_wall = group
        .iter()
        .any(|&index| _adjacent(geometry, index).iter().any(|o| walls.contains(o)));
    if !floors.is_empty() || !straight.is_empty() {
        let cylinders: Vec<&FaceFeature> = straight
            .iter()
            .copied()
            .filter(|face| face.surface_type == "cylinder")
            .collect();
        let cyl_ids: BTreeSet<i64> = cylinders.iter().map(|f| f.index).collect();
        let cyl_radii: BTreeSet<i64> = cylinders
            .iter()
            .filter_map(|f| f.radius)
            .map(|r| py_round0(py_round(r, 6) * 1e6).unwrap_or(0))
            .collect();
        if !cylinders.is_empty()
            && cylinders.len() == straight.len()
            && !touches_wall
            && cyl_radii.len() == 1
            && faces.iter().all(|face| {
                cyl_ids.contains(&face.index)
                    || matches!(
                        face.surface_type.as_str(),
                        "plane" | "cone" | "sphere" | "torus"
                    )
            })
        {
            return "blind_hole";
        }
        if floors.iter().any(|face| {
            _face_sample_points(geometry, face.index)
                .into_iter()
                .any(on_outline)
        }) {
            return "step";
        }
        if touches_wall
            && !cylinders.is_empty()
            && cylinders.len() == straight.len()
            && cyl_radii.len() == 1
        {
            return "counterbore";
        }
        return "pocket";
    }
    if faces.iter().all(|face| {
        matches!(
            face.surface_type.as_str(),
            "cone" | "torus" | "cylinder" | "sphere"
        )
    }) {
        "edge_break"
    } else {
        "other"
    }
}

// py: classifier/through_profile.py::_adjacent @ f3ae0f0624fc
pub fn _adjacent(geometry: &StepGeometry, index: i64) -> BTreeSet<i64> {
    let cache = match geometry.cache_get::<IndexMap<i64, BTreeSet<i64>>>(_ADJ_CACHE_KEY) {
        Some(c) => c,
        None => {
            let mut map: IndexMap<i64, BTreeSet<i64>> = IndexMap::new();
            for &(first, second) in &geometry.face_adjacency {
                map.entry(first).or_default().insert(second);
                map.entry(second).or_default().insert(first);
            }
            let arc = Arc::new(map);
            geometry.cache_set(_ADJ_CACHE_KEY, Arc::clone(&arc));
            arc
        }
    };
    cache.get(&index).cloned().unwrap_or_default()
}

// py: classifier/through_profile.py::_flat_pattern @ 3315d0175119
pub fn _flat_pattern(
    geometry: &StepGeometry,
    profile: &TopoDS_Face,
    axis: (f64, f64, f64),
    _level: f64,
    walls: &BTreeSet<i64>,
) -> Option<JsonMap<String, Value>> {
    let (x_axis, y_axis) = plate_projection_frame(axis);
    let mut loops: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut loop_curves: Vec<Option<crate::contour_curves::ContourCurve>> = Vec::new();
    let mut explorer = TopExp_Explorer::new(profile, TopAbs_WIRE).ok()?;
    while explorer.More() {
        let wire_shape = explorer.Current().ok()?;
        let wire = topods::Wire(&wire_shape).ok()?;
        let wire_curve = crate::contour_curves::extract_wire_curve(
            &wire,
            profile,
            (0.0, 0.0, 0.0),
            x_axis,
            y_axis,
        );
        let mut ordered = BRepTools_WireExplorer::new(&wire, Some(profile)).ok()?;
        let mut points: Vec<[f64; 2]> = Vec::new();
        while ordered.More() {
            let edge = ordered.Current().ok()?;
            let curve = BRepAdaptor_Curve::new(&edge).ok()?;
            let (mut first, mut last) = (curve.FirstParameter(), curve.LastParameter());
            if edge.Orientation() == TopAbs_REVERSED {
                std::mem::swap(&mut first, &mut last);
            }
            let count: usize = if curve.GetType() == GeomAbs_CurveType::GeomAbs_Line {
                2
            } else {
                33
            };
            let denom = (count.saturating_sub(1)).max(1) as f64;
            for sample in 0..count {
                let u = first + (last - first) * (sample as f64) / denom;
                let point = curve.Value(u).ok()?;
                let p3 = (point.X(), point.Y(), point.Z());
                let projected = [dot(p3, x_axis), dot(p3, y_axis)];
                if points.is_empty() || dist2(projected, *points.last().unwrap()) > 1e-9 {
                    points.push(projected);
                }
            }
            ordered.Next();
        }
        if points.len() >= 3 {
            if dist2(points[0], *points.last().unwrap()) <= 1e-9 {
                points.pop();
            }
            loops.push(points);
            loop_curves.push(wire_curve);
        }
        explorer.Next();
    }
    if loops.is_empty() {
        return None;
    }
    let outer_idx = py_max_by_key(0..loops.len(), |&i| PyFloat(_area(&loops[i]).abs()))?;
    let outer = &loops[outer_idx];
    let inner: Vec<&Vec<[f64; 2]>> = loops
        .iter()
        .enumerate()
        .filter(|&(i, _)| i != outer_idx)
        .map(|(_, lp)| lp)
        .collect();
    let mut minimum_x = f64::INFINITY;
    let mut minimum_y = f64::INFINITY;
    for lp in &loops {
        for &[x, y] in lp {
            if x < minimum_x {
                minimum_x = x;
            }
            if y < minimum_y {
                minimum_y = y;
            }
        }
    }
    for curve_opt in &loop_curves {
        if let Some(curve) = curve_opt {
            if let Some((cx0, cy0, _, _)) = crate::contour_curves::contour_curve_bounds(curve) {
                minimum_x = minimum_x.min(cx0);
                minimum_y = minimum_y.min(cy0);
            }
        }
    }
    let shifted = |lp: &[[f64; 2]]| -> Vec<[f64; 2]> {
        lp.iter()
            .map(|&[x, y]| [py_round(x - minimum_x, 6), py_round(y - minimum_y, 6)])
            .collect()
    };

    let boxes: Vec<(f64, f64, f64, f64)> = inner
        .iter()
        .map(|lp| {
            let min_x = lp.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
            let min_y = lp.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
            let max_x = lp.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max);
            let max_y = lp.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max);
            (min_x, min_y, max_x, max_y)
        })
        .collect();
    let mut loop_walls: Vec<Vec<i64>> = vec![Vec::new(); inner.len()];
    for &index in walls {
        let pts: Vec<[f64; 2]> = _face_sample_points(geometry, index)
            .into_iter()
            .map(|pt| [dot(pt, x_axis), dot(pt, y_axis)])
            .collect();
        if pts.is_empty() {
            continue;
        }
        let [x, y] = pts[0];
        for (number, &(low_x, low_y, high_x, high_y)) in boxes.iter().enumerate() {
            if x >= low_x - 0.05
                && x <= high_x + 0.05
                && y >= low_y - 0.05
                && y <= high_y + 0.05
                && _near_loop(pts[0], inner[number], 0.05)
            {
                loop_walls[number].push(index);
                break;
            }
        }
    }
    let sources: Vec<Value> = loop_walls
        .into_iter()
        .map(|walls_of_loop| {
            let mut m = JsonMap::new();
            m.insert("panel_id".to_string(), Value::Null);
            m.insert("edge_ids".to_string(), Value::Array(Vec::new()));
            m.insert(
                "wall_face_ids".to_string(),
                serde_json::json!(walls_of_loop),
            );
            m.insert("clipped".to_string(), Value::Bool(false));
            Value::Object(m)
        })
        .collect();
    let mut validation = JsonMap::new();
    validation.insert("status".to_string(), Value::String("passed".to_string()));
    validation.insert(
        "method".to_string(),
        Value::String("profile_prism_contains_part".to_string()),
    );

    let outer_curve_val = loop_curves[outer_idx].as_ref().map(|c| {
        crate::contour_curves::contour_curve_to_value(&crate::contour_curves::shift_contour_curve(
            c, minimum_x, minimum_y,
        ))
    });
    let inner_curve_vals: Vec<Value> = loop_curves
        .iter()
        .enumerate()
        .filter(|&(i, _)| i != outer_idx)
        .map(|(_, c_opt)| match c_opt {
            Some(c) => crate::contour_curves::contour_curve_to_value(
                &crate::contour_curves::shift_contour_curve(c, minimum_x, minimum_y),
            ),
            None => Value::Null,
        })
        .collect();

    let mut out = JsonMap::new();
    out.insert(
        "schema_version".to_string(),
        Value::String("sheet-flat-pattern/v1".to_string()),
    );
    out.insert(
        "method".to_string(),
        Value::String("plate_section_union_projection".to_string()),
    );
    out.insert("units".to_string(), Value::String("mm".to_string()));
    out.insert("scale".to_string(), Value::String("1:1".to_string()));
    out.insert(
        "outer_contour".to_string(),
        serde_json::json!(shifted(outer)),
    );
    if let Some(curve_val) = outer_curve_val {
        out.insert("outer_contour_curve".to_string(), curve_val);
    }
    out.insert(
        "internal_contours".to_string(),
        serde_json::json!(inner.iter().map(|lp| shifted(lp)).collect::<Vec<_>>()),
    );
    if inner_curve_vals.iter().any(|v| !v.is_null()) {
        out.insert(
            "internal_contour_curves".to_string(),
            Value::Array(inner_curve_vals),
        );
    }
    out.insert(
        "internal_contour_sources".to_string(),
        Value::Array(sources),
    );
    out.insert("bend_lines".to_string(), Value::Array(Vec::new()));
    out.insert("validation".to_string(), Value::Object(validation));
    Some(out)
}

// py: classifier/through_profile.py::_near_loop @ 4c88cc9320b0
pub fn _near_loop(point: [f64; 2], loop_pts: &[[f64; 2]], tolerance: f64) -> bool {
    let n = loop_pts.len();
    for i in 0..n {
        let first = loop_pts[i];
        let second = loop_pts[(i + 1) % n];
        let dx = second[0] - first[0];
        let dy = second[1] - first[1];
        let length = dx * dx + dy * dy;
        let t = if length <= 0.0 {
            0.0
        } else {
            (((point[0] - first[0]) * dx + (point[1] - first[1]) * dy) / length).clamp(0.0, 1.0)
        };
        if dist2(point, [first[0] + t * dx, first[1] + t * dy]) <= tolerance {
            return true;
        }
    }
    false
}

// py: classifier/through_profile.py::_area @ 7d1a80bd97b1
pub fn _area(loop_pts: &[[f64; 2]]) -> f64 {
    let n = loop_pts.len();
    if n < 3 {
        return 0.0;
    }
    0.5 * py_sum_f64(
        (0..n).map(|i| {
            let a = loop_pts[i];
            let b = loop_pts[(i + 1) % n];
            a[0] * b[1] - b[0] * a[1]
        }),
        0.0,
    )
}

// py: classifier/through_profile.py::_plate_sides @ db7bc2c0dbac
pub fn _plate_sides(pattern: &JsonMap<String, Value>) -> Option<(f64, f64)> {
    let points = pattern.get("outer_contour").and_then(|v| v.as_array())?;
    if points.is_empty() {
        return None;
    }
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for p in points {
        let arr = p.as_array()?;
        let x = arr.first()?.as_f64()?;
        let y = arr.get(1)?.as_f64()?;
        min_x = min_x.min(x);
        max_x = max_x.max(x);
        min_y = min_y.min(y);
        max_y = max_y.max(y);
    }
    Some((max_x - min_x, max_y - min_y))
}

// py: classifier/through_profile.py::_profile_summary @ 466876e007fa
pub fn _profile_summary(pattern: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    let mut loops: Vec<Vec<[f64; 2]>> = Vec::new();
    let parse_loop = |val: &Value| -> Vec<[f64; 2]> {
        val.as_array()
            .map(|arr| {
                arr.iter()
                    .filter_map(|p| {
                        let a = p.as_array()?;
                        Some([a.first()?.as_f64()?, a.get(1)?.as_f64()?])
                    })
                    .collect()
            })
            .unwrap_or_default()
    };
    if let Some(outer) = pattern.get("outer_contour") {
        loops.push(parse_loop(outer));
    }
    if let Some(internals) = pattern.get("internal_contours").and_then(|v| v.as_array()) {
        for lp in internals {
            loops.push(parse_loop(lp));
        }
    }
    let mut edge_lengths: Vec<f64> = Vec::new();
    for lp in &loops {
        let n = lp.len();
        for i in 0..n {
            edge_lengths.push(dist2(lp[i], lp[(i + 1) % n]));
        }
    }
    let length = py_sum_f64(edge_lengths, 0.0);
    let sides = _plate_sides(pattern).unwrap_or((0.0, 0.0));
    let mut size_mm = vec![py_round(sides.0, 6), py_round(sides.1, 6)];
    size_mm.sort_by(|a, b| PyFloat(*b).cmp(&PyFloat(*a)));
    let mut out = JsonMap::new();
    out.insert("size_mm".to_string(), serde_json::json!(size_mm));
    out.insert(
        "internal_contour_count".to_string(),
        Value::from(loops.len().saturating_sub(1)),
    );
    out.insert(
        "cut_length_mm".to_string(),
        serde_json::json!(py_round(length, 3)),
    );
    out.insert("pierce_count".to_string(), Value::from(loops.len()));
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn approx_vec(a: (f64, f64, f64), b: (f64, f64, f64), eps: f64) {
        assert!(
            (a.0 - b.0).abs() <= eps && (a.1 - b.1).abs() <= eps && (a.2 - b.2).abs() <= eps,
            "expected {:?} ≈ {:?} (eps={})",
            a,
            b,
            eps
        );
    }

    #[test]
    fn canonical_plate_axis_flips_negative_normals() {
        approx_vec(canonical_plate_axis((0.0, 0.0, -1.0)), (0.0, 0.0, 1.0), 1e-12);
        approx_vec(canonical_plate_axis((0.0, 0.0, 1.0)), (0.0, 0.0, 1.0), 1e-12);
        approx_vec(canonical_plate_axis((0.0, -1.0, 0.0)), (0.0, 1.0, 0.0), 1e-12);
        approx_vec(canonical_plate_axis((0.0, 1.0, 0.0)), (0.0, 1.0, 0.0), 1e-12);
        approx_vec(canonical_plate_axis((-1.0, 0.0, 0.0)), (1.0, 0.0, 0.0), 1e-12);
        approx_vec(canonical_plate_axis((1.0, 0.0, 0.0)), (1.0, 0.0, 0.0), 1e-12);
        approx_vec(
            canonical_plate_axis((0.0, 0.6, -0.8)),
            (0.0, -0.6, 0.8),
            1e-12,
        );
    }

    #[test]
    fn plate_projection_frame_orthonormal_right_handed_across_orientations() {
        let normals = [
            (0.0, 0.0, 1.0),
            (0.0, 1.0, 0.0),
            (1.0, 0.0, 0.0),
            unit((0.1, -0.15, 0.98)).unwrap(),
            unit((0.6, 0.0, 0.8)).unwrap(),
            unit((0.5, 0.5, 0.7071067811865476)).unwrap(),
            unit((-0.3, 0.9, 0.2)).unwrap(),
        ];
        for n in normals {
            let (x_axis, y_axis) = plate_projection_frame(n);
            assert!(
                (dot(x_axis, x_axis) - 1.0).abs() < 1e-12,
                "x not unit for {:?}: {:?}",
                n,
                x_axis
            );
            assert!(
                (dot(y_axis, y_axis) - 1.0).abs() < 1e-12,
                "y not unit for {:?}: {:?}",
                n,
                y_axis
            );
            assert!(
                dot(x_axis, y_axis).abs() < 1e-12,
                "x and y not orthogonal for {:?}: dot={}",
                n,
                dot(x_axis, y_axis)
            );
            assert!(dot(x_axis, n).abs() < 1e-12);
            assert!(dot(y_axis, n).abs() < 1e-12);
            approx_vec(cross(x_axis, y_axis), n, 1e-12);
        }

        // Exact expected axes for cardinal orientations:
        let (xz, yz) = plate_projection_frame((0.0, 0.0, 1.0));
        approx_vec(xz, (1.0, 0.0, 0.0), 1e-12);
        approx_vec(yz, (0.0, 1.0, 0.0), 1e-12);

        let (xx, yx) = plate_projection_frame((1.0, 0.0, 0.0));
        approx_vec(xx, (0.0, 1.0, 0.0), 1e-12);
        approx_vec(yx, (0.0, 0.0, 1.0), 1e-12);

        let (xy, yy) = plate_projection_frame((0.0, 1.0, 0.0));
        approx_vec(xy, (-1.0, 0.0, 0.0), 1e-12);
        approx_vec(yy, (0.0, 0.0, 1.0), 1e-12);
    }

    #[test]
    fn xy_asymmetric_l_plate_maps_upright_and_right_reading_from_either_skin_normal() {
        // Asymmetric 85x54 L-shape in the XY plane (bottom-left at origin, tall leg on left,
        // low arm extending to x=85 along y=0..20). Signed CCW area is positive.
        let l_shape_3d: &[(f64, f64, f64)] = &[
            (0.0, 0.0, 0.0),
            (85.0, 0.0, 0.0),
            (85.0, 20.0, 0.0),
            (30.0, 20.0, 0.0),
            (30.0, 54.0, 0.0),
            (0.0, 54.0, 0.0),
        ];

        for raw_normal in [(0.0, 0.0, -1.0), (0.0, 0.0, 1.0)] {
            let axis = canonical_plate_axis(raw_normal);
            let (x_axis, y_axis) = plate_projection_frame(axis);
            let pts: Vec<[f64; 2]> = l_shape_3d
                .iter()
                .map(|&p| [dot(p, x_axis), dot(p, y_axis)])
                .collect();

            let min_x = pts.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
            let max_x = pts.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max);
            let min_y = pts.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
            let max_y = pts.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max);
            assert!(
                (max_x - min_x - 85.0).abs() < 1e-9 && (max_y - min_y - 54.0).abs() < 1e-9,
                "expected 85x54 landscape bounds for raw_normal={:?}, got {}x{}",
                raw_normal,
                max_x - min_x,
                max_y - min_y
            );

            // Right-reading check: CCW polygon stays positive area (not mirrored)
            // and the tall leg remains at x=0..30, y=0..54 (not flipped left/right or rotated).
            assert!(
                _area(&pts) > 0.0,
                "polygon was mirror-reversed for raw_normal={:?}",
                raw_normal
            );
            assert!((pts[1][0] - 85.0).abs() < 1e-9 && pts[1][1].abs() < 1e-9);
            assert!((pts[4][0] - 30.0).abs() < 1e-9 && (pts[4][1] - 54.0).abs() < 1e-9);
        }
    }

    #[test]
    fn flat_sheet_metal_box_preserves_xy_landscape_orientation() {
        use sc_occ::solidcore_ops::make_box;
        use std::sync::Arc;

        let body = make_box([0.0, 0.0, 0.0], [85.0, 54.0, 2.0]).expect("make_box");
        let (record, _order) = body.to_record().expect("to_record");
        let brep = Arc::new(record);

        let geom = crate::load_geometry_from_solidcore_brep(
            Arc::clone(&brep),
            "card_85x54.step",
            Some("card-sha".into()),
            None,
        )
        .expect("load_geometry_from_solidcore_brep");
        let unfold = crate::unfold_solidcore_brep(Arc::clone(&brep), "card_85x54.step", None)
            .expect("unfold_solidcore_brep");
        let sm = crate::sheet_metal::analyze_sheet_metal(
            &geom,
            Some(&unfold.details),
            None,
            "mild_steel",
            None,
        );
        let pattern = sm
            .get("blanks")
            .and_then(Value::as_array)
            .and_then(|a| a.first())
            .and_then(|b| b.get("flat_pattern"))
            .and_then(Value::as_object)
            .expect("0-bend flat plate should produce flat_pattern");
        let (w, h) = _plate_sides(pattern).expect("outer_contour bounds");
        assert!(
            (w - 85.0).abs() < 1e-3 && (h - 54.0).abs() < 1e-3,
            "expected 85x54 upright landscape flat pattern, got {w}x{h}"
        );
    }
}
