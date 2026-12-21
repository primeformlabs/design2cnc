//! Part 02 of `classifier/sheet_unfold.py` (29 functions).

use std::collections::{BTreeSet, HashMap};

use sc_occ::BRepAdaptor::BRepAdaptor_Curve;
use sc_occ::BRepTools::BRepTools_WireExplorer;
use sc_occ::GeomAbs::GeomAbs_CurveType;
use sc_occ::TopAbs::{TopAbs_FACE, TopAbs_Orientation, TopAbs_WIRE};
use sc_occ::TopExp::TopExp_Explorer;
use sc_occ::TopoDS::topods;
use sc_py::{py_round, JsonMap, PyFloat, Value};

use crate::contour_sources::edge_index;
use crate::models::{FaceFeature, StepGeometry};

use super::*;

// py: classifier/sheet_unfold.py::_parent_edge_for_child_span @ 76df24b0318e
pub fn _parent_edge_for_child_span(
    geometry: &StepGeometry,
    bend: &JsonMap<String, Value>,
    parent_id: i64,
    child_edge: Option<&[[f64; 3]]>,
    span_parent_edge: Option<&[[f64; 3]]>,
) -> Option<Vec<[f64; 3]>> {
    let child_edge = child_edge.filter(|e| e.len() >= 2)?;
    let span_owned: Vec<[f64; 3]> = match span_parent_edge {
        Some(s) if s.len() >= 2 => s.to_vec(),
        _ => _bend_edge_on_panel(geometry, bend, parent_id)?,
    };
    if span_owned.len() < 2 {
        return None;
    }
    let axis = if let Some(a) = bend.get("axis_direction").and_then(val_pt3) {
        a
    } else {
        let direction = (
            span_owned[1][0] - span_owned[0][0],
            span_owned[1][1] - span_owned[0][1],
            span_owned[1][2] - span_owned[0][2],
        );
        let length =
            (direction.0 * direction.0 + direction.1 * direction.1 + direction.2 * direction.2)
                .sqrt();
        if length < 1e-12 {
            return Some(span_owned);
        }
        (
            direction.0 / length,
            direction.1 / length,
            direction.2 / length,
        )
    };
    let axis_arr = [axis.0, axis.1, axis.2];
    let child_a: f64 = (0..3).map(|i| child_edge[0][i] * axis_arr[i]).sum();
    let child_b: f64 = (0..3).map(|i| child_edge[1][i] * axis_arr[i]).sum();
    let (low, high) = (child_a.min(child_b), child_a.max(child_b));
    let span_a: f64 = (0..3).map(|i| span_owned[0][i] * axis_arr[i]).sum();
    let span_b: f64 = (0..3).map(|i| span_owned[1][i] * axis_arr[i]).sum();
    let (span_low, span_high) = (span_a.min(span_b), span_a.max(span_b));
    let pad = (0.02 * (high - low).max(1.0)).max(0.5);
    let clip_low = span_low.max(low - pad);
    let clip_high = span_high.min(high + pad);
    if clip_high - clip_low < 1e-6 {
        return None;
    }
    let origin = span_owned[0];
    let origin_axial: f64 = (0..3).map(|i| origin[i] * axis_arr[i]).sum();
    let start = [
        origin[0] + (clip_low - origin_axial) * axis_arr[0],
        origin[1] + (clip_low - origin_axial) * axis_arr[1],
        origin[2] + (clip_low - origin_axial) * axis_arr[2],
    ];
    let end = [
        origin[0] + (clip_high - origin_axial) * axis_arr[0],
        origin[1] + (clip_high - origin_axial) * axis_arr[1],
        origin[2] + (clip_high - origin_axial) * axis_arr[2],
    ];
    Some(vec![start, end])
}

// py: classifier/sheet_unfold.py::_bend_edge_from_faces @ f3301f7c5a30
pub fn _bend_edge_from_faces(
    geometry: &StepGeometry,
    panel_id: i64,
    bend_faces: &BTreeSet<i64>,
    bend: &JsonMap<String, Value>,
) -> Option<Vec<[f64; 3]>> {
    if let Some(assumed) = _assumed_radius_edge(geometry, bend, panel_id) {
        return Some(assumed);
    }
    let mut shared_edges: Vec<i64> = geometry
        .face_edges
        .get(&panel_id)
        .map(|edges| {
            edges
                .iter()
                .copied()
                .filter(|&edge_id| {
                    geometry.edge_features[edge_id as usize]
                        .face_ids
                        .iter()
                        .any(|fid| bend_faces.contains(fid))
                })
                .collect()
        })
        .unwrap_or_default();
    let all_src_faces_len = bend
        .get("source_face_ids")
        .map(val_vec_i64)
        .unwrap_or_default()
        .into_iter()
        .collect::<BTreeSet<i64>>()
        .len();
    if shared_edges.is_empty() && bend_faces.len() >= all_src_faces_len {
        if let Some(se) = bend.get("source_edge_ids") {
            let ids = val_vec_i64(se);
            if !ids.is_empty() {
                shared_edges = ids;
            }
        }
    }

    let mut segment_points: Vec<([f64; 3], [f64; 3])> = Vec::new();
    for edge_id in shared_edges {
        let edge = &geometry.edge_features[edge_id as usize];
        let points: Vec<[f64; 3]> = edge
            .vertex_ids
            .iter()
            .filter_map(|idx| geometry.vertex_points.get(idx).map(|&(x, y, z)| [x, y, z]))
            .collect();
        if points.len() >= 2 {
            segment_points.push((points[0], points[points.len() - 1]));
        }
    }

    if !segment_points.is_empty() {
        segment_points
            .sort_by(|a, b| PyFloat(_distance3(b.0, b.1)).cmp(&PyFloat(_distance3(a.0, a.1))));
        if let Some(united) = _unite_collinear_segments(&segment_points, 0.15, 1.5) {
            return Some(united);
        }
    }

    if let Some(position) = bend.get("position").and_then(Value::as_object) {
        if let (Some(start), Some(end)) = (
            position.get("start").and_then(val_pt3),
            position.get("end").and_then(val_pt3),
        ) {
            if bend_faces.len() >= all_src_faces_len {
                let face = &geometry.face_features[panel_id as usize];
                let p0 = _project_to_plane([start.0, start.1, start.2], face);
                let p1 = _project_to_plane([end.0, end.1, end.2], face);
                return Some(vec![[p0.0, p0.1, p0.2], [p1.0, p1.1, p1.2]]);
            }
        }
    }
    None
}

// py: classifier/sheet_unfold.py::_assumed_radius_edge @ 2411cd6f8016
pub fn _assumed_radius_edge(
    geometry: &StepGeometry,
    bend: &JsonMap<String, Value>,
    panel_id: i64,
) -> Option<Vec<[f64; 3]>> {
    let assumed = bend
        .get("assumed_inside_radius")
        .and_then(Value::as_object)?;
    let corner = assumed.get("corner").and_then(Value::as_array)?;
    if corner.len() < 2 || panel_id < 0 || (panel_id as usize) >= geometry.face_features.len() {
        return None;
    }
    let c0 = val_pt3(&corner[0])?;
    let c1 = val_pt3(&corner[1])?;
    let face = &geometry.face_features[panel_id as usize];
    let normal = face.oriented_normal.or(face.normal)?;
    let start = _project_to_plane([c0.0, c0.1, c0.2], face);
    let end = _project_to_plane([c1.0, c1.1, c1.2], face);
    let diff = (end.0 - start.0, end.1 - start.1, end.2 - start.2);
    let mut inward = _unit(_cross(normal, _unit(diff)));
    let to_c = (
        face.center.0 - start.0,
        face.center.1 - start.1,
        face.center.2 - start.2,
    );
    if _dot(inward, to_c) < 0.0 {
        inward = (-inward.0, -inward.1, -inward.2);
    }
    let angle = map_f64(bend, "rotation_angle").unwrap_or(0.0).abs();
    let setback = map_f64(bend, "inside_radius").unwrap_or(0.0) * (angle.to_radians() / 2.0).tan();
    Some(vec![
        [
            start.0 + inward.0 * setback,
            start.1 + inward.1 * setback,
            start.2 + inward.2 * setback,
        ],
        [
            end.0 + inward.0 * setback,
            end.1 + inward.1 * setback,
            end.2 + inward.2 * setback,
        ],
    ])
}

// py: classifier/sheet_unfold.py::_panel_loops_uv @ eb49ab00ee21
pub fn _panel_loops_uv(
    geometry: &StepGeometry,
    face_id: i64,
    placement: &_PanelPlacement,
    bends: &[JsonMap<String, Value>],
    edge_ids_out: Option<&mut Vec<Vec<i64>>>,
) -> Option<Vec<Vec<[f64; 2]>>> {
    let mut loops = _face_loops_uv(geometry, face_id, placement, edge_ids_out)?;
    if loops.is_empty() {
        return Some(loops);
    }
    for bend in bends {
        if !bend
            .get("assumed_inside_radius")
            .map(Value::is_object)
            .unwrap_or(false)
        {
            continue;
        }
        let movers: Vec<i64> = bend
            .get("segment_moving_panel_ids")
            .and_then(Value::as_array)
            .filter(|a| !a.is_empty())
            .map(|a| a.iter().filter_map(val_to_i64).collect())
            .unwrap_or_else(|| map_i64(bend, "moving_panel_id").into_iter().collect());
        if Some(face_id) != map_i64(bend, "fixed_panel_id") && !movers.contains(&face_id) {
            continue;
        }
        let Some(edge) = _assumed_radius_edge(geometry, bend, face_id) else {
            continue;
        };
        let tangent: Vec<[f64; 2]> = edge.iter().map(|&pt| placement.world_to_uv(pt)).collect();
        let fc = geometry.face_features[face_id as usize].center;
        let centre = placement.world_to_uv([fc.0, fc.1, fc.2]);
        let axis = _unit2((tangent[1][0] - tangent[0][0], tangent[1][1] - tangent[0][1]));
        let mut inward = (-axis.1, axis.0);
        if _dot2(
            inward,
            (centre[0] - tangent[0][0], centre[1] - tangent[0][1]),
        ) < 0.0
        {
            inward = (-inward.0, -inward.1);
        }
        let angle = map_f64(bend, "rotation_angle").unwrap_or(0.0).abs();
        let depth = (map_f64(bend, "inside_radius").unwrap_or(0.0)
            + map_f64(bend, "thickness").unwrap_or(0.0))
            * (angle.to_radians() / 2.0).tan()
            + 1.0;
        let strip = vec![
            tangent[0],
            tangent[1],
            [
                tangent[1][0] - inward.0 * depth,
                tangent[1][1] - inward.1 * depth,
            ],
            [
                tangent[0][0] - inward.0 * depth,
                tangent[0][1] - inward.1 * depth,
            ],
        ];
        if let Some(remaining) = _boolean_difference_polygons(&loops[0], &strip) {
            if let Some(best) = sc_py::py_max_by_key(remaining, |p| PyFloat(_polygon_area(p).abs()))
            {
                loops[0] = best;
            }
        }
    }
    Some(loops)
}

// py: classifier/sheet_unfold.py::_extend_edge_along_panel @ 999cdaac754f
pub fn _extend_edge_along_panel(
    geometry: &StepGeometry,
    panel_id: i64,
    edge: &[[f64; 3]],
    direction_tol: f64,
    line_tol: f64,
) -> Option<Vec<[f64; 3]>> {
    if edge.len() < 2 {
        return None;
    }
    let mut segments: Vec<([f64; 3], [f64; 3])> = vec![(edge[0], edge[1])];
    if let Some(edge_ids) = geometry.face_edges.get(&panel_id) {
        for &edge_id in edge_ids {
            let feature = &geometry.edge_features[edge_id as usize];
            let points: Vec<[f64; 3]> = feature
                .vertex_ids
                .iter()
                .filter_map(|idx| geometry.vertex_points.get(idx).map(|&(x, y, z)| [x, y, z]))
                .collect();
            if points.len() >= 2 {
                segments.push((points[0], points[points.len() - 1]));
            }
        }
    }
    _unite_collinear_segments(&segments, direction_tol, line_tol)
}

// py: classifier/sheet_unfold.py::_unite_collinear_segments @ c7e5ea50654e
pub fn _unite_collinear_segments(
    segments: &[([f64; 3], [f64; 3])],
    direction_tol: f64,
    line_tol: f64,
) -> Option<Vec<[f64; 3]>> {
    if segments.is_empty() {
        return None;
    }
    let (seed_a, seed_b) = segments[0];
    let direction = (
        seed_b[0] - seed_a[0],
        seed_b[1] - seed_a[1],
        seed_b[2] - seed_a[2],
    );
    let length =
        (direction.0 * direction.0 + direction.1 * direction.1 + direction.2 * direction.2).sqrt();
    if length < 1e-12 {
        return Some(vec![seed_a, seed_b]);
    }
    let axis = (
        direction.0 / length,
        direction.1 / length,
        direction.2 / length,
    );
    let origin = seed_a;

    let mut kept: Vec<[f64; 3]> = Vec::new();
    for &(a, b) in segments {
        let seg_dir = (b[0] - a[0], b[1] - a[1], b[2] - a[2]);
        let seg_len =
            (seg_dir.0 * seg_dir.0 + seg_dir.1 * seg_dir.1 + seg_dir.2 * seg_dir.2).sqrt();
        if seg_len < 1e-12 {
            continue;
        }
        let unit = (
            seg_dir.0 / seg_len,
            seg_dir.1 / seg_len,
            seg_dir.2 / seg_len,
        );
        if _dot(unit, axis).abs() < 1.0 - direction_tol {
            continue;
        }
        for point in [a, b] {
            let rel = (
                point[0] - origin[0],
                point[1] - origin[1],
                point[2] - origin[2],
            );
            let cross = _cross(rel, axis);
            if (cross.0 * cross.0 + cross.1 * cross.1 + cross.2 * cross.2).sqrt() > line_tol {
                continue;
            }
            kept.push(point);
        }
    }

    if kept.len() < 2 {
        return Some(vec![seed_a, seed_b]);
    }

    let proj = |point: [f64; 3]| -> f64 {
        _dot(
            (
                point[0] - origin[0],
                point[1] - origin[1],
                point[2] - origin[2],
            ),
            axis,
        )
    };

    let min_t = kept.iter().map(|&p| proj(p)).fold(f64::INFINITY, f64::min);
    let max_t = kept
        .iter()
        .map(|&p| proj(p))
        .fold(f64::NEG_INFINITY, f64::max);
    Some(vec![
        [
            origin[0] + axis.0 * min_t,
            origin[1] + axis.1 * min_t,
            origin[2] + axis.2 * min_t,
        ],
        [
            origin[0] + axis.0 * max_t,
            origin[1] + axis.1 * max_t,
            origin[2] + axis.2 * max_t,
        ],
    ])
}

// py: classifier/sheet_unfold.py::_project_to_plane @ 476b03245d36
pub fn _project_to_plane(point: [f64; 3], face: &FaceFeature) -> (f64, f64, f64) {
    let normal = face
        .oriented_normal
        .or(face.normal)
        .unwrap_or((0.0, 0.0, 1.0));
    let relative = (
        point[0] - face.center.0,
        point[1] - face.center.1,
        point[2] - face.center.2,
    );
    let distance = _dot(relative, normal);
    (
        point[0] - normal.0 * distance,
        point[1] - normal.1 * distance,
        point[2] - normal.2 * distance,
    )
}

// py: classifier/sheet_unfold.py::_face_loops_uv @ b868834c439b
pub fn _face_loops_uv(
    geometry: &StepGeometry,
    face_id: i64,
    placement: &_PanelPlacement,
    mut edge_ids_out: Option<&mut Vec<Vec<i64>>>,
) -> Option<Vec<Vec<[f64; 2]>>> {
    let shape = geometry.shape_ref()?;
    let mut explorer = TopExp_Explorer::new(shape, TopAbs_FACE).ok()?;
    let mut face_opt = None;
    let mut index: i64 = 0;
    while explorer.More() {
        if index == face_id {
            if let Ok(cur) = explorer.Current() {
                if let Ok(f) = topods::Face(&cur) {
                    face_opt = Some(f);
                }
            }
            break;
        }
        index += 1;
        explorer.Next();
    }
    let face = face_opt?;

    let mut loops: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut loop_edges: Vec<Vec<i64>> = Vec::new();
    let mut wire_explorer = TopExp_Explorer::new(&face, TopAbs_WIRE).ok()?;
    while wire_explorer.More() {
        if let Ok(w_shape) = wire_explorer.Current() {
            if let Ok(wire) = topods::Wire(&w_shape) {
                if let Ok(mut ordered) = BRepTools_WireExplorer::new(&wire, Some(&face)) {
                    let mut points: Vec<[f64; 2]> = Vec::new();
                    let mut edges: Vec<i64> = Vec::new();
                    while ordered.More() {
                        if let Ok(edge) = ordered.Current() {
                            if edge_ids_out.is_some() {
                                if let Some(mapped) = edge_index(geometry, &edge) {
                                    edges.push(mapped);
                                }
                            }
                            if let Ok(curve) = BRepAdaptor_Curve::new(&edge) {
                                let mut first = curve.FirstParameter();
                                let mut last = curve.LastParameter();
                                if edge.Orientation() == TopAbs_Orientation::TopAbs_REVERSED {
                                    std::mem::swap(&mut first, &mut last);
                                }
                                let sample_count: usize =
                                    if curve.GetType() == GeomAbs_CurveType::GeomAbs_Line {
                                        2
                                    } else {
                                        33
                                    };
                                let denom = (sample_count.saturating_sub(1)).max(1) as f64;
                                for sample in 0..sample_count {
                                    let parameter =
                                        first + (last - first) * (sample as f64) / denom;
                                    if let Ok(point) = curve.Value(parameter) {
                                        let uv = placement.world_to_uv([
                                            point.X(),
                                            point.Y(),
                                            point.Z(),
                                        ]);
                                        let projected = [py_round(uv[0], 6), py_round(uv[1], 6)];
                                        if points.last().copied() != Some(projected) {
                                            points.push(projected);
                                        }
                                    }
                                }
                            }
                        }
                        ordered.Next();
                    }
                    if points.len() >= 3 {
                        if points.first() == points.last() {
                            points.pop();
                        }
                        loops.push(points);
                        loop_edges.push(edges);
                    }
                }
            }
        }
        wire_explorer.Next();
    }
    if loops.is_empty() {
        return None;
    }
    let mut order: Vec<usize> = (0..loops.len()).collect();
    order.sort_by(|&a, &b| {
        PyFloat(_polygon_area(&loops[b]).abs()).cmp(&PyFloat(_polygon_area(&loops[a]).abs()))
    });
    if let Some(out_eids) = edge_ids_out.as_deref_mut() {
        for &idx in &order {
            out_eids.push(loop_edges[idx].clone());
        }
    }
    Some(order.into_iter().map(|idx| loops[idx].clone()).collect())
}

/// Extract exact analytic 2D curves for each wire of `face_id` in the same
/// area-sorted order as `_face_loops_uv`.
pub fn _face_loop_curves_uv(
    geometry: &StepGeometry,
    face_id: i64,
    placement: &_PanelPlacement,
) -> Vec<Option<crate::contour_curves::ContourCurve>> {
    let Some(shape) = geometry.shape_ref() else {
        return Vec::new();
    };
    let Ok(mut explorer) = TopExp_Explorer::new(shape, TopAbs_FACE) else {
        return Vec::new();
    };
    let mut face_opt = None;
    let mut index: i64 = 0;
    while explorer.More() {
        if index == face_id {
            if let Ok(cur) = explorer.Current() {
                if let Ok(f) = topods::Face(&cur) {
                    face_opt = Some(f);
                }
            }
            break;
        }
        index += 1;
        explorer.Next();
    }
    let Some(face) = face_opt else {
        return Vec::new();
    };

    let mut loops: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut curves: Vec<Option<crate::contour_curves::ContourCurve>> = Vec::new();
    let Ok(mut wire_explorer) = TopExp_Explorer::new(&face, TopAbs_WIRE) else {
        return Vec::new();
    };
    while wire_explorer.More() {
        if let Ok(w_shape) = wire_explorer.Current() {
            if let Ok(wire) = topods::Wire(&w_shape) {
                let wire_curve = crate::contour_curves::extract_wire_curve(
                    &wire,
                    &face,
                    placement.origin,
                    placement.u_axis,
                    placement.v_axis,
                );
                if let Ok(mut ordered) = BRepTools_WireExplorer::new(&wire, Some(&face)) {
                    let mut points: Vec<[f64; 2]> = Vec::new();
                    while ordered.More() {
                        if let Ok(edge) = ordered.Current() {
                            if let Ok(curve) = BRepAdaptor_Curve::new(&edge) {
                                let mut first = curve.FirstParameter();
                                let mut last = curve.LastParameter();
                                if edge.Orientation() == TopAbs_Orientation::TopAbs_REVERSED {
                                    std::mem::swap(&mut first, &mut last);
                                }
                                let sample_count: usize =
                                    if curve.GetType() == GeomAbs_CurveType::GeomAbs_Line {
                                        2
                                    } else {
                                        33
                                    };
                                let denom = (sample_count.saturating_sub(1)).max(1) as f64;
                                for sample in 0..sample_count {
                                    let parameter =
                                        first + (last - first) * (sample as f64) / denom;
                                    if let Ok(point) = curve.Value(parameter) {
                                        let uv = placement.world_to_uv([
                                            point.X(),
                                            point.Y(),
                                            point.Z(),
                                        ]);
                                        let projected = [py_round(uv[0], 6), py_round(uv[1], 6)];
                                        if points.last().copied() != Some(projected) {
                                            points.push(projected);
                                        }
                                    }
                                }
                            }
                        }
                        ordered.Next();
                    }
                    if points.len() >= 3 {
                        if points.first() == points.last() {
                            points.pop();
                        }
                        loops.push(points);
                        curves.push(wire_curve);
                    }
                }
            }
        }
        wire_explorer.Next();
    }
    let mut order: Vec<usize> = (0..loops.len()).collect();
    order.sort_by(|&a, &b| {
        PyFloat(_polygon_area(&loops[b]).abs()).cmp(&PyFloat(_polygon_area(&loops[a]).abs()))
    });
    order.into_iter().map(|idx| curves[idx].clone()).collect()
}

// py: classifier/sheet_unfold.py::_fallback_panel_rectangle @ c155c7bbf0fb
pub fn _fallback_panel_rectangle(
    geometry: &StepGeometry,
    face_id: i64,
    bends: &[JsonMap<String, Value>],
) -> Vec<[f64; 2]> {
    let face = &geometry.face_features[face_id as usize];
    let placement = _PanelPlacement::from_face(face);
    let mut length = 0.0_f64;
    for bend in bends {
        if map_i64(bend, "fixed_panel_id") == Some(face_id)
            || map_i64(bend, "moving_panel_id") == Some(face_id)
        {
            length = length.max(map_f64(bend, "length").unwrap_or(0.0));
        }
    }
    if length <= 1e-9 {
        if let Some(edges) = geometry.face_edges.get(&face_id) {
            for &edge_id in edges {
                length = length.max(geometry.edge_features[edge_id as usize].length);
            }
        }
    }
    if length == 0.0 {
        length = face.area.max(1.0).sqrt();
    }
    let depth = if length > 1e-9 {
        face.area / length
    } else {
        face.area.max(1.0).sqrt()
    };

    let mut bend_edge = None;
    for bend in bends {
        if map_i64(bend, "fixed_panel_id") == Some(face_id)
            || map_i64(bend, "moving_panel_id") == Some(face_id)
        {
            if let Some(edge) = _bend_edge_on_panel(geometry, bend, face_id) {
                bend_edge = Some(edge);
                break;
            }
        }
    }
    if let Some(be) = bend_edge {
        let uv0 = placement.world_to_uv(be[0]);
        let uv1 = placement.world_to_uv(be[1]);
        let axis = _unit2((uv1[0] - uv0[0], uv1[1] - uv0[1]));
        let mut normal = (-axis.1, axis.0);
        let center_uv = placement.world_to_uv([face.center.0, face.center.1, face.center.2]);
        let mid = ((uv0[0] + uv1[0]) * 0.5, (uv0[1] + uv1[1]) * 0.5);
        let to_center = (center_uv[0] - mid.0, center_uv[1] - mid.1);
        if _dot2(to_center, normal) < 0.0 {
            normal = (-normal.0, -normal.1);
        }
        let half = length * 0.5;
        let p0 = [mid.0 - axis.0 * half, mid.1 - axis.1 * half];
        let p1 = [mid.0 + axis.0 * half, mid.1 + axis.1 * half];
        let p2 = [p1[0] + normal.0 * depth, p1[1] + normal.1 * depth];
        let p3 = [p0[0] + normal.0 * depth, p0[1] + normal.1 * depth];
        return vec![p0, p1, p2, p3];
    }
    let (half_l, half_d) = (length * 0.5, depth * 0.5);
    vec![
        [-half_l, -half_d],
        [half_l, -half_d],
        [half_l, half_d],
        [-half_l, half_d],
    ]
}

// py: classifier/sheet_unfold.py::_reflect_point_across_line @ 2a50f32c1623
pub fn _reflect_point_across_line(point: [f64; 2], a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    let (ax, ay) = (b[0] - a[0], b[1] - a[1]);
    let length2 = ax * ax + ay * ay;
    if length2 < 1e-18 {
        return [point[0], point[1]];
    }
    let t = ((point[0] - a[0]) * ax + (point[1] - a[1]) * ay) / length2;
    let proj_x = a[0] + t * ax;
    let proj_y = a[1] + t * ay;
    [2.0 * proj_x - point[0], 2.0 * proj_y - point[1]]
}

// py: classifier/sheet_unfold.py::_reflect_placement_across_edge @ 3efae737439f
pub fn _reflect_placement_across_edge(
    placement: &_PanelPlacement,
    edge_a: [f64; 2],
    edge_b: [f64; 2],
) -> _PanelPlacement {
    let origin = _reflect_point_across_line(placement.uv_to_flat([0.0, 0.0]), edge_a, edge_b);
    let u_pt = _reflect_point_across_line(placement.uv_to_flat([1.0, 0.0]), edge_a, edge_b);
    let v_pt = _reflect_point_across_line(placement.uv_to_flat([0.0, 1.0]), edge_a, edge_b);
    _PanelPlacement::__init__(
        placement.origin,
        placement.u_axis,
        placement.v_axis,
        (origin[0], origin[1]),
        (u_pt[0] - origin[0], u_pt[1] - origin[1]),
        (v_pt[0] - origin[0], v_pt[1] - origin[1]),
    )
}

// py: classifier/sheet_unfold.py::_place_child_flange @ e5daf3277353
#[allow(clippy::too_many_arguments)]
pub fn _place_child_flange(
    local: &_PanelPlacement,
    child_uv_edge: &[[f64; 2]],
    child_uv_polygon: &[[f64; 2]],
    target: &[[f64; 2]],
    outward: (f64, f64),
    parent_polygon: &[[f64; 2]],
    bend_strip: &[[f64; 2]],
    span_edge: &[[f64; 2]],
    tol: f64,
) -> Option<(_PanelPlacement, Vec<[f64; 2]>)> {
    let dist2 = |a: [f64; 2], b: [f64; 2]| sc_py::py_hypot(b[0] - a[0], b[1] - a[1]);
    if dist2(child_uv_edge[0], child_uv_edge[1]) <= tol || dist2(target[0], target[1]) <= tol {
        return None;
    }
    let placement = _placement_matching_edge(local, child_uv_edge, target);
    let reflected = _reflect_placement_across_edge(&placement, target[0], target[1]);
    for candidate in [placement, reflected] {
        let mut polygon: Vec<[f64; 2]> = child_uv_polygon
            .iter()
            .map(|&point| candidate.uv_to_flat(point))
            .collect();
        polygon = _clip_polygon_to_segment_span(&polygon, span_edge[0], span_edge[1]);
        if polygon.len() < 3 || _polygon_area(&polygon).abs() <= tol * tol {
            continue;
        }
        let distances: Vec<f64> = polygon
            .iter()
            .map(|p| _dot2((p[0] - target[0][0], p[1] - target[0][1]), outward))
            .collect();
        let min_d = distances.iter().copied().fold(f64::INFINITY, f64::min);
        let max_d = distances.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        if min_d < -tol || max_d <= tol {
            continue;
        }
        if _polygons_overlap_interior(&polygon, parent_polygon, tol) {
            continue;
        }
        if _polygons_overlap_interior(&polygon, bend_strip, tol) {
            continue;
        }
        return Some((candidate, polygon));
    }
    None
}

// py: classifier/sheet_unfold.py::_polygons_overlap_interior @ 5d066af8ae51
pub fn _polygons_overlap_interior(first: &[[f64; 2]], second: &[[f64; 2]], tol: f64) -> bool {
    if first.len() < 3 || second.len() < 3 {
        return false;
    }
    let a = _aabb(first);
    let b = _aabb(second);
    if a.2.min(b.2) - a.0.max(b.0) <= tol || a.3.min(b.3) - a.1.max(b.1) <= tol {
        return false;
    }
    let first_edges: Vec<([f64; 2], [f64; 2])> = (0..first.len())
        .map(|i| (first[i], first[(i + 1) % first.len()]))
        .collect();
    let second_edges: Vec<([f64; 2], [f64; 2])> = (0..second.len())
        .map(|i| (second[i], second[(i + 1) % second.len()]))
        .collect();
    let dist2 = |u: [f64; 2], v: [f64; 2]| sc_py::py_hypot(v[0] - u[0], v[1] - u[1]);
    for &(p, q) in &first_edges {
        for &(r, s) in &second_edges {
            if _segments_properly_intersect(p, q, r, s, tol * dist2(p, q).max(dist2(r, s))) {
                return true;
            }
        }
    }

    let intervals = |edges: &[([f64; 2], [f64; 2])], y: f64| -> Vec<(f64, f64)> {
        let mut xs: Vec<f64> = edges
            .iter()
            .filter(|&&(p, q)| (p[1] > y) != (q[1] > y))
            .map(|&(p, q)| p[0] + (y - p[1]) * (q[0] - p[0]) / (q[1] - p[1]))
            .collect();
        xs.sort_by(|u, v| PyFloat(*u).cmp(&PyFloat(*v)));
        xs.chunks_exact(2).map(|c| (c[0], c[1])).collect()
    };

    let low = a.1.max(b.1);
    let high = a.3.min(b.3);
    let mut level_set: BTreeSet<PyFloat> = BTreeSet::new();
    level_set.insert(PyFloat(low));
    level_set.insert(PyFloat(high));
    for p in first.iter().chain(second.iter()) {
        if low < p[1] && p[1] < high {
            level_set.insert(PyFloat(p[1]));
        }
    }
    let levels: Vec<f64> = level_set.into_iter().map(|f| f.0).collect();
    for pair in levels.windows(2) {
        let (y0, y1) = (pair[0], pair[1]);
        if y1 - y0 <= tol {
            continue;
        }
        let y = (y0 + y1) * 0.5;
        let iv1 = intervals(&first_edges, y);
        let iv2 = intervals(&second_edges, y);
        for &(x0, x1) in &iv1 {
            for &(x2, x3) in &iv2 {
                if x1.min(x3) - x0.max(x2) > tol {
                    return true;
                }
            }
        }
    }
    false
}

// py: classifier/sheet_unfold.py::_apply_corner_miters @ 2f157ac7ccd4
pub fn _apply_corner_miters(
    flanges: &[Vec<[f64; 2]>],
    face_ids: &[i64],
    tree: &[(i64, i64, JsonMap<String, Value>)],
) -> (Vec<Vec<[f64; 2]>>, i64) {
    if flanges.len() < 2 {
        return (flanges.to_vec(), 0);
    }

    let mut result: Vec<Vec<[f64; 2]>> = flanges.to_vec();
    let mut miter_count: i64 = 0;
    let centroids: Vec<[f64; 2]> = result
        .iter()
        .filter(|p| !p.is_empty())
        .map(|p| {
            let c = _polygon_centroid(p);
            [c.0, c.1]
        })
        .collect();
    let body_center = _polygon_centroid(&centroids);
    let mut parent_of: HashMap<i64, i64> = HashMap::new();
    for &(parent, child, _) in tree {
        parent_of.insert(child, parent);
    }

    let is_parent_child = |first_id: i64, second_id: i64| -> bool {
        parent_of.get(&first_id) == Some(&second_id) || parent_of.get(&second_id) == Some(&first_id)
    };

    for i in 0..result.len() {
        for j in (i + 1)..result.len() {
            if is_parent_child(face_ids[i], face_ids[j]) {
                continue;
            }
            let first = result[i].clone();
            let second = result[j].clone();
            if _aabb_overlap_area(_aabb(&first), _aabb(&second)) < 1.0 {
                continue;
            }
            if !_flanges_are_perpendicular(&first, &second) {
                continue;
            }
            let (trimmed_first, trimmed_second) =
                _square_relief_overlapping_polygons(&first, &second);
            if let (Some(tf), Some(ts)) = (trimmed_first, trimmed_second) {
                result[i] = tf;
                result[j] = ts;
                miter_count += 1;
            }
        }
    }

    for i in 0..result.len() {
        for j in (i + 1)..result.len() {
            if is_parent_child(face_ids[i], face_ids[j]) {
                continue;
            }
            if parent_of.get(&face_ids[i]).is_some()
                && parent_of.get(&face_ids[i]) == parent_of.get(&face_ids[j])
            {
                continue;
            }
            let first = result[i].clone();
            let second = result[j].clone();
            if !_flanges_are_parallel(&first, &second) {
                continue;
            }
            if !_flanges_end_adjacent(&first, &second, 25.0) {
                continue;
            }
            let (trimmed_first, trimmed_second) =
                _miter_overlapping_polygons(&first, &second, Some(body_center));
            if let (Some(tf), Some(ts)) = (trimmed_first, trimmed_second) {
                result[i] = tf;
                result[j] = ts;
                miter_count += 1;
            }
        }
    }

    (result, miter_count)
}

// py: classifier/sheet_unfold.py::_flange_orientation @ c9c97a09b010
pub fn _flange_orientation(poly: &[[f64; 2]]) -> &'static str {
    let (min_x, min_y, max_x, max_y) = _aabb(poly);
    let width = max_x - min_x;
    let height = max_y - min_y;
    if width >= height * 1.15 {
        return "horizontal";
    }
    if height >= width * 1.15 {
        return "vertical";
    }
    "square"
}

// py: classifier/sheet_unfold.py::_flanges_are_parallel @ 153770ad15b2
pub fn _flanges_are_parallel(first: &[[f64; 2]], second: &[[f64; 2]]) -> bool {
    let o1 = _flange_orientation(first);
    let o2 = _flange_orientation(second);
    (o1 == "horizontal" && o2 == "horizontal") || (o1 == "vertical" && o2 == "vertical")
}

// py: classifier/sheet_unfold.py::_flanges_are_perpendicular @ 61992e8efc69
pub fn _flanges_are_perpendicular(first: &[[f64; 2]], second: &[[f64; 2]]) -> bool {
    let o1 = _flange_orientation(first);
    let o2 = _flange_orientation(second);
    (o1 == "horizontal" && o2 == "vertical") || (o1 == "vertical" && o2 == "horizontal")
}

// py: classifier/sheet_unfold.py::_flanges_end_adjacent @ 2131386d6ce4
pub fn _flanges_end_adjacent(first: &[[f64; 2]], second: &[[f64; 2]], gap: f64) -> bool {
    let a = _aabb(first);
    let b = _aabb(second);
    let orientation = _flange_orientation(first);
    if orientation == "vertical" {
        let x_overlap = a.2.min(b.2) - a.0.max(b.0);
        if x_overlap <= 0.0 {
            return false;
        }
        let y_gap = (a.1.max(b.1) - a.3.min(b.3)).max(0.0);
        let y_overlap_len = a.3.min(b.3) - a.1.max(b.1);
        let min_h = (a.3 - a.1).min(b.3 - b.1);
        if y_gap <= gap {
            return true;
        }
        return y_overlap_len > 0.0 && y_overlap_len <= (gap * 2.0).min((0.2 * min_h).max(2.0));
    }
    if orientation == "horizontal" {
        let y_overlap = a.3.min(b.3) - a.1.max(b.1);
        if y_overlap <= 0.0 {
            return false;
        }
        let x_gap = (a.0.max(b.0) - a.2.min(b.2)).max(0.0);
        let x_overlap_len = a.2.min(b.2) - a.0.max(b.0);
        let min_w = (a.2 - a.0).min(b.2 - b.0);
        if x_gap <= gap {
            return true;
        }
        return x_overlap_len > 0.0 && x_overlap_len <= (gap * 2.0).min((0.2 * min_w).max(2.0));
    }
    false
}

// py: classifier/sheet_unfold.py::_square_relief_overlapping_polygons @ 3e0e80b43bba
pub fn _square_relief_overlapping_polygons(
    first: &[[f64; 2]],
    second: &[[f64; 2]],
) -> (Option<Vec<[f64; 2]>>, Option<Vec<[f64; 2]>>) {
    let Some((min_x, min_y, max_x, max_y)) = _aabb_intersection(_aabb(first), _aabb(second)) else {
        return (None, None);
    };
    let c1 = _polygon_centroid(first);
    let c2 = _polygon_centroid(second);

    let trim_vertical = |poly: &[[f64; 2]], other_center: (f64, f64)| -> Vec<[f64; 2]> {
        let ab = _aabb(poly);
        let poly_cy = (ab.1 + ab.3) * 0.5;
        if other_center.1 >= poly_cy {
            _clip_polygon_keep_side(poly, ((min_x - 1.0, min_y), (max_x + 1.0, min_y)), -1.0)
        } else {
            _clip_polygon_keep_side(poly, ((min_x - 1.0, max_y), (max_x + 1.0, max_y)), 1.0)
        }
    };

    let trim_horizontal = |poly: &[[f64; 2]], other_center: (f64, f64)| -> Vec<[f64; 2]> {
        let ab = _aabb(poly);
        let poly_cx = (ab.0 + ab.2) * 0.5;
        if other_center.0 >= poly_cx {
            _clip_polygon_keep_side(poly, ((min_x, min_y - 1.0), (min_x, max_y + 1.0)), 1.0)
        } else {
            _clip_polygon_keep_side(poly, ((max_x, min_y - 1.0), (max_x, max_y + 1.0)), -1.0)
        }
    };

    let o1 = _flange_orientation(first);
    let (trimmed_first, trimmed_second) = if o1 == "vertical" {
        (trim_vertical(first, c2), trim_horizontal(second, c1))
    } else if o1 == "horizontal" {
        (trim_horizontal(first, c2), trim_vertical(second, c1))
    } else {
        return (None, None);
    };
    if trimmed_first.len() < 3 || trimmed_second.len() < 3 {
        return (None, None);
    }
    (Some(trimmed_first), Some(trimmed_second))
}

// py: classifier/sheet_unfold.py::_miter_overlapping_polygons @ 65fb55078fe9
pub fn _miter_overlapping_polygons(
    first: &[[f64; 2]],
    second: &[[f64; 2]],
    body_center: Option<(f64, f64)>,
) -> (Option<Vec<[f64; 2]>>, Option<Vec<[f64; 2]>>) {
    let a = _aabb(first);
    let b = _aabb(second);
    let box_opt = _aabb_intersection(a, b).or_else(|| _synthetic_end_joint_box(a, b, 1.0, 25.0));
    let Some((min_x, min_y, max_x, max_y)) = box_opt else {
        return (None, None);
    };
    let c1 = _polygon_centroid(first);
    let c2 = _polygon_centroid(second);
    let diag_right_outer = ((min_x, max_y), (max_x, min_y));
    let diag_left_outer = ((min_x, min_y), (max_x, max_y));

    let orientation = _flange_orientation(first);
    let bc = body_center.unwrap_or(((c1.0 + c2.0) * 0.5, (c1.1 + c2.1) * 0.5));
    let box_cx = (min_x + max_x) * 0.5;
    let box_cy = (min_y + max_y) * 0.5;
    let use_right = if orientation == "horizontal" {
        bc.1 < box_cy
    } else {
        bc.0 < box_cx
    };
    let mut line = if use_right {
        diag_right_outer
    } else {
        diag_left_outer
    };

    let side = |point: (f64, f64), clip_line: ((f64, f64), (f64, f64))| -> f64 {
        let ((ax, ay), (bx, by)) = clip_line;
        (bx - ax) * (point.1 - ay) - (by - ay) * (point.0 - ax)
    };

    let mut s1 = side(c1, line);
    let mut s2 = side(c2, line);
    if s1 * s2 >= 0.0 {
        let other = if use_right {
            diag_left_outer
        } else {
            diag_right_outer
        };
        s1 = side(c1, other);
        s2 = side(c2, other);
        if s1 * s2 >= 0.0 {
            return (None, None);
        }
        line = other;
    }

    let trimmed_first = _clip_polygon_keep_side(first, line, s1);
    let trimmed_second = _clip_polygon_keep_side(second, line, s2);
    if trimmed_first.len() < 3 || trimmed_second.len() < 3 {
        return (None, None);
    }
    (Some(trimmed_first), Some(trimmed_second))
}

// py: classifier/sheet_unfold.py::_synthetic_end_joint_box @ f6d49ffacdbc
pub fn _synthetic_end_joint_box(
    a: (f64, f64, f64, f64),
    b: (f64, f64, f64, f64),
    pad: f64,
    gap: f64,
) -> Option<(f64, f64, f64, f64)> {
    let x0 = a.0.max(b.0);
    let x1 = a.2.min(b.2);
    if x1 > x0 {
        let (low, high) = if a.3 <= b.1 + gap {
            (Some(a), Some(b))
        } else if b.3 <= a.1 + gap {
            (Some(b), Some(a))
        } else {
            (None, None)
        };
        if let (Some(lo), Some(hi)) = (low, high) {
            if hi.1 <= lo.3 + gap {
                let y = (lo.3 + hi.1) * 0.5;
                let half = pad.max((hi.1 - lo.3) * 0.5 + pad);
                return Some((x0, y - half, x1, y + half));
            }
        }
    }
    let y0 = a.1.max(b.1);
    let y1 = a.3.min(b.3);
    if y1 > y0 {
        let (left, right) = if a.2 <= b.0 + gap {
            (Some(a), Some(b))
        } else if b.2 <= a.0 + gap {
            (Some(b), Some(a))
        } else {
            (None, None)
        };
        if let (Some(lt), Some(rt)) = (left, right) {
            if rt.0 <= lt.2 + gap {
                let x = (lt.2 + rt.0) * 0.5;
                let half = pad.max((rt.0 - lt.2) * 0.5 + pad);
                return Some((x - half, y0, x + half, y1));
            }
        }
    }
    None
}

// py: classifier/sheet_unfold.py::_aabb_intersection @ d01aebe7d58d
pub fn _aabb_intersection(
    first: (f64, f64, f64, f64),
    second: (f64, f64, f64, f64),
) -> Option<(f64, f64, f64, f64)> {
    let x0 = first.0.max(second.0);
    let y0 = first.1.max(second.1);
    let x1 = first.2.min(second.2);
    let y1 = first.3.min(second.3);
    if x1 <= x0 || y1 <= y0 {
        return None;
    }
    Some((x0, y0, x1, y1))
}

// py: classifier/sheet_unfold.py::_clip_polygon_keep_side @ 7c529915871a
pub fn _clip_polygon_keep_side(
    poly: &[[f64; 2]],
    line: ((f64, f64), (f64, f64)),
    keep_sign: f64,
) -> Vec<[f64; 2]> {
    let ((ax, ay), (bx, by)) = line;
    let eps = 1e-9;

    let signed =
        |point: [f64; 2]| -> f64 { (bx - ax) * (point[1] - ay) - (by - ay) * (point[0] - ax) };

    let intersect = |p: [f64; 2], q: [f64; 2]| -> [f64; 2] {
        let (sp, sq) = (signed(p), signed(q));
        let denom = sp - sq;
        if denom.abs() < 1e-18 {
            return q;
        }
        let t = sp / denom;
        [p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])]
    };

    if keep_sign.abs() < eps {
        return poly.to_vec();
    }
    let want_positive = keep_sign > 0.0;
    if poly.is_empty() {
        return Vec::new();
    }
    let mut closed = poly.to_vec();
    closed.push(poly[0]);
    let mut clipped: Vec<[f64; 2]> = Vec::new();
    for pair in closed.windows(2) {
        let (start, end) = (pair[0], pair[1]);
        let start_in = if want_positive {
            signed(start) >= -eps
        } else {
            signed(start) <= eps
        };
        let end_in = if want_positive {
            signed(end) >= -eps
        } else {
            signed(end) <= eps
        };
        if start_in && end_in {
            clipped.push(end);
        } else if start_in && !end_in {
            clipped.push(intersect(start, end));
        } else if !start_in && end_in {
            clipped.push(intersect(start, end));
            clipped.push(end);
        }
    }
    let mut cleaned: Vec<[f64; 2]> = Vec::new();
    for point in clipped {
        let rounded = [py_round(point[0], 6), py_round(point[1], 6)];
        if cleaned.last().copied() != Some(rounded) {
            cleaned.push(rounded);
        }
    }
    if cleaned.len() >= 2 && cleaned.first() == cleaned.last() {
        cleaned.pop();
    }
    cleaned
}

// py: classifier/sheet_unfold.py::_edge_direction_2d @ c1f047a97440
pub fn _edge_direction_2d(p0: [f64; 2], p1: [f64; 2]) -> (f64, f64) {
    _unit2((p1[0] - p0[0], p1[1] - p0[1]))
}

// py: classifier/sheet_unfold.py::_rectify_flange_polygon @ d522b604c955
pub fn _rectify_flange_polygon(
    poly: &[[f64; 2]],
    bend_dir: (f64, f64),
    min_fill_ratio: f64,
) -> Vec<[f64; 2]> {
    if poly.len() < 3 {
        return poly.to_vec();
    }
    let axis = _unit2(bend_dir);
    let normal = (-axis.1, axis.0);
    let origin = poly[0];
    let us: Vec<f64> = poly
        .iter()
        .map(|p| _dot2((p[0] - origin[0], p[1] - origin[1]), axis))
        .collect();
    let vs: Vec<f64> = poly
        .iter()
        .map(|p| _dot2((p[0] - origin[0], p[1] - origin[1]), normal))
        .collect();
    let min_u = us.iter().copied().fold(f64::INFINITY, f64::min);
    let max_u = us.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let min_v = vs.iter().copied().fold(f64::INFINITY, f64::min);
    let max_v = vs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let width = max_u - min_u;
    let height = max_v - min_v;
    if width < 1e-6 || height < 1e-6 {
        return poly.to_vec();
    }
    let rect_area = width * height;
    let poly_area = _polygon_area(poly).abs();
    if rect_area < 1e-6 || poly_area / rect_area < min_fill_ratio {
        return poly.to_vec();
    }
    let corner = |u: f64, v: f64| -> [f64; 2] {
        [
            origin[0] + axis.0 * u + normal.0 * v,
            origin[1] + axis.1 * u + normal.1 * v,
        ]
    };
    vec![
        corner(min_u, min_v),
        corner(max_u, min_v),
        corner(max_u, max_v),
        corner(min_u, max_v),
    ]
}

// py: classifier/sheet_unfold.py::_outward_normal_2d @ 5dcd4fbe7d99
pub fn _outward_normal_2d(p0: [f64; 2], p1: [f64; 2], interior_point: (f64, f64)) -> (f64, f64) {
    let axis = _unit2((p1[0] - p0[0], p1[1] - p0[1]));
    let mut normal = (-axis.1, axis.0);
    let mid = ((p0[0] + p1[0]) * 0.5, (p0[1] + p1[1]) * 0.5);
    let to_interior = (interior_point.0 - mid.0, interior_point.1 - mid.1);
    if _dot2(to_interior, normal) > 0.0 {
        normal = (-normal.0, -normal.1);
    }
    normal
}

// py: classifier/sheet_unfold.py::_union_outline @ 7203247b5f25
pub fn _union_outline(
    flanges: &[Vec<[f64; 2]>],
    bend_rects: &[Vec<[f64; 2]>],
) -> (Option<Vec<[f64; 2]>>, Option<String>) {
    let polygons: Vec<Vec<[f64; 2]>> = flanges
        .iter()
        .chain(bend_rects.iter())
        .filter(|p| p.len() >= 3)
        .cloned()
        .collect();
    if polygons.is_empty() {
        return (None, Some("empty_outline".to_string()));
    }
    if let Some(fused) = _boolean_union_polygons(&polygons) {
        if fused.len() >= 3 {
            return (Some(fused), None);
        }
    }
    let largest =
        sc_py::py_max_by_key(polygons, |p| PyFloat(_polygon_area(p).abs())).unwrap_or_default();
    (
        Some(largest),
        Some("outline_union_fallback_largest_flange".to_string()),
    )
}

// py: classifier/sheet_unfold.py::_is_nearly_aa_rectangle @ 64b5bdc30b7c
pub fn _is_nearly_aa_rectangle(poly: &[[f64; 2]], tol: f64) -> bool {
    if poly.len() < 4 {
        return false;
    }
    let b = _aabb(poly);
    let width = b.2 - b.0;
    let height = b.3 - b.1;
    if width < 1e-9 || height < 1e-9 {
        return false;
    }
    let area = _polygon_area(poly).abs();
    if area < 0.92 * width * height {
        return false;
    }
    for point in poly {
        let on_x = (point[0] - b.0).abs() <= tol || (point[0] - b.2).abs() <= tol;
        let on_y = (point[1] - b.1).abs() <= tol || (point[1] - b.3).abs() <= tol;
        if !(on_x || on_y) {
            return false;
        }
    }
    true
}

// py: classifier/sheet_unfold.py::_rectilinear_union_from_polygons @ 0e6a0ca80c0a
pub fn _rectilinear_union_from_polygons(polygons: &[Vec<[f64; 2]>]) -> Option<Vec<[f64; 2]>> {
    let boxes: Vec<(f64, f64, f64, f64)> = polygons
        .iter()
        .filter(|p| p.len() >= 3)
        .map(|p| _aabb(p))
        .collect();
    _rectilinear_union_from_boxes(&boxes)
}
