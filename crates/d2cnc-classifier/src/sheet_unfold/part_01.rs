//! Part 01 of `classifier/sheet_unfold.py` (21 functions).

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use sc_py::{py_round, IndexMap, JsonMap, PyFloat, Value};

use crate::contour_sources::contour_source;
use crate::models::{FaceFeature, StepGeometry};

use super::*;

// py: classifier/sheet_unfold.py::_unfold_fail @ 11e547bae276
pub fn _unfold_fail(code: &str) -> (Option<JsonMap<String, Value>>, JsonMap<String, Value>) {
    let mut failure = JsonMap::new();
    failure.insert("code".to_string(), Value::String(code.to_string()));
    failure.insert(
        "message".to_string(),
        Value::String(unfold_failure_message(code).to_string()),
    );
    (None, failure)
}

// py: classifier/sheet_unfold.py::unfold_blank_flat_pattern @ 33f09e06b8d3
pub fn unfold_blank_flat_pattern(
    geometry: &StepGeometry,
    blank: &mut JsonMap<String, Value>,
    datum: Option<&JsonMap<String, Value>>,
    k_factor: f64,
    thickness_pairs: Option<&[JsonMap<String, Value>]>,
) -> Option<JsonMap<String, Value>> {
    let (pattern, _failure) =
        unfold_blank_flat_pattern_with_failure(geometry, blank, datum, k_factor, thickness_pairs);
    pattern
}

// py: classifier/sheet_unfold.py::unfold_blank_flat_pattern_with_failure @ a2467c2aa004
pub fn unfold_blank_flat_pattern_with_failure(
    geometry: &StepGeometry,
    blank: &mut JsonMap<String, Value>,
    datum: Option<&JsonMap<String, Value>>,
    k_factor: f64,
    thickness_pairs: Option<&[JsonMap<String, Value>]>,
) -> (
    Option<JsonMap<String, Value>>,
    Option<JsonMap<String, Value>>,
) {
    let side_map = _thickness_side_map(geometry, blank, datum, thickness_pairs);
    let mut bends: Vec<JsonMap<String, Value>> = Vec::new();
    if let Some(raw_bends) = blank.get("bends").and_then(Value::as_array) {
        for bend_val in raw_bends {
            let Some(bend) = bend_val.as_object() else {
                continue;
            };
            let Some(fixed_raw) = map_i64(bend, "fixed_panel_id") else {
                continue;
            };
            let Some(moving_raw) = map_i64(bend, "moving_panel_id") else {
                continue;
            };
            let mut remapped = bend.clone();
            let fixed_id = *side_map.get(&fixed_raw).unwrap_or(&fixed_raw);
            let moving_id = *side_map.get(&moving_raw).unwrap_or(&moving_raw);
            remapped.insert("fixed_panel_id".to_string(), Value::from(fixed_id));
            remapped.insert("moving_panel_id".to_string(), Value::from(moving_id));
            if let Some(seg_arr) = bend
                .get("segment_moving_panel_ids")
                .and_then(Value::as_array)
            {
                if !seg_arr.is_empty() {
                    let mapped_segs: Vec<Value> = seg_arr
                        .iter()
                        .filter_map(val_to_i64)
                        .map(|panel_id| Value::from(*side_map.get(&panel_id).unwrap_or(&panel_id)))
                        .collect();
                    remapped.insert(
                        "segment_moving_panel_ids".to_string(),
                        Value::Array(mapped_segs),
                    );
                }
            }
            if fixed_id == moving_id {
                continue;
            }
            bends.push(remapped);
        }
    }
    if bends.is_empty() {
        let (p, f) = _unfold_fail("no_panel_linked_bends");
        return (p, Some(f));
    }

    let graph = _bend_graph(&bends);
    if graph.is_empty() {
        let (p, f) = _unfold_fail("disconnected_bend_graph");
        return (p, Some(f));
    }

    let root_id = _choose_root(blank, datum, &graph, geometry, Some(&side_map));
    let Some(root_id) = root_id.filter(|id| graph.contains_key(id)) else {
        let (p, f) = _unfold_fail("no_unfold_root");
        return (p, Some(f));
    };

    let Some(tree) = _build_unfold_tree(&graph, root_id, &bends) else {
        let (p, f) = _unfold_fail("disconnected_unfold_tree");
        return (p, Some(f));
    };

    let mut placements: IndexMap<i64, _PanelPlacement> = IndexMap::new();
    let root_face = &geometry.face_features[root_id as usize];
    placements.insert(root_id, _PanelPlacement::from_face(root_face));

    let mut bend_lines: Vec<JsonMap<String, Value>> = Vec::new();
    let mut emitted_bend_line_ids: BTreeSet<String> = BTreeSet::new();
    let mut emitted_ba_ids: BTreeSet<String> = BTreeSet::new();
    let mut flange_polygons: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut flange_face_ids: Vec<i64> = Vec::new();
    let mut internal_contours: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut internal_curves: Vec<Option<crate::contour_curves::ContourCurve>> = Vec::new();
    let mut bend_rectangles: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut bend_outline_rects: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut warnings: Vec<String> = Vec::new();

    let mut internal_sources: Vec<JsonMap<String, Value>> = Vec::new();
    let mut root_edge_ids: Vec<Vec<i64>> = Vec::new();
    let mut root_loops = _panel_loops_uv(
        geometry,
        root_id,
        &placements[&root_id],
        &bends,
        Some(&mut root_edge_ids),
    )
    .unwrap_or_default();
    if root_loops.is_empty() {
        root_loops = vec![_fallback_panel_rectangle(geometry, root_id, &bends)];
    }
    if root_loops.is_empty() || root_loops[0].len() < 3 {
        let (p, f) = _unfold_fail("invalid_root_contour");
        return (p, Some(f));
    }
    flange_polygons.push(
        root_loops[0]
            .iter()
            .map(|&point| placements[&root_id].uv_to_flat(point))
            .collect(),
    );
    flange_face_ids.push(root_id);
    let root_curves = _face_loop_curves_uv(geometry, root_id, &placements[&root_id]);
    let root_det = placements[&root_id].flat_u.0 * placements[&root_id].flat_v.1
        - placements[&root_id].flat_u.1 * placements[&root_id].flat_v.0;
    for (offset, loop_uv) in root_loops[1..].iter().enumerate() {
        let index = offset + 1;
        internal_contours.push(
            loop_uv
                .iter()
                .map(|&point| placements[&root_id].uv_to_flat(point))
                .collect(),
        );
        internal_curves.push(root_curves.get(index).and_then(|c| c.as_ref()).map(|c| {
            crate::contour_curves::transform_contour_curve(
                c,
                |pt| placements[&root_id].uv_to_flat(pt),
                root_det >= 0.0,
            )
        }));
        let eids: &[i64] = if index < root_edge_ids.len() {
            &root_edge_ids[index]
        } else {
            &[]
        };
        internal_sources.push(contour_source(geometry, root_id, Some(eids), false));
    }

    for &(parent_id, child_id, ref bend) in &tree {
        let parent = placements[&parent_id].clone();
        let span_parent_edge = _bend_edge_on_panel(geometry, bend, parent_id);
        let mut child_edge = _bend_edge_on_panel(geometry, bend, child_id);
        let parent_edge = _parent_edge_for_child_span(
            geometry,
            bend,
            parent_id,
            child_edge.as_deref(),
            span_parent_edge.as_deref(),
        )
        .or_else(|| _bend_edge_between_panels(geometry, bend, parent_id, child_id))
        .or_else(|| span_parent_edge.clone());

        let (Some(parent_edge), Some(mut child_edge_pts)) = (parent_edge, child_edge.take()) else {
            let bid = bend
                .get("id")
                .map(|v| match v {
                    Value::String(s) => s.clone(),
                    Value::Null => "None".to_string(),
                    other => other.to_string(),
                })
                .unwrap_or_else(|| "None".to_string());
            warnings.push(format!("missing_bend_edge:{bid}"));
            continue;
        };

        let child_local = _PanelPlacement::from_face(&geometry.face_features[child_id as usize]);

        if _distance3(child_edge_pts[0], parent_edge[0])
            + _distance3(child_edge_pts[1], parent_edge[1])
            > _distance3(child_edge_pts[0], parent_edge[1])
                + _distance3(child_edge_pts[1], parent_edge[0])
        {
            child_edge_pts = vec![child_edge_pts[1], child_edge_pts[0]];
        }

        let parent_flat_edge: Vec<[f64; 2]> = parent_edge
            .iter()
            .map(|&point| parent.world_to_flat(point))
            .collect();
        let child_uv_edge: Vec<[f64; 2]> = child_edge_pts
            .iter()
            .map(|&point| child_local.world_to_uv(point))
            .collect();
        let ba = _bend_allowance(bend, k_factor);
        let parent_poly: Vec<[f64; 2]> = flange_polygons
            .iter()
            .zip(flange_face_ids.iter())
            .find(|(_, &fid)| fid == parent_id)
            .map(|(poly, _)| poly.clone())
            .unwrap_or_else(|| {
                let c = geometry.face_features[parent_id as usize].center;
                vec![parent.world_to_flat([c.0, c.1, c.2])]
            });
        let span_seed = span_parent_edge
            .clone()
            .unwrap_or_else(|| parent_edge.clone());
        let span_edge = _extend_edge_along_panel(geometry, parent_id, &span_seed, 0.15, 1.5)
            .unwrap_or(span_seed);
        let span_flat: Vec<[f64; 2]> = span_edge
            .iter()
            .map(|&point| parent.world_to_flat(point))
            .collect();
        let outward = _outward_normal_2d(
            parent_flat_edge[0],
            parent_flat_edge[1],
            _polygon_centroid(&parent_poly),
        );
        let target = vec![
            _add2(parent_flat_edge[0], _scale2(outward, ba)),
            _add2(parent_flat_edge[1], _scale2(outward, ba)),
        ];
        let span_target = vec![
            _add2(span_flat[0], _scale2(outward, ba)),
            _add2(span_flat[1], _scale2(outward, ba)),
        ];

        let bend_id = map_str(bend, "id").unwrap_or_default();
        let seg_movers_len = bend
            .get("segment_moving_panel_ids")
            .and_then(Value::as_array)
            .map(|a| a.len())
            .unwrap_or(0);
        let notch_split = seg_movers_len > 1;
        let strip_edge = if notch_split {
            &parent_flat_edge
        } else {
            &span_flat
        };
        let strip_target = if notch_split { &target } else { &span_target };
        let ba_quad = vec![
            strip_edge[0],
            strip_edge[1],
            strip_target[1],
            strip_target[0],
        ];
        let mut child_edge_ids: Vec<Vec<i64>> = Vec::new();
        let child_loops = _panel_loops_uv(
            geometry,
            child_id,
            &child_local,
            &bends,
            Some(&mut child_edge_ids),
        )
        .filter(|loops| !loops.is_empty())
        .unwrap_or_else(|| vec![_fallback_panel_rectangle(geometry, child_id, &bends)]);
        if child_loops.is_empty() || child_loops[0].len() < 3 {
            warnings.push(format!("missing_child_contour:{child_id}"));
            continue;
        }
        let placed = _place_child_flange(
            &child_local,
            &child_uv_edge,
            &child_loops[0],
            &target,
            outward,
            &parent_poly,
            &ba_quad,
            &span_flat,
            1e-6,
        );
        let Some((child_placement, child_flat)) = placed else {
            let (p, f) = _unfold_fail("flange_laid_backward");
            return (p, Some(f));
        };

        if notch_split || !emitted_ba_ids.contains(&bend_id) {
            bend_outline_rects.push(ba_quad.clone());
            bend_rectangles.push(_inflate_quad(&ba_quad, 0.2));
            if !bend_id.is_empty() && !notch_split {
                emitted_ba_ids.insert(bend_id.clone());
            }
        }
        placements.insert(child_id, child_placement.clone());

        let mut centerline = _centerline_between_flanges(
            &parent_poly,
            &child_flat,
            span_flat[0],
            span_flat[1],
            outward,
        )
        .unwrap_or_else(|| {
            vec![
                _add2(span_flat[0], _scale2(outward, ba * 0.5)),
                _add2(span_flat[1], _scale2(outward, ba * 0.5)),
            ]
        });

        if !bend_id.is_empty() && !emitted_bend_line_ids.contains(&bend_id) {
            let line_gap = (ba * 0.35).max(0.5).min(ba * 0.5);
            let (d0, d1) = _shorten_segment_2d(centerline[0], centerline[1], line_gap);
            let mut drawn = vec![d0, d1];
            if seg_movers_len > 1 {
                let united_center = vec![
                    _add2(span_flat[0], _scale2(outward, ba * 0.5)),
                    _add2(span_flat[1], _scale2(outward, ba * 0.5)),
                ];
                let (u0, u1) = _shorten_segment_2d(united_center[0], united_center[1], line_gap);
                drawn = vec![u0, u1];
                centerline = united_center;
            }
            let mut line = JsonMap::new();
            line.insert(
                "id".to_string(),
                bend.get("id").cloned().unwrap_or(Value::Null),
            );
            line.insert(
                "start".to_string(),
                serde_json::json!([py_round(drawn[0][0], 6), py_round(drawn[0][1], 6)]),
            );
            line.insert(
                "end".to_string(),
                serde_json::json!([py_round(drawn[1][0], 6), py_round(drawn[1][1], 6)]),
            );
            line.insert(
                "dfm_start".to_string(),
                serde_json::json!([py_round(centerline[0][0], 6), py_round(centerline[0][1], 6)]),
            );
            line.insert(
                "dfm_end".to_string(),
                serde_json::json!([py_round(centerline[1][0], 6), py_round(centerline[1][1], 6)]),
            );
            let dir_str = bend
                .get("direction")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
                .unwrap_or("up");
            line.insert("direction".to_string(), Value::String(dir_str.to_string()));
            line.insert("bend_zone_width".to_string(), Value::from(py_round(ba, 6)));
            bend_lines.push(line);
            emitted_bend_line_ids.insert(bend_id);
        }
        flange_polygons.push(child_flat);
        flange_face_ids.push(child_id);
        let child_curves = _face_loop_curves_uv(geometry, child_id, &child_local);
        let child_det = child_placement.flat_u.0 * child_placement.flat_v.1
            - child_placement.flat_u.1 * child_placement.flat_v.0;
        for (offset, loop_uv) in child_loops[1..].iter().enumerate() {
            let index = offset + 1;
            let unclipped: Vec<[f64; 2]> = loop_uv
                .iter()
                .map(|&point| child_placement.uv_to_flat(point))
                .collect();
            let hole = _clip_polygon_to_segment_span(&unclipped, span_flat[0], span_flat[1]);
            if hole.len() >= 3 {
                let clipped = _contour_changed(&unclipped, &hole);
                internal_contours.push(hole);
                internal_curves.push(if clipped {
                    None
                } else {
                    child_curves.get(index).and_then(|c| c.as_ref()).map(|c| {
                        crate::contour_curves::transform_contour_curve(
                            c,
                            |pt| child_placement.uv_to_flat(pt),
                            child_det >= 0.0,
                        )
                    })
                });
                let eids: &[i64] = if index < child_edge_ids.len() {
                    &child_edge_ids[index]
                } else {
                    &[]
                };
                internal_sources.push(contour_source(geometry, child_id, Some(eids), clipped));
            }
        }
    }

    if flange_polygons.is_empty() {
        let (p, f) = _unfold_fail("no_flange_polygons");
        return (p, Some(f));
    }

    let (new_flanges, miter_count) =
        _apply_corner_miters(&flange_polygons, &flange_face_ids, &tree);
    flange_polygons = new_flanges;
    if miter_count > 0 {
        warnings.push(format!("corner_miters_applied:{miter_count}"));
    }

    let overlap = _flange_overlap_warning(&flange_polygons);
    if overlap {
        warnings.push("self_overlapping_flanges".to_string());
    }

    let mut outline_parts: Vec<Vec<[f64; 2]>> = Vec::new();
    outline_parts.extend(flange_polygons.iter().cloned());
    outline_parts.extend(bend_outline_rects.iter().cloned());
    let (mut outer, fuse_warning) = _union_outline(&flange_polygons, &bend_rectangles);
    let mut outline_method = fuse_warning.unwrap_or_else(|| "polygon_boolean_union".to_string());
    if outer.as_ref().map(|o| o.len() < 3).unwrap_or(true)
        || !outer
            .as_ref()
            .map(|o| _outline_covers_polygons(o, &flange_polygons, 0.5))
            .unwrap_or(false)
    {
        if let Some(rectilinear) = _rectilinear_union_from_polygons(&outline_parts) {
            if rectilinear.len() >= 4 {
                let candidate = _apply_flange_outer_notches(&rectilinear, &flange_polygons);
                if _outline_covers_polygons(&candidate, &flange_polygons, 0.75) {
                    outer = Some(candidate);
                    outline_method = "rectilinear_with_notches".to_string();
                    warnings.push("boolean_outline_fallback_rectilinear".to_string());
                }
            }
        }
        if outer.is_none()
            || !outer
                .as_ref()
                .map(|o| _outline_covers_polygons(o, &flange_polygons, 0.5))
                .unwrap_or(false)
        {
            let boxes: Vec<(f64, f64, f64, f64)> = outline_parts
                .iter()
                .filter(|poly| poly.len() >= 3)
                .map(|poly| _aabb(poly))
                .collect();
            let merged_boxes = _merge_near_boxes(&boxes, 0.35);
            if let Some(padded) = _rectilinear_union_from_boxes(&merged_boxes) {
                if padded.len() >= 4 {
                    let candidate = _apply_flange_outer_notches(&padded, &flange_polygons);
                    if _outline_covers_polygons(&candidate, &flange_polygons, 0.5) {
                        outer = Some(candidate);
                        outline_method = "merged_rectilinear_outline".to_string();
                        warnings.push("boolean_outline_dropped_flanges".to_string());
                    }
                }
            }
        }
    }
    let Some(mut outer) = outer.filter(|o| o.len() >= 3) else {
        if warnings.iter().any(|w| w.starts_with("flange_inside_out:")) {
            let (p, f) = _unfold_fail("flange_inside_out");
            return (p, Some(f));
        }
        let (p, f) = _unfold_fail("invalid_outer_contour");
        return (p, Some(f));
    };

    let (o2, relief_count) =
        _apply_safe_open_corner_diagonals(&outer, &flange_polygons, &bend_outline_rects, 0.5, 40.0);
    outer = o2;
    if relief_count > 0 {
        warnings.push(format!("open_corner_diagonal_reliefs:{relief_count}"));
    }

    let (o3, cap_side_count) = _square_cap_side_exterior_junctions(&outer, &flange_polygons, 0.75);
    outer = o3;
    if cap_side_count > 0 {
        warnings.push(format!(
            "cap_side_exterior_corners_squared:{cap_side_count}"
        ));
    }

    let pre_simplify_outer = outer.clone();
    outer = _simplify_outer_ring(&outer, 0.35, 0.08);
    if !_outline_covers_polygons(&outer, &flange_polygons, 0.5) {
        outer = pre_simplify_outer;
        warnings.push("outer_simplify_reverted_coverage".to_string());
    }
    flange_polygons = flange_polygons
        .iter()
        .map(|poly| _simplify_outer_ring(poly, 0.5, 0.08))
        .collect();

    let (o4, u_clean_count) = _normalize_edge_u_slots(&outer, 6.0, 40.0, 15.0);
    outer = o4;
    if u_clean_count > 0 {
        warnings.push(format!("edge_u_slots_normalized:{u_clean_count}"));
    }

    let (o5, stair_count) = _collapse_micro_corner_stairs(&outer, &flange_polygons, 1.25);
    outer = o5;
    if stair_count > 0 {
        warnings.push(format!("micro_corner_stairs_collapsed:{stair_count}"));
    }

    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    for poly in flange_polygons
        .iter()
        .chain(bend_outline_rects.iter())
        .chain(internal_contours.iter())
        .chain(std::iter::once(&outer))
    {
        for point in poly {
            if point[0] < min_x {
                min_x = point[0];
            }
            if point[1] < min_y {
                min_y = point[1];
            }
        }
    }

    let shift = |poly: &[[f64; 2]]| -> Vec<[f64; 2]> {
        poly.iter()
            .map(|point| [py_round(point[0] - min_x, 6), py_round(point[1] - min_y, 6)])
            .collect()
    };

    let mut shifted_lines: Vec<JsonMap<String, Value>> = Vec::new();
    let mut flat_centerlines_by_id: IndexMap<String, Value> = IndexMap::new();
    for line in &bend_lines {
        let mut shifted = line.clone();
        let st = line.get("start").and_then(val_pt2).unwrap_or([0.0, 0.0]);
        let en = line.get("end").and_then(val_pt2).unwrap_or([0.0, 0.0]);
        let s_start = serde_json::json!([py_round(st[0] - min_x, 6), py_round(st[1] - min_y, 6)]);
        let s_end = serde_json::json!([py_round(en[0] - min_x, 6), py_round(en[1] - min_y, 6)]);
        shifted.insert("start".to_string(), s_start.clone());
        shifted.insert("end".to_string(), s_end.clone());
        if let Some(ds) = line.get("dfm_start").and_then(val_pt2) {
            shifted.insert(
                "dfm_start".to_string(),
                serde_json::json!([py_round(ds[0] - min_x, 6), py_round(ds[1] - min_y, 6)]),
            );
        } else {
            shifted.remove("dfm_start");
        }
        if let Some(de) = line.get("dfm_end").and_then(val_pt2) {
            shifted.insert(
                "dfm_end".to_string(),
                serde_json::json!([py_round(de[0] - min_x, 6), py_round(de[1] - min_y, 6)]),
            );
        } else {
            shifted.remove("dfm_end");
        }
        let sid = match shifted.get("id") {
            Some(Value::String(s)) => s.clone(),
            Some(Value::Null) | None => "None".to_string(),
            Some(other) => other.to_string(),
        };
        flat_centerlines_by_id.insert(sid, serde_json::json!({"start": s_start, "end": s_end}));
        shifted_lines.push(shifted);
    }

    if let Some(Value::Array(raw_bends)) = blank.get_mut("bends") {
        for bend_val in raw_bends.iter_mut() {
            if let Some(obj) = bend_val.as_object_mut() {
                let bid = match obj.get("id") {
                    Some(Value::String(s)) => s.clone(),
                    Some(Value::Null) | None => "None".to_string(),
                    Some(other) => other.to_string(),
                };
                if let Some(fc) = flat_centerlines_by_id.get(&bid) {
                    obj.insert("flat_centerline".to_string(), fc.clone());
                }
            }
        }
    }

    let shifted_outer = shift(&outer);
    let xs: Vec<f64> = shifted_outer.iter().map(|p| p[0]).collect();
    let ys: Vec<f64> = shifted_outer.iter().map(|p| p[1]).collect();

    let shifted_flanges: Vec<Vec<[f64; 2]>> = flange_polygons
        .iter()
        .filter(|poly| poly.len() >= 3)
        .map(|poly| shift(poly))
        .collect();
    let shifted_internals: Vec<Vec<[f64; 2]>> = internal_contours
        .iter()
        .filter(|loop_| loop_.len() >= 3)
        .map(|loop_| shift(loop_))
        .collect();
    let kept_internal_sources: Vec<Value> = internal_contours
        .iter()
        .zip(internal_sources.iter())
        .filter(|(loop_, _)| loop_.len() >= 3)
        .map(|(_, source)| Value::Object(source.clone()))
        .collect();
    let kept_internal_curves: Vec<Value> = internal_contours
        .iter()
        .zip(internal_curves.iter())
        .filter(|(loop_, _)| loop_.len() >= 3)
        .map(|(_, curve_opt)| match curve_opt {
            Some(c) => crate::contour_curves::contour_curve_to_value(
                &crate::contour_curves::shift_contour_curve(c, min_x, min_y),
            ),
            None => Value::Null,
        })
        .collect();

    let bend_metadata = _compute_bend_metadata(
        &bends,
        &shifted_lines,
        &shifted_flanges,
        &flange_face_ids,
        &shifted_internals,
        Some(&side_map),
    );

    let bbox_len = if xs.is_empty() {
        0.0
    } else {
        let max_x = xs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let min_xv = xs.iter().copied().fold(f64::INFINITY, f64::min);
        py_round(max_x - min_xv, 6)
    };
    let bbox_wid = if ys.is_empty() {
        0.0
    } else {
        let max_y = ys.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let min_yv = ys.iter().copied().fold(f64::INFINITY, f64::min);
        py_round(max_y - min_yv, 6)
    };

    let mut out = JsonMap::new();
    out.insert(
        "schema_version".to_string(),
        Value::String("sheet-flat-pattern/v1".to_string()),
    );
    out.insert(
        "method".to_string(),
        Value::String(SHEET_UNFOLD_VERSION.to_string()),
    );
    out.insert("units".to_string(), Value::String("mm".to_string()));
    out.insert("scale".to_string(), Value::String("1:1".to_string()));
    out.insert("k_factor".to_string(), Value::from(k_factor));
    out.insert("outer_contour".to_string(), poly_to_value(&shifted_outer));
    out.insert(
        "internal_contours".to_string(),
        Value::Array(shifted_internals.iter().map(|p| poly_to_value(p)).collect()),
    );
    if kept_internal_curves.iter().any(|v| !v.is_null()) {
        out.insert(
            "internal_contour_curves".to_string(),
            Value::Array(kept_internal_curves),
        );
    }
    out.insert(
        "internal_contour_sources".to_string(),
        Value::Array(kept_internal_sources),
    );
    out.insert(
        "flange_contours".to_string(),
        Value::Array(shifted_flanges.iter().map(|p| poly_to_value(p)).collect()),
    );
    out.insert(
        "flange_panel_ids".to_string(),
        serde_json::json!(flange_face_ids),
    );
    out.insert(
        "bend_lines".to_string(),
        Value::Array(shifted_lines.into_iter().map(Value::Object).collect()),
    );
    out.insert("bend_metadata".to_string(), Value::Object(bend_metadata));
    out.insert(
        "bbox_mm".to_string(),
        serde_json::json!({
            "length": bbox_len,
            "width": bbox_wid,
        }),
    );
    out.insert(
        "validation".to_string(),
        serde_json::json!({
            "status": if warnings.is_empty() { "passed" } else { "warning" },
            "method": SHEET_UNFOLD_VERSION,
            "warnings": warnings,
            "overlap_detected": overlap,
            "outline_method": outline_method,
        }),
    );
    (Some(out), None)
}

// py: classifier/sheet_unfold.py::_thickness_side_map @ 099b744ed77b
pub fn _thickness_side_map(
    geometry: &StepGeometry,
    blank: &JsonMap<String, Value>,
    datum: Option<&JsonMap<String, Value>>,
    thickness_pairs: Option<&[JsonMap<String, Value>]>,
) -> IndexMap<i64, i64> {
    let pairs = thickness_pairs.unwrap_or(&[]);
    let datum_normal: Option<(f64, f64, f64)> =
        datum.and_then(|d| d.get("normal")).and_then(val_pt3);
    let mut mapping: IndexMap<i64, i64> = IndexMap::new();
    for pair in pairs {
        if pair.get("kind").and_then(Value::as_str) != Some("plane") {
            continue;
        }
        let (Some(first_id), Some(second_id)) = (map_i64(pair, "first"), map_i64(pair, "second"))
        else {
            continue;
        };
        if first_id < 0
            || second_id < 0
            || (first_id as usize) >= geometry.face_features.len()
            || (second_id as usize) >= geometry.face_features.len()
        {
            continue;
        }
        let first = &geometry.face_features[first_id as usize];
        let second = &geometry.face_features[second_id as usize];
        let representative = _prefer_side_face(first, second, datum_normal);
        mapping.insert(first_id, representative);
        mapping.insert(second_id, representative);
    }
    if let Some(panels) = blank.get("panels").and_then(Value::as_array) {
        for panel_val in panels {
            if let Some(panel) = panel_val.as_object() {
                if let Some(face_id) = map_i64(panel, "id") {
                    mapping.entry(face_id).or_insert(face_id);
                }
            }
        }
    }
    mapping
}

// py: classifier/sheet_unfold.py::_prefer_side_face @ 987929f530f5
pub fn _prefer_side_face(
    first: &FaceFeature,
    second: &FaceFeature,
    datum_normal: Option<(f64, f64, f64)>,
) -> i64 {
    if let Some(dn) = datum_normal {
        let first_normal = first.oriented_normal.or(first.normal);
        let second_normal = second.oriented_normal.or(second.normal);
        let first_score = first_normal.map(|n| _dot(n, dn)).unwrap_or(-2.0);
        let second_score = second_normal.map(|n| _dot(n, dn)).unwrap_or(-2.0);
        if (first_score - second_score).abs() > 1e-6 {
            return if first_score >= second_score {
                first.index
            } else {
                second.index
            };
        }
    }
    if (first.area - second.area).abs() > 1e-6 {
        return if first.area >= second.area {
            first.index
        } else {
            second.index
        };
    }
    first.index.min(second.index)
}

// py: classifier/sheet_unfold.py::_bend_graph @ e28b3f17dc53
pub fn _bend_graph(
    bends: &[JsonMap<String, Value>],
) -> IndexMap<i64, Vec<(i64, JsonMap<String, Value>)>> {
    let mut graph: IndexMap<i64, Vec<(i64, JsonMap<String, Value>)>> = IndexMap::new();
    for bend in bends {
        let Some(first) = map_i64(bend, "fixed_panel_id") else {
            continue;
        };
        let movers: Vec<i64> = bend
            .get("segment_moving_panel_ids")
            .and_then(Value::as_array)
            .filter(|a| !a.is_empty())
            .map(|a| a.iter().filter_map(val_to_i64).collect())
            .unwrap_or_else(|| map_i64(bend, "moving_panel_id").into_iter().collect());
        for second in movers {
            if first == second {
                continue;
            }
            graph.entry(first).or_default().push((second, bend.clone()));
            graph.entry(second).or_default().push((first, bend.clone()));
        }
    }
    graph
}

// py: classifier/sheet_unfold.py::_choose_root @ c2aa8785aa6d
pub fn _choose_root(
    blank: &JsonMap<String, Value>,
    datum: Option<&JsonMap<String, Value>>,
    graph: &IndexMap<i64, Vec<(i64, JsonMap<String, Value>)>>,
    geometry: &StepGeometry,
    side_map: Option<&IndexMap<i64, i64>>,
) -> Option<i64> {
    let datum_id = datum
        .and_then(|d| map_i64(d, "face_id"))
        .map(|fid| side_map.and_then(|m| m.get(&fid).copied()).unwrap_or(fid));
    if let Some(did) = datum_id {
        if graph.contains_key(&did) {
            return Some(did);
        }
    }
    let mut panel_ids: BTreeSet<i64> = BTreeSet::new();
    if let Some(panels) = blank.get("panels").and_then(Value::as_array) {
        for panel_val in panels {
            if let Some(panel) = panel_val.as_object() {
                if let Some(pid) = map_i64(panel, "id") {
                    let mapped = side_map.and_then(|m| m.get(&pid).copied()).unwrap_or(pid);
                    panel_ids.insert(mapped);
                }
            }
        }
    }
    let mut candidates: Vec<i64> = graph
        .keys()
        .copied()
        .filter(|fid| panel_ids.contains(fid))
        .collect();
    if candidates.is_empty() {
        candidates = graph.keys().copied().collect();
    }
    if candidates.is_empty() {
        return None;
    }
    candidates.into_iter().max_by(|&a, &b| {
        let ka = (PyFloat(geometry.face_features[a as usize].area), -a);
        let kb = (PyFloat(geometry.face_features[b as usize].area), -b);
        ka.cmp(&kb)
    })
}

// py: classifier/sheet_unfold.py::_build_unfold_tree @ 7c340c179e7c
pub fn _build_unfold_tree(
    graph: &IndexMap<i64, Vec<(i64, JsonMap<String, Value>)>>,
    root_id: i64,
    _bends: &[JsonMap<String, Value>],
) -> Option<Vec<(i64, i64, JsonMap<String, Value>)>> {
    let mut used_edges: BTreeSet<(i64, i64)> = BTreeSet::new();
    let mut visited: BTreeSet<i64> = BTreeSet::new();
    visited.insert(root_id);
    let mut queue: VecDeque<i64> = VecDeque::new();
    queue.push_back(root_id);
    let mut tree: Vec<(i64, i64, JsonMap<String, Value>)> = Vec::new();
    while let Some(current) = queue.pop_front() {
        if let Some(neighbors) = graph.get(&current) {
            for (neighbor, bend) in neighbors {
                let edge = (current.min(*neighbor), current.max(*neighbor));
                if visited.contains(neighbor) {
                    continue;
                }
                if used_edges.contains(&edge) {
                    continue;
                }
                visited.insert(*neighbor);
                used_edges.insert(edge);
                tree.push((current, *neighbor, bend.clone()));
                queue.push_back(*neighbor);
            }
        }
    }
    let panel_ids: BTreeSet<i64> = graph.keys().copied().collect();
    if visited != panel_ids {
        return None;
    }
    Some(tree)
}

impl _PanelPlacement {
    // py: classifier/sheet_unfold.py::_PanelPlacement.__init__ @ 3d425d0b1f10
    pub fn __init__(
        origin: (f64, f64, f64),
        u_axis: (f64, f64, f64),
        v_axis: (f64, f64, f64),
        flat_origin: (f64, f64),
        flat_u: (f64, f64),
        flat_v: (f64, f64),
    ) -> Self {
        Self {
            origin,
            u_axis,
            v_axis,
            flat_origin,
            flat_u,
            flat_v,
        }
    }

    // py: classifier/sheet_unfold.py::_PanelPlacement.from_face @ 85f54027dfa9
    pub fn from_face(face: &FaceFeature) -> Self {
        let normal = face
            .oriented_normal
            .or(face.normal)
            .unwrap_or((0.0, 0.0, 1.0));
        if normal.2.abs() >= 0.9 {
            let reference = (1.0, 0.0, 0.0);
            let d = _dot(reference, normal);
            let projected = (
                reference.0 - normal.0 * d,
                reference.1 - normal.1 * d,
                reference.2 - normal.2 * d,
            );
            if _dot(projected, projected).sqrt() > 1e-12 {
                let u_axis = _unit(projected);
                let v_axis = _unit(_cross(normal, u_axis));
                return Self::__init__(
                    face.center,
                    u_axis,
                    v_axis,
                    (0.0, 0.0),
                    (1.0, 0.0),
                    (0.0, 1.0),
                );
            }
        }
        let reference = if normal.0.abs() < 0.9 {
            (1.0, 0.0, 0.0)
        } else {
            (0.0, 1.0, 0.0)
        };
        let u_axis = _unit(_cross(reference, normal));
        let v_axis = _unit(_cross(normal, u_axis));
        Self::__init__(
            face.center,
            u_axis,
            v_axis,
            (0.0, 0.0),
            (1.0, 0.0),
            (0.0, 1.0),
        )
    }

    // py: classifier/sheet_unfold.py::_PanelPlacement.from_face_edge @ eeaded0a3baf
    pub fn from_face_edge(
        face: &FaceFeature,
        edge_start: (f64, f64, f64),
        edge_end: (f64, f64, f64),
    ) -> Self {
        let normal = face
            .oriented_normal
            .or(face.normal)
            .unwrap_or((0.0, 0.0, 1.0));
        let mut edge = (
            edge_end.0 - edge_start.0,
            edge_end.1 - edge_start.1,
            edge_end.2 - edge_start.2,
        );
        let d = _dot(edge, normal);
        edge = (
            edge.0 - normal.0 * d,
            edge.1 - normal.1 * d,
            edge.2 - normal.2 * d,
        );
        let u_axis = _unit(edge);
        let mut v_axis = _unit(_cross(normal, u_axis));
        let to_center = (
            face.center.0 - edge_start.0,
            face.center.1 - edge_start.1,
            face.center.2 - edge_start.2,
        );
        if _dot(to_center, v_axis) < 0.0 {
            v_axis = (-v_axis.0, -v_axis.1, -v_axis.2);
        }
        Self::__init__(
            face.center,
            u_axis,
            v_axis,
            (0.0, 0.0),
            (1.0, 0.0),
            (0.0, 1.0),
        )
    }

    // py: classifier/sheet_unfold.py::_PanelPlacement.world_to_uv @ 4398591686fd
    pub fn world_to_uv(&self, point: [f64; 3]) -> [f64; 2] {
        let relative = (
            point[0] - self.origin.0,
            point[1] - self.origin.1,
            point[2] - self.origin.2,
        );
        [_dot(relative, self.u_axis), _dot(relative, self.v_axis)]
    }

    // py: classifier/sheet_unfold.py::_PanelPlacement.uv_to_flat @ b0c8aee904e6
    pub fn uv_to_flat(&self, uv: [f64; 2]) -> [f64; 2] {
        [
            self.flat_origin.0 + uv[0] * self.flat_u.0 + uv[1] * self.flat_v.0,
            self.flat_origin.1 + uv[0] * self.flat_u.1 + uv[1] * self.flat_v.1,
        ]
    }

    // py: classifier/sheet_unfold.py::_PanelPlacement.world_to_flat @ f15e5169bbfc
    pub fn world_to_flat(&self, point: [f64; 3]) -> [f64; 2] {
        self.uv_to_flat(self.world_to_uv(point))
    }
}

// py: classifier/sheet_unfold.py::_placement_matching_edge @ 6ab34e4ff414
pub fn _placement_matching_edge(
    local: &_PanelPlacement,
    child_uv_edge: &[[f64; 2]],
    target_flat_edge: &[[f64; 2]],
) -> _PanelPlacement {
    let (c0, c1) = (child_uv_edge[0], child_uv_edge[1]);
    let (t0, t1) = (target_flat_edge[0], target_flat_edge[1]);
    let mut child_vec = (c1[0] - c0[0], c1[1] - c0[1]);
    let target_vec = (t1[0] - t0[0], t1[1] - t0[1]);
    let child_len = sc_py::py_hypot(child_vec.0, child_vec.1);
    let target_len = sc_py::py_hypot(target_vec.0, target_vec.1);
    if child_len < 1e-12 || target_len < 1e-12 {
        return local.clone();
    }

    let build = |c_start: [f64; 2], c_end: [f64; 2], angle: f64| -> _PanelPlacement {
        let cos_a = angle.cos();
        let sin_a = angle.sin();
        let flat_u = (cos_a, sin_a);
        let flat_v = (-sin_a, cos_a);
        let c_mid = ((c_start[0] + c_end[0]) * 0.5, (c_start[1] + c_end[1]) * 0.5);
        let t_mid = ((t0[0] + t1[0]) * 0.5, (t0[1] + t1[1]) * 0.5);

        let map_uv = |uv: [f64; 2]| -> [f64; 2] {
            let (dx, dy) = (uv[0] - c_mid.0, uv[1] - c_mid.1);
            [
                t_mid.0 + dx * flat_u.0 + dy * flat_v.0,
                t_mid.1 + dx * flat_u.1 + dy * flat_v.1,
            ]
        };

        let origin_flat = map_uv([0.0, 0.0]);
        let u_flat = map_uv([1.0, 0.0]);
        let v_flat = map_uv([0.0, 1.0]);
        _PanelPlacement::__init__(
            local.origin,
            local.u_axis,
            local.v_axis,
            (origin_flat[0], origin_flat[1]),
            (u_flat[0] - origin_flat[0], u_flat[1] - origin_flat[1]),
            (v_flat[0] - origin_flat[0], v_flat[1] - origin_flat[1]),
        )
    };

    let mut angle = target_vec.1.atan2(target_vec.0) - child_vec.1.atan2(child_vec.0);
    let mut placement = build(c0, c1, angle);
    let mapped0 = placement.uv_to_flat(c0);
    let mapped1 = placement.uv_to_flat(c1);
    let err = sc_py::py_hypot(mapped0[0] - t0[0], mapped0[1] - t0[1])
        + sc_py::py_hypot(mapped1[0] - t1[0], mapped1[1] - t1[1]);
    let err_flip = sc_py::py_hypot(mapped0[0] - t1[0], mapped0[1] - t1[1])
        + sc_py::py_hypot(mapped1[0] - t0[0], mapped1[1] - t0[1]);
    if err_flip + 1e-9 < err {
        child_vec = (-child_vec.0, -child_vec.1);
        angle = target_vec.1.atan2(target_vec.0) - child_vec.1.atan2(child_vec.0);
        placement = build(c1, c0, angle);
    }
    placement
}

// py: classifier/sheet_unfold.py::_bend_allowance @ db5c2ace415d
pub fn _bend_allowance(bend: &JsonMap<String, Value>, k_factor: f64) -> f64 {
    let angle = map_f64(bend, "rotation_angle").unwrap_or(0.0).abs();
    let radius = map_f64(bend, "inside_radius").unwrap_or(0.0);
    let thickness = map_f64(bend, "thickness").unwrap_or(0.0);
    angle.to_radians() * (radius + k_factor * thickness)
}

#[derive(Debug, Clone)]
pub struct SourcePanelData {
    pub normal: Option<(f64, f64, f64)>,
    pub points: Vec<(f64, f64, f64)>,
    pub tangencies: IndexMap<String, (f64, f64, f64)>,
}

// py: classifier/sheet_unfold.py::_same_panel_bend_edge @ ca11f46d5d2b
pub fn _same_panel_bend_edge(
    source_panel: Option<&SourcePanelData>,
    first_bend: &JsonMap<String, Value>,
    second_bend: &JsonMap<String, Value>,
    axis: (f64, f64, f64),
) -> bool {
    let id1 = map_str(first_bend, "id").unwrap_or_default();
    let id2 = map_str(second_bend, "id").unwrap_or_default();
    if id1 == id2 {
        return true;
    }
    let Some(sp) = source_panel else {
        return false;
    };
    let Some(&first) = sp.tangencies.get(&id1) else {
        return false;
    };
    let Some(&second) = sp.tangencies.get(&id2) else {
        return false;
    };
    let Some(normal) = sp.normal else {
        return false;
    };
    let mut transverse = _cross(normal, axis);
    if _dot(transverse, transverse) <= 1e-12 {
        return false;
    }
    transverse = _unit(transverse);
    (_dot(first, transverse) - _dot(second, transverse)).abs() <= 0.01
}

// py: classifier/sheet_unfold.py::check_flat_pattern_lengths @ 9387db0d1f69
pub fn check_flat_pattern_lengths(
    geometry: &StepGeometry,
    blank: &JsonMap<String, Value>,
    pattern: &JsonMap<String, Value>,
    thickness_pairs: &[JsonMap<String, Value>],
    k_factor: f64,
) -> JsonMap<String, Value> {
    let mut side_map = _thickness_side_map(geometry, blank, None, Some(thickness_pairs));
    let emitted: BTreeSet<i64> = pattern
        .get("flange_panel_ids")
        .map(val_vec_i64)
        .unwrap_or_default()
        .into_iter()
        .collect();
    for pair in thickness_pairs {
        if pair.get("kind").and_then(Value::as_str) == Some("plane") {
            if let (Some(a), Some(b)) = (map_i64(pair, "first"), map_i64(pair, "second")) {
                let representative = if emitted.contains(&a) {
                    a
                } else if emitted.contains(&b) {
                    b
                } else {
                    *side_map.get(&a).unwrap_or(&a)
                };
                side_map.insert(a, representative);
                side_map.insert(b, representative);
            }
        }
    }
    let mut bends: Vec<JsonMap<String, Value>> = Vec::new();
    if let Some(raw_bends) = blank.get("bends").and_then(Value::as_array) {
        for orig_val in raw_bends {
            let Some(original) = orig_val.as_object() else {
                continue;
            };
            let mut bend = original.clone();
            for key in ["fixed_panel_id", "moving_panel_id"] {
                if let Some(id) = map_i64(original, key) {
                    bend.insert(
                        key.to_string(),
                        Value::from(*side_map.get(&id).unwrap_or(&id)),
                    );
                }
            }
            if let Some(segs) = original
                .get("segment_moving_panel_ids")
                .and_then(Value::as_array)
            {
                if !segs.is_empty() {
                    let mapped: Vec<Value> = segs
                        .iter()
                        .filter_map(val_to_i64)
                        .map(|i| Value::from(*side_map.get(&i).unwrap_or(&i)))
                        .collect();
                    bend.insert("segment_moving_panel_ids".to_string(), Value::Array(mapped));
                }
            }
            bends.push(bend);
        }
    }
    let mut source_panels: IndexMap<i64, SourcePanelData> = IndexMap::new();
    for bend in &bends {
        let mut ids: Vec<Option<i64>> = vec![map_i64(bend, "fixed_panel_id")];
        if let Some(segs) = bend
            .get("segment_moving_panel_ids")
            .and_then(Value::as_array)
            .filter(|a| !a.is_empty())
        {
            for v in segs {
                ids.push(val_to_i64(v));
            }
        } else {
            ids.push(map_i64(bend, "moving_panel_id"));
        }
        for face_id_opt in ids {
            let Some(face_id) = face_id_opt else {
                continue;
            };
            if face_id < 0 || (face_id as usize) >= geometry.face_features.len() {
                continue;
            }
            if !source_panels.contains_key(&face_id) {
                let face = &geometry.face_features[face_id as usize];
                let local = _PanelPlacement::from_face(face);
                let mut loops =
                    _panel_loops_uv(geometry, face_id, &local, &bends, None).unwrap_or_default();
                if loops.is_empty() && geometry.shape.is_none() {
                    loops = vec![_fallback_panel_rectangle(geometry, face_id, &bends)];
                }
                let points: Vec<(f64, f64, f64)> = loops
                    .first()
                    .map(|l| {
                        l.iter()
                            .map(|uv| {
                                (
                                    local.origin.0
                                        + uv[0] * local.u_axis.0
                                        + uv[1] * local.v_axis.0,
                                    local.origin.1
                                        + uv[0] * local.u_axis.1
                                        + uv[1] * local.v_axis.1,
                                    local.origin.2
                                        + uv[0] * local.u_axis.2
                                        + uv[1] * local.v_axis.2,
                                )
                            })
                            .collect()
                    })
                    .unwrap_or_default();
                source_panels.insert(
                    face_id,
                    SourcePanelData {
                        normal: face.normal.or(face.oriented_normal),
                        points,
                        tangencies: IndexMap::new(),
                    },
                );
            }
            if let Some(edge) = _bend_edge_on_panel(geometry, bend, face_id) {
                if let Some(bid) = map_str(bend, "id") {
                    if let Some(sp) = source_panels.get_mut(&face_id) {
                        sp.tangencies.insert(
                            bid,
                            (
                                (edge[0][0] + edge[1][0]) * 0.5,
                                (edge[0][1] + edge[1][1]) * 0.5,
                                (edge[0][2] + edge[1][2]) * 0.5,
                            ),
                        );
                    }
                }
            }
        }
    }
    _check_bend_chain_lengths(&bends, &source_panels, pattern, k_factor)
}

// py: classifier/sheet_unfold.py::_check_bend_chain_lengths @ 35fd65e3a1b8
pub fn _check_bend_chain_lengths(
    bends: &[JsonMap<String, Value>],
    source_panels: &IndexMap<i64, SourcePanelData>,
    pattern: &JsonMap<String, Value>,
    k_factor: f64,
) -> JsonMap<String, Value> {
    let mut checks: Vec<JsonMap<String, Value>> = Vec::new();
    let mut hem_chains: Vec<JsonMap<String, Value>> = Vec::new();

    let failed = |message: String,
                  face_ids: &[i64],
                  checks_ref: &[JsonMap<String, Value>]|
     -> JsonMap<String, Value> {
        let sorted_fids: Vec<i64> = face_ids
            .iter()
            .copied()
            .collect::<BTreeSet<i64>>()
            .into_iter()
            .collect();
        let mut out = JsonMap::new();
        out.insert("status".to_string(), Value::String("failed".to_string()));
        out.insert("message".to_string(), Value::String(message));
        out.insert("face_ids".to_string(), serde_json::json!(sorted_fids));
        out.insert(
            "chains".to_string(),
            Value::Array(checks_ref.iter().cloned().map(Value::Object).collect()),
        );
        out
    };

    let lines: Vec<&JsonMap<String, Value>> = pattern
        .get("bend_lines")
        .and_then(Value::as_array)
        .map(|a| a.iter().filter_map(Value::as_object).collect())
        .unwrap_or_default();
    let expected_ids: BTreeSet<String> = bends.iter().filter_map(|b| map_str(b, "id")).collect();
    let line_ids: Vec<String> = lines
        .iter()
        .map(|l| map_str(l, "id").unwrap_or_default())
        .collect();
    let line_id_set: BTreeSet<String> = line_ids.iter().cloned().collect();
    if line_id_set != expected_ids || line_ids.len() != expected_ids.len() {
        let sorted_exp: Vec<String> = expected_ids.into_iter().collect();
        return failed(
            format!(
                "Bend lines {} do not match source bends {}.",
                sc_py::py_repr(&Value::from(line_ids.clone())),
                sc_py::py_repr(&Value::from(sorted_exp))
            ),
            &[],
            &checks,
        );
    }
    let mut by_line: IndexMap<String, &JsonMap<String, Value>> = IndexMap::new();
    for line in &lines {
        if let Some(lid) = map_str(line, "id") {
            by_line.insert(lid, *line);
        }
    }

    let panel_ids: Vec<i64> = pattern
        .get("flange_panel_ids")
        .map(val_vec_i64)
        .unwrap_or_default();
    let polygons: Vec<Vec<[f64; 2]>> = pattern
        .get("flange_contours")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().map(val_poly).collect())
        .unwrap_or_default();
    let panel_id_set: BTreeSet<i64> = panel_ids.iter().copied().collect();
    if panel_ids.len() != polygons.len() || panel_id_set.len() != panel_ids.len() {
        return failed(
            "The flat pattern does not identify each skin panel once.".to_string(),
            &panel_ids,
            &checks,
        );
    }
    let mut flat_panels: IndexMap<i64, Vec<[f64; 2]>> = IndexMap::new();
    for (&pid, poly) in panel_ids.iter().zip(polygons.iter()) {
        flat_panels.insert(pid, poly.clone());
    }
    let source_panel_set: BTreeSet<i64> = source_panels.keys().copied().collect();
    if source_panel_set != panel_id_set {
        let union_ids: Vec<i64> = source_panel_set.union(&panel_id_set).copied().collect();
        return failed(
            "The flat skin panels do not match the source bend chain panels.".to_string(),
            &union_ids,
            &checks,
        );
    }
    let outer: Vec<[f64; 2]> = pattern
        .get("outer_contour")
        .map(val_poly)
        .unwrap_or_default();
    if outer.len() < 3 {
        return failed(
            "The flat pattern has no measurable outer contour.".to_string(),
            &[],
            &checks,
        );
    }

    let mut finite = true;
    for poly in std::iter::once(&outer).chain(polygons.iter()) {
        for point in poly {
            if !point[0].is_finite() || !point[1].is_finite() {
                finite = false;
            }
        }
    }
    finite = finite && k_factor.is_finite() && (0.0..=1.0).contains(&k_factor);
    for line in &lines {
        for key in ["start", "end"] {
            if let Some(arr) = line.get(key).and_then(Value::as_array) {
                for v in arr {
                    if !val_to_f64(v).map(f64::is_finite).unwrap_or(false) {
                        finite = false;
                    }
                }
            }
        }
    }
    for source in source_panels.values() {
        for &(x, y, z) in &source.points {
            if !x.is_finite() || !y.is_finite() || !z.is_finite() {
                finite = false;
            }
        }
    }
    if !finite {
        return failed(
            "The flat pattern contains an invalid length or K-factor.".to_string(),
            &[],
            &checks,
        );
    }

    let mut groups: Vec<((f64, f64, f64), Vec<&JsonMap<String, Value>>)> = Vec::new();
    for bend in bends {
        let bid = map_str(bend, "id").unwrap_or_default();
        let axis_opt = bend.get("axis_direction").and_then(val_pt3);
        let Some(axis_raw) = axis_opt else {
            return failed(format!("{bid} has no measurable bend axis."), &[], &checks);
        };
        if !axis_raw.0.is_finite()
            || !axis_raw.1.is_finite()
            || !axis_raw.2.is_finite()
            || _dot(axis_raw, axis_raw) <= 1e-12
        {
            return failed(format!("{bid} has no measurable bend axis."), &[], &checks);
        }
        let radius = map_f64(bend, "inside_radius").unwrap_or(0.0);
        let thickness = map_f64(bend, "thickness").unwrap_or(0.0);
        if !radius.is_finite() || radius < 0.0 || !thickness.is_finite() || thickness <= 0.0 {
            return failed(
                format!("{bid} has no valid radius or sheet thickness."),
                &[],
                &checks,
            );
        }
        let axis = _unit(axis_raw);
        if let Some(group) = groups.iter_mut().find(|g| _dot(g.0, axis).abs() >= 0.999) {
            group.1.push(bend);
        } else {
            groups.push((axis, vec![bend]));
        }
    }

    for (axis, parallel_bends) in groups {
        let mut graph: BTreeMap<i64, Vec<(i64, &JsonMap<String, Value>)>> = BTreeMap::new();
        for bend in parallel_bends {
            let bid = map_str(bend, "id").unwrap_or_default();
            let first_opt = map_i64(bend, "fixed_panel_id");
            let movers: Vec<Option<i64>> = bend
                .get("segment_moving_panel_ids")
                .and_then(Value::as_array)
                .filter(|a| !a.is_empty())
                .map(|a| a.iter().map(val_to_i64).collect())
                .unwrap_or_else(|| vec![map_i64(bend, "moving_panel_id")]);
            for second_opt in movers {
                let (Some(first), Some(second)) = (first_opt, second_opt) else {
                    return failed(
                        format!("{bid} has no distinct skin panel pair."),
                        &[],
                        &checks,
                    );
                };
                if first == second {
                    return failed(
                        format!("{bid} has no distinct skin panel pair."),
                        &[],
                        &checks,
                    );
                }
                graph.entry(first).or_default().push((second, bend));
                graph.entry(second).or_default().push((first, bend));
            }
        }
        let mut remaining: BTreeSet<i64> = graph.keys().copied().collect();
        while let Some(&seed) = remaining.iter().next() {
            let mut component: BTreeSet<i64> = BTreeSet::new();
            component.insert(seed);
            let mut queue: Vec<i64> = vec![seed];
            let mut qi = 0;
            while qi < queue.len() {
                let panel_id = queue[qi];
                qi += 1;
                if let Some(nbrs) = graph.get(&panel_id) {
                    for &(neighbor, _) in nbrs {
                        if component.insert(neighbor) {
                            queue.push(neighbor);
                        }
                    }
                }
            }
            for id in &component {
                remaining.remove(id);
            }
            let comp_vec: Vec<i64> = component.iter().copied().collect();
            let terminals: Vec<i64> = comp_vec
                .iter()
                .copied()
                .filter(|&i| {
                    let edges = &graph[&i];
                    edges.iter().all(|(_, bend)| {
                        _same_panel_bend_edge(source_panels.get(&i), edges[0].1, bend, axis)
                    })
                })
                .collect();
            if terminals.len() < 2 {
                return failed(
                    "A bend chain has no measurable terminal panels.".to_string(),
                    &comp_vec,
                    &checks,
                );
            }
            for (index, &start) in terminals.iter().enumerate() {
                let mut paths: IndexMap<i64, (Vec<i64>, Vec<&JsonMap<String, Value>>)> =
                    IndexMap::new();
                paths.insert(start, (vec![start], Vec::new()));
                let mut q: Vec<i64> = vec![start];
                let mut q_idx = 0;
                while q_idx < q.len() {
                    let current = q[q_idx];
                    q_idx += 1;
                    let (nodes, path_bends) = paths[&current].clone();
                    for &(neighbor, bend) in &graph[&current] {
                        if nodes.len() > 1 && neighbor == nodes[nodes.len() - 2] {
                            continue;
                        }
                        if paths.contains_key(&neighbor) {
                            return failed(
                                "A bend chain repeats a skin panel pair.".to_string(),
                                &comp_vec,
                                &checks,
                            );
                        }
                        let mut next_nodes = nodes.clone();
                        next_nodes.push(neighbor);
                        let mut next_bends = path_bends.clone();
                        next_bends.push(bend);
                        paths.insert(neighbor, (next_nodes, next_bends));
                        q.push(neighbor);
                    }
                }
                for &end in &terminals[index + 1..] {
                    let (nodes, chain_bends) = &paths[&end];
                    let crosses_same_edge = (1..nodes.len().saturating_sub(1)).any(|i| {
                        _same_panel_bend_edge(
                            source_panels.get(&nodes[i]),
                            chain_bends[i - 1],
                            chain_bends[i],
                            axis,
                        )
                    });
                    if crosses_same_edge {
                        continue;
                    }
                    let missing: Vec<i64> = nodes
                        .iter()
                        .copied()
                        .filter(|i| {
                            !flat_panels.contains_key(i)
                                || source_panels
                                    .get(i)
                                    .map(|s| s.points.is_empty())
                                    .unwrap_or(true)
                        })
                        .collect();
                    if !missing.is_empty() {
                        return failed(
                            format!(
                                "The bend chain has no source or flat contour for faces {missing:?}."
                            ),
                            &missing,
                            &checks,
                        );
                    }
                    let first_bid = map_str(chain_bends[0], "id").unwrap_or_default();
                    let first_line = by_line[&first_bid];
                    let a = first_line
                        .get("start")
                        .and_then(val_pt2)
                        .unwrap_or([0.0, 0.0]);
                    let b = first_line
                        .get("end")
                        .and_then(val_pt2)
                        .unwrap_or([0.0, 0.0]);
                    let line_vector = (b[0] - a[0], b[1] - a[1]);
                    if sc_py::py_hypot(line_vector.0, line_vector.1) <= 1e-9 {
                        return failed(
                            format!("{first_bid} has no measurable flat bend line."),
                            nodes,
                            &checks,
                        );
                    }
                    let flat_axis = _unit2(line_vector);
                    let flat_normal = (-flat_axis.1, flat_axis.0);
                    let mut straight = 0.0;
                    for (panel_index, &face_id) in nodes.iter().enumerate() {
                        let source = &source_panels[&face_id];
                        let Some(normal) = source.normal else {
                            return failed(
                                format!("Face {face_id} has no valid skin normal."),
                                nodes,
                                &checks,
                            );
                        };
                        if !normal.0.is_finite() || !normal.1.is_finite() || !normal.2.is_finite() {
                            return failed(
                                format!("Face {face_id} has no valid skin normal."),
                                nodes,
                                &checks,
                            );
                        }
                        let mut transverse = _cross(normal, axis);
                        if _dot(transverse, transverse) <= 1e-12 {
                            return failed(
                                format!("Face {face_id} is an axial end face, not a skin panel."),
                                nodes,
                                &checks,
                            );
                        }
                        transverse = _unit(transverse);
                        let values: Vec<f64> = source
                            .points
                            .iter()
                            .map(|&pt| _dot(pt, transverse))
                            .collect();
                        let max_v = values.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                        let min_v = values.iter().copied().fold(f64::INFINITY, f64::min);
                        let mut width = max_v - min_v;
                        if panel_index > 0 && panel_index < nodes.len() - 1 {
                            let left_id =
                                map_str(chain_bends[panel_index - 1], "id").unwrap_or_default();
                            let right_id =
                                map_str(chain_bends[panel_index], "id").unwrap_or_default();
                            if let (Some(&left), Some(&right)) = (
                                source.tangencies.get(&left_id),
                                source.tangencies.get(&right_id),
                            ) {
                                width = (_dot(left, transverse) - _dot(right, transverse)).abs();
                            }
                        }
                        straight += width;
                    }
                    let mut setbacks = 0.0;
                    let mut deductions = 0.0;
                    let is_hem = chain_bends.iter().any(|bend| {
                        let ang = map_f64(bend, "rotation_angle").unwrap_or(0.0).abs();
                        !(ang > 0.0 && ang < 179.0)
                    });
                    if is_hem {
                        let mut hc = JsonMap::new();
                        hc.insert(
                            "bend_ids".to_string(),
                            serde_json::json!(chain_bends
                                .iter()
                                .filter_map(|b| map_str(b, "id"))
                                .collect::<Vec<_>>()),
                        );
                        hc.insert("face_ids".to_string(), serde_json::json!(nodes));
                        hem_chains.push(hc);
                        continue;
                    }
                    for &bend in chain_bends {
                        let bid = map_str(bend, "id").unwrap_or_default();
                        let line = by_line[&bid];
                        let ls = line.get("start").and_then(val_pt2).unwrap_or([0.0, 0.0]);
                        let le = line.get("end").and_then(val_pt2).unwrap_or([0.0, 0.0]);
                        let vector = (le[0] - ls[0], le[1] - ls[1]);
                        if sc_py::py_hypot(vector.0, vector.1) <= 1e-9
                            || _dot2(_unit2(vector), flat_axis).abs() < 0.999
                        {
                            return failed(
                                format!("{bid} is not parallel to its flat bend chain."),
                                nodes,
                                &checks,
                            );
                        }
                        let angle = map_f64(bend, "rotation_angle").unwrap_or(0.0).abs();
                        if !(angle > 0.0 && angle < 179.0) {
                            return failed(
                                format!("{bid} requires a separate formed-length rule."),
                                nodes,
                                &checks,
                            );
                        }
                        let radius = map_f64(bend, "inside_radius").unwrap_or(0.0);
                        let thickness = map_f64(bend, "thickness").unwrap_or(0.0);
                        let setback = (radius + thickness) * (angle.to_radians() / 2.0).tan();
                        setbacks += 2.0 * setback;
                        let allowance = _bend_allowance(bend, k_factor);
                        deductions += 2.0 * setback - allowance;
                    }
                    let folded_outer = straight + setbacks;
                    let expected = folded_outer - deductions;
                    if !expected.is_finite() || expected <= 0.0 {
                        return failed(
                            "The source bend chain has no valid developed length.".to_string(),
                            nodes,
                            &checks,
                        );
                    }
                    let tolerance = 0.5 + 0.005 * expected;
                    let projections: Vec<f64> = nodes
                        .iter()
                        .flat_map(|i| flat_panels[i].iter())
                        .map(|&point| _dot2((point[0], point[1]), flat_normal))
                        .collect();
                    if projections.is_empty() {
                        return failed(
                            "The bend chain has no measurable flat skin contours.".to_string(),
                            nodes,
                            &checks,
                        );
                    }
                    let max_proj = projections
                        .iter()
                        .copied()
                        .fold(f64::NEG_INFINITY, f64::max);
                    let min_proj = projections.iter().copied().fold(f64::INFINITY, f64::min);
                    let actual = max_proj - min_proj;
                    let outer_projections: Vec<f64> = outer
                        .iter()
                        .map(|&point| _dot2((point[0], point[1]), flat_normal))
                        .collect();
                    let max_outer = outer_projections
                        .iter()
                        .copied()
                        .fold(f64::NEG_INFINITY, f64::max);
                    let min_outer = outer_projections
                        .iter()
                        .copied()
                        .fold(f64::INFINITY, f64::min);
                    let outer_length = max_outer - min_outer;
                    let node_set: BTreeSet<i64> = nodes.iter().copied().collect();
                    let whole_blank = node_set == panel_id_set;
                    let bend_ids_vec: Vec<String> = chain_bends
                        .iter()
                        .filter_map(|b| map_str(b, "id"))
                        .collect();
                    let mut check = JsonMap::new();
                    check.insert("bend_ids".to_string(), serde_json::json!(bend_ids_vec));
                    check.insert("face_ids".to_string(), serde_json::json!(nodes));
                    check.insert(
                        "folded_outer_length_mm".to_string(),
                        Value::from(folded_outer),
                    );
                    check.insert("bend_deduction_mm".to_string(), Value::from(deductions));
                    check.insert("expected_mm".to_string(), Value::from(expected));
                    check.insert("actual_mm".to_string(), Value::from(actual));
                    check.insert("outer_length_mm".to_string(), Value::from(outer_length));
                    check.insert("tolerance_mm".to_string(), Value::from(tolerance));
                    checks.push(check);
                    if (actual - expected).abs() > tolerance
                        || min_outer > min_proj + tolerance
                        || max_outer < max_proj - tolerance
                        || (whole_blank && (outer_length - expected).abs() > tolerance)
                    {
                        let names = bend_ids_vec.join(", ");
                        return failed(
                            format!(
                                "{names}, faces {nodes:?}: expected {expected:.3} mm; flat chain {actual:.3} mm; outer contour {outer_length:.3} mm. The tolerance is {tolerance:.3} mm."
                            ),
                            nodes,
                            &checks,
                        );
                    }
                }
            }
        }
    }

    if !hem_chains.is_empty() {
        let mut fids: BTreeSet<i64> = BTreeSet::new();
        for chain in &hem_chains {
            if let Some(arr) = chain.get("face_ids") {
                for id in val_vec_i64(arr) {
                    fids.insert(id);
                }
            }
        }
        let mut out = JsonMap::new();
        out.insert(
            "status".to_string(),
            Value::String("hem_rule_required".to_string()),
        );
        out.insert(
            "method".to_string(),
            Value::String("folded_outer_dimensions_minus_bend_deductions".to_string()),
        );
        out.insert(
            "message".to_string(),
            Value::String(
                "A hem chain needs the hem bend rule before its flat length is verified."
                    .to_string(),
            ),
        );
        out.insert(
            "face_ids".to_string(),
            serde_json::json!(fids.into_iter().collect::<Vec<_>>()),
        );
        out.insert(
            "chains".to_string(),
            Value::Array(checks.into_iter().map(Value::Object).collect()),
        );
        out.insert(
            "unverified_hem_chains".to_string(),
            Value::Array(hem_chains.into_iter().map(Value::Object).collect()),
        );
        return out;
    }
    if checks.is_empty() {
        return failed(
            "No bend chain length could be verified.".to_string(),
            &[],
            &checks,
        );
    }
    let mut out = JsonMap::new();
    out.insert("status".to_string(), Value::String("passed".to_string()));
    out.insert(
        "method".to_string(),
        Value::String("folded_outer_dimensions_minus_bend_deductions".to_string()),
    );
    out.insert(
        "chains".to_string(),
        Value::Array(checks.into_iter().map(Value::Object).collect()),
    );
    out
}

// py: classifier/sheet_unfold.py::_bend_edge_on_panel @ e3b81e77fb8c
pub fn _bend_edge_on_panel(
    geometry: &StepGeometry,
    bend: &JsonMap<String, Value>,
    panel_id: i64,
) -> Option<Vec<[f64; 3]>> {
    let bend_faces: BTreeSet<i64> = bend
        .get("source_face_ids")
        .map(val_vec_i64)
        .unwrap_or_default()
        .into_iter()
        .collect();
    _bend_edge_from_faces(geometry, panel_id, &bend_faces, bend)
}

// py: classifier/sheet_unfold.py::_bend_edge_between_panels @ 5e89e7edea72
pub fn _bend_edge_between_panels(
    geometry: &StepGeometry,
    bend: &JsonMap<String, Value>,
    panel_id: i64,
    other_panel_id: i64,
) -> Option<Vec<[f64; 3]>> {
    let bend_faces: BTreeSet<i64> = bend
        .get("source_face_ids")
        .map(val_vec_i64)
        .unwrap_or_default()
        .into_iter()
        .collect();
    let mut other_touching: BTreeSet<i64> = BTreeSet::new();
    if let Some(edges) = geometry.face_edges.get(&other_panel_id) {
        for &edge_id in edges {
            for &face_id in &geometry.edge_features[edge_id as usize].face_ids {
                if bend_faces.contains(&face_id) {
                    other_touching.insert(face_id);
                }
            }
        }
    }
    if other_touching.is_empty() {
        return None;
    }
    _bend_edge_from_faces(geometry, panel_id, &other_touching, bend)
}
