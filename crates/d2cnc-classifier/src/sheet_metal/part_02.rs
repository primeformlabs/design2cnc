//! Part 02 of `classifier/sheet_metal.py` (30 functions).

use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

use indexmap::IndexMap;
use sc_occ::BRep::BRep_Builder;
use sc_occ::BRepAdaptor::BRepAdaptor_Curve;
use sc_occ::BRepTools::BRepTools_WireExplorer;
use sc_occ::GeomAbs::GeomAbs_Line;
use sc_occ::ShapeUpgrade::ShapeUpgrade_UnifySameDomain;
use sc_occ::TopAbs::{TopAbs_FACE, TopAbs_REVERSED, TopAbs_WIRE};
use sc_occ::TopExp::TopExp_Explorer;
use sc_occ::TopTools::TopTools_ListIteratorOfListOfShape;
use sc_occ::TopoDS::{topods, TopoDS_Compound, TopoDS_Face};
use sc_py::{py_round, py_sha256_hex, py_sum_f64, JsonMap, Value};

use crate::contour_sources::{contour_source, edge_index};
use crate::cut_clearance::{cut_clearance_from_corner_mm, hole_clearance_thicknesses};
use crate::material::zero_radius_assumed_ratio;
use crate::models::{FaceFeature, StepGeometry};
use crate::sheet_unfold::{_PanelPlacement, _bend_allowance, _face_loops_uv};

use super::{ASSUMED_RADIUS_ANGLE_RANGE, ASSUMED_RADIUS_EDGE_TOL_MM};

fn vec3_from_val(v: Option<&Value>) -> Option<(f64, f64, f64)> {
    let a = v?.as_array()?;
    if a.len() != 3 {
        return None;
    }
    Some((a[0].as_f64()?, a[1].as_f64()?, a[2].as_f64()?))
}

fn vec3_to_val(v: (f64, f64, f64)) -> Value {
    Value::Array(vec![Value::from(v.0), Value::from(v.1), Value::from(v.2)])
}

fn f64_bits(v: f64) -> u64 {
    if v == 0.0 {
        0.0_f64.to_bits()
    } else {
        v.to_bits()
    }
}

fn dist3(a: (f64, f64, f64), b: (f64, f64, f64)) -> f64 {
    // Python math.dist (CPython vector_norm), not sqrt(dx*dx + dy*dy + dz*dz).
    sc_py::py_dist(&[a.0, a.1, a.2], &[b.0, b.1, b.2])
}

fn dist2(a: [f64; 2], b: [f64; 2]) -> f64 {
    sc_py::py_hypot(a[0] - b[0], a[1] - b[1])
}

// py: classifier/sheet_metal.py::_merge_collinear_notch_bends @ c9862d59985f
pub fn _merge_collinear_notch_bends(
    bends: Vec<JsonMap<String, Value>>,
    geometry: &StepGeometry,
) -> Vec<JsonMap<String, Value>> {
    if bends.len() < 2 {
        return bends;
    }

    let flange_side = |bend: &JsonMap<String, Value>| -> Option<i32> {
        let fixed_id = bend.get("fixed_panel_id").and_then(Value::as_i64)?;
        let moving_id = bend.get("moving_panel_id").and_then(Value::as_i64)?;
        let axis = vec3_from_val(bend.get("axis_direction"))?;
        if (fixed_id as usize) >= geometry.face_features.len()
            || (moving_id as usize) >= geometry.face_features.len()
        {
            return None;
        }
        let fixed = &geometry.face_features[fixed_id as usize];
        let moving = &geometry.face_features[moving_id as usize];
        let fixed_n = fixed.oriented_normal.or(fixed.normal)?;
        let side_vec = _cross(axis, fixed_n);
        let side_len =
            (side_vec.0 * side_vec.0 + side_vec.1 * side_vec.1 + side_vec.2 * side_vec.2).sqrt();
        if side_len < 1e-9 {
            return None;
        }
        let delta = _subtract(moving.center, fixed.center);
        let mut signed = _dot(delta, side_vec) / side_len;
        if signed.abs() < 1e-6 {
            let moving_n = moving.oriented_normal.or(moving.normal)?;
            signed = _dot(moving_n, side_vec);
        }
        if signed.abs() < 1e-9 {
            return None;
        }
        Some(if signed > 0.0 { 1 } else { -1 })
    };

    type AxisKey = (i64, String, u64, u64, [u64; 3], [u64; 3], i32);

    let axis_key = |bend: &JsonMap<String, Value>| -> Option<AxisKey> {
        let axis = vec3_from_val(bend.get("axis_direction")).unwrap_or((0.0, 0.0, 1.0));
        let side = flange_side(bend)?;
        let mut values = [axis.0, axis.1, axis.2];
        for v in values {
            if v.abs() > 1e-9 {
                if v < 0.0 {
                    values = [-values[0], -values[1], -values[2]];
                }
                break;
            }
        }
        // Parallel axes at different bend locations are different shop bends.
        // Use the cylinder axis, rather than its surface-area centroid.
        let origin = bend
            .get("source_face_ids")
            .and_then(Value::as_array)
            .and_then(|arr| {
                arr.iter().find_map(|v| {
                    let fid = v.as_i64()? as usize;
                    geometry.face_features.get(fid)?.axis_origin
                })
            })
            .or_else(|| {
                bend.get("position")
                    .and_then(Value::as_object)
                    .and_then(|p| vec3_from_val(p.get("midpoint")))
            })
            .unwrap_or((0.0, 0.0, 0.0));
        let unit_axis = _unit((values[0], values[1], values[2]));
        let proj = _dot(origin, unit_axis);
        let line_offset = _subtract(
            origin,
            (proj * unit_axis.0, proj * unit_axis.1, proj * unit_axis.2),
        );
        let fixed_id = bend.get("fixed_panel_id").and_then(Value::as_i64)?;
        let direction = bend
            .get("direction")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .unwrap_or("up")
            .to_string();
        let ir = py_round(
            bend.get("inside_radius")
                .and_then(Value::as_f64)
                .unwrap_or(0.0),
            3,
        );
        let rot = py_round(
            bend.get("rotation_angle")
                .and_then(Value::as_f64)
                .unwrap_or(0.0),
            1,
        );
        Some((
            fixed_id,
            direction,
            f64_bits(ir),
            f64_bits(rot),
            [
                f64_bits(py_round(values[0], 5)),
                f64_bits(py_round(values[1], 5)),
                f64_bits(py_round(values[2], 5)),
            ],
            [
                f64_bits(py_round(line_offset.0, 3)),
                f64_bits(py_round(line_offset.1, 3)),
                f64_bits(py_round(line_offset.2, 3)),
            ],
            side,
        ))
    };

    let axial_span = |bend: &JsonMap<String, Value>| -> Option<(f64, f64)> {
        let pos = bend.get("position")?.as_object()?;
        let start = vec3_from_val(pos.get("start"))?;
        let end = vec3_from_val(pos.get("end"))?;
        let axis = vec3_from_val(bend.get("axis_direction"))?;
        let a = _dot(start, axis);
        let b = _dot(end, axis);
        Some((a.min(b), a.max(b)))
    };

    let mut groups: IndexMap<AxisKey, Vec<JsonMap<String, Value>>> = IndexMap::new();
    let mut passthrough: Vec<JsonMap<String, Value>> = Vec::new();
    for bend in bends {
        if bend.get("fixed_panel_id").and_then(Value::as_i64).is_none()
            || bend
                .get("moving_panel_id")
                .and_then(Value::as_i64)
                .is_none()
        {
            passthrough.push(bend);
            continue;
        }
        let Some(key) = axis_key(&bend) else {
            passthrough.push(bend);
            continue;
        };
        groups.entry(key).or_default().push(bend);
    }

    let mut merged: Vec<JsonMap<String, Value>> = Vec::new();
    for mut group in groups.into_values() {
        if group.len() == 1 {
            merged.push(group.into_iter().next().unwrap());
            continue;
        }
        group.sort_by(|a, b| {
            let sa = axial_span(a).unwrap_or((0.0, 0.0)).0;
            let sb = axial_span(b).unwrap_or((0.0, 0.0)).0;
            sa.total_cmp(&sb)
        });
        let mut clusters: Vec<Vec<JsonMap<String, Value>>> = Vec::new();
        for bend in group {
            let span = axial_span(&bend);
            if span.is_none() || clusters.is_empty() {
                clusters.push(vec![bend]);
                continue;
            }
            let prev = clusters.last().unwrap().last().unwrap();
            let prev_span = axial_span(prev);
            if prev_span.is_none() {
                clusters.push(vec![bend]);
                continue;
            }
            let gap = (span.unwrap().0 - prev_span.unwrap().1).max(0.0);
            let thickness = bend
                .get("thickness")
                .and_then(Value::as_f64)
                .filter(|&v| v != 0.0)
                .or_else(|| {
                    prev.get("thickness")
                        .and_then(Value::as_f64)
                        .filter(|&v| v != 0.0)
                })
                .unwrap_or(1.0);
            if gap <= 15.0_f64.max(thickness * 8.0) {
                clusters.last_mut().unwrap().push(bend);
            } else {
                clusters.push(vec![bend]);
            }
        }
        for cluster in clusters {
            if cluster.len() == 1 {
                merged.push(cluster.into_iter().next().unwrap());
                continue;
            }
            // Python `max(cluster, key=...)` keeps the first element on ties; Rust `Iterator::max_by` keeps the last.
            let seed = cluster
                .iter()
                .enumerate()
                .max_by(|(ia, a), (ib, b)| {
                    let la = a.get("length").and_then(Value::as_f64).unwrap_or(0.0);
                    let lb = b.get("length").and_then(Value::as_f64).unwrap_or(0.0);
                    la.total_cmp(&lb).then_with(|| ib.cmp(ia))
                })
                .unwrap()
                .1
                .clone();
            let mut combined = seed.clone();
            let mut movers: Vec<i64> = Vec::new();
            let mut sources: Vec<Value> = Vec::new();
            let mut spans: Vec<(f64, f64)> = Vec::new();
            for bend in &cluster {
                if let Some(moving) = bend.get("moving_panel_id").and_then(Value::as_i64) {
                    if !movers.contains(&moving) {
                        movers.push(moving);
                    }
                }
                if let Some(arr) = bend.get("source_face_ids").and_then(Value::as_array) {
                    for fid in arr {
                        if !sources.contains(fid) {
                            sources.push(fid.clone());
                        }
                    }
                }
                if let Some(sp) = axial_span(bend) {
                    spans.push(sp);
                }
            }
            if spans.is_empty() {
                merged.push(seed);
                continue;
            }
            let low = spans.iter().map(|s| s.0).fold(f64::INFINITY, f64::min);
            let high = spans.iter().map(|s| s.1).fold(f64::NEG_INFINITY, f64::max);
            let axis = vec3_from_val(seed.get("axis_direction")).unwrap_or((1.0, 0.0, 0.0));
            let mid = seed
                .get("position")
                .and_then(Value::as_object)
                .and_then(|p| vec3_from_val(p.get("midpoint")))
                .unwrap_or((0.0, 0.0, 0.0));
            let mid_axial = _dot(mid, axis);
            let start = (
                mid.0 + (low - mid_axial) * axis.0,
                mid.1 + (low - mid_axial) * axis.1,
                mid.2 + (low - mid_axial) * axis.2,
            );
            let end = (
                mid.0 + (high - mid_axial) * axis.0,
                mid.1 + (high - mid_axial) * axis.1,
                mid.2 + (high - mid_axial) * axis.2,
            );
            let mut pos = JsonMap::new();
            pos.insert("start".to_string(), vec3_to_val(start));
            pos.insert("end".to_string(), vec3_to_val(end));
            pos.insert(
                "midpoint".to_string(),
                Value::Array(vec![
                    Value::from(py_round((start.0 + end.0) * 0.5, 9)),
                    Value::from(py_round((start.1 + end.1) * 0.5, 9)),
                    Value::from(py_round((start.2 + end.2) * 0.5, 9)),
                ]),
            );
            combined.insert("moving_panel_id".to_string(), Value::from(movers[0]));
            combined.insert(
                "segment_moving_panel_ids".to_string(),
                Value::Array(movers.into_iter().map(Value::from).collect()),
            );
            combined.insert("source_face_ids".to_string(), Value::Array(sources));
            combined.insert("length".to_string(), Value::from(py_round(high - low, 6)));
            combined.insert("position".to_string(), Value::Object(pos));
            merged.push(combined);
        }
    }
    merged.extend(passthrough);
    merged
}

// py: classifier/sheet_metal.py::_sharp_bends @ 14601f363af3
pub fn _sharp_bends(
    geometry: &StepGeometry,
    unfold: &JsonMap<String, Value>,
    thickness: Option<f64>,
    datum_face: Option<&FaceFeature>,
    offset: usize,
) -> Vec<JsonMap<String, Value>> {
    let cov = unfold
        .get("thickness_coverage")
        .and_then(Value::as_f64)
        .filter(|&v| v != 0.0)
        .unwrap_or(1.0);
    if cov < 0.65 {
        return Vec::new();
    }
    let sharp_edge_ids: Vec<i64> = unfold
        .get("sharp_bend_edge_ids")
        .and_then(Value::as_array)
        .map(|a| a.iter().filter_map(Value::as_i64).collect())
        .unwrap_or_default();
    let groups = _group_sharp_edges(geometry, &sharp_edge_ids, thickness.unwrap_or(0.0));
    let mut result: Vec<JsonMap<String, Value>> = Vec::new();
    for group in groups {
        let edge_id = group[0];
        if (edge_id as usize) >= geometry.edge_features.len() {
            continue;
        }
        let edge = &geometry.edge_features[edge_id as usize];
        let (start, end) = _edge_endpoints(geometry, edge_id);
        let face_ids = edge.face_ids.clone();
        let fixed = face_ids.first().copied();
        let moving = face_ids.get(1).copied();
        let axis = _unit(_subtract(end, start));
        let (rotation, direction) = _signed_rotation(
            geometry, fixed, moving, axis, datum_face, None, None, None, None, None,
        );
        let body_id = fixed
            .and_then(|fid| geometry.face_features.get(fid as usize))
            .map(|f| f.body_id)
            .unwrap_or(0);
        let mut pos = JsonMap::new();
        pos.insert("start".to_string(), vec3_to_val(start));
        pos.insert("end".to_string(), vec3_to_val(end));
        pos.insert(
            "midpoint".to_string(),
            Value::Array(vec![
                Value::from(py_round((start.0 + end.0) / 2.0, 9)),
                Value::from(py_round((start.1 + end.1) / 2.0, 9)),
                Value::from(py_round((start.2 + end.2) / 2.0, 9)),
            ]),
        );

        let mut row = JsonMap::new();
        row.insert(
            "id".to_string(),
            Value::String(format!("BEND-{}", offset + result.len() + 1)),
        );
        row.insert("body_id".to_string(), Value::from(body_id));
        row.insert(
            "source_face_ids".to_string(),
            Value::Array(face_ids.iter().map(|&id| Value::from(id)).collect()),
        );
        row.insert(
            "source_edge_ids".to_string(),
            Value::Array(vec![Value::from(edge_id)]),
        );
        row.insert("position".to_string(), Value::Object(pos));
        row.insert("axis_direction".to_string(), vec3_to_val(axis));
        row.insert("flat_centerline".to_string(), Value::Null);
        row.insert(
            "fixed_panel_id".to_string(),
            fixed.map(Value::from).unwrap_or(Value::Null),
        );
        row.insert(
            "moving_panel_id".to_string(),
            moving.map(Value::from).unwrap_or(Value::Null),
        );
        row.insert(
            "rotation_angle".to_string(),
            Value::from(py_round(rotation, 6)),
        );
        row.insert(
            "inside_angle".to_string(),
            Value::from(py_round((180.0 - rotation.abs()).max(0.0), 6)),
        );
        row.insert("inside_radius".to_string(), Value::from(0.0));
        row.insert(
            "outside_radius".to_string(),
            thickness.map(Value::from).unwrap_or(Value::Null),
        );
        row.insert(
            "thickness".to_string(),
            thickness.map(Value::from).unwrap_or(Value::Null),
        );
        row.insert("length".to_string(), Value::from(py_round(edge.length, 6)));
        row.insert("bend_zone_width".to_string(), Value::from(0.0));
        row.insert(
            "direction".to_string(),
            Value::String(direction.to_string()),
        );
        row.insert(
            "direction_label".to_string(),
            Value::String(
                if direction == "up" {
                    "Front (UP)"
                } else {
                    "Back (DOWN)"
                }
                .to_string(),
            ),
        );
        row.insert(
            "confidence".to_string(),
            Value::String("review".to_string()),
        );
        row.insert(
            "review_reasons".to_string(),
            Value::Array(vec![Value::String("nominal_zero_radius".to_string())]),
        );
        row.insert("modelled_inside_radius".to_string(), Value::from(0.0));
        row.insert(
            "sharp_edge_ids".to_string(),
            Value::Array(group.into_iter().map(Value::from).collect()),
        );
        result.push(row);
    }
    result
}

// py: classifier/sheet_metal.py::_zero_radius_issue @ f0ed9261f5fd
pub fn _zero_radius_issue(
    geometry: &StepGeometry,
    bends: &mut [JsonMap<String, Value>],
    pairs: &[JsonMap<String, Value>],
    thickness: Option<f64>,
    k_factor: f64,
    material_type: &str,
    assumed: Option<&JsonMap<String, Value>>,
    consistent: bool,
    face_ids: Vec<Value>,
    edge_ids: Vec<Value>,
) -> JsonMap<String, Value> {
    let sharp_indices: Vec<usize> = bends
        .iter()
        .enumerate()
        .filter(|(_, bend)| bend.get("modelled_inside_radius").and_then(Value::as_f64) == Some(0.0))
        .map(|(i, _)| i)
        .collect();
    let t = thickness.unwrap_or(0.0);
    let mut basis: JsonMap<String, Value>;
    let radius: f64;
    if let Some(ass) =
        assumed.filter(|a| a.get("radius_mm").and_then(Value::as_f64).unwrap_or(0.0) > 0.0)
    {
        basis = ass.clone();
        radius = basis
            .get("radius_mm")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
    } else {
        let ratio = zero_radius_assumed_ratio(material_type);
        radius = ratio.map(|r| r * t).unwrap_or(0.0);
        basis = JsonMap::new();
        basis.insert("radius_mm".to_string(), Value::from(py_round(radius, 6)));
        basis.insert(
            "source".to_string(),
            Value::String("material_ratio".to_string()),
        );
        basis.insert(
            "material_type".to_string(),
            Value::String(material_type.to_string()),
        );
        basis.insert(
            "ratio_to_thickness".to_string(),
            ratio.map(Value::from).unwrap_or(Value::Null),
        );
    }
    if basis
        .get("hole_clearance_thicknesses")
        .map(Value::is_null)
        .unwrap_or(true)
    {
        // The plan request sends k of its press brake; without a machine the rule assumes k = 2.
        let (hct, assumed_flag) = hole_clearance_thicknesses(None).unwrap_or((2.0, true));
        basis.insert("hole_clearance_thicknesses".to_string(), Value::from(hct));
        basis.insert(
            "hole_clearance_thicknesses_assumed".to_string(),
            Value::Bool(assumed_flag),
        );
    }
    let clearance = basis
        .get("hole_clearance_thicknesses")
        .and_then(Value::as_f64)
        .unwrap_or(2.0);
    let mates = _plane_mates(pairs);
    let mut refusals: Vec<JsonMap<String, Value>> = Vec::new();
    if t <= 0.0 || radius <= 0.0 {
        let mut r = JsonMap::new();
        r.insert("bend_id".to_string(), Value::String("all".to_string()));
        for (k, v) in _refusal(
            &format!("no assumed inside radius for material {material_type}"),
            "not_assumable",
            JsonMap::new(),
        ) {
            r.insert(k, v);
        }
        refusals.push(r);
    }
    if !consistent {
        let mut r = JsonMap::new();
        r.insert("bend_id".to_string(), Value::String("all".to_string()));
        for (k, v) in _refusal(
            "the sheet thickness is not consistent",
            "not_assumable",
            JsonMap::new(),
        ) {
            r.insert(k, v);
        }
        refusals.push(r);
    }
    if !_bend_graph_is_tree(bends, &mates) {
        let mut r = JsonMap::new();
        r.insert("bend_id".to_string(), Value::String("all".to_string()));
        for (k, v) in _refusal(
            "the bend graph is not a tree",
            "not_assumable",
            JsonMap::new(),
        ) {
            r.insert(k, v);
        }
        refusals.push(r);
    }

    let mut corners: BTreeMap<String, Value> = BTreeMap::new();
    if refusals.is_empty() {
        for &idx in &sharp_indices {
            let bend = &bends[idx];
            let bid = bend
                .get("id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            let (corner, refusal) =
                _assumed_radius_corner(geometry, bend, &mates, t, radius, clearance);
            match corner {
                Some(c) => {
                    corners.insert(bid, c);
                }
                None => {
                    let mut r = JsonMap::new();
                    r.insert("bend_id".to_string(), Value::String(bid));
                    if let Some(ref_map) = refusal {
                        for (k, v) in ref_map {
                            r.insert(k, v);
                        }
                    }
                    refusals.push(r);
                }
            }
        }
    }

    if !refusals.is_empty() {
        let reasons: String = refusals
            .iter()
            .map(|item| {
                let bid = item.get("bend_id").and_then(Value::as_str).unwrap_or("");
                let rsn = item.get("reason").and_then(Value::as_str).unwrap_or("");
                format!("{bid}: {rsn}")
            })
            .collect::<Vec<_>>()
            .join("; ");
        let mut issue = _issue(
            "zero_radius_bend",
            "block",
            &format!(
                "A nominal zero-radius bend cannot produce an exact physical sheet-metal result. \
                 No inside radius is assumed ({reasons})."
            ),
            Some(face_ids),
            Some(edge_ids),
        );
        // The plan gives each bend its own reason from these (the bend that refuses, the radius tried).
        issue.insert("assumed_inside_radius".to_string(), Value::Object(basis));
        issue.insert(
            "refusals".to_string(),
            Value::Array(refusals.into_iter().map(Value::Object).collect()),
        );
        return issue;
    }

    let mut names_list: Vec<String> = Vec::new();
    for &idx in &sharp_indices {
        let bend = &mut bends[idx];
        let bid = bend
            .get("id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        names_list.push(bid.clone());
        let mut air = basis.clone();
        air.insert(
            "corner".to_string(),
            corners.get(&bid).cloned().unwrap_or(Value::Null),
        );
        bend.insert(
            "inside_radius".to_string(),
            Value::from(py_round(radius, 6)),
        );
        bend.insert(
            "outside_radius".to_string(),
            Value::from(py_round(radius + t, 6)),
        );
        bend.insert("assumed_inside_radius".to_string(), Value::Object(air));
        bend.insert("confidence".to_string(), Value::String("high".to_string()));
        bend.insert("review_reasons".to_string(), Value::Array(vec![]));
        let ba = _bend_allowance(bend, k_factor);
        bend.insert("bend_zone_width".to_string(), Value::from(py_round(ba, 6)));
    }

    let source = if basis.get("source").and_then(Value::as_str) == Some("press_brake_die") {
        let die_id = basis
            .get("die_id")
            .map(|v| match v {
                Value::String(s) => s.clone(),
                Value::Null => "None".to_string(),
                other => other.to_string(),
            })
            .unwrap_or_else(|| "None".to_string());
        format!("press brake die {die_id}")
    } else {
        let ratio_str = basis
            .get("ratio_to_thickness")
            .map(|v| match v {
                Value::Null => "None".to_string(),
                other => other.to_string(),
            })
            .unwrap_or_else(|| "None".to_string());
        let mat_str = basis
            .get("material_type")
            .and_then(Value::as_str)
            .unwrap_or("None");
        format!("{ratio_str} x thickness for {mat_str}")
    };
    let names = names_list.join(", ");
    _issue(
        "zero_radius_bend_assumed_radius",
        "warning",
        &format!(
            "The CAD models {names} with inside radius 0. The flat pattern uses the assumed inside radius \
             {radius:.3} mm ({source}) and keeps the outer dimensions. Bend the part with a tool that makes \
             this radius, or send the press brake die."
        ),
        Some(face_ids),
        Some(edge_ids),
    )
}

// py: classifier/sheet_metal.py::_plane_mates @ 1a38fbcadc36
pub fn _plane_mates(pairs: &[JsonMap<String, Value>]) -> BTreeMap<i64, i64> {
    let mut mates: BTreeMap<i64, i64> = BTreeMap::new();
    for pair in pairs {
        if pair.get("kind").and_then(Value::as_str) == Some("plane") {
            if let (Some(first), Some(second)) = (
                pair.get("first").and_then(Value::as_i64),
                pair.get("second").and_then(Value::as_i64),
            ) {
                mates.insert(first, second);
                mates.insert(second, first);
            }
        }
    }
    mates
}

// py: classifier/sheet_metal.py::_bend_graph_is_tree @ 9884f9e0806d
pub fn _bend_graph_is_tree(bends: &[JsonMap<String, Value>], mates: &BTreeMap<i64, i64>) -> bool {
    let mut parent: BTreeMap<i64, i64> = BTreeMap::new();
    let root = |parent: &mut BTreeMap<i64, i64>, mut node: i64| -> i64 {
        loop {
            let p = *parent.entry(node).or_insert(node);
            if p == node {
                return node;
            }
            node = p;
        }
    };

    for bend in bends {
        let Some(first) = bend.get("fixed_panel_id").and_then(Value::as_i64) else {
            return false;
        };
        let movers: Vec<Option<i64>> = match bend
            .get("segment_moving_panel_ids")
            .and_then(Value::as_array)
            .filter(|a| !a.is_empty())
        {
            Some(arr) => arr.iter().map(Value::as_i64).collect(),
            None => vec![bend.get("moving_panel_id").and_then(Value::as_i64)],
        };
        for second_opt in movers {
            let Some(second) = second_opt else {
                return false;
            };
            let a_node = first.min(mates.get(&first).copied().unwrap_or(first));
            let b_node = second.min(mates.get(&second).copied().unwrap_or(second));
            let a = root(&mut parent, a_node);
            let b = root(&mut parent, b_node);
            if a == b {
                return false;
            }
            parent.insert(a, b);
        }
    }
    true
}

// py: classifier/sheet_metal.py::_assumed_radius_corner @ 2367616b6202
pub fn _assumed_radius_corner(
    geometry: &StepGeometry,
    bend: &JsonMap<String, Value>,
    mates: &BTreeMap<i64, i64>,
    thickness: f64,
    radius: f64,
    clearance: f64,
) -> (Option<Value>, Option<JsonMap<String, Value>>) {
    let angle = bend
        .get("rotation_angle")
        .and_then(Value::as_f64)
        .unwrap_or(0.0)
        .abs();
    let (low, high) = ASSUMED_RADIUS_ANGLE_RANGE;
    if !(low < angle && angle < high) {
        return (
            None,
            Some(_refusal(
                &format!("angle {angle:.2} is outside {low} to {high} degrees"),
                "not_assumable",
                JsonMap::new(),
            )),
        );
    }
    let (Some(fixed), Some(moving)) = (
        bend.get("fixed_panel_id").and_then(Value::as_i64),
        bend.get("moving_panel_id").and_then(Value::as_i64),
    ) else {
        return (
            None,
            Some(_refusal(
                "the panel pair is not proven",
                "not_assumable",
                JsonMap::new(),
            )),
        );
    };
    if geometry.shape.is_none() {
        return (
            None,
            Some(_refusal(
                "the face contours are not available",
                "not_assumable",
                JsonMap::new(),
            )),
        );
    }
    let half = (angle.to_radians() / 2.0).tan();
    let band = cut_clearance_from_corner_mm(radius, angle, thickness, clearance);
    let tol = ASSUMED_RADIUS_EDGE_TOL_MM;
    let reference = &geometry.face_features[fixed as usize];
    let lines: Vec<((f64, f64, f64), (f64, f64, f64))> = bend
        .get("sharp_edge_ids")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(Value::as_i64)
                .filter(|&eid| (eid as usize) < geometry.edge_features.len())
                .map(|eid| _edge_endpoints(geometry, eid))
                .collect()
        })
        .unwrap_or_default();
    if lines.is_empty() {
        return (
            None,
            Some(_refusal(
                "the corner edge is not found",
                "not_assumable",
                JsonMap::new(),
            )),
        );
    }
    // The inner corner lies furthest into the panel of all corner edges of the bend.
    let inward = _in_plane_inward(reference, lines[0].0, lines[0].1);
    let corner = *sc_py::py_max_by_key(lines.iter(), |l| {
        sc_py::PyFloat(_dot(inward, l.0) + _dot(inward, l.1))
    })
    .unwrap();

    let mut cuts: Vec<(f64, i64)> = Vec::new();
    let stop = |cuts: &[(f64, i64)],
                refusal: Option<JsonMap<String, Value>>|
     -> (Option<Value>, Option<JsonMap<String, Value>>) {
        if cuts.is_empty() {
            return (None, refusal);
        }
        let &(distance, face_id) = cuts
            .iter()
            .min_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)))
            .unwrap();
        let mut vals = JsonMap::new();
        vals.insert("face_id".to_string(), Value::from(face_id));
        vals.insert(
            "distance_mm".to_string(),
            Value::from(py_round(distance, 6)),
        );
        vals.insert("clear_band_mm".to_string(), Value::from(py_round(band, 6)));
        (
            None,
            Some(_refusal(
                &format!(
                    "a cut or edge of face {face_id} lies {distance:.2} mm from the corner \
                     (clear band {band:.2} mm)"
                ),
                "cut_in_clear_band",
                vals,
            )),
        )
    };

    for face_id_opt in [
        Some(fixed),
        mates.get(&fixed).copied(),
        Some(moving),
        mates.get(&moving).copied(),
    ] {
        let Some(face_id) = face_id_opt else {
            return stop(
                &cuts,
                Some(_refusal(
                    "the panel pair is not proven",
                    "not_assumable",
                    JsonMap::new(),
                )),
            );
        };
        let face = &geometry.face_features[face_id as usize];
        let placement = _PanelPlacement::from_face(face);
        let loops = match _face_loops_uv(geometry, face_id, &placement, None) {
            Some(l) if !l.is_empty() => l,
            _ => {
                return stop(
                    &cuts,
                    Some(_refusal(
                        &format!("face {face_id} has no contour"),
                        "not_assumable",
                        JsonMap::new(),
                    )),
                );
            }
        };
        let start = placement.world_to_uv([corner.0 .0, corner.0 .1, corner.0 .2]);
        let end = placement.world_to_uv([corner.1 .0, corner.1 .1, corner.1 .2]);
        let length = dist2(start, end);
        if length <= tol {
            return stop(
                &cuts,
                Some(_refusal(
                    "the corner edge has no length",
                    "not_assumable",
                    JsonMap::new(),
                )),
            );
        }
        let axis = [(end[0] - start[0]) / length, (end[1] - start[1]) / length];
        let mut normal = [-axis[1], axis[0]];
        if normal[0] * (-start[0]) + normal[1] * (-start[1]) < 0.0 {
            // the face centre is the uv origin
            normal = [-normal[0], -normal[1]];
        }
        let across = |point: [f64; 2]| -> f64 {
            normal[0] * (point[0] - start[0]) + normal[1] * (point[1] - start[1])
        };
        let along = |point: [f64; 2]| -> f64 {
            axis[0] * (point[0] - start[0]) + axis[1] * (point[1] - start[1])
        };

        // Only the bend span counts: a relief or a tab beside the bend stays flat material.
        let span: Vec<[f64; 2]> = loops[0]
            .iter()
            .copied()
            .filter(|&point| {
                let a = along(point);
                -tol <= a && a <= length + tol
            })
            .collect();
        if span.is_empty() {
            return stop(
                &cuts,
                Some(_refusal(
                    &format!("face {face_id} does not touch the corner"),
                    "not_assumable",
                    JsonMap::new(),
                )),
            );
        }
        let edge = span
            .iter()
            .map(|&point| across(point))
            .fold(f64::INFINITY, f64::min);
        if edge < -thickness * half - tol {
            return stop(
                &cuts,
                Some(_refusal(
                    &format!("face {face_id} reaches past the outer mould line"),
                    "not_assumable",
                    JsonMap::new(),
                )),
            );
        }
        for loop_pts in &loops {
            for &point in loop_pts {
                let a = along(point);
                let ac = across(point);
                if tol < a && a < length - tol && edge + tol < ac && ac < band {
                    cuts.push((ac, face_id));
                }
            }
        }
    }
    if !cuts.is_empty() {
        return stop(&cuts, None);
    }
    let out = Value::Array(vec![
        Value::Array(vec![
            Value::from(py_round(corner.0 .0, 9)),
            Value::from(py_round(corner.0 .1, 9)),
            Value::from(py_round(corner.0 .2, 9)),
        ]),
        Value::Array(vec![
            Value::from(py_round(corner.1 .0, 9)),
            Value::from(py_round(corner.1 .1, 9)),
            Value::from(py_round(corner.1 .2, 9)),
        ]),
    ]);
    (Some(out), None)
}

// py: classifier/sheet_metal.py::_refusal @ 011d8975e147
pub fn _refusal(
    reason: &str,
    code: &str,
    values: JsonMap<String, Value>,
) -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    out.insert("code".to_string(), Value::String(code.to_string()));
    out.insert("reason".to_string(), Value::String(reason.to_string()));
    for (k, v) in values {
        out.insert(k, v);
    }
    out
}

// py: classifier/sheet_metal.py::_in_plane_inward @ f16f47e48871
pub fn _in_plane_inward(
    face: &FaceFeature,
    start: (f64, f64, f64),
    end: (f64, f64, f64),
) -> (f64, f64, f64) {
    let normal = face
        .oriented_normal
        .or(face.normal)
        .unwrap_or((0.0, 0.0, 1.0));
    let mut vector = _unit(_cross(normal, _unit(_subtract(end, start))));
    if _dot(vector, _subtract(face.center, start)) < 0.0 {
        vector = (-vector.0, -vector.1, -vector.2);
    }
    vector
}

// py: classifier/sheet_metal.py::_a_side_face_id @ 9bcd3956cd96
pub fn _a_side_face_id(
    face_id: Option<i64>,
    geometry: &StepGeometry,
    pairs: Option<&[JsonMap<String, Value>]>,
    datum_face: Option<&FaceFeature>,
) -> Option<i64> {
    let face_id = face_id?;
    if (face_id as usize) >= geometry.face_features.len() {
        return Some(face_id);
    }
    let mut mate_id: Option<i64> = None;
    for pair in pairs.unwrap_or(&[]) {
        if pair.get("kind").and_then(Value::as_str) != Some("plane") {
            continue;
        }
        let (Some(first_id), Some(second_id)) = (
            pair.get("first").and_then(Value::as_i64),
            pair.get("second").and_then(Value::as_i64),
        ) else {
            continue;
        };
        if face_id == first_id {
            mate_id = Some(second_id);
            break;
        }
        if face_id == second_id {
            mate_id = Some(first_id);
            break;
        }
    }
    let mate_id = match mate_id {
        Some(m) if (m as usize) < geometry.face_features.len() => m,
        _ => return Some(face_id),
    };
    let datum_face = match datum_face {
        Some(df) => df,
        None => return Some(face_id),
    };
    let Some(datum_normal) = datum_face.oriented_normal.or(datum_face.normal) else {
        return Some(face_id);
    };
    let face = &geometry.face_features[face_id as usize];
    let mate = &geometry.face_features[mate_id as usize];
    let (Some(face_n), Some(mate_n)) = (
        face.oriented_normal.or(face.normal),
        mate.oriented_normal.or(mate.normal),
    ) else {
        return Some(face_id);
    };
    let face_align = _dot(face_n, datum_normal);
    let mate_align = _dot(mate_n, datum_normal);
    if (face_align - mate_align).abs() > 0.25 {
        return Some(if face_align >= mate_align {
            face_id
        } else {
            mate_id
        });
    }
    let to_datum = _subtract(datum_face.center, face.center);
    let face_inward = _dot(face_n, to_datum);
    let mate_inward = _dot(mate_n, _subtract(datum_face.center, mate.center));
    Some(if face_inward >= mate_inward {
        face_id
    } else {
        mate_id
    })
}

// py: classifier/sheet_metal.py::_signed_rotation @ 33e608628952
pub fn _signed_rotation(
    geometry: &StepGeometry,
    fixed_id: Option<i64>,
    moving_id: Option<i64>,
    axis: (f64, f64, f64),
    datum_face: Option<&FaceFeature>,
    angle_override: Option<f64>,
    moving_area: Option<f64>,
    fixed_area: Option<f64>,
    pairs: Option<&[JsonMap<String, Value>]>,
    _panel_distances: Option<&BTreeMap<i64, usize>>,
) -> (f64, &'static str) {
    let (Some(fixed_id), Some(moving_id)) = (fixed_id, moving_id) else {
        return (angle_override.unwrap_or(90.0), "up");
    };
    let fixed = &geometry.face_features[fixed_id as usize];
    let moving = &geometry.face_features[moving_id as usize];
    let child_area = moving_area.unwrap_or(moving.area);
    let parent_area = fixed_area.unwrap_or(fixed.area);
    let (Some(first), Some(second)) = (
        fixed.oriented_normal.or(fixed.normal),
        moving.oriented_normal.or(moving.normal),
    ) else {
        return (angle_override.unwrap_or(90.0), "up");
    };
    let angle = match angle_override {
        Some(a) => a,
        None => _dot(first, second).clamp(-1.0, 1.0).acos().to_degrees(),
    };
    // UP/DOWN is A-side valley/mountain on the flat: with A-side toward the viewer,
    // UP = valley (flange toward viewer / along datum normal). Opposite walls of a
    // tray share UP. Nested hat feet that leave A-side as a mountain are DOWN.
    let datum_normal = datum_face
        .and_then(|df| df.oriented_normal.or(df.normal))
        .unwrap_or(first);
    let to_moving = _subtract(moving.center, fixed.center);
    let flange_side = _dot(to_moving, datum_normal);
    let in_plane = (_dot(to_moving, to_moving) - flange_side * flange_side)
        .max(0.0)
        .sqrt();
    let alignment = _dot(first, datum_normal);
    let (signed, direction) = if flange_side.abs() <= (0.25 * in_plane).max(1e-9)
        || alignment.abs() < 0.5
        || alignment < -0.5
    {
        _oriented_axis_signed_rotation(
            first,
            second,
            axis,
            datum_normal,
            angle,
            to_moving,
            child_area,
            parent_area,
        )
    } else {
        let s = if flange_side >= 0.0 { angle } else { -angle };
        (s, if s >= 0.0 { "up" } else { "down" })
    };

    // Hat feet / Z-returns: nested off the datum hub with moving A-side parallel to
    // the datum A-side -> mountain on the flat -> Back (DOWN). Evaluate on thickness
    // A-side mates so B-side cylinder adjacency does not hide the mountain. Skip
    // narrow edge tabs (area_ratio < 0.15); those keep the oriented-axis result.
    let a_fixed_id = _a_side_face_id(Some(fixed_id), geometry, pairs, datum_face);
    let a_moving_id = _a_side_face_id(Some(moving_id), geometry, pairs, datum_face);
    let area_ratio = if parent_area > 1e-9 {
        child_area / parent_area
    } else {
        1.0
    };
    let nested =
        datum_face.is_some() && a_fixed_id.is_some() && a_fixed_id != datum_face.map(|df| df.index);
    if nested && alignment.abs() < 0.5 && area_ratio >= 0.15 {
        if let Some(am_id) = a_moving_id {
            if (am_id as usize) < geometry.face_features.len() {
                let moving_a = &geometry.face_features[am_id as usize];
                if let Some(moving_n) = moving_a.oriented_normal.or(moving_a.normal) {
                    if _dot(moving_n, datum_normal) >= 0.5 {
                        return (-angle.abs(), "down");
                    }
                }
            }
        }
    }
    (signed, direction)
}

// py: classifier/sheet_metal.py::_oriented_axis_signed_rotation @ 23b3b255fae3
pub fn _oriented_axis_signed_rotation(
    first: (f64, f64, f64),
    second: (f64, f64, f64),
    axis: (f64, f64, f64),
    datum_normal: (f64, f64, f64),
    angle: f64,
    to_moving: (f64, f64, f64),
    moving_area: f64,
    fixed_area: f64,
) -> (f64, &'static str) {
    let area_ratio = if fixed_area > 1e-9 {
        moving_area / fixed_area
    } else {
        1.0
    };
    let datum_det = _dot(_cross(first, second), datum_normal);
    if area_ratio < 0.15 && datum_det.abs() > 0.5 {
        let signed = if datum_det >= 0.0 { angle } else { -angle };
        return (signed, if signed >= 0.0 { "up" } else { "down" });
    }
    let proj = _dot(to_moving, first);
    let planar = _subtract(to_moving, (first.0 * proj, first.1 * proj, first.2 * proj));
    let preferred = _cross(planar, first);
    let mut oriented_axis = axis;
    if _dot(preferred, preferred).sqrt() > 1e-12 && _dot(axis, preferred) < 0.0 {
        oriented_axis = (-axis.0, -axis.1, -axis.2);
    }
    let determinant = _dot(_cross(first, second), oriented_axis);
    let datum_sign = 1.0;
    let signed = angle
        * if determinant * datum_sign >= 0.0 {
            1.0
        } else {
            -1.0
        };
    (signed, if signed >= 0.0 { "up" } else { "down" })
}

// py: classifier/sheet_metal.py::_axis_extent @ 2fe7ba62165e
pub fn _axis_extent(
    geometry: &StepGeometry,
    face_ids: &BTreeSet<i64>,
    axis: (f64, f64, f64),
) -> ((f64, f64, f64), (f64, f64, f64), f64) {
    let axis_unit = _unit(axis);
    let mut vertex_ids: BTreeSet<i64> = BTreeSet::new();
    for face_id in face_ids {
        if let Some(eids) = geometry.face_edges.get(face_id) {
            for &edge_id in eids {
                if let Some(edge) = geometry.edge_features.get(edge_id as usize) {
                    for &vid in &edge.vertex_ids {
                        vertex_ids.insert(vid);
                    }
                }
            }
        }
    }
    let points: Vec<(f64, f64, f64)> = vertex_ids
        .iter()
        .filter_map(|vid| geometry.vertex_points.get(vid).copied())
        .collect();
    if points.is_empty() {
        let min_fid = *face_ids.iter().next().unwrap_or(&0);
        let center = geometry.face_features[min_fid as usize].center;
        return (center, center, 0.0);
    }
    let t_min = points
        .iter()
        .map(|&p| _dot(p, axis_unit))
        .fold(f64::INFINITY, f64::min);
    let t_max = points
        .iter()
        .map(|&p| _dot(p, axis_unit))
        .fold(f64::NEG_INFINITY, f64::max);

    let face_centers: Vec<(f64, f64, f64)> = face_ids
        .iter()
        .filter_map(|&fid| geometry.face_features.get(fid as usize).map(|f| f.center))
        .collect();
    let anchor = if face_centers.len() == 1 {
        face_centers[0]
    } else if !face_centers.is_empty() {
        let n = face_centers.len() as f64;
        (
            py_sum_f64(face_centers.iter().map(|c| c.0), 0.0) / n,
            py_sum_f64(face_centers.iter().map(|c| c.1), 0.0) / n,
            py_sum_f64(face_centers.iter().map(|c| c.2), 0.0) / n,
        )
    } else {
        points[0]
    };

    let on_axis = |t: f64| -> (f64, f64, f64) {
        let offset = _dot(anchor, axis_unit) - t;
        (
            anchor.0 - axis_unit.0 * offset,
            anchor.1 - axis_unit.1 * offset,
            anchor.2 - axis_unit.2 * offset,
        )
    };
    (on_axis(t_min), on_axis(t_max), t_max - t_min)
}

// py: classifier/sheet_metal.py::_edge_endpoints @ 8c0b95883a35
pub fn _edge_endpoints(
    geometry: &StepGeometry,
    edge_id: i64,
) -> ((f64, f64, f64), (f64, f64, f64)) {
    let edge = &geometry.edge_features[edge_id as usize];
    let points: Vec<(f64, f64, f64)> = edge
        .vertex_ids
        .iter()
        .filter_map(|vid| geometry.vertex_points.get(vid).copied())
        .collect();
    if points.len() >= 2 {
        (points[0], points[points.len() - 1])
    } else {
        (edge.center, edge.center)
    }
}

// py: classifier/sheet_metal.py::_panels_for_body @ fa708374788f
pub fn _panels_for_body(
    geometry: &StepGeometry,
    pairs: &[JsonMap<String, Value>],
    body_id: i64,
) -> Vec<JsonMap<String, Value>> {
    let mut paired: BTreeSet<i64> = BTreeSet::new();
    for item in pairs {
        if item.get("kind").and_then(Value::as_str) == Some("plane") {
            for key in ["first", "second"] {
                if let Some(id) = item.get(key).and_then(Value::as_i64) {
                    paired.insert(id);
                }
            }
        }
    }
    let mut out: Vec<JsonMap<String, Value>> = Vec::new();
    for face in &geometry.face_features {
        if face.body_id == body_id
            && face.surface_type == "plane"
            && (paired.is_empty() || paired.contains(&face.index))
        {
            let mut row = JsonMap::new();
            row.insert("id".to_string(), Value::from(face.index));
            row.insert("area".to_string(), Value::from(py_round(face.area, 6)));
            row.insert("center".to_string(), vec3_to_val(face.center));
            let n = face.oriented_normal.or(face.normal);
            row.insert(
                "normal".to_string(),
                n.map(vec3_to_val).unwrap_or_else(|| Value::Array(vec![])),
            );
            out.push(row);
        }
    }
    out
}

// py: classifier/sheet_metal.py::_cut_features @ 015e4d662341
pub fn _cut_features(
    features: &JsonMap<String, Value>,
    bends: &[JsonMap<String, Value>],
    geometry: &StepGeometry,
    panel_faces: &BTreeSet<i64>,
) -> Vec<JsonMap<String, Value>> {
    let mut result: Vec<JsonMap<String, Value>> = Vec::new();
    let neighbors = _neighbors(geometry);
    let mut panel_faces = panel_faces.clone();
    for bend in bends {
        if let Some(arr) = bend.get("source_face_ids").and_then(Value::as_array) {
            for v in arr {
                if let Some(fid) = v.as_i64() {
                    if geometry
                        .face_features
                        .get(fid as usize)
                        .map(|f| f.surface_type == "plane")
                        .unwrap_or(false)
                    {
                        panel_faces.insert(fid);
                    }
                }
            }
        }
    }

    let touches_bend = |walls_in: &BTreeSet<i64>| -> bool {
        // Panel skins are openings, not cut walls. Their adjacency to a bend
        // says nothing about the position of a cut elsewhere on that panel.
        let walls: BTreeSet<i64> = walls_in
            .iter()
            .copied()
            .filter(|id| !panel_faces.contains(id))
            .collect();
        for bend in bends {
            let cylindrical_faces: BTreeSet<i64> = bend
                .get("source_face_ids")
                .and_then(Value::as_array)
                .map(|arr| {
                    arr.iter()
                        .filter_map(Value::as_i64)
                        .filter(|&fid| {
                            geometry
                                .face_features
                                .get(fid as usize)
                                .map(|f| f.surface_type == "cylinder")
                                .unwrap_or(false)
                        })
                        .collect()
                })
                .unwrap_or_default();
            for &face_id in &walls {
                if cylindrical_faces.contains(&face_id) {
                    return true;
                }
                if let Some(nbrs) = neighbors.get(&face_id) {
                    if nbrs.iter().any(|n| cylindrical_faces.contains(n)) {
                        return true;
                    }
                }
            }
            // A sharp bend has panel faces as its sources. Only a cut boundary
            // that meets the actual bend edge is evidence of contact.
            if let Some(eids) = bend.get("source_edge_ids").and_then(Value::as_array) {
                for v in eids {
                    if let Some(edge_id) = v.as_i64() {
                        if let Some(edge) = geometry.edge_features.get(edge_id as usize) {
                            let vertices: BTreeSet<i64> = edge.vertex_ids.iter().copied().collect();
                            for &face_id in &walls {
                                if let Some(weids) = geometry.face_edges.get(&face_id) {
                                    for &wall_edge_id in weids {
                                        if let Some(we) =
                                            geometry.edge_features.get(wall_edge_id as usize)
                                        {
                                            if we.vertex_ids.iter().any(|v| vertices.contains(v)) {
                                                return true;
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        false
    };

    if let Some(holes) = features.get("holes").and_then(Value::as_array) {
        for feat_val in holes {
            let Some(feature) = feat_val.as_object() else {
                continue;
            };
            let Some(cid) = feature.get("cylindrical_face_id").and_then(Value::as_i64) else {
                continue;
            };
            let mut related = vec![cid];
            if let Some(arr) = feature.get("adjacent_face_ids").and_then(Value::as_array) {
                for v in arr {
                    if let Some(id) = v.as_i64() {
                        related.push(id);
                    }
                }
            }
            let body_ids: BTreeSet<i64> = related
                .iter()
                .filter_map(|&fid| geometry.face_features.get(fid as usize).map(|f| f.body_id))
                .collect();
            let mut wall_face_ids: Vec<i64> = feature
                .get("cylindrical_face_ids")
                .and_then(Value::as_array)
                .map(|a| a.iter().filter_map(Value::as_i64).collect())
                .unwrap_or_default();
            if wall_face_ids.is_empty() {
                wall_face_ids.push(cid);
            }
            let wall_set: BTreeSet<i64> = wall_face_ids.iter().copied().collect();
            let mut row = JsonMap::new();
            row.insert(
                "id".to_string(),
                feature.get("id").cloned().unwrap_or(Value::Null),
            );
            row.insert(
                "kind".to_string(),
                feature.get("kind").cloned().unwrap_or(Value::Null),
            );
            row.insert(
                "face_ids".to_string(),
                Value::Array(wall_face_ids.into_iter().map(Value::from).collect()),
            );
            row.insert(
                "body_ids".to_string(),
                Value::Array(body_ids.into_iter().map(Value::from).collect()),
            );
            row.insert(
                "crosses_bend_zone".to_string(),
                Value::Bool(touches_bend(&wall_set)),
            );
            result.push(row);
        }
    }

    if let Some(cutouts) = features.get("through_cutouts").and_then(Value::as_array) {
        for feat_val in cutouts {
            let Some(feature) = feat_val.as_object() else {
                continue;
            };
            let wall_face_ids: Vec<i64> = feature
                .get("wall_face_ids")
                .and_then(Value::as_array)
                .map(|a| a.iter().filter_map(Value::as_i64).collect())
                .unwrap_or_default();
            let opening_face_ids: Vec<i64> = feature
                .get("opening_face_ids")
                .and_then(Value::as_array)
                .map(|a| a.iter().filter_map(Value::as_i64).collect())
                .unwrap_or_default();
            let mut related: BTreeSet<i64> = BTreeSet::new();
            for &fid in wall_face_ids.iter().chain(opening_face_ids.iter()) {
                related.insert(fid);
                if let Some(nbrs) = neighbors.get(&fid) {
                    related.extend(nbrs.iter().copied());
                }
            }
            let touched_bends = bends
                .iter()
                .filter(|bend| {
                    bend.get("source_face_ids")
                        .and_then(Value::as_array)
                        .map(|arr| {
                            arr.iter()
                                .filter_map(Value::as_i64)
                                .any(|fid| related.contains(&fid))
                        })
                        .unwrap_or(false)
                })
                .count();
            let is_corner_relief_set = wall_face_ids.len() >= 8 && touched_bends >= 2;
            let body_ids: BTreeSet<i64> = wall_face_ids
                .iter()
                .filter_map(|&fid| geometry.face_features.get(fid as usize).map(|f| f.body_id))
                .collect();
            let opening_set: BTreeSet<i64> = opening_face_ids.into_iter().collect();
            let wall_minus_opening: BTreeSet<i64> = wall_face_ids
                .iter()
                .copied()
                .filter(|id| !opening_set.contains(id))
                .collect();
            let mut row = JsonMap::new();
            row.insert(
                "id".to_string(),
                feature.get("id").cloned().unwrap_or(Value::Null),
            );
            row.insert(
                "kind".to_string(),
                if is_corner_relief_set {
                    Value::String("corner_reliefs".to_string())
                } else {
                    feature.get("kind").cloned().unwrap_or(Value::Null)
                },
            );
            row.insert(
                "face_ids".to_string(),
                Value::Array(wall_face_ids.into_iter().map(Value::from).collect()),
            );
            row.insert(
                "body_ids".to_string(),
                Value::Array(body_ids.into_iter().map(Value::from).collect()),
            );
            row.insert(
                "crosses_bend_zone".to_string(),
                Value::Bool(touches_bend(&wall_minus_opening) && !is_corner_relief_set),
            );
            result.push(row);
        }
    }
    result
}

// py: classifier/sheet_metal.py::_group_sharp_edges @ 3a24fd60f70c
pub fn _group_sharp_edges(
    geometry: &StepGeometry,
    edge_ids: &[i64],
    thickness: f64,
) -> Vec<Vec<i64>> {
    let mut remaining: Vec<i64> = Vec::new();
    for &eid in edge_ids {
        if !remaining.contains(&eid) {
            remaining.push(eid);
        }
    }
    let mut groups: Vec<Vec<i64>> = Vec::new();
    while !remaining.is_empty() {
        let current = remaining.remove(0);
        let mut group = vec![current];
        let current_edge = &geometry.edge_features[current as usize];
        let (start, end) = _edge_endpoints(geometry, current);
        let direction = _unit(_subtract(end, start));
        let mut kept: Vec<i64> = Vec::new();
        for candidate in remaining {
            let candidate_edge = &geometry.edge_features[candidate as usize];
            let (other_start, other_end) = _edge_endpoints(geometry, candidate);
            let other_direction = _unit(_subtract(other_end, other_start));
            let same_corner = _dot(direction, other_direction).abs() >= 0.999
                && dist3(current_edge.center, candidate_edge.center) <= (thickness * 2.1).max(1e-6);
            if same_corner {
                group.push(candidate);
            } else {
                kept.push(candidate);
            }
        }
        groups.push(group);
        remaining = kept;
    }
    groups
}

// py: classifier/sheet_metal.py::_neighbors @ c187547d2a0a
pub fn _neighbors(geometry: &StepGeometry) -> BTreeMap<i64, BTreeSet<i64>> {
    let mut result: BTreeMap<i64, BTreeSet<i64>> = BTreeMap::new();
    for &(first, second) in &geometry.face_adjacency {
        result.entry(first).or_default().insert(second);
        result.entry(second).or_default().insert(first);
    }
    result
}

// py: classifier/sheet_metal.py::_parallel_panel_faces @ adf405e9e929
pub fn _parallel_panel_faces(first: &FaceFeature, second: &FaceFeature) -> bool {
    let (Some(n1), Some(n2)) = (
        first.normal.or(first.oriented_normal),
        second.normal.or(second.oriented_normal),
    ) else {
        return false;
    };
    _dot(n1, n2).abs() >= 0.995
}

// py: classifier/sheet_metal.py::_bend_graph_has_closed_cycle @ f65ff847ce3c
pub fn _bend_graph_has_closed_cycle(bends: &[JsonMap<String, Value>]) -> bool {
    let mut graph: BTreeMap<i64, BTreeSet<i64>> = BTreeMap::new();
    for bend in bends {
        let Some(first) = bend.get("fixed_panel_id").and_then(Value::as_i64) else {
            continue;
        };
        let movers: Vec<i64> = match bend
            .get("segment_moving_panel_ids")
            .and_then(Value::as_array)
            .filter(|a| !a.is_empty())
        {
            Some(arr) => arr.iter().filter_map(Value::as_i64).collect(),
            None => bend
                .get("moving_panel_id")
                .and_then(Value::as_i64)
                .into_iter()
                .collect(),
        };
        for second in movers {
            if first == second {
                continue;
            }
            graph.entry(first).or_default().insert(second);
            graph.entry(second).or_default().insert(first);
        }
    }
    graph.len() >= 3 && graph.values().all(|neighbors| neighbors.len() == 2)
}

// py: classifier/sheet_metal.py::_issue @ a4d1776b523b
pub fn _issue(
    code: &str,
    severity: &str,
    message: &str,
    face_ids: Option<Vec<Value>>,
    edge_ids: Option<Vec<Value>>,
) -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    out.insert("code".to_string(), Value::String(code.to_string()));
    out.insert("severity".to_string(), Value::String(severity.to_string()));
    out.insert("message".to_string(), Value::String(message.to_string()));
    out.insert(
        "face_ids".to_string(),
        Value::Array(face_ids.unwrap_or_default()),
    );
    out.insert(
        "edge_ids".to_string(),
        Value::Array(edge_ids.unwrap_or_default()),
    );
    out
}

// py: classifier/sheet_metal.py::_path_hash @ 66444e967958
pub fn _path_hash(path: &Path) -> Option<String> {
    let bytes = std::fs::read(path).ok()?;
    Some(py_sha256_hex(&bytes))
}

// py: classifier/sheet_metal.py::_flat_cut_pattern @ 2bbcbb87c20b
pub fn _flat_cut_pattern(
    geometry: &StepGeometry,
    datum_face: Option<&FaceFeature>,
) -> Option<JsonMap<String, Value>> {
    let datum_face = datum_face?;
    let shape = geometry.shape_ref()?;
    let mut explorer = TopExp_Explorer::new(shape, TopAbs_FACE).ok()?;
    let mut face_opt: Option<TopoDS_Face> = None;
    let mut index: i64 = 0;
    while explorer.More() {
        if index == datum_face.index {
            face_opt = topods::Face(&explorer.Current().ok()?).ok();
            break;
        }
        index += 1;
        explorer.Next();
    }
    let face = _coplanar_datum_face(geometry, datum_face, face_opt?);

    let raw_normal = datum_face
        .oriented_normal
        .or(datum_face.normal)
        .unwrap_or((0.0, 0.0, 1.0));
    let normal = crate::through_profile::canonical_plate_axis(
        crate::profile_geometry::unit(raw_normal).unwrap_or((0.0, 0.0, 1.0)),
    );
    let (x_axis, y_axis) = crate::through_profile::plate_projection_frame(normal);
    let origin = datum_face.center;

    let mut loops: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut loop_curves: Vec<Option<crate::contour_curves::ContourCurve>> = Vec::new();
    let mut loop_edges: Vec<Vec<i64>> = Vec::new();
    let mut wire_explorer = TopExp_Explorer::new(&face, TopAbs_WIRE).ok()?;
    while wire_explorer.More() {
        let wire = topods::Wire(&wire_explorer.Current().ok()?).ok()?;
        let wire_curve =
            crate::contour_curves::extract_wire_curve(&wire, &face, origin, x_axis, y_axis);
        let mut ordered = BRepTools_WireExplorer::new(&wire, Some(&face)).ok()?;
        let mut points: Vec<[f64; 2]> = Vec::new();
        let mut edges: Vec<i64> = Vec::new();
        while ordered.More() {
            let edge = topods::Edge(&ordered.Current().ok()?).ok()?;
            if let Some(mapped) = edge_index(geometry, &edge) {
                edges.push(mapped);
            }
            let curve = BRepAdaptor_Curve::new(&edge).ok()?;
            let mut first = curve.FirstParameter();
            let mut last = curve.LastParameter();
            if edge.Orientation() == TopAbs_REVERSED {
                std::mem::swap(&mut first, &mut last);
            }
            let sample_count = if curve.GetType() == GeomAbs_Line {
                2
            } else {
                33
            };
            let denom = (sample_count - 1).max(1) as f64;
            for sample in 0..sample_count {
                let parameter = first + (last - first) * (sample as f64) / denom;
                let point = curve.Value(parameter).ok()?;
                let relative = (
                    point.X() - origin.0,
                    point.Y() - origin.1,
                    point.Z() - origin.2,
                );
                let projected = [
                    py_round(_dot(relative, x_axis), 6),
                    py_round(_dot(relative, y_axis), 6),
                ];
                if points.last() != Some(&projected) {
                    points.push(projected);
                }
            }
            ordered.Next();
        }
        if points.len() >= 3 {
            if points.first() == points.last() {
                points.pop();
            }
            loops.push(points);
            loop_curves.push(wire_curve);
            loop_edges.push(edges);
        }
        wire_explorer.Next();
    }
    if loops.is_empty() {
        return None;
    }

    let mut outer_idx = 0usize;
    let mut best_area = _polygon_area(&loops[0]).abs();
    for (idx, lp) in loops.iter().enumerate().skip(1) {
        let a = _polygon_area(lp).abs();
        if a > best_area {
            best_area = a;
            outer_idx = idx;
        }
    }
    let mut minimum_x = loops
        .iter()
        .flat_map(|lp| lp.iter().map(|p| p[0]))
        .fold(f64::INFINITY, f64::min);
    let mut minimum_y = loops
        .iter()
        .flat_map(|lp| lp.iter().map(|p| p[1]))
        .fold(f64::INFINITY, f64::min);
    for curve_opt in &loop_curves {
        if let Some(curve) = curve_opt {
            if let Some((cx0, cy0, _, _)) = crate::contour_curves::contour_curve_bounds(curve) {
                minimum_x = minimum_x.min(cx0);
                minimum_y = minimum_y.min(cy0);
            }
        }
    }
    let shifted = |lp: &[[f64; 2]]| -> Value {
        Value::Array(
            lp.iter()
                .map(|p| {
                    Value::Array(vec![
                        Value::from(py_round(p[0] - minimum_x, 6)),
                        Value::from(py_round(p[1] - minimum_y, 6)),
                    ])
                })
                .collect(),
        )
    };

    let outer_val = shifted(&loops[outer_idx]);
    let outer_curve_val = loop_curves[outer_idx].as_ref().map(|c| {
        crate::contour_curves::contour_curve_to_value(&crate::contour_curves::shift_contour_curve(
            c, minimum_x, minimum_y,
        ))
    });
    let mut internal_vals: Vec<Value> = Vec::new();
    let mut internal_curve_vals: Vec<Value> = Vec::new();
    let mut internal_sources: Vec<Value> = Vec::new();
    for (idx, ((lp, curve_opt), edges)) in loops
        .iter()
        .zip(loop_curves.iter())
        .zip(loop_edges.iter())
        .enumerate()
    {
        if idx == outer_idx {
            continue;
        }
        internal_vals.push(shifted(lp));
        internal_curve_vals.push(match curve_opt {
            Some(c) => crate::contour_curves::contour_curve_to_value(
                &crate::contour_curves::shift_contour_curve(c, minimum_x, minimum_y),
            ),
            None => Value::Null,
        });
        internal_sources.push(Value::Object(contour_source(
            geometry,
            datum_face.index,
            Some(edges),
            false,
        )));
    }

    let mut validation = JsonMap::new();
    validation.insert("status".to_string(), Value::String("passed".to_string()));
    validation.insert(
        "method".to_string(),
        Value::String("source_planar_face_wire_identity".to_string()),
    );

    let mut out = JsonMap::new();
    out.insert(
        "schema_version".to_string(),
        Value::String("sheet-flat-pattern/v1".to_string()),
    );
    out.insert(
        "method".to_string(),
        Value::String("exact_planar_datum_wire_projection".to_string()),
    );
    out.insert("units".to_string(), Value::String("mm".to_string()));
    out.insert("scale".to_string(), Value::String("1:1".to_string()));
    out.insert("outer_contour".to_string(), outer_val);
    if let Some(curve_val) = outer_curve_val {
        out.insert("outer_contour_curve".to_string(), curve_val);
    }
    out.insert("internal_contours".to_string(), Value::Array(internal_vals));
    if internal_curve_vals.iter().any(|v| !v.is_null()) {
        out.insert(
            "internal_contour_curves".to_string(),
            Value::Array(internal_curve_vals),
        );
    }
    out.insert(
        "internal_contour_sources".to_string(),
        Value::Array(internal_sources),
    );
    out.insert("bend_lines".to_string(), Value::Array(vec![]));
    out.insert("validation".to_string(), Value::Object(validation));
    Some(out)
}

// py: classifier/sheet_metal.py::_coplanar_datum_face @ 495940052b67
pub fn _coplanar_datum_face(
    geometry: &StepGeometry,
    datum_face: &FaceFeature,
    face: TopoDS_Face,
) -> TopoDS_Face {
    let Some(normal) = datum_face.oriented_normal else {
        return face;
    };
    let coplanar: BTreeSet<i64> = geometry
        .face_features
        .iter()
        .filter(|item| {
            item.index != datum_face.index
                && item.surface_type == "plane"
                && item
                    .oriented_normal
                    .map(|n| _dot(n, normal) > 1.0 - 1e-9)
                    .unwrap_or(false)
                && _dot(_subtract(item.center, datum_face.center), normal).abs() <= 1e-4
        })
        .map(|item| item.index)
        .collect();
    if coplanar.is_empty() {
        return face;
    }
    let Some(shape) = geometry.shape_ref() else {
        return face;
    };
    let mut compound = TopoDS_Compound::new();
    let builder = BRep_Builder::new();
    if builder.MakeCompound(&mut compound).is_err() {
        return face;
    }
    if builder.Add(&mut compound, &face).is_err() {
        return face;
    }
    let Ok(mut explorer) = TopExp_Explorer::new(shape, TopAbs_FACE) else {
        return face;
    };
    let mut index: i64 = 0;
    while explorer.More() {
        if coplanar.contains(&index) {
            if let Ok(cur) = explorer.Current() {
                if builder.Add(&mut compound, &cur).is_err() {
                    return face;
                }
            }
        }
        index += 1;
        explorer.Next();
    }
    // Faces only: UnifyEdges off keeps the source edges for contour_source.
    let Ok(mut unify) = ShapeUpgrade_UnifySameDomain::new(&compound, false, true, false) else {
        return face;
    };
    if unify.Build().is_err() {
        return face;
    }
    let Ok(Some(history)) = unify.History() else {
        return face;
    };
    let Ok(merged) = history.Modified(&face) else {
        return face;
    };
    if merged.Size() != 1 {
        return face;
    }
    let it = TopTools_ListIteratorOfListOfShape::new(&merged);
    if !it.More() {
        return face;
    }
    let Ok(first_shape) = it.Value() else {
        return face;
    };
    topods::Face(&first_shape).unwrap_or(face)
}

// py: classifier/sheet_metal.py::_safe_flat_cut_pattern @ 45f57c6ff64a
pub fn _safe_flat_cut_pattern(
    geometry: &StepGeometry,
    datum_face: Option<&FaceFeature>,
) -> Option<JsonMap<String, Value>> {
    // Classification must remain available when a particular OCC wire is
    // malformed; absence of an exact projection simply blocks DXF release.
    match _flat_cut_pattern(geometry, datum_face) {
        Some(pattern) => Some(pattern),
        None => None,
    }
}

// py: classifier/sheet_metal.py::_polygon_area @ cd5394655079
pub fn _polygon_area(points: &[[f64; 2]]) -> f64 {
    if points.is_empty() {
        return 0.0;
    }
    let n = points.len();
    0.5 * py_sum_f64(
        (0..n).map(|i| {
            let first = points[i];
            let second = points[(i + 1) % n];
            first[0] * second[1] - second[0] * first[1]
        }),
        0.0,
    )
}

// py: classifier/sheet_metal.py::_number @ c7813f453562
pub fn _number(value: Option<&Value>) -> Option<f64> {
    let val = value?;
    let number = match val {
        Value::Number(n) => n.as_f64()?,
        Value::String(s) => s.trim().parse::<f64>().ok()?,
        _ => return None,
    };
    if number.is_finite() {
        Some(number)
    } else {
        None
    }
}

// py: classifier/sheet_metal.py::_dot @ 1df1ad35d3f9
pub fn _dot(first: (f64, f64, f64), second: (f64, f64, f64)) -> f64 {
    (first.0 * second.0 + first.1 * second.1) + first.2 * second.2
}

// py: classifier/sheet_metal.py::_subtract @ fbba3bdfd4fe
pub fn _subtract(first: (f64, f64, f64), second: (f64, f64, f64)) -> (f64, f64, f64) {
    (first.0 - second.0, first.1 - second.1, first.2 - second.2)
}

// py: classifier/sheet_metal.py::_cross @ 7f0ffd4b7d65
pub fn _cross(first: (f64, f64, f64), second: (f64, f64, f64)) -> (f64, f64, f64) {
    (
        first.1 * second.2 - first.2 * second.1,
        first.2 * second.0 - first.0 * second.2,
        first.0 * second.1 - first.1 * second.0,
    )
}

// py: classifier/sheet_metal.py::_unit @ f0f7dc70c7de
pub fn _unit(vector: (f64, f64, f64)) -> (f64, f64, f64) {
    let length = _dot(vector, vector).sqrt();
    if length > 1e-12 {
        (vector.0 / length, vector.1 / length, vector.2 / length)
    } else {
        (1.0, 0.0, 0.0)
    }
}
