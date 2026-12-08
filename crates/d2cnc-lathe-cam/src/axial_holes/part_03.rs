//! Part 03 of `lathe_cam/axial_holes.py` (11 functions).

use std::collections::BTreeSet;

use sc_py::{py_ceil, py_sorted_by_key, IndexMap, JsonMap, PyFloat, ScError, ScResult, Value};

use super::part_01::{
    _straight_through_bore, flat_bottom_covers_walls, flat_bottom_features,
    qualified_centre_polygon,
};
use super::part_02::step_corners;
use super::{
    feature_id_str, fmt_g, openings_vec, opt_f64, parse_poly_pairs, points_zr, q_f64, q_val,
    req_f64, source_edges_vec, val_is_truthy, FLAT_FINISH_FEED_FACTOR, FLAT_FINISH_STOCK_MM,
    HOLE_ENTRY_CLEARANCE_MM, REAMING_ALLOWANCE_MM,
};
use crate::cam_resources::{finite, FeedContract, MotionStream, ToolContract};
use crate::corner_deviations::corner_specs_for_tool;
use crate::iso_tooling::nominal_tool_geometry;
use crate::material_regions::SectionModel;
use crate::procurable_tools::tool_rows;
use crate::tooling::known;
use crate::turning_features::recognize_bores;
use crate::turning_strategies::{_stream, cutting_polygon};

// py: lathe_cam/axial_holes.py::step_corner_specs @ 0e479bf180d7
pub fn step_corner_specs(
    features: &[JsonMap<String, Value>],
    selection: &IndexMap<String, JsonMap<String, Value>>,
    hole: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    allowance: f64,
    strict: bool,
) -> ScResult<(Vec<JsonMap<String, Value>>, Vec<JsonMap<String, Value>>)> {
    let corners = step_corners(features, hole);
    if corners.is_empty() {
        return Ok((Vec::new(), Vec::new()));
    }
    let ids: Vec<Value> = corners
        .iter()
        .map(|c| Value::String(feature_id_str(&c.1)))
        .collect();
    if strict {
        let mut b = JsonMap::new();
        b.insert(
            "code".to_string(),
            Value::String("tool_missing_for_feature".to_string()),
        );
        b.insert(
            "detail".to_string(),
            Value::String("sharp_bore_corner_unavailable".to_string()),
        );
        b.insert("tool_role".to_string(), Value::String("bore".to_string()));
        b.insert(
            "message".to_string(),
            Value::String(
                "The bore corner on the step face needs a sharp corner. The boring bar leaves its nose radius."
                    .to_string(),
            ),
        );
        b.insert("feature_ids".to_string(), Value::Array(ids));
        return Ok((Vec::new(), vec![b]));
    }
    let rows_list = tool_rows(machine)?;
    let mut rows: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    for r in rows_list {
        if let Some(aid) = r.get("assembly_id").and_then(Value::as_str) {
            rows.insert(aid.to_string(), r);
        }
    }
    let mut seen_bars: IndexMap<String, ()> = IndexMap::new();
    for (key, tool) in selection {
        if key == "bore" || key.ends_with("/bore") {
            if let Some(aid) = tool.get("assembly_id").and_then(Value::as_str) {
                seen_bars.insert(aid.to_string(), ());
            }
        }
    }
    let mut specs: Vec<JsonMap<String, Value>> = Vec::new();
    if let Some(bar_id) = seen_bars.keys().next() {
        let row = rows
            .get(bar_id)
            .ok_or_else(|| ScError::KeyError(bar_id.clone()))?;
        let nominal = nominal_tool_geometry(row);
        let poly = parse_poly_pairs(nominal.get("cutting_polygon_zr_mm")).unwrap_or_default();
        let nose_r = opt_f64(nominal.get("nose_radius_mm")).unwrap_or(0.0);
        let excess = opt_f64(nominal.get("polygon_excess_mm")).unwrap_or(0.0);
        match corner_specs_for_tool(&corners, &poly, nose_r, allowance, bar_id, excess) {
            Ok(s) => specs.extend(s),
            Err(exc) => {
                let mut b = JsonMap::new();
                b.insert(
                    "code".to_string(),
                    Value::String("tool_missing_for_feature".to_string()),
                );
                b.insert(
                    "detail".to_string(),
                    Value::String("bore_corner_unreachable".to_string()),
                );
                b.insert("tool_role".to_string(), Value::String("bore".to_string()));
                b.insert(
                    "message".to_string(),
                    Value::String(format!(
                        "The boring bar cannot reach the bore corner on the step face: {}.",
                        exc.message()
                    )),
                );
                b.insert("feature_ids".to_string(), Value::Array(ids));
                return Ok((Vec::new(), vec![b]));
            }
        }
    }
    Ok((specs, Vec::new()))
}

// py: lathe_cam/axial_holes.py::_flat_walls @ 8080a72f0212
pub fn _flat_walls(features: &[JsonMap<String, Value>], radius: f64, floor: f64) -> Vec<String> {
    features
        .iter()
        .filter(|f| {
            let pts = points_zr(f);
            f.get("side").and_then(Value::as_str) == Some("id")
                && f.get("kind").and_then(Value::as_str) != Some("groove")
                && !pts.is_empty()
                && pts
                    .iter()
                    .all(|p| (p.1 - radius).abs() <= 1e-7 && p.0 >= floor - 1e-7)
        })
        .map(feature_id_str)
        .collect()
}

// py: lathe_cam/axial_holes.py::flat_covered_ids @ 50bced0f5a8b
pub fn flat_covered_ids(
    features: &[JsonMap<String, Value>],
    selection: &IndexMap<String, JsonMap<String, Value>>,
    hole: &JsonMap<String, Value>,
) -> BTreeSet<String> {
    if !val_is_truthy(hole.get("flat_steps")) && !val_is_truthy(hole.get("drill_covered_ids")) {
        return BTreeSet::new();
    }
    let mut ids: BTreeSet<String> = hole
        .get("drill_covered_ids")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(Value::as_str)
                .map(String::from)
                .collect()
        })
        .unwrap_or_default();
    if let Some(fbf) = selection.get("flat_bottom_finish") {
        if let Some(bottom) = flat_bottom_features(features).first() {
            let d = q_f64(fbf, "drill_dia_mm").unwrap_or(0.0);
            let z0 = points_zr(bottom).first().map(|p| p.0).unwrap_or(0.0);
            ids.extend(_flat_walls(features, d / 2.0, z0));
        }
    }
    if let Some(steps) = hole.get("flat_steps").and_then(Value::as_array) {
        for s_val in steps {
            if let Some(step) = s_val.as_object() {
                if let Some(wid) = step.get("wall_feature_id").and_then(Value::as_str) {
                    ids.insert(wid.to_string());
                }
                if let (Some(r), Some(z)) =
                    (opt_f64(step.get("radius_mm")), opt_f64(step.get("z_mm")))
                {
                    ids.extend(_flat_walls(features, r, z));
                }
            }
        }
    }
    ids
}

// py: lathe_cam/axial_holes.py::flat_bottom_operations @ d390bbb7aba0
pub fn flat_bottom_operations(
    features: &[JsonMap<String, Value>],
    selection: &IndexMap<String, JsonMap<String, Value>>,
    hole: &JsonMap<String, Value>,
    initial_z: f64,
    cutting: &JsonMap<String, Value>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    if !selection.contains_key("flat_bottom_finish") && !val_is_truthy(hole.get("flat_steps")) {
        return Ok(Vec::new());
    }
    let entry_z = req_f64(hole, "entry_z_mm")?;
    let base_feed = req_f64(cutting, "feed")?;

    let make_op = |step_tool: &JsonMap<String, Value>,
                   end: f64,
                   ids: Vec<String>,
                   finish: Option<(f64, f64, f64)>|
     -> JsonMap<String, Value> {
        let mut c = cutting.clone();
        c.insert(
            "peck_mm".to_string(),
            q_val(step_tool, "max_depth_mm").unwrap_or(Value::Null),
        );
        c.insert("bottom_feed_factor".to_string(), Value::from(0.5));
        c.insert("bottom_feed_distance_mm".to_string(), Value::from(1.0));
        let mut op = JsonMap::new();
        op.insert("setup_id".to_string(), Value::String("turning".to_string()));
        op.insert(
            "feature_id".to_string(),
            hole.get("bore_feature_id").cloned().unwrap_or(Value::Null),
        );
        op.insert(
            "covered_feature_ids".to_string(),
            Value::Array(ids.into_iter().map(Value::String).collect()),
        );
        op.insert(
            "strategy".to_string(),
            Value::String("pilot_drilling".to_string()),
        );
        op.insert(
            "operation_kind".to_string(),
            Value::String("id_finish".to_string()),
        );
        op.insert("flat_bottom_finish".to_string(), Value::Bool(true));
        op.insert(
            "tool_id".to_string(),
            step_tool.get("assembly_id").cloned().unwrap_or(Value::Null),
        );
        op.insert("tool_code".to_string(), Value::from(107));
        op.insert(
            "initial_position_zr".to_string(),
            Value::Array(vec![Value::from(initial_z), Value::from(0.0)]),
        );
        op.insert("entry_z_mm".to_string(), Value::from(entry_z));
        op.insert("full_diameter_end_z_mm".to_string(), Value::from(end));
        op.insert("point_angle_deg".to_string(), Value::from(180.0));
        if let Some((depth, pre, rated)) = finish {
            let pct = (FLAT_FINISH_FEED_FACTOR * 100.0).round() as i64;
            op.insert("finish_after_predrill".to_string(), Value::Bool(true));
            op.insert(
                "notes".to_string(),
                Value::Array(vec![Value::String(format!(
                    "Finishing pass after the {} mm pre-drill: {} mm radial stock and the flat face at {} mm depth, at {pct}% of the drilling feed (counterbore practice). The maker rates this flat drill for {} mm (2xD) when it drills from solid; this pass does not.",
                    fmt_g(pre),
                    fmt_g(FLAT_FINISH_STOCK_MM),
                    fmt_g(depth),
                    fmt_g(rated),
                ))]),
            );
            c.insert(
                "feed".to_string(),
                Value::from(base_feed * FLAT_FINISH_FEED_FACTOR),
            );
        }
        op.insert("cutting".to_string(), Value::Object(c));
        op
    };

    let mut steps: Vec<JsonMap<String, Value>> = Vec::new();
    if let Some(fsteps) = hole.get("flat_steps").and_then(Value::as_array) {
        for s_val in fsteps.iter().rev() {
            let step = s_val
                .as_object()
                .ok_or_else(|| ScError::TypeError("flat step must be object".into()))?;
            let key = step
                .get("key")
                .and_then(Value::as_str)
                .ok_or_else(|| ScError::KeyError("key".to_string()))?;
            let tool = selection
                .get(key)
                .ok_or_else(|| ScError::KeyError(key.to_string()))?;
            let step_z = req_f64(step, "z_mm")?;
            let step_r = req_f64(step, "radius_mm")?;
            let mut finish: Option<(f64, f64, f64)> = None;
            if let Some(pkey) = step
                .get("predrill_key")
                .filter(|v| val_is_truthy(Some(v)))
                .and_then(Value::as_str)
            {
                let pre = selection
                    .get(pkey)
                    .ok_or_else(|| ScError::KeyError(pkey.to_string()))?;
                let mut pc = cutting.clone();
                pc.insert(
                    "peck_mm".to_string(),
                    q_val(pre, "max_depth_mm").unwrap_or(Value::Null),
                );
                let mut pre_op = JsonMap::new();
                pre_op.insert("setup_id".to_string(), Value::String("turning".to_string()));
                pre_op.insert(
                    "feature_id".to_string(),
                    hole.get("bore_feature_id").cloned().unwrap_or(Value::Null),
                );
                pre_op.insert(
                    "strategy".to_string(),
                    Value::String("pilot_drilling".to_string()),
                );
                pre_op.insert(
                    "operation_kind".to_string(),
                    Value::String("drill".to_string()),
                );
                pre_op.insert(
                    "tool_id".to_string(),
                    pre.get("assembly_id").cloned().unwrap_or(Value::Null),
                );
                pre_op.insert("tool_code".to_string(), Value::from(103));
                pre_op.insert(
                    "initial_position_zr".to_string(),
                    Value::Array(vec![Value::from(initial_z), Value::from(0.0)]),
                );
                pre_op.insert("entry_z_mm".to_string(), Value::from(entry_z));
                pre_op.insert(
                    "full_diameter_end_z_mm".to_string(),
                    step.get("predrill_end_z_mm")
                        .cloned()
                        .unwrap_or(Value::Null),
                );
                pre_op.insert(
                    "point_angle_deg".to_string(),
                    q_val(pre, "point_angle_deg").unwrap_or(Value::Null),
                );
                pre_op.insert(
                    "notes".to_string(),
                    Value::Array(vec![Value::String(
                        "Pre-drill for the flat finishing pass.".to_string(),
                    )]),
                );
                pre_op.insert("cutting".to_string(), Value::Object(pc));
                steps.push(pre_op);
                finish = Some((
                    entry_z - HOLE_ENTRY_CLEARANCE_MM - step_z,
                    q_f64(pre, "drill_dia_mm").unwrap_or(0.0),
                    q_f64(tool, "max_depth_mm").unwrap_or(0.0),
                ));
            }
            let mut cov = vec![step
                .get("wall_feature_id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string()];
            cov.extend(_flat_walls(features, step_r, step_z));
            steps.push(make_op(tool, step_z, cov, finish));
        }
    }

    let Some(tool) = selection.get("flat_bottom_finish") else {
        return Ok(steps);
    };
    let bottom = flat_bottom_features(features)
        .into_iter()
        .next()
        .ok_or_else(|| ScError::IndexError("flat_bottom_features empty".to_string()))?;
    let bottom_z = points_zr(&bottom)[0].0;
    let d = q_f64(tool, "drill_dia_mm").unwrap_or(0.0);
    let mut covered = vec![feature_id_str(&bottom)];
    if flat_bottom_covers_walls(features, d) {
        for f in features {
            if f.get("side").and_then(Value::as_str) == Some("id") {
                covered.push(feature_id_str(f));
            }
        }
    } else if val_is_truthy(hole.get("flat_steps")) {
        covered.extend(_flat_walls(features, d / 2.0, bottom_z));
    }
    steps.push(make_op(tool, bottom_z, covered, None));
    Ok(steps)
}

// py: lathe_cam/axial_holes.py::plan_flat_bottom_drilling @ 553ba00ecc52
#[allow(clippy::too_many_arguments)]
pub fn plan_flat_bottom_drilling(
    model: &SectionModel,
    feature: &JsonMap<String, Value>,
    task: &JsonMap<String, Value>,
    tool: &ToolContract,
    operation: &str,
    setup_id: &str,
    initial: (f64, f64),
    feed: f64,
    rpm: f64,
    frame_id: &str,
) -> ScResult<MotionStream> {
    let feat_id = feature_id_str(feature);
    let feat_edges: BTreeSet<String> = source_edges_vec(feature).into_iter().collect();
    let bores: Vec<JsonMap<String, Value>> = recognize_bores(model)
        .into_iter()
        .filter(|b| {
            feature_id_str(b) == feat_id
                || source_edges_vec(b).iter().any(|e| feat_edges.contains(e))
        })
        .collect();
    let entry_opt = opt_f64(task.get("entry_z_mm"));
    let end_opt = opt_f64(task.get("full_diameter_end_z_mm"));
    let polygon = cutting_polygon(tool)?;
    let radius = polygon
        .iter()
        .map(|p| p.1)
        .fold(f64::NEG_INFINITY, f64::max);
    let min_bore_z0 = bores
        .iter()
        .filter_map(|f| opt_f64(f.get("z0_mm")))
        .fold(f64::INFINITY, f64::min);
    let at_bottom = !bores.is_empty() && end_opt.is_some_and(|e| e <= min_bore_z0 + 1e-7);
    let pa = opt_f64(task.get("point_angle_deg"));
    if feature.get("kind").and_then(Value::as_str) != Some("bore")
        || bores.is_empty()
        || bores.iter().any(|f| !openings_vec(f).contains(&1))
        || (at_bottom
            && !bores
                .iter()
                .any(|f| f.get("topology").and_then(Value::as_str) == Some("blind")))
        || pa != Some(180.0)
        || entry_opt.is_none()
        || end_opt.is_none()
        || end_opt.unwrap() >= entry_opt.unwrap()
    {
        return Err(ScError::ValueError(
            "flat-bottom drilling requires an accessible blind bore and a 180 degree cutter"
                .to_string(),
        ));
    }
    let entry = entry_opt.unwrap();
    let end = end_opt.unwrap();
    let min_z = polygon.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let min_r = polygon.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
    if min_z < -1e-8
        || min_r < 0.0
        || !polygon
            .iter()
            .any(|&(z, r)| z.abs() < 1e-8 && r.abs() < 1e-8)
        || !polygon
            .iter()
            .any(|&(z, r)| z.abs() < 1e-8 && (r - radius).abs() < 1e-8)
    {
        return Err(ScError::ValueError(
            "flat-bottom cutter must have a complete centre-cutting face".to_string(),
        ));
    }
    if !pilot_fits_envelope(&bores, radius, end, 180.0) {
        return Err(ScError::ValueError(
            "flat-bottom cutter extends outside the source bore".to_string(),
        ));
    }
    let finish_after = val_is_truthy(task.get("finish_after_predrill"));
    let names: &[&str] = if finish_after {
        &["reach_mm"]
    } else {
        &["max_depth_mm", "reach_mm"]
    };
    for &n in names {
        let v = tool.limits.get(n);
        if !known(v)
            || !finite(&v.unwrap().value)
            || v.unwrap().value.as_f64().unwrap() < entry - end - 1e-8
        {
            return Err(ScError::ValueError(
                "flat_bottom_tool_reach_insufficient".to_string(),
            ));
        }
    }
    if finish_after {
        let native = tool.source.restore()?;
        let fin_reach = native
            .as_object()
            .and_then(|m| m.get("iso_assembly").and_then(Value::as_object).or(Some(m)))
            .and_then(|r| opt_f64(r.get("finish_reach_mm")));
        if fin_reach.is_none_or(|f| f < entry - end - 1e-8) {
            return Err(ScError::ValueError(
                "flat_bottom_tool_reach_insufficient".to_string(),
            ));
        }
    }
    let cutting_map = task
        .get("cutting")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("cutting".to_string()))?;
    let factor = opt_f64(cutting_map.get("bottom_feed_factor"));
    let distance = opt_f64(cutting_map.get("bottom_feed_distance_mm"));
    let (Some(factor), Some(distance)) = (factor, distance) else {
        return Err(ScError::ValueError(
            "flat-bottom feed reduction is invalid".to_string(),
        ));
    };
    if !(0.0 < factor && factor < 1.0 && 0.0 < distance && distance < entry - end) {
        return Err(ScError::ValueError(
            "flat-bottom feed reduction is invalid".to_string(),
        ));
    }
    let slow_z = end + distance;
    let mut stream = _stream(
        &[
            ("rapid".to_string(), (entry, 0.0), None),
            ("linear".to_string(), (slow_z, 0.0), None),
            ("linear".to_string(), (end, 0.0), None),
            ("linear".to_string(), (entry, 0.0), None),
            ("rapid".to_string(), initial, None),
        ],
        operation,
        tool,
        setup_id,
        frame_id,
        feed,
        rpm,
        initial,
    )?;
    for event in &mut stream.events {
        if event.kind == "linear"
            && event
                .end
                .as_ref()
                .and_then(|e| e.linear_mm.get("Z").copied().flatten())
                == Some(end)
        {
            event.feed = FeedContract {
                mode: "per_revolution".to_string(),
                value: Some(feed * factor),
                unit: Some("mm/rev".to_string()),
            };
        }
    }
    stream.seal()?;
    Ok(stream)
}

// py: lathe_cam/axial_holes.py::_through_size_operations @ d63d850a1309
pub fn _through_size_operations(
    features: &[JsonMap<String, Value>],
    selection: &IndexMap<String, JsonMap<String, Value>>,
    hole: &JsonMap<String, Value>,
    initial_z: f64,
    cutting: &JsonMap<String, Value>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    if hole.get("size_strategy").and_then(Value::as_str) == Some("drill_to_size") {
        return Ok(Vec::new());
    }
    let reamer = selection
        .get("ream")
        .ok_or_else(|| ScError::KeyError("ream".to_string()))?;
    let feed = req_f64(cutting, "feed")?;
    let mut c = cutting.clone();
    c.insert("feed".to_string(), Value::from(feed.min(0.15)));
    c.insert(
        "peck_mm".to_string(),
        q_val(reamer, "max_depth_mm").unwrap_or(Value::Null),
    );
    let covered: Vec<Value> = features
        .iter()
        .filter(|f| f.get("side").and_then(Value::as_str) == Some("id"))
        .map(|f| Value::String(feature_id_str(f)))
        .collect();
    let mut op = JsonMap::new();
    op.insert("setup_id".to_string(), Value::String("turning".to_string()));
    op.insert(
        "feature_id".to_string(),
        hole.get("bore_feature_id").cloned().unwrap_or(Value::Null),
    );
    op.insert(
        "strategy".to_string(),
        Value::String("pilot_drilling".to_string()),
    );
    op.insert(
        "operation_kind".to_string(),
        Value::String("ream".to_string()),
    );
    op.insert(
        "tool_id".to_string(),
        reamer.get("assembly_id").cloned().unwrap_or(Value::Null),
    );
    op.insert("tool_code".to_string(), Value::from(104));
    op.insert("covered_feature_ids".to_string(), Value::Array(covered));
    op.insert(
        "initial_position_zr".to_string(),
        Value::Array(vec![Value::from(initial_z), Value::from(0.0)]),
    );
    op.insert(
        "entry_z_mm".to_string(),
        hole.get("entry_z_mm").cloned().unwrap_or(Value::Null),
    );
    op.insert(
        "full_diameter_end_z_mm".to_string(),
        hole.get("full_end_z_mm").cloned().unwrap_or(Value::Null),
    );
    op.insert(
        "pilot_diameter_mm".to_string(),
        Value::from(2.0 * req_f64(hole, "pilot_radius_mm")?),
    );
    op.insert(
        "notes".to_string(),
        hole.get("notes")
            .cloned()
            .unwrap_or_else(|| Value::Array(Vec::new())),
    );
    op.insert("cutting".to_string(), Value::Object(c));
    Ok(vec![op])
}

// py: lathe_cam/axial_holes.py::reamer_cutting_polygon @ 73c41420302b
pub fn reamer_cutting_polygon(tool: &JsonMap<String, Value>) -> ScResult<Vec<(f64, f64)>> {
    let empty = JsonMap::new();
    let row = tool
        .get("procurement")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let radius = q_f64(tool, "drill_dia_mm")
        .ok_or_else(|| ScError::KeyError("drill_dia_mm".to_string()))?
        / 2.0;
    let allowance = q_f64(tool, "reaming_allowance_mm")
        .or_else(|| opt_f64(row.get("reaming_allowance_mm")))
        .unwrap_or(REAMING_ALLOWANCE_MM);
    let inner = radius - allowance / 2.0;
    let lead = q_f64(tool, "lead_length_mm")
        .or_else(|| opt_f64(row.get("lead_length_mm")))
        .ok_or_else(|| ScError::KeyError("lead_length_mm".to_string()))?;
    let length = q_f64(tool, "flute_length_mm")
        .or_else(|| opt_f64(row.get("flute_length_mm")))
        .ok_or_else(|| ScError::KeyError("flute_length_mm".to_string()))?;
    Ok(vec![
        (0.0, inner),
        (lead, radius),
        (length, radius),
        (length, inner),
    ])
}

// py: lathe_cam/axial_holes.py::plan_through_reaming @ 574866838d27
#[allow(clippy::too_many_arguments)]
pub fn plan_through_reaming(
    task: &JsonMap<String, Value>,
    tool: &ToolContract,
    operation: &str,
    setup_id: &str,
    frame_id: &str,
    feed: f64,
    rpm: f64,
    initial: (f64, f64),
) -> ScResult<MotionStream> {
    let polygon = cutting_polygon(tool)?;
    let radius = polygon
        .iter()
        .map(|p| p.1)
        .fold(f64::NEG_INFINITY, f64::max);
    let inner = polygon.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
    let lead = polygon
        .iter()
        .filter(|p| (p.1 - radius).abs() < 1e-8)
        .map(|p| p.0)
        .fold(f64::INFINITY, f64::min);
    let (Some(entry), Some(full_end)) = (
        opt_f64(task.get("entry_z_mm")),
        opt_f64(task.get("full_diameter_end_z_mm")),
    ) else {
        return Err(ScError::ValueError(
            "through reaming requires the declared undersize pilot and sufficient usable depth"
                .to_string(),
        ));
    };
    let end = full_end - lead;
    let pilot = opt_f64(task.get("pilot_diameter_mm"));
    let limits_bad = ["max_depth_mm", "reach_mm"].iter().any(|&k| {
        let v = tool.limits.get(k);
        !known(v)
            || !finite(&v.unwrap().value)
            || entry - end > v.unwrap().value.as_f64().unwrap() + 1e-8
    });
    if pilot.is_none_or(|p| (p / 2.0 - inner).abs() > 1e-7 || p >= 2.0 * radius)
        || end >= entry
        || limits_bad
    {
        return Err(ScError::ValueError(
            "through reaming requires the declared undersize pilot and sufficient usable depth"
                .to_string(),
        ));
    }
    let max_z = polygon
        .iter()
        .map(|p| p.0)
        .fold(f64::NEG_INFINITY, f64::max);
    let segment = 5.0_f64.min(max_z - lead);
    if segment <= 1e-8 {
        return Err(ScError::ValueError(
            "through reaming requires cutting flutes beyond the lead".to_string(),
        ));
    }
    let mut points = vec![("rapid".to_string(), (entry, 0.0), None)];
    let n_steps = py_ceil((entry - end) / segment)? as usize;
    for i in 1..=n_steps {
        points.push((
            "linear".to_string(),
            (end.max(entry - (i as f64) * segment), 0.0),
            None,
        ));
    }
    points.push(("linear".to_string(), (entry, 0.0), None));
    points.push(("rapid".to_string(), initial, None));
    _stream(
        &points, operation, tool, setup_id, frame_id, feed, rpm, initial,
    )
}

// py: lathe_cam/axial_holes.py::validate_pilot_drilling @ 09dc561a3fa0
pub fn validate_pilot_drilling(
    model: &SectionModel,
    feature: &JsonMap<String, Value>,
    task: &JsonMap<String, Value>,
    tool: &ToolContract,
) -> ScResult<()> {
    let feat_id = feature_id_str(feature);
    let feat_edges: BTreeSet<String> = source_edges_vec(feature).into_iter().collect();
    let all_model_bores = recognize_bores(model);
    let mut bores: Vec<JsonMap<String, Value>> = all_model_bores
        .iter()
        .filter(|b| {
            b.get("kind").and_then(Value::as_str) == Some("bore")
                && (feature_id_str(b) == feat_id
                    || source_edges_vec(b).iter().any(|e| feat_edges.contains(e)))
        })
        .cloned()
        .collect();
    // When a shallow free-end blind bore is temporarily covered by a sacrificial tailstock
    // extra-stock stub during planning, `model` is the stub section (containing a front
    // `centre_hole` above `feature.z1_mm`) while `feature` is the final-part bore carried
    // through `align_features`. Validate against the final-part bore directly in that case.
    if bores.is_empty()
        && feature.get("kind").and_then(Value::as_str) == Some("bore")
        && openings_vec(feature).contains(&1)
        && opt_f64(feature.get("z1_mm")).is_some_and(|fz1| {
            all_model_bores.iter().any(|b| {
                b.get("kind").and_then(Value::as_str) == Some("centre_hole")
                    && opt_f64(b.get("z0_mm")).is_some_and(|cz0| cz0 >= fz1 - 1e-6)
            })
        })
    {
        bores.push(feature.clone());
    }
    if feature.get("kind").and_then(Value::as_str) != Some("bore")
        || bores.is_empty()
        || bores.iter().any(|f| !openings_vec(f).contains(&1))
    {
        return Err(ScError::ValueError(
            "pilot drilling requires an axial bore open at the facing end".to_string(),
        ));
    }
    let entry = req_f64(task, "entry_z_mm")?;
    let end = req_f64(task, "full_diameter_end_z_mm")?;
    if tool.role.as_deref() == Some("ream") {
        let max_r = cutting_polygon(tool)?
            .into_iter()
            .map(|p| p.1)
            .fold(f64::NEG_INFINITY, f64::max);
        let dmin = req_f64(&bores[0], "diameter_min_mm")?;
        if !_straight_through_bore(std::slice::from_ref(feature), &bores)
            || (max_r - dmin / 2.0).abs() > 1e-7
        {
            return Err(ScError::ValueError(
                "reaming requires one constant through bore of the declared diameter".to_string(),
            ));
        }
        return Ok(());
    }
    let angle = req_f64(task, "point_angle_deg")?;
    let radius = cutting_polygon(tool)?
        .into_iter()
        .map(|p| p.1)
        .fold(f64::NEG_INFINITY, f64::max);
    if !pilot_fits_envelope(&bores, radius, end, angle) {
        return Err(ScError::ValueError(
            "drill cone or cylinder extends outside the source bore".to_string(),
        ));
    }
    let tip = if task.get("drill_direction").and_then(Value::as_i64) == Some(-1) {
        end - radius / (angle / 2.0).to_radians().tan()
    } else {
        end
    };
    if tip >= entry {
        return Err(ScError::ValueError(
            "pilot drilling must advance toward negative Z".to_string(),
        ));
    }
    Ok(())
}

// py: lathe_cam/axial_holes.py::plan_centre_drilling @ c2ff4d6694da
#[allow(clippy::too_many_arguments)]
pub fn plan_centre_drilling(
    model: &SectionModel,
    feature: &JsonMap<String, Value>,
    task: &JsonMap<String, Value>,
    tool: &ToolContract,
    operation: &str,
    setup_id: &str,
    frame_id: &str,
    feed: f64,
    rpm: f64,
    initial: (f64, f64),
) -> ScResult<MotionStream> {
    let feat_id = feature_id_str(feature);
    let raw_id = feat_id
        .strip_prefix(crate::tailstock::EXTRA_PREFIX)
        .unwrap_or(&feat_id);
    let in_bore = val_is_truthy(task.get("in_bore"));
    let source_kind = if in_bore { "bore" } else { "centre_hole" };
    let bore = recognize_bores(model).into_iter().find(|b| {
        let bid = feature_id_str(b);
        (bid == feat_id || bid == raw_id)
            && b.get("kind").and_then(Value::as_str) == Some(source_kind)
    });
    let Some(bore) = bore else {
        return Err(ScError::ValueError(
            "centre drilling requires a centre hole open at the facing end".to_string(),
        ));
    };
    let ops = openings_vec(&bore);
    if bore.get("kind").and_then(Value::as_str) != Some(source_kind)
        || !ops.contains(&1)
        || (!in_bore && ops != [1])
        || tool.role.as_deref() != Some("center_drill")
    {
        return Err(ScError::ValueError(
            "centre drilling requires a centre hole open at the facing end".to_string(),
        ));
    }
    let entry = opt_f64(task.get("entry_z_mm"));
    let tip = opt_f64(task.get("tip_end_z_mm"));
    let bore_z0 = req_f64(&bore, "z0_mm")?;
    let bore_z1 = req_f64(&bore, "z1_mm")?;
    let (Some(entry), Some(tip)) = (entry, tip) else {
        return Err(ScError::ValueError(
            "centre drill tip exceeds the source depth".to_string(),
        ));
    };
    if tip >= entry || tip < bore_z0 - 1e-7 {
        return Err(ScError::ValueError(
            "centre drill tip exceeds the source depth".to_string(),
        ));
    }
    let polygon = cutting_polygon(tool)?;
    if !qualified_centre_polygon(tool, &polygon) {
        return Err(ScError::ValueError(
            "centre drill cutter does not match its catalogue dimensions".to_string(),
        ));
    }
    let profile = &polygon[..polygon.len().saturating_sub(1)];
    let bore_pts = points_zr(&bore);
    let mut check_set: BTreeSet<PyFloat> = BTreeSet::new();
    for &(z, _) in &bore_pts {
        if tip <= z && z <= bore_z1 {
            check_set.insert(PyFloat(z));
        }
    }
    for &(pz, _) in profile {
        let z = tip + pz;
        if tip <= z && z <= bore_z1 {
            check_set.insert(PyFloat(z));
        }
    }
    for PyFloat(z) in check_set {
        let mut cutter_max = 0.0_f64;
        let mut has_cutter = false;
        for pair in profile.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            if a.0 <= z - tip && z - tip <= b.0 && b.0 > a.0 {
                let r = a.1 + (b.1 - a.1) * (z - tip - a.0) / (b.0 - a.0);
                cutter_max = if has_cutter { cutter_max.max(r) } else { r };
                has_cutter = true;
            }
        }
        let mut source_min = 0.0_f64;
        let mut has_source = false;
        for pair in bore_pts.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            if a.0 <= z && z <= b.0 && b.0 > a.0 {
                let r = a.1 + (b.1 - a.1) * (z - a.0) / (b.0 - a.0);
                source_min = if has_source { source_min.min(r) } else { r };
                has_source = true;
            }
        }
        if cutter_max > source_min + 1e-7 {
            return Err(ScError::ValueError(
                "centre drill pilot or countersink exceeds the source hole".to_string(),
            ));
        }
    }
    let depth = bore_z1 - tip;
    for name in ["reach_mm", "max_depth_mm"] {
        let limit = tool.limits.get(name);
        if !known(limit)
            || !finite(&limit.unwrap().value)
            || limit.unwrap().value.as_f64().unwrap() < depth - 1e-7
        {
            return Err(ScError::ValueError(
                "centre drill usable depth is insufficient".to_string(),
            ));
        }
    }
    _stream(
        &[
            ("rapid".to_string(), (entry, 0.0), None),
            ("linear".to_string(), (tip, 0.0), None),
            ("linear".to_string(), (entry, 0.0), None),
            ("rapid".to_string(), initial, None),
        ],
        operation,
        tool,
        setup_id,
        frame_id,
        feed,
        rpm,
        initial,
    )
}

// py: lathe_cam/axial_holes.py::pilot_fits_envelope @ 868a49cb4702
pub fn pilot_fits_envelope(
    bores: &[JsonMap<String, Value>],
    radius: f64,
    end: f64,
    angle: f64,
) -> bool {
    let point = if angle == 180.0 {
        0.0
    } else {
        radius / (angle / 2.0).to_radians().tan()
    };
    let tip = end - point;
    let lo = bores
        .iter()
        .filter_map(|f| opt_f64(f.get("z0_mm")))
        .fold(f64::INFINITY, f64::min);
    let hi = bores
        .iter()
        .filter_map(|f| opt_f64(f.get("z1_mm")))
        .fold(f64::NEG_INFINITY, f64::max);
    if bores
        .iter()
        .any(|f| f.get("topology").and_then(Value::as_str) == Some("blind"))
        && tip < lo - 1e-7
    {
        return false;
    }
    let edges: Vec<Vec<(f64, f64)>> = bores.iter().map(points_zr).collect();
    let mut z_set: BTreeSet<PyFloat> = BTreeSet::new();
    for z in [lo, hi, tip, end] {
        if lo - 1e-8 <= z && z <= hi + 1e-8 {
            z_set.insert(PyFloat(z));
        }
    }
    for edge in &edges {
        for &(z, _) in edge {
            if lo - 1e-8 <= z && z <= hi + 1e-8 {
                z_set.insert(PyFloat(z));
            }
        }
    }
    let mut checks: Vec<f64> =
        py_sorted_by_key(z_set.into_iter().map(|z| z.0), |&z| PyFloat(z), false);
    let mids: Vec<f64> = checks.windows(2).map(|w| (w[0] + w[1]) / 2.0).collect();
    checks.extend(mids);
    let tan_half = (angle / 2.0).to_radians().tan();

    for z in checks {
        let drilled = if angle == 180.0 {
            if z >= end - 1e-8 {
                radius
            } else {
                0.0
            }
        } else {
            ((z - tip) * tan_half).clamp(0.0, radius)
        };
        let mut allowed_min: Option<f64> = None;
        let above = angle == 180.0 && (z - end).abs() <= 1e-8;
        for edge in &edges {
            for pair in edge.windows(2) {
                let (a, b) = (pair[0], pair[1]);
                if a.0.min(b.0) - 1e-8 <= z
                    && z <= a.0.max(b.0) + 1e-8
                    && (a.0 - b.0).abs() > 1e-10
                    && !(above && a.0.max(b.0) <= z + 1e-8)
                {
                    let val = a.1 + (b.1 - a.1) * (z - a.0) / (b.0 - a.0);
                    allowed_min = Some(allowed_min.map_or(val, |m| m.min(val)));
                }
            }
        }
        if drilled > allowed_min.unwrap_or(0.0) + 1e-7 {
            return false;
        }
    }
    true
}
