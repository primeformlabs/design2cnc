//! Part 3 of `lathe_cam/v1_engine.py`: stage initial state, post selection, program header,
//! tool assignment, posted cutting comparison, motion timing, turret/layout settings,
//! provisional result, fast quote check, cross-hole bore ends, and fast fixtures.

use std::collections::{BTreeMap, BTreeSet, HashSet};
use std::path::Path;

use regex::Regex;
use d2cnc_classifier::models::{FaceFeature, StepGeometry};
use sc_py::{py_round, IndexMap, JsonMap, ScError, ScResult, Value};

use crate::cam_resources::{
    finite, ManufacturingResources, MotionEvent, MotionPoint, MotionStream, ToolContract,
};
use crate::fast_check::{check as fast_check_run, FastCheckError};
use crate::feature_tolerances::MEASUREMENT_STOP_S;
use crate::general_pipeline::run_common_pipeline;
use crate::iso_tooling::nominal_tool_geometry;
use crate::machine_layout as ml;
use crate::material_classes::resolve_material;
use crate::material_regions::extract_section_loops;
use crate::nc_equivalence::compare_execution;
use crate::nc_interpreter::NCInitialState;
use crate::nc_timing::execution_time;
use crate::post_syntec::{
    effective_spindle_max_rpm, post_syntec_lathe, PostHeader, PostStage, POST_VERSION,
};
use crate::procurable_tools::tool_rows;
use crate::result_v1::result_issue;
use crate::section_target::solid_volume;
use crate::tailstock::live_centre_section;
use crate::thread_cycle::machine_spindle_max_rpm;
use crate::tool_inventory::{
    parse_inventory, plan_items, register_assembly, shared_stations, InsertIdent,
};
use crate::tool_tip::TOOL_SIDES;
use crate::turning_arcs::{angle_splits, arc_geometry};

use super::part_01::{_block, _one_record_per_station_tool, _tool_tip};
use super::part_02::_hand_mismatch_warnings;
use super::part_04::{
    _collision_block, _cycle_time_guard, _fast_travel, _fast_view, _jaw_reason, _tool_role,
};
use super::{
    fmt_g, i64_list_from_value, push_json_array_item, val_f64, val_i64_strict, warning_message,
    RunSideState, SecondSetupWork, SplitState, FAST_QUOTE_BUDGET_S, FAST_QUOTE_ENV,
    FAST_QUOTE_STRATEGIES, GROOVE_ROLES, PROVISIONAL_SCHEMA, QUOTE_TURRET_KEYS,
};

/// Parsed planned motion entry extracted from `planned_run["planned_motions"]`.
#[derive(Clone)]
pub struct PlannedMotion {
    pub operation_id: String,
    pub task_index: usize,
    pub stream: MotionStream,
}

pub(crate) fn extract_planned_motions(planned_run: &JsonMap<String, Value>) -> Vec<PlannedMotion> {
    planned_run
        .get("planned_motions")
        .and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .filter_map(|v| {
                    let obj = v.as_object()?;
                    let op_id = obj
                        .get("operation_id")
                        .and_then(|x| x.as_str())
                        .unwrap_or("")
                        .to_string();
                    let task_index = obj.get("task_index").and_then(|x| x.as_u64())? as usize;
                    let stream: MotionStream =
                        serde_json::from_value(obj.get("stream")?.clone()).ok()?;
                    Some(PlannedMotion {
                        operation_id: op_id,
                        task_index,
                        stream,
                    })
                })
                .collect()
        })
        .unwrap_or_default()
}

// py: lathe_cam/v1_engine.py::_initial_for_stage @ 4b9eea1c5f1f
pub fn _initial_for_stage(
    stage: &JsonMap<String, Value>,
    task: &JsonMap<String, Value>,
    resources: &ManufacturingResources,
) -> ScResult<NCInitialState> {
    let tool_id = stage
        .get("tool_id")
        .and_then(|v| v.as_str())
        .ok_or_else(|| ScError::ValueError("stage tool_id missing".to_string()))?;
    let tool = resources
        .tools
        .iter()
        .find(|t| t.tool_id == tool_id)
        .cloned()
        .ok_or_else(|| ScError::ValueError(format!("tool {tool_id} missing from resources")))?;
    let dialect = stage
        .get("source_dialect")
        .and_then(|v| v.as_str())
        .unwrap_or("stepsorter_turning_v2")
        .to_string();
    let init_pos_val = stage
        .get("initial_position")
        .ok_or_else(|| ScError::ValueError("stage initial_position missing".to_string()))?;
    let init_pos: MotionPoint = serde_json::from_value(init_pos_val.clone())
        .map_err(|e| ScError::ValueError(e.to_string()))?;
    let tool_code = task
        .get("tool_code")
        .and_then(|v| v.as_i64())
        .ok_or_else(|| ScError::ValueError("task tool_code missing".to_string()))?;
    let mut tools = IndexMap::new();
    tools.insert(tool_code, tool);
    let setup_id = stage
        .get("setup_id")
        .and_then(|v| v.as_str())
        .unwrap_or("turning")
        .to_string();
    let mut work_offsets = IndexMap::new();
    let mut g54 = JsonMap::new();
    g54.insert("kind".to_string(), Value::String("rz".to_string()));
    g54.insert("z_sign".to_string(), Value::from(1));
    g54.insert("origin_z_mm".to_string(), Value::from(0.0));
    g54.insert("radius_offset_mm".to_string(), Value::from(0.0));
    work_offsets.insert(54, g54);
    let spindle_direction = if dialect == "syntec_22ta_lathe" { 0 } else { 1 };
    Ok(NCInitialState {
        dialect,
        position: init_pos,
        tools,
        setup_id,
        work_frames: work_offsets,
        default_work_offset: 54,
        initial_tool_code: None,
        stock_radius_mm: None,
        tool_axes: IndexMap::new(),
        setup_transitions: IndexMap::new(),
        spindle_rpm: None,
        spindle_direction,
        feed_mode: "per_revolution".to_string(),
        feed_value: None,
        machine_home_position: None,
    })
}

// py: lathe_cam/v1_engine.py::_select_post @ 131b418da0a7
#[allow(clippy::too_many_arguments)]
pub fn _select_post(
    stages: &[PostStage],
    initial: Option<&NCInitialState>,
    stream: Option<&MotionStream>,
    machine: &JsonMap<String, Value>,
    program_number: i64,
    header: &PostHeader,
    whole_part_evidence: Option<&JsonMap<String, Value>>,
) -> ScResult<(String, String, String)> {
    let mut post_stages: Vec<PostStage> = stages.to_vec();
    for item in &mut post_stages {
        let has_special = item.fields.contains_key("thread")
            || item.fields.contains_key("thread_cycle")
            || item.fields.contains_key("tapping");
        if !has_special {
            if stages.len() == 1 {
                if let Some(st) = stream {
                    item.stream = Some(st.clone());
                }
            }
            if let Some(ref mut init) = item.initial {
                init.spindle_direction = 0;
            } else if let Some(init) = initial {
                let mut cp = init.clone();
                cp.spindle_direction = 0;
                item.initial = Some(cp);
            }
            item.fields.shift_remove("nc");
        }
    }
    let posted = post_syntec_lathe(
        &post_stages,
        program_number,
        header,
        machine,
        whole_part_evidence,
    )?;
    Ok((
        posted,
        "syntec_22ta_lathe".to_string(),
        POST_VERSION.to_string(),
    ))
}

// py: lathe_cam/v1_engine.py::_program_header @ 6a8fa820a689
pub fn _program_header(
    header: &JsonMap<String, Value>,
    planned: &JsonMap<String, Value>,
    side: &RunSideState,
    indices: &[usize],
    operations: &[JsonMap<String, Value>],
) -> JsonMap<String, Value> {
    let swaps: Vec<JsonMap<String, Value>> = planned
        .get("station_swaps")
        .and_then(|v| v.as_array())
        .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let Some(plan) = side.item_plan.as_ref() else {
        let sharing = _swap_stations(&swaps, planned, indices, operations, IndexMap::new());
        if sharing.is_empty() {
            return header.clone();
        }
        let mut out = header.clone();
        let mut obj = JsonMap::new();
        for (st, v) in sharing {
            obj.insert(st.to_string(), Value::Object(v));
        }
        out.insert("insert_change_stations".to_string(), Value::Object(obj));
        return out;
    };
    let planned_ops: Vec<JsonMap<String, Value>> = planned
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let sequence: Vec<String> = planned_ops
        .iter()
        .filter_map(|t| t.get("tool_id").and_then(|v| v.as_str()).map(String::from))
        .collect();
    let mut stations: IndexMap<String, i64> = IndexMap::new();
    for task in &planned_ops {
        if let (Some(tid), Some(tc)) = (
            task.get("tool_id").and_then(|v| v.as_str()),
            task.get("tool_code").and_then(|v| v.as_i64()),
        ) {
            stations.insert(tid.to_string(), tc / 100);
        }
    }
    let mut labels: IndexMap<String, String> = IndexMap::new();
    let mut by_ident: IndexMap<InsertIdent, String> = IndexMap::new();
    let mut taken: BTreeSet<String> = BTreeSet::new();
    for task in &planned_ops {
        let Some(aid) = task.get("tool_id").and_then(|v| v.as_str()) else {
            continue;
        };
        if let Some(ident) = plan.ident.get(aid) {
            let lbl = if let Some(existing) = by_ident.get(ident) {
                existing.clone()
            } else {
                let mut label = side
                    .item_plan_insert_codes
                    .get(aid)
                    .and_then(|o| o.clone())
                    .filter(|s| !s.is_empty())
                    .unwrap_or_else(|| aid.to_string());
                while taken.contains(&label) {
                    label.push_str(" B");
                }
                taken.insert(label.clone());
                by_ident.insert(ident.clone(), label.clone());
                label
            };
            labels.insert(aid.to_string(), lbl);
        }
    }
    let mut sharing = shared_stations(plan, &sequence, indices, &stations, &labels);
    let post_ids: IndexMap<String, String> = planned_ops
        .iter()
        .zip(operations.iter())
        .filter_map(|(t, op)| {
            Some((
                t.get("tool_id")?.as_str()?.to_string(),
                op.get("tool_id")?.as_str()?.to_string(),
            ))
        })
        .collect();
    for share in sharing.values_mut() {
        if let Some(ins) = share.get("inserts").and_then(|v| v.as_object()).cloned() {
            let mut remapped = JsonMap::new();
            for (aid, label) in ins {
                if let Some(pid) = post_ids.get(&aid) {
                    remapped.insert(pid.clone(), label);
                }
            }
            share.insert("inserts".to_string(), Value::Object(remapped));
        }
    }
    let sharing = _swap_stations(&swaps, planned, indices, operations, sharing);
    if sharing.is_empty() {
        return header.clone();
    }
    let mut out = header.clone();
    let mut obj = JsonMap::new();
    for (st, v) in sharing {
        obj.insert(st.to_string(), Value::Object(v));
    }
    out.insert("insert_change_stations".to_string(), Value::Object(obj));
    out
}

// py: lathe_cam/v1_engine.py::_swap_stations @ d51eb5e895cd
pub fn _swap_stations(
    swaps: &[JsonMap<String, Value>],
    planned: &JsonMap<String, Value>,
    indices: &[usize],
    operations: &[JsonMap<String, Value>],
    mut sharing: IndexMap<i64, JsonMap<String, Value>>,
) -> IndexMap<i64, JsonMap<String, Value>> {
    if swaps.is_empty() {
        return sharing;
    }
    let program: BTreeSet<usize> = indices.iter().copied().collect();
    let planned_ops: Vec<JsonMap<String, Value>> = planned
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let post_ids: IndexMap<String, String> = planned_ops
        .iter()
        .zip(operations.iter())
        .filter_map(|(t, op)| {
            Some((
                t.get("tool_id")?.as_str()?.to_string(),
                op.get("tool_id")?.as_str()?.to_string(),
            ))
        })
        .collect();
    let mut sorted_swaps: Vec<&JsonMap<String, Value>> = swaps.iter().collect();
    sorted_swaps.sort_by_key(|s| s.get("index").and_then(|v| v.as_u64()).unwrap_or(0));
    for swap in sorted_swaps {
        let idx = swap
            .get("index")
            .and_then(|v| v.as_u64())
            .unwrap_or(usize::MAX as u64) as usize;
        let station = swap.get("station").and_then(|v| v.as_i64()).unwrap_or(0);
        let existing_kind = sharing
            .get(&station)
            .and_then(|m| m.get("kind"))
            .and_then(|v| v.as_str())
            .unwrap_or("tool");
        if !program.contains(&idx) || existing_kind != "tool" {
            continue;
        }
        let out_aid = swap.get("out").and_then(|v| v.as_str()).unwrap_or("");
        let into_aid = swap.get("into").and_then(|v| v.as_str()).unwrap_or("");
        let share = sharing.entry(station).or_insert_with(|| {
            let mut m = JsonMap::new();
            m.insert("initial".to_string(), Value::String(out_aid.to_string()));
            m.insert("inserts".to_string(), Value::Object(JsonMap::new()));
            m.insert("kind".to_string(), Value::String("tool".to_string()));
            m
        });
        if let Some(Value::Object(inserts)) = share.get_mut("inserts") {
            for aid in [out_aid, into_aid] {
                if let Some(pid) = post_ids.get(aid) {
                    inserts.insert(pid.clone(), Value::String(aid.to_string()));
                }
            }
        }
    }
    sharing
}

// py: lathe_cam/v1_engine.py::_setup_stage_groups @ 0fd7b0bb85ad
pub fn _setup_stage_groups(
    stages: &[JsonMap<String, Value>],
) -> ScResult<Vec<(String, Vec<usize>)>> {
    let mut groups: Vec<(String, Vec<usize>)> = Vec::new();
    let mut seen: BTreeSet<String> = BTreeSet::new();
    for (index, stage) in stages.iter().enumerate() {
        let setup_id = stage
            .get("setup_id")
            .and_then(|v| v.as_str())
            .unwrap_or("turning")
            .to_string();
        if groups.last().is_none_or(|(sid, _)| sid != &setup_id) {
            if seen.contains(&setup_id) {
                return Err(ScError::ValueError(
                    "A setup cannot resume after another setup.".to_string(),
                ));
            }
            seen.insert(setup_id.clone());
            groups.push((setup_id, Vec::new()));
        }
        groups.last_mut().unwrap().1.push(index);
    }
    Ok(groups)
}

// py: lathe_cam/v1_engine.py::_operation_line_ranges @ 6cc5d54cf571
pub fn _operation_line_ranges(
    text: &str,
    operation_ids: &[String],
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let re = Regex::new(r"^\(OPERATION (OP[1-9][0-9]*)\)$")
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let lines: Vec<&str> = text.lines().collect();
    let markers: Vec<(usize, String)> = lines
        .iter()
        .enumerate()
        .filter_map(|(idx, line)| {
            re.captures(line)
                .map(|c| (idx + 1, c[1].to_ascii_lowercase()))
        })
        .collect();
    let found_ids: Vec<String> = markers.iter().map(|(_, oid)| oid.clone()).collect();
    if found_ids != operation_ids {
        return Err(ScError::ValueError(
            "Posted operation markers differ from the operation order.".to_string(),
        ));
    }
    let mut starts: Vec<usize> = vec![1];
    for &(line, _) in markers.iter().skip(1) {
        starts.push(line);
    }
    let mut ends: Vec<usize> = starts.iter().skip(1).map(|&s| s - 1).collect();
    ends.push(lines.len());
    let mut out = Vec::with_capacity(operation_ids.len());
    for ((oid, start), end) in operation_ids.iter().zip(starts).zip(ends) {
        let mut m = JsonMap::new();
        m.insert("op_id".to_string(), Value::String(oid.clone()));
        m.insert("first_line".to_string(), Value::from(start as i64));
        m.insert("last_line".to_string(), Value::from(end as i64));
        out.push(m);
    }
    Ok(out)
}

// py: lathe_cam/v1_engine.py::_operation_replay @ ec799631e0a6
pub fn _operation_replay(
    replay: &MotionStream,
    line_range: &JsonMap<String, Value>,
    initial_position: MotionPoint,
) -> ScResult<MotionStream> {
    let first = line_range
        .get("first_line")
        .and_then(|v| v.as_i64())
        .unwrap_or(0);
    let last = line_range
        .get("last_line")
        .and_then(|v| v.as_i64())
        .unwrap_or(0);
    let events: Vec<MotionEvent> = replay
        .events
        .iter()
        .filter(|e| {
            let line = e
                .parameters
                .get("nc_line")
                .and_then(|d| d.value.as_i64())
                .unwrap_or(-1);
            first <= line && line <= last
        })
        .cloned()
        .collect();
    let mut out = replay.clone();
    out.events = events;
    out.initial_position = Some(initial_position);
    out.content_sha256 = String::new();
    // py: `replace(...).seal()` has no try: the identity error raises.
    out.seal()?;
    Ok(out)
}

// py: lathe_cam/v1_engine.py::_material_name @ 774ead4f1a1e
pub fn _material_name(spec: &Value) -> ScResult<String> {
    let resolved = resolve_material(spec)?;
    Ok(resolved.compatibility_name().to_string())
}

// py: lathe_cam/v1_engine.py::_purchase_spec @ c27fe3b1fae4
pub fn _purchase_spec(
    row: &JsonMap<String, Value>,
    made: Option<&JsonMap<String, Value>>,
) -> JsonMap<String, Value> {
    let mut spec = JsonMap::new();
    for (k, v) in row {
        if k != "tool_tier" && k != "availability" {
            spec.insert(k.clone(), v.clone());
        }
    }
    if let Some(m) = made {
        for (k, v) in m {
            spec.insert(k.clone(), v.clone());
        }
    }
    spec
}

// py: lathe_cam/v1_engine.py::_made_to_order @ b9920fb6b733
pub fn _made_to_order(
    operations: &[JsonMap<String, Value>],
    aid: &str,
) -> Option<JsonMap<String, Value>> {
    operations.iter().find_map(|t| {
        if t.get("tool_id").and_then(|v| v.as_str()) == Some(aid) {
            t.get("made_to_order")
                .and_then(|v| v.as_object())
                .filter(|m| !m.is_empty())
                .cloned()
        } else {
            None
        }
    })
}

// py: lathe_cam/v1_engine.py::_hole_change_faces @ 5a2832d5fdfa
pub fn _hole_change_faces(
    index: &crate::issue_geometry::GeometryIndex<'_>,
    section: &crate::material_regions::SectionModel,
    features: &[JsonMap<String, Value>],
    changes: &mut [JsonMap<String, Value>],
) {
    // The faces of the uploaded STEP for each deeper drill change (tap_drill_depth, drill_point_bottom): its bore
    // and its flat bottom wall, from the features before the cut. The cut renumbers the features (PT-008117: the flat
    // bottom wall becomes the drill cone), so the ids of the change are not in the index of the made part. The
    // geometry is a display aid: a failure leaves the faces to the later lookup.
    let Ok(links) = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        index.section_links(section)
    })) else {
        return;
    };
    let by_id: BTreeMap<String, &JsonMap<String, Value>> = features
        .iter()
        .filter_map(|f| Some((f.get("feature_id")?.as_str()?.to_string(), f)))
        .collect();
    for change in changes.iter_mut() {
        let mut faces: BTreeSet<i64> = BTreeSet::new();
        let fid_a = change
            .get("feature_id")
            .and_then(Value::as_str)
            .map(ToString::to_string);
        let fid_b = change
            .get("floor_feature_id")
            .and_then(Value::as_str)
            .map(ToString::to_string);
        for fid_opt in [fid_a, fid_b] {
            let Some(fid) = fid_opt else {
                continue;
            };
            let Some(&feature) = by_id.get(&fid) else {
                continue;
            };
            let mut edges: BTreeSet<String> = BTreeSet::new();
            if let Some(arr) = feature.get("source_edges").and_then(Value::as_array) {
                for v in arr {
                    if let Some(s) = v.as_str() {
                        edges.insert(s.to_string());
                    }
                }
            }
            if let Some(arr) = feature.get("segments").and_then(Value::as_array) {
                for seg in arr {
                    if let Some(eid) = seg
                        .as_object()
                        .and_then(|s| s.get("edge_id"))
                        .and_then(Value::as_str)
                    {
                        if !eid.is_empty() {
                            edges.insert(eid.to_string());
                        }
                    }
                }
            }
            let mut feat_copy = feature.clone();
            feat_copy.insert(
                "source_edges".to_string(),
                Value::Array(edges.into_iter().map(Value::String).collect()),
            );
            for face in index._section_faces(&feat_copy, &links) {
                faces.insert(face);
            }
        }
        change.insert(
            "face_ids".to_string(),
            Value::Array(faces.into_iter().map(Value::from).collect()),
        );
    }
}

// py: lathe_cam/v1_engine.py::_purchase_reason @ af8c925cb975
pub fn _purchase_reason(
    made: Option<&JsonMap<String, Value>>,
    reason: &str,
    row: Option<&JsonMap<String, Value>>,
) -> String {
    let mut out = if made.is_some() {
        reason.replace(
            "this standard tool.",
            "this tool. The supplier makes it to the listed sizes.",
        )
    } else {
        reason.to_string()
    };
    if let Some(r) = row {
        if r.get("neck_assumed") == Some(&Value::Bool(true)) {
            // PT-008117: a DIN 371 tap neck from the standard proportions, shown as assumed (no supplier drawing yet).
            let neck_d = val_f64(r.get("neck_diameter_mm")).unwrap_or(0.0);
            let std_name = r
                .get("standard")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
                .unwrap_or("the standard");
            out.push_str(&format!(
                " The neck diameter {} mm is assumed from {std_name}; confirm it on the supplier's drawing.",
                sc_py::py_format("g", neck_d).unwrap_or_else(|_| format!("{neck_d}"))
            ));
        }
    }
    out
}

// py: lathe_cam/v1_engine.py::_tool_row @ a9a17e56abc1
pub fn _tool_row(
    machine: &JsonMap<String, Value>,
    aid: &str,
) -> ScResult<Option<JsonMap<String, Value>>> {
    Ok(tool_rows(machine)?
        .into_iter()
        .find(|r| r.get("assembly_id").and_then(|v| v.as_str()) == Some(aid)))
}

// py: lathe_cam/v1_engine.py::_not_available_purchase @ 7953b7852a19
pub fn _not_available_purchase(
    aid: &str,
    row: &JsonMap<String, Value>,
    pool: &JsonMap<String, Value>,
    reason: &str,
) -> JsonMap<String, Value> {
    let spec = _purchase_spec(row, None);
    let tool_key = pool
        .get("d2o_tool_keys")
        .and_then(|v| v.as_object())
        .and_then(|m| m.get(aid))
        .and_then(|v| v.as_str())
        .unwrap_or(aid);
    let mut out = JsonMap::new();
    out.insert("tool".to_string(), Value::String(aid.to_string()));
    out.insert("tool_key".to_string(), Value::String(tool_key.to_string()));
    out.insert(
        "source".to_string(),
        Value::String("d2o_not_available".to_string()),
    );
    out.insert("reason".to_string(), Value::String(reason.to_string()));
    out.insert("spec".to_string(), Value::Object(spec));
    out
}

// py: lathe_cam/v1_engine.py::_thread_makes_modeled @ d9af8c1c8737
pub fn _thread_makes_modeled(
    thread: &JsonMap<String, Value>,
    qualified: &JsonMap<String, Value>,
) -> bool {
    let mut spans: Vec<(f64, f64)> = vec![(
        val_f64(thread.get("z_start")).unwrap_or(0.0),
        val_f64(thread.get("z_end")).unwrap_or(0.0),
    )];
    if let Some(req_z) = thread.get("requested_z_mm").and_then(|v| v.as_array()) {
        if req_z.len() >= 2 {
            let a = val_f64(req_z.first()).unwrap_or(0.0);
            let b = val_f64(req_z.get(1)).unwrap_or(0.0);
            spans.push(if a >= b { (a, b) } else { (b, a) });
        }
    }
    let t_side = thread.get("side").and_then(|v| v.as_str());
    let q_side = qualified.get("side").and_then(|v| v.as_str());
    let t_desig = thread
        .get("spec")
        .and_then(|v| v.as_object())
        .and_then(|s| s.get("designation"))
        .and_then(|v| v.as_str())
        .unwrap_or("")
        .split('-')
        .next()
        .unwrap_or("");
    let q_desig = qualified
        .get("spec")
        .and_then(|v| v.as_object())
        .and_then(|s| s.get("designation"))
        .and_then(|v| v.as_str())
        .unwrap_or("");
    let q_from = val_f64(qualified.get("z_from_mm")).unwrap_or(f64::NAN);
    let q_to = val_f64(qualified.get("z_to_mm")).unwrap_or(f64::NAN);
    t_side == q_side
        && t_desig == q_desig
        && spans
            .iter()
            .any(|&(a, b)| (a - q_from).abs() < 1e-4 && (b - q_to).abs() < 1e-4)
}

// py: lathe_cam/v1_engine.py::_assign_tools @ 3ced349b4479
pub fn _assign_tools(
    planned: &mut JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    request: &JsonMap<String, Value>,
    result: &mut JsonMap<String, Value>,
    side: &mut RunSideState,
) -> ScResult<bool> {
    let mut probe_machine = machine.clone();
    probe_machine.insert("tip_excluded_tools".to_string(), Value::Null);
    let rows: IndexMap<String, JsonMap<String, Value>> = tool_rows(&probe_machine)?
        .into_iter()
        .filter_map(|r| {
            let aid = r.get("assembly_id")?.as_str()?.to_string();
            Some((aid, r))
        })
        .collect();
    let pool = machine.get("tool_pool").and_then(|v| v.as_object());
    let not_available: BTreeSet<String> = pool
        .and_then(|p| p.get("not_available"))
        .and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .filter_map(|x| x.as_str().map(String::from))
                .collect()
        })
        .unwrap_or_default();

    let tooling_val = request.get("tooling");
    let tooling: JsonMap<String, Value> = match tooling_val {
        None | Some(Value::Null) => JsonMap::new(),
        Some(Value::Object(m)) => m.clone(),
        Some(_) => {
            _block(
                result,
                "invalid_request",
                Some("The tooling value must be an object."),
                &[],
                None,
                None,
                None,
            )?;
            return Ok(false);
        }
    };

    let station_val = tooling.get("stations");
    let spare_val = tooling.get("spares");
    let station_list: Vec<JsonMap<String, Value>> = match station_val {
        None => Vec::new(),
        Some(Value::Array(arr)) if arr.iter().all(|v| v.is_object()) => {
            arr.iter().map(|v| v.as_object().unwrap().clone()).collect()
        }
        _ => {
            _block(
                result,
                "invalid_request",
                Some("The tooling stations and spares must be lists of objects."),
                &[],
                None,
                None,
                None,
            )?;
            return Ok(false);
        }
    };
    let spare_list: Vec<JsonMap<String, Value>> = match spare_val {
        None => Vec::new(),
        Some(Value::Array(arr)) if arr.iter().all(|v| v.is_object()) => {
            arr.iter().map(|v| v.as_object().unwrap().clone()).collect()
        }
        _ => {
            _block(
                result,
                "invalid_request",
                Some("The tooling stations and spares must be lists of objects."),
                &[],
                None,
                None,
                None,
            )?;
            return Ok(false);
        }
    };

    let keys: IndexMap<String, String> = rows
        .iter()
        .map(|(aid, r)| {
            let tk = r
                .get("tool_key")
                .and_then(|v| v.as_str())
                .unwrap_or(aid)
                .to_string();
            (tk, aid.clone())
        })
        .collect();
    let assembly_id = |item: &JsonMap<String, Value>| -> Option<String> {
        if let Some(aid) = item.get("assembly_id").and_then(|v| v.as_str()) {
            if rows.contains_key(aid) {
                return Some(aid.to_string());
            }
        }
        if let Some(key) = item.get("tool_key").and_then(|v| v.as_str()) {
            if let Some(mapped) = keys.get(key) {
                return Some(mapped.clone());
            }
            if rows.contains_key(key) {
                return Some(key.to_string());
            }
        }
        None
    };

    let turret_stations = machine
        .get("turret")
        .and_then(|v| v.as_object())
        .and_then(|t| t.get("stations"))
        .and_then(|v| v.as_i64())
        .unwrap_or(8);

    let mut stations: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    let mut spares: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    let mut used: IndexMap<i64, String> = IndexMap::new();

    for supplied in &station_list {
        let st_opt = val_i64_strict(supplied.get("station"));
        let Some(station) =
            st_opt.filter(|&s| 1 <= s && s <= turret_stations && !used.contains_key(&s))
        else {
            _block(
                result,
                "invalid_request",
                Some("D2O turret station numbers must be unique integers within the machine turret range."),
                &[],
                None,
                None,
                None,
            )?;
            return Ok(false);
        };
        let aid = assembly_id(supplied);
        used.insert(
            station,
            aid.clone()
                .unwrap_or_else(|| format!("unknown_station_{station}")),
        );
        if let Some(aid_str) = aid {
            stations.insert(aid_str, supplied.clone());
        } else {
            let raw_aid = supplied
                .get("assembly_id")
                .and_then(|v| v.as_str())
                .unwrap_or("None");
            let raw_tk = supplied
                .get("tool_key")
                .and_then(|v| v.as_str())
                .unwrap_or("None");
            let w = result_issue(
                "d2o_tool_unknown",
                "warning",
                &format!("D2O station {station} has an unknown tool: assembly_id={raw_aid}, tool_key={raw_tk}."),
                &[],
                None,
                None,
                None,
            );
            push_json_array_item(result, "warnings", Value::Object(w));
        }
    }
    for supplied in &spare_list {
        if let Some(aid) = assembly_id(supplied) {
            spares.entry(aid).or_insert_with(|| supplied.clone());
        }
    }

    let excluded_tips: BTreeSet<String> = machine
        .get("tip_excluded_tools")
        .and_then(|v| v.as_object())
        .map(|m| m.keys().cloned().collect())
        .unwrap_or_default();
    _one_record_per_station_tool(planned, &rows, &stations, &excluded_tips);
    _hand_mismatch_warnings(result, &rows, &stations);

    let mut inventory = match parse_inventory(Some(&tooling)) {
        Ok(inv) => inv,
        Err(exc) => {
            _block(
                result,
                "invalid_request",
                Some(exc.message()),
                &[],
                None,
                None,
                None,
            )?;
            return Ok(false);
        }
    };
    if let Some(ref mut inv) = inventory {
        if let Some(Value::Array(built)) = inv.get_mut("built") {
            for b_val in built.iter_mut() {
                if let Some(b) = b_val.as_object_mut() {
                    if let Some(mapped) = assembly_id(b) {
                        b.insert("assembly_id".to_string(), Value::String(mapped));
                    }
                }
            }
        }
    }

    let ops_snapshot: Vec<JsonMap<String, Value>> = planned
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let sequence: Vec<String> = ops_snapshot
        .iter()
        .filter_map(|t| t.get("tool_id").and_then(|v| v.as_str()).map(String::from))
        .collect();

    let mut supplied_merged = spares.clone();
    for (k, v) in &stations {
        supplied_merged.insert(k.clone(), v.clone());
    }
    let item_plan = inventory
        .as_ref()
        .map(|inv| plan_items(&sequence, &rows, inv, Some(&supplied_merged)));
    if let Some(ref ip) = item_plan {
        let mut insert_codes = IndexMap::new();
        for aid in &sequence {
            let code = rows.get(aid).and_then(|r| {
                r.get("insert_iso")
                    .or_else(|| r.get("insert_code"))
                    .and_then(|v| v.as_str())
                    .map(String::from)
            });
            insert_codes.insert(aid.clone(), code);
        }
        side.item_plan = Some(ip.clone());
        side.item_plan_insert_codes = insert_codes;
    }

    let mut register: BTreeSet<String> = BTreeSet::new();
    if let Some(ref inv) = inventory {
        let mut cand: BTreeSet<String> = BTreeSet::new();
        for k in stations.keys().chain(spares.keys()) {
            cand.insert(k.clone());
        }
        if let Some(listed) = tooling.get("not_available").and_then(|v| v.as_array()) {
            for item in listed {
                if let Some(obj) = item.as_object() {
                    if let Some(aid) = assembly_id(obj) {
                        cand.insert(aid);
                    }
                }
            }
        }
        if let Some(built) = inv.get("built").and_then(|v| v.as_array()) {
            for b in built {
                if let Some(aid) = b
                    .as_object()
                    .and_then(|o| o.get("assembly_id"))
                    .and_then(|v| v.as_str())
                {
                    cand.insert(aid.to_string());
                }
            }
        }
        register = cand.into_iter().filter(|k| rows.contains_key(k)).collect();
    }

    let required_ids: BTreeSet<String> = sequence.iter().cloned().collect();
    let mut protected_stations: BTreeSet<i64> = stations
        .iter()
        .filter(|(aid, _)| required_ids.contains(*aid))
        .filter_map(|(_, s)| val_i64_strict(s.get("station")))
        .collect();

    // d2o#2360: Cross-turret physical equivalence and holder-reuse helpers so:
    // 1. A required tool physically identical to an already-mounted assembly (e.g. `groove_mgmn`
    //    matching mounted `partoff_mgmn` on T2) stays on that mounted station regardless of tool
    //    processing order, without displacing other stations or dragging its mounted twin off T2.
    // 2. When no exact/equivalent assembly is mounted and all stations are occupied, we prefer an
    //    insert-only swap on a non-protected station that already holds the same physical holder
    //    (e.g. T3/T5 `BTJNL 2525-M16`) before displacing an unrelated holder (e.g. T1 `SER 2525-M16`).
    let norm_iso = |raw: Option<&str>| -> Option<String> {
        let s: String = raw?
            .split_whitespace()
            .collect::<String>()
            .to_ascii_uppercase();
        (!s.is_empty()).then_some(s)
    };
    let field_across = |objs: &[Option<&JsonMap<String, Value>>], keys: &[&str]| -> Option<String> {
        for obj in objs.iter().flatten() {
            for &key in keys {
                if let Some(s) = obj.get(key).and_then(Value::as_str).map(str::trim) {
                    if !s.is_empty() {
                        return Some(s.to_string());
                    }
                }
            }
        }
        None
    };
    let built_holder_by_aid: IndexMap<String, String> = inventory
        .as_ref()
        .and_then(|inv| inv.get("built"))
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_object)
        .filter_map(|b| {
            let aid = b.get("assembly_id").and_then(Value::as_str)?.trim();
            let hid = b.get("holder_item_id").and_then(Value::as_str)?.trim();
            (!aid.is_empty() && !hid.is_empty()).then(|| (aid.to_string(), hid.to_string()))
        })
        .collect();
    let mounted_by_station: BTreeMap<i64, (String, &JsonMap<String, Value>)> = stations
        .iter()
        .filter_map(|(aid, obj)| {
            let st = val_i64_strict(obj.get("station"))?;
            Some((st, (aid.clone(), obj)))
        })
        .collect();
    let holder_master_of = |aid: &str, extra: Option<&JsonMap<String, Value>>| -> Option<String> {
        field_across(
            &[
                extra,
                stations.get(aid),
                spares.get(aid),
                rows.get(aid),
                item_plan.as_ref().and_then(|ip| ip.items.get(aid)),
            ],
            &["holder_tool_master_id", "holder_type_id"],
        )
    };
    let insert_master_of = |aid: &str, extra: Option<&JsonMap<String, Value>>| -> Option<String> {
        field_across(
            &[
                extra,
                stations.get(aid),
                spares.get(aid),
                rows.get(aid),
                item_plan.as_ref().and_then(|ip| ip.items.get(aid)),
            ],
            &["insert_tool_master_id", "insert_type_id"],
        )
    };
    let holder_item_of = |aid: &str, extra: Option<&JsonMap<String, Value>>| -> Option<String> {
        field_across(
            &[
                item_plan.as_ref().and_then(|ip| ip.items.get(aid)),
                extra,
                stations.get(aid),
                spares.get(aid),
                rows.get(aid),
            ],
            &["holder_item_id"],
        )
        .or_else(|| built_holder_by_aid.get(aid).cloned())
    };
    let holder_iso_of = |aid: &str, extra: Option<&JsonMap<String, Value>>| -> Option<String> {
        norm_iso(
            field_across(
                &[extra, stations.get(aid), spares.get(aid), rows.get(aid)],
                &["holder_iso", "holder_sku"],
            )
            .as_deref(),
        )
    };
    let insert_iso_of = |aid: &str, extra: Option<&JsonMap<String, Value>>| -> Option<String> {
        norm_iso(
            field_across(
                &[extra, stations.get(aid), spares.get(aid), rows.get(aid)],
                &["insert_iso", "insert_code"],
            )
            .as_deref(),
        )
    };
    let hand_of = |aid: &str, extra: Option<&JsonMap<String, Value>>| -> Option<String> {
        field_across(
            &[extra, stations.get(aid), spares.get(aid), rows.get(aid)],
            &["hand"],
        )
        .map(|s| s.to_ascii_uppercase())
    };
    let lists_equiv_to = |src: &str, extra: Option<&JsonMap<String, Value>>, target: &str| -> bool {
        [extra, stations.get(src), spares.get(src), rows.get(src)]
            .into_iter()
            .flatten()
            .filter_map(|m| m.get("equivalent_assembly_ids").and_then(Value::as_array))
            .flatten()
            .filter_map(Value::as_str)
            .any(|s| s == target)
    };
    let is_physically_equivalent_mounted =
        |aid: &str, mounted_aid: &str, mounted_obj: &JsonMap<String, Value>| -> bool {
            if aid == mounted_aid {
                return true;
            }
            if lists_equiv_to(aid, None, mounted_aid)
                || lists_equiv_to(mounted_aid, Some(mounted_obj), aid)
            {
                return true;
            }
            if let (Some(hm_a), Some(hm_m)) = (
                holder_master_of(aid, None),
                holder_master_of(mounted_aid, Some(mounted_obj)),
            ) {
                if hm_a == hm_m {
                    let im_a = insert_master_of(aid, None);
                    let im_m = insert_master_of(mounted_aid, Some(mounted_obj));
                    if im_a.is_some() || im_m.is_some() {
                        return im_a == im_m;
                    }
                    // Both solid tools with identical holder master and no insert.
                    if insert_iso_of(aid, None).is_none()
                        && insert_iso_of(mounted_aid, Some(mounted_obj)).is_none()
                    {
                        return true;
                    }
                }
            }
            if let Some(ref ip) = item_plan {
                if ip.shares_unit(aid, mounted_aid) {
                    if let (Some(id_a), Some(id_m)) = (ip.ident.get(aid), ip.ident.get(mounted_aid))
                    {
                        if id_a == id_m {
                            return true;
                        }
                    }
                }
            }
            false
        };
    let shares_physical_holder =
        |aid: &str, mounted_aid: &str, mounted_obj: &JsonMap<String, Value>| -> bool {
            if let (Some(hm_a), Some(hm_m)) = (
                holder_master_of(aid, None),
                holder_master_of(mounted_aid, Some(mounted_obj)),
            ) {
                return hm_a == hm_m;
            }
            if let (Some(hi_a), Some(hi_m)) = (
                holder_item_of(aid, None),
                holder_item_of(mounted_aid, Some(mounted_obj)),
            ) {
                if hi_a == hi_m {
                    return true;
                }
            }
            if let (Some(iso_a), Some(iso_m)) = (
                holder_iso_of(aid, None),
                holder_iso_of(mounted_aid, Some(mounted_obj)),
            ) {
                if iso_a == iso_m {
                    let hand_ok = match (
                        hand_of(aid, None),
                        hand_of(mounted_aid, Some(mounted_obj)),
                    ) {
                        (Some(ha), Some(hm)) => ha == hm,
                        _ => true,
                    };
                    return hand_ok;
                }
            }
            false
        };

    // Pre-match required tools to equivalent mounted assemblies across the whole turret
    // and pre-seed `unit_station` / `protected_stations` before iterating `selected_tools`.
    let mut equiv_mounted: IndexMap<String, (i64, Option<i64>, String)> = IndexMap::new();
    let mut unit_station: IndexMap<(String, usize), i64> = IndexMap::new();
    for aid in &required_ids {
        if let Some(s) = stations.get(aid) {
            if let Some(st) = val_i64_strict(s.get("station")) {
                protected_stations.insert(st);
                if let Some(Some(u)) = item_plan.as_ref().and_then(|ip| ip.unit.get(aid)) {
                    unit_station.entry(u.clone()).or_insert(st);
                }
            }
            continue;
        }
        if let Some((&st, (mounted_aid, mounted_obj))) = mounted_by_station
            .iter()
            .find(|(_, (m_aid, m_obj))| is_physically_equivalent_mounted(aid, m_aid, m_obj))
        {
            let mounted_off = val_i64_strict(mounted_obj.get("offset_number"));
            equiv_mounted.insert(aid.clone(), (st, mounted_off, mounted_aid.clone()));
            protected_stations.insert(st);
            if let Some(Some(u)) = item_plan.as_ref().and_then(|ip| ip.unit.get(aid)) {
                unit_station.entry(u.clone()).or_insert(st);
            }
        }
    }
    let mut used_codes: BTreeSet<i64> = BTreeSet::new();
    let mut assigned: BTreeSet<String> = BTreeSet::new();
    let mut first_use: IndexMap<String, usize> = IndexMap::new();
    let mut last_use: IndexMap<String, usize> = IndexMap::new();
    for (idx, task) in ops_snapshot.iter().enumerate() {
        if let Some(tid) = task.get("tool_id").and_then(|v| v.as_str()) {
            first_use.entry(tid.to_string()).or_insert(idx);
            last_use.insert(tid.to_string(), idx);
        }
    }
    let inventory_owned: BTreeSet<String> = pool
        .and_then(|p| p.get("inventory_owned"))
        .and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .filter_map(|x| x.as_str().map(String::from))
                .collect()
        })
        .unwrap_or_default();

    let selected_tools: Vec<JsonMap<String, Value>> = planned
        .get("selected_tools")
        .and_then(|v| v.as_array())
        .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();

    let mut swaps: Vec<JsonMap<String, Value>> = Vec::new();
    let mut tool_code_by_aid: IndexMap<String, i64> = IndexMap::new();
    for selected in &selected_tools {
        let Some(aid) = selected.get("assembly_id").and_then(|v| v.as_str()) else {
            continue;
        };
        if !assigned.insert(aid.to_string()) {
            continue;
        }
        let Some(row) = rows.get(aid) else {
            continue;
        };
        let empty_sup = JsonMap::new();
        let supplied = stations.get(aid).unwrap_or(&empty_sup);
        let tasks: Vec<&JsonMap<String, Value>> = ops_snapshot
            .iter()
            .filter(|t| t.get("tool_id").and_then(|v| v.as_str()) == Some(aid))
            .collect();
        if tasks.is_empty() {
            continue;
        }
        let mut default_st = tasks[0]
            .get("tool_code")
            .and_then(|v| v.as_i64())
            .unwrap_or(1)
            % 100;
        let direct_station_val = supplied
            .get("station")
            .filter(|v| !v.is_null())
            .or_else(|| row.get("station").filter(|v| !v.is_null()))
            .or_else(|| row.get("turret_station").filter(|v| !v.is_null()))
            .cloned();
        let mut station_val = direct_station_val.clone();
        let mut offset_val = supplied
            .get("offset_number")
            .filter(|v| !v.is_null())
            .or_else(|| row.get("offset_number").filter(|v| !v.is_null()))
            .cloned();
        if station_val.is_none() {
            if let Some((st, off, _)) = equiv_mounted.get(aid) {
                station_val = Some(Value::from(*st));
                if offset_val.is_none() {
                    offset_val = off.map(Value::from);
                }
            }
        }
        let mut shared: Option<i64> = None;
        if let Some(ref ip) = item_plan {
            if station_val.is_none() {
                if let Some(&bs) = ip.built_station.get(aid) {
                    station_val = Some(Value::from(bs));
                }
            }
            if let Some(Some(u)) = ip.unit.get(aid) {
                if station_val.is_none() {
                    if let Some(&st) = ip.unit_built_station.get(u) {
                        if !protected_stations.contains(&st) {
                            station_val = Some(Value::from(st));
                            used.shift_remove(&st);
                        }
                    }
                }
                if let Some(&st) = unit_station.get(u) {
                    shared = Some(st);
                    if direct_station_val.is_none() {
                        station_val = Some(Value::from(st));
                    }
                }
            }
        }
        if shared.is_none() {
            if let Some((st, _, mounted_aid)) = equiv_mounted.get(aid) {
                if required_ids.contains(mounted_aid)
                    || used.get(st).is_some_and(|other| other != aid && required_ids.contains(other))
                {
                    shared = Some(*st);
                }
            }
        }
        let assumed = station_val.is_none() || offset_val.is_none();
        let source = if stations.contains_key(aid) {
            "d2o_turret"
        } else if spares.contains_key(aid) {
            "d2o_spare"
        } else if not_available.contains(aid) {
            "d2o_not_available"
        } else if (row.get("stocked").and_then(|v| v.as_bool()) == Some(false)
            && inventory_owned.contains(aid))
            || row.get("source").and_then(|v| v.as_str()) == Some("d2o_inventory")
        {
            "d2o_inventory"
        } else if row.get("stocked").and_then(|v| v.as_bool()) == Some(false) {
            "catalogue"
        } else {
            "engine_table"
        };
        let procurement = matches!(source, "catalogue" | "d2o_not_available");

        if station_val.is_none() && used.get(&default_st).is_some_and(|other| other != aid) {
            default_st = (1..=turret_stations)
                .find(|n| !used.contains_key(n))
                .unwrap_or(0);
            if default_st == 0 {
                // d2o#2360: Prefer an insert-only swap on a non-protected station that already
                // holds the same physical holder (breaking ties by matching insert_iso, then
                // lowest station) before displacing an unrelated holder.
                let req_insert_iso = insert_iso_of(aid, None);
                let holder_match = (1..=turret_stations)
                    .filter(|n| !protected_stations.contains(n))
                    .filter_map(|n| {
                        let (m_aid, m_obj) = mounted_by_station.get(&n)?;
                        if !shares_physical_holder(aid, m_aid, m_obj) {
                            return None;
                        }
                        let same_insert_iso = req_insert_iso.is_some()
                            && insert_iso_of(m_aid, Some(m_obj)) == req_insert_iso;
                        Some((if same_insert_iso { 0usize } else { 1usize }, n))
                    })
                    .min()
                    .map(|(_, n)| n);
                default_st = holder_match.unwrap_or_else(|| {
                    (1..=turret_stations)
                        .find(|n| !protected_stations.contains(n))
                        .unwrap_or(0)
                });
                if default_st != 0 {
                    used.shift_remove(&default_st);
                }
            }
        }

        let mut swap: Option<JsonMap<String, Value>> = None;
        if station_val.is_none() && default_st == 0 {
            let aid_first = *first_use.get(aid).unwrap_or(&0);
            let free: Vec<i64> = used
                .iter()
                .filter_map(|(&n, other)| {
                    if stations.contains_key(other) {
                        return None;
                    }
                    let &other_last = last_use.get(other)?;
                    if other_last >= aid_first {
                        return None;
                    }
                    if item_plan
                        .as_ref()
                        .is_some_and(|ip| ip.unit.get(other).and_then(|u| u.as_ref()).is_some())
                    {
                        return None;
                    }
                    Some(n)
                })
                .collect();
            if let Some(&best_n) = free
                .iter()
                .min_by_key(|&&n| (*last_use.get(&used[&n]).unwrap_or(&0), n))
            {
                default_st = best_n;
                let mut sw = JsonMap::new();
                sw.insert("station".to_string(), Value::from(best_n));
                sw.insert("out".to_string(), Value::String(used[&best_n].clone()));
                sw.insert("into".to_string(), Value::String(aid.to_string()));
                sw.insert("index".to_string(), Value::from(aid_first as i64));
                swap = Some(sw);
            }
        }

        let station_opt = match station_val {
            None => Some(default_st),
            Some(ref v) => val_i64_strict(Some(v)),
        };
        let mut offset_opt = match offset_val {
            None => station_opt,
            Some(ref v) => val_i64_strict(Some(v)),
        };
        if let (Some(_), Some(st), Some(off)) = (&swap, station_opt, offset_opt) {
            if used_codes.contains(&(st * 100 + off)) {
                offset_opt = Some(
                    ((turret_stations + 1)..100)
                        .find(|n| !used_codes.contains(&(st * 100 + n)))
                        .unwrap_or(0),
                );
            }
        }
        if let (Some(_), Some(st), Some(off)) = (shared, station_opt, offset_opt) {
            if used_codes.contains(&(st * 100 + off)) {
                offset_opt = Some(
                    ((turret_stations + 1)..100)
                        .find(|n| !used_codes.contains(&(st * 100 + n)))
                        .unwrap_or(0),
                );
            }
        }

        let (Some(station), Some(offset)) = (station_opt, offset_opt) else {
            _block(
                result,
                "invalid_request",
                Some("Tool station/offset is invalid or conflicts with another selected assembly."),
                &[],
                None,
                None,
                None,
            )?;
            return Ok(false);
        };
        let is_equiv_occupant = |other: &str| -> bool {
            equiv_mounted
                .get(aid)
                .is_some_and(|(st, _, m)| *st == station && m == other)
                || equiv_mounted
                    .get(other)
                    .is_some_and(|(st, _, m)| *st == station && m == aid)
        };
        let conflict = used.get(&station).is_some_and(|other| other != aid)
            && swap.is_none()
            && !item_plan
                .as_ref()
                .is_some_and(|ip| ip.shares_unit(&used[&station], aid))
            && !is_equiv_occupant(&used[&station]);
        if !(1..=turret_stations).contains(&station) || !(1..=99).contains(&offset) || conflict {
            _block(
                result,
                "invalid_request",
                Some("Tool station/offset is invalid or conflicts with another selected assembly."),
                &[],
                None,
                None,
                None,
            )?;
            return Ok(false);
        }

        used.insert(station, aid.to_string());
        used_codes.insert(station * 100 + offset);
        if let Some(sw) = swap {
            swaps.push(sw);
        }
        if let Some(ref ip) = item_plan {
            if let Some(Some(u)) = ip.unit.get(aid) {
                unit_station.entry(u.clone()).or_insert(station);
            }
        }
        protected_stations.insert(station);
        tool_code_by_aid.insert(aid.to_string(), station * 100 + offset);

        let nominal = nominal_tool_geometry(row);
        let basis = if nominal
            .get("cutting_polygon_zr_mm")
            .and_then(|v| v.as_array())
            .is_some_and(|a| !a.is_empty())
        {
            "iso_nominal"
        } else {
            "provisional"
        };
        let (tip_dir, tip_basis) = _tool_tip(row);
        let mut entry = JsonMap::new();
        entry.insert("tool_key".to_string(), Value::String(aid.to_string()));
        entry.insert("assembly_id".to_string(), Value::String(aid.to_string()));
        entry.insert(
            "station".to_string(),
            if procurement {
                Value::Null
            } else {
                Value::from(station)
            },
        );
        entry.insert(
            "suggested_free_station".to_string(),
            if procurement {
                Value::from(station)
            } else {
                Value::Null
            },
        );
        entry.insert("source".to_string(), Value::String(source.to_string()));
        entry.insert("offset_number".to_string(), Value::from(offset));
        entry.insert(
            "assignment_basis".to_string(),
            Value::String(if assumed { "provisional" } else { "supplied" }.to_string()),
        );
        entry.insert(
            "insert_iso".to_string(),
            row.get("insert_iso")
                .or_else(|| row.get("insert_code"))
                .cloned()
                .unwrap_or(Value::Null),
        );
        entry.insert(
            "holder_iso".to_string(),
            row.get("holder_iso")
                .or_else(|| row.get("holder_sku"))
                .cloned()
                .unwrap_or(Value::Null),
        );
        entry.insert(
            "nose_radius_mm".to_string(),
            nominal
                .get("nose_radius_mm")
                .filter(|v| !v.is_null())
                .or_else(|| row.get("nose_radius_mm"))
                .cloned()
                .unwrap_or(Value::Null),
        );
        entry.insert(
            "geometry_basis".to_string(),
            Value::String(basis.to_string()),
        );
        entry.insert(
            "holder_geometry_basis".to_string(),
            Value::String("provisional".to_string()),
        );
        entry.insert(
            "tip_direction".to_string(),
            tip_dir.map(Value::from).unwrap_or(Value::Null),
        );
        entry.insert(
            "tip_direction_basis".to_string(),
            tip_basis
                .map(|s| Value::String(s.to_string()))
                .unwrap_or(Value::Null),
        );
        entry.insert("reference_point".to_string(), Value::Null);
        for geom_key in [
            "role",
            "tool_kind",
            "drill_dia_mm",
            "actual_shank_mm",
            "shank_diameter_mm",
            "min_bore_mm",
            "countersink_angle_deg",
            "point_angle_deg",
            "pilot_length_mm",
            "max_depth_mm",
            "reach_mm",
        ] {
            if let Some(val) = row.get(geom_key).filter(|v| !v.is_null()) {
                entry.insert(geom_key.to_string(), val.clone());
            }
        }
        let tool_hand = nominal
            .get("holder")
            .and_then(|h| h.get("hand"))
            .and_then(Value::as_str)
            .filter(|h| matches!(*h, "R" | "L" | "N"))
            .or_else(|| match row.get("orientation").and_then(Value::as_str) {
                Some("right_hand") => Some("R"),
                Some("left_hand") => Some("L"),
                Some("neutral") => Some("N"),
                _ => None,
            });
        if let Some(h) = tool_hand {
            entry.insert("hand".to_string(), Value::String(h.to_string()));
        }

        if let (Some(ref ip), Some(ref inv)) = (&item_plan, &inventory) {
            if let Some(ip_items) = ip.items.get(aid) {
                for (k, v) in ip_items {
                    entry.insert(k.clone(), v.clone());
                }
            }
            if !register.is_empty() && !matches!(source, "catalogue" | "d2o_not_available") {
                let taken_aids: HashSet<String> = result
                    .get("tools")
                    .and_then(|v| v.as_array())
                    .map(|arr| {
                        arr.iter()
                            .filter_map(|t| {
                                t.as_object()
                                    .and_then(|o| o.get("assembly_id"))
                                    .and_then(|v| v.as_str())
                                    .map(String::from)
                            })
                            .collect()
                    })
                    .unwrap_or_default();
                let reg_aid = register_assembly(
                    aid,
                    ip,
                    &rows,
                    inv,
                    &register,
                    &supplied_merged,
                    &taken_aids,
                );
                entry.insert(
                    "assembly_id".to_string(),
                    reg_aid.map(Value::String).unwrap_or(Value::Null),
                );
            }
        }
        push_json_array_item(result, "tools", Value::Object(entry));

        let tools_now: Vec<JsonMap<String, Value>> = result
            .get("tools")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
            .unwrap_or_default();
        let summary = _tool_source_summary(&tools_now);
        if let Some(Value::Object(dq)) = result.get_mut("data_quality") {
            dq.insert(
                "tool_source".to_string(),
                summary.map(Value::String).unwrap_or(Value::Null),
            );
        }

        if source == "d2o_not_available" {
            if let Some(p) = pool {
                let item = _not_available_purchase(
                    aid,
                    row,
                    p,
                    "D2O marks this tool as not available. The selected operation needs it.",
                );
                push_json_array_item(result, "tools_to_procure", Value::Object(item));
            }
        } else if procurement {
            let tasks_owned: Vec<JsonMap<String, Value>> =
                tasks.iter().map(|t| (*t).clone()).collect();
            let made = _made_to_order(&tasks_owned, aid);
            let mut item = JsonMap::new();
            item.insert("tool".to_string(), Value::String(aid.to_string()));
            item.insert(
                "reason".to_string(),
                Value::String(_purchase_reason(
                    made.as_ref(),
                    "The selected operation needs this standard tool.",
                    Some(row),
                )),
            );
            item.insert(
                "spec".to_string(),
                Value::Object(_purchase_spec(row, made.as_ref())),
            );
            if pool.is_some() {
                item.insert("source".to_string(), Value::String("catalogue".to_string()));
            }
            push_json_array_item(result, "tools_to_procure", Value::Object(item));
            let has_warn = result
                .get("warnings")
                .and_then(|v| v.as_array())
                .is_some_and(|arr| {
                    arr.iter().any(|w| {
                        w.as_object()
                            .and_then(|o| o.get("code"))
                            .and_then(|c| c.as_str())
                            == Some("tool_procurement_required")
                    })
                });
            if !has_warn {
                let w = result_issue(
                    "tool_procurement_required",
                    "warning",
                    "The program needs the listed standard tools and reduction sleeves. Confirm their specifications before purchase.",
                    &[],
                    None,
                    None,
                    None,
                );
                push_json_array_item(result, "warnings", Value::Object(w));
            }
        }
    }

    // Write assigned tool_code values back to planned["operations"].
    if let Some(Value::Array(ops)) = planned.get_mut("operations") {
        for task_val in ops.iter_mut() {
            if let Some(task) = task_val.as_object_mut() {
                if let Some(tid) = task.get("tool_id").and_then(|v| v.as_str()) {
                    if let Some(&tc) = tool_code_by_aid.get(tid) {
                        task.insert("tool_code".to_string(), Value::from(tc));
                    }
                }
            }
        }
    }

    if !swaps.is_empty() {
        let Some(seconds) = station_change_seconds(machine) else {
            let vals = serde_json::json!({"station_change_count": swaps.len()});
            _block(
                result,
                "machine_profile_incomplete",
                Some("The machine profile has no value for: turret.insert_change_s. The job needs a tool change inside the program (more tools than turret stations). Record it in D2O Setup."),
                &[],
                Some("machine_profile_incomplete"),
                Some(&vals),
                None,
            )?;
            return Ok(false);
        };
        planned.insert(
            "station_swaps".to_string(),
            Value::Array(swaps.iter().cloned().map(Value::Object).collect()),
        );
        let mut sorted_swaps = swaps;
        sorted_swaps.sort_by_key(|s| s.get("index").and_then(|v| v.as_u64()).unwrap_or(0));
        let mut station_changes = Vec::new();
        for swap in &sorted_swaps {
            let idx = swap.get("index").and_then(|v| v.as_u64()).unwrap_or(0) as usize;
            if let Some(Value::Array(ops)) = planned.get_mut("operations") {
                if let Some(Value::Object(t)) = ops.get_mut(idx) {
                    t.insert("insert_change_before".to_string(), Value::Bool(true));
                }
            }
            let mut ch = JsonMap::new();
            ch.insert("after_op_id".to_string(), Value::String(format!("op{idx}")));
            ch.insert(
                "station".to_string(),
                swap.get("station").cloned().unwrap_or(Value::Null),
            );
            ch.insert(
                "tool_out".to_string(),
                swap.get("out").cloned().unwrap_or(Value::Null),
            );
            ch.insert(
                "tool_in".to_string(),
                swap.get("into").cloned().unwrap_or(Value::Null),
            );
            ch.insert("time_s".to_string(), Value::from(seconds));
            station_changes.push(Value::Object(ch));
        }
        result.insert("station_changes".to_string(), Value::Array(station_changes));
    }

    if let Some(ref ip) = item_plan {
        let tool_by_key: IndexMap<String, JsonMap<String, Value>> = result
            .get("tools")
            .and_then(|v| v.as_array())
            .map(|arr| {
                arr.iter()
                    .filter_map(|v| {
                        let o = v.as_object()?;
                        Some((o.get("tool_key")?.as_str()?.to_string(), o.clone()))
                    })
                    .collect()
            })
            .unwrap_or_default();
        let seconds = station_change_seconds(machine);
        if !ip.changes.is_empty() && seconds.is_none() {
            let vals = serde_json::json!({"insert_change_count": ip.changes.len()});
            _block(
                result,
                "machine_profile_incomplete",
                Some("The machine profile has no value for: turret.insert_change_s. The job needs an insert change inside the program (more tools than holders). Record it in D2O Setup."),
                &[],
                Some("machine_profile_incomplete"),
                Some(&vals),
                None,
            )?;
            return Ok(false);
        }
        let mut insert_changes = Vec::new();
        for change in &ip.changes {
            let after_idx = change
                .get("after_index")
                .and_then(|v| v.as_u64())
                .unwrap_or(0) as usize;
            if let Some(Value::Array(ops)) = planned.get_mut("operations") {
                if let Some(Value::Object(t)) = ops.get_mut(after_idx + 1) {
                    t.insert("insert_change_before".to_string(), Value::Bool(true));
                }
            }
            let in_aid = change.get("in").and_then(|v| v.as_str()).unwrap_or("");
            let out_aid = change.get("out").and_then(|v| v.as_str()).unwrap_or("");
            let st_val = tool_by_key
                .get(in_aid)
                .and_then(|t| t.get("station"))
                .cloned()
                .unwrap_or(Value::Null);
            let holder_item_id = change
                .get("unit")
                .and_then(|v| v.as_array())
                .and_then(|a| a.first())
                .cloned()
                .unwrap_or(Value::Null);
            let out_ins = ip
                .items
                .get(out_aid)
                .and_then(|m| m.get("insert_item_id"))
                .cloned()
                .unwrap_or(Value::Null);
            let in_ins = ip
                .items
                .get(in_aid)
                .and_then(|m| m.get("insert_item_id"))
                .cloned()
                .unwrap_or(Value::Null);
            let mut ic = JsonMap::new();
            ic.insert(
                "after_op_id".to_string(),
                Value::String(format!("op{}", after_idx + 1)),
            );
            ic.insert("station".to_string(), st_val);
            ic.insert("holder_item_id".to_string(), holder_item_id);
            ic.insert("insert_out_item_id".to_string(), out_ins);
            ic.insert("insert_in_item_id".to_string(), in_ins);
            ic.insert(
                "time_s".to_string(),
                seconds.map(Value::from).unwrap_or(Value::Null),
            );
            insert_changes.push(Value::Object(ic));
        }
        result.insert("insert_changes".to_string(), Value::Array(insert_changes));

        let missing: Vec<String> = ip
            .missing
            .iter()
            .filter(|(aid, _)| {
                !matches!(
                    tool_by_key
                        .get(aid)
                        .and_then(|t| t.get("source"))
                        .and_then(|v| v.as_str()),
                    Some("catalogue" | "d2o_not_available")
                )
            })
            .map(|(aid, kind)| format!("{aid} ({kind})"))
            .collect();
        if !missing.is_empty() {
            let base = warning_message("inventory_item_missing").unwrap_or("");
            let w = result_issue(
                "inventory_item_missing",
                "warning",
                &format!("{base} {}.", missing.join(", ")),
                &[],
                None,
                None,
                None,
            );
            push_json_array_item(result, "warnings", Value::Object(w));
        }
    }

    let tools_now: Vec<JsonMap<String, Value>> = result
        .get("tools")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();

    if !station_list.is_empty() {
        let missing: Vec<String> = tools_now
            .iter()
            .filter(|t| {
                matches!(
                    t.get("source").and_then(|v| v.as_str()),
                    Some("engine_table" | "d2o_spare")
                )
            })
            .filter_map(|t| t.get("tool_key").and_then(|v| v.as_str()).map(String::from))
            .collect();
        if !missing.is_empty() {
            let w = result_issue(
                "tool_not_in_d2o_turret",
                "warning",
                &format!(
                    "These tools are absent from the D2O turret: {}. Load these tools before the run.",
                    missing.join(", ")
                ),
                &[],
                None,
                None,
                None,
            );
            push_json_array_item(result, "warnings", Value::Object(w));
        }
    } else if request
        .get("machine")
        .is_some_and(|v| !v.is_null() && v.as_object().is_none_or(|m| !m.is_empty()))
    {
        let w = result_issue(
            "tooling_from_engine_table",
            "warning",
            "D2O sent no turret map. The tools come from the engine's TL-460 table. Confirm the turret before the run.",
            &[],
            None,
            None,
            None,
        );
        push_json_array_item(result, "warnings", Value::Object(w));
    }

    if let Some(Value::Object(dq)) = result.get_mut("data_quality") {
        dq.insert(
            "tool_geometry".to_string(),
            Value::String("provisional".to_string()),
        );
    }
    let w_holder = result_issue(
        "provisional_holder_geometry",
        "warning",
        "ISO fixes supported nominal insert footprints, not holder outlines, seat rake/tilt, reach or installed offsets; collision replay uses provisional holder geometry.",
        &[],
        None,
        None,
        None,
    );
    push_json_array_item(result, "warnings", Value::Object(w_holder));
    if tools_now
        .iter()
        .any(|t| t.get("assignment_basis").and_then(|v| v.as_str()) == Some("provisional"))
    {
        let w_prov = result_issue(
            "provisional_tool_assignment",
            "warning",
            "Default station/offset assignments are development assumptions; confirm the turret map before prove-out.",
            &[],
            None,
            None,
            None,
        );
        push_json_array_item(result, "warnings", Value::Object(w_prov));
    }

    let ops_final: Vec<JsonMap<String, Value>> = planned
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let mut gaps: IndexMap<String, Vec<String>> = IndexMap::new();
    for task in &ops_final {
        let Some(tid) = task.get("tool_id").and_then(|v| v.as_str()) else {
            continue;
        };
        let empty = JsonMap::new();
        let row = rows.get(tid).unwrap_or(&empty);
        let role = row.get("role").and_then(|v| v.as_str()).unwrap_or("");
        if GROOVE_ROLES.contains(&role) && val_f64(row.get("nose_radius_mm")).is_none() {
            let ids = gaps.entry(tid.to_string()).or_default();
            if let Some(fid) = task.get("feature_id").and_then(|v| v.as_str()) {
                if !fid.is_empty() && !ids.iter().any(|s| s == fid) {
                    ids.push(fid.to_string());
                }
            }
            if let Some(cov) = task.get("covered_feature_ids").and_then(|v| v.as_array()) {
                for c in cov {
                    if let Some(fid) = c.as_str() {
                        if !fid.is_empty() && !ids.iter().any(|s| s == fid) {
                            ids.push(fid.to_string());
                        }
                    }
                }
            }
        }
    }
    if !gaps.is_empty() {
        let names: IndexMap<String, String> = tools_now
            .iter()
            .filter_map(|t| {
                Some((
                    t.get("assembly_id")?.as_str()?.to_string(),
                    t.get("tool_key")?.as_str()?.to_string(),
                ))
            })
            .collect();
        let mut missing_list: Vec<JsonMap<String, Value>> = Vec::new();
        for aid in gaps.keys() {
            let mut m = JsonMap::new();
            m.insert(
                "tool_key".to_string(),
                Value::String(names.get(aid).cloned().unwrap_or_else(|| aid.clone())),
            );
            m.insert(
                "insert_code".to_string(),
                rows.get(aid)
                    .and_then(|r| r.get("insert_code"))
                    .cloned()
                    .unwrap_or(Value::Null),
            );
            m.insert(
                "key".to_string(),
                Value::String("nose_radius_mm".to_string()),
            );
            missing_list.push(m);
        }
        let desc = missing_list
            .iter()
            .map(|m| {
                let tk = m.get("tool_key").and_then(|v| v.as_str()).unwrap_or("");
                let ic = m
                    .get("insert_code")
                    .and_then(|v| v.as_str())
                    .filter(|s| !s.is_empty())
                    .unwrap_or("no insert code");
                format!("{tk} ({ic}) nose_radius_mm")
            })
            .collect::<Vec<_>>()
            .join(", ");
        let fids: Vec<Value> = gaps
            .values()
            .flat_map(|v| v.iter().map(|s| Value::String(s.clone())))
            .collect();
        let base = warning_message("tool_corner_radius_missing").unwrap_or("");
        let mut w = result_issue(
            "tool_corner_radius_missing",
            "warning",
            &format!("{base} {desc}."),
            &fids,
            None,
            None,
            None,
        );
        w.insert(
            "missing_tool_data".to_string(),
            Value::Array(missing_list.into_iter().map(Value::Object).collect()),
        );
        push_json_array_item(result, "warnings", Value::Object(w));
    }

    if ops_final.iter().any(|t| {
        t.get("strategy").and_then(|v| v.as_str()) == Some("profile")
            && t.get("tool_id")
                .and_then(|v| v.as_str())
                .and_then(|aid| rows.get(aid))
                .and_then(|r| r.get("role"))
                .and_then(|v| v.as_str())
                == Some("partoff")
    }) {
        let w = result_issue(
            "provisional_blade_finishing",
            "warning",
            "Sharp boundaries are finished with the provisional flat parting-blade footprint; ISO nose-rounded inserts are restricted to conservative OD roughing. Blade geometry and contour cutting suitability require shop prove-out.",
            &[],
            None,
            None,
            None,
        );
        push_json_array_item(result, "warnings", Value::Object(w));
    }
    Ok(true)
}

// py: lathe_cam/v1_engine.py::_compare_posted_cutting @ 1d73eeb85afa
pub fn _compare_posted_cutting(
    source: &MotionStream,
    posted: &MotionStream,
    spindle: Option<&JsonMap<String, Value>>,
) -> ScResult<JsonMap<String, Value>> {
    let cuts = |stream: &MotionStream| -> ScResult<MotionStream> {
        let events: Vec<MotionEvent> = stream
            .events
            .iter()
            .filter(|e| {
                matches!(
                    e.kind.as_str(),
                    "linear"
                        | "arc_cw"
                        | "arc_ccw"
                        | "synchronized"
                        | "synchronized_linear"
                        | "dwell"
                )
            })
            .map(|e| {
                let mut ne = e.clone();
                ne.spindle_rpm = Some(1.0);
                ne
            })
            .collect();
        let mut out = stream.clone();
        out.events = events;
        out.content_sha256 = String::new();
        out.seal()?;
        Ok(out)
    };

    let reverse_tools: BTreeSet<String> = source
        .events
        .iter()
        .filter(|e| {
            e.synchronization.is_some()
                && e.parameters
                    .get("spindle_direction")
                    .and_then(|d| d.value.as_i64())
                    == Some(1)
        })
        .filter_map(|e| e.tool_id.clone())
        .collect();

    let expected_dir: i64 = if spindle
        .and_then(|s| s.get("direction"))
        .and_then(|v| v.as_str())
        == Some("M04")
    {
        1
    } else {
        -1
    };

    let fail_with = |code: &str| -> JsonMap<String, Value> {
        let mut m = JsonMap::new();
        m.insert("ok".to_string(), Value::Bool(false));
        m.insert("issues".to_string(), serde_json::json!([{"code": code}]));
        m
    };

    for e in &posted.events {
        let is_rev = e
            .tool_id
            .as_deref()
            .is_some_and(|t| reverse_tools.contains(t));
        if e.kind == "spindle_start"
            && e.parameters.get("direction").and_then(|d| d.value.as_i64()) != Some(expected_dir)
            && !is_rev
        {
            return Ok(fail_with("nc_spindle_direction_differs"));
        }
        if e.start.is_some() && e.kind != "rapid" {
            let sd = e
                .parameters
                .get("spindle_direction")
                .and_then(|d| d.value.as_i64());
            if sd.is_none() || (sd != Some(expected_dir) && !is_rev) {
                return Ok(fail_with("nc_spindle_direction_differs"));
            }
        }
    }

    if let Some(sp) = spindle {
        let mode = sp.get("mode").and_then(|v| v.as_str()).unwrap_or("");
        for event in &posted.events {
            if event.start.is_none() || event.kind == "rapid" {
                continue;
            }
            if mode == "css" {
                let exp_vc = val_f64(sp.get("vc_m_min")).unwrap_or(0.0);
                let exp_max = val_f64(sp.get("max_rpm")).unwrap_or(0.0).floor();
                let sm = event
                    .parameters
                    .get("spindle_mode")
                    .and_then(|d| d.value.as_str());
                let vc = event
                    .parameters
                    .get("vc_m_min")
                    .and_then(|d| d.value.as_f64());
                let mr = event
                    .parameters
                    .get("max_rpm")
                    .and_then(|d| d.value.as_f64());
                if sm != Some("css")
                    || vc.is_none_or(|v| (v - exp_vc).abs() > 1e-7)
                    || mr.is_none_or(|v| (v - exp_max).abs() > 1e-7)
                {
                    return Ok(fail_with("nc_spindle_setting_differs"));
                }
            } else {
                let exp_rpm = val_f64(sp.get("rpm")).unwrap_or(0.0);
                if event.parameters.get("spindle_mode").is_some()
                    || event.spindle_rpm.is_none_or(|r| (r - exp_rpm).abs() > 1e-7)
                {
                    return Ok(fail_with("nc_spindle_setting_differs"));
                }
            }
        }
    }
    compare_execution(&cuts(source)?, &cuts(posted)?, 1e-7)
}

// py: lathe_cam/v1_engine.py::_move_length @ e36b116f4cf3
pub fn _move_length(e: &MotionEvent) -> ScResult<f64> {
    let (Some(start), Some(end)) = (e.start.as_ref(), e.end.as_ref()) else {
        return Ok(0.0);
    };
    if matches!(e.kind.as_str(), "arc_cw" | "arc_ccw") {
        let (_, radius, _, sweep) = arc_geometry(e)?;
        return Ok(radius * sweep.abs());
    }
    let sum_sq: f64 = start
        .linear_mm
        .iter()
        .map(|(k, &v0)| {
            let a0 = v0.unwrap_or(0.0);
            let a1 = end.linear_mm.get(k).copied().flatten().unwrap_or(a0);
            (a1 - a0).powi(2)
        })
        .sum();
    Ok(sum_sq.sqrt())
}

// py: lathe_cam/v1_engine.py::_motion_time @ f9c8d5120204
pub fn _motion_time(
    stream: &MotionStream,
    rapid_rate: f64,
    css: Option<(f64, f64)>,
    mut times: Option<&mut Vec<(usize, f64)>>,
) -> ScResult<(f64, f64)> {
    if stream.events.iter().any(|e| e.synchronization.is_some()) {
        let timing = execution_time(stream, rapid_rate)?;
        let cutting_s = val_f64(timing.get("cutting_s")).unwrap_or(0.0)
            + val_f64(timing.get("dwell_s")).unwrap_or(0.0);
        let rapid_s = val_f64(timing.get("rapid_s")).unwrap_or(0.0);
        if let Some(ts_out) = times.as_deref_mut() {
            let mut lengths = Vec::with_capacity(stream.events.len());
            let mut tot_rapid = 0.0_f64;
            let mut tot_cut = 0.0_f64;
            for (i, e) in stream.events.iter().enumerate() {
                let rap = e.kind == "rapid";
                let len = _move_length(e)?;
                if rap {
                    tot_rapid += len;
                } else {
                    tot_cut += len;
                }
                lengths.push((i, rap, len));
            }
            for (i, rap, len) in lengths {
                let (tot, bud) = if rap {
                    (tot_rapid, rapid_s)
                } else {
                    (tot_cut, cutting_s)
                };
                if tot > 0.0 && len > 0.0 {
                    ts_out.push((i, bud * len / tot));
                }
            }
        }
        return Ok((cutting_s, rapid_s));
    }

    let mut cutting = 0.0_f64;
    let mut rapid = 0.0_f64;
    for (index, e) in stream.events.iter().enumerate() {
        if let Some(ts_out) = times.as_deref_mut() {
            ts_out.push((index, -(cutting + rapid)));
        }
        if e.kind == "dwell" {
            let sec = e
                .parameters
                .get("seconds")
                .and_then(|d| d.value.as_f64())
                .unwrap_or(0.0);
            cutting += sec;
            continue;
        }
        let (Some(start), Some(end)) = (e.start.as_ref(), e.end.as_ref()) else {
            continue;
        };
        let mut length = start
            .linear_mm
            .iter()
            .map(|(k, &v0)| {
                let a0 = v0.unwrap_or(0.0);
                let a1 = end.linear_mm.get(k).copied().flatten().unwrap_or(a0);
                (a1 - a0).powi(2)
            })
            .sum::<f64>()
            .sqrt();
        let mut arc = None;
        if matches!(e.kind.as_str(), "arc_cw" | "arc_ccw") {
            let a = arc_geometry(e)?;
            length = a.1 * a.3.abs();
            arc = Some(a);
        }
        if e.kind == "rapid" {
            rapid += 60.0 * length / rapid_rate;
        } else {
            let mode_decl = e.parameters.get("spindle_mode");
            let css_mode = mode_decl.and_then(|d| d.value.as_str()) == Some("css");
            let feed = &e.feed;
            let feed_val = feed
                .value
                .ok_or_else(|| ScError::ValueError("unresolved replay feed rate".to_string()))?;
            if feed.mode == "per_revolution" && (css_mode || (mode_decl.is_none() && css.is_some()))
            {
                let (vc_opt, clamp_opt) = if css_mode {
                    (
                        e.parameters.get("vc_m_min").and_then(|d| d.value.as_f64()),
                        e.parameters.get("max_rpm").and_then(|d| d.value.as_f64()),
                    )
                } else {
                    let (vc_v, cl_v) = css.unwrap();
                    (Some(vc_v), Some(cl_v))
                };
                let (Some(vc_val), Some(clamp_val)) = (vc_opt, clamp_opt) else {
                    return Err(ScError::ValueError(
                        "unresolved CSS replay feed rate".to_string(),
                    ));
                };
                if !finite(&Value::from(vc_val))
                    || vc_val <= 0.0
                    || !finite(&Value::from(clamp_val))
                    || clamp_val <= 0.0
                    || !finite(&Value::from(feed_val))
                    || feed_val <= 0.0
                {
                    return Err(ScError::ValueError(
                        "unresolved CSS replay feed rate".to_string(),
                    ));
                }
                let r0 = start.linear_mm.get("R").copied().flatten().unwrap_or(0.0);
                let r1 = end.linear_mm.get("R").copied().flatten().unwrap_or(0.0);
                let scale = 2.0 * std::f64::consts::PI / (1000.0 * vc_val);
                let floor = 1.0 / clamp_val;
                let clamp_radius = floor / scale;
                if let Some((center, radius, start_ang, sweep)) = arc {
                    let mut angles = Vec::new();
                    let fraction = (clamp_radius - center.1) / radius;
                    if (-1.0..=1.0).contains(&fraction) {
                        let crossing = fraction.asin();
                        angles.push(crossing);
                        angles.push(std::f64::consts::PI - crossing);
                    }
                    let splits = angle_splits(start_ang, sweep, &angles)?;
                    let mut average = 0.0_f64;
                    for w in splits.windows(2) {
                        let (a, b) = (w[0], w[1]);
                        let theta = start_ang + sweep * (a + b) / 2.0;
                        if center.1 + radius * theta.sin() > clamp_radius {
                            average += scale
                                * (center.1 * (b - a)
                                    + radius
                                        * ((start_ang + sweep * a).cos()
                                            - (start_ang + sweep * b).cos())
                                        / sweep);
                        } else {
                            average += floor * (b - a);
                        }
                    }
                    cutting += 60.0 * length * average / feed_val;
                    continue;
                }
                let mut splits = vec![0.0_f64, 1.0_f64];
                if r1 != r0 {
                    for radius in [-clamp_radius, clamp_radius] {
                        let frac = (radius - r0) / (r1 - r0);
                        if 0.0 < frac && frac < 1.0 {
                            splits.push(frac);
                        }
                    }
                }
                splits.sort_by(|a, b| a.total_cmp(b));
                let inverse_rpm = |frac: f64| floor.max(scale * (r0 + (r1 - r0) * frac).abs());
                let average: f64 = splits
                    .windows(2)
                    .map(|w| (w[1] - w[0]) * (inverse_rpm(w[0]) + inverse_rpm(w[1])) / 2.0)
                    .sum();
                cutting += 60.0 * length * average / feed_val;
                continue;
            }
            let rate = if feed.mode == "per_revolution" {
                feed_val * e.spindle_rpm.unwrap_or(0.0)
            } else {
                feed_val
            };
            if rate <= 0.0 || !rate.is_finite() {
                return Err(ScError::ValueError(
                    "unresolved replay feed rate".to_string(),
                ));
            }
            cutting += 60.0 * length / rate;
        }
    }
    if let Some(ts_out) = times {
        let mut marks: Vec<f64> = ts_out.iter().map(|&(_, t)| t).collect();
        marks.push(-(cutting + rapid));
        for k in 0..ts_out.len() {
            ts_out[k].1 = marks[k] - marks[k + 1];
        }
    }
    Ok((cutting, rapid))
}

// py: lathe_cam/v1_engine.py::_home_rapid_mm @ e505971b7e17
pub fn _home_rapid_mm(
    motions: &[PlannedMotion],
    planned: &JsonMap<String, Value>,
    home: &IndexMap<String, f64>,
) -> f64 {
    let ops: Vec<JsonMap<String, Value>> = planned
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let home_r = home.get("R").copied().unwrap_or(0.0);
    let home_z = home.get("Z").copied().unwrap_or(0.0);
    let mut distance = 0.0_f64;
    let mut pos_r = home_r;
    let mut pos_z = home_z;
    let mut active: Option<(String, Option<String>)> = None;
    for motion in motions {
        let Some(task) = ops.get(motion.task_index) else {
            continue;
        };
        let start = motion
            .stream
            .initial_position
            .as_ref()
            .map(|p| &p.linear_mm);
        let start_r = start
            .and_then(|m| m.get("R").copied().flatten())
            .unwrap_or(0.0);
        let start_z = start
            .and_then(|m| m.get("Z").copied().flatten())
            .unwrap_or(0.0);
        let tid = task
            .get("tool_id")
            .and_then(|v| v.as_str())
            .unwrap_or("")
            .to_string();
        let sid = task
            .get("setup_id")
            .and_then(|v| v.as_str())
            .map(String::from);
        let meas_stop = task
            .get("measurement_stop_before")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let ts_stop = task
            .get("tailstock_before")
            .is_some_and(|v| !v.is_null() && v != &Value::Bool(false));
        if active
            .as_ref()
            .is_none_or(|(at, asid)| at != &tid || asid != &sid)
            || meas_stop
            || ts_stop
        {
            distance += (home_r - pos_r).abs() + (home_z - pos_z).abs();
            distance += (home_z - start_z).abs() + (home_r - start_r).abs();
        }
        active = Some((tid, sid));
        let end = motion
            .stream
            .events
            .iter()
            .rev()
            .find_map(|e| e.end.as_ref())
            .or(motion.stream.initial_position.as_ref());
        pos_r = end
            .and_then(|p| p.linear_mm.get("R").copied().flatten())
            .unwrap_or(0.0);
        pos_z = end
            .and_then(|p| p.linear_mm.get("Z").copied().flatten())
            .unwrap_or(0.0);
    }
    distance + (home_r - pos_r).abs() + (home_z - pos_z).abs()
}

// py: lathe_cam/v1_engine.py::_setup_sheet @ cdd3d03495e2
pub fn _setup_sheet(
    result: &JsonMap<String, Value>,
    setup: &JsonMap<String, Value>,
) -> JsonMap<String, Value> {
    let setup_id = setup.get("setup_id").and_then(|v| v.as_str());
    let operations: Vec<JsonMap<String, Value>> = result
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .filter_map(|v| v.as_object().cloned())
                .filter(|op| op.get("setup_id").and_then(|s| s.as_str()) == setup_id)
                .collect()
        })
        .unwrap_or_default();
    let keys: BTreeSet<String> = operations
        .iter()
        .filter_map(|op| {
            op.get("tool_key")
                .and_then(|v| v.as_str())
                .map(String::from)
        })
        .collect();
    let programs: Vec<Value> = result
        .get("programs")
        .and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .filter(|p| {
                    p.as_object()
                        .and_then(|o| o.get("setup_id"))
                        .and_then(|s| s.as_str())
                        == setup_id
                })
                .cloned()
                .collect()
        })
        .unwrap_or_default();
    let tools: Vec<Value> = result
        .get("tools")
        .and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .filter(|t| {
                    t.as_object()
                        .and_then(|o| o.get("tool_key"))
                        .and_then(|k| k.as_str())
                        .is_some_and(|k| keys.contains(k))
                })
                .cloned()
                .collect()
        })
        .unwrap_or_default();
    let mut out = JsonMap::new();
    out.insert(
        "schema_version".to_string(),
        result.get("schema_version").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "step_sha256".to_string(),
        result.get("step_sha256").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "request_sha256".to_string(),
        result.get("request_sha256").cloned().unwrap_or(Value::Null),
    );
    out.insert("setup".to_string(), Value::Object(setup.clone()));
    out.insert(
        "stock".to_string(),
        setup
            .get("stock")
            .filter(|v| !v.is_null())
            .or_else(|| result.get("stock"))
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert(
        "operations".to_string(),
        Value::Array(operations.into_iter().map(Value::Object).collect()),
    );
    out.insert("programs".to_string(), Value::Array(programs));
    out.insert("tools".to_string(), Value::Array(tools));
    out
}

// py: lathe_cam/v1_engine.py::_positive_number @ ad5d75a7d6d6
pub fn _positive_number(value: Option<&Value>) -> bool {
    val_f64(value).is_some_and(|v| v.is_finite() && v > 0.0)
}

// py: lathe_cam/v1_engine.py::_apply_quote_turret @ 388a82f99a7d
pub fn _apply_quote_turret(
    machine: &mut JsonMap<String, Value>,
    supplied: Option<&JsonMap<String, Value>>,
    quoted: Option<&Value>,
) -> ScResult<()> {
    let Some(quoted_val) = quoted else {
        return Ok(());
    };
    if quoted_val.is_null() {
        return Ok(());
    }
    let Some(quoted_obj) = quoted_val.as_object() else {
        return Err(ScError::ValueError(
            "options.turret must be an object.".to_string(),
        ));
    };
    let sent = supplied
        .and_then(|s| s.get("turret"))
        .and_then(|v| v.as_object());
    let turret_val = machine
        .entry("turret".to_string())
        .or_insert_with(|| Value::Object(JsonMap::new()));
    let Value::Object(turret) = turret_val else {
        return Ok(());
    };
    for &key in QUOTE_TURRET_KEYS {
        let Some(value) = quoted_obj.get(key) else {
            continue;
        };
        if value.is_null() || sent.and_then(|s| s.get(key)).is_some_and(|v| !v.is_null()) {
            continue;
        }
        if key == "stations" {
            let st = val_i64_strict(Some(value));
            if st.is_none_or(|n| !(1..=99).contains(&n)) {
                return Err(ScError::ValueError(
                    "options.turret.stations must be an integer from 1 to 99.".to_string(),
                ));
            }
        } else if key == "external_shank_mm" {
            let ok = value
                .as_array()
                .is_some_and(|a| a.len() == 2 && a.iter().all(|v| _positive_number(Some(v))));
            if !ok {
                return Err(ScError::ValueError(
                    "options.turret.external_shank_mm must be [width, height] in mm, both positive."
                        .to_string(),
                ));
            }
        } else if key == "tool_side" {
            _check_tool_side(value, "options.turret.tool_side")?;
        } else if !_positive_number(Some(value)) {
            return Err(ScError::ValueError(format!(
                "options.turret.{key} must be a positive number."
            )));
        }
        turret.insert(key.to_string(), value.clone());
    }
    Ok(())
}

// py: lathe_cam/v1_engine.py::_apply_machine_layout @ b966ef6edb23
pub fn _apply_machine_layout(
    machine: &mut JsonMap<String, Value>,
    supplied: Option<&JsonMap<String, Value>>,
    options: &JsonMap<String, Value>,
    result: Option<&mut JsonMap<String, Value>>,
) -> ScResult<()> {
    let prod_layout = supplied.and_then(|s| s.get("layout"));
    let quote_layout = options.get("layout");
    let Some(layout) = ml::merge(prod_layout, quote_layout)? else {
        return Ok(());
    };
    let resolved = ml::resolve(&layout)?;
    let side = ml::tool_side(&resolved);
    let sent = machine
        .get("turret")
        .and_then(|v| v.as_object())
        .and_then(|t| t.get("tool_side"))
        .and_then(|v| v.as_str());
    if let Some(sent_str) = sent {
        if sent_str != side {
            let turret_pos = resolved
                .get("values")
                .and_then(|v| v.as_object())
                .and_then(|v| v.get("turret_position"))
                .and_then(|v| v.as_str())
                .unwrap_or("");
            return Err(ScError::ValueError(format!(
                "machine.turret.tool_side {sent_str} does not agree with the {turret_pos} turret of the machine layout ({side})."
            )));
        }
    }
    let turret = machine
        .entry("turret".to_string())
        .or_insert_with(|| Value::Object(JsonMap::new()));
    if let Value::Object(t) = turret {
        t.insert("tool_side".to_string(), Value::String(side.to_string()));
    }
    machine.insert("layout".to_string(), Value::Object(resolved.clone()));
    if let Some(res) = result {
        if let Some(Value::Object(dq)) = res.get_mut("data_quality") {
            dq.insert("machine_layout".to_string(), Value::Object(resolved));
        }
    }
    Ok(())
}

// py: lathe_cam/v1_engine.py::_layout_code @ 4c098df8ed92
pub fn _layout_code(machine: &JsonMap<String, Value>) -> String {
    machine
        .get("layout")
        .and_then(|v| v.as_object())
        .and_then(|l| l.get("values"))
        .and_then(|v| v.as_object())
        .and_then(|vals| vals.get("turning_spindle_direction"))
        .and_then(|v| v.as_str())
        .unwrap_or("M03")
        .to_string()
}

// py: lathe_cam/v1_engine.py::_check_tool_side @ 5893e62d61eb
pub fn _check_tool_side(value: &Value, name: &str) -> ScResult<()> {
    let ok = value.as_str().is_some_and(|s| TOOL_SIDES.contains(&s));
    if !ok {
        return Err(ScError::ValueError(format!(
            "{name} must be x_positive or x_negative."
        )));
    }
    Ok(())
}

// py: lathe_cam/v1_engine.py::station_change_seconds @ 0c720d2f5f68
pub fn station_change_seconds(machine: &JsonMap<String, Value>) -> Option<f64> {
    let val = machine
        .get("turret")
        .and_then(|v| v.as_object())
        .and_then(|t| t.get("insert_change_s"));
    if _positive_number(val) {
        val_f64(val)
    } else {
        None
    }
}

// py: lathe_cam/v1_engine.py::_tool_source_summary @ ee4ed05c3e67
pub fn _tool_source_summary(tools: &[JsonMap<String, Value>]) -> Option<String> {
    let sources: BTreeSet<&str> = tools
        .iter()
        .filter_map(|t| t.get("source").and_then(|v| v.as_str()))
        .collect();
    if sources.is_empty() {
        return None;
    }
    let summary = if sources
        .iter()
        .all(|s| matches!(*s, "d2o_turret" | "d2o_spare"))
    {
        "d2o_turret"
    } else if sources.len() == 1 && sources.contains("engine_table") {
        "engine_table"
    } else if sources.len() == 1 && sources.contains("catalogue") {
        "catalogue_only"
    } else {
        "mixed"
    };
    Some(summary.to_string())
}

// py: lathe_cam/v1_engine.py::_tool_change_seconds @ 64c4057844b6
pub fn _tool_change_seconds(result: &JsonMap<String, Value>) -> f64 {
    let ops = result
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|a| a.as_slice())
        .unwrap_or(&[]);
    let tool_changes = ops
        .windows(2)
        .filter(|w| {
            let a = w[0].as_object().and_then(|o| o.get("tool_key"));
            let b = w[1].as_object().and_then(|o| o.get("tool_key"));
            a != b
        })
        .count();
    let extra: f64 = ["insert_changes", "station_changes"]
        .iter()
        .flat_map(|key| {
            result
                .get(*key)
                .and_then(|v| v.as_array())
                .into_iter()
                .flatten()
        })
        .filter_map(|v| val_f64(v.as_object().and_then(|o| o.get("time_s"))))
        .sum();
    6.0 * (tool_changes as f64) + extra
}

// py: lathe_cam/v1_engine.py::_plan_only_run @ 7c61513e3b63
pub fn _plan_only_run(
    geometry: &StepGeometry,
    common_request: &JsonMap<String, Value>,
    planning_geometry: Option<&StepGeometry>,
) -> ScResult<JsonMap<String, Value>> {
    run_common_pipeline(
        geometry,
        common_request,
        false,
        None,
        true,
        planning_geometry,
    )
}

// py: lathe_cam/v1_engine.py::_provisional_result @ b6199eb297b0
#[allow(clippy::too_many_arguments)]
pub fn _provisional_result(
    result: &JsonMap<String, Value>,
    geometry: &StepGeometry,
    common_request: &JsonMap<String, Value>,
    planned: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    home: &IndexMap<String, f64>,
    planning_geometry: Option<&StepGeometry>,
    tailstock_stop_s: f64,
    planned_run: Option<&JsonMap<String, Value>>,
    mut event_times: Option<&mut IndexMap<usize, Vec<(usize, f64)>>>,
) -> ScResult<Option<JsonMap<String, Value>>> {
    let owned_run;
    let run = match planned_run {
        Some(r) => r,
        None => {
            owned_run = _plan_only_run(geometry, common_request, planning_geometry)?;
            &owned_run
        }
    };
    let motions = extract_planned_motions(run);
    let result_ops: Vec<JsonMap<String, Value>> = result
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let has_issues = run
        .get("issues")
        .and_then(|v| v.as_array())
        .is_some_and(|a| !a.is_empty());
    let expected_indices: Vec<usize> = (0..result_ops.len()).collect();
    let motion_indices: Vec<usize> = motions.iter().map(|m| m.task_index).collect();
    if has_issues || motion_indices != expected_indices {
        return Ok(None);
    }

    let rapid_rate = val_f64(
        machine
            .get("playback")
            .and_then(|v| v.as_object())
            .and_then(|p| p.get("rapid_mm_min")),
    )
    .filter(|&v| v != 0.0)
    .unwrap_or(5000.0);
    let res_val = run
        .get("manufacturing_job")
        .and_then(|v| v.as_object())
        .and_then(|j| j.get("resources"))
        .ok_or_else(|| ScError::ValueError("manufacturing_job.resources missing".to_string()))?;
    let resources = ManufacturingResources::from_dict(res_val)?;
    let tools: IndexMap<String, ToolContract> = resources
        .tools
        .into_iter()
        .map(|t| (t.tool_id.clone(), t))
        .collect();
    let max_rpm = machine_spindle_max_rpm(machine)?;
    let common_ops: Vec<JsonMap<String, Value>> = common_request
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let planned_ops: Vec<JsonMap<String, Value>> = planned
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();

    let mut cutting_s = 0.0_f64;
    let mut rapid_s = 0.0_f64;
    let mut inspection_s = 0.0_f64;
    let mut quill_s = 0.0_f64;
    let mut operations = Vec::with_capacity(motions.len());

    for motion in &motions {
        let idx = motion.task_index;
        let task = &common_ops[idx];
        let strategy = task.get("strategy").and_then(|v| v.as_str()).unwrap_or("");
        let css = if !matches!(
            strategy,
            "drilling" | "pilot_drilling" | "g76" | "form_knurl" | "tapping"
        ) {
            let cutting_obj = task.get("cutting").and_then(|v| v.as_object());
            let t_max_rpm = val_f64(cutting_obj.and_then(|c| c.get("max_rpm"))).unwrap_or(max_rpm);
            let mut sp = JsonMap::new();
            sp.insert("max_rpm".to_string(), Value::from(max_rpm.min(t_max_rpm)));
            let tid = task.get("tool_id").and_then(|v| v.as_str()).unwrap_or("");
            let clamp = effective_spindle_max_rpm(machine, Some(&sp), tools.get(tid))? as f64;
            let vc = val_f64(cutting_obj.and_then(|c| c.get("vc_m_min"))).unwrap_or(0.0);
            Some((vc, clamp))
        } else {
            None
        };
        let mut times_vec = Vec::new();
        let (c, r) = _motion_time(
            &motion.stream,
            rapid_rate,
            css,
            if event_times.is_some() {
                Some(&mut times_vec)
            } else {
                None
            },
        )?;
        if let Some(et) = event_times.as_deref_mut() {
            et.insert(idx, times_vec);
        }
        let p_op = &planned_ops[idx];
        let mut stop_s = if p_op
            .get("measurement_stop_before")
            .and_then(|v| v.as_bool())
            .unwrap_or(false)
        {
            MEASUREMENT_STOP_S
        } else {
            0.0
        };
        if p_op
            .get("tailstock_before")
            .is_some_and(|v| !v.is_null() && v != &Value::Bool(false))
        {
            stop_s += tailstock_stop_s;
            quill_s += tailstock_stop_s;
        }
        cutting_s += c;
        rapid_s += r;
        inspection_s += stop_s;
        let op = &result_ops[idx];
        let mut op_row = JsonMap::new();
        op_row.insert(
            "op_id".to_string(),
            op.get("op_id").cloned().unwrap_or(Value::Null),
        );
        op_row.insert(
            "kind".to_string(),
            op.get("kind").cloned().unwrap_or(Value::Null),
        );
        op_row.insert(
            "tool_key".to_string(),
            op.get("tool_key").cloned().unwrap_or(Value::Null),
        );
        op_row.insert(
            "cycle_time_s".to_string(),
            Value::from(py_round(c + r + stop_s, 6)),
        );
        operations.push(Value::Object(op_row));
    }

    rapid_s += 60.0 * _home_rapid_mm(&motions, planned, home) / rapid_rate;
    let tool_change_s = _tool_change_seconds(result);
    let total = cutting_s + rapid_s + inspection_s + tool_change_s;
    let tool_count = result
        .get("tools")
        .and_then(|v| v.as_array())
        .map(|a| a.len())
        .unwrap_or(0);

    let mut cycle_time = JsonMap::new();
    cycle_time.insert("cutting_s".to_string(), Value::from(py_round(cutting_s, 6)));
    cycle_time.insert("rapid_s".to_string(), Value::from(py_round(rapid_s, 6)));
    cycle_time.insert("tool_change_s".to_string(), Value::from(tool_change_s));
    cycle_time.insert(
        "inspection_s".to_string(),
        Value::from(py_round(inspection_s - quill_s, 6)),
    );
    cycle_time.insert("total_s".to_string(), Value::from(py_round(total, 6)));
    cycle_time.insert(
        "per_setup_s".to_string(),
        serde_json::json!({"turning": py_round(total, 6)}),
    );
    cycle_time.insert(
        "setup_estimate_min".to_string(),
        Value::from(15 + 3 * (tool_count as i64)),
    );
    cycle_time.insert("rapid_rate_mm_min".to_string(), Value::from(rapid_rate));
    if quill_s != 0.0 {
        cycle_time.insert("tailstock_s".to_string(), Value::from(py_round(quill_s, 6)));
    }

    let mut value = JsonMap::new();
    value.insert(
        "schema_version".to_string(),
        Value::String(PROVISIONAL_SCHEMA.to_string()),
    );
    value.insert(
        "basis".to_string(),
        Value::String("planned_toolpath_unverified".to_string()),
    );
    value.insert(
        "engine_version".to_string(),
        result.get("engine_version").cloned().unwrap_or(Value::Null),
    );
    value.insert(
        "step_sha256".to_string(),
        result.get("step_sha256").cloned().unwrap_or(Value::Null),
    );
    value.insert(
        "request_sha256".to_string(),
        result.get("request_sha256").cloned().unwrap_or(Value::Null),
    );
    value.insert(
        "stock".to_string(),
        result.get("stock").cloned().unwrap_or(Value::Null),
    );
    value.insert(
        "setups".to_string(),
        result.get("setups").cloned().unwrap_or(Value::Null),
    );
    value.insert("operations".to_string(), Value::Array(operations));
    value.insert("cycle_time".to_string(), Value::Object(cycle_time));
    if let Some(ch) = result.get("centre_hole").filter(|v| !v.is_null()) {
        value.insert("centre_hole".to_string(), ch.clone());
    }
    Ok(Some(value))
}

// py: lathe_cam/v1_engine.py::_fast_quote_eligible @ a91b7c52f9d0
#[allow(clippy::too_many_arguments)]
pub fn _fast_quote_eligible(
    request: &JsonMap<String, Value>,
    common_request: &JsonMap<String, Value>,
    _tail: &JsonMap<String, Value>,
    _threads: &[JsonMap<String, Value>],
    _knurls: &[JsonMap<String, Value>],
    _nonturning: &[JsonMap<String, Value>],
    _hex_geometry: Option<&JsonMap<String, Value>>,
) -> bool {
    if std::env::var(FAST_QUOTE_ENV).unwrap_or_else(|_| "1".to_string()) == "0" {
        return false;
    }
    let purpose = request
        .get("client_ref")
        .and_then(|v| v.as_object())
        .and_then(|c| c.get("purpose"))
        .and_then(|v| v.as_str());
    if !matches!(purpose, Some("quote" | "production")) {
        return false;
    }
    let stock = common_request.get("stock").and_then(|v| v.as_object());
    let kind = stock
        .and_then(|s| s.get("kind"))
        .and_then(|v| v.as_str())
        .unwrap_or("");
    let stock_ok = matches!(
        kind,
        "cylinder" | "axisymmetric_blank" | "stepped_cylinder" | "hex_bar"
    ) || (kind == "brep"
        && stock
            .and_then(|s| s.get("regions"))
            .is_some_and(|v| !v.is_null()));
    if !stock_ok {
        return false;
    }
    common_request
        .get("operations")
        .and_then(|v| v.as_array())
        .is_some_and(|ops| {
            ops.iter().all(|t| {
                t.as_object()
                    .and_then(|o| o.get("strategy"))
                    .and_then(|v| v.as_str())
                    .is_some_and(|s| FAST_QUOTE_STRATEGIES.contains(&s))
            })
        })
}

// py: lathe_cam/v1_engine.py::_cover_features @ 66fa00bda582
#[allow(clippy::too_many_arguments)]
pub fn _cover_features(
    result: &mut JsonMap<String, Value>,
    planned: &JsonMap<String, Value>,
    feature_map: &IndexMap<String, JsonMap<String, Value>>,
    inherited_ids: &BTreeSet<String>,
    aliases: Option<&IndexMap<String, String>>,
    work: Option<&SecondSetupWork>,
    split: Option<&SplitState>,
) -> ScResult<()> {
    let uncovered: BTreeSet<String> = result
        .get("uncovered_features")
        .and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .filter_map(|u| {
                    u.as_object()
                        .and_then(|o| o.get("feature_id"))
                        .and_then(|v| v.as_str())
                        .map(String::from)
                })
                .collect()
        })
        .unwrap_or_default();
    let planned_ops: Vec<JsonMap<String, Value>> = planned
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let result_ops: Vec<JsonMap<String, Value>> = result
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();

    let mut to_block: Vec<String> = Vec::new();
    if let Some(Value::Array(feats)) = result.get_mut("features") {
        for f_val in feats.iter_mut() {
            let Some(f) = f_val.as_object_mut() else {
                continue;
            };
            let fid = f
                .get("feature_id")
                .and_then(|v| v.as_str())
                .unwrap_or("")
                .to_string();
            if inherited_ids.contains(&fid) {
                f.insert("inherited_from_stock".to_string(), Value::Bool(true));
                continue;
            }
            let already_covered = f
                .get("covered_by")
                .and_then(|v| v.as_array())
                .is_some_and(|a| !a.is_empty());
            if already_covered || uncovered.contains(&fid) {
                continue;
            }
            let mapped_fid = aliases
                .and_then(|a| a.get(&fid))
                .map(String::as_str)
                .unwrap_or(&fid);
            let source = feature_map.get(mapped_fid);
            if source.is_none() && work.is_some() {
                continue;
            }
            if source.is_none() {
                if let Some(sp) = split {
                    let kind = f.get("kind").and_then(|v| v.as_str()).unwrap_or("");
                    if !sp.setup2_threads.is_empty()
                        && (sp.setup2_threads.contains(&fid) || kind == "relief_groove")
                    {
                        continue;
                    }
                }
            }
            let Some(src) = source else {
                to_block.push(fid);
                continue;
            };
            let src_edges: BTreeSet<String> = src
                .get("source_edges")
                .and_then(|v| v.as_array())
                .map(|arr| {
                    arr.iter()
                        .filter_map(|e| e.as_str().map(String::from))
                        .collect()
                })
                .unwrap_or_default();
            let mut added_ops: Vec<String> = Vec::new();
            for (task, op) in planned_ops.iter().zip(result_ops.iter()) {
                let tfid = task
                    .get("feature_id")
                    .and_then(|v| v.as_str())
                    .unwrap_or("");
                let owner_edges: BTreeSet<String> = feature_map
                    .get(tfid)
                    .and_then(|o| o.get("source_edges"))
                    .and_then(|v| v.as_array())
                    .map(|arr| {
                        arr.iter()
                            .filter_map(|e| e.as_str().map(String::from))
                            .collect()
                    })
                    .unwrap_or_default();
                if !src_edges.is_disjoint(&owner_edges) {
                    if let Some(oid) = op.get("op_id").and_then(|v| v.as_str()) {
                        added_ops.push(oid.to_string());
                    }
                }
            }
            if let Some(Value::Array(cov)) = f.get_mut("covered_by") {
                for oid in added_ops {
                    cov.push(Value::String(oid));
                }
            }
            if f.get("covered_by")
                .and_then(|v| v.as_array())
                .is_none_or(|a| a.is_empty())
            {
                to_block.push(fid);
            }
        }
    }
    for fid in to_block {
        _block(
            result,
            "feature_coverage_unresolved",
            None,
            &[fid],
            None,
            None,
            None,
        )?;
    }
    Ok(())
}

// py: lathe_cam/v1_engine.py::_fast_quote @ a41627eabe20
#[allow(clippy::too_many_arguments)]
pub fn _fast_quote(
    result: &mut JsonMap<String, Value>,
    side: &mut RunSideState,
    planned_run: &JsonMap<String, Value>,
    common_request: &JsonMap<String, Value>,
    planned: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    home: &IndexMap<String, f64>,
    material_spec: &Value,
    feature_map: &IndexMap<String, JsonMap<String, Value>>,
    inherited_ids: &BTreeSet<String>,
    geometry: &StepGeometry,
    planning_geometry: Option<&StepGeometry>,
    tailstock_stop_s: f64,
    output_dir: Option<&Path>,
    nonturning: &[JsonMap<String, Value>],
    target_volume: Option<f64>,
    aliases: Option<&IndexMap<String, String>>,
    work: Option<&SecondSetupWork>,
    split: Option<&SplitState>,
    second_setup: bool,
    jaws: Option<&JsonMap<String, Value>>,
) -> ScResult<bool> {
    let motions = extract_planned_motions(planned_run);
    let common_ops: Vec<JsonMap<String, Value>> = common_request
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let has_issues = planned_run
        .get("issues")
        .and_then(|v| v.as_array())
        .is_some_and(|a| !a.is_empty());
    let expected: Vec<usize> = (0..common_ops.len()).collect();
    let got: Vec<usize> = motions.iter().map(|m| m.task_index).collect();
    if has_issues || got != expected {
        return Ok(false);
    }

    let res_val = planned_run
        .get("manufacturing_job")
        .and_then(|v| v.as_object())
        .and_then(|j| j.get("resources"))
        .ok_or_else(|| ScError::ValueError("manufacturing_job.resources missing".to_string()))?;
    let resources = ManufacturingResources::from_dict(res_val)?;
    let tools: IndexMap<String, ToolContract> = resources
        .tools
        .iter()
        .map(|t| (t.tool_id.clone(), t.clone()))
        .collect();
    let stock_spec = common_request
        .get("stock")
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    let mut regions = planned_run
        .get("target_regions")
        .filter(|v| !v.is_null())
        .or_else(|| planned_run.get("material_regions"))
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    if stock_spec.get("kind").and_then(|v| v.as_str()) == Some("hex_bar") {
        let angle =
            val_f64(stock_spec.get("normal_angle_rad")).unwrap_or(0.0) + std::f64::consts::PI / 6.0;
        regions = extract_section_loops(
            geometry,
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 1.0),
            Some((angle.cos(), angle.sin(), 0.0)),
            None,
        )?
        .to_dict();
    }

    let streams: Vec<MotionStream> = motions.iter().map(|m| m.stream.clone()).collect();
    let corner_specs: Vec<JsonMap<String, Value>> = common_request
        .get("corner_specs")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let knurls: Vec<Option<JsonMap<String, Value>>> = motions
        .iter()
        .map(|m| {
            let op = &common_ops[m.task_index];
            if op.get("strategy").and_then(|v| v.as_str()) == Some("form_knurl") {
                op.get("knurl").and_then(|v| v.as_object()).cloned()
            } else {
                None
            }
        })
        .collect();
    let thread_zones: Vec<JsonMap<String, Value>> = common_request
        .get("thread_zones")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let jaw_sections_opt: Option<Vec<Value>> = jaws
        .and_then(|j| j.get("sections"))
        .and_then(|v| v.as_array())
        .cloned();
    let fixtures = _fast_fixtures(common_request, &motions, jaw_sections_opt.as_deref())?;
    let point_zones: Vec<Vec<(f64, f64)>> = common_ops
        .iter()
        .filter_map(|op| {
            let arr = op.get("point_zone_zr").and_then(Value::as_array)?;
            if arr.is_empty() {
                return None;
            }
            let pts: Vec<(f64, f64)> = arr
                .iter()
                .filter_map(|p| {
                    let a = p.as_array()?;
                    Some((val_f64(a.first())?, val_f64(a.get(1))?))
                })
                .collect();
            if pts.is_empty() {
                None
            } else {
                Some(pts)
            }
        })
        .collect();
    let mut sections: Vec<Value> = Vec::new();
    let mut out = match fast_check_run(
        &streams,
        &tools,
        &stock_spec,
        &regions,
        &corner_specs,
        Some(FAST_QUOTE_BUDGET_S),
        Some(&mut sections),
        Some(&knurls),
        &thread_zones,
        fixtures.as_deref(),
        &point_zones,
    ) {
        Ok(o) => o,
        Err(FastCheckError::Unsupported(u)) => {
            if std::env::var("LATHE_FAST_DEBUG").is_ok_and(|s| !s.is_empty()) {
                eprintln!("fast check unsupported: {}", u.0);
            }
            return Ok(false);
        }
        Err(FastCheckError::Blocked(_)) => return Ok(false),
        Err(FastCheckError::Sc(e)) => return Err(e),
    };

    let scope = "fast_2d_section_check_of_planned_motion";
    if let Some(Value::Object(ver)) = result.get_mut("verification") {
        ver.insert("fast_check".to_string(), Value::Object(out.clone()));
        ver.insert(
            "independent_nc_replay".to_string(),
            Value::String("not_checked".to_string()),
        );
    }
    let travel = _fast_travel(&motions, &resources, common_request, &tools);
    if let Some(Value::Object(ver)) = result.get_mut("verification") {
        ver.insert(
            "travel_limits".to_string(),
            Value::String(if travel.is_none() { "pass" } else { "fail" }.to_string()),
        );
        ver.insert(
            "travel_limits_scope".to_string(),
            Value::String(
                "planned_motion_in_declared_work_frame_axes; calibrated_offsets_not_checked"
                    .to_string(),
            ),
        );
    }
    if let Some((idx, ref message)) = travel {
        let fids: Vec<String> = common_ops[idx]
            .get("feature_id")
            .and_then(|v| v.as_str())
            .map(|s| vec![s.to_string()])
            .unwrap_or_default();
        let mut vals = JsonMap::new();
        if let Some(env) = machine.get("envelope").and_then(|v| v.as_object()) {
            for k in ["x_travel_mm", "z_travel_mm"] {
                if let Some(v) = env.get(k) {
                    vals.insert(k.to_string(), v.clone());
                }
            }
        }
        let role = _tool_role(&common_ops[idx], &tools);
        _block(
            result,
            "travel_limit",
            Some(message),
            &fids,
            Some("axis_travel_exceeded"),
            Some(&Value::Object(vals)),
            role.as_deref(),
        )?;
        let op_id = result
            .get("operations")
            .and_then(|v| v.as_array())
            .and_then(|a| a.get(idx))
            .and_then(|o| o.as_object())
            .and_then(|o| o.get("op_id"))
            .cloned();
        if let (Some(oid), Some(Value::Array(blks))) = (op_id, result.get_mut("blockers")) {
            if let Some(Value::Object(last)) = blks.last_mut() {
                last.insert("op_id".to_string(), oid);
            }
        }
    }

    if out.get("status").and_then(|v| v.as_str()) == Some("fail") {
        let reason = out.get("reason").and_then(|v| v.as_str()).unwrap_or("");
        if matches!(reason, "collision" | "gouge") {
            let check_name = out
                .get("check")
                .and_then(|v| v.as_str())
                .unwrap_or("")
                .to_string();
            if let Some(Value::Object(ver)) = result.get_mut("verification") {
                ver.insert(
                    "collisions".to_string(),
                    serde_json::json!({
                        "result": "fail",
                        "checked": [check_name],
                        "scope": scope
                    }),
                );
            }
            let stream_idx = out
                .get("stream")
                .and_then(|v| v.as_u64())
                .map(|u| u as usize);
            let task_idx = stream_idx.and_then(|si| motions.get(si).map(|m| m.task_index));
            _collision_block(result, &out, task_idx, common_request, &tools, jaws)?;
        } else {
            let uncut = val_f64(out.get("uncut_volume_mm3")).unwrap_or(0.0);
            if let Some(Value::Object(ver)) = result.get_mut("verification") {
                if let Some(Value::Object(svs)) = ver.get_mut("stock_vs_step") {
                    svs.insert("result".to_string(), Value::String("fail".to_string()));
                    svs.insert("uncut_volume_mm3".to_string(), Value::from(uncut));
                    svs.insert("gouge".to_string(), Value::Bool(false));
                    svs.insert("scope".to_string(), Value::String(scope.to_string()));
                }
            }
            _block(
                result,
                "stock_vs_step_mismatch",
                Some(&format!(
                    "The planned motion leaves {} mm3 of stock on the part.",
                    fmt_g(uncut)
                )),
                &[],
                None,
                None,
                None,
            )?;
        }
        result.insert("verdict".to_string(), Value::String("blocked".to_string()));
        return Ok(true);
    }

    let mut event_times: IndexMap<usize, Vec<(usize, f64)>> = IndexMap::new();
    if stock_spec.get("kind").and_then(|v| v.as_str()) == Some("hex_bar") {
        let af = val_f64(stock_spec.get("across_flats_mm")).unwrap_or(0.0);
        let z_max = val_f64(stock_spec.get("z_max_mm")).unwrap_or(0.0);
        let z_min = val_f64(stock_spec.get("z_min_mm")).unwrap_or(0.0);
        let hex_mm3 = 3.0_f64.sqrt() / 2.0 * af * af * (z_max - z_min);
        let geom_vol = solid_volume(geometry)?;
        out.insert(
            "removed_mm3".to_string(),
            Value::from(py_round(hex_mm3 - geom_vol, 3)),
        );
        // Python stores the same dict in verification["fast_check"]: the change shows there too.
        if let Some(Value::Object(ver)) = result.get_mut("verification") {
            ver.insert("fast_check".to_string(), Value::Object(out.clone()));
        }
    }

    let Some(value) = _provisional_result(
        result,
        geometry,
        common_request,
        planned,
        machine,
        home,
        planning_geometry,
        tailstock_stop_s,
        Some(planned_run),
        Some(&mut event_times),
    )?
    else {
        return Ok(false);
    };

    let centre = common_request
        .get("tailstock_centre")
        .is_some_and(|v| !v.is_null());
    let held = jaws.is_some();
    let mut checked = vec![
        Value::String("holder_vs_stock".to_string()),
        Value::String("rapid_cutter_vs_stock".to_string()),
        Value::String("cutter_vs_part".to_string()),
    ];
    if centre {
        checked.push(Value::String("tailstock".to_string()));
    }
    if held {
        checked.push(Value::String("chuck".to_string()));
        checked.push(Value::String("jaws".to_string()));
    }
    let mut not_checked = Vec::new();
    if !held {
        not_checked.push(Value::String("chuck".to_string()));
        not_checked.push(Value::String("jaws".to_string()));
    }
    if !centre {
        not_checked.push(Value::String("tailstock".to_string()));
    }
    let jaw_reason_str = if !held {
        Some(_jaw_reason(result))
    } else {
        None
    };
    if let Some(Value::Object(ver)) = result.get_mut("verification") {
        if let Some(Value::Object(svs)) = ver.get_mut("stock_vs_step") {
            svs.insert("result".to_string(), Value::String("pass".to_string()));
            svs.insert(
                "uncut_volume_mm3".to_string(),
                out.get("uncut_volume_mm3").cloned().unwrap_or(Value::Null),
            );
            svs.insert("gouge".to_string(), Value::Bool(false));
            svs.insert("scope".to_string(), Value::String(scope.to_string()));
        }
        let mut coll = JsonMap::new();
        coll.insert("result".to_string(), Value::String("pass".to_string()));
        coll.insert("checked".to_string(), Value::Array(checked));
        coll.insert("not_checked".to_string(), Value::Array(not_checked));
        coll.insert("scope".to_string(), Value::String(scope.to_string()));
        if let Some(reason) = jaw_reason_str {
            coll.insert("not_checked_reason".to_string(), Value::String(reason));
        }
        ver.insert("collisions".to_string(), Value::Object(coll));
    }

    if travel.is_some() {
        result.insert("verdict".to_string(), Value::String("blocked".to_string()));
        return Ok(true);
    }

    if let (Some(Value::Array(res_ops)), Some(val_ops)) = (
        result.get_mut("operations"),
        value.get("operations").and_then(|v| v.as_array()),
    ) {
        for (op_v, timed_v) in res_ops.iter_mut().zip(val_ops.iter()) {
            if let (Some(op), Some(timed)) = (op_v.as_object_mut(), timed_v.as_object()) {
                if let Some(ct) = timed.get("cycle_time_s") {
                    op.insert("cycle_time_s".to_string(), ct.clone());
                }
            }
        }
    }
    if let (Some(Value::Object(res_ct)), Some(val_ct)) = (
        result.get_mut("cycle_time"),
        value.get("cycle_time").and_then(|v| v.as_object()),
    ) {
        for (k, v) in val_ct {
            res_ct.insert(k.clone(), v.clone());
        }
    }

    let max_rpm = val_f64(
        machine
            .get("envelope")
            .and_then(|v| v.as_object())
            .and_then(|e| e.get("max_spindle_rpm")),
    );
    if let Some(Value::Object(ver)) = result.get_mut("verification") {
        ver.insert(
            "spindle_limits".to_string(),
            Value::String(
                if max_rpm.is_some() {
                    "pass"
                } else {
                    "not_checked"
                }
                .to_string(),
            ),
        );
    }
    if max_rpm.is_none() {
        _block(
            result,
            "verification_unresolved",
            Some("The machine maximum spindle RPM is unavailable."),
            &[],
            None,
            None,
            None,
        )?;
    }

    let planned_ops: Vec<JsonMap<String, Value>> = planned
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let available_q = planned_ops
        .iter()
        .filter(|t| t.get("strategy").and_then(|v| v.as_str()) != Some("tapping"))
        .filter_map(|t| {
            let c = t.get("cutting").and_then(|v| v.as_object())?;
            Some(
                val_f64(c.get("vc_m_min"))?
                    * val_f64(c.get("feed"))?
                    * val_f64(c.get("radial_step_mm"))?,
            )
        })
        .fold(0.0_f64, f64::max);
    let stock_d = val_f64(
        result
            .get("stock")
            .and_then(|v| v.as_object())
            .and_then(|s| s.get("diameter_mm")),
    )
    .unwrap_or(0.0);
    let res_ops_snap: Vec<JsonMap<String, Value>> = result
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let rpm_fraction = res_ops_snap
        .iter()
        .zip(planned_ops.iter())
        .filter_map(|(o, t)| {
            let o_max = val_f64(
                o.get("spindle")
                    .and_then(|v| v.as_object())
                    .and_then(|s| s.get("max_rpm")),
            )?;
            let t_vc = val_f64(
                t.get("cutting")
                    .and_then(|v| v.as_object())
                    .and_then(|c| c.get("vc_m_min")),
            )?;
            if t_vc == 0.0 {
                return None;
            }
            Some(o_max * std::f64::consts::PI * stock_d / (1000.0 * t_vc))
        })
        .fold(1.0_f64, f64::min);

    let removed_mm3 = val_f64(out.get("removed_mm3")).unwrap_or(0.0);
    _cycle_time_guard(
        result,
        material_spec,
        removed_mm3,
        available_q,
        rpm_fraction,
        !second_setup,
    )?;
    _cover_features(
        result,
        planned,
        feature_map,
        inherited_ids,
        aliases,
        work,
        split,
    )?;
    if !nonturning.is_empty() {
        if let Some(Value::Object(ver)) = result.get_mut("verification") {
            ver.insert(
                "turning_target".to_string(),
                serde_json::json!({
                    "result": "pass",
                    "sha256": geometry.source_sha256,
                    "scope": scope
                }),
            );
        }
        let fids: Vec<String> = nonturning
            .iter()
            .filter_map(|f| {
                f.get("feature_id")
                    .and_then(|v| v.as_str())
                    .map(String::from)
            })
            .collect();
        _block(
            result,
            "milling_handoff_pending",
            None,
            &fids,
            None,
            None,
            None,
        )?;
    }
    _record_target_volume(result, target_volume);
    let has_blockers = result
        .get("blockers")
        .and_then(|v| v.as_array())
        .is_some_and(|a| !a.is_empty());
    let verdict = if has_blockers { "blocked" } else { "verified" };
    result.insert("verdict".to_string(), Value::String(verdict.to_string()));
    if (output_dir.is_some() || second_setup) && (verdict == "verified" || !nonturning.is_empty()) {
        let _ = _fast_view(
            result,
            side,
            &motions,
            &tools,
            &sections,
            &event_times,
            machine,
            home,
            planned,
            output_dir,
            tailstock_stop_s,
            second_setup,
        );
    }
    Ok(true)
}

// py: lathe_cam/v1_engine.py::_cross_hole_bore_ends @ f012f7831eb2
pub fn _cross_hole_bore_ends(
    geometry: &StepGeometry,
    handed_off: &[JsonMap<String, Value>],
) -> Vec<(f64, Vec<i64>, Option<f64>)> {
    let by_id: BTreeMap<i64, &FaceFeature> = geometry
        .face_features
        .iter()
        .map(|f| (f.index, f))
        .collect();
    let mut out = Vec::new();
    for feature in handed_off {
        if feature.get("kind").and_then(|v| v.as_str()) != Some("radial_hole") {
            continue;
        }
        let fids = i64_list_from_value(feature.get("source_face_ids"));
        if fids.is_empty() {
            continue;
        }
        let faces: Vec<&FaceFeature> = fids
            .iter()
            .filter_map(|fid| by_id.get(fid).copied())
            .collect();
        if faces.len() != fids.len() || faces.iter().any(|f| f.surface_type != "cylinder") {
            continue;
        }
        let (Some(dir), Some(orig)) = (faces[0].axis_direction, faces[0].axis_origin) else {
            continue;
        };
        if dir.2.abs() > 1e-8 {
            continue;
        }
        if (orig.0 * dir.1 - orig.1 * dir.0).abs() > 1e-6 {
            continue;
        }
        let across = dir.1.atan2(dir.0) + std::f64::consts::FRAC_PI_2;
        let ids: Vec<i64> = faces.iter().map(|f| f.index).collect();
        out.push((across, ids.clone(), Some(orig.2)));
        out.push((across + std::f64::consts::PI, ids, Some(orig.2)));
    }
    out
}

// py: lathe_cam/v1_engine.py::_solid_volume_mm3 @ 54e3259e09a7
pub fn _solid_volume_mm3(geometry: &StepGeometry) -> Option<f64> {
    let volume = solid_volume(geometry).ok()?;
    if volume.is_finite() && volume > 0.0 {
        Some(py_round(volume, 3))
    } else {
        None
    }
}

// py: lathe_cam/v1_engine.py::_record_target_volume @ 576f4515c51f
pub fn _record_target_volume(result: &mut JsonMap<String, Value>, volume: Option<f64>) {
    let Some(vol) = volume else {
        return;
    };
    let non_handoff = result
        .get("blockers")
        .and_then(|v| v.as_array())
        .is_some_and(|arr| {
            arr.iter().any(|b| {
                b.as_object()
                    .and_then(|o| o.get("code"))
                    .and_then(|c| c.as_str())
                    != Some("milling_handoff_pending")
            })
        });
    if non_handoff {
        return;
    }
    if let Some(Value::Object(ver)) = result.get_mut("verification") {
        let entry = ver
            .entry("turning_target".to_string())
            .or_insert_with(|| serde_json::json!({"result": "pass", "scope": "the turned part"}));
        if let Value::Object(target) = entry {
            target.insert("volume_mm3".to_string(), Value::from(vol));
        }
    }
}

// py: lathe_cam/v1_engine.py::_fast_fixtures @ 614a4d3ca8d6
pub fn _fast_fixtures(
    common_request: &JsonMap<String, Value>,
    motions: &[PlannedMotion],
    jaws: Option<&[Value]>,
) -> ScResult<Option<Vec<Option<Vec<Value>>>>> {
    let spec = common_request
        .get("tailstock_centre")
        .and_then(|v| v.as_object());
    let has_jaws = jaws.is_some_and(|j| !j.is_empty());
    if spec.is_none() && !has_jaws {
        return Ok(None);
    }
    let centre: Option<Value> = if let Some(sp) = spec {
        let apex = val_f64(sp.get("apex_z_mm")).unwrap_or(0.0);
        let z_end = val_f64(sp.get("z_end_mm")).unwrap_or(0.0);
        let pts = live_centre_section(apex, sp, z_end)?;
        let pts_val: Vec<Value> = pts
            .into_iter()
            .map(|(z, r)| serde_json::json!([z, r]))
            .collect();
        Some(serde_json::json!({"object": "tailstock", "section_zr_mm": pts_val}))
    } else {
        None
    };
    let common_ops = common_request
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|a| a.as_slice())
        .unwrap_or(&[]);
    let base_jaws: Vec<Value> = jaws.map(|j| j.to_vec()).unwrap_or_default();
    let mut out = Vec::with_capacity(motions.len());
    for m in motions {
        let mut items = base_jaws.clone();
        let engaged = common_ops
            .get(m.task_index)
            .and_then(|o| o.as_object())
            .and_then(|o| o.get("tailstock_engaged"))
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        if engaged {
            if let Some(ref c) = centre {
                items.push(c.clone());
            }
        }
        out.push(Some(items));
    }
    Ok(Some(out))
}
