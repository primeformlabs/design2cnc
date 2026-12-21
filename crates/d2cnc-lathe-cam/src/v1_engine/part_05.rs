//! Part 5 of `lathe_cam/v1_engine.py`: merging setup 2 into setup 1, two-setup removal-rate
//! guard, setup figures, setup-1 final feature IDs, part grooves, and setup-2 relief choices.

use std::collections::{BTreeMap, BTreeSet};

use d2cnc_classifier::models::StepGeometry;
use sc_py::{py_round, IndexMap, JsonMap, PyFloat, ScError, ScResult, Value};

use crate::issue_geometry::GeometryIndex;
use crate::material_regions::SectionModel;
use crate::part_grooves as pg;
use crate::procurable_tools::tool_rows;
use crate::result_v1::result_issue;
use crate::second_setup as ss;
use crate::tool_availability::catalogue_allowed;
use crate::uploaded_turning::{_sharp_external_corners, recognize_uploaded_part};

use super::part_01::{_block, _feature_row, _thread_candidates};
use super::part_03::_tool_source_summary;
use super::part_04::{_final_feature_faces, _rate_verdict, _setup_1_scope};
use super::{
    blocker_message, points_zr_of, push_json_array_item, val_f64, warning_message, RunSideState,
    SecondSetupInput, SplitState,
};

fn tool_role_family(role: Option<&str>) -> Option<&'static str> {
    match role.map(str::trim).unwrap_or("") {
        "od_rough" | "od_finish" | "od_face" | "od_turn" | "face" => Some("od_turn"),
        "id_rough" | "id_finish" | "bore" | "id_bore" => Some("id_bore"),
        _ => None,
    }
}

fn norm_tool_code(val: Option<&Value>) -> Option<String> {
    val.and_then(Value::as_str)
        .map(|s| s.split_whitespace().collect::<String>().to_ascii_uppercase())
        .filter(|s| !s.is_empty())
}

fn same_physical_setup_tool(existing: &JsonMap<String, Value>, candidate: &JsonMap<String, Value>) -> bool {
    // Only consolidate real turret-mounted tools (not procurement-only rows with station = null).
    if existing.get("station").and_then(Value::as_i64).is_none()
        || candidate.get("station").and_then(Value::as_i64).is_none()
    {
        return false;
    }
    let r1 = existing.get("role").and_then(Value::as_str);
    let r2 = candidate.get("role").and_then(Value::as_str);
    let family_match = match (tool_role_family(r1), tool_role_family(r2)) {
        (Some(f1), Some(f2)) => f1 == f2,
        _ => r1.is_some() && r1 == r2,
    };
    if !family_match {
        return false;
    }
    if existing.get("hand").and_then(Value::as_str) != candidate.get("hand").and_then(Value::as_str) {
        return false;
    }
    if existing.get("tip_direction").and_then(Value::as_i64)
        != candidate.get("tip_direction").and_then(Value::as_i64)
    {
        return false;
    }
    let nr_match = match (
        existing.get("nose_radius_mm").and_then(Value::as_f64),
        candidate.get("nose_radius_mm").and_then(Value::as_f64),
    ) {
        (Some(a), Some(b)) => (a - b).abs() <= 1e-4,
        (None, None) => true,
        _ => false,
    };
    if !nr_match {
        return false;
    }
    let h1 = existing.get("holder_item_id").and_then(Value::as_str).filter(|s| !s.is_empty());
    let h2 = candidate.get("holder_item_id").and_then(Value::as_str).filter(|s| !s.is_empty());
    let i1 = existing.get("insert_item_id").and_then(Value::as_str).filter(|s| !s.is_empty());
    let i2 = candidate.get("insert_item_id").and_then(Value::as_str).filter(|s| !s.is_empty());
    if let (Some(h1), Some(h2)) = (h1, h2) {
        return h1 == h2 && i1 == i2;
    }
    // Without inventory item IDs, match identical assembly_id + holder_iso + insert_iso unless
    // both entries were explicitly supplied on distinct physical turret stations.
    let both_turret_distinct = existing.get("source").and_then(Value::as_str) == Some("d2o_turret")
        && candidate.get("source").and_then(Value::as_str) == Some("d2o_turret")
        && existing.get("station").and_then(Value::as_i64)
            != candidate.get("station").and_then(Value::as_i64);
    if both_turret_distinct {
        return false;
    }
    let aid1 = existing.get("assembly_id").and_then(Value::as_str).filter(|s| !s.is_empty());
    let aid2 = candidate.get("assembly_id").and_then(Value::as_str).filter(|s| !s.is_empty());
    let hiso1 = norm_tool_code(existing.get("holder_iso"));
    let hiso2 = norm_tool_code(candidate.get("holder_iso"));
    let iiso1 = norm_tool_code(existing.get("insert_iso"));
    let iiso2 = norm_tool_code(candidate.get("insert_iso"));
    aid1.is_some() && aid1 == aid2 && hiso1.is_some() && hiso1 == hiso2 && iiso1 == iiso2
}

// py: lathe_cam/v1_engine.py::_merge_second_setup @ b4d16246764d
#[allow(clippy::too_many_arguments)]
pub fn _merge_second_setup(
    result: &mut JsonMap<String, Value>,
    side: &mut RunSideState,
    sub: &mut JsonMap<String, Value>,
    sub_side: &mut RunSideState,
    split: &SplitState,
    second: &SecondSetupInput,
    sub_ids: &IndexMap<String, Vec<String>>,
    as_made_corners_failed: bool,
    final_faces_out: &mut Option<IndexMap<String, Vec<i64>>>,
) -> ScResult<()> {
    let first_ops: Vec<JsonMap<String, Value>> = result
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let sub_ops: Vec<JsonMap<String, Value>> = sub
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();

    // Consolidate Setup 2 tools against Setup 1 first so an identical physical holder + insert
    // (e.g. `inv_od_finish_*` in Setup 1 and `inv_od_rough_*` in Setup 2 referencing the exact
    // same physical holder & insert) stays on Setup 1's single turret station instead of
    // requesting a duplicate copy on a second turret station.
    let setup1_tools: Vec<JsonMap<String, Value>> = result
        .get("tools")
        .and_then(|v| v.as_array())
        .map(|arr| arr.iter().filter_map(|t| t.as_object().cloned()).collect())
        .unwrap_or_default();
    let mut known_by_key: IndexMap<String, (i64, i64)> = IndexMap::new();
    let mut used_stations: BTreeSet<i64> = BTreeSet::new();
    for t in &setup1_tools {
        if let Some(st) = t.get("station").and_then(Value::as_i64) {
            used_stations.insert(st);
            if let Some(tk) = t.get("tool_key").and_then(Value::as_str) {
                let off = t.get("offset_number").and_then(Value::as_i64).unwrap_or(st);
                known_by_key.insert(tk.to_string(), (st, off));
            }
        } else if let Some(tk) = t.get("tool_key").and_then(Value::as_str) {
            known_by_key.insert(tk.to_string(), (0, 0));
        }
    }

    // Map Setup 2 `tool_key` -> (canonical `tool_key`, canonical `station`, canonical `offset_number`).
    let mut tool_remap: IndexMap<String, (String, i64, i64)> = IndexMap::new();
    let mut tools_to_append: Vec<JsonMap<String, Value>> = Vec::new();
    if let Some(sub_tools) = sub.get("tools").and_then(|v| v.as_array()) {
        for t in sub_tools {
            let Some(obj) = t.as_object() else {
                continue;
            };
            let tk = obj.get("tool_key").and_then(Value::as_str).unwrap_or("");
            if let Some(&(st, off)) = known_by_key.get(tk) {
                if st > 0 {
                    let sub_st = obj.get("station").and_then(Value::as_i64).unwrap_or(st);
                    let sub_off = obj.get("offset_number").and_then(Value::as_i64).unwrap_or(off);
                    if sub_st != st || sub_off != off {
                        tool_remap.insert(tk.to_string(), (tk.to_string(), st, off));
                    }
                }
                continue;
            }
            if let Some(existing) = setup1_tools.iter().find(|s1| same_physical_setup_tool(s1, obj)) {
                if let (Some(canon_tk), Some(st)) = (
                    existing.get("tool_key").and_then(Value::as_str),
                    existing.get("station").and_then(Value::as_i64),
                ) {
                    let off = existing
                        .get("offset_number")
                        .and_then(Value::as_i64)
                        .unwrap_or(st);
                    tool_remap.insert(tk.to_string(), (canon_tk.to_string(), st, off));
                    continue;
                }
            }
            let mut copy = obj.clone();
            if copy.get("assignment_basis").and_then(Value::as_str) == Some("provisional") {
                if let Some(st) = copy.get("station").and_then(Value::as_i64) {
                    if used_stations.contains(&st) {
                        if let Some(free_st) = (1..=99).find(|n| !used_stations.contains(n)) {
                            copy.insert("station".to_string(), Value::from(free_st));
                            copy.insert("offset_number".to_string(), Value::from(free_st));
                            tool_remap.insert(tk.to_string(), (tk.to_string(), free_st, free_st));
                            used_stations.insert(free_st);
                        }
                    } else {
                        used_stations.insert(st);
                    }
                }
            } else if let Some(st) = copy.get("station").and_then(Value::as_i64) {
                used_stations.insert(st);
            }
            known_by_key.insert(
                tk.to_string(),
                (
                    copy.get("station").and_then(Value::as_i64).unwrap_or(0),
                    copy.get("offset_number").and_then(Value::as_i64).unwrap_or(0),
                ),
            );
            tools_to_append.push(copy);
        }
    }

    for op in &sub_ops {
        let mut copy = op.clone();
        copy.insert(
            "setup_id".to_string(),
            Value::String(ss::SETUP_ID.to_string()),
        );
        if let Some(tk) = copy.get("tool_key").and_then(Value::as_str).map(String::from) {
            if let Some((canon_tk, st, off)) = tool_remap.get(&tk) {
                copy.insert("tool_key".to_string(), Value::String(canon_tk.clone()));
                if copy.contains_key("tool_id") {
                    copy.insert("tool_id".to_string(), Value::String(canon_tk.clone()));
                }
                if copy.contains_key("station") {
                    copy.insert("station".to_string(), Value::from(*st));
                }
                if copy.contains_key("offset_number") {
                    copy.insert("offset_number".to_string(), Value::from(*off));
                }
                if copy.contains_key("tool_code") {
                    copy.insert("tool_code".to_string(), Value::from(st * 100 + off));
                }
            }
        }
        push_json_array_item(result, "operations", Value::Object(copy));
    }
    if let Some(progs) = sub.get("programs").and_then(|v| v.as_array()) {
        for p in progs {
            if let Some(obj) = p.as_object() {
                let mut copy = obj.clone();
                copy.insert(
                    "setup_id".to_string(),
                    Value::String(ss::SETUP_ID.to_string()),
                );
                copy.insert("manual_stage_boundary".to_string(), Value::Bool(true));
                push_json_array_item(result, "programs", Value::Object(copy));
            }
        }
    }
    if let Some(setups) = sub.get("setups").and_then(|v| v.as_array()) {
        for s in setups {
            if let Some(obj) = s.as_object() {
                let mut copy = obj.clone();
                copy.insert(
                    "setup_id".to_string(),
                    Value::String(ss::SETUP_ID.to_string()),
                );
                push_json_array_item(result, "setups", Value::Object(copy));
            }
        }
    }

    for tool_obj in tools_to_append {
        push_json_array_item(result, "tools", Value::Object(tool_obj));
    }
    let all_tools: Vec<JsonMap<String, Value>> = result
        .get("tools")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let summary = _tool_source_summary(&all_tools);
    if let Some(Value::Object(dq)) = result.get_mut("data_quality") {
        dq.insert(
            "tool_source".to_string(),
            summary.map(Value::String).unwrap_or(Value::Null),
        );
    }

    let offset = second.op_offset;
    for key in ["insert_changes", "station_changes"] {
        if let Some(arr) = sub.get(key).and_then(|v| v.as_array()) {
            for ch in arr {
                if let Some(obj) = ch.as_object() {
                    let raw = obj
                        .get("after_op_id")
                        .and_then(|v| v.as_str())
                        .unwrap_or("op0");
                    let local: usize = raw.get(2..).and_then(|s| s.parse().ok()).unwrap_or(0);
                    let mut copy = obj.clone();
                    copy.insert(
                        "after_op_id".to_string(),
                        Value::String(format!("op{}", local + offset)),
                    );
                    push_json_array_item(result, key, Value::Object(copy));
                }
            }
        }
    }

    if let Some(pcs) = sub.get("part_changes").and_then(|v| v.as_array()) {
        for ch in pcs {
            if let Some(obj) = ch.as_object() {
                let fid = obj.get("feature_id").and_then(|v| v.as_str()).unwrap_or("");
                let mapped = sub_ids.get(fid).and_then(|v| v.first()).cloned();
                let mut row = obj.clone();
                row.insert(
                    "setup_id".to_string(),
                    Value::String(ss::SETUP_ID.to_string()),
                );
                if let Some(mfid) = mapped {
                    row.insert("feature_id".to_string(), Value::String(mfid));
                }
                for key in ["z_from_mm", "z_to_mm", "modelled_z_from_mm", "floor_z_mm", "apex_z_mm"] {
                    if let Some(z) = val_f64(obj.get(key)) {
                        let flipped = ss::flip_points(&[(z, 0.0)], second.length_mm)[0].0;
                        row.insert(key.to_string(), Value::from(flipped));
                    }
                }
                if let (Some(zf), Some(zt)) =
                    (val_f64(row.get("z_from_mm")), val_f64(row.get("z_to_mm")))
                {
                    if zf > zt {
                        row.insert("z_from_mm".to_string(), Value::from(zt));
                        row.insert("z_to_mm".to_string(), Value::from(zf));
                    }
                }
                push_json_array_item(result, "part_changes", Value::Object(row));
            }
        }
    }

    let final_sides: IndexMap<String, String> = split
        .final_features
        .iter()
        .filter_map(|f| {
            Some((
                f.get("feature_id")?.as_str()?.to_string(),
                f.get("side")?.as_str()?.to_string(),
            ))
        })
        .collect();
    if let Some(devs) = sub.get("deviations").and_then(|v| v.as_array()) {
        for dev in devs {
            let Some(obj) = dev.as_object() else {
                continue;
            };
            let fid = obj.get("feature_id").and_then(|v| v.as_str()).unwrap_or("");
            let mapped = sub_ids.get(fid).and_then(|v| v.first()).cloned();
            let mut row = obj.clone();
            row.insert(
                "setup_id".to_string(),
                Value::String(ss::SETUP_ID.to_string()),
            );
            if let Some(mfid) = mapped {
                row.insert("feature_id".to_string(), Value::String(mfid));
            }
            if let Some(sfids) = obj.get("source_feature_ids").and_then(|v| v.as_array()) {
                if !sfids.is_empty() {
                    let mapped_s: Vec<Value> = sfids
                        .iter()
                        .filter_map(|x| x.as_str())
                        .map(|s| {
                            Value::String(
                                sub_ids
                                    .get(s)
                                    .and_then(|v| v.first())
                                    .cloned()
                                    .unwrap_or_else(|| s.to_string()),
                            )
                        })
                        .collect();
                    row.insert("source_feature_ids".to_string(), Value::Array(mapped_s));
                }
            }
            if obj.get("kind").and_then(|v| v.as_str()) == Some("internal_corner_radius")
                && second.sawn_layout.is_some()
            {
                let sfids: Vec<String> = row
                    .get("source_feature_ids")
                    .and_then(|v| v.as_array())
                    .map(|a| {
                        a.iter()
                            .filter_map(|x| x.as_str().map(String::from))
                            .collect()
                    })
                    .unwrap_or_default();
                let walls: Vec<String> = sfids
                    .iter()
                    .filter(|i| final_sides.get(*i).map(String::as_str) == Some("radial_wall"))
                    .cloned()
                    .collect();
                let others: Vec<String> = sfids
                    .iter()
                    .filter(|i| {
                        final_sides
                            .get(*i)
                            .is_some_and(|s| s.as_str() != "radial_wall")
                    })
                    .cloned()
                    .collect();
                if walls.len() == 1 && others.len() == 1 {
                    let mut combined = others;
                    combined.extend(walls.clone());
                    row.insert("feature_id".to_string(), Value::String(walls[0].clone()));
                    row.insert(
                        "source_feature_ids".to_string(),
                        Value::Array(combined.into_iter().map(Value::String).collect()),
                    );
                }
            }
            if let Some(cz) = val_f64(obj.get("corner_z_mm")) {
                let flipped = ss::flip_points(&[(cz, 0.0)], second.length_mm)[0].0;
                row.insert("corner_z_mm".to_string(), Value::from(flipped));
            }
            if matches!(
                obj.get("kind").and_then(|v| v.as_str()),
                Some("socket_standard_depth" | "drill_point_bottom")
            ) {
                let z0 = ss::flip_points(
                    &[(val_f64(obj.get("z_from_mm")).unwrap_or(0.0), 0.0)],
                    second.length_mm,
                )[0]
                .0;
                let z1 = ss::flip_points(
                    &[(val_f64(obj.get("z_to_mm")).unwrap_or(0.0), 0.0)],
                    second.length_mm,
                )[0]
                .0;
                let (lo, hi) = if z0 <= z1 { (z0, z1) } else { (z1, z0) };
                row.insert("z_from_mm".to_string(), Value::from(lo));
                row.insert("z_to_mm".to_string(), Value::from(hi));
                for key in ["floor_z_mm", "apex_z_mm"] {
                    if let Some(z) = val_f64(obj.get(key)) {
                        let flipped = ss::flip_points(&[(z, 0.0)], second.length_mm)[0].0;
                        row.insert(key.to_string(), Value::from(flipped));
                    }
                }
            }
            push_json_array_item(result, "deviations", Value::Object(row));
        }
    }

    if let Some(sub_files) = sub.get("files").and_then(|v| v.as_array()) {
        for f in sub_files {
            push_json_array_item(result, "files", f.clone());
        }
    }

    let result_features_snap: Vec<JsonMap<String, Value>> = result
        .get("features")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let covered: IndexMap<String, Vec<String>> = result_features_snap
        .iter()
        .filter_map(|row| {
            let fid = row.get("feature_id")?.as_str()?.to_string();
            let ops: Vec<String> = row
                .get("covered_by")
                .and_then(|v| v.as_array())
                .map(|a| {
                    a.iter()
                        .filter_map(|x| x.as_str().map(String::from))
                        .collect()
                })
                .unwrap_or_default();
            Some((fid, ops))
        })
        .collect();
    let all_ops_snap: Vec<JsonMap<String, Value>> = result
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let order: IndexMap<String, usize> = all_ops_snap
        .iter()
        .enumerate()
        .filter_map(|(i, op)| Some((op.get("op_id")?.as_str()?.to_string(), i)))
        .collect();
    let sub_features_snap: Vec<JsonMap<String, Value>> = sub
        .get("features")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();

    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    for final_f in &split.final_features {
        let mut row = _feature_row(final_f);
        let points = points_zr_of(final_f);
        let final_fid = final_f
            .get("feature_id")
            .and_then(|v| v.as_str())
            .unwrap_or("");
        let final_edges: BTreeSet<String> = final_f
            .get("source_edges")
            .and_then(|v| v.as_array())
            .map(|a| {
                a.iter()
                    .filter_map(|x| x.as_str().map(String::from))
                    .collect()
            })
            .unwrap_or_default();
        let mut ops: Vec<String> = Vec::new();
        for feat in &split.features {
            let fid = feat
                .get("feature_id")
                .and_then(|v| v.as_str())
                .unwrap_or("");
            let Some(cov) = covered.get(fid).filter(|c| !c.is_empty()) else {
                continue;
            };
            let feat_edges: BTreeSet<String> = feat
                .get("source_edges")
                .and_then(|v| v.as_array())
                .map(|a| {
                    a.iter()
                        .filter_map(|x| x.as_str().map(String::from))
                        .collect()
                })
                .unwrap_or_default();
            let same = points.is_empty() && fid == final_fid && feat_edges == final_edges;
            if same || ss::shares_surface(&points_zr_of(feat), &points) {
                ops.extend(cov.iter().cloned());
            }
        }
        let final_kind = final_f.get("kind").and_then(|v| v.as_str()).unwrap_or("");
        if points.is_empty() && matches!(final_kind, "groove" | "face_groove") {
            if let (Some(fz0), Some(fz1)) =
                (val_f64(final_f.get("z0_mm")), val_f64(final_f.get("z1_mm")))
            {
                for r in &result_features_snap {
                    if r.get("kind").and_then(|v| v.as_str()) == Some(final_kind) {
                        if let (Some(rz0), Some(rz1)) =
                            (val_f64(r.get("z_from_mm")), val_f64(r.get("z_to_mm")))
                        {
                            if (rz0 - fz0).abs() < 1e-6 && (rz1 - fz1).abs() < 1e-6 {
                                if let Some(cov) = r.get("covered_by").and_then(|v| v.as_array()) {
                                    for op in cov {
                                        if let Some(s) = op.as_str() {
                                            ops.push(s.to_string());
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        for sub_row in &sub_features_snap {
            let sub_fid = sub_row
                .get("feature_id")
                .and_then(|v| v.as_str())
                .unwrap_or("");
            if sub_ids
                .get(sub_fid)
                .is_some_and(|mapped| mapped.iter().any(|m| m == final_fid))
            {
                if let Some(cov) = sub_row.get("covered_by").and_then(|v| v.as_array()) {
                    for op in cov {
                        if let Some(s) = op.as_str() {
                            ops.push(s.to_string());
                        }
                    }
                }
            }
        }
        let mut unique_ops: Vec<String> = ops
            .into_iter()
            .collect::<BTreeSet<_>>()
            .into_iter()
            .collect();
        unique_ops.sort_by_key(|op_id| order.get(op_id).copied().unwrap_or(0));
        row.insert(
            "covered_by".to_string(),
            Value::Array(unique_ops.into_iter().map(Value::String).collect()),
        );
        rows.push(row);
    }

    let kinds: IndexMap<String, String> = all_ops_snap
        .iter()
        .filter_map(|op| {
            Some((
                op.get("op_id")?.as_str()?.to_string(),
                op.get("kind")?.as_str()?.to_string(),
            ))
        })
        .collect();
    let rows_ro = rows.clone();
    for (idx, row) in rows.iter_mut().enumerate() {
        let already = row
            .get("covered_by")
            .and_then(|v| v.as_array())
            .is_some_and(|a| !a.is_empty());
        let rkind = row.get("kind").and_then(|v| v.as_str()).unwrap_or("");
        if already || !matches!(rkind, "groove" | "face_groove") {
            continue;
        }
        let mut zvals: Vec<f64> = Vec::new();
        if let Some(z) = val_f64(row.get("z_from_mm")) {
            zvals.push(z);
        }
        if let Some(z) = val_f64(row.get("z_to_mm")) {
            zvals.push(z);
        }
        zvals.sort_by(|a, b| a.total_cmp(b));
        let (lo, hi) = if zvals.len() == 2 {
            (zvals[0], zvals[1])
        } else if zvals.len() == 1 {
            (zvals[0], zvals[0])
        } else {
            (0.0, -1.0)
        };
        let (target_sides, cut) = if row.get("side").and_then(|v| v.as_str()) == Some("od") {
            (["od", "radial_wall"], "groove_od")
        } else {
            (["id", "radial_wall"], "groove_id")
        };
        let mut found: BTreeSet<String> = BTreeSet::new();
        for (widx, wall) in rows_ro.iter().enumerate() {
            if widx == idx {
                continue;
            }
            let wfid = wall
                .get("feature_id")
                .and_then(|v| v.as_str())
                .unwrap_or("");
            let wside = wall.get("side").and_then(|v| v.as_str()).unwrap_or("");
            if !wfid.starts_with("profile:") || !target_sides.contains(&wside) {
                continue;
            }
            let (Some(wzf), Some(wzt)) =
                (val_f64(wall.get("z_from_mm")), val_f64(wall.get("z_to_mm")))
            else {
                continue;
            };
            if lo - 1e-6 <= wzf && wzf <= wzt && wzt <= hi + 1e-6 {
                if let Some(cov) = wall.get("covered_by").and_then(|v| v.as_array()) {
                    for op_v in cov {
                        if let Some(op_id) = op_v.as_str() {
                            if kinds.get(op_id).map(String::as_str) == Some(cut) {
                                found.insert(op_id.to_string());
                            }
                        }
                    }
                }
            }
        }
        let mut sorted: Vec<String> = found.into_iter().collect();
        sorted.sort_by_key(|op_id| order.get(op_id).copied().unwrap_or(0));
        row.insert(
            "covered_by".to_string(),
            Value::Array(sorted.into_iter().map(Value::String).collect()),
        );
    }

    // When Setup 2 applies `drill_point_bottom`, the blind bore's flat bottom wall in
    // `split.final_features` was converted to a 118-deg drill cone in Setup 2 and therefore
    // has no direct `sub_ids` match. Propagate the Setup-2 bore's drill coverage onto that
    // flat bottom `radial_wall` so feature coverage accounts for the drilled floor cleanly.
    if let Some(pcs) = result.get("part_changes").and_then(|v| v.as_array()) {
        let drill_floors: Vec<(String, f64)> = pcs
            .iter()
            .filter_map(|v| v.as_object())
            .filter(|o| {
                o.get("kind").and_then(|v| v.as_str()) == Some("drill_point_bottom")
                    && o.get("setup_id").and_then(|v| v.as_str()) == Some(ss::SETUP_ID)
            })
            .filter_map(|o| {
                let bore_fid = o.get("feature_id")?.as_str()?.to_string();
                let floor_z = val_f64(o.get("floor_z_mm"))?;
                Some((bore_fid, floor_z))
            })
            .collect();
        if !drill_floors.is_empty() {
            let bore_rows: Vec<(String, f64, f64, Vec<Value>)> = rows
                .iter()
                .filter(|r| r.get("kind").and_then(|v| v.as_str()) == Some("bore"))
                .filter_map(|r| {
                    let fid = r.get("feature_id")?.as_str()?.to_string();
                    let zf = val_f64(r.get("z_from_mm"))?;
                    let zt = val_f64(r.get("z_to_mm"))?;
                    let cov = r.get("covered_by")?.as_array()?.clone();
                    if cov.is_empty() {
                        return None;
                    }
                    Some((fid, zf.min(zt), zf.max(zt), cov))
                })
                .collect();
            for (bore_fid, floor_z) in &drill_floors {
                let cov_opt = bore_rows
                    .iter()
                    .find(|(fid, _, _, _)| fid == bore_fid)
                    .or_else(|| {
                        bore_rows.iter().find(|(_, zlo, zhi, _)| {
                            (zlo - floor_z).abs() < 1e-3 || (zhi - floor_z).abs() < 1e-3
                        })
                    })
                    .map(|(_, _, _, cov)| cov.clone());
                let Some(cov) = cov_opt else {
                    continue;
                };
                for row in rows.iter_mut() {
                    let cov_empty = row
                        .get("covered_by")
                        .and_then(|v| v.as_array())
                        .is_none_or(|a| a.is_empty());
                    if !cov_empty || row.get("side").and_then(|v| v.as_str()) != Some("radial_wall")
                    {
                        continue;
                    }
                    let (Some(zf), Some(zt)) =
                        (val_f64(row.get("z_from_mm")), val_f64(row.get("z_to_mm")))
                    else {
                        continue;
                    };
                    if (zf - floor_z).abs() < 1e-4 && (zt - floor_z).abs() < 1e-4 {
                        row.insert("covered_by".to_string(), Value::Array(cov.clone()));
                    }
                }
            }
        }
    }

    for key in ["part_changes", "deviations"] {
        if let Some(Value::Array(items)) = result.get_mut(key) {
            for ch_val in items.iter_mut() {
                let Some(ch) = ch_val.as_object_mut() else {
                    continue;
                };
                if ch.get("kind").and_then(|v| v.as_str()) == Some("thread_runout_groove")
                    && ch.get("feature_id").is_none_or(|v| v.is_null())
                {
                    let czf = val_f64(ch.get("z_from_mm")).unwrap_or(f64::NAN);
                    let czt = val_f64(ch.get("z_to_mm")).unwrap_or(f64::NAN);
                    let matched = rows.iter().find_map(|r| {
                        if r.get("kind").and_then(|v| v.as_str()) != Some("groove") {
                            return None;
                        }
                        let rzf = val_f64(r.get("z_from_mm"))?;
                        let rzt = val_f64(r.get("z_to_mm"))?;
                        let (rlo, rhi) = if rzf <= rzt { (rzf, rzt) } else { (rzt, rzf) };
                        if (rlo - czf).abs() < 1e-5 && (rhi - czt).abs() < 1e-5 {
                            r.get("feature_id")
                                .and_then(|v| v.as_str())
                                .map(String::from)
                        } else {
                            None
                        }
                    });
                    ch.insert(
                        "feature_id".to_string(),
                        matched.map(Value::String).unwrap_or(Value::Null),
                    );
                }
            }
        }
    }

    let setup1_ids: BTreeSet<String> = split
        .features
        .iter()
        .filter_map(|f| {
            f.get("feature_id")
                .and_then(|v| v.as_str())
                .map(String::from)
        })
        .collect();
    let mut merged_features: Vec<JsonMap<String, Value>> = rows.clone();
    for r in result_features_snap {
        let fid = r.get("feature_id").and_then(|v| v.as_str()).unwrap_or("");
        if !setup1_ids.contains(fid) {
            merged_features.push(r);
        }
    }

    *final_faces_out = Some(_final_feature_faces(
        &split.final_features,
        &split.face_rows,
    ));

    if !second.modeled_threads.is_empty() {
        let thread_ops: Vec<Value> = sub_ops
            .iter()
            .filter(|op| {
                matches!(
                    op.get("kind").and_then(|v| v.as_str()),
                    Some("thread_id" | "thread_od" | "tap")
                )
            })
            .filter_map(|op| op.get("op_id").cloned())
            .collect();
        let mut grooves: BTreeMap<(String, PyFloat), Vec<Value>> = BTreeMap::new();
        for row in &rows {
            if row.get("kind").and_then(|v| v.as_str()) == Some("groove") {
                let side_s = row
                    .get("side")
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .to_string();
                let w = py_round(val_f64(row.get("width_mm")).unwrap_or(0.0), 6);
                let cov = row
                    .get("covered_by")
                    .and_then(|v| v.as_array())
                    .cloned()
                    .unwrap_or_default();
                grooves.insert((side_s, PyFloat(w)), cov);
            }
        }
        for row in &mut merged_features {
            let fid = row.get("feature_id").and_then(|v| v.as_str()).unwrap_or("");
            let cov_empty = row
                .get("covered_by")
                .and_then(|v| v.as_array())
                .is_none_or(|a| a.is_empty());
            if second.modeled_threads.contains(fid) && cov_empty {
                row.insert("covered_by".to_string(), Value::Array(thread_ops.clone()));
            } else if row.get("kind").and_then(|v| v.as_str()) == Some("relief_groove") && cov_empty
            {
                let side_s = row
                    .get("side")
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .to_string();
                let w = py_round(val_f64(row.get("width_mm")).unwrap_or(0.0), 6);
                let gcov = grooves
                    .get(&(side_s, PyFloat(w)))
                    .cloned()
                    .unwrap_or_default();
                row.insert("covered_by".to_string(), Value::Array(gcov));
            }
        }
    }

    let cands = _thread_candidates(
        &merged_features,
        &BTreeSet::new(),
        Some(&split.final_features),
        &split.holes,
    )?;
    result.insert(
        "features".to_string(),
        Value::Array(merged_features.into_iter().map(Value::Object).collect()),
    );
    result.insert(
        "thread_candidates".to_string(),
        Value::Array(cands.into_iter().map(Value::Object).collect()),
    );
    for row in &rows {
        if row
            .get("covered_by")
            .and_then(|v| v.as_array())
            .is_none_or(|a| a.is_empty())
        {
            if let Some(fid) = row.get("feature_id").and_then(|v| v.as_str()) {
                _block(
                    result,
                    "feature_coverage_unresolved",
                    None,
                    &[fid.to_string()],
                    None,
                    None,
                    None,
                )?;
            }
        }
    }

    if let Some(sub_am) = sub_side.as_made.take() {
        side.as_made = Some(sub_am);
        if as_made_corners_failed {
            result.insert("_as_made_corners_failed".to_string(), Value::Bool(true));
        }
    }

    let v2 = sub
        .get("verification")
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    let prog_shas: Vec<Value> = result
        .get("programs")
        .and_then(|v| v.as_array())
        .map(|a| {
            a.iter()
                .filter_map(|p| p.as_object().and_then(|o| o.get("sha256")).cloned())
                .collect()
        })
        .unwrap_or_default();
    if let Some(Value::Object(v1)) = result.get_mut("verification") {
        let svs1 = v1.get("stock_vs_step").cloned().unwrap_or(Value::Null);
        v1.insert(
            "setup_1".to_string(),
            serde_json::json!({
                "stock_vs_step": svs1,
                "scope": _setup_1_scope(split),
            }),
        );
        if let Some(Value::Object(fc)) = v1.get_mut("fast_check") {
            let sid = first_ops
                .first()
                .and_then(|o| o.get("setup_id"))
                .and_then(|v| v.as_str())
                .unwrap_or("turning");
            fc.insert("setup_id".to_string(), Value::String(sid.to_string()));
        }
        let mut svs2 = v2
            .get("stock_vs_step")
            .and_then(|v| v.as_object())
            .cloned()
            .unwrap_or_default();
        svs2.insert("nc_sha256s".to_string(), Value::Array(prog_shas));
        v1.insert("stock_vs_step".to_string(), Value::Object(svs2));

        let mut checks = v1
            .get("nc_stage_checks")
            .and_then(|v| v.as_array())
            .cloned()
            .unwrap_or_default();
        if let Some(c2) = v2.get("nc_stage_checks").and_then(|v| v.as_array()) {
            checks.extend(c2.iter().cloned());
        }
        v1.insert("nc_stage_checks".to_string(), Value::Array(checks));

        for key in [
            "independent_nc_replay",
            "teaching_nc_replay",
            "travel_limits",
            "spindle_limits",
        ] {
            if v1.contains_key(key) || v2.contains_key(key) {
                let s1 = v1.get(key).and_then(|v| v.as_str());
                let s2 = v2.get(key).and_then(|v| v.as_str());
                let merged = if s1 == Some("pass") && s2 == Some("pass") {
                    Value::String("pass".to_string())
                } else if s1 == Some("pass") {
                    v2.get(key).cloned().unwrap_or(Value::Null)
                } else {
                    v1.get(key).cloned().unwrap_or(Value::Null)
                };
                v1.insert(key.to_string(), merged);
            }
        }

        let c2 = v2
            .get("collisions")
            .and_then(|v| v.as_object())
            .cloned()
            .unwrap_or_default();
        if let Some(Value::Object(c1)) = v1.get_mut("collisions") {
            let r1 = c1.get("result").and_then(|v| v.as_str());
            let r2 = c2.get("result").and_then(|v| v.as_str());
            c1.insert(
                "result".to_string(),
                Value::String(
                    if r1 == Some("pass") && r2 == Some("pass") {
                        "pass"
                    } else {
                        "fail"
                    }
                    .to_string(),
                ),
            );
            let mut checked: Vec<String> = c1
                .get("checked")
                .and_then(|v| v.as_array())
                .map(|a| {
                    a.iter()
                        .filter_map(|x| x.as_str().map(String::from))
                        .collect()
                })
                .unwrap_or_default();
            if let Some(arr2) = c2.get("checked").and_then(|v| v.as_array()) {
                for x in arr2 {
                    if let Some(s) = x.as_str() {
                        if !checked.iter().any(|e| e == s) {
                            checked.push(s.to_string());
                        }
                    }
                }
            }
            let mut not_checked: Vec<String> = c1
                .get("not_checked")
                .and_then(|v| v.as_array())
                .map(|a| {
                    a.iter()
                        .filter_map(|x| x.as_str().map(String::from))
                        .collect()
                })
                .unwrap_or_default();
            let not_checked2: Vec<String> = c2
                .get("not_checked")
                .and_then(|v| v.as_array())
                .map(|a| {
                    a.iter()
                        .filter_map(|x| x.as_str().map(String::from))
                        .collect()
                })
                .unwrap_or_default();
            for name in ["chuck", "jaws"] {
                if not_checked2.iter().any(|s| s == name) || not_checked.iter().any(|s| s == name) {
                    checked.retain(|s| s != name);
                    if !not_checked.iter().any(|s| s == name) {
                        not_checked.push(name.to_string());
                    }
                    if let Some(r) = c2.get("not_checked_reason").filter(|v| !v.is_null()) {
                        c1.entry("not_checked_reason".to_string())
                            .or_insert_with(|| r.clone());
                    }
                }
            }
            c1.insert(
                "checked".to_string(),
                Value::Array(checked.into_iter().map(Value::String).collect()),
            );
            c1.insert(
                "not_checked".to_string(),
                Value::Array(not_checked.into_iter().map(Value::String).collect()),
            );
        }

        if let Some(tt2) = v2.get("turning_target") {
            v1.insert("turning_target".to_string(), tt2.clone());
        }
    }

    let sub_dq = sub.get("data_quality").and_then(|v| v.as_object());
    if let Some(cjg) = sub_dq
        .and_then(|d| d.get("chuck_jaw_geometry"))
        .filter(|v| !v.is_null())
        .cloned()
    {
        if let Some(Value::Object(dq)) = result.get_mut("data_quality") {
            let entry = dq
                .entry("chuck_jaw_geometry".to_string())
                .or_insert_with(|| Value::Object(JsonMap::new()));
            if let Value::Object(m) = entry {
                m.insert("second_setup".to_string(), cjg);
            }
        }
    }
    if let Some(fgh) = sub_dq
        .and_then(|d| d.get("face_groove_holder"))
        .and_then(|v| v.as_object())
        .and_then(|o| o.get("assumed"))
        .and_then(|v| v.as_object())
        .cloned()
    {
        if let Some(Value::Object(dq)) = result.get_mut("data_quality") {
            let entry = dq
                .entry("face_groove_holder".to_string())
                .or_insert_with(|| serde_json::json!({"basis": "assumed", "assumed": {}}));
            if let Value::Object(m) = entry {
                if let Some(Value::Object(assumed)) = m.get_mut("assumed") {
                    for (k, v) in fgh {
                        assumed.insert(k, v);
                    }
                }
            }
        }
    }

    let limits = &split.limits;
    let setup1_boring = split
        .setup1_grip
        .as_ref()
        .and_then(|g| g.get("soft_jaws"))
        .and_then(|v| v.as_object())
        .and_then(|sj| val_f64(sj.get("boring_s")))
        .unwrap_or(0.0);
    let c2 = sub
        .get("cycle_time")
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    let c1_sanity = result
        .get("cycle_time")
        .and_then(|v| v.as_object())
        .and_then(|c| c.get("sanity_check"))
        .and_then(|v| v.as_object())
        .cloned();
    let c2_sanity = c2.get("sanity_check").and_then(|v| v.as_object()).cloned();
    let change: f64 = if !first_ops.is_empty()
        && !sub_ops.is_empty()
        && first_ops.last().and_then(|o| o.get("tool_key"))
            != sub_ops.first().and_then(|o| o.get("tool_key"))
    {
        6.0
    } else {
        0.0
    };
    let reclamp_s = val_f64(limits.get("reclamp_s")).unwrap_or(0.0);
    let work_zero_s = val_f64(limits.get("work_zero_s")).unwrap_or(0.0);
    let c1_total = val_f64(
        result
            .get("cycle_time")
            .and_then(|v| v.as_object())
            .and_then(|c| c.get("total_s")),
    )
    .unwrap_or(0.0);
    let c2_total = val_f64(c2.get("total_s")).unwrap_or(0.0);
    let first_s = c1_total;
    let second_s = c2_total + reclamp_s + change;

    if let Some(sub_v2d) = sub_side.view_2d.take() {
        let mut entry = JsonMap::new();
        entry.insert("data".to_string(), Value::Object(sub_v2d));
        entry.insert("gap_s".to_string(), Value::from(reclamp_s + change));
        side.view_2d_second = Some(entry);
    }

    let boring_s = split
        .grip
        .get("soft_jaws")
        .and_then(|v| v.as_object())
        .and_then(|sj| val_f64(sj.get("boring_s")))
        .unwrap_or(0.0);
    let tool_count = result
        .get("tools")
        .and_then(|v| v.as_array())
        .map(|a| a.len())
        .unwrap_or(0);
    if let Some(Value::Object(c1)) = result.get_mut("cycle_time") {
        for key in ["cutting_s", "rapid_s", "inspection_s", "tailstock_s"] {
            if c1.contains_key(key) || c2.contains_key(key) {
                let sum = val_f64(c1.get(key)).unwrap_or(0.0) + val_f64(c2.get(key)).unwrap_or(0.0);
                c1.insert(key.to_string(), Value::from(py_round(sum, 6)));
            }
        }
        let tc = val_f64(c1.get("tool_change_s")).unwrap_or(0.0)
            + val_f64(c2.get("tool_change_s")).unwrap_or(0.0)
            + change;
        c1.insert("tool_change_s".to_string(), Value::from(tc));
        c1.insert(
            "total_s".to_string(),
            Value::from(py_round(first_s + second_s, 6)),
        );
        c1.insert(
            "per_setup_s".to_string(),
            serde_json::json!({
                "turning": py_round(first_s, 6),
                ss::SETUP_ID: py_round(second_s, 6)
            }),
        );
        let mut ss_ct = JsonMap::new();
        ss_ct.insert("reclamp_s".to_string(), Value::from(reclamp_s));
        ss_ct.insert("work_zero_s".to_string(), Value::from(work_zero_s));
        ss_ct.insert(
            "source".to_string(),
            limits.get("path").cloned().unwrap_or(Value::Null),
        );
        if split.grip.contains_key("soft_jaws") {
            ss_ct.insert("jaw_boring_s".to_string(), Value::from(boring_s));
        }
        if setup1_boring != 0.0 {
            ss_ct.insert(
                "setup_1_jaw_boring_s".to_string(),
                Value::from(setup1_boring),
            );
        }
        c1.insert("second_setup".to_string(), Value::Object(ss_ct));
        let est =
            15.0 + 3.0 * (tool_count as f64) + (work_zero_s + boring_s + setup1_boring) / 60.0;
        c1.insert(
            "setup_estimate_min".to_string(),
            Value::from(py_round(est, 6)),
        );
    }

    _second_setup_rate(result, c1_sanity.as_ref(), c2_sanity.as_ref())?;
    Ok(())
}

// py: lathe_cam/v1_engine.py::_second_setup_rate @ 971b504f3e5b
pub fn _second_setup_rate(
    result: &mut JsonMap<String, Value>,
    first: Option<&JsonMap<String, Value>>,
    second: Option<&JsonMap<String, Value>>,
) -> ScResult<()> {
    let (Some(f), Some(s)) = (first, second) else {
        return Ok(());
    };
    let removed =
        val_f64(f.get("removed_mm3")).unwrap_or(0.0) + val_f64(s.get("removed_mm3")).unwrap_or(0.0);
    let cutting =
        val_f64(f.get("cutting_s")).unwrap_or(0.0) + val_f64(s.get("cutting_s")).unwrap_or(0.0);
    let r1 = f.get("plausible_range_cm3_min").and_then(|v| v.as_array());
    let r2 = s.get("plausible_range_cm3_min").and_then(|v| v.as_array());
    let lo1 = r1.and_then(|a| val_f64(a.first())).unwrap_or(0.0);
    let hi1 = r1.and_then(|a| val_f64(a.get(1))).unwrap_or(0.0);
    let lo2 = r2.and_then(|a| val_f64(a.first())).unwrap_or(0.0);
    let hi2 = r2.and_then(|a| val_f64(a.get(1))).unwrap_or(0.0);
    let lower = lo1.min(lo2);
    let upper = hi1.max(hi2);
    let rate = if cutting > 0.0 {
        Some(0.06 * removed / cutting)
    } else {
        None
    };
    let ok = removed <= 1e-3 || rate.is_some_and(|r| r.is_finite() && lower <= r && r <= upper);
    let mut f_copy = f.clone();
    f_copy.insert("setup_id".to_string(), Value::String("turning".to_string()));
    let mut s_copy = s.clone();
    s_copy.insert(
        "setup_id".to_string(),
        Value::String("second_setup".to_string()),
    );
    let mut sanity = f.clone();
    sanity.insert("ok".to_string(), Value::Bool(ok));
    sanity.insert("removed_mm3".to_string(), Value::from(removed));
    sanity.insert("cutting_s".to_string(), Value::from(cutting));
    sanity.insert(
        "removal_rate_cm3_min".to_string(),
        rate.map(Value::from).unwrap_or(Value::Null),
    );
    sanity.insert(
        "plausible_range_cm3_min".to_string(),
        serde_json::json!([lower, upper]),
    );
    sanity.insert(
        "per_setup".to_string(),
        Value::Array(vec![Value::Object(f_copy), Value::Object(s_copy)]),
    );
    if let Some(Value::Object(ct)) = result.get_mut("cycle_time") {
        ct.insert("sanity_check".to_string(), Value::Object(sanity.clone()));
    }
    _rate_verdict(result, &sanity)?;
    Ok(())
}

// py: lathe_cam/v1_engine.py::_setup_figures @ 6e5fd34b672d
pub fn _setup_figures(result: &mut JsonMap<String, Value>) {
    let per_setup: IndexMap<String, Value> = result
        .get("cycle_time")
        .and_then(|v| v.as_object())
        .and_then(|ct| ct.get("per_setup_s"))
        .and_then(|v| v.as_object())
        .map(|m| m.iter().map(|(k, v)| (k.clone(), v.clone())).collect())
        .unwrap_or_default();
    let kinds: IndexMap<String, Value> = result
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .filter_map(|op| {
                    let o = op.as_object()?;
                    Some((
                        o.get("op_id")?.as_str()?.to_string(),
                        o.get("kind").cloned().unwrap_or(Value::Null),
                    ))
                })
                .collect()
        })
        .unwrap_or_default();
    if let Some(Value::Array(setups)) = result.get_mut("setups") {
        for setup_val in setups.iter_mut() {
            let Some(setup) = setup_val.as_object_mut() else {
                continue;
            };
            let ops: Vec<Value> = setup
                .get("operation_ids")
                .and_then(|v| v.as_array())
                .map(|arr| {
                    arr.iter()
                        .filter_map(|x| x.as_str())
                        .map(|op_id| {
                            serde_json::json!({
                                "op_id": op_id,
                                "kind": kinds.get(op_id).cloned().unwrap_or(Value::Null)
                            })
                        })
                        .collect()
                })
                .unwrap_or_default();
            setup.insert("operations".to_string(), Value::Array(ops));
            let sid = setup.get("setup_id").and_then(|v| v.as_str()).unwrap_or("");
            setup.insert(
                "seconds".to_string(),
                per_setup.get(sid).cloned().unwrap_or(Value::Null),
            );
        }
    }
}

// py: lathe_cam/v1_engine.py::_setup1_final_ids @ 1a3be9e39423
pub fn _setup1_final_ids(
    final_features: &[JsonMap<String, Value>],
    setup1: &[JsonMap<String, Value>],
) -> Vec<JsonMap<String, Value>> {
    let same = |f: &JsonMap<String, Value>, g: &JsonMap<String, Value>| -> bool {
        if f.get("kind") != g.get("kind") || f.get("side") != g.get("side") {
            return false;
        }
        let a = points_zr_of(f);
        let b = points_zr_of(g);
        if !a.is_empty() || !b.is_empty() {
            return a.len() == b.len()
                && a.iter()
                    .zip(b.iter())
                    .all(|(p, q)| sc_py::py_hypot(p.0 - q.0, p.1 - q.1) < 1e-6);
        }
        let f_pre = f
            .get("feature_id")
            .and_then(|v| v.as_str())
            .unwrap_or("")
            .split(':')
            .next()
            .unwrap_or("");
        let g_pre = g
            .get("feature_id")
            .and_then(|v| v.as_str())
            .unwrap_or("")
            .split(':')
            .next()
            .unwrap_or("");
        f_pre == g_pre
            && ["z0_mm", "z1_mm", "diameter_min_mm", "diameter_max_mm"]
                .iter()
                .all(|k| {
                    (val_f64(f.get(*k)).unwrap_or(0.0) - val_f64(g.get(*k)).unwrap_or(0.0)).abs()
                        < 1e-6
                })
    };

    let mut number: i64 = 0;
    let mut max_num: i64 = -1;
    for g in setup1 {
        if let Some(fid) = g.get("feature_id").and_then(|v| v.as_str()) {
            if let Some(tail) = fid.rsplit(':').next() {
                if !tail.is_empty() && tail.chars().all(|c| c.is_ascii_digit()) {
                    if let Ok(n) = tail.parse::<i64>() {
                        if n > max_num {
                            max_num = n;
                        }
                    }
                }
            }
        }
    }
    number = number.max(max_num + 1);

    let mut used: BTreeSet<String> = BTreeSet::new();
    let mut out: Vec<Option<JsonMap<String, Value>>> = Vec::with_capacity(final_features.len());
    for f in final_features {
        let matched = setup1.iter().find(|g| {
            let gid = g.get("feature_id").and_then(|v| v.as_str()).unwrap_or("");
            !used.contains(gid) && same(f, g)
        });
        if let Some(m) = matched {
            let gid = m
                .get("feature_id")
                .and_then(|v| v.as_str())
                .unwrap_or("")
                .to_string();
            let mut copy = f.clone();
            copy.insert("feature_id".to_string(), Value::String(gid.clone()));
            used.insert(gid);
            out.push(Some(copy));
        } else {
            out.push(None);
        }
    }
    let mut result = Vec::with_capacity(final_features.len());
    for (i, f) in final_features.iter().enumerate() {
        if let Some(matched) = out[i].take() {
            result.push(matched);
            continue;
        }
        let mut fid = f
            .get("feature_id")
            .and_then(|v| v.as_str())
            .unwrap_or("")
            .to_string();
        if used.contains(&fid) {
            let pre = fid.split(':').next().unwrap_or("");
            fid = format!("{pre}:relief:0:{number}");
            number += 1;
        }
        used.insert(fid.clone());
        let mut copy = f.clone();
        copy.insert("feature_id".to_string(), Value::String(fid));
        result.push(copy);
    }
    result
}

/// Output of `_part_grooves`: `(geometry, section, features, request, grooves)`.
pub type PartGroovesResult = (
    StepGeometry,
    SectionModel,
    Vec<JsonMap<String, Value>>,
    JsonMap<String, Value>,
    Vec<JsonMap<String, Value>>,
);

// py: lathe_cam/v1_engine.py::_part_grooves @ a44105f414e6
#[allow(clippy::too_many_arguments)]
pub fn _part_grooves(
    geometry: &StepGeometry,
    section: &SectionModel,
    features: &[JsonMap<String, Value>],
    request: &JsonMap<String, Value>,
    corner_choices: &[JsonMap<String, Value>],
    machine: &JsonMap<String, Value>,
    material: &str,
    result: &mut JsonMap<String, Value>,
    index: Option<&GeometryIndex<'_>>,
    feature_id_map_out: &mut Option<IndexMap<String, String>>,
    setup2_items: &[JsonMap<String, Value>],
    split: Option<&SplitState>,
) -> ScResult<Option<PartGroovesResult>> {
    let mat_val = request
        .get("material")
        .cloned()
        .unwrap_or_else(|| Value::String(material.to_string()));
    let mut run_grooves = || -> Result<PartGroovesResult, pg::GrooveError> {
        let groove_err = |msg: String| pg::GrooveError::new(msg, Some(""), Vec::new(), None, None);
        let rows = tool_rows(machine).map_err(|e| groove_err(e.message().to_string()))?;
        let blades = pg::groove_blades(&rows, &mat_val);
        let (mut choices, setup2_reliefs) = _setup2_relief_choices(corner_choices, split, &blades)?;
        let stale = pg::unmatched_relief_choices(features, &choices);
        if !stale.is_empty() {
            let ids: Vec<String> = stale
                .iter()
                .filter_map(|c| {
                    c.get("feature_id")
                        .and_then(|v| v.as_str())
                        .map(String::from)
                })
                .collect();
            let fids: Vec<Value> = ids.iter().cloned().map(Value::String).collect();
            let base = warning_message("corner_choice_not_applied").unwrap_or("");
            let w = result_issue(
                "corner_choice_not_applied",
                "warning",
                &format!("{base} {}.", ids.join(", ")),
                &fids,
                None,
                None,
                None,
            );
            push_json_array_item(result, "warnings", Value::Object(w));
            choices.retain(|c| !stale.contains(c));
        }
        let mut grooves = pg::corner_relief_grooves(features, &choices, &blades)?;
        let req_threads = request
            .get("threads")
            .and_then(|v| v.as_array())
            .cloned()
            .unwrap_or_default();
        let (thread_grooves, mut threads) = pg::thread_grooves(
            &req_threads,
            features,
            request.get("options").and_then(|v| v.as_object()),
        )?;
        let std_profiles = request
            .get("options")
            .and_then(|v| v.as_object())
            .and_then(|o| o.get("standard_thread_profiles"))
            .and_then(|v| v.as_bool())
            == Some(true);
        let setup2_vals: Vec<Value> = setup2_items.iter().cloned().map(Value::Object).collect();
        let mut later = if !setup2_vals.is_empty() && std_profiles {
            pg::setup2_runout_grooves(&setup2_vals, features)?
        } else {
            Vec::new()
        };
        later.extend(setup2_reliefs);
        grooves.extend(thread_grooves);
        grooves = pg::merge_grooves(&grooves);
        let finish_rows =
            if catalogue_allowed(request).map_err(|e| groove_err(e.message().to_string()))? {
                let mut m = machine.clone();
                m.insert("tool_pool".to_string(), Value::Null);
                Some(tool_rows(&m).map_err(|e| groove_err(e.message().to_string()))?)
            } else {
                None
            };
        let reliefs = pg::standard_reliefs(
            features,
            &rows,
            request,
            &Value::String(material.to_string()),
            finish_rows.as_deref(),
        );
        threads = pg::threads_before_reliefs(&threads, &reliefs);
        grooves.extend(reliefs);

        let mut centres = pg::standard_centre_holes(features, &rows, request);
        if !centres.is_empty() {
            if let Some(idx) = index {
                let links = idx.section_links(section);
                for change in &mut centres {
                    let bore_fid = change
                        .get("bore_feature_id")
                        .and_then(|v| v.as_str())
                        .unwrap_or("");
                    if let Some(bore) = features
                        .iter()
                        .find(|f| f.get("feature_id").and_then(|v| v.as_str()) == Some(bore_fid))
                    {
                        let mut face_set: BTreeSet<i64> = BTreeSet::new();
                        for wall in pg::hole_walls(features, bore) {
                            if let Some(edges) = wall.get("source_edges").and_then(|v| v.as_array())
                            {
                                for e in edges {
                                    if let Some(ek) = e.as_str() {
                                        if let Some(fs) = links.get(ek) {
                                            for &fid in fs {
                                                face_set.insert(fid);
                                            }
                                        }
                                    }
                                }
                            }
                        }
                        change.insert(
                            "face_ids".to_string(),
                            Value::Array(face_set.into_iter().map(Value::from).collect()),
                        );
                    }
                }
            }
        }
        grooves.extend(centres);

        let mut req_out = request.clone();
        req_out.insert("threads".to_string(), Value::Array(threads));
        if grooves.is_empty() {
            return Ok((
                geometry.clone(),
                section.clone(),
                features.to_vec(),
                req_out,
                later,
            ));
        }
        let target = pg::cut_grooves(geometry, &grooves).map_err(|e| groove_err(e.message))?;
        let (new_sec, changed, _pts) =
            recognize_uploaded_part(&target).map_err(|e| groove_err(e.message().to_string()))?;
        *feature_id_map_out = Some(pg::kept_feature_ids(features, &changed)?);
        grooves.extend(later);
        Ok((target, new_sec, changed, req_out, grooves))
    };

    match run_grooves() {
        Ok(res) => Ok(Some(res)),
        Err(exc) => {
            if exc.code.is_empty() {
                _block(
                    result,
                    "turning_geometry_unresolved",
                    Some(&format!("The groove change failed: {}", exc.message)),
                    &[],
                    None,
                    None,
                    None,
                )?;
            } else {
                let code = if blocker_message(&exc.code).is_some() {
                    exc.code.as_str()
                } else {
                    "invalid_request"
                };
                let reason = exc
                    .detail
                    .as_deref()
                    .filter(|s| !s.is_empty())
                    .unwrap_or(&exc.code);
                let vals = if exc.values.is_empty() {
                    None
                } else {
                    Some(Value::Object(exc.values.clone()))
                };
                let tool_role = if exc.detail.is_some() && code == "tool_missing_for_feature" {
                    Some("groove_external")
                } else {
                    None
                };
                _block(
                    result,
                    code,
                    Some(&exc.message),
                    &exc.feature_ids,
                    Some(reason),
                    vals.as_ref(),
                    tool_role,
                )?;
            }
            Ok(None)
        }
    }
}

// py: lathe_cam/v1_engine.py::_setup2_relief_choices @ c6d10df6dafc
pub fn _setup2_relief_choices(
    corner_choices: &[JsonMap<String, Value>],
    split: Option<&SplitState>,
    blades: &[JsonMap<String, Value>],
) -> Result<(Vec<JsonMap<String, Value>>, Vec<JsonMap<String, Value>>), pg::GrooveError> {
    let Some(sp) = split else {
        return Ok((corner_choices.to_vec(), Vec::new()));
    };
    let Some(layout) = sp.layout.as_ref() else {
        return Ok((corner_choices.to_vec(), Vec::new()));
    };
    if !corner_choices
        .iter()
        .any(|c| c.get("choice").and_then(|v| v.as_str()) == Some("relief_groove"))
    {
        return Ok((corner_choices.to_vec(), Vec::new()));
    }
    let fill_end = val_f64(layout.get("fill_end_mm")).unwrap_or(0.0);
    let final_feats = &sp.final_features;
    let corners: IndexMap<String, (f64, f64)> = _sharp_external_corners(final_feats)
        .into_iter()
        .filter_map(|(_a, b, pt)| Some((b.get("feature_id")?.as_str()?.to_string(), pt)))
        .collect();
    let late: Vec<JsonMap<String, Value>> = corner_choices
        .iter()
        .filter(|c| {
            c.get("choice").and_then(|v| v.as_str()) == Some("relief_groove")
                && c.get("feature_id")
                    .and_then(|v| v.as_str())
                    .and_then(|fid| corners.get(fid))
                    .is_some_and(|pt| pt.0 < fill_end - 1e-6)
        })
        .cloned()
        .collect();
    if late.is_empty() {
        return Ok((corner_choices.to_vec(), Vec::new()));
    }
    let grooves: Vec<JsonMap<String, Value>> =
        pg::corner_relief_grooves(final_feats, &late, blades)?
            .into_iter()
            .map(|mut g| {
                g.insert(
                    "setup".to_string(),
                    Value::String("second_setup".to_string()),
                );
                g
            })
            .collect();
    let kept: Vec<JsonMap<String, Value>> = corner_choices
        .iter()
        .filter(|c| !late.contains(c))
        .cloned()
        .collect();
    Ok((kept, grooves))
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn same_physical_setup_tool_matches_shared_holder_and_insert_across_roles() {
        let s1_finish = json!({
            "tool_key": "inv_od_finish_btjnl2525m16_tnmg160404_m",
            "assembly_id": "od_face_tnmg_stainless",
            "role": "od_finish",
            "source": "d2o_inventory",
            "station": 7,
            "offset_number": 7,
            "holder_iso": "BTJNL 2525-M16",
            "insert_iso": "TNMG160404",
            "holder_item_id": "d2220c2c-d099-44ad-a6e9-1fb6b4beeb8b",
            "insert_item_id": "c6cea092-39aa-4131-9c0a-8f8235ecb109",
            "hand": "L",
            "nose_radius_mm": 0.4,
            "tip_direction": 3
        });
        let s2_rough = json!({
            "tool_key": "inv_od_rough_btjnl2525m16_tnmg160404_m",
            "assembly_id": "od_face_tnmg_stainless",
            "role": "od_rough",
            "source": "d2o_inventory",
            "station": 1,
            "offset_number": 1,
            "holder_iso": "BTJNL 2525-M16",
            "insert_iso": "TNMG160404",
            "holder_item_id": "d2220c2c-d099-44ad-a6e9-1fb6b4beeb8b",
            "insert_item_id": "c6cea092-39aa-4131-9c0a-8f8235ecb109",
            "hand": "L",
            "nose_radius_mm": 0.4,
            "tip_direction": 3
        });
        let other_holder = json!({
            "tool_key": "inv_od_rough_mcbnr2525_cnmg120408_p",
            "assembly_id": "od_rough_cnmg_steel",
            "role": "od_rough",
            "source": "d2o_inventory",
            "station": 1,
            "offset_number": 1,
            "holder_iso": "MCBNR 2525",
            "insert_iso": "CNMG120408",
            "holder_item_id": "11111111-1111-1111-1111-111111111111",
            "insert_item_id": "22222222-2222-2222-2222-222222222222",
            "hand": "R",
            "nose_radius_mm": 0.8,
            "tip_direction": 3
        });
        assert!(same_physical_setup_tool(
            s1_finish.as_object().unwrap(),
            s2_rough.as_object().unwrap()
        ));
        assert!(!same_physical_setup_tool(
            s1_finish.as_object().unwrap(),
            other_holder.as_object().unwrap()
        ));
    }
}
