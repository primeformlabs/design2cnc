//! Part 2 of `lathe_cam/v1_engine.py`: tip direction warnings/conflicts, tool references,
//! inventory tools, machine profile, stock selection, cut/plate blank decisions, tailstock
//! decisions/targets, and planning blockers.

use std::collections::{BTreeMap, BTreeSet};

use d2cnc_classifier::models::StepGeometry;
use sc_py::{py_round, IndexMap, JsonMap, PyFloat, ScError, ScResult, Value};

use crate::bar_stock::{listed_bar_diameters, required_bar_diameter, RADIAL_ALLOWANCE_MM};
use crate::cam_resources::{finite, ToolContract};
use crate::hex_stock::select_across_flats;
use crate::holding::owned_sockets;
use crate::inventory_tools::{owned_tool_rows, parse_tools};
use crate::machine::load_machine;
use crate::machine_layout::AXIAL_ROLES;
use crate::material_regions::SectionModel;
use crate::plate_blank as pb;
use crate::post_syntec::{validate_program_number_range, DEFAULT_PROGRAM_NUMBER_RANGE};
use crate::procurable_tools::{tool_rows, tool_rows_arc, tool_rows_by_id_arc};
use crate::result_v1::{clean_tool_attempts, clean_values, result_issue};
use crate::sawn_blank as sb;
use crate::second_setup as ss;
use crate::tailstock as ts;
use crate::thread_cycle::machine_spindle_max_rpm;
use crate::tool_availability::{build_pool, job_cost_inputs, CATALOGUE};
use crate::tool_inventory::{ignored_items, insert_items_for, owned_turning_rows, parse_inventory};
use crate::tool_tip::{
    hand_rule_tip, physical_key, tip_family, tip_offset, tool_tip, PROGRAMMED_POINT,
};
use crate::uploaded_turning::{
    _quantity, development_configuration, recognize_uploaded_part, replace_assumption,
};

use super::part_01::{_apply_d2o_tool_limits, _block, _tip_direction_problems};
use super::part_03::{_apply_machine_layout, _apply_quote_turret, _check_tool_side};
use super::part_04::{_holding_block, _missing_machine_data, _owned_tool_ids, _spindle_max_rpm};
use super::{
    blocker_message, current_skipped_routes, fmt_g, points_zr_of, push_json_array_item,
    reason_message, val_f64, val_i64_strict, warning_message, RunSideState, SplitState,
    TailstockTargets, _CentreDrillMissing, BLADE_ROLES, GROOVE_ROLES,
};

// py: lathe_cam/v1_engine.py::_hand_mismatch_warnings @ da16263e0c27
pub fn _hand_mismatch_warnings(
    result: &mut JsonMap<String, Value>,
    rows: &IndexMap<String, JsonMap<String, Value>>,
    stations: &IndexMap<String, JsonMap<String, Value>>,
) {
    for (aid, supplied) in stations {
        let empty = JsonMap::new();
        let row = rows.get(aid).unwrap_or(&empty);
        let (tip_opt, basis) = tool_tip(row);
        let rule = hand_rule_tip(row);
        if basis != Some("d2o_tooling") {
            continue;
        }
        let (Some(tip), Some((rule_tip, _))) = (tip_opt, rule) else {
            continue;
        };
        if rule_tip == tip {
            continue;
        }
        let st_str = supplied
            .get("station")
            .and_then(|v| v.as_i64())
            .map(|n| n.to_string())
            .unwrap_or_else(|| "None".to_string());
        let mut warning = result_issue(
            "tip_direction_hand_mismatch",
            "warning",
            &format!(
                "The station tip direction {tip} of {aid} (station {st_str}) is not the tip direction {rule_tip} of its holder hand on this machine. The program uses the station value {tip}; check the tool record."
            ),
            &[],
            None,
            None,
            None,
        );
        warning.insert("assembly_id".to_string(), Value::String(aid.clone()));
        let mut vals = JsonMap::new();
        vals.insert(
            "station".to_string(),
            supplied.get("station").cloned().unwrap_or(Value::Null),
        );
        vals.insert("station_tip_direction".to_string(), Value::from(tip));
        vals.insert("hand_rule_tip_direction".to_string(), Value::from(rule_tip));
        warning.insert(
            "values".to_string(),
            Value::Object(clean_values(Some(&Value::Object(vals)))),
        );
        push_json_array_item(result, "warnings", Value::Object(warning));
    }
}

// py: lathe_cam/v1_engine.py::_tip_direction_conflict @ e847e0731647
pub fn _tip_direction_conflict(result: &mut JsonMap<String, Value>) -> ScResult<bool> {
    #[derive(Clone, PartialEq, Eq, Hash)]
    enum GroupKey {
        Station(i64),
        Offset(i64, i64),
        Tool(String, String),
    }

    let tools_list: Vec<JsonMap<String, Value>> = result
        .get("tools")
        .and_then(|v| v.as_array())
        .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();

    let mut groups: IndexMap<
        (GroupKey, Vec<&'static str>),
        IndexMap<String, JsonMap<String, Value>>,
    > = IndexMap::new();
    for row in &tools_list {
        let tool_key = row
            .get("tool_key")
            .and_then(|v| v.as_str())
            .unwrap_or("")
            .to_string();
        let mut keys: Vec<(GroupKey, Vec<&'static str>)> = Vec::new();
        if let Some(st) = val_i64_strict(row.get("station")) {
            keys.push((
                GroupKey::Station(st),
                vec!["tip_direction", "reference_point"],
            ));
            if let Some(off) = val_i64_strict(row.get("offset_number")) {
                keys.push((
                    GroupKey::Offset(st, off),
                    vec!["tip_direction", "reference_point"],
                ));
            }
        }
        let mut fake = JsonMap::new();
        fake.insert("role".to_string(), Value::String("od_finish".to_string()));
        if let Some(h) = row.get("holder_iso") {
            fake.insert("holder_iso".to_string(), h.clone());
        }
        if let Some(i) = row.get("insert_iso") {
            fake.insert("insert_iso".to_string(), i.clone());
        }
        if let Some((h, i)) = physical_key(&fake) {
            keys.push((
                GroupKey::Tool(h, i),
                vec!["tip_direction", "reference_point", "nose_radius_mm"],
            ));
        }
        for gk in keys {
            groups
                .entry(gk)
                .or_default()
                .insert(tool_key.clone(), row.clone());
        }
    }

    for ((gkey, fields), members) in &groups {
        if members.len() < 2 {
            continue;
        }
        for &field in fields {
            let mut seen: Vec<Value> = Vec::new();
            for row in members.values() {
                if let Some(v) = row.get(field).filter(|v| !v.is_null()) {
                    if !seen.contains(v) {
                        seen.push(v.clone());
                    }
                }
            }
            if seen.len() < 2 {
                continue;
            }
            let mut sorted_members: Vec<(&String, &JsonMap<String, Value>)> =
                members.iter().collect();
            sorted_members.sort_by(|a, b| a.0.cmp(b.0));
            let names = sorted_members
                .iter()
                .map(|(k, r)| {
                    let v = r
                        .get(field)
                        .map(|val| match val {
                            Value::String(s) => s.clone(),
                            Value::Null => "None".to_string(),
                            other => other.to_string(),
                        })
                        .unwrap_or_else(|| "None".to_string());
                    format!("{k} {field} {v}")
                })
                .collect::<Vec<_>>()
                .join(", ");
            let (where_text, vals_opt) = match gkey {
                GroupKey::Station(st) => {
                    let mut m = JsonMap::new();
                    m.insert("station".to_string(), Value::from(*st));
                    (format!("station {st}"), Some(Value::Object(m)))
                }
                GroupKey::Offset(st, off) => {
                    let mut m = JsonMap::new();
                    m.insert("station".to_string(), Value::from(*st));
                    (format!("station {st} offset {off}"), Some(Value::Object(m)))
                }
                GroupKey::Tool(_, _) => ("one holder and insert".to_string(), None),
            };
            if let Some(Value::Object(ver)) = result.get_mut("verification") {
                ver.insert(
                    "tool_offsets".to_string(),
                    serde_json::json!({"result": "fail", "scope": "one_offset_per_physical_tool"}),
                );
            }
            _block(
                result,
                "tip_direction_conflict",
                Some(&format!(
                    "The plan has two records with another {field} for {where_text}: {names}. The machine has one offset for each tool."
                )),
                &[],
                Some("tip_direction_conflict"),
                vals_opt.as_ref(),
                None,
            )?;
            return Ok(true);
        }
    }

    if !tools_list.is_empty() {
        if let Some(Value::Object(ver)) = result.get_mut("verification") {
            ver.insert(
                "tool_offsets".to_string(),
                serde_json::json!({"result": "pass", "scope": "one_offset_per_physical_tool"}),
            );
        }
    }
    Ok(false)
}

// py: lathe_cam/v1_engine.py::_record_d2o_tips @ 47410b3e1675
pub fn _record_d2o_tips(
    machine: &mut JsonMap<String, Value>,
    request: &JsonMap<String, Value>,
    mut result: Option<&mut JsonMap<String, Value>>,
) -> ScResult<()> {
    let Some(tooling) = request.get("tooling").and_then(|v| v.as_object()) else {
        return Ok(());
    };
    let mut listed: Vec<JsonMap<String, Value>> = Vec::new();
    for name in ["stations", "spares"] {
        if let Some(arr) = tooling.get(name).and_then(|v| v.as_array()) {
            for item in arr {
                if let Some(obj) = item.as_object() {
                    listed.push(obj.clone());
                }
            }
        }
    }
    if listed.is_empty() {
        return Ok(());
    }
    let mut probe_machine = machine.clone();
    probe_machine.insert("tool_pool".to_string(), Value::Null);
    let rows = tool_rows_by_id_arc(&probe_machine)?;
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
        item.get("tool_key")
            .and_then(|v| v.as_str())
            .and_then(|k| keys.get(k).cloned())
    };

    let mut tips: IndexMap<String, i64> = IndexMap::new();
    for item in &listed {
        let Some(aid) = assembly_id(item) else {
            continue;
        };
        let role = rows
            .get(&aid)
            .and_then(|r| r.get("role"))
            .and_then(|v| v.as_str())
            .unwrap_or("");
        if let Some((f0, f1)) = tip_family(role) {
            if let Some(td) = val_i64_strict(item.get("tip_direction")) {
                if td == f0 || td == f1 {
                    tips.entry(aid).or_insert(td);
                }
            }
        }
    }

    let mut by_key: IndexMap<(String, String), BTreeSet<i64>> = IndexMap::new();
    for (aid, &tip) in &tips {
        if let Some(row) = rows.get(aid) {
            if let Some(pk) = physical_key(row) {
                by_key.entry(pk).or_default().insert(tip);
            }
        }
    }
    for (aid, row) in rows.iter() {
        if tips.contains_key(aid) {
            continue;
        }
        if let Some(pk) = physical_key(row) {
            if let Some(set) = by_key.get(&pk) {
                if set.len() == 1 {
                    tips.insert(aid.clone(), *set.iter().next().unwrap());
                }
            }
        }
    }
    if !tips.is_empty() {
        let mut tip_map = JsonMap::new();
        for (k, v) in tips {
            tip_map.insert(k, Value::from(v));
        }
        machine.insert("d2o_tip_directions".to_string(), Value::Object(tip_map));
    }

    let mut excluded: JsonMap<String, Value> = JsonMap::new();
    for problem in _tip_direction_problems(&listed, &rows, &assembly_id) {
        let Some(aid) = problem
            .get("assembly_id")
            .and_then(|v| v.as_str())
            .map(String::from)
        else {
            continue;
        };
        if excluded.contains_key(&aid) || !rows.contains_key(&aid) {
            continue;
        }
        let msg = problem
            .get("message")
            .and_then(|v| v.as_str())
            .unwrap_or("");
        let mut warning = result_issue(
            "tip_direction_tool_excluded",
            "warning",
            &format!("{msg} The plan does not use this tool."),
            &[],
            None,
            None,
            None,
        );
        warning.insert("assembly_id".to_string(), Value::String(aid.clone()));
        warning.insert(
            "values".to_string(),
            Value::Object(clean_values(problem.get("values"))),
        );
        if let Some(res) = result.as_deref_mut() {
            push_json_array_item(res, "warnings", Value::Object(warning));
        }
        excluded.insert(aid, Value::Object(problem));
    }
    if !excluded.is_empty() {
        machine.insert("tip_excluded_tools".to_string(), Value::Object(excluded));
    }
    Ok(())
}

// py: lathe_cam/v1_engine.py::_tool_reference @ dadfe131cdea
pub fn _tool_reference(contract: &ToolContract) -> (Option<String>, Option<Value>) {
    let Some(val_str) = contract.reference_point.value.as_str() else {
        return (None, None);
    };
    let parameters = &contract.cutting.parameters;
    let outline = parameters
        .get("cutting_polygon")
        .or_else(|| parameters.get("profile_zr_mm"))
        .map(|d| &d.value);
    if tip_offset(Some(contract)).is_some() {
        return (Some(PROGRAMMED_POINT.to_string()), None);
    }
    let role_str = contract.role.as_deref().unwrap_or("");
    if AXIAL_ROLES.contains(&role_str) {
        return (Some("drill_tip".to_string()), None);
    }
    if BLADE_ROLES.contains(&role_str) && contract.cutting.representation == "polygon_zr" {
        if let Some(arr) = outline.and_then(|v| v.as_array()) {
            if !arr.is_empty() {
                let pts: Vec<Value> = arr
                    .iter()
                    .filter_map(|p| {
                        let pair = p.as_array()?;
                        if pair.len() < 2 {
                            return None;
                        }
                        let z = pair[0].as_f64()?;
                        let r = pair[1].as_f64()?;
                        Some(serde_json::json!([py_round(z, 6), py_round(r, 6)]))
                    })
                    .collect();
                if !pts.is_empty() {
                    return (Some("blade_corner".to_string()), Some(Value::Array(pts)));
                }
            }
        }
    }
    (Some(val_str.to_string()), None)
}

// py: lathe_cam/v1_engine.py::_tool_references @ f50b2a6a1c6d
pub fn _tool_references<'a>(
    result: &mut JsonMap<String, Value>,
    contracts: impl IntoIterator<Item = &'a ToolContract>,
) {
    let mut points: IndexMap<String, (String, Option<Value>)> = IndexMap::new();
    for contract in contracts {
        if let Some(ref aid) = contract.assembly_id {
            if !points.contains_key(aid) {
                let (pt_opt, outline) = _tool_reference(contract);
                if let Some(pt) = pt_opt {
                    points.insert(aid.clone(), (pt, outline));
                }
            }
        }
    }
    if let Some(Value::Array(tools)) = result.get_mut("tools") {
        for row_val in tools.iter_mut() {
            let Some(row) = row_val.as_object_mut() else {
                continue;
            };
            if row.get("reference_point").is_some_and(|v| !v.is_null()) {
                continue;
            }
            let pt = row
                .get("assembly_id")
                .and_then(|v| v.as_str())
                .and_then(|k| points.get(k))
                .or_else(|| {
                    row.get("tool_key")
                        .and_then(|v| v.as_str())
                        .and_then(|k| points.get(k))
                });
            if let Some((ref_pt, outline)) = pt {
                row.insert("reference_point".to_string(), Value::String(ref_pt.clone()));
                if let Some(ol) = outline {
                    row.insert("cutting_outline_zr_mm".to_string(), ol.clone());
                }
            }
        }
    }
}

// py: lathe_cam/v1_engine.py::_apply_d2o_blade_radii @ f85de19ad6ba
pub fn _apply_d2o_blade_radii(
    rows: &mut IndexMap<String, JsonMap<String, Value>>,
    tooling: &JsonMap<String, Value>,
) -> ScResult<()> {
    let Some(inventory) = parse_inventory(Some(tooling))? else {
        return Ok(());
    };
    for row in rows.values_mut() {
        let role = row.get("role").and_then(|v| v.as_str()).unwrap_or("");
        if !GROOVE_ROLES.contains(&role) || val_f64(row.get("nose_radius_mm")).is_some() {
            continue;
        }
        let mut radii: BTreeSet<PyFloat> = BTreeSet::new();
        for item in insert_items_for(row, None, &inventory).unwrap_or_default() {
            let specs = item.get("specs").and_then(|v| v.as_object());
            let val_opt = specs.and_then(|s| {
                s.get("nose_radius_mm")
                    .filter(|v| !v.is_null())
                    .or_else(|| s.get("corner_radius_mm").filter(|v| !v.is_null()))
            });
            let Some(v) = val_opt else {
                continue;
            };
            let item_id = item
                .get("item_id")
                .and_then(|x| x.as_str())
                .unwrap_or("None");
            let num = val_f64(Some(v)).ok_or_else(|| {
                ScError::ValueError(format!(
                    "tooling.inventory.inserts radius of {item_id} must be a positive finite number."
                ))
            })?;
            if !finite(&Value::from(num)) || num <= 0.0 {
                return Err(ScError::ValueError(format!(
                    "tooling.inventory.inserts radius of {item_id} must be a positive finite number."
                )));
            }
            radii.insert(PyFloat(num));
        }
        if radii.len() == 1 {
            let r = radii.into_iter().next().unwrap().0;
            row.insert("nose_radius_mm".to_string(), Value::from(r));
            row.insert(
                "nose_radius_source".to_string(),
                Value::String("d2o_inventory".to_string()),
            );
        }
    }
    Ok(())
}

// py: lathe_cam/v1_engine.py::_add_inventory_tools @ 58c65dbbb012
pub fn _add_inventory_tools(
    machine: &mut JsonMap<String, Value>,
    request: &JsonMap<String, Value>,
    mut result: Option<&mut JsonMap<String, Value>>,
) -> ScResult<()> {
    let (mut rows, unmatched) = if parse_tools(request.get("tooling"))?.is_empty() {
        (Vec::new(), Vec::new())
    } else {
        let mut probe_machine = machine.clone();
        probe_machine.insert("tool_pool".to_string(), Value::Null);
        let catalogue = tool_rows_arc(&probe_machine)?;
        owned_tool_rows(machine, request.get("tooling"), &catalogue)?
    };
    let existing_slice: Vec<Value> = machine
        .get("assemblies")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    let turning_rows = owned_turning_rows(
        request.get("tooling").and_then(Value::as_object),
        &existing_slice,
    )?;
    rows.extend(turning_rows);
    let table_val = machine
        .entry("assemblies".to_string())
        .or_insert_with(|| Value::Array(Vec::new()));
    if let Value::Array(table) = table_val {
        let mut index: IndexMap<String, usize> = IndexMap::new();
        for (i, item) in table.iter().enumerate() {
            if let Some(aid) = item
                .as_object()
                .and_then(|o| o.get("assembly_id"))
                .and_then(|v| v.as_str())
            {
                index.insert(aid.to_string(), i);
            }
        }
        for row in rows {
            if let Some(aid) = row
                .get("assembly_id")
                .and_then(|v| v.as_str())
                .map(String::from)
            {
                if let Some(&pos) = index.get(&aid) {
                    table[pos] = Value::Object(row);
                } else {
                    let pos = table.len();
                    index.insert(aid, pos);
                    table.push(Value::Object(row));
                }
            }
        }
    }

    if !unmatched.is_empty() {
        if let Some(res) = result.as_deref_mut() {
            let base = warning_message("inventory_tool_unmatched").unwrap_or("");
            let w = result_issue(
                "inventory_tool_unmatched",
                "warning",
                &format!("{base} {}.", unmatched.join(", ")),
                &[],
                None,
                None,
                None,
            );
            push_json_array_item(res, "warnings", Value::Object(w));
        }
    }

    let ignored = ignored_items(request.get("tooling").and_then(|v| v.as_object()));
    if !ignored.is_empty() {
        if let Some(res) = result.as_deref_mut() {
            let already = res
                .get("warnings")
                .and_then(|v| v.as_array())
                .is_some_and(|arr| {
                    arr.iter().any(|w| {
                        w.as_object()
                            .and_then(|o| o.get("code"))
                            .and_then(|c| c.as_str())
                            == Some("inventory_item_ignored")
                    })
                });
            if !already {
                let base = warning_message("inventory_item_ignored").unwrap_or("");
                let desc = ignored
                    .iter()
                    .map(|(_, item_id, cat)| {
                        let c = match cat {
                            Value::String(s) => s.clone(),
                            Value::Null => "None".to_string(),
                            other => other.to_string(),
                        };
                        format!("{item_id} ({c})")
                    })
                    .collect::<Vec<_>>()
                    .join(", ");
                let w = result_issue(
                    "inventory_item_ignored",
                    "warning",
                    &format!("{base} {desc}."),
                    &[],
                    None,
                    None,
                    None,
                );
                push_json_array_item(res, "warnings", Value::Object(w));
            }
        }
    }
    Ok(())
}

// py: lathe_cam/v1_engine.py::_machine_profile @ 3bae17f7d625
pub fn _machine_profile(
    request: &JsonMap<String, Value>,
    mut result: Option<&mut JsonMap<String, Value>>,
    max_tier: Option<i64>,
) -> ScResult<(JsonMap<String, Value>, JsonMap<String, Value>)> {
    let mut machine = load_machine(&crate::machine::default_machine_id())?;
    let supplied = request.get("machine").and_then(|v| v.as_object());
    if let Some(sup) = supplied {
        for (key, value) in sup {
            if key == "sockets" && (value.is_array() || value.is_object()) {
                continue;
            }
            if let (Some(src_obj), Some(Value::Object(dst_obj))) =
                (value.as_object(), machine.get_mut(key))
            {
                for (k, v) in src_obj {
                    dst_obj.insert(k.clone(), v.clone());
                }
            } else {
                machine.insert(key.clone(), value.clone());
            }
        }
        let max_d_opt = machine
            .get("envelope")
            .and_then(|v| v.as_object())
            .and_then(|e| e.get("max_turning_diameter_mm"))
            .cloned();
        if let Some(max_d) = max_d_opt {
            if let Some(Value::Object(env)) = machine.get_mut("envelope") {
                env.insert("max_turning_dia_mm".to_string(), max_d);
            }
        }
        if machine
            .get("spindle")
            .and_then(|v| v.as_object())
            .and_then(|s| s.get("max_rpm"))
            .is_some_and(|v| !v.is_null())
        {
            let max_rpm = machine_spindle_max_rpm(&machine)?;
            let env = machine
                .entry("envelope".to_string())
                .or_insert_with(|| Value::Object(JsonMap::new()));
            if let Value::Object(env_map) = env {
                env_map.insert("max_spindle_rpm".to_string(), Value::from(max_rpm));
            }
        }
    }

    let options = request
        .get("options")
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();

    let owned_sockets_val = supplied
        .and_then(|s| s.get("sockets"))
        .filter(|v| v.is_array() || v.is_object())
        .or_else(|| {
            options
                .get("sockets")
                .filter(|v| v.is_array() || v.is_object())
        });
    if let Some(owned) = owned_sockets_val {
        machine.insert(
            "sockets".to_string(),
            Value::Object(owned_sockets(Some(owned))),
        );
    }

    _apply_quote_turret(&mut machine, supplied, options.get("turret"))?;
    if let Some(side) = machine
        .get("turret")
        .and_then(|v| v.as_object())
        .and_then(|t| t.get("tool_side"))
        .filter(|v| !v.is_null())
    {
        _check_tool_side(side, "machine.turret.tool_side")?;
    }
    _apply_machine_layout(&mut machine, supplied, &options, result.as_deref_mut())?;

    let stated_ttc = supplied
        .and_then(|s| s.get("capabilities"))
        .and_then(|v| v.as_object())
        .and_then(|c| c.get("through_tool_coolant"))
        .and_then(|v| v.as_bool());
    if stated_ttc.is_none() {
        if let Some(opt_ttc) = options
            .get("through_tool_coolant")
            .and_then(|v| v.as_bool())
        {
            let caps = machine
                .entry("capabilities".to_string())
                .or_insert_with(|| Value::Object(JsonMap::new()));
            if let Value::Object(cap_map) = caps {
                cap_map.insert("through_tool_coolant".to_string(), Value::Bool(opt_ttc));
            }
        }
    }

    if let Some(lag) = options
        .get("threading_z_servo_time_constant_s")
        .filter(|v| !v.is_null())
    {
        let existing = machine
            .get("threading")
            .and_then(|v| v.as_object())
            .and_then(|t| t.get("z_servo_time_constant_s"))
            .filter(|v| !v.is_null());
        if existing.is_none() {
            let mut thr = machine
                .get("threading")
                .and_then(|v| v.as_object())
                .cloned()
                .unwrap_or_default();
            thr.insert("z_servo_time_constant_s".to_string(), lag.clone());
            machine.insert("threading".to_string(), Value::Object(thr));
        }
    }

    _apply_d2o_tool_limits(&mut machine, request)?;
    _add_inventory_tools(&mut machine, request, result.as_deref_mut())?;
    _record_d2o_tips(&mut machine, request, result.as_deref_mut())?;

    machine.insert(
        "job_cost".to_string(),
        Value::Object(job_cost_inputs(request)),
    );

    if let Some(tier) = max_tier {
        let (pool, unknown) = build_pool(&machine, request, tier)?;
        machine.insert("tool_pool".to_string(), Value::Object(pool));
        if let Some(res) = result.as_deref_mut() {
            for item in unknown {
                let aid = item
                    .get("assembly_id")
                    .and_then(|v| v.as_str())
                    .unwrap_or("None");
                let tk = item
                    .get("tool_key")
                    .and_then(|v| v.as_str())
                    .unwrap_or("None");
                let w = result_issue(
                    "d2o_tool_unknown",
                    "warning",
                    &format!(
                        "A D2O not-available tool is unknown: assembly_id={aid}, tool_key={tk}."
                    ),
                    &[],
                    None,
                    None,
                    None,
                );
                push_json_array_item(res, "warnings", Value::Object(w));
            }
        }
    }

    let sup_range = supplied.and_then(|s| s.get("program_number_range"));
    let is_empty_range =
        sup_range.is_none_or(|v| v.is_null() || v.as_array().is_some_and(|a| a.is_empty()));
    let number_range_val = if is_empty_range {
        if let Some(res) = result.as_deref_mut() {
            if supplied.is_some_and(|s| !s.is_empty()) {
                let msg = warning_message("program_number_range_defaulted").unwrap_or("");
                let w = result_issue(
                    "program_number_range_defaulted",
                    "warning",
                    msg,
                    &[],
                    None,
                    None,
                    None,
                );
                push_json_array_item(res, "warnings", Value::Object(w));
            }
        }
        serde_json::json!([
            DEFAULT_PROGRAM_NUMBER_RANGE.0,
            DEFAULT_PROGRAM_NUMBER_RANGE.1
        ])
    } else {
        sup_range.unwrap().clone()
    };
    let validated_range = validate_program_number_range(&number_range_val)?;
    machine.insert(
        "program_number_range".to_string(),
        serde_json::json!([validated_range[0], validated_range[1]]),
    );

    let mut config = development_configuration(Some(&machine))?;
    for key in ["x_travel_mm", "z_travel_mm"] {
        if let Some(val) = val_f64(
            machine
                .get("envelope")
                .and_then(|v| v.as_object())
                .and_then(|e| e.get(key)),
        ) {
            // config is replaced by the result: the old value is not read again.
            config = replace_assumption(config, &format!("machine.{key}"), &Value::from(val))?;
        }
    }
    if let Some(travel) = val_f64(
        machine
            .get("envelope")
            .and_then(|v| v.as_object())
            .and_then(|e| e.get("z_travel_mm")),
    ) {
        if let Some(Value::Object(prov)) = config.get_mut("provisional") {
            if let Some(Value::Object(pzm)) = prov.get_mut("planning_z_min_mm") {
                pzm.insert("value".to_string(), Value::from(-travel));
            }
        }
    }
    Ok((machine, config))
}

// py: lathe_cam/v1_engine.py::_select_stock @ d470adb4a540
#[allow(clippy::too_many_arguments)]
pub fn _select_stock(
    features: &[JsonMap<String, Value>],
    request: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    config: &JsonMap<String, Value>,
    result: &mut JsonMap<String, Value>,
    hex_geometry: Option<&JsonMap<String, Value>>,
    jaw_clearance: f64,
) -> ScResult<Option<JsonMap<String, Value>>> {
    let points: Vec<(f64, f64)> = features.iter().flat_map(points_zr_of).collect();
    if points.is_empty() {
        _block(
            result,
            "turning_geometry_unresolved",
            None,
            &[],
            None,
            None,
            None,
        )?;
        return Ok(None);
    }
    let spec = request
        .get("stock")
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    let options = request
        .get("options")
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    let form = spec
        .get("form")
        .and_then(|v| v.as_str())
        .unwrap_or("round_bar");
    if !matches!(form, "round_bar" | "hex_bar") {
        _block(
            result,
            "invalid_request",
            Some("Only round_bar and verified hex_bar stock are supported."),
            &[],
            None,
            None,
            None,
        )?;
        return Ok(None);
    }
    let mut radial = val_f64(spec.get("radial_allowance_mm"))
        .or_else(|| val_f64(options.get("radial_allowance_mm")))
        .unwrap_or(RADIAL_ALLOWANCE_MM);
    let face = val_f64(spec.get("face_allowance_mm"))
        .or_else(|| val_f64(options.get("face_allowance_mm")))
        .unwrap_or(2.0);
    let scrap = val_f64(spec.get("parting_scrap_mm"))
        .or_else(|| val_f64(options.get("parting_scrap_mm")))
        .unwrap_or(2.0);
    if !radial.is_finite()
        || radial < 0.0
        || !face.is_finite()
        || face < 0.0
        || !scrap.is_finite()
        || scrap < 0.0
    {
        return Err(ScError::ValueError(
            "stock allowances must be finite and nonnegative".to_string(),
        ));
    }
    let max_r = points.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
    let mut required = required_bar_diameter(2.0 * max_r, radial);
    let fixed = spec.get("fixed_diameter_mm").filter(|v| !v.is_null());
    let mut across: Option<f64> = None;
    let mut diameters: Vec<f64> = Vec::new();
    let diameter_opt: Option<f64> = if form == "hex_bar" {
        let Some(hex_g) = hex_geometry else {
            _block(
                result,
                "turning_geometry_unresolved",
                Some("The source hex stock section is unresolved."),
                &[],
                None,
                None,
                None,
            )?;
            return Ok(None);
        };
        match select_across_flats(&spec, hex_g) {
            Ok(af) => {
                across = Some(af);
                let d = 2.0 * af / 3.0_f64.sqrt();
                radial = 0.0;
                required = d;
                Some(d)
            }
            Err(exc) => {
                let mut vals = JsonMap::new();
                if let Some(af_req) = hex_g.get("across_flats_mm") {
                    vals.insert("required_across_flats_mm".to_string(), af_req.clone());
                }
                _block(
                    result,
                    "stock_size_unavailable",
                    Some(exc.message()),
                    &[],
                    Some("hex_stock_size_unavailable"),
                    Some(&Value::Object(vals)),
                    None,
                )?;
                return Ok(None);
            }
        }
    } else if let Some(fix_v) = fixed {
        val_f64(Some(fix_v))
    } else {
        let avail_opt: Option<Vec<f64>> = spec
            .get("available_diameters_mm")
            .and_then(|v| v.as_array())
            .map(|arr| arr.iter().filter_map(|x| val_f64(Some(x))).collect());
        diameters = listed_bar_diameters(avail_opt.as_deref());
        diameters.iter().copied().find(|&d| d + 1e-6 >= required)
    };

    let Some(diameter) = diameter_opt.filter(|d| d.is_finite() && *d + 1e-6 >= required) else {
        let mut vals = JsonMap::new();
        vals.insert("required_diameter_mm".to_string(), Value::from(required));
        vals.insert(
            "part_diameter_mm".to_string(),
            Value::from(required - 2.0 * radial),
        );
        vals.insert("radial_allowance_mm".to_string(), Value::from(radial));
        if let Some(f) = val_f64(fixed) {
            vals.insert("fixed_diameter_mm".to_string(), Value::from(f));
        } else if let Some(&last_d) = diameters.last() {
            vals.insert("max_available_diameter_mm".to_string(), Value::from(last_d));
        }
        _block(
            result,
            "stock_size_unavailable",
            Some(&format!(
                "The part needs a bar of at least {required:.3} mm diameter including the radial allowance."
            )),
            &[],
            Some("stock_size_unavailable"),
            Some(&Value::Object(vals)),
            None,
        )?;
        return Ok(None);
    };

    let parting = config
        .get("tools")
        .and_then(|v| v.as_object())
        .and_then(|tools| {
            tools.values().find_map(|v| {
                let t = v.as_object()?;
                if t.get("role").and_then(|r| r.as_str()) == Some("partoff") {
                    if let Some(gw) = _quantity(t, "groove_width_mm").and_then(|q| q.as_f64()) {
                        if gw != 0.0 {
                            return Some(gw);
                        }
                    }
                }
                None
            })
        });
    let Some(parting_w) = parting else {
        _block(
            result,
            "tool_missing_for_feature",
            Some("No parting tool is configured."),
            &[],
            Some("parting_tool_missing"),
            None,
            Some("partoff"),
        )?;
        return Ok(None);
    };
    let parting_allowance = parting_w + scrap;
    let env = machine.get("envelope").and_then(|v| v.as_object());
    let mut grip = val_f64(env.and_then(|e| e.get("preferred_bar_grip_mm")))
        .filter(|&v| v != 0.0)
        .unwrap_or(22.0);
    let chuck = machine.get("chuck").and_then(|v| v.as_object());
    let min_grip_val = chuck
        .and_then(|c| c.get("min_grip_length_mm"))
        .filter(|v| !v.is_null())
        .or_else(|| env.and_then(|e| e.get("min_chuck_grip_length_mm")));
    let min_grip = match min_grip_val {
        None => 12.0,
        Some(v) => {
            let n = val_f64(Some(v)).ok_or_else(|| {
                ScError::ValueError(
                    "Chuck minimum grip length must be finite and positive".to_string(),
                )
            })?;
            if !n.is_finite() || n <= 0.0 {
                return Err(ScError::ValueError(
                    "Chuck minimum grip length must be finite and positive".to_string(),
                ));
            }
            n
        }
    };
    grip = grip.max(min_grip);

    let jaw_set = chuck
        .and_then(|c| c.get("jaw_set"))
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty());
    let ranges: Vec<&JsonMap<String, Value>> = if let Some(js) = jaw_set {
        chuck
            .and_then(|c| c.get("grip_ranges"))
            .and_then(|v| v.as_array())
            .map(|arr| {
                arr.iter()
                    .filter_map(|r| r.as_object())
                    .filter(|r| r.get("kind").and_then(|v| v.as_str()) == Some(js))
                    .collect()
            })
            .unwrap_or_default()
    } else {
        Vec::new()
    };
    for r in &ranges {
        let lo = val_f64(r.get("min_diameter_mm"));
        let hi = val_f64(r.get("max_diameter_mm"));
        let valid = match (lo, hi) {
            (Some(a), Some(b)) => a.is_finite() && b.is_finite() && a > 0.0 && b > 0.0 && a <= b,
            _ => false,
        };
        if !valid {
            return Err(ScError::ValueError(
                "Chuck grip ranges must have finite positive ordered diameters".to_string(),
            ));
        }
    }
    if !ranges.is_empty()
        && !ranges.iter().any(|r| {
            let lo = val_f64(r.get("min_diameter_mm")).unwrap();
            let hi = val_f64(r.get("max_diameter_mm")).unwrap();
            lo <= diameter && diameter <= hi
        })
    {
        let min_d = ranges
            .iter()
            .filter_map(|r| val_f64(r.get("min_diameter_mm")))
            .fold(f64::INFINITY, f64::min);
        let max_d = ranges
            .iter()
            .filter_map(|r| val_f64(r.get("max_diameter_mm")))
            .fold(f64::NEG_INFINITY, f64::max);
        let vals = serde_json::json!({
            "grip_diameter_mm": diameter,
            "min_grip_diameter_mm": min_d,
            "max_grip_diameter_mm": max_d,
        });
        _block(
            result,
            "fixture_required",
            Some(&format!(
                "The selected chuck jaws cannot hold the {} mm bar. A jig, fixture, or different qualified jaws are required.",
                fmt_g(diameter)
            )),
            &[],
            None,
            Some(&vals),
            None,
        )?;
        return Ok(None);
    }

    let z_min = points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let z_max = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
    let length = z_max - z_min + face + parting_allowance + grip + jaw_clearance;

    let mut stock_row = JsonMap::new();
    stock_row.insert("form".to_string(), Value::String(form.to_string()));
    stock_row.insert(
        "diameter_mm".to_string(),
        Value::from(py_round(diameter, 6)),
    );
    stock_row.insert("length_mm".to_string(), Value::from(py_round(length, 6)));
    stock_row.insert("grip_mm".to_string(), Value::from(grip));
    stock_row.insert(
        "parting_allowance_mm".to_string(),
        Value::from(parting_allowance),
    );
    stock_row.insert("radial_allowance_mm".to_string(), Value::from(radial));
    stock_row.insert("face_allowance_mm".to_string(), Value::from(face));
    stock_row.insert(
        "largest_part_diameter_mm".to_string(),
        Value::from(py_round(2.0 * max_r, 6)),
    );
    stock_row.insert(
        "required_diameter_mm".to_string(),
        Value::from(py_round(required, 6)),
    );
    if let Some(af) = across {
        stock_row.insert("across_flats_mm".to_string(), Value::from(af));
        if let Some(na) = hex_geometry.and_then(|h| h.get("normal_angle_rad")) {
            stock_row.insert("normal_angle_rad".to_string(), na.clone());
        }
    }
    if jaw_clearance > 0.0 {
        stock_row.insert("jaw_clearance_mm".to_string(), Value::from(jaw_clearance));
    }
    result.insert("stock".to_string(), Value::Object(stock_row));

    let max_d = val_f64(env.and_then(|e| {
        e.get("max_turning_diameter_mm")
            .or_else(|| e.get("max_turning_dia_mm"))
    }));
    let max_l = val_f64(env.and_then(|e| e.get("max_turning_length_mm")));
    if max_d.is_some_and(|md| diameter > md) || max_l.is_some_and(|ml| length > ml) {
        let too_wide = max_d.is_some_and(|md| diameter > md);
        let mut vals = JsonMap::new();
        vals.insert("bar_diameter_mm".to_string(), Value::from(diameter));
        vals.insert("stock_length_mm".to_string(), Value::from(length));
        if let Some(md) = max_d {
            vals.insert("max_turning_diameter_mm".to_string(), Value::from(md));
        }
        if let Some(ml) = max_l {
            vals.insert("max_turning_length_mm".to_string(), Value::from(ml));
        }
        let msg = if too_wide {
            format!(
                "The {} mm bar is larger than the {} mm maximum turning diameter.",
                fmt_g(diameter),
                fmt_g(max_d.unwrap())
            )
        } else {
            format!(
                "The {length:.1} mm stock is longer than the {} mm maximum turning length.",
                fmt_g(max_l.unwrap())
            )
        };
        _block(
            result,
            "exceeds_machine_envelope",
            Some(&msg),
            &[],
            Some(if too_wide {
                "bar_diameter_exceeds_machine"
            } else {
                "stock_length_exceeds_machine"
            }),
            Some(&Value::Object(vals)),
            None,
        )?;
        return Ok(None);
    }

    let mut stock = JsonMap::new();
    stock.insert(
        "kind".to_string(),
        Value::String(if across.is_some() {
            "hex_bar".to_string()
        } else {
            "cylinder".to_string()
        }),
    );
    stock.insert("radius_mm".to_string(), Value::from(diameter / 2.0));
    stock.insert(
        "z_min_mm".to_string(),
        Value::from(z_min - parting_allowance - grip - jaw_clearance),
    );
    stock.insert("z_max_mm".to_string(), Value::from(z_max + face));
    stock.insert(
        "frame_id".to_string(),
        Value::String("original_step".to_string()),
    );
    if let Some(af) = across {
        stock.insert("across_flats_mm".to_string(), Value::from(af));
        if let Some(na) = hex_geometry.and_then(|h| h.get("normal_angle_rad")) {
            stock.insert("normal_angle_rad".to_string(), na.clone());
        }
    } else if radial <= 1e-9 {
        stock.insert("allow_as_supplied_od".to_string(), Value::Bool(true));
    }
    Ok(Some(stock))
}

/// Outcome of `_cut_blank_decision` (matches Python's `None` / `False` / `dict`).
#[derive(Debug, Clone)]
pub enum CutBlankOutcome {
    BarPartOff,
    Blocked,
    Decision(JsonMap<String, Value>),
}

// py: lathe_cam/v1_engine.py::_cut_blank_decision @ f7a830ebe0b4
#[allow(clippy::too_many_arguments)]
pub fn _cut_blank_decision(
    features: &[JsonMap<String, Value>],
    request: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    config: &JsonMap<String, Value>,
    result: &mut JsonMap<String, Value>,
    side: &mut RunSideState,
    material: &Value,
    family: Option<&str>,
    hex_geometry: Option<&JsonMap<String, Value>>,
    zones: &[JsonMap<String, Value>],
    two_setups_ok: bool,
) -> ScResult<CutBlankOutcome> {
    let mut probe = JsonMap::new();
    probe.insert("blockers".to_string(), Value::Array(Vec::new()));
    probe.insert("stock".to_string(), Value::Null);
    let Some(stock) = _select_stock(
        features,
        request,
        machine,
        config,
        &mut probe,
        hex_geometry,
        0.0,
    )?
    else {
        return Ok(CutBlankOutcome::BarPartOff);
    };
    let catalogue_tier = machine
        .get("tool_pool")
        .and_then(|v| v.as_object())
        .and_then(|p| p.get("max_tier"))
        .and_then(|v| v.as_i64())
        .unwrap_or(0)
        >= CATALOGUE;
    let owned_set = if catalogue_tier {
        None
    } else {
        Some(_owned_tool_ids(machine, request)?)
    };
    let part_off = sb::owned_blade_reach(
        features,
        &stock,
        config,
        machine,
        material,
        owned_set.as_ref(),
        zones,
    )?;
    let plates = match pb::inputs(request) {
        Ok(p) => p,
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
            return Ok(CutBlankOutcome::Blocked);
        }
    };
    if let (Some(plates_map), None, Some(po_map)) =
        (plates.as_ref(), hex_geometry, part_off.as_ref())
    {
        if pb::disc_shape(features) {
            if let Some(chosen) = _priced_blank_decision(
                features,
                request,
                machine,
                config,
                result,
                side,
                &probe,
                &stock,
                po_map,
                plates_map,
                material,
                family,
                two_setups_ok,
            )? {
                return Ok(match chosen {
                    None => CutBlankOutcome::BarPartOff,
                    Some(dec) => CutBlankOutcome::Decision(dec),
                });
            }
        }
    }
    let Some(po_map) = part_off else {
        return Ok(CutBlankOutcome::BarPartOff);
    };
    if po_map.get("reaches").and_then(|v| v.as_bool()) == Some(true) {
        return Ok(CutBlankOutcome::BarPartOff);
    }
    result.insert("slice_for_blade_reach".to_string(), Value::Bool(true));
    let (items_opt, grip_init, grip_path) =
        match (sb::saws(request), sb::grip_length(request, machine)) {
            (Ok(it), Ok((g, gp))) => (it, g, gp),
            (Err(exc), _) | (_, Err(exc)) => {
                _block(
                    result,
                    "invalid_request",
                    Some(exc.message()),
                    &[],
                    None,
                    None,
                    None,
                )?;
                return Ok(CutBlankOutcome::Blocked);
            }
        };
    let Some(items) = items_opt else {
        return Ok(CutBlankOutcome::BarPartOff);
    };
    let (saw, seconds) = match sb::choose_saw(&items, &stock, family)? {
        Ok(pair) => pair,
        Err(reason) => {
            let msg = sb::unavailable_message(reason, &items, &stock, family)?;
            let vals = sb::unavailable_values(reason, &items, &po_map);
            _block(
                result,
                "saw_unavailable",
                Some(&msg),
                &[],
                Some(reason),
                Some(&Value::Object(vals)),
                None,
            )?;
            return Ok(CutBlankOutcome::Blocked);
        }
    };
    if hex_geometry.is_some() {
        _block(
            result,
            "second_setup_required",
            Some("The engine plans a cut slice only from a round bar."),
            &[],
            Some("sawn_slice_unsupported"),
            po_map.get("values"),
            None,
        )?;
        return Ok(CutBlankOutcome::Blocked);
    }
    let zs: Vec<f64> = features
        .iter()
        .flat_map(points_zr_of)
        .map(|p| p.0)
        .collect();
    let z_min = zs.iter().copied().fold(f64::INFINITY, f64::min);
    let z_max = zs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let corner = sb::corner_margin(config, machine, material)?;
    let face = val_f64(
        probe
            .get("stock")
            .and_then(|v| v.as_object())
            .and_then(|s| s.get("face_allowance_mm")),
    )
    .unwrap_or(2.0);
    let jaw_grip = match ss::settings(request) {
        Ok(limits) => {
            sb::soft_jaw_grip(&limits, z_max - z_min, sb::face_stock(&saw, face)?, corner)
        }
        Err(_) => None,
    };
    let grip = jaw_grip.or(grip_init);
    let Some(grip_mm) = grip else {
        _block(
            result,
            "machine_profile_incomplete",
            Some(&format!(
                "The machine profile has no value for: {grip_path}. Record it in D2O Setup."
            )),
            &[],
            Some("sawn_slice_grip_length_missing"),
            po_map.get("values"),
            None,
        )?;
        return Ok(CutBlankOutcome::Blocked);
    };
    let plan = sb::slice_plan_for_features(features, (z_min, z_max), face, grip_mm, &saw, corner)?;
    let mut dec = JsonMap::new();
    dec.insert("saw".to_string(), Value::Object(saw));
    dec.insert("seconds".to_string(), Value::from(seconds));
    dec.insert("grip_mm".to_string(), Value::from(grip_mm));
    dec.insert("plan".to_string(), Value::Object(plan));
    dec.insert("part_off".to_string(), Value::Object(po_map));
    dec.insert(
        "bar_radius_mm".to_string(),
        stock.get("radius_mm").cloned().unwrap_or(Value::Null),
    );
    Ok(CutBlankOutcome::Decision(dec))
}

// py: lathe_cam/v1_engine.py::_blank_grip @ 1c851c1acc2b
pub fn _blank_grip(
    request: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    limits: Option<&JsonMap<String, Value>>,
    length: f64,
    side_1: f64,
    corner: f64,
) -> ScResult<Option<f64>> {
    let (grip, _path) = sb::grip_length(request, machine)?;
    if let Some(lim) = limits {
        if let Some(jaw_grip) = sb::soft_jaw_grip(lim, length, side_1, corner) {
            return Ok(Some(jaw_grip));
        }
    }
    Ok(grip)
}

// py: lathe_cam/v1_engine.py::_priced_blank_decision @ 4bf10872244a
#[allow(clippy::too_many_arguments)]
pub fn _priced_blank_decision(
    features: &[JsonMap<String, Value>],
    request: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    config: &JsonMap<String, Value>,
    result: &mut JsonMap<String, Value>,
    side: &mut RunSideState,
    probe: &JsonMap<String, Value>,
    stock: &JsonMap<String, Value>,
    part_off: &JsonMap<String, Value>,
    plates: &JsonMap<String, Value>,
    material: &Value,
    family: Option<&str>,
    two_setups_ok: bool,
) -> ScResult<Option<Option<JsonMap<String, Value>>>> {
    let missing_keys: Vec<String> = plates
        .get("missing")
        .and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .filter_map(|x| x.as_str().map(String::from))
                .collect()
        })
        .unwrap_or_default();
    if !missing_keys.is_empty() {
        let base = warning_message("plate_blank_inputs_missing").unwrap_or("");
        let w = result_issue(
            "plate_blank_inputs_missing",
            "warning",
            &format!("{base} {}.", missing_keys.join(", ")),
            &[],
            None,
            None,
            None,
        );
        push_json_array_item(result, "warnings", Value::Object(w));
        return Ok(None);
    }
    let zs: Vec<f64> = features
        .iter()
        .flat_map(points_zr_of)
        .map(|p| p.0)
        .collect();
    let z_min = zs.iter().copied().fold(f64::INFINITY, f64::min);
    let z_max = zs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let (length, part_diameter) = pb::part_size(features);
    let density = val_f64(plates.get("density_g_cm3")).unwrap_or(0.0);
    let volume = pb::part_volume(features);
    let removal = pb::removal_rate(material, Some(machine));
    let probe_stock = probe.get("stock").and_then(|v| v.as_object());
    let face = val_f64(probe_stock.and_then(|s| s.get("face_allowance_mm"))).unwrap_or(2.0);
    let radial = val_f64(probe_stock.and_then(|s| s.get("radial_allowance_mm"))).unwrap_or(1.5);
    let corner = sb::corner_margin(config, machine, material)?;
    let quantity = val_f64(
        machine
            .get("job_cost")
            .and_then(|v| v.as_object())
            .and_then(|jc| jc.get("quantity")),
    )
    .filter(|&q| q > 0.0)
    .unwrap_or(1.0);
    let limits = ss::settings(request).ok();
    let stock_radius = val_f64(stock.get("radius_mm")).unwrap_or(0.0);
    let bar_d = 2.0 * stock_radius;
    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();

    if part_off.get("reaches").and_then(|v| v.as_bool()) == Some(true) {
        let bar_length = val_f64(probe_stock.and_then(|s| s.get("length_mm"))).unwrap_or(0.0);
        let grip_mm = val_f64(probe_stock.and_then(|s| s.get("grip_mm"))).unwrap_or(0.0);
        let turned = bar_length - grip_mm;
        let inner_r = val_f64(part_off.get("inner_radius_mm")).unwrap_or(0.0);
        rows.push(pb::route_estimate(
            sb::BAR_PART_OFF,
            plates,
            pb::bar_mass(bar_d, bar_length, density),
            val_f64(plates.get("bar_rate_inr_per_kg")),
            0.0,
            None,
            pb::bar_volume(bar_d, turned) - volume,
            removal,
            pb::part_off_seconds(material, stock_radius, inner_r, _spindle_max_rpm(machine)?),
            0.0,
        ));
    } else {
        rows.push(pb::unavailable(
            sb::BAR_PART_OFF,
            "parting_reach_insufficient",
            JsonMap::new(),
        ));
    }

    let two_setup_reason: Option<&str> = if !two_setups_ok {
        Some("sawn_slice_unsupported")
    } else if limits
        .as_ref()
        .is_none_or(|l| !ss::missing_times(l).is_empty())
    {
        Some("second_setup_times_missing")
    } else {
        None
    };
    let second_s = if two_setup_reason.is_some() {
        0.0
    } else {
        let lim = limits.as_ref().unwrap();
        let reclamp = val_f64(lim.get("reclamp_s")).unwrap_or(0.0);
        let wz = val_f64(lim.get("work_zero_s")).unwrap_or(0.0);
        reclamp + wz / quantity
    };

    let held = |diameter: f64| -> Option<&'static str> {
        let lim = limits.as_ref()?;
        let ranges = lim.get("soft_ranges").and_then(|v| v.as_array())?;
        if lim.get("soft_jaw_blank").is_some_and(|v| !v.is_null()) && !ranges.is_empty() {
            let ok = ranges.iter().any(|r| {
                let obj = match r.as_object() {
                    Some(o) => o,
                    None => return false,
                };
                let lo = val_f64(obj.get("min_diameter_mm")).unwrap_or(0.0);
                let hi = val_f64(obj.get("max_diameter_mm")).unwrap_or(0.0);
                lo - 1e-6 <= diameter && diameter <= hi + 1e-6
            });
            if !ok {
                return Some("sawn_slice_grip_diameter_out_of_range");
            }
        }
        None
    };

    let mut decisions: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();

    // Bar slice (sawn_blank_v1)
    let items_opt = match sb::saws(request) {
        Ok(it) => it,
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
            return Ok(None);
        }
    };
    let saw_res = match items_opt.as_ref() {
        Some(it) => sb::choose_saw(it, stock, family)?,
        None => Err("saw_missing"),
    };
    let mut reason: Option<&str> = two_setup_reason.or_else(|| match &saw_res {
        Err(r) => Some(*r),
        Ok(_) => held(bar_d),
    });
    let mut slice_grip = None;
    if reason.is_none() {
        let (saw, _) = saw_res.as_ref().unwrap();
        slice_grip = _blank_grip(
            request,
            machine,
            limits.as_ref(),
            length,
            sb::face_stock(saw, face)?,
            corner,
        )?;
        if slice_grip.is_none() {
            reason = Some("sawn_slice_grip_length_missing");
        }
    }
    if let Some(r) = reason {
        rows.push(pb::unavailable(sb::SAWN_SLICE, r, JsonMap::new()));
    } else {
        let (saw, seconds) = saw_res.unwrap();
        let grip = slice_grip.unwrap();
        let plan = sb::slice_plan_for_features(features, (z_min, z_max), face, grip, &saw, corner)?;
        let bar_len = val_f64(plan.get("bar_length_mm")).unwrap_or(0.0);
        let slice_len = val_f64(plan.get("slice_length_mm")).unwrap_or(0.0);
        let mut row = pb::route_estimate(
            sb::SAWN_SLICE,
            plates,
            pb::bar_mass(bar_d, bar_len, density),
            val_f64(plates.get("bar_rate_inr_per_kg")),
            seconds,
            val_f64(saw.get("rate_inr_per_hour")),
            pb::bar_volume(bar_d, slice_len) - volume,
            removal,
            None,
            second_s,
        );
        if let Some(sid) = saw.get("id") {
            row.insert("saw_id".to_string(), sid.clone());
        }
        rows.push(row);
        let mut dec = JsonMap::new();
        dec.insert("saw".to_string(), Value::Object(saw));
        dec.insert("seconds".to_string(), Value::from(seconds));
        dec.insert("grip_mm".to_string(), Value::from(grip));
        dec.insert("plan".to_string(), Value::Object(plan));
        dec.insert("part_off".to_string(), Value::Object(part_off.clone()));
        dec.insert("bar_radius_mm".to_string(), Value::from(stock_radius));
        decisions.insert(sb::SAWN_SLICE.to_string(), dec);
    }

    // Plate blank
    let mut pb_reason: Option<&str> = two_setup_reason;
    let mut pb_grip = None;
    if pb_reason.is_none() {
        pb_grip = _blank_grip(request, machine, limits.as_ref(), length, face, corner)?;
        if pb_grip.is_none() {
            pb_reason = Some("sawn_slice_grip_length_missing");
        }
    }
    let mut chosen_blank: Option<JsonMap<String, Value>> = None;
    if pb_reason.is_none() {
        let env = machine.get("envelope").and_then(|v| v.as_object());
        let max_d = val_f64(env.and_then(|e| {
            e.get("max_turning_diameter_mm")
                .or_else(|| e.get("max_turning_dia_mm"))
        }));
        match pb::choose_blank(
            plates,
            length,
            part_diameter,
            face,
            radial,
            pb_grip.unwrap(),
            corner,
            family,
            max_d,
        )? {
            Ok(blank) => {
                let bd = val_f64(blank.get("diameter_mm")).unwrap_or(0.0);
                pb_reason = held(bd);
                if pb_reason.is_none() {
                    chosen_blank = Some(blank);
                }
            }
            Err(r) => {
                pb_reason = Some(r);
            }
        }
    }
    if let Some(r) = pb_reason {
        rows.push(pb::unavailable(pb::PLATE_BLANK, r, JsonMap::new()));
    } else if let Some(blank) = chosen_blank {
        let thickness = val_f64(blank.get("thickness_mm")).unwrap_or(0.0);
        let bd = val_f64(blank.get("diameter_mm")).unwrap_or(0.0);
        let plan = pb::blank_plan((z_min, z_max), thickness, face);
        let plate_obj = blank.get("plate").and_then(|v| v.as_object());
        let cutter_obj = blank.get("cutter").and_then(|v| v.as_object());
        let mut row = pb::route_estimate(
            pb::PLATE_BLANK,
            plates,
            val_f64(blank.get("mass_kg")).unwrap_or(0.0),
            val_f64(plate_obj.and_then(|p| p.get("rate_inr_per_kg"))),
            val_f64(blank.get("seconds")).unwrap_or(0.0),
            val_f64(cutter_obj.and_then(|c| c.get("rate_inr_per_hour"))),
            pb::bar_volume(bd, thickness) - volume,
            removal,
            None,
            second_s,
        );
        row.insert("plate_thickness_mm".to_string(), Value::from(thickness));
        row.insert(
            "blank_diameter_mm".to_string(),
            Value::from(py_round(bd, 6)),
        );
        if let Some(cid) = cutter_obj.and_then(|c| c.get("id")) {
            row.insert("cutter_id".to_string(), cid.clone());
        }
        if let Some(m) = cutter_obj.and_then(|c| c.get("method")) {
            row.insert("method".to_string(), m.clone());
        }
        rows.push(row);
        let mut dec = JsonMap::new();
        dec.insert(
            "kind".to_string(),
            Value::String(pb::PLATE_BLANK.to_string()),
        );
        dec.insert("blank".to_string(), Value::Object(blank));
        dec.insert("grip_mm".to_string(), Value::from(pb_grip.unwrap()));
        dec.insert("plan".to_string(), Value::Object(plan));
        dec.insert("part_off".to_string(), Value::Object(part_off.clone()));
        dec.insert("bar_radius_mm".to_string(), Value::from(bd / 2.0));
        decisions.insert(pb::PLATE_BLANK.to_string(), dec);
    }

    let skipped = current_skipped_routes();
    if !skipped.is_empty() {
        rows = rows
            .into_iter()
            .map(|row| {
                let rname = row
                    .get("route")
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .to_string();
                let avail = row
                    .get("available")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(false);
                if avail && skipped.contains(&rname) {
                    pb::unavailable(&rname, "route_gave_no_program", JsonMap::new())
                } else {
                    row
                }
            })
            .collect();
    }

    let Some(chosen) = pb::cheapest(&rows) else {
        return Ok(None);
    };
    for row in &mut rows {
        let is_chosen = row.get("route").and_then(|v| v.as_str()) == Some(chosen.as_str());
        row.insert("chosen".to_string(), Value::Bool(is_chosen));
    }
    side.stock_routes = Some(rows);
    if part_off.get("reaches").and_then(|v| v.as_bool()) != Some(true) {
        result.insert("slice_for_blade_reach".to_string(), Value::Bool(true));
    }
    if chosen == sb::BAR_PART_OFF {
        Ok(Some(None))
    } else {
        Ok(Some(decisions.shift_remove(&chosen)))
    }
}

// py: lathe_cam/v1_engine.py::_sawn_split @ 696b6d404244
#[allow(clippy::too_many_arguments)]
pub fn _sawn_split(
    geometry: &StepGeometry,
    features: &[JsonMap<String, Value>],
    decision: &JsonMap<String, Value>,
    request: &JsonMap<String, Value>,
    result: &mut JsonMap<String, Value>,
    knurls: &[JsonMap<String, Value>],
    zones: &[JsonMap<String, Value>],
    outside: Option<&JsonMap<String, Value>>,
    max_rpm: Option<f64>,
) -> ScResult<Option<SplitState>> {
    let through: Vec<&JsonMap<String, Value>> = zones
        .iter()
        .filter(|z| z.get("kind").and_then(|v| v.as_str()) == Some("through"))
        .collect();
    if !knurls.is_empty() || through.len() > 1 {
        let fids: Vec<String> = zones
            .iter()
            .filter_map(|z| {
                z.get("feature_id")
                    .and_then(|v| v.as_str())
                    .map(String::from)
            })
            .collect();
        _block(
            result,
            "second_setup_required",
            Some("The engine plans a cut slice only for a part without a knurl and with one through-bore zone."),
            &fids,
            Some("sawn_slice_unsupported"),
            None,
            None,
        )?;
        return Ok(None);
    }
    let zone = through.first().copied().or_else(|| zones.first()).cloned();
    let limits = match ss::settings(request) {
        Ok(l) => l,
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
            return Ok(None);
        }
    };
    let inner = match &zone {
        None => val_f64(
            decision
                .get("part_off")
                .and_then(|v| v.as_object())
                .and_then(|p| p.get("inner_radius_mm")),
        )
        .unwrap_or(0.0),
        Some(z) => {
            if z.get("kind").and_then(|v| v.as_str()) == Some("through") {
                val_f64(z.get("throat_mm")).unwrap_or(0.0)
            } else {
                0.0
            }
        }
    };
    let plan = decision
        .get("plan")
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    let grip_mm = val_f64(decision.get("grip_mm")).unwrap_or(0.0);
    let bar_radius_mm = val_f64(decision.get("bar_radius_mm")).unwrap_or(0.0);

    let layout = (|| -> ScResult<JsonMap<String, Value>> {
        let held_features = if let Some(out_z) = outside {
            let fill = ss::setup1_fill(out_z, 0.0)?;
            let filled = ss::filled_target(geometry, &[fill], "sawn_slice_outside", &[])?;
            recognize_uploaded_part(&filled)?.1
        } else {
            features.to_vec()
        };
        sb::slice_layout(&held_features, &plan, grip_mm, bar_radius_mm, inner)
    })();
    let layout = match layout {
        Ok(l) => l,
        Err(exc) => {
            _block(
                result,
                "turning_geometry_unresolved",
                Some(&format!(
                    "The setup-1 target of the slice failed: {}",
                    exc.message()
                )),
                &[],
                Some("sawn_slice_target_failed"),
                None,
                None,
            )?;
            return Ok(None);
        }
    };

    let req_threads: Vec<JsonMap<String, Value>> = request
        .get("threads")
        .and_then(|v| v.as_array())
        .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let jaw_end_mm = val_f64(layout.get("jaw_end_mm"));
    let (grip_opt, missing, reason, values) = ss::holding(
        &limits,
        features,
        &req_threads,
        Some(grip_mm),
        max_rpm,
        jaw_end_mm,
    )?;
    let Some(grip) = grip_opt else {
        _holding_block(result, &[], reason.as_deref(), &missing, &values)?;
        return Ok(None);
    };
    let times = ss::missing_times(&limits);
    if !times.is_empty() {
        _block(
            result,
            "machine_profile_incomplete",
            Some(&format!(
                "The second setup time has no machine value for: {}. Record it in D2O Setup.",
                times.join(", ")
            )),
            &[],
            Some("second_setup_times_missing"),
            None,
            None,
        )?;
        _missing_machine_data(result, &times);
        return Ok(None);
    }

    let built = (|| -> ScResult<(StepGeometry, SectionModel, Vec<JsonMap<String, Value>>, Vec<Vec<(f64, f64)>>)> {
        let mut fills = vec![sb::setup1_fill(&layout)?];
        fills.extend(ss::zone_fills(zones)?);
        if let Some(out_z) = outside {
            fills.push(ss::setup1_fill(out_z, 0.0)?);
        }
        let target = ss::filled_target(geometry, &fills, "sawn_slice_setup1", &[])?;
        let (section1, features1, _pts) = recognize_uploaded_part(&target)?;
        if !ss::back_zones(&features1).is_empty()
            || (outside.is_some() && ss::outside_zone(&features1).is_some())
        {
            return Err(ScError::ValueError(
                "The setup-1 target keeps a back-end zone.".to_string(),
            ));
        }
        let grip_len = val_f64(grip.get("length_mm")).unwrap_or(0.0)
            + val_f64(grip.get("front_gap_mm")).unwrap_or(0.0);
        let planning_fill = vec![sb::setup2_planning_fill(features, &layout, Some(grip_len))?];
        Ok((target, section1, features1, planning_fill))
    })();
    let (target, section1, features1, planning_fill) = match built {
        Ok(b) => b,
        Err(exc) => {
            _block(
                result,
                "turning_geometry_unresolved",
                Some(&format!(
                    "The setup-1 target of the slice failed: {}",
                    exc.message()
                )),
                &[],
                Some("sawn_slice_target_failed"),
                None,
                None,
            )?;
            return Ok(None);
        }
    };

    let (grip1, reason1, values1) = sb::setup1_holding(&limits, &layout, max_rpm)?;
    if let Some(r1) = reason1 {
        let gd = val_f64(values1.get("grip_diameter_mm")).unwrap_or(0.0);
        _block(
            result,
            "second_setup_required",
            Some(&format!(
                "No soft jaw range in the machine data holds the {} mm bar of the slice.",
                fmt_g(gd)
            )),
            &[],
            Some(r1),
            Some(&Value::Object(values1)),
            None,
        )?;
        return Ok(None);
    }

    Ok(Some(SplitState {
        kind: sb::SAWN_SLICE.to_string(),
        zones: zones.to_vec(),
        zone,
        bore_zones: zones.to_vec(),
        outside: outside.cloned(),
        grip,
        limits,
        geometry: target,
        section: section1,
        features: features1,
        final_features: features.to_vec(),
        final_geometry: None,
        setup1_target: None,
        sawn: Some(decision.clone()),
        layout: Some(layout),
        planning_fill,
        setup1_grip: grip1,
        setup1_grip_check: None,
        hex_geometry: None,
        found: None,
        holes: Vec::new(),
        setup2_threads: BTreeSet::new(),
        reverse: false,
        face_rows: Vec::new(),
        part_changes: Vec::new(),
        centre_hole: None,
        setup1_drilled_radius_mm: None,
    }))
}

// py: lathe_cam/v1_engine.py::_apply_cut_blank @ a8dcf2588200
pub fn _apply_cut_blank(
    stock: &JsonMap<String, Value>,
    split: &SplitState,
    result: &mut JsonMap<String, Value>,
) -> ScResult<JsonMap<String, Value>> {
    let decision = split
        .sawn
        .as_ref()
        .ok_or_else(|| ScError::ValueError("sawn decision missing".to_string()))?;
    if decision.get("kind").and_then(|v| v.as_str()) == Some("plate_blank") {
        return _apply_plate_blank(stock, split, result);
    }
    let layout = split
        .layout
        .as_ref()
        .ok_or_else(|| ScError::ValueError("slice layout missing".to_string()))?;
    let plan = decision
        .get("plan")
        .and_then(|v| v.as_object())
        .ok_or_else(|| ScError::ValueError("slice plan missing".to_string()))?;
    let saw = decision
        .get("saw")
        .and_then(|v| v.as_object())
        .ok_or_else(|| ScError::ValueError("saw missing".to_string()))?;
    let slice_min = val_f64(layout.get("slice_min_mm")).unwrap_or(0.0);
    let part_max = val_f64(layout.get("part_max_mm")).unwrap_or(0.0);
    let face_s1 = val_f64(plan.get("face_allowance_side_1_mm")).unwrap_or(0.0);
    let face_s2 = val_f64(plan.get("face_allowance_side_2_mm")).unwrap_or(0.0);
    let slice_len = val_f64(plan.get("slice_length_mm")).unwrap_or(0.0);
    let bar_len = val_f64(plan.get("bar_length_mm")).unwrap_or(0.0);

    let mut out_stock = stock.clone();
    out_stock.insert(
        "blank".to_string(),
        Value::String(sb::SAWN_SLICE.to_string()),
    );
    out_stock.insert("z_min_mm".to_string(), Value::from(slice_min));
    out_stock.insert("z_max_mm".to_string(), Value::from(part_max + face_s1));

    if let Some(Value::Object(out)) = result.get_mut("stock") {
        out.shift_remove("parting_allowance_mm");
        out.insert(
            "blank".to_string(),
            Value::String(sb::SAWN_SLICE.to_string()),
        );
        out.insert("length_mm".to_string(), Value::from(py_round(slice_len, 6)));
        out.insert(
            "slice_length_mm".to_string(),
            Value::from(py_round(slice_len, 6)),
        );
        out.insert(
            "bar_length_mm".to_string(),
            Value::from(py_round(bar_len, 6)),
        );
        if let Some(k) = saw.get("kerf_mm") {
            out.insert("kerf_mm".to_string(), k.clone());
        }
        if let Some(g) = decision.get("grip_mm") {
            out.insert("grip_mm".to_string(), g.clone());
        }
        out.insert(
            "face_allowance_side_1_mm".to_string(),
            Value::from(py_round(face_s1, 6)),
        );
        out.insert(
            "face_allowance_side_2_mm".to_string(),
            Value::from(py_round(face_s2, 6)),
        );
    }

    let mut po_vals = JsonMap::new();
    if let Some(vals) = decision
        .get("part_off")
        .and_then(|v| v.as_object())
        .and_then(|p| p.get("values"))
        .and_then(|v| v.as_object())
    {
        for (k, v) in vals {
            if let Some(n) = val_f64(Some(v)) {
                po_vals.insert(k.clone(), Value::from(py_round(n, 6)));
            }
        }
    }
    let seconds = val_f64(decision.get("seconds")).unwrap_or(0.0);
    let mut preparation = JsonMap::new();
    let method = saw.get("method").and_then(|v| v.as_str()).unwrap_or("");
    preparation.insert("method".to_string(), Value::String(method.to_string()));
    preparation.insert(
        "saw_id".to_string(),
        saw.get("id").cloned().unwrap_or(Value::Null),
    );
    preparation.insert("saw_seconds".to_string(), Value::from(py_round(seconds, 3)));
    preparation.insert(
        "kerf_mm".to_string(),
        saw.get("kerf_mm").cloned().unwrap_or(Value::Null),
    );
    preparation.insert(
        "slice_length_mm".to_string(),
        Value::from(py_round(slice_len, 6)),
    );
    preparation.insert(
        "cut_accuracy_mm".to_string(),
        saw.get("cut_accuracy_mm").cloned().unwrap_or(Value::Null),
    );
    preparation.insert(
        "heat_affected_mm".to_string(),
        saw.get("heat_affected_mm").cloned().unwrap_or(Value::Null),
    );
    preparation.insert("part_off_values".to_string(), Value::Object(po_vals));

    if method == sb::SAW {
        let area = sb::section_area(&out_stock)?;
        preparation.insert("cut_area_mm2".to_string(), Value::from(py_round(area, 3)));
        preparation.insert(
            "cut_rate_mm2_min".to_string(),
            saw.get("cut_rate_mm2_min").cloned().unwrap_or(Value::Null),
        );
    } else {
        let diameter = 2.0 * val_f64(out_stock.get("radius_mm")).unwrap_or(0.0);
        let speed_table: Vec<(f64, f64)> = saw
            .get("speed_table")
            .and_then(|v| v.as_array())
            .map(|arr| {
                arr.iter()
                    .filter_map(|p| {
                        let a = p.as_array()?;
                        Some((a.first()?.as_f64()?, a.get(1)?.as_f64()?))
                    })
                    .collect()
            })
            .unwrap_or_default();
        let speed = sb::gas_speed(&speed_table, diameter).unwrap_or(0.0);
        preparation.insert(
            "cut_thickness_mm".to_string(),
            Value::from(py_round(diameter, 6)),
        );
        preparation.insert(
            "preheat_s".to_string(),
            saw.get("preheat_s").cloned().unwrap_or(Value::Null),
        );
        preparation.insert(
            "fuel_gas".to_string(),
            saw.get("fuel_gas").cloned().unwrap_or(Value::Null),
        );
        preparation.insert(
            "cut_speed_mm_min".to_string(),
            Value::from(py_round(speed, 6)),
        );
    }
    result.insert("blank_preparation".to_string(), Value::Object(preparation));
    Ok(out_stock)
}

// py: lathe_cam/v1_engine.py::_apply_plate_blank @ 65f25ef65882
pub fn _apply_plate_blank(
    stock: &JsonMap<String, Value>,
    split: &SplitState,
    result: &mut JsonMap<String, Value>,
) -> ScResult<JsonMap<String, Value>> {
    let decision = split
        .sawn
        .as_ref()
        .ok_or_else(|| ScError::ValueError("plate decision missing".to_string()))?;
    let layout = split
        .layout
        .as_ref()
        .ok_or_else(|| ScError::ValueError("plate layout missing".to_string()))?;
    let plan = decision
        .get("plan")
        .and_then(|v| v.as_object())
        .ok_or_else(|| ScError::ValueError("plate plan missing".to_string()))?;
    let blank = decision
        .get("blank")
        .and_then(|v| v.as_object())
        .ok_or_else(|| ScError::ValueError("plate blank missing".to_string()))?;
    let cutter = blank
        .get("cutter")
        .and_then(|v| v.as_object())
        .ok_or_else(|| ScError::ValueError("plate cutter missing".to_string()))?;
    let diameter = val_f64(blank.get("diameter_mm")).unwrap_or(0.0);
    let thickness = val_f64(blank.get("thickness_mm")).unwrap_or(0.0);
    let slice_min = val_f64(layout.get("slice_min_mm")).unwrap_or(0.0);
    let part_max = val_f64(layout.get("part_max_mm")).unwrap_or(0.0);
    let face_s1 = val_f64(plan.get("face_allowance_side_1_mm")).unwrap_or(0.0);
    let face_s2 = val_f64(plan.get("face_allowance_side_2_mm")).unwrap_or(0.0);
    let slice_len = val_f64(plan.get("slice_length_mm")).unwrap_or(0.0);

    let mut out_stock = stock.clone();
    out_stock.insert(
        "blank".to_string(),
        Value::String(pb::PLATE_BLANK.to_string()),
    );
    out_stock.insert("radius_mm".to_string(), Value::from(diameter / 2.0));
    out_stock.insert("z_min_mm".to_string(), Value::from(slice_min));
    out_stock.insert("z_max_mm".to_string(), Value::from(part_max + face_s1));

    if let Some(Value::Object(out)) = result.get_mut("stock") {
        for key in [
            "parting_allowance_mm",
            "across_flats_mm",
            "normal_angle_rad",
        ] {
            out.shift_remove(key);
        }
        out.insert(
            "blank".to_string(),
            Value::String(pb::PLATE_BLANK.to_string()),
        );
        out.insert(
            "diameter_mm".to_string(),
            Value::from(py_round(diameter, 6)),
        );
        out.insert(
            "required_diameter_mm".to_string(),
            Value::from(py_round(diameter, 6)),
        );
        out.insert("length_mm".to_string(), Value::from(py_round(slice_len, 6)));
        out.insert("plate_thickness_mm".to_string(), Value::from(thickness));
        if let Some(g) = decision.get("grip_mm") {
            out.insert("grip_mm".to_string(), g.clone());
        }
        out.insert(
            "face_allowance_side_1_mm".to_string(),
            Value::from(py_round(face_s1, 6)),
        );
        out.insert(
            "face_allowance_side_2_mm".to_string(),
            Value::from(py_round(face_s2, 6)),
        );
    }

    let speed_table: Vec<(f64, f64)> = cutter
        .get("speed_table")
        .and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .filter_map(|p| {
                    let a = p.as_array()?;
                    Some((a.first()?.as_f64()?, a.get(1)?.as_f64()?))
                })
                .collect()
        })
        .unwrap_or_default();
    let speed = sb::gas_speed(&speed_table, thickness).unwrap_or(0.0);

    let mut po_vals = JsonMap::new();
    if let Some(vals) = decision
        .get("part_off")
        .and_then(|v| v.as_object())
        .and_then(|p| p.get("values"))
        .and_then(|v| v.as_object())
    {
        for (k, v) in vals {
            if let Some(n) = val_f64(Some(v)) {
                po_vals.insert(k.clone(), Value::from(py_round(n, 6)));
            }
        }
    }

    let method = cutter.get("method").and_then(|v| v.as_str()).unwrap_or("");
    let seconds = val_f64(blank.get("seconds")).unwrap_or(0.0);
    let plate_area = val_f64(blank.get("plate_area_mm2")).unwrap_or(0.0);
    let min_thick = val_f64(blank.get("min_thickness_mm")).unwrap_or(0.0);
    let mut preparation = JsonMap::new();
    preparation.insert("method".to_string(), Value::String(method.to_string()));
    preparation.insert(
        "cutter_id".to_string(),
        cutter.get("id").cloned().unwrap_or(Value::Null),
    );
    preparation.insert("cut_seconds".to_string(), Value::from(py_round(seconds, 3)));
    preparation.insert("plate_thickness_mm".to_string(), Value::from(thickness));
    preparation.insert(
        "blank_diameter_mm".to_string(),
        Value::from(py_round(diameter, 6)),
    );
    preparation.insert(
        "cut_length_mm".to_string(),
        Value::from(py_round(std::f64::consts::PI * diameter, 3)),
    );
    preparation.insert(
        "cut_speed_mm_min".to_string(),
        Value::from(py_round(speed, 6)),
    );
    preparation.insert(
        "kerf_mm".to_string(),
        cutter.get("kerf_mm").cloned().unwrap_or(Value::Null),
    );
    preparation.insert(
        "cut_accuracy_mm".to_string(),
        cutter
            .get("cut_accuracy_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );
    preparation.insert(
        "heat_affected_mm".to_string(),
        cutter
            .get("heat_affected_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );
    preparation.insert(
        "plate_area_mm2".to_string(),
        Value::from(py_round(plate_area, 3)),
    );
    preparation.insert(
        "min_plate_thickness_mm".to_string(),
        Value::from(py_round(min_thick, 6)),
    );
    preparation.insert("part_off_values".to_string(), Value::Object(po_vals));
    if method == pb::LASER {
        preparation.insert(
            "pierce_s".to_string(),
            cutter.get("pierce_s").cloned().unwrap_or(Value::Null),
        );
    } else {
        preparation.insert(
            "preheat_s".to_string(),
            cutter.get("preheat_s").cloned().unwrap_or(Value::Null),
        );
        preparation.insert(
            "fuel_gas".to_string(),
            cutter.get("fuel_gas").cloned().unwrap_or(Value::Null),
        );
    }
    result.insert("blank_preparation".to_string(), Value::Object(preparation));
    Ok(out_stock)
}

// py: lathe_cam/v1_engine.py::_tailstock_decision @ 99eff9650813
#[allow(clippy::too_many_arguments)]
pub fn _tailstock_decision(
    features: &[JsonMap<String, Value>],
    request: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    config: &JsonMap<String, Value>,
    result: &mut JsonMap<String, Value>,
    hex_geometry: Option<&JsonMap<String, Value>>,
    jaw_clearance: f64,
) -> ScResult<Option<JsonMap<String, Value>>> {
    let (limits, choice) = match (
        ts::settings(request, machine),
        ts::centre_hole_choice(request),
    ) {
        (Ok(l), Ok(c)) => (l, c),
        (Err(exc), _) | (_, Err(exc)) => {
            _block(
                result,
                "invalid_request",
                Some(exc.message()),
                &[],
                None,
                None,
                None,
            )?;
            return Ok(None);
        }
    };

    let mut check_incomplete =
        |keys: &[&str], res: &mut JsonMap<String, Value>| -> ScResult<bool> {
            let absent = ts::missing(&limits, keys);
            if !absent.is_empty() {
                _block(
                    res,
                    "machine_profile_incomplete",
                    Some(&format!(
                        "The machine profile has no value for: {}. Record it in D2O Setup.",
                        absent.join(", ")
                    )),
                    &[],
                    Some("machine_profile_incomplete"),
                    None,
                    None,
                )?;
                return Ok(true);
            }
            Ok(false)
        };

    if check_incomplete(&ts::DECISION_KEYS, result)? {
        return Ok(None);
    }
    let mut probe = JsonMap::new();
    probe.insert("blockers".to_string(), Value::Array(Vec::new()));
    probe.insert("stock".to_string(), Value::Null);
    let sel = _select_stock(
        features,
        request,
        machine,
        config,
        &mut probe,
        hex_geometry,
        jaw_clearance,
    )?;
    if sel.is_none() || !probe.get("stock").is_some_and(|v| v.is_object()) {
        let mut out = JsonMap::new();
        out.insert("use".to_string(), Value::Bool(false));
        return Ok(Some(out));
    }
    let probe_stock = probe.get("stock").and_then(|v| v.as_object()).unwrap();
    let Some(measured) = ts::slenderness(features, probe_stock)? else {
        let mut out = JsonMap::new();
        out.insert("use".to_string(), Value::Bool(false));
        return Ok(Some(out));
    };
    let (hole, blocking) = ts::free_end_holes(features);
    let slend = val_f64(measured.get("slenderness")).unwrap_or(0.0);
    let max_chuck = val_f64(limits.get("max_slenderness_chuck_only")).unwrap_or(0.0);
    let present = limits
        .get("present")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    if slend > max_chuck + 1e-9 && present && check_incomplete(&ts::SUPPORT_KEYS, result)? {
        return Ok(None);
    }
    let in_bore = ts::centre_in_bore(&blocking);
    let extra_for_bore = if in_bore.is_none() && !blocking.is_empty() {
        ts::shallow_blind_bore_for_extra_stock(features, &blocking)?
    } else {
        None
    };
    let empty_blocking: Vec<JsonMap<String, Value>> = Vec::new();
    let mut decision = ts::decide(
        &measured,
        &limits,
        if in_bore.is_some() || extra_for_bore.is_some() {
            &empty_blocking
        } else {
            &blocking
        },
    )?;
    let use_ts = decision
        .get("use")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let has_blocker = decision.get("blocker").is_some_and(|v| !v.is_null());
    if use_ts && !has_blocker && check_incomplete(&ts::PLAN_KEYS, result)? {
        return Ok(None);
    }
    if !has_blocker && use_ts && hole.is_none() {
        let rows = tool_rows(machine)?;
        let req_material = request.get("material");
        let pilot = if in_bore.is_some() {
            ts::centre_in_bore_pilot_for_rows(&blocking, &rows, req_material)
        } else {
            ts::centre_pilot_for_rows(
                features,
                &rows,
                req_material,
                choice == "remove" || extra_for_bore.is_some(),
            )?
        };
        decision.insert(
            "centre_pilot_mm".to_string(),
            pilot.map(Value::from).unwrap_or(Value::Null),
        );
        if pilot.is_none() {
            let reason_val = decision
                .get("reason")
                .cloned()
                .unwrap_or_else(|| Value::Object(JsonMap::new()));
            decision.insert(
                "blocker".to_string(),
                serde_json::json!([
                    "too_slender",
                    format!(
                        "The part needs the tailstock (slenderness {slend:.2}), but the free end has no face for a centre hole."
                    ),
                    reason_val,
                    []
                ]),
            );
        }
    }
    if let Some(blk) = decision.get("blocker").and_then(|v| v.as_array()) {
        let code = blk
            .first()
            .and_then(|v| v.as_str())
            .unwrap_or("too_slender");
        let message = blk.get(1).and_then(|v| v.as_str()).unwrap_or("");
        let values = blk.get(2);
        let ids: Vec<String> = blk
            .get(3)
            .and_then(|v| v.as_array())
            .map(|a| {
                a.iter()
                    .filter_map(|x| x.as_str().map(String::from))
                    .collect()
            })
            .unwrap_or_default();
        let reason = if message.contains("no face") {
            "free_end_face_too_small"
        } else {
            code
        };
        _block(
            result,
            code,
            Some(message),
            &ids,
            Some(reason),
            values,
            None,
        )?;
        return Ok(None);
    }
    decision.insert("limits".to_string(), Value::Object(limits));
    decision.insert(
        "choice".to_string(),
        Value::String(if use_ts && extra_for_bore.is_some() {
            "remove".to_string()
        } else {
            choice
        }),
    );
    if let Some(mat) = request.get("material") {
        decision.insert("material".to_string(), mat.clone());
    }
    decision.insert(
        "hole".to_string(),
        hole.map(Value::Object).unwrap_or(Value::Null),
    );
    decision.insert("measured".to_string(), Value::Object(measured));
    decision.insert(
        "in_bore".to_string(),
        if use_ts {
            in_bore.map(Value::Object).unwrap_or(Value::Null)
        } else {
            Value::Null
        },
    );
    decision.insert(
        "extra_stock_for_bore".to_string(),
        if use_ts {
            extra_for_bore.map(Value::Object).unwrap_or(Value::Null)
        } else {
            Value::Null
        },
    );
    decision.insert(
        "slenderness_features".to_string(),
        Value::Array(features.iter().cloned().map(Value::Object).collect()),
    );
    Ok(Some(decision))
}

impl _CentreDrillMissing {
    // py: lathe_cam/v1_engine.py::_CentreDrillMissing.__init__ @ e4383943eefd
    pub fn __init__(pilot: f64) -> Self {
        let pilot_val = pilot;
        Self { pilot: pilot_val }
    }
}

/// Error returned by `_tailstock_targets`.
#[derive(Debug)]
pub enum TailstockTargetError {
    CentreDrillMissing(_CentreDrillMissing),
    Error(ScError),
}

impl From<ScError> for TailstockTargetError {
    fn from(err: ScError) -> Self {
        TailstockTargetError::Error(err)
    }
}

// py: lathe_cam/v1_engine.py::_tailstock_targets @ b9a890c157dc
pub fn _tailstock_targets(
    geometry: &StepGeometry,
    features: &[JsonMap<String, Value>],
    decision: &mut JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    result: &mut JsonMap<String, Value>,
) -> Result<Option<TailstockTargets>, TailstockTargetError> {
    let front = features
        .iter()
        .flat_map(points_zr_of)
        .map(|p| p.0)
        .fold(f64::NEG_INFINITY, f64::max);
    if !front.is_finite() {
        return Err(TailstockTargetError::Error(ScError::ValueError(
            "no points for tailstock front face".to_string(),
        )));
    }
    decision.insert("front_z_mm".to_string(), Value::from(front));
    if let Some(hole) = decision.get("hole").and_then(|v| v.as_object()).cloned() {
        if decision.get("choice").and_then(|v| v.as_str()) == Some("remove") {
            let msg = warning_message("centre_hole_in_model_kept").unwrap_or("");
            let fids = hole
                .get("feature_id")
                .cloned()
                .map(|v| vec![v])
                .unwrap_or_default();
            let w = result_issue(
                "centre_hole_in_model_kept",
                "warning",
                msg,
                &fids,
                None,
                None,
                None,
            );
            push_json_array_item(result, "warnings", Value::Object(w));
        }
        decision.insert("choice".to_string(), Value::String("keep".to_string()));
        decision.insert("modelled".to_string(), Value::Bool(true));
        return Ok(None);
    }

    let pilot = val_f64(decision.get("centre_pilot_mm"))
        .filter(|&v| v > 0.0)
        .unwrap_or(ts::CENTRE_HOLE_PILOT_DIAMETER_MM);
    let mat = decision.get("material");
    let rows: Vec<JsonMap<String, Value>> = tool_rows(machine)?
        .into_iter()
        .filter(|r| ts::centre_drill_row_matches(r, pilot, mat))
        .collect();
    if rows.is_empty() {
        return Err(TailstockTargetError::CentreDrillMissing(
            _CentreDrillMissing::__init__(pilot),
        ));
    }
    let row = rows
        .into_iter()
        .min_by(|a, b| {
            let a_unstocked = a.get("stocked").and_then(|v| v.as_bool()) == Some(false);
            let b_unstocked = b.get("stocked").and_then(|v| v.as_bool()) == Some(false);
            let a_id = a.get("assembly_id").and_then(|v| v.as_str()).unwrap_or("");
            let b_id = b.get("assembly_id").and_then(|v| v.as_str()).unwrap_or("");
            (a_unstocked, a_id).cmp(&(b_unstocked, b_id))
        })
        .unwrap();
    decision.insert("hole_row".to_string(), Value::Object(row.clone()));
    decision.insert("modelled".to_string(), Value::Bool(false));

    if let Some(in_bore) = decision.get("in_bore").and_then(|v| v.as_object()).cloned() {
        let cf = ts::in_bore_centre(&row, front, &in_bore)?;
        decision.insert("centre_feature".to_string(), Value::Object(cf));
        return Ok(None);
    }
    if decision.get("choice").and_then(|v| v.as_str()) == Some("keep") {
        let target = ts::with_centre_hole(geometry, &row, front)?;
        let (section, planned, _pts) = recognize_uploaded_part(&target)?;
        return Ok(Some(TailstockTargets {
            geometry: Some(target),
            section: Some(section),
            features: Some(planned),
            planning_geometry: None,
            aligned: Vec::new(),
            missing: Vec::new(),
        }));
    }

    let allowance = ts::extra_stock_mm(ts::drill_plunge(&row)?);
    let extra_r = ts::extra_stock_radius(features, Some(pilot))?;
    let efb = decision
        .get("extra_stock_for_bore")
        .and_then(|v| v.as_object())
        .cloned();
    let extended = if let Some(ref info) = efb {
        let bz_min = val_f64(info.get("z_min_mm")).unwrap_or(front);
        let br = val_f64(info.get("max_radius_mm")).unwrap_or(0.0);
        ts::with_extra_stock_covering_bore(geometry, front, extra_r, allowance, bz_min, br)?
    } else {
        ts::with_extra_stock(geometry, front, extra_r, allowance)?
    };
    let planning = ts::with_centre_hole(&extended, &row, front + allowance)?;
    let (_sec, planned, _pts) = recognize_uploaded_part(&planning)?;
    let (aligned, missing) = ts::align_features(&planned, features);
    let walls: Vec<&JsonMap<String, Value>> = missing
        .iter()
        .filter(|f| {
            f.get("side").and_then(|v| v.as_str()) == Some("radial_wall")
                && points_zr_of(f).iter().all(|p| (p.0 - front).abs() < 1e-6)
        })
        .collect();
    let missing_valid = if let Some(ref info) = efb {
        let bz_min = val_f64(info.get("z_min_mm")).unwrap_or(front);
        let br = val_f64(info.get("max_radius_mm")).unwrap_or(0.0);
        walls.len() == 1
            && missing.iter().all(|f| {
                let is_front = f.get("side").and_then(|v| v.as_str()) == Some("radial_wall")
                    && points_zr_of(f).iter().all(|p| (p.0 - front).abs() < 1e-6);
                let is_bore_piece = f.get("side").and_then(|v| v.as_str()) == Some("id")
                    || (f.get("side").and_then(|v| v.as_str()) == Some("radial_wall")
                        && points_zr_of(f)
                            .iter()
                            .all(|p| p.0 >= bz_min - 1e-4 && p.0 <= front + 1e-4 && p.1 <= br + 1e-4));
                is_front || is_bore_piece
            })
    } else {
        walls.len() == 1 && missing.len() == 1
    };
    if !missing_valid {
        return Err(TailstockTargetError::Error(ScError::ValueError(
            "The extra stock target does not keep the final part features.".to_string(),
        )));
    }
    let default_wall = walls[0].clone();
    let mut missing = missing;
    if efb.is_some() {
        // Extend the final front_wall to R=0 for `_face_off_tasks` so the sacrificial centre stub
        // is faced completely down to the axis before the shallow blind bore is drilled.
        for f in &mut missing {
            if f.get("side").and_then(|v| v.as_str()) == Some("radial_wall")
                && points_zr_of(f).iter().all(|p| (p.0 - front).abs() < 1e-6)
            {
                let max_r = points_zr_of(f)
                    .iter()
                    .map(|p| p.1)
                    .fold(0.0_f64, f64::max);
                f.insert(
                    "points_zr".to_string(),
                    serde_json::json!([[front, 0.0], [front, max_r]]),
                );
            }
        }
    }
    let front_wall_final = missing
        .iter()
        .find(|f| {
            f.get("side").and_then(|v| v.as_str()) == Some("radial_wall")
                && points_zr_of(f).iter().all(|p| (p.0 - front).abs() < 1e-6)
        })
        .cloned()
        .unwrap_or(default_wall);
    decision.insert("allowance_mm".to_string(), Value::from(allowance));
    decision.insert("front_wall".to_string(), Value::Object(front_wall_final));
    Ok(Some(TailstockTargets {
        geometry: None,
        section: None,
        features: None,
        planning_geometry: Some(planning),
        aligned,
        missing,
    }))
}

// py: lathe_cam/v1_engine.py::_centre_in_bore_task @ 81522e524aa3
pub fn _centre_in_bore_task(
    planned: &mut JsonMap<String, Value>,
    tail: &JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
    config: &JsonMap<String, Value>,
    stock: &JsonMap<String, Value>,
    result: &mut JsonMap<String, Value>,
) -> ScResult<bool> {
    let by_id: BTreeMap<String, &JsonMap<String, Value>> = features
        .iter()
        .filter_map(|f| Some((f.get("feature_id")?.as_str()?.to_string(), f)))
        .collect();
    let ops: Vec<JsonMap<String, Value>> = planned
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let empty_feat = JsonMap::new();
    let inside: Vec<&JsonMap<String, Value>> = ops
        .iter()
        .filter(|t| {
            let fid = t.get("feature_id").and_then(|v| v.as_str()).unwrap_or("");
            ts::inside_task(t, by_id.get(fid).copied().unwrap_or(&empty_feat))
        })
        .collect();
    let turned: Vec<&&JsonMap<String, Value>> = inside
        .iter()
        .filter(|t| {
            let fid = t.get("feature_id").and_then(|v| v.as_str()).unwrap_or("");
            let feat = by_id.get(fid).copied().unwrap_or(&empty_feat);
            !ts::safe_inside_task_after_retract(t, feat, tail)
        })
        .collect();
    if !turned.is_empty() {
        let mut values = tail
            .get("reason")
            .and_then(|v| v.as_object())
            .cloned()
            .unwrap_or_default();
        let measured = tail.get("measured").and_then(|v| v.as_object());
        if let Some(so) = measured.and_then(|m| m.get("stick_out_mm")) {
            values.insert("stick_out_mm".to_string(), so.clone());
        }
        if let Some(sod) = measured.and_then(|m| m.get("smallest_od_mm")) {
            values.insert("smallest_od_mm".to_string(), sod.clone());
        }
        let slend = val_f64(measured.and_then(|m| m.get("slenderness"))).unwrap_or(0.0);
        let max_chuck = val_f64(
            tail.get("limits")
                .and_then(|v| v.as_object())
                .and_then(|l| l.get("max_slenderness_chuck_only")),
        )
        .unwrap_or(0.0);
        let fids: Vec<String> = turned
            .iter()
            .filter_map(|t| {
                t.get("feature_id")
                    .and_then(|v| v.as_str())
                    .map(String::from)
            })
            .collect::<BTreeSet<_>>()
            .into_iter()
            .collect();
        _block(
            result,
            "tailstock_free_end_hole",
            Some(&format!(
                "The part needs the tailstock (slenderness {slend:.2} is more than {}). The centre can go into the solid bar in front of the bore, but the bore needs more than drilling after the retract, and that turning has no support.",
                fmt_g(max_chuck)
            )),
            &fids,
            Some("tailstock_free_end_hole"),
            Some(&Value::Object(values)),
            None,
        )?;
        return Ok(false);
    }

    let row = tail
        .get("hole_row")
        .and_then(|v| v.as_object())
        .ok_or_else(|| ScError::ValueError("hole_row missing".to_string()))?;
    let aid = row
        .get("assembly_id")
        .and_then(|v| v.as_str())
        .unwrap_or("");
    let tool = config
        .get("tools")
        .and_then(|v| v.as_object())
        .and_then(|t| t.get(aid))
        .and_then(|v| v.as_object());
    let drills: Vec<&&JsonMap<String, Value>> = inside
        .iter()
        .filter(|t| t.get("strategy").and_then(|v| v.as_str()) == Some("pilot_drilling"))
        .collect();
    let (Some(tool_obj), Some(first_drill)) = (tool, drills.first()) else {
        _block(
            result,
            "turning_geometry_unresolved",
            Some("The centre drilling in front of the bore has no centre drill tool or no drilling of the bore."),
            &[],
            None,
            None,
            None,
        )?;
        return Ok(false);
    };
    let centre = tail
        .get("centre_feature")
        .and_then(|v| v.as_object())
        .ok_or_else(|| ScError::ValueError("centre_feature missing".to_string()))?;
    let mut cutting = JsonMap::new();
    if let Some(c) = first_drill.get("cutting").and_then(|v| v.as_object()) {
        for (k, v) in c {
            if k != "peck_mm" {
                cutting.insert(k.clone(), v.clone());
            }
        }
    }
    let z_max = val_f64(stock.get("z_max_mm")).unwrap_or(0.0);
    let cz1 = val_f64(centre.get("z1_mm")).unwrap_or(0.0);
    let cz0 = val_f64(centre.get("z0_mm")).unwrap_or(0.0);
    let mut task = JsonMap::new();
    task.insert("setup_id".to_string(), Value::String("turning".to_string()));
    task.insert(
        "feature_id".to_string(),
        centre.get("feature_id").cloned().unwrap_or(Value::Null),
    );
    task.insert(
        "strategy".to_string(),
        Value::String("pilot_drilling".to_string()),
    );
    task.insert(
        "operation_kind".to_string(),
        Value::String("center_drill".to_string()),
    );
    task.insert("centre_hole".to_string(), Value::Bool(true));
    task.insert("in_bore".to_string(), Value::Bool(true));
    task.insert("tool_id".to_string(), Value::String(aid.to_string()));
    task.insert("tool_code".to_string(), Value::from(106));
    task.insert(
        "initial_position_zr".to_string(),
        serde_json::json!([z_max + 12.0, 0.0]),
    );
    task.insert("entry_z_mm".to_string(), Value::from(cz1 + 2.0));
    task.insert("tip_end_z_mm".to_string(), Value::from(cz0));
    task.insert("depth_mm".to_string(), Value::from(py_round((cz1 - cz0).abs(), 6)));
    task.insert("cutting".to_string(), Value::Object(cutting));
    task.insert(
        "notes".to_string(),
        serde_json::json!([
            "The centre hole for the live centre, in the solid bar. The drill of the bore removes it."
        ]),
    );
    push_json_array_item(planned, "operations", Value::Object(task));

    let already_selected = planned
        .get("selected_tools")
        .and_then(|v| v.as_array())
        .is_some_and(|arr| {
            arr.iter().any(|item| {
                item.as_object()
                    .and_then(|o| o.get("assembly_id"))
                    .and_then(|v| v.as_str())
                    == Some(aid)
            })
        });
    if !already_selected {
        let mut sel = JsonMap::new();
        sel.insert(
            "duty".to_string(),
            Value::String("center_drill:tailstock".to_string()),
        );
        sel.insert("assembly_id".to_string(), Value::String(aid.to_string()));
        sel.insert(
            "role".to_string(),
            Value::String("center_drill".to_string()),
        );
        sel.insert(
            "procurement".to_string(),
            tool_obj.get("procurement").cloned().unwrap_or(Value::Null),
        );
        push_json_array_item(planned, "selected_tools", Value::Object(sel));
    }
    Ok(true)
}

// py: lathe_cam/v1_engine.py::_front_face_only @ bb4d06050909
pub fn _front_face_only(
    task: &JsonMap<String, Value>,
    feature_map: &IndexMap<String, JsonMap<String, Value>>,
    front_zs: &[f64],
) -> bool {
    if task.get("strategy").and_then(|v| v.as_str()) != Some("profile") {
        return false;
    }
    let ids: Vec<String> = task
        .get("profile_feature_ids")
        .and_then(|v| v.as_array())
        .filter(|a| !a.is_empty())
        .or_else(|| {
            task.get("covered_feature_ids")
                .and_then(|v| v.as_array())
                .filter(|a| !a.is_empty())
        })
        .map(|arr| {
            arr.iter()
                .filter_map(|x| x.as_str().map(String::from))
                .collect()
        })
        .unwrap_or_else(|| {
            task.get("feature_id")
                .and_then(|v| v.as_str())
                .map(|s| vec![s.to_string()])
                .unwrap_or_default()
        });
    ids.iter().all(|fid| {
        let Some(wall) = feature_map.get(fid) else {
            return false;
        };
        if wall.get("side").and_then(|v| v.as_str()) != Some("radial_wall") {
            return false;
        }
        let pts = points_zr_of(wall);
        if pts.is_empty() {
            return false;
        }
        front_zs
            .iter()
            .any(|&z| pts.iter().all(|p| (p.0 - z).abs() < 1e-6))
    })
}

// py: lathe_cam/v1_engine.py::_face_off_tasks @ 16f2a9f8f330
pub fn _face_off_tasks(
    operations: &[JsonMap<String, Value>],
    features: &[JsonMap<String, Value>],
    decision: &JsonMap<String, Value>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let by_id: BTreeMap<String, &JsonMap<String, Value>> = features
        .iter()
        .filter_map(|f| Some((f.get("feature_id")?.as_str()?.to_string(), f)))
        .collect();
    let front = features
        .iter()
        .flat_map(points_zr_of)
        .map(|p| p.0)
        .fold(f64::NEG_INFINITY, f64::max);
    let wall = decision
        .get("front_wall")
        .and_then(|v| v.as_object())
        .and_then(|w| w.get("feature_id"))
        .and_then(|v| v.as_str())
        .ok_or_else(|| ScError::ValueError("front_wall missing".to_string()))?;
    let allowance = decision
        .get("allowance_mm")
        .cloned()
        .unwrap_or(Value::from(0.0));

    let mut tasks = Vec::new();
    for task in operations {
        let fid = task
            .get("feature_id")
            .and_then(|v| v.as_str())
            .unwrap_or("");
        let Some(&feat) = by_id.get(fid) else {
            continue;
        };
        if !ts::is_front_face(task, feat, front) {
            continue;
        }
        let mut copy = task.clone();
        for key in [
            "transition",
            "face_to_axis",
            "tailstock_before",
            "tailstock_engaged",
            "covered_feature_ids",
        ] {
            copy.shift_remove(key);
        }
        let has_prof_ids = task
            .get("profile_feature_ids")
            .and_then(|v| v.as_array())
            .is_some_and(|a| !a.is_empty());
        if !has_prof_ids {
            copy.shift_remove("start_radius_mm");
        }
        copy.insert("feature_id".to_string(), Value::String(wall.to_string()));
        copy.insert("start_axial_mm".to_string(), allowance.clone());
        if task
            .get("covered_feature_ids")
            .and_then(|v| v.as_array())
            .is_some_and(|a| !a.is_empty())
        {
            copy.insert("covered_feature_ids".to_string(), serde_json::json!([wall]));
        }
        if has_prof_ids {
            copy.insert("profile_feature_ids".to_string(), serde_json::json!([wall]));
        }
        let mut notes: Vec<Value> = copy
            .get("notes")
            .and_then(|v| v.as_array())
            .cloned()
            .unwrap_or_default();
        notes.push(Value::String(
            "The tool faces off the extra stock with the centre hole after the tailstock retract."
                .to_string(),
        ));
        copy.insert("notes".to_string(), Value::Array(notes));
        tasks.push(copy);
    }
    if tasks.is_empty() {
        return Err(ScError::ValueError(
            "The plan has no free-end facing operation to repeat for the face-off.".to_string(),
        ));
    }
    Ok(tasks)
}

// py: lathe_cam/v1_engine.py::_planning_blockers @ 913bc0912fba
pub fn _planning_blockers(
    result: &mut JsonMap<String, Value>,
    blockers: &[JsonMap<String, Value>],
    side: &mut RunSideState,
) -> ScResult<()> {
    for item in blockers {
        let original = item.get("code").and_then(|v| v.as_str()).unwrap_or("");
        let code = if blocker_message(original).is_some() {
            original
        } else if original == "unsupported_geometry" {
            "feature_not_turnable"
        } else if original.contains("bore") && original != "solid_bore_requires_compatible_drill" {
            "bore_too_small_for_tools"
        } else if original.contains("tool")
            || original.contains("drill")
            || original.contains("parting_reach")
        {
            "tool_missing_for_feature"
        } else if original.contains("travel") {
            "travel_limit"
        } else if original.contains("collision") {
            "collision"
        } else {
            "turning_geometry_unresolved"
        };

        let ids: Vec<String> = item
            .get("feature_ids")
            .and_then(|v| v.as_array())
            .filter(|a| !a.is_empty())
            .map(|a| {
                a.iter()
                    .filter_map(|x| x.as_str().map(String::from))
                    .collect()
            })
            .unwrap_or_else(|| {
                item.get("feature_id")
                    .and_then(|v| v.as_str())
                    .filter(|s| !s.is_empty())
                    .map(|s| vec![s.to_string()])
                    .unwrap_or_default()
            });

        let reason = item
            .get("detail")
            .and_then(|v| v.as_str())
            .filter(|s| !s.is_empty())
            .or_else(|| (!original.is_empty()).then_some(original))
            .unwrap_or(code);

        let text = item
            .get("message")
            .and_then(|v| v.as_str())
            .filter(|s| !s.is_empty())
            .or_else(|| {
                item.get("reason")
                    .and_then(|v| v.as_str())
                    .filter(|s| !s.is_empty())
            });
        let message = text
            .or_else(|| reason_message(reason))
            .or_else(|| blocker_message(code))
            .unwrap_or("");

        let values_obj: JsonMap<String, Value> =
            if let Some(v) = item.get("values").and_then(|v| v.as_object()) {
                v.clone()
            } else {
                let mut m = JsonMap::new();
                for (k, v) in item {
                    if k.ends_with("_mm") && !v.is_array() && !v.is_object() {
                        m.insert(k.clone(), v.clone());
                    }
                }
                m
            };
        let values_val = Value::Object(values_obj);
        let tool_role = item.get("tool_role").and_then(|v| v.as_str());
        _block(
            result,
            code,
            Some(message),
            &ids,
            Some(reason),
            Some(&values_val),
            tool_role,
        )?;
        if code == "travel_limit" {
            if let Some(Value::Object(ver)) = result.get_mut("verification") {
                ver.insert(
                    "travel_limits".to_string(),
                    Value::String("fail".to_string()),
                );
            }
        }
        if let Some(ho) = item.get("handoff").and_then(|v| v.as_object()) {
            if !ho.is_empty() {
                side.handoffs.push(ho.clone());
            }
        }
        if let Some(mmd) = item.get("missing_machine_data").and_then(|v| v.as_array()) {
            if !mmd.is_empty() {
                let keys: Vec<Value> = mmd
                    .iter()
                    .map(|k| match k {
                        Value::String(s) => Value::String(s.clone()),
                        other => Value::String(other.to_string()),
                    })
                    .collect();
                if let Some(Value::Array(blks)) = result.get_mut("blockers") {
                    if let Some(Value::Object(last)) = blks.last_mut() {
                        last.insert("missing_machine_data".to_string(), Value::Array(keys));
                    }
                }
            }
        }
        if let Some(attempts) = item.get("tool_attempts").and_then(|v| v.as_array()) {
            if !attempts.is_empty() {
                let cleaned = clean_tool_attempts(Some(attempts));
                if let Some(Value::Array(blks)) = result.get_mut("blockers") {
                    if let Some(Value::Object(last)) = blks.last_mut() {
                        last.insert(
                            "tool_attempts".to_string(),
                            Value::Array(cleaned.into_iter().map(Value::Object).collect()),
                        );
                    }
                }
            }
        }
    }
    Ok(())
}
