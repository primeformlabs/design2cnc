//! Part 03 of `lathe_cam/uploaded_turning.py` (14 functions).

use std::collections::BTreeSet;

use d2cnc_classifier::models::StepGeometry;
use d2cnc_classifier::solid_check::single_solid_blocker;
use sc_py::{
    py_json_dumps, py_round, py_sha256_hex, IndexMap, JsonMap, PyFloat, ScError, ScResult, Value,
};

use crate::axial_holes::part_01::centre_drill_polygon;
use crate::cam_resources::{
    finite, FrameContract, FrameRelation, ManufacturingResources, ToolContract,
};
use crate::corner_deviations::{blade_polygon, corner_options, public_deviations};
use crate::cutting_data::{load_cutting_data, parameters};
use crate::face_recess::shank_place;
use crate::groove_fit::{blade_fits, groove_mouth_feature};
use crate::iso_tooling::{decode_holder, decode_insert, nominal_tool_geometry};
use crate::machine::load_machine;
use crate::material_regions::{extract_section_loops, SectionModel};
use crate::physical_setup::{binding_sha256, get_quantity, validate_collision_reach};
use crate::process_planner::plan_external_turning_operations;
use crate::procurable_tools::{catalogue_rows_ref, tool_rows_arc, tool_rows_by_id_arc};
use crate::resource_adapters::{adapt_machine, adapt_tool};
use crate::tapping::{tap_hole_operations, tap_tool_geometry};
use crate::thread_cycle::{machine_spindle_max_rpm, thread_tool_angle, thread_tool_tip_width_mm};
use crate::thread_spec::trapezoidal_crest_clearance_mm;
use crate::tool_availability::tier_rank;
use crate::turning_features::{recognize_bores, recognize_profile_features, recognize_recesses};

use super::part_01::{
    _candidates, _cutoff_wall, _groove_owned, _hole_features, _quantity, _used_paths,
    clip_face_groove_collars, development_configuration, face_groove_collars, face_groove_mouths,
    groove_bar_offset, select_tools, SelectToolsOptions,
};
use super::part_02::{
    _attach_exchange, _external_passes, _fewest_procured_blades, _fit_profile_blades,
    _parting_operation, apply_cutting_data,
};
use super::{
    axial_hooks, common_pipeline_hook, f_id, poly_to_val, pts_zr, val_f64, HoleOpsError,
    ISO_5608_F1_MM, ISO_5608_F1_STYLES, SCHEMA, _BASIS,
};

#[derive(Debug, Clone)]
pub struct PlanUploadedOptions {
    pub tolerance_grade: String,
    pub cutting_material: Option<Value>,
    pub ra_um: f64,
    pub options: Option<JsonMap<String, Value>>,
    pub tapping_threads: Vec<JsonMap<String, Value>>,
    pub hole_preferences: Option<JsonMap<String, Value>>,
    pub front_face_first: bool,
    pub parting: bool,
}

impl Default for PlanUploadedOptions {
    fn default() -> Self {
        Self {
            tolerance_grade: "standard".to_string(),
            cutting_material: None,
            ra_um: 3.2,
            options: None,
            tapping_threads: Vec::new(),
            hole_preferences: None,
            front_face_first: false,
            parting: true,
        }
    }
}

fn source_edges_set(feature: &JsonMap<String, Value>) -> BTreeSet<String> {
    feature
        .get("source_edges")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .map(Value::to_string)
        .collect()
}

// py: lathe_cam/uploaded_turning.py::plan_uploaded_turning @ 366ac65891c8
pub fn plan_uploaded_turning(
    features: &mut [JsonMap<String, Value>],
    config: &JsonMap<String, Value>,
    material: &Value,
    stock: &JsonMap<String, Value>,
    machine: Option<&JsonMap<String, Value>>,
    plan_opts: &PlanUploadedOptions,
) -> ScResult<JsonMap<String, Value>> {
    let loaded;
    let machine = match machine.filter(|m| !m.is_empty()) {
        Some(m) => m,
        None => {
            loaded = load_machine(&crate::machine::default_machine_id())?;
            &loaded
        }
    };
    let empty_opts = JsonMap::new();
    let opts_map = plan_opts.options.as_ref().unwrap_or(&empty_opts);
    let (allowance, strict) = corner_options(opts_map)?;
    let mut selected_options = JsonMap::new();
    selected_options.insert(
        "internal_corner_radius_max_mm".to_string(),
        Value::from(allowance),
    );
    selected_options.insert(
        "sharp_internal_corners_required".to_string(),
        Value::Bool(strict),
    );

    let sel_opts = SelectToolsOptions {
        tolerance_grade: plan_opts.tolerance_grade.clone(),
        internal_corner_radius_max_mm: allowance,
        sharp_internal_corners_required: strict,
        general_tolerance: opts_map
            .get("general_tolerance")
            .and_then(Value::as_str)
            .map(ToString::to_string),
        tapping_threads: plan_opts.tapping_threads.clone(),
        hole_preferences: plan_opts.hole_preferences.clone(),
        stock_front_z: val_f64(stock.get("z_max_mm")),
    };
    let mut selection = select_tools(features, config, material, Some(machine), &sel_opts)?;

    let hooks = axial_hooks()?;
    let inner_r = val_f64(stock.get("inner_radius_mm")).unwrap_or(0.0);
    if inner_r > 0.0 {
        let hole_feats = _hole_features(features);
        let (hole_tools, mut issues, hole) = (hooks.select_hole_tools)(
            &hole_feats,
            config,
            machine,
            material,
            inner_r,
            &plan_opts.tolerance_grade,
            plan_opts.hole_preferences.as_ref(),
            None,
            val_f64(stock.get("z_max_mm")),
        )?;
        let mut dropped: BTreeSet<String> = BTreeSet::new();
        if let Some(Value::Object(st)) = selection.get_mut("tools") {
            for k in ["drill", "center_drill", "bore", "ream"] {
                if let Some(v) = st.shift_remove(k) {
                    if let Some(aid) = v.get("assembly_id").and_then(Value::as_str) {
                        dropped.insert(aid.to_string());
                    }
                }
            }
            for (k, v) in &hole_tools {
                st.insert(k.clone(), v.clone());
            }
        }
        let existing_specs: Vec<JsonMap<String, Value>> = selection
            .get("corner_specs")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(Value::as_object)
            .cloned()
            .collect();
        let old_specs: Vec<JsonMap<String, Value>> = existing_specs
            .iter()
            .filter(|s| {
                s.get("tool_id")
                    .and_then(Value::as_str)
                    .is_some_and(|tid| dropped.contains(tid))
            })
            .cloned()
            .collect();
        let (new_specs, spec_issues) = if let Some(ref h) = hole {
            if issues.is_empty() {
                (hooks.step_corner_specs)(features, &hole_tools, h, machine, allowance, strict)?
            } else {
                (Vec::new(), Vec::new())
            }
        } else {
            (Vec::new(), Vec::new())
        };
        issues.extend(spec_issues);
        let removed = public_deviations(&old_specs);
        let removed_keys: BTreeSet<(Option<String>, Option<String>, Vec<String>)> = removed
            .iter()
            .map(|r| {
                let sf: Vec<String> = r
                    .get("source_feature_ids")
                    .and_then(Value::as_array)
                    .into_iter()
                    .flatten()
                    .filter_map(|v| v.as_str().map(ToString::to_string))
                    .collect();
                (
                    r.get("feature_id").and_then(Value::as_str).map(ToString::to_string),
                    r.get("kind").and_then(Value::as_str).map(ToString::to_string),
                    sf,
                )
            })
            .collect();
        let mut kept_specs: Vec<JsonMap<String, Value>> = existing_specs
            .into_iter()
            .filter(|s| {
                !s.get("tool_id")
                    .and_then(Value::as_str)
                    .is_some_and(|tid| dropped.contains(tid))
            })
            .collect();
        kept_specs.extend(new_specs.iter().cloned());
        selection.insert(
            "corner_specs".to_string(),
            Value::Array(kept_specs.into_iter().map(Value::Object).collect()),
        );
        let mut devs: Vec<JsonMap<String, Value>> = selection
            .get("deviations")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(Value::as_object)
            .filter(|d| {
                let sf: Vec<String> = d
                    .get("source_feature_ids")
                    .and_then(Value::as_array)
                    .into_iter()
                    .flatten()
                    .filter_map(|v| v.as_str().map(ToString::to_string))
                    .collect();
                let key = (
                    d.get("feature_id").and_then(Value::as_str).map(ToString::to_string),
                    d.get("kind").and_then(Value::as_str).map(ToString::to_string),
                    sf,
                );
                !removed_keys.contains(&key)
            })
            .cloned()
            .collect();
        devs.extend(public_deviations(&new_specs));
        let all_rows = tool_rows_arc(machine)?;
        let relief_blades = crate::part_grooves::groove_blades(&all_rows, material);
        crate::part_grooves::annotate_corner_relief_availability(
            &mut devs,
            features,
            &relief_blades,
        );
        selection.insert(
            "deviations".to_string(),
            Value::Array(devs.into_iter().map(Value::Object).collect()),
        );
        let mut blockers: Vec<JsonMap<String, Value>> = selection
            .get("blockers")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(Value::as_object)
            .filter(|b| {
                let code = b.get("code").and_then(Value::as_str).unwrap_or("");
                let msg = b.get("message").and_then(Value::as_str).unwrap_or("");
                !code.contains("bore") && !msg.contains("drill")
            })
            .cloned()
            .collect();
        blockers.extend(issues);
        let is_ok = blockers.is_empty();
        selection.insert(
            "blockers".to_string(),
            Value::Array(blockers.into_iter().map(Value::Object).collect()),
        );
        selection.insert(
            "hole".to_string(),
            hole.map(Value::Object).unwrap_or(Value::Null),
        );
        selection.insert("ok".to_string(), Value::Bool(is_ok));
    }

    if selection.get("ok") != Some(&Value::Bool(true)) {
        let blockers_arr = selection
            .get("blockers")
            .and_then(Value::as_array)
            .cloned()
            .unwrap_or_default();
        let second_setup = blockers_arr.iter().any(|b| {
            b.as_object()
                .and_then(|m| m.get("code"))
                .and_then(Value::as_str)
                == Some("second_setup_required")
        });
        let mut accessible_tools: Vec<Value> = Vec::new();
        if let Some(st) = selection.get("tools").and_then(Value::as_object) {
            for (duty, tool_val) in st {
                if second_setup || duty.starts_with("groove:") {
                    if let Some(tool) = tool_val.as_object() {
                        let mut item = JsonMap::new();
                        item.insert("duty".to_string(), Value::String(duty.clone()));
                        item.insert(
                            "assembly_id".to_string(),
                            tool.get("assembly_id").cloned().unwrap_or(Value::Null),
                        );
                        item.insert(
                            "role".to_string(),
                            tool.get("role").cloned().unwrap_or(Value::Null),
                        );
                        item.insert(
                            "procurement".to_string(),
                            tool.get("procurement").cloned().unwrap_or(Value::Null),
                        );
                        accessible_tools.push(Value::Object(item));
                    }
                }
            }
        }
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert("operations".to_string(), Value::Array(Vec::new()));
        out.insert("planned_feature_ids".to_string(), Value::Array(Vec::new()));
        out.insert("blockers".to_string(), Value::Array(blockers_arr));
        out.insert("selected_tools".to_string(), Value::Array(accessible_tools));
        out.insert(
            "dimensions".to_string(),
            selection
                .get("dimensions")
                .cloned()
                .unwrap_or_else(|| Value::Array(Vec::new())),
        );
        out.insert("physical_machine_ready".to_string(), Value::Bool(false));
        out.insert("qualification_sha256".to_string(), Value::Null);
        out.insert(
            "deviations".to_string(),
            selection
                .get("deviations")
                .cloned()
                .unwrap_or_else(|| Value::Array(Vec::new())),
        );
        out.insert(
            "warnings".to_string(),
            selection
                .get("warnings")
                .cloned()
                .unwrap_or_else(|| Value::Array(Vec::new())),
        );
        return Ok(out);
    }

    let sel_tools = selection
        .get("tools")
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();
    let external = sel_tools
        .get("external")
        .and_then(Value::as_object)
        .cloned();
    if sel_tools.is_empty() {
        let mut b = JsonMap::new();
        b.insert(
            "code".to_string(),
            Value::String("no_external_profile".to_string()),
        );
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert("operations".to_string(), Value::Array(Vec::new()));
        out.insert("planned_feature_ids".to_string(), Value::Array(Vec::new()));
        out.insert("blockers".to_string(), Value::Array(vec![Value::Object(b)]));
        out.insert("selected_tools".to_string(), Value::Array(Vec::new()));
        out.insert(
            "dimensions".to_string(),
            selection
                .get("dimensions")
                .cloned()
                .unwrap_or_else(|| Value::Array(Vec::new())),
        );
        out.insert("physical_machine_ready".to_string(), Value::Bool(false));
        out.insert("qualification_sha256".to_string(), Value::Null);
        return Ok(out);
    }

    let seed_tool = external
        .as_ref()
        .or_else(|| sel_tools.values().next().and_then(Value::as_object))
        .unwrap();
    let seed_aid = seed_tool
        .get("assembly_id")
        .and_then(Value::as_str)
        .unwrap_or("");
    let all_rows = tool_rows_arc(machine)?;
    let seed_row = all_rows
        .iter()
        .find(|r| r.get("assembly_id").and_then(Value::as_str) == Some(seed_aid))
        .ok_or_else(|| ScError::KeyError(seed_aid.to_string()))?;
    let cut_mat = plan_opts.cutting_material.as_ref().unwrap_or(material);
    let stock_r = val_f64(stock.get("radius_mm")).unwrap_or(0.0);
    let seed_cutting = match parameters(
        cut_mat,
        if external.is_some() {
            "od_rough"
        } else {
            "id_rough"
        },
        seed_row,
        2.0 * stock_r,
        machine_spindle_max_rpm(machine)?,
        plan_opts.ra_um,
        None,
        None,
        None,
    ) {
        Ok(sc) => sc,
        Err(exc) => {
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("invalid_request".to_string()),
            );
            b.insert(
                "message".to_string(),
                Value::String(exc.message().to_string()),
            );
            let mut out = JsonMap::new();
            out.insert("ok".to_string(), Value::Bool(false));
            out.insert("operations".to_string(), Value::Array(Vec::new()));
            out.insert("planned_feature_ids".to_string(), Value::Array(Vec::new()));
            out.insert("blockers".to_string(), Value::Array(vec![Value::Object(b)]));
            out.insert("selected_tools".to_string(), Value::Array(Vec::new()));
            out.insert(
                "dimensions".to_string(),
                selection
                    .get("dimensions")
                    .cloned()
                    .unwrap_or_else(|| Value::Array(Vec::new())),
            );
            out.insert("physical_machine_ready".to_string(), Value::Bool(false));
            out.insert("qualification_sha256".to_string(), Value::Null);
            return Ok(out);
        }
    };

    let prov = config
        .get("provisional")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("provisional".to_string()))?;
    let rad_clr = prov
        .get("radial_clearance_mm")
        .and_then(Value::as_object)
        .and_then(|m| m.get("value"))
        .cloned()
        .unwrap_or_else(|| Value::from(6.0));
    let ax_clr = prov
        .get("axial_clearance_mm")
        .and_then(Value::as_object)
        .and_then(|m| m.get("value"))
        .cloned()
        .unwrap_or_else(|| Value::from(12.0));
    let mut assign_cut = seed_cutting;
    assign_cut.insert("finish_allowance_mm".to_string(), Value::from(0.0));
    let mut assignment = JsonMap::new();
    assignment.insert(
        "tool_id".to_string(),
        external
            .as_ref()
            .and_then(|e| e.get("assembly_id"))
            .cloned()
            .unwrap_or_else(|| Value::String("pending".to_string())),
    );
    assignment.insert("tool_code".to_string(), Value::from(101));
    assignment.insert("setup_id".to_string(), Value::String("turning".to_string()));
    assignment.insert("radial_clearance_mm".to_string(), rad_clr.clone());
    assignment.insert("axial_clearance_mm".to_string(), ax_clr.clone());
    assignment.insert("cutting".to_string(), Value::Object(assign_cut.clone()));

    let config_tools = config
        .get("tools")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("tools".to_string()))?;

    let only_external = features.iter().all(|f| {
        !matches!(
            f.get("kind").and_then(Value::as_str),
            Some("groove" | "bore")
        ) && f.get("side").and_then(Value::as_str) != Some("id")
    });

    let mut planned: JsonMap<String, Value>;
    if only_external {
        planned = plan_external_turning_operations(features, Some(stock), Some(&assignment));
        if planned.get("ok") == Some(&Value::Bool(true)) {
            let parting_res = if plan_opts.parting {
                _parting_operation(
                    features,
                    stock,
                    config,
                    &selection,
                    &assignment,
                    material,
                    machine,
                )?
            } else {
                JsonMap::new()
            };
            if let Some(blocker) = parting_res.get("blocker").cloned() {
                planned = JsonMap::new();
                planned.insert("ok".to_string(), Value::Bool(false));
                planned.insert("operations".to_string(), Value::Array(Vec::new()));
                planned.insert("planned_feature_ids".to_string(), Value::Array(Vec::new()));
                planned.insert("blockers".to_string(), Value::Array(vec![blocker]));
            } else if let Some(op) = parting_res.get("operation").and_then(Value::as_object) {
                let op_fid = op.get("feature_id").cloned().unwrap_or(Value::Null);
                let op_tid = op.get("tool_id").and_then(Value::as_str).unwrap_or("");
                if let Some(Value::Array(ops)) = planned.get_mut("operations") {
                    ops.push(Value::Object(op.clone()));
                }
                if let Some(Value::Array(pfids)) = planned.get_mut("planned_feature_ids") {
                    pfids.push(op_fid);
                }
                if let Some(ptool) = config_tools.get(op_tid) {
                    if let Some(Value::Object(st)) = selection.get_mut("tools") {
                        st.insert("partoff".to_string(), ptool.clone());
                    }
                }
            }
            if let Some(Value::Array(ops_arr)) = planned.get_mut("operations") {
                let mut ops_vec: Vec<JsonMap<String, Value>> = ops_arr
                    .iter()
                    .filter_map(|v| v.as_object().cloned())
                    .collect();
                _attach_exchange(&mut ops_vec, stock, config)?;
                *ops_arr = ops_vec.into_iter().map(Value::Object).collect();
            }
        }
    } else {
        planned = JsonMap::new();
        planned.insert("ok".to_string(), Value::Bool(true));
        planned.insert("operations".to_string(), Value::Array(Vec::new()));
        planned.insert("planned_feature_ids".to_string(), Value::Array(Vec::new()));
        planned.insert("blockers".to_string(), Value::Array(Vec::new()));
        if external.is_some() {
            let inside_walls = (hooks.internal_walls)(features);
            let owned = _groove_owned(features);
            let external_features: Vec<JsonMap<String, Value>> = clip_face_groove_collars(features)
                .into_iter()
                .filter(|f| {
                    let fid = f_id(f);
                    !owned.contains(fid)
                        && !inside_walls.contains(fid)
                        && !matches!(
                            f.get("kind").and_then(Value::as_str),
                            Some("groove" | "face_groove" | "bore")
                        )
                        && f.get("side").and_then(Value::as_str) != Some("id")
                })
                .collect();
            if !external_features.is_empty() {
                planned = plan_external_turning_operations(
                    &external_features,
                    Some(stock),
                    Some(&assignment),
                );
            }
        }
        if planned.get("ok") == Some(&Value::Bool(true)) {
            let clearance = stock_r + val_f64(Some(&rad_clr)).unwrap_or(0.0);
            let stock_z_max = val_f64(stock.get("z_max_mm")).unwrap_or(0.0);
            let initial = [
                stock_z_max + val_f64(Some(&ax_clr)).unwrap_or(0.0),
                clearance,
            ];
            let hole_feats = _hole_features(features);
            let sel_tools_now = selection
                .get("tools")
                .and_then(Value::as_object)
                .cloned()
                .unwrap_or_default();
            let sel_hole = selection.get("hole").and_then(Value::as_object);
            let is_tapping = sel_hole
                .and_then(|h| h.get("tapping"))
                .and_then(Value::as_bool)
                .unwrap_or(false);
            let hole_tasks = if is_tapping {
                tap_hole_operations(
                    &hole_feats,
                    &sel_tools_now,
                    sel_hole.unwrap(),
                    stock,
                    &assign_cut,
                )?
            } else {
                match (hooks.hole_operations)(
                    &hole_feats,
                    &sel_tools_now,
                    sel_hole,
                    stock,
                    &assign_cut,
                ) {
                    Ok(ops) => ops,
                    Err(HoleOpsError::HolePlanning(hb)) => {
                        let mut out = JsonMap::new();
                        out.insert("ok".to_string(), Value::Bool(false));
                        out.insert("operations".to_string(), Value::Array(Vec::new()));
                        out.insert("planned_feature_ids".to_string(), Value::Array(Vec::new()));
                        out.insert(
                            "blockers".to_string(),
                            Value::Array(hb.into_iter().map(Value::Object).collect()),
                        );
                        out.insert("selected_tools".to_string(), Value::Array(Vec::new()));
                        out.insert(
                            "dimensions".to_string(),
                            selection
                                .get("dimensions")
                                .cloned()
                                .unwrap_or_else(|| Value::Array(Vec::new())),
                        );
                        out.insert("physical_machine_ready".to_string(), Value::Bool(false));
                        out.insert("qualification_sha256".to_string(), Value::Null);
                        return Ok(out);
                    }
                    Err(HoleOpsError::Other(e)) => return Err(e),
                }
            };
            let mut ops_vec: Vec<JsonMap<String, Value>> = planned
                .get("operations")
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
                .filter_map(|v| v.as_object().cloned())
                .collect();
            ops_vec.extend(hole_tasks);
            let mut pfids: Vec<Value> = planned
                .get("planned_feature_ids")
                .and_then(Value::as_array)
                .cloned()
                .unwrap_or_default();
            for t in &ops_vec {
                if let Some(fid) = t.get("feature_id") {
                    pfids.push(fid.clone());
                }
            }
            let assign_rs = val_f64(assign_cut.get("radial_step_mm")).unwrap_or(1.0);
            let mut groove_cut = assign_cut.clone();
            groove_cut.insert(
                "radial_step_mm".to_string(),
                Value::from(assign_rs.min(1.0)),
            );

            for feature in features.iter() {
                if feature.get("kind").and_then(Value::as_str) != Some("groove") {
                    continue;
                }
                let fid = f_id(feature);
                let tool = sel_tools_now
                    .get(&format!("groove:{fid}"))
                    .and_then(Value::as_object)
                    .ok_or_else(|| ScError::KeyError(format!("groove:{fid}")))?;
                let is_id = feature.get("side").and_then(Value::as_str) == Some("id");
                let entry_d = val_f64(feature.get("entry_diameter_mm")).unwrap_or(0.0);
                let init_pos = if is_id {
                    vec![Value::from(initial[0]), Value::from(entry_d / 2.0 - 0.1)]
                } else {
                    vec![Value::from(initial[0]), Value::from(initial[1])]
                };
                let clr_r = if is_id {
                    entry_d / 2.0 - 0.1
                } else {
                    clearance
                };
                let mut op = JsonMap::new();
                op.insert("feature_id".to_string(), Value::String(fid.to_string()));
                op.insert("strategy".to_string(), Value::String("groove".to_string()));
                op.insert(
                    "tool_id".to_string(),
                    tool.get("assembly_id").cloned().unwrap_or(Value::Null),
                );
                op.insert("tool_code".to_string(), Value::from(102));
                op.insert("setup_id".to_string(), Value::String("turning".to_string()));
                op.insert(
                    "entry_diameter_mm".to_string(),
                    feature
                        .get("entry_diameter_mm")
                        .cloned()
                        .unwrap_or(Value::Null),
                );
                op.insert("initial_position_zr".to_string(), Value::Array(init_pos));
                op.insert("clearance_radius_mm".to_string(), Value::from(clr_r));
                op.insert("cutting".to_string(), Value::Object(groove_cut.clone()));
                ops_vec.push(op);
                pfids.push(Value::String(fid.to_string()));
            }
            let mouths = face_groove_mouths(features);
            for feature in features.iter() {
                if feature.get("kind").and_then(Value::as_str) != Some("face_groove") {
                    continue;
                }
                let fid = f_id(feature);
                let tool = sel_tools_now
                    .get(&format!("groove_face:{fid}"))
                    .and_then(Value::as_object)
                    .ok_or_else(|| ScError::KeyError(format!("groove_face:{fid}")))?;
                let source = source_edges_set(feature);
                let mouth = mouths.get(fid);
                let mut covered: Vec<Value> = features
                    .iter()
                    .filter(|f| f_id(f) != fid && !source.is_disjoint(&source_edges_set(f)))
                    .map(|f| Value::String(f_id(f).to_string()))
                    .collect();
                if let Some(m) = mouth {
                    if let Some(arr) = m.get("feature_ids").and_then(Value::as_array) {
                        covered.extend(arr.iter().cloned());
                    }
                }
                let mut op = JsonMap::new();
                op.insert("feature_id".to_string(), Value::String(fid.to_string()));
                op.insert(
                    "strategy".to_string(),
                    Value::String("face_groove".to_string()),
                );
                op.insert(
                    "operation_kind".to_string(),
                    Value::String("groove_od".to_string()),
                );
                op.insert(
                    "cutting_role".to_string(),
                    Value::String("groove".to_string()),
                );
                op.insert(
                    "tool_id".to_string(),
                    tool.get("assembly_id").cloned().unwrap_or(Value::Null),
                );
                op.insert("tool_code".to_string(), Value::from(102));
                op.insert("setup_id".to_string(), Value::String("turning".to_string()));
                op.insert(
                    "initial_position_zr".to_string(),
                    Value::Array(vec![Value::from(initial[0]), Value::from(initial[1])]),
                );
                op.insert("clearance_radius_mm".to_string(), Value::from(clearance));
                if let Some(m) = mouth {
                    let mut mzr = JsonMap::new();
                    mzr.insert(
                        "inner".to_string(),
                        m.get("inner").cloned().unwrap_or(Value::Null),
                    );
                    mzr.insert(
                        "outer".to_string(),
                        m.get("outer").cloned().unwrap_or(Value::Null),
                    );
                    op.insert("mouth_zr_mm".to_string(), Value::Object(mzr));
                }
                op.insert("covered_feature_ids".to_string(), Value::Array(covered));
                op.insert("cutting".to_string(), Value::Object(groove_cut.clone()));
                ops_vec.push(op);
                pfids.push(Value::String(fid.to_string()));
            }

            let parting_res = if plan_opts.parting {
                _parting_operation(
                    features,
                    stock,
                    config,
                    &selection,
                    &assignment,
                    material,
                    machine,
                )?
            } else {
                JsonMap::new()
            };
            if let Some(blocker) = parting_res.get("blocker").cloned() {
                planned = JsonMap::new();
                planned.insert("ok".to_string(), Value::Bool(false));
                planned.insert("operations".to_string(), Value::Array(Vec::new()));
                planned.insert("planned_feature_ids".to_string(), Value::Array(Vec::new()));
                planned.insert("blockers".to_string(), Value::Array(vec![blocker]));
            } else {
                if let Some(op) = parting_res.get("operation").and_then(Value::as_object) {
                    let op_fid = op.get("feature_id").cloned().unwrap_or(Value::Null);
                    let op_tid = op.get("tool_id").and_then(Value::as_str).unwrap_or("");
                    ops_vec.push(op.clone());
                    pfids.push(op_fid);
                    if let Some(ptool) = config_tools.get(op_tid) {
                        if let Some(Value::Object(st)) = selection.get_mut("tools") {
                            st.insert("partoff".to_string(), ptool.clone());
                        }
                    }
                }
                _attach_exchange(&mut ops_vec, stock, config)?;
                planned.insert(
                    "operations".to_string(),
                    Value::Array(ops_vec.into_iter().map(Value::Object).collect()),
                );
                planned.insert("planned_feature_ids".to_string(), Value::Array(pfids));
            }
        }
    }

    if planned.get("ok") == Some(&Value::Bool(true)) && external.is_some() {
        let hole_obj = selection.get("hole").and_then(Value::as_object);
        let centre = match hole_obj
            .and_then(|h| h.get("runs"))
            .and_then(Value::as_array)
        {
            Some(runs) if !runs.is_empty() => runs.iter().any(|r| {
                r.as_object()
                    .and_then(|m| m.get("hole"))
                    .and_then(Value::as_object)
                    .and_then(|h| h.get("centre_hole"))
                    .is_some_and(|v| !v.is_null() && v != &Value::Bool(false))
            }),
            _ => hole_obj
                .and_then(|h| h.get("centre_hole"))
                .is_some_and(|v| !v.is_null() && v != &Value::Bool(false)),
        };
        let cur_ops: Vec<JsonMap<String, Value>> = planned
            .get("operations")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(|v| v.as_object().cloned())
            .collect();
        let clipped = clip_face_groove_collars(features);
        let mut ops = _external_passes(
            &cur_ops,
            &clipped,
            stock,
            &selection,
            config,
            machine,
            plan_opts.front_face_first || centre,
            plan_opts.front_face_first,
        )?;
        let collars = face_groove_collars(features);
        let collar_leave = if !collars.is_empty() {
            val_f64(load_cutting_data()?.get("finish_allowance_mm")).unwrap_or(0.0)
        } else {
            0.0
        };
        for task in &mut ops {
            if task.get("strategy").and_then(Value::as_str) != Some("profile") {
                continue;
            }
            let mut ids: BTreeSet<String> = BTreeSet::new();
            if let Some(fid) = task.get("feature_id").and_then(Value::as_str) {
                ids.insert(fid.to_string());
            }
            if let Some(arr) = task.get("profile_feature_ids").and_then(Value::as_array) {
                for v in arr {
                    if let Some(s) = v.as_str() {
                        ids.insert(s.to_string());
                    }
                }
            }
            let max_collar = ids
                .iter()
                .filter_map(|i| collars.get(i).copied())
                .reduce(f64::max);
            if let Some(mc) = max_collar {
                task.insert(
                    "profile_z_min_mm".to_string(),
                    Value::from(mc + collar_leave),
                );
            }
        }

        let snapshot_ops = ops.clone();
        for groove_task in snapshot_ops {
            if groove_task.get("strategy").and_then(Value::as_str) != Some("groove") {
                continue;
            }
            let gfid = groove_task
                .get("feature_id")
                .and_then(Value::as_str)
                .unwrap_or("");
            let Some(groove) = features.iter().find(|f| f_id(f) == gfid) else {
                continue;
            };
            let Some(mouth) = groove_mouth_feature(features, groove) else {
                continue;
            };
            let mouth_r = val_f64(mouth.get("radius_mm")).unwrap_or(0.0);
            let mouth_w = val_f64(mouth.get("width_mm")).unwrap_or(0.0);
            let depth = stock_r - mouth_r;
            let clears = |blade: &JsonMap<String, Value>| -> bool {
                let gw = _quantity(blade, "groove_width_mm");
                gw.as_ref().is_some_and(|w| blade_fits(w, mouth_w, 0.01))
                    && val_f64(_quantity(blade, "max_groove_depth_mm").as_ref()).unwrap_or(0.0)
                        >= depth
            };
            let gtid = groove_task
                .get("tool_id")
                .and_then(Value::as_str)
                .unwrap_or("");
            let mut mouth_tool = config_tools
                .get(gtid)
                .and_then(Value::as_object)
                .cloned()
                .ok_or_else(|| ScError::KeyError(gtid.to_string()))?;
            if !clears(&mouth_tool) {
                let pool: Vec<JsonMap<String, Value>> =
                    _candidates(config, machine, "groove_external", material)?
                        .into_iter()
                        .filter(clears)
                        .collect();
                if pool.is_empty() {
                    continue;
                }
                mouth_tool = pool
                    .into_iter()
                    .min_by_key(|t| {
                        let gw = val_f64(_quantity(t, "groove_width_mm").as_ref()).unwrap_or(0.0);
                        (
                            tier_rank(Some(t)),
                            t.get("procurement").is_some_and(|p| !p.is_null()),
                            PyFloat(-gw),
                        )
                    })
                    .unwrap();
                if let Some(Value::Object(st)) = selection.get_mut("tools") {
                    st.insert(
                        format!("groove_mouth:{gfid}"),
                        Value::Object(mouth_tool.clone()),
                    );
                }
            }
            let mut mouth_task = groove_task.clone();
            mouth_task.insert(
                "strategy".to_string(),
                Value::String("groove_mouth".to_string()),
            );
            mouth_task.insert(
                "operation_kind".to_string(),
                Value::String("groove_od".to_string()),
            );
            mouth_task.insert(
                "tool_id".to_string(),
                mouth_tool
                    .get("assembly_id")
                    .cloned()
                    .unwrap_or(Value::Null),
            );
            mouth_task.insert(
                "notes".to_string(),
                Value::Array(vec![Value::String(
                    "The groove tool clears the blend mouth before arc finishing. The source blends and floor retain their dimensions.".to_string(),
                )]),
            );
            let mouth_src_ids: BTreeSet<String> = mouth
                .get("mouth_source_feature_ids")
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
                .filter_map(|v| v.as_str().map(ToString::to_string))
                .collect();
            let first = ops.iter().position(|t| {
                t.get("feature_id")
                    .and_then(Value::as_str)
                    .is_some_and(|fid| mouth_src_ids.contains(fid))
            });
            if let Some(idx) = first {
                ops.insert(idx, mouth_task);
                for task in &mut ops {
                    if task.get("strategy").and_then(Value::as_str) == Some("profile")
                        && task
                            .get("feature_id")
                            .and_then(Value::as_str)
                            .is_some_and(|fid| mouth_src_ids.contains(fid))
                    {
                        let cut = task.get("cutting").and_then(Value::as_object);
                        let leave = cut
                            .and_then(|c| val_f64(c.get("finish_allowance_mm")))
                            .unwrap_or(0.0)
                            .max(
                                cut.and_then(|c| val_f64(c.get("finish_stock_allowance_mm")))
                                    .unwrap_or(0.0),
                            );
                        task.insert("start_radius_mm".to_string(), Value::from(mouth_r + leave));
                    }
                }
            }
        }

        let gap_blockers = _fit_profile_blades(
            &mut ops,
            features,
            &mut selection,
            config,
            machine,
            material,
            Some(stock_r),
        )?;
        if !gap_blockers.is_empty() {
            planned = JsonMap::new();
            planned.insert("ok".to_string(), Value::Bool(false));
            planned.insert("operations".to_string(), Value::Array(Vec::new()));
            planned.insert("planned_feature_ids".to_string(), Value::Array(Vec::new()));
            planned.insert(
                "blockers".to_string(),
                Value::Array(gap_blockers.into_iter().map(Value::Object).collect()),
            );
        } else {
            _fewest_procured_blades(
                &mut ops,
                features,
                &mut selection,
                config,
                machine,
                material,
                stock,
            )?;
            _attach_exchange(&mut ops, stock, config)?;
            planned.insert(
                "operations".to_string(),
                Value::Array(ops.into_iter().map(Value::Object).collect()),
            );
        }
    }

    if planned.get("ok") == Some(&Value::Bool(true))
        && selection.get("hole").is_some_and(|h| !h.is_null())
    {
        let front_z = features
            .iter()
            .flat_map(pts_zr)
            .map(|p| p.0)
            .fold(f64::NEG_INFINITY, f64::max);
        let feature_map: IndexMap<String, &JsonMap<String, Value>> =
            features.iter().map(|f| (f_id(f).to_string(), f)).collect();
        if let Some(Value::Array(ops)) = planned.get_mut("operations") {
            for task_val in ops.iter_mut() {
                let Some(task) = task_val.as_object_mut() else {
                    continue;
                };
                if task.get("strategy").and_then(Value::as_str) != Some("profile") {
                    continue;
                }
                let has_pfids = task
                    .get("profile_feature_ids")
                    .and_then(Value::as_array)
                    .is_some_and(|a| !a.is_empty());
                if has_pfids {
                    continue;
                }
                if let Some(fid) = task.get("feature_id").and_then(Value::as_str) {
                    if let Some(&feat) = feature_map.get(fid) {
                        let fpts = pts_zr(feat);
                        if feat.get("side").and_then(Value::as_str) == Some("radial_wall")
                            && fpts.first().is_some_and(|p| (p.0 - front_z).abs() < 1e-7)
                        {
                            task.insert("face_to_axis".to_string(), Value::Bool(true));
                        }
                    }
                }
            }
        }
    }

    if planned.get("ok") == Some(&Value::Bool(true)) {
        let mut ops_vec: Vec<JsonMap<String, Value>> = planned
            .get("operations")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(|v| v.as_object().cloned())
            .collect();
        let cut_sel = opts_map.get("cutting_selection").and_then(Value::as_object);
        match apply_cutting_data(
            &mut ops_vec,
            features,
            config,
            machine,
            cut_mat,
            plan_opts.ra_um,
            cut_sel,
        ) {
            Ok(()) => {
                planned.insert(
                    "operations".to_string(),
                    Value::Array(ops_vec.into_iter().map(Value::Object).collect()),
                );
            }
            Err(exc) => {
                let mut b = JsonMap::new();
                b.insert(
                    "code".to_string(),
                    Value::String("invalid_request".to_string()),
                );
                b.insert(
                    "message".to_string(),
                    Value::String(exc.message().to_string()),
                );
                planned = JsonMap::new();
                planned.insert("ok".to_string(), Value::Bool(false));
                planned.insert("operations".to_string(), Value::Array(Vec::new()));
                planned.insert("planned_feature_ids".to_string(), Value::Array(Vec::new()));
                planned.insert("blockers".to_string(), Value::Array(vec![Value::Object(b)]));
            }
        }
    }

    let mut paths: Vec<String> = _used_paths(&selection)
        .into_iter()
        .filter(|p| !p.starts_with("setup."))
        .collect();
    paths.extend([
        "setup.x_offset_mm".to_string(),
        "setup.z_offset_mm".to_string(),
        "machine.x_travel_mm".to_string(),
        "machine.z_travel_mm".to_string(),
    ]);
    let known_paths: Vec<String> = paths
        .into_iter()
        .filter(|p| _path_known(config, p))
        .collect();
    let digest = match binding_sha256(config, &known_paths) {
        Ok(d) => {
            let mut extra = JsonMap::new();
            for name in [
                "exchange_radius_mm",
                "exchange_length_mm",
                "holder_standoff_mm",
            ] {
                if let Some(v) = prov.get(name) {
                    extra.insert(name.to_string(), v.clone());
                }
            }
            let combined = format!(
                "{d}{}",
                py_json_dumps(&Value::Object(extra), true, None, false)
            );
            py_sha256_hex(combined.as_bytes())
        }
        Err(_) => {
            let dims = selection
                .get("dimensions")
                .cloned()
                .unwrap_or_else(|| Value::Array(Vec::new()));
            let dumped = py_json_dumps(&dims, true, None, false);
            py_sha256_hex(dumped.as_bytes())
        }
    };

    let mut access: Vec<JsonMap<String, Value>> = Vec::new();
    if let Some(ref ext) = external {
        if planned.get("ok") == Some(&Value::Bool(true)) {
            if let Some(demand) = _access_demand(ext, features, stock) {
                let chk = validate_collision_reach(config, &demand, None)?;
                let chk_ok = chk.get("ok") == Some(&Value::Bool(true));
                if !chk_ok {
                    let chk_issues = chk
                        .get("issues")
                        .cloned()
                        .unwrap_or_else(|| Value::Array(Vec::new()));
                    planned = JsonMap::new();
                    planned.insert("ok".to_string(), Value::Bool(false));
                    planned.insert("operations".to_string(), Value::Array(Vec::new()));
                    planned.insert("planned_feature_ids".to_string(), Value::Array(Vec::new()));
                    planned.insert("blockers".to_string(), chk_issues);
                }
                access.push(chk);
            }
        }
    }

    let sel_blockers = selection
        .get("blockers")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    let plan_blockers = planned
        .get("blockers")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    let plan_ok = planned.get("ok") == Some(&Value::Bool(true));
    let mut combined_blockers = sel_blockers.clone();
    combined_blockers.extend(plan_blockers);

    let mut selected_tools: Vec<Value> = Vec::new();
    if let Some(st) = selection.get("tools").and_then(Value::as_object) {
        for (duty, tool_val) in st {
            if let Some(tool) = tool_val.as_object() {
                let mut item = JsonMap::new();
                item.insert("duty".to_string(), Value::String(duty.clone()));
                item.insert(
                    "assembly_id".to_string(),
                    tool.get("assembly_id").cloned().unwrap_or(Value::Null),
                );
                item.insert(
                    "role".to_string(),
                    tool.get("role").cloned().unwrap_or(Value::Null),
                );
                item.insert(
                    "procurement".to_string(),
                    tool.get("procurement").cloned().unwrap_or(Value::Null),
                );
                selected_tools.push(Value::Object(item));
            }
        }
    }

    let mut out = JsonMap::new();
    out.insert(
        "ok".to_string(),
        Value::Bool(plan_ok && sel_blockers.is_empty()),
    );
    out.insert(
        "operations".to_string(),
        if plan_ok {
            planned
                .get("operations")
                .cloned()
                .unwrap_or_else(|| Value::Array(Vec::new()))
        } else {
            Value::Array(Vec::new())
        },
    );
    out.insert(
        "planned_feature_ids".to_string(),
        if plan_ok {
            planned
                .get("planned_feature_ids")
                .cloned()
                .unwrap_or_else(|| Value::Array(Vec::new()))
        } else {
            Value::Array(Vec::new())
        },
    );
    out.insert("blockers".to_string(), Value::Array(combined_blockers));
    out.insert("selected_tools".to_string(), Value::Array(selected_tools));
    out.insert(
        "dimensions".to_string(),
        selection
            .get("dimensions")
            .cloned()
            .unwrap_or_else(|| Value::Array(Vec::new())),
    );
    out.insert(
        "access_checks".to_string(),
        Value::Array(access.into_iter().map(Value::Object).collect()),
    );
    out.insert("qualification_sha256".to_string(), Value::String(digest));
    out.insert("physical_machine_ready".to_string(), Value::Bool(false));
    out.insert(
        "corner_specs".to_string(),
        selection
            .get("corner_specs")
            .cloned()
            .unwrap_or_else(|| Value::Array(Vec::new())),
    );
    out.insert(
        "deviations".to_string(),
        selection
            .get("deviations")
            .cloned()
            .unwrap_or_else(|| Value::Array(Vec::new())),
    );
    out.insert(
        "corner_options".to_string(),
        Value::Object(selected_options),
    );
    out.insert(
        "warnings".to_string(),
        selection
            .get("warnings")
            .cloned()
            .unwrap_or_else(|| Value::Array(Vec::new())),
    );
    Ok(out)
}

// py: lathe_cam/uploaded_turning.py::_path_known @ dbbe9f52cfc1
pub fn _path_known(config: &JsonMap<String, Value>, path: &str) -> bool {
    match get_quantity(config, path) {
        Ok(q) => q.get("value").is_some_and(|v| !v.is_null()),
        Err(_) => false,
    }
}

// py: lathe_cam/uploaded_turning.py::_access_demand @ eb935afd2799
pub fn _access_demand(
    tool: &JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
    stock: &JsonMap<String, Value>,
) -> Option<JsonMap<String, Value>> {
    let radii: Vec<f64> = features.iter().flat_map(pts_zr).map(|p| p.1).collect();
    if radii.is_empty() {
        return None;
    }
    let radius = radii.into_iter().reduce(f64::max)?;
    let z_min = val_f64(stock.get("z_min_mm")).unwrap_or(0.0);
    let z_max = val_f64(stock.get("z_max_mm")).unwrap_or(0.0);
    let mut out = JsonMap::new();
    out.insert(
        "assembly_id".to_string(),
        tool.get("assembly_id").cloned().unwrap_or(Value::Null),
    );
    out.insert("required_reach_mm".to_string(), Value::from(1.0));
    out.insert(
        "tip_zr".to_string(),
        Value::Array(vec![Value::from(z_max + 5.0), Value::from(radius + 1.0)]),
    );
    out.insert(
        "stock_polygon".to_string(),
        Value::Array(vec![
            Value::Array(vec![Value::from(z_min), Value::from(0.0)]),
            Value::Array(vec![Value::from(z_max), Value::from(0.0)]),
            Value::Array(vec![Value::from(z_max), Value::from(radius)]),
            Value::Array(vec![Value::from(z_min), Value::from(radius)]),
        ]),
    );
    Some(out)
}

// py: lathe_cam/uploaded_turning.py::_cutting_polygon @ f4e5dced4c88
pub fn _cutting_polygon(tool: &JsonMap<String, Value>, role: &str) -> ScResult<Vec<[f64; 2]>> {
    if let Some(configured) = _quantity(tool, "cutting_polygon") {
        if let Some(arr) = configured.as_array() {
            let mut out = Vec::with_capacity(arr.len());
            for p in arr {
                if let Some(pair) = p.as_array() {
                    if let (Some(z), Some(r)) = (val_f64(pair.first()), val_f64(pair.get(1))) {
                        out.push([z, r]);
                    }
                }
            }
            return Ok(out);
        }
    }
    if role == "form_knurl" {
        let row = tool
            .get("procurement")
            .and_then(Value::as_object)
            .ok_or_else(|| ScError::KeyError("procurement".to_string()))?;
        let width = val_f64(row.get("wheel_width_mm"))
            .ok_or_else(|| ScError::KeyError("wheel_width_mm".to_string()))?;
        let diameter = val_f64(row.get("wheel_diameter_mm"))
            .ok_or_else(|| ScError::KeyError("wheel_diameter_mm".to_string()))?;
        return Ok(vec![
            [-width / 2.0, 0.0],
            [width / 2.0, 0.0],
            [width / 2.0, diameter],
            [-width / 2.0, diameter],
        ]);
    }
    if role == "ream" {
        let hooks = axial_hooks()?;
        return (hooks.reamer_cutting_polygon)(tool);
    }
    if matches!(role, "thread_external" | "thread_internal") {
        let sign = if role == "thread_external" { 1.0 } else { -1.0 };
        let half = 2.0 / 3.0_f64.sqrt();
        return Ok(vec![[0.0, 0.0], [half, sign * 2.0], [-half, sign * 2.0]]);
    }
    if matches!(role, "drill" | "center_drill" | "pilot_drill") {
        if let Some(proc) = tool.get("procurement").and_then(Value::as_object) {
            if proc.get("tool_kind").and_then(Value::as_str) == Some("centre_drill") {
                return Ok(centre_drill_polygon(proc)?
                    .into_iter()
                    .map(|(z, r)| [z, r])
                    .collect());
            }
        }
        let radius = val_f64(_quantity(tool, "drill_dia_mm").as_ref())
            .ok_or_else(|| ScError::KeyError("drill_dia_mm".to_string()))?
            / 2.0;
        let angle = val_f64(_quantity(tool, "point_angle_deg").as_ref())
            .ok_or_else(|| ScError::KeyError("point_angle_deg".to_string()))?;
        let point = if angle == 180.0 {
            0.0
        } else {
            radius / (angle / 2.0).to_radians().tan()
        };
        let length = val_f64(_quantity(tool, "flute_length_mm").as_ref())
            .filter(|&x| x != 0.0)
            .or_else(|| {
                tool.get("procurement")
                    .and_then(Value::as_object)
                    .and_then(|p| val_f64(p.get("flute_length_mm")))
                    .filter(|&x| x != 0.0)
            })
            .or_else(|| val_f64(_quantity(tool, "max_depth_mm").as_ref()))
            .ok_or_else(|| ScError::KeyError("max_depth_mm".to_string()))?;
        if length <= point + 1e-9 {
            return Ok(vec![[0.0, 0.0], [point, radius], [point, 0.0]]);
        }
        return Ok(vec![
            [0.0, 0.0],
            [point, radius],
            [length, radius],
            [length, 0.0],
        ]);
    }
    let nose = val_f64(_quantity(tool, "nose_radius_mm").as_ref())
        .filter(|&x| x != 0.0)
        .unwrap_or(0.4);
    if role == "bore" {
        return Ok(vec![
            [0.0, 0.0],
            [2.0 * nose, 0.0],
            [2.0 * nose, -nose],
            [0.0, -nose],
        ]);
    }
    let width = val_f64(_quantity(tool, "groove_width_mm").as_ref());
    if role == "groove_face" {
        let row = tool.get("procurement").and_then(Value::as_object);
        let depth = val_f64(_quantity(tool, "max_groove_depth_mm").as_ref())
            .filter(|&x| x != 0.0)
            .or_else(|| {
                row.and_then(|r| val_f64(r.get("max_groove_depth_mm")))
                    .filter(|&x| x != 0.0)
            })
            .unwrap_or(3.0);
        let span = width.filter(|&x| x != 0.0).unwrap_or(3.0);
        return Ok(vec![[0.0, 0.0], [depth, 0.0], [depth, span], [0.0, span]]);
    }
    if matches!(role, "groove_external" | "groove_internal") {
        if let (Some(w), Some(nr)) = (
            width.filter(|&x| x != 0.0),
            val_f64(_quantity(tool, "nose_radius_mm").as_ref()).filter(|&x| x != 0.0),
        ) {
            let sign = if role == "groove_internal" { -1.0 } else { 1.0 };
            return Ok(blade_polygon(w, nr.max(0.4), nr, sign)
                .into_iter()
                .map(|(z, r)| [z, r])
                .collect());
        }
    }
    if role.starts_with("groove") || role == "partoff" {
        let span = width.filter(|&x| x != 0.0).unwrap_or(3.0);
        let radial = if role == "groove_internal" {
            -nose.max(0.4)
        } else {
            nose.max(0.4)
        };
        return Ok(vec![[0.0, 0.0], [span, 0.0], [span, radial], [0.0, radial]]);
    }
    let z_len = (4.0 * nose).max(1.0);
    Ok(vec![
        [0.0, 0.0],
        [z_len, 0.0],
        [z_len, 2.0 * nose],
        [0.0, 2.0 * nose],
    ])
}

// py: lathe_cam/uploaded_turning.py::_shank_setback @ 6cae19e81812
pub fn _shank_setback(tool: &JsonMap<String, Value>, shank: f64) -> f64 {
    let proc_code = tool
        .get("procurement")
        .and_then(Value::as_object)
        .and_then(|r| r.get("holder_sku").or_else(|| r.get("holder_iso")))
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty());
    let top_code = tool
        .get("holder_sku")
        .or_else(|| tool.get("holder_iso"))
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty());
    let q_code = _quantity(tool, "holder_sku").or_else(|| _quantity(tool, "holder_iso"));
    let code = proc_code
        .or(top_code)
        .or_else(|| q_code.as_ref().and_then(Value::as_str));
    let decoded = match code {
        Some(c) if !c.is_empty() => decode_holder(Some(c)),
        _ => JsonMap::new(),
    };
    let shank_int = py_round(shank, 0) as i64;
    let f1 = ISO_5608_F1_MM
        .iter()
        .find_map(|&(k, v)| if k == shank_int { Some(v) } else { None });
    if decoded.get("family").and_then(Value::as_str) == Some("external")
        && matches!(decoded.get("hand").and_then(Value::as_str), Some("R" | "L"))
        && f1.is_some()
        && decoded
            .get("style_code")
            .and_then(Value::as_str)
            .is_some_and(|s| ISO_5608_F1_STYLES.contains(&s))
        && val_f64(decoded.get("shank_width_mm")) == Some(shank_int as f64)
    {
        return 0.2_f64.max(f1.unwrap() - shank);
    }
    0.2
}

// py: lathe_cam/uploaded_turning.py::_holder_polygon @ 47686852e5bd
pub fn _holder_polygon(
    tool: &JsonMap<String, Value>,
    role: Option<&str>,
) -> ScResult<Option<Value>> {
    if let Some(envelope) = _quantity(tool, "holder_clearance_envelope") {
        return Ok(Some(envelope));
    }
    let role_str = role.unwrap_or("");
    if role_str == "form_knurl" {
        let row = tool
            .get("procurement")
            .and_then(Value::as_object)
            .ok_or_else(|| ScError::KeyError("procurement".to_string()))?;
        let width = val_f64(row.get("wheel_width_mm")).unwrap_or(0.0);
        let diameter = val_f64(row.get("wheel_diameter_mm")).unwrap_or(0.0);
        let shank_w = val_f64(row.get("shank_width_mm")).unwrap_or(0.0);
        let half = (width / 2.0 + 3.0).max(shank_w / 2.0);
        return Ok(Some(poly_to_val(&[
            [-half, diameter / 2.0],
            [half, diameter / 2.0],
            [half, diameter / 2.0 + 32.0],
            [-half, diameter / 2.0 + 32.0],
        ])));
    }
    if role_str == "thread_internal" {
        let shank = val_f64(_quantity(tool, "shank_diameter_mm").as_ref())
            .filter(|&x| x != 0.0)
            .unwrap_or(16.0);
        return Ok(Some(poly_to_val(&[
            [2.0, -2.0],
            [40.0, -2.0],
            [40.0, -2.0 - shank],
            [2.0, -2.0 - shank],
        ])));
    }
    if matches!(role_str, "drill" | "center_drill" | "pilot_drill" | "ream") {
        let proc = tool.get("procurement").and_then(Value::as_object);
        let length = val_f64(_quantity(tool, "flute_length_mm").as_ref())
            .filter(|&x| x != 0.0)
            .or_else(|| {
                proc.and_then(|p| val_f64(p.get("flute_length_mm")))
                    .filter(|&x| x != 0.0)
            })
            .or_else(|| val_f64(_quantity(tool, "max_depth_mm").as_ref()))
            .unwrap_or(0.0);
        let radius = val_f64(_quantity(tool, "actual_shank_mm").as_ref())
            .filter(|&x| x != 0.0)
            .or_else(|| {
                proc.and_then(|p| val_f64(p.get("actual_shank_mm")))
                    .filter(|&x| x != 0.0)
            })
            .or_else(|| val_f64(_quantity(tool, "drill_dia_mm").as_ref()))
            .unwrap_or(0.0)
            / 2.0;
        let geom = tool
            .get("drill_geometry")
            .and_then(Value::as_object)
            .or(proc);
        if let Some(body) = geom
            .and_then(|g| g.get("drill_depth_basis"))
            .and_then(Value::as_object)
        {
            let exposed = val_f64(_quantity(tool, "projection_mm").as_ref()).unwrap_or(0.0);
            let socket_radius = val_f64(body.get("socket_body_diameter_mm")).unwrap_or(0.0) / 2.0;
            let socket_end = exposed + val_f64(body.get("socket_body_length_mm")).unwrap_or(0.0);
            return Ok(Some(poly_to_val(&[
                [length, 0.0],
                [socket_end, 0.0],
                [socket_end, socket_radius],
                [exposed, socket_radius],
                [exposed, radius],
                [length, radius],
            ])));
        }
        return Ok(Some(poly_to_val(&[
            [length, 0.0],
            [length + 32.0, 0.0],
            [length + 32.0, radius],
            [length, radius],
        ])));
    }
    if matches!(role_str, "bore" | "groove_internal") {
        let Some(shank) = val_f64(_quantity(tool, "shank_diameter_mm").as_ref()) else {
            return Ok(None);
        };
        let Some(reach) = val_f64(_quantity(tool, "reach_mm").as_ref()) else {
            return Ok(None);
        };
        let decoded = decode_holder(Some(&format!("S{:02}K-SCLCR-06", shank as i64)));
        let geometry = tool.get("bar_geometry").and_then(Value::as_object);
        let mut offset = geometry
            .and_then(|g| val_f64(g.get("f_mm")))
            .filter(|&x| x != 0.0)
            .or_else(|| {
                tool.get("procurement")
                    .and_then(Value::as_object)
                    .and_then(|p| val_f64(p.get("f_mm")))
                    .filter(|&x| x != 0.0)
            })
            .or_else(|| val_f64(decoded.get("f_mm")).filter(|&x| x != 0.0))
            .unwrap_or(shank / 2.0 + 1.0);
        if role_str == "groove_internal" {
            if let Some(off) = groove_bar_offset(tool).0 {
                if off != 0.0 {
                    offset = off;
                }
            }
        }
        let setback = if role_str == "bore" {
            geometry
                .and_then(|g| val_f64(g.get("insert_protrusion_mm")))
                .filter(|&x| x != 0.0)
                .unwrap_or(2.0)
        } else {
            val_f64(_quantity(tool, "groove_width_mm").as_ref()).unwrap_or(0.0) + 0.5
        };
        return Ok(Some(poly_to_val(&[
            [setback, -offset - shank / 2.0],
            [reach, -offset - shank / 2.0],
            [reach, -offset + shank / 2.0],
            [setback, -offset + shank / 2.0],
        ])));
    }
    if role_str == "groove_face" {
        let empty = JsonMap::new();
        let row = tool
            .get("procurement")
            .and_then(Value::as_object)
            .unwrap_or(&empty);
        let width = val_f64(_quantity(tool, "groove_width_mm").as_ref())
            .filter(|&x| x != 0.0)
            .unwrap_or(3.0);
        let depth = val_f64(_quantity(tool, "max_groove_depth_mm").as_ref())
            .filter(|&x| x != 0.0)
            .or_else(|| val_f64(row.get("max_groove_depth_mm")).filter(|&x| x != 0.0))
            .unwrap_or(3.0);
        let (shank, band, _assumed) = shank_place(row, Some(depth));
        return Ok(Some(poly_to_val(&[
            [depth, 0.0],
            [shank + band, 0.0],
            [shank + band, 30.0],
            [shank, 30.0],
            [shank, width],
            [depth, width],
        ])));
    }
    if matches!(role_str, "groove_external" | "partoff") {
        let width = val_f64(_quantity(tool, "groove_width_mm").as_ref())
            .filter(|&x| x != 0.0)
            .unwrap_or(3.0);
        let half = (width * 0.3).min(width / 2.0 - 0.05);
        let inner = if role_str == "partoff" {
            val_f64(_quantity(tool, "reach_mm").as_ref()).unwrap_or(0.0)
        } else {
            val_f64(_quantity(tool, "holder_standoff_mm").as_ref()).unwrap_or(0.0)
        };
        let middle = width / 2.0;
        return Ok(Some(poly_to_val(&[
            [middle - half, inner],
            [middle + half, inner],
            [middle + half, inner + 8.0],
            [middle - half, inner + 8.0],
        ])));
    }
    let shank = val_f64(_quantity(tool, "shank_height_mm").as_ref())
        .filter(|&x| x != 0.0)
        .or_else(|| val_f64(_quantity(tool, "shank_diameter_mm").as_ref()).filter(|&x| x != 0.0))
        .unwrap_or(25.0);
    let behind = _shank_setback(tool, shank);
    let mut polygon = vec![
        [behind, shank],
        [behind + shank, shank],
        [behind + shank, shank + 8.0],
        [behind, shank + 8.0],
    ];
    let cuts_toward_chuck = tool.get("tip_direction").and_then(Value::as_i64) == Some(3)
        || _quantity(tool, "tip_direction").and_then(|v| v.as_i64()) == Some(3)
        || tool.get("layout_code").and_then(Value::as_str) == Some("M04")
        || tool.get("tool_side").and_then(Value::as_str) == Some("x_positive")
        || tool
            .get("procurement")
            .and_then(Value::as_object)
            .and_then(|p| p.get("layout_code"))
            .and_then(Value::as_str)
            == Some("M04");
    if _quantity(tool, "hand").and_then(|v| v.as_str().map(ToString::to_string))
        == Some("left_hand".to_string())
        && !cuts_toward_chuck
    {
        polygon = polygon.into_iter().rev().map(|[z, r]| [-z, r]).collect();
    }
    Ok(Some(poly_to_val(&polygon)))
}

// py: lathe_cam/uploaded_turning.py::trapezoidal_insert_polygon @ 00b28362eabe
pub fn trapezoidal_insert_polygon(
    row: &JsonMap<String, Value>,
    role: &str,
) -> Option<Vec<[f64; 2]>> {
    let code = row
        .get("insert_code")
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
        .or_else(|| row.get("insert_iso").and_then(Value::as_str));
    let insert = decode_insert(code);
    let angle = thread_tool_angle(row, Some(&insert)).ok()??;
    if angle != 30.0 {
        return None;
    }
    let tip = thread_tool_tip_width_mm(row, Some(&insert)).ok()??;
    let bounds = row.get("pitch_range_mm");
    let pitch = val_f64(insert.get("thread_pitch_mm"))
        .filter(|&x| x != 0.0)
        .or_else(|| {
            if _valid_thread_pitch_range(bounds) {
                bounds
                    .and_then(Value::as_array)
                    .and_then(|a| a.iter().filter_map(|v| val_f64(Some(v))).reduce(f64::max))
            } else {
                None
            }
        })?;
    let clearance = trapezoidal_crest_clearance_mm(pitch).ok()?;
    let height = val_f64(row.get("profile_height_mm"))
        .filter(|&x| x != 0.0)
        .unwrap_or(0.5 * pitch + 2.0 * clearance);
    let sign = if role == "thread_external" { 1.0 } else { -1.0 };
    let flank = height * (15.0_f64).to_radians().tan();
    Some(vec![
        [tip / 2.0, 0.0],
        [tip / 2.0 + flank, sign * height],
        [-tip / 2.0 - flank, sign * height],
        [-tip / 2.0, 0.0],
    ])
}

// py: lathe_cam/uploaded_turning.py::_valid_thread_pitch_range @ 4af9ab6245e0
pub fn _valid_thread_pitch_range(value: Option<&Value>) -> bool {
    let Some(arr) = value.and_then(Value::as_array) else {
        return false;
    };
    if arr.len() != 2 || !arr.iter().all(finite) {
        return false;
    }
    let (Some(a), Some(b)) = (val_f64(arr.first()), val_f64(arr.get(1))) else {
        return false;
    };
    0.0 < a && a <= b
}

// py: lathe_cam/uploaded_turning.py::tool_from_configuration @ d6141064b284
pub fn tool_from_configuration(
    tool: &JsonMap<String, Value>,
    row: &JsonMap<String, Value>,
    material: &Value,
    exact_rounding: bool,
) -> ScResult<ToolContract> {
    let role = row
        .get("role")
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
        .unwrap_or("od_rough");
    if role == "tap" {
        let holder_id = row
            .get("holder_id")
            .and_then(Value::as_str)
            .ok_or_else(|| ScError::KeyError("holder_id".to_string()))?;
        let cat = catalogue_rows_ref();
        let holder = cat
            .iter()
            .find(|r| r.get("assembly_id").and_then(Value::as_str) == Some(holder_id))
            .ok_or_else(|| ScError::KeyError(holder_id.to_string()))?;
        let (cutter, body) = tap_tool_geometry(row, holder)?;
        let mut payload = JsonMap::new();
        payload.insert(
            "assembly_id".to_string(),
            row.get("assembly_id").cloned().unwrap_or(Value::Null),
        );
        payload.insert("role".to_string(), Value::String("tap".to_string()));
        payload.insert("iso_assembly".to_string(), Value::Object(row.clone()));
        payload.insert(
            "cutting_polygon".to_string(),
            _quantity(tool, "cutting_polygon").unwrap_or_else(|| poly_to_val(&cutter)),
        );
        payload.insert(
            "holder_zr_mm".to_string(),
            _quantity(tool, "holder_clearance_envelope").unwrap_or_else(|| poly_to_val(&body)),
        );
        payload.insert(
            "ir_reference".to_string(),
            Value::String("tap_tip".to_string()),
        );
        let target_class = crate::material_classes::resolve_material(material)
            .ok()
            .map(|mc| mc.name);
        let mut mats: Vec<Value> = row
            .get("materials")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter(|m| {
                *m == material
                    || target_class.as_ref().is_some_and(|tc| {
                        m.as_str().is_some_and(|s| {
                            crate::material_classes::row_material_classes(&[s.to_string()])
                                .contains(tc)
                        })
                    })
            })
            .cloned()
            .collect();
        if let Some(suit) = _quantity(tool, "material_suitability") {
            let allowed: Vec<Value> = match suit {
                Value::Array(a) => a,
                other => vec![other],
            };
            let allowed_strs: Vec<String> = allowed
                .iter()
                .filter_map(|v| v.as_str().map(ToString::to_string))
                .collect();
            let allowed_classes = crate::material_classes::row_material_classes(&allowed_strs);
            mats.retain(|m| {
                allowed.contains(m)
                    || m.as_str().is_some_and(|s| {
                        crate::material_classes::row_material_classes(&[s.to_string()])
                            .iter()
                            .any(|c| allowed_classes.contains(c))
                    })
            });
        }
        payload.insert("materials".to_string(), Value::Array(mats));
        for name in ["reach_mm", "max_depth_mm"] {
            let row_v = val_f64(row.get(name)).unwrap_or(0.0);
            let qv = _quantity(tool, name);
            if let Some(ref val) = qv {
                if !finite(val) || val_f64(Some(val)).is_none_or(|x| x <= 0.0) {
                    payload.insert(name.to_string(), val.clone());
                    continue;
                }
                let qnum = val_f64(Some(val)).unwrap_or(row_v);
                payload.insert(name.to_string(), Value::from(row_v.min(qnum)));
            } else {
                payload.insert(name.to_string(), Value::from(row_v));
            }
        }
        for name in ["max_rpm", "maximum_feed"] {
            if let Some(v) = _quantity(tool, name) {
                payload.insert(name.to_string(), v);
            }
        }
        let dim_src = row
            .get("dimension_source")
            .and_then(Value::as_str)
            .unwrap_or("");
        let mut adapted = adapt_tool(
            &payload,
            dim_src,
            "standard_catalogue_with_provisional_installation",
            None,
            None,
        );
        if payload.contains_key("maximum_feed") {
            let field = tool
                .get("limits")
                .and_then(Value::as_object)
                .and_then(|l| l.get("maximum_feed"))
                .and_then(Value::as_object)
                .or_else(|| {
                    tool.get("fields")
                        .and_then(Value::as_object)
                        .and_then(|f| f.get("maximum_feed"))
                        .and_then(Value::as_object)
                });
            let unit = field
                .and_then(|f| f.get("unit"))
                .and_then(Value::as_str)
                .unwrap_or("mm/rev");
            if let Some(lim) = adapted.limits.get_mut("maximum_feed") {
                lim.unit = Some(unit.to_string());
            }
        }
        return Ok(adapted);
    }

    let nominal = nominal_tool_geometry(row);
    let mut polygon: Option<Value> = nominal
        .get("cutting_polygon_zr_mm")
        .filter(|v| !v.is_null())
        .cloned();
    let has_nom_poly = polygon.is_some();
    if row.get("tool_kind").and_then(Value::as_str) == Some("centre_drill")
        && _quantity(tool, "cutting_polygon").is_none()
    {
        let pts: Vec<[f64; 2]> = centre_drill_polygon(row)?
            .into_iter()
            .map(|(z, r)| [z, r])
            .collect();
        polygon = Some(poly_to_val(&pts));
    }
    if row.get("tool_kind").and_then(Value::as_str) == Some("morse_taper_reamer")
        && _quantity(tool, "cutting_polygon").is_none()
    {
        let hooks = axial_hooks()?;
        let pts = (hooks.taper_reamer_polygon)(row)?;
        polygon = Some(poly_to_val(&pts));
    }
    if matches!(role, "thread_external" | "thread_internal")
        && polygon.is_none()
        && _quantity(tool, "cutting_polygon").is_none()
    {
        if let Some(tp) = trapezoidal_insert_polygon(row, role) {
            polygon = Some(poly_to_val(&tp));
        }
    }

    let mut states = JsonMap::new();
    for bucket in ["fields", "limits"] {
        if let Some(map) = tool.get(bucket).and_then(Value::as_object) {
            for (name, field_val) in map {
                let st = field_val
                    .as_object()
                    .and_then(|f| f.get("state"))
                    .and_then(Value::as_str)
                    .filter(|s| !s.is_empty())
                    .unwrap_or("assumed");
                states.insert(name.clone(), Value::String(st.to_string()));
            }
        }
    }

    let effective_poly = match polygon {
        Some(ref p) => p.clone(),
        None => poly_to_val(&_cutting_polygon(tool, role)?),
    };
    let holder_poly = _holder_polygon(tool, Some(role))?;
    let ir_ref = if has_nom_poly {
        nominal
            .get("reference_point")
            .cloned()
            .unwrap_or_else(|| Value::String("nose_centre".to_string()))
    } else {
        _quantity(tool, "reference_point")
            .unwrap_or_else(|| Value::String("nose_centre".to_string()))
    };
    let q_nose = _quantity(tool, "nose_radius_mm");
    let max_depth = _quantity(tool, "max_depth_mm").or_else(|| _quantity(tool, "reach_mm"));

    let mut payload = JsonMap::new();
    payload.insert(
        "assembly_id".to_string(),
        tool.get("assembly_id").cloned().unwrap_or(Value::Null),
    );
    payload.insert(
        "role".to_string(),
        Value::String((if role == "pilot_drill" { "drill" } else { role }).to_string()),
    );
    if let Some(ic) = row.get("insert_code").filter(|v| !v.is_null()) {
        payload.insert("insert_code".to_string(), ic.clone());
    }
    if let Some(hs) = row.get("holder_sku").filter(|v| !v.is_null()) {
        payload.insert("holder_sku".to_string(), hs.clone());
    }
    payload.insert("iso_assembly".to_string(), Value::Object(row.clone()));
    payload.insert("cutting_polygon".to_string(), effective_poly);
    if let Some(hp) = holder_poly {
        payload.insert("holder_zr_mm".to_string(), hp);
    }
    payload.insert("ir_reference".to_string(), ir_ref);
    if let Some(ref v) = q_nose {
        payload.insert("nose_radius_mm".to_string(), v.clone());
    }
    for (dst, src) in [
        ("projection_mm", "projection_mm"),
        ("centre_height_mm", "centre_height_mm"),
        ("orientation", "hand"),
        ("reach_mm", "reach_mm"),
        ("min_bore_mm", "min_bore_mm"),
        ("groove_width_mm", "groove_width_mm"),
        ("maximum_doc", "maximum_doc"),
        ("pitch_range_mm", "pitch_range_mm"),
    ] {
        if let Some(v) = _quantity(tool, src) {
            payload.insert(dst.to_string(), v);
        }
    }
    if let Some(ref md) = max_depth {
        payload.insert("max_depth_mm".to_string(), md.clone());
    }
    payload.insert(
        "materials".to_string(),
        Value::Array(vec![material.clone()]),
    );
    payload.insert("physical_evidence".to_string(), Value::Bool(false));

    if exact_rounding && matches!(role, "od_finish" | "bore") {
        if let Some(core) = nominal
            .get("rounded_insert_core_zr_mm")
            .filter(|v| !v.is_null())
        {
            if val_f64(nominal.get("nose_radius_mm")) == val_f64(q_nose.as_ref()) {
                payload.insert("rounded_insert_core_zr_mm".to_string(), core.clone());
            }
        }
    }

    if matches!(role, "thread_external" | "thread_internal") {
        payload.insert(
            "ir_reference".to_string(),
            Value::String("thread_tip".to_string()),
        );
        states.insert(
            "ir_reference".to_string(),
            Value::String("assumed".to_string()),
        );
        payload.insert("inventory".to_string(), Value::Object(row.clone()));
        for name in [
            "max_rpm",
            "maximum_feed",
            "maximum_doc",
            "reach_mm",
            "max_depth_mm",
            "min_bore_mm",
            "pitch_range_mm",
        ] {
            let values: Vec<Value> = [_quantity(tool, name), row.get(name).cloned()]
                .into_iter()
                .flatten()
                .filter(|v| !v.is_null())
                .collect();
            if values.is_empty() {
                continue;
            }
            let chosen = if name == "pitch_range_mm" {
                if values.iter().all(|v| _valid_thread_pitch_range(Some(v))) {
                    let lo = values
                        .iter()
                        .filter_map(|v| val_f64(v.as_array()?.first()))
                        .reduce(f64::max)
                        .unwrap();
                    let hi = values
                        .iter()
                        .filter_map(|v| val_f64(v.as_array()?.get(1)))
                        .reduce(f64::min)
                        .unwrap();
                    Value::Array(vec![Value::from(lo), Value::from(hi)])
                } else {
                    values
                        .into_iter()
                        .find(|v| !_valid_thread_pitch_range(Some(v)))
                        .unwrap()
                }
            } else {
                let valid = values
                    .iter()
                    .all(|v| finite(v) && val_f64(Some(v)).is_some_and(|x| x > 0.0));
                if valid {
                    let nums = values.iter().filter_map(|v| val_f64(Some(v)));
                    let v = if name == "min_bore_mm" {
                        nums.reduce(f64::max).unwrap()
                    } else {
                        nums.reduce(f64::min).unwrap()
                    };
                    Value::from(v)
                } else {
                    values
                        .into_iter()
                        .find(|v| !finite(v) || val_f64(Some(v)).is_none_or(|x| x <= 0.0))
                        .unwrap()
                }
            };
            payload.insert(name.to_string(), chosen);
            states.insert(name.to_string(), Value::String("assumed".to_string()));
        }
        for (name, index) in [("pitch_min_mm", 0_usize), ("pitch_max_mm", 1_usize)] {
            let values: Vec<Value> = [_quantity(tool, name), row.get(name).cloned()]
                .into_iter()
                .flatten()
                .filter(|v| !v.is_null())
                .collect();
            if values.is_empty() {
                continue;
            }
            let invalid = values
                .iter()
                .find(|v| !finite(v) || val_f64(Some(v)).is_none_or(|x| x <= 0.0));
            if let Some(inv) = invalid {
                payload.insert(
                    "pitch_range_mm".to_string(),
                    Value::Array(vec![inv.clone(), inv.clone()]),
                );
            } else if _valid_thread_pitch_range(payload.get("pitch_range_mm")) {
                let mut bounds: Vec<f64> = payload
                    .get("pitch_range_mm")
                    .and_then(Value::as_array)
                    .unwrap()
                    .iter()
                    .filter_map(|v| val_f64(Some(v)))
                    .collect();
                let nums: Vec<f64> = values.iter().filter_map(|v| val_f64(Some(v))).collect();
                if index == 0 {
                    bounds[0] = nums.into_iter().fold(bounds[0], f64::max);
                } else {
                    bounds[1] = nums.into_iter().fold(bounds[1], f64::min);
                }
                payload.insert(
                    "pitch_range_mm".to_string(),
                    Value::Array(vec![Value::from(bounds[0]), Value::from(bounds[1])]),
                );
            } else if !payload.contains_key("pitch_range_mm")
                || payload.get("pitch_range_mm") == Some(&Value::Null)
            {
                payload.insert(
                    "pitch_range_mm".to_string(),
                    Value::Array(vec![Value::Null, Value::Null]),
                );
            }
            states.insert(
                "pitch_range_mm".to_string(),
                Value::String("assumed".to_string()),
            );
        }
        let stated: Vec<Value> = row
            .get("materials")
            .and_then(Value::as_array)
            .cloned()
            .unwrap_or_default();
        let configured: Option<Vec<Value>> =
            _quantity(tool, "material_suitability").map(|s| match s {
                Value::Array(a) => a,
                other => vec![other],
            });
        if !stated.is_empty() || configured.is_some() {
            let final_mats = match configured {
                None => stated,
                Some(cfg) => cfg
                    .into_iter()
                    .filter(|m| stated.is_empty() || stated.contains(m))
                    .collect(),
            };
            payload.insert("materials".to_string(), Value::Array(final_mats));
        }
    }

    let ref_state = states
        .get("reference_point")
        .and_then(Value::as_str)
        .unwrap_or("assumed")
        .to_string();
    for k in [
        "cutting_polygon",
        "rounded_insert_core_zr_mm",
        "holder_zr_mm",
        "materials",
        "physical_evidence",
    ] {
        states.insert(k.to_string(), Value::String("assumed".to_string()));
    }
    states.insert("ir_reference".to_string(), Value::String(ref_state));
    if payload.get("max_depth_mm").is_some_and(|v| !v.is_null())
        && !matches!(
            states.get("max_depth_mm").and_then(Value::as_str),
            Some("assumed" | "measured" | "verified")
        )
    {
        states.insert(
            "max_depth_mm".to_string(),
            Value::String("assumed".to_string()),
        );
    }

    let cleaned: JsonMap<String, Value> = payload
        .iter()
        .filter(|(_, v)| !v.is_null())
        .map(|(k, v)| (k.clone(), v.clone()))
        .collect();
    let aid = tool
        .get("assembly_id")
        .and_then(Value::as_str)
        .unwrap_or("");
    let src_path = format!("tl460-uploaded-turning.{aid}");
    let mut adapted = adapt_tool(&cleaned, &src_path, _BASIS, None, Some(&states));

    if matches!(role, "thread_external" | "thread_internal")
        && payload.get("maximum_feed").is_some_and(|v| !v.is_null())
    {
        let u1 = tool
            .get("limits")
            .and_then(Value::as_object)
            .and_then(|l| l.get("maximum_feed"))
            .and_then(Value::as_object)
            .and_then(|f| f.get("unit"))
            .and_then(Value::as_str)
            .unwrap_or("mm/rev");
        let u2 = row
            .get("maximum_feed_unit")
            .and_then(Value::as_str)
            .unwrap_or("mm/rev");
        let unit = [u1, u2]
            .into_iter()
            .find(|&u| u != "mm/rev")
            .unwrap_or("mm/rev");
        if let Some(lim) = adapted.limits.get_mut("maximum_feed") {
            lim.unit = Some(unit.to_string());
        }
    }
    if _quantity(tool, "holder_clearance_envelope").is_some() {
        let mut field = tool
            .get("fields")
            .and_then(Value::as_object)
            .and_then(|f| f.get("holder_clearance_envelope"))
            .and_then(Value::as_object);
        if !matches!(
            field.and_then(|f| f.get("state")).and_then(Value::as_str),
            Some("assumed" | "measured" | "verified")
        ) {
            field = tool
                .get("limits")
                .and_then(Value::as_object)
                .and_then(|l| l.get("holder_clearance_envelope"))
                .and_then(Value::as_object)
                .or(field);
        }
        if let Some(hp) = adapted.noncutting.parameters.get_mut("holder_zr_mm") {
            let st = field
                .and_then(|f| {
                    f.get("state")
                        .and_then(Value::as_str)
                        .filter(|s| !s.is_empty())
                })
                .or_else(|| {
                    field.and_then(|f| {
                        f.get("evidence_status")
                            .and_then(Value::as_str)
                            .filter(|s| !s.is_empty())
                    })
                })
                .unwrap_or("assumed");
            let basis = field
                .and_then(|f| {
                    f.get("basis")
                        .and_then(Value::as_str)
                        .filter(|s| !s.is_empty())
                })
                .unwrap_or(_BASIS);
            let src = field
                .and_then(|f| {
                    f.get("source")
                        .and_then(Value::as_str)
                        .filter(|s| !s.is_empty())
                })
                .map(ToString::to_string)
                .unwrap_or_else(|| {
                    format!("tl460-uploaded-turning.{aid}.holder_clearance_envelope")
                });
            hp.state = st.to_string();
            hp.basis = basis.to_string();
            hp.source_path = src;
        }
    }
    if polygon.is_some() {
        if let Some(cp) = adapted.cutting.parameters.get_mut("cutting_polygon") {
            cp.basis = "iso_nominal".to_string();
        }
        if payload.contains_key("rounded_insert_core_zr_mm") {
            if let Some(rc) = adapted
                .cutting
                .parameters
                .get_mut("rounded_insert_core_zr_mm")
            {
                rc.basis = "iso_nominal".to_string();
            }
        }
        adapted.reference_point.basis = "iso_nominal".to_string();
    }
    Ok(adapted)
}

// py: lathe_cam/uploaded_turning.py::unresolved_blocker @ 58a4a87d16c9
pub fn unresolved_blocker(feature: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    let points = pts_zr(feature);
    let mut values = JsonMap::new();
    if !points.is_empty() {
        let min_z = points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
        let max_z = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
        let min_r = points.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
        let max_r = points.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
        values.insert(
            "diameter_mm".to_string(),
            Value::from(py_round(2.0 * max_r, 6)),
        );
        values.insert("z_from_mm".to_string(), Value::from(py_round(min_z, 6)));
        values.insert("z_to_mm".to_string(), Value::from(py_round(max_z, 6)));
        if min_r < max_r - 1e-7 {
            values.insert(
                "diameter_min_mm".to_string(),
                Value::from(py_round(2.0 * min_r, 6)),
            );
        }
    }
    let kind = feature.get("kind").and_then(Value::as_str);
    let has_openings = feature
        .get("openings")
        .and_then(Value::as_array)
        .is_some_and(|a| !a.is_empty());
    let pkind = feature.get("profile_kind").and_then(Value::as_str);
    let detail = if matches!(kind, Some("bore" | "centre_hole")) && !has_openings {
        "recess_unresolved"
    } else if pkind == Some("arc") {
        "fillet_unresolved"
    } else if !matches!(pkind, None | Some("line" | "compound")) {
        "section_curve_unresolved"
    } else {
        "unresolved_geometry"
    };
    let mut out = JsonMap::new();
    out.insert(
        "code".to_string(),
        Value::String("unresolved_geometry".to_string()),
    );
    out.insert("detail".to_string(), Value::String(detail.to_string()));
    out.insert(
        "feature_ids".to_string(),
        Value::Array(vec![feature
            .get("feature_id")
            .cloned()
            .unwrap_or(Value::Null)]),
    );
    out.insert("values".to_string(), Value::Object(values));
    out
}

// py: lathe_cam/uploaded_turning.py::recognize_uploaded_part @ 67eb907e42ee
pub fn recognize_uploaded_part(
    geometry: &StepGeometry,
) -> ScResult<(SectionModel, Vec<JsonMap<String, Value>>, Vec<(f64, f64)>)> {
    let origin = (0.0, 0.0, 0.0);
    let axis = (0.0, 0.0, 1.0);
    let section = extract_section_loops(geometry, origin, axis, Some((0.0, 1.0, 0.0)), None)?;
    let mut features = recognize_profile_features(&section);
    features.extend(recognize_recesses(&section));
    features.extend(recognize_bores(&section));
    let pocket: BTreeSet<String> = features
        .iter()
        .filter(|f| f.get("kind").and_then(Value::as_str) == Some("face_groove"))
        .flat_map(source_edges_set)
        .collect();
    if !pocket.is_empty() {
        features.retain(|f| {
            f.get("kind").and_then(Value::as_str) != Some("bore")
                || !source_edges_set(f).is_subset(&pocket)
        });
    }
    let points: Vec<(f64, f64)> = features.iter().flat_map(pts_zr).collect();
    Ok((section, features, points))
}

// py: lathe_cam/uploaded_turning.py::stock_from_features @ 1e0427df691f
pub fn stock_from_features(
    features: &[JsonMap<String, Value>],
    config: &JsonMap<String, Value>,
) -> ScResult<JsonMap<String, Value>> {
    let points: Vec<(f64, f64)> = features.iter().flat_map(pts_zr).collect();
    let allowance = config
        .get("provisional")
        .and_then(Value::as_object)
        .and_then(|p| p.get("stock_allowance_mm"))
        .and_then(Value::as_object)
        .and_then(|m| val_f64(m.get("value")))
        .ok_or_else(|| ScError::KeyError("stock_allowance_mm".to_string()))?;
    let min_z = points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let max_z = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
    let max_r = points.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
    let mut out = JsonMap::new();
    out.insert("kind".to_string(), Value::String("cylinder".to_string()));
    out.insert("radius_mm".to_string(), Value::from(max_r + allowance));
    out.insert("z_min_mm".to_string(), Value::from(min_z - allowance));
    out.insert("z_max_mm".to_string(), Value::from(max_z + allowance));
    out.insert(
        "frame_id".to_string(),
        Value::String("original_step".to_string()),
    );
    Ok(out)
}

// py: lathe_cam/uploaded_turning.py::run_uploaded_turning @ 718a4940ff15
pub fn run_uploaded_turning(
    geometry: &StepGeometry,
    material: Option<&Value>,
    config: Option<&JsonMap<String, Value>>,
    machine: Option<&JsonMap<String, Value>>,
    options: Option<&JsonMap<String, Value>>,
) -> ScResult<JsonMap<String, Value>> {
    let loaded_machine;
    let machine = match machine.filter(|m| !m.is_empty()) {
        Some(m) => m,
        None => {
            loaded_machine = load_machine(&crate::machine::default_machine_id())?;
            &loaded_machine
        }
    };
    let dev_config;
    let config = match config.filter(|c| !c.is_empty()) {
        Some(c) => c,
        None => {
            dev_config = development_configuration(Some(machine))?;
            &dev_config
        }
    };
    let default_mat = Value::String("mild_steel".to_string());
    let material = material.unwrap_or(&default_mat);

    let mut report = JsonMap::new();
    report.insert(
        "schema_version".to_string(),
        Value::String(SCHEMA.to_string()),
    );
    report.insert("physical_machine_ready".to_string(), Value::Bool(false));
    report.insert("gcode".to_string(), Value::Null);
    report.insert("blockers".to_string(), Value::Array(Vec::new()));
    report.insert("recognized_features".to_string(), Value::Array(Vec::new()));
    report.insert("selected_tools".to_string(), Value::Array(Vec::new()));
    report.insert("dimensions".to_string(), Value::Array(Vec::new()));
    report.insert("operations".to_string(), Value::Array(Vec::new()));

    if geometry.body_count != 1 {
        let blocker = single_solid_blocker(geometry).unwrap_or_default();
        report.insert(
            "blockers".to_string(),
            Value::Array(vec![Value::Object(blocker)]),
        );
        report.insert(
            "analysis_state".to_string(),
            Value::String("blocked".to_string()),
        );
        return Ok(report);
    }

    let (_section, mut features, points) = match recognize_uploaded_part(geometry) {
        Ok(res) => res,
        Err(exc) => {
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("turning_geometry_unresolved".to_string()),
            );
            b.insert(
                "reason".to_string(),
                Value::String(exc.message().to_string()),
            );
            report.insert("blockers".to_string(), Value::Array(vec![Value::Object(b)]));
            report.insert(
                "analysis_state".to_string(),
                Value::String("blocked".to_string()),
            );
            return Ok(report);
        }
    };
    if points.is_empty() {
        let mut b = JsonMap::new();
        b.insert(
            "code".to_string(),
            Value::String("no_turning_profile".to_string()),
        );
        report.insert("blockers".to_string(), Value::Array(vec![Value::Object(b)]));
        report.insert(
            "analysis_state".to_string(),
            Value::String("blocked".to_string()),
        );
        return Ok(report);
    }

    let rec_feats: Vec<Value> = features
        .iter()
        .map(|f| {
            let mut row = JsonMap::new();
            for k in ["feature_id", "kind", "side", "recognition"] {
                row.insert(k.to_string(), f.get(k).cloned().unwrap_or(Value::Null));
            }
            Value::Object(row)
        })
        .collect();
    report.insert("recognized_features".to_string(), Value::Array(rec_feats));

    let mut stock = stock_from_features(&features, config)?;
    if _cutoff_wall(&features).is_some() {
        if let Some(tools) = config.get("tools").and_then(Value::as_object) {
            let part = tools.values().filter_map(Value::as_object).find(|t| {
                t.get("role").and_then(Value::as_str) == Some("partoff")
                    && val_f64(_quantity(t, "groove_width_mm").as_ref()).is_some_and(|w| w != 0.0)
            });
            if let Some(p) = part {
                let min_z = points.iter().map(|pt| pt.0).fold(f64::INFINITY, f64::min);
                let gw = val_f64(_quantity(p, "groove_width_mm").as_ref()).unwrap_or(0.0);
                let scrap = config
                    .get("provisional")
                    .and_then(Value::as_object)
                    .and_then(|pr| pr.get("parting_scrap_mm"))
                    .and_then(Value::as_object)
                    .and_then(|m| val_f64(m.get("value")))
                    .unwrap_or(0.0);
                stock.insert("z_min_mm".to_string(), Value::from(min_z - gw - scrap));
            }
        }
    }

    let plan_opts = PlanUploadedOptions {
        options: options.cloned(),
        ..PlanUploadedOptions::default()
    };
    let planned = plan_uploaded_turning(
        &mut features,
        config,
        material,
        &stock,
        Some(machine),
        &plan_opts,
    )?;
    for key in [
        "operations",
        "selected_tools",
        "dimensions",
        "blockers",
        "qualification_sha256",
        "access_checks",
    ] {
        if let Some(v) = planned.get(key) {
            report.insert(key.to_string(), v.clone());
        }
    }
    let op_order: Vec<Value> = planned
        .get("operations")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .map(|op| {
            op.as_object()
                .and_then(|m| m.get("strategy"))
                .cloned()
                .unwrap_or(Value::Null)
        })
        .collect();
    report.insert("operation_order".to_string(), Value::Array(op_order));

    if planned.get("ok") != Some(&Value::Bool(true)) {
        report.insert(
            "analysis_state".to_string(),
            Value::String("blocked".to_string()),
        );
        report.insert("physical_machine_ready".to_string(), Value::Bool(false));
        return Ok(report);
    }

    let request = common_request_from_plan(&features, &stock, config, &planned, machine, material)?;
    let pipeline = common_pipeline_hook()?;
    let executed = match pipeline(geometry, &request, true) {
        Ok(res) => res,
        Err(exc) => {
            report.insert(
                "analysis_state".to_string(),
                Value::String("blocked".to_string()),
            );
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("common_route_blocked".to_string()),
            );
            b.insert(
                "reason".to_string(),
                Value::String(exc.message().to_string()),
            );
            if let Some(Value::Array(arr)) = report.get_mut("blockers") {
                arr.push(Value::Object(b));
            }
            report.insert("physical_machine_ready".to_string(), Value::Bool(false));
            return Ok(report);
        }
    };
    report.insert(
        "analysis_state".to_string(),
        executed
            .get("analysis_state")
            .cloned()
            .unwrap_or(Value::Null),
    );
    let mut common_result = JsonMap::new();
    for key in [
        "analysis_state",
        "issues",
        "physical_machine_ready",
        "teaching_nc_eligible",
        "nc_verification",
    ] {
        common_result.insert(
            key.to_string(),
            executed.get(key).cloned().unwrap_or(Value::Null),
        );
    }
    report.insert("common_result".to_string(), Value::Object(common_result));
    report.insert("physical_machine_ready".to_string(), Value::Bool(false));
    report.insert(
        "nc_verification".to_string(),
        executed
            .get("nc_verification")
            .cloned()
            .unwrap_or(Value::Null),
    );
    let step_comp = executed
        .get("whole_part_verification")
        .and_then(Value::as_object)
        .and_then(|w| w.get("diagnostics"))
        .cloned()
        .unwrap_or(Value::Null);
    report.insert("step_comparison".to_string(), step_comp);
    Ok(report)
}

// py: lathe_cam/uploaded_turning.py::common_request_from_plan @ 40daf574638c
pub fn common_request_from_plan(
    features: &[JsonMap<String, Value>],
    stock: &JsonMap<String, Value>,
    config: &JsonMap<String, Value>,
    planned: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
) -> ScResult<JsonMap<String, Value>> {
    let rows = tool_rows_by_id_arc(machine)?;
    let arcs: BTreeSet<String> = features
        .iter()
        .filter(|f| f.get("profile_kind").and_then(Value::as_str) == Some("arc"))
        .map(|f| f_id(f).to_string())
        .collect();
    let planned_ops: Vec<JsonMap<String, Value>> = planned
        .get("operations")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|v| v.as_object().cloned())
        .collect();
    let rounded: BTreeSet<String> = planned_ops
        .iter()
        .filter(|t| {
            t.get("feature_id")
                .and_then(Value::as_str)
                .is_some_and(|fid| arcs.contains(fid))
        })
        .filter_map(|t| {
            t.get("tool_id")
                .and_then(Value::as_str)
                .map(ToString::to_string)
        })
        .collect();
    let config_tools = config
        .get("tools")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("tools".to_string()))?;

    let mut built: IndexMap<String, ToolContract> = IndexMap::new();
    if let Some(sel_tools) = planned.get("selected_tools").and_then(Value::as_array) {
        for item_val in sel_tools {
            let Some(item) = item_val.as_object() else {
                continue;
            };
            let aid = item
                .get("assembly_id")
                .and_then(Value::as_str)
                .ok_or_else(|| ScError::KeyError("assembly_id".to_string()))?;
            let tool_cfg = config_tools
                .get(aid)
                .and_then(Value::as_object)
                .ok_or_else(|| ScError::KeyError(aid.to_string()))?;
            let row = rows
                .get(aid)
                .ok_or_else(|| ScError::KeyError(aid.to_string()))?;
            let contract = tool_from_configuration(tool_cfg, row, material, rounded.contains(aid))?;
            built.insert(aid.to_string(), contract);
        }
    }

    let mut operations: Vec<JsonMap<String, Value>> = Vec::with_capacity(planned_ops.len());
    for task in &planned_ops {
        let aid = task
            .get("tool_id")
            .and_then(Value::as_str)
            .ok_or_else(|| ScError::KeyError("tool_id".to_string()))?;
        let tool_id = built
            .get(aid)
            .ok_or_else(|| ScError::KeyError(aid.to_string()))?
            .tool_id
            .clone();
        let mut op = task.clone();
        op.insert("tool_id".to_string(), Value::String(tool_id));
        operations.push(op);
    }

    let all_profile = !operations.is_empty()
        && planned_ops
            .iter()
            .all(|t| t.get("strategy").and_then(Value::as_str) == Some("profile"));
    if all_profile {
        for (task, source) in operations.iter_mut().zip(planned_ops.iter()) {
            let aid = source.get("tool_id").and_then(Value::as_str).unwrap_or("");
            if let Some(tool_cfg) = config_tools.get(aid).and_then(Value::as_object) {
                let demand = _access_demand(tool_cfg, features, stock);
                task.insert(
                    "collision_reach".to_string(),
                    demand.map(Value::Object).unwrap_or(Value::Null),
                );
            }
        }
    }

    let cfg_mach = config
        .get("machine")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("machine".to_string()))?;
    let x_travel = cfg_mach
        .get("x_travel_mm")
        .and_then(Value::as_object)
        .and_then(|m| val_f64(m.get("value")))
        .ok_or_else(|| ScError::KeyError("x_travel_mm".to_string()))?;
    let z_travel = cfg_mach
        .get("z_travel_mm")
        .and_then(Value::as_object)
        .and_then(|m| val_f64(m.get("value")))
        .ok_or_else(|| ScError::KeyError("z_travel_mm".to_string()))?;
    let prov = config
        .get("provisional")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("provisional".to_string()))?;
    let plan_x_min = prov
        .get("planning_x_min_mm")
        .and_then(Value::as_object)
        .and_then(|m| m.get("value"))
        .cloned()
        .unwrap_or(Value::Null);
    let plan_z_min = prov
        .get("planning_z_min_mm")
        .and_then(Value::as_object)
        .and_then(|m| m.get("value"))
        .cloned()
        .unwrap_or(Value::Null);

    let mut mach_payload = machine.clone();
    mach_payload.insert(
        "machine_id".to_string(),
        machine.get("machine_id").cloned().unwrap_or(Value::Null),
    );
    mach_payload.insert(
        "capabilities".to_string(),
        machine
            .get("capabilities")
            .and_then(Value::as_object)
            .cloned()
            .map(Value::Object)
            .unwrap_or_else(|| Value::Object(JsonMap::new())),
    );
    let filtered_env: JsonMap<String, Value> = machine
        .get("envelope")
        .and_then(Value::as_object)
        .map(|env| {
            env.iter()
                .filter(|(k, _)| !matches!(k.as_str(), "x_travel_mm" | "z_travel_mm"))
                .map(|(k, v)| (k.clone(), v.clone()))
                .collect()
        })
        .unwrap_or_default();
    mach_payload.insert("envelope".to_string(), Value::Object(filtered_env));
    let mut kin = JsonMap::new();
    kin.insert("type".to_string(), Value::String("turning_rz".to_string()));
    kin.insert("x_mode".to_string(), Value::String("radius".to_string()));
    kin.insert("z_sign".to_string(), Value::from(1));
    kin.insert("z_origin_mm".to_string(), Value::from(0.0));
    mach_payload.insert("kinematics".to_string(), Value::Object(kin));
    let mut ax_x = JsonMap::new();
    ax_x.insert("name".to_string(), Value::String("X".to_string()));
    ax_x.insert("kind".to_string(), Value::String("linear".to_string()));
    ax_x.insert("unit".to_string(), Value::String("mm".to_string()));
    ax_x.insert("minimum".to_string(), plan_x_min);
    ax_x.insert("maximum".to_string(), Value::from(x_travel));
    let mut ax_z = JsonMap::new();
    ax_z.insert("name".to_string(), Value::String("Z".to_string()));
    ax_z.insert("kind".to_string(), Value::String("linear".to_string()));
    ax_z.insert("unit".to_string(), Value::String("mm".to_string()));
    ax_z.insert("minimum".to_string(), plan_z_min);
    ax_z.insert("maximum".to_string(), Value::from(z_travel));
    mach_payload.insert(
        "axes".to_string(),
        Value::Array(vec![Value::Object(ax_x), Value::Object(ax_z)]),
    );
    let machine_contract = adapt_machine(Some(&mach_payload), None);

    let matrix = vec![
        vec![1.0, 0.0, 0.0, 0.0],
        vec![0.0, 1.0, 0.0, 0.0],
        vec![0.0, 0.0, 1.0, 0.0],
        vec![0.0, 0.0, 0.0, 1.0],
    ];
    let resources = ManufacturingResources {
        machine: Some(machine_contract),
        tools: built.values().cloned().collect(),
        frames: vec![
            FrameContract {
                frame_id: "machine_base".to_string(),
                coordinate_system: "cartesian".to_string(),
                parent_id: None,
                to_parent: None,
                linear_unit: "mm".to_string(),
                angular_unit: "deg".to_string(),
                source: None,
            },
            FrameContract {
                frame_id: "original_step".to_string(),
                coordinate_system: "cartesian".to_string(),
                parent_id: Some("machine_base".to_string()),
                to_parent: Some(FrameRelation {
                    kind: "rigid_3d".to_string(),
                    state: "declared".to_string(),
                    matrix: Some(matrix.clone()),
                    parameters: IndexMap::new(),
                }),
                linear_unit: "mm".to_string(),
                angular_unit: "deg".to_string(),
                source: None,
            },
        ],
        ..ManufacturingResources::default()
    };

    let has_parting = operations
        .iter()
        .any(|t| t.get("strategy").and_then(Value::as_str) == Some("parting"));
    let mut spindle_frame = JsonMap::new();
    spindle_frame.insert(
        "origin".to_string(),
        Value::Array(vec![Value::from(0), Value::from(0), Value::from(0)]),
    );
    spindle_frame.insert(
        "axis".to_string(),
        Value::Array(vec![Value::from(0), Value::from(0), Value::from(1)]),
    );
    spindle_frame.insert(
        "radial".to_string(),
        Value::Array(vec![Value::from(0), Value::from(1), Value::from(0)]),
    );
    spindle_frame.insert(
        "frame_id".to_string(),
        Value::String("original_spindle".to_string()),
    );

    let matrix_val = Value::Array(
        matrix
            .iter()
            .map(|r| Value::Array(r.iter().map(|&v| Value::from(v as i64)).collect()))
            .collect(),
    );
    let mut work_reg = JsonMap::new();
    work_reg.insert("kind".to_string(), Value::String("rigid_3d".to_string()));
    work_reg.insert("matrix".to_string(), matrix_val);
    let mut turn_reg = JsonMap::new();
    turn_reg.insert("kind".to_string(), Value::String("rz".to_string()));
    turn_reg.insert("z_sign".to_string(), Value::from(1));
    turn_reg.insert("origin_z_mm".to_string(), Value::from(0.0));
    turn_reg.insert("radius_offset_mm".to_string(), Value::from(0.0));
    let mut setup = JsonMap::new();
    setup.insert("setup_id".to_string(), Value::String("turning".to_string()));
    setup.insert(
        "frame_id".to_string(),
        Value::String("original_step".to_string()),
    );
    setup.insert("index_deg".to_string(), Value::from(0.0));
    setup.insert("spindle_direction".to_string(), Value::from(1));
    setup.insert(
        "fixture_basis".to_string(),
        Value::String("declared_fixture_free_teaching_simulation".to_string()),
    );
    setup.insert("work_registration".to_string(), Value::Object(work_reg));
    setup.insert(
        "turning_work_registration".to_string(),
        Value::Object(turn_reg),
    );

    let mut remapped_specs: Vec<Value> = Vec::new();
    if let Some(specs) = planned.get("corner_specs").and_then(Value::as_array) {
        for sp_val in specs {
            if let Some(sp) = sp_val.as_object() {
                let mut ns = sp.clone();
                if let Some(tid) = sp.get("tool_id").and_then(Value::as_str) {
                    if let Some(contract) = built.get(tid) {
                        ns.insert(
                            "tool_id".to_string(),
                            Value::String(contract.tool_id.clone()),
                        );
                    }
                }
                remapped_specs.push(Value::Object(ns));
            }
        }
    }

    let mut request = JsonMap::new();
    request.insert(
        "schema_version".to_string(),
        Value::String("common-cam-request/v1".to_string()),
    );
    request.insert("resources".to_string(), serde_json::to_value(&resources)?);
    request.insert(
        "route".to_string(),
        Value::String((if has_parting { "bar" } else { "precut" }).to_string()),
    );
    request.insert("material".to_string(), material.clone());
    request.insert("stock".to_string(), Value::Object(stock.clone()));
    request.insert("spindle_frame".to_string(), Value::Object(spindle_frame));
    request.insert(
        "setups".to_string(),
        Value::Array(vec![Value::Object(setup)]),
    );
    request.insert(
        "operations".to_string(),
        Value::Array(operations.iter().cloned().map(Value::Object).collect()),
    );
    request.insert("corner_specs".to_string(), Value::Array(remapped_specs));
    request.insert(
        "corner_options".to_string(),
        planned
            .get("corner_options")
            .cloned()
            .unwrap_or_else(|| Value::Object(JsonMap::new())),
    );

    if operations.iter().any(|t| {
        matches!(
            t.get("strategy").and_then(Value::as_str),
            Some("g76" | "tapping")
        )
    }) {
        let tzones: Vec<Value> = operations
            .iter()
            .filter(|t| {
                matches!(
                    t.get("strategy").and_then(Value::as_str),
                    Some("g76" | "tapping")
                )
            })
            .map(|t| t.get("thread").cloned().unwrap_or(Value::Null))
            .collect();
        request.insert("thread_zones".to_string(), Value::Array(tzones));
        request.insert("thread_machine".to_string(), Value::Object(machine.clone()));
    }
    if operations
        .iter()
        .any(|t| t.get("strategy").and_then(Value::as_str) == Some("form_knurl"))
    {
        let kzones: Vec<Value> = operations
            .iter()
            .filter(|t| t.get("strategy").and_then(Value::as_str) == Some("form_knurl"))
            .map(|t| t.get("knurl").cloned().unwrap_or(Value::Null))
            .collect();
        request.insert("knurl_zones".to_string(), Value::Array(kzones));
    }
    if all_profile {
        request.insert("physical_setup".to_string(), Value::Object(config.clone()));
    }
    Ok(request)
}
