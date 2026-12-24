//! Part 6 of `lathe_cam/v1_engine.py`: `_run` — the complete end-to-end single-attempt lathe
//! planning, verification, posting, replay, and setup-2 orchestration.

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::path::{Path, PathBuf};
use std::sync::Arc;

use d2cnc_classifier::geometry_loader::load_step_geometry;
use d2cnc_classifier::models::StepGeometry;
use d2cnc_classifier::shaft_routing::shaft_routing_evidence;
use d2cnc_classifier::solid_check::single_solid_blocker;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{py_json_dumps, py_round, py_sha256_hex, IndexMap, JsonMap, ScError, ScResult, Value};

use crate::axial_holes::{deep_through_bore_back_zone, socket_back_zone, TOLERANCE_GRADES};
use crate::boss_features::boss_blocker_values;
use crate::cam_contracts::StockRef;
use crate::cam_resources::{identity, ManufacturingResources, MotionPoint, ToolContract};
use crate::corner_deviations::{
    compare_corner_deviations, concave_fillet_corner_spec, corner_options, public_deviations,
};
use crate::cutting_data::iso_h_hardness;
use crate::eccentric::{choose_method, disc_feature};
use crate::fast_check::{fixture_hit, FastCheckError};
use crate::feasibility::{active_decision_hook, CapturedIssueGeometry, DecisionSnapshot};
use crate::feature_tolerances::{parse_options, ToleranceState, MEASUREMENT_STOP_S};
use crate::gear_teeth::envelope_sections as gear_envelopes;
use crate::general_pipeline::{_initial_stock, run_common_pipeline};
use crate::geometry_service::compare_solids;
use crate::groove_fit::{general_tolerance, groove_width_target};
use crate::hex_section::{handoff_values, regular_hex_sections};
use crate::hex_stock::{
    inherited_profile_ids, round_bar_stock, select_across_flats, source_hex_stock,
};
use crate::holding::{chain_items, holding_purchase, purchase_item};
use crate::inventory_tools::chuck_chains;
use crate::issue_geometry::GeometryIndex;
use crate::job_verifier::_precut_chips;
use crate::knurl_features::{
    knurl_blank_geometry, recognize_knurls, wheel_pitch, KnurlBlankTarget,
};
use crate::knurl_strategy::{add_knurl_operations, replay_form_knurl};
use crate::machine_kinematics::validate_turning_motion;
use crate::machine_layout::{operation_code, AXIAL_ROLES};
use crate::material_conservation::verify_material_conservation;
use crate::modeled_threads::{
    feature_row as modeled_feature_row, merge_requests, preparation_geometry, qualify,
};
use crate::nc_equivalence::replay_stream;
use crate::nc_interpreter::{execute_program, parse_program};
use crate::part_grooves::{
    changed_final_features, changed_size_final_features, cut_grooves, deviation as pg_deviation,
    fit_runout_grooves, kept_feature_ids, parse_corner_choices, socket_hole_radius,
    socket_standard_depth, unreachable_rings, CENTRE_KIND, RELIEF_STANDARD_KIND,
};
use crate::post_syntec::{effective_spindle_max_rpm, syntec_file_name, PostHeader, PostStage};
use crate::procurable_tools::{tool_rows, tool_rows_arc, tool_rows_by_id_arc};
use crate::production_threads::{
    add_thread_operations, g76_stage_request, protected_thread_target, replay_g76, resolve_threads,
};
use crate::result_v1::result_issue;
use crate::retained_components::{with_separation, SeparationResult};
use crate::sawn_blank as sb;
use crate::second_setup as ss;
use crate::section_boolean::Edge;
use crate::section_profile::build as build_section_profile;
use crate::section_target::{attach_section_target, geometry_3d};
use crate::setup_transition::{verify_manual_transition, SpindleFrame};
use crate::stock_artifacts::StockArtifacts;
use crate::tailstock as ts;
use crate::tapping::{deeper_tap_drills, replay_tapping, WARNING as TAPPING_WARNING};
use crate::thread_cycle::machine_spindle_max_rpm;
use crate::thread_geometry::detect_modeled_threads;
use crate::turning_solid_replay::replay as solid_replay;
use crate::uploaded_turning::{
    _attach_exchange, _cutoff_wall, _quantity, apply_cutting_data, common_request_from_plan,
    plan_uploaded_turning, recognize_uploaded_part, PlanUploadedOptions,
};
use crate::view2d::View2D;
use crate::volume_check::{measure_volume, unique_solids};
use crate::worm::lathe_threading_check;

use super::part_01::{
    _axial_handoffs, _block, _canonical_geometry, _feature_row, _fill_axial_handoffs, _find_axis,
    _keyway_routes, _nonturning_features, _radial_bosses, _thread_candidates, _turning_target,
};
use super::part_02::{
    CutBlankOutcome, TailstockTargetError, _apply_cut_blank, _centre_in_bore_task,
    _cut_blank_decision, _face_off_tasks, _front_face_only, _machine_profile, _planning_blockers,
    _sawn_split, _select_stock, _tailstock_decision, _tailstock_targets, _tip_direction_conflict,
    _tool_references,
};
use super::part_03::{
    _assign_tools, _compare_posted_cutting, _cover_features, _cross_hole_bore_ends, _fast_quote,
    _fast_quote_eligible, _initial_for_stage, _layout_code, _made_to_order, _material_name,
    _motion_time, _not_available_purchase, _operation_line_ranges, _operation_replay,
    _plan_only_run, _program_header, _provisional_result, _purchase_reason, _purchase_spec,
    _record_target_volume, _select_post, _setup_stage_groups, _solid_volume_mm3,
    _tool_change_seconds, _tool_row,
};
use super::part_04::{
    _append_setup_2_view, _as_made_corners, _collision_block, _corner_loops, _corner_point,
    _corner_residuals, _cycle_time_guard, _face_holder_quality, _file_entry, _jaw_fixtures,
    _jaw_reason, _jaw_stick_out, _jaw_stick_out_changes_tailstock, _map_tolerances,
    _owned_tool_ids, _planned_tools, _run_second_setup, _second_setup_centres, _second_setup_split,
    _second_setup_work, _second_setup_workholding, _setup1_corner_specs, _setup2_threads,
    _setup_checks_without_setup_2, _spindle_max_rpm, _tailstock_result, _tailstock_stop_s,
    _tool_role, _without_threads,
};
use super::part_05::{_part_grooves, _setup1_final_ids, _setup_figures};
use super::{
    blocker_message, extract_shape, fire_decided_hook, fmt_g, has_decided_hook,
    i64_list_from_value, points_zr_of, push_json_array_item, val_f64, warning_message, AsMadeState,
    DecidedSnapshot, OwnedGeometryIndex, RunOptions, RunSideState, SplitState, V1Cache,
    V1ControlError, COMPENSATION, ENGINE_VERSION, PATH_REFERENCE,
};

/// Drop synthetic `internal_corner_radius` deviations at the temporary flat-bottom corner created
/// when a `bore_boss_recess` annular pocket is plugged for lathe roughing and handed off to VMC
/// milling (d2o#2328): milling cuts away that temporary plug material down to the annular floor,
/// so no finished-part corner exists at `(z_plug_top, large_diameter_mm)`.
fn _drop_bore_boss_handoff_corner_deviations(result: &mut JsonMap<String, Value>) {
    let plugs: Vec<(f64, f64)> = result
        .get("uncovered_features")
        .and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .filter_map(|v| v.as_object())
                .filter(|o| o.get("kind").and_then(|k| k.as_str()) == Some("bore_boss_recess"))
                .filter_map(|o| {
                    let z0 = val_f64(o.get("z_from_mm"))?;
                    let z1 = val_f64(o.get("z_to_mm"))?;
                    let large_d = val_f64(o.get("large_diameter_mm"))?;
                    let z_top = if o.get("end").and_then(|e| e.as_str()) == Some("back") {
                        z0.min(z1)
                    } else {
                        z0.max(z1)
                    };
                    Some((z_top, large_d))
                })
                .collect()
        })
        .unwrap_or_default();
    if plugs.is_empty() {
        return;
    }
    if let Some(Value::Array(devs)) = result.get_mut("deviations") {
        devs.retain(|dv| {
            let Some(d) = dv.as_object() else {
                return true;
            };
            if d.get("kind").and_then(|v| v.as_str()) != Some("internal_corner_radius") {
                return true;
            }
            let (Some(cz), Some(cd)) = (
                val_f64(d.get("corner_z_mm")),
                val_f64(d.get("corner_diameter_mm")),
            ) else {
                return true;
            };
            !plugs
                .iter()
                .any(|&(zt, ld)| (cz - zt).abs() <= 1e-3 && (cd - ld).abs() <= 1e-2)
        });
    }
}

fn only_milling_handoff_blockers(result: &JsonMap<String, Value>) -> bool {
    result
        .get("blockers")
        .and_then(|v| v.as_array())
        .is_none_or(|arr| {
            arr.iter().all(|b| {
                b.as_object()
                    .and_then(|o| o.get("code"))
                    .and_then(|c| c.as_str())
                    == Some("milling_handoff_pending")
            })
        })
}

fn feature_id_kind_side_sig(features: &[JsonMap<String, Value>]) -> Vec<(String, String, String)> {
    features
        .iter()
        .map(|f| {
            (
                f.get("feature_id")
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .to_string(),
                f.get("kind")
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .to_string(),
                f.get("side")
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .to_string(),
            )
        })
        .collect()
}

fn prepend_feature_rows(result: &mut JsonMap<String, Value>, features: &[JsonMap<String, Value>]) {
    let mut new_rows: Vec<Value> = features
        .iter()
        .map(|f| Value::Object(_feature_row(f)))
        .collect();
    if let Some(existing) = result.get("features").and_then(|v| v.as_array()) {
        new_rows.extend(existing.iter().cloned());
    }
    result.insert("features".to_string(), Value::Array(new_rows));
}

// py: lathe_cam/v1_engine.py::_run @ f98cd71dc3bd
#[allow(clippy::too_many_arguments)]
pub fn _run(
    step_path: &str,
    request_in: &JsonMap<String, Value>,
    result: &mut JsonMap<String, Value>,
    side: &mut RunSideState,
    mut progress: Option<&mut (dyn FnMut(&str, f64) -> Result<(), V1ControlError> + '_)>,
    output_dir: Option<&Path>,
    opts: &mut RunOptions<'_>,
    mut tolerance_out: Option<&mut Option<ToleranceState>>,
    mut provisional: Option<&mut (dyn FnMut(&JsonMap<String, Value>) + '_)>,
    mut issue_geometry_out: Option<(
        &mut Option<OwnedGeometryIndex>,
        &mut Option<IndexMap<String, String>>,
        &mut Option<IndexMap<String, Vec<i64>>>,
    )>,
    second_centre_hole: Option<&[(f64, f64)]>,
    second_reliefs: &[JsonMap<String, Value>],
    second_corner_residuals: &[Vec<Edge>],
) -> Result<(), V1ControlError> {
    let mut request = request_in.clone();
    let max_tier = opts.max_tier;
    let handoff = opts.handoff.clone();
    let reverse = opts.reverse;
    let jaw_clearance = opts.jaw_clearance;

    let report =
        |prog: &mut Option<&mut (dyn FnMut(&str, f64) -> Result<(), V1ControlError> + '_)>,
         stage: &str,
         pct: f64|
         -> Result<(), V1ControlError> {
            if let Some(cb) = prog.as_deref_mut() {
                cb(stage, pct)?;
            }
            Ok(())
        };

    let tolerance_grade = request
        .get("tolerance_grade")
        .and_then(|v| v.as_str())
        .unwrap_or("standard")
        .to_string();
    if !TOLERANCE_GRADES.contains(&tolerance_grade.as_str()) {
        _block(
            result,
            "invalid_request",
            Some("The tolerance_grade must be standard, precision, or high_precision."),
            &[],
            None,
            None,
            None,
        )?;
        return Ok(());
    }

    let parsed_inputs = (|| -> ScResult<_> {
        let mut options = match request.get("options") {
            None | Some(Value::Null) => JsonMap::new(),
            Some(Value::Object(m)) => m.clone(),
            Some(_) => {
                return Err(ScError::ValueError(
                    "The options value must be an object.".to_string(),
                ))
            }
        };
        corner_options(&options)?;
        let corner_choices = parse_corner_choices(&request)?;
        if corner_choices
            .iter()
            .any(|c| c.get("choice").and_then(|v| v.as_str()) == Some("sharp_required"))
        {
            options.insert(
                "sharp_internal_corners_required".to_string(),
                Value::Bool(true),
            );
            request.insert("options".to_string(), Value::Object(options.clone()));
        }
        let material_spec = request
            .get("material")
            .filter(|v| !v.is_null())
            .cloned()
            .unwrap_or_else(|| serde_json::json!({"grade": "mild_steel"}));
        let material = _material_name(&material_spec)?;
        let options_val = Value::Object(options.clone());
        general_tolerance(&options_val)?;
        let parsed = parse_options(Some(&options_val))?;
        Ok((options, corner_choices, material_spec, material, parsed))
    })();
    let (options, corner_choices, material_spec, material, parsed_tol) = match parsed_inputs {
        Ok(v) => v,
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
            return Ok(());
        }
    };

    if let Some(hard) = iso_h_hardness(&material_spec)? {
        let hb = val_f64(hard.get("hardness_hb")).unwrap_or(0.0);
        let lim_hb = val_f64(hard.get("iso_h_limit_hb")).unwrap_or(0.0);
        _block(
            result,
            "tool_missing_for_feature",
            Some(&format!(
                "The bar is {} HB, harder than {} HB (about 45 HRC, ISO H). No owned or catalogue insert grade cuts it.",
                fmt_g(hb),
                fmt_g(lim_hb)
            )),
            &[],
            Some("material_hardness_iso_h"),
            Some(&Value::Object(hard)),
            None,
        )?;
        return Ok(());
    }

    let mut state: Option<ToleranceState> = parsed_tol
        .as_ref()
        .map(|p| ToleranceState::__init__(p, &request));

    let mut local_cache = V1Cache::default();
    let cache: &mut V1Cache = opts.cache.as_deref_mut().unwrap_or(&mut local_cache);

    let profile_key = (
        py_json_dumps(
            &serde_json::json!([
                request.get("machine"),
                request.get("tooling"),
                request.get("options"),
                request.get("material"),
                request.get("costs"),
            ]),
            true,
            Some((",", ":")),
            false,
        ),
        max_tier,
    );
    let (mut machine, config) = if let Some((cached_m, cached_c, cached_w)) =
        cache.machine_profiles.get(&profile_key)
    {
        for w in cached_w {
            push_json_array_item(result, "warnings", w.clone());
        }
        (cached_m.clone(), cached_c.clone())
    } else {
        let mut scratch = JsonMap::new();
        scratch.insert("warnings".to_string(), Value::Array(Vec::new()));
        match _machine_profile(&request, Some(&mut scratch), max_tier) {
            Ok((m, c)) => {
                let warns = scratch
                    .remove("warnings")
                    .and_then(|v| match v {
                        Value::Array(a) => Some(a),
                        _ => None,
                    })
                    .unwrap_or_default();
                for w in &warns {
                    push_json_array_item(result, "warnings", w.clone());
                }
                cache
                    .machine_profiles
                    .insert(profile_key, (m.clone(), c.clone(), warns));
                (m, c)
            }
            Err(exc) => {
                if let Some(slot) = tolerance_out.as_deref_mut() {
                    *slot = state;
                }
                _block(
                    result,
                    "invalid_request",
                    Some(exc.message()),
                    &[],
                    None,
                    None,
                    None,
                )?;
                return Ok(());
            }
        }
    };

    if let Some(ref sec) = opts.second {
        if let Some(Value::Array(rng)) = machine.get_mut("program_number_range") {
            if rng.len() >= 2 {
                let first_num = rng[0].as_i64().unwrap_or(1001);
                let last_num = rng[1].as_i64().unwrap_or(9999);
                rng[0] = Value::from(first_num + sec.program_offset);
                rng[1] = Value::from(last_num);
            }
        }
    }

    report(&mut progress, "load", 0.0)?;
    if cache.geometry.is_none() {
        let loaded = load_step_geometry(Path::new(step_path), None)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        cache.geometry = Some(loaded);
    }
    let source_geometry = cache.geometry.as_ref().unwrap().clone();
    result.insert(
        "step_sha256".to_string(),
        Value::String(source_geometry.source_sha256.clone().unwrap_or_default()),
    );
    if source_geometry.body_count != 1 {
        if let Some(blocker) = single_solid_blocker(&source_geometry) {
            let code = blocker
                .get("code")
                .and_then(|v| v.as_str())
                .unwrap_or("invalid_request");
            let msg = blocker.get("message").and_then(|v| v.as_str());
            let vals = serde_json::json!({"solid_count": source_geometry.body_count});
            _block(result, code, msg, &[], None, Some(&vals), None)?;
        }
        if let Some(slot) = tolerance_out.as_deref_mut() {
            *slot = state;
        }
        return Ok(());
    }
    let units = request
        .get("part")
        .and_then(|v| v.as_object())
        .and_then(|p| p.get("units"))
        .and_then(|v| v.as_str())
        .unwrap_or("mm");
    if units != "mm" {
        _block(
            result,
            "invalid_request",
            Some("Only millimetre requests are supported."),
            &[],
            None,
            None,
            None,
        )?;
        if let Some(slot) = tolerance_out.as_deref_mut() {
            *slot = state;
        }
        return Ok(());
    }

    report(&mut progress, "axis", 10.0)?;
    let found = if let Some(ref sec) = opts.second {
        Some(sec.found.clone())
    } else {
        let hint = request
            .get("routing")
            .and_then(|v| v.as_object())
            .and_then(|r| r.get("spindle_axis"))
            .filter(|v| !v.is_null());
        _find_axis(&source_geometry, hint)?
    };
    let Some(found) = found else {
        result.insert(
            "verdict".to_string(),
            Value::String("not_turnable".to_string()),
        );
        _block(result, "no_spindle_axis", None, &[], None, None, None)?;
        if let Some(slot) = tolerance_out.as_deref_mut() {
            *slot = state;
        }
        return Ok(());
    };

    let facing_reverse = opts.second.as_ref().map_or(reverse, |s| s.reverse);
    let found_key = format!("{:?}", found);
    let canonical_key = (
        source_geometry.source_sha256.clone().unwrap_or_default(),
        found_key,
        facing_reverse,
    );
    if !cache.canonical.contains_key(&canonical_key) {
        let built = _canonical_geometry(&source_geometry, &found, facing_reverse)?;
        cache.canonical.insert(canonical_key.clone(), built);
    }
    let (mut geometry, frame) = cache.canonical[&canonical_key].clone();
    result.insert("part_frame".to_string(), Value::Object(frame.clone()));
    let original_geometry = geometry.clone();
    let mut owned_index = OwnedGeometryIndex::new(original_geometry.clone());

    report(&mut progress, "recognize", 20.0)?;
    let mut hex_geometry: Option<JsonMap<String, Value>> = None;
    let mut hex_fallback = false;
    let stock_request = request
        .get("stock")
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    if stock_request.get("form").and_then(|v| v.as_str()) == Some("hex_bar") {
        match source_hex_stock(&geometry).and_then(|hg| {
            select_across_flats(&stock_request, &hg)?;
            Ok(hg)
        }) {
            Ok(hg) => {
                hex_geometry = Some(hg);
            }
            Err(exc) => {
                let is_not_inherited =
                    matches!(&exc, ScError::RuntimeError(_)) || exc.to_string().contains("hex");
                if is_not_inherited && !exc.to_string().contains("across_flats") {
                    if stock_request
                        .get("fixed_across_flats_mm")
                        .is_some_and(|v| !v.is_null())
                    {
                        _block(
                            result,
                            "turning_geometry_unresolved",
                            Some(exc.message()),
                            &[],
                            None,
                            None,
                            None,
                        )?;
                        if let Some(slot) = tolerance_out.as_deref_mut() {
                            *slot = state;
                        }
                        if let Some((idx_slot, _, _)) = issue_geometry_out.as_mut() {
                            **idx_slot = Some(owned_index);
                        }
                        return Ok(());
                    }
                    hex_geometry = None;
                    hex_fallback = true;
                    let base = warning_message("hex_stock_not_inherited").unwrap_or("");
                    let w = result_issue(
                        "hex_stock_not_inherited",
                        "warning",
                        &format!("{base} {}", exc.message()),
                        &[],
                        None,
                        None,
                        None,
                    );
                    push_json_array_item(result, "warnings", Value::Object(w));
                    request.insert(
                        "stock".to_string(),
                        Value::Object(round_bar_stock(&stock_request)),
                    );
                }
            }
        }
    }

    let knurls = recognize_knurls(&geometry, 1e-4);
    let mut excluded: BTreeSet<i64> = knurls
        .iter()
        .flat_map(|k| i64_list_from_value(k.get("source_face_ids")))
        .collect();
    if let Some(ref hg) = hex_geometry {
        for fid in i64_list_from_value(hg.get("flat_face_ids")) {
            excluded.insert(fid);
        }
    }
    let mut nonturning = _nonturning_features(&geometry, &excluded)?;
    nonturning = match _keyway_routes(nonturning, &request) {
        Ok(nt) => nt,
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
            if let Some(slot) = tolerance_out.as_deref_mut() {
                *slot = state;
            }
            if let Some((idx_slot, _, _)) = issue_geometry_out.as_mut() {
                **idx_slot = Some(owned_index);
            }
            return Ok(());
        }
    };
    let bosses = _radial_bosses(&geometry, &excluded);
    if !bosses.is_empty() {
        let boss_faces: BTreeSet<i64> = bosses
            .iter()
            .flat_map(|b| i64_list_from_value(b.get("source_face_ids")))
            .collect();
        nonturning.retain(|f| {
            let fset: BTreeSet<i64> = i64_list_from_value(f.get("source_face_ids"))
                .into_iter()
                .collect();
            !fset.is_subset(&boss_faces)
        });
    }
    let hex_rows: IndexMap<String, JsonMap<String, Value>> = if hex_geometry.is_none() {
        let hexes = regular_hex_sections(&geometry, &nonturning)?;
        handoff_values(&hexes)?
    } else {
        IndexMap::new()
    };
    for f in &mut nonturning {
        if let Some(fid) = f
            .get("feature_id")
            .and_then(|v| v.as_str())
            .map(String::from)
        {
            if let Some(extra) = hex_rows.get(&fid) {
                for (k, v) in extra {
                    f.insert(k.clone(), v.clone());
                }
            }
        }
    }
    let hex_fallback_ids: BTreeSet<String> = if hex_fallback {
        hex_rows.keys().cloned().collect()
    } else {
        BTreeSet::new()
    };

    for row in nonturning.iter().chain(bosses.iter()).chain(knurls.iter()) {
        owned_index.face_features_rows.push(row.clone());
    }
    result.insert(
        "features".to_string(),
        Value::Array(
            nonturning
                .iter()
                .chain(bosses.iter())
                .chain(knurls.iter())
                .map(|f| Value::Object(_feature_row(f)))
                .collect(),
        ),
    );

    let modeled = detect_modeled_threads(&geometry, false)?;
    let mut modeled_qualified: Vec<JsonMap<String, Value>> = Vec::new();
    let mut profile_target: Option<StepGeometry> = None;
    let mut modeled_relief_aliases: IndexMap<String, String> = IndexMap::new();
    let mut target_nonturning = nonturning.clone();
    let mut disc_rows: Vec<JsonMap<String, Value>> = Vec::new();

    if modeled.is_empty() {
        let shaft = shaft_routing_evidence(&geometry, &[]);
        let discs: Vec<JsonMap<String, Value>> = shaft
            .as_ref()
            .and_then(|s| s.get("secondary_operations"))
            .and_then(|v| v.as_array())
            .map(|a| {
                a.iter()
                    .filter_map(|o| o.as_object().cloned())
                    .filter(|o| o.get("kind").and_then(|v| v.as_str()) == Some("eccentric_disc"))
                    .collect()
            })
            .unwrap_or_default();
        if !discs.is_empty() {
            if let Some(sh) = shaft {
                result.insert("shaft_geometry".to_string(), Value::Object(sh));
            }
            let milling_ids: Vec<String> = nonturning
                .iter()
                .filter_map(|f| {
                    f.get("feature_id")
                        .and_then(|v| v.as_str())
                        .map(String::from)
                })
                .collect();
            for disc in &discs {
                match disc_feature(disc, &geometry)? {
                    None => {
                        let fids = i64_list_from_value(disc.get("face_ids"));
                        let min_f = fids.iter().copied().min().unwrap_or(0);
                        let mut feat = disc.clone();
                        let fid = format!("eccentric:{min_f}");
                        feat.insert("feature_id".to_string(), Value::String(fid.clone()));
                        feat.insert(
                            "source_face_ids".to_string(),
                            disc.get("face_ids")
                                .cloned()
                                .unwrap_or(Value::Array(Vec::new())),
                        );
                        feat.insert("covered_by".to_string(), Value::Array(Vec::new()));
                        push_json_array_item(result, "features", Value::Object(feat.clone()));
                        owned_index.face_features_rows.push(feat);
                        let vals = serde_json::json!({
                            "offset_mm": disc.get("offset_mm").cloned().unwrap_or(Value::Null),
                            "diameter_mm": disc.get("diameter_mm").cloned().unwrap_or(Value::Null),
                        });
                        _block(
                            result,
                            "feature_not_turnable",
                            Some("The offset disc axis is not parallel to the spindle axis."),
                            &[fid],
                            Some("eccentric_workholding_or_contour_milling_unverified"),
                            Some(&vals),
                            None,
                        )?;
                    }
                    Some(mut feat) => {
                        let method = choose_method(&feat, &machine, &milling_ids)?;
                        for (k, v) in method {
                            feat.insert(k, v);
                        }
                        disc_rows.push(feat);
                    }
                }
            }
            if result
                .get("blockers")
                .and_then(|v| v.as_array())
                .is_some_and(|a| !a.is_empty())
            {
                if let Some(slot) = tolerance_out.as_deref_mut() {
                    *slot = state;
                }
                if let Some((idx_slot, _, _)) = issue_geometry_out.as_mut() {
                    **idx_slot = Some(owned_index);
                }
                return Ok(());
            }
            for f in &disc_rows {
                owned_index.face_features_rows.push(f.clone());
                let mut row = f.clone();
                row.insert("covered_by".to_string(), Value::Array(Vec::new()));
                row.insert(
                    "face_ids".to_string(),
                    f.get("source_face_ids")
                        .cloned()
                        .unwrap_or_else(|| Value::Array(Vec::new())),
                );
                row.insert("edge_ids".to_string(), Value::Array(Vec::new()));
                push_json_array_item(result, "features", Value::Object(row));
            }
            nonturning.extend(disc_rows.iter().cloned());
            target_nonturning = nonturning.clone();
        }
    }

    if !modeled.is_empty() {
        let standard_profiles = options
            .get("standard_thread_profiles")
            .and_then(|v| v.as_bool())
            == Some(true);
        let standard_worms = options
            .get("standard_worm_profiles")
            .and_then(|v| v.as_bool())
            == Some(true);
        let frame_json = py_json_dumps(
            result.get("part_frame").unwrap_or(&Value::Null),
            true,
            None,
            false,
        );
        let modeled_json = py_json_dumps(
            &Value::Array(modeled.iter().cloned().map(Value::Object).collect()),
            true,
            None,
            false,
        );
        let qualify_key = (
            geometry.source_sha256.clone().unwrap_or_default(),
            frame_json,
            modeled_json,
            standard_profiles,
            standard_worms,
        );
        if !cache.modeled_threads.contains_key(&qualify_key) {
            let q = qualify(&geometry, &modeled, standard_profiles, standard_worms)?;
            cache.modeled_threads.insert(qualify_key.clone(), q);
        }
        let mut measured = cache.modeled_threads[&qualify_key].clone();
        let mut worm_limited = false;
        if let Some(Value::Array(qual_arr)) = measured.get_mut("qualified") {
            for q_val in qual_arr.iter_mut() {
                if let Some(q) = q_val.as_object_mut() {
                    if q.get("worm").is_some_and(|w| w.is_object()) {
                        let pitch = val_f64(
                            q.get("spec")
                                .and_then(|v| v.as_object())
                                .and_then(|s| s.get("pitch_mm")),
                        )
                        .unwrap_or(0.0);
                        let check = lathe_threading_check(&machine, pitch)?;
                        let ok = check.get("ok").and_then(|v| v.as_bool()).unwrap_or(false);
                        if let Some(Value::Object(w)) = q.get_mut("worm") {
                            w.insert("lathe_check".to_string(), Value::Object(check.clone()));
                        }
                        if !ok {
                            worm_limited = true;
                            let lead = val_f64(check.get("lead_mm")).unwrap_or(0.0);
                            let reasons: Vec<String> = check
                                .get("reasons")
                                .and_then(|v| v.as_array())
                                .map(|a| {
                                    a.iter()
                                        .filter_map(|x| x.as_str().map(String::from))
                                        .collect()
                                })
                                .unwrap_or_default();
                            let fid = q
                                .get("feature_id")
                                .and_then(|v| v.as_str())
                                .unwrap_or("")
                                .to_string();
                            let mut vals = JsonMap::new();
                            for k in [
                                "lead_mm",
                                "max_thread_feed_mm_min",
                                "max_spindle_rpm",
                                "max_rpm_at_lead",
                                "max_thread_lead_mm",
                                "min_thread_rpm",
                            ] {
                                if let Some(v) = check.get(k) {
                                    vals.insert(k.to_string(), v.clone());
                                }
                            }
                            _block(
                                result,
                                "feature_not_turnable",
                                Some(&format!(
                                    "The lathe cannot cut the {} mm worm lead: {}.",
                                    fmt_g(lead),
                                    reasons.join(", ")
                                )),
                                &[fid],
                                Some("worm_lead_exceeds_lathe"),
                                Some(&Value::Object(vals)),
                                None,
                            )?;
                        }
                    }
                }
            }
        }
        // Python aliasing: modeled_threads._qualify_worm puts the same worm dict in qualified[i]['worm'] and
        // in threads.regions[j]['worm'] (same feature_id; deepcopy keeps the alias), so lathe_check shows in
        // the region worm too, and feature_row(region) then copies it into the feature row.
        let worm_checks: Vec<(Value, Value)> = measured
            .get("qualified")
            .and_then(|v| v.as_array())
            .map(|a| {
                a.iter()
                    .filter_map(|q| {
                        let check = q.get("worm")?.as_object()?.get("lathe_check")?.clone();
                        Some((q.get("feature_id").cloned().unwrap_or(Value::Null), check))
                    })
                    .collect()
            })
            .unwrap_or_default();
        if !worm_checks.is_empty() {
            if let Some(Value::Array(regions)) = measured
                .get_mut("threads")
                .and_then(|v| v.as_object_mut())
                .and_then(|t| t.get_mut("regions"))
            {
                for reg_v in regions.iter_mut() {
                    let Some(reg) = reg_v.as_object_mut() else {
                        continue;
                    };
                    let fid = reg.get("feature_id").cloned().unwrap_or(Value::Null);
                    if let Some((_, check)) = worm_checks.iter().find(|(f, _)| *f == fid) {
                        if let Some(Value::Object(w)) = reg.get_mut("worm") {
                            w.insert("lathe_check".to_string(), check.clone());
                        }
                    }
                }
            }
        }
        result.insert(
            "modeled_geometry".to_string(),
            Value::Object(measured.clone()),
        );
        let qual_list: Vec<JsonMap<String, Value>> = measured
            .get("qualified")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
            .unwrap_or_default();
        let limits_list: Vec<JsonMap<String, Value>> = measured
            .get("limits")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
            .unwrap_or_default();
        let pc_list: Vec<JsonMap<String, Value>> = measured
            .get("part_changes")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
            .unwrap_or_default();

        let routing_family = request
            .get("routing")
            .and_then(|v| v.as_object())
            .and_then(|r| r.get("family"))
            .and_then(|v| v.as_str())
            .unwrap_or("");
        let (off_axis_limits, blocking_limits) =
            partition_modeled_thread_limits(routing_family, limits_list);
        let off_axis_fids: BTreeSet<String> = off_axis_limits
            .iter()
            .filter_map(|l| {
                l.get("feature_id")
                    .and_then(|v| v.as_str())
                    .map(String::from)
            })
            .collect();

        if let Some(Value::Object(ver)) = result.get_mut("verification") {
            ver.insert(
                "modeled_thread_qualification".to_string(),
                serde_json::json!({
                    "method": measured.get("version").cloned().unwrap_or(Value::Null),
                    "qualified_count": qual_list.len(),
                    "unsupported_count": blocking_limits.len(),
                    "off_axis_handoff_count": off_axis_limits.len(),
                    "helical_surface_verified": false,
                    "profile_change_count": pc_list.len(),
                    "cycle_replay_scope": "nominal_revolved_profile"
                }),
            );
        }

        let mut off_axis_rows: Vec<JsonMap<String, Value>> = Vec::new();
        if let Some(regions) = measured
            .get("threads")
            .and_then(|v| v.as_object())
            .and_then(|t| t.get("regions"))
            .and_then(|v| v.as_array())
        {
            for reg_v in regions {
                if let Some(reg) = reg_v.as_object() {
                    let fid = reg
                        .get("feature_id")
                        .and_then(|v| v.as_str())
                        .unwrap_or("")
                        .to_string();
                    let is_off_axis = off_axis_fids.contains(&fid);
                    if is_off_axis {
                        off_axis_rows.push(build_off_axis_thread_nonturning_row(&fid, reg));
                    }
                    if opts.second.is_none() {
                        let mut frow = modeled_feature_row(reg);
                        if is_off_axis {
                            frow.insert(
                                "route_to".to_string(),
                                Value::String("cnc_milling".to_string()),
                            );
                        }
                        owned_index.face_features_rows.push(frow.clone());
                        push_json_array_item(result, "features", Value::Object(frow));
                    }
                }
            }
        }
        if opts.second.is_none() {
            if let Some(reliefs) = measured.get("reliefs").and_then(|v| v.as_array()) {
                for r_v in reliefs {
                    if let Some(r) = r_v.as_object() {
                        owned_index.face_features_rows.push(r.clone());
                        let mut copy = r.clone();
                        copy.insert("covered_by".to_string(), Value::Array(Vec::new()));
                        push_json_array_item(result, "features", Value::Object(copy));
                    }
                }
            }
        }
        if !off_axis_rows.is_empty() {
            let existing_nt_ids: BTreeSet<String> = nonturning
                .iter()
                .filter_map(|f| {
                    f.get("feature_id")
                        .and_then(|v| v.as_str())
                        .map(String::from)
                })
                .collect();
            for row in &off_axis_rows {
                let fid = row
                    .get("feature_id")
                    .and_then(|v| v.as_str())
                    .unwrap_or("");
                if !existing_nt_ids.contains(fid) {
                    nonturning.push(row.clone());
                    target_nonturning.push(row.clone());
                }
            }
        }
        result.insert(
            "uncovered_features".to_string(),
            Value::Array(
                nonturning
                    .iter()
                    .map(|f| {
                        serde_json::json!({
                            "feature_id": f.get("feature_id").cloned().unwrap_or(Value::Null),
                            "kind": f.get("kind").cloned().unwrap_or(Value::Null),
                            "reason": "requires milling",
                            "route_to": f.get("route_to").and_then(|v| v.as_str()).unwrap_or("cnc_milling")
                        })
                    })
                    .collect(),
            ),
        );
        if !blocking_limits.is_empty() || worm_limited {
            for limit in &blocking_limits {
                let reason = limit.get("reason").and_then(|v| v.as_str()).unwrap_or("");
                let code = if reason == "modeled_thread_off_axis" {
                    "feature_not_turnable"
                } else {
                    "modeled_thread_not_supported"
                };
                let fid = limit
                    .get("feature_id")
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .to_string();
                let msg = limit.get("message").and_then(|v| v.as_str());
                _block(
                    result,
                    code,
                    msg,
                    &[fid],
                    Some(reason),
                    limit.get("values"),
                    None,
                )?;
            }
            if let Some(slot) = tolerance_out.as_deref_mut() {
                *slot = state;
            }
            if let Some((idx_slot, _, _)) = issue_geometry_out.as_mut() {
                **idx_slot = Some(owned_index);
            }
            return Ok(());
        }

        modeled_qualified = qual_list;
        if !modeled_qualified.is_empty() {
            let merge_res = if opts.second.is_none() {
                merge_requests(&request, &modeled_qualified)
            } else {
                let s2_threads = &opts.second.as_ref().unwrap().modeled_threads;
                if s2_threads.is_empty() {
                    Ok(request.clone())
                } else {
                    let filtered: Vec<JsonMap<String, Value>> = modeled_qualified
                        .iter()
                        .filter(|q| {
                            q.get("feature_id")
                                .and_then(|v| v.as_str())
                                .is_some_and(|fid| s2_threads.contains(fid))
                        })
                        .cloned()
                        .collect();
                    merge_requests(&request, &filtered)
                }
            };
            request = match merge_res {
                Ok(req) => req,
                Err(exc) => {
                    let fids: Vec<String> = modeled_qualified
                        .iter()
                        .filter_map(|q| {
                            q.get("feature_id")
                                .and_then(|v| v.as_str())
                                .map(String::from)
                        })
                        .collect();
                    _block(
                        result,
                        "invalid_request",
                        Some(exc.message()),
                        &fids,
                        Some("modeled_thread_declaration_conflict"),
                        None,
                        None,
                    )?;
                    if let Some(slot) = tolerance_out.as_deref_mut() {
                        *slot = state;
                    }
                    if let Some((idx_slot, _, _)) = issue_geometry_out.as_mut() {
                        **idx_slot = Some(owned_index);
                    }
                    return Ok(());
                }
            };

            let prep_res = preparation_geometry(&geometry, &modeled_qualified).and_then(|prep_g| {
                let mut tnt = _nonturning_features(&prep_g, &BTreeSet::new())?;
                if !off_axis_rows.is_empty() {
                    let prep_off_axis_edges: Vec<JsonMap<String, Value>> =
                        detect_modeled_threads(&prep_g, true)?
                            .into_iter()
                            .filter(|e| {
                                let dir_z = e
                                    .get("axis_direction")
                                    .and_then(|v| v.as_array())
                                    .and_then(|a| a.get(2))
                                    .and_then(|v| v.as_f64())
                                    .unwrap_or(0.0);
                                let ox = e
                                    .get("axis_origin")
                                    .and_then(|v| v.as_array())
                                    .and_then(|a| a.first())
                                    .and_then(|v| v.as_f64())
                                    .unwrap_or(f64::INFINITY);
                                let oy = e
                                    .get("axis_origin")
                                    .and_then(|v| v.as_array())
                                    .and_then(|a| a.get(1))
                                    .and_then(|v| v.as_f64())
                                    .unwrap_or(f64::INFINITY);
                                dir_z.abs() < 1.0 - 1e-7 || sc_py::py_hypot(ox, oy) > 1e-5
                            })
                            .collect();
                    let mut prep_off_axis_faces: BTreeSet<i64> = prep_off_axis_edges
                        .iter()
                        .flat_map(|e| i64_list_from_value(e.get("face_ids")))
                        .collect();
                    for group in crate::thread_extraction::_groups(&prep_off_axis_edges) {
                        prep_off_axis_faces.extend(
                            d2cnc_classifier::threaded_turning::modeled_thread_group_all_faces(
                                &prep_g, &group,
                            ),
                        );
                    }
                    if !prep_off_axis_faces.is_empty() {
                        let fids_val = Value::Array(
                            prep_off_axis_faces.into_iter().map(Value::from).collect(),
                        );
                        let mut nt_row = JsonMap::new();
                        nt_row.insert(
                            "feature_id".to_string(),
                            Value::String("modeled:off_axis_prep".to_string()),
                        );
                        nt_row.insert(
                            "kind".to_string(),
                            Value::String("off_axis_thread".to_string()),
                        );
                        nt_row.insert(
                            "route_to".to_string(),
                            Value::String("cnc_milling".to_string()),
                        );
                        nt_row.insert("source_face_ids".to_string(), fids_val.clone());
                        nt_row.insert("face_ids".to_string(), fids_val);
                        tnt.push(nt_row);
                    }
                }
                Ok((prep_g, tnt))
            });
            match prep_res {
                Ok((prep_g, tnt)) => {
                    geometry = prep_g;
                    target_nonturning = tnt;
                    if let Some(Value::Object(mg)) = result.get_mut("modeled_geometry") {
                        mg.insert(
                            "preparation_target_sha256".to_string(),
                            Value::String(geometry.source_sha256.clone().unwrap_or_default()),
                        );
                        mg.insert(
                            "preparation_scope".to_string(),
                            Value::String(
                                "Measured thread bands only; original STEP remains the final comparison target."
                                    .to_string(),
                            ),
                        );
                    }
                }
                Err(exc) => {
                    let fids: Vec<String> = modeled_qualified
                        .iter()
                        .filter_map(|q| {
                            q.get("feature_id")
                                .and_then(|v| v.as_str())
                                .map(String::from)
                        })
                        .collect();
                    _block(
                        result,
                        "modeled_thread_not_supported",
                        Some(exc.message()),
                        &fids,
                        Some("modeled_thread_preparation_unresolved"),
                        None,
                        None,
                    )?;
                    if let Some(slot) = tolerance_out.as_deref_mut() {
                        *slot = state;
                    }
                    if let Some((idx_slot, _, _)) = issue_geometry_out.as_mut() {
                        **idx_slot = Some(owned_index);
                    }
                    return Ok(());
                }
            }
        }

        if !pc_list.is_empty() {
            profile_target = Some(geometry.clone());
            if let Some(Value::Object(mg)) = result.get_mut("modeled_geometry") {
                mg.insert(
                    "preparation_scope".to_string(),
                    Value::String(
                        "Measured thread bands only; the original STEP with the standard thread profiles (part_changes) is the final comparison target."
                            .to_string(),
                    ),
                );
            }
            if opts.second.is_none() {
                for pc in &pc_list {
                    push_json_array_item(result, "part_changes", Value::Object(pc.clone()));
                    push_json_array_item(result, "deviations", Value::Object(pc.clone()));
                }
                for (kind, code) in [
                    ("thread_profile", "thread_profile_standard_applied"),
                    ("worm_profile", "worm_profile_standard_applied"),
                ] {
                    let ids: Vec<Value> = pc_list
                        .iter()
                        .filter(|c| c.get("kind").and_then(|v| v.as_str()) == Some(kind))
                        .filter_map(|c| c.get("feature_id").cloned())
                        .collect();
                    if !ids.is_empty() {
                        let msg = warning_message(code).unwrap_or("");
                        let w = result_issue(code, "warning", msg, &ids, None, None, None);
                        push_json_array_item(result, "warnings", Value::Object(w));
                    }
                }
            }
        }
    }

    if !bosses.is_empty() {
        let uncovered: Vec<Value> = nonturning
            .iter()
            .chain(bosses.iter())
            .map(|f| {
                let row = _feature_row(f);
                serde_json::json!({
                    "feature_id": f.get("feature_id").cloned().unwrap_or(Value::Null),
                    "kind": row.get("kind").cloned().unwrap_or(Value::Null),
                    "reason": "requires milling",
                    "route_to": f.get("route_to").and_then(|v| v.as_str()).unwrap_or("cnc_milling")
                })
            })
            .collect();
        result.insert("uncovered_features".to_string(), Value::Array(uncovered));
        for boss in &bosses {
            let d = val_f64(boss.get("diameter_mm")).unwrap_or(0.0);
            let h = val_f64(boss.get("height_mm")).unwrap_or(0.0);
            let td = val_f64(boss.get("turned_diameter_mm")).unwrap_or(0.0);
            let fid = boss
                .get("feature_id")
                .and_then(|v| v.as_str())
                .unwrap_or("")
                .to_string();
            let vals = boss_blocker_values(boss);
            _block(
                result,
                "feature_not_turnable",
                Some(&format!(
                    "A {} mm boss stands {h:.2} mm out of the {} mm turned body. Turning the body removes it.",
                    fmt_g(d),
                    fmt_g(td)
                )),
                &[fid],
                Some("radial_boss_turning_removes"),
                Some(&Value::Object(vals)),
                None,
            )?;
        }
        if let Some(slot) = tolerance_out.as_deref_mut() {
            *slot = state;
        }
        if let Some((idx_slot, _, _)) = issue_geometry_out.as_mut() {
            **idx_slot = Some(owned_index);
        }
        return Ok(());
    }

    if !knurls.is_empty() {
        let fids: Vec<Value> = knurls
            .iter()
            .filter_map(|k| k.get("feature_id").cloned())
            .collect();
        let msg = warning_message("knurl_profile_not_simulated").unwrap_or("");
        let w = result_issue(
            "knurl_profile_not_simulated",
            "warning",
            msg,
            &fids,
            None,
            None,
            None,
        );
        push_json_array_item(result, "warnings", Value::Object(w));
        for k in &knurls {
            let dev = serde_json::json!({
                "kind": "knurl_profile_not_simulated",
                "feature_id": k.get("feature_id").cloned().unwrap_or(Value::Null),
                "z0_mm": k.get("z0_mm").cloned().unwrap_or(Value::Null),
                "z1_mm": k.get("z1_mm").cloned().unwrap_or(Value::Null),
                "pitch_mm": k.get("pitch_mm").cloned().unwrap_or(Value::Null),
                "blank_diameter_mm": k.get("blank_diameter_mm").cloned().unwrap_or(Value::Null),
                "profile_checked": false,
                "forming_force_checked": false,
                "blank_diameter_source": k.get("blank_diameter_source").cloned().unwrap_or(Value::Null),
            });
            push_json_array_item(result, "deviations", dev);
            if wheel_pitch(k).is_none() {
                let pitch = val_f64(k.get("pitch_mm")).unwrap_or(0.0);
                let fid = k
                    .get("feature_id")
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .to_string();
                _block(
                    result,
                    "tool_missing_for_feature",
                    Some(&format!(
                        "DIN 82 RAA wheel pitch {pitch:.6} mm has no standard pitch within 6 percent and is outside the made-to-order wheel range."
                    )),
                    &[fid],
                    None,
                    None,
                    None,
                )?;
            }
        }
        if result
            .get("blockers")
            .and_then(|v| v.as_array())
            .is_some_and(|a| !a.is_empty())
        {
            if let Some(slot) = tolerance_out.as_deref_mut() {
                *slot = state;
            }
            if let Some((idx_slot, _, _)) = issue_geometry_out.as_mut() {
                **idx_slot = Some(owned_index);
            }
            return Ok(());
        }
    }

    let family = request
        .get("routing")
        .and_then(|v| v.as_object())
        .and_then(|r| r.get("family"))
        .and_then(|v| v.as_str())
        .unwrap_or("turning")
        .to_string();
    if !handoff.is_empty() && family == "turn_mill" {
        let entries = _axial_handoffs(&original_geometry, &handoff, &request);
        if !entries.is_empty() {
            let targets = if geometry.source_sha256 != original_geometry.source_sha256 {
                _axial_handoffs(&geometry, &handoff, &request)
            } else {
                entries.clone()
            };
            if opts.second.is_none() {
                for e in &entries {
                    owned_index.face_features_rows.push(e.clone());
                    push_json_array_item(result, "features", Value::Object(_feature_row(e)));
                }
            }
            nonturning.extend(entries);
            target_nonturning.extend(targets);
        }
    }

    let before_target = geometry.clone();
    if !nonturning.is_empty() {
        let nt_ids: BTreeSet<String> = nonturning
            .iter()
            .filter_map(|f| {
                f.get("feature_id")
                    .and_then(|v| v.as_str())
                    .map(String::from)
            })
            .collect();
        if family == "turn_mill"
            || (!hex_fallback_ids.is_empty() && nt_ids.is_subset(&hex_fallback_ids))
        {
            let uncovered: Vec<Value> = nonturning
                .iter()
                .map(|f| {
                    let row = _feature_row(f);
                    let route_to = f
                        .get("route_to")
                        .and_then(|v| v.as_str())
                        .unwrap_or("cnc_milling");
                    let reason = f
                        .get("handoff_reason")
                        .and_then(|v| v.as_str())
                        .map(String::from)
                        .unwrap_or_else(|| {
                            if route_to != "cnc_milling" {
                                format!("requires {route_to}")
                            } else {
                                "requires milling".to_string()
                            }
                        });
                    let mut obj = JsonMap::new();
                    obj.insert(
                        "feature_id".to_string(),
                        f.get("feature_id").cloned().unwrap_or(Value::Null),
                    );
                    obj.insert(
                        "kind".to_string(),
                        row.get("kind").cloned().unwrap_or(Value::Null),
                    );
                    obj.insert("reason".to_string(), Value::String(reason));
                    obj.insert("route_to".to_string(), Value::String(route_to.to_string()));
                    if let Some(hv) = f.get("handoff_values").and_then(|v| v.as_object()) {
                        for (k, v) in hv {
                            obj.insert(k.clone(), v.clone());
                        }
                    }
                    Value::Object(obj)
                })
                .collect();
            result.insert("uncovered_features".to_string(), Value::Array(uncovered));
        } else {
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
                "feature_not_turnable",
                None,
                &fids,
                None,
                None,
                None,
            )?;
            if let Some(slot) = tolerance_out.as_deref_mut() {
                *slot = state;
            }
            if let Some((idx_slot, _, _)) = issue_geometry_out.as_mut() {
                **idx_slot = Some(owned_index);
            }
            return Ok(());
        }

        if !target_nonturning.is_empty() {
            let mut envelopes: Vec<(f64, Vec<i64>, Option<f64>)> = Vec::new();
            if !hex_rows.is_empty() {
                for hexagon in regular_hex_sections(&geometry, &target_nonturning)? {
                    let fids = i64_list_from_value(hexagon.get("face_ids"));
                    if let Some(angles) =
                        hexagon.get("corner_angles_rad").and_then(|v| v.as_array())
                    {
                        for a in angles {
                            if let Some(ang) = a.as_f64() {
                                envelopes.push((ang, fids.clone(), None));
                            }
                        }
                    }
                }
            }
            for disc in &disc_rows {
                if let Some(ang) = val_f64(disc.get("envelope_angle_rad")) {
                    envelopes.push((ang, i64_list_from_value(disc.get("source_face_ids")), None));
                }
            }
            envelopes.extend(_cross_hole_bore_ends(&geometry, &target_nonturning));
            for (ang, fids) in gear_envelopes(&geometry, &target_nonturning) {
                envelopes.push((ang, fids, None));
            }
            let milled: Vec<JsonMap<String, Value>> = target_nonturning
                .iter()
                .filter(|f| {
                    f.get("handoff_reason")
                        .and_then(|v| v.as_str())
                        .is_none_or(|s| s.is_empty())
                })
                .cloned()
                .collect();
            if !milled.is_empty() {
                let milled_key_data: Vec<Value> = milled
                    .iter()
                    .map(|f| {
                        let mut fids = i64_list_from_value(f.get("source_face_ids"));
                        fids.sort_unstable();
                        serde_json::json!([
                            f.get("feature_id").cloned().unwrap_or(Value::Null),
                            fids
                        ])
                    })
                    .collect();
                let milled_json =
                    py_json_dumps(&Value::Array(milled_key_data), false, None, false);
                let env_key = format!("{:?}", envelopes);
                let geom_sha = geometry.source_sha256.clone().unwrap_or_default();
                let target_key = (
                    geom_sha.clone(),
                    py_json_dumps(
                        result.get("part_frame").unwrap_or(&Value::Null),
                        true,
                        None,
                        false,
                    ),
                    milled_json.clone(),
                    env_key.clone(),
                );
                let cur_z_row: Option<[f64; 4]> = result
                    .get("part_frame")
                    .and_then(|v| v.as_object())
                    .and_then(|pf| pf.get("source_to_canonical"))
                    .and_then(|v| v.as_array())
                    .and_then(|rows| rows.get(2))
                    .and_then(|v| v.as_array())
                    .and_then(|r| {
                        Some([
                            r.first()?.as_f64()?,
                            r.get(1)?.as_f64()?,
                            r.get(2)?.as_f64()?,
                            r.get(3)?.as_f64()?,
                        ])
                    });
                if !cache.turning_target.contains_key(&target_key) {
                    let flip_key = (geom_sha.clone(), milled_json.clone());
                    let flipped_opt = if envelopes.is_empty() {
                        if let (Some(z_row), Some((src_tgt, src_z_row))) =
                            (cur_z_row, cache.turning_target_flip.get(&flip_key))
                        {
                            let dot = z_row[0] * src_z_row[0]
                                + z_row[1] * src_z_row[1]
                                + z_row[2] * src_z_row[2];
                            if dot < -1.0 + 1e-9 {
                                let z_sum = z_row[3] + src_z_row[3];
                                crate::section_target::try_flip_section_target(src_tgt, z_sum)
                            } else {
                                None
                            }
                        } else {
                            None
                        }
                    } else {
                        None
                    };
                    if let Some(tg) = flipped_opt {
                        cache.turning_target.insert(target_key.clone(), tg);
                    } else {
                        match _turning_target(&geometry, &milled, &envelopes) {
                            Ok(tg) => {
                                if envelopes.is_empty() {
                                    if let Some(z_row) = cur_z_row {
                                        cache
                                            .turning_target_flip
                                            .insert(flip_key, (tg.clone(), z_row));
                                    }
                                }
                                cache.turning_target.insert(target_key.clone(), tg);
                            }
                            Err(exc) => {
                                let fids = if exc.feature_ids.is_empty() {
                                    nonturning
                                        .iter()
                                        .filter_map(|f| {
                                            f.get("feature_id")
                                                .and_then(|v| v.as_str())
                                                .map(String::from)
                                        })
                                        .collect()
                                } else {
                                    exc.feature_ids
                                };
                                let vals_val = exc.values.map(Value::Object);
                                _block(
                                    result,
                                    "turning_geometry_unresolved",
                                    Some(&exc.message),
                                    &fids,
                                    exc.reason.as_deref(),
                                    vals_val.as_ref(),
                                    None,
                                )?;
                                if let Some(slot) = tolerance_out.as_deref_mut() {
                                    *slot = state;
                                }
                                if let Some((idx_slot, _, _)) = issue_geometry_out.as_mut() {
                                    **idx_slot = Some(owned_index);
                                }
                                return Ok(());
                            }
                        }
                    }
                }
                geometry = cache.turning_target[&target_key].clone();
            }
            let axial: Vec<JsonMap<String, Value>> = target_nonturning
                .iter()
                .filter(|f| {
                    f.get("handoff_reason")
                        .and_then(|v| v.as_str())
                        .is_some_and(|s| !s.is_empty())
                })
                .cloned()
                .collect();
            if !axial.is_empty() {
                match _fill_axial_handoffs(&geometry, &axial) {
                    Ok(g) => geometry = g,
                    Err(exc) => {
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
                            "turning_geometry_unresolved",
                            Some(exc.message()),
                            &fids,
                            None,
                            None,
                            None,
                        )?;
                        if let Some(slot) = tolerance_out.as_deref_mut() {
                            *slot = state;
                        }
                        if let Some((idx_slot, _, _)) = issue_geometry_out.as_mut() {
                            **idx_slot = Some(owned_index);
                        }
                        return Ok(());
                    }
                }
            }
        }
    }

    let mut target_volume = _solid_volume_mm3(&original_geometry);
    if !nonturning.is_empty() && target_volume.is_some() {
        let v_geom = _solid_volume_mm3(&geometry);
        let v_before = _solid_volume_mm3(&before_target);
        target_volume = match (target_volume, v_geom, v_before) {
            (Some(tv), Some(vg), Some(vb)) => Some(py_round(tv + vg - vb, 3)),
            _ => None,
        };
    }

    let mut rings: Vec<JsonMap<String, Value>> = Vec::new();
    let mut hole_changes: Vec<JsonMap<String, Value>> = Vec::new();
    let mut sockets: Vec<JsonMap<String, Value>> = Vec::new();
    let recognize_stage = (|| -> ScResult<_> {
        if !knurls.is_empty() {
            let kb = knurl_blank_geometry(&geometry, &knurls, None)?;
            geometry = match kb {
                KnurlBlankTarget::Solid(g) => g,
                KnurlBlankTarget::Section(st) => attach_section_target(Arc::new(st)),
            };
        }
        if let Some(ref sec) = opts.second {
            if !sec.part_changes.is_empty() {
                let flipped: Vec<JsonMap<String, Value>> = sec
                    .part_changes
                    .iter()
                    .map(|c| {
                        let mut cp = c.clone();
                        cp.insert("flip_length_mm".to_string(), Value::from(sec.length_mm));
                        cp
                    })
                    .collect();
                geometry =
                    cut_grooves(&geometry, &flipped).map_err(|e| ScError::ValueError(e.message))?;
            }
        }
        let (mut section, mut features, _points) = recognize_uploaded_part(&geometry)?;
        let ring_rows = tool_rows_arc(&machine)?;
        let mat_val_str = Value::String(material.clone());
        let mut found_rings = unreachable_rings(&features, &ring_rows, &mat_val_str);
        if !found_rings.is_empty() {
            let idx_tmp = GeometryIndex::__init__(&original_geometry);
            let links = idx_tmp.section_links(&section);
            let by_id: IndexMap<String, &JsonMap<String, Value>> = features
                .iter()
                .filter_map(|f| Some((f.get("feature_id")?.as_str()?.to_string(), f)))
                .collect();
            for change in &mut found_rings {
                let mut fset: BTreeSet<i64> = BTreeSet::new();
                if let Some(sfids) = change.get("source_feature_ids").and_then(|v| v.as_array()) {
                    for fid_v in sfids {
                        if let Some(fid) = fid_v.as_str() {
                            if let Some(feat) = by_id.get(fid) {
                                if let Some(edges) =
                                    feat.get("source_edges").and_then(|v| v.as_array())
                                {
                                    for e in edges {
                                        if let Some(ek) = e.as_str() {
                                            if let Some(fs) = links.get(ek) {
                                                for &face in fs {
                                                    fset.insert(face);
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                change.insert(
                    "face_ids".to_string(),
                    Value::Array(fset.into_iter().map(Value::from).collect()),
                );
                change.insert("edge_ids".to_string(), Value::Array(Vec::new()));
            }
            geometry =
                cut_grooves(&geometry, &found_rings).map_err(|e| ScError::ValueError(e.message))?;
            let next = recognize_uploaded_part(&geometry)?;
            section = next.0;
            features = next.1;
            for change in &mut found_rings {
                let z_to = val_f64(change.get("z_to_mm")).unwrap_or(f64::NAN);
                if let Some(groove) = features.iter().find(|f| {
                    f.get("kind").and_then(|v| v.as_str()) == Some("groove")
                        && f.get("side").and_then(|v| v.as_str()) == Some("od")
                        && (val_f64(f.get("z0_mm"))
                            .unwrap_or(f64::INFINITY)
                            .min(val_f64(f.get("z1_mm")).unwrap_or(f64::INFINITY))
                            - z_to)
                            .abs()
                            < 1e-5
                }) {
                    if let Some(fid) = groove.get("feature_id") {
                        change.insert("feature_id".to_string(), fid.clone());
                    }
                }
            }
            let fids: Vec<Value> = found_rings
                .iter()
                .filter_map(|c| c.get("feature_id").cloned())
                .collect();
            for r in &found_rings {
                push_json_array_item(result, "part_changes", Value::Object(r.clone()));
                push_json_array_item(result, "deviations", Value::Object(r.clone()));
            }
            let msg = warning_message("unreachable_stock_stays_applied").unwrap_or("");
            let w = result_issue(
                "unreachable_stock_stays_applied",
                "warning",
                msg,
                &fids,
                None,
                None,
                None,
            );
            push_json_array_item(result, "warnings", Value::Object(w));
            rings = found_rings;
        }

        if opts.second.is_none()
            && request
                .get("threads")
                .and_then(|v| v.as_array())
                .is_some_and(|a| !a.is_empty())
            && options.get("deeper_tap_drills").and_then(|v| v.as_bool()) == Some(true)
        {
            let (mut found_taps, _limits) = deeper_tap_drills(
                &request,
                &features,
                &geometry,
                &config,
                &machine,
                &Value::String(material.clone()),
                Some(&material_spec),
            )?;
            if !found_taps.is_empty() {
                let idx_orig = GeometryIndex::__init__(&original_geometry);
                super::_hole_change_faces(&idx_orig, &section, &features, &mut found_taps);
                geometry = cut_grooves(&geometry, &found_taps)
                    .map_err(|e| ScError::ValueError(e.message))?;
                let next = recognize_uploaded_part(&geometry)?;
                section = next.0;
                features = next.1;
                let fids: Vec<Value> = found_taps
                    .iter()
                    .filter_map(|c| c.get("feature_id").cloned())
                    .collect();
                for t in &found_taps {
                    push_json_array_item(result, "part_changes", Value::Object(t.clone()));
                    push_json_array_item(result, "deviations", Value::Object(t.clone()));
                }
                let msg = warning_message("tap_drill_depth_applied").unwrap_or("");
                let w = result_issue(
                    "tap_drill_depth_applied",
                    "warning",
                    msg,
                    &fids,
                    None,
                    None,
                    None,
                );
                push_json_array_item(result, "warnings", Value::Object(w));
                hole_changes = found_taps;
            }
        }
        if options.get("drill_point_bottoms").and_then(|v| v.as_bool()) == Some(true) {
            // drill_point_bottom_v1 (PT-008117): a blind drilled hole whose flat bottom no tool makes keeps the point of
            // a drill of its diameter below the drawn bottom, one part change to accept (D2O milling: drill_point).
            let mut point_changes = crate::drill_point_bottom::drill_point_bottoms(
                &features, &geometry, &config, &machine, &material,
            )?;
            if !point_changes.is_empty() {
                let idx_orig = GeometryIndex::__init__(&original_geometry);
                super::_hole_change_faces(&idx_orig, &section, &features, &mut point_changes);
                geometry = cut_grooves(&geometry, &point_changes)
                    .map_err(|e| ScError::ValueError(e.message))?;
                let next = recognize_uploaded_part(&geometry)?;
                section = next.0;
                features = next.1;
                let fids: Vec<Value> = point_changes
                    .iter()
                    .filter_map(|c| c.get("feature_id").cloned())
                    .collect();
                for c in &point_changes {
                    push_json_array_item(result, "part_changes", Value::Object(c.clone()));
                    push_json_array_item(result, "deviations", Value::Object(c.clone()));
                }
                let msg = warning_message("drill_point_bottom_applied").unwrap_or("");
                let w = result_issue(
                    "drill_point_bottom_applied",
                    "warning",
                    msg,
                    &fids,
                    None,
                    None,
                    None,
                );
                push_json_array_item(result, "warnings", Value::Object(w));
                hole_changes.extend(point_changes);
            }
        }

        let socket_hole = if let Some(ref sec) = opts.second {
            val_f64(sec.stock.get("inner_radius_mm"))
        } else {
            socket_hole_radius(&features)
        };
        let mut found_sockets = if let Some(sh) = socket_hole.filter(|&r| r != 0.0) {
            socket_standard_depth(&features, &tool_rows_arc(&machine)?, Some(sh))?
        } else {
            Vec::new()
        };
        if !found_sockets.is_empty() {
            let idx_tmp = GeometryIndex::__init__(&original_geometry);
            let links = idx_tmp.section_links(&section);
            let by_id: IndexMap<String, &JsonMap<String, Value>> = features
                .iter()
                .filter_map(|f| Some((f.get("feature_id")?.as_str()?.to_string(), f)))
                .collect();
            for change in &mut found_sockets {
                let mut fset: BTreeSet<i64> = BTreeSet::new();
                for key in ["feature_id", "mouth_feature_id"] {
                    if let Some(fid) = change.get(key).and_then(|v| v.as_str()) {
                        if let Some(feat) = by_id.get(fid) {
                            if let Some(edges) = feat.get("source_edges").and_then(|v| v.as_array())
                            {
                                for e in edges {
                                    if let Some(ek) = e.as_str() {
                                        if let Some(fs) = links.get(ek) {
                                            for &face in fs {
                                                fset.insert(face);
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                change.insert(
                    "face_ids".to_string(),
                    Value::Array(fset.into_iter().map(Value::from).collect()),
                );
                change.insert("edge_ids".to_string(), Value::Array(Vec::new()));
            }
            geometry = cut_grooves(&geometry, &found_sockets)?;
            let next = recognize_uploaded_part(&geometry)?;
            section = next.0;
            features = next.1;
            for change in &mut found_sockets {
                let z_to = val_f64(change.get("z_to_mm")).unwrap_or(f64::NAN);
                if let Some(taper) = features.iter().find(|f| {
                    f.get("side").and_then(|v| v.as_str()) == Some("id")
                        && f.get("kind").and_then(|v| v.as_str()) == Some("taper")
                        && points_zr_of(f).iter().any(|p| (p.0 - z_to).abs() < 1e-5)
                }) {
                    if let Some(fid) = taper.get("feature_id") {
                        change.insert("feature_id".to_string(), fid.clone());
                    }
                }
                if change.get("mouth_feature_id").is_some_and(|v| !v.is_null()) {
                    let mz = val_f64(change.get("mouth_z_to_mm")).unwrap_or(f64::NAN);
                    let mouth_fid = features
                        .iter()
                        .find(|f| {
                            f.get("side").and_then(|v| v.as_str()) == Some("id")
                                && f.get("kind").and_then(|v| v.as_str()) == Some("taper")
                                && points_zr_of(f).iter().any(|p| (p.0 - mz).abs() < 1e-5)
                        })
                        .and_then(|m| m.get("feature_id").cloned())
                        .or_else(|| change.get("feature_id").cloned())
                        .unwrap_or(Value::Null);
                    change.insert("mouth_feature_id".to_string(), mouth_fid);
                }
            }
            let fids: Vec<Value> = found_sockets
                .iter()
                .filter_map(|c| c.get("feature_id").cloned())
                .collect();
            for s in &found_sockets {
                push_json_array_item(result, "part_changes", Value::Object(s.clone()));
                push_json_array_item(result, "deviations", Value::Object(s.clone()));
            }
            let msg = warning_message("socket_standard_depth_applied").unwrap_or("");
            let w = result_issue(
                "socket_standard_depth_applied",
                "warning",
                msg,
                &fids,
                None,
                None,
                None,
            );
            push_json_array_item(result, "warnings", Value::Object(w));
            sockets = found_sockets;
        }
        Ok((section, features))
    })();
    let (mut section, mut features) = match recognize_stage {
        Ok(pair) => pair,
        Err(exc) => {
            _block(
                result,
                "turning_geometry_unresolved",
                Some(exc.message()),
                &[],
                None,
                None,
                None,
            )?;
            if let Some(slot) = tolerance_out.as_deref_mut() {
                *slot = state;
            }
            if let Some((idx_slot, _, _)) = issue_geometry_out.as_mut() {
                **idx_slot = Some(owned_index);
            }
            return Ok(());
        }
    };

    let mut split: Option<SplitState> = None;
    let mut work: Option<super::SecondSetupWork> = None;
    let mut second_centres: Vec<JsonMap<String, Value>> = Vec::new();
    let mut tolerances_mapped = false;

    if opts.second.is_none() {
        let mut zones = ss::back_zones(&features);
        if zones.is_empty() {
            // Python passes the request material dict for non_ferrous, else the material name (v1_engine.py:4824).
            let mat_val = if material == "non_ferrous" {
                material_spec.clone()
            } else {
                Value::String(material.to_string())
            };
            let gen_tol = options.get("general_tolerance").and_then(|v| v.as_str());
            if let Some(sz) = socket_back_zone(
                &features,
                &config,
                &machine,
                &mat_val,
                &tolerance_grade,
                gen_tol,
            )? {
                zones.push(sz);
            } else if let Some(dz) = deep_through_bore_back_zone(
                &features,
                &config,
                &machine,
                &mat_val,
                &tolerance_grade,
            )? {
                zones.push(dz);
            }
        }
        let outside = ss::outside_zones(&features, &modeled_qualified, Some(&request));
        let cut_material = if material == "non_ferrous" {
            material_spec.clone()
        } else {
            Value::String(material.clone())
        };
        let mat_family = material_spec
            .as_object()
            .and_then(|m| m.get("family"))
            .and_then(|v| v.as_str());
        let through_cnt = zones
            .iter()
            .filter(|z| z.get("kind").and_then(|v| v.as_str()) == Some("through"))
            .count();
        let cut_outcome = _cut_blank_decision(
            &features,
            &request,
            &machine,
            &config,
            result,
            side,
            &cut_material,
            mat_family,
            hex_geometry.as_ref(),
            &zones,
            knurls.is_empty() && outside.len() <= 1 && through_cnt <= 1,
        )?;
        let mut all_zones = zones.clone();
        all_zones.extend(outside.iter().cloned());
        let mut late: BTreeSet<String> = _setup2_threads(&modeled_qualified, &all_zones, None)
            .into_iter()
            .collect();
        request = _without_threads(&request, &modeled_qualified, &late);

        let has_split_trigger = matches!(cut_outcome, CutBlankOutcome::Decision(_))
            || !zones.is_empty()
            || !outside.is_empty();
        let face_rows = if has_split_trigger {
            let idx_tmp = GeometryIndex::__init__(&original_geometry);
            idx_tmp.feature_faces(&section, &features)
        } else {
            Vec::new()
        };

        match cut_outcome {
            CutBlankOutcome::Blocked => {
                owned_index.sections.push((section, features.clone()));
                prepend_feature_rows(result, &features);
                if let Some(slot) = tolerance_out.as_deref_mut() {
                    *slot = state;
                }
                if let Some((idx_slot, _, _)) = issue_geometry_out.as_mut() {
                    **idx_slot = Some(owned_index);
                }
                return Ok(());
            }
            CutBlankOutcome::Decision(cut_dec) => {
                if outside.len() > 1 {
                    let fids: Vec<String> = outside[0]
                        .get("feature_ids")
                        .and_then(|v| v.as_array())
                        .map(|a| {
                            a.iter()
                                .filter_map(|x| x.as_str().map(String::from))
                                .collect()
                        })
                        .unwrap_or_default();
                    _block(
                        result,
                        "second_setup_required",
                        Some("The engine plans a cut slice only with one back-end outside zone."),
                        &fids,
                        Some("sawn_slice_unsupported"),
                        None,
                        None,
                    )?;
                    owned_index.sections.push((section, features.clone()));
                    prepend_feature_rows(result, &features);
                    if let Some(slot) = tolerance_out.as_deref_mut() {
                        *slot = state;
                    }
                    if let Some((idx_slot, _, _)) = issue_geometry_out.as_mut() {
                        **idx_slot = Some(owned_index);
                    }
                    return Ok(());
                }
                if let Some(ref mut st) = state {
                    let mut idx_tmp = GeometryIndex::__init__(&original_geometry);
                    let links = idx_tmp
                        .add_section(&section, &features)
                        .unwrap_or_else(|| idx_tmp.section_links(&section));
                    owned_index
                        .sections
                        .push((section.clone(), features.clone()));
                    _map_tolerances(st, &features, &links, &source_geometry, &nonturning);
                    tolerances_mapped = true;
                }
                let sp_opt = _sawn_split(
                    &geometry,
                    &features,
                    &cut_dec,
                    &request,
                    result,
                    &knurls,
                    &zones,
                    outside.first(),
                    _spindle_max_rpm(&machine)?,
                )?;
                let Some(mut sp) = sp_opt else {
                    owned_index.sections.push((section, features.clone()));
                    prepend_feature_rows(result, &features);
                    if let Some(slot) = tolerance_out.as_deref_mut() {
                        *slot = state;
                    }
                    if let Some((idx_slot, _, _)) = issue_geometry_out.as_mut() {
                        **idx_slot = Some(owned_index);
                    }
                    return Ok(());
                };
                let jaw: BTreeSet<String> =
                    _setup2_threads(&modeled_qualified, &[], sp.layout.as_ref())
                        .into_iter()
                        .collect();
                request = _without_threads(&request, &modeled_qualified, &jaw);
                late.extend(jaw);
                sp.found = Some(found.clone());
                sp.holes = nonturning.clone();
                sp.setup2_threads = late;
                sp.reverse = reverse;
                sp.face_rows = face_rows;
                sp.final_geometry = Some(geometry.clone());
                geometry = sp.geometry.clone();
                section = sp.section.clone();
                features = sp.features.clone();
                split = Some(sp);
            }
            CutBlankOutcome::BarPartOff => {
                if !zones.is_empty() || !outside.is_empty() {
                    if let Some(ref mut st) = state {
                        let mut idx_tmp = GeometryIndex::__init__(&original_geometry);
                        let links = idx_tmp
                            .add_section(&section, &features)
                            .unwrap_or_else(|| idx_tmp.section_links(&section));
                        owned_index
                            .sections
                            .push((section.clone(), features.clone()));
                        _map_tolerances(st, &features, &links, &source_geometry, &nonturning);
                        tolerances_mapped = true;
                    }
                    let sp_opt = _second_setup_split(
                        &geometry,
                        &section,
                        &features,
                        &all_zones,
                        &request,
                        result,
                        hex_geometry.as_ref(),
                        &knurls,
                        _spindle_max_rpm(&machine)?,
                    )?;
                    let Some(mut sp) = sp_opt else {
                        owned_index.sections.push((section, features.clone()));
                        prepend_feature_rows(result, &features);
                        if let Some(slot) = tolerance_out.as_deref_mut() {
                            *slot = state;
                        }
                        if let Some((idx_slot, _, _)) = issue_geometry_out.as_mut() {
                            **idx_slot = Some(owned_index);
                        }
                        return Ok(());
                    };
                    sp.found = Some(found.clone());
                    sp.holes = nonturning.clone();
                    sp.setup2_threads = late;
                    sp.reverse = reverse;
                    sp.face_rows = face_rows;
                    sp.final_geometry = Some(geometry.clone());
                    geometry = sp.geometry.clone();
                    section = sp.section.clone();
                    features = sp.features.clone();
                    split = Some(sp);
                }
            }
        }
    } else {
        let sec = opts.second.as_mut().unwrap();
        let res = _second_setup_centres(&geometry, &section, &features, &request, &machine)
            .and_then(|(g, s, f, centres)| {
                let w = _second_setup_work(
                    &g,
                    &f,
                    sec,
                    second_centre_hole,
                    second_reliefs,
                    second_corner_residuals,
                )?;
                Ok((g, s, f, centres, w))
            });
        match res {
            Ok((g, s, f, centres, w)) => {
                geometry = g;
                section = s;
                features = f;
                second_centres = centres;
                sec.features = w
                    .features
                    .iter()
                    .filter_map(|feat| {
                        Some((feat.get("feature_id")?.as_str()?.to_string(), feat.clone()))
                    })
                    .collect();
                work = Some(w);
            }
            Err(exc) => {
                _block(
                    result,
                    "turning_geometry_unresolved",
                    Some(&format!(
                        "The second setup target failed: {}",
                        exc.message()
                    )),
                    &[],
                    Some("second_setup_target_failed"),
                    None,
                    None,
                )?;
                if let Some(slot) = tolerance_out.as_deref_mut() {
                    *slot = state;
                }
                if let Some((idx_slot, _, _)) = issue_geometry_out.as_mut() {
                    **idx_slot = Some(owned_index);
                }
                return Ok(());
            }
        }
    }

    if let Some(ref mut sp) = split {
        if !hole_changes.is_empty() {
            sp.part_changes.extend(hole_changes.iter().cloned());
        }
        if !rings.is_empty() {
            sp.part_changes.extend(rings.iter().cloned());
        }
        if !sockets.is_empty() {
            sp.part_changes.extend(sockets.iter().cloned());
        }
    }

    let mut tail = if opts.second.is_some() {
        let mut m = JsonMap::new();
        m.insert("use".to_string(), Value::Bool(false));
        m
    } else {
        match _tailstock_decision(
            &features,
            &request,
            &machine,
            &config,
            result,
            hex_geometry.as_ref(),
            jaw_clearance,
        )? {
            Some(t) => t,
            None => {
                owned_index.sections.push((section, features.clone()));
                prepend_feature_rows(result, &features);
                if let Some(slot) = tolerance_out.as_deref_mut() {
                    *slot = state;
                }
                if let Some((idx_slot, _, _)) = issue_geometry_out.as_mut() {
                    **idx_slot = Some(owned_index);
                }
                return Ok(());
            }
        }
    };

    let existing_result_feats: Vec<JsonMap<String, Value>> = result
        .get("features")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let mut cand_input: Vec<JsonMap<String, Value>> = features.iter().map(_feature_row).collect();
    cand_input.extend(existing_result_feats);
    let thread_candidates =
        _thread_candidates(&cand_input, &BTreeSet::new(), Some(&features), &nonturning)?;

    let mut targets = None;
    let tail_use = tail.get("use").and_then(|v| v.as_bool()).unwrap_or(false);
    if tail_use {
        match _tailstock_targets(&geometry, &features, &mut tail, &machine, result) {
            Ok(t) => targets = t,
            Err(TailstockTargetError::CentreDrillMissing(exc)) => {
                let vals = serde_json::json!({"pilot_diameter_mm": exc.pilot});
                _block(
                    result,
                    "tool_missing_for_feature",
                    Some(&format!(
                        "The centre hole at the free end needs a DIN 333 A{} centre drill.",
                        fmt_g(exc.pilot)
                    )),
                    &[],
                    Some("centre_drill_unavailable"),
                    Some(&vals),
                    Some("center_drill"),
                )?;
                if let Some(slot) = tolerance_out.as_deref_mut() {
                    *slot = state;
                }
                if let Some((idx_slot, _, _)) = issue_geometry_out.as_mut() {
                    **idx_slot = Some(owned_index);
                }
                return Ok(());
            }
            Err(TailstockTargetError::Error(exc)) => {
                _block(
                    result,
                    "turning_geometry_unresolved",
                    // Python: "..." + str(exc), the message without the class name.
                    Some(&format!(
                        "The tailstock centre hole target failed: {}",
                        exc.message()
                    )),
                    &[],
                    None,
                    None,
                    None,
                )?;
                if let Some(slot) = tolerance_out.as_deref_mut() {
                    *slot = state;
                }
                if let Some((idx_slot, _, _)) = issue_geometry_out.as_mut() {
                    **idx_slot = Some(owned_index);
                }
                return Ok(());
            }
        }
    }

    let mut planning_geometry: Option<StepGeometry> = None;
    if let Some(ref t) = targets {
        if let (Some(g), Some(s), Some(f)) = (&t.geometry, &t.section, &t.features) {
            geometry = g.clone();
            section = s.clone();
            features = f.clone();
        } else {
            planning_geometry = t.planning_geometry.clone();
        }
    }
    if let Some(ref mut sp) = split {
        if tail_use
            && tail.get("choice").and_then(|v| v.as_str()) == Some("keep")
            && tail.get("modelled").and_then(|v| v.as_bool()) != Some(true)
            && tail.get("in_bore").is_none_or(|v| v.is_null())
        {
            if let (Some(hrow), Some(fz)) = (
                tail.get("hole_row").and_then(|v| v.as_object()),
                val_f64(tail.get("front_z_mm")),
            ) {
                sp.centre_hole = Some(ts::_drill_points(hrow, fz)?);
                sp.setup1_target = Some((geometry.clone(), section.clone()));
            }
        }
    }

    let setup2_items: Vec<JsonMap<String, Value>> = if let Some(ref sp) = split {
        modeled_qualified
            .iter()
            .filter(|q| {
                q.get("feature_id")
                    .and_then(|v| v.as_str())
                    .is_some_and(|fid| sp.setup2_threads.contains(fid))
            })
            .map(|q| {
                let mut m = JsonMap::new();
                m.insert(
                    "designation".to_string(),
                    q.get("spec")
                        .and_then(|v| v.as_object())
                        .and_then(|s| s.get("designation"))
                        .cloned()
                        .unwrap_or(Value::Null),
                );
                m.insert(
                    "side".to_string(),
                    q.get("side").cloned().unwrap_or(Value::Null),
                );
                m.insert(
                    "hand".to_string(),
                    q.get("hand")
                        .cloned()
                        .unwrap_or_else(|| Value::String("right".to_string())),
                );
                m.insert(
                    "z_from_mm".to_string(),
                    q.get("z_from_mm").cloned().unwrap_or(Value::Null),
                );
                m.insert(
                    "z_to_mm".to_string(),
                    q.get("z_to_mm").cloned().unwrap_or(Value::Null),
                );
                m.insert("confirmed".to_string(), Value::Bool(true));
                m
            })
            .collect()
    } else {
        Vec::new()
    };

    let mut feature_id_map_local: Option<IndexMap<String, String>> = None;
    let mut part_grooves: Vec<JsonMap<String, Value>> = if opts.second.is_none() {
        let idx_tmp = GeometryIndex::__init__(&original_geometry);
        let Some((g, s, f, req, pgs)) = _part_grooves(
            &geometry,
            &section,
            &features,
            &request,
            &corner_choices,
            &machine,
            &material,
            result,
            Some(&idx_tmp),
            &mut feature_id_map_local,
            &setup2_items,
            split.as_ref(),
        )?
        else {
            if let Some(slot) = tolerance_out.as_deref_mut() {
                *slot = state;
            }
            if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                **idx_slot = Some(owned_index);
                **fid_slot = feature_id_map_local;
            }
            return Ok(());
        };
        geometry = g;
        section = s;
        features = f;
        request = req;
        pgs
    } else {
        if !opts.second.as_ref().unwrap().modeled_threads.is_empty() {
            let req_threads = request
                .get("threads")
                .and_then(|v| v.as_array())
                .cloned()
                .unwrap_or_default();
            let fitted = fit_runout_grooves(&req_threads, &features);
            request.insert("threads".to_string(), Value::Array(fitted));
        }
        Vec::new()
    };

    if !second_centres.is_empty() {
        part_grooves = second_centres;
    }
    if !part_grooves.is_empty() && planning_geometry.is_some() {
        _block(
            result,
            "turning_geometry_unresolved",
            Some("A groove change with the centre hole option remove is not supported. Use keep."),
            &[],
            Some("tailstock_remove_part_groove"),
            None,
            None,
        )?;
        if let Some(slot) = tolerance_out.as_deref_mut() {
            *slot = state;
        }
        if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
            **idx_slot = Some(owned_index);
            **fid_slot = feature_id_map_local;
        }
        return Ok(());
    }
    if !part_grooves.is_empty() {
        if let Some(ref mut sp) = split {
            let grooved: Vec<JsonMap<String, Value>> = part_grooves
                .iter()
                .filter(|g| g.get("kind").and_then(|v| v.as_str()) != Some(CENTRE_KIND))
                .cloned()
                .collect();
            if !grooved.is_empty() && sp.final_geometry.is_none() {
                _block(
                    result,
                    "turning_geometry_unresolved",
                    Some("A groove change on a part with a second setup is not supported."),
                    &[],
                    Some("second_setup_part_groove"),
                    None,
                    None,
                )?;
                if let Some(slot) = tolerance_out.as_deref_mut() {
                    *slot = state;
                }
                if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                    **idx_slot = Some(owned_index);
                    **fid_slot = feature_id_map_local;
                }
                return Ok(());
            }
            sp.geometry = geometry.clone();
            sp.section = section.clone();
            sp.features = features.clone();
            if sp.setup1_target.is_some() {
                sp.setup1_target = Some((geometry.clone(), section.clone()));
            }
            sp.part_changes.extend(part_grooves.iter().cloned());
            if !grooved.is_empty() {
                let fg = sp.final_geometry.as_ref().unwrap();
                let made = match cut_grooves(fg, &grooved)
                    .map_err(|e| ScError::ValueError(e.message))
                    .and_then(|cg| recognize_uploaded_part(&cg).map(|(_, f, _)| f))
                {
                    Ok(m) => m,
                    Err(exc) => {
                        _block(
                            result,
                            "turning_geometry_unresolved",
                            Some(&format!(
                                "The groove change of the finished part failed: {}",
                                exc.message()
                            )),
                            &[],
                            Some("second_setup_part_groove"),
                            None,
                            None,
                        )?;
                        if let Some(slot) = tolerance_out.as_deref_mut() {
                            *slot = state;
                        }
                        if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                            **idx_slot = Some(owned_index);
                            **fid_slot = feature_id_map_local;
                        }
                        return Ok(());
                    }
                };
                let ids = kept_feature_ids(&sp.final_features, &made)?;
                sp.final_features = made
                    .into_iter()
                    .map(|mut f| {
                        if let Some(fid) = f
                            .get("feature_id")
                            .and_then(|v| v.as_str())
                            .map(String::from)
                        {
                            if let Some(mapped) = ids.get(&fid) {
                                f.insert("feature_id".to_string(), Value::String(mapped.clone()));
                            }
                        }
                        f
                    })
                    .collect();
            }
            let centres: Vec<JsonMap<String, Value>> = part_grooves
                .iter()
                .filter(|g| g.get("kind").and_then(|v| v.as_str()) == Some(CENTRE_KIND))
                .cloned()
                .collect();
            if !centres.is_empty() {
                sp.final_features =
                    changed_final_features(&sp.final_features, &features, &centres)?;
            }
            if !grooved.is_empty() {
                sp.final_features = _setup1_final_ids(&sp.final_features, &features);
            }
        }
    }

    let links_map = {
        let mut idx_tmp = GeometryIndex::__init__(&original_geometry);
        let l = idx_tmp
            .add_section(&section, &features)
            .unwrap_or_else(|| idx_tmp.section_links(&section));
        if !modeled_qualified.is_empty() {
            if let Some(reliefs) = result
                .get("modeled_geometry")
                .and_then(|v| v.as_object())
                .and_then(|m| m.get("reliefs"))
                .and_then(|v| v.as_array())
            {
                for r_val in reliefs {
                    let Some(relief) = r_val.as_object() else {
                        continue;
                    };
                    let r_side = relief.get("side").and_then(|v| v.as_str());
                    let r_faces: BTreeSet<i64> = i64_list_from_value(relief.get("source_face_ids"))
                        .into_iter()
                        .collect();
                    let cands: Vec<&JsonMap<String, Value>> = features
                        .iter()
                        .filter(|f| {
                            if f.get("kind").and_then(|v| v.as_str()) != Some("groove")
                                || f.get("side").and_then(|v| v.as_str()) != r_side
                            {
                                return false;
                            }
                            let ff: BTreeSet<i64> = idx_tmp
                                .faces_of(f.get("feature_id").and_then(|v| v.as_str()))
                                .into_iter()
                                .collect();
                            r_faces.is_subset(&ff)
                        })
                        .collect();
                    if cands.len() == 1 {
                        if let (Some(rfid), Some(cfid)) = (
                            relief.get("feature_id").and_then(|v| v.as_str()),
                            cands[0].get("feature_id").and_then(|v| v.as_str()),
                        ) {
                            modeled_relief_aliases.insert(rfid.to_string(), cfid.to_string());
                        }
                    }
                }
            }
        }
        l
    };
    owned_index
        .sections
        .push((section.clone(), features.clone()));

    let profile_features = features.clone();
    prepend_feature_rows(result, &features);
    result.insert(
        "thread_candidates".to_string(),
        Value::Array(thread_candidates.into_iter().map(Value::Object).collect()),
    );

    let mut hole_preferences: Option<JsonMap<String, Value>> = None;
    if let Some(ref mut st) = state {
        if !tolerances_mapped {
            _map_tolerances(st, &features, &links_map, &source_geometry, &nonturning);
        }
        let mut hp = JsonMap::new();
        hp.insert(
            "precision_bores".to_string(),
            Value::Array(
                st.precision_bores()
                    .into_iter()
                    .map(Value::String)
                    .collect(),
            ),
        );
        hp.insert(
            "owned_tool_ids".to_string(),
            Value::Array(
                _owned_tool_ids(&machine, &request)?
                    .into_iter()
                    .map(Value::String)
                    .collect(),
            ),
        );
        let mut sl = JsonMap::new();
        for (k, v) in st.diameter_limits() {
            sl.insert(k, serde_json::json!([v[0], v[1]]));
        }
        hp.insert("size_limits".to_string(), Value::Object(sl));
        hole_preferences = Some(hp);
    }

    let req_threads_arr = request
        .get("threads")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    let (mut threads, thread_blockers) = resolve_threads(&req_threads_arr, &features);
    if !thread_blockers.is_empty() {
        _planning_blockers(result, &thread_blockers, side)?;
        if let Some(slot) = tolerance_out.as_deref_mut() {
            *slot = state;
        }
        if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
            **idx_slot = Some(owned_index);
            **fid_slot = feature_id_map_local;
        }
        return Ok(());
    }
    if !threads.is_empty() {
        if let Some(Value::Object(ver)) = result.get_mut("verification") {
            ver.insert(
                "thread_geometry".to_string(),
                Value::String("revolved_profile_approximation".to_string()),
            );
            ver.insert("thread_form_checked".to_string(), Value::Bool(false));
            ver.insert(
                "thread_zones".to_string(),
                Value::Array(threads.iter().cloned().map(Value::Object).collect()),
            );
        }
    }

    let missing_travel = ["x_travel_mm", "z_travel_mm"].iter().any(|k| {
        config
            .get("machine")
            .and_then(|v| v.as_object())
            .and_then(|m| m.get(*k))
            .and_then(|v| v.as_object())
            .and_then(|d| d.get("value"))
            .is_none_or(|v| v.is_null())
    });
    if missing_travel {
        _block(
            result,
            "verification_unresolved",
            Some("Machine X/Z travel limits are unavailable."),
            &[],
            None,
            None,
            None,
        )?;
        if let Some(slot) = tolerance_out.as_deref_mut() {
            *slot = state;
        }
        if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
            **idx_slot = Some(owned_index);
            **fid_slot = feature_id_map_local;
        }
        return Ok(());
    }

    let mut unplanned_ids: BTreeSet<String> = BTreeSet::new();
    if planning_geometry.is_some() {
        if let Some(ref t) = targets {
            features = t.aligned.iter().chain(t.missing.iter()).cloned().collect();
            unplanned_ids = t
                .missing
                .iter()
                .filter_map(|f| {
                    f.get("feature_id")
                        .and_then(|v| v.as_str())
                        .map(String::from)
                })
                .collect();
        }
    }

    let stock = if let Some(ref w) = work {
        planning_geometry = Some(w.planning_geometry.clone());
        features = w.features.clone();
        geometry = w.target.clone();
        unplanned_ids = features
            .iter()
            .filter_map(|f| {
                f.get("feature_id")
                    .and_then(|v| v.as_str())
                    .map(String::from)
            })
            .filter(|fid| !w.planned_ids.contains(fid))
            .collect();
        let sec = opts.second.as_ref().unwrap();
        result.insert("stock".to_string(), Value::Object(sec.stock_row.clone()));
        sec.stock.clone()
    } else {
        let sawn = split.as_ref().is_some_and(|sp| sp.kind == sb::SAWN_SLICE);
        let sel_feats = if sawn {
            &split.as_ref().unwrap().final_features
        } else {
            &features
        };
        let Some(mut st) = _select_stock(
            sel_feats,
            &request,
            &machine,
            &config,
            result,
            hex_geometry.as_ref(),
            if sawn { 0.0 } else { jaw_clearance },
        )?
        else {
            if let Some(slot) = tolerance_out.as_deref_mut() {
                *slot = state;
            }
            if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                **idx_slot = Some(owned_index);
                **fid_slot = feature_id_map_local;
            }
            return Ok(());
        };
        let routes = side.stock_routes.take();
        if let Some(Value::Object(rs)) = result.get_mut("stock") {
            rs.insert(
                "blank".to_string(),
                Value::String("bar_part_off".to_string()),
            );
        }
        if sawn {
            st = _apply_cut_blank(&st, split.as_ref().unwrap(), result)?;
        }
        if let Some(rts) = routes {
            if let Some(Value::Object(rs)) = result.get_mut("stock") {
                rs.insert(
                    "routes".to_string(),
                    Value::Array(rts.into_iter().map(Value::Object).collect()),
                );
            }
        }
        st
    };

    if planning_geometry.is_some() && tail_use {
        if let Some(allow) = tail.get("allowance_mm").cloned() {
            if let Some(Value::Object(rs)) = result.get_mut("stock") {
                rs.insert("centre_hole_allowance_mm".to_string(), allow);
            }
        }
    }

    report(&mut progress, "plan", 35.0)?;
    let mut inherited_ids = inherited_profile_ids(&features, hex_geometry.as_ref());
    if let Some(ref lay) = split.as_ref().and_then(|s| s.layout.as_ref()) {
        for fid in sb::stock_surface_ids(&features, lay) {
            inherited_ids.insert(fid);
        }
    }
    let mut planning_features: Vec<JsonMap<String, Value>> = features
        .iter()
        .filter(|f| {
            f.get("feature_id")
                .and_then(|v| v.as_str())
                .is_none_or(|fid| !inherited_ids.contains(fid) && !unplanned_ids.contains(fid))
        })
        .cloned()
        .collect();
    let plan_material = if material == "non_ferrous" {
        material_spec.clone()
    } else {
        Value::String(material.clone())
    };
    let ra_um = val_f64(options.get("ra_um")).unwrap_or(3.2);
    let plan_opts = PlanUploadedOptions {
        tolerance_grade: tolerance_grade.clone(),
        cutting_material: Some(material_spec.clone()),
        ra_um,
        options: Some(options.clone()),
        tapping_threads: threads.clone(),
        hole_preferences: hole_preferences.clone(),
        front_face_first: tail_use,
        parting: opts.second.is_none(),
    };
    let mut planned = plan_uploaded_turning(
        &mut planning_features,
        &config,
        &plan_material,
        &stock,
        Some(&machine),
        &plan_opts,
    )?;
    // Copy groove width metadata written by plan_uploaded_turning back into `features`.
    let pf_by_id: IndexMap<String, &JsonMap<String, Value>> = planning_features
        .iter()
        .filter_map(|f| Some((f.get("feature_id")?.as_str()?.to_string(), f)))
        .collect();
    for feat in &mut features {
        if let Some(fid) = feat
            .get("feature_id")
            .and_then(|v| v.as_str())
            .map(String::from)
        {
            if let Some(pf) = pf_by_id.get(&fid) {
                for key in ["width_mm", "width_tolerance_mm", "width_tolerance_source"] {
                    if let Some(v) = pf.get(key) {
                        feat.insert(key.to_string(), v.clone());
                    }
                }
            }
        }
    }
    if let Some(warns) = planned.get("warnings").and_then(|v| v.as_array()) {
        for w in warns {
            push_json_array_item(result, "warnings", w.clone());
        }
    }
    if work.is_some() {
        inherited_ids.extend(unplanned_ids.iter().cloned());
    }

    if planning_geometry.is_some() {
        let fills: Option<Vec<Vec<(f64, f64)>>> = if work.is_some() {
            opts.second
                .as_ref()
                .filter(|s| s.sawn_layout.is_some())
                .map(|s| {
                    s.planning_fill
                        .iter()
                        .map(|fill| ss::flip_points(fill, s.length_mm))
                        .collect()
                })
        } else {
            None
        };
        let fill_item = |item: &JsonMap<String, Value>| -> bool {
            let in_extra = ts::in_extra_stock(item);
            if !in_extra {
                return false;
            }
            let Some(ref fls) = fills else {
                return true;
            };
            match _corner_point(item) {
                None => true,
                Some(pt) => sb::on_fill(pt, fls),
            }
        };
        for key in ["deviations", "corner_specs"] {
            if let Some(Value::Array(arr)) = planned.get_mut(key) {
                arr.retain(|v| v.as_object().is_none_or(|o| !fill_item(o)));
            }
        }
    }
    if opts.second.is_none() {
        if let Some(ref lay) = split.as_ref().and_then(|s| s.layout.as_ref()) {
            if let Some(Value::Array(devs)) = planned.get_mut("deviations") {
                devs.retain(|d| d.as_object().is_none_or(|o| !sb::jaw_deviation(o, lay)));
            }
        }
    }

    for feature in &features {
        if feature.get("kind").and_then(|v| v.as_str()) == Some("groove") {
            let fid = feature
                .get("feature_id")
                .and_then(|v| v.as_str())
                .unwrap_or("");
            if unplanned_ids.contains(fid) {
                continue;
            }
            if let Some(Value::Array(rfeats)) = result.get_mut("features") {
                if let Some(Value::Object(row)) = rfeats.iter_mut().find(|r| {
                    r.as_object()
                        .and_then(|o| o.get("feature_id"))
                        .and_then(|v| v.as_str())
                        == Some(fid)
                }) {
                    for key in ["width_mm", "width_tolerance_mm", "width_tolerance_source"] {
                        if let Some(v) = feature.get(key) {
                            row.insert(key.to_string(), v.clone());
                        }
                    }
                }
            }
        }
    }

    if planned.get("ok").and_then(|v| v.as_bool()) != Some(true) {
        let blk_list: Vec<JsonMap<String, Value>> = planned
            .get("blockers")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
            .unwrap_or_default();
        _planning_blockers(result, &blk_list, side)?;
        let second_setup_blk = blk_list
            .iter()
            .any(|b| b.get("code").and_then(|v| v.as_str()) == Some("second_setup_required"));
        let pool = machine.get("tool_pool").and_then(|v| v.as_object());
        let not_avail: BTreeSet<String> = pool
            .and_then(|p| p.get("not_available"))
            .and_then(|v| v.as_array())
            .map(|a| {
                a.iter()
                    .filter_map(|x| x.as_str().map(String::from))
                    .collect()
            })
            .unwrap_or_default();
        let planned_ops: Vec<JsonMap<String, Value>> = planned
            .get("operations")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
            .unwrap_or_default();
        if let Some(selected_arr) = planned.get("selected_tools").and_then(|v| v.as_array()) {
            for sel_v in selected_arr {
                let Some(selected) = sel_v.as_object() else {
                    continue;
                };
                let Some(aid) = selected.get("assembly_id").and_then(|v| v.as_str()) else {
                    continue;
                };
                let missing = pool.is_some() && not_avail.contains(aid);
                // py: `selected.get('procurement') or (_tool_row(machine, aid) if missing else None)`:
                // an empty procurement falls through, and the error of tool_rows raises (no try).
                let row = match selected
                    .get("procurement")
                    .and_then(|v| v.as_object())
                    .filter(|p| !p.is_empty())
                {
                    Some(p) => Some(p.clone()),
                    None if missing => _tool_row(&machine, aid)?,
                    None => None,
                };
                let duty = selected.get("duty").and_then(|v| v.as_str()).unwrap_or("");
                let already = result
                    .get("tools_to_procure")
                    .and_then(|v| v.as_array())
                    .is_some_and(|arr| {
                        arr.iter().any(|t| {
                            t.as_object()
                                .and_then(|o| o.get("tool"))
                                .and_then(|v| v.as_str())
                                == Some(aid)
                        })
                    });
                if let Some(row_map) = row {
                    if (second_setup_blk || duty.starts_with("groove:")) && !already {
                        if missing {
                            let item = _not_available_purchase(
                                aid,
                                &row_map,
                                pool.unwrap(),
                                "D2O marks this tool as not available. An accessible feature needs it. The job remains blocked.",
                            );
                            push_json_array_item(result, "tools_to_procure", Value::Object(item));
                            continue;
                        }
                        let made = _made_to_order(&planned_ops, aid);
                        let mut item = JsonMap::new();
                        item.insert("tool".to_string(), Value::String(aid.to_string()));
                        item.insert(
                            "reason".to_string(),
                            Value::String(_purchase_reason(
                                made.as_ref(),
                                "An accessible feature needs this standard tool. The job remains blocked.",
                                Some(&row_map),
                            )),
                        );
                        item.insert(
                            "spec".to_string(),
                            Value::Object(_purchase_spec(&row_map, made.as_ref())),
                        );
                        if pool.is_some() {
                            item.insert(
                                "source".to_string(),
                                Value::String("catalogue".to_string()),
                            );
                        }
                        push_json_array_item(result, "tools_to_procure", Value::Object(item));
                    }
                }
            }
        }
        let has_cat_proc = result
            .get("tools_to_procure")
            .and_then(|v| v.as_array())
            .is_some_and(|arr| {
                arr.iter().any(|p| {
                    p.as_object()
                        .and_then(|o| o.get("source"))
                        .and_then(|v| v.as_str())
                        != Some("d2o_not_available")
                })
            });
        if has_cat_proc {
            let w = result_issue(
                "tool_procurement_required",
                "warning",
                "The accessible features need the listed standard tools and reduction sleeves.",
                &[],
                None,
                None,
                None,
            );
            push_json_array_item(result, "warnings", Value::Object(w));
        }
        if let Some(slot) = tolerance_out.as_deref_mut() {
            *slot = state;
        }
        if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
            **idx_slot = Some(owned_index);
            **fid_slot = feature_id_map_local;
        }
        return Ok(());
    }

    // When tailstock uses sacrificial extra stock over a shallow blind free-end bore, plan the
    // shallow bore separately against the final Z=front face (after the stub is faced off) and
    // append its safe axial drilling task(s) so `ts::order_operations` runs:
    //   centre_drill(stub) -> engage -> turn_od -> retract -> face_off_stub -> drill_bore -> part_off
    if tail_use
        && planned.get("ok").and_then(|v| v.as_bool()) == Some(true)
        && tail
            .get("extra_stock_for_bore")
            .is_some_and(|v| !v.is_null())
    {
        if let Some(ref t) = targets {
            let wall_fid = tail
                .get("front_wall")
                .and_then(|v| v.as_object())
                .and_then(|w| w.get("feature_id"))
                .and_then(|v| v.as_str())
                .unwrap_or("");
            let bore_feats: Vec<JsonMap<String, Value>> = t
                .missing
                .iter()
                .filter(|f| f.get("feature_id").and_then(|v| v.as_str()) != Some(wall_fid))
                .cloned()
                .collect();
            let front_z = val_f64(tail.get("front_z_mm")).unwrap_or(0.0);
            if !bore_feats.is_empty() {
                let (hole_tools, hole_blockers, hole_info) = crate::axial_holes::select_hole_tools(
                    &bore_feats,
                    &config,
                    &machine,
                    &plan_material,
                    0.0,
                    &tolerance_grade,
                    hole_preferences.as_ref(),
                    None,
                    Some(front_z),
                )?;
                if !hole_blockers.is_empty() {
                    _planning_blockers(result, &hole_blockers, side)?;
                    if let Some(slot) = tolerance_out.as_deref_mut() {
                        *slot = state;
                    }
                    if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                        **idx_slot = Some(owned_index);
                        **fid_slot = feature_id_map_local;
                    }
                    return Ok(());
                }
                let mut bore_stock = stock.clone();
                bore_stock.insert("z_max_mm".to_string(), Value::from(front_z));
                let assign_cut = crate::cutting_data::load_cutting_data()?;
                let hole_tasks = match crate::axial_holes::hole_operations(
                    &bore_feats,
                    &hole_tools,
                    hole_info.as_ref(),
                    &bore_stock,
                    &assign_cut,
                ) {
                    Ok(ops) => ops,
                    Err(crate::axial_holes::HoleOperationsError::Planning(hb)) => {
                        _planning_blockers(result, &hb.blockers, side)?;
                        if let Some(slot) = tolerance_out.as_deref_mut() {
                            *slot = state;
                        }
                        if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                            **idx_slot = Some(owned_index);
                            **fid_slot = feature_id_map_local;
                        }
                        return Ok(());
                    }
                    Err(crate::axial_holes::HoleOperationsError::Other(e)) => {
                        return Err(V1ControlError::Error(e));
                    }
                };
                let stock_z_max = val_f64(stock.get("z_max_mm")).unwrap_or(front_z);
                if let Some(Value::Array(ops)) = planned.get_mut("operations") {
                    for ht in &hole_tasks {
                        let mut ht = ht.clone();
                        if let Some(arr) = ht.get("initial_position_zr").and_then(Value::as_array) {
                            if let (Some(iz), Some(ir)) = (val_f64(arr.first()), val_f64(arr.get(1))) {
                                let safe_z = py_round(stock_z_max + 12.0, 6);
                                if iz < safe_z {
                                    ht.insert(
                                        "initial_position_zr".to_string(),
                                        serde_json::json!([safe_z, ir]),
                                    );
                                }
                            }
                        }
                        ops.push(Value::Object(ht));
                    }
                }
                if let Some(Value::Array(pfids)) = planned.get_mut("planned_feature_ids") {
                    for ht in &hole_tasks {
                        if let Some(fid) = ht.get("feature_id") {
                            if !pfids.contains(fid) {
                                pfids.push(fid.clone());
                            }
                        }
                    }
                }
                let existing_tools: BTreeSet<String> = planned
                    .get("selected_tools")
                    .and_then(Value::as_array)
                    .into_iter()
                    .flatten()
                    .filter_map(|v| {
                        v.as_object()?
                            .get("assembly_id")?
                            .as_str()
                            .map(String::from)
                    })
                    .collect();
                if let Some(Value::Array(sel)) = planned.get_mut("selected_tools") {
                    for (_k, tool_obj) in hole_tools {
                        if let Some(aid) = tool_obj.get("assembly_id").and_then(Value::as_str) {
                            if !existing_tools.contains(aid) {
                                sel.push(Value::Object(tool_obj));
                            }
                        }
                    }
                }
            }
        }
    }

    // When an OD or ID concave arc fillet (e.g. R0.2 mm OD fillet in Setup 2, or R0.2 mm ID bore
    // fillet like PT-012506) was assigned a tool whose nose radius exceeds the fillet radius:
    // 1. First try to upgrade to a compatible smaller-nose tool from the real crib / enabled
    //    catalogue (`od_finish` for OD, `bore` for ID — e.g. VBMT160402 / CCMT060202 / CCGT060202).
    // 2. If no smaller-nose tool is available/selected in the active pool, and the request permits
    //    the larger insert nose radius (`!strict && cur_nose <= internal_corner_radius_max_mm`),
    //    accept the larger standard insert nose radius cleanly: record a source-bound
    //    `internal_corner_radius` deviation spec, mark the finishing op with
    //    `accepted_concave_nose_radius_mm`, and drop any roughing pass on the arc so
    //    `turning_strategies::plan_arc_profile` adapts the arc without crashing.
    if let Some((fid, fillet_r, cur_nose, arc_side)) = upgrade_or_accept_concave_fillets(
        &mut planned,
        &features,
        &config,
        &machine,
        &plan_material,
        &options,
    )? {
        let mut vals = JsonMap::new();
        vals.insert("required_nose_radius_mm".to_string(), Value::from(fillet_r));
        vals.insert(
            "available_min_nose_radius_mm".to_string(),
            Value::from(cur_nose),
        );
        let role = if arc_side == "id" {
            "bore"
        } else {
            "od_finish"
        };
        _block(
            result,
            "profile_corner_tool_unavailable",
            Some(&format!(
                "Concave fillet radius {} mm is smaller than insert nose radius {} mm.",
                fmt_g(fillet_r),
                fmt_g(cur_nose),
            )),
            &[fid],
            Some("concave_fillet_nose_radius_unavailable"),
            Some(&Value::Object(vals)),
            Some(role),
        )?;
        if let Some(slot) = tolerance_out.as_deref_mut() {
            *slot = state;
        }
        if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
            **idx_slot = Some(owned_index);
            **fid_slot = feature_id_map_local;
        }
        return Ok(());
    }

    _face_holder_quality(result, &planned, &machine)?;
    if let Some(devs) = planned.get("deviations").and_then(|v| v.as_array()) {
        for d in devs {
            push_json_array_item(result, "deviations", d.clone());
        }
    }
    if let Some(Value::Array(devs)) = result.get_mut("deviations") {
        let m_rows = tool_rows_arc(&machine)?;
        let relief_blades = crate::part_grooves::groove_blades(&m_rows, &plan_material);
        crate::part_grooves::annotate_corner_relief_availability_values(
            devs,
            &features,
            &relief_blades,
        );
    }

    if !part_grooves.is_empty() {
        let changes: Vec<JsonMap<String, Value>> = part_grooves
            .iter()
            .map(|g| pg_deviation(g, &features))
            .collect();
        for ch in &changes {
            push_json_array_item(result, "deviations", Value::Object(ch.clone()));
            push_json_array_item(result, "part_changes", Value::Object(ch.clone()));
        }
        let reliefs: Vec<&JsonMap<String, Value>> = changes
            .iter()
            .filter(|c| c.get("kind").and_then(|v| v.as_str()) == Some(RELIEF_STANDARD_KIND))
            .collect();
        if !reliefs.is_empty() {
            let fids: Vec<Value> = reliefs
                .iter()
                .filter_map(|c| c.get("feature_id").filter(|v| !v.is_null()).cloned())
                .collect();
            let msg = warning_message("relief_standard_applied").unwrap_or("");
            let w = result_issue(
                "relief_standard_applied",
                "warning",
                msg,
                &fids,
                None,
                None,
                None,
            );
            push_json_array_item(result, "warnings", Value::Object(w));
        }
        let non_relief: Vec<&JsonMap<String, Value>> = changes
            .iter()
            .filter(|c| c.get("kind").and_then(|v| v.as_str()) != Some(RELIEF_STANDARD_KIND))
            .collect();
        let grooves_added: Vec<&&JsonMap<String, Value>> = non_relief
            .iter()
            .filter(|c| c.get("kind").and_then(|v| v.as_str()) != Some(CENTRE_KIND))
            .collect();
        if !grooves_added.is_empty() {
            let fids: Vec<Value> = grooves_added
                .iter()
                .filter_map(|c| c.get("feature_id").filter(|v| !v.is_null()).cloned())
                .collect();
            let msg = warning_message("part_groove_added").unwrap_or("");
            let w = result_issue("part_groove_added", "warning", msg, &fids, None, None, None);
            push_json_array_item(result, "warnings", Value::Object(w));
        }
        if grooves_added.len() < non_relief.len() {
            let fids: Vec<Value> = non_relief
                .iter()
                .filter(|c| c.get("kind").and_then(|v| v.as_str()) == Some(CENTRE_KIND))
                .filter_map(|c| c.get("feature_id").filter(|v| !v.is_null()).cloned())
                .collect();
            let msg = warning_message("centre_hole_standard_applied").unwrap_or("");
            let w = result_issue(
                "centre_hole_standard_applied",
                "warning",
                msg,
                &fids,
                None,
                None,
                None,
            );
            push_json_array_item(result, "warnings", Value::Object(w));
        }
    }

    let planned_devs: Vec<JsonMap<String, Value>> = planned
        .get("deviations")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let corner_deviations: Vec<&JsonMap<String, Value>> = planned_devs
        .iter()
        .filter(|d| d.get("kind").and_then(|v| v.as_str()) == Some("internal_corner_radius"))
        .collect();
    let groove_deviations: Vec<JsonMap<String, Value>> = planned_devs
        .iter()
        .filter(|d| d.get("kind").and_then(|v| v.as_str()) == Some("groove_width"))
        .cloned()
        .collect();
    if !corner_deviations.is_empty() {
        let mut fids: Vec<Value> = Vec::new();
        for d in &corner_deviations {
            if let Some(fid) = d.get("feature_id") {
                if !fids.contains(fid) {
                    fids.push(fid.clone());
                }
            }
        }
        let w = result_issue(
            "internal_corner_radius_applied",
            "warning",
            "The listed internal corners have the permitted nose radius of the standard insert or the grooving blade.",
            &fids,
            None,
            None,
            None,
        );
        push_json_array_item(result, "warnings", Value::Object(w));
    }
    if !groove_deviations.is_empty() {
        let fids: Vec<Value> = groove_deviations
            .iter()
            .filter_map(|d| d.get("feature_id").cloned())
            .collect();
        let w = result_issue(
            "groove_width_applied",
            "warning",
            "The listed grooves have the selected tool width within the feature tolerance.",
            &fids,
            None,
            None,
            None,
        );
        push_json_array_item(result, "warnings", Value::Object(w));
    }

    let nominal_features = features.clone();
    let size_deviations: Vec<JsonMap<String, Value>> = planned_devs
        .iter()
        .filter(|d| d.get("kind").and_then(|v| v.as_str()) == Some("drilled_bore_size"))
        .cloned()
        .collect();
    if !size_deviations.is_empty()
        && (planning_geometry.is_some()
            || work.is_some()
            || split.as_ref().is_some_and(|sp| sp.layout.is_some()))
    {
        let fids: Vec<String> = size_deviations
            .iter()
            .filter_map(|d| {
                d.get("feature_id")
                    .and_then(|v| v.as_str())
                    .map(String::from)
            })
            .collect();
        _block(
            result,
            "turning_geometry_unresolved",
            Some("A drilled bore size change is not supported with the centre hole option remove or a cut slice."),
            &fids,
            Some("drilled_bore_size_unsupported"),
            None,
            None,
        )?;
        if let Some(slot) = tolerance_out.as_deref_mut() {
            *slot = state;
        }
        if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
            **idx_slot = Some(owned_index);
            **fid_slot = feature_id_map_local;
        }
        return Ok(());
    }

    let inside_zone = if !size_deviations.is_empty() {
        if let Some(z) = split.as_ref().and_then(|sp| sp.zone.as_ref()) {
            if z.get("kind").and_then(|v| v.as_str()) == Some("through") {
                let zs: Vec<f64> = z
                    .get("z_mm")
                    .and_then(|v| v.as_array())
                    .map(|a| a.iter().filter_map(|x| x.as_f64()).collect())
                    .unwrap_or_default();
                let zlo = zs.iter().copied().fold(f64::INFINITY, f64::min);
                let zhi = zs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                size_deviations.iter().all(|d| {
                    let df = val_f64(d.get("z_from_mm")).unwrap_or(f64::NAN);
                    let dt = val_f64(d.get("z_to_mm")).unwrap_or(f64::NAN);
                    zlo - 1e-6 <= df && dt <= zhi + 1e-6
                })
            } else {
                false
            }
        } else {
            false
        }
    } else {
        false
    };
    if inside_zone {
        if let Some(Value::Array(devs)) = result.get_mut("deviations") {
            devs.retain(|r| {
                r.as_object()
                    .and_then(|o| o.get("kind"))
                    .and_then(|v| v.as_str())
                    != Some("drilled_bore_size")
            });
        }
    }
    if !size_deviations.is_empty() && !inside_zone {
        let mut idx_tmp = GeometryIndex::__init__(&original_geometry);
        idx_tmp.add_face_features(&owned_index.face_features_rows);
        for (sec, feats) in &owned_index.sections {
            idx_tmp.add_section(sec, feats);
        }
        let msg = warning_message("drilled_bore_size_applied").unwrap_or("");
        let fids: Vec<Value> = size_deviations
            .iter()
            .filter_map(|d| d.get("feature_id").cloned())
            .collect();
        let w = result_issue(
            "drilled_bore_size_applied",
            "warning",
            msg,
            &fids,
            None,
            None,
            None,
        );
        push_json_array_item(result, "warnings", Value::Object(w));
        for d in &size_deviations {
            let mut change = d.clone();
            let fid = d.get("feature_id").and_then(|v| v.as_str());
            change.insert(
                "source_feature_ids".to_string(),
                Value::Array(
                    fid.map(|s| Value::String(s.to_string()))
                        .into_iter()
                        .collect(),
                ),
            );
            let faces: Vec<Value> = idx_tmp.faces_of(fid).into_iter().map(Value::from).collect();
            change.insert("face_ids".to_string(), Value::Array(faces));
            change.insert("edge_ids".to_string(), Value::Array(Vec::new()));
            push_json_array_item(result, "part_changes", Value::Object(change));
        }
        if let Some(Value::Array(devs)) = result.get_mut("deviations") {
            for r in devs.iter_mut() {
                if let Some(obj) = r.as_object_mut() {
                    if obj.get("kind").and_then(|v| v.as_str()) == Some("drilled_bore_size") {
                        let fid = obj.get("feature_id").and_then(|v| v.as_str());
                        let faces: Vec<Value> =
                            idx_tmp.faces_of(fid).into_iter().map(Value::from).collect();
                        obj.insert("face_ids".to_string(), Value::Array(faces));
                        obj.insert("edge_ids".to_string(), Value::Array(Vec::new()));
                    }
                }
            }
        }
    }
    if !hole_changes.is_empty() {
        let mut idx_tmp = GeometryIndex::__init__(&original_geometry);
        idx_tmp.add_face_features(&owned_index.face_features_rows);
        for (sec, feats) in &owned_index.sections {
            idx_tmp.add_section(sec, feats);
        }
        for key in ["part_changes", "deviations"] {
            if let Some(Value::Array(rows)) = result.get_mut(key) {
                for r in rows.iter_mut() {
                    if let Some(obj) = r.as_object_mut() {
                        let is_hole_kind = matches!(
                            obj.get("kind").and_then(|v| v.as_str()),
                            Some("tap_drill_depth" | "drill_point_bottom")
                        );
                        let has_faces = obj
                            .get("face_ids")
                            .and_then(|v| v.as_array())
                            .is_some_and(|a| !a.is_empty());
                        if is_hole_kind && !has_faces {
                            let mut face_set: BTreeSet<i64> = BTreeSet::new();
                            if let Some(fid) = obj.get("feature_id").and_then(|v| v.as_str()) {
                                for face in idx_tmp.faces_of(Some(fid)) {
                                    face_set.insert(face);
                                }
                            }
                            if let Some(ffid) = obj
                                .get("floor_feature_id")
                                .and_then(|v| v.as_str())
                                .filter(|s| !s.is_empty())
                            {
                                for face in idx_tmp.faces_of(Some(ffid)) {
                                    face_set.insert(face);
                                }
                            }
                            let faces: Vec<Value> = face_set.into_iter().map(Value::from).collect();
                            obj.insert("face_ids".to_string(), Value::Array(faces));
                            obj.insert("edge_ids".to_string(), Value::Array(Vec::new()));
                        }
                    }
                }
            }
        }
    }

    if !size_deviations.is_empty() {
        geometry = cut_grooves(&geometry, &size_deviations)?;
        let (next_sec, target_features, _pts) = recognize_uploaded_part(&geometry)?;
        section = next_sec;
        if feature_id_kind_side_sig(&target_features) != feature_id_kind_side_sig(&features) {
            _block(
                result,
                "turning_geometry_unresolved",
                Some("The drilled bore size change altered the source feature topology."),
                &[],
                None,
                None,
                None,
            )?;
            if let Some(slot) = tolerance_out.as_deref_mut() {
                *slot = state;
            }
            if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                **idx_slot = Some(owned_index);
                **fid_slot = feature_id_map_local;
            }
            return Ok(());
        }
        features = target_features;
        if !threads.is_empty() {
            let req_t = request
                .get("threads")
                .and_then(|v| v.as_array())
                .cloned()
                .unwrap_or_default();
            let (new_threads, t_blks) = resolve_threads(&req_t, &features);
            if !t_blks.is_empty() {
                _planning_blockers(result, &t_blks, side)?;
                if let Some(slot) = tolerance_out.as_deref_mut() {
                    *slot = state;
                }
                if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                    **idx_slot = Some(owned_index);
                    **fid_slot = feature_id_map_local;
                }
                return Ok(());
            }
            threads = new_threads;
            if let Some(Value::Object(ver)) = result.get_mut("verification") {
                ver.insert(
                    "thread_zones".to_string(),
                    Value::Array(threads.iter().cloned().map(Value::Object).collect()),
                );
            }
        }
        inherited_ids = inherited_profile_ids(&features, hex_geometry.as_ref());
        if let Some(ref lay) = split.as_ref().and_then(|s| s.layout.as_ref()) {
            for fid in sb::stock_surface_ids(&features, lay) {
                inherited_ids.insert(fid);
            }
        }
        let mut p_feats: Vec<JsonMap<String, Value>> = features
            .iter()
            .filter(|f| {
                f.get("feature_id")
                    .and_then(|v| v.as_str())
                    .is_none_or(|fid| !inherited_ids.contains(fid) && !unplanned_ids.contains(fid))
            })
            .cloned()
            .collect();
        let po = PlanUploadedOptions {
            tolerance_grade: tolerance_grade.clone(),
            cutting_material: Some(material_spec.clone()),
            ra_um,
            options: Some(options.clone()),
            tapping_threads: threads.clone(),
            hole_preferences: hole_preferences.clone(),
            front_face_first: tail_use,
            parting: opts.second.is_none(),
        };
        planned = plan_uploaded_turning(
            &mut p_feats,
            &config,
            &plan_material,
            &stock,
            Some(&machine),
            &po,
        )?;
        if work.is_some() {
            inherited_ids.extend(unplanned_ids.iter().cloned());
        }
        if planned.get("ok").and_then(|v| v.as_bool()) != Some(true) {
            let blks: Vec<JsonMap<String, Value>> = planned
                .get("blockers")
                .and_then(|v| v.as_array())
                .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
                .unwrap_or_default();
            _planning_blockers(result, &blks, side)?;
            if let Some(slot) = tolerance_out.as_deref_mut() {
                *slot = state;
            }
            if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                **idx_slot = Some(owned_index);
                **fid_slot = feature_id_map_local;
            }
            return Ok(());
        }
        if planned
            .get("deviations")
            .and_then(|v| v.as_array())
            .is_some_and(|a| {
                a.iter().any(|d| {
                    d.as_object()
                        .and_then(|o| o.get("kind"))
                        .and_then(|v| v.as_str())
                        == Some("drilled_bore_size")
                })
            })
        {
            _block(
                result,
                "turning_geometry_unresolved",
                Some("The drilled bore size change did not give the drilled size."),
                &[],
                None,
                None,
                None,
            )?;
            if let Some(slot) = tolerance_out.as_deref_mut() {
                *slot = state;
            }
            if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                **idx_slot = Some(owned_index);
                **fid_slot = feature_id_map_local;
            }
            return Ok(());
        }
        if let Some(ref mut sp) = split {
            sp.geometry = geometry.clone();
            sp.section = section.clone();
            sp.features = features.clone();
            if inside_zone {
                let min_r = size_deviations
                    .iter()
                    .filter_map(|d| val_f64(d.get("made_diameter_mm")))
                    .map(|d| d / 2.0)
                    .fold(f64::INFINITY, f64::min);
                if min_r.is_finite() {
                    sp.setup1_drilled_radius_mm = Some(min_r);
                }
            } else {
                let (new_final, scoped) =
                    changed_size_final_features(&sp.final_features, &features, &size_deviations)?;
                sp.final_features = new_final;
                sp.part_changes.extend(scoped);
            }
        }
    }

    if !groove_deviations.is_empty() && planning_geometry.is_some() {
        let fids: Vec<String> = groove_deviations
            .iter()
            .filter_map(|d| {
                d.get("feature_id")
                    .and_then(|v| v.as_str())
                    .map(String::from)
            })
            .collect();
        _block(
            result,
            "turning_geometry_unresolved",
            Some("A groove width change with the centre hole option remove is not supported. Use keep."),
            &fids,
            Some("tailstock_remove_groove_width"),
            None,
            None,
        )?;
        if let Some(slot) = tolerance_out.as_deref_mut() {
            *slot = state;
        }
        if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
            **idx_slot = Some(owned_index);
            **fid_slot = feature_id_map_local;
        }
        return Ok(());
    }
    if !groove_deviations.is_empty() {
        let opts_val = Value::Object(options.clone());
        geometry = groove_width_target(
            &geometry,
            &nominal_features,
            &groove_deviations,
            Some(&opts_val),
        )?;
        let (next_sec, target_features, _pts) = recognize_uploaded_part(&geometry)?;
        section = next_sec;
        if feature_id_kind_side_sig(&target_features) != feature_id_kind_side_sig(&features) {
            _block(
                result,
                "turning_geometry_unresolved",
                Some("The groove width change altered the source feature topology."),
                &[],
                None,
                None,
                None,
            )?;
            if let Some(slot) = tolerance_out.as_deref_mut() {
                *slot = state;
            }
            if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                **idx_slot = Some(owned_index);
                **fid_slot = feature_id_map_local;
            }
            return Ok(());
        }
        features = target_features;
        inherited_ids = inherited_profile_ids(&features, hex_geometry.as_ref());
        if let Some(ref lay) = split.as_ref().and_then(|s| s.layout.as_ref()) {
            for fid in sb::stock_surface_ids(&features, lay) {
                inherited_ids.insert(fid);
            }
        }
        let mut p_feats: Vec<JsonMap<String, Value>> = features
            .iter()
            .filter(|f| {
                f.get("feature_id")
                    .and_then(|v| v.as_str())
                    .is_none_or(|fid| !inherited_ids.contains(fid) && !unplanned_ids.contains(fid))
            })
            .cloned()
            .collect();
        let po = PlanUploadedOptions {
            tolerance_grade: tolerance_grade.clone(),
            cutting_material: Some(material_spec.clone()),
            ra_um,
            options: Some(options.clone()),
            tapping_threads: threads.clone(),
            hole_preferences: hole_preferences.clone(),
            front_face_first: tail_use,
            parting: opts.second.is_none(),
        };
        planned = plan_uploaded_turning(
            &mut p_feats,
            &config,
            &plan_material,
            &stock,
            Some(&machine),
            &po,
        )?;
        if work.is_some() {
            inherited_ids.extend(unplanned_ids.iter().cloned());
        }
        if planned.get("ok").and_then(|v| v.as_bool()) != Some(true) {
            let blks: Vec<JsonMap<String, Value>> = planned
                .get("blockers")
                .and_then(|v| v.as_array())
                .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
                .unwrap_or_default();
            _planning_blockers(result, &blks, side)?;
            if let Some(slot) = tolerance_out.as_deref_mut() {
                *slot = state;
            }
            if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                **idx_slot = Some(owned_index);
                **fid_slot = feature_id_map_local;
            }
            return Ok(());
        }
        let selected: IndexMap<String, String> = planned
            .get("selected_tools")
            .and_then(|v| v.as_array())
            .map(|a| {
                a.iter()
                    .filter_map(|v| {
                        let o = v.as_object()?;
                        Some((
                            o.get("duty")?.as_str()?.to_string(),
                            o.get("assembly_id")?.as_str()?.to_string(),
                        ))
                    })
                    .collect()
            })
            .unwrap_or_default();
        let cfg_tools = config.get("tools").and_then(|v| v.as_object());
        for dev in &groove_deviations {
            let fid = dev.get("feature_id").and_then(|v| v.as_str()).unwrap_or("");
            let duty = format!("groove:{fid}");
            let aid = selected.get(&duty).map(String::as_str).unwrap_or("");
            let tool = cfg_tools
                .and_then(|m| m.get(aid))
                .and_then(|v| v.as_object());
            let gw = tool
                .and_then(|t| _quantity(t, "groove_width_mm"))
                .and_then(|q| q.as_f64())
                .unwrap_or(f64::NAN);
            let pw = val_f64(dev.get("produced_width_mm")).unwrap_or(f64::NAN);
            if (gw - pw).abs() > 1e-9 || !gw.is_finite() {
                _block(
                    result,
                    "tool_missing_for_feature",
                    Some("The selected blade does not match the recorded groove width."),
                    &[],
                    None,
                    None,
                    None,
                )?;
                if let Some(slot) = tolerance_out.as_deref_mut() {
                    *slot = state;
                }
                if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                    **idx_slot = Some(owned_index);
                    **fid_slot = feature_id_map_local;
                }
                return Ok(());
            }
        }
    }

    let cutoff = _cutoff_wall(&features);
    if let Some(ref cut_f) = cutoff {
        let cut_fid = cut_f
            .get("feature_id")
            .and_then(|v| v.as_str())
            .unwrap_or("");
        let has_parting = planned
            .get("operations")
            .and_then(|v| v.as_array())
            .is_some_and(|a| {
                a.iter().any(|t| {
                    t.as_object()
                        .and_then(|o| o.get("strategy"))
                        .and_then(|v| v.as_str())
                        == Some("parting")
                })
            });
        if has_parting {
            let mut ops: Vec<JsonMap<String, Value>> = planned
                .get("operations")
                .and_then(|v| v.as_array())
                .map(|a| {
                    a.iter()
                        .filter_map(|v| v.as_object().cloned())
                        .filter(|t| {
                            !(t.get("strategy").and_then(|v| v.as_str()) == Some("profile")
                                && t.get("feature_id").and_then(|v| v.as_str()) == Some(cut_fid))
                        })
                        .map(|mut t| {
                            t.shift_remove("transition");
                            t
                        })
                        .collect()
                })
                .unwrap_or_default();
            _attach_exchange(&mut ops, &stock, &config)?;
            planned.insert(
                "operations".to_string(),
                Value::Array(ops.into_iter().map(Value::Object).collect()),
            );
        }
    }

    let thread_blks = add_thread_operations(
        &mut planned,
        &mut threads,
        &features,
        &config,
        &machine,
        &Value::String(material.clone()),
        &stock,
        Some(&material_spec),
    )?;
    // Python aliasing: verification.thread_zones is the same list object as `threads`, so the 'tapping' key that
    // add_thread_operations sets (production_threads.py:563) also shows there, on the blocker return too.
    if !threads.is_empty() {
        if let Some(Value::Object(ver)) = result.get_mut("verification") {
            if ver.contains_key("thread_zones") {
                ver.insert(
                    "thread_zones".to_string(),
                    Value::Array(threads.iter().cloned().map(Value::Object).collect()),
                );
            }
        }
    }
    if !thread_blks.is_empty() {
        _planning_blockers(result, &thread_blks, side)?;
        if let Some(slot) = tolerance_out.as_deref_mut() {
            *slot = state;
        }
        if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
            **idx_slot = Some(owned_index);
            **fid_slot = feature_id_map_local;
        }
        return Ok(());
    }

    if tail_use
        && tail.get("in_bore").is_some_and(|v| !v.is_null())
        && !_centre_in_bore_task(&mut planned, &tail, &features, &config, &stock, result)?
    {
        if let Some(slot) = tolerance_out.as_deref_mut() {
            *slot = state;
        }
        if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
            **idx_slot = Some(owned_index);
            **fid_slot = feature_id_map_local;
        }
        return Ok(());
    }
    if tail_use
        && tail
            .get("extra_stock_for_bore")
            .is_some_and(|v| !v.is_null())
    {
        // Only safe balanced axial drilling/tapping is permitted on the free-end bore after
        // facing off the sacrificial stub; unsupported boring stays blocked.
        let by_id: BTreeMap<String, &JsonMap<String, Value>> = features
            .iter()
            .filter_map(|f| Some((f.get("feature_id")?.as_str()?.to_string(), f)))
            .collect();
        let empty_feat = JsonMap::new();
        let unsafe_fids: Vec<String> = planned
            .get("operations")
            .and_then(|v| v.as_array())
            .into_iter()
            .flatten()
            .filter_map(|v| v.as_object())
            .filter(|t| {
                let fid = t.get("feature_id").and_then(|v| v.as_str()).unwrap_or("");
                let feat = by_id.get(fid).copied().unwrap_or(&empty_feat);
                ts::inside_task(t, feat) && !ts::safe_inside_task_after_retract(t, feat, &tail)
            })
            .filter_map(|t| t.get("feature_id").and_then(|v| v.as_str()).map(String::from))
            .collect::<BTreeSet<_>>()
            .into_iter()
            .collect();
        if !unsafe_fids.is_empty() {
            _block(
                result,
                "tailstock_free_end_hole",
                Some("The free-end bore needs more than axial drilling after retracting the tailstock and facing off the sacrificial centre stub."),
                &unsafe_fids,
                Some("tailstock_free_end_hole"),
                tail.get("reason"),
                None,
            )?;
            if let Some(slot) = tolerance_out.as_deref_mut() {
                *slot = state;
            }
            if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                **idx_slot = Some(owned_index);
                **fid_slot = feature_id_map_local;
            }
            return Ok(());
        }
    }

    let cutting_selection = options
        .get("cutting_selection")
        .and_then(|v| v.as_object())
        .cloned();
    {
        let mut ops: Vec<JsonMap<String, Value>> = planned
            .get("operations")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
            .unwrap_or_default();
        if let Err(exc) = apply_cutting_data(
            &mut ops,
            &features,
            &config,
            &machine,
            &material_spec,
            ra_um,
            cutting_selection.as_ref(),
        ) {
            _block(
                result,
                "invalid_request",
                Some(exc.message()),
                &[],
                None,
                None,
                None,
            )?;
            if let Some(slot) = tolerance_out.as_deref_mut() {
                *slot = state;
            }
            if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                **idx_slot = Some(owned_index);
                **fid_slot = feature_id_map_local;
            }
            return Ok(());
        }
        if !threads.is_empty() {
            for t in &mut ops {
                t.shift_remove("transition");
            }
            _attach_exchange(&mut ops, &stock, &config)?;
        }
        if let Some(ref mut st) = state {
            let feats_ref = &features;
            let cfg_ref = &config;
            let mach_ref = &machine;
            let mat_ref = &material_spec;
            let sel_ref = cutting_selection.as_ref();
            st.apply(&mut ops, feats_ref, |task, task_ra| {
                let mut single = vec![task.clone()];
                apply_cutting_data(
                    &mut single,
                    feats_ref,
                    cfg_ref,
                    mach_ref,
                    mat_ref,
                    task_ra,
                    sel_ref,
                )?;
                *task = single.into_iter().next().unwrap();
                Ok(())
            });
            if st.ops_changed {
                for t in &mut ops {
                    t.shift_remove("transition");
                }
                _attach_exchange(&mut ops, &stock, &config)?;
            }
        }
        planned.insert(
            "operations".to_string(),
            Value::Array(ops.into_iter().map(Value::Object).collect()),
        );
    }

    if !knurls.is_empty() {
        let knurl_blks = add_knurl_operations(
            &mut planned,
            &knurls,
            &features,
            &config,
            &machine,
            &Value::String(material.clone()),
            &stock,
            Some(&material_spec),
        )?;
        if !knurl_blks.is_empty() {
            _planning_blockers(result, &knurl_blks, side)?;
            if let Some(slot) = tolerance_out.as_deref_mut() {
                *slot = state;
            }
            if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                **idx_slot = Some(owned_index);
                **fid_slot = feature_id_map_local;
            }
            return Ok(());
        }
        features.extend(knurls.iter().cloned());
    }

    if tail_use {
        let ops_in: Vec<JsonMap<String, Value>> = planned
            .get("operations")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
            .unwrap_or_default();
        let ordered = (|| -> ScResult<Vec<JsonMap<String, Value>>> {
            let face_off = if planning_geometry.is_some() {
                _face_off_tasks(&ops_in, &features, &tail)?
            } else {
                Vec::new()
            };
            ts::order_operations(
                &ops_in,
                &features,
                &face_off,
                tail.get("in_bore").is_some_and(|v| !v.is_null())
                    || tail
                        .get("extra_stock_for_bore")
                        .is_some_and(|v| !v.is_null()),
            )
        })();
        let mut ordered_ops = match ordered {
            Ok(o) => o,
            Err(exc) => {
                _block(
                    result,
                    "turning_geometry_unresolved",
                    Some(&format!(
                        "The tailstock operation order failed: {}",
                        exc.message()
                    )),
                    &[],
                    None,
                    None,
                    None,
                )?;
                if let Some(slot) = tolerance_out.as_deref_mut() {
                    *slot = state;
                }
                if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                    **idx_slot = Some(owned_index);
                    **fid_slot = feature_id_map_local;
                }
                return Ok(());
            }
        };
        let max_feat_z = features
            .iter()
            .flat_map(points_zr_of)
            .map(|p| p.0)
            .fold(f64::NEG_INFINITY, f64::max);
        let axial_clr = val_f64(
            config
                .get("provisional")
                .and_then(|v| v.as_object())
                .and_then(|p| p.get("axial_clearance_mm"))
                .and_then(|v| v.as_object())
                .and_then(|d| d.get("value")),
        )
        .unwrap_or(12.0);
        let c_lim_pre = tail.get("limits").and_then(|v| v.as_object());
        let centre_clear_r = py_round(
            val_f64(c_lim_pre.and_then(|l| l.get("centre_body_diameter_mm"))).unwrap_or(0.0) / 2.0
                + 2.0,
            6,
        );
        let start_z = py_round(max_feat_z + axial_clr, 6);
        let eng_flags = ts::engaged(&ordered_ops);
        for (task, engaged) in ordered_ops.iter_mut().zip(eng_flags) {
            task.shift_remove("tailstock_engaged");
            if engaged {
                task.insert("tailstock_engaged".to_string(), Value::Bool(true));
                if let Some(init_zr) = task.get("initial_position_zr").and_then(|v| v.as_array()) {
                    if let (Some(z0), Some(r0)) = (
                        init_zr.first().and_then(|x| x.as_f64()),
                        init_zr.get(1).and_then(|x| x.as_f64()),
                    ) {
                        let new_z0 = if z0 > start_z { start_z } else { z0 };
                        // Small bar stocks (e.g. Ø10-Ø16 mm) can have stock_r + radial_clearance
                        // below the live centre body radius; lift the parked start radius clear of
                        // the tailstock live centre body while it is engaged.
                        let new_r0 = if r0 > 0.0 && centre_clear_r > 2.0 {
                            r0.max(centre_clear_r)
                        } else {
                            r0
                        };
                        if (new_z0 - z0).abs() > 1e-9 || (new_r0 - r0).abs() > 1e-9 {
                            task.insert(
                                "initial_position_zr".to_string(),
                                serde_json::json!([new_z0, new_r0]),
                            );
                        }
                    }
                }
            }
            task.shift_remove("transition");
        }
        _attach_exchange(&mut ordered_ops, &stock, &config)?;
        planned.insert(
            "operations".to_string(),
            Value::Array(ordered_ops.into_iter().map(Value::Object).collect()),
        );
        let centre_feature = tail
            .get("hole")
            .and_then(|v| v.as_object())
            .cloned()
            .or_else(|| {
                tail.get("centre_feature")
                    .and_then(|v| v.as_object())
                    .cloned()
            })
            .or_else(|| {
                features
                    .iter()
                    .find(|f| {
                        f.get("kind").and_then(|v| v.as_str()) == Some("centre_hole")
                            && f.get("openings")
                                .and_then(|v| v.as_array())
                                .is_some_and(|a| a.len() == 1 && a[0].as_i64() == Some(1))
                    })
                    .cloned()
            })
            .ok_or_else(|| ScError::ValueError("centre_feature missing".to_string()))?;
        tail.insert(
            "centre_feature".to_string(),
            Value::Object(centre_feature.clone()),
        );
        let apex = ts::apex_z(&centre_feature)?;
        let z_travel = val_f64(
            machine
                .get("envelope")
                .and_then(|v| v.as_object())
                .and_then(|e| e.get("z_travel_mm")),
        )
        .filter(|&v| v != 0.0)
        .unwrap_or(600.0);
        let c_lim = tail.get("limits").and_then(|v| v.as_object());
        let pt_len = val_f64(c_lim.and_then(|l| l.get("centre_point_length_mm"))).unwrap_or(0.0);
        let body_d = val_f64(c_lim.and_then(|l| l.get("centre_body_diameter_mm"))).unwrap_or(0.0);
        let z_end = z_travel.max(apex + pt_len + 50.0);
        tail.insert(
            "centre_spec".to_string(),
            serde_json::json!({
                "apex_z_mm": apex,
                "z_end_mm": z_end,
                "centre_body_diameter_mm": body_d,
                "centre_point_length_mm": pt_len
            }),
        );
    }

    let cfg_tools_hm: HashMap<String, JsonMap<String, Value>> = config
        .get("tools")
        .and_then(|v| v.as_object())
        .map(|m| {
            m.iter()
                .filter_map(|(k, v)| Some((k.clone(), v.as_object()?.clone())))
                .collect()
        })
        .unwrap_or_default();

    if let Some(ref mut sp) = split {
        if let Some(ref grip1) = sp.setup1_grip {
            let mut ops: Vec<JsonMap<String, Value>> = planned
                .get("operations")
                .and_then(|v| v.as_array())
                .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
                .unwrap_or_default();
            let (grip_report, refused) =
                ss::grip_check(&mut ops, &features, grip1, &material_spec, &cfg_tools_hm)?;
            sp.setup1_grip_check = Some(grip_report.clone());
            if !refused.is_empty() {
                let tq_lim = val_f64(grip_report.get("torque_limit_nm")).unwrap_or(0.0);
                let worst = refused
                    .iter()
                    .min_by(|a, b| {
                        let fa = tq_lim / val_f64(a.get("torque_nm")).unwrap_or(0.0).max(1e-12);
                        let fb = tq_lim / val_f64(b.get("torque_nm")).unwrap_or(0.0).max(1e-12);
                        fa.total_cmp(&fb)
                    })
                    .unwrap();
                let gd = val_f64(grip1.get("diameter_mm")).unwrap_or(0.0);
                let wtq = val_f64(worst.get("torque_nm")).unwrap_or(0.0);
                let sf = val_f64(grip_report.get("safety_factor")).unwrap_or(0.0);
                let vals = serde_json::json!({
                    "grip_diameter_mm": gd,
                    "torque_nm": wtq,
                    "torque_limit_nm": tq_lim,
                    "axial_n": worst.get("axial_n").cloned().unwrap_or(Value::Null),
                    "safety_factor": sf,
                    "clamp_force_kn": grip_report.get("clamp_force_kn").cloned().unwrap_or(Value::Null),
                });
                let fids: Vec<String> = refused
                    .iter()
                    .filter_map(|r| {
                        let idx = r.get("task_index")?.as_u64()? as usize;
                        ops.get(idx)?.get("feature_id")?.as_str().map(String::from)
                    })
                    .collect();
                _block(
                    result,
                    "second_setup_required",
                    Some(&format!(
                        "The soft jaws on the {} mm slice cannot hold it against the cutting force, also with the smallest feed and depth of cut. Cut torque {} N\u{00b7}m, grip limit {} N\u{00b7}m (safety factor {}).",
                        fmt_g(gd),
                        fmt_g(wtq),
                        fmt_g(tq_lim),
                        fmt_g(sf)
                    )),
                    &fids,
                    Some("sawn_slice_grip_insufficient"),
                    Some(&vals),
                    None,
                )?;
                if let Some(slot) = tolerance_out.as_deref_mut() {
                    *slot = state;
                }
                if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                    **idx_slot = Some(owned_index);
                    **fid_slot = feature_id_map_local;
                }
                return Ok(());
            }
            for t in &mut ops {
                t.shift_remove("transition");
            }
            _attach_exchange(&mut ops, &stock, &config)?;
            planned.insert(
                "operations".to_string(),
                Value::Array(ops.into_iter().map(Value::Object).collect()),
            );
        }
    }

    if work.is_some() {
        let sec = opts.second.as_mut().unwrap();
        if sec.grip.contains_key("capacity") {
            let mut ops: Vec<JsonMap<String, Value>> = planned
                .get("operations")
                .and_then(|v| v.as_array())
                .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
                .unwrap_or_default();
            let (grip_report, refused) = ss::grip_check(
                &mut ops,
                &features,
                &sec.grip,
                &material_spec,
                &cfg_tools_hm,
            )?;
            sec.grip_check = Some(grip_report.clone());
            if !refused.is_empty() {
                let tq_lim = val_f64(grip_report.get("torque_limit_nm")).unwrap_or(0.0);
                let worst = refused
                    .iter()
                    .min_by(|a, b| {
                        let fa = tq_lim / val_f64(a.get("torque_nm")).unwrap_or(0.0).max(1e-12);
                        let fb = tq_lim / val_f64(b.get("torque_nm")).unwrap_or(0.0).max(1e-12);
                        fa.total_cmp(&fb)
                    })
                    .unwrap();
                let mut vals = JsonMap::new();
                vals.insert(
                    "grip_diameter_mm".to_string(),
                    sec.grip.get("diameter_mm").cloned().unwrap_or(Value::Null),
                );
                vals.insert(
                    "torque_nm".to_string(),
                    worst.get("torque_nm").cloned().unwrap_or(Value::Null),
                );
                vals.insert("torque_limit_nm".to_string(), Value::from(tq_lim));
                vals.insert(
                    "axial_n".to_string(),
                    worst.get("axial_n").cloned().unwrap_or(Value::Null),
                );
                vals.insert(
                    "safety_factor".to_string(),
                    grip_report
                        .get("safety_factor")
                        .cloned()
                        .unwrap_or(Value::Null),
                );
                vals.insert(
                    "clamp_force_kn".to_string(),
                    grip_report
                        .get("clamp_force_kn")
                        .cloned()
                        .unwrap_or(Value::Null),
                );
                if let Some(alim) = grip_report.get("axial_limit_n").filter(|v| !v.is_null()) {
                    vals.insert("axial_limit_n".to_string(), alim.clone());
                }
                let msg =
                    super::part_04::_holding_message("second_setup_grip_insufficient", &[], &vals);
                let fids: Vec<String> = refused
                    .iter()
                    .filter_map(|r| {
                        let idx = r.get("task_index")?.as_u64()? as usize;
                        ops.get(idx)?.get("feature_id")?.as_str().map(String::from)
                    })
                    .collect();
                _block(
                    result,
                    "second_setup_required",
                    msg.as_deref(),
                    &fids,
                    Some("second_setup_grip_insufficient"),
                    Some(&Value::Object(vals)),
                    None,
                )?;
                if let Some(slot) = tolerance_out.as_deref_mut() {
                    *slot = state;
                }
                if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                    **idx_slot = Some(owned_index);
                    **fid_slot = feature_id_map_local;
                }
                return Ok(());
            }
            for t in &mut ops {
                t.shift_remove("transition");
            }
            _attach_exchange(&mut ops, &stock, &config)?;
            planned.insert(
                "operations".to_string(),
                Value::Array(ops.into_iter().map(Value::Object).collect()),
            );
        }
    }

    if !_assign_tools(&mut planned, &machine, &request, result, side)? {
        if let Some(slot) = tolerance_out.as_deref_mut() {
            *slot = state;
        }
        if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
            **idx_slot = Some(owned_index);
            **fid_slot = feature_id_map_local;
        }
        return Ok(());
    }
    if _tip_direction_conflict(result)? {
        if let Some(slot) = tolerance_out.as_deref_mut() {
            *slot = state;
        }
        if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
            **idx_slot = Some(owned_index);
            **fid_slot = feature_id_map_local;
        }
        return Ok(());
    }

    // Holding elements & drill chuck chains
    {
        let holding_rows = tool_rows_by_id_arc(&machine)?;
        let inv_holders: Vec<JsonMap<String, Value>> = request
            .get("tooling")
            .and_then(|v| v.as_object())
            .and_then(|t| t.get("inventory"))
            .and_then(|v| v.as_object())
            .and_then(|i| i.get("holders"))
            .and_then(|v| v.as_array())
            .map(|a| {
                a.iter()
                    .filter_map(|h| {
                        let mut o = h.as_object()?.clone();
                        o.entry("quantity".to_string())
                            .or_insert_with(|| Value::from(0));
                        Some(o)
                    })
                    .collect()
            })
            .unwrap_or_default();
        let owned_ranges: Vec<(f64, f64)> = chuck_chains(&inv_holders, &machine)
            .into_iter()
            .filter_map(|c| {
                let r = c.get("range")?.as_array()?;
                Some((r.first()?.as_f64()?, r.get(1)?.as_f64()?))
            })
            .collect();
        let mut seen_aids = BTreeSet::new();
        let empty = JsonMap::new();
        let planned_ops: Vec<JsonMap<String, Value>> = planned
            .get("operations")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
            .unwrap_or_default();
        for task in &planned_ops {
            let Some(aid) = task.get("tool_id").and_then(|v| v.as_str()) else {
                continue;
            };
            if !seen_aids.insert(aid.to_string()) {
                continue;
            }
            let row = holding_rows.get(aid).unwrap_or(&empty);
            let mut items: Vec<JsonMap<String, Value>> = Vec::new();
            let purchase = holding_purchase(row, Some(&machine));
            if let Some(pmap) = purchase.as_object() {
                if !pmap.is_empty() {
                    items.push(purchase_item(pmap, aid));
                }
            }
            items.extend(chain_items(row, &owned_ranges, aid));
            for item in items {
                let item_tool = item.get("tool").and_then(|v| v.as_str()).unwrap_or("");
                let exists = result
                    .get("tools_to_procure")
                    .and_then(|v| v.as_array())
                    .is_some_and(|arr| {
                        arr.iter().any(|p| {
                            p.as_object()
                                .and_then(|o| o.get("tool"))
                                .and_then(|v| v.as_str())
                                == Some(item_tool)
                        })
                    });
                if exists {
                    continue;
                }
                push_json_array_item(result, "tools_to_procure", Value::Object(item));
                let has_warn = result
                    .get("warnings")
                    .and_then(|v| v.as_array())
                    .is_some_and(|arr| {
                        arr.iter().any(|w| {
                            w.as_object()
                                .and_then(|o| o.get("code"))
                                .and_then(|v| v.as_str())
                                == Some("tool_procurement_required")
                        })
                    });
                if !has_warn {
                    let msg = warning_message("tool_procurement_required").unwrap_or("");
                    let w = result_issue(
                        "tool_procurement_required",
                        "warning",
                        msg,
                        &[],
                        None,
                        None,
                        None,
                    );
                    push_json_array_item(result, "warnings", Value::Object(w));
                }
            }
        }
    }

    let planned_ops_snap: Vec<JsonMap<String, Value>> = planned
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let tapping_tasks: Vec<&JsonMap<String, Value>> = planned_ops_snap
        .iter()
        .filter(|t| t.get("strategy").and_then(|v| v.as_str()) == Some("tapping"))
        .collect();
    if !tapping_tasks.is_empty() {
        let rows = tool_rows_by_id_arc(&machine)?;
        let pool = machine.get("tool_pool").and_then(|v| v.as_object());
        let not_avail: BTreeSet<String> = pool
            .and_then(|p| p.get("not_available"))
            .and_then(|v| v.as_array())
            .map(|a| {
                a.iter()
                    .filter_map(|x| x.as_str().map(String::from))
                    .collect()
            })
            .unwrap_or_default();
        for task in &tapping_tasks {
            let tid = task.get("tool_id").and_then(|v| v.as_str()).unwrap_or("");
            let Some(holder_id) = rows
                .get(tid)
                .and_then(|r| r.get("holder_id"))
                .and_then(|v| v.as_str())
            else {
                continue;
            };
            let Some(holder) = rows.get(holder_id) else {
                continue;
            };
            let hid = holder
                .get("assembly_id")
                .and_then(|v| v.as_str())
                .unwrap_or(holder_id);
            let exists = result
                .get("tools_to_procure")
                .and_then(|v| v.as_array())
                .is_some_and(|arr| {
                    arr.iter().any(|p| {
                        p.as_object()
                            .and_then(|o| o.get("tool"))
                            .and_then(|v| v.as_str())
                            == Some(hid)
                    })
                });
            if exists {
                continue;
            }
            let reason = "The G32 tap needs a tension-compression holder and its tap adaptor.";
            let tier1 = pool
                .and_then(|p| p.get("tiers"))
                .and_then(|v| v.as_object())
                .and_then(|t| t.get(hid))
                .and_then(|v| v.as_i64())
                == Some(1);
            if pool.is_some() && not_avail.contains(hid) {
                let mut item = _not_available_purchase(
                    hid,
                    holder,
                    pool.unwrap(),
                    &format!("D2O marks this holder as not available. {reason}"),
                );
                item.insert("for_tool".to_string(), Value::String(tid.to_string()));
                push_json_array_item(result, "tools_to_procure", Value::Object(item));
            } else if holder.get("stocked").and_then(|v| v.as_bool()) == Some(false) && !tier1 {
                let mut item = JsonMap::new();
                item.insert("tool".to_string(), Value::String(hid.to_string()));
                item.insert("reason".to_string(), Value::String(reason.to_string()));
                item.insert(
                    "spec".to_string(),
                    Value::Object(_purchase_spec(holder, None)),
                );
                if pool.is_some() {
                    item.insert("source".to_string(), Value::String("catalogue".to_string()));
                    item.insert("for_tool".to_string(), Value::String(tid.to_string()));
                    let has_warn = result
                        .get("warnings")
                        .and_then(|v| v.as_array())
                        .is_some_and(|arr| {
                            arr.iter().any(|w| {
                                w.as_object()
                                    .and_then(|o| o.get("code"))
                                    .and_then(|v| v.as_str())
                                    == Some("tool_procurement_required")
                            })
                        });
                    if !has_warn {
                        let msg = warning_message("tool_procurement_required").unwrap_or("");
                        let w = result_issue(
                            "tool_procurement_required",
                            "warning",
                            msg,
                            &[],
                            None,
                            None,
                            None,
                        );
                        push_json_array_item(result, "warnings", Value::Object(w));
                    }
                }
                push_json_array_item(result, "tools_to_procure", Value::Object(item));
            }
        }
        let fids: Vec<Value> = tapping_tasks
            .iter()
            .filter_map(|t| t.get("feature_id").cloned())
            .collect();
        let w = result_issue(
            "tapping_prove_out_required",
            "warning",
            TAPPING_WARNING,
            &fids,
            None,
            None,
            None,
        );
        push_json_array_item(result, "warnings", Value::Object(w));
    }

    let mut role_probe = machine.clone();
    role_probe.insert("tip_excluded_tools".to_string(), Value::Null);
    let tool_roles: IndexMap<String, String> = tool_rows_arc(&role_probe)?
        .iter()
        .filter_map(|r| {
            Some((
                r.get("assembly_id")?.as_str()?.to_string(),
                r.get("role")?.as_str()?.to_string(),
            ))
        })
        .collect();
    let layout_code = _layout_code(&machine);
    if layout_code == "M04"
        && planned_ops_snap
            .iter()
            .any(|t| t.get("strategy").and_then(|v| v.as_str()) == Some("g76"))
    {
        let fids: Vec<String> = planned_ops_snap
            .iter()
            .filter(|t| t.get("strategy").and_then(|v| v.as_str()) == Some("g76"))
            .filter_map(|t| {
                t.get("feature_id")
                    .and_then(|v| v.as_str())
                    .map(String::from)
            })
            .collect();
        _block(
            result,
            "machine_layout_unsupported",
            Some("The machine layout turns the turret inserts with M04. The engine plans a G76 thread with M03 only."),
            &fids,
            Some("thread_spindle_m04_unsupported"),
            None,
            None,
        )?;
        if let Some(slot) = tolerance_out.as_deref_mut() {
            *slot = state;
        }
        if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
            **idx_slot = Some(owned_index);
            **fid_slot = feature_id_map_local;
        }
        return Ok(());
    }

    let prog_range: [i64; 2] = machine
        .get("program_number_range")
        .and_then(|v| v.as_array())
        .and_then(|a| Some([a.first()?.as_i64()?, a.get(1)?.as_i64()?]))
        .unwrap_or([1001, 9999]);
    let needed_programs =
        _setup_stage_groups(&planned_ops_snap)?.len() + usize::from(split.is_some());
    if (prog_range[1] - prog_range[0] + 1) < needed_programs as i64 {
        _block(
            result,
            "invalid_request",
            Some("machine.program_number_range cannot accommodate every setup program."),
            &[],
            None,
            None,
            None,
        )?;
        if let Some(slot) = tolerance_out.as_deref_mut() {
            *slot = state;
        }
        if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
            **idx_slot = Some(owned_index);
            **fid_slot = feature_id_map_local;
        }
        return Ok(());
    }

    if split.is_none() {
        let s2_loops = opts
            .second
            .as_ref()
            .map(|s| s.as_made_loops.clone())
            .unwrap_or_default();
        side.as_made = Some(AsMadeState {
            geometry: geometry.clone(),
            frame: frame.clone(),
            loops: s2_loops,
        });
    }
    if tail_use
        && tail.get("choice").and_then(|v| v.as_str()) == Some("keep")
        && tail.get("modelled").and_then(|v| v.as_bool()) != Some(true)
        && tail.get("in_bore").is_none_or(|v| v.is_null())
    {
        side.as_made_hole = true;
    }

    let mut common_request = common_request_from_plan(
        &features,
        &stock,
        &config,
        &planned,
        &machine,
        &Value::String(material.clone()),
    )?;
    if let Some(ref sec) = opts.second {
        if !sec.carried_thread_zones.is_empty() {
            common_request.insert(
                "carried_thread_zones".to_string(),
                Value::Array(
                    sec.carried_thread_zones
                        .iter()
                        .cloned()
                        .map(Value::Object)
                        .collect(),
                ),
            );
        }
    }
    // A drill point that makes the drawn cone within axial_holes.POINT_LENGTH_MATCH_MM (PT-008592): the replay does not
    // compare the box of that point (the fast check compares all but the band between the two cones).
    let point_boxes: Vec<Value> = common_request
        .get("operations")
        .and_then(|v| v.as_array())
        .into_iter()
        .flatten()
        .filter_map(|op_val| {
            let op = op_val.as_object()?;
            let pz = op.get("point_zone_zr").and_then(|v| v.as_array())?;
            if pz.is_empty() {
                return None;
            }
            let pts: Vec<(f64, f64)> = pz
                .iter()
                .filter_map(|p| {
                    let a = p.as_array()?;
                    Some((val_f64(a.first())?, val_f64(a.get(1))?))
                })
                .collect();
            if pts.is_empty() {
                return None;
            }
            let min_z = pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
            let max_z = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
            let max_r = pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
            let mut m = JsonMap::new();
            m.insert("kind".to_string(), Value::String("drill_point".to_string()));
            m.insert(
                "feature_id".to_string(),
                op.get("feature_id").cloned().unwrap_or(Value::Null),
            );
            m.insert(
                "carried_bounds_mm".to_string(),
                Value::Array(vec![
                    Value::from(min_z - 1e-3),
                    Value::from(max_z + 1e-3),
                    Value::from(0.0),
                    Value::from(max_r),
                ]),
            );
            Some(Value::Object(m))
        })
        .collect();
    if !point_boxes.is_empty() {
        let mut carried = common_request
            .get("carried_thread_zones")
            .and_then(|v| v.as_array())
            .cloned()
            .unwrap_or_default();
        carried.extend(point_boxes);
        common_request.insert("carried_thread_zones".to_string(), Value::Array(carried));
    }
    if let Some(ref w) = work {
        let mut sorted: Vec<String> = w.planned_ids.iter().cloned().collect();
        sorted.sort();
        common_request.insert(
            "corner_feature_ids".to_string(),
            Value::Array(sorted.into_iter().map(Value::String).collect()),
        );
    }
    // Clamp conservative OD roughing axial limits against the full part profile (including
    // unplanned Setup-1 shoulders, inherited bar-OD steps, and vertical rising radial walls) so
    // roughing inserts never overrun into adjacent larger-diameter shoulders or pads.
    if let Some(Value::Array(ops)) = common_request.get_mut("operations") {
        for op_val in ops.iter_mut() {
            let Some(op) = op_val.as_object_mut() else {
                continue;
            };
            if op.get("conservative_open_ends").and_then(|v| v.as_bool()) != Some(true) {
                continue;
            }
            let Some(fid) = op.get("feature_id").and_then(|v| v.as_str()) else {
                continue;
            };
            let Some(feat) = features
                .iter()
                .find(|f| f.get("feature_id").and_then(|v| v.as_str()) == Some(fid))
            else {
                continue;
            };
            let fpts = points_zr_of(feat);
            if fpts.len() < 2 {
                continue;
            }
            let feat_lo = fpts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
            let feat_hi = fpts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
            let feat_r_min = fpts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
            let feat_r_lo = fpts
                .iter()
                .filter(|p| (p.0 - feat_lo).abs() <= 1e-6)
                .map(|p| p.1)
                .fold(0.0_f64, f64::max);
            let feat_r_hi = fpts
                .iter()
                .filter(|p| (p.0 - feat_hi).abs() <= 1e-6)
                .map(|p| p.1)
                .fold(0.0_f64, f64::max);
            let Some(lims_arr) = op
                .get("conservative_axial_limits_mm")
                .and_then(|v| v.as_array())
                .filter(|a| a.len() == 2)
            else {
                continue;
            };
            let (Some(mut lim_lo), Some(mut lim_hi)) =
                (val_f64(lims_arr.first()), val_f64(lims_arr.get(1)))
            else {
                continue;
            };
            for other in &features {
                if other.get("feature_id").and_then(|v| v.as_str()) == Some(fid) {
                    continue;
                }
                if !matches!(
                    other.get("side").and_then(|v| v.as_str()),
                    Some("od" | "radial_wall")
                ) {
                    continue;
                }
                let op_pts = points_zr_of(other);
                for w in op_pts.windows(2) {
                    let (a, b) = (w[0], w[1]);
                    let seg_r_max = a.1.max(b.1);
                    if seg_r_max <= feat_r_min + 1e-6 {
                        continue;
                    }
                    let (z0, z1) = if a.0 <= b.0 { (a.0, b.0) } else { (b.0, a.0) };
                    if z0 < feat_lo - 1e-6
                        || ((z0 - feat_lo).abs() <= 1e-6
                            && (z1 - feat_lo).abs() <= 1e-6
                            && seg_r_max > feat_r_lo + 1e-6)
                    {
                        lim_lo = lim_lo.max(z1.min(feat_lo));
                    }
                    if z1 > feat_hi + 1e-6
                        || ((z0 - feat_hi).abs() <= 1e-6
                            && (z1 - feat_hi).abs() <= 1e-6
                            && seg_r_max > feat_r_hi + 1e-6)
                    {
                        lim_hi = lim_hi.min(z0.max(feat_hi));
                    }
                }
            }
            if lim_lo < lim_hi - 1e-6 {
                op.insert(
                    "conservative_axial_limits_mm".to_string(),
                    Value::Array(vec![Value::from(lim_lo), Value::from(lim_hi)]),
                );
            }
        }
    }
    // Also guard non-conservative OD roughing ops (such as axial-window wedge cleanup after
    // conservative roughing) whose insert nose/body leftward extent could cross a rising
    // shoulder wall behind an adjacent small corner fillet (e.g. R0.39 fillet before Z-55 wall
    // with an R0.40 VBMT insert on PT-010086).
    let tools_by_id: IndexMap<String, f64> = common_request
        .get("resources")
        .and_then(|r| r.get("tools"))
        .or_else(|| common_request.get("tools"))
        .and_then(|v| v.as_array())
        .into_iter()
        .flatten()
        .filter_map(|tv| {
            let tc: ToolContract = serde_json::from_value(tv.clone()).ok()?;
            let poly = crate::turning_strategies::cutting_polygon(&tc).ok()?;
            let min_z = poly.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
            let left_ext = if min_z.is_finite() { (-min_z).max(0.0) } else { 0.0 };
            Some((tc.tool_id, left_ext))
        })
        .collect();
    if let Some(Value::Array(ops)) = common_request.get_mut("operations") {
        for op_val in ops.iter_mut() {
            let Some(op) = op_val.as_object_mut() else {
                continue;
            };
            if op.get("conservative_open_ends").and_then(|v| v.as_bool()) == Some(true)
                || op.get("strategy").and_then(|v| v.as_str()) != Some("profile")
            {
                continue;
            }
            let is_finish_only = op.get("finish_only").and_then(|v| v.as_bool()) == Some(true);
            let Some(fid) = op.get("feature_id").and_then(|v| v.as_str()) else {
                continue;
            };
            let Some(feat) = features
                .iter()
                .find(|f| f.get("feature_id").and_then(|v| v.as_str()) == Some(fid))
            else {
                continue;
            };
            if feat.get("side").and_then(|v| v.as_str()) != Some("od") {
                continue;
            }
            let fpts = points_zr_of(feat);
            if fpts.len() < 2 || fpts[0].0 <= fpts.last().unwrap().0 + 1e-6 {
                continue;
            }
            let Some(tool_id) = op.get("tool_id").and_then(|v| v.as_str()) else {
                continue;
            };
            let left_ext = tools_by_id.get(tool_id).copied().unwrap_or(0.0);
            if left_ext <= 1e-6 {
                continue;
            }
            let feat_lo = fpts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
            let feat_hi = fpts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
            let feat_r_lo = fpts
                .iter()
                .filter(|p| (p.0 - feat_lo).abs() <= 1e-6)
                .map(|p| p.1)
                .fold(0.0_f64, f64::max);
            let leave = val_f64(
                op.get("cutting")
                    .and_then(|c| c.get("finish_allowance_mm"))
                    .or_else(|| op.get("finish_allowance_mm")),
            )
            .unwrap_or(0.0);
            let mut nearest_wall: Option<(f64, f64)> = None;
            for other in &features {
                if other.get("feature_id").and_then(|v| v.as_str()) == Some(fid) {
                    continue;
                }
                if !matches!(
                    other.get("side").and_then(|v| v.as_str()),
                    Some("od" | "radial_wall")
                ) {
                    continue;
                }
                for w in points_zr_of(other).windows(2) {
                    let (a, b) = (w[0], w[1]);
                    let seg_r_max = a.1.max(b.1);
                    if seg_r_max <= feat_r_lo + leave + 1e-6 {
                        continue;
                    }
                    let (z0, z1) = if a.0 <= b.0 { (a.0, b.0) } else { (b.0, a.0) };
                    // Vertical rising shoulder behind `feat_lo` (e.g. immediately following a
                    // small corner fillet whose axial width is less than `left_ext`).
                    if (z1 - z0).abs() <= 1e-6
                        && z0 <= feat_lo + 1e-6
                        && feat_lo - z0 < left_ext + 0.1
                    {
                        nearest_wall = Some(match nearest_wall {
                            Some((cz, cr)) if cz > z0 + 1e-9 => (cz, cr),
                            Some((cz, cr)) if (cz - z0).abs() <= 1e-9 => (cz, cr.max(seg_r_max)),
                            _ => (z0, seg_r_max),
                        });
                    }
                }
            }
            let Some((wall_z, wall_r_max)) = nearest_wall else {
                continue;
            };
            if is_finish_only {
                // On a finish contour whose nose radius meets a rising shoulder right behind a
                // small tangent fillet, clamp the contour's back end strictly in front of `wall_z`
                // and pull off diagonally before lifting radially.
                if (wall_z + left_ext) > feat_lo - 0.02
                    && op.get("conservative_axial_limits_mm").is_none()
                {
                    op.insert(
                        "conservative_axial_limits_mm".to_string(),
                        Value::Array(vec![Value::from(wall_z), Value::from(feat_hi)]),
                    );
                    op.insert("exit_forward".to_string(), Value::Bool(true));
                }
                continue;
            }
            // Keep the roughing insert's leftmost edge strictly in front of the rising shoulder wall.
            let safe_z_min = wall_z + 0.05 + left_ext;
                if safe_z_min <= feat_lo + 1e-6 || safe_z_min >= feat_hi - 1e-6 {
                    continue;
                }
                if let Some(Value::Array(wins)) = op.get_mut("axial_windows_mm") {
                    let mut clamped: Vec<Value> = Vec::with_capacity(wins.len());
                    for w in wins.iter() {
                        if let Some(arr) = w.as_array().filter(|a| a.len() == 2) {
                            if let (Some(w0), Some(w1)) =
                                (val_f64(arr.first()), val_f64(arr.get(1)))
                            {
                                let n0 = w0.max(safe_z_min);
                                if n0 < w1 - 1e-6 {
                                    clamped.push(Value::Array(vec![
                                        Value::from(n0),
                                        Value::from(w1),
                                    ]));
                                }
                            }
                        }
                    }
                    if !clamped.is_empty() {
                        *wins = clamped;
                    }
                } else {
                    op.insert(
                        "axial_windows_mm".to_string(),
                        Value::Array(vec![Value::Array(vec![
                            Value::from(safe_z_min),
                            Value::from(feat_hi + 1000.0),
                        ])]),
                    );
                }
            }
        }
    common_request.insert("cutting_material".to_string(), material_spec.clone());
    if tail_use {
        if let Some(cs) = tail.get("centre_spec") {
            common_request.insert("tailstock_centre".to_string(), cs.clone());
        }
    }

    let tool_map: IndexMap<String, JsonMap<String, Value>> = result
        .get("tools")
        .and_then(|v| v.as_array())
        .map(|a| {
            a.iter()
                .filter_map(|v| {
                    let o = v.as_object()?;
                    Some((o.get("tool_key")?.as_str()?.to_string(), o.clone()))
                })
                .collect()
        })
        .unwrap_or_default();
    let feature_map: IndexMap<String, JsonMap<String, Value>> = features
        .iter()
        .filter_map(|f| Some((f.get("feature_id")?.as_str()?.to_string(), f.clone())))
        .collect();
    let max_f_z = features
        .iter()
        .flat_map(points_zr_of)
        .map(|p| p.0)
        .fold(f64::NEG_INFINITY, f64::max);
    let mut front_zs = vec![max_f_z];
    if let Some(fz) = val_f64(tail.get("front_z_mm")) {
        front_zs.push(fz);
    }

    let op_offset = opts.second.as_ref().map_or(0, |s| s.op_offset);
    let env_max_rpm = machine
        .get("envelope")
        .and_then(|v| v.as_object())
        .and_then(|e| e.get("max_spindle_rpm"))
        .cloned()
        .unwrap_or(Value::Null);

    for (index, task) in planned_ops_snap.iter().enumerate() {
        let fid = task
            .get("feature_id")
            .and_then(|v| v.as_str())
            .unwrap_or("");
        let empty = JsonMap::new();
        let feature = feature_map.get(fid).unwrap_or(&empty);
        let strategy = task.get("strategy").and_then(|v| v.as_str()).unwrap_or("");
        let mut kind = match strategy {
            "parting" => Some("part_off"),
            "drilling" => Some("drill"),
            "boring" => Some("id_rough"),
            "groove" => {
                if feature.get("side").and_then(|v| v.as_str()) == Some("id") {
                    Some("groove_id")
                } else {
                    Some("groove_od")
                }
            }
            _ => None,
        }
        .unwrap_or_else(|| match feature.get("side").and_then(|v| v.as_str()) {
            Some("radial_wall") => "face",
            Some("id") => "id_rough",
            _ => "od_rough",
        })
        .to_string();
        if let Some(okind) = task.get("operation_kind").and_then(|v| v.as_str()) {
            kind = okind.to_string();
        }
        if kind == "od_finish" && _front_face_only(task, &feature_map, &front_zs) {
            kind = "face".to_string();
        }
        let oid = format!("op{}", index + 1 + op_offset);
        let cutting = task
            .get("cutting")
            .and_then(|v| v.as_object())
            .cloned()
            .unwrap_or_default();
        let tid = task.get("tool_id").and_then(|v| v.as_str()).unwrap_or("");
        let role = tool_roles.get(tid).map(String::as_str).unwrap_or("");
        let spindle_code = operation_code(role, &layout_code);
        let t_entry = tool_map.get(tid);
        let mut op_row = JsonMap::new();
        op_row.insert("op_id".to_string(), Value::String(oid.clone()));
        op_row.insert("setup_id".to_string(), Value::String("turning".to_string()));
        op_row.insert("kind".to_string(), Value::String(kind));
        op_row.insert("tool_key".to_string(), Value::String(tid.to_string()));
        op_row.insert(
            "station".to_string(),
            t_entry
                .and_then(|t| t.get("station"))
                .cloned()
                .unwrap_or(Value::Null),
        );
        op_row.insert(
            "suggested_free_station".to_string(),
            t_entry
                .and_then(|t| t.get("suggested_free_station"))
                .cloned()
                .unwrap_or(Value::Null),
        );
        op_row.insert("spindle_direction".to_string(), Value::String(spindle_code));
        let sp_max = if strategy == "tapping" {
            cutting.get("max_rpm").cloned().unwrap_or(Value::Null)
        } else {
            env_max_rpm.clone()
        };
        op_row.insert(
            "spindle".to_string(),
            serde_json::json!({
                "mode": "rpm",
                "rpm": cutting.get("rpm").cloned().unwrap_or(Value::Null),
                "vc_m_min": Value::Null,
                "max_rpm": sp_max,
            }),
        );
        op_row.insert(
            "feed_mm_rev".to_string(),
            cutting.get("feed").cloned().unwrap_or(Value::Null),
        );
        op_row.insert(
            "pitch_mm".to_string(),
            task.get("pitch_mm").cloned().unwrap_or(Value::Null),
        );
        op_row.insert(
            "doc_mm".to_string(),
            cutting
                .get("radial_step_mm")
                .cloned()
                .unwrap_or(Value::Null),
        );
        op_row.insert("cycle_time_s".to_string(), Value::Null);
        op_row.insert(
            "cutting_power_kw".to_string(),
            cutting
                .get("cutting_power_kw")
                .cloned()
                .unwrap_or(Value::Null),
        );
        op_row.insert(
            "notes".to_string(),
            task.get("notes")
                .cloned()
                .unwrap_or_else(|| Value::Array(Vec::new())),
        );
        op_row.insert(
            "cutting_data".to_string(),
            cutting.get("cutting_data").cloned().unwrap_or(Value::Null),
        );
        op_row.insert(
            "finish_allowance_mm".to_string(),
            cutting
                .get("finish_allowance_mm")
                .cloned()
                .unwrap_or_else(|| Value::from(0.0)),
        );
        if strategy == "tapping" {
            if let Some(tp) = task.get("tapping_plan") {
                op_row.insert("tapping".to_string(), tp.clone());
            }
        }
        if strategy == "g76" {
            if let Some(t) = task.get("thread").and_then(|v| v.as_object()) {
                if let Some(spec) = t.get("spec").and_then(|v| v.as_object()) {
                    let zs = val_f64(t.get("z_start")).unwrap_or(0.0);
                    let ze = val_f64(t.get("z_end")).unwrap_or(0.0);
                    op_row.insert(
                        "thread".to_string(),
                        serde_json::json!({
                            "designation": spec.get("designation").cloned().unwrap_or(Value::Null),
                            "form": spec.get("form").and_then(|v| v.as_str()).unwrap_or("metric"),
                            "profile_angle_deg": val_f64(spec.get("profile_angle_deg")).unwrap_or(60.0),
                            "pitch_mm": spec.get("pitch_mm").cloned().unwrap_or(Value::Null),
                            "major_diameter_mm": spec.get("major_mm").cloned().unwrap_or(Value::Null),
                            "minor_diameter_mm": spec.get("minor_mm").cloned().unwrap_or(Value::Null),
                            "hand": t.get("hand").and_then(|v| v.as_str()).unwrap_or("right"),
                            "z_from_mm": ze,
                            "z_to_mm": zs,
                            "length_mm": py_round(zs - ze, 6),
                            "passes": task.get("g76_passes").cloned().unwrap_or(Value::Null),
                        }),
                    );
                }
            }
        }
        if let Some(tb) = task
            .get("tailstock_before")
            .filter(|v| !v.is_null() && *v != &Value::Bool(false))
        {
            op_row.insert("tailstock_before".to_string(), tb.clone());
        }
        // Propagate exact plunge depth on axial center-drill / drilling tasks so downstream
        // ClearNC translation never falls back to a shallow heuristic spot depth.
        if matches!(
            op_row.get("kind").and_then(|v| v.as_str()),
            Some("center_drill" | "centre_drill" | "spot_drill")
        ) {
            let depth_opt = val_f64(task.get("depth_mm"))
                .filter(|&d| d > 0.0)
                .or_else(|| {
                    let entry = val_f64(task.get("entry_z_mm"))?;
                    let tip = val_f64(task.get("tip_end_z_mm"))?;
                    // `entry_z_mm` carries a 2.0 mm rapid approach clearance above the front face.
                    let face = entry - 2.0;
                    let d = (face - tip).abs();
                    (d > 0.0).then_some(d)
                });
            if let Some(d) = depth_opt {
                op_row.insert("depth_mm".to_string(), Value::from(py_round(d, 6)));
            }
        }
        // Propagate exact plunge depth on flat-bottom drilling operations (critical for raised
        // central stop bosses inside blind bores so ClearNC stops strictly at the boss top face).
        let datum_z = if max_f_z.is_finite() { max_f_z } else { 0.0 };
        if task
            .get("flat_bottom_finish")
            .and_then(|v| v.as_bool())
            == Some(true)
        {
            if let Some(z_end) = val_f64(task.get("full_diameter_end_z_mm")) {
                let d = (datum_z - z_end).abs();
                if d > 0.0 {
                    op_row.insert("depth_mm".to_string(), Value::from(py_round(d, 6)));
                }
            }
            op_row.insert("flat_bottom_finish".to_string(), Value::Bool(true));
        }
        // Propagate face-grooving pocket bounds so downstream ClearNC emits a native axial
        // `groove (side: face)` cycle rather than a radial OD groove.
        if strategy == "face_groove" {
            let pocket_src = task
                .get("face_groove_pocket")
                .and_then(|v| v.as_object())
                .unwrap_or(feature);
            if let (Some(z0), Some(z1), Some(r_in), Some(r_out)) = (
                val_f64(pocket_src.get("z0_mm")),
                val_f64(pocket_src.get("z1_mm")),
                val_f64(pocket_src.get("r_in_mm")),
                val_f64(pocket_src.get("r_out_mm")),
            ) {
                let mut fg = JsonMap::new();
                fg.insert(
                    "z_face_mm".to_string(),
                    Value::from(py_round(z1 - datum_z, 6)),
                );
                fg.insert(
                    "z_end_mm".to_string(),
                    Value::from(py_round(z0 - datum_z, 6)),
                );
                fg.insert(
                    "inner_diameter_mm".to_string(),
                    Value::from(py_round(2.0 * r_in, 6)),
                );
                fg.insert(
                    "outer_diameter_mm".to_string(),
                    Value::from(py_round(2.0 * r_out, 6)),
                );
                fg.insert(
                    "width_mm".to_string(),
                    Value::from(py_round(r_out - r_in, 6)),
                );
                fg.insert("depth_mm".to_string(), Value::from(py_round(z1 - z0, 6)));
                if let Some(arr) = task.get("boss_wall_zr_mm").and_then(|v| v.as_array()) {
                    let shifted: Vec<Value> = arr
                        .iter()
                        .filter_map(|p| {
                            let pa = p.as_array()?;
                            let pz = val_f64(pa.first())?;
                            let pr = val_f64(pa.get(1))?;
                            Some(Value::Array(vec![
                                Value::from(py_round(pz - datum_z, 6)),
                                Value::from(py_round(pr, 6)),
                            ]))
                        })
                        .collect();
                    if shifted.len() >= 2 {
                        fg.insert("boss_wall_zr_mm".to_string(), Value::Array(shifted));
                    }
                }
                op_row.insert("face_groove".to_string(), Value::Object(fg));
            }
        }
        push_json_array_item(result, "operations", Value::Object(op_row));

        if matches!(strategy, "g76" | "tapping") {
            if let Some(thread) = task.get("thread").and_then(|v| v.as_object()) {
                for q in &modeled_qualified {
                    if super::part_03::_thread_makes_modeled(thread, q) {
                        if let Some(qfid) = q.get("feature_id").and_then(|v| v.as_str()) {
                            if let Some(Value::Array(rfeats)) = result.get_mut("features") {
                                if let Some(Value::Object(row)) = rfeats.iter_mut().find(|r| {
                                    r.as_object()
                                        .and_then(|o| o.get("feature_id"))
                                        .and_then(|v| v.as_str())
                                        == Some(qfid)
                                }) {
                                    push_json_array_item(
                                        row,
                                        "covered_by",
                                        Value::String(oid.clone()),
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }

        let cov_ids: BTreeSet<String> = task
            .get("covered_feature_ids")
            .and_then(|v| v.as_array())
            .map(|a| {
                a.iter()
                    .filter_map(|x| x.as_str().map(String::from))
                    .collect()
            })
            .unwrap_or_default();
        if let Some(Value::Array(rfeats)) = result.get_mut("features") {
            for f_v in rfeats.iter_mut() {
                if let Some(f) = f_v.as_object_mut() {
                    let ffid = f.get("feature_id").and_then(|v| v.as_str()).unwrap_or("");
                    let linked = modeled_relief_aliases
                        .get(ffid)
                        .map(String::as_str)
                        .unwrap_or(ffid);
                    if linked == fid || cov_ids.contains(linked) {
                        push_json_array_item(f, "covered_by", Value::String(oid.clone()));
                    }
                }
            }
        }
    }

    if let Some(ref mut st) = state {
        let mut res_ops: Vec<JsonMap<String, Value>> = result
            .get("operations")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
            .unwrap_or_default();
        st.annotate_operations(&mut res_ops, &planned_ops_snap);
        result.insert(
            "operations".to_string(),
            Value::Array(res_ops.into_iter().map(Value::Object).collect()),
        );
    }

    let stock_grip_d = result
        .get("stock")
        .and_then(|v| v.as_object())
        .and_then(|s| s.get("across_flats_mm").or_else(|| s.get("diameter_mm")))
        .cloned()
        .unwrap_or(Value::Null);
    let stock_grip_l = val_f64(
        result
            .get("stock")
            .and_then(|v| v.as_object())
            .and_then(|s| s.get("grip_mm")),
    )
    .unwrap_or(0.0);
    let stock_len = val_f64(
        result
            .get("stock")
            .and_then(|v| v.as_object())
            .and_then(|s| s.get("length_mm")),
    )
    .unwrap_or(0.0);
    let op_ids: Vec<Value> = result
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|a| {
            a.iter()
                .filter_map(|o| o.as_object()?.get("op_id").cloned())
                .collect()
        })
        .unwrap_or_default();

    let mut setup_row = serde_json::json!({
        "setup_id": "turning",
        "workholding": {
            "type": "3_jaw_chuck",
            "jaws": "unconfirmed",
            "grip_diameter_mm": stock_grip_d,
            "grip_length_mm": stock_grip_l,
            "stick_out_mm": stock_len - stock_grip_l
        },
        "tailstock": tail_use,
        "work_offset": "G54",
        "frame": result.get("part_frame").cloned().unwrap_or(Value::Null),
        "operation_ids": op_ids,
    });
    if let Some(ref sec) = opts.second {
        if let Some(s) = setup_row.as_object_mut() {
            s.insert("work_offset".to_string(), Value::String("G55".to_string()));
            s.insert(
                "workholding".to_string(),
                Value::Object(_second_setup_workholding(sec)),
            );
            s.insert("stock".to_string(), Value::Object(sec.stock_row.clone()));
        }
    } else if let Some(ref sp) = split {
        if let Some(ref grip1) = sp.setup1_grip {
            if let Some(wh) = setup_row
                .as_object_mut()
                .and_then(|s| s.get_mut("workholding"))
                .and_then(|v| v.as_object_mut())
            {
                let g1_len = val_f64(grip1.get("length_mm")).unwrap_or(0.0);
                wh.insert("jaws".to_string(), Value::String("soft".to_string()));
                wh.insert("grip_length_mm".to_string(), Value::from(g1_len));
                wh.insert("grip_surface".to_string(), Value::String("bar".to_string()));
                wh.insert(
                    "stick_out_mm".to_string(),
                    Value::from(py_round(stock_len - g1_len, 6)),
                );
                wh.insert(
                    "soft_jaws".to_string(),
                    grip1.get("soft_jaws").cloned().unwrap_or(Value::Null),
                );
                wh.insert(
                    "grip_check".to_string(),
                    sp.setup1_grip_check
                        .clone()
                        .map(Value::Object)
                        .unwrap_or(Value::Null),
                );
                wh.insert(
                    "clamp_force_checked".to_string(),
                    Value::Bool(sp.setup1_grip_check.is_some()),
                );
            }
        }
    }
    result.insert("setups".to_string(), Value::Array(vec![setup_row]));
    if tail_use {
        _tailstock_result(result, &tail)?;
    }

    // Decision-point hooks (for lathe_cam::feasibility and v1_engine::DECIDED).
    if let Some(cb) = active_decision_hook() {
        let mut idx_tmp = GeometryIndex::__init__(&original_geometry);
        idx_tmp.add_face_features(&owned_index.face_features_rows);
        for (sec, feats) in &owned_index.sections {
            idx_tmp.add_section(sec, feats);
        }
        let captured_ig = CapturedIssueGeometry {
            geometry: Arc::new(original_geometry.clone()),
            faces: idx_tmp.faces,
            final_faces: idx_tmp.final_faces,
            feature_id_map: feature_id_map_local.clone(),
        };
        let mut snap_vals = JsonMap::new();
        snap_vals.insert("result".to_string(), Value::Object(result.clone()));
        snap_vals.insert("planned".to_string(), Value::Object(planned.clone()));
        snap_vals.insert(
            "common_request".to_string(),
            Value::Object(common_request.clone()),
        );
        snap_vals.insert(
            "features".to_string(),
            Value::Array(features.iter().cloned().map(Value::Object).collect()),
        );
        snap_vals.insert(
            "inherited_ids".to_string(),
            Value::Array(inherited_ids.iter().cloned().map(Value::String).collect()),
        );
        snap_vals.insert("tail".to_string(), Value::Object(tail.clone()));
        snap_vals.insert(
            "nonturning".to_string(),
            Value::Array(nonturning.iter().cloned().map(Value::Object).collect()),
        );
        snap_vals.insert("machine".to_string(), Value::Object(machine.clone()));
        snap_vals.insert("config".to_string(), Value::Object(config.clone()));
        snap_vals.insert("material_spec".to_string(), material_spec.clone());
        let mut alias_obj = JsonMap::new();
        for (k, v) in &modeled_relief_aliases {
            alias_obj.insert(k.clone(), Value::String(v.clone()));
        }
        snap_vals.insert(
            "modeled_relief_aliases".to_string(),
            Value::Object(alias_obj),
        );
        snap_vals.insert(
            "target_volume".to_string(),
            target_volume.map(Value::from).unwrap_or(Value::Null),
        );
        snap_vals.insert("stock".to_string(), Value::Object(stock.clone()));
        snap_vals.insert(
            "split".to_string(),
            if let Some(ref sp) = split {
                let mut sp_obj = JsonMap::new();
                sp_obj.insert("kind".to_string(), Value::String(sp.kind.clone()));
                sp_obj.insert("limits".to_string(), Value::Object(sp.limits.clone()));
                sp_obj.insert("grip".to_string(), Value::Object(sp.grip.clone()));
                sp_obj.insert(
                    "zones".to_string(),
                    Value::Array(sp.zones.iter().cloned().map(Value::Object).collect()),
                );
                sp_obj.insert(
                    "bore_zones".to_string(),
                    Value::Array(sp.bore_zones.iter().cloned().map(Value::Object).collect()),
                );
                sp_obj.insert(
                    "zone".to_string(),
                    sp.zone.clone().map(Value::Object).unwrap_or(Value::Null),
                );
                sp_obj.insert(
                    "outside".to_string(),
                    sp.outside.clone().map(Value::Object).unwrap_or(Value::Null),
                );
                sp_obj.insert(
                    "features".to_string(),
                    Value::Array(sp.features.iter().cloned().map(Value::Object).collect()),
                );
                sp_obj.insert(
                    "final_features".to_string(),
                    Value::Array(
                        sp.final_features
                            .iter()
                            .cloned()
                            .map(Value::Object)
                            .collect(),
                    ),
                );
                sp_obj.insert("reverse".to_string(), Value::Bool(sp.reverse));
                Value::Object(sp_obj)
            } else {
                Value::Null
            },
        );
        snap_vals.insert(
            "work".to_string(),
            if let Some(ref wk) = work {
                let mut wk_obj = JsonMap::new();
                wk_obj.insert(
                    "features".to_string(),
                    Value::Array(wk.features.iter().cloned().map(Value::Object).collect()),
                );
                wk_obj.insert(
                    "planned_ids".to_string(),
                    Value::Array(wk.planned_ids.iter().cloned().map(Value::String).collect()),
                );
                Value::Object(wk_obj)
            } else {
                Value::Null
            },
        );
        snap_vals.insert(
            "second".to_string(),
            if opts.second.is_some() {
                Value::Bool(true)
            } else {
                Value::Null
            },
        );
        snap_vals.insert("request".to_string(), Value::Object(request.clone()));
        snap_vals.insert(
            "max_tier".to_string(),
            max_tier.map(Value::from).unwrap_or(Value::Null),
        );
        let mut s1_err: Option<ScError> = None;
        let (s1_shape, s1_sec) = if let Some(ref sp) = split {
            let (t1, s1) = sp
                .setup1_target
                .as_ref()
                .map(|(g, s)| (g, s))
                .unwrap_or((&sp.geometry, &sp.section));
            // `target1.shape`: a SectionTarget forwards `shape` to its 3D geometry (SectionTarget.__getattr__).
            // The error of the 3D geometry raises in `_attempt` (feasibility), so it is kept.
            let t1_3d = match geometry_3d(t1) {
                Ok(g) => Some(g),
                Err(e) => {
                    s1_err = Some(e);
                    None
                }
            };
            (
                t1_3d
                    .as_deref()
                    .and_then(|g| extract_shape(g).ok().cloned()),
                Some(s1.to_dict()),
            )
        } else {
            (None, None)
        };
        let snap = DecisionSnapshot {
            values: snap_vals,
            tolerance_state: state.clone(),
            issue_geometry: Some(captured_ig),
            setup1_target_shape: s1_shape,
            setup1_target_error: s1_err,
            setup1_section_dict: s1_sec,
            split_state: split.clone(),
            work_state: work.clone(),
        };
        if cb(snap) {
            return Err(V1ControlError::Decided);
        }
    }
    if has_decided_hook() {
        let snap = DecidedSnapshot {
            result: result.clone(),
            planned: planned.clone(),
            common_request: common_request.clone(),
            features: features.clone(),
            feature_map: feature_map.clone(),
            inherited_ids: inherited_ids.clone(),
            tail: tail.clone(),
            threads: threads.clone(),
            knurls: knurls.clone(),
            nonturning: nonturning.clone(),
            hex_geometry: hex_geometry.clone(),
            split: split.clone(),
            work: work.clone(),
            second: opts.second.as_deref().cloned(),
            machine: machine.clone(),
            config: config.clone(),
            material_spec: material_spec.clone(),
            modeled_relief_aliases: modeled_relief_aliases.clone(),
            target_volume,
            geometry: geometry.clone(),
            planning_geometry: planning_geometry.clone(),
            original_geometry: original_geometry.clone(),
            request: request.clone(),
            max_tier,
        };
        if fire_decided_hook(snap) {
            return Err(V1ControlError::Decided);
        }
    }

    let fast = _fast_quote_eligible(
        &request,
        &common_request,
        &tail,
        &threads,
        &knurls,
        &nonturning,
        hex_geometry.as_ref(),
    );
    if split.is_some() || opts.second.is_some() {
        provisional = None;
    }

    let mut home: IndexMap<String, f64> = IndexMap::new();
    let home_r = val_f64(
        config
            .get("provisional")
            .and_then(|v| v.as_object())
            .and_then(|p| p.get("exchange_radius_mm"))
            .and_then(|v| v.as_object())
            .and_then(|d| d.get("value")),
    )
    .unwrap_or(120.0);
    let home_z = val_f64(
        config
            .get("provisional")
            .and_then(|v| v.as_object())
            .and_then(|p| p.get("exchange_length_mm"))
            .and_then(|v| v.as_object())
            .and_then(|d| d.get("value")),
    )
    .unwrap_or(120.0);
    home.insert("R".to_string(), home_r);
    home.insert("Z".to_string(), home_z);

    let bar = split.as_ref().is_none_or(|sp| sp.layout.is_none())
        && opts.second.is_none()
        && common_request.get("route").and_then(|v| v.as_str()) == Some("bar")
        && matches!(
            common_request
                .get("stock")
                .and_then(|v| v.as_object())
                .and_then(|s| s.get("kind"))
                .and_then(|v| v.as_str()),
            Some("cylinder" | "hex_bar")
        );

    let mut planned_run: Option<JsonMap<String, Value>> = None;
    for attempt in 0..2 {
        if provisional.is_some() || fast || (bar && attempt == 0) {
            match _plan_only_run(&geometry, &common_request, planning_geometry.as_ref()) {
                Ok(pr) => planned_run = Some(pr),
                Err(exc) => {
                    if std::env::var("LATHE_FAST_DEBUG").is_ok_and(|s| !s.is_empty()) {
                        eprintln!("plan-only run failed: {exc:?}");
                    }
                    planned_run = None;
                }
            }
        }
        if attempt > 0 || !bar || planned_run.is_none() {
            break;
        }
        let added = _jaw_stick_out(
            result,
            &mut common_request,
            planned_run.as_ref().unwrap(),
            &machine,
            &request,
        )?;
        if added == 0.0 {
            break;
        }
        planned_run = None;
    }
    if provisional.is_none() && !fast {
        planned_run = None;
    }

    if _jaw_stick_out_changes_tailstock(result, &mut tail, jaw_clearance)? {
        side.jaw_restart_mm = val_f64(
            result
                .get("stock")
                .and_then(|v| v.as_object())
                .and_then(|s| s.get("jaw_clearance_mm")),
        );
        if let Some(slot) = tolerance_out.as_deref_mut() {
            *slot = state;
        }
        if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
            **idx_slot = Some(owned_index);
            **fid_slot = feature_id_map_local;
        }
        return Ok(());
    }

    let common_stock_snap = common_request
        .get("stock")
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    let mut jaws = _jaw_fixtures(result, &request, &machine, &common_stock_snap);

    if let (Some(prov_cb), Some(ref pr)) = (provisional.as_deref_mut(), planned_run.as_ref()) {
        if let Ok(Some(val)) = _provisional_result(
            result,
            &geometry,
            &common_request,
            &planned,
            &machine,
            &home,
            planning_geometry.as_ref(),
            _tailstock_stop_s(&tail),
            Some(pr),
            None,
        ) {
            prov_cb(&val);
        }
    }

    if fast {
        if let Some(ref pr) = planned_run {
            report(&mut progress, "simulate", 45.0)?;
            let fast_ok = _fast_quote(
                result,
                side,
                pr,
                &common_request,
                &planned,
                &machine,
                &home,
                &material_spec,
                &feature_map,
                &inherited_ids,
                &geometry,
                planning_geometry.as_ref(),
                _tailstock_stop_s(&tail),
                if opts.second.is_none() {
                    output_dir
                } else {
                    None
                },
                &nonturning,
                target_volume,
                Some(&modeled_relief_aliases),
                work.as_ref(),
                split.as_ref(),
                opts.second.is_some(),
                jaws.as_ref(),
            )?;
            if fast_ok {
                let fast_tools = _planned_tools(pr)?;
                _tool_references(result, fast_tools.values());
                if _tip_direction_conflict(result)? {
                    result.insert("verdict".to_string(), Value::String("blocked".to_string()));
                    if let Some(slot) = tolerance_out.as_deref_mut() {
                        *slot = state;
                    }
                    if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                        **idx_slot = Some(owned_index);
                        **fid_slot = feature_id_map_local;
                    }
                    return Ok(());
                }
                let cspecs: Vec<JsonMap<String, Value>> = common_request
                    .get("corner_specs")
                    .and_then(|v| v.as_array())
                    .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
                    .unwrap_or_default();
                _as_made_corners(result, side, &cspecs, &fast_tools, None);
                // section_profile_v1 (pure 2D meridian profile — attach in fast_quote mode too so
                // downstream ClearNC translation and HMI always receive exact OD/ID segments).
                {
                    let rfeats: Vec<JsonMap<String, Value>> = result
                        .get("features")
                        .and_then(|v| v.as_array())
                        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
                        .unwrap_or_default();
                    let rops: Vec<JsonMap<String, Value>> = result
                        .get("operations")
                        .and_then(|v| v.as_array())
                        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
                        .unwrap_or_default();
                    if let Some(prof) =
                        build_section_profile(&profile_features, &threads, &rfeats, &rops)
                    {
                        result.insert("section_profile".to_string(), Value::Object(prof));
                    }
                }
                if let Some(ref sp) = split {
                    if only_milling_handoff_blockers(result) {
                        report(&mut progress, "second_setup", 60.0)?;
                        let (target1, section1) = sp
                            .setup1_target
                            .as_ref()
                            .map(|(g, s)| (g, s))
                            .unwrap_or((&sp.geometry, &sp.section));
                        let s1_specs = _setup1_corner_specs(&cspecs, sp);
                        let loops1 = _corner_loops(&s1_specs, &fast_tools, None);
                        let t1_3d = geometry_3d(target1)?;
                        let t1_shape = extract_shape(&t1_3d)?;
                        let sec1_dict = section1.to_dict();
                        let mut final_faces_local: Option<IndexMap<String, Vec<i64>>> = None;
                        let _ = _run_second_setup(
                            step_path,
                            &request,
                            result,
                            side,
                            progress.as_deref_mut(),
                            output_dir,
                            sp,
                            t1_shape,
                            max_tier,
                            cache,
                            Some(&sec1_dict),
                            &[],
                            None,
                            loops1.as_deref(),
                            &opts.handoff,
                            &mut final_faces_local,
                        )?;
                        if let Some((_, _, ff_slot)) = issue_geometry_out.as_mut() {
                            **ff_slot = final_faces_local;
                        }
                        if let Some(Value::Array(devs)) = result.get_mut("deviations") {
                            let m_rows = tool_rows_arc(&machine)?;
                            let relief_blades =
                                crate::part_grooves::groove_blades(&m_rows, &plan_material);
                            for dv in devs.iter_mut() {
                                if let Some(d) = dv.as_object_mut() {
                                    if d.get("setup_id").and_then(Value::as_str)
                                        == Some("second_setup")
                                        && d.get("kind").and_then(Value::as_str)
                                            == Some("internal_corner_radius")
                                    {
                                        let (avail, reason) =
                                            crate::part_grooves::relief_groove_availability(
                                                d,
                                                &sp.final_features,
                                                &relief_blades,
                                            );
                                        d.insert(
                                            "relief_groove_available".to_string(),
                                            Value::Bool(avail),
                                        );
                                        d.insert(
                                            "relief_groove_unavailable_reason".to_string(),
                                            reason.map(Value::String).unwrap_or(Value::Null),
                                        );
                                    }
                                }
                            }
                        }
                        _append_setup_2_view(result, side, output_dir);
                        let has_blks = result
                            .get("blockers")
                            .and_then(|v| v.as_array())
                            .is_some_and(|a| !a.is_empty());
                        result.insert(
                            "verdict".to_string(),
                            Value::String(
                                if has_blks { "blocked" } else { "verified" }.to_string(),
                            ),
                        );
                        result.shift_remove("section_profile");
                        let rfeats: Vec<JsonMap<String, Value>> = result
                            .get("features")
                            .and_then(|v| v.as_array())
                            .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
                            .unwrap_or_default();
                        let rops: Vec<JsonMap<String, Value>> = result
                            .get("operations")
                            .and_then(|v| v.as_array())
                            .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
                            .unwrap_or_default();
                        if let Some(prof) =
                            build_section_profile(&sp.final_features, &threads, &rfeats, &rops)
                        {
                            result.insert("section_profile".to_string(), Value::Object(prof));
                        }
                    } else {
                        _setup_checks_without_setup_2(result, sp);
                    }
                }
                _drop_bore_boss_handoff_corner_deviations(result);
                if opts.second.is_none()
                    && result
                        .get("setups")
                        .and_then(|v| v.as_array())
                        .is_some_and(|a| !a.is_empty())
                {
                    _setup_figures(result);
                    let is_production = request
                        .get("client_ref")
                        .and_then(Value::as_object)
                        .and_then(|c| c.get("purpose"))
                        .and_then(Value::as_str)
                        == Some("production");
                    if is_production
                        && result
                            .get("programs")
                            .and_then(Value::as_array)
                            .is_none_or(|a| a.is_empty())
                    {
                        let setups_snap: Vec<JsonMap<String, Value>> = result
                            .get("setups")
                            .and_then(Value::as_array)
                            .map(|arr| {
                                arr.iter()
                                    .filter_map(|v| v.as_object().cloned())
                                    .collect()
                            })
                            .unwrap_or_default();
                        let ops_snap: Vec<JsonMap<String, Value>> = result
                            .get("operations")
                            .and_then(Value::as_array)
                            .map(|arr| {
                                arr.iter()
                                    .filter_map(|v| v.as_object().cloned())
                                    .collect()
                            })
                            .unwrap_or_default();
                        let dialect = machine
                            .get("controller")
                            .and_then(Value::as_object)
                            .and_then(|c| c.get("post_id"))
                            .and_then(Value::as_str)
                            .filter(|s| !s.is_empty())
                            .unwrap_or("syntec_22ta_lathe")
                            .to_string();
                        let machine_id_val = machine.get("machine_id").cloned();
                        let spindle_dir = machine
                            .get("layout")
                            .and_then(Value::as_object)
                            .and_then(|l| l.get("turning_spindle_direction"))
                            .and_then(Value::as_str)
                            .unwrap_or("M03")
                            .to_string();
                        for (idx, setup) in setups_snap.iter().enumerate() {
                            let sid = setup
                                .get("setup_id")
                                .and_then(Value::as_str)
                                .unwrap_or(if idx == 0 { "turning" } else { "second_setup" })
                                .to_string();
                            let prog_num = prog_range[0] + idx as i64;
                            if let Ok(name) = syntec_file_name(prog_num) {
                                let op_ids: Vec<Value> = ops_snap
                                    .iter()
                                    .filter(|op| {
                                        op.get("setup_id")
                                            .and_then(Value::as_str)
                                            .unwrap_or("turning")
                                            == sid
                                    })
                                    .filter_map(|op| op.get("op_id").cloned())
                                    .collect();
                                let mut prog_row = JsonMap::new();
                                prog_row.insert("setup_id".to_string(), Value::String(sid));
                                prog_row.insert("file".to_string(), Value::String(name));
                                prog_row.insert("program_number".to_string(), Value::from(prog_num));
                                prog_row.insert("dialect".to_string(), Value::String(dialect.clone()));
                                prog_row.insert("generator".to_string(), Value::String("clearnc".to_string()));
                                if let Some(mid) = &machine_id_val {
                                    if !mid.is_null() {
                                        prog_row.insert("machine_id".to_string(), mid.clone());
                                    }
                                }
                                prog_row.insert("operation_ids".to_string(), Value::Array(op_ids));
                                prog_row.insert("manual_stage_boundary".to_string(), Value::Bool(idx > 0));
                                prog_row.insert("path_reference".to_string(), Value::String(PATH_REFERENCE.to_string()));
                                prog_row.insert("compensation".to_string(), Value::String(COMPENSATION.to_string()));
                                prog_row.insert("spindle_direction".to_string(), Value::String(spindle_dir.clone()));
                                prog_row.insert("initial_spindle_direction".to_string(), Value::String("stopped".to_string()));
                                push_json_array_item(result, "programs", Value::Object(prog_row));
                            }
                        }
                    }
                }
                if let Some(slot) = tolerance_out.as_deref_mut() {
                    *slot = state;
                }
                if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                    **idx_slot = Some(owned_index);
                    **fid_slot = feature_id_map_local;
                }
                return Ok(());
            }
        }
    }

    #[cfg(not(feature = "full-3d-sim"))]
    {
        _block(
            result,
            "full_3d_sim_disabled",
            Some("Full 3D lathe solid-sweep simulation is disabled in this minimal WebAssembly build; set lathe_purpose = \"quote\"."),
            &[],
            None,
            None,
            None,
        )?;
        if let Some(slot) = tolerance_out.as_deref_mut() {
            *slot = state;
        }
        if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
            **idx_slot = Some(owned_index);
            **fid_slot = feature_id_map_local;
        }
        return Ok(());
    }

    #[cfg(feature = "full-3d-sim")]
    {
    // If plan_only (`planned_run`) already failed during motion planning with zero planned
    // motions, running full 3D simulation on the identical request will hit the exact same
    // planning error after wasting tens of seconds on 3D solid setup. Reuse it directly.
    let executed = if let Some(pr) = planned_run.filter(|pr| {
        pr.get("issues")
            .and_then(|v| v.as_array())
            .is_some_and(|a| !a.is_empty())
            && crate::v1_engine::extract_planned_motions(pr).is_empty()
    }) {
        pr
    } else {
        report(&mut progress, "simulate", 45.0)?;
        run_common_pipeline(
            &geometry,
            &common_request,
            true,
            None,
            false,
            planning_geometry.as_ref(),
        )?
    };

    if !threads.is_empty() {
        if let Some(Value::Object(ver)) = result.get_mut("verification") {
            ver.insert(
                "thread_geometry".to_string(),
                Value::String("revolved_profile_approximation".to_string()),
            );
            ver.insert("thread_form_checked".to_string(), Value::Bool(false));
            ver.insert(
                "thread_zones".to_string(),
                Value::Array(threads.iter().cloned().map(Value::Object).collect()),
            );
        }
    }

    let proofs: Vec<JsonMap<String, Value>> = executed
        .get("nc_verification")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let whole: JsonMap<String, Value> = executed
        .get("whole_part_verification")
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    let common_ops: Vec<JsonMap<String, Value>> = common_request
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();

    let teaching_replay = if proofs.is_empty() {
        "not_checked"
    } else if proofs.len() == common_ops.len()
        && proofs
            .iter()
            .all(|p| p.get("ok").and_then(|v| v.as_bool()) == Some(true))
    {
        "pass"
    } else {
        "fail"
    };
    let jaw_reason_str = if jaws.is_none() {
        Some(_jaw_reason(result))
    } else {
        None
    };
    if let Some(Value::Object(ver)) = result.get_mut("verification") {
        let mut coll = serde_json::json!({
            "result": "not_checked",
            "checked": [],
            "not_checked": if tail_use { vec!["chuck", "jaws"] } else { vec!["chuck", "jaws", "tailstock"] },
            "scope": "provisional_holder_vs_stock_and_rapid_cutter_vs_stock"
        });
        if let Some(ref r) = jaw_reason_str {
            if let Some(m) = coll.as_object_mut() {
                m.insert("not_checked_reason".to_string(), Value::String(r.clone()));
            }
        }
        ver.insert("collisions".to_string(), coll);
        ver.insert(
            "teaching_nc_replay".to_string(),
            Value::String(teaching_replay.to_string()),
        );
        ver.insert(
            "independent_nc_replay".to_string(),
            Value::String("not_checked".to_string()),
        );
    }

    let stages: Vec<JsonMap<String, Value>> = executed
        .get("teaching_program")
        .and_then(|v| v.as_object())
        .and_then(|tp| tp.get("stages"))
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    if stages.is_empty() {
        let issues = executed
            .get("issues")
            .and_then(|v| v.as_array())
            .cloned()
            .unwrap_or_default();
        let issues_str = sc_py::py_repr(&Value::Array(issues.clone()));
        if issues.iter().any(|i| {
            let s = sc_py::py_str_value(i).to_lowercase();
            s.contains("collision") || s.contains("contact unresolved")
        }) {
            if let Some(Value::Object(ver)) = result.get_mut("verification") {
                if let Some(Value::Object(c)) = ver.get_mut("collisions") {
                    c.insert("result".to_string(), Value::String("fail".to_string()));
                }
            }
            _block(
                result,
                "collision",
                Some(&issues_str),
                &[],
                None,
                None,
                None,
            )?;
        } else if issues.iter().any(|i| {
            let s = sc_py::py_str_value(i).to_lowercase();
            s.contains("travel") || s.contains("axis_limit")
        }) {
            if let Some(Value::Object(ver)) = result.get_mut("verification") {
                ver.insert(
                    "travel_limits".to_string(),
                    Value::String("fail".to_string()),
                );
            }
            _block(
                result,
                "travel_limit",
                Some(&issues_str),
                &[],
                None,
                None,
                None,
            )?;
        } else if teaching_replay != "pass" {
            _block(
                result,
                "nc_replay_mismatch",
                // py: `str(issues) or None`: str([]) is "[]", which is truthy.
                Some(&issues_str),
                &[],
                None,
                None,
                None,
            )?;
        } else {
            let reason = whole.get("reason").and_then(|v| v.as_str());
            _block(
                result,
                "stock_vs_step_mismatch",
                reason,
                &[],
                None,
                None,
                None,
            )?;
        }
        if let Some(slot) = tolerance_out.as_deref_mut() {
            *slot = state;
        }
        if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
            **idx_slot = Some(owned_index);
            **fid_slot = feature_id_map_local;
        }
        return Ok(());
    }

    report(&mut progress, "post", 75.0)?;
    let job = executed
        .get("manufacturing_job")
        .and_then(|v| v.as_object())
        .ok_or_else(|| ScError::ValueError("manufacturing_job missing".to_string()))?;
    let resources =
        ManufacturingResources::from_dict(job.get("resources").ok_or_else(|| {
            ScError::ValueError("manufacturing_job.resources missing".to_string())
        })?)?;
    let rapid_rate = val_f64(
        machine
            .get("playback")
            .and_then(|v| v.as_object())
            .and_then(|p| p.get("rapid_mm_min")),
    )
    .filter(|&v| v != 0.0)
    .unwrap_or(5000.0);
    // py: `max_rpm = machine_spindle_max_rpm(machine)` has no try: the error raises.
    let max_rpm_opt = Some(machine_spindle_max_rpm(&machine)?);
    let max_rpm = max_rpm_opt.unwrap_or(f64::INFINITY);

    let mut cutting_s = 0.0_f64;
    let mut rapid_s = 0.0_f64;
    let mut inspection_s = 0.0_f64;
    let mut tailstock_s = 0.0_f64;
    let mut removed_mm3 = 0.0_f64;
    let mut engaged_state = false;
    let mut blobs: Vec<(JsonMap<String, Value>, Vec<u8>)> = Vec::new();

    let stocks_arr = job
        .get("stocks")
        .and_then(|v| v.as_array())
        .ok_or_else(|| ScError::ValueError("manufacturing_job.stocks missing".to_string()))?;
    let mut planned_refs: IndexMap<String, StockRef> = IndexMap::new();
    for s in stocks_arr {
        let sr: StockRef =
            serde_json::from_value(s.clone()).map_err(|e| ScError::ValueError(e.to_string()))?;
        planned_refs.insert(sr.identity_sha256.clone().unwrap_or_default(), sr);
    }
    let first_stock_path = stocks_arr
        .first()
        .and_then(|s| s.as_object())
        .and_then(|o| o.get("source_path"))
        .and_then(|v| v.as_str())
        .ok_or_else(|| ScError::ValueError("stock source_path missing".to_string()))?;
    let store_dir = PathBuf::from(first_stock_path)
        .parent()
        .map(Path::to_path_buf)
        .unwrap_or_else(|| PathBuf::from("."));
    let store = StockArtifacts::__init__(&store_dir)?;
    let nc_store_dir = store
        .directory
        .parent()
        .map(|p| p.join("syntec-stock"))
        .unwrap_or_else(|| store.directory.join("syntec-stock"));
    let nc_store = StockArtifacts::__init__(&nc_store_dir)?;
    let current_stock = common_request
        .get("stock")
        .and_then(|v| v.as_object())
        .unwrap_or(&stock);
    let (mut carry, _) = _initial_stock(current_stock)?;
    let mut carried_volume = val_f64(measure_volume(Some(&carry))?.get("abs_mm3")).unwrap_or(0.0);
    let tools: IndexMap<String, ToolContract> = resources
        .tools
        .iter()
        .map(|t| (t.tool_id.clone(), t.clone()))
        .collect();

    if let Some(Value::Object(ver)) = result.get_mut("verification") {
        ver.insert(
            "production_dialect".to_string(),
            Value::String("syntec_22ta_lathe".to_string()),
        );
        ver.insert("nc_stage_checks".to_string(), Value::Array(Vec::new()));
    }

    let mut home_json = JsonMap::new();
    home_json.insert("R".to_string(), Value::from(home_r));
    home_json.insert("Z".to_string(), Value::from(home_z));
    let mut view = Some(View2D::__init__(
        Some(&carry),
        result.get("stock").and_then(|v| v.as_object()),
        Some(&machine),
        Some(&home_json),
        rapid_rate,
        6.0,
        None,
    ));
    if let Some(ref mut vw) = view {
        if let Some(Value::Object(m)) = vw.data.get_mut("machine") {
            if let Some(Value::Object(t)) = m.get_mut("tailstock") {
                t.insert("used".to_string(), Value::Bool(tail_use));
            }
        }
    }

    let geom_3d_arc = geometry_3d(&geometry)?;
    let geom_3d_shape = extract_shape(&geom_3d_arc)?;
    let protected_geometry = if !threads.is_empty() {
        protected_thread_target(geom_3d_shape, &threads)?
    } else {
        geom_3d_shape.clone()
    };

    if stages.len() != common_ops.len() {
        if let Some(Value::Object(ver)) = result.get_mut("verification") {
            ver.insert(
                "independent_nc_replay".to_string(),
                Value::String("fail".to_string()),
            );
        }
        _block(
            result,
            "nc_replay_mismatch",
            Some("The stage count differs from the operation count."),
            &[],
            None,
            None,
            None,
        )?;
        if let Some(slot) = tolerance_out.as_deref_mut() {
            *slot = state;
        }
        if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
            **idx_slot = Some(owned_index);
            **fid_slot = feature_id_map_local;
        }
        return Ok(());
    }

    struct PreparedStage {
        post_stage: PostStage,
        initial: crate::nc_interpreter::NCInitialState,
        source: crate::cam_resources::MotionStream,
        stream: crate::cam_resources::MotionStream,
        spindle: JsonMap<String, Value>,
    }

    let step_name = Path::new(step_path)
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or(step_path)
        .to_string();
    let mut base_header = JsonMap::new();
    base_header.insert("part".to_string(), Value::String(step_name));
    base_header.insert(
        "request_sha256".to_string(),
        result.get("request_sha256").cloned().unwrap_or(Value::Null),
    );
    base_header.insert(
        "spindle_direction".to_string(),
        Value::String("M03".to_string()),
    );
    base_header.insert("coordinate_decimals".to_string(), Value::from(9));

    let mut prepared: Vec<PreparedStage> = Vec::with_capacity(stages.len());
    for (i, (stage, task)) in stages.iter().zip(common_ops.iter()).enumerate() {
        let mut initial = _initial_for_stage(stage, task, &resources)?;
        let home_opt: IndexMap<String, Option<f64>> =
            home.iter().map(|(k, &v)| (k.clone(), Some(v))).collect();
        initial.machine_home_position = Some(MotionPoint {
            frame_id: initial.position.frame_id.clone(),
            linear_mm: home_opt,
            rotary_deg: IndexMap::new(),
            spindle_phase_deg: None,
        });
        initial.initial_tool_code = task.get("tool_code").and_then(|v| v.as_i64());
        let motion_sha = stage
            .get("motion_sha256")
            .and_then(|v| v.as_str())
            .unwrap_or("");
        let stream = resources
            .motions
            .iter()
            .find(|s| s.content_sha256 == motion_sha)
            .cloned()
            .ok_or_else(|| ScError::ValueError("stage motion stream missing".to_string()))?;
        let stage_nc = stage.get("nc").and_then(|v| v.as_str()).unwrap_or("");
        let parsed_src = parse_program(stage_nc, Some(&initial.dialect))?;
        let source = execute_program(&parsed_src, &initial)?;
        let cutting_obj = task.get("cutting").and_then(|v| v.as_object());
        let rpm = cutting_obj
            .and_then(|c| c.get("rpm"))
            .cloned()
            .unwrap_or(Value::Null);
        let t_max_rpm = val_f64(cutting_obj.and_then(|c| c.get("max_rpm"))).unwrap_or(max_rpm);
        let clamp = max_rpm.min(t_max_rpm);
        let strategy = task.get("strategy").and_then(|v| v.as_str()).unwrap_or("");
        let mut spindle = if matches!(
            strategy,
            "drilling" | "pilot_drilling" | "g76" | "form_knurl" | "tapping"
        ) {
            let mut sp = JsonMap::new();
            sp.insert("mode".to_string(), Value::String("rpm".to_string()));
            sp.insert("rpm".to_string(), rpm.clone());
            sp.insert("max_rpm".to_string(), Value::from(clamp));
            sp
        } else {
            let mut sp = JsonMap::new();
            sp.insert("mode".to_string(), Value::String("css".to_string()));
            sp.insert(
                "vc_m_min".to_string(),
                cutting_obj
                    .and_then(|c| c.get("vc_m_min"))
                    .cloned()
                    .unwrap_or(Value::Null),
            );
            sp.insert("max_rpm".to_string(), Value::from(clamp));
            sp
        };
        let op_dir = result
            .get("operations")
            .and_then(|v| v.as_array())
            .and_then(|a| a.get(i))
            .and_then(|o| o.as_object())
            .and_then(|o| o.get("spindle_direction"))
            .and_then(|v| v.as_str())
            .unwrap_or("M03")
            .to_string();
        spindle.insert("direction".to_string(), Value::String(op_dir));

        let tcode = task.get("tool_code").and_then(|v| v.as_i64()).unwrap_or(0);
        let eff_res =
            effective_spindle_max_rpm(&machine, Some(&spindle), initial.tools.get(&tcode));
        let eff_max = match eff_res {
            Ok(m) => m,
            Err(exc) => {
                let base = blocker_message("post_failed").unwrap_or("");
                _block(
                    result,
                    "post_failed",
                    Some(&format!("{base} {}", exc.message())),
                    &[],
                    None,
                    None,
                    None,
                )?;
                if let Some(slot) = tolerance_out.as_deref_mut() {
                    *slot = state;
                }
                if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                    **idx_slot = Some(owned_index);
                    **fid_slot = feature_id_map_local;
                }
                return Ok(());
            }
        };
        spindle.insert("max_rpm".to_string(), Value::from(eff_max));
        let mut res_spindle = spindle.clone();
        res_spindle.insert(
            "rpm".to_string(),
            if spindle.get("mode").and_then(|v| v.as_str()) == Some("rpm") {
                rpm
            } else {
                Value::Null
            },
        );
        if let Some(Value::Array(ops)) = result.get_mut("operations") {
            if let Some(Value::Object(op)) = ops.get_mut(i) {
                op.insert("spindle".to_string(), Value::Object(res_spindle));
            }
        }
        let op_id = result
            .get("operations")
            .and_then(|v| v.as_array())
            .and_then(|a| a.get(i))
            .and_then(|o| o.as_object())
            .and_then(|o| o.get("op_id"))
            .cloned()
            .unwrap_or(Value::Null);

        let mut fields = stage.clone();
        fields.insert("spindle".to_string(), Value::Object(spindle.clone()));
        fields.insert("operation_id".to_string(), op_id);
        let mut post_init = initial.clone();
        post_init.spindle_direction = 0;
        let mut post_stream = Some(stream.clone());

        if strategy == "g76" {
            fields.shift_remove("nc");
            post_stream = None;
            let t_obj = task
                .get("thread")
                .and_then(|v| v.as_object())
                .ok_or_else(|| ScError::ValueError("g76 thread missing".to_string()))?;
            match g76_stage_request(t_obj, &material_spec) {
                Ok(req_t) => {
                    fields.insert("thread".to_string(), Value::Object(req_t));
                }
                Err(exc) => {
                    let base = blocker_message("post_failed").unwrap_or("");
                    _block(
                        result,
                        "post_failed",
                        Some(&format!("{base} {}", exc.message())),
                        &[],
                        None,
                        None,
                        None,
                    )?;
                    if let Some(slot) = tolerance_out.as_deref_mut() {
                        *slot = state;
                    }
                    if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                        **idx_slot = Some(owned_index);
                        **fid_slot = feature_id_map_local;
                    }
                    return Ok(());
                }
            }
        } else if strategy == "tapping" {
            fields.shift_remove("nc");
            post_stream = None;
            fields.insert(
                "tapping".to_string(),
                serde_json::json!({
                    "thread": task.get("thread").cloned().unwrap_or(Value::Null),
                    "hole": task.get("tapping_hole").cloned().unwrap_or(Value::Null),
                    "material": material_spec.clone()
                }),
            );
        }

        prepared.push(PreparedStage {
            post_stage: PostStage {
                fields,
                initial: Some(post_init),
                stream: post_stream,
            },
            initial,
            source,
            stream,
            spindle,
        });
    }

    let stage_groups = _setup_stage_groups(&stages)?;
    for (program_index, (setup_id, indices)) in stage_groups.into_iter().enumerate() {
        let mut initial = prepared[indices[0]].initial.clone();
        let mut combined_tools = IndexMap::new();
        let mut spindle_limits: IndexMap<String, f64> = IndexMap::new();
        for &idx in &indices {
            let max_r = val_f64(prepared[idx].spindle.get("max_rpm")).unwrap_or(f64::INFINITY);
            for (code, tool) in &prepared[idx].initial.tools {
                combined_tools.insert(*code, tool.clone());
                spindle_limits.insert(tool.tool_id.clone(), max_r);
            }
        }
        initial.tools = combined_tools;
        let operation_ids: Vec<String> = indices
            .iter()
            .filter_map(|&i| {
                result
                    .get("operations")
                    .and_then(|v| v.as_array())
                    .and_then(|a| a.get(i))
                    .and_then(|o| o.as_object())
                    .and_then(|o| o.get("op_id"))
                    .and_then(|v| v.as_str())
                    .map(String::from)
            })
            .collect();
        let post_stages: Vec<PostStage> = indices
            .iter()
            .map(|&i| prepared[i].post_stage.clone())
            .collect();
        let prog_header_fields =
            _program_header(&base_header, &planned, side, &indices, &common_ops);
        let post_header = PostHeader {
            fields: prog_header_fields,
            initial_states: IndexMap::new(),
        };
        let whole_opt = if *indices.last().unwrap() == stages.len() - 1 {
            Some(&whole)
        } else {
            None
        };
        let (text, dialect, post_version) = match _select_post(
            &post_stages,
            Some(&initial),
            None,
            &machine,
            prog_range[0] + program_index as i64,
            &post_header,
            whole_opt,
        ) {
            Ok(res) => res,
            Err(exc) => {
                let base = blocker_message("post_failed").unwrap_or("");
                _block(
                    result,
                    "post_failed",
                    Some(&format!("{base} {}", exc.message())),
                    &[],
                    None,
                    None,
                    None,
                )?;
                if let Some(slot) = tolerance_out.as_deref_mut() {
                    *slot = state;
                }
                if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                    **idx_slot = Some(owned_index);
                    **fid_slot = feature_id_map_local;
                }
                return Ok(());
            }
        };

        let mut posted_initial = initial.clone();
        posted_initial.dialect = dialect.clone();
        posted_initial.spindle_direction = 0;

        let (ranges, full_replay) =
            match _operation_line_ranges(&text, &operation_ids).and_then(|r| {
                let parsed = parse_program(&text, Some(&dialect))?;
                let rep = execute_program(&parsed, &posted_initial)?;
                Ok((r, rep))
            }) {
                Ok(pair) => pair,
                Err(exc) => {
                    if let Some(Value::Object(ver)) = result.get_mut("verification") {
                        ver.insert(
                            "independent_nc_replay".to_string(),
                            Value::String("fail".to_string()),
                        );
                    }
                    _block(
                        result,
                        "nc_replay_mismatch",
                        Some(&format!("Selected post replay differs: {}", exc.message())),
                        &[],
                        None,
                        None,
                        None,
                    )?;
                    if let Some(slot) = tolerance_out.as_deref_mut() {
                        *slot = state;
                    }
                    if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                        **idx_slot = Some(owned_index);
                        **fid_slot = feature_id_map_local;
                    }
                    return Ok(());
                }
            };

        if let Some(ref mc) = resources.machine {
            if let Err(exc) = validate_turning_motion(
                mc,
                &full_replay,
                common_request
                    .get("spindle_frame")
                    .and_then(|v| v.as_object()),
                None,
                Some(&tools),
            ) {
                if let Some(Value::Object(ver)) = result.get_mut("verification") {
                    ver.insert(
                        "travel_limits".to_string(),
                        Value::String("fail".to_string()),
                    );
                }
                _block(
                    result,
                    "travel_limit",
                    Some(exc.message()),
                    &[],
                    None,
                    None,
                    None,
                )?;
                if let Some(slot) = tolerance_out.as_deref_mut() {
                    *slot = state;
                }
                if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                    **idx_slot = Some(owned_index);
                    **fid_slot = feature_id_map_local;
                }
                return Ok(());
            }
        }

        let mut program_cutting_s = 0.0_f64;
        let mut program_rapid_s = 0.0_f64;
        let mut program_inspection_s = 0.0_f64;
        let mut program_tailstock_s = 0.0_f64;
        let mut position = posted_initial.position.clone();
        let posted_init_val = serde_json::to_value(&posted_initial)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let posted_init_sha = identity(&posted_init_val);
        let nc_sha = py_sha256_hex(text.as_bytes());

        for (&i, line_range) in indices.iter().zip(ranges.iter()) {
            let stage = &stages[i];
            let task = &common_ops[i];
            let spindle = &prepared[i].spindle;
            let replay = _operation_replay(&full_replay, line_range, position.clone())?;
            let has_stop = replay.events.iter().any(|e| e.kind == "operator_stop");
            let manual_boundary = stage
                .get("transition")
                .and_then(|v| v.as_object())
                .and_then(|t| t.get("manual_stage_boundary"))
                .and_then(|v| v.as_bool())
                .unwrap_or(false);
            let insert_ch_before = planned_ops_snap[i]
                .get("insert_change_before")
                .and_then(|v| v.as_bool())
                .unwrap_or(false);
            if has_stop && !manual_boundary && !insert_ch_before {
                if let Some(Value::Object(ver)) = result.get_mut("verification") {
                    ver.insert(
                        "independent_nc_replay".to_string(),
                        Value::String("fail".to_string()),
                    );
                }
                _block(
                    result,
                    "nc_replay_mismatch",
                    Some("The program contains an undeclared operator stop."),
                    &[],
                    None,
                    None,
                    None,
                )?;
                if let Some(slot) = tolerance_out.as_deref_mut() {
                    *slot = state;
                }
                if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                    **idx_slot = Some(owned_index);
                    **fid_slot = feature_id_map_local;
                }
                return Ok(());
            }

            let agreement = _compare_posted_cutting(&prepared[i].source, &replay, Some(spindle))?;
            if agreement.get("ok").and_then(|v| v.as_bool()) != Some(true) {
                if let Some(Value::Object(ver)) = result.get_mut("verification") {
                    ver.insert(
                        "independent_nc_replay".to_string(),
                        Value::String("fail".to_string()),
                    );
                }
                let iss = agreement
                    .get("issues")
                    .map(sc_py::py_repr)
                    .unwrap_or_default();
                _block(
                    result,
                    "nc_replay_mismatch",
                    Some(&format!("Selected post replay differs: {iss}")),
                    &[],
                    None,
                    None,
                    None,
                )?;
                if let Some(slot) = tolerance_out.as_deref_mut() {
                    *slot = state;
                }
                if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                    **idx_slot = Some(owned_index);
                    **fid_slot = feature_id_map_local;
                }
                return Ok(());
            }

            let mut exchange_check: Option<JsonMap<String, Value>> = None;
            if i != indices[0] && replay.events.iter().any(|e| e.kind == "tool_change") {
                let declaration = task
                    .get("transition")
                    .and_then(|v| v.as_object())
                    .cloned()
                    .unwrap_or_default();
                let enc_spec = declaration
                    .get("tool_exchange_enclosure")
                    .and_then(|v| v.as_object())
                    .cloned()
                    .unwrap_or_default();
                let (enclosure, enc_kind) = _initial_stock(&enc_spec)?;
                if enc_kind != "brep_3d" {
                    _block(
                        result,
                        "nc_replay_mismatch",
                        Some("3D tool exchange envelope required."),
                        &[],
                        None,
                        None,
                        None,
                    )?;
                    if let Some(slot) = tolerance_out.as_deref_mut() {
                        *slot = state;
                    }
                    if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                        **idx_slot = Some(owned_index);
                        **fid_slot = feature_id_map_local;
                    }
                    return Ok(());
                }
                let sid = stage.get("stage_id").and_then(|v| v.as_str()).unwrap_or("");
                let before_ref = nc_store.put(
                    Some(&carry),
                    &format!("{sid}:before-index"),
                    "brep_3d",
                    "original_step",
                    None,
                    "retained",
                )?;
                let ex_pos = if declaration.get("kind").and_then(|v| v.as_str())
                    == Some("automatic_tool_change")
                {
                    initial.machine_home_position.as_ref()
                } else {
                    None
                };
                let check = verify_manual_transition(
                    &before_ref,
                    &nc_store,
                    &prepared[i - 1].stream,
                    &prepared[i].stream,
                    &tools,
                    &declaration,
                    &enclosure,
                    &[],
                    Some(((0.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, 1.0, 0.0))),
                    None,
                    None,
                    ex_pos,
                );
                if check.get("ok").and_then(|v| v.as_bool()) != Some(true) {
                    if let Some(Value::Object(ver)) = result.get_mut("verification") {
                        ver.insert(
                            "independent_nc_replay".to_string(),
                            Value::String("fail".to_string()),
                        );
                    }
                    let iss = check.get("issues").map(sc_py::py_repr).unwrap_or_default();
                    _block(
                        result,
                        "nc_replay_mismatch",
                        Some(&iss),
                        &[],
                        None,
                        None,
                        None,
                    )?;
                    if let Some(slot) = tolerance_out.as_deref_mut() {
                        *slot = state;
                    }
                    if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                        **idx_slot = Some(owned_index);
                        **fid_slot = feature_id_map_local;
                    }
                    return Ok(());
                }
                exchange_check = Some(check);
            }

            let mut geometric_replay = replay_stream(&replay)?;
            if geometric_replay
                .events
                .iter()
                .any(|e| e.kind == "operator_stop")
            {
                geometric_replay
                    .events
                    .retain(|e| e.kind != "operator_stop");
                geometric_replay.content_sha256 = String::new();
                geometric_replay.seal()?;
            }

            if tail_use {
                let stop = replay.events.iter().position(|e| e.kind == "operator_stop");
                let engaged_after = task
                    .get("tailstock_engaged")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(false);
                let spans: Vec<(&[crate::cam_resources::MotionEvent], bool)> =
                    if let Some(pos) = stop {
                        vec![
                            (&replay.events[..pos], engaged_state),
                            (&replay.events[pos + 1..], engaged_after),
                        ]
                    } else {
                        vec![(&replay.events[..], engaged_after)]
                    };
                let spec = tail
                    .get("centre_spec")
                    .and_then(|v| v.as_object())
                    .ok_or_else(|| ScError::ValueError("centre_spec missing".to_string()))?;
                let apex = val_f64(spec.get("apex_z_mm")).unwrap_or(0.0);
                let z_end = val_f64(spec.get("z_end_mm")).unwrap_or(0.0);
                let mut problems: Vec<JsonMap<String, Value>> = Vec::new();
                for (ev_slice, eng) in spans {
                    if eng {
                        problems.extend(ts::centre_issues(ev_slice, &tools, apex, spec, z_end)?);
                    }
                }
                engaged_state = engaged_after;
                if !problems.is_empty() {
                    if let Some(Value::Object(ver)) = result.get_mut("verification") {
                        if let Some(Value::Object(c)) = ver.get_mut("collisions") {
                            c.insert("result".to_string(), Value::String("fail".to_string()));
                        }
                    }
                    let top3: Vec<Value> =
                        problems.into_iter().take(3).map(Value::Object).collect();
                    let fid = task
                        .get("feature_id")
                        .and_then(|v| v.as_str())
                        .unwrap_or("")
                        .to_string();
                    let role = _tool_role(task, &tools);
                    _block(
                        result,
                        "collision",
                        Some(&format!(
                            "A tool enters the live centre: {}",
                            sc_py::py_repr(&Value::Array(top3))
                        )),
                        &[fid],
                        Some("tailstock_collision"),
                        None,
                        role.as_deref(),
                    )?;
                    if let Some(slot) = tolerance_out.as_deref_mut() {
                        *slot = state;
                    }
                    if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                        **idx_slot = Some(owned_index);
                        **fid_slot = feature_id_map_local;
                    }
                    return Ok(());
                }
            }

            if let Some(ref jw) = jaws {
                let j_secs = jw
                    .get("sections")
                    .and_then(|v| v.as_array())
                    .map(|a| a.as_slice());
                match fixture_hit(&replay.events, &tools, j_secs) {
                    Ok(Some(hit)) => {
                        if let Some(Value::Object(ver)) = result.get_mut("verification") {
                            if let Some(Value::Object(c)) = ver.get_mut("collisions") {
                                c.insert("result".to_string(), Value::String("fail".to_string()));
                            }
                        }
                        _collision_block(result, &hit, Some(i), &common_request, &tools, Some(jw))?;
                        if let Some(slot) = tolerance_out.as_deref_mut() {
                            *slot = state;
                        }
                        if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                            **idx_slot = Some(owned_index);
                            **fid_slot = feature_id_map_local;
                        }
                        return Ok(());
                    }
                    Ok(None) => {}
                    Err(FastCheckError::Unsupported(u)) => {
                        jaws = None;
                        if let Some(Value::Object(dq)) = result.get_mut("data_quality") {
                            dq.insert(
                                "chuck_jaw_geometry".to_string(),
                                serde_json::json!({"basis": "unavailable", "reason": u.0}),
                            );
                        }
                        if let Some(Value::Object(ver)) = result.get_mut("verification") {
                            if let Some(Value::Object(c)) = ver.get_mut("collisions") {
                                c.insert("not_checked_reason".to_string(), Value::String(u.0));
                            }
                        }
                    }
                    Err(FastCheckError::Blocked(b)) => {
                        return Err(V1ControlError::Error(ScError::RuntimeError(b.check_name)));
                    }
                    Err(FastCheckError::Sc(e)) => return Err(V1ControlError::Error(e)),
                }
            }

            let strategy = task.get("strategy").and_then(|v| v.as_str()).unwrap_or("");
            let sep_res: SeparationResult = if strategy == "parting" {
                let retained_pt = task
                    .get("retained_point_mm")
                    .and_then(|v| v.as_array())
                    .cloned()
                    .unwrap_or_default();
                let mut runner = with_separation(
                    || {
                        let r = solid_replay(
                            &geometric_replay,
                            &carry,
                            &tools,
                            Some(&protected_geometry),
                            &[],
                            (0.0, 0.0, 0.0),
                            (0.0, 0.0, 1.0),
                            (0.0, 1.0, 0.0),
                        );
                        SeparationResult {
                            data: r.report,
                            shape: Some(r.shape),
                            all_components_shape: None,
                            discarded_shapes: Vec::new(),
                        }
                    },
                    retained_pt,
                );
                runner()
            } else if strategy == "g76" {
                let r = replay_g76(
                    &geometric_replay,
                    &carry,
                    &tools,
                    Some(&protected_geometry),
                    &[],
                    (0.0, 0.0, 0.0),
                    (0.0, 0.0, 1.0),
                    (0.0, 1.0, 0.0),
                )?;
                SeparationResult {
                    data: r.report,
                    shape: Some(r.shape),
                    all_components_shape: None,
                    discarded_shapes: Vec::new(),
                }
            } else if strategy == "form_knurl" {
                let knurl_obj = task
                    .get("knurl")
                    .and_then(|v| v.as_object())
                    .cloned()
                    .unwrap_or_default();
                let r = replay_form_knurl(
                    &geometric_replay,
                    &carry,
                    &tools,
                    &knurl_obj,
                    Some(&protected_geometry),
                    &[],
                    (0.0, 0.0, 0.0),
                    (0.0, 0.0, 1.0),
                    (0.0, 1.0, 0.0),
                )?;
                SeparationResult {
                    data: r.report,
                    shape: Some(r.shape),
                    all_components_shape: None,
                    discarded_shapes: Vec::new(),
                }
            } else if strategy == "tapping" {
                let r = replay_tapping(
                    &geometric_replay,
                    &carry,
                    &tools,
                    Some(&protected_geometry),
                    &[],
                    Some((0.0, 0.0, 0.0)),
                    Some((0.0, 0.0, 1.0)),
                    Some((0.0, 1.0, 0.0)),
                )?;
                SeparationResult {
                    data: r.report,
                    shape: Some(r.shape),
                    all_components_shape: None,
                    discarded_shapes: Vec::new(),
                }
            } else {
                let r = solid_replay(
                    &geometric_replay,
                    &carry,
                    &tools,
                    Some(&protected_geometry),
                    &[],
                    (0.0, 0.0, 0.0),
                    (0.0, 0.0, 1.0),
                    (0.0, 1.0, 0.0),
                );
                SeparationResult {
                    data: r.report,
                    shape: Some(r.shape),
                    all_components_shape: None,
                    discarded_shapes: Vec::new(),
                }
            };

            let mut replay_meta = JsonMap::new();
            for (k, v) in &sep_res.data {
                if !matches!(
                    k.as_str(),
                    "shape" | "all_components_shape" | "discarded_shapes"
                ) {
                    replay_meta.insert(k.clone(), v.clone());
                }
            }
            let op_id_str = result
                .get("operations")
                .and_then(|v| v.as_array())
                .and_then(|a| a.get(i))
                .and_then(|o| o.as_object())
                .and_then(|o| o.get("op_id"))
                .and_then(|v| v.as_str())
                .unwrap_or("")
                .to_string();
            let mut proof = JsonMap::new();
            proof.insert("nc_sha256".to_string(), Value::String(nc_sha.clone()));
            proof.insert(
                "initial_contract_sha256".to_string(),
                Value::String(posted_init_sha.clone()),
            );
            proof.insert("execution_agreement".to_string(), Value::Object(agreement));
            proof.insert(
                "spindle_direction".to_string(),
                Value::String(
                    spindle
                        .get("direction")
                        .and_then(|v| v.as_str())
                        .unwrap_or("M03")
                        .to_string(),
                ),
            );
            proof.insert("replay".to_string(), Value::Object(replay_meta));
            proof.insert("op_id".to_string(), Value::String(op_id_str.clone()));
            proof.insert(
                "operation_line_range".to_string(),
                Value::Object(line_range.clone()),
            );
            if let Some(ex) = exchange_check {
                proof.insert("tool_exchange_check".to_string(), Value::Object(ex));
            }

            let replayed_ok = sep_res
                .data
                .get("ok")
                .and_then(|v| v.as_bool())
                .unwrap_or(false);
            if !replayed_ok || sep_res.shape.is_none() {
                if let Some(Value::Object(ver)) = result.get_mut("verification") {
                    push_json_array_item(ver, "nc_stage_checks", Value::Object(proof));
                    ver.insert(
                        "independent_nc_replay".to_string(),
                        Value::String("fail".to_string()),
                    );
                    if let Some(Value::Object(c)) = ver.get_mut("collisions") {
                        c.insert("result".to_string(), Value::String("fail".to_string()));
                    }
                }
                // py: str(replayed.get("issues")) gives "None" for a missing key.
                let iss = sc_py::py_repr(sep_res.data.get("issues").unwrap_or(&Value::Null));
                _block(
                    result,
                    "nc_replay_mismatch",
                    Some(&format!("Syntec stock replay failed: {iss}")),
                    &[],
                    None,
                    None,
                    None,
                )?;
                if let Some(slot) = tolerance_out.as_deref_mut() {
                    *slot = state;
                }
                if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                    **idx_slot = Some(owned_index);
                    **fid_slot = feature_id_map_local;
                }
                return Ok(());
            }
            let replayed_shape = sep_res.shape.unwrap();
            let all_comp_shape = sep_res
                .all_components_shape
                .as_ref()
                .unwrap_or(&replayed_shape);

            if common_ops
                .iter()
                .any(|t| t.get("strategy").and_then(|v| v.as_str()) == Some("pilot_drilling"))
            {
                let conservation = verify_material_conservation(&carry, all_comp_shape, false)?;
                let cons_ok = conservation
                    .get("ok")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(false);
                proof.insert(
                    "material_conservation".to_string(),
                    Value::Object(conservation),
                );
                if !cons_ok {
                    if let Some(Value::Object(ver)) = result.get_mut("verification") {
                        push_json_array_item(ver, "nc_stage_checks", Value::Object(proof));
                        ver.insert(
                            "independent_nc_replay".to_string(),
                            Value::String("fail".to_string()),
                        );
                    }
                    _block(
                        result,
                        "verification_unresolved",
                        Some("The posted hole stage did not prove material conservation."),
                        &[],
                        None,
                        None,
                        None,
                    )?;
                    if let Some(slot) = tolerance_out.as_deref_mut() {
                        *slot = state;
                    }
                    if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                        **idx_slot = Some(owned_index);
                        **fid_slot = feature_id_map_local;
                    }
                    return Ok(());
                }
            }

            let after_sha = stage
                .get("stock_after_sha256")
                .and_then(|v| v.as_str())
                .unwrap_or("");
            let planned_ref = planned_refs
                .get(after_sha)
                .ok_or_else(|| ScError::ValueError("stock_after_sha256 missing".to_string()))?;
            let planned_after = store.get(planned_ref)?;
            let comparison = compare_solids(Some(&planned_after), Some(&replayed_shape), None);
            let comp_dict = comparison.to_dict();
            let comp_ok = comparison.status == "ok";
            proof.insert(
                "stock_agreement".to_string(),
                Value::Object(comp_dict.clone()),
            );
            proof.insert("ok".to_string(), Value::Bool(comp_ok));
            if !comp_ok {
                if let Some(Value::Object(ver)) = result.get_mut("verification") {
                    push_json_array_item(ver, "nc_stage_checks", Value::Object(proof));
                    ver.insert(
                        "independent_nc_replay".to_string(),
                        Value::String("fail".to_string()),
                    );
                }
                _block(
                    result,
                    "nc_replay_mismatch",
                    Some(&format!(
                        "Syntec retained stock differs from the planned stage: {}",
                        sc_py::py_repr(&Value::Object(comp_dict))
                    )),
                    &[],
                    None,
                    None,
                    None,
                )?;
                if let Some(slot) = tolerance_out.as_deref_mut() {
                    *slot = state;
                }
                if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                    **idx_slot = Some(owned_index);
                    **fid_slot = feature_id_map_local;
                }
                return Ok(());
            }

            let all_volume = match crate::meridian_replay::stock_volume(all_comp_shape) {
                Some(v) => v,
                None => val_f64(measure_volume(Some(all_comp_shape))?.get("abs_mm3")).unwrap_or(0.0),
            };
            removed_mm3 += (carried_volume - all_volume).max(0.0);
            let same_shape = all_comp_shape.IsSame(&replayed_shape);
            carry = replayed_shape;
            carried_volume = if same_shape {
                all_volume
            } else {
                match crate::meridian_replay::stock_volume(&carry) {
                    Some(v) => v,
                    None => val_f64(measure_volume(Some(&carry))?.get("abs_mm3")).unwrap_or(0.0),
                }
            };
            let sid = stage.get("stage_id").and_then(|v| v.as_str()).unwrap_or("");
            let sref = nc_store.put(
                Some(&carry),
                sid,
                "brep_3d",
                "original_step",
                None,
                "retained",
            )?;
            proof.insert(
                "nc_stock_sha256".to_string(),
                Value::String(sref.identity_sha256.unwrap_or_default()),
            );
            if let Some(Value::Object(ver)) = result.get_mut("verification") {
                push_json_array_item(ver, "nc_stage_checks", Value::Object(proof));
            }

            let mut event_times: Vec<(usize, f64)> = Vec::new();
            let (c, r) = _motion_time(&replay, rapid_rate, None, Some(&mut event_times))?;
            cutting_s += c;
            rapid_s += r;
            program_cutting_s += c;
            program_rapid_s += r;
            let stop_s = if task
                .get("measurement_stop_before")
                .and_then(|v| v.as_bool())
                .unwrap_or(false)
            {
                MEASUREMENT_STOP_S
            } else {
                0.0
            };
            inspection_s += stop_s;
            program_inspection_s += stop_s;
            let quill_s = if task
                .get("tailstock_before")
                .is_some_and(|v| !v.is_null() && v != &Value::Bool(false))
            {
                _tailstock_stop_s(&tail)
            } else {
                0.0
            };
            tailstock_s += quill_s;
            program_tailstock_s += quill_s;
            if let Some(Value::Array(ops)) = result.get_mut("operations") {
                if let Some(Value::Object(op)) = ops.get_mut(i) {
                    op.insert(
                        "cycle_time_s".to_string(),
                        Value::from(py_round(c + r + stop_s + quill_s, 6)),
                    );
                }
            }

            if let Some(ref mut vw) = view {
                let op_kind = result
                    .get("operations")
                    .and_then(|v| v.as_array())
                    .and_then(|a| a.get(i))
                    .and_then(|o| o.as_object())
                    .and_then(|o| o.get("kind"))
                    .and_then(|v| v.as_str())
                    .unwrap_or("");
                let op_tk = result
                    .get("operations")
                    .and_then(|v| v.as_array())
                    .and_then(|a| a.get(i))
                    .and_then(|o| o.as_object())
                    .and_then(|o| o.get("tool_key"))
                    .and_then(|v| v.as_str())
                    .unwrap_or("");
                let stage_tid = stage.get("tool_id").and_then(|v| v.as_str());
                let et_map: IndexMap<usize, f64> = event_times.into_iter().collect();
                vw.add_operation(
                    &op_id_str,
                    op_kind,
                    op_tk,
                    stage_tid.and_then(|t| tools.get(t)),
                    &replay,
                    &et_map,
                    stop_s + quill_s,
                    Some(&carry),
                    None,
                    None,
                    None,
                );
                let change_s: f64 = ["insert_changes", "station_changes"]
                    .iter()
                    .flat_map(|key| {
                        result
                            .get(*key)
                            .and_then(|v| v.as_array())
                            .into_iter()
                            .flatten()
                    })
                    .filter(|ch| {
                        ch.as_object()
                            .and_then(|o| o.get("after_op_id"))
                            .and_then(|v| v.as_str())
                            == Some(op_id_str.as_str())
                    })
                    .filter_map(|ch| val_f64(ch.as_object().and_then(|o| o.get("time_s"))))
                    .sum();
                if change_s != 0.0 {
                    vw.pause("tool_change", change_s);
                }
            }

            if let Some(ref mut st) = state {
                st.cutting_s.insert(op_id_str.clone(), c);
            }

            let exceeded_spindle = replay.events.iter().any(|e| {
                let Some(ref tid) = e.tool_id else {
                    return false;
                };
                let Some(&limit) = spindle_limits.get(tid) else {
                    return false;
                };
                let active = e.kind == "spindle_start"
                    || e.parameters
                        .get("spindle_direction")
                        .and_then(|d| d.value.as_i64())
                        .is_some_and(|v| v != 0);
                if !active {
                    return false;
                }
                e.spindle_rpm.is_some_and(|r| r > limit)
                    || e.parameters
                        .get("spindle_rpm_end")
                        .and_then(|d| d.value.as_f64())
                        .is_some_and(|r| r > limit)
            });
            if exceeded_spindle {
                _block(result, "spindle_limit", None, &[], None, None, None)?;
            }

            if let Some(last_end) = replay.events.iter().rev().find_map(|e| e.end.clone()) {
                position = last_end;
            }
        }

        let data = text.as_bytes().to_vec();
        let prog_num = prog_range[0] + program_index as i64;
        let name = syntec_file_name(prog_num)?;
        let entry = _file_entry(&name, &data, "text/plain");
        let res_ops_snap = result
            .get("operations")
            .and_then(|v| v.as_array())
            .cloned()
            .unwrap_or_default();
        let changes = indices
            .windows(2)
            .filter(|w| {
                let a = res_ops_snap
                    .get(w[0])
                    .and_then(|o| o.as_object())
                    .and_then(|o| o.get("tool_key"));
                let b = res_ops_snap
                    .get(w[1])
                    .and_then(|o| o.as_object())
                    .and_then(|o| o.get("tool_key"));
                a != b
            })
            .count();
        let program_time = py_round(
            program_cutting_s
                + program_rapid_s
                + program_inspection_s
                + program_tailstock_s
                + 6.0 * (changes as f64),
            6,
        );
        let prog_spindle_dir = indices
            .iter()
            .find_map(|&k| {
                let op = res_ops_snap.get(k)?.as_object()?;
                let tk = op.get("tool_key")?.as_str()?;
                let role = tool_roles.get(tk).map(String::as_str).unwrap_or("");
                if AXIAL_ROLES.contains(&role) {
                    return None;
                }
                Some(
                    op.get("spindle_direction")
                        .and_then(|v| v.as_str())
                        .unwrap_or("M03")
                        .to_string(),
                )
            })
            .unwrap_or_else(|| "M03".to_string());
        let home_pos_val = initial
            .machine_home_position
            .as_ref()
            .and_then(|p| serde_json::to_value(p).ok())
            .unwrap_or(Value::Null);
        let mut prog_row = JsonMap::new();
        prog_row.insert("setup_id".to_string(), Value::String(setup_id));
        prog_row.insert("file".to_string(), Value::String(name));
        prog_row.insert("program_number".to_string(), Value::from(prog_num));
        prog_row.insert("dialect".to_string(), Value::String(dialect));
        prog_row.insert("post_version".to_string(), Value::String(post_version));
        prog_row.insert(
            "sha256".to_string(),
            entry.get("sha256").cloned().unwrap_or(Value::Null),
        );
        prog_row.insert(
            "size_bytes".to_string(),
            entry.get("size_bytes").cloned().unwrap_or(Value::Null),
        );
        prog_row.insert(
            "line_count".to_string(),
            Value::from(text.lines().count() as i64),
        );
        prog_row.insert(
            "operation_ids".to_string(),
            Value::Array(operation_ids.into_iter().map(Value::String).collect()),
        );
        prog_row.insert(
            "operation_line_ranges".to_string(),
            Value::Array(ranges.into_iter().map(Value::Object).collect()),
        );
        prog_row.insert("cycle_time_s".to_string(), Value::from(program_time));
        prog_row.insert("stage_index".to_string(), Value::from(indices[0] as i64));
        prog_row.insert(
            "initial_position".to_string(),
            stages[indices[0]]
                .get("initial_position")
                .cloned()
                .unwrap_or(Value::Null),
        );
        prog_row.insert(
            "manual_stage_boundary".to_string(),
            Value::Bool(program_index > 0),
        );
        prog_row.insert(
            "initial_tool_code".to_string(),
            initial
                .initial_tool_code
                .map(Value::from)
                .unwrap_or(Value::Null),
        );
        prog_row.insert(
            "path_reference".to_string(),
            Value::String(PATH_REFERENCE.to_string()),
        );
        prog_row.insert(
            "compensation".to_string(),
            Value::String(COMPENSATION.to_string()),
        );
        prog_row.insert(
            "spindle_direction".to_string(),
            Value::String(prog_spindle_dir),
        );
        prog_row.insert(
            "initial_spindle_direction".to_string(),
            Value::String("stopped".to_string()),
        );
        prog_row.insert("machine_home_position".to_string(), home_pos_val);
        push_json_array_item(result, "programs", Value::Object(prog_row));
        blobs.push((entry, data));
    }

    if let Some(Value::Object(ver)) = result.get_mut("verification") {
        ver.insert(
            "independent_nc_replay".to_string(),
            Value::String("pass".to_string()),
        );
        let mut checked = vec![
            Value::String("holder".to_string()),
            Value::String("rapids".to_string()),
        ];
        if tail_use {
            checked.push(Value::String("tailstock".to_string()));
        }
        if jaws.is_some() {
            checked.push(Value::String("chuck".to_string()));
            checked.push(Value::String("jaws".to_string()));
        }
        if let Some(Value::Object(c)) = ver.get_mut("collisions") {
            c.insert("result".to_string(), Value::String("pass".to_string()));
            c.insert("checked".to_string(), Value::Array(checked));
            if jaws.is_some() {
                c.insert(
                    "not_checked".to_string(),
                    if tail_use {
                        Value::Array(Vec::new())
                    } else {
                        serde_json::json!(["tailstock"])
                    },
                );
            }
        }
        ver.insert(
            "travel_limits".to_string(),
            Value::String("pass".to_string()),
        );
        ver.insert(
            "travel_limits_scope".to_string(),
            Value::String(
                "all_syntec_moves_in_declared_work_frame_axes; calibrated_offsets_not_checked"
                    .to_string(),
            ),
        );
    }

    let mut comparison_geometry = if !knurls.is_empty() {
        let kb = knurl_blank_geometry(&original_geometry, &knurls, None)?;
        let kb_geom = match kb {
            KnurlBlankTarget::Solid(g) => g,
            KnurlBlankTarget::Section(st) => attach_section_target(Arc::new(st)),
        };
        (*geometry_3d(&kb_geom)?).clone()
    } else {
        original_geometry.clone()
    };
    if let Some(ref pt) = profile_target {
        comparison_geometry = if !knurls.is_empty() {
            let kb = knurl_blank_geometry(pt, &knurls, None)?;
            let kb_geom = match kb {
                KnurlBlankTarget::Solid(g) => g,
                KnurlBlankTarget::Section(st) => attach_section_target(Arc::new(st)),
            };
            (*geometry_3d(&kb_geom)?).clone()
        } else {
            pt.clone()
        };
    }
    if let Some(ref sp) = split {
        comparison_geometry = sp.geometry.clone();
    } else if work.is_some() {
        comparison_geometry = geometry.clone();
    }
    if !groove_deviations.is_empty() {
        let opts_val = Value::Object(options.clone());
        comparison_geometry = groove_width_target(
            &comparison_geometry,
            &nominal_features,
            &groove_deviations,
            Some(&opts_val),
        )?;
    }
    if !size_deviations.is_empty() {
        comparison_geometry = cut_grooves(&comparison_geometry, &size_deviations)?;
    }
    if !part_grooves.is_empty() && split.is_none() && work.is_none() {
        comparison_geometry = cut_grooves(&comparison_geometry, &part_grooves)?;
    }
    if !hole_changes.is_empty() && split.is_none() && work.is_none() {
        comparison_geometry = cut_grooves(&comparison_geometry, &hole_changes)?;
    }
    if !rings.is_empty() && split.is_none() && work.is_none() {
        comparison_geometry = cut_grooves(&comparison_geometry, &rings)?;
    }
    let added_hole = tail_use
        && tail.get("choice").and_then(|v| v.as_str()) == Some("keep")
        && tail.get("modelled").and_then(|v| v.as_bool()) != Some(true)
        && tail.get("in_bore").is_none_or(|v| v.is_null());
    if added_hole {
        if let (Some(hrow), Some(fz)) = (
            tail.get("hole_row").and_then(|v| v.as_object()),
            val_f64(tail.get("front_z_mm")),
        ) {
            comparison_geometry = ts::with_centre_hole_3d(&comparison_geometry, hrow, fz)?;
        }
    }
    if common_request.get("route").and_then(|v| v.as_str()) == Some("precut") {
        let solids = unique_solids(&carry)?;
        let (kept, chips) = _precut_chips(&solids, &comparison_geometry)?;
        if !chips.is_empty() && kept.len() == 1 {
            carry = kept[0].clone();
            if let Some(Value::Object(ver)) = result.get_mut("verification") {
                ver.insert(
                    "detached_chips".to_string(),
                    Value::Array(chips.into_iter().map(Value::Object).collect()),
                );
            }
        }
    }

    let cspecs: Vec<JsonMap<String, Value>> = common_request
        .get("corner_specs")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    _as_made_corners(result, side, &cspecs, &tools, Some(&carry));
    _tool_references(result, tools.values());
    if _tip_direction_conflict(result)? {
        if let Some(Value::Object(ver)) = result.get_mut("verification") {
            ver.insert(
                "independent_nc_replay".to_string(),
                Value::String("fail".to_string()),
            );
        }
        if let Some(slot) = tolerance_out.as_deref_mut() {
            *slot = state;
        }
        if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
            **idx_slot = Some(owned_index);
            **fid_slot = feature_id_map_local;
        }
        return Ok(());
    }

    let mut all_threads = threads.clone();
    if let Some(carried_t) = common_request
        .get("carried_thread_zones")
        .and_then(|v| v.as_array())
    {
        for ct in carried_t {
            if let Some(o) = ct.as_object() {
                all_threads.push(o.clone());
            }
        }
    }
    let comparison = compare_corner_deviations(
        &comparison_geometry,
        &carry,
        &cspecs,
        &tools,
        &all_threads,
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 1.0),
        (0.0, 1.0, 0.0),
    )?;
    let mut diag = comparison.diagnostics.clone();
    if !groove_deviations.is_empty() {
        diag.insert(
            "groove_width_deviations".to_string(),
            Value::Array(
                groove_deviations
                    .iter()
                    .cloned()
                    .map(Value::Object)
                    .collect(),
            ),
        );
        diag.insert(
            "groove_width_scope".to_string(),
            Value::String("source_bound_selected_width_only".to_string()),
        );
    }
    let prog_shas: Vec<Value> = result
        .get("programs")
        .and_then(|v| v.as_array())
        .map(|a| {
            a.iter()
                .filter_map(|p| p.as_object()?.get("sha256").cloned())
                .collect()
        })
        .unwrap_or_default();
    let final_nc_sha = result
        .get("verification")
        .and_then(|v| v.as_object())
        .and_then(|v| v.get("nc_stage_checks"))
        .and_then(|v| v.as_array())
        .and_then(|a| a.last())
        .and_then(|c| c.as_object())
        .and_then(|c| c.get("nc_stock_sha256"))
        .cloned()
        .unwrap_or(Value::Null);
    let last_stock_agr = result
        .get("verification")
        .and_then(|v| v.as_object())
        .and_then(|v| v.get("nc_stage_checks"))
        .and_then(|v| v.as_array())
        .and_then(|a| a.last())
        .and_then(|c| c.as_object())
        .and_then(|c| c.get("stock_agreement"))
        .cloned()
        .unwrap_or(Value::Null);
    let svs_scope = if !knurls.is_empty() {
        "uploaded_step_with_declared_knurl_blank"
    } else if !part_grooves.is_empty() {
        "uploaded_step_with_declared_part_grooves"
    } else if added_hole {
        "uploaded_step_with_declared_centre_hole"
    } else {
        "selected_uploaded_step_solid"
    };
    let uncut_vol = diag
        .get("excess")
        .and_then(|v| v.as_object())
        .and_then(|e| e.get("volume_mm3"))
        .cloned()
        .unwrap_or(Value::Null);
    let gouge = !diag
        .get("missing_empty_agreement")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    if let Some(Value::Object(ver)) = result.get_mut("verification") {
        if let Some(Value::Object(svs)) = ver.get_mut("stock_vs_step") {
            svs.insert(
                "result".to_string(),
                Value::String(
                    if comparison.status == "ok" {
                        "pass"
                    } else {
                        "fail"
                    }
                    .to_string(),
                ),
            );
            svs.insert("uncut_volume_mm3".to_string(), uncut_vol);
            svs.insert("gouge".to_string(), Value::Bool(gouge));
            svs.insert("evidence".to_string(), Value::Object(diag));
            svs.insert("scope".to_string(), Value::String(svs_scope.to_string()));
            svs.insert(
                "dialect".to_string(),
                Value::String("syntec_22ta_lathe".to_string()),
            );
            svs.insert("nc_sha256s".to_string(), Value::Array(prog_shas));
            svs.insert("final_nc_stock_sha256".to_string(), final_nc_sha);
        }
        if !nonturning.is_empty() {
            ver.insert(
                "turning_target".to_string(),
                serde_json::json!({
                    "result": "pass",
                    "sha256": geometry.source_sha256,
                    "evidence": last_stock_agr,
                }),
            );
        }
    }
    if !nonturning.is_empty() {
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

    let has_spindle_blk = result
        .get("blockers")
        .and_then(|v| v.as_array())
        .is_some_and(|a| {
            a.iter().any(|b| {
                b.as_object()
                    .and_then(|o| o.get("code"))
                    .and_then(|c| c.as_str())
                    == Some("spindle_limit")
            })
        });
    let sp_lim_str = if has_spindle_blk {
        "fail"
    } else if max_rpm_opt.is_some() {
        "pass"
    } else {
        "not_checked"
    };
    if let Some(Value::Object(ver)) = result.get_mut("verification") {
        ver.insert(
            "spindle_limits".to_string(),
            Value::String(sp_lim_str.to_string()),
        );
    }
    if max_rpm_opt.is_none() {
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

    let tool_change_s = _tool_change_seconds(result);
    let total = cutting_s + rapid_s + inspection_s + tailstock_s + tool_change_s;
    let tool_count = result
        .get("tools")
        .and_then(|v| v.as_array())
        .map(|a| a.len())
        .unwrap_or(0);
    if let Some(Value::Object(ct)) = result.get_mut("cycle_time") {
        ct.insert("cutting_s".to_string(), Value::from(py_round(cutting_s, 6)));
        ct.insert("rapid_s".to_string(), Value::from(py_round(rapid_s, 6)));
        ct.insert("tool_change_s".to_string(), Value::from(tool_change_s));
        ct.insert("total_s".to_string(), Value::from(py_round(total, 6)));
        ct.insert(
            "per_setup_s".to_string(),
            serde_json::json!({"turning": py_round(total, 6)}),
        );
        ct.insert(
            "setup_estimate_min".to_string(),
            Value::from(15 + 3 * (tool_count as i64)),
        );
        ct.insert("rapid_rate_mm_min".to_string(), Value::from(rapid_rate));
        if state.is_some() {
            ct.insert(
                "inspection_s".to_string(),
                Value::from(py_round(inspection_s, 6)),
            );
        }
        if tail_use {
            ct.insert(
                "tailstock_s".to_string(),
                Value::from(py_round(tailstock_s, 6)),
            );
        }
    }

    let available_q = planned_ops_snap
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
        .zip(planned_ops_snap.iter())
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
    _cycle_time_guard(
        result,
        &material_spec,
        removed_mm3,
        available_q,
        rpm_fraction,
        opts.second.is_none(),
    )?;

    report(&mut progress, "verify", 90.0)?;
    _cover_features(
        result,
        &planned,
        &feature_map,
        &inherited_ids,
        Some(&modeled_relief_aliases),
        work.as_ref(),
        split.as_ref(),
    )?;

    let any_not_pass = {
        let ver = result
            .get("verification")
            .and_then(|v| v.as_object())
            .cloned()
            .unwrap_or_default();
        let mut applicable = vec![
            ver.get("independent_nc_replay")
                .and_then(|v| v.as_str())
                .unwrap_or(""),
            ver.get("stock_vs_step")
                .and_then(|v| v.as_object())
                .and_then(|m| m.get("result"))
                .and_then(|v| v.as_str())
                .unwrap_or(""),
            ver.get("collisions")
                .and_then(|v| v.as_object())
                .and_then(|m| m.get("result"))
                .and_then(|v| v.as_str())
                .unwrap_or(""),
            ver.get("travel_limits")
                .and_then(|v| v.as_str())
                .unwrap_or(""),
        ];
        if max_rpm_opt.is_some() {
            applicable.push(
                ver.get("spindle_limits")
                    .and_then(|v| v.as_str())
                    .unwrap_or(""),
            );
        }
        applicable.iter().any(|&v| v != "pass")
    };
    let no_blockers = result
        .get("blockers")
        .and_then(|v| v.as_array())
        .is_none_or(|a| a.is_empty());
    if any_not_pass && no_blockers {
        _block(
            result,
            "verification_unresolved",
            None,
            &[],
            None,
            None,
            None,
        )?;
    }

    // section_profile_v1
    {
        let rfeats: Vec<JsonMap<String, Value>> = result
            .get("features")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
            .unwrap_or_default();
        let rops: Vec<JsonMap<String, Value>> = result
            .get("operations")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
            .unwrap_or_default();
        if let Some(prof) = build_section_profile(&profile_features, &threads, &rfeats, &rops) {
            result.insert("section_profile".to_string(), Value::Object(prof));
        }
    }

    if let Some(ref sp) = split {
        if only_milling_handoff_blockers(result) {
            report(&mut progress, "second_setup", 92.0)?;
            let s1_specs = _setup1_corner_specs(&cspecs, sp);
            let residuals = _corner_residuals(&s1_specs, &tools, &carry)?;
            let section1 = sp
                .setup1_target
                .as_ref()
                .map(|(_, s)| s)
                .unwrap_or(&sp.section);
            let sec1_dict = section1.to_dict();
            let mut final_faces_local: Option<IndexMap<String, Vec<i64>>> = None;
            let ok2 = _run_second_setup(
                step_path,
                &request,
                result,
                side,
                progress.as_deref_mut(),
                output_dir,
                sp,
                &carry,
                max_tier,
                cache,
                None,
                &residuals,
                Some(&sec1_dict),
                Some(&[]),
                &opts.handoff,
                &mut final_faces_local,
            )?;
            if let Some((_, _, ff_slot)) = issue_geometry_out.as_mut() {
                **ff_slot = final_faces_local;
            }
            if let Some(Value::Array(devs)) = result.get_mut("deviations") {
                let m_rows = tool_rows_arc(&machine)?;
                let relief_blades = crate::part_grooves::groove_blades(&m_rows, &plan_material);
                for dv in devs.iter_mut() {
                    if let Some(d) = dv.as_object_mut() {
                        if d.get("setup_id").and_then(Value::as_str) == Some("second_setup")
                            && d.get("kind").and_then(Value::as_str)
                                == Some("internal_corner_radius")
                        {
                            let (avail, reason) = crate::part_grooves::relief_groove_availability(
                                d,
                                &sp.final_features,
                                &relief_blades,
                            );
                            d.insert("relief_groove_available".to_string(), Value::Bool(avail));
                            d.insert(
                                "relief_groove_unavailable_reason".to_string(),
                                reason.map(Value::String).unwrap_or(Value::Null),
                            );
                        }
                    }
                }
            }
            if !ok2 {
                result.insert("verdict".to_string(), Value::String("blocked".to_string()));
                if let Some(slot) = tolerance_out.as_deref_mut() {
                    *slot = state;
                }
                if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
                    **idx_slot = Some(owned_index);
                    **fid_slot = feature_id_map_local;
                }
                return Ok(());
            }
            result.shift_remove("section_profile");
            let rfeats: Vec<JsonMap<String, Value>> = result
                .get("features")
                .and_then(|v| v.as_array())
                .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
                .unwrap_or_default();
            let rops: Vec<JsonMap<String, Value>> = result
                .get("operations")
                .and_then(|v| v.as_array())
                .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
                .unwrap_or_default();
            if let Some(prof) = build_section_profile(&sp.final_features, &threads, &rfeats, &rops)
            {
                result.insert("section_profile".to_string(), Value::Object(prof));
            }
        } else {
            _setup_checks_without_setup_2(result, sp);
        }
    }

    _drop_bore_boss_handoff_corner_deviations(result);
    if opts.second.is_none()
        && result
            .get("setups")
            .and_then(|v| v.as_array())
            .is_some_and(|a| !a.is_empty())
    {
        _setup_figures(result);
    }
    _record_target_volume(result, target_volume);
    let has_blockers = result
        .get("blockers")
        .and_then(|v| v.as_array())
        .is_some_and(|a| !a.is_empty());
    let verdict = if has_blockers { "blocked" } else { "verified" };
    result.insert("verdict".to_string(), Value::String(verdict.to_string()));

    if let Some(ref vw) = view {
        if verdict == "verified" || (opts.second.is_some() && only_milling_handoff_blockers(result))
        {
            let part_geom = if added_hole || split.is_some() {
                &comparison_geometry
            } else {
                &original_geometry
            };
            if let Ok(g3d) = geometry_3d(part_geom) {
                if let Ok(sh) = extract_shape(&g3d) {
                    let step_sha = result.get("step_sha256").and_then(|v| v.as_str());
                    let blob = vw.file(ENGINE_VERSION, step_sha, Some(&sh), None);
                    if opts.second.is_some() {
                        if let Ok(parsed) =
                            serde_json::from_slice::<JsonMap<String, Value>>(&blob.1)
                        {
                            side.view_2d = Some(parsed);
                        }
                    } else {
                        blobs.push(blob);
                    }
                }
            }
        }
    }

    if let Some(dir) = output_dir {
        std::fs::create_dir_all(dir).map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let mut prepended: Vec<Value> = Vec::with_capacity(blobs.len());
        for (entry, data) in blobs {
            if let Some(name) = entry.get("name").and_then(|v| v.as_str()) {
                std::fs::write(dir.join(name), &data)
                    .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            }
            prepended.push(Value::Object(entry));
        }
        if let Some(Value::Array(files)) = result.get_mut("files") {
            prepended.append(files);
            *files = prepended;
        } else {
            result.insert("files".to_string(), Value::Array(prepended));
        }
    }

    if opts.second.is_none() {
        _append_setup_2_view(result, side, output_dir);
    }

    if let Some(slot) = tolerance_out.as_deref_mut() {
        *slot = state;
    }
    if let Some((idx_slot, fid_slot, _)) = issue_geometry_out.as_mut() {
        **idx_slot = Some(owned_index);
        **fid_slot = feature_id_map_local;
    }
    Ok(())
    }
}

/// Split modeled-thread qualification limits into `(off_axis_handoff, blocking)`.
///
/// In `turn_mill` routing, `modeled_thread_off_axis` is routed to secondary milling rather than
/// hard-blocking turning; strict ISO validation failures (e.g. `modeled_thread_basic_profile_mismatch`)
/// and off-axis threads in pure `turning` remain blocking.
pub(crate) fn partition_modeled_thread_limits(
    routing_family: &str,
    limits: Vec<JsonMap<String, Value>>,
) -> (Vec<JsonMap<String, Value>>, Vec<JsonMap<String, Value>>) {
    let mut off_axis = Vec::new();
    let mut blocking = Vec::new();
    for limit in limits {
        let reason = limit.get("reason").and_then(|v| v.as_str()).unwrap_or("");
        if routing_family == "turn_mill" && reason == "modeled_thread_off_axis" {
            off_axis.push(limit);
        } else {
            blocking.push(limit);
        }
    }
    (off_axis, blocking)
}

/// Build a secondary-milling `nonturning` row for an off-axis modeled thread region.
pub(crate) fn build_off_axis_thread_nonturning_row(
    fid: &str,
    region: &JsonMap<String, Value>,
) -> JsonMap<String, Value> {
    let src_fids = region
        .get("source_face_ids")
        .or_else(|| region.get("face_ids"))
        .cloned()
        .unwrap_or_else(|| Value::Array(Vec::new()));
    let mut nt_row = JsonMap::new();
    nt_row.insert("feature_id".to_string(), Value::String(fid.to_string()));
    nt_row.insert(
        "kind".to_string(),
        Value::String("off_axis_thread".to_string()),
    );
    nt_row.insert(
        "route_to".to_string(),
        Value::String("cnc_milling".to_string()),
    );
    nt_row.insert("source_face_ids".to_string(), src_fids.clone());
    nt_row.insert("face_ids".to_string(), src_fids);
    nt_row
}

/// Upgrade profile ops covering OD or ID concave arc fillets to a compatible smaller-nose tool
/// (e.g. R0.2 VBMT160402 / CCMT060202 / CCGT060202) when available, or cleanly accept the larger
/// standard insert nose radius (recording a source-bound `internal_corner_radius` deviation spec
/// and marking the finish op with `accepted_concave_nose_radius_mm`) when no smaller insert is
/// available and the request allows it (`!strict && cur_nose <= internal_corner_radius_max_mm`).
///
/// Returns `Ok(Some((feature_id, fillet_r, cur_nose, side)))` only when no smaller tool is
/// available AND the larger nose radius cannot be accepted.
pub(crate) fn upgrade_or_accept_concave_fillets(
    planned: &mut JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    options: &JsonMap<String, Value>,
) -> ScResult<Option<(String, f64, f64, String)>> {
    let arc_fids: IndexMap<String, (f64, String)> = features
        .iter()
        .filter_map(|f| {
            let side = f.get("side").and_then(Value::as_str)?;
            if !matches!(side, "od" | "id")
                || f.get("profile_kind").and_then(Value::as_str) != Some("arc")
                || !val_f64(f.get("sweep_rad")).is_some_and(|s| s < 0.0)
            {
                return None;
            }
            let fid = f.get("feature_id")?.as_str()?.to_string();
            let r = val_f64(f.get("radius_mm")).filter(|&r| r > 0.0)?;
            Some((fid, (r, side.to_string())))
        })
        .collect();
    if arc_fids.is_empty() {
        return Ok(None);
    }

    let feat_by_id: IndexMap<String, &JsonMap<String, Value>> = features
        .iter()
        .filter_map(|f| Some((f.get("feature_id")?.as_str()?.to_string(), f)))
        .collect();

    // Record OD / ID features directly adjacent to each concave arc so that when a concave fillet
    // upgrades to a smaller-nose finisher, the adjacent finishing pass uses the same insert.
    let mut adj_arc_radius: IndexMap<String, (f64, String)> = IndexMap::new();
    for f in features {
        let Some(fid) = f.get("feature_id").and_then(Value::as_str) else {
            continue;
        };
        if arc_fids.contains_key(fid) {
            continue;
        }
        let Some(fside) = f.get("side").and_then(Value::as_str) else {
            continue;
        };
        if !matches!(fside, "od" | "id" | "radial_wall") {
            continue;
        }
        let fpts = points_zr_of(f);
        if fpts.is_empty() {
            continue;
        }
        let f_ends = [fpts[0], *fpts.last().unwrap()];
        let mut min_adj: Option<(f64, String)> = None;
        for other in features {
            let Some(ofid) = other.get("feature_id").and_then(Value::as_str) else {
                continue;
            };
            let Some((ar, aside)) = arc_fids.get(ofid) else {
                continue;
            };
            if fside != aside.as_str() && fside != "radial_wall" {
                continue;
            }
            let opts_pts = points_zr_of(other);
            if opts_pts.is_empty() {
                continue;
            }
            let o_ends = [opts_pts[0], *opts_pts.last().unwrap()];
            let touches = f_ends
                .iter()
                .any(|p| o_ends.iter().any(|q| (p.0 - q.0).hypot(p.1 - q.1) <= 1e-5));
            if touches {
                min_adj = match min_adj {
                    Some((m, ms)) if m <= *ar => Some((m, ms)),
                    _ => Some((*ar, aside.clone())),
                };
            }
        }
        if let Some(adj) = min_adj {
            adj_arc_radius.insert(fid.to_string(), adj);
        }
    }

    // Compute overall bore axial span for boring-bar reach verification when upgrading ID arcs.
    let id_z_bounds = features
        .iter()
        .filter(|f| {
            f.get("side").and_then(Value::as_str) == Some("id")
                && f.get("kind").and_then(Value::as_str) != Some("groove")
        })
        .flat_map(points_zr_of)
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
            (lo.min(p.0), hi.max(p.0))
        });
    let bore_req_reach = if id_z_bounds.0.is_finite() && id_z_bounds.1.is_finite() {
        (id_z_bounds.1 - id_z_bounds.0) + 2.0
    } else {
        0.0
    };

    let (allowance, strict) = corner_options(options)?;
    let cfg_tools = config.get("tools").and_then(Value::as_object);
    let m_rows = tool_rows_arc(machine)?;
    let rows_by_id = tool_rows_by_id_arc(machine)?;
    let mut od_candidates_cache: Option<Vec<JsonMap<String, Value>>> = None;
    let mut id_candidates_cache: Option<Vec<JsonMap<String, Value>>> = None;
    let mut added_tools: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    let mut accepted_specs: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    let mut missing_fillet: Option<(String, f64, f64, String)> = None;

    if let Some(Value::Array(ops)) = planned.get_mut("operations") {
        let mut keep: Vec<bool> = vec![true; ops.len()];
        for (idx, op_val) in ops.iter_mut().enumerate() {
            let Some(op) = op_val.as_object_mut() else {
                continue;
            };
            if op.get("strategy").and_then(Value::as_str) != Some("profile") {
                continue;
            }
            let mut op_fids: Vec<&str> = Vec::new();
            if let Some(fid) = op.get("feature_id").and_then(Value::as_str) {
                op_fids.push(fid);
            }
            for list_key in ["feature_ids", "covered_feature_ids", "profile_feature_ids"] {
                if let Some(arr) = op.get(list_key).and_then(Value::as_array) {
                    for v in arr {
                        if let Some(s) = v.as_str() {
                            if !op_fids.contains(&s) {
                                op_fids.push(s);
                            }
                        }
                    }
                }
            }
            if op_fids.is_empty() {
                continue;
            }
            let primary_arc = op_fids
                .iter()
                .find_map(|id| arc_fids.get(*id).map(|(r, s)| ((*id).to_string(), *r, s.clone())));
            let is_arc_itself = primary_arc.is_some();
            let target_info = op_fids
                .iter()
                .filter_map(|id| {
                    arc_fids
                        .get(*id)
                        .cloned()
                        .or_else(|| adj_arc_radius.get(*id).cloned())
                })
                .min_by(|a, b| a.0.total_cmp(&b.0));
            let Some((fillet_r, arc_side)) = target_info else {
                continue;
            };
            let fid = primary_arc
                .as_ref()
                .map(|(id, _, _)| id.clone())
                .unwrap_or_else(|| op_fids[0].to_string());
            let Some(cur_tid) = op
                .get("tool_id")
                .and_then(Value::as_str)
                .map(ToString::to_string)
            else {
                continue;
            };

            // Only upgrade finish ops on adjacent non-arc segments (keep roughing bars).
            if !is_arc_itself {
                if arc_side == "id" {
                    let is_id_finish =
                        op.get("operation_kind").and_then(Value::as_str) == Some("id_finish");
                    if !is_id_finish {
                        continue;
                    }
                } else {
                    let cur_role = rows_by_id
                        .get(&cur_tid)
                        .and_then(|r| r.get("role"))
                        .and_then(Value::as_str);
                    let is_od_finish = cur_role == Some("od_finish")
                        || op.get("cutting_role").and_then(Value::as_str) == Some("od_finish")
                        || op.get("operation_kind").and_then(Value::as_str) == Some("od_finish")
                        || op.get("finish_only").and_then(Value::as_bool) == Some(true);
                    if !is_od_finish {
                        continue;
                    }
                }
            }

            let cur_tool_obj = cfg_tools.and_then(|ct| ct.get(&cur_tid)).and_then(Value::as_object);
            let cur_nose = cur_tool_obj
                .and_then(|t| val_f64(_quantity(t, "nose_radius_mm").as_ref()))
                .or_else(|| {
                    rows_by_id
                        .get(&cur_tid)
                        .and_then(|r| val_f64(r.get("nose_radius_mm")))
                })
                .unwrap_or(0.0);
            if cur_nose <= fillet_r + 1e-9 {
                continue;
            }

            let best: Option<JsonMap<String, Value>> = if arc_side == "id" {
                if id_candidates_cache.is_none() {
                    let mut cands =
                        crate::uploaded_turning::_candidates(config, machine, "bore", material)?;
                    cands.sort_by_key(|t| {
                        let aid = t
                            .get("assembly_id")
                            .and_then(Value::as_str)
                            .unwrap_or("")
                            .to_string();
                        let shank = val_f64(_quantity(t, "shank_diameter_mm").as_ref()).unwrap_or(0.0);
                        let nose = val_f64(_quantity(t, "nose_radius_mm").as_ref()).unwrap_or(0.0);
                        (
                            crate::tool_availability::tier_rank(Some(t)),
                            aid.starts_with("bore_cat_"),
                            sc_py::PyFloat(crate::tool_availability::purchase_cost(Some(t))),
                            sc_py::PyFloat(-shank),
                            sc_py::PyFloat(nose),
                            aid,
                        )
                    });
                    id_candidates_cache = Some(cands);
                }
                let entry_dia = val_f64(op.get("entry_diameter_mm"));
                let cur_min_bore =
                    cur_tool_obj.and_then(|t| val_f64(_quantity(t, "min_bore_mm").as_ref()));
                let cur_shank =
                    cur_tool_obj.and_then(|t| val_f64(_quantity(t, "shank_diameter_mm").as_ref()));
                id_candidates_cache.as_ref().and_then(|cands| {
                    cands
                        .iter()
                        .find(|t| {
                            let Some(nr) = val_f64(_quantity(t, "nose_radius_mm").as_ref()) else {
                                return false;
                            };
                            if !(nr > 0.0 && nr <= fillet_r + 1e-9) {
                                return false;
                            }
                            let Some(aid) = t.get("assembly_id").and_then(Value::as_str) else {
                                return false;
                            };
                            let Some(row) = rows_by_id.get(aid) else {
                                return false;
                            };
                            let (Some(min_b), Some(reach), Some(shank)) = (
                                val_f64(_quantity(t, "min_bore_mm").as_ref()),
                                val_f64(_quantity(t, "reach_mm").as_ref()),
                                val_f64(_quantity(t, "shank_diameter_mm").as_ref()),
                            ) else {
                                return false;
                            };
                            if let Some(edia) = entry_dia {
                                if min_b > edia + 1e-8 || shank >= edia - 1e-8 {
                                    return false;
                                }
                                let nom = crate::iso_tooling::nominal_tool_geometry(row);
                                let poly: Vec<(f64, f64)> = nom
                                    .get("cutting_polygon_zr_mm")
                                    .and_then(Value::as_array)
                                    .map(|arr| {
                                        arr.iter()
                                            .filter_map(|p| {
                                                let a = p.as_array()?;
                                                Some((val_f64(a.first())?, val_f64(a.get(1))?))
                                            })
                                            .collect()
                                    })
                                    .unwrap_or_default();
                                if poly.is_empty() {
                                    return false;
                                }
                                let r_entry = edia / 2.0;
                                let max_r =
                                    poly.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
                                let centre = r_entry - max_r - 0.1;
                                let max_abs = poly
                                    .iter()
                                    .map(|p| (centre + p.1).abs())
                                    .fold(0.0_f64, f64::max);
                                if max_abs >= r_entry {
                                    return false;
                                }
                            } else {
                                if cur_min_bore.is_some_and(|cmb| min_b > cmb + 1e-8)
                                    || cur_shank.is_some_and(|cs| shank > cs + 1e-8)
                                {
                                    return false;
                                }
                            }
                            if bore_req_reach > 0.0 {
                                let max_overhang =
                                    shank * crate::axial_holes::overhang_ratio(row);
                                if reach < bore_req_reach - 1e-8
                                    || max_overhang < bore_req_reach - 1e-8
                                {
                                    return false;
                                }
                            }
                            true
                        })
                        .cloned()
                })
            } else {
                if od_candidates_cache.is_none() {
                    let mut cands = crate::uploaded_turning::_candidates(
                        config,
                        machine,
                        "od_finish",
                        material,
                    )?;
                    cands.sort_by_key(|t| {
                        (
                            crate::tool_availability::tier_rank(Some(t)),
                            _quantity(t, "hand").and_then(|v| v.as_str().map(String::from))
                                == Some("left_hand".to_string()),
                        )
                    });
                    od_candidates_cache = Some(cands);
                }
                od_candidates_cache.as_ref().and_then(|cands| {
                    cands
                        .iter()
                        .find(|t| {
                            val_f64(_quantity(t, "nose_radius_mm").as_ref())
                                .is_some_and(|nr| nr > 0.0 && nr <= fillet_r + 1e-9)
                        })
                        .cloned()
                })
            };

            let is_finish_only = op.get("finish_only").and_then(Value::as_bool) == Some(true);
            let cur_leave = val_f64(
                op.get("cutting")
                    .and_then(|c| c.get("finish_allowance_mm"))
                    .or_else(|| op.get("finish_allowance_mm")),
            )
            .unwrap_or(0.0);

            let Some(best_tool) = best else {
                if !is_arc_itself {
                    continue;
                }
                // No smaller-nose tool is available in the active crib/catalogue. If the request
                // allows the larger standard insert nose radius (`!strict && cur_nose <= allowance`),
                // record a source-bound concave-fillet corner deviation and adapt the finish op
                // cleanly instead of crashing `plan_arc_profile`.
                let mut accepted = false;
                if !strict && cur_nose <= allowance + 1e-9 {
                    if let (Some(&arc_feat), Some(cur_row)) =
                        (feat_by_id.get(&fid), rows_by_id.get(&cur_tid))
                    {
                        let nominal = crate::iso_tooling::nominal_tool_geometry(cur_row);
                        let poly: Vec<(f64, f64)> = nominal
                            .get("cutting_polygon_zr_mm")
                            .and_then(Value::as_array)
                            .map(|arr| {
                                arr.iter()
                                    .filter_map(|p| {
                                        let a = p.as_array()?;
                                        Some((val_f64(a.first())?, val_f64(a.get(1))?))
                                    })
                                    .collect()
                            })
                            .unwrap_or_default();
                        let excess = val_f64(nominal.get("polygon_excess_mm")).unwrap_or(0.0);
                        if !poly.is_empty() {
                            if let Ok(spec) = concave_fillet_corner_spec(
                                arc_feat, features, &poly, cur_nose, allowance, &cur_tid, excess,
                            ) {
                                accepted = true;
                                accepted_specs.entry(fid.clone()).or_insert(spec);
                                if !is_finish_only && cur_leave > 0.0 {
                                    keep[idx] = false;
                                } else {
                                    op.insert(
                                        "accepted_concave_nose_radius_mm".to_string(),
                                        Value::from(cur_nose),
                                    );
                                }
                            }
                        }
                    }
                }
                if !accepted {
                    missing_fillet = Some((fid, fillet_r, cur_nose, arc_side));
                    break;
                }
                continue;
            };

            let Some(best_aid) = best_tool.get("assembly_id").and_then(Value::as_str) else {
                continue;
            };
            let best_nose =
                val_f64(_quantity(&best_tool, "nose_radius_mm").as_ref()).unwrap_or(0.0);
            let margin = fillet_r - best_nose;
            if is_arc_itself && !is_finish_only && cur_leave > 0.0 && margin <= 1e-9 {
                // Equal-radius nose finishes this concave arc at a stationary centre;
                // positive roughing allowance makes the cavity smaller than the nose.
                keep[idx] = false;
                continue;
            }
            if is_arc_itself && !is_finish_only && cur_leave >= margin && margin > 1e-9 {
                let new_leave = (margin / 2.0).min(cur_leave);
                if let Some(Value::Object(cut)) = op.get_mut("cutting") {
                    cut.insert("finish_allowance_mm".to_string(), Value::from(new_leave));
                } else {
                    op.insert("finish_allowance_mm".to_string(), Value::from(new_leave));
                }
            }
            if let Some(Value::Object(cut)) = op.get_mut("cutting") {
                if let Some(max_doc) = val_f64(_quantity(&best_tool, "maximum_doc").as_ref())
                    .filter(|&v| v > 0.0)
                {
                    if let Some(step) = val_f64(cut.get("radial_step_mm")) {
                        if step > max_doc {
                            cut.insert("radial_step_mm".to_string(), Value::from(max_doc));
                        }
                    }
                }
                if let Some(max_feed) = val_f64(_quantity(&best_tool, "maximum_feed").as_ref())
                    .filter(|&v| v > 0.0)
                {
                    if let Some(feed) = val_f64(cut.get("feed")) {
                        if feed > max_feed {
                            cut.insert("feed".to_string(), Value::from(max_feed));
                        }
                    }
                }
            }
            op.insert("tool_id".to_string(), Value::String(best_aid.to_string()));
            added_tools.insert(best_aid.to_string(), best_tool);
        }
        let mut i = 0;
        ops.retain(|_| {
            let k = keep[i];
            i += 1;
            k
        });
    }

    if missing_fillet.is_some() {
        return Ok(missing_fillet);
    }

    if !added_tools.is_empty() {
        let existing: BTreeSet<String> = planned
            .get("selected_tools")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(|v| {
                v.as_object()?
                    .get("assembly_id")?
                    .as_str()
                    .map(String::from)
            })
            .collect();
        if let Some(Value::Array(sel)) = planned.get_mut("selected_tools") {
            for (aid, tool) in added_tools {
                if !existing.contains(&aid) {
                    sel.push(Value::Object(tool));
                }
            }
        }
    }

    if !accepted_specs.is_empty() {
        let new_specs: Vec<JsonMap<String, Value>> = accepted_specs.into_values().collect();
        let specs_arr = planned
            .entry("corner_specs".to_string())
            .or_insert_with(|| Value::Array(Vec::new()));
        if let Some(arr) = specs_arr.as_array_mut() {
            for sp in &new_specs {
                arr.push(Value::Object(sp.clone()));
            }
        }
        let mut pub_devs = public_deviations(&new_specs);
        let relief_blades = crate::part_grooves::groove_blades(&m_rows, material);
        crate::part_grooves::annotate_corner_relief_availability(
            &mut pub_devs,
            features,
            &relief_blades,
        );
        let devs_arr = planned
            .entry("deviations".to_string())
            .or_insert_with(|| Value::Array(Vec::new()));
        if let Some(arr) = devs_arr.as_array_mut() {
            for d in pub_devs {
                arr.push(Value::Object(d));
            }
        }
    }

    Ok(None)
}

#[cfg(test)]
mod off_axis_thread_tests {
    use super::*;

    fn limit_row(fid: &str, reason: &str) -> JsonMap<String, Value> {
        let mut m = JsonMap::new();
        m.insert("feature_id".to_string(), Value::String(fid.to_string()));
        m.insert("reason".to_string(), Value::String(reason.to_string()));
        m
    }

    #[test]
    fn turn_mill_routes_off_axis_modeled_thread_to_milling_but_keeps_iso_mismatch_blocking() {
        let limits = vec![
            limit_row("modeled:thread_0", "modeled_thread_off_axis"),
            limit_row("modeled:thread_1", "modeled_thread_basic_profile_mismatch"),
        ];
        let (off_axis, blocking) = partition_modeled_thread_limits("turn_mill", limits);
        assert_eq!(off_axis.len(), 1);
        assert_eq!(
            off_axis[0].get("feature_id").and_then(Value::as_str),
            Some("modeled:thread_0")
        );
        assert_eq!(blocking.len(), 1);
        assert_eq!(
            blocking[0].get("reason").and_then(Value::as_str),
            Some("modeled_thread_basic_profile_mismatch")
        );
    }

    #[test]
    fn pure_turning_keeps_off_axis_modeled_thread_blocking() {
        let limits = vec![limit_row("modeled:thread_0", "modeled_thread_off_axis")];
        let (off_axis, blocking) = partition_modeled_thread_limits("turning", limits);
        assert!(off_axis.is_empty());
        assert_eq!(blocking.len(), 1);
        assert_eq!(
            blocking[0].get("reason").and_then(Value::as_str),
            Some("modeled_thread_off_axis")
        );
    }

    #[test]
    fn off_axis_nonturning_row_includes_source_faces_and_routes_to_milling() {
        let mut reg = JsonMap::new();
        reg.insert(
            "source_face_ids".to_string(),
            serde_json::json!([12, 13, 14]),
        );
        let row = build_off_axis_thread_nonturning_row("modeled:thread_0", &reg);
        assert_eq!(row.get("kind").and_then(Value::as_str), Some("off_axis_thread"));
        assert_eq!(row.get("route_to").and_then(Value::as_str), Some("cnc_milling"));
        assert!(row.get("handoff_reason").is_none());
        assert_eq!(
            row.get("source_face_ids"),
            Some(&serde_json::json!([12, 13, 14]))
        );
    }

    fn make_id_r02_bore_features() -> Vec<JsonMap<String, Value>> {
        let c = (-9.8_f64, 15.8_f64); // Ø32 bore (R16) meeting floor wall at Z=-10 with R0.2 fillet
        let r = 0.2_f64;
        vec![
            serde_json::from_value(serde_json::json!({
                "feature_id": "profile:section:0:10",
                "recognition": "recognized",
                "kind": "face",
                "profile_kind": "line",
                "side": "radial_wall",
                "points_zr": [[-10.0, 8.0], [-10.0, 15.8]]
            }))
            .unwrap(),
            serde_json::from_value(serde_json::json!({
                "feature_id": "profile:section:0:11",
                "recognition": "recognized",
                "kind": "fillet",
                "profile_kind": "arc",
                "side": "id",
                "center_zr_mm": [c.0, c.1],
                "radius_mm": r,
                "sweep_rad": -std::f64::consts::FRAC_PI_2,
                "points_zr": [
                    [-10.0, 15.8],
                    [
                        c.0 + r * (3.0 * std::f64::consts::FRAC_PI_4).cos(),
                        c.1 + r * (3.0 * std::f64::consts::FRAC_PI_4).sin()
                    ],
                    [-9.8, 16.0]
                ]
            }))
            .unwrap(),
            serde_json::from_value(serde_json::json!({
                "feature_id": "profile:section:0:12",
                "recognition": "recognized",
                "kind": "cylinder",
                "profile_kind": "line",
                "side": "id",
                "points_zr": [[-9.8, 16.0], [0.0, 16.0]]
            }))
            .unwrap(),
        ]
    }

    fn make_planned_id_arc_ops(tool_id: &str) -> JsonMap<String, Value> {
        serde_json::from_value(serde_json::json!({
            "ok": true,
            "operations": [
                {
                    "setup_id": "turning",
                    "feature_id": "profile:section:0:11",
                    "strategy": "profile",
                    "operation_kind": "id_rough",
                    "tool_id": tool_id,
                    "entry_diameter_mm": 20.0,
                    "cutting": {
                        "finish_allowance_mm": 0.25,
                        "radial_step_mm": 1.0,
                        "feed": 0.15
                    }
                },
                {
                    "setup_id": "turning",
                    "feature_id": "profile:section:0:11",
                    "strategy": "profile",
                    "operation_kind": "id_finish",
                    "tool_id": tool_id,
                    "entry_diameter_mm": 20.0,
                    "cutting": {
                        "finish_allowance_mm": 0.0,
                        "radial_step_mm": 1.0,
                        "feed": 0.15
                    }
                }
            ],
            "selected_tools": [],
            "corner_specs": [],
            "deviations": []
        }))
        .unwrap()
    }

    #[test]
    fn pt012506_id_r02_bore_fillet_upgrades_to_r02_boring_bar_when_available() {
        crate::init_runtime_hooks();
        let machine = crate::machine::load_machine(&crate::machine::default_machine_id()).unwrap();
        let config = crate::uploaded_turning::development_configuration(Some(&machine)).unwrap();
        let material = serde_json::json!({"grade": "316L", "iso_group": "M", "hardness_hb": 217.0});
        let features = make_id_r02_bore_features();

        // Pick an R0.4 boring bar from the machine pool as the initial op tool.
        let r04_bar = crate::uploaded_turning::_candidates(&config, &machine, "bore", &material)
            .unwrap()
            .into_iter()
            .find(|t| {
                val_f64(_quantity(t, "nose_radius_mm").as_ref())
                    .is_some_and(|nr| (nr - 0.4).abs() < 1e-6)
                    && val_f64(_quantity(t, "min_bore_mm").as_ref()).is_some_and(|mb| mb <= 20.0)
            })
            .expect("expected at least one R0.4 boring bar candidate");
        let r04_aid = r04_bar["assembly_id"].as_str().unwrap().to_string();

        let mut planned = make_planned_id_arc_ops(&r04_aid);
        let options: JsonMap<String, Value> =
            serde_json::from_value(serde_json::json!({"internal_corner_radius_max_mm": 0.4}))
                .unwrap();

        let blocked = upgrade_or_accept_concave_fillets(
            &mut planned,
            &features,
            &config,
            &machine,
            &material,
            &options,
        )
        .unwrap();
        assert!(
            blocked.is_none(),
            "R0.2 ID bore fillet must upgrade to R0.2 boring bar instead of blocking: {blocked:?}"
        );

        let ops = planned["operations"].as_array().unwrap();
        assert_eq!(
            ops.len(),
            1,
            "positive-allowance id_rough pass on R0.2 concave arc must be dropped when nose==0.2"
        );
        let fin_tid = ops[0]["tool_id"].as_str().unwrap();
        assert_ne!(fin_tid, r04_aid, "expected upgrade away from R0.4 bar");
        let fin_tool = config["tools"][fin_tid].as_object().unwrap();
        let fin_nose = val_f64(_quantity(fin_tool, "nose_radius_mm").as_ref()).unwrap();
        assert!(
            (fin_nose - 0.2).abs() < 1e-6,
            "upgraded boring bar must have R0.2 nose radius, got {fin_nose}"
        );
    }

    #[test]
    fn pt012506_id_r02_bore_fillet_accepts_r04_when_no_r02_bar_available_and_validates_spec() {
        crate::init_runtime_hooks();
        let full_machine =
            crate::machine::load_machine(&crate::machine::default_machine_id()).unwrap();
        let full_config =
            crate::uploaded_turning::development_configuration(Some(&full_machine)).unwrap();
        let material = serde_json::json!({"grade": "316L", "iso_group": "M", "hardness_hb": 217.0});

        // Pick a real R0.4 boring bar that fits the Ø20 pilot bore, then restrict `tool_pool`
        // to ONLY that R0.4 bar (simulating crib-only mode with no R0.2 boring insert).
        let r04_bar =
            crate::uploaded_turning::_candidates(&full_config, &full_machine, "bore", &material)
                .unwrap()
                .into_iter()
                .find(|t| {
                    val_f64(_quantity(t, "nose_radius_mm").as_ref())
                        .is_some_and(|nr| (nr - 0.4).abs() < 1e-6)
                        && val_f64(_quantity(t, "min_bore_mm").as_ref())
                            .is_some_and(|mb| mb <= 20.0)
                })
                .expect("expected at least one R0.4 boring bar candidate");
        let r04_aid = r04_bar["assembly_id"].as_str().unwrap().to_string();

        let mut machine = full_machine.clone();
        machine.insert(
            "tool_pool".to_string(),
            serde_json::json!({
                "max_tier": 1,
                "tiers": { r04_aid.clone(): 1 }
            }),
        );
        let config = crate::uploaded_turning::development_configuration(Some(&machine)).unwrap();
        let features = make_id_r02_bore_features();

        // 1. With allowance 0.4 and strict=false: cleanly accepts R0.4 without blocking.
        let mut planned = make_planned_id_arc_ops(&r04_aid);
        let options: JsonMap<String, Value> =
            serde_json::from_value(serde_json::json!({"internal_corner_radius_max_mm": 0.4}))
                .unwrap();
        let blocked = upgrade_or_accept_concave_fillets(
            &mut planned,
            &features,
            &config,
            &machine,
            &material,
            &options,
        )
        .unwrap();
        assert!(
            blocked.is_none(),
            "R0.2 ID bore fillet must accept R0.4 when no R0.2 bar exists and allowance >= 0.4"
        );
        let ops = planned["operations"].as_array().unwrap();
        assert_eq!(ops.len(), 1, "id_rough pass on R0.2 arc must be dropped");
        assert_eq!(
            ops[0]["accepted_concave_nose_radius_mm"],
            serde_json::json!(0.4)
        );

        let specs: Vec<JsonMap<String, Value>> = planned["corner_specs"]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_object().unwrap().clone())
            .collect();
        assert_eq!(specs.len(), 1);
        assert_eq!(
            specs[0]["concave_fillet_feature_id"],
            serde_json::json!("profile:section:0:11")
        );

        let devs = planned["deviations"].as_array().unwrap();
        assert_eq!(devs.len(), 1);
        assert_eq!(devs[0]["kind"], serde_json::json!("internal_corner_radius"));
        assert_eq!(devs[0]["radius_mm"], serde_json::json!(0.4));
        assert_eq!(devs[0]["relief_groove_available"], serde_json::json!(false));
        assert_eq!(
            devs[0]["relief_groove_unavailable_reason"],
            serde_json::json!("Relief grooves are not supported on existing small bore fillets.")
        );

        // Validate the emitted corner spec through `validate_corner_specs`.
        let r04_row = tool_rows(&machine)
            .unwrap()
            .into_iter()
            .find(|r| r.get("assembly_id").and_then(Value::as_str) == Some(r04_aid.as_str()))
            .expect("R0.4 tool row");
        let mut tool_row_map = r04_row;
        let nom = crate::iso_tooling::nominal_tool_geometry(&tool_row_map);
        tool_row_map.insert(
            "cutting_polygon".to_string(),
            nom.get("cutting_polygon_zr_mm").cloned().unwrap(),
        );
        tool_row_map.insert(
            "reference_point".to_string(),
            Value::String("nose_centre".to_string()),
        );
        let tc = crate::resource_adapters::adapt_tool(
            &tool_row_map,
            "test",
            "iso_nominal",
            None,
            None,
        );
        let mut tools = IndexMap::new();
        tools.insert(r04_aid.clone(), tc);
        crate::corner_deviations::validate_corner_specs(&features, &specs, &tools, &options)
            .expect("accepted concave fillet corner spec must pass validate_corner_specs");

        // 2. With sharp_internal_corners_required=true: still blocks honestly with side "id".
        let mut planned_strict = make_planned_id_arc_ops(&r04_aid);
        let strict_options: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "internal_corner_radius_max_mm": 0.4,
            "sharp_internal_corners_required": true
        }))
        .unwrap();
        let strict_blocked = upgrade_or_accept_concave_fillets(
            &mut planned_strict,
            &features,
            &config,
            &machine,
            &material,
            &strict_options,
        )
        .unwrap();
        assert_eq!(
            strict_blocked,
            Some((
                "profile:section:0:11".to_string(),
                0.2,
                0.4,
                "id".to_string()
            ))
        );
    }
}
