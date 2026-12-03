//! Part 7 of `lathe_cam/v1_engine.py`: as-made STEP export, `_run_once`, holding/handoff
//! checks, `_run_tiers`, stock-route fallback, `run_v1_provisional`, `run_v1_job`, and `_run_v1_job`.

use std::collections::BTreeSet;
use std::path::Path;

use sc_py::MonotonicTimer;

use sc_occ::gp::gp_Trsf;
use sc_occ::BRepBuilderAPI::BRepBuilderAPI_Transform;
use sc_occ::BRepGProp::brepgprop;
use sc_occ::GProp::GProp_GProps;
use sc_occ::IFSelect::IFSelect_RetDone;
use sc_occ::Interface::Interface_Static;
use sc_occ::STEPControl::{STEPControl_AsIs, STEPControl_Writer};
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{py_json_dumps, py_round, py_sha256_hex, IndexMap, JsonMap, ScError, ScResult, Value};

use crate::budgets::request_timeout;
use crate::cutting_data::tool_life;
use crate::feature_tolerances::{requested as tolerances_requested, ToleranceState};
use crate::issue_geometry::{attach_empty, GeometryIndex};
use crate::part_grooves::{attach_corner_geometry, name_ring_changes, translate_result_ids};
use crate::plan_optimizer::{optimize, optimize_settings, SingleRunner};
use crate::procurable_tools::rows_cache;
use crate::result_v1::{empty_result, result_issue};
use crate::second_setup::filled_target;
use crate::section_target::geometry_3d;
use crate::taper_features::standard_features;
use crate::tool_availability as ta;

use super::part_01::_block;
use super::part_03::_setup_sheet;
use super::part_04::{_file_entry, _one_setup_check, mat4_inv};
use super::part_06::_run;
use super::{
    current_skipped_routes, extract_shape, push_json_array_item, warning_message,
    with_skipped_routes, AsMadeState, OwnedGeometryIndex, RunOptions, RunSideState, V1Cache,
    V1ControlError, ENGINE_VERSION,
};

pub const AS_MADE_FILE: &str = "as_made_part.step";
pub const AS_MADE_TARGET_KINDS: &[&str] = &[
    "relief_groove",
    "thread_runout_groove",
    "relief_standard",
    "centre_hole_standard",
    "drilled_bore_size",
    "socket_standard_depth",
    "unreachable_stock_stays",
    "tap_drill_depth",
    "thread_profile",
    "worm_profile",
    "groove_width",
    "drill_point_bottom",
];
pub const AS_MADE_CORNER_KIND: &str = "internal_corner_radius";
pub const AS_MADE_HOLE_KIND: &str = "tailstock_centre_hole";

pub const HOLDING_BLOCK_REASONS: &[&str] = &[
    "second_setup_no_grip_surface",
    "second_setup_grip_diameter_out_of_range",
    "second_setup_grip_too_short",
    "second_setup_grip_on_thread",
    "second_setup_grip_insufficient",
];

// py: lathe_cam/v1_engine.py::_as_made_shape @ 54577c5b58b4
pub fn _as_made_shape(state: &AsMadeState) -> ScResult<(TopoDS_Shape, TopoDS_Shape)> {
    let mut geometry = state.geometry.clone();
    if !state.loops.is_empty() {
        geometry = filled_target(&geometry, &[], "as_made_part", &state.loops)?;
    }
    let arr = state
        .frame
        .get("source_to_canonical")
        .and_then(|v| v.as_array())
        .ok_or_else(|| ScError::ValueError("source_to_canonical missing".to_string()))?;
    if arr.len() != 4 {
        return Err(ScError::ValueError(
            "source_to_canonical must be 4x4".to_string(),
        ));
    }
    let mut m = [[0.0_f64; 4]; 4];
    for (r, row_v) in arr.iter().enumerate() {
        let row = row_v
            .as_array()
            .ok_or_else(|| ScError::ValueError("matrix row must be array".to_string()))?;
        for (c, v) in row.iter().enumerate().take(4) {
            m[r][c] = v.as_f64().unwrap_or(0.0);
        }
    }
    let inv = mat4_inv(&m)?;
    let mut trsf = gp_Trsf::new();
    trsf.SetValues(
        inv[0][0], inv[0][1], inv[0][2], inv[0][3], inv[1][0], inv[1][1], inv[1][2], inv[1][3],
        inv[2][0], inv[2][1], inv[2][2], inv[2][3],
    )
    .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let g3d = geometry_3d(&geometry)?;
    let canonical_shape = extract_shape(&g3d)?.clone();
    let mut xform = BRepBuilderAPI_Transform::new(&canonical_shape, &trsf, true)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let transformed = xform
        .Shape()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    Ok((canonical_shape, transformed))
}

// py: lathe_cam/v1_engine.py::_step_bytes @ 745e058d4731
pub fn _step_bytes(shape: &TopoDS_Shape) -> ScResult<Vec<u8>> {
    Interface_Static::SetCVal("write.step.schema", "AP214IS")
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    Interface_Static::SetCVal("write.step.unit", "MM")
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let mut writer = STEPControl_Writer::new();
    writer
        .Transfer(shape, STEPControl_AsIs)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    writer
        .write_to_bytes(AS_MADE_FILE)
        .map_err(|_| ScError::RuntimeError("The as-made STEP export failed.".to_string()))
}

// py: lathe_cam/v1_engine.py::_shape_volume @ 3ec87f7d7095
pub fn _shape_volume(shape: &TopoDS_Shape) -> ScResult<f64> {
    let mut props = GProp_GProps::new();
    brepgprop::VolumeProperties(shape, &mut props)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    Ok(py_round(props.Mass().abs(), 3))
}

// py: lathe_cam/v1_engine.py::_finish_as_made @ 5ec7bd98c596
pub fn _finish_as_made(
    result: &mut JsonMap<String, Value>,
    side: &mut RunSideState,
    output_dir: Option<&Path>,
) {
    _finish_as_made_with_purpose(result, side, output_dir, None);
}

/// Build (or skip in quote-only in-memory mode) the 3D as-made STEP artifact while
/// preserving all deviation/part-change metadata (`change_kinds`, `changed_face_ids`,
/// `not_included`, warnings).
pub fn _finish_as_made_with_purpose(
    result: &mut JsonMap<String, Value>,
    side: &mut RunSideState,
    output_dir: Option<&Path>,
    purpose: Option<&str>,
) {
    let state = side.as_made.take();
    let added_hole = side.as_made_hole;
    side.as_made_hole = false;
    let corners_failed = result
        .shift_remove("_as_made_corners_failed")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);

    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    for key in ["deviations", "part_changes"] {
        if let Some(arr) = result.get(key).and_then(|v| v.as_array()) {
            for r in arr {
                if let Some(obj) = r.as_object() {
                    rows.push(obj.clone());
                }
            }
        }
    }
    let mut kinds_set: BTreeSet<String> = rows
        .iter()
        .filter_map(|r| r.get("kind").and_then(|v| v.as_str()).map(String::from))
        .collect();
    if added_hole {
        kinds_set.insert(AS_MADE_HOLE_KIND.to_string());
    }
    let kinds: Vec<String> = kinds_set.into_iter().collect();
    let mut faces_set: BTreeSet<i64> = BTreeSet::new();
    for r in &rows {
        if let Some(arr) = r.get("face_ids").and_then(|v| v.as_array()) {
            for f in arr {
                if let Some(fid) = f.as_i64() {
                    if !f.is_boolean() {
                        faces_set.insert(fid);
                    }
                }
            }
        }
    }
    let faces: Vec<Value> = faces_set.into_iter().map(Value::from).collect();
    let is_known = |k: &str| {
        AS_MADE_TARGET_KINDS.contains(&k) || k == AS_MADE_CORNER_KIND || k == AS_MADE_HOLE_KIND
    };
    let not_included: Vec<String> = kinds.iter().filter(|k| !is_known(k)).cloned().collect();

    let mut entry = JsonMap::new();
    entry.insert("status".to_string(), Value::String("not_built".to_string()));
    entry.insert("reason".to_string(), Value::Null);
    entry.insert("file".to_string(), Value::Null);
    entry.insert("sha256".to_string(), Value::Null);
    entry.insert(
        "frame_id".to_string(),
        Value::String("original_step".to_string()),
    );
    entry.insert("units".to_string(), Value::String("mm".to_string()));
    entry.insert(
        "change_kinds".to_string(),
        Value::Array(kinds.iter().cloned().map(Value::String).collect()),
    );
    entry.insert("changed_face_ids".to_string(), Value::Array(faces));
    entry.insert(
        "not_included".to_string(),
        Value::Array(not_included.iter().cloned().map(Value::String).collect()),
    );
    entry.insert("volume_mm3".to_string(), Value::Null);

    let verdict = result.get("verdict").and_then(|v| v.as_str()).unwrap_or("");
    let has_uncovered = result
        .get("uncovered_features")
        .and_then(|v| v.as_array())
        .is_some_and(|a| !a.is_empty());

    if verdict != "verified" {
        entry.insert(
            "reason".to_string(),
            Value::String("no_verified_plan".to_string()),
        );
    } else if has_uncovered {
        entry.insert(
            "reason".to_string(),
            Value::String("other_process_features".to_string()),
        );
    } else if !not_included.is_empty() {
        entry.insert(
            "reason".to_string(),
            Value::String("change_kind_not_modelled".to_string()),
        );
    } else if kinds.is_empty() {
        entry.insert("status".to_string(), Value::String("unchanged".to_string()));
        entry.insert("reason".to_string(), Value::Null);
    } else if state.is_none() {
        entry.insert(
            "reason".to_string(),
            Value::String("target_not_available".to_string()),
        );
    } else if corners_failed && kinds.iter().any(|k| k == AS_MADE_CORNER_KIND) {
        entry.insert(
            "reason".to_string(),
            Value::String("corner_material_unresolved".to_string()),
        );
        entry.insert(
            "not_included".to_string(),
            Value::Array(vec![Value::String(AS_MADE_CORNER_KIND.to_string())]),
        );
    } else if purpose == Some("quote") && output_dir.is_none() {
        entry.insert(
            "reason".to_string(),
            Value::String("quote_skipped".to_string()),
        );
    } else if let Some(st) = state {
        #[cfg(not(feature = "full-3d-sim"))]
        {
            let _ = st;
            entry.insert(
                "reason".to_string(),
                Value::String("as_made_3d_disabled".to_string()),
            );
        }
        #[cfg(feature = "full-3d-sim")]
        {
        let started = MonotonicTimer::now();
        match _as_made_shape(&st).and_then(|(_, sh)| _step_bytes(&sh).map(|d| (sh, d))) {
            Err(exc) => {
                let err_name = match exc {
                    ScError::ValueError(_) => "ValueError",
                    ScError::RuntimeError(_) => "RuntimeError",
                    _ => "RuntimeError",
                };
                entry.insert(
                    "reason".to_string(),
                    Value::String(format!("as_made_build_failed: {err_name}")),
                );
            }
            Ok((shape, data)) => {
                let vol = _shape_volume(&shape).ok();
                entry.insert("status".to_string(), Value::String("built".to_string()));
                entry.insert("sha256".to_string(), Value::String(py_sha256_hex(&data)));
                entry.insert(
                    "volume_mm3".to_string(),
                    vol.map(Value::from).unwrap_or(Value::Null),
                );
                entry.insert(
                    "seconds".to_string(),
                    Value::from(py_round(started.elapsed().as_secs_f64(), 3)),
                );
                if let Some(dir) = output_dir {
                    if std::fs::create_dir_all(dir).is_ok()
                        && std::fs::write(dir.join(AS_MADE_FILE), &data).is_ok()
                    {
                        push_json_array_item(
                            result,
                            "files",
                            Value::Object(_file_entry(AS_MADE_FILE, &data, "model/step")),
                        );
                        entry.insert("file".to_string(), Value::String(AS_MADE_FILE.to_string()));
                    }
                }
            }
        }
        }
    }
    result.insert("as_made".to_string(), Value::Object(entry));
}

// py: lathe_cam/v1_engine.py::_run_once @ 8681cb133e80
#[allow(clippy::too_many_arguments)]
pub fn _run_once(
    step_path: &str,
    request: &JsonMap<String, Value>,
    result: &mut JsonMap<String, Value>,
    side: &mut RunSideState,
    mut progress: Option<&mut (dyn FnMut(&str, f64) -> Result<(), V1ControlError> + '_)>,
    output_dir: Option<&Path>,
    mut provisional: Option<&mut (dyn FnMut(&JsonMap<String, Value>) + '_)>,
    opts: &mut RunOptions<'_>,
) -> Result<(), V1ControlError> {
    let mut tol_state: Option<ToleranceState> = None;
    let mut issue_geom: Option<OwnedGeometryIndex> = None;
    let mut feature_id_map: Option<IndexMap<String, String>> = None;
    let mut final_faces: Option<IndexMap<String, Vec<i64>>> = None;

    if request
        .get("machine")
        .is_some_and(|v| !v.is_null() && v.as_object().is_none_or(|m| !m.is_empty()))
    {
        if let Some(Value::Object(dq)) = result.get_mut("data_quality") {
            dq.insert(
                "machine_profile".to_string(),
                Value::String("d2o".to_string()),
            );
        }
    }

    let run_res = _run(
        step_path,
        request,
        result,
        side,
        progress.as_deref_mut(),
        output_dir,
        opts,
        Some(&mut tol_state),
        provisional.as_deref_mut(),
        Some((&mut issue_geom, &mut feature_id_map, &mut final_faces)),
        None,
        &[],
        &[],
    );
    match run_res {
        Ok(()) => {
            _one_setup_check(result);
        }
        Err(V1ControlError::PlanOnlyDone) => return Err(V1ControlError::PlanOnlyDone),
        Err(V1ControlError::Decided) => return Err(V1ControlError::Decided),
        Err(V1ControlError::Timeout(msg)) => {
            result.insert("verdict".to_string(), Value::String("error".to_string()));
            let _ = _block(result, "engine_timeout", Some(&msg), &[], None, None, None);
        }
        Err(V1ControlError::Error(exc)) => {
            result.insert("verdict".to_string(), Value::String("error".to_string()));
            let _ = _block(
                result,
                "internal_error",
                Some(&exc.to_string()),
                &[],
                None,
                None,
                None,
            );
        }
    }

    if tolerances_requested(Some(&Value::Object(request.clone()))) {
        if let Some(ref mut st) = tol_state {
            st.finalize(result);
        } else {
            result.insert("tolerance_plan".to_string(), Value::Array(Vec::new()));
        }
    }

    if let Some(ref owned_idx) = issue_geom {
        let mut idx = GeometryIndex::__init__(&owned_idx.geometry);
        if !owned_idx.face_features_rows.is_empty() {
            idx.add_face_features(&owned_idx.face_features_rows);
        }
        for (sec, feats) in &owned_idx.sections {
            idx.add_section(sec, feats);
        }
        if let Some(ref ff) = final_faces {
            idx.final_faces = Some(ff.clone());
        }
        idx.attach(result);
        if let Some(ref id_map) = feature_id_map {
            if !id_map.is_empty() {
                attach_corner_geometry(result, &idx, id_map);
            }
        }
    }
    if let Some(ref id_map) = feature_id_map {
        if !id_map.is_empty() {
            translate_result_ids(result, id_map);
        }
    }
    attach_empty(result);
    let purpose = request
        .get("client_ref")
        .and_then(|v| v.as_object())
        .and_then(|c| c.get("purpose"))
        .and_then(|v| v.as_str());
    _finish_as_made_with_purpose(result, side, output_dir, purpose);
    Ok(())
}

// py: lathe_cam/v1_engine.py::_holding_blockers @ 86c30ef0bfad
pub fn _holding_blockers(result: &JsonMap<String, Value>) -> Vec<JsonMap<String, Value>> {
    result
        .get("blockers")
        .and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .filter_map(|v| v.as_object().cloned())
                .filter(|b| {
                    b.get("code").and_then(|v| v.as_str()) == Some("second_setup_required")
                        && b.get("reason")
                            .and_then(|v| v.as_str())
                            .is_some_and(|r| HOLDING_BLOCK_REASONS.contains(&r))
                })
                .collect()
        })
        .unwrap_or_default()
}

// py: lathe_cam/v1_engine.py::_hands_off @ 9e3094cc5fd2
pub fn _hands_off(result: &JsonMap<String, Value>, request: &JsonMap<String, Value>) -> bool {
    let family = request
        .get("routing")
        .and_then(|v| v.as_object())
        .and_then(|r| r.get("family"))
        .and_then(|v| v.as_str());
    if family != Some("turn_mill") {
        return false;
    }
    let codes: Vec<(Option<&str>, Option<&str>)> = result
        .get("blockers")
        .and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .filter_map(|v| v.as_object())
                .map(|b| {
                    (
                        b.get("code").and_then(|c| c.as_str()),
                        b.get("reason").and_then(|r| r.as_str()),
                    )
                })
                .collect()
        })
        .unwrap_or_default();
    codes
        .iter()
        .any(|(_, reason)| *reason == Some("entry_bore_tool_unavailable"))
        && codes.iter().all(|(code, reason)| {
            *code == Some("milling_handoff_pending")
                || *reason == Some("entry_bore_tool_unavailable")
        })
}

// py: lathe_cam/v1_engine.py::_run_tiers @ 5b0a27d0769f
#[allow(clippy::too_many_arguments)]
pub fn _run_tiers(
    step_path: &str,
    request: &JsonMap<String, Value>,
    first: JsonMap<String, Value>,
    side: &mut RunSideState,
    progress: Option<&mut (dyn FnMut(&str, f64) -> Result<(), V1ControlError> + '_)>,
    output_dir: Option<&Path>,
    provisional: Option<&mut (dyn FnMut(&JsonMap<String, Value>) + '_)>,
    handoff: &[JsonMap<String, Value>],
    reverse: bool,
    jaw_clearance: f64,
) -> Result<JsonMap<String, Value>, V1ControlError> {
    let mut cache = V1Cache::default();
    _run_tiers_with_cache(
        step_path,
        request,
        first,
        side,
        progress,
        output_dir,
        provisional,
        handoff,
        reverse,
        jaw_clearance,
        &mut cache,
    )
}

/// Same as [`_run_tiers`], sharing a caller-owned [`V1Cache`] across outer retries
/// (jaw-clearance restarts, handoff retries, and reverse-setup retries).
#[allow(clippy::too_many_arguments)]
pub fn _run_tiers_with_cache(
    step_path: &str,
    request: &JsonMap<String, Value>,
    mut first: JsonMap<String, Value>,
    side: &mut RunSideState,
    mut progress: Option<&mut (dyn FnMut(&str, f64) -> Result<(), V1ControlError> + '_)>,
    output_dir: Option<&Path>,
    mut provisional: Option<&mut (dyn FnMut(&JsonMap<String, Value>) + '_)>,
    handoff: &[JsonMap<String, Value>],
    reverse: bool,
    jaw_clearance: f64,
    cache: &mut V1Cache,
) -> Result<JsonMap<String, Value>, V1ControlError> {
    let mut tiers = vec![ta::OWNED];
    let limit = match (
        ta::not_available_items(request),
        ta::catalogue_allowed(request),
        request_timeout(Some(request)),
    ) {
        (Ok(na), Ok(cat), Ok(lim)) => {
            if !na.is_empty() {
                tiers.push(ta::NOT_AVAILABLE_TIER);
            }
            if cat {
                tiers.push(ta::CATALOGUE);
            }
            lim
        }
        (Err(exc), _, _) | (_, Err(exc), _) | (_, _, Err(exc)) => {
            let _ = _block(
                &mut first,
                "invalid_request",
                Some(exc.message()),
                &[],
                None,
                None,
                None,
            );
            return Ok(first);
        }
    };

    let started = MonotonicTimer::now();
    let mut last_pct = 0.0_f64;

    let initial = first.clone();
    let mut result = first;
    let mut first_attempt: Option<JsonMap<String, Value>> = None;
    let mut tried: Vec<i64> = Vec::new();

    for tier in tiers {
        if !tried.is_empty() {
            if !ta::tool_blocked(&result) {
                break;
            }
            if started.elapsed().as_secs_f64() > limit / 2.0 {
                let msg = warning_message("tool_tier_fallback_skipped").unwrap_or("");
                let w = result_issue(
                    "tool_tier_fallback_skipped",
                    "warning",
                    msg,
                    &[],
                    None,
                    None,
                    None,
                );
                push_json_array_item(&mut result, "warnings", Value::Object(w));
                break;
            }
            result = initial.clone();
            *side = RunSideState::default();
        }
        tried.push(tier);
        let mut mono_progress = |stage: &str, pct: f64| -> Result<(), V1ControlError> {
            if pct > last_pct {
                last_pct = pct;
            }
            if let Some(cb) = progress.as_deref_mut() {
                cb(stage, last_pct)?;
            }
            Ok(())
        };
        let mut opts = RunOptions {
            max_tier: Some(tier),
            cache: Some(&mut *cache),
            second: None,
            handoff: handoff.to_vec(),
            reverse,
            jaw_clearance,
            deadline: None,
        };
        _run_once(
            step_path,
            request,
            &mut result,
            side,
            Some(&mut mono_progress),
            output_dir,
            provisional.as_deref_mut(),
            &mut opts,
        )?;
        if first_attempt.is_none() {
            first_attempt = Some(ta::attempt(&result));
        }
    }

    let missing: Vec<String> = result
        .get("tools_to_procure")
        .and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .filter_map(|p| {
                    let o = p.as_object()?;
                    if o.get("source").and_then(|v| v.as_str()) == Some(ta::SOURCE) {
                        o.get("tool_key").and_then(|v| v.as_str()).map(String::from)
                    } else {
                        None
                    }
                })
                .collect()
        })
        .unwrap_or_default();
    if !missing.is_empty() {
        let w = result_issue(
            "tool_not_available_used",
            "warning",
            &format!(
                "The program needs tools that D2O marks as not available: {}. Get these tools before the run.",
                missing.join(", ")
            ),
            &[],
            None,
            None,
            None,
        );
        push_json_array_item(&mut result, "warnings", Value::Object(w));
    }

    let tier_used = *tried.last().unwrap_or(&ta::OWNED);
    let tools_needed = ta::tools_needed(&result, first_attempt.as_ref(), tier_used);
    let mut avail = JsonMap::new();
    avail.insert("tier_used".to_string(), Value::from(tier_used));
    avail.insert(
        "tiers_tried".to_string(),
        Value::Array(tried.into_iter().map(Value::from).collect()),
    );
    avail.insert(
        "available_attempt".to_string(),
        first_attempt.map(Value::Object).unwrap_or(Value::Null),
    );
    avail.insert(
        "tools_needed".to_string(),
        Value::Array(tools_needed.into_iter().map(Value::Object).collect()),
    );
    result.insert("tool_availability".to_string(), Value::Object(avail));
    Ok(result)
}

// py: lathe_cam/v1_engine.py::_passes @ 9a821eb65df7
pub fn _passes(result: &JsonMap<String, Value>) -> bool {
    if result.get("verdict").and_then(|v| v.as_str()) == Some("verified") {
        return true;
    }
    let blockers = result
        .get("blockers")
        .and_then(|v| v.as_array())
        .map(|a| a.as_slice())
        .unwrap_or(&[]);
    !blockers.is_empty()
        && blockers.iter().all(|b| {
            b.as_object()
                .and_then(|o| o.get("code"))
                .and_then(|c| c.as_str())
                == Some("milling_handoff_pending")
        })
}

// py: lathe_cam/v1_engine.py::_next_stock_route @ e658c2f82e2d
pub fn _next_stock_route<F>(
    result: JsonMap<String, Value>,
    initial_routes: Option<Vec<JsonMap<String, Value>>>,
    mut planned: F,
) -> Result<JsonMap<String, Value>, V1ControlError>
where
    F: FnMut() -> Result<
        (JsonMap<String, Value>, Option<Vec<JsonMap<String, Value>>>),
        V1ControlError,
    >,
{
    if _passes(&result) {
        return Ok(result);
    }
    let mut first = result.clone();
    let mut cur = result;
    let mut cur_routes = initial_routes;
    let mut is_first = true;
    let mut skipped = current_skipped_routes();

    let tools_only = |out: &JsonMap<String, Value>| -> bool {
        let blockers: Vec<&JsonMap<String, Value>> = out
            .get("blockers")
            .and_then(|v| v.as_array())
            .map(|a| {
                a.iter()
                    .filter_map(|v| v.as_object())
                    .filter(|b| {
                        b.get("code").and_then(|c| c.as_str()) != Some("milling_handoff_pending")
                    })
                    .collect()
            })
            .unwrap_or_default();
        !blockers.is_empty()
            && blockers.iter().all(|b| {
                b.get("code")
                    .and_then(|c| c.as_str())
                    .is_some_and(|c| ta::TOOL_BLOCKERS.contains(&c))
            })
    };

    loop {
        let rows: Vec<JsonMap<String, Value>> = cur_routes.clone().unwrap_or_else(|| {
            cur.get("stock")
                .and_then(|v| v.as_object())
                .and_then(|s| s.get("routes"))
                .and_then(|v| v.as_array())
                .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
                .unwrap_or_default()
        });
        let chosen = rows.iter().find_map(|row| {
            if row.get("chosen").and_then(|v| v.as_bool()) == Some(true) {
                row.get("route").and_then(|v| v.as_str()).map(String::from)
            } else {
                None
            }
        });
        if !is_first && tools_only(&cur) && !tools_only(&first) {
            first = cur.clone();
        }
        let Some(chosen_route) = chosen else {
            return Ok(first);
        };
        if skipped.contains(&chosen_route) {
            return Ok(first);
        }
        skipped.insert(chosen_route);
        let any_left = rows.iter().any(|row| {
            row.get("available").and_then(|v| v.as_bool()) == Some(true)
                && row
                    .get("route")
                    .and_then(|v| v.as_str())
                    .is_some_and(|r| !skipped.contains(r))
        });
        if !any_left {
            return Ok(first);
        }
        let (next_res, next_routes) = with_skipped_routes(skipped.clone(), &mut planned)?;
        cur = next_res;
        cur_routes = next_routes;
        is_first = false;
        if _passes(&cur) {
            let mut sorted_skipped: Vec<String> = skipped.iter().cloned().collect();
            sorted_skipped.sort();
            let base = warning_message("stock_route_fallback").unwrap_or("");
            let w = result_issue(
                "stock_route_fallback",
                "warning",
                &format!("{base} Skipped: {}.", sorted_skipped.join(", ")),
                &[],
                None,
                None,
                None,
            );
            push_json_array_item(&mut cur, "warnings", Value::Object(w));
            return Ok(cur);
        }
    }
}

// py: lathe_cam/v1_engine.py::run_v1_provisional @ d4567339673c
pub fn run_v1_provisional(
    step_path: &str,
    request: &JsonMap<String, Value>,
    mut provisional: impl FnMut(&JsonMap<String, Value>),
) -> bool {
    match optimize_settings(Some(request)) {
        Ok(Some(_)) | Err(_) => return false,
        Ok(None) => {}
    }
    let mut reported = false;
    let mut report = |value: &JsonMap<String, Value>| {
        provisional(value);
        reported = true;
    };
    let mut stop_at_simulate = |stage: &str, _pct: f64| -> Result<(), V1ControlError> {
        if stage == "simulate" {
            return Err(V1ControlError::PlanOnlyDone);
        }
        Ok(())
    };
    let _guard = rows_cache();
    let _ = _run_v1_job_inner(
        step_path,
        request,
        Some(&mut stop_at_simulate),
        None,
        None,
        Some(&mut report),
    );
    reported
}

// py: lathe_cam/v1_engine.py::run_v1_job @ 3c9d156df2da
pub fn run_v1_job(
    step_path: &str,
    request: &JsonMap<String, Value>,
    progress: Option<&mut dyn FnMut(&str, f64)>,
    output_dir: Option<&Path>,
    request_sha256: Option<&str>,
    provisional: Option<&mut dyn FnMut(&JsonMap<String, Value>)>,
) -> JsonMap<String, Value> {
    let _guard = rows_cache();
    _run_v1_job(
        step_path,
        request,
        progress,
        output_dir,
        request_sha256,
        provisional,
    )
}

/// Zero-copy entry point: run the full v1 lathe CAM job directly from a shared
/// `Arc<solidcore_record::brep::Brep>` with zero STEP file writes or re-parsing.
#[allow(clippy::too_many_arguments)]
pub fn run_v1_job_from_solidcore_brep(
    brep: std::sync::Arc<solidcore_record::brep::Brep>,
    label: &str,
    source_sha256: Option<String>,
    request: &JsonMap<String, Value>,
    progress: Option<&mut dyn FnMut(&str, f64)>,
    output_dir: Option<&Path>,
    request_sha256: Option<&str>,
    provisional: Option<&mut dyn FnMut(&JsonMap<String, Value>)>,
) -> JsonMap<String, Value> {
    crate::init_runtime_hooks();
    let key = format!("solidcore://lathe-v1/{label}");
    d2cnc_classifier::geometry_loader::with_solidcore_brep(&key, brep, source_sha256, || {
        run_v1_job(
            &key,
            request,
            progress,
            output_dir,
            request_sha256,
            provisional,
        )
    })
}

/// Zero-copy entry point: run the full v1 lathe CAM job directly from a shared Layer 2
/// [`d2cnc_mfg_model::MfgPartModel`] with zero STEP file writes or re-parsing.
#[allow(clippy::too_many_arguments)]
pub fn run_v1_job_with_mfg_model(
    model: std::sync::Arc<d2cnc_mfg_model::MfgPartModel>,
    label: &str,
    source_sha256: Option<String>,
    request: &JsonMap<String, Value>,
    progress: Option<&mut dyn FnMut(&str, f64)>,
    output_dir: Option<&Path>,
    request_sha256: Option<&str>,
    provisional: Option<&mut dyn FnMut(&JsonMap<String, Value>)>,
) -> JsonMap<String, Value> {
    run_v1_job_from_solidcore_brep(
        std::sync::Arc::clone(model.brep()),
        label,
        source_sha256,
        request,
        progress,
        output_dir,
        request_sha256,
        provisional,
    )
}

// py: lathe_cam/v1_engine.py::_run_v1_job @ aacbda38183d
pub fn _run_v1_job(
    step_path: &str,
    request: &JsonMap<String, Value>,
    mut progress: Option<&mut dyn FnMut(&str, f64)>,
    output_dir: Option<&Path>,
    request_sha256: Option<&str>,
    provisional: Option<&mut dyn FnMut(&JsonMap<String, Value>)>,
) -> JsonMap<String, Value> {
    let has_progress = progress.is_some();
    let mut wrapped_progress = |stage: &str, pct: f64| -> Result<(), V1ControlError> {
        if let Some(cb) = progress.as_deref_mut() {
            cb(stage, pct);
        }
        Ok(())
    };
    let prog_arg: Option<&mut (dyn FnMut(&str, f64) -> Result<(), V1ControlError> + '_)> =
        if has_progress {
            Some(&mut wrapped_progress)
        } else {
            None
        };
    match _run_v1_job_inner(
        step_path,
        request,
        prog_arg,
        output_dir,
        request_sha256,
        provisional,
    ) {
        Ok(res) => res,
        Err(V1ControlError::PlanOnlyDone | V1ControlError::Decided) => {
            let mut ids = JsonMap::new();
            ids.insert(
                "engine_version".to_string(),
                Value::String(ENGINE_VERSION.to_string()),
            );
            ids.insert("verdict".to_string(), Value::String("blocked".to_string()));
            empty_result(&ids)
        }
        Err(V1ControlError::Timeout(msg)) => {
            let mut ids = JsonMap::new();
            ids.insert(
                "engine_version".to_string(),
                Value::String(ENGINE_VERSION.to_string()),
            );
            ids.insert("verdict".to_string(), Value::String("error".to_string()));
            let mut res = empty_result(&ids);
            let _ = _block(
                &mut res,
                "engine_timeout",
                Some(&msg),
                &[],
                None,
                None,
                None,
            );
            res
        }
        Err(V1ControlError::Error(exc)) => {
            let mut ids = JsonMap::new();
            ids.insert(
                "engine_version".to_string(),
                Value::String(ENGINE_VERSION.to_string()),
            );
            ids.insert("verdict".to_string(), Value::String("error".to_string()));
            let mut res = empty_result(&ids);
            let _ = _block(
                &mut res,
                "internal_error",
                Some(&exc.to_string()),
                &[],
                None,
                None,
                None,
            );
            res
        }
    }
}

fn _run_v1_job_inner(
    step_path: &str,
    request: &JsonMap<String, Value>,
    mut progress: Option<&mut (dyn FnMut(&str, f64) -> Result<(), V1ControlError> + '_)>,
    output_dir: Option<&Path>,
    request_sha256: Option<&str>,
    mut provisional: Option<&mut (dyn FnMut(&JsonMap<String, Value>) + '_)>,
) -> Result<JsonMap<String, Value>, V1ControlError> {
    let mut ids = JsonMap::new();
    ids.insert(
        "engine_version".to_string(),
        Value::String(ENGINE_VERSION.to_string()),
    );
    ids.insert("verdict".to_string(), Value::String("blocked".to_string()));
    let mut result = empty_result(&ids);
    if let Some(Value::Object(dq)) = result.get_mut("data_quality") {
        dq.insert(
            "tool_geometry".to_string(),
            Value::String("provisional".to_string()),
        );
        dq.insert(
            "machine_profile".to_string(),
            Value::String("development".to_string()),
        );
        dq.insert("post".to_string(), Value::String("unproven".to_string()));
    }

    let req_sha = match request_sha256 {
        Some(s) if !s.is_empty() => s.to_string(),
        _ => {
            let dump = py_json_dumps(
                &Value::Object(request.clone()),
                true,
                Some((",", ":")),
                false,
            );
            py_sha256_hex(dump.as_bytes())
        }
    };
    result.insert("request_sha256".to_string(), Value::String(req_sha.clone()));

    match optimize_settings(Some(request)) {
        Ok(Some(settings)) => {
            let started = MonotonicTimer::now();
            let mut clock = || started.elapsed().as_secs_f64();
            let mut single_fn: Box<SingleRunner<'_>> = Box::new(
                |sp: &str,
                 req: &JsonMap<String, Value>,
                 od: Option<&str>,
                 rsha: Option<&str>,
                 prog: Option<&mut dyn FnMut(&str, f64)>| {
                    Ok(run_v1_job(sp, req, prog, od.map(Path::new), rsha, None))
                },
            );
            let has_progress = progress.is_some();
            let mut opt_progress = |stage: &str, pct: f64| {
                if let Some(cb) = progress.as_deref_mut() {
                    let _ = cb(stage, pct);
                }
            };
            let opt_prog_arg: Option<&mut dyn FnMut(&str, f64)> = if has_progress {
                Some(&mut opt_progress)
            } else {
                None
            };
            let out = optimize(
                step_path,
                request,
                &settings,
                single_fn.as_mut(),
                opt_prog_arg,
                output_dir,
                Some(&req_sha),
                &mut clock,
            );
            return match out {
                Ok(res) => Ok(res),
                Err(ScError::ValueError(msg)) => {
                    let _ = _block(
                        &mut result,
                        "invalid_request",
                        Some(&msg),
                        &[],
                        None,
                        None,
                        None,
                    );
                    Ok(result)
                }
                Err(exc) => {
                    result.insert("verdict".to_string(), Value::String("error".to_string()));
                    let _ = _block(
                        &mut result,
                        "internal_error",
                        Some(&exc.to_string()),
                        &[],
                        None,
                        None,
                        None,
                    );
                    Ok(result)
                }
            };
        }
        Ok(None) => {}
        Err(ScError::ValueError(msg)) => {
            let _ = _block(
                &mut result,
                "invalid_request",
                Some(&msg),
                &[],
                None,
                None,
                None,
            );
            return Ok(result);
        }
        Err(exc) => {
            result.insert("verdict".to_string(), Value::String("error".to_string()));
            let _ = _block(
                &mut result,
                "internal_error",
                Some(&exc.to_string()),
                &[],
                None,
                None,
                None,
            );
            return Ok(result);
        }
    }

    let _rows_guard = rows_cache();
    let initial = result.clone();
    let mut shared_cache = V1Cache::default();
    let mut run_planned =
        |reverse: bool,
         prog: &mut Option<&mut (dyn FnMut(&str, f64) -> Result<(), V1ControlError> + '_)>,
         prov: &mut Option<&mut (dyn FnMut(&JsonMap<String, Value>) + '_)>|
         -> Result<
            (JsonMap<String, Value>, Option<Vec<JsonMap<String, Value>>>),
            V1ControlError,
        > {
            let mut run_one =
                |jaw_clearance: f64,
                 handoff: &[JsonMap<String, Value>],
                 prog_inner: &mut Option<
                    &mut (dyn FnMut(&str, f64) -> Result<(), V1ControlError> + '_),
                >,
                 prov_inner: &mut Option<&mut (dyn FnMut(&JsonMap<String, Value>) + '_)>|
                 -> Result<(JsonMap<String, Value>, RunSideState), V1ControlError> {
                    let mut out = initial.clone();
                    let mut side = RunSideState::default();
                    if ta::requested(request) {
                        out = _run_tiers_with_cache(
                            step_path,
                            request,
                            out,
                            &mut side,
                            prog_inner.as_deref_mut(),
                            output_dir,
                            prov_inner.as_deref_mut(),
                            handoff,
                            reverse,
                            jaw_clearance,
                            &mut shared_cache,
                        )?;
                    } else {
                        let mut opts = RunOptions {
                            max_tier: None,
                            cache: Some(&mut shared_cache),
                            second: None,
                            handoff: handoff.to_vec(),
                            reverse,
                            jaw_clearance,
                            deadline: None,
                        };
                        _run_once(
                            step_path,
                            request,
                            &mut out,
                            &mut side,
                            prog_inner.as_deref_mut(),
                            output_dir,
                            prov_inner.as_deref_mut(),
                            &mut opts,
                        )?;
                    }
                    Ok((out, side))
                };

            let (mut out, mut side) = run_one(0.0, &[], prog, prov)?;
            let mut jaw_clearance = 0.0_f64;
            if let Some(clearance) = side.jaw_restart_mm.take() {
                jaw_clearance = clearance;
                let (out2, mut side2) = run_one(jaw_clearance, &[], prog, prov)?;
                side2.jaw_restart_mm = None;
                out = out2;
                side = side2;
            }
            let handoff = std::mem::take(&mut side.handoffs);
            if !handoff.is_empty() && _hands_off(&out, request) {
                let (retry, mut retry_side) = run_one(jaw_clearance, &handoff, prog, prov)?;
                retry_side.handoffs.clear();
                let has_no_lathe_tool = retry
                    .get("uncovered_features")
                    .and_then(|v| v.as_array())
                    .is_some_and(|arr| {
                        arr.iter().any(|row| {
                            row.as_object()
                                .and_then(|o| o.get("reason"))
                                .and_then(|v| v.as_str())
                                == Some("no_lathe_tool")
                        })
                    });
                if has_no_lathe_tool {
                    out = retry;
                    side = retry_side;
                }
            }
            let routes = side.stock_routes.take();
            Ok((out, routes))
        };

    let (mut result, mut routes) = run_planned(false, &mut progress, &mut provisional)?;
    let held = _holding_blockers(&result);
    if !held.is_empty() {
        let (mut turned, turned_routes) = run_planned(true, &mut progress, &mut provisional)?;
        let only_handoff = turned
            .get("blockers")
            .and_then(|v| v.as_array())
            .is_none_or(|arr| {
                arr.iter().all(|b| {
                    b.as_object()
                        .and_then(|o| o.get("code"))
                        .and_then(|c| c.as_str())
                        == Some("milling_handoff_pending")
                })
            });
        if only_handoff {
            let fids: Vec<Value> = held
                .iter()
                .flat_map(|b| {
                    b.get("feature_ids")
                        .and_then(|v| v.as_array())
                        .into_iter()
                        .flatten()
                        .cloned()
                })
                .collect();
            let msg = warning_message("second_setup_order_reversed").unwrap_or("");
            let w = result_issue(
                "second_setup_order_reversed",
                "warning",
                msg,
                &fids,
                None,
                None,
                None,
            );
            push_json_array_item(&mut turned, "warnings", Value::Object(w));
            result = turned;
            routes = turned_routes;
        } else {
            let other_reason = turned
                .get("blockers")
                .and_then(|v| v.as_array())
                .and_then(|arr| {
                    arr.iter().find(|b| {
                        b.as_object()
                            .and_then(|o| o.get("code"))
                            .and_then(|c| c.as_str())
                            != Some("milling_handoff_pending")
                    })
                })
                .and_then(|b| b.as_object())
                .and_then(|o| o.get("reason"))
                .cloned()
                .unwrap_or(Value::Null);
            if let Some(Value::Array(blks)) = result.get_mut("blockers") {
                for b in blks.iter_mut() {
                    if let Some(obj) = b.as_object_mut() {
                        if obj.get("code").and_then(|v| v.as_str()) == Some("second_setup_required")
                            && obj
                                .get("reason")
                                .and_then(|v| v.as_str())
                                .is_some_and(|r| HOLDING_BLOCK_REASONS.contains(&r))
                        {
                            obj.insert("reverse_order_reason".to_string(), other_reason.clone());
                        }
                    }
                }
            }
        }
    }

    let std_feats = {
        let feats_slice = result.get("features").and_then(|v| v.as_array());
        let mut devs_and_pcs: Vec<Value> = result
            .get("deviations")
            .and_then(|v| v.as_array())
            .cloned()
            .unwrap_or_default();
        if let Some(pcs) = result.get("part_changes").and_then(|v| v.as_array()) {
            devs_and_pcs.extend(pcs.iter().cloned());
        }
        standard_features(feats_slice.map(|v| v.as_slice()), Some(&devs_and_pcs))
    };
    result.insert(
        "standard_features".to_string(),
        Value::Array(std_feats.into_iter().map(Value::Object).collect()),
    );

    result = _next_stock_route(result, routes, || {
        run_planned(false, &mut progress, &mut provisional)
    })?;
    result.shift_remove("slice_for_blade_reach");
    result.shift_remove("_stock_routes");
    result.shift_remove("_view_2d_second");

    name_ring_changes(&mut result);
    if let Err(exc) = tool_life(&mut result) {
        result.insert("verdict".to_string(), Value::String("error".to_string()));
        let _ = _block(
            &mut result,
            "internal_error",
            Some(&format!("Tool life failed: {exc}")),
            &[],
            None,
            None,
            None,
        );
    }

    if let Some(cb) = progress.as_deref_mut() {
        match cb("done", 100.0) {
            Ok(()) => {}
            Err(V1ControlError::PlanOnlyDone) => return Err(V1ControlError::PlanOnlyDone),
            Err(V1ControlError::Decided) => return Err(V1ControlError::Decided),
            Err(V1ControlError::Timeout(msg))
            | Err(V1ControlError::Error(ScError::RuntimeError(msg))) => {
                result.insert("verdict".to_string(), Value::String("error".to_string()));
                let _ = _block(
                    &mut result,
                    "internal_error",
                    Some(&format!("Progress callback failed: {msg}")),
                    &[],
                    None,
                    None,
                    None,
                );
            }
            Err(V1ControlError::Error(exc)) => {
                result.insert("verdict".to_string(), Value::String("error".to_string()));
                let _ = _block(
                    &mut result,
                    "internal_error",
                    Some(&format!("Progress callback failed: {}", exc.message())),
                    &[],
                    None,
                    None,
                    None,
                );
            }
        }
    }

    if let Some(dir) = output_dir {
        let mut write_artifacts = || -> ScResult<()> {
            std::fs::create_dir_all(dir).map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let mut setup_obj = JsonMap::new();
            for key in [
                "schema_version",
                "verdict",
                "step_sha256",
                "request_sha256",
                "stock",
                "part_frame",
                "setups",
                "tools",
                "tools_to_procure",
                "deviations",
                "operations",
                "programs",
                "verification",
                "data_quality",
                "release",
                "warnings",
                "blockers",
                "uncovered_features",
            ] {
                setup_obj.insert(
                    key.to_string(),
                    result.get(key).cloned().unwrap_or(Value::Null),
                );
            }
            let setup_bytes = serde_json::to_vec_pretty(&Value::Object(setup_obj))
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            std::fs::write(dir.join("setup_sheet.json"), &setup_bytes)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            push_json_array_item(
                &mut result,
                "files",
                Value::Object(_file_entry(
                    "setup_sheet.json",
                    &setup_bytes,
                    "application/json",
                )),
            );
            let setups_list: Vec<JsonMap<String, Value>> = result
                .get("setups")
                .and_then(|v| v.as_array())
                .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
                .unwrap_or_default();
            if setups_list.len() > 1 {
                for item in &setups_list {
                    let sid = item
                        .get("setup_id")
                        .and_then(|v| v.as_str())
                        .unwrap_or("turning");
                    let name = format!("setup_sheet_{sid}.json");
                    let sheet = _setup_sheet(&result, item);
                    let data = serde_json::to_vec_pretty(&Value::Object(sheet))
                        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                    std::fs::write(dir.join(&name), &data)
                        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                    push_json_array_item(
                        &mut result,
                        "files",
                        Value::Object(_file_entry(&name, &data, "application/json")),
                    );
                }
            }
            Ok(())
        };
        if let Err(exc) = write_artifacts() {
            result.insert("verdict".to_string(), Value::String("error".to_string()));
            let _ = _block(
                &mut result,
                "internal_error",
                Some(&format!("Artifact write failed: {}", exc.message())),
                &[],
                None,
                None,
                None,
            );
        }
    }

    Ok(result)
}
