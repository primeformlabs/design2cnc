//! Scoped threading branch; preparation stays independently eligible.
//! Ported 1:1 from `lathe_cam/thread_execution.py`.

use std::collections::BTreeSet;

use d2cnc_classifier::models::StepGeometry;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{py_sorted_by_key, IndexMap, JsonMap, ScError, ScResult, Value};

use crate::application_replay::run as application_replay_run;
use crate::development_candidates::{tooling as dev_tooling, CHOICES};
use crate::intended_contact::ASSOCIATION_SEMANTICS;
use crate::intermediate::_volume;
use crate::preparation::digest;
use crate::thread_blank::{fixture_solids, prepare as blank_prepare};
use crate::thread_blank_nc::{post as post_blank, verify as verify_blank};
use crate::thread_motion::{
    geometry_parameters, plan as plan_thread, synthetic_tool, validate_tool,
};
use crate::thread_nc::{agreement, post as post_thread_nc, reconstruct as reconstruct_thread_nc};
use crate::thread_strategies::{finished_section_radius, plan_flank_finish};
use crate::thread_sweep::{compare_stock, frame_original, from_preparation, from_preparation_nc};
use crate::thread_tools::{
    lookup_thread_declaration, physical_inputs, physical_readiness, resolve_profile,
    DIAGNOSTIC_CONSTRUCTIONS,
};
use crate::tool_configuration::configured_thread_tool;

fn val_is_truthy(v: Option<&Value>) -> bool {
    match v {
        None | Some(Value::Null) => false,
        Some(Value::Bool(b)) => *b,
        Some(Value::Number(n)) => n.as_f64().is_some_and(|f| f != 0.0),
        Some(Value::String(s)) => !s.is_empty(),
        Some(Value::Array(a)) => !a.is_empty(),
        Some(Value::Object(m)) => !m.is_empty(),
    }
}

fn val_f64(v: Option<&Value>) -> ScResult<f64> {
    let Some(v) = v else {
        return Err(ScError::TypeError("float() argument cannot be None".into()));
    };
    match v {
        Value::Number(n) => n
            .as_f64()
            .ok_or_else(|| ScError::ValueError("invalid float".into())),
        Value::Bool(b) => Ok(if *b { 1.0 } else { 0.0 }),
        Value::String(s) => s
            .trim()
            .parse::<f64>()
            .map_err(|_| ScError::ValueError(format!("could not convert string to float: {s:?}"))),
        _ => Err(ScError::TypeError(format!("cannot convert {v} to float"))),
    }
}

fn opt_f64(v: Option<&Value>) -> Option<f64> {
    match v {
        Some(Value::Number(n)) => n.as_f64(),
        _ => None,
    }
}

fn vec3_allclose(a: Option<&Value>, b: Option<&Value>, atol: f64) -> ScResult<bool> {
    let parse3 = |v: Option<&Value>| -> ScResult<[f64; 3]> {
        let arr = v
            .and_then(Value::as_array)
            .ok_or_else(|| ScError::TypeError("expected 3-vector".into()))?;
        if arr.len() != 3 {
            return Err(ScError::ValueError("expected 3-vector".into()));
        }
        Ok([
            val_f64(arr.first())?,
            val_f64(arr.get(1))?,
            val_f64(arr.get(2))?,
        ])
    };
    let va = parse3(a)?;
    let vb = parse3(b)?;
    let rtol = 1e-5_f64;
    Ok((0..3).all(|i| (va[i] - vb[i]).abs() <= atol + rtol * vb[i].abs()))
}

fn capitalize_first(s: &str) -> String {
    let mut chars = s.chars();
    match chars.next() {
        None => String::new(),
        Some(first) => first.to_uppercase().collect::<String>() + chars.as_str(),
    }
}

fn with_progress<R>(
    progress: &mut Option<&mut dyn FnMut(&str)>,
    f: impl FnOnce(Option<&mut dyn FnMut(&str)>) -> R,
) -> R {
    if let Some(cb) = progress.as_deref_mut() {
        let mut fwd = |msg: &str| cb(msg);
        f(Some(&mut fwd))
    } else {
        f(None)
    }
}

fn push_issue(row: &mut JsonMap<String, Value>, msg: impl Into<String>) {
    if let Some(arr) = row.get_mut("issues").and_then(Value::as_array_mut) {
        arr.push(Value::String(msg.into()));
    }
}

fn extend_issues_from_array(row: &mut JsonMap<String, Value>, src: Option<&Value>, prefix: &str) {
    let Some(items) = src.and_then(Value::as_array) else {
        return;
    };
    if let Some(arr) = row.get_mut("issues").and_then(Value::as_array_mut) {
        for item in items {
            if prefix.is_empty() {
                arr.push(item.clone());
            } else if let Some(s) = item.as_str() {
                arr.push(Value::String(format!("{prefix}{s}")));
            } else {
                arr.push(Value::String(format!("{prefix}{item}")));
            }
        }
    }
}

// py: lathe_cam/thread_execution.py::replay_accepts_teaching_nc @ 5248fcaff95f
pub fn replay_accepts_teaching_nc(replay: Option<&JsonMap<String, Value>>) -> bool {
    let Some(replay) = replay.filter(|m| !m.is_empty()) else {
        return false;
    };
    if !val_is_truthy(replay.get("ok")) || val_is_truthy(replay.get("verification_timeout")) {
        return false;
    }
    if matches!(
        replay.get("verification_verdict").and_then(Value::as_str),
        Some("collision_established" | "contact_unresolved" | "timeout")
    ) {
        return false;
    }
    if let Some(comparison) = replay.get("target_comparison").and_then(Value::as_object) {
        if comparison.get("volume_established") == Some(&Value::Bool(false)) {
            return false;
        }
    }
    if let Some(missing) = opt_f64(replay.get("original_missing_mm3")) {
        if missing > 1e-6 {
            return false;
        }
    }
    true
}

// py: lathe_cam/thread_execution.py::finishing_geometry_accepted @ 0d94b317ce09
pub fn finishing_geometry_accepted(replay: Option<&JsonMap<String, Value>>) -> bool {
    let Some(replay) = replay.filter(|m| !m.is_empty()) else {
        return false;
    };
    if val_is_truthy(replay.get("verification_timeout")) {
        return false;
    }
    let empty_map = JsonMap::new();
    let comparison = replay
        .get("target_comparison")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let missing_bad = opt_f64(comparison.get("missing_mm3")).is_some_and(|m| m > 1e-6);
    val_is_truthy(replay.get("finished_thread_geometry_verified"))
        && val_is_truthy(replay.get("full_modeled_thread_geometry_verified"))
        && comparison.get("ok") == Some(&Value::Bool(true))
        && comparison.get("volume_established") != Some(&Value::Bool(false))
        && !missing_bad
}

// py: lathe_cam/thread_execution.py::execute @ c4d3ade5c4b8
#[allow(clippy::too_many_arguments)]
pub fn execute(
    geometry: &StepGeometry,
    config: &JsonMap<String, Value>,
    preparation: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    setup_input: Option<&JsonMap<String, Value>>,
    emit_nc: bool,
    material: &str,
    mut progress: Option<&mut dyn FnMut(&str)>,
) -> ScResult<JsonMap<String, Value>> {
    let mut mfg_conf = JsonMap::new();
    mfg_conf.insert(
        "status".to_string(),
        Value::String("not_verified".to_string()),
    );
    mfg_conf.insert(
        "scope".to_string(),
        Value::String(
            "Requires design authority, thread specification, tolerance and gauging evidence"
                .to_string(),
        ),
    );
    let mut mach_ready = JsonMap::new();
    mach_ready.insert(
        "status".to_string(),
        Value::String("not_verified".to_string()),
    );
    mach_ready.insert(
        "scope".to_string(),
        Value::String(
            "Requires measured installed tooling, workholding, offsets and verified controller dialect"
                .to_string(),
        ),
    );

    let mut result = JsonMap::new();
    result.insert(
        "schema_version".to_string(),
        Value::String("thread-execution/v2".to_string()),
    );
    result.insert("status".to_string(), Value::String("blocked".to_string()));
    result.insert("regions".to_string(), Value::Array(Vec::new()));
    result.insert("simulation_eligible".to_string(), Value::Bool(false));
    result.insert("teaching_nc_eligible".to_string(), Value::Bool(false));
    result.insert("physical_machine_ready".to_string(), Value::Bool(false));
    result.insert("complete_part_verified".to_string(), Value::Bool(false));
    result.insert(
        "original_faces_finished".to_string(),
        Value::Array(Vec::new()),
    );
    result.insert(
        "manufacturing_conformity".to_string(),
        Value::Object(mfg_conf),
    );
    result.insert("machine_readiness".to_string(), Value::Object(mach_ready));
    result.insert(
        "remaining_implementation".to_string(),
        Value::Array(Vec::new()),
    );
    result.insert(
        "supported_cutter_model".to_string(),
        Value::String(
            "finite symmetric convex profile, including dimensioned round tips; declared convex holder envelope"
                .to_string(),
        ),
    );
    result.insert(
        "unsupported_cutter_models".to_string(),
        Value::Array(vec![Value::String(
            "concave full-profile insert geometry".to_string(),
        )]),
    );
    result.insert(
        "scope".to_string(),
        Value::String(
            "Synchronized rough-thread teaching; original STEP target, no manufacturing conformity"
                .to_string(),
        ),
    );
    result.insert(
        "contact_association_revision".to_string(),
        Value::String(ASSOCIATION_SEMANTICS.to_string()),
    );

    let empty_setup = JsonMap::new();
    let setup_map = setup_input.unwrap_or(&empty_setup);
    let declarations_val: Value = match setup_map.get("threading") {
        Some(v) if val_is_truthy(Some(v)) => v.clone(),
        _ => Value::Object(JsonMap::new()),
    };
    let selection = setup_map
        .get("thread_candidate")
        .and_then(Value::as_str)
        .unwrap_or("custom");
    if !CHOICES.iter().any(|&(k, _)| k == selection) {
        result.insert(
            "issues".to_string(),
            Value::Array(vec![Value::String(
                "Unknown development tooling candidate".to_string(),
            )]),
        );
        return Ok(result);
    }
    result.insert(
        "development_candidate".to_string(),
        Value::String(selection.to_string()),
    );

    let Some(declarations_map) = declarations_val.as_object() else {
        result.insert(
            "issues".to_string(),
            Value::Array(vec![Value::String(
                "Thread tool declarations must be an object keyed by region ID".to_string(),
            )]),
        );
        return Ok(result);
    };
    if let Some(inv) = declarations_map
        .get("invalid_input")
        .filter(|v| val_is_truthy(Some(v)))
    {
        let inv_str = inv
            .as_str()
            .map(String::from)
            .unwrap_or_else(|| inv.to_string());
        result.insert(
            "issues".to_string(),
            Value::Array(vec![Value::String(format!(
                "Invalid thread tool declarations: {inv_str}"
            ))]),
        );
        return Ok(result);
    }

    let make_context = |operation: &str| -> Value {
        let mut ctx = JsonMap::new();
        ctx.insert(
            "source_sha256".to_string(),
            geometry
                .source_sha256
                .clone()
                .map(Value::String)
                .unwrap_or(Value::Null),
        );
        ctx.insert(
            "setup".to_string(),
            setup_input
                .cloned()
                .map(Value::Object)
                .unwrap_or(Value::Null),
        );
        ctx.insert("machine".to_string(), Value::Object(machine.clone()));
        ctx.insert("configuration".to_string(), Value::Object(config.clone()));
        ctx.insert("material".to_string(), Value::String(material.to_string()));
        ctx.insert(
            "operation".to_string(),
            Value::String(operation.to_string()),
        );
        ctx.insert(
            "preparation_contract".to_string(),
            preparation.get("contract").cloned().unwrap_or(Value::Null),
        );
        Value::Object(ctx)
    };

    let mut carry: Option<TopoDS_Shape> = None;
    let mut nc_carry: Option<TopoDS_Shape> = None;
    let mut original_last: Option<TopoDS_Shape> = None;
    let mut nc_chain_ok = emit_nc && val_is_truthy(preparation.get("teaching_nc_eligible"));

    let mut stock_stages: Vec<Value> = Vec::new();
    let mut teaching_stages: Vec<Value> = Vec::new();
    if nc_chain_ok {
        let mut st = JsonMap::new();
        st.insert(
            "stage".to_string(),
            Value::String("preparation".to_string()),
        );
        st.insert(
            "nc".to_string(),
            preparation.get("nc").cloned().unwrap_or(Value::Null),
        );
        teaching_stages.push(Value::Object(st));
    }
    if val_is_truthy(preparation.get("simulation_eligible")) {
        let prep_replay = preparation
            .get("replay")
            .and_then(Value::as_object)
            .ok_or_else(|| ScError::KeyError("replay".to_string()))?;
        let final_regions = prep_replay
            .get("final_regions")
            .ok_or_else(|| ScError::KeyError("final_regions".to_string()))?;
        let mut incoming = JsonMap::new();
        incoming.insert(
            "source".to_string(),
            Value::String("actual preparation cutter replay final regions".to_string()),
        );
        incoming.insert(
            "regions_sha256".to_string(),
            Value::String(digest(final_regions)),
        );
        incoming.insert(
            "volume_mm3".to_string(),
            prep_replay
                .get("final_volume_mm3")
                .cloned()
                .unwrap_or(Value::Null),
        );
        result.insert("incoming_stock".to_string(), Value::Object(incoming));
    }

    let raw_regions: Vec<JsonMap<String, Value>> = config
        .get("regions")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let sorted_regions = py_sorted_by_key(
        raw_regions,
        |r| {
            r.get("teaching_geometry_values")
                .and_then(Value::as_object)
                .and_then(|v| v.get("side"))
                .and_then(Value::as_str)
                != Some("external")
        },
        false,
    );

    let machine_assemblies: Vec<JsonMap<String, Value>> = machine
        .get("assemblies")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();

    let mut region_rows: Vec<JsonMap<String, Value>> = Vec::new();
    let mut remaining_impl: Vec<String> = Vec::new();
    let mut top_issues: Vec<String> = Vec::new();

    for region in &sorted_regions {
        let v = region
            .get("teaching_geometry_values")
            .and_then(Value::as_object)
            .ok_or_else(|| ScError::KeyError("teaching_geometry_values".to_string()))?;
        let side = v
            .get("side")
            .and_then(Value::as_str)
            .ok_or_else(|| ScError::KeyError("side".to_string()))?;
        let region_id = region
            .get("region_id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();

        let mut row = JsonMap::new();
        row.insert("region_id".to_string(), Value::String(region_id.clone()));
        row.insert("side".to_string(), Value::String(side.to_string()));
        row.insert("status".to_string(), Value::String("blocked".to_string()));
        row.insert("issues".to_string(), Value::Array(Vec::new()));
        row.insert("simulation_eligible".to_string(), Value::Bool(false));
        row.insert("teaching_nc_eligible".to_string(), Value::Bool(false));
        row.insert("thread_finished".to_string(), Value::Bool(false));

        let expected_role = format!("thread_{side}");
        let candidates: Vec<JsonMap<String, Value>> = machine_assemblies
            .iter()
            .filter(|a| {
                a.get("role").and_then(Value::as_str) == Some(expected_role.as_str())
                    && match a.get("materials").and_then(Value::as_array) {
                        None => true,
                        Some(mats) if mats.is_empty() => true,
                        Some(mats) => mats.iter().any(|m| m.as_str() == Some(material)),
                    }
            })
            .cloned()
            .collect();

        let bore_radius = preparation
            .get("contract")
            .and_then(Value::as_object)
            .and_then(|c| c.get("target"))
            .and_then(Value::as_object)
            .and_then(|t| opt_f64(t.get("bore_radius_mm")));
        let bore = bore_radius.map(|r| 2.0 * r);
        let minor_dia = val_f64(v.get("minor_diameter_mm"))?;
        let entry_bore = match bore {
            Some(b) => b.min(minor_dia),
            None => minor_dia,
        };

        let inventory_rows: Vec<Value> = candidates
            .iter()
            .map(|a| {
                let min_b = opt_f64(a.get("min_bore_mm")).unwrap_or(0.0);
                let inv_status = if side == "internal" && entry_bore < min_b {
                    "incompatible"
                } else {
                    "geometry_and_pitch_range_unverified"
                };
                let mut m = JsonMap::new();
                m.insert(
                    "assembly_id".to_string(),
                    a.get("assembly_id").cloned().unwrap_or(Value::Null),
                );
                m.insert(
                    "minimum_bore_mm".to_string(),
                    a.get("min_bore_mm").cloned().unwrap_or(Value::Null),
                );
                m.insert("status".to_string(), Value::String(inv_status.to_string()));
                m.insert(
                    "missing_evidence".to_string(),
                    a.get("missing_evidence")
                        .cloned()
                        .unwrap_or_else(|| Value::Array(Vec::new())),
                );
                Value::Object(m)
            })
            .collect();
        row.insert("inventory".to_string(), Value::Array(inventory_rows));

        let phys_inputs_val: Vec<Value> =
            physical_inputs().into_iter().map(Value::String).collect();
        let mut req_tool = JsonMap::new();
        req_tool.insert("side".to_string(), Value::String(side.to_string()));
        req_tool.insert(
            "angle_deg".to_string(),
            v.get("flank_angle_deg").cloned().unwrap_or(Value::Null),
        );
        req_tool.insert(
            "pitch_mm".to_string(),
            v.get("pitch_mm").cloned().unwrap_or(Value::Null),
        );
        req_tool.insert(
            "lead_mm".to_string(),
            v.get("lead_mm").cloned().unwrap_or(Value::Null),
        );
        req_tool.insert(
            "starts".to_string(),
            v.get("starts").cloned().unwrap_or(Value::Null),
        );
        req_tool.insert(
            "handedness".to_string(),
            v.get("handedness").cloned().unwrap_or(Value::Null),
        );
        req_tool.insert(
            "maximum_minimum_bore_mm".to_string(),
            if side == "internal" {
                Value::from(entry_bore)
            } else {
                Value::Null
            },
        );
        req_tool.insert(
            "actual_preparation_bore_mm".to_string(),
            if side == "internal" {
                bore.map(Value::from).unwrap_or(Value::Null)
            } else {
                Value::Null
            },
        );
        req_tool.insert(
            "missing_evidence".to_string(),
            Value::Array(phys_inputs_val.clone()),
        );
        row.insert("required_tool".to_string(), Value::Object(req_tool));

        if !val_is_truthy(preparation.get("simulation_eligible")) {
            push_issue(&mut row, "Passing preparation replay is required");
            region_rows.push(row);
            continue;
        }
        let prep_axis = preparation
            .get("axis")
            .and_then(Value::as_object)
            .ok_or_else(|| ScError::KeyError("axis".to_string()))?;
        let v_axis = v
            .get("axis")
            .and_then(Value::as_object)
            .ok_or_else(|| ScError::KeyError("axis".to_string()))?;
        if !vec3_allclose(v_axis.get("origin"), prep_axis.get("origin"), 1e-6)?
            || !vec3_allclose(v_axis.get("direction"), prep_axis.get("direction"), 1e-6)?
        {
            push_issue(
                &mut row,
                "Thread axis differs from preparation spindle frame; separate setup required",
            );
            region_rows.push(row);
            continue;
        }

        let declared = lookup_thread_declaration(Some(&declarations_val), &region_id, side)?;
        let mut installed: Option<Value> = None;
        let mut tool_val: Option<Value> = declared;
        if let Some(ref tv) = tool_val {
            if let Some(tm) = tv.as_object() {
                if !val_is_truthy(tm.get("profile_zr_mm"))
                    && tm.get("quantities").is_some_and(|q| !q.is_null())
                {
                    installed = Some(tv.clone());
                    row.insert("installed_declaration".to_string(), tv.clone());
                    tool_val = None;
                }
            }
        }
        if tool_val.as_ref().is_none_or(|v| !val_is_truthy(Some(v)))
            && selection == "custom"
            && !val_is_truthy(setup_map.get("threading_development"))
            && !val_is_truthy(setup_map.get("tool_configuration"))
        {
            push_issue(
                &mut row,
                "Thread cutter and holder measurements are missing. Select labelled development tooling for a synthetic geometry simulation, or supply the measured inventory envelope.",
            );
            row.insert("missing_inputs".to_string(), Value::Array(phys_inputs_val));
            if let Some(ref inst) = installed {
                let pr = physical_readiness(Some(inst))?;
                let miss = pr
                    .get("missing_physical_inputs")
                    .cloned()
                    .unwrap_or_else(|| Value::Array(Vec::new()));
                row.insert("physical_tooling".to_string(), Value::Object(pr));
                row.insert("missing_inputs".to_string(), miss);
            }
            region_rows.push(row);
            continue;
        }
        if let Some(ref tv) = tool_val {
            if val_is_truthy(Some(tv)) && !tv.is_object() {
                push_issue(&mut row, "Thread tool declaration must be an object");
                region_rows.push(row);
                continue;
            }
        }

        let mut tool_opt: Option<JsonMap<String, Value>> = tool_val
            .filter(|v| val_is_truthy(Some(v)))
            .and_then(|v| v.as_object().cloned());

        let step_result: ScResult<()> = (|| {
            if let Some(cb) = progress.as_deref_mut() {
                cb(&format!(
                    "{} thread: geometry-derived phase and local blank",
                    capitalize_first(side)
                ));
            }
            let params = geometry_parameters(geometry, region, 720)?;
            row.insert(
                "geometry_parameters".to_string(),
                Value::Object(params.clone()),
            );

            if tool_opt.is_none() && val_is_truthy(setup_map.get("tool_configuration")) {
                if let Some(tcfg) = setup_map
                    .get("tool_configuration")
                    .and_then(Value::as_object)
                {
                    let built =
                        configured_thread_tool(tcfg, Some(machine), side, &params, Some(material))?;
                    row.insert(
                        "tool_suitability".to_string(),
                        built.get("suitability").cloned().unwrap_or(Value::Null),
                    );
                    row.insert(
                        "tool_explanation".to_string(),
                        built.get("explanation").cloned().unwrap_or(Value::Null),
                    );
                    if let Some(bt) = built
                        .get("tool")
                        .filter(|v| val_is_truthy(Some(v)))
                        .and_then(Value::as_object)
                    {
                        tool_opt = Some(bt.clone());
                    } else if selection == "custom"
                        && !val_is_truthy(setup_map.get("threading_development"))
                    {
                        let expl = built
                            .get("explanation")
                            .and_then(Value::as_object)
                            .cloned()
                            .unwrap_or_default();
                        let expl_status = expl.get("status").and_then(Value::as_str).unwrap_or("");
                        push_issue(
                            &mut row,
                            format!("Configured thread tip is not ready: {expl_status}"),
                        );
                        let miss = if val_is_truthy(expl.get("missing_configuration")) {
                            expl.get("missing_configuration")
                                .cloned()
                                .unwrap_or(Value::Null)
                        } else {
                            expl.get("incompatibility").cloned().unwrap_or(Value::Null)
                        };
                        row.insert("missing_inputs".to_string(), miss);
                        return Ok(());
                    }
                }
            }
            if tool_opt.is_none() && selection != "custom" {
                tool_opt = Some(dev_tooling(&params, selection)?);
            }
            if tool_opt.is_none() && val_is_truthy(setup_map.get("threading_development")) {
                tool_opt = Some(synthetic_tool(&params, None, None)?);
            }

            if let Some(t) = tool_opt.take() {
                let resolved = resolve_profile(&Value::Object(t))?;
                let mut tmap = resolved
                    .as_object()
                    .cloned()
                    .ok_or_else(|| ScError::TypeError("resolved tool must be object".into()))?;
                if !tmap.contains_key("entry_strategy") {
                    let default_entry = setup_map
                        .get("thread_entry_strategy")
                        .and_then(Value::as_str)
                        .unwrap_or("outside");
                    tmap.insert(
                        "entry_strategy".to_string(),
                        Value::String(default_entry.to_string()),
                    );
                }
                if let Some(ret_val) = setup_map
                    .get("tool_configuration")
                    .and_then(Value::as_object)
                    .and_then(|tc| tc.get("thread_return"))
                    .and_then(Value::as_object)
                    .and_then(|tr| tr.get(side))
                    .and_then(Value::as_object)
                    .and_then(|sr| sr.get("return_radius_mm"))
                    .filter(|v| !v.is_null())
                {
                    tmap.insert(
                        "return_radius_mm".to_string(),
                        Value::from(val_f64(Some(ret_val))?),
                    );
                }
                if tmap.get("basis").and_then(Value::as_str) == Some("declared_inventory_envelope")
                {
                    let tid = tmap.get("assembly_id");
                    let Some(approved) = candidates.iter().find(|a| a.get("assembly_id") == tid)
                    else {
                        return Err(ScError::ValueError(
                            "Thread tool is not in inventory".to_string(),
                        ));
                    };
                    let tool_min_bore = opt_f64(tmap.get("min_bore_mm")).unwrap_or(0.0);
                    if side == "internal"
                        && approved.get("min_bore_mm").is_none_or(Value::is_null)
                        && !(tool_min_bore > 0.0)
                    {
                        return Err(ScError::ValueError(
                            "Installed minimum bore measurement required for this inventory bar"
                                .to_string(),
                        ));
                    }
                    let app_min_bore = opt_f64(approved.get("min_bore_mm")).unwrap_or(0.0);
                    tmap.insert(
                        "min_bore_mm".to_string(),
                        Value::from(tool_min_bore.max(app_min_bore)),
                    );
                    let app_angle = val_f64(approved.get("thread_angle_deg"))?;
                    let tool_angle = val_f64(tmap.get("angle_deg"))?;
                    if (app_angle - tool_angle).abs() > 1e-6 {
                        return Err(ScError::ValueError(
                            "Declared tool changes inventory flank angle".to_string(),
                        ));
                    }
                }
                let stock_bore_mm = if side == "internal" {
                    bore.ok_or_else(|| {
                        ScError::TypeError(
                            "missing preparation bore diameter for internal thread".into(),
                        )
                    })?
                } else {
                    bore.unwrap_or(0.0)
                };
                validate_tool(&tmap, &params, stock_bore_mm)?;
                tmap.insert("physical_evidence".to_string(), Value::Bool(false));
                tmap.insert("inventory_approved".to_string(), Value::Bool(false));
                tmap.insert(
                    "insert_label_establishes_geometry".to_string(),
                    Value::Bool(false),
                );
                let mut readiness = physical_readiness(Some(&Value::Object(tmap.clone())))?;
                if let Some(ref inst) = installed {
                    let installed_ready = physical_readiness(Some(inst))?;
                    let miss = installed_ready
                        .get("missing_physical_inputs")
                        .cloned()
                        .unwrap_or_else(|| Value::Array(Vec::new()));
                    readiness.insert(
                        "installed_missing_physical_inputs".to_string(),
                        miss.clone(),
                    );
                    readiness.insert("missing_physical_inputs".to_string(), miss);
                    readiness.insert(
                        "operator_measurements_confirmed".to_string(),
                        Value::Bool(false),
                    );
                    let construction = tmap.get("construction").and_then(Value::as_str);
                    if construction.is_some_and(|c| DIAGNOSTIC_CONSTRUCTIONS.contains(&c))
                        || tmap.get("basis").and_then(Value::as_str)
                            == Some("synthetic_geometry_tool")
                    {
                        readiness.insert(
                            "role".to_string(),
                            Value::String("geometry_only_diagnostic".to_string()),
                        );
                        readiness.insert(
                            "geometry_simulation_allowed".to_string(),
                            Value::Bool(
                                val_is_truthy(tmap.get("profile_zr_mm"))
                                    && val_is_truthy(tmap.get("holder_zr_mm")),
                            ),
                        );
                        let diag_poly = tmap
                            .get("construction")
                            .filter(|v| val_is_truthy(Some(v)))
                            .or_else(|| tmap.get("basis"))
                            .cloned()
                            .unwrap_or(Value::Null);
                        readiness.insert("diagnostic_polygon_in_use".to_string(), diag_poly);
                    }
                }
                readiness.insert("physical_evidence".to_string(), Value::Bool(false));
                readiness.insert("physical_release_allowed".to_string(), Value::Bool(false));
                readiness.insert("inventory_approved".to_string(), Value::Bool(false));
                row.insert("physical_tooling".to_string(), Value::Object(readiness));
                row.insert(
                    "tool_basis".to_string(),
                    tmap.get("basis").cloned().unwrap_or(Value::Null),
                );
                row.insert("inventory_approved".to_string(), Value::Bool(false));
                row.insert("physical_release_eligible".to_string(), Value::Bool(false));
                row.insert("thread_tool".to_string(), Value::Object(tmap.clone()));
                tool_opt = Some(tmap);
            }

            if carry.is_none() {
                carry = Some(from_preparation(preparation)?);
                if nc_chain_ok {
                    match from_preparation_nc(preparation) {
                        Ok(s) => nc_carry = Some(s),
                        Err(exc) => {
                            nc_chain_ok = false;
                            top_issues
                                .push(format!("Preparation NC reconstruction: {}", exc.message()));
                        }
                    }
                }
            }
            let original = frame_original(geometry, &params)?;
            original_last = Some(original.clone());
            let contract = preparation
                .get("contract")
                .and_then(Value::as_object)
                .ok_or_else(|| ScError::KeyError("contract".to_string()))?;
            let (mut blank, blank_stock) = with_progress(&mut progress, |p| {
                blank_prepare(
                    carry.as_ref().unwrap(),
                    &original,
                    &params,
                    contract,
                    None,
                    p,
                    tool_opt.as_ref(),
                    true,
                )
            })?;
            row.insert(
                "local_preparation".to_string(),
                Value::Object(blank.clone()),
            );

            let Some(tool) = tool_opt else {
                push_issue(
                    &mut row,
                    "Declare a compatible finite cutter/holder envelope; no inventory approval is inferred from insert designation",
                );
                if !val_is_truthy(blank.get("ok")) {
                    extend_issues_from_array(&mut row, blank.get("issues"), "");
                }
                return Ok(());
            };
            if !val_is_truthy(blank.get("ok")) {
                extend_issues_from_array(&mut row, blank.get("issues"), "");
                return Ok(());
            }

            if emit_nc {
                let blank_nc = post_blank(&blank)?;
                let verify_stock = if nc_chain_ok {
                    nc_carry.as_ref().unwrap_or(carry.as_ref().unwrap())
                } else {
                    carry.as_ref().unwrap()
                };
                let (bn, reconstructed_blank) =
                    verify_blank(&blank_nc, &blank, verify_stock, &original, contract)?;
                blank.insert("nc_verification".to_string(), Value::Object(bn.clone()));
                if !val_is_truthy(bn.get("ok")) {
                    row.insert(
                        "local_preparation".to_string(),
                        Value::Object(blank.clone()),
                    );
                    extend_issues_from_array(&mut row, bn.get("issues"), "");
                    nc_chain_ok = false;
                    return Ok(());
                }
                blank.insert("nc".to_string(), Value::String(blank_nc.clone()));
                row.insert(
                    "local_preparation".to_string(),
                    Value::Object(blank.clone()),
                );
                if nc_chain_ok {
                    nc_carry = Some(reconstructed_blank);
                    let mut st = JsonMap::new();
                    st.insert("region_id".to_string(), Value::String(region_id.clone()));
                    st.insert(
                        "stage".to_string(),
                        blank.get("operation").cloned().unwrap_or(Value::Null),
                    );
                    st.insert(
                        "setup".to_string(),
                        blank.get("setup").cloned().unwrap_or(Value::Null),
                    );
                    st.insert("nc".to_string(), Value::String(blank_nc));
                    teaching_stages.push(Value::Object(st));
                }
            }

            carry = Some(blank_stock.clone());
            {
                let mut ss = JsonMap::new();
                ss.insert("region_id".to_string(), Value::String(region_id.clone()));
                ss.insert(
                    "stage".to_string(),
                    blank.get("operation").cloned().unwrap_or(Value::Null),
                );
                ss.insert(
                    "final_volume_mm3".to_string(),
                    blank
                        .get("final_volume_mm3")
                        .cloned()
                        .unwrap_or(Value::Null),
                );
                stock_stages.push(Value::Object(ss));
            }
            row.insert(
                "tool_basis".to_string(),
                tool.get("basis").cloned().unwrap_or(Value::Null),
            );
            row.insert("inventory_approved".to_string(), Value::Bool(false));
            row.insert("physical_release_eligible".to_string(), Value::Bool(false));
            row.insert(
                "finishing_requested".to_string(),
                Value::Bool(val_is_truthy(tool.get("finishing"))),
            );

            let stock_radius = val_f64(blank.get("target_radius_mm"))?;
            let radial_step = opt_f64(tool.get("radial_step_mm")).unwrap_or(0.2);
            let allowance = opt_f64(tool.get("radial_allowance_mm")).unwrap_or(0.05);
            let entry_strategy = tool
                .get("entry_strategy")
                .and_then(Value::as_str)
                .or_else(|| {
                    setup_map
                        .get("thread_entry_strategy")
                        .and_then(Value::as_str)
                })
                .unwrap_or("outside");
            let ir = plan_thread(
                &params,
                &tool,
                stock_radius,
                radial_step,
                allowance,
                1.0,
                entry_strategy,
            )?;
            row.insert("candidate_ir".to_string(), Value::Object(ir.clone()));
            if let Some(cb) = progress.as_deref_mut() {
                cb(&format!(
                    "{} thread: bounded helical cutter removal and holder clearance",
                    capitalize_first(side)
                ));
            }
            let blank_setup_idx = blank
                .get("setup")
                .and_then(Value::as_u64)
                .ok_or_else(|| ScError::KeyError("setup".to_string()))?
                as usize;
            let fixtures = fixture_solids(contract, blank_setup_idx)?;
            row.insert(
                "incoming_stock_volume_mm3".to_string(),
                Value::from(_volume(carry.as_ref().unwrap())?),
            );

            let rough_op = format!("{side} rough direct");
            if let Some(cb) = progress.as_deref_mut() {
                cb(&format!("Operation: {rough_op}"));
            }
            let (r, next_stock) = with_progress(&mut progress, |p| {
                application_replay_run(
                    &ir,
                    &blank_stock,
                    &original,
                    make_context(&rough_op),
                    &fixtures,
                    p,
                    10.0,
                )
            })?;
            row.insert("replay".to_string(), Value::Object(r.clone()));
            if let Some(vt) = r
                .get("verification_timeout")
                .filter(|v| val_is_truthy(Some(v)))
                .and_then(Value::as_object)
            {
                let mut vt_out = vt.clone();
                vt_out.insert("operation".to_string(), Value::String(rough_op));
                result.insert("verification_timeout".to_string(), Value::Object(vt_out));
                row.insert(
                    "verification_verdict".to_string(),
                    Value::String("timeout".to_string()),
                );
                result.insert(
                    "verification_verdict".to_string(),
                    Value::String("timeout".to_string()),
                );
                extend_issues_from_array(&mut row, r.get("issues"), "");
                return Ok(());
            }
            if !replay_accepts_teaching_nc(Some(&r)) {
                let verdict = r
                    .get("verification_verdict")
                    .cloned()
                    .unwrap_or(Value::Null);
                row.insert("verification_verdict".to_string(), verdict.clone());
                if !val_is_truthy(result.get("verification_verdict")) {
                    result.insert("verification_verdict".to_string(), verdict);
                }
                extend_issues_from_array(&mut row, r.get("issues"), "");
                return Ok(());
            }

            row.insert(
                "status".to_string(),
                Value::String("rough_thread_simulation_verified".to_string()),
            );
            row.insert("simulation_eligible".to_string(), Value::Bool(true));
            row.insert(
                "target_comparison".to_string(),
                r.get("target_comparison").cloned().unwrap_or(Value::Null),
            );
            let thread_finished = val_is_truthy(r.get("finished_thread_verified"));
            row.insert("thread_finished".to_string(), Value::Bool(thread_finished));
            if !thread_finished {
                let tc = r
                    .get("target_comparison")
                    .and_then(Value::as_object)
                    .cloned()
                    .unwrap_or_default();
                let mut fb = JsonMap::new();
                fb.insert(
                    "check".to_string(),
                    Value::String("original_STEP_region_excess".to_string()),
                );
                fb.insert(
                    "measurement_mm3".to_string(),
                    tc.get("excess_mm3").cloned().unwrap_or(Value::Null),
                );
                fb.insert(
                    "limit_mm3".to_string(),
                    tc.get("volume_limit_mm3").cloned().unwrap_or(Value::Null),
                );
                fb.insert(
                    "remedy".to_string(),
                    Value::String(
                        "A finishing cutter/profile and accessible entry/pullout that reproduce the original region must pass replay; rough NC does not finish this thread."
                            .to_string(),
                    ),
                );
                row.insert("finish_blocker".to_string(), Value::Object(fb));
            }

            if emit_nc {
                if let Some(cb) = progress.as_deref_mut() {
                    cb(&format!(
                        "{} thread: independent NC reconstruction and stock replay",
                        capitalize_first(side)
                    ));
                }
                let nc = post_thread_nc(&ir, Some(&tool))?;
                let ir_params = ir
                    .get("parameters")
                    .and_then(Value::as_object)
                    .ok_or_else(|| ScError::KeyError("parameters".to_string()))?;
                let reconstructed = reconstruct_thread_nc(&nc, ir_params, &tool, None)?;
                let rough_nc_op = format!("{side} rough independent NC");
                if let Some(cb) = progress.as_deref_mut() {
                    cb(&format!("Operation: {rough_nc_op}"));
                }
                let nc_in = if nc_chain_ok {
                    nc_carry.as_ref().unwrap_or(&blank_stock)
                } else {
                    &blank_stock
                };
                let (nr, nc_next) = with_progress(&mut progress, |p| {
                    application_replay_run(
                        &reconstructed,
                        nc_in,
                        &original,
                        make_context(&rough_nc_op),
                        &fixtures,
                        p,
                        10.0,
                    )
                })?;
                let r_hist = r
                    .get("history")
                    .and_then(Value::as_array)
                    .cloned()
                    .unwrap_or_default();
                let nr_hist = nr
                    .get("history")
                    .and_then(Value::as_array)
                    .cloned()
                    .unwrap_or_default();
                let hist_match = nr_hist.len() == r_hist.len()
                    && r_hist.iter().zip(nr_hist.iter()).all(|(x, y)| {
                        match (
                            x.as_object()
                                .and_then(|m| opt_f64(m.get("stock_volume_mm3"))),
                            y.as_object()
                                .and_then(|m| opt_f64(m.get("stock_volume_mm3"))),
                        ) {
                            (Some(vx), Some(vy)) => (vx - vy).abs() < 1e-4,
                            _ => false,
                        }
                    });
                let agrees = agreement(&ir, &reconstructed)
                    && replay_accepts_teaching_nc(Some(&nr))
                    && hist_match;
                let mut nc_ver = JsonMap::new();
                nc_ver.insert("ok".to_string(), Value::Bool(agrees));
                nc_ver.insert(
                    "independent_replay".to_string(),
                    nr.get("ok").cloned().unwrap_or(Value::Bool(false)),
                );
                nc_ver.insert("controller_verified".to_string(), Value::Bool(false));
                nc_ver.insert(
                    "issues".to_string(),
                    nr.get("issues")
                        .cloned()
                        .unwrap_or_else(|| Value::Array(Vec::new())),
                );
                nc_ver.insert(
                    "target_comparison".to_string(),
                    nr.get("target_comparison").cloned().unwrap_or(Value::Null),
                );
                row.insert("nc_verification".to_string(), Value::Object(nc_ver));
                if agrees && nc_chain_ok {
                    row.insert("teaching_nc_eligible".to_string(), Value::Bool(true));
                    row.insert("nc".to_string(), Value::String(nc.clone()));
                    nc_carry = Some(nc_next);
                    let mut st = JsonMap::new();
                    st.insert("region_id".to_string(), Value::String(region_id.clone()));
                    st.insert(
                        "stage".to_string(),
                        Value::String("thread_removal".to_string()),
                    );
                    st.insert(
                        "setup".to_string(),
                        blank.get("setup").cloned().unwrap_or(Value::Null),
                    );
                    st.insert("nc".to_string(), Value::String(nc));
                    teaching_stages.push(Value::Object(st));
                } else {
                    push_issue(&mut row, "Independent NC reconstruction/replay disagrees");
                    nc_chain_ok = false;
                }
            }

            carry = Some(next_stock);
            {
                let mut ss = JsonMap::new();
                ss.insert("region_id".to_string(), Value::String(region_id.clone()));
                ss.insert(
                    "stage".to_string(),
                    Value::String("thread_removal".to_string()),
                );
                ss.insert(
                    "final_volume_mm3".to_string(),
                    r.get("final_volume_mm3").cloned().unwrap_or(Value::Null),
                );
                stock_stages.push(Value::Object(ss));
            }

            if let Some(finish_request) = tool
                .get("finishing")
                .filter(|v| val_is_truthy(Some(v)))
                .and_then(Value::as_object)
            {
                let mut finish_tool = tool.clone();
                finish_tool.insert("radial_allowance_mm".to_string(), Value::from(0.0));
                let finish_strategy = finish_request
                    .get("strategy")
                    .and_then(Value::as_str)
                    .unwrap_or("");
                let finish = if finish_strategy == "full_modeled_extent" {
                    let setup_contract = contract
                        .get("setups")
                        .and_then(Value::as_array)
                        .and_then(|s| s.get(blank_setup_idx))
                        .and_then(Value::as_object)
                        .ok_or_else(|| ScError::KeyError("setups".to_string()))?;
                    let acc_z_arr = setup_contract
                        .get("access_z_mm")
                        .and_then(Value::as_array)
                        .ok_or_else(|| ScError::KeyError("access_z_mm".to_string()))?;
                    let accessible_z = (val_f64(acc_z_arr.first())?, val_f64(acc_z_arr.get(1))?);
                    let max_step = val_f64(finish_request.get("maximum_radial_step_mm"))?;
                    let min_chip = val_f64(finish_request.get("minimum_chip_mm"))?;
                    let clearance = val_f64(finish_request.get("clearance_mm"))?;
                    let infeed = finish_request
                        .get("infeed")
                        .and_then(Value::as_str)
                        .unwrap_or("constant_area");
                    let direction = finish_request
                        .get("direction")
                        .and_then(Value::as_i64)
                        .unwrap_or(1);
                    let stock_bore_mm = if side == "internal" {
                        bore.ok_or_else(|| {
                            ScError::TypeError(
                                "missing preparation bore diameter for internal thread".into(),
                            )
                        })?
                    } else {
                        bore.unwrap_or(0.0)
                    };
                    let mut sec_fn = finished_section_radius(geometry, region)?;
                    plan_flank_finish(
                        &params,
                        &finish_tool,
                        stock_radius,
                        stock_bore_mm,
                        accessible_z,
                        max_step,
                        min_chip,
                        clearance,
                        infeed,
                        0,
                        direction,
                        Some(&mut sec_fn),
                    )?
                } else if finish_strategy == "diagnostic_zero_allowance_trial" {
                    let f_step = opt_f64(tool.get("radial_step_mm")).unwrap_or(1.5);
                    let f_entry = tool
                        .get("entry_strategy")
                        .and_then(Value::as_str)
                        .ok_or_else(|| ScError::KeyError("entry_strategy".to_string()))?;
                    plan_thread(
                        &params,
                        &finish_tool,
                        stock_radius,
                        f_step,
                        0.0,
                        1.0,
                        f_entry,
                    )?
                } else {
                    return Err(ScError::ValueError(
                        "Unsupported declared thread finishing strategy".to_string(),
                    ));
                };

                let finish_op = format!("{side} finishing direct");
                if let Some(cb) = progress.as_deref_mut() {
                    cb(&format!("Operation: {finish_op}"));
                }
                let (mut fr, finished_stock) = with_progress(&mut progress, |p| {
                    application_replay_run(
                        &finish,
                        carry.as_ref().unwrap(),
                        &original,
                        make_context(&finish_op),
                        &fixtures,
                        p,
                        2.0,
                    )
                })?;
                let mut fin_obj = JsonMap::new();
                fin_obj.insert("candidate_ir".to_string(), Value::Object(finish.clone()));
                fin_obj.insert("replay".to_string(), Value::Object(fr.clone()));
                fin_obj.insert(
                    "incoming_stock_volume_mm3".to_string(),
                    Value::from(_volume(carry.as_ref().unwrap())?),
                );
                fin_obj.insert("committed".to_string(), Value::Bool(false));

                if let Some(vt) = fr
                    .get("verification_timeout")
                    .filter(|v| val_is_truthy(Some(v)))
                    .and_then(Value::as_object)
                {
                    let mut vt_out = vt.clone();
                    vt_out.insert("operation".to_string(), Value::String(finish_op));
                    result.insert("verification_timeout".to_string(), Value::Object(vt_out));
                    extend_issues_from_array(&mut row, fr.get("issues"), "Finishing: ");
                } else if !val_is_truthy(fr.get("ok")) {
                    extend_issues_from_array(&mut row, fr.get("issues"), "Finishing: ");
                } else {
                    let geometry_finished = finishing_geometry_accepted(Some(&fr));
                    let mut finish_nc_matches = !emit_nc;
                    if geometry_finished && emit_nc && nc_chain_ok {
                        let fnc = post_thread_nc(&finish, Some(&finish_tool))?;
                        let f_params = finish
                            .get("parameters")
                            .and_then(Value::as_object)
                            .ok_or_else(|| ScError::KeyError("parameters".to_string()))?;
                        let parsed = reconstruct_thread_nc(&fnc, f_params, &finish_tool, None)?;
                        let fnc_op = format!("{side} finishing independent NC");
                        if let Some(cb) = progress.as_deref_mut() {
                            cb(&format!("Operation: {fnc_op}"));
                        }
                        let (fnr, fnstock) = with_progress(&mut progress, |p| {
                            application_replay_run(
                                &parsed,
                                nc_carry.as_ref().unwrap(),
                                &original,
                                make_context(&fnc_op),
                                &fixtures,
                                p,
                                2.0,
                            )
                        })?;
                        let fr_hist = fr
                            .get("history")
                            .and_then(Value::as_array)
                            .cloned()
                            .unwrap_or_default();
                        let fnr_hist = fnr
                            .get("history")
                            .and_then(Value::as_array)
                            .cloned()
                            .unwrap_or_default();
                        let f_hist_match = fnr_hist.len() == fr_hist.len()
                            && fr_hist.iter().zip(fnr_hist.iter()).all(|(a, b)| {
                                match (
                                    a.as_object()
                                        .and_then(|m| opt_f64(m.get("stock_volume_mm3"))),
                                    b.as_object()
                                        .and_then(|m| opt_f64(m.get("stock_volume_mm3"))),
                                ) {
                                    (Some(va), Some(vb)) => (va - vb).abs() < 1e-4,
                                    _ => false,
                                }
                            });
                        let matches = agreement(&finish, &parsed)
                            && replay_accepts_teaching_nc(Some(&fnr))
                            && f_hist_match;
                        finish_nc_matches = matches;
                        let mut fnc_ver = JsonMap::new();
                        fnc_ver.insert("ok".to_string(), Value::Bool(matches));
                        fnc_ver.insert("replay".to_string(), Value::Object(fnr));
                        fin_obj.insert("nc_verification".to_string(), Value::Object(fnc_ver));
                        if matches {
                            nc_carry = Some(fnstock);
                            let mut st = JsonMap::new();
                            st.insert("region_id".to_string(), Value::String(region_id.clone()));
                            st.insert(
                                "stage".to_string(),
                                Value::String("thread_finishing".to_string()),
                            );
                            st.insert(
                                "setup".to_string(),
                                blank.get("setup").cloned().unwrap_or(Value::Null),
                            );
                            st.insert("nc".to_string(), Value::String(fnc));
                            teaching_stages.push(Value::Object(st));
                        } else {
                            nc_chain_ok = false;
                            push_issue(
                                &mut row,
                                "Finishing independent NC reconstruction/replay disagrees",
                            );
                        }
                    }
                    row.insert(
                        "target_comparison".to_string(),
                        fr.get("target_comparison").cloned().unwrap_or(Value::Null),
                    );
                    if let Some(checks) = fr
                        .get_mut("finished_thread_checks")
                        .and_then(Value::as_object_mut)
                    {
                        checks.insert(
                            "independent_NC_reconstruction".to_string(),
                            Value::Bool(finish_nc_matches),
                        );
                    }
                    let fin_verified = geometry_finished && finish_nc_matches;
                    fr.insert(
                        "finished_thread_verified".to_string(),
                        Value::Bool(fin_verified),
                    );
                    fin_obj.insert("replay".to_string(), Value::Object(fr.clone()));
                    row.insert("thread_finished".to_string(), Value::Bool(fin_verified));
                    if fin_verified {
                        carry = Some(finished_stock);
                        fin_obj.insert("committed".to_string(), Value::Bool(true));
                        let mut ss = JsonMap::new();
                        ss.insert("region_id".to_string(), Value::String(region_id.clone()));
                        ss.insert(
                            "stage".to_string(),
                            Value::String("thread_finishing".to_string()),
                        );
                        ss.insert(
                            "final_volume_mm3".to_string(),
                            fr.get("final_volume_mm3").cloned().unwrap_or(Value::Null),
                        );
                        stock_stages.push(Value::Object(ss));
                        row.shift_remove("finish_blocker");
                    } else if !geometry_finished {
                        let comparison = fr
                            .get("target_comparison")
                            .and_then(Value::as_object)
                            .cloned()
                            .unwrap_or_default();
                        let end_material =
                            opt_f64(comparison.get("reserved_thread_end_material_mm3"))
                                .unwrap_or(0.0);
                        let excess = opt_f64(comparison.get("excess_mm3")).unwrap_or(0.0);
                        let mut fb = JsonMap::new();
                        fb.insert(
                            "check".to_string(),
                            Value::String("original_STEP_thread_excess".to_string()),
                        );
                        fb.insert(
                            "measurement_mm3".to_string(),
                            Value::from(excess + end_material),
                        );
                        fb.insert(
                            "operation_owned_excess_mm3".to_string(),
                            comparison.get("excess_mm3").cloned().unwrap_or(Value::Null),
                        );
                        fb.insert(
                            "reserved_thread_end_material_mm3".to_string(),
                            Value::from(end_material),
                        );
                        fb.insert(
                            "limit_mm3".to_string(),
                            comparison
                                .get("volume_limit_mm3")
                                .cloned()
                                .unwrap_or(Value::Null),
                        );
                        fb.insert(
                            "remedy".to_string(),
                            Value::String(
                                "A verified finishing and end/runout path must reproduce the complete original STEP thread region."
                                    .to_string(),
                            ),
                        );
                        row.insert("finish_blocker".to_string(), Value::Object(fb));
                    } else {
                        let mut fb = JsonMap::new();
                        fb.insert(
                            "check".to_string(),
                            Value::String("independent_finishing_NC_reconstruction".to_string()),
                        );
                        fb.insert("measurement_mm3".to_string(), Value::Null);
                        fb.insert("limit_mm3".to_string(), Value::Null);
                        fb.insert(
                            "remedy".to_string(),
                            Value::String(
                                "The independently reconstructed finishing NC must match the direct verified replay."
                                    .to_string(),
                            ),
                        );
                        row.insert("finish_blocker".to_string(), Value::Object(fb));
                    }
                }
                row.insert("finishing".to_string(), Value::Object(fin_obj));
            }
            Ok(())
        })();

        if let Err(e) = step_result {
            let msg = e.message().to_string();
            push_issue(&mut row, msg.clone());
            if msg.contains("nondegenerate convex polygon") {
                row.insert(
                    "missing_capabilities".to_string(),
                    Value::Array(vec![Value::String(
                        "concave_insert_profile_sweep".to_string(),
                    )]),
                );
                remaining_impl.push("concave_insert_profile_sweep".to_string());
            }
        }
        region_rows.push(row);
    }

    if !top_issues.is_empty() {
        result.insert(
            "issues".to_string(),
            Value::Array(top_issues.into_iter().map(Value::String).collect()),
        );
    }

    if let Some(ref carry_shape) = carry {
        let final_target_cmp = if let Some(ref orig_shape) = original_last {
            if let Some(cb) = progress.as_deref_mut() {
                cb("Combined chronological stock: final original STEP comparison");
            }
            match compare_stock(carry_shape, orig_shape, 1e-6, true) {
                Ok(cmp) => cmp,
                Err(exc) => {
                    let mut m = JsonMap::new();
                    m.insert("ok".to_string(), Value::Bool(false));
                    m.insert("status".to_string(), Value::String("failed".to_string()));
                    m.insert(
                        "issues".to_string(),
                        Value::Array(vec![Value::String(exc.message().to_string())]),
                    );
                    m
                }
            }
        } else {
            let mut m = JsonMap::new();
            m.insert("ok".to_string(), Value::Bool(false));
            m.insert("status".to_string(), Value::String("failed".to_string()));
            m.insert("issues".to_string(), Value::Array(Vec::new()));
            m
        };
        let final_cmp_ok = val_is_truthy(final_target_cmp.get("ok"));
        result.insert(
            "final_target_comparison".to_string(),
            Value::Object(final_target_cmp),
        );
        result.insert(
            "final_stock_volume_mm3".to_string(),
            Value::from(_volume(carry_shape)?),
        );

        if nc_chain_ok {
            if let Some(cb) = progress.as_deref_mut() {
                cb("Combined chronological stock: independent NC stock comparison");
            }
            let comparison = match nc_carry.as_ref() {
                Some(nc_shape) => match compare_stock(nc_shape, carry_shape, 1e-4, true) {
                    Ok(cmp) => cmp,
                    Err(exc) => {
                        let mut m = JsonMap::new();
                        m.insert("ok".to_string(), Value::Bool(false));
                        m.insert(
                            "issues".to_string(),
                            Value::Array(vec![Value::String(exc.message().to_string())]),
                        );
                        m
                    }
                },
                None => {
                    let mut m = JsonMap::new();
                    m.insert("ok".to_string(), Value::Bool(false));
                    m.insert("issues".to_string(), Value::Array(Vec::new()));
                    m
                }
            };
            let complete_stage_seq = region_rows.iter().all(|r| {
                val_is_truthy(r.get("teaching_nc_eligible"))
                    && (!val_is_truthy(r.get("finishing_requested"))
                        || (val_is_truthy(
                            r.get("finishing")
                                .and_then(Value::as_object)
                                .and_then(|f| f.get("committed")),
                        ) && val_is_truthy(
                            r.get("finishing")
                                .and_then(Value::as_object)
                                .and_then(|f| f.get("nc_verification"))
                                .and_then(Value::as_object)
                                .and_then(|nv| nv.get("ok")),
                        )))
            });
            let mut pnv = comparison;
            pnv.insert(
                "scope".to_string(),
                Value::String(
                    "Preparation plus committed local and thread stages; independent executable reconstruction"
                        .to_string(),
                ),
            );
            pnv.insert(
                "complete_stage_sequence".to_string(),
                Value::Bool(complete_stage_seq),
            );
            pnv.insert("complete_program".to_string(), Value::Bool(false));
            pnv.insert(
                "whole_program_transition_verified".to_string(),
                Value::Bool(false),
            );
            pnv.insert(
                "remaining_scope".to_string(),
                Value::String(
                    "Legacy stage parsers exclude machine approaches and inter-stage tool/setup transitions; common whole-program replay is required."
                        .to_string(),
                ),
            );
            pnv.insert("controller_verified".to_string(), Value::Bool(false));
            result.insert("pipeline_nc_verification".to_string(), Value::Object(pnv));
        }

        let nc_complete = !emit_nc
            || (result
                .get("pipeline_nc_verification")
                .and_then(Value::as_object)
                .is_some_and(|p| {
                    p.get("ok") == Some(&Value::Bool(true))
                        && p.get("complete_program") == Some(&Value::Bool(true))
                }));
        let complete_part = !region_rows.is_empty()
            && region_rows.iter().all(|r| {
                val_is_truthy(r.get("simulation_eligible"))
                    && r.get("thread_finished") == Some(&Value::Bool(true))
            })
            && final_cmp_ok
            && nc_complete;
        result.insert(
            "complete_part_verified".to_string(),
            Value::Bool(complete_part),
        );
    }

    let sim_eligible = region_rows
        .iter()
        .any(|r| val_is_truthy(r.get("simulation_eligible")));
    let mut teach_nc_eligible = region_rows
        .iter()
        .any(|r| val_is_truthy(r.get("teaching_nc_eligible")));
    result.insert("simulation_eligible".to_string(), Value::Bool(sim_eligible));
    result.insert(
        "teaching_nc_eligible".to_string(),
        Value::Bool(teach_nc_eligible),
    );
    if sim_eligible {
        result.insert(
            "status".to_string(),
            Value::String("partial_rough_thread_teaching".to_string()),
        );
    }
    let pnv_ok = result
        .get("pipeline_nc_verification")
        .and_then(Value::as_object)
        .is_some_and(|p| p.get("ok") == Some(&Value::Bool(true)));
    if !pnv_ok {
        teaching_stages.clear();
        teach_nc_eligible = false;
        result.insert("teaching_nc_eligible".to_string(), Value::Bool(false));
        for row in &mut region_rows {
            if val_is_truthy(row.get("teaching_nc_eligible")) {
                push_issue(row, "Accumulated NC stock agreement is not verified");
                row.insert("teaching_nc_eligible".to_string(), Value::Bool(false));
                row.shift_remove("nc");
            }
        }
    }
    let _ = teach_nc_eligible;

    let mut teaching_program = JsonMap::new();
    teaching_program.insert(
        "dialect".to_string(),
        Value::String(
            "staged teaching; original spindle frame; manual setup transitions".to_string(),
        ),
    );
    teaching_program.insert("controller_verified".to_string(), Value::Bool(false));
    teaching_program.insert("stages".to_string(), Value::Array(teaching_stages));
    teaching_program.insert(
        "complete_part_verified".to_string(),
        result["complete_part_verified"].clone(),
    );
    result.insert("stock_stages".to_string(), Value::Array(stock_stages));
    result.insert(
        "teaching_program".to_string(),
        Value::Object(teaching_program),
    );

    let rem_set: BTreeSet<String> = remaining_impl.into_iter().collect();
    result.insert(
        "remaining_implementation".to_string(),
        Value::Array(rem_set.into_iter().map(Value::String).collect()),
    );

    for row in &mut region_rows {
        let mut seen: IndexMap<String, ()> = IndexMap::new();
        if let Some(arr) = row.get("issues").and_then(Value::as_array) {
            for item in arr {
                if let Some(s) = item.as_str() {
                    seen.insert(s.to_string(), ());
                }
            }
        }
        let has_missing = val_is_truthy(row.get("missing_inputs"));
        let mut blockers: Vec<Value> = Vec::with_capacity(seen.len());
        for issue in seen.keys() {
            let lower = issue.to_lowercase();
            let remedy = if issue.contains("gouges") {
                "Verify a narrower or differently phased cutter against the measured groove and its modeled termination; replan entry and replay against unchanged STEP."
            } else if ["grip", "holder", "rapid", "clearance"]
                .iter()
                .any(|w| lower.contains(w))
            {
                "Provide an accessible tool envelope and retained setup, or add verified shoulder/entry relief compatible with the original STEP; rerun clearance checks."
            } else {
                "Supply the stated tool/setup evidence or correct the declared input and rerun verification."
            };
            let mut b = JsonMap::new();
            b.insert("message".to_string(), Value::String(issue.clone()));
            b.insert("remedy".to_string(), Value::String(remedy.to_string()));
            b.insert(
                "category".to_string(),
                Value::String(
                    if has_missing {
                        "missing_evidence"
                    } else {
                        "failed_verification"
                    }
                    .to_string(),
                ),
            );
            blockers.push(Value::Object(b));
        }
        row.insert("blockers".to_string(), Value::Array(blockers));
    }

    let used_diagnostic = region_rows.iter().any(|r| {
        r.get("thread_tool")
            .and_then(Value::as_object)
            .and_then(|t| t.get("construction"))
            .and_then(Value::as_str)
            .is_some_and(|c| DIAGNOSTIC_CONSTRUCTIONS.contains(&c))
    });
    result.insert(
        "regions".to_string(),
        Value::Array(region_rows.into_iter().map(Value::Object).collect()),
    );
    result.insert("physical_machine_ready".to_string(), Value::Bool(false));
    result.insert("physical_tool_release".to_string(), Value::Bool(false));
    result.insert(
        "insert_label_establishes_geometry".to_string(),
        Value::Bool(false),
    );
    if used_diagnostic {
        result.insert("diagnostic_geometry_in_use".to_string(), Value::Bool(true));
        result.insert(
            "diagnostic_not_physical_evidence".to_string(),
            Value::Bool(true),
        );
    }
    Ok(result)
}
