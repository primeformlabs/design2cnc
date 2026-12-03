//! Cross-strategy job verification bound to exact stock, resources and policies.

use std::collections::HashMap;

use d2cnc_classifier::models::StepGeometry;
use sc_occ::BRepGProp::brepgprop;
use sc_occ::GProp::GProp_GProps;
use sc_occ::TopoDS::{TopoDS_Shape, TopoDS_Solid};
use sc_py::{py_round, py_sorted_by_key, IndexMap, JsonMap, PyFloat, ScError, ScResult, Value};

use crate::cam_contracts::{ManufacturingJob, VerificationEvidence};
use crate::cam_resources::{identity, ToolContract};
use crate::corner_deviations::{compare_corner_deviations, validate_corner_specs};
use crate::manufacturing_job::implementation_bindings;
use crate::material_regions::{extract_section_loops, revolve_section};
use crate::process_graph::validate_graph;
use crate::stock_artifacts::StockArtifacts;
use crate::turning_features::{recognize_bores, recognize_profile_features, recognize_recesses};
use crate::verification_policy::bind_policy_identity;
use crate::volume_check::{boolean_op, unique_solids, ACCEPTANCE_MM3};

fn val_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

fn vec3_from_val(v: Option<&Value>) -> ScResult<(f64, f64, f64)> {
    let arr = v
        .and_then(Value::as_array)
        .filter(|a| a.len() >= 3)
        .ok_or_else(|| ScError::ValueError("frame basis vector must have 3 floats".to_string()))?;
    let x = val_f64(arr.first()).ok_or_else(|| ScError::TypeError("basis[0]".to_string()))?;
    let y = val_f64(arr.get(1)).ok_or_else(|| ScError::TypeError("basis[1]".to_string()))?;
    let z = val_f64(arr.get(2)).ok_or_else(|| ScError::TypeError("basis[2]".to_string()))?;
    Ok((x, y, z))
}

// py: lathe_cam/job_verifier.py::verify_operation @ 5de58dbb631c
pub fn verify_operation(
    job: &ManufacturingJob,
    operation_id: &str,
    records: &IndexMap<String, JsonMap<String, Value>>,
) -> JsonMap<String, Value> {
    let fail = |status: &str, reason: &str| -> JsonMap<String, Value> {
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert("status".to_string(), Value::String(status.to_string()));
        out.insert("reason".to_string(), Value::String(reason.to_string()));
        out
    };
    let Some(node) = job
        .operations
        .iter()
        .find(|o| o.operation_id == operation_id)
    else {
        return fail("not_evaluated", "operation_not_committed");
    };
    if node.status != "committed" {
        return fail("not_evaluated", "operation_not_committed");
    }
    let Some(record) = records.get(operation_id) else {
        return fail("unresolved", "execution_record_identity_stale");
    };
    let rec_val = Value::Object(record.clone());
    let rec_key = format!("record:{operation_id}:replay");
    if job.bindings.get(&rec_key).map(String::as_str) != Some(identity(&rec_val).as_str()) {
        return fail("unresolved", "execution_record_identity_stale");
    }
    let Some(before) = node
        .stock_before_id
        .as_deref()
        .and_then(|sid| job.stocks.iter().find(|s| s.stock_id == sid))
    else {
        return fail("unresolved", "stock_record_binding_stale");
    };
    let Some(after) = node
        .stock_after_id
        .as_deref()
        .and_then(|sid| job.stocks.iter().find(|s| s.stock_id == sid))
    else {
        return fail("unresolved", "stock_record_binding_stale");
    };
    if record.is_empty()
        || record.get("incoming_sha256").and_then(Value::as_str)
            != before.identity_sha256.as_deref()
        || record.get("outgoing_sha256").and_then(Value::as_str) != after.identity_sha256.as_deref()
    {
        return fail("unresolved", "stock_record_binding_stale");
    }
    let Some(resources) = job.resources.as_ref() else {
        return fail("unresolved", "motion_record_binding_stale");
    };
    let op_stream_ids: &[String] = resources
        .operations
        .iter()
        .find(|r| r.operation_id == operation_id)
        .map(|r| r.motion_stream_ids.as_slice())
        .unwrap_or(&[]);
    let motion = resources
        .motions
        .iter()
        .find(|s| op_stream_ids.iter().any(|id| id == &s.stream_id));
    let Some(m) = motion else {
        return fail("unresolved", "motion_record_binding_stale");
    };
    if m.current_identity().ok().as_deref() != Some(m.content_sha256.as_str())
        || record.get("motion_sha256").and_then(Value::as_str) != Some(m.content_sha256.as_str())
    {
        return fail("unresolved", "motion_record_binding_stale");
    }
    let mut tool_vals: Vec<Value> = Vec::new();
    for tid in &node.tool_refs {
        for t in &resources.tools {
            if t.tool_id == *tid {
                tool_vals.push(serde_json::to_value(t).unwrap_or(Value::Null));
            }
        }
    }
    let setup_vals: Vec<Value> = job
        .setups
        .iter()
        .filter(|s| node.setup_ids.iter().any(|sid| sid == &s.setup_id))
        .map(|s| serde_json::to_value(s).unwrap_or(Value::Null))
        .collect();
    if record.get("tool_sha256").and_then(Value::as_str)
        != Some(identity(&Value::Array(tool_vals)).as_str())
        || record.get("setup_sha256").and_then(Value::as_str)
            != Some(identity(&Value::Array(setup_vals)).as_str())
    {
        return fail("unresolved", "tool_or_setup_record_binding_stale");
    }
    let mut context = JsonMap::new();
    context.insert(
        "machine".to_string(),
        match &resources.machine {
            Some(mach) => serde_json::to_value(mach).unwrap_or(Value::Null),
            None => Value::Null,
        },
    );
    context.insert(
        "frames".to_string(),
        serde_json::to_value(&resources.frames).unwrap_or(Value::Null),
    );
    context.insert(
        "registrations".to_string(),
        serde_json::to_value(&resources.registrations).unwrap_or(Value::Null),
    );
    context.insert(
        "setup_frames".to_string(),
        serde_json::to_value(&resources.setup_frames).unwrap_or(Value::Null),
    );
    context.insert(
        "offsets".to_string(),
        match &resources.offsets {
            Some(off) => serde_json::to_value(off).unwrap_or(Value::Null),
            None => Value::Null,
        },
    );
    if record.get("machine_frames_sha256").and_then(Value::as_str)
        != Some(identity(&Value::Object(context)).as_str())
    {
        return fail("unresolved", "machine_or_frame_record_binding_stale");
    }
    let mut out = JsonMap::new();
    out.insert(
        "ok".to_string(),
        Value::Bool(record.get("ok") == Some(&Value::Bool(true))),
    );
    out.insert(
        "status".to_string(),
        Value::String(
            record
                .get("status")
                .and_then(Value::as_str)
                .unwrap_or("unresolved")
                .to_string(),
        ),
    );
    out
}

// py: lathe_cam/job_verifier.py::verify_transitions @ a88f92a1959c
pub fn verify_transitions(
    job: &ManufacturingJob,
    transition_records: &HashMap<(String, String), JsonMap<String, Value>>,
    execution_records: Option<&IndexMap<String, JsonMap<String, Value>>>,
) -> JsonMap<String, Value> {
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    let Some(resources) = job.resources.as_ref() else {
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(true));
        out.insert("issues".to_string(), Value::Array(Vec::new()));
        return out;
    };
    let streams: HashMap<&str, &crate::cam_resources::MotionStream> = resources
        .motions
        .iter()
        .map(|s| (s.stream_id.as_str(), s))
        .collect();
    let links: HashMap<&str, &crate::cam_resources::OperationResources> = resources
        .operations
        .iter()
        .map(|r| (r.operation_id.as_str(), r))
        .collect();

    let mut previous: Option<&crate::cam_contracts::OperationNode> = None;
    for oid in &job.selected_sequence {
        let Some(node) = job.operations.iter().find(|o| o.operation_id == *oid) else {
            continue;
        };
        if let Some(prev) = previous {
            let prev_sid = links
                .get(prev.operation_id.as_str())
                .and_then(|l| l.motion_stream_ids.last())
                .map(String::as_str);
            let cur_sid = links
                .get(oid.as_str())
                .and_then(|l| l.motion_stream_ids.first())
                .map(String::as_str);
            let (Some(prior), Some(current)) = (
                prev_sid.and_then(|id| streams.get(id).copied()),
                cur_sid.and_then(|id| streams.get(id).copied()),
            ) else {
                let mut item = JsonMap::new();
                item.insert(
                    "code".to_string(),
                    Value::String("operation_motion_link_missing".to_string()),
                );
                item.insert("operation_id".to_string(), Value::String(oid.clone()));
                issues.push(item);
                previous = Some(node);
                continue;
            };
            let end = prior
                .events
                .iter()
                .rev()
                .find_map(|e| e.end.as_ref())
                .or(prior.initial_position.as_ref());
            let continuous = node.setup_ids == prev.setup_ids
                && node.tool_refs == prev.tool_refs
                && end == current.initial_position.as_ref();
            let empty_map = JsonMap::new();
            let record = transition_records
                .get(&(prev.operation_id.clone(), oid.clone()))
                .unwrap_or(&empty_map);
            let stock = node
                .stock_before_id
                .as_deref()
                .and_then(|sid| job.stocks.iter().find(|s| s.stock_id == sid));
            let stock_sha = stock
                .and_then(|s| s.identity_sha256.as_ref())
                .map(|s| Value::String(s.clone()))
                .unwrap_or(Value::Null);
            let binding: [(&str, Value); 5] = [
                ("stock_sha256", stock_sha),
                ("from_operation", Value::String(prev.operation_id.clone())),
                ("to_operation", Value::String(oid.clone())),
                ("from_motion", Value::String(prior.content_sha256.clone())),
                ("to_motion", Value::String(current.content_sha256.clone())),
            ];
            let exec_mismatch = execution_records.is_some_and(|execs| {
                let recorded = execs.get(oid).and_then(|r| r.get("transition"));
                recorded != Some(&Value::Object(record.clone()))
            });
            if !continuous
                && (record.get("ok") != Some(&Value::Bool(true))
                    || binding.iter().any(|(k, v)| record.get(*k) != Some(v))
                    || exec_mismatch)
            {
                let mut item = JsonMap::new();
                item.insert(
                    "code".to_string(),
                    Value::String("operation_transition_unverified".to_string()),
                );
                item.insert("operation_id".to_string(), Value::String(oid.clone()));
                issues.push(item);
            }
        }
        previous = Some(node);
    }
    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(issues.is_empty()));
    out.insert(
        "issues".to_string(),
        Value::Array(issues.into_iter().map(Value::Object).collect()),
    );
    out
}

// py: lathe_cam/job_verifier.py::verify_separation @ 38579cd65ecc
pub fn verify_separation(
    job: &ManufacturingJob,
    records: &IndexMap<String, JsonMap<String, Value>>,
    separation: Option<&JsonMap<String, Value>>,
    artifacts: &StockArtifacts,
) -> bool {
    let Some(sep) = separation else {
        return false;
    };
    if sep.get("ok") != Some(&Value::Bool(true)) {
        return false;
    }
    let Some(oid) = sep.get("operation_id").and_then(Value::as_str) else {
        return false;
    };
    let Some(node) = job
        .operations
        .iter()
        .find(|o| o.operation_id == oid && o.status == "committed")
    else {
        return false;
    };
    let empty_map = JsonMap::new();
    let record = records.get(oid).unwrap_or(&empty_map);
    let proof = record
        .get("separation")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    if proof.get("ok") != Some(&Value::Bool(true))
        || sep.get("record_sha256").and_then(Value::as_str)
            != Some(identity(&Value::Object(record.clone())).as_str())
        || proof.iter().any(|(k, v)| sep.get(k) != Some(v))
    {
        return false;
    }
    let Some(kept) = node
        .stock_after_id
        .as_deref()
        .and_then(|sid| job.stocks.iter().find(|s| s.stock_id == sid))
    else {
        return false;
    };
    let Some(scraps) = record
        .get("discarded_components")
        .and_then(Value::as_array)
        .filter(|a| !a.is_empty())
    else {
        return false;
    };
    let expected_cnt = proof
        .get("discarded_component_count")
        .and_then(Value::as_u64)
        .map(|u| u as usize);
    if sep.get("stock_sha256").and_then(Value::as_str) != kept.identity_sha256.as_deref()
        || Some(scraps.len()) != expected_cnt
    {
        return false;
    }
    for spec_val in scraps {
        let Some(spec) = spec_val.as_object() else {
            return false;
        };
        let sid = spec.get("stock_id").and_then(Value::as_str);
        let Some(scrap) = sid.and_then(|id| job.stocks.iter().find(|s| s.stock_id == id)) else {
            return false;
        };
        let scrap_val = serde_json::to_value(scrap).unwrap_or(Value::Null);
        if identity(&scrap_val) != identity(spec_val)
            || scrap.producer_id.as_deref() != Some(oid)
            || scrap.retained_component != "separated_scrap"
        {
            return false;
        }
        if artifacts.get(scrap).is_err() {
            return false;
        }
    }
    true
}

// py: lathe_cam/job_verifier.py::_precut_chips @ f0f68289b551
pub fn _precut_chips(
    solids: &[TopoDS_Solid],
    geometry: &StepGeometry,
) -> ScResult<(Vec<TopoDS_Solid>, Vec<JsonMap<String, Value>>)> {
    // Python reads geometry.shape only for a second solid; a SectionTarget forwards it to its 3D
    // geometry (SectionTarget.__getattr__).
    let mut geometry_3d: Option<std::sync::Arc<StepGeometry>> = None;
    let measure_vol = |shape: &TopoDS_Shape| -> ScResult<f64> {
        let mut props = GProp_GProps::new();
        brepgprop::VolumeProperties(shape, &mut props)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        Ok(props.Mass().abs())
    };
    let mut pairs: Vec<(f64, TopoDS_Solid)> = Vec::with_capacity(solids.len());
    for s in solids {
        pairs.push((measure_vol(s)?, s.clone()));
    }
    let ranked = py_sorted_by_key(pairs, |(v, _)| PyFloat(*v), true);
    let mut chips: Vec<JsonMap<String, Value>> = Vec::new();
    for (vol, chip) in ranked.iter().skip(1) {
        if geometry_3d.is_none() {
            geometry_3d = Some(crate::section_target::geometry_3d(geometry)?);
        }
        let geom_shape = geometry_3d
            .as_ref()
            .and_then(|g| g.shape_ref())
            .ok_or_else(|| ScError::ValueError("geometry.shape is None".to_string()))?;
        let inside = boolean_op("common", chip, &[geom_shape], true, true, None)?;
        let measured = inside
            .volume
            .as_ref()
            .and_then(|v| val_f64(v.get("abs_mm3")));
        if inside.status != "resolved" || measured.is_none_or(|m| m > ACCEPTANCE_MM3) {
            return Ok((solids.to_vec(), Vec::new()));
        }
        let mut entry = JsonMap::new();
        entry.insert("volume_mm3".to_string(), Value::from(py_round(*vol, 6)));
        chips.push(entry);
    }
    let retained = ranked.into_iter().take(1).map(|(_, s)| s).collect();
    Ok((retained, chips))
}

// py: lathe_cam/job_verifier.py::verify_complete_part @ 075a8790c6b9
#[allow(clippy::too_many_arguments)]
pub fn verify_complete_part(
    job: &mut ManufacturingJob,
    geometry: &StepGeometry,
    artifacts: &StockArtifacts,
    records: &IndexMap<String, JsonMap<String, Value>>,
    transition_records: Option<&HashMap<(String, String), JsonMap<String, Value>>>,
    route: &str,
    separation: Option<&JsonMap<String, Value>>,
    thread_zones: &[JsonMap<String, Value>],
    corner_specs: &[JsonMap<String, Value>],
    corner_options: Option<&JsonMap<String, Value>>,
    corner_features: Option<&[JsonMap<String, Value>]>,
) -> ScResult<JsonMap<String, Value>> {
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    let push_issue =
        |issues: &mut Vec<JsonMap<String, Value>>, code: &str, detail: Option<String>| {
            let mut m = JsonMap::new();
            m.insert("code".to_string(), Value::String(code.to_string()));
            if let Some(d) = detail {
                m.insert("detail".to_string(), Value::String(d));
            }
            issues.push(m);
        };
    // Rechecking must invalidate earlier whole-part certificates even when the
    // new check fails; the operation prefix remains available independently.
    job.evidence.retain(|e| e.scope != "whole_part");
    job.bindings.shift_remove("whole_part:final");

    if implementation_bindings()
        .iter()
        .any(|(k, v)| job.bindings.get(k) != Some(v))
    {
        push_issue(&mut issues, "policy_or_verifier_identity_changed", None);
    }
    let graph = validate_graph(job);
    if let Some(g_issues) = graph.get("issues").and_then(Value::as_array) {
        for iv in g_issues {
            if let Some(m) = iv.as_object() {
                issues.push(m.clone());
            }
        }
    }
    if geometry.source_sha256.as_deref() != Some(job.target.source_sha256.as_str()) {
        push_issue(&mut issues, "original_target_changed", None);
    }
    let empty_opts = JsonMap::new();
    let c_opts = corner_options.unwrap_or(&empty_opts);
    let mut origin = (0.0, 0.0, 0.0);
    let mut axis = (0.0, 0.0, 1.0);
    let mut radial = (0.0, 1.0, 0.0);

    let mut tools: IndexMap<String, ToolContract> = IndexMap::new();
    if let Some(ref res) = job.resources {
        for t in &res.tools {
            tools.insert(t.tool_id.clone(), t.clone());
        }
    }
    let corner_binding_digest = |specs: &[JsonMap<String, Value>]| -> String {
        let mut obj = JsonMap::new();
        obj.insert(
            "specs".to_string(),
            Value::Array(specs.iter().cloned().map(Value::Object).collect()),
        );
        obj.insert("options".to_string(), Value::Object(c_opts.clone()));
        identity(&Value::Object(obj))
    };
    if !corner_specs.is_empty() {
        let corner_res: ScResult<()> = (|| {
            let res = job
                .resources
                .as_ref()
                .ok_or_else(|| ScError::ValueError("resources missing".to_string()))?;
            let frame = res
                .frames
                .iter()
                .find(|f| f.coordinate_system == "cylindrical_meridian")
                .ok_or_else(|| {
                    ScError::ValueError("cylindrical_meridian frame not found".to_string())
                })?;
            let src = frame
                .source
                .as_ref()
                .ok_or_else(|| ScError::ValueError("frame source missing".to_string()))?;
            let mapping_val = src.restore()?;
            let mapping = mapping_val
                .as_object()
                .ok_or_else(|| ScError::TypeError("frame source must be object".to_string()))?;
            origin = vec3_from_val(mapping.get("origin"))?;
            axis = vec3_from_val(mapping.get("axis"))?;
            radial = vec3_from_val(mapping.get("radial"))?;
            let owned_features;
            let features_ref: &[JsonMap<String, Value>] = match corner_features {
                Some(cf) => cf,
                None => {
                    let section =
                        extract_section_loops(geometry, origin, axis, Some(radial), None)?;
                    let mut f = recognize_bores(&section);
                    f.extend(recognize_recesses(&section));
                    f.extend(recognize_profile_features(&section));
                    owned_features = f;
                    &owned_features
                }
            };
            validate_corner_specs(features_ref, corner_specs, &tools, c_opts)?;
            if job.bindings.get("corner_deviations").map(String::as_str)
                != Some(corner_binding_digest(corner_specs).as_str())
            {
                return Err(ScError::ValueError(
                    "corner deviation permission changed".to_string(),
                ));
            }
            Ok(())
        })();
        if let Err(exc) = corner_res {
            push_issue(
                &mut issues,
                "corner_deviation_unresolved",
                Some(exc.message().to_string()),
            );
        }
    } else if let Some(existing) = job.bindings.get("corner_deviations") {
        if existing.as_str() != corner_binding_digest(&[]).as_str() {
            push_issue(&mut issues, "corner_deviation_identity_changed", None);
        }
    }

    if job.selected_sequence.is_empty() {
        push_issue(&mut issues, "no_executed_operations", None);
    }
    if job
        .requirements
        .iter()
        .any(|r| r.recognition != "recognized")
    {
        push_issue(&mut issues, "unresolved_geometry_requirements", None);
    }
    let mut checks = JsonMap::new();
    let mut all_checks_ok = true;
    for oid in &job.selected_sequence {
        let c = verify_operation(job, oid, records);
        if c.get("ok") != Some(&Value::Bool(true)) {
            all_checks_ok = false;
        }
        checks.insert(oid.clone(), Value::Object(c));
    }
    if !all_checks_ok {
        push_issue(&mut issues, "operation_evidence_unverified", None);
    }
    if graph.get("ok") == Some(&Value::Bool(true)) {
        let empty_tr = HashMap::new();
        let tr = verify_transitions(job, transition_records.unwrap_or(&empty_tr), Some(records));
        if let Some(t_issues) = tr.get("issues").and_then(Value::as_array) {
            for iv in t_issues {
                if let Some(m) = iv.as_object() {
                    issues.push(m.clone());
                }
            }
        }
    }
    if !matches!(route, "bar" | "precut") {
        push_issue(&mut issues, "route_requirement_unknown", None);
    }
    if route == "bar" && !verify_separation(job, records, separation, artifacts) {
        push_issue(&mut issues, "required_separation_unverified", None);
    }
    if !issues.is_empty() {
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        out.insert(
            "issues".to_string(),
            Value::Array(issues.into_iter().map(Value::Object).collect()),
        );
        out.insert("operations".to_string(), Value::Object(checks));
        return Ok(out);
    }

    let last_oid = job.selected_sequence.last().unwrap().clone();
    let last = job
        .operations
        .iter()
        .find(|o| o.operation_id == last_oid)
        .ok_or_else(|| ScError::ValueError("last operation missing".to_string()))?;
    let stock_id = last
        .stock_after_id
        .as_deref()
        .ok_or_else(|| ScError::ValueError("last operation stock_after_id missing".to_string()))?;
    let stock = job
        .stocks
        .iter()
        .find(|s| s.stock_id == stock_id)
        .cloned()
        .ok_or_else(|| ScError::ValueError("last stock missing".to_string()))?;
    let mut solid = artifacts.get(&stock)?;

    if stock.representation == "rz_brep" {
        let frame = job
            .resources
            .as_ref()
            .and_then(|r| r.frames.iter().find(|f| f.frame_id == stock.frame_id));
        let Some(src) = frame.and_then(|f| f.source.as_ref()) else {
            let mut out = JsonMap::new();
            out.insert("ok".to_string(), Value::Bool(false));
            out.insert(
                "status".to_string(),
                Value::String("unresolved".to_string()),
            );
            out.insert(
                "issues".to_string(),
                serde_json::json!([{"code": "stock_spindle_frame_unknown"}]),
            );
            return Ok(out);
        };
        let mapping_val = src.restore()?;
        let mapping = mapping_val
            .as_object()
            .ok_or_else(|| ScError::TypeError("frame source must be object".to_string()))?;
        solid = revolve_section(
            &solid,
            vec3_from_val(mapping.get("origin"))?,
            vec3_from_val(mapping.get("axis"))?,
            vec3_from_val(mapping.get("radial"))?,
        )?;
    } else if stock.representation != "brep_3d" {
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        out.insert(
            "issues".to_string(),
            serde_json::json!([{"code": "stock_representation_unknown"}]),
        );
        return Ok(out);
    }

    let mut solids = unique_solids(&solid)?;
    let mut scrap: Vec<JsonMap<String, Value>> = Vec::new();
    if solids.len() > 1 && route == "precut" {
        // A precut blank (a cut slice) has no part-off record: the largest solid is the part. Each
        // other solid is a chip that the tools detached, accepted only with no material in the target.
        let (kept_solids, detached) = _precut_chips(&solids, geometry)?;
        solids = kept_solids;
        scrap = detached;
    }
    if solids.len() != 1 {
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        out.insert(
            "issues".to_string(),
            serde_json::json!([{"code": "retained_component_not_identified"}]),
        );
        return Ok(out);
    }
    let final_solid = if !scrap.is_empty() {
        solids[0].clone()
    } else {
        solid
    };
    let comparison = compare_corner_deviations(
        geometry,
        &final_solid,
        corner_specs,
        &tools,
        thread_zones,
        origin,
        axis,
        radial,
    )?;
    let ok = comparison.status == "ok";
    let mut result = comparison.to_dict();
    result.insert("ok".to_string(), Value::Bool(ok));
    result.insert(
        "stock_sha256".to_string(),
        stock
            .identity_sha256
            .as_ref()
            .map(|s| Value::String(s.clone()))
            .unwrap_or(Value::Null),
    );
    result.insert(
        "original_sha256".to_string(),
        geometry
            .source_sha256
            .as_ref()
            .map(|s| Value::String(s.clone()))
            .unwrap_or(Value::Null),
    );
    result.insert("route".to_string(), Value::String(route.to_string()));
    result.insert("physical_machine_ready".to_string(), Value::Bool(false));

    let res_val = serde_json::to_value(job.resources.as_ref())?;
    let mut rec_obj = JsonMap::new();
    for (k, v) in records {
        rec_obj.insert(k.clone(), Value::Object(v.clone()));
    }
    let mut bound_inputs = JsonMap::new();
    for k in ["target", "policy", "verifier"] {
        bound_inputs.insert(
            k.to_string(),
            job.bindings
                .get(k)
                .map(|s| Value::String(s.clone()))
                .unwrap_or(Value::Null),
        );
    }
    bound_inputs.insert("resources".to_string(), Value::String(identity(&res_val)));
    bound_inputs.insert(
        "execution_records".to_string(),
        Value::String(identity(&Value::Object(rec_obj))),
    );
    result.insert("bound_inputs".to_string(), Value::Object(bound_inputs));
    if !scrap.is_empty() {
        result.insert(
            "detached_chips".to_string(),
            Value::Array(scrap.into_iter().map(Value::Object).collect()),
        );
    }

    if ok {
        let eid = "whole_part:finished_geometry";
        let mut final_bind = JsonMap::new();
        final_bind.insert(
            "target".to_string(),
            Value::String(job.target.source_sha256.clone()),
        );
        final_bind.insert("stock".to_string(), serde_json::to_value(&stock)?);
        final_bind.insert("resources".to_string(), res_val);
        final_bind.insert(
            "operations".to_string(),
            serde_json::to_value(&job.operations)?,
        );
        let pol = bind_policy_identity();
        final_bind.insert(
            "policy".to_string(),
            pol.get("identity_sha256").cloned().unwrap_or(Value::Null),
        );
        let mut cd_obj = JsonMap::new();
        cd_obj.insert(
            "specs".to_string(),
            Value::Array(corner_specs.iter().cloned().map(Value::Object).collect()),
        );
        cd_obj.insert("options".to_string(), Value::Object(c_opts.clone()));
        final_bind.insert("corner_deviations".to_string(), Value::Object(cd_obj));

        let final_sha = identity(&Value::Object(final_bind));
        let rec_sha = identity(&Value::Object(result.clone()));
        let rec_key = format!("record:{eid}");
        job.bindings
            .insert("whole_part:final".to_string(), final_sha);
        job.bindings.insert(rec_key.clone(), rec_sha.clone());
        let mut ev_bindings = IndexMap::new();
        for k in [
            "target",
            "policy",
            "verifier",
            "whole_part:final",
            rec_key.as_str(),
        ] {
            if let Some(v) = job.bindings.get(k) {
                ev_bindings.insert(k.to_string(), v.clone());
            }
        }
        job.evidence.push(VerificationEvidence {
            evidence_id: eid.to_string(),
            kind: "finished_geometry".to_string(),
            scope: "whole_part".to_string(),
            scope_id: "final".to_string(),
            status: "passed".to_string(),
            bindings: ev_bindings,
            requirement_ids: job
                .requirements
                .iter()
                .map(|r| r.requirement_id.clone())
                .collect(),
            operation_ids: job.selected_sequence.clone(),
            source_path: "job_verifier.original_step_comparison".to_string(),
            source_record_sha256: rec_sha,
            basis: "actual_committed_stock_vs_original_step".to_string(),
        });
    }
    Ok(result)
}
