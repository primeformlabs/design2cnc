//! Bounded route search over source-feature strategies and declared alternatives.
//! Ported 1:1 from `lathe_cam/common_route_planner.py`.

use std::collections::BTreeSet;

use d2cnc_classifier::models::StepGeometry;
use sc_py::{IndexMap, JsonMap, ScError, ScResult, Value};

use crate::cam_contracts::{OperationNode, SetupRef, StockRef};
use crate::cam_resources::{
    identity, FrameContract, ManufacturingResources, SourceRecord, ToolContract,
};
use crate::general_pipeline::{_initial_stock, run_common_pipeline};
use crate::process_planner::{select_schedule, Candidate, ScheduleEvalResult, Strategy};
use crate::setup_planner::SetupCandidate;
use crate::stock_artifacts::StockArtifacts;
use crate::work_dir::area;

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

fn placeholder_setup_candidate(setup_id: &str) -> SetupCandidate {
    SetupCandidate {
        setup: SetupRef {
            setup_id: setup_id.to_string(),
            frame_id: String::new(),
            definition_sha256: String::new(),
            source_path: String::new(),
            basis: String::new(),
        },
        frame: FrameContract {
            frame_id: String::new(),
            coordinate_system: String::new(),
            parent_id: None,
            to_parent: None,
            linear_unit: "mm".to_string(),
            angular_unit: "deg".to_string(),
            source: None,
        },
        approach_sign: 1,
        accessible_z: (0.0, 0.0),
        grip_z: (0.0, 0.0),
        minimum_grip_mm: 0.0,
        fixture_ref: String::new(),
        retention_basis: String::new(),
    }
}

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

// py: lathe_cam/common_route_planner.py::plan_common_request @ aec77a38fee1
pub fn plan_common_request(
    geometry: &StepGeometry,
    request: &JsonMap<String, Value>,
    mut progress: Option<&mut dyn FnMut(&str)>,
) -> ScResult<JsonMap<String, Value>> {
    let resources_val = request
        .get("resources")
        .ok_or_else(|| ScError::KeyError("resources".to_string()))?;
    let resources = ManufacturingResources::from_dict(resources_val)?;
    let mut tools: IndexMap<String, ToolContract> = IndexMap::new();
    for t in resources.tools {
        tools.insert(t.tool_id.clone(), t);
    }
    let setups_arr = request
        .get("setups")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("setups".to_string()))?;
    let mut setups: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    for s_val in setups_arr {
        if let Some(s) = s_val.as_object() {
            let sid = s
                .get("setup_id")
                .and_then(Value::as_str)
                .ok_or_else(|| ScError::KeyError("setup_id".to_string()))?;
            setups.insert(sid.to_string(), s.clone());
        }
    }

    let stock_spec = request
        .get("stock")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("stock".to_string()))?;
    let (shape, representation) = _initial_stock(stock_spec)?;
    let frame_id = stock_spec
        .get("frame_id")
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("frame_id".to_string()))?;
    let mut id_payload = JsonMap::new();
    id_payload.insert(
        "target".to_string(),
        geometry
            .source_sha256
            .clone()
            .map(Value::String)
            .unwrap_or(Value::Null),
    );
    id_payload.insert("request".to_string(), Value::Object(request.clone()));
    let directory = area("common-route-search")?.join(identity(&Value::Object(id_payload)));
    let store = StockArtifacts::__init__(directory)?;
    let initial = store.put(
        Some(&shape),
        "search:initial",
        representation,
        frame_id,
        None,
        "unresolved",
    )?;

    let mut candidates: Vec<Candidate> = Vec::new();
    let mut tasks: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    let candidate_ops = request
        .get("candidate_operations")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("candidate_operations".to_string()))?;
    for (i, proto_val) in candidate_ops.iter().enumerate() {
        let prototype = proto_val
            .as_object()
            .ok_or_else(|| ScError::TypeError("candidate operation must be an object".into()))?;
        let tool_ids: Vec<Option<String>> =
            match prototype.get("tool_ids").and_then(Value::as_array) {
                Some(arr) => arr.iter().map(|v| v.as_str().map(String::from)).collect(),
                None => vec![prototype
                    .get("tool_id")
                    .and_then(Value::as_str)
                    .map(String::from)],
            };
        let setup_ids: Vec<Option<String>> =
            match prototype.get("setup_ids").and_then(Value::as_array) {
                Some(arr) => arr.iter().map(|v| v.as_str().map(String::from)).collect(),
                None => vec![prototype
                    .get("setup_id")
                    .and_then(Value::as_str)
                    .map(String::from)],
            };
        for tid_opt in &tool_ids {
            for sid_opt in &setup_ids {
                let (Some(tid), Some(sid)) = (tid_opt.as_deref(), sid_opt.as_deref()) else {
                    return Err(ScError::ValueError(
                        "candidate references undeclared resource".to_string(),
                    ));
                };
                if !tools.contains_key(tid) || !setups.contains_key(sid) {
                    return Err(ScError::ValueError(
                        "candidate references undeclared resource".to_string(),
                    ));
                }
                let mut task = JsonMap::new();
                for (k, v) in prototype {
                    if !matches!(
                        k.as_str(),
                        "tool_ids" | "setup_ids" | "requires_features" | "estimated_motion_cost"
                    ) {
                        task.insert(k.clone(), v.clone());
                    }
                }
                task.insert("tool_id".to_string(), Value::String(tid.to_string()));
                task.insert("setup_id".to_string(), Value::String(sid.to_string()));
                let code = task
                    .get("tool_codes")
                    .and_then(Value::as_object)
                    .and_then(|tc| tc.get(tid))
                    .or_else(|| task.get("tool_code"))
                    .filter(|v| !v.is_null())
                    .cloned();
                let Some(code_val) = code else {
                    return Err(ScError::ValueError(
                        "candidate installed teaching tool code unknown".to_string(),
                    ));
                };
                task.insert("tool_code".to_string(), code_val);
                let cid = format!("candidate:{i}:{tid}:{sid}");
                let feature = task
                    .get("feature_id")
                    .and_then(Value::as_str)
                    .ok_or_else(|| ScError::KeyError("feature_id".to_string()))?
                    .to_string();
                let strat_id = task
                    .get("strategy")
                    .and_then(Value::as_str)
                    .ok_or_else(|| ScError::KeyError("strategy".to_string()))?
                    .to_string();
                let node = OperationNode {
                    operation_id: cid.clone(),
                    strategy_id: strat_id.clone(),
                    stage_id: "common_route".to_string(),
                    requirement_ids: vec![feature.clone()],
                    prerequisites: Vec::new(),
                    setup_ids: vec![sid.to_string()],
                    tool_refs: vec![tid.to_string()],
                    stock_before_id: None,
                    stock_after_id: None,
                    status: "candidate".to_string(),
                    branch_id: "selected".to_string(),
                    evidence_ids: Vec::new(),
                    source_path: String::new(),
                };
                let requires: Vec<String> = prototype
                    .get("requires_features")
                    .and_then(Value::as_array)
                    .map(|arr| {
                        arr.iter()
                            .filter_map(Value::as_str)
                            .map(String::from)
                            .collect()
                    })
                    .unwrap_or_default();
                let strategy = Strategy {
                    strategy_id: strat_id,
                    capabilities: Vec::new(),
                    tool_requirements: JsonMap::new(),
                    requires,
                    provides: vec![feature.clone()],
                };
                let mut feat_map = JsonMap::new();
                feat_map.insert("feature_id".to_string(), Value::String(feature));
                let est_cost = prototype
                    .get("estimated_motion_cost")
                    .and_then(Value::as_f64)
                    .unwrap_or(0.0);
                candidates.push(Candidate {
                    node,
                    feature: feat_map,
                    tool: tools[tid].clone(),
                    setup: placeholder_setup_candidate(sid),
                    strategy,
                    estimated_motion_cost: est_cost,
                });
                tasks.insert(cid, task);
            }
        }
    }

    let mut paths: IndexMap<String, Vec<JsonMap<String, Value>>> = IndexMap::new();
    paths.insert(initial.stock_id.clone(), Vec::new());

    let required: Vec<String> = if let Some(req_arr) = request
        .get("required_features")
        .filter(|v| val_is_truthy(Some(v)))
        .and_then(Value::as_array)
    {
        req_arr
            .iter()
            .filter_map(Value::as_str)
            .map(String::from)
            .collect()
    } else {
        let mut set: BTreeSet<String> = BTreeSet::new();
        for c in &candidates {
            if let Some(fid) = c.feature.get("feature_id").and_then(Value::as_str) {
                set.insert(fid.to_string());
            }
        }
        set.into_iter().collect()
    };
    let max_states = request
        .get("maximum_search_states")
        .and_then(Value::as_u64)
        .unwrap_or(100) as usize;

    let search = select_schedule(
        &candidates,
        &required,
        &initial,
        |candidate, stock, _previous| {
            let mut prefix = paths.get(&stock.stock_id).cloned().unwrap_or_default();
            prefix.push(tasks[&candidate.node.operation_id].clone());
            let mut trial = request.clone();
            trial.shift_remove("candidate_operations");
            trial.shift_remove("required_features");
            trial.insert(
                "operations".to_string(),
                Value::Array(prefix.iter().cloned().map(Value::Object).collect()),
            );
            let result = match with_progress(&mut progress, |p| {
                run_common_pipeline(geometry, &trial, false, p, false, None)
            }) {
                Ok(res) => res,
                Err(exc) => {
                    return ScheduleEvalResult {
                        ok: false,
                        stock: None,
                        incoming_sha256: None,
                        evidence: Value::Null,
                        reason: Some(exc.to_string()),
                    };
                }
            };
            let records = result
                .get("execution_records")
                .and_then(Value::as_object)
                .cloned()
                .unwrap_or_default();
            let job = result
                .get("manufacturing_job")
                .and_then(Value::as_object)
                .cloned()
                .unwrap_or_default();
            let has_issues = val_is_truthy(result.get("issues"));
            let all_ok = records
                .values()
                .all(|r| val_is_truthy(r.as_object().and_then(|m| m.get("ok"))));
            if has_issues || records.len() != prefix.len() || !all_ok {
                let reason = result
                    .get("issues")
                    .filter(|v| val_is_truthy(Some(v)))
                    .map(|v| v.to_string())
                    .unwrap_or_else(|| "candidate_replay_incomplete".to_string());
                return ScheduleEvalResult {
                    ok: false,
                    stock: None,
                    incoming_sha256: None,
                    evidence: Value::Null,
                    reason: Some(reason),
                };
            }
            let last_op_id = job
                .get("selected_sequence")
                .and_then(Value::as_array)
                .and_then(|a| a.last())
                .and_then(Value::as_str);
            let last_node = job
                .get("operations")
                .and_then(Value::as_array)
                .and_then(|ops| {
                    ops.iter()
                        .filter_map(Value::as_object)
                        .find(|o| o.get("operation_id").and_then(Value::as_str) == last_op_id)
                });
            let after_id = last_node
                .and_then(|o| o.get("stock_after_id"))
                .and_then(Value::as_str);
            let stock_val = job
                .get("stocks")
                .and_then(Value::as_array)
                .and_then(|stocks| {
                    stocks.iter().find(|s| {
                        s.as_object()
                            .and_then(|m| m.get("stock_id"))
                            .and_then(Value::as_str)
                            == after_id
                    })
                });
            let ref_stock: Option<StockRef> =
                stock_val.and_then(|v| serde_json::from_value(v.clone()).ok());
            let Some(mut out) = ref_stock else {
                return ScheduleEvalResult {
                    ok: false,
                    stock: None,
                    incoming_sha256: None,
                    evidence: Value::Null,
                    reason: Some("candidate_stock_not_verified".to_string()),
                };
            };
            let prefix_val = Value::Array(prefix.iter().cloned().map(Value::Object).collect());
            let prefix_sha = identity(&prefix_val);
            out.stock_id = format!("search:{prefix_sha}");
            out.producer_id = Some(candidate.node.operation_id.clone());
            paths.insert(out.stock_id.clone(), prefix);
            let last_rec = records
                .values()
                .next_back()
                .and_then(Value::as_object)
                .cloned()
                .unwrap_or_default();
            let last_incoming = last_rec
                .get("incoming_sha256")
                .and_then(Value::as_str)
                .map(String::from);
            if last_incoming != stock.identity_sha256 {
                return ScheduleEvalResult {
                    ok: false,
                    stock: None,
                    incoming_sha256: None,
                    evidence: Value::Null,
                    reason: Some("candidate_prefix_stock_identity_changed".to_string()),
                };
            }
            let mut ev = JsonMap::new();
            ev.insert("replay".to_string(), Value::Object(last_rec));
            ev.insert("prefix_sha256".to_string(), Value::String(prefix_sha));
            ScheduleEvalResult {
                ok: true,
                stock: Some(out),
                incoming_sha256: stock.identity_sha256.clone(),
                evidence: Value::Object(ev),
                reason: None,
            }
        },
        &[],
        max_states,
    )?;

    let mut summary = JsonMap::new();
    summary.insert("ok".to_string(), Value::Bool(search.ok));
    if let Some(reason) = search.reason {
        summary.insert("reason".to_string(), Value::String(reason));
    }
    if let Some((c0, c1, c2, c3)) = search.cost {
        summary.insert(
            "cost".to_string(),
            Value::Array(vec![
                Value::from(c0),
                Value::from(c1),
                Value::from(c2),
                Value::Array(c3.into_iter().map(Value::String).collect()),
            ]),
        );
    }
    summary.insert(
        "complete_search".to_string(),
        Value::Bool(search.complete_search),
    );
    summary.insert("visited".to_string(), Value::from(search.visited as i64));
    summary.insert(
        "rejected".to_string(),
        Value::Array(search.rejected.into_iter().map(Value::Object).collect()),
    );

    if !search.ok {
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert("search".to_string(), Value::Object(summary));
        return Ok(out);
    }

    let mut selected = request.clone();
    selected.shift_remove("candidate_operations");
    selected.shift_remove("required_features");
    let selected_ops: Vec<Value> = search
        .sequence
        .iter()
        .map(|c| Value::Object(tasks[&c.node.operation_id].clone()))
        .collect();
    selected.insert("operations".to_string(), Value::Array(selected_ops));
    summary.insert(
        "selected_candidates".to_string(),
        Value::Array(
            search
                .sequence
                .iter()
                .map(|c| Value::String(c.node.operation_id.clone()))
                .collect(),
        ),
    );
    summary.insert("evidence".to_string(), Value::Array(search.evidence));

    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(true));
    out.insert("request".to_string(), Value::Object(selected));
    out.insert("search".to_string(), Value::Object(summary));
    Ok(out)
}
