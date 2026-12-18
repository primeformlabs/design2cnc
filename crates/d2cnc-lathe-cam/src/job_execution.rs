//! Execute common operations against immutable stock artifacts.
//!
//! The job and resources are the 1A/1B contracts. Planning may inspect the target;
//! stock updates consume only motion and tool geometry. Failed branches stay local.

use std::collections::HashSet;

use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{IndexMap, JsonMap, ScError, ScResult, Value};

use crate::cam_contracts::{ManufacturingJob, OperationNode, StockRef, VerificationEvidence};
use crate::cam_resources::{identity, MotionStream, OperationResources, ToolContract};
use crate::material_conservation::verify_material_conservation;
use crate::material_regions::revolve_section;
use crate::process_graph::validate_graph;
use crate::region_replay::replay;
use crate::stock_artifacts::StockArtifacts;
use crate::turning_solid_replay::rz_holder_issues;

pub struct ReplayOutcome {
    pub report: JsonMap<String, Value>,
    pub shape: Option<TopoDS_Shape>,
    pub all_components_shape: Option<TopoDS_Shape>,
    pub discarded_shapes: Vec<TopoDS_Shape>,
}

pub type ReplayBackendFn<'a> = &'a dyn Fn(
    &MotionStream,
    &TopoDS_Shape,
    &IndexMap<String, ToolContract>,
    Option<&TopoDS_Shape>,
    &[&TopoDS_Shape],
) -> ScResult<ReplayOutcome>;

#[derive(Debug, Clone)]
pub struct ExecuteOperationResult {
    pub ok: bool,
    pub stock: Option<StockRef>,
    pub record: JsonMap<String, Value>,
    pub evidence_id: Option<String>,
    pub job_unchanged: bool,
}

impl ExecuteOperationResult {
    pub fn to_dict(&self) -> ScResult<JsonMap<String, Value>> {
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(self.ok));
        if self.ok {
            out.insert(
                "stock".to_string(),
                match &self.stock {
                    Some(s) => serde_json::to_value(s)?,
                    None => Value::Null,
                },
            );
            out.insert("record".to_string(), Value::Object(self.record.clone()));
            out.insert(
                "evidence_id".to_string(),
                self.evidence_id
                    .as_ref()
                    .map(|s| Value::String(s.clone()))
                    .unwrap_or(Value::Null),
            );
        } else {
            out.insert("record".to_string(), Value::Object(self.record.clone()));
            out.insert("job_unchanged".to_string(), Value::Bool(self.job_unchanged));
        }
        Ok(out)
    }
}

// py: lathe_cam/job_execution.py::execute_operation @ b878c801b406
#[allow(clippy::too_many_arguments)]
pub fn execute_operation(
    job: &mut ManufacturingJob,
    node: &OperationNode,
    stream: &MotionStream,
    artifacts: &StockArtifacts,
    protected: Option<&TopoDS_Shape>,
    fixtures: &[&TopoDS_Shape],
    replay_backend: Option<ReplayBackendFn<'_>>,
    transition: Option<&JsonMap<String, Value>>,
) -> ScResult<ExecuteOperationResult> {
    if job
        .operations
        .iter()
        .any(|o| o.operation_id == node.operation_id)
    {
        return Err(ScError::ValueError("operation already exists".to_string()));
    }
    let Some(resources) = job.resources.as_ref() else {
        return Err(ScError::ValueError(
            "common resources and incoming stock required".to_string(),
        ));
    };
    let Some(stock_before_id) = node.stock_before_id.as_deref().filter(|s| !s.is_empty()) else {
        return Err(ScError::ValueError(
            "common resources and incoming stock required".to_string(),
        ));
    };
    let Some(stock) = job
        .stocks
        .iter()
        .find(|s| s.stock_id == stock_before_id)
        .cloned()
    else {
        return Err(ScError::ValueError(
            "committed incoming stock required".to_string(),
        ));
    };
    if !stock.committed {
        return Err(ScError::ValueError(
            "committed incoming stock required".to_string(),
        ));
    }
    let previous = job
        .selected_sequence
        .last()
        .and_then(|last_id| job.operations.iter().find(|o| o.operation_id == *last_id))
        .cloned();
    if let Some(ref prev) = previous {
        if !node.prerequisites.iter().any(|p| p == &prev.operation_id)
            || prev.stock_after_id.as_deref() != Some(stock.stock_id.as_str())
        {
            return Err(ScError::ValueError(
                "operation must consume chronological predecessor stock".to_string(),
            ));
        }
    }
    let setup_ids: HashSet<&str> = job.setups.iter().map(|s| s.setup_id.as_str()).collect();
    if !node
        .setup_ids
        .iter()
        .all(|sid| setup_ids.contains(sid.as_str()))
    {
        return Err(ScError::ValueError("unknown setup".to_string()));
    }
    let req_ids: HashSet<&str> = job
        .requirements
        .iter()
        .map(|r| r.requirement_id.as_str())
        .collect();
    if !node
        .requirement_ids
        .iter()
        .all(|rid| req_ids.contains(rid.as_str()))
    {
        return Err(ScError::ValueError("unknown work requirement".to_string()));
    }
    if stream.offset_applications != 0 || stream.current_identity()? != stream.content_sha256 {
        return Err(ScError::ValueError(
            "motion identity or offset ownership invalid".to_string(),
        ));
    }
    if stream.initial_position.is_none() || stream.events.is_empty() {
        return Err(ScError::ValueError(
            "nonempty motion and declared initial position required".to_string(),
        ));
    }
    if let Some(ref prev) = previous {
        let link = resources
            .operations
            .iter()
            .find(|r| r.operation_id == prev.operation_id)
            .ok_or_else(|| {
                ScError::ValueError("previous operation resource link missing".to_string())
            })?;
        let last_stream_id = link.motion_stream_ids.last().ok_or_else(|| {
            ScError::ValueError("previous operation has no motion stream".to_string())
        })?;
        let prior = resources
            .motions
            .iter()
            .find(|s| s.stream_id == *last_stream_id)
            .ok_or_else(|| ScError::ValueError("previous motion stream missing".to_string()))?;
        let end = prior
            .events
            .iter()
            .rev()
            .find_map(|e| e.end.as_ref())
            .or(prior.initial_position.as_ref());
        let continuous = prev.tool_refs == node.tool_refs
            && prev.setup_ids == node.setup_ids
            && end == stream.initial_position.as_ref();
        if !continuous {
            let expected_stock_sha = stock
                .identity_sha256
                .as_ref()
                .map(|s| Value::String(s.clone()))
                .unwrap_or(Value::Null);
            let binding: [(&str, Value); 5] = [
                ("stock_sha256", expected_stock_sha),
                ("from_operation", Value::String(prev.operation_id.clone())),
                ("to_operation", Value::String(node.operation_id.clone())),
                ("from_motion", Value::String(prior.content_sha256.clone())),
                ("to_motion", Value::String(stream.content_sha256.clone())),
            ];
            let valid_transition = transition.is_some_and(|tr| {
                tr.get("ok") == Some(&Value::Bool(true))
                    && binding.iter().all(|(k, v)| tr.get(*k) == Some(v))
            });
            if !valid_transition {
                return Err(ScError::ValueError(
                    "operation position/tool/setup transition unverified".to_string(),
                ));
            }
        }
    }

    for event in &stream.events {
        let op_ok = event.operation_id.as_deref() == Some(node.operation_id.as_str());
        let tool_ok = event
            .tool_id
            .as_deref()
            .is_some_and(|tid| node.tool_refs.iter().any(|t| t == tid));
        let setup_ok = event
            .setup_id
            .as_deref()
            .is_some_and(|sid| node.setup_ids.iter().any(|s| s == sid));
        if !op_ok || !tool_ok || !setup_ok {
            return Err(ScError::ValueError(
                "operation/resource motion binding mismatch".to_string(),
            ));
        }
        if let Some(ref start) = event.start {
            if start.frame_id != stock.frame_id {
                let frame = resources
                    .frames
                    .iter()
                    .find(|f| f.frame_id == start.frame_id);
                let is_zr = start.linear_mm.len() == 2
                    && start.linear_mm.contains_key("Z")
                    && start.linear_mm.contains_key("R");
                let Some(f) = frame else {
                    return Err(ScError::ValueError(
                        "motion is not in the stock frame or a declared spindle frame".to_string(),
                    ));
                };
                if stock.representation != "brep_3d"
                    || f.parent_id.as_deref() != Some(stock.frame_id.as_str())
                    || f.coordinate_system != "cylindrical_meridian"
                    || f.source.is_none()
                    || !is_zr
                {
                    return Err(ScError::ValueError(
                        "motion is not in the stock frame or a declared spindle frame".to_string(),
                    ));
                }
                f.source.as_ref().unwrap().restore()?;
            }
        }
    }

    let mut tools: IndexMap<String, ToolContract> = IndexMap::new();
    for t in &resources.tools {
        tools.insert(t.tool_id.clone(), t.clone());
    }
    let issues = if stock.representation == "rz_brep" {
        rz_holder_issues(stream, &tools)
    } else {
        Vec::new()
    };

    // A caller-supplied backend cannot bypass the representation restriction.
    let mut incoming_shape_cache: Option<TopoDS_Shape> = None;
    let result = if !issues.is_empty() {
        let mut report = JsonMap::new();
        report.insert("ok".to_string(), Value::Bool(false));
        report.insert(
            "status".to_string(),
            Value::String("unsupported".to_string()),
        );
        report.insert("events".to_string(), Value::Array(Vec::new()));
        report.insert(
            "issues".to_string(),
            Value::Array(issues.into_iter().map(Value::Object).collect()),
        );
        ReplayOutcome {
            report,
            shape: None,
            all_components_shape: None,
            discarded_shapes: Vec::new(),
        }
    } else {
        let incoming_shape = artifacts.get(&stock)?;
        let out = if let Some(backend) = replay_backend {
            backend(stream, &incoming_shape, &tools, protected, fixtures)?
        } else {
            let rr = replay(stream, &incoming_shape, &tools, protected, fixtures, false);
            ReplayOutcome {
                report: rr.report,
                shape: Some(rr.shape),
                all_components_shape: None,
                discarded_shapes: Vec::new(),
            }
        };
        incoming_shape_cache = Some(incoming_shape);
        out
    };

    let mut record = JsonMap::new();
    for (k, v) in &result.report {
        if !matches!(
            k.as_str(),
            "shape" | "all_components_shape" | "discarded_shapes"
        ) {
            record.insert(k.clone(), v.clone());
        }
    }
    let mut tool_vals: Vec<Value> = Vec::with_capacity(node.tool_refs.len());
    for t in &node.tool_refs {
        let tool = tools.get(t).ok_or_else(|| ScError::KeyError(t.clone()))?;
        tool_vals.push(serde_json::to_value(tool)?);
    }
    let setup_vals: Vec<Value> = job
        .setups
        .iter()
        .filter(|s| node.setup_ids.iter().any(|sid| sid == &s.setup_id))
        .map(serde_json::to_value)
        .collect::<Result<Vec<_>, _>>()?;
    let mut mf_obj = JsonMap::new();
    mf_obj.insert(
        "machine".to_string(),
        match &resources.machine {
            Some(m) => serde_json::to_value(m)?,
            None => Value::Null,
        },
    );
    mf_obj.insert(
        "frames".to_string(),
        serde_json::to_value(&resources.frames)?,
    );
    mf_obj.insert(
        "registrations".to_string(),
        serde_json::to_value(&resources.registrations)?,
    );
    mf_obj.insert(
        "setup_frames".to_string(),
        serde_json::to_value(&resources.setup_frames)?,
    );
    mf_obj.insert(
        "offsets".to_string(),
        match &resources.offsets {
            Some(o) => serde_json::to_value(o)?,
            None => Value::Null,
        },
    );
    record.insert(
        "incoming_sha256".to_string(),
        stock
            .identity_sha256
            .as_ref()
            .map(|s| Value::String(s.clone()))
            .unwrap_or(Value::Null),
    );
    record.insert(
        "motion_sha256".to_string(),
        Value::String(stream.content_sha256.clone()),
    );
    record.insert(
        "tool_sha256".to_string(),
        Value::String(identity(&Value::Array(tool_vals.clone()))),
    );
    record.insert(
        "setup_sha256".to_string(),
        Value::String(identity(&Value::Array(setup_vals))),
    );
    record.insert(
        "machine_frames_sha256".to_string(),
        Value::String(identity(&Value::Object(mf_obj))),
    );
    record.insert(
        "transition".to_string(),
        transition
            .map(|t| Value::Object(t.clone()))
            .unwrap_or(Value::Null),
    );

    if result.report.get("ok") != Some(&Value::Bool(true)) {
        return Ok(ExecuteOperationResult {
            ok: false,
            stock: None,
            record,
            evidence_id: None,
            job_unchanged: true,
        });
    }

    let mut original_stock = match incoming_shape_cache {
        Some(sh) => sh,
        None => artifacts.get(&stock)?,
    };
    let out_shape = result
        .shape
        .as_ref()
        .ok_or_else(|| ScError::KeyError("shape".to_string()))?;
    let mut candidate_stock = result
        .all_components_shape
        .clone()
        .unwrap_or_else(|| out_shape.clone());
    if stock.representation == "rz_brep" {
        let orig_section = original_stock;
        let cand_section = candidate_stock;
        original_stock = revolve_section(
            &orig_section,
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 1.0),
            (1.0, 0.0, 0.0),
        )?;
        candidate_stock = revolve_section(
            &cand_section,
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 1.0),
            (1.0, 0.0, 0.0),
        )?;
        let _ = crate::meridian_replay::register(
            &original_stock,
            &orig_section,
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 1.0),
            "stock",
        );
        let _ = crate::meridian_replay::register(
            &candidate_stock,
            &cand_section,
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 1.0),
            "stock",
        );
    }
    let conservation = verify_material_conservation(&original_stock, &candidate_stock, false)?;
    let conservation_ok = conservation
        .get("ok")
        .and_then(Value::as_bool)
        .unwrap_or(false);
    record.insert(
        "material_conservation".to_string(),
        Value::Object(conservation),
    );
    if !conservation_ok {
        record.insert("ok".to_string(), Value::Bool(false));
        record.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        let mut issue = JsonMap::new();
        issue.insert(
            "code".to_string(),
            Value::String("material_conservation_unresolved".to_string()),
        );
        record.insert(
            "issues".to_string(),
            Value::Array(vec![Value::Object(issue)]),
        );
        return Ok(ExecuteOperationResult {
            ok: false,
            stock: None,
            record,
            evidence_id: None,
            job_unchanged: true,
        });
    }

    let out = artifacts.put(
        Some(out_shape),
        &format!("{}:stock", node.operation_id),
        &stock.representation,
        &stock.frame_id,
        Some(&node.operation_id),
        &stock.retained_component,
    )?;
    record.insert(
        "outgoing_sha256".to_string(),
        out.identity_sha256
            .as_ref()
            .map(|s| Value::String(s.clone()))
            .unwrap_or(Value::Null),
    );
    let mut discarded: Vec<StockRef> = Vec::with_capacity(result.discarded_shapes.len());
    for (i, s) in result.discarded_shapes.iter().enumerate() {
        discarded.push(artifacts.put(
            Some(s),
            &format!("{}:discarded:{i}", node.operation_id),
            &stock.representation,
            &stock.frame_id,
            Some(&node.operation_id),
            "separated_scrap",
        )?);
    }
    record.insert(
        "discarded_components".to_string(),
        Value::Array(
            discarded
                .iter()
                .map(serde_json::to_value)
                .collect::<Result<Vec<_>, _>>()?,
        ),
    );

    let oid = node.operation_id.clone();
    let eid = format!("{oid}:replay");
    let scope = format!("operation:{oid}");

    // Validate a detached candidate before publishing any graph/resource edits.
    let mut staged = job.clone();
    staged.stocks.push(out.clone());
    staged.stocks.extend(discarded.iter().cloned());
    let mut scope_obj = JsonMap::new();
    scope_obj.insert("node".to_string(), serde_json::to_value(node)?);
    scope_obj.insert("motion".to_string(), serde_json::to_value(stream)?);
    scope_obj.insert("incoming".to_string(), serde_json::to_value(&stock)?);
    scope_obj.insert("tools".to_string(), Value::Array(tool_vals));
    staged
        .bindings
        .insert(scope.clone(), identity(&Value::Object(scope_obj)));
    let record_digest = identity(&Value::Object(record.clone()));
    let record_key = format!("record:{eid}");
    staged
        .bindings
        .insert(record_key.clone(), record_digest.clone());
    let mut ev_bindings = IndexMap::new();
    for k in [
        "target",
        "policy",
        "verifier",
        scope.as_str(),
        record_key.as_str(),
    ] {
        let v = staged
            .bindings
            .get(k)
            .ok_or_else(|| ScError::KeyError(k.to_string()))?;
        ev_bindings.insert(k.to_string(), v.clone());
    }
    let evidence = VerificationEvidence {
        evidence_id: eid.clone(),
        kind: "cutting_replay".to_string(),
        scope: "operation".to_string(),
        scope_id: oid.clone(),
        status: "passed".to_string(),
        bindings: ev_bindings,
        requirement_ids: node.requirement_ids.clone(),
        operation_ids: vec![oid.clone()],
        source_path: format!("execution.records.{eid}"),
        source_record_sha256: record_digest,
        basis: "finite_cutter_chronological_replay".to_string(),
    };
    let mut committed = node.clone();
    committed.status = "committed".to_string();
    committed.stock_after_id = Some(out.stock_id.clone());
    committed.evidence_ids = vec![eid.clone()];
    staged.operations.push(committed.clone());
    staged.evidence.push(evidence.clone());
    staged.selected_sequence.push(oid.clone());

    let graph = validate_graph(&staged);
    if !graph.get("ok").and_then(Value::as_bool).unwrap_or(false) {
        let issues_val = graph.get("issues").cloned().unwrap_or(Value::Null);
        return Err(ScError::ValueError(format!(
            "common execution violated graph contract: {issues_val}"
        )));
    }

    for (k, v) in staged.bindings {
        job.bindings.insert(k, v);
    }
    job.stocks.push(out.clone());
    job.stocks.extend(discarded);
    job.operations.push(committed);
    job.evidence.push(evidence);
    job.selected_sequence.push(oid.clone());
    if let Some(res_mut) = job.resources.as_mut() {
        res_mut.motions.push(stream.clone());
        res_mut.operations.push(OperationResources {
            operation_id: oid,
            tool_ids: node.tool_refs.clone(),
            motion_stream_ids: vec![stream.stream_id.clone()],
            legacy_tool_refs: Vec::new(),
        });
        let res_digest = identity(&serde_json::to_value(&*res_mut)?);
        job.bindings.insert("resources".to_string(), res_digest);
    }
    Ok(ExecuteOperationResult {
        ok: true,
        stock: Some(out),
        record,
        evidence_id: Some(eid),
        job_unchanged: false,
    })
}
