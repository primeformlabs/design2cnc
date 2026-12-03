//! Scope-aware evidence accounting. Existing CAM gates remain the only release gates.
//! Ported 1:1 from `lathe_cam/verification_evidence.py`.

use std::collections::BTreeSet;

use sc_py::{py_json_dumps, py_sha256_hex, IndexMap, JsonMap, Value};

use crate::cam_contracts::{
    ManufacturingJob, OperationNode, VerificationEvidence, WorkRequirement,
};
use crate::process_graph::validate_graph;

// py: lathe_cam/verification_evidence.py::dependency_identity @ 8fa8ecba6974
pub fn dependency_identity(value: &Value) -> String {
    // Legacy rejection reports can contain NaN/Infinity from invalid inputs.
    // Hash their distinct tokens without coercing them into usable geometry.
    // Only the hex digest enters the JSON contract, never these tokens.
    let serialized = py_json_dumps(value, true, None, true);
    py_sha256_hex(serialized.as_bytes())
}

// py: lathe_cam/verification_evidence.py::validate_evidence_binding @ d604c1604aa8
pub fn validate_evidence_binding(
    evidence: &VerificationEvidence,
    bindings: &IndexMap<String, String>,
) -> JsonMap<String, Value> {
    let mut required: BTreeSet<String> = BTreeSet::new();
    required.insert("target".to_string());
    required.insert("policy".to_string());
    required.insert("verifier".to_string());
    required.insert(format!("{}:{}", evidence.scope, evidence.scope_id));
    required.insert(format!("record:{}", evidence.evidence_id));
    if evidence.kind == "nc_agreement" {
        required.insert(format!("nc:{}", evidence.evidence_id));
    }
    let missing: Vec<String> = required
        .iter()
        .filter(|k| !evidence.bindings.contains_key(k.as_str()))
        .cloned()
        .collect();
    let mut stale: Vec<String> = evidence
        .bindings
        .iter()
        .filter(|(key, value)| {
            value.is_empty()
                || bindings.get(key.as_str()).map(String::as_str) != Some(value.as_str())
        })
        .map(|(key, _)| key.clone())
        .collect();
    stale.sort();

    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    for k in missing {
        let mut row = JsonMap::new();
        row.insert(
            "code".to_string(),
            Value::String("evidence_binding_missing".to_string()),
        );
        row.insert("binding".to_string(), Value::String(k));
        issues.push(row);
    }
    for k in stale {
        let mut row = JsonMap::new();
        row.insert(
            "code".to_string(),
            Value::String("evidence_binding_stale".to_string()),
        );
        row.insert("binding".to_string(), Value::String(k));
        issues.push(row);
    }
    if !matches!(
        evidence.scope.as_str(),
        "operation" | "stage" | "whole_part"
    ) {
        let mut row = JsonMap::new();
        row.insert(
            "code".to_string(),
            Value::String("evidence_scope_invalid".to_string()),
        );
        issues.push(row);
    }
    if !matches!(
        evidence.status.as_str(),
        "passed" | "failed" | "unresolved" | "not_evaluated" | "timeout"
    ) {
        let mut row = JsonMap::new();
        row.insert(
            "code".to_string(),
            Value::String("evidence_status_invalid".to_string()),
        );
        issues.push(row);
    }
    if evidence.source_path.is_empty() || evidence.source_record_sha256.is_empty() {
        let mut row = JsonMap::new();
        row.insert(
            "code".to_string(),
            Value::String("evidence_source_missing".to_string()),
        );
        issues.push(row);
    }
    let record_key = format!("record:{}", evidence.evidence_id);
    if evidence.bindings.get(&record_key).map(String::as_str)
        != Some(evidence.source_record_sha256.as_str())
    {
        let mut row = JsonMap::new();
        row.insert(
            "code".to_string(),
            Value::String("evidence_source_identity_mismatch".to_string()),
        );
        issues.push(row);
    }

    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(issues.is_empty()));
    out.insert(
        "issues".to_string(),
        Value::Array(issues.into_iter().map(Value::Object).collect()),
    );
    out
}

// py: lathe_cam/verification_evidence.py::assess_completion @ 811ddc125bd3
pub fn assess_completion(job: &ManufacturingJob) -> JsonMap<String, Value> {
    let graph = validate_graph(job);
    let graph_issues: Vec<JsonMap<String, Value>> = graph
        .get("issues")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let mut issues: Vec<JsonMap<String, Value>> = graph_issues.clone();
    if job.bindings.get("target").map(String::as_str) != Some(job.target.source_sha256.as_str()) {
        let mut row = JsonMap::new();
        row.insert(
            "code".to_string(),
            Value::String("target_binding_stale".to_string()),
        );
        issues.push(row);
    }

    let mut valid: Vec<&VerificationEvidence> = Vec::new();
    let requirements: IndexMap<&str, &WorkRequirement> = job
        .requirements
        .iter()
        .map(|r| (r.requirement_id.as_str(), r))
        .collect();
    let operations: IndexMap<&str, &OperationNode> = job
        .operations
        .iter()
        .map(|o| (o.operation_id.as_str(), o))
        .collect();

    for evidence in &job.evidence {
        let check = validate_evidence_binding(evidence, &job.bindings);
        let mut check_ok = check.get("ok").and_then(Value::as_bool).unwrap_or(false);
        let mut check_issues: Vec<JsonMap<String, Value>> = check
            .get("issues")
            .and_then(Value::as_array)
            .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
            .unwrap_or_default();
        let refs_ok = evidence
            .requirement_ids
            .iter()
            .all(|rid| requirements.contains_key(rid.as_str()))
            && evidence
                .operation_ids
                .iter()
                .all(|oid| operations.contains_key(oid.as_str()));
        if !refs_ok {
            check_ok = false;
            let mut row = JsonMap::new();
            row.insert(
                "code".to_string(),
                Value::String("evidence_reference_missing".to_string()),
            );
            check_issues.push(row);
        }
        for mut row in check_issues {
            row.insert(
                "evidence_id".to_string(),
                Value::String(evidence.evidence_id.clone()),
            );
            issues.push(row);
        }
        if check_ok && evidence.status == "passed" {
            valid.push(evidence);
        }
    }

    let mut replay_supported: BTreeSet<&str> = BTreeSet::new();
    for op in &job.operations {
        let supported = valid.iter().any(|e| {
            op.evidence_ids.contains(&e.evidence_id)
                && e.kind == "cutting_replay"
                && e.operation_ids.contains(&op.operation_id)
                && ((e.scope == "operation" && e.scope_id == op.operation_id)
                    || (e.scope == "stage" && e.scope_id == op.stage_id))
        });
        if supported {
            replay_supported.insert(op.operation_id.as_str());
        } else if op.status == "committed" {
            let mut row = JsonMap::new();
            row.insert(
                "code".to_string(),
                Value::String("committed_operation_evidence_missing".to_string()),
            );
            row.insert(
                "operation_id".to_string(),
                Value::String(op.operation_id.clone()),
            );
            issues.push(row);
        }
    }

    let mut done: BTreeSet<&str> = BTreeSet::new();
    for evidence in &valid {
        // Replay/preparation/NC agreement alone never finishes final geometry.
        if evidence.kind != "finished_geometry" {
            continue;
        }
        for rid in &evidence.requirement_ids {
            let requirement = requirements[rid.as_str()];
            if requirement.recognition != "recognized" {
                continue;
            }
            if evidence.scope == "whole_part"
                || (evidence.scope == "operation" && requirement.scope == evidence.scope_id)
            {
                done.insert(rid.as_str());
            }
        }
    }
    // Invalid/stale evidence cannot close the final work ledger.
    if !issues.is_empty() {
        done.clear();
    }

    let mut remaining: Vec<JsonMap<String, Value>> = Vec::new();
    for r in &job.requirements {
        if r.required_for_complete_part && !done.contains(r.requirement_id.as_str()) {
            let mut row = JsonMap::new();
            row.insert(
                "requirement_id".to_string(),
                Value::String(r.requirement_id.clone()),
            );
            row.insert("kind".to_string(), Value::String(r.kind.clone()));
            row.insert(
                "capability".to_string(),
                Value::String(r.capability.clone()),
            );
            row.insert("scope".to_string(), Value::String(r.scope.clone()));
            row.insert(
                "source_face_ids".to_string(),
                Value::Array(r.source_face_ids.iter().copied().map(Value::from).collect()),
            );
            row.insert(
                "status".to_string(),
                Value::String(
                    if r.recognition != "recognized" {
                        "unresolved"
                    } else {
                        "remaining"
                    }
                    .to_string(),
                ),
            );
            row.insert("reason".to_string(), Value::String(r.reason.clone()));
            remaining.push(row);
        }
    }

    let whole_geometry = valid
        .iter()
        .any(|e| e.kind == "finished_geometry" && e.scope == "whole_part");
    let whole_nc = valid
        .iter()
        .any(|e| e.kind == "nc_agreement" && e.scope == "whole_part");
    let committed = !job.selected_sequence.is_empty()
        && job
            .selected_sequence
            .iter()
            .filter_map(|oid| operations.get(oid.as_str()))
            .all(|o| o.status == "committed");
    let complete = !job.target.source_sha256.is_empty()
        && job.target.body_count == 1
        && job.target.body_id.as_deref().is_some_and(|b| !b.is_empty())
        && !job.requirements.is_empty()
        && issues.is_empty()
        && remaining.is_empty()
        && whole_geometry
        && committed;

    let stage_names: BTreeSet<&str> = job.operations.iter().map(|o| o.stage_id.as_str()).collect();
    let mut stages = JsonMap::new();
    for stage in stage_names {
        let ops: Vec<&OperationNode> = job
            .operations
            .iter()
            .filter(|o| o.stage_id == stage)
            .collect();
        let ids: BTreeSet<&str> = ops.iter().map(|o| o.operation_id.as_str()).collect();
        let stage_errors: Vec<&JsonMap<String, Value>> = graph_issues
            .iter()
            .filter(|i| {
                let oid = i.get("operation_id").and_then(Value::as_str);
                match oid {
                    None | Some("") => true,
                    Some(id) => ids.contains(id),
                }
            })
            .collect();
        let replay_verified = stage_errors.is_empty()
            && job.bindings.get("target").map(String::as_str)
                == Some(job.target.source_sha256.as_str())
            && ops.iter().all(|o| {
                o.status == "committed" && replay_supported.contains(o.operation_id.as_str())
            });
        let mut stage_entry = JsonMap::new();
        stage_entry.insert("replay_verified".to_string(), Value::Bool(replay_verified));
        stages.insert(stage.to_string(), Value::Object(stage_entry));
    }

    let mut out = JsonMap::new();
    out.insert("graph".to_string(), Value::Object(graph));
    out.insert(
        "issues".to_string(),
        Value::Array(issues.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "remaining_work".to_string(),
        Value::Array(remaining.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "whole_part_geometry_verified".to_string(),
        Value::Bool(complete),
    );
    out.insert(
        "whole_part_teaching_nc_verified".to_string(),
        Value::Bool(complete && whole_nc),
    );
    out.insert(
        "manufacturing_conformity_verified".to_string(),
        Value::Bool(false),
    );
    out.insert("physical_machine_ready".to_string(), Value::Bool(false));
    out.insert("authorizes_output".to_string(), Value::Bool(false));
    out.insert(
        "scope".to_string(),
        Value::String(
            "Existing evidence accounting only; legacy release gates are unchanged.".to_string(),
        ),
    );
    out.insert("stages".to_string(), Value::Object(stages));
    out
}
