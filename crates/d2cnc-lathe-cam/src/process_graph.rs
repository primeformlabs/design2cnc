//! Pure dependency and selected-stock-chain validation. Never schedules cuts.

use sc_py::{IndexMap, IndexSet, JsonMap, ScError, ScResult, Value};

use crate::cam_contracts::{ManufacturingJob, OperationNode, StockRef};

// py: lathe_cam/process_graph.py::topological_order @ 84e9a65939ae
pub fn topological_order(operations: &[OperationNode]) -> ScResult<Vec<String>> {
    let mut nodes: IndexMap<&str, &OperationNode> = IndexMap::new();
    for o in operations {
        nodes.insert(o.operation_id.as_str(), o);
    }
    if nodes.len() != operations.len() {
        return Err(ScError::ValueError("duplicate_operation_id".to_string()));
    }
    if operations.iter().any(|o| {
        o.prerequisites
            .iter()
            .any(|p| !nodes.contains_key(p.as_str()))
    }) {
        return Err(ScError::ValueError("unknown_prerequisite".to_string()));
    }
    let mut pending: Vec<&str> = nodes.keys().copied().collect();
    let mut ordered: Vec<String> = Vec::new();
    let mut done: IndexSet<&str> = IndexSet::new();
    while !pending.is_empty() {
        let ready: Vec<&str> = pending
            .iter()
            .copied()
            .filter(|key| {
                nodes[key]
                    .prerequisites
                    .iter()
                    .all(|p| done.contains(p.as_str()))
            })
            .collect();
        if ready.is_empty() {
            return Err(ScError::ValueError("dependency_cycle".to_string()));
        }
        for &k in &ready {
            ordered.push(k.to_string());
            done.insert(k);
        }
        pending.retain(|k| !done.contains(k));
    }
    Ok(ordered)
}

// py: lathe_cam/process_graph.py::validate_stock_lineage @ efe6b320c948
pub fn validate_stock_lineage(job: &ManufacturingJob) -> Vec<JsonMap<String, Value>> {
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    let stocks: IndexMap<&str, &StockRef> = job
        .stocks
        .iter()
        .map(|s| (s.stock_id.as_str(), s))
        .collect();
    let ops: IndexMap<&str, &OperationNode> = job
        .operations
        .iter()
        .map(|o| (o.operation_id.as_str(), o))
        .collect();
    let mut current: Option<&str> = None;
    let mut consumed: IndexMap<&str, &str> = IndexMap::new();
    for oid in &job.selected_sequence {
        let Some(&op) = ops.get(oid.as_str()) else {
            continue;
        };
        let incoming = op
            .stock_before_id
            .as_deref()
            .and_then(|id| stocks.get(id).copied());
        let outgoing = op
            .stock_after_id
            .as_deref()
            .and_then(|id| stocks.get(id).copied());
        let mut fail = |code: &str| {
            let mut m = JsonMap::new();
            m.insert("code".to_string(), Value::from(code));
            m.insert("operation_id".to_string(), Value::from(oid.as_str()));
            issues.push(m);
        };
        if op.status != "committed" {
            if let Some(out_s) = outgoing {
                if out_s.committed && out_s.producer_id.as_deref() == Some(oid.as_str()) {
                    fail("unverified_output_committed");
                }
            }
            continue;
        }
        let (Some(incoming), Some(outgoing)) = (incoming, outgoing) else {
            fail("committed_stock_reference_missing");
            continue;
        };
        if !incoming.committed || !outgoing.committed {
            fail("uncommitted_stock_consumed");
        }
        if incoming.frame_id != outgoing.frame_id {
            fail("unverified_stock_frame_conversion");
        }
        if let Some(prod_id) = incoming.producer_id.as_deref().filter(|s| !s.is_empty()) {
            if !op.prerequisites.iter().any(|p| p == prod_id) {
                fail("stock_producer_dependency_missing");
            }
            if ops.get(prod_id).map(|p| p.status.as_str()) != Some("committed") {
                fail("failed_candidate_stock_consumed");
            }
        }
        if outgoing.producer_id.as_deref() != Some(oid.as_str()) {
            fail("stock_producer_mismatch");
        }
        if let Some(cur) = current {
            if incoming.stock_id.as_str() != cur {
                fail("selected_stock_chain_discontinuous");
            }
        }
        if consumed.contains_key(incoming.stock_id.as_str()) {
            fail("selected_branches_share_incoming_stock");
        }
        consumed.insert(incoming.stock_id.as_str(), oid.as_str());
        current = Some(outgoing.stock_id.as_str());
    }
    issues
}

// py: lathe_cam/process_graph.py::validate_graph @ 1b7a4f97193f
pub fn validate_graph(job: &ManufacturingJob) -> JsonMap<String, Value> {
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    let mut issue = |code: &str, extra: &[(&str, &str)]| {
        let mut m = JsonMap::new();
        m.insert("code".to_string(), Value::from(code));
        for &(k, v) in extra {
            m.insert(k.to_string(), Value::from(v));
        }
        issues.push(m);
    };

    let op_ids: Vec<&str> = job
        .operations
        .iter()
        .map(|r| r.operation_id.as_str())
        .collect();
    if op_ids.len() != op_ids.iter().copied().collect::<IndexSet<_>>().len() {
        issue("duplicate_operation_id", &[]);
    }
    let req_ids: Vec<&str> = job
        .requirements
        .iter()
        .map(|r| r.requirement_id.as_str())
        .collect();
    if req_ids.len() != req_ids.iter().copied().collect::<IndexSet<_>>().len() {
        issue("duplicate_requirement_id", &[]);
    }
    let setup_ids: Vec<&str> = job.setups.iter().map(|r| r.setup_id.as_str()).collect();
    if setup_ids.len() != setup_ids.iter().copied().collect::<IndexSet<_>>().len() {
        issue("duplicate_setup_id", &[]);
    }
    let stock_ids: Vec<&str> = job.stocks.iter().map(|r| r.stock_id.as_str()).collect();
    if stock_ids.len() != stock_ids.iter().copied().collect::<IndexSet<_>>().len() {
        issue("duplicate_stock_id", &[]);
    }
    let ev_ids: Vec<&str> = job
        .evidence
        .iter()
        .map(|r| r.evidence_id.as_str())
        .collect();
    if ev_ids.len() != ev_ids.iter().copied().collect::<IndexSet<_>>().len() {
        issue("duplicate_evidence_id", &[]);
    }

    let ops: IndexMap<&str, &OperationNode> = job
        .operations
        .iter()
        .map(|o| (o.operation_id.as_str(), o))
        .collect();
    let requirements: IndexSet<&str> = job
        .requirements
        .iter()
        .map(|r| r.requirement_id.as_str())
        .collect();
    let setups: IndexSet<&str> = job.setups.iter().map(|s| s.setup_id.as_str()).collect();
    let stocks: IndexSet<&str> = job.stocks.iter().map(|s| s.stock_id.as_str()).collect();
    let evidence: IndexSet<&str> = job
        .evidence
        .iter()
        .map(|e| e.evidence_id.as_str())
        .collect();

    let sequence = &job.selected_sequence;
    if sequence.len() != sequence.iter().collect::<IndexSet<_>>().len() {
        issue("duplicate_selected_operation", &[]);
    }
    for oid in sequence {
        if !ops.contains_key(oid.as_str()) {
            issue("unknown_selected_operation", &[("operation_id", oid)]);
        }
    }
    for op in &job.operations {
        for value in &op.requirement_ids {
            if !requirements.contains(value.as_str()) {
                issue(
                    "unknown_requirement",
                    &[("operation_id", &op.operation_id), ("reference", value)],
                );
            }
        }
        for value in &op.setup_ids {
            if !setups.contains(value.as_str()) {
                issue(
                    "unknown_setup",
                    &[("operation_id", &op.operation_id), ("reference", value)],
                );
            }
        }
        for value in &op.evidence_ids {
            if !evidence.contains(value.as_str()) {
                issue(
                    "unknown_evidence",
                    &[("operation_id", &op.operation_id), ("reference", value)],
                );
            }
        }
        for stock in [&op.stock_before_id, &op.stock_after_id] {
            if let Some(st) = stock {
                if !stocks.contains(st.as_str()) {
                    issue(
                        "unknown_stock",
                        &[("operation_id", &op.operation_id), ("reference", st)],
                    );
                }
            }
        }
        if !matches!(
            op.status.as_str(),
            "candidate" | "not_evaluated" | "failed" | "committed"
        ) {
            issue(
                "invalid_operation_status",
                &[("operation_id", &op.operation_id)],
            );
        }
        if op.status == "committed"
            && (op.branch_id != "selected" || !sequence.iter().any(|s| s == &op.operation_id))
        {
            issue(
                "unselected_operation_committed",
                &[("operation_id", &op.operation_id)],
            );
        }
    }
    for stock in &job.stocks {
        if let Some(prod_id) = stock.producer_id.as_deref().filter(|s| !s.is_empty()) {
            if !ops.contains_key(prod_id) {
                issue("unknown_stock_producer", &[("stock_id", &stock.stock_id)]);
            } else if stock.committed && ops[prod_id].status != "committed" {
                issue(
                    "unverified_output_committed",
                    &[("stock_id", &stock.stock_id), ("operation_id", prod_id)],
                );
            }
        }
    }
    let order = match topological_order(&job.operations) {
        Ok(ord) => ord,
        Err(ScError::ValueError(msg)) => {
            issue(&msg, &[]);
            Vec::new()
        }
        Err(err) => {
            issue(err.message(), &[]);
            Vec::new()
        }
    };
    let mut seen: IndexSet<&str> = IndexSet::new();
    let mut blocked_by: IndexMap<&str, Vec<String>> = IndexMap::new();
    for oid in sequence {
        let Some(&op) = ops.get(oid.as_str()) else {
            continue;
        };
        for p in &op.prerequisites {
            if !seen.contains(p.as_str()) {
                issue(
                    "prerequisite_not_before_operation",
                    &[("operation_id", oid), ("reference", p)],
                );
            }
        }
        let blockers: Vec<String> = op
            .prerequisites
            .iter()
            .filter(|p| {
                !ops.contains_key(p.as_str())
                    || ops[p.as_str()].status != "committed"
                    || blocked_by.get(p.as_str()).is_some_and(|b| !b.is_empty())
            })
            .cloned()
            .collect();
        let has_blockers = !blockers.is_empty();
        blocked_by.insert(oid.as_str(), blockers);
        if has_blockers && op.status == "committed" {
            issue(
                "unverified_prerequisite_committed",
                &[("operation_id", oid)],
            );
        }
        seen.insert(oid.as_str());
    }
    issues.extend(validate_stock_lineage(job));

    let mut op_eval = JsonMap::new();
    for o in &job.operations {
        let blockers = blocked_by
            .get(o.operation_id.as_str())
            .cloned()
            .unwrap_or_default();
        let status = if !blockers.is_empty() {
            "not_evaluated"
        } else {
            o.status.as_str()
        };
        let mut entry = JsonMap::new();
        entry.insert("status".to_string(), Value::from(status));
        entry.insert(
            "blocked_by".to_string(),
            Value::Array(blockers.into_iter().map(Value::from).collect()),
        );
        op_eval.insert(o.operation_id.clone(), Value::Object(entry));
    }

    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::from(issues.is_empty()));
    out.insert(
        "issues".to_string(),
        Value::Array(issues.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "topological_order".to_string(),
        Value::Array(order.into_iter().map(Value::from).collect()),
    );
    out.insert("operation_evaluation".to_string(), Value::Object(op_eval));
    out
}
