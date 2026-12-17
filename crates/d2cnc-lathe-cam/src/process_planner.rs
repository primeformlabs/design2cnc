//! Deterministic bounded candidate search using common job/tool/setup records.
//! Ported 1:1 from `lathe_cam/process_planner.py`.

use std::collections::BTreeSet;

use sc_py::{py_sorted_by_key, IndexMap, JsonMap, PyFloat, ScError, ScResult, Value};

use crate::cam_contracts::{ManufacturingJob, OperationNode, StockRef};
use crate::cam_resources::{finite, DeclaredValue, ToolContract};
use crate::material_regions::SectionModel;
use crate::process_graph::topological_order;
use crate::setup_planner::{evaluate_access, SetupCandidate};
use crate::tooling::{evaluate_tool_requirements, known};
use crate::turning_features::{drill_cylinder, require_drillable_hole};
use crate::turning_strategies::cutting_polygon;

const _EXTERNAL_OD: [&str; 4] = ["cylinder", "taper", "chamfer", "fillet"];

#[derive(Debug, Clone, PartialEq)]
pub struct Strategy {
    pub strategy_id: String,
    pub capabilities: Vec<String>,
    pub tool_requirements: JsonMap<String, Value>,
    pub requires: Vec<String>,
    pub provides: Vec<String>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Candidate {
    pub node: OperationNode,
    pub feature: JsonMap<String, Value>,
    pub tool: ToolContract,
    pub setup: SetupCandidate,
    pub strategy: Strategy,
    pub estimated_motion_cost: f64,
}

#[derive(Debug, Clone)]
pub struct GenerateCandidatesResult {
    pub candidates: Vec<Candidate>,
    pub rejected: Vec<JsonMap<String, Value>>,
}

#[derive(Debug, Clone)]
pub struct ScheduleEvalResult {
    pub ok: bool,
    pub stock: Option<StockRef>,
    pub incoming_sha256: Option<String>,
    pub evidence: Value,
    pub reason: Option<String>,
}

#[derive(Debug, Clone)]
pub struct ScheduleResult {
    pub ok: bool,
    pub reason: Option<String>,
    pub sequence: Vec<Candidate>,
    pub stock: Option<StockRef>,
    pub evidence: Vec<Value>,
    pub cost: Option<(i64, i64, f64, Vec<String>)>,
    pub complete_search: bool,
    pub visited: usize,
    pub rejected: Vec<JsonMap<String, Value>>,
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

fn val_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if !finite(v) {
        return None;
    }
    v.as_f64()
}

fn points_zr(feature: &JsonMap<String, Value>) -> Vec<(f64, f64)> {
    let Some(arr) = feature.get("points_zr").and_then(Value::as_array) else {
        return Vec::new();
    };
    let mut out = Vec::with_capacity(arr.len());
    for item in arr {
        if let Some(pair) = item.as_array() {
            if let (Some(z), Some(r)) = (
                pair.first().and_then(Value::as_f64),
                pair.get(1).and_then(Value::as_f64),
            ) {
                out.push((z, r));
            }
        }
    }
    out
}

fn source_edges_set(feature: &JsonMap<String, Value>) -> Vec<String> {
    feature
        .get("source_edges")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(Value::as_str)
                .map(String::from)
                .collect()
        })
        .unwrap_or_default()
}

fn feature_id_val(feature: &JsonMap<String, Value>) -> Value {
    feature.get("feature_id").cloned().unwrap_or(Value::Null)
}

fn feature_id_str(feature: &JsonMap<String, Value>) -> String {
    feature
        .get("feature_id")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_string()
}

fn blocker_code(code: &str) -> JsonMap<String, Value> {
    let mut m = JsonMap::new();
    m.insert("code".to_string(), Value::String(code.to_string()));
    m
}

fn blocker_feature(code: &str, feature_id: Value) -> JsonMap<String, Value> {
    let mut m = JsonMap::new();
    m.insert("code".to_string(), Value::String(code.to_string()));
    m.insert("feature_id".to_string(), feature_id);
    m
}

fn blocker_feature_kind(code: &str, feature_id: Value, kind: Value) -> JsonMap<String, Value> {
    let mut m = JsonMap::new();
    m.insert("code".to_string(), Value::String(code.to_string()));
    m.insert("feature_id".to_string(), feature_id);
    m.insert("kind".to_string(), kind);
    m
}

fn blocker_unresolved(feature: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    let mut m = JsonMap::new();
    m.insert(
        "code".to_string(),
        Value::String("profile_unresolved".to_string()),
    );
    m.insert("feature_id".to_string(), feature_id_val(feature));
    m.insert(
        "reason".to_string(),
        feature
            .get("unsupported_reason")
            .cloned()
            .unwrap_or(Value::Null),
    );
    m
}

fn parse_holder_points(holder: Option<&DeclaredValue>) -> Option<Vec<(f64, f64)>> {
    if !known(holder) {
        return None;
    }
    let arr = holder?.value.as_array()?;
    let mut pts = Vec::with_capacity(arr.len());
    for item in arr {
        let pair = item.as_array()?;
        if pair.len() < 2 {
            return None;
        }
        let z = pair[0].as_f64()?;
        let r = pair[1].as_f64()?;
        pts.push((z, r));
    }
    Some(pts)
}

// py: lathe_cam/process_planner.py::generate_candidates @ 92d80857d922
pub fn generate_candidates(
    job: &ManufacturingJob,
    features: &[JsonMap<String, Value>],
    setups: &[SetupCandidate],
    strategies: &[Strategy],
) -> GenerateCandidatesResult {
    let mut candidates: Vec<Candidate> = Vec::new();
    let mut rejected: Vec<JsonMap<String, Value>> = Vec::new();
    let Some(resources) = job.resources.as_ref() else {
        return GenerateCandidatesResult {
            candidates,
            rejected: vec![blocker_code("common_resources_required")],
        };
    };
    for feature in features {
        let rid = feature_id_str(feature);
        let cap = feature
            .get("capability")
            .and_then(Value::as_str)
            .unwrap_or("");
        for strategy in strategies {
            if !strategy.capabilities.iter().any(|c| c == cap) {
                continue;
            }
            for setup in setups {
                let access = evaluate_access(feature, setup);
                let sign_key = setup.approach_sign.to_string();
                let access_data = feature
                    .get("access")
                    .and_then(Value::as_object)
                    .and_then(|a| a.get(&sign_key))
                    .and_then(Value::as_object)
                    .cloned()
                    .unwrap_or_default();
                let mut requirements = strategy.tool_requirements.clone();
                if feature.get("side").and_then(Value::as_str) == Some("id") {
                    let entry_dia = if access_data.contains_key("entry_diameter_mm") {
                        access_data
                            .get("entry_diameter_mm")
                            .cloned()
                            .unwrap_or(Value::Null)
                    } else {
                        feature
                            .get("entry_diameter_mm")
                            .cloned()
                            .unwrap_or(Value::Null)
                    };
                    requirements.insert("entry_diameter_mm".to_string(), entry_dia);
                    requirements.insert(
                        "depth_mm".to_string(),
                        access_data
                            .get("required_depth_mm")
                            .cloned()
                            .unwrap_or(Value::Null),
                    );
                }
                if let Some(w) = feature.get("width_mm").filter(|v| !v.is_null()) {
                    requirements.insert("groove_width_mm".to_string(), w.clone());
                }
                for tool in &resources.tools {
                    let check = evaluate_tool_requirements(tool, &requirements);
                    let access_ok = val_is_truthy(access.get("ok"));
                    let check_ok = val_is_truthy(check.get("ok"));
                    if !access_ok || !check_ok {
                        let mut combined_issues: Vec<Value> = Vec::new();
                        if let Some(ai) = access.get("issues").and_then(Value::as_array) {
                            combined_issues.extend(ai.iter().cloned());
                        }
                        if let Some(ci) = check.get("issues").and_then(Value::as_array) {
                            combined_issues.extend(ci.iter().cloned());
                        }
                        let mut rej = JsonMap::new();
                        rej.insert("requirement_id".to_string(), Value::String(rid.clone()));
                        rej.insert("tool_id".to_string(), Value::String(tool.tool_id.clone()));
                        rej.insert(
                            "setup_id".to_string(),
                            Value::String(setup.setup.setup_id.clone()),
                        );
                        rej.insert("issues".to_string(), Value::Array(combined_issues));
                        rejected.push(rej);
                        continue;
                    }
                    let oid = format!(
                        "{rid}:{}:{}:{}",
                        strategy.strategy_id, setup.setup.setup_id, tool.tool_id
                    );
                    let node = OperationNode {
                        operation_id: oid,
                        strategy_id: strategy.strategy_id.clone(),
                        stage_id: "general_turning".to_string(),
                        requirement_ids: vec![rid.clone()],
                        prerequisites: Vec::new(),
                        setup_ids: vec![setup.setup.setup_id.clone()],
                        tool_refs: vec![tool.tool_id.clone()],
                        stock_before_id: None,
                        stock_after_id: None,
                        status: "candidate".to_string(),
                        branch_id: "selected".to_string(),
                        evidence_ids: Vec::new(),
                        source_path: "process_planner.generate_candidates".to_string(),
                    };
                    candidates.push(Candidate {
                        node,
                        feature: feature.clone(),
                        tool: tool.clone(),
                        setup: setup.clone(),
                        strategy: strategy.clone(),
                        estimated_motion_cost: 0.0,
                    });
                }
            }
        }
    }
    GenerateCandidatesResult {
        candidates,
        rejected,
    }
}

// py: lathe_cam/process_planner.py::build_dependencies @ 5cd41de7d23d
pub fn build_dependencies(
    nodes: &[OperationNode],
    explicit_edges: &[(String, String)],
) -> ScResult<Vec<OperationNode>> {
    let mut by_id: IndexMap<&str, &OperationNode> = IndexMap::new();
    for node in nodes {
        by_id.insert(node.operation_id.as_str(), node);
    }
    if by_id.len() != nodes.len() {
        return Err(ScError::ValueError("duplicate_operation_id".to_string()));
    }
    let mut deps: IndexMap<&str, BTreeSet<String>> = IndexMap::new();
    for (&key, &node) in &by_id {
        deps.insert(key, node.prerequisites.iter().cloned().collect());
    }
    for (before, after) in explicit_edges {
        if !by_id.contains_key(before.as_str()) || !by_id.contains_key(after.as_str()) {
            return Err(ScError::ValueError("unknown_prerequisite".to_string()));
        }
        deps.get_mut(after.as_str()).unwrap().insert(before.clone());
    }
    let result: Vec<OperationNode> = nodes
        .iter()
        .map(|n| {
            let mut copy = n.clone();
            copy.prerequisites = deps[n.operation_id.as_str()].iter().cloned().collect();
            copy
        })
        .collect();
    topological_order(&result)?;
    Ok(result)
}

// py: lathe_cam/process_planner.py::select_schedule @ bbed535130e0
pub fn select_schedule(
    candidates: &[Candidate],
    required_ids: &[String],
    initial_stock: &StockRef,
    mut evaluate: impl FnMut(&Candidate, &StockRef, Option<&Candidate>) -> ScheduleEvalResult,
    initial_facts: &[String],
    max_states: usize,
) -> ScResult<ScheduleResult> {
    if !initial_stock.committed {
        return Err(ScError::ValueError(
            "committed initial StockRef required".to_string(),
        ));
    }
    let required: BTreeSet<String> = required_ids.iter().cloned().collect();
    if required.is_empty() {
        return Ok(ScheduleResult {
            ok: false,
            reason: Some("no_requirements".to_string()),
            sequence: Vec::new(),
            stock: None,
            evidence: Vec::new(),
            cost: None,
            complete_search: true,
            visited: 0,
            rejected: Vec::new(),
        });
    }
    if max_states < 1 {
        return Err(ScError::ValueError(
            "positive search budget required".to_string(),
        ));
    }
    let sorted_candidates = py_sorted_by_key(
        candidates.iter().cloned(),
        |c| c.node.operation_id.clone(),
        false,
    );
    type CostKey = (i64, i64, PyFloat, Vec<String>);
    type State = (
        Vec<Candidate>,
        BTreeSet<String>,
        BTreeSet<String>,
        StockRef,
        Vec<Value>,
        CostKey,
    );
    let mut queue: Vec<State> = vec![(
        Vec::new(),
        BTreeSet::new(),
        initial_facts.iter().cloned().collect(),
        initial_stock.clone(),
        Vec::new(),
        (0, 0, PyFloat(0.0), Vec::new()),
    )];
    let mut solutions: Vec<(Vec<Candidate>, StockRef, Vec<Value>, CostKey)> = Vec::new();
    let mut visited: usize = 0;
    let mut rejected: Vec<JsonMap<String, Value>> = Vec::new();

    while !queue.is_empty() && visited < max_states {
        queue.sort_by(|a, b| b.5.cmp(&a.5));
        let (seq, done, facts, stock, evidence, cost) = queue.pop().unwrap();
        visited += 1;
        if required.is_subset(&done) {
            solutions.push((seq, stock, evidence, cost));
            continue;
        }
        let selected_ids: BTreeSet<String> =
            seq.iter().map(|c| c.node.operation_id.clone()).collect();
        for c in &sorted_candidates {
            let ids: BTreeSet<String> = c.node.requirement_ids.iter().cloned().collect();
            if ids.is_empty() || ids.is_subset(&done) || !ids.is_subset(&required) {
                continue;
            }
            let req_facts: BTreeSet<String> = c.strategy.requires.iter().cloned().collect();
            let prereqs: BTreeSet<String> = c.node.prerequisites.iter().cloned().collect();
            if !req_facts.is_subset(&facts) || !prereqs.is_subset(&selected_ids) {
                continue;
            }
            if !c.estimated_motion_cost.is_finite() || c.estimated_motion_cost < 0.0 {
                return Err(ScError::ValueError("invalid motion cost".to_string()));
            }
            let result = evaluate(c, &stock, seq.last());
            let out_opt = result.stock.as_ref();
            let valid_out = result.ok
                && out_opt.is_some_and(|out| {
                    out.committed
                        && out.producer_id.as_deref() == Some(c.node.operation_id.as_str())
                        && out.frame_id == stock.frame_id
                        && out
                            .identity_sha256
                            .as_deref()
                            .is_some_and(|s| !s.is_empty())
                        && result.incoming_sha256 == stock.identity_sha256
                });
            if !valid_out {
                let mut rej = JsonMap::new();
                rej.insert(
                    "operation_id".to_string(),
                    Value::String(c.node.operation_id.clone()),
                );
                rej.insert(
                    "reason".to_string(),
                    Value::String(
                        result
                            .reason
                            .unwrap_or_else(|| "candidate_stock_not_verified".to_string()),
                    ),
                );
                rejected.push(rej);
                continue;
            }
            let out = result.stock.unwrap();
            let previous = seq.last();
            let setup_change =
                i64::from(previous.is_none_or(|p| p.node.setup_ids != c.node.setup_ids));
            let tool_change =
                i64::from(previous.is_none_or(|p| p.node.tool_refs != c.node.tool_refs));
            let mut next_ops = cost.3.clone();
            next_ops.push(c.node.operation_id.clone());
            let next_cost: CostKey = (
                cost.0 + setup_change,
                cost.1 + tool_change,
                PyFloat(cost.2 .0 + c.estimated_motion_cost),
                next_ops,
            );
            let mut new_prereqs: BTreeSet<String> = c.node.prerequisites.iter().cloned().collect();
            if let Some(pid) = stock.producer_id.as_ref().filter(|s| !s.is_empty()) {
                new_prereqs.insert(pid.clone());
            }
            let mut linked_node = c.node.clone();
            linked_node.stock_before_id = Some(stock.stock_id.clone());
            linked_node.stock_after_id = Some(out.stock_id.clone());
            linked_node.prerequisites = new_prereqs.into_iter().collect();
            linked_node.status = "committed".to_string();
            let mut linked = c.clone();
            linked.node = linked_node;

            let mut next_seq = seq.clone();
            next_seq.push(linked);
            let mut next_done = done.clone();
            next_done.extend(ids);
            let mut next_facts = facts.clone();
            next_facts.extend(c.strategy.provides.iter().cloned());
            let mut next_ev = evidence.clone();
            next_ev.push(result.evidence);
            queue.push((next_seq, next_done, next_facts, out, next_ev, next_cost));
        }
    }

    if solutions.is_empty() {
        let reason = if !queue.is_empty() {
            "search_budget_exhausted"
        } else {
            "no_feasible_plan_among_supported_strategies"
        };
        return Ok(ScheduleResult {
            ok: false,
            reason: Some(reason.to_string()),
            sequence: Vec::new(),
            stock: None,
            evidence: Vec::new(),
            cost: None,
            complete_search: queue.is_empty(),
            visited,
            rejected,
        });
    }

    let mut best_idx = 0usize;
    for i in 1..solutions.len() {
        if solutions[i].3 < solutions[best_idx].3 {
            best_idx = i;
        }
    }
    let (seq, stock, evidence, cost) = solutions.swap_remove(best_idx);
    Ok(ScheduleResult {
        ok: true,
        reason: None,
        sequence: seq,
        stock: Some(stock),
        evidence,
        cost: Some((cost.0, cost.1, cost.2 .0, cost.3)),
        complete_search: queue.is_empty(),
        visited,
        rejected,
    })
}

// py: lathe_cam/process_planner.py::_stock_envelope @ 95212fc2af6d
pub fn _stock_envelope(stock: Option<&JsonMap<String, Value>>) -> Option<JsonMap<String, Value>> {
    let stock = stock?;
    let kind = stock.get("kind").and_then(Value::as_str)?;
    let radius = if matches!(kind, "cylinder" | "hex_bar" | "brep") {
        val_f64(stock.get("radius_mm"))
    } else if kind == "axisymmetric_blank" {
        val_f64(stock.get("outer_radius_mm"))
    } else {
        None
    }?;
    let z0 = val_f64(stock.get("z_min_mm"))?;
    let z1 = val_f64(stock.get("z_max_mm"))?;
    if z0 >= z1 || radius <= 0.0 {
        return None;
    }
    if kind == "hex_bar" {
        let across = val_f64(stock.get("across_flats_mm"))?;
        if across <= 0.0 || (radius - across / 3.0_f64.sqrt()).abs() > 1e-6 {
            return None;
        }
    }
    let mut out = JsonMap::new();
    out.insert("z_min".to_string(), Value::from(z0));
    out.insert("z_max".to_string(), Value::from(z1));
    out.insert("radius".to_string(), Value::from(radius));
    Some(out)
}

// py: lathe_cam/process_planner.py::_cutting_assignment @ 01a7e49bdff9
pub fn _cutting_assignment(
    assignment: Option<&JsonMap<String, Value>>,
) -> Option<JsonMap<String, Value>> {
    let assignment = assignment?;
    let cutting = assignment
        .get("cutting")
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();
    let feed = val_f64(cutting.get("feed"))?;
    let rpm = val_f64(cutting.get("rpm"))?;
    let step = val_f64(cutting.get("radial_step_mm"))?;
    let radial = val_f64(assignment.get("radial_clearance_mm"))?;
    let axial = val_f64(assignment.get("axial_clearance_mm"))?;
    if !val_is_truthy(assignment.get("tool_id"))
        || assignment.get("tool_code").is_none_or(Value::is_null)
        || !val_is_truthy(assignment.get("setup_id"))
        || ![feed, rpm, step, radial, axial].iter().all(|&v| v > 0.0)
    {
        return None;
    }
    let mut out = JsonMap::new();
    out.insert("tool_id".to_string(), assignment["tool_id"].clone());
    out.insert("tool_code".to_string(), assignment["tool_code"].clone());
    out.insert("setup_id".to_string(), assignment["setup_id"].clone());
    out.insert("radial_clearance_mm".to_string(), Value::from(radial));
    out.insert("axial_clearance_mm".to_string(), Value::from(axial));
    out.insert("feed".to_string(), Value::from(feed));
    out.insert("rpm".to_string(), Value::from(rpm));
    out.insert("radial_step_mm".to_string(), Value::from(step));
    Some(out)
}

// py: lathe_cam/process_planner.py::_wall_approach_z @ cfe4cb53db6a
pub fn _wall_approach_z(
    feature: &JsonMap<String, Value>,
    envelope: &JsonMap<String, Value>,
) -> Option<f64> {
    let pts = points_zr(feature);
    let start = pts.first()?;
    let end = pts.last()?;
    let dr = end.1 - start.1;
    if dr.abs() <= 1e-9 {
        return None;
    }
    if dr > 0.0 {
        envelope.get("z_max").and_then(Value::as_f64)
    } else {
        envelope.get("z_min").and_then(Value::as_f64)
    }
}

// py: lathe_cam/process_planner.py::plan_external_turning_operations @ d5d942b7ce79
pub fn plan_external_turning_operations(
    features: &[JsonMap<String, Value>],
    stock: Option<&JsonMap<String, Value>>,
    assignment: Option<&JsonMap<String, Value>>,
) -> JsonMap<String, Value> {
    let mut blockers: Vec<JsonMap<String, Value>> = Vec::new();
    let envelope = _stock_envelope(stock);
    let spec = _cutting_assignment(assignment);
    if envelope.is_none() {
        blockers.push(blocker_code("stock_envelope_incomplete"));
    }
    if spec.is_none() {
        blockers.push(blocker_code("turning_assignment_incomplete"));
    }
    let mut walls: Vec<&JsonMap<String, Value>> = Vec::new();
    let mut directed: Vec<&JsonMap<String, Value>> = Vec::new();
    for feature in features {
        let kind = feature.get("kind").and_then(Value::as_str);
        let side = feature.get("side").and_then(Value::as_str);
        let fid = feature_id_val(feature);
        if feature.get("recognition").and_then(Value::as_str) != Some("recognized") {
            blockers.push(blocker_unresolved(feature));
            continue;
        }
        if kind == Some("groove") {
            blockers.push(blocker_feature("groove_outside_external_plan", fid));
        } else if kind == Some("bore") {
            blockers.push(blocker_feature("bore_outside_external_plan", fid));
        } else if kind == Some("screw_evidence") {
            blockers.push(blocker_feature("screw_outside_external_plan", fid));
        } else if side == Some("id") {
            blockers.push(blocker_feature(
                "internal_profile_outside_external_plan",
                fid,
            ));
        } else if side == Some("radial_wall") && kind == Some("shoulder") {
            walls.push(feature);
        } else if side == Some("od") && kind.is_some_and(|k| _EXTERNAL_OD.contains(&k)) {
            directed.push(feature);
        } else {
            blockers.push(blocker_feature_kind(
                "feature_outside_external_turning_plan",
                fid,
                feature.get("kind").cloned().unwrap_or(Value::Null),
            ));
        }
    }
    let (Some(envelope), Some(spec)) = (envelope, spec) else {
        return _blocked(blockers);
    };
    if !blockers.is_empty() {
        return _blocked(blockers);
    }
    if walls.is_empty() && directed.is_empty() {
        return _blocked(vec![blocker_code("no_external_profile")]);
    }

    let env_radius = envelope["radius"].as_f64().unwrap();
    let env_z_max = envelope["z_max"].as_f64().unwrap();
    let brep = stock.and_then(|s| s.get("kind")).and_then(Value::as_str) == Some("brep");
    let allow_as_supplied_od = stock
        .and_then(|s| s.get("allow_as_supplied_od"))
        .and_then(Value::as_bool)
        .unwrap_or(false);
    let mut to_turn_directed: Vec<&JsonMap<String, Value>> = Vec::new();
    let mut as_supplied_ids: Vec<Value> = Vec::new();
    for feature in directed {
        let radii: Vec<f64> = points_zr(feature).into_iter().map(|p| p.1).collect();
        let min_r = radii.iter().copied().fold(f64::INFINITY, f64::min);
        let max_r = radii.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        if allow_as_supplied_od && max_r <= env_radius + 1e-6 && min_r >= env_radius - 1e-6 {
            as_supplied_ids.push(feature_id_val(feature));
            continue;
        }
        let outside = if brep || allow_as_supplied_od {
            min_r >= env_radius - 1e-9 || max_r > env_radius + 1e-6
        } else {
            max_r >= env_radius - 1e-9
        };
        if outside {
            blockers.push(blocker_feature(
                "od_stock_does_not_contain_profile",
                feature_id_val(feature),
            ));
        } else {
            to_turn_directed.push(feature);
        }
    }
    let directed = to_turn_directed;

    let mut ends: Vec<f64> = Vec::new();
    if !walls.is_empty() {
        let min_z = walls
            .iter()
            .map(|f| points_zr(f)[0].0)
            .fold(f64::INFINITY, f64::min);
        let max_z = walls
            .iter()
            .map(|f| points_zr(f)[0].0)
            .fold(f64::NEG_INFINITY, f64::max);
        ends.push(min_z);
        if max_z != min_z {
            ends.push(max_z);
        }
    }
    let mut faces: Vec<&JsonMap<String, Value>> = Vec::new();
    let mut shoulders: Vec<&JsonMap<String, Value>> = Vec::new();
    for &feature in &walls {
        let z = points_zr(feature)[0].0;
        if ends.iter().any(|&end| (z - end).abs() <= 1e-8) {
            faces.push(feature);
        } else {
            shoulders.push(feature);
        }
    }
    let shoulders = py_sorted_by_key(shoulders, |f| PyFloat(-points_zr(f)[0].0), false);
    let directed = py_sorted_by_key(
        directed,
        |f| {
            let max_z = points_zr(f)
                .into_iter()
                .map(|p| p.0)
                .fold(f64::NEG_INFINITY, f64::max);
            PyFloat(-max_z)
        },
        false,
    );

    let mut ordered: Vec<&JsonMap<String, Value>> = Vec::new();
    ordered.extend(shoulders);
    ordered.extend(faces);
    ordered.extend(directed);

    let clearance = env_radius + spec["radial_clearance_mm"].as_f64().unwrap();
    let initial = vec![
        Value::from(env_z_max + spec["axial_clearance_mm"].as_f64().unwrap()),
        Value::from(clearance),
    ];
    let mut cutting = JsonMap::new();
    cutting.insert("feed".to_string(), spec["feed"].clone());
    cutting.insert("rpm".to_string(), spec["rpm"].clone());
    cutting.insert("radial_step_mm".to_string(), spec["radial_step_mm"].clone());

    let mut operations: Vec<JsonMap<String, Value>> = Vec::new();
    for feature in ordered {
        let mut task = JsonMap::new();
        task.insert("feature_id".to_string(), feature_id_val(feature));
        task.insert("strategy".to_string(), Value::String("profile".to_string()));
        task.insert("tool_id".to_string(), spec["tool_id"].clone());
        task.insert("tool_code".to_string(), spec["tool_code"].clone());
        task.insert("setup_id".to_string(), spec["setup_id"].clone());
        task.insert(
            "initial_position_zr".to_string(),
            Value::Array(initial.clone()),
        );
        task.insert("clearance_radius_mm".to_string(), Value::from(clearance));
        task.insert("cutting".to_string(), Value::Object(cutting.clone()));
        if feature.get("side").and_then(Value::as_str) == Some("radial_wall") {
            let approach = _wall_approach_z(feature, &envelope);
            let boundary = points_zr(feature)[0].0;
            let unresolved = match approach {
                None => true,
                Some(app) => {
                    let sign = if app == env_z_max { 1.0 } else { -1.0 };
                    (app - boundary) * sign < -1e-8
                }
            };
            if unresolved {
                blockers.push(blocker_feature(
                    "radial_wall_stock_side_unresolved",
                    feature_id_val(feature),
                ));
                continue;
            }
            task.insert("start_axial_mm".to_string(), Value::from(approach.unwrap()));
        } else {
            task.insert("start_radius_mm".to_string(), Value::from(env_radius));
        }
        operations.push(task);
    }
    if !blockers.is_empty() {
        return _blocked(blockers);
    }
    let mut planned_ids: Vec<Value> = operations.iter().map(|t| t["feature_id"].clone()).collect();
    planned_ids.extend(as_supplied_ids);
    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(true));
    out.insert(
        "operations".to_string(),
        Value::Array(operations.into_iter().map(Value::Object).collect()),
    );
    out.insert("planned_feature_ids".to_string(), Value::Array(planned_ids));
    out.insert("blockers".to_string(), Value::Array(Vec::new()));
    out
}

// py: lathe_cam/process_planner.py::_blocked @ e2efc4715694
pub fn _blocked(blockers: Vec<JsonMap<String, Value>>) -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(false));
    out.insert("operations".to_string(), Value::Array(Vec::new()));
    out.insert("planned_feature_ids".to_string(), Value::Array(Vec::new()));
    out.insert(
        "blockers".to_string(),
        Value::Array(blockers.into_iter().map(Value::Object).collect()),
    );
    out
}

// py: lathe_cam/process_planner.py::_inner_radius @ e24327502336
pub fn _inner_radius(stock: Option<&JsonMap<String, Value>>) -> Option<f64> {
    let stock = stock?;
    if stock.get("kind").and_then(Value::as_str) != Some("axisymmetric_blank") {
        return None;
    }
    let radius = val_f64(stock.get("inner_radius_mm"))?;
    if radius < 0.0 {
        return None;
    }
    Some(radius)
}

// py: lathe_cam/process_planner.py::_boring_assignment @ b32f25286333
pub fn _boring_assignment(
    assignment: Option<&JsonMap<String, Value>>,
) -> Option<JsonMap<String, Value>> {
    let mut spec = _cutting_assignment(assignment)?;
    let assignment = assignment?;
    let allowance = assignment
        .get("cutting")
        .and_then(Value::as_object)
        .and_then(|c| val_f64(c.get("finish_allowance_mm")))?;
    if allowance <= 0.0 {
        return None;
    }
    spec.insert("finish_allowance_mm".to_string(), Value::from(allowance));
    Some(spec)
}

// py: lathe_cam/process_planner.py::_drilling_assignment @ 26b7be344445
pub fn _drilling_assignment(
    assignment: Option<&JsonMap<String, Value>>,
) -> Option<JsonMap<String, Value>> {
    let assignment = assignment?;
    let cutting = assignment
        .get("cutting")
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();
    let feed = val_f64(cutting.get("feed"))?;
    let rpm = val_f64(cutting.get("rpm"))?;
    let peck = val_f64(cutting.get("peck_mm"))?;
    let clearance = val_f64(assignment.get("clearance_mm"))?;
    let angle = val_f64(assignment.get("point_angle_deg"))?;
    let approach = assignment
        .get("approach_sign")
        .filter(|v| !v.is_boolean())
        .and_then(Value::as_i64)?;
    if !val_is_truthy(assignment.get("tool_id"))
        || assignment.get("tool_code").is_none_or(Value::is_null)
        || !val_is_truthy(assignment.get("setup_id"))
        || !matches!(approach, -1 | 1)
        || ![feed, rpm, peck, clearance, angle].iter().all(|&v| v > 0.0)
        || angle >= 180.0
    {
        return None;
    }
    let mut out = JsonMap::new();
    out.insert("tool_id".to_string(), assignment["tool_id"].clone());
    out.insert("tool_code".to_string(), assignment["tool_code"].clone());
    out.insert("setup_id".to_string(), assignment["setup_id"].clone());
    out.insert("approach_sign".to_string(), Value::from(approach));
    out.insert("clearance_mm".to_string(), Value::from(clearance));
    out.insert("point_angle_deg".to_string(), Value::from(angle));
    out.insert("feed".to_string(), Value::from(feed));
    out.insert("rpm".to_string(), Value::from(rpm));
    out.insert("peck_mm".to_string(), Value::from(peck));
    Some(out)
}

// py: lathe_cam/process_planner.py::_straight_radius @ 1efe8b76df96
pub fn _straight_radius(feature: &JsonMap<String, Value>) -> Option<f64> {
    let points = points_zr(feature);
    if points.len() < 2 {
        return None;
    }
    let radius = points[0].1;
    if points.iter().any(|p| (p.1 - radius).abs() > 1e-8) {
        return None;
    }
    Some(radius)
}

// py: lathe_cam/process_planner.py::plan_internal_turning_operations @ 62d9c27bb6fa
pub fn plan_internal_turning_operations(
    features: &[JsonMap<String, Value>],
    stock: Option<&JsonMap<String, Value>>,
    assignment: Option<&JsonMap<String, Value>>,
    model: Option<&SectionModel>,
) -> JsonMap<String, Value> {
    let strategy = assignment
        .and_then(|a| a.get("strategy"))
        .and_then(Value::as_str);
    if strategy == Some("boring") {
        return _plan_boring_operations(features, stock, assignment);
    }
    if strategy == Some("drilling") {
        return _plan_drilling_operations(features, stock, assignment, model);
    }
    _blocked(vec![blocker_code("internal_strategy_unqualified")])
}

// py: lathe_cam/process_planner.py::_plan_boring_operations @ 689231d15ddd
pub fn _plan_boring_operations(
    features: &[JsonMap<String, Value>],
    stock: Option<&JsonMap<String, Value>>,
    assignment: Option<&JsonMap<String, Value>>,
) -> JsonMap<String, Value> {
    let mut blockers: Vec<JsonMap<String, Value>> = Vec::new();
    let envelope = _stock_envelope(stock);
    let pilot = _inner_radius(stock);
    let spec = _boring_assignment(assignment);
    if envelope.is_none() {
        blockers.push(blocker_code("stock_envelope_incomplete"));
    }
    if pilot.is_none_or(|p| p <= 0.0) {
        blockers.push(blocker_code("boring_pilot_unknown"));
    }
    if spec.is_none() {
        blockers.push(blocker_code("turning_assignment_incomplete"));
    }
    let mut cylinders: Vec<&JsonMap<String, Value>> = Vec::new();
    let mut bore_radii: Vec<f64> = Vec::new();
    for feature in features {
        let kind = feature.get("kind").and_then(Value::as_str);
        let side = feature.get("side").and_then(Value::as_str);
        let fid = feature_id_val(feature);
        if feature.get("recognition").and_then(Value::as_str) != Some("recognized") {
            blockers.push(blocker_unresolved(feature));
            continue;
        }
        if kind == Some("groove") {
            blockers.push(blocker_feature("groove_outside_boring_plan", fid));
        } else if kind == Some("screw_evidence") {
            blockers.push(blocker_feature("screw_outside_boring_plan", fid));
        } else if side == Some("id") && kind == Some("cylinder") {
            if let Some(radius) = _straight_radius(feature) {
                cylinders.push(feature);
                bore_radii.push(radius);
            } else {
                blockers.push(blocker_feature("boring_requires_straight_cylinder", fid));
            }
        } else if kind == Some("bore") {
            let segments = feature
                .get("segments")
                .and_then(Value::as_array)
                .filter(|a| !a.is_empty());
            let non_straight = if let Some(segs) = segments {
                segs.iter().any(|ev| {
                    let Some(e) = ev.as_object() else {
                        return true;
                    };
                    if e.get("kind").and_then(Value::as_str) != Some("line") {
                        return true;
                    }
                    let pts = points_zr(e);
                    match (pts.first(), pts.last()) {
                        (Some(a), Some(b)) => (a.1 - b.1).abs() > 1e-8,
                        _ => true,
                    }
                })
            } else {
                let dmax = val_f64(feature.get("diameter_max_mm")).unwrap_or(0.0);
                let dmin = val_f64(feature.get("diameter_min_mm")).unwrap_or(0.0);
                (dmax - dmin).abs() > 1e-8
            };
            if non_straight {
                blockers.push(blocker_feature("boring_requires_straight_cylinder", fid));
            }
        } else if side == Some("id") {
            blockers.push(blocker_feature_kind(
                "internal_profile_outside_boring_plan",
                fid,
                feature.get("kind").cloned().unwrap_or(Value::Null),
            ));
        } else if side == Some("od") && kind.is_some_and(|k| _EXTERNAL_OD.contains(&k)) {
            continue;
        } else if side == Some("radial_wall") && kind == Some("shoulder") {
            continue;
        } else {
            blockers.push(blocker_feature_kind(
                "feature_outside_boring_plan",
                fid,
                feature.get("kind").cloned().unwrap_or(Value::Null),
            ));
        }
    }
    let (Some(envelope), Some(pilot), Some(spec)) = (envelope, pilot, spec) else {
        return _blocked(blockers);
    };
    if !blockers.is_empty() {
        return _blocked(blockers);
    }
    if cylinders.is_empty() {
        return _blocked(vec![blocker_code("no_internal_bore")]);
    }
    let allowance = spec["finish_allowance_mm"].as_f64().unwrap();
    for (&feature, &radius) in cylinders.iter().zip(bore_radii.iter()) {
        if radius - allowance <= pilot + 1e-9 {
            blockers.push(blocker_feature(
                "finish_allowance_leaves_no_boring_stock",
                feature_id_val(feature),
            ));
        }
    }
    for feature in features {
        if feature.get("kind").and_then(Value::as_str) != Some("bore")
            || feature.get("recognition").and_then(Value::as_str) != Some("recognized")
        {
            continue;
        }
        let diameters: Vec<f64> = if let Some(segs) = feature
            .get("segments")
            .and_then(Value::as_array)
            .filter(|a| !a.is_empty())
        {
            segs.iter()
                .filter_map(Value::as_object)
                .map(|e| 2.0 * points_zr(e)[0].1)
                .collect()
        } else {
            vec![val_f64(feature.get("diameter_min_mm")).unwrap_or(f64::NAN)]
        };
        if diameters.iter().any(|&diameter| {
            !bore_radii
                .iter()
                .any(|&radius| (2.0 * radius - diameter).abs() <= 1e-6)
        }) {
            blockers.push(blocker_feature(
                "bore_not_represented_by_cylinder",
                feature_id_val(feature),
            ));
        }
    }
    blockers.extend(_outside_already_finished(
        features,
        &envelope,
        &bore_radii,
        pilot,
    ));
    if !blockers.is_empty() {
        return _blocked(blockers);
    }
    let clearance = pilot - spec["radial_clearance_mm"].as_f64().unwrap();
    if clearance <= 0.0 {
        return _blocked(vec![blocker_code("boring_clearance_not_inside_pilot")]);
    }
    let initial = vec![
        Value::from(
            envelope["z_max"].as_f64().unwrap() + spec["axial_clearance_mm"].as_f64().unwrap(),
        ),
        Value::from(clearance),
    ];
    let ordered: Vec<(&JsonMap<String, Value>, f64)> = py_sorted_by_key(
        cylinders.into_iter().zip(bore_radii),
        |item| PyFloat(-item.1),
        false,
    );
    let mut operations: Vec<JsonMap<String, Value>> = Vec::new();
    for &(feature, radius) in &ordered {
        for (start, leave) in [(pilot, allowance), (radius - allowance, 0.0)] {
            let mut cutting = JsonMap::new();
            cutting.insert("feed".to_string(), spec["feed"].clone());
            cutting.insert("rpm".to_string(), spec["rpm"].clone());
            cutting.insert("radial_step_mm".to_string(), spec["radial_step_mm"].clone());
            cutting.insert("finish_allowance_mm".to_string(), Value::from(leave));
            let mut op = JsonMap::new();
            op.insert("feature_id".to_string(), feature_id_val(feature));
            op.insert("strategy".to_string(), Value::String("boring".to_string()));
            op.insert("tool_id".to_string(), spec["tool_id"].clone());
            op.insert("tool_code".to_string(), spec["tool_code"].clone());
            op.insert("setup_id".to_string(), spec["setup_id"].clone());
            op.insert(
                "initial_position_zr".to_string(),
                Value::Array(initial.clone()),
            );
            op.insert("clearance_radius_mm".to_string(), Value::from(clearance));
            op.insert("start_radius_mm".to_string(), Value::from(start));
            op.insert("entry_diameter_mm".to_string(), Value::from(2.0 * pilot));
            op.insert("cutting".to_string(), Value::Object(cutting));
            operations.push(op);
        }
    }
    let planned: Vec<Value> = ordered.iter().map(|(f, _)| feature_id_val(f)).collect();
    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(true));
    out.insert(
        "operations".to_string(),
        Value::Array(operations.into_iter().map(Value::Object).collect()),
    );
    out.insert("planned_feature_ids".to_string(), Value::Array(planned));
    out.insert("blockers".to_string(), Value::Array(Vec::new()));
    out
}

// py: lathe_cam/process_planner.py::_outside_already_finished @ 761f3935c733
pub fn _outside_already_finished(
    features: &[JsonMap<String, Value>],
    envelope: &JsonMap<String, Value>,
    bore_radii: &[f64],
    pilot: f64,
) -> Vec<JsonMap<String, Value>> {
    let mut blockers: Vec<JsonMap<String, Value>> = Vec::new();
    let points: Vec<(f64, f64)> = features.iter().flat_map(points_zr).collect();
    if points.is_empty() {
        return vec![blocker_code("stock_envelope_incomplete")];
    }
    let z_min = envelope["z_min"].as_f64().unwrap();
    let z_max = envelope["z_max"].as_f64().unwrap();
    let env_radius = envelope["radius"].as_f64().unwrap();
    let min_z = points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let max_z = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
    if (min_z - z_min).abs() > 1e-6 || (max_z - z_max).abs() > 1e-6 {
        blockers.push(blocker_code("external_stock_not_finished"));
    }
    for feature in features {
        let kind = feature.get("kind").and_then(Value::as_str);
        if feature.get("recognition").and_then(Value::as_str) != Some("recognized")
            || feature.get("side").and_then(Value::as_str) != Some("od")
            || !kind.is_some_and(|k| _EXTERNAL_OD.contains(&k))
        {
            continue;
        }
        if points_zr(feature)
            .iter()
            .any(|p| (p.1 - env_radius).abs() > 1e-6)
        {
            blockers.push(blocker_feature(
                "external_stock_not_finished",
                feature_id_val(feature),
            ));
        }
        if kind != Some("cylinder") {
            blockers.push(blocker_feature(
                "external_profile_outside_bore_plan",
                feature_id_val(feature),
            ));
        }
    }
    let mut known_radii: Vec<f64> = bore_radii.to_vec();
    known_radii.push(env_radius);
    for feature in features {
        if feature.get("side").and_then(Value::as_str) != Some("radial_wall")
            || feature.get("recognition").and_then(Value::as_str) != Some("recognized")
        {
            continue;
        }
        let pts = points_zr(feature);
        if pts.is_empty() {
            continue;
        }
        let start = pts[0];
        let end = *pts.last().unwrap();
        let radii = [start.1, end.1];
        let on_end = (start.0 - z_min).abs() <= 1e-6 || (start.0 - z_max).abs() <= 1e-6;
        let spans_known = radii
            .iter()
            .all(|&radius| known_radii.iter().any(|&kr| (radius - kr).abs() <= 1e-6));
        let min_r = radii[0].min(radii[1]);
        let max_r = radii[0].max(radii[1]);
        if spans_known && min_r > 1e-6 {
            continue;
        }
        if on_end && max_r <= env_radius + 1e-6 && min_r + 1e-9 >= pilot {
            continue;
        }
        blockers.push(blocker_feature(
            "internal_wall_outside_bore_plan",
            feature_id_val(feature),
        ));
    }
    blockers
}

// py: lathe_cam/process_planner.py::_plan_drilling_operations @ a94d54c8129c
pub fn _plan_drilling_operations(
    features: &[JsonMap<String, Value>],
    stock: Option<&JsonMap<String, Value>>,
    assignment: Option<&JsonMap<String, Value>>,
    model: Option<&SectionModel>,
) -> JsonMap<String, Value> {
    let mut blockers: Vec<JsonMap<String, Value>> = Vec::new();
    let envelope = _stock_envelope(stock);
    let spec = _drilling_assignment(assignment);
    if envelope.is_none() {
        blockers.push(blocker_code("stock_envelope_incomplete"));
    }
    if spec.is_none() {
        blockers.push(blocker_code("turning_assignment_incomplete"));
    }
    let mut bores: Vec<&JsonMap<String, Value>> = Vec::new();
    for feature in features {
        if feature.get("recognition").and_then(Value::as_str) != Some("recognized") {
            blockers.push(blocker_unresolved(feature));
            continue;
        }
        let kind = feature.get("kind").and_then(Value::as_str);
        if kind == Some("bore") {
            bores.push(feature);
        } else if kind == Some("groove") {
            blockers.push(blocker_feature(
                "groove_outside_drilling_plan",
                feature_id_val(feature),
            ));
        } else if kind == Some("screw_evidence") {
            blockers.push(blocker_feature(
                "screw_outside_drilling_plan",
                feature_id_val(feature),
            ));
        } else if feature.get("side").and_then(Value::as_str) == Some("id")
            && !matches!(kind, Some("cylinder" | "taper" | "chamfer"))
        {
            blockers.push(blocker_feature_kind(
                "internal_profile_outside_drilling_plan",
                feature_id_val(feature),
                feature.get("kind").cloned().unwrap_or(Value::Null),
            ));
        }
    }
    let constant: Vec<JsonMap<String, Value>> = bores
        .into_iter()
        .map(drill_cylinder)
        .filter(|feature| {
            let dmax = val_f64(feature.get("diameter_max_mm")).unwrap_or(0.0);
            let dmin = val_f64(feature.get("diameter_min_mm")).unwrap_or(0.0);
            (dmax - dmin).abs() <= 1e-8
                && matches!(
                    feature.get("topology").and_then(Value::as_str),
                    Some("through" | "blind")
                )
        })
        .collect();
    if constant.len() != 1 {
        blockers.push(blocker_code("not_a_single_drillable_hole"));
    }
    let (Some(envelope), Some(spec)) = (envelope, spec) else {
        return _blocked(blockers);
    };
    if !blockers.is_empty() {
        return _blocked(blockers);
    }
    let feature = &constant[0];
    let approach_sign = spec["approach_sign"].as_i64().unwrap();
    let openings: Vec<i64> = feature
        .get("openings")
        .and_then(Value::as_array)
        .map(|a| a.iter().filter_map(Value::as_i64).collect())
        .unwrap_or_default();
    if !openings.contains(&approach_sign) {
        return _blocked(vec![blocker_feature(
            "drill_approach_not_open",
            feature_id_val(feature),
        )]);
    }
    let Some(model) = model else {
        return _blocked(vec![blocker_feature(
            "drill_geometry_unverified",
            feature_id_val(feature),
        )]);
    };
    let angle_deg = spec["point_angle_deg"].as_f64().unwrap();
    if let Err(exc) = require_drillable_hole(model, feature, approach_sign, Some(angle_deg)) {
        let mut b = blocker_feature("drill_geometry_unqualified", feature_id_val(feature));
        b.insert(
            "reason".to_string(),
            Value::String(exc.message().to_string()),
        );
        return _blocked(vec![b]);
    }
    let radius = feature["diameter_min_mm"].as_f64().unwrap() / 2.0;
    let outside = _outside_already_finished(features, &envelope, &[radius], 0.0);
    if !outside.is_empty() {
        return _blocked(outside);
    }
    let mut cutting = JsonMap::new();
    cutting.insert("feed".to_string(), spec["feed"].clone());
    cutting.insert("rpm".to_string(), spec["rpm"].clone());
    cutting.insert("peck_mm".to_string(), spec["peck_mm"].clone());
    let mut operation = JsonMap::new();
    operation.insert("feature_id".to_string(), feature_id_val(feature));
    operation.insert(
        "strategy".to_string(),
        Value::String("drilling".to_string()),
    );
    operation.insert("tool_id".to_string(), spec["tool_id"].clone());
    operation.insert("tool_code".to_string(), spec["tool_code"].clone());
    operation.insert("setup_id".to_string(), spec["setup_id"].clone());
    operation.insert("approach_sign".to_string(), Value::from(approach_sign));
    operation.insert("clearance_mm".to_string(), spec["clearance_mm"].clone());
    operation.insert("point_angle_deg".to_string(), Value::from(angle_deg));
    operation.insert(
        "initial_position_zr".to_string(),
        Value::Array(vec![
            Value::from(
                envelope["z_max"].as_f64().unwrap() + spec["clearance_mm"].as_f64().unwrap(),
            ),
            Value::from(0.0),
        ]),
    );
    operation.insert("cutting".to_string(), Value::Object(cutting));

    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(true));
    out.insert(
        "operations".to_string(),
        Value::Array(vec![Value::Object(operation)]),
    );
    out.insert(
        "planned_feature_ids".to_string(),
        Value::Array(vec![feature_id_val(feature)]),
    );
    out.insert("blockers".to_string(), Value::Array(Vec::new()));
    out
}

// py: lathe_cam/process_planner.py::_groove_assignment @ f7d03fe8a4ab
pub fn _groove_assignment(
    assignment: Option<&JsonMap<String, Value>>,
) -> Option<JsonMap<String, Value>> {
    let mut spec = _cutting_assignment(assignment)?;
    let assignment = assignment?;
    if assignment.get("strategy").and_then(Value::as_str) != Some("groove") {
        return None;
    }
    let side = assignment.get("side").and_then(Value::as_str)?;
    if !matches!(side, "od" | "id") {
        return None;
    }
    spec.insert("side".to_string(), Value::String(side.to_string()));
    Some(spec)
}

// py: lathe_cam/process_planner.py::_groove_values_present @ 58afb705755f
pub fn _groove_values_present(feature: &JsonMap<String, Value>) -> bool {
    ["width_mm", "depth_mm", "radius_mm"]
        .iter()
        .all(|&name| val_f64(feature.get(name)).is_some_and(|v| v > 0.0))
        && ["z0_mm", "z1_mm"]
            .iter()
            .all(|&name| val_f64(feature.get(name)).is_some())
}

// py: lathe_cam/process_planner.py::_groove_dimensions @ bd77494846fe
pub fn _groove_dimensions(feature: &JsonMap<String, Value>) -> Option<JsonMap<String, Value>> {
    let width = val_f64(feature.get("width_mm"))?;
    let depth = val_f64(feature.get("depth_mm"))?;
    let radius = val_f64(feature.get("radius_mm"))?;
    let z0 = val_f64(feature.get("z0_mm"))?;
    let z1 = val_f64(feature.get("z1_mm"))?;
    if !(width > 0.0 && depth > 0.0 && radius > 0.0) {
        return None;
    }
    if z0 >= z1 || ((z1 - z0) - width).abs() > 1e-6 {
        return None;
    }
    let mut out = JsonMap::new();
    out.insert("width_mm".to_string(), Value::from(width));
    out.insert("depth_mm".to_string(), Value::from(depth));
    out.insert("radius_mm".to_string(), Value::from(radius));
    out.insert("z0_mm".to_string(), Value::from(z0));
    out.insert("z1_mm".to_string(), Value::from(z1));
    Some(out)
}

// py: lathe_cam/process_planner.py::plan_groove_operations @ 18439fdac2cf
pub fn plan_groove_operations(
    features: &[JsonMap<String, Value>],
    stock: Option<&JsonMap<String, Value>>,
    assignment: Option<&JsonMap<String, Value>>,
) -> JsonMap<String, Value> {
    if assignment
        .and_then(|a| a.get("strategy"))
        .and_then(Value::as_str)
        != Some("groove")
    {
        return _blocked(vec![blocker_code("groove_strategy_unqualified")]);
    }
    let mut blockers: Vec<JsonMap<String, Value>> = Vec::new();
    let envelope = _stock_envelope(stock);
    let spec = _groove_assignment(assignment);
    if envelope.is_none() {
        blockers.push(blocker_code("stock_envelope_incomplete"));
    }
    if spec.is_none() {
        blockers.push(blocker_code("turning_assignment_incomplete"));
    }
    let (Some(envelope), Some(spec)) = (envelope, spec) else {
        return _blocked(blockers);
    };
    let side = spec["side"].as_str().unwrap();
    let pilot = _inner_radius(stock);
    let mut grooves: Vec<&JsonMap<String, Value>> = Vec::new();
    let mut owned: BTreeSet<String> = BTreeSet::new();
    for feature in features {
        if feature.get("kind").and_then(Value::as_str) != Some("groove") {
            continue;
        }
        let fid = feature_id_val(feature);
        if feature.get("recognition").and_then(Value::as_str) != Some("recognized") {
            blockers.push(blocker_unresolved(feature));
            continue;
        }
        if feature.get("side").and_then(Value::as_str) != Some(side) {
            let mut b = blocker_feature("groove_side_mismatch", fid);
            b.insert(
                "side".to_string(),
                feature.get("side").cloned().unwrap_or(Value::Null),
            );
            blockers.push(b);
            continue;
        }
        if _groove_dimensions(feature).is_none() {
            let code = if _groove_values_present(feature) {
                "groove_not_rectangular"
            } else {
                "groove_dimensions_incomplete"
            };
            blockers.push(blocker_feature(code, fid));
            continue;
        }
        grooves.push(feature);
        owned.extend(source_edges_set(feature));
    }
    if !blockers.is_empty() {
        return _blocked(blockers);
    }
    if grooves.is_empty() {
        return _blocked(vec![blocker_code("no_groove")]);
    }
    let radial_clearance = spec["radial_clearance_mm"].as_f64().unwrap();
    if side == "id" && pilot.is_none_or(|p| p <= radial_clearance) {
        return _blocked(vec![blocker_code("groove_clearance_not_inside_bore")]);
    }
    blockers.extend(_groove_remainder_finished(
        features, &envelope, &owned, side, pilot,
    ));
    if !blockers.is_empty() {
        return _blocked(blockers);
    }
    let clearance = if side == "od" {
        envelope["radius"].as_f64().unwrap() + radial_clearance
    } else {
        pilot.unwrap() - radial_clearance
    };
    let initial = vec![
        Value::from(
            envelope["z_max"].as_f64().unwrap() + spec["axial_clearance_mm"].as_f64().unwrap(),
        ),
        Value::from(clearance),
    ];
    let mut cutting = JsonMap::new();
    cutting.insert("feed".to_string(), spec["feed"].clone());
    cutting.insert("rpm".to_string(), spec["rpm"].clone());
    cutting.insert("radial_step_mm".to_string(), spec["radial_step_mm"].clone());
    let ordered = py_sorted_by_key(
        grooves,
        |f| (PyFloat(f["z0_mm"].as_f64().unwrap()), feature_id_str(f)),
        false,
    );
    let operations: Vec<Value> = ordered
        .iter()
        .map(|feature| {
            let mut op = JsonMap::new();
            op.insert("feature_id".to_string(), feature_id_val(feature));
            op.insert("strategy".to_string(), Value::String("groove".to_string()));
            op.insert("tool_id".to_string(), spec["tool_id"].clone());
            op.insert("tool_code".to_string(), spec["tool_code"].clone());
            op.insert("setup_id".to_string(), spec["setup_id"].clone());
            op.insert(
                "initial_position_zr".to_string(),
                Value::Array(initial.clone()),
            );
            op.insert("clearance_radius_mm".to_string(), Value::from(clearance));
            op.insert("cutting".to_string(), Value::Object(cutting.clone()));
            Value::Object(op)
        })
        .collect();
    let planned: Vec<Value> = ordered.iter().map(|f| feature_id_val(f)).collect();
    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(true));
    out.insert("operations".to_string(), Value::Array(operations));
    out.insert("planned_feature_ids".to_string(), Value::Array(planned));
    out.insert("blockers".to_string(), Value::Array(Vec::new()));
    out
}

// py: lathe_cam/process_planner.py::_groove_remainder_finished @ 2d47576f00ca
pub fn _groove_remainder_finished(
    features: &[JsonMap<String, Value>],
    envelope: &JsonMap<String, Value>,
    owned: &BTreeSet<String>,
    side: &str,
    pilot: Option<f64>,
) -> Vec<JsonMap<String, Value>> {
    let mut blockers: Vec<JsonMap<String, Value>> = Vec::new();
    let points: Vec<(f64, f64)> = features.iter().flat_map(points_zr).collect();
    let z_min = envelope["z_min"].as_f64().unwrap();
    let z_max = envelope["z_max"].as_f64().unwrap();
    let env_radius = envelope["radius"].as_f64().unwrap();
    if points.is_empty() {
        return vec![blocker_code("external_stock_not_finished")];
    }
    let min_z = points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let max_z = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
    if (min_z - z_min).abs() > 1e-6 || (max_z - z_max).abs() > 1e-6 {
        return vec![blocker_code("external_stock_not_finished")];
    }
    for feature in features {
        if feature.get("kind").and_then(Value::as_str) == Some("groove") {
            continue;
        }
        let fid = feature_id_val(feature);
        if feature.get("recognition").and_then(Value::as_str) != Some("recognized") {
            blockers.push(blocker_unresolved(feature));
            continue;
        }
        if source_edges_set(feature).iter().any(|e| owned.contains(e)) {
            continue;
        }
        let kind = feature.get("kind").and_then(Value::as_str);
        let feature_side = feature.get("side").and_then(Value::as_str);
        if kind == Some("screw_evidence") {
            blockers.push(blocker_feature("screw_outside_groove_plan", fid));
        } else if feature_side == Some("od") && kind == Some("cylinder") {
            if points_zr(feature)
                .iter()
                .any(|p| (p.1 - env_radius).abs() > 1e-6)
            {
                blockers.push(blocker_feature("external_stock_not_finished", fid));
            }
        } else if feature_side == Some("id")
            && kind == Some("cylinder")
            && side == "id"
            && pilot.is_some()
        {
            let p_val = pilot.unwrap();
            if points_zr(feature)
                .iter()
                .any(|p| (p.1 - p_val).abs() > 1e-6)
            {
                blockers.push(blocker_feature("internal_stock_not_finished", fid));
            }
        } else if kind == Some("bore")
            && side == "id"
            && pilot.is_some_and(|p_val| {
                (val_f64(feature.get("diameter_min_mm")).unwrap_or(0.0) - 2.0 * p_val).abs() <= 1e-6
                    && (val_f64(feature.get("diameter_max_mm")).unwrap_or(0.0) - 2.0 * p_val).abs()
                        <= 1e-6
            })
        {
            continue;
        } else if feature_side == Some("radial_wall") {
            let z = points_zr(feature)[0].0;
            if (z - z_min).abs() > 1e-6 && (z - z_max).abs() > 1e-6 {
                blockers.push(blocker_feature_kind(
                    "feature_outside_groove_plan",
                    fid,
                    feature.get("kind").cloned().unwrap_or(Value::Null),
                ));
            }
        } else {
            blockers.push(blocker_feature_kind(
                "feature_outside_groove_plan",
                fid,
                feature.get("kind").cloned().unwrap_or(Value::Null),
            ));
        }
    }
    blockers
}

// py: lathe_cam/process_planner.py::_parting_assignment @ 2bbd0cc55faa
pub fn _parting_assignment(
    assignment: Option<&JsonMap<String, Value>>,
) -> Option<JsonMap<String, Value>> {
    let assignment = assignment?;
    if assignment.get("strategy").and_then(Value::as_str) != Some("parting") {
        return None;
    }
    let cutting = assignment
        .get("cutting")
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();
    let feed = val_f64(cutting.get("feed"))?;
    let rpm = val_f64(cutting.get("rpm"))?;
    let clearance = val_f64(assignment.get("clearance_radius_mm"))?;
    let axial = val_f64(assignment.get("axial_clearance_mm"))?;
    let sign = assignment
        .get("retained_z_sign")
        .filter(|v| !v.is_boolean())
        .and_then(Value::as_i64)?;
    let point_arr = assignment
        .get("retained_point_mm")
        .and_then(Value::as_array)?;
    if point_arr.len() != 3 {
        return None;
    }
    let mut point_vals: Vec<Value> = Vec::with_capacity(3);
    for v in point_arr {
        let f = val_f64(Some(v))?;
        point_vals.push(Value::from(f));
    }
    if !val_is_truthy(assignment.get("tool_id"))
        || assignment.get("tool_code").is_none_or(Value::is_null)
        || !val_is_truthy(assignment.get("setup_id"))
        || !matches!(sign, -1 | 1)
        || ![feed, rpm, clearance, axial].iter().all(|&v| v > 0.0)
    {
        return None;
    }
    let mut out = JsonMap::new();
    out.insert("tool_id".to_string(), assignment["tool_id"].clone());
    out.insert("tool_code".to_string(), assignment["tool_code"].clone());
    out.insert("setup_id".to_string(), assignment["setup_id"].clone());
    out.insert("retained_z_sign".to_string(), Value::from(sign));
    out.insert("retained_point_mm".to_string(), Value::Array(point_vals));
    out.insert("clearance_radius_mm".to_string(), Value::from(clearance));
    out.insert("axial_clearance_mm".to_string(), Value::from(axial));
    out.insert("feed".to_string(), Value::from(feed));
    out.insert("rpm".to_string(), Value::from(rpm));
    Some(out)
}

// py: lathe_cam/process_planner.py::_blade_width @ f9d86fbd00c1
pub fn _blade_width(tool: Option<&ToolContract>) -> Option<f64> {
    let tool = tool?;
    let polygon = cutting_polygon(tool).ok()?;
    let declared = tool.cutting.parameters.get("groove_width_mm");
    if !known(declared) {
        return None;
    }
    let declared_val = val_f64(Some(&declared?.value))?;
    let max_z = polygon
        .iter()
        .map(|p| p.0)
        .fold(f64::NEG_INFINITY, f64::max);
    let min_z = polygon.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let width = max_z - min_z;
    let tip: Vec<f64> = polygon
        .iter()
        .filter(|p| p.1.abs() <= 1e-9)
        .map(|p| p.0)
        .collect();
    if width <= 0.0 || (declared_val - width).abs() > 1e-8 || tip.len() < 2 {
        return None;
    }
    let tip_max = tip.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let tip_min = tip.iter().copied().fold(f64::INFINITY, f64::min);
    if tip_max - tip_min + 1e-9 < declared_val {
        return None;
    }
    let min_r = polygon.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
    if min_r != 0.0 {
        return None;
    }
    Some(declared_val)
}

// py: lathe_cam/process_planner.py::_parting_reach_values @ 70a2a5b0b1f0
pub fn _parting_reach_values(limit: Option<&DeclaredValue>, radius: f64) -> JsonMap<String, Value> {
    let mut values = JsonMap::new();
    values.insert("bar_diameter_mm".to_string(), Value::from(2.0 * radius));
    values.insert("required_depth_mm".to_string(), Value::from(radius));
    if let Some(v) = limit.and_then(|l| val_f64(Some(&l.value))) {
        values.insert("tool_depth_mm".to_string(), Value::from(v));
    }
    values
}

// py: lathe_cam/process_planner.py::plan_parting_operations @ 8dad205646d4
pub fn plan_parting_operations(
    features: &[JsonMap<String, Value>],
    stock: Option<&JsonMap<String, Value>>,
    assignment: Option<&JsonMap<String, Value>>,
    tool: Option<&ToolContract>,
    route: Option<&str>,
) -> JsonMap<String, Value> {
    if route != Some("bar") {
        return _blocked(vec![blocker_code("parting_requires_bar_route")]);
    }
    if stock.and_then(|s| s.get("kind")).and_then(Value::as_str) != Some("cylinder") {
        return _blocked(vec![blocker_code("parting_stock_not_cylindrical")]);
    }
    let mut blockers: Vec<JsonMap<String, Value>> = Vec::new();
    let envelope = _stock_envelope(stock);
    let spec = _parting_assignment(assignment);
    if envelope.is_none() {
        blockers.push(blocker_code("stock_envelope_incomplete"));
    }
    if spec.is_none() {
        blockers.push(blocker_code("turning_assignment_incomplete"));
    }
    if tool.is_none() {
        let mut b = blocker_code("parting_tool_unresolved");
        b.insert(
            "tool_role".to_string(),
            Value::String("partoff".to_string()),
        );
        blockers.push(b);
    }
    let (Some(envelope), Some(spec), Some(tool)) = (envelope, spec, tool) else {
        return _blocked(blockers);
    };
    let Some(width) = _blade_width(Some(tool)) else {
        return _blocked(vec![blocker_code("parting_blade_width_invalid")]);
    };
    let env_radius = envelope["radius"].as_f64().unwrap();
    let env_z_min = envelope["z_min"].as_f64().unwrap();
    let env_z_max = envelope["z_max"].as_f64().unwrap();
    for field in ["max_depth_mm", "reach_mm"] {
        let limit = tool.limits.get(field);
        let ok = known(limit)
            && limit
                .and_then(|l| val_f64(Some(&l.value)))
                .is_some_and(|v| v + 1e-9 >= env_radius);
        if !ok {
            let mut b = blocker_code("parting_reach_insufficient");
            b.insert("field".to_string(), Value::String(field.to_string()));
            b.insert(
                "tool_role".to_string(),
                Value::String("partoff".to_string()),
            );
            b.insert(
                "values".to_string(),
                Value::Object(_parting_reach_values(limit, env_radius)),
            );
            blockers.push(b);
        }
    }
    let holder = tool.noncutting.parameters.get("holder_zr_mm");
    let holder_points = parse_holder_points(holder);
    let holder_ok = holder_points.as_ref().is_some_and(|pts| {
        pts.len() >= 3 && pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min) > env_radius
    });
    if !holder_ok {
        let mut b = blocker_code("parting_holder_enters_bar");
        b.insert(
            "tool_role".to_string(),
            Value::String("partoff".to_string()),
        );
        blockers.push(b);
    }
    let clearance = spec["clearance_radius_mm"].as_f64().unwrap();
    if clearance <= env_radius {
        blockers.push(blocker_code("parting_clearance_inside_bar"));
    }

    let mut walls: Vec<&JsonMap<String, Value>> = Vec::new();
    let mut cylinders: Vec<&JsonMap<String, Value>> = Vec::new();
    for feature in features {
        if feature.get("recognition").and_then(Value::as_str) != Some("recognized") {
            blockers.push(blocker_unresolved(feature));
            continue;
        }
        let kind = feature.get("kind").and_then(Value::as_str);
        let side = feature.get("side").and_then(Value::as_str);
        if side == Some("radial_wall") && kind == Some("shoulder") {
            walls.push(feature);
        } else if side == Some("od")
            && kind == Some("cylinder")
            && _straight_radius(feature).is_some_and(|r| (r - env_radius).abs() <= 1e-6)
        {
            cylinders.push(feature);
        } else {
            blockers.push(blocker_feature_kind(
                "parting_geometry_not_cylindrical",
                feature_id_val(feature),
                feature.get("kind").cloned().unwrap_or(Value::Null),
            ));
        }
    }
    if cylinders.len() != 1 || walls.len() != 2 {
        blockers.push(blocker_code("parting_geometry_not_cylindrical"));
    }
    if !blockers.is_empty() {
        return _blocked(blockers);
    }
    let sign = spec["retained_z_sign"].as_i64().unwrap();
    let mut cutoff_idx = 0usize;
    let mut best_z = points_zr(walls[0])[0].0;
    for (i, w) in walls.iter().enumerate().skip(1) {
        let z = points_zr(w)[0].0;
        if (sign == 1 && z < best_z) || (sign != 1 && z > best_z) {
            cutoff_idx = i;
            best_z = z;
        }
    }
    let cutoff = walls[cutoff_idx];
    let other = walls[1 - cutoff_idx];
    let boundary = points_zr(cutoff)[0].0;
    let radii: Vec<f64> = points_zr(cutoff).into_iter().map(|p| p.1).collect();
    let min_r = radii.iter().copied().fold(f64::INFINITY, f64::min);
    let max_r = radii.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    if min_r.abs() > 1e-6 || (max_r - env_radius).abs() > 1e-6 {
        return _blocked(vec![blocker_feature(
            "parting_wall_not_a_cutoff",
            feature_id_val(cutoff),
        )]);
    }
    let retained_end = if sign == 1 { env_z_max } else { env_z_min };
    if (points_zr(other)[0].0 - retained_end).abs() > 1e-6 {
        return _blocked(vec![blocker_code("parting_stock_does_not_match_part")]);
    }
    let scrap_end = boundary - (sign as f64) * width;
    let stock_scrap = if sign == 1 { env_z_min } else { env_z_max };
    if (sign as f64) * (scrap_end - stock_scrap) <= 1e-9 {
        return _blocked(vec![blocker_code("parting_stock_shorter_than_kerf")]);
    }
    let point_arr = spec["retained_point_mm"].as_array().unwrap();
    let p0 = point_arr[0].as_f64().unwrap();
    let p1 = point_arr[1].as_f64().unwrap();
    let p2 = point_arr[2].as_f64().unwrap();
    if (sign as f64) * (p2 - boundary) <= 1e-9 || (p0 * p0 + p1 * p1).sqrt() >= env_radius {
        return _blocked(vec![blocker_code(
            "parting_retained_point_not_in_workpiece",
        )]);
    }
    let mut cutting = JsonMap::new();
    cutting.insert("feed".to_string(), spec["feed"].clone());
    cutting.insert("rpm".to_string(), spec["rpm"].clone());
    let mut operation = JsonMap::new();
    operation.insert("feature_id".to_string(), feature_id_val(cutoff));
    operation.insert("strategy".to_string(), Value::String("parting".to_string()));
    operation.insert("tool_id".to_string(), spec["tool_id"].clone());
    operation.insert("tool_code".to_string(), spec["tool_code"].clone());
    operation.insert("setup_id".to_string(), spec["setup_id"].clone());
    operation.insert("retained_z_sign".to_string(), Value::from(sign));
    operation.insert(
        "retained_point_mm".to_string(),
        Value::Array(point_arr.clone()),
    );
    operation.insert(
        "initial_position_zr".to_string(),
        Value::Array(vec![
            Value::from(env_z_max + spec["axial_clearance_mm"].as_f64().unwrap()),
            Value::from(clearance),
        ]),
    );
    operation.insert("clearance_radius_mm".to_string(), Value::from(clearance));
    operation.insert("cutting".to_string(), Value::Object(cutting));

    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(true));
    out.insert(
        "operations".to_string(),
        Value::Array(vec![Value::Object(operation)]),
    );
    out.insert(
        "planned_feature_ids".to_string(),
        Value::Array(vec![feature_id_val(cutoff)]),
    );
    out.insert("blockers".to_string(), Value::Array(Vec::new()));
    out
}

// py: lathe_cam/process_planner.py::_claim @ 7cb62d7a3c00
pub fn _claim(
    owned: &mut IndexMap<String, String>,
    feature: &JsonMap<String, Value>,
    strategy: &str,
    blockers: &mut Vec<JsonMap<String, Value>>,
) {
    let fid = feature_id_str(feature);
    if let Some(previous) = owned.get(&fid) {
        if previous != strategy {
            let mut b = blocker_feature("feature_double_machined", feature_id_val(feature));
            b.insert(
                "strategies".to_string(),
                Value::Array(vec![
                    Value::String(previous.clone()),
                    Value::String(strategy.to_string()),
                ]),
            );
            blockers.push(b);
            return;
        }
    }
    owned.insert(fid, strategy.to_string());
}

// py: lathe_cam/process_planner.py::_subassignment @ 0bb2d86315e5
pub fn _subassignment(
    assignment: Option<&JsonMap<String, Value>>,
    name: &str,
    strategy: &str,
) -> Option<JsonMap<String, Value>> {
    let mut block = assignment?.get(name)?.as_object()?.clone();
    block.insert("strategy".to_string(), Value::String(strategy.to_string()));
    Some(block)
}

// py: lathe_cam/process_planner.py::plan_mixed_turning_operations @ 99515b17e092
pub fn plan_mixed_turning_operations(
    features: &[JsonMap<String, Value>],
    stock: Option<&JsonMap<String, Value>>,
    assignment: Option<&JsonMap<String, Value>>,
    tools: Option<&IndexMap<String, ToolContract>>,
    route: Option<&str>,
    model: Option<&SectionModel>,
) -> JsonMap<String, Value> {
    if route != Some("bar") {
        return _blocked(vec![blocker_code("parting_requires_bar_route")]);
    }
    if stock.and_then(|s| s.get("kind")).and_then(Value::as_str) != Some("cylinder") {
        return _blocked(vec![blocker_code("parting_stock_not_cylindrical")]);
    }
    let envelope = _stock_envelope(stock);
    let ext_sub = _subassignment(assignment, "external", "profile");
    let drill_sub = _subassignment(assignment, "drilling", "drilling");
    let groove_sub = _subassignment(assignment, "groove", "groove");
    let part_sub = _subassignment(assignment, "parting", "parting");
    let external = _cutting_assignment(ext_sub.as_ref());
    let drilling = _drilling_assignment(drill_sub.as_ref());
    let groove_spec = _groove_assignment(groove_sub.as_ref());
    let parting = _parting_assignment(part_sub.as_ref());

    let mut blockers: Vec<JsonMap<String, Value>> = Vec::new();
    let (Some(envelope), Some(external), Some(drilling), Some(groove_spec), Some(parting)) =
        (envelope, external, drilling, groove_spec, parting)
    else {
        blockers.push(blocker_code("turning_assignment_incomplete"));
        return _blocked(blockers);
    };

    let empty_tools = IndexMap::new();
    let tools_map = tools.unwrap_or(&empty_tools);
    let parting_tool_id = parting["tool_id"].as_str().unwrap_or("");
    let Some(parting_tool) = tools_map.get(parting_tool_id) else {
        let mut b = blocker_code("parting_tool_unresolved");
        b.insert(
            "tool_role".to_string(),
            Value::String("partoff".to_string()),
        );
        return _blocked(vec![b]);
    };
    let Some(width) = _blade_width(Some(parting_tool)) else {
        return _blocked(vec![blocker_code("parting_blade_width_invalid")]);
    };
    let env_radius = envelope["radius"].as_f64().unwrap();
    let env_z_min = envelope["z_min"].as_f64().unwrap();
    let env_z_max = envelope["z_max"].as_f64().unwrap();

    for field in ["max_depth_mm", "reach_mm"] {
        let limit = parting_tool.limits.get(field);
        let ok = known(limit)
            && limit
                .and_then(|l| val_f64(Some(&l.value)))
                .is_some_and(|v| v + 1e-9 >= env_radius);
        if !ok {
            let mut b = blocker_code("parting_reach_insufficient");
            b.insert("field".to_string(), Value::String(field.to_string()));
            b.insert(
                "tool_role".to_string(),
                Value::String("partoff".to_string()),
            );
            b.insert(
                "values".to_string(),
                Value::Object(_parting_reach_values(limit, env_radius)),
            );
            blockers.push(b);
        }
    }
    let holder = parting_tool.noncutting.parameters.get("holder_zr_mm");
    let holder_points = parse_holder_points(holder);
    let holder_ok = holder_points.as_ref().is_some_and(|pts| {
        !pts.is_empty() && pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min) > env_radius
    });
    if !holder_ok {
        let mut b = blocker_code("parting_holder_enters_bar");
        b.insert(
            "tool_role".to_string(),
            Value::String("partoff".to_string()),
        );
        blockers.push(b);
    }
    let parting_clearance = parting["clearance_radius_mm"].as_f64().unwrap();
    if parting_clearance <= env_radius {
        blockers.push(blocker_code("parting_clearance_inside_bar"));
    }

    let mut owned: IndexMap<String, String> = IndexMap::new();
    let mut grooves: Vec<&JsonMap<String, Value>> = Vec::new();
    let mut drill_features: Vec<&JsonMap<String, Value>> = Vec::new();
    let mut walls: Vec<&JsonMap<String, Value>> = Vec::new();
    let mut directed: Vec<&JsonMap<String, Value>> = Vec::new();
    let mut groove_edges: BTreeSet<String> = BTreeSet::new();
    let groove_side = groove_spec["side"].as_str().unwrap();

    for feature in features {
        if feature.get("kind").and_then(Value::as_str) == Some("groove")
            && feature.get("recognition").and_then(Value::as_str) == Some("recognized")
            && feature.get("side").and_then(Value::as_str) == Some(groove_side)
        {
            if _groove_dimensions(feature).is_none() {
                blockers.push(blocker_feature(
                    "groove_not_rectangular",
                    feature_id_val(feature),
                ));
                continue;
            }
            grooves.push(feature);
            groove_edges.extend(source_edges_set(feature));
        }
    }
    for feature in features {
        if feature.get("recognition").and_then(Value::as_str) != Some("recognized") {
            blockers.push(blocker_unresolved(feature));
            continue;
        }
        if source_edges_set(feature)
            .iter()
            .any(|e| groove_edges.contains(e))
            || feature.get("kind").and_then(Value::as_str) == Some("groove")
        {
            _claim(&mut owned, feature, "groove", &mut blockers);
            continue;
        }
        if feature.get("kind").and_then(Value::as_str) == Some("bore")
            || feature.get("side").and_then(Value::as_str) == Some("id")
        {
            drill_features.push(feature);
            continue;
        }
        if feature.get("side").and_then(Value::as_str) == Some("radial_wall")
            && feature.get("kind").and_then(Value::as_str) == Some("shoulder")
        {
            walls.push(feature);
            continue;
        }
        if feature.get("side").and_then(Value::as_str) == Some("od")
            && feature
                .get("kind")
                .and_then(Value::as_str)
                .is_some_and(|k| _EXTERNAL_OD.contains(&k))
        {
            directed.push(feature);
            continue;
        }
        blockers.push(blocker_feature_kind(
            "feature_outside_mixed_plan",
            feature_id_val(feature),
            feature.get("kind").cloned().unwrap_or(Value::Null),
        ));
    }

    let constant: Vec<JsonMap<String, Value>> = drill_features
        .iter()
        .map(|f| drill_cylinder(f))
        .filter(|feature| {
            feature.get("kind").and_then(Value::as_str) == Some("bore")
                && matches!(
                    feature.get("topology").and_then(Value::as_str),
                    Some("through" | "blind")
                )
                && (val_f64(feature.get("diameter_max_mm")).unwrap_or(0.0)
                    - val_f64(feature.get("diameter_min_mm")).unwrap_or(0.0))
                .abs()
                    <= 1e-8
        })
        .collect();
    let drill_approach = drilling["approach_sign"].as_i64().unwrap();
    let drill_angle = drilling["point_angle_deg"].as_f64().unwrap();
    if constant.len() != 1 {
        blockers.push(blocker_code("not_a_single_drillable_hole"));
    } else {
        let openings: Vec<i64> = constant[0]
            .get("openings")
            .and_then(Value::as_array)
            .map(|a| a.iter().filter_map(Value::as_i64).collect())
            .unwrap_or_default();
        if !openings.contains(&drill_approach) {
            blockers.push(blocker_feature(
                "drill_approach_not_open",
                feature_id_val(&constant[0]),
            ));
        } else if let Some(m) = model {
            if let Err(exc) =
                require_drillable_hole(m, &constant[0], drill_approach, Some(drill_angle))
            {
                let mut b =
                    blocker_feature("drill_geometry_unqualified", feature_id_val(&constant[0]));
                b.insert(
                    "reason".to_string(),
                    Value::String(exc.message().to_string()),
                );
                blockers.push(b);
            } else {
                for feature in &drill_features {
                    _claim(&mut owned, feature, "drilling", &mut blockers);
                }
            }
        } else {
            blockers.push(blocker_code("drill_geometry_unverified"));
        }
    }

    let sign = parting["retained_z_sign"].as_i64().unwrap();
    let mut cutoff_idx: Option<usize> = None;
    if !walls.is_empty() {
        let mut best_i = 0usize;
        let mut best_z = points_zr(walls[0])[0].0;
        for (i, w) in walls.iter().enumerate().skip(1) {
            let z = points_zr(w)[0].0;
            if (sign == 1 && z < best_z) || (sign != 1 && z > best_z) {
                best_i = i;
                best_z = z;
            }
        }
        let candidate = walls[best_i];
        let min_r = points_zr(candidate)
            .into_iter()
            .map(|p| p.1)
            .fold(f64::INFINITY, f64::min);
        if min_r.abs() > 1e-6 {
            blockers.push(blocker_feature(
                "parting_wall_not_a_cutoff",
                feature_id_val(candidate),
            ));
        } else {
            cutoff_idx = Some(best_i);
        }
    } else {
        blockers.push(blocker_code("parting_wall_not_a_cutoff"));
    }

    if let Some(ci) = cutoff_idx {
        let cutoff = walls[ci];
        let boundary = points_zr(cutoff)[0].0;
        let scrap_end = boundary - (sign as f64) * width;
        let stock_scrap = if sign == 1 { env_z_min } else { env_z_max };
        if (sign as f64) * (scrap_end - stock_scrap) <= 1e-9 {
            blockers.push(blocker_code("parting_stock_shorter_than_kerf"));
        }
        let point_arr = parting["retained_point_mm"].as_array().unwrap();
        let p0 = point_arr[0].as_f64().unwrap();
        let p1 = point_arr[1].as_f64().unwrap();
        let p2 = point_arr[2].as_f64().unwrap();
        if (sign as f64) * (p2 - boundary) <= 1e-9 || (p0 * p0 + p1 * p1).sqrt() >= env_radius {
            blockers.push(blocker_code("parting_retained_point_not_in_workpiece"));
        }
        _claim(&mut owned, cutoff, "parting", &mut blockers);
        let allow_as_supplied_od = stock
            .and_then(|s| s.get("allow_as_supplied_od"))
            .and_then(Value::as_bool)
            .unwrap_or(false);
        let mut to_turn_directed: Vec<&JsonMap<String, Value>> = Vec::new();
        for &feature in &directed {
            let radii: Vec<f64> = points_zr(feature).into_iter().map(|p| p.1).collect();
            let min_r = radii.iter().copied().fold(f64::INFINITY, f64::min);
            let max_r = radii.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            if allow_as_supplied_od && max_r <= env_radius + 1e-6 && min_r >= env_radius - 1e-6 {
                _claim(&mut owned, feature, "as_supplied", &mut blockers);
                continue;
            }
            let outside = if allow_as_supplied_od {
                min_r >= env_radius - 1e-9 || max_r > env_radius + 1e-6
            } else {
                max_r >= env_radius - 1e-9
            };
            if outside {
                blockers.push(blocker_feature(
                    "od_stock_does_not_contain_profile",
                    feature_id_val(feature),
                ));
            } else {
                _claim(&mut owned, feature, "external", &mut blockers);
                to_turn_directed.push(feature);
            }
        }
        directed = to_turn_directed;
        for (i, &feature) in walls.iter().enumerate() {
            if i == ci {
                continue;
            }
            _claim(&mut owned, feature, "external", &mut blockers);
        }
    }

    if features
        .iter()
        .any(|f| !owned.contains_key(&feature_id_str(f)))
    {
        blockers.push(blocker_code("feature_without_planned_operation"));
    }
    if !blockers.is_empty() {
        return _blocked(blockers);
    }

    let ci = cutoff_idx.unwrap();
    let cutoff = walls[ci];
    let remaining_walls: Vec<&JsonMap<String, Value>> = walls
        .iter()
        .enumerate()
        .filter(|&(i, _)| i != ci)
        .map(|(_, &w)| w)
        .collect();
    let min_wall_z = walls
        .iter()
        .map(|f| points_zr(f)[0].0)
        .fold(f64::INFINITY, f64::min);
    let max_wall_z = walls
        .iter()
        .map(|f| points_zr(f)[0].0)
        .fold(f64::NEG_INFINITY, f64::max);
    let ends = [min_wall_z, max_wall_z];
    let mut faces: Vec<&JsonMap<String, Value>> = Vec::new();
    let mut shoulders: Vec<&JsonMap<String, Value>> = Vec::new();
    for &feature in &remaining_walls {
        let z = points_zr(feature)[0].0;
        if ends.iter().any(|&end| (z - end).abs() <= 1e-8) {
            faces.push(feature);
        } else {
            shoulders.push(feature);
        }
    }
    let shoulders = py_sorted_by_key(shoulders, |f| PyFloat(-points_zr(f)[0].0), false);
    let directed = py_sorted_by_key(
        directed,
        |f| {
            let max_z = points_zr(f)
                .into_iter()
                .map(|p| p.0)
                .fold(f64::NEG_INFINITY, f64::max);
            PyFloat(-max_z)
        },
        false,
    );

    let exchange_enclosure = assignment
        .and_then(|a| a.get("tool_exchange"))
        .and_then(Value::as_object)
        .and_then(|e| e.get("tool_exchange_enclosure"))
        .filter(|v| v.is_object())
        .cloned();
    let Some(exchange_enclosure) = exchange_enclosure else {
        return _blocked(vec![blocker_code("turning_assignment_incomplete")]);
    };

    let clearance = env_radius + external["radial_clearance_mm"].as_f64().unwrap();
    let initial = vec![
        Value::from(env_z_max + external["axial_clearance_mm"].as_f64().unwrap()),
        Value::from(clearance),
    ];
    let mut cutting = JsonMap::new();
    cutting.insert("feed".to_string(), external["feed"].clone());
    cutting.insert("rpm".to_string(), external["rpm"].clone());
    cutting.insert(
        "radial_step_mm".to_string(),
        external["radial_step_mm"].clone(),
    );

    let mut operations: Vec<JsonMap<String, Value>> = Vec::new();
    let mut ext_ordered: Vec<&JsonMap<String, Value>> = Vec::new();
    ext_ordered.extend(shoulders);
    ext_ordered.extend(faces);
    ext_ordered.extend(directed);

    for feature in ext_ordered {
        let mut task = JsonMap::new();
        task.insert("feature_id".to_string(), feature_id_val(feature));
        task.insert("strategy".to_string(), Value::String("profile".to_string()));
        task.insert("tool_id".to_string(), external["tool_id"].clone());
        task.insert("tool_code".to_string(), external["tool_code"].clone());
        task.insert("setup_id".to_string(), external["setup_id"].clone());
        task.insert(
            "initial_position_zr".to_string(),
            Value::Array(initial.clone()),
        );
        task.insert("clearance_radius_mm".to_string(), Value::from(clearance));
        task.insert("cutting".to_string(), Value::Object(cutting.clone()));
        if feature.get("side").and_then(Value::as_str) == Some("radial_wall") {
            let Some(approach) = _wall_approach_z(feature, &envelope) else {
                return _blocked(vec![blocker_feature(
                    "radial_wall_stock_side_unresolved",
                    feature_id_val(feature),
                )]);
            };
            task.insert("start_axial_mm".to_string(), Value::from(approach));
        } else {
            task.insert("start_radius_mm".to_string(), Value::from(env_radius));
        }
        operations.push(task);
    }

    let groove_clearance = env_radius + groove_spec["radial_clearance_mm"].as_f64().unwrap();
    let groove_initial = vec![
        Value::from(env_z_max + groove_spec["axial_clearance_mm"].as_f64().unwrap()),
        Value::from(groove_clearance),
    ];
    let mut groove_cutting = JsonMap::new();
    groove_cutting.insert("feed".to_string(), groove_spec["feed"].clone());
    groove_cutting.insert("rpm".to_string(), groove_spec["rpm"].clone());
    groove_cutting.insert(
        "radial_step_mm".to_string(),
        groove_spec["radial_step_mm"].clone(),
    );
    let ordered_grooves = py_sorted_by_key(
        grooves,
        |item| {
            (
                PyFloat(item["z0_mm"].as_f64().unwrap()),
                feature_id_str(item),
            )
        },
        false,
    );
    for feature in ordered_grooves {
        let mut op = JsonMap::new();
        op.insert("feature_id".to_string(), feature_id_val(feature));
        op.insert("strategy".to_string(), Value::String("groove".to_string()));
        op.insert("tool_id".to_string(), groove_spec["tool_id"].clone());
        op.insert("tool_code".to_string(), groove_spec["tool_code"].clone());
        op.insert("setup_id".to_string(), groove_spec["setup_id"].clone());
        op.insert(
            "initial_position_zr".to_string(),
            Value::Array(groove_initial.clone()),
        );
        op.insert(
            "clearance_radius_mm".to_string(),
            Value::from(groove_clearance),
        );
        op.insert("cutting".to_string(), Value::Object(groove_cutting.clone()));
        operations.push(op);
    }

    let mut part_cutting = JsonMap::new();
    part_cutting.insert("feed".to_string(), parting["feed"].clone());
    part_cutting.insert("rpm".to_string(), parting["rpm"].clone());
    let mut part_op = JsonMap::new();
    part_op.insert("feature_id".to_string(), feature_id_val(cutoff));
    part_op.insert("strategy".to_string(), Value::String("parting".to_string()));
    part_op.insert("tool_id".to_string(), parting["tool_id"].clone());
    part_op.insert("tool_code".to_string(), parting["tool_code"].clone());
    part_op.insert("setup_id".to_string(), parting["setup_id"].clone());
    part_op.insert("retained_z_sign".to_string(), Value::from(sign));
    part_op.insert(
        "retained_point_mm".to_string(),
        parting["retained_point_mm"].clone(),
    );
    part_op.insert(
        "initial_position_zr".to_string(),
        Value::Array(vec![
            Value::from(env_z_max + parting["axial_clearance_mm"].as_f64().unwrap()),
            Value::from(parting_clearance),
        ]),
    );
    part_op.insert(
        "clearance_radius_mm".to_string(),
        Value::from(parting_clearance),
    );
    part_op.insert("cutting".to_string(), Value::Object(part_cutting));
    operations.push(part_op);

    let hole = &constant[0];
    let mut drill_cutting = JsonMap::new();
    drill_cutting.insert("feed".to_string(), drilling["feed"].clone());
    drill_cutting.insert("rpm".to_string(), drilling["rpm"].clone());
    drill_cutting.insert("peck_mm".to_string(), drilling["peck_mm"].clone());
    let mut drill_op = JsonMap::new();
    drill_op.insert("feature_id".to_string(), feature_id_val(hole));
    drill_op.insert(
        "strategy".to_string(),
        Value::String("drilling".to_string()),
    );
    drill_op.insert("tool_id".to_string(), drilling["tool_id"].clone());
    drill_op.insert("tool_code".to_string(), drilling["tool_code"].clone());
    drill_op.insert("setup_id".to_string(), drilling["setup_id"].clone());
    drill_op.insert("approach_sign".to_string(), Value::from(drill_approach));
    drill_op.insert("clearance_mm".to_string(), drilling["clearance_mm"].clone());
    drill_op.insert("point_angle_deg".to_string(), Value::from(drill_angle));
    drill_op.insert(
        "initial_position_zr".to_string(),
        Value::Array(vec![
            Value::from(env_z_max + drilling["clearance_mm"].as_f64().unwrap()),
            Value::from(0.0),
        ]),
    );
    drill_op.insert("cutting".to_string(), Value::Object(drill_cutting));
    operations.push(drill_op);

    let park = |position: &Value| -> Value {
        let arr = position.as_array().unwrap();
        let mut linear = JsonMap::new();
        linear.insert("Z".to_string(), arr[0].clone());
        linear.insert("R".to_string(), arr[1].clone());
        let mut p = JsonMap::new();
        p.insert(
            "frame_id".to_string(),
            Value::String("original_spindle".to_string()),
        );
        p.insert("linear_mm".to_string(), Value::Object(linear));
        p.insert("rotary_deg".to_string(), Value::Object(JsonMap::new()));
        p.insert("spindle_phase_deg".to_string(), Value::Null);
        Value::Object(p)
    };
    for i in 1..operations.len() {
        if operations[i - 1]["tool_id"] == operations[i]["tool_id"] {
            continue;
        }
        let from_pos = park(&operations[i - 1]["initial_position_zr"]);
        let to_pos = park(&operations[i]["initial_position_zr"]);
        let mut trans = JsonMap::new();
        trans.insert(
            "kind".to_string(),
            Value::String("manual_stage_boundary".to_string()),
        );
        trans.insert("spindles_stopped".to_string(), Value::Bool(true));
        trans.insert(
            "enclosure_basis".to_string(),
            Value::String("declared_complete_tool_exchange_sweep".to_string()),
        );
        trans.insert("from_position".to_string(), from_pos);
        trans.insert("to_position".to_string(), to_pos);
        trans.insert(
            "tool_exchange_enclosure".to_string(),
            exchange_enclosure.clone(),
        );
        operations[i].insert("transition".to_string(), Value::Object(trans));
    }

    let op_order: Vec<Value> = operations.iter().map(|t| t["strategy"].clone()).collect();
    let planned_ids: Vec<Value> = owned.keys().cloned().map(Value::String).collect();
    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(true));
    out.insert(
        "operations".to_string(),
        Value::Array(operations.into_iter().map(Value::Object).collect()),
    );
    out.insert("planned_feature_ids".to_string(), Value::Array(planned_ids));
    out.insert("operation_order".to_string(), Value::Array(op_order));
    out.insert("blockers".to_string(), Value::Array(Vec::new()));
    out
}
