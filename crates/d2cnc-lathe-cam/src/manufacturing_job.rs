//! Read-only adapters from existing CAM results to a common accounting model.
//!
//! Ordered source-feature annotations are additive; planning, cutting, posting and
//! acceptance decisions stay with their executors. In particular, a digest of a stage record is
//! only lineage evidence, never a persisted or independently verified stock solid.

use std::collections::{BTreeSet, HashSet};
use std::sync::LazyLock;

use d2cnc_classifier::models::StepGeometry;
use sc_py::{py_sha256_hex, IndexMap, JsonMap, ScResult, Value};

use crate::cam_contracts::{
    ManufacturingJob, OperationNode, SetupRef, StockRef, TargetRef, VerificationEvidence,
    WorkRequirement, SCHEMA_VERSION,
};
use crate::material_regions::{extract_section_loops, validate_region_reconstruction};
use crate::resource_adapters::{build_resources, validate_resources};
use crate::turning_features::{recognize_bores, recognize_profile_features, recognize_recesses};
use crate::verification_evidence::{assess_completion, dependency_identity as digest};

fn value_is_truthy(v: Option<&Value>) -> bool {
    match v {
        None | Some(Value::Null) => false,
        Some(Value::Bool(b)) => *b,
        Some(Value::Number(n)) => n.as_f64().is_some_and(|x| x != 0.0),
        Some(Value::String(s)) => !s.is_empty(),
        Some(Value::Array(a)) => !a.is_empty(),
        Some(Value::Object(m)) => !m.is_empty(),
    }
}

fn opt_map<'a>(
    v: Option<&'a Value>,
    empty: &'a JsonMap<String, Value>,
) -> &'a JsonMap<String, Value> {
    v.and_then(Value::as_object).unwrap_or(empty)
}

fn opt_str_nonempty(v: Option<&Value>) -> Option<&str> {
    v.and_then(Value::as_str).filter(|s| !s.is_empty())
}

fn vec3_from_value(v: Option<&Value>, default: (f64, f64, f64)) -> (f64, f64, f64) {
    let Some(arr) = v.and_then(Value::as_array) else {
        return default;
    };
    if arr.len() < 3 {
        return default;
    }
    let f = |idx: usize| -> Option<f64> {
        let item = arr.get(idx)?;
        if item.is_boolean() {
            return None;
        }
        item.as_f64()
            .or_else(|| item.as_i64().map(|i| i as f64))
            .or_else(|| item.as_u64().map(|u| u as f64))
    };
    match (f(0), f(1), f(2)) {
        (Some(x), Some(y), Some(z)) => (x, y, z),
        _ => default,
    }
}

// py: lathe_cam/manufacturing_job.py::implementation_bindings @ 1bef1e404c92
pub fn implementation_bindings() -> IndexMap<String, String> {
    static CACHE: LazyLock<IndexMap<String, String>> = LazyLock::new(|| {
        let mut out = IndexMap::new();
        out.insert(
            "policy".to_string(),
            "76d4a4a02acb3179e776439bc2c4541264a68294fb79ff8b2072adc5477d9bbc".to_string(),
        );
        out.insert(
            "verifier".to_string(),
            "208d9835b4878b592920c61e6bac0a9d45b8c5c00e165e5129b81beb782d55a6".to_string(),
        );
        out
    });
    CACHE.clone()
}

// py: lathe_cam/manufacturing_job.py::_status @ a161d2d7039f
pub fn _status(record: &JsonMap<String, Value>, passed: Option<bool>) -> String {
    if passed == Some(true) || (passed.is_none() && record.get("ok") == Some(&Value::Bool(true))) {
        return "passed".to_string();
    }
    if value_is_truthy(record.get("verification_timeout"))
        || record.get("verification_verdict").and_then(Value::as_str) == Some("timeout")
    {
        return "timeout".to_string();
    }
    if let Some(st) = record.get("status").and_then(Value::as_str) {
        if matches!(st, "unresolved" | "not_evaluated" | "timeout") {
            return st.to_string();
        }
    }
    if !record.is_empty() {
        "failed".to_string()
    } else {
        "not_evaluated".to_string()
    }
}

// py: lathe_cam/manufacturing_job.py::_evidence @ 7a6f774d95d2
#[allow(clippy::too_many_arguments)]
pub fn _evidence(
    job: &mut ManufacturingJob,
    eid: &str,
    kind: &str,
    scope: &str,
    scope_id: &str,
    record: &JsonMap<String, Value>,
    source: &str,
    passed: Option<bool>,
    requirements: &[String],
    operations: &[String],
    artifacts: Option<&Value>,
) -> String {
    let key = format!("{scope}:{scope_id}");
    let record_key = format!("record:{eid}");
    let record_val = Value::Object(record.clone());
    let record_digest = digest(&record_val);
    job.bindings
        .insert(record_key.clone(), record_digest.clone());
    let mut keys = vec![
        "target".to_string(),
        "policy".to_string(),
        "verifier".to_string(),
        key,
        record_key,
    ];
    if kind == "nc_agreement" {
        let artifact_key = format!("nc:{eid}");
        let art_val = artifacts.cloned().unwrap_or(Value::Null);
        job.bindings.insert(artifact_key.clone(), digest(&art_val));
        keys.push(artifact_key);
    }
    let mut bindings = IndexMap::new();
    for k in keys {
        if let Some(v) = job.bindings.get(&k) {
            bindings.insert(k, v.clone());
        }
    }
    let evidence = VerificationEvidence {
        evidence_id: eid.to_string(),
        kind: kind.to_string(),
        scope: scope.to_string(),
        scope_id: scope_id.to_string(),
        status: _status(record, passed),
        bindings,
        requirement_ids: requirements.to_vec(),
        operation_ids: operations.to_vec(),
        source_path: source.to_string(),
        source_record_sha256: record_digest,
        basis: "legacy_aggregate_result; no new geometric verification".to_string(),
    };
    job.evidence.push(evidence);
    eid.to_string()
}

// py: lathe_cam/manufacturing_job.py::_requirements @ f35866a2bf61
pub fn _requirements(job: &mut ManufacturingJob, payload: &JsonMap<String, Value>) {
    let empty = JsonMap::new();
    let profile = opt_map(payload.get("profile"), &empty);
    let handoff = opt_map(payload.get("handoff"), &empty);
    let config = opt_map(payload.get("thread_configuration"), &empty);

    let mut known: HashSet<String> = HashSet::new();
    let mut accounted: BTreeSet<i64> = BTreeSet::new();
    let mut thread_faces: BTreeSet<i64> = BTreeSet::new();
    let mut config_region_ids: HashSet<String> = HashSet::new();
    if let Some(regions) = config.get("regions").and_then(Value::as_array) {
        for region_val in regions {
            let Some(region) = region_val.as_object() else {
                continue;
            };
            if let Some(rid) = region.get("region_id").and_then(Value::as_str) {
                config_region_ids.insert(rid.to_string());
            }
            if let Some(fids) = region.get("face_ids").and_then(Value::as_array) {
                for fid in fids.iter().filter_map(Value::as_i64) {
                    thread_faces.insert(fid);
                }
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn add_req(
        job: &mut ManufacturingJob,
        known: &mut HashSet<String>,
        accounted: &mut BTreeSet<i64>,
        rid: String,
        kind: &str,
        capability: &str,
        scope: &str,
        faces: Vec<i64>,
        recognition: &str,
        reason: &str,
    ) {
        if !known.insert(rid.clone()) {
            return;
        }
        let unique: BTreeSet<i64> = faces.into_iter().collect();
        for &fid in &unique {
            accounted.insert(fid);
        }
        job.requirements.push(WorkRequirement {
            requirement_id: rid,
            kind: kind.to_string(),
            capability: capability.to_string(),
            scope: scope.to_string(),
            source_face_ids: unique.into_iter().collect(),
            recognition: recognition.to_string(),
            reason: reason.to_string(),
            required_for_complete_part: true,
        });
    }

    if let Some(features) = payload.get("features").and_then(Value::as_array) {
        for feat_val in features {
            let Some(feature) = feat_val.as_object() else {
                continue;
            };
            let state = feature.get("status").and_then(Value::as_str).unwrap_or("");
            let is_unresolved = matches!(state, "unsupported" | "unresolved");
            let fid = feature
                .get("feature_id")
                .and_then(Value::as_str)
                .unwrap_or("");
            let kind = feature.get("kind").and_then(Value::as_str).unwrap_or("");
            let faces: Vec<i64> = feature
                .get("source_face_ids")
                .and_then(Value::as_array)
                .map(|a| a.iter().filter_map(Value::as_i64).collect())
                .unwrap_or_default();
            let reason = feature
                .get("metadata")
                .and_then(Value::as_object)
                .and_then(|m| m.get("reason"))
                .filter(|v| value_is_truthy(Some(v)))
                .map(|v| match v {
                    Value::String(s) => s.clone(),
                    other => other.to_string(),
                })
                .unwrap_or_default();
            add_req(
                job,
                &mut known,
                &mut accounted,
                format!("feature:{fid}"),
                kind,
                if is_unresolved {
                    "unresolved"
                } else {
                    "turning"
                },
                "final_geometry",
                faces,
                if is_unresolved {
                    "unresolved"
                } else {
                    "recognized"
                },
                &reason,
            );
        }
    }

    if let Some(regions) = config.get("regions").and_then(Value::as_array) {
        for region_val in regions {
            let Some(region) = region_val.as_object() else {
                continue;
            };
            let rid = region
                .get("region_id")
                .and_then(Value::as_str)
                .unwrap_or("");
            let faces: Vec<i64> = region
                .get("face_ids")
                .and_then(Value::as_array)
                .map(|a| a.iter().filter_map(Value::as_i64).collect())
                .unwrap_or_default();
            let scope = format!("thread:{rid}");
            add_req(
                job,
                &mut known,
                &mut accounted,
                format!("thread:{rid}"),
                "thread_finish",
                "synchronized_threading",
                &scope,
                faces.clone(),
                "recognized",
                "Full thread geometry requires evidence beyond successful rough removal.",
            );
            add_req(
                job,
                &mut known,
                &mut accounted,
                format!("thread-ends:{rid}"),
                "thread_ends",
                "thread_termination",
                &scope,
                faces,
                "recognized",
                "Modeled terminations and retained end material remain required.",
            );
        }
    }

    if let Some(cands) = profile
        .get("turning_surface_candidates")
        .and_then(Value::as_array)
    {
        for row_val in cands {
            let Some(row) = row_val.as_object() else {
                continue;
            };
            let Some(fid) = row.get("face_id").and_then(Value::as_i64) else {
                continue;
            };
            if !thread_faces.contains(&fid) {
                add_req(
                    job,
                    &mut known,
                    &mut accounted,
                    format!("turning-face:{fid}"),
                    "turning_candidate",
                    "turning",
                    "final_geometry",
                    vec![fid],
                    "recognized",
                    "",
                );
            }
        }
    }

    let excluded_iter = profile
        .get("excluded_geometry")
        .and_then(Value::as_array)
        .into_iter()
        .flatten();
    let unresolved_iter = profile
        .get("unresolved_geometry")
        .and_then(Value::as_array)
        .into_iter()
        .flatten();
    for row_val in excluded_iter.chain(unresolved_iter) {
        let Some(row) = row_val.as_object() else {
            continue;
        };
        let Some(fid) = row.get("face_id").and_then(Value::as_i64) else {
            continue;
        };
        if thread_faces.contains(&fid)
            || row.get("category").and_then(Value::as_str) == Some("topology")
        {
            continue;
        }
        let reason = row
            .get("reason")
            .and_then(Value::as_str)
            .unwrap_or("Geometry requires a supported strategy.");
        add_req(
            job,
            &mut known,
            &mut accounted,
            format!("unresolved-face:{fid}"),
            "unresolved_geometry",
            "unresolved",
            "final_geometry",
            vec![fid],
            "unresolved",
            reason,
        );
    }

    if let Some(rem_ops) = handoff
        .get("remaining_operations")
        .and_then(Value::as_array)
    {
        for (index, row_val) in rem_ops.iter().enumerate() {
            let Some(row) = row_val.as_object() else {
                continue;
            };
            if let Some(rid) = row.get("region_id").and_then(Value::as_str) {
                if config_region_ids.contains(rid) {
                    continue;
                }
            }
            let faces: Vec<i64> = if let Some(arr) = row
                .get("face_ids")
                .and_then(Value::as_array)
                .filter(|a| !a.is_empty())
            {
                arr.iter().filter_map(Value::as_i64).collect()
            } else if let Some(fid) = row.get("face_id").and_then(Value::as_i64) {
                vec![fid]
            } else {
                Vec::new()
            };
            if !faces.is_empty() && faces.iter().all(|fid| thread_faces.contains(fid)) {
                continue;
            }
            let reason = opt_str_nonempty(row.get("reason"))
                .or_else(|| opt_str_nonempty(row.get("required_operation")))
                .unwrap_or("Remaining manufacturing work.");
            add_req(
                job,
                &mut known,
                &mut accounted,
                format!("remaining:{index}"),
                "remaining_operation",
                "unresolved",
                "final_geometry",
                faces,
                "unresolved",
                reason,
            );
        }
    }

    let topology: BTreeSet<i64> = profile
        .get("excluded_geometry")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_object)
        .filter(|r| r.get("category").and_then(Value::as_str) == Some("topology"))
        .filter_map(|r| r.get("face_id").and_then(Value::as_i64))
        .collect();
    let covered_by_profile: BTreeSet<i64> =
        if profile.get("complete_part_geometry_verified") == Some(&Value::Bool(true)) {
            job.target.source_face_ids.iter().copied().collect()
        } else {
            BTreeSet::new()
        };
    let source_set: BTreeSet<i64> = job.target.source_face_ids.iter().copied().collect();
    let unaccounted: Vec<i64> = source_set
        .iter()
        .copied()
        .filter(|fid| {
            !accounted.contains(fid) && !topology.contains(fid) && !covered_by_profile.contains(fid)
        })
        .collect();
    for fid in unaccounted {
        add_req(
            job,
            &mut known,
            &mut accounted,
            format!("unaccounted-face:{fid}"),
            "unaccounted_geometry",
            "unresolved",
            "final_geometry",
            vec![fid],
            "unresolved",
            "The current extractors have not accounted for this original face.",
        );
    }

    if job.requirements.is_empty() || job.target.body_count != 1 {
        add_req(
            job,
            &mut known,
            &mut accounted,
            "unresolved-part".to_string(),
            "unresolved_geometry",
            "unresolved",
            "whole_part",
            Vec::new(),
            "unresolved",
            "One selected, accounted-for solid is required.",
        );
    }

    let mut accounting = JsonMap::new();
    accounting.insert(
        "source_face_ids".to_string(),
        Value::Array(
            job.target
                .source_face_ids
                .iter()
                .copied()
                .map(Value::from)
                .collect(),
        ),
    );
    accounting.insert(
        "requirement_face_ids".to_string(),
        Value::Array(accounted.iter().copied().map(Value::from).collect()),
    );
    accounting.insert(
        "topology_only_face_ids".to_string(),
        Value::Array(topology.iter().copied().map(Value::from).collect()),
    );
    accounting.insert(
        "whole_profile_coverage_face_ids".to_string(),
        Value::Array(
            covered_by_profile
                .iter()
                .copied()
                .map(Value::from)
                .collect(),
        ),
    );
    accounting.insert(
        "note".to_string(),
        Value::String(
            "Topology accounting and profile coverage are not machining-completion evidence."
                .to_string(),
        ),
    );
    job.face_accounting = accounting;
}

// py: lathe_cam/manufacturing_job.py::adapt_conventional_result @ 19e76ab37290
pub fn adapt_conventional_result(job: &mut ManufacturingJob, payload: &JsonMap<String, Value>) {
    let empty = JsonMap::new();
    let plan = opt_map(payload.get("process_plan"), &empty);
    let ir = opt_map(payload.get("toolpath_ir"), &empty);
    let ops: Vec<&JsonMap<String, Value>> = plan
        .get("operations")
        .and_then(Value::as_array)
        .map(|a| a.iter().filter_map(Value::as_object).collect())
        .unwrap_or_default();
    let mut groups: IndexMap<String, &JsonMap<String, Value>> = IndexMap::new();
    if let Some(pgs) = ir.get("pass_groups").and_then(Value::as_array) {
        for g in pgs.iter().filter_map(Value::as_object) {
            if let Some(op_id) = g.get("op_id").and_then(Value::as_str) {
                groups.insert(op_id.to_string(), g);
            }
        }
    }
    let states = opt_map(ir.get("stock_states"), &empty);
    let verification = opt_map(payload.get("verification"), &empty);
    let checks = opt_map(verification.get("results"), &empty);
    let replay = checks
        .get("stock_replay")
        .filter(|v| value_is_truthy(Some(v)))
        .and_then(Value::as_object)
        .or_else(|| {
            ir.get("stock_replay")
                .filter(|v| value_is_truthy(Some(v)))
                .and_then(Value::as_object)
        })
        .unwrap_or(&empty);
    let sid = "turning:setup";
    if let Some(setup_val) = plan.get("setup").filter(|v| value_is_truthy(Some(v))) {
        job.setups.push(SetupRef {
            setup_id: sid.to_string(),
            frame_id: "turning_spindle".to_string(),
            definition_sha256: digest(setup_val),
            source_path: "process_plan.setup".to_string(),
            basis: "legacy_declared_setup".to_string(),
        });
    }
    let mut stage_input = JsonMap::new();
    stage_input.insert(
        "target".to_string(),
        Value::String(job.target.source_sha256.clone()),
    );
    stage_input.insert("plan".to_string(), Value::Object(plan.clone()));
    stage_input.insert("ir".to_string(), Value::Object(ir.clone()));
    stage_input.insert(
        "offsets".to_string(),
        payload
            .get("resolved_offsets")
            .cloned()
            .unwrap_or(Value::Null),
    );
    let stage_digest = digest(&Value::Object(stage_input));
    job.bindings
        .insert("stage:turning".to_string(), stage_digest.clone());

    let mut requirement_ids: HashSet<String> = job
        .requirements
        .iter()
        .map(|r| r.requirement_id.clone())
        .collect();
    let mut stock_ids: HashSet<String> = HashSet::new();
    let mut last_committed: Option<String> = None;

    for (index, row) in ops.iter().enumerate() {
        let op_id = row.get("op_id").and_then(Value::as_str).unwrap_or("");
        let oid = format!("turning:{op_id}");
        let group = groups.get(op_id).copied().unwrap_or(&empty);
        let before = group.get("stock_before_id").and_then(Value::as_str);
        let after = group.get("stock_after_id").and_then(Value::as_str);
        let committed = value_is_truthy(replay.get("ok"))
            && before.is_some_and(|b| states.contains_key(b))
            && after.is_some_and(|a| states.contains_key(a));
        if committed {
            let b_id = before.unwrap();
            let a_id = after.unwrap();
            for (stock_id, producer) in [(b_id, last_committed.clone()), (a_id, Some(oid.clone()))]
            {
                let key = format!("turning:{stock_id}");
                if stock_ids.insert(key.clone()) {
                    job.stocks.push(StockRef {
                        stock_id: key,
                        representation: "rz_regions".to_string(),
                        frame_id: "turning_spindle".to_string(),
                        producer_id: producer,
                        identity_sha256: Some(digest(&states[stock_id])),
                        identity_basis: "serialized_rz_stock".to_string(),
                        committed: true,
                        retained_component: "unresolved".to_string(),
                        source_path: format!("toolpath_ir.stock_states.{stock_id}"),
                    });
                }
            }
        }
        let mut refs: Vec<String> = Vec::new();
        if let Some(fids) = row.get("feature_ids").and_then(Value::as_array) {
            for fid in fids.iter().filter_map(Value::as_str) {
                let rid = format!("feature:{fid}");
                if requirement_ids.insert(rid.clone()) {
                    job.requirements.push(WorkRequirement {
                        requirement_id: rid.clone(),
                        kind: "operation_requirement".to_string(),
                        capability: "unresolved".to_string(),
                        scope: "final_geometry".to_string(),
                        source_face_ids: Vec::new(),
                        recognition: "unresolved".to_string(),
                        reason: "Operation references a feature absent from extraction."
                            .to_string(),
                        required_for_complete_part: true,
                    });
                }
                refs.push(rid);
            }
        }
        let tool = opt_map(row.get("assembly"), &empty);
        let role = opt_str_nonempty(tool.get("role"))
            .or_else(|| row.get("operation").and_then(Value::as_str))
            .unwrap_or("unresolved");
        let prereqs: Vec<String> = row
            .get("prerequisites")
            .and_then(Value::as_array)
            .map(|a| {
                a.iter()
                    .filter_map(Value::as_str)
                    .map(|p| format!("turning:{p}"))
                    .collect()
            })
            .unwrap_or_default();
        let setup_ids = if !job.setups.is_empty() {
            vec![sid.to_string()]
        } else {
            Vec::new()
        };
        let tool_refs = if let Some(asm_id) = opt_str_nonempty(tool.get("assembly_id")) {
            vec![format!("{asm_id}:{}", digest(&Value::Object(tool.clone())))]
        } else {
            Vec::new()
        };
        let status = if committed {
            "committed"
        } else if !group.is_empty() && !replay.is_empty() {
            "failed"
        } else {
            "not_evaluated"
        };
        let node = OperationNode {
            operation_id: oid.clone(),
            strategy_id: format!("legacy:{role}"),
            stage_id: "turning".to_string(),
            requirement_ids: refs,
            prerequisites: prereqs,
            setup_ids,
            tool_refs,
            stock_before_id: if committed {
                before.map(|b| format!("turning:{b}"))
            } else {
                None
            },
            stock_after_id: if committed {
                after.map(|a| format!("turning:{a}"))
            } else {
                None
            },
            status: status.to_string(),
            branch_id: "selected".to_string(),
            evidence_ids: vec!["turning:replay".to_string()],
            source_path: format!("process_plan.operations[{index}]"),
        };
        job.operations.push(node);
        job.selected_sequence.push(oid.clone());
        if committed {
            last_committed = Some(oid);
        }
    }

    let seq_snapshot = job.selected_sequence.clone();
    _evidence(
        job,
        "turning:replay",
        "cutting_replay",
        "stage",
        "turning",
        replay,
        "verification.results.stock_replay",
        None,
        &[],
        &seq_snapshot,
        None,
    );

    let mut whole_input = JsonMap::new();
    whole_input.insert("stage".to_string(), Value::String(stage_digest));
    whole_input.insert(
        "target".to_string(),
        serde_json::to_value(&job.target).unwrap_or(Value::Null),
    );
    whole_input.insert(
        "requirements".to_string(),
        Value::Array(
            job.requirements
                .iter()
                .map(|r| serde_json::to_value(r).unwrap_or(Value::Null))
                .collect(),
        ),
    );
    job.bindings.insert(
        "whole_part:part".to_string(),
        digest(&Value::Object(whole_input)),
    );

    let profile = opt_map(payload.get("profile"), &empty);
    let geometry_ok = value_is_truthy(profile.get("complete_part_geometry_verified"))
        && value_is_truthy(
            checks
                .get("finished_part_vs_step")
                .and_then(Value::as_object)
                .and_then(|m| m.get("ok")),
        )
        && value_is_truthy(
            checks
                .get("finished_part_vs_target")
                .and_then(Value::as_object)
                .and_then(|m| m.get("ok")),
        )
        && value_is_truthy(
            checks
                .get("teaching_geometric_verification")
                .and_then(Value::as_object)
                .and_then(|m| m.get("ok")),
        )
        && value_is_truthy(replay.get("ok"));

    let mut geom_record = JsonMap::new();
    for k in [
        "finished_part_vs_step",
        "finished_part_vs_target",
        "teaching_geometric_verification",
    ] {
        geom_record.insert(k.to_string(), checks.get(k).cloned().unwrap_or(Value::Null));
    }
    let recognized_reqs: Vec<String> = job
        .requirements
        .iter()
        .filter(|r| r.recognition == "recognized")
        .map(|r| r.requirement_id.clone())
        .collect();
    _evidence(
        job,
        "part:geometry",
        "finished_geometry",
        "whole_part",
        "part",
        &geom_record,
        "verification.results",
        Some(geometry_ok),
        &recognized_reqs,
        &seq_snapshot,
        None,
    );

    let gcode = opt_map(payload.get("gcode"), &empty);
    let nc = opt_map(gcode.get("nc_verification"), &empty);
    let nc_ok = value_is_truthy(nc.get("ok")) && value_is_truthy(gcode.get("ok"));
    _evidence(
        job,
        "part:nc",
        "nc_agreement",
        "whole_part",
        "part",
        nc,
        "gcode.nc_verification",
        Some(nc_ok),
        &[],
        &seq_snapshot,
        gcode.get("gcode"),
    );

    job.limitations.push(
        "Conventional operation execution is supported by aggregate stage replay, not individual operation certificates."
            .to_string(),
    );
}

// py: lathe_cam/manufacturing_job.py::adapt_preparation_thread_result @ 54e71ad665d2
pub fn adapt_preparation_thread_result(
    job: &mut ManufacturingJob,
    payload: &JsonMap<String, Value>,
) {
    let empty = JsonMap::new();
    let prep = opt_map(payload.get("preparation_execution"), &empty);
    let threading = opt_map(payload.get("thread_execution"), &empty);
    let contract = opt_map(prep.get("contract"), &empty);
    let frame = "original_spindle";
    let mut setup_ids: Vec<String> = Vec::new();
    if let Some(setups) = contract.get("setups").and_then(Value::as_array) {
        let basis = contract
            .get("basis")
            .and_then(Value::as_str)
            .unwrap_or("legacy_declared_setup");
        for (index, setup) in setups.iter().enumerate() {
            let sid = format!("preparation:setup:{index}");
            setup_ids.push(sid.clone());
            job.setups.push(SetupRef {
                setup_id: sid,
                frame_id: frame.to_string(),
                definition_sha256: digest(setup),
                source_path: format!("preparation_execution.contract.setups[{index}]"),
                basis: basis.to_string(),
            });
        }
    }

    let mut prep_stage = JsonMap::new();
    prep_stage.insert(
        "source".to_string(),
        Value::String(job.target.source_sha256.clone()),
    );
    prep_stage.insert("contract".to_string(), Value::Object(contract.clone()));
    prep_stage.insert(
        "ir".to_string(),
        prep.get("ir").cloned().unwrap_or(Value::Null),
    );
    prep_stage.insert(
        "target".to_string(),
        prep.get("target_sha256").cloned().unwrap_or(Value::Null),
    );
    let prep_digest = digest(&Value::Object(prep_stage));
    job.bindings
        .insert("stage:preparation".to_string(), prep_digest.clone());

    let raw = contract.get("stock").filter(|v| !v.is_null());
    let replay = opt_map(prep.get("replay"), &empty);
    let prep_ok = value_is_truthy(prep.get("simulation_eligible"))
        && value_is_truthy(replay.get("ok"))
        && raw.is_some();
    let mut previous: Option<String> = None;
    let mut current: Option<String> = None;

    if let Some(raw_val) = raw {
        job.stocks.push(StockRef {
            stock_id: "preparation:incoming".to_string(),
            representation: "declared_blank".to_string(),
            frame_id: frame.to_string(),
            producer_id: None,
            identity_sha256: Some(digest(raw_val)),
            identity_basis: "declared_initial_stock".to_string(),
            committed: true,
            retained_component: "unresolved".to_string(),
            source_path: "preparation_execution.contract.stock".to_string(),
        });
    }
    if prep_ok {
        let out_id = "preparation:out".to_string();
        let final_regions = replay.get("final_regions").cloned().unwrap_or(Value::Null);
        job.stocks.push(StockRef {
            stock_id: out_id.clone(),
            representation: "rz_regions".to_string(),
            frame_id: frame.to_string(),
            producer_id: Some("preparation".to_string()),
            identity_sha256: Some(digest(&final_regions)),
            identity_basis: "serialized_rz_stock".to_string(),
            committed: true,
            retained_component: "unresolved".to_string(),
            source_path: "preparation_execution.replay.final_regions".to_string(),
        });
        current = Some(out_id);
        previous = Some("preparation".to_string());
    }

    let mut sorted_tools: Vec<(&String, &Value)> = contract
        .get("tools")
        .and_then(Value::as_object)
        .map(|m| m.iter().collect())
        .unwrap_or_default();
    sorted_tools.sort_by(|a, b| a.0.cmp(b.0));
    let tool_refs: Vec<String> = sorted_tools
        .into_iter()
        .map(|(k, v)| format!("{k}:{}", digest(v)))
        .collect();
    let prep_status = if prep_ok {
        "committed"
    } else if !replay.is_empty() {
        "failed"
    } else {
        "not_evaluated"
    };
    job.operations.push(OperationNode {
        operation_id: "preparation".to_string(),
        strategy_id: "legacy:pre_cut_blank_two_grips".to_string(),
        stage_id: "preparation".to_string(),
        requirement_ids: Vec::new(),
        prerequisites: Vec::new(),
        setup_ids: setup_ids.clone(),
        tool_refs,
        stock_before_id: raw.map(|_| "preparation:incoming".to_string()),
        stock_after_id: current.clone(),
        status: prep_status.to_string(),
        branch_id: "selected".to_string(),
        evidence_ids: vec!["preparation:replay".to_string()],
        source_path: "preparation_execution".to_string(),
    });
    job.selected_sequence.push("preparation".to_string());

    let prep_ops = vec!["preparation".to_string()];
    _evidence(
        job,
        "preparation:replay",
        "cutting_replay",
        "stage",
        "preparation",
        replay,
        "preparation_execution.replay",
        Some(prep_ok),
        &[],
        &prep_ops,
        None,
    );
    let prep_nc = opt_map(prep.get("nc_verification"), &empty);
    _evidence(
        job,
        "preparation:nc",
        "nc_agreement",
        "stage",
        "preparation",
        prep_nc,
        "preparation_execution.nc_verification",
        None,
        &[],
        &prep_ops,
        prep.get("nc"),
    );

    let commits: HashSet<(Option<String>, Option<String>)> = threading
        .get("stock_stages")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_object)
        .map(|row| {
            (
                row.get("region_id")
                    .and_then(Value::as_str)
                    .map(str::to_string),
                row.get("stage").and_then(Value::as_str).map(str::to_string),
            )
        })
        .collect();

    if let Some(regions) = threading.get("regions").and_then(Value::as_array) {
        for (index, region_val) in regions.iter().enumerate() {
            let Some(region) = region_val.as_object() else {
                continue;
            };
            let rid = region
                .get("region_id")
                .and_then(Value::as_str)
                .unwrap_or("");
            let blank = opt_map(region.get("local_preparation"), &empty);
            let stage = format!("thread:{rid}");
            let root = format!("thread_execution.regions[{index}]");
            // Bind to executable inputs, not global thread configuration: preparation
            // evidence stays current when only subsequent threading inputs change.
            let incoming_identity = current.as_deref().and_then(|cid| {
                job.stocks
                    .iter()
                    .find(|s| s.stock_id == cid)
                    .and_then(|s| s.identity_sha256.clone())
            });
            let mut stage_obj = JsonMap::new();
            stage_obj.insert(
                "incoming".to_string(),
                current
                    .as_ref()
                    .map(|s| Value::String(s.clone()))
                    .unwrap_or(Value::Null),
            );
            stage_obj.insert(
                "incoming_identity".to_string(),
                incoming_identity.map(Value::String).unwrap_or(Value::Null),
            );
            stage_obj.insert(
                "preparation".to_string(),
                Value::String(prep_digest.clone()),
            );
            stage_obj.insert(
                "tool".to_string(),
                region.get("thread_tool").cloned().unwrap_or(Value::Null),
            );
            stage_obj.insert(
                "motion".to_string(),
                region.get("candidate_ir").cloned().unwrap_or(Value::Null),
            );
            stage_obj.insert(
                "local_preparation".to_string(),
                Value::Object(blank.clone()),
            );
            stage_obj.insert(
                "finishing_motion".to_string(),
                region
                    .get("finishing")
                    .and_then(Value::as_object)
                    .and_then(|f| f.get("candidate_ir"))
                    .cloned()
                    .unwrap_or(Value::Null),
            );
            stage_obj.insert(
                "geometry".to_string(),
                region
                    .get("geometry_parameters")
                    .cloned()
                    .unwrap_or(Value::Null),
            );
            job.bindings
                .insert(format!("stage:{stage}"), digest(&Value::Object(stage_obj)));

            let finishing = opt_map(region.get("finishing"), &empty);
            let local_op_stage = blank
                .get("operation")
                .and_then(Value::as_str)
                .map(str::to_string);
            let local_committed = commits.contains(&(Some(rid.to_string()), local_op_stage));
            let rough_record = opt_map(region.get("replay"), &empty);
            let rough_committed =
                commits.contains(&(Some(rid.to_string()), Some("thread_removal".to_string())));
            let finish_record = opt_map(finishing.get("replay"), &empty);
            let finish_committed = commits
                .contains(&(Some(rid.to_string()), Some("thread_finishing".to_string())))
                && finishing.get("committed") == Some(&Value::Bool(true));

            let substeps: [(&str, &JsonMap<String, Value>, bool, String); 3] = [
                (
                    "local",
                    blank,
                    local_committed,
                    format!("{root}.local_preparation"),
                ),
                (
                    "rough",
                    rough_record,
                    rough_committed,
                    format!("{root}.replay"),
                ),
                (
                    "finish",
                    finish_record,
                    finish_committed,
                    format!("{root}.finishing.replay"),
                ),
            ];
            for (suffix, record, committed, source) in substeps {
                if suffix == "finish" && !value_is_truthy(region.get("finishing")) {
                    continue;
                }
                let oid = format!("{stage}:{suffix}");
                let good = committed && value_is_truthy(record.get("ok")) && current.is_some();
                let out = if good {
                    Some(format!("{oid}:out"))
                } else {
                    None
                };
                let before = current.clone();
                // Keep failed candidate motion in the graph; it never changes current.
                let prerequisites = if suffix == "rough" {
                    vec![format!("{stage}:local")]
                } else if suffix == "finish" {
                    vec![format!("{stage}:rough")]
                } else {
                    vec![previous
                        .clone()
                        .unwrap_or_else(|| "preparation".to_string())]
                };
                if let Some(ref out_id) = out {
                    let mut stock_record = JsonMap::new();
                    stock_record.insert(
                        "incoming".to_string(),
                        before
                            .as_ref()
                            .map(|s| Value::String(s.clone()))
                            .unwrap_or(Value::Null),
                    );
                    stock_record.insert("stage".to_string(), Value::String(oid.clone()));
                    stock_record.insert(
                        "history".to_string(),
                        record.get("history").cloned().unwrap_or(Value::Null),
                    );
                    stock_record.insert(
                        "final_volume_mm3".to_string(),
                        record
                            .get("final_volume_mm3")
                            .cloned()
                            .unwrap_or(Value::Null),
                    );
                    job.stocks.push(StockRef {
                        stock_id: out_id.clone(),
                        representation: "brep_replay_reference".to_string(),
                        frame_id: frame.to_string(),
                        producer_id: Some(oid.clone()),
                        identity_sha256: Some(digest(&Value::Object(stock_record))),
                        identity_basis: "replay_record_only_not_brep_checksum".to_string(),
                        committed: true,
                        retained_component: "unresolved".to_string(),
                        source_path: source.clone(),
                    });
                }
                let sid_opt = blank
                    .get("setup")
                    .filter(|v| !v.is_boolean())
                    .and_then(Value::as_i64);
                let op_setups = match sid_opt {
                    Some(idx) if idx >= 0 && (idx as usize) < setup_ids.len() => {
                        vec![setup_ids[idx as usize].clone()]
                    }
                    _ => Vec::new(),
                };
                let refs: Vec<String> = job
                    .requirements
                    .iter()
                    .filter(|r| r.scope == stage)
                    .map(|r| r.requirement_id.clone())
                    .collect();
                let tool = if suffix == "local" {
                    opt_str_nonempty(blank.get("assembly_id"))
                } else {
                    opt_str_nonempty(
                        region
                            .get("thread_tool")
                            .and_then(Value::as_object)
                            .and_then(|t| t.get("assembly_id")),
                    )
                };
                let strategy_name = if suffix == "local" {
                    blank
                        .get("operation")
                        .and_then(Value::as_str)
                        .unwrap_or("local_preparation")
                        .to_string()
                } else {
                    format!("synchronized_thread_{suffix}")
                };
                let op_status = if good {
                    "committed"
                } else if !record.is_empty() {
                    "failed"
                } else {
                    "not_evaluated"
                };
                job.operations.push(OperationNode {
                    operation_id: oid.clone(),
                    strategy_id: format!("legacy:{strategy_name}"),
                    stage_id: stage.clone(),
                    requirement_ids: refs,
                    prerequisites,
                    setup_ids: op_setups,
                    tool_refs: tool.map(|t| vec![t.to_string()]).unwrap_or_default(),
                    stock_before_id: before,
                    stock_after_id: out.clone(),
                    status: op_status.to_string(),
                    branch_id: "selected".to_string(),
                    evidence_ids: vec![format!("{oid}:replay")],
                    source_path: source.clone(),
                });
                job.selected_sequence.push(oid.clone());
                let op_list = vec![oid.clone()];
                _evidence(
                    job,
                    &format!("{oid}:replay"),
                    "cutting_replay",
                    "stage",
                    &stage,
                    record,
                    &source,
                    Some(good),
                    &[],
                    &op_list,
                    None,
                );
                if good {
                    current = out;
                    previous = Some(oid);
                }
            }
            // Regional comparison is deliberately not promoted to whole-thread proof:
            // existing owned windows can exclude runout and reserved end material.
            let target_cmp = opt_map(region.get("target_comparison"), &empty);
            _evidence(
                job,
                &format!("{stage}:region"),
                "regional_geometry",
                "stage",
                &stage,
                target_cmp,
                &format!("{root}.target_comparison"),
                None,
                &[],
                &[],
                None,
            );
            let reg_nc = opt_map(region.get("nc_verification"), &empty);
            _evidence(
                job,
                &format!("{stage}:nc"),
                "nc_agreement",
                "stage",
                &stage,
                reg_nc,
                &format!("{root}.nc_verification"),
                None,
                &[],
                &[],
                region.get("nc"),
            );
        }
    }

    let mut stages_map = JsonMap::new();
    for (k, v) in &job.bindings {
        if k.starts_with("stage:") {
            stages_map.insert(k.clone(), Value::String(v.clone()));
        }
    }
    let final_stock_identity = current.as_deref().and_then(|cid| {
        job.stocks
            .iter()
            .find(|s| s.stock_id == cid)
            .and_then(|s| s.identity_sha256.clone())
    });
    let mut whole_obj = JsonMap::new();
    whole_obj.insert("stages".to_string(), Value::Object(stages_map));
    whole_obj.insert(
        "final_stock".to_string(),
        current
            .as_ref()
            .map(|s| Value::String(s.clone()))
            .unwrap_or(Value::Null),
    );
    whole_obj.insert(
        "final_stock_identity".to_string(),
        final_stock_identity
            .map(Value::String)
            .unwrap_or(Value::Null),
    );
    whole_obj.insert(
        "target".to_string(),
        serde_json::to_value(&job.target).unwrap_or(Value::Null),
    );
    whole_obj.insert(
        "requirements".to_string(),
        Value::Array(
            job.requirements
                .iter()
                .map(|r| serde_json::to_value(r).unwrap_or(Value::Null))
                .collect(),
        ),
    );
    job.bindings.insert(
        "whole_part:part".to_string(),
        digest(&Value::Object(whole_obj)),
    );

    let final_cmp = opt_map(threading.get("final_target_comparison"), &empty);
    let regions_arr = threading.get("regions").and_then(Value::as_array);
    let all_regions_finished = regions_arr.is_some_and(|arr| {
        !arr.is_empty()
            && arr.iter().all(|r| {
                r.as_object().and_then(|m| m.get("thread_finished")) == Some(&Value::Bool(true))
            })
    });
    let geometry_ok = value_is_truthy(final_cmp.get("ok"))
        && threading.get("complete_part_verified") == Some(&Value::Bool(true))
        && all_regions_finished;

    let recognized_reqs: Vec<String> = job
        .requirements
        .iter()
        .filter(|r| r.recognition == "recognized")
        .map(|r| r.requirement_id.clone())
        .collect();
    let seq_snapshot = job.selected_sequence.clone();
    _evidence(
        job,
        "part:geometry",
        "finished_geometry",
        "whole_part",
        "part",
        final_cmp,
        "thread_execution.final_target_comparison",
        Some(geometry_ok),
        &recognized_reqs,
        &seq_snapshot,
        None,
    );

    let nc = opt_map(threading.get("pipeline_nc_verification"), &empty);
    let nc_ok = value_is_truthy(nc.get("ok")) && value_is_truthy(nc.get("complete_program"));
    _evidence(
        job,
        "part:nc",
        "nc_agreement",
        "whole_part",
        "part",
        nc,
        "thread_execution.pipeline_nc_verification",
        Some(nc_ok),
        &[],
        &seq_snapshot,
        threading.get("teaching_program"),
    );

    job.limitations.extend([
        "Preparation is one aggregate stage spanning declared setups; no per-grip certificate is invented."
            .to_string(),
        "Thread stock references bind replay records, not persisted B-rep artifacts; they cannot resume machining."
            .to_string(),
        "Regional thread comparison does not certify modeled terminations or the whole part."
            .to_string(),
    ]);
}

// py: lathe_cam/manufacturing_job.py::build_job @ a3d0693befcf
pub fn build_job(
    payload: &JsonMap<String, Value>,
    source_face_ids: &[i64],
    body_count: Option<i64>,
    machine: Option<&JsonMap<String, Value>>,
) -> ScResult<ManufacturingJob> {
    let empty = JsonMap::new();
    let provenance = opt_map(payload.get("geometry_provenance"), &empty);
    let handoff = opt_map(payload.get("handoff"), &empty);
    let count = body_count.unwrap_or_else(|| {
        handoff
            .get("solid_count")
            .and_then(Value::as_i64)
            .unwrap_or(1)
    });
    let input_sha = provenance
        .get("input_sha256")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_string();
    let target = TargetRef {
        source_sha256: input_sha.clone(),
        body_id: if count == 1 {
            Some("body:0".to_string())
        } else {
            None
        },
        frame_id: "original_step".to_string(),
        source_face_ids: source_face_ids.to_vec(),
        body_count: count,
    };
    let mut bindings = IndexMap::new();
    bindings.insert("target".to_string(), input_sha);
    for (k, v) in implementation_bindings() {
        bindings.insert(k, v);
    }
    let mut job = ManufacturingJob {
        target,
        requirements: Vec::new(),
        setups: Vec::new(),
        stocks: Vec::new(),
        operations: Vec::new(),
        evidence: Vec::new(),
        bindings,
        selected_sequence: Vec::new(),
        face_accounting: JsonMap::new(),
        limitations: Vec::new(),
        schema_version: SCHEMA_VERSION.to_string(),
        authorizes_output: false,
        resources: None,
    };
    _requirements(&mut job, payload);
    if value_is_truthy(payload.get("thread_configuration"))
        || value_is_truthy(payload.get("preparation_execution"))
    {
        adapt_preparation_thread_result(&mut job, payload);
    } else {
        adapt_conventional_result(&mut job, payload);
    }
    let resources = build_resources(&job, payload, machine)?;
    let res_val = serde_json::to_value(&resources)?;
    job.resources = Some(resources);
    job.bindings
        .insert("resources".to_string(), digest(&res_val));
    Ok(job)
}

// py: lathe_cam/manufacturing_job.py::remaining_work @ 242187700c68
pub fn remaining_work(job: &ManufacturingJob) -> Vec<Value> {
    assess_completion(job)
        .remove("remaining_work")
        .and_then(|v| v.as_array().cloned())
        .unwrap_or_default()
}

// py: lathe_cam/manufacturing_job.py::attach_manufacturing_job @ 050d1fbae60a
pub fn attach_manufacturing_job(
    payload: &mut JsonMap<String, Value>,
    geometry: &StepGeometry,
    machine: Option<&JsonMap<String, Value>>,
) -> ScResult<JsonMap<String, Value>> {
    // Only add a field. Do not feed the advisory assessment into legacy gates.
    let face_ids: Vec<i64> = geometry.face_features.iter().map(|f| f.index).collect();
    let job = build_job(payload, &face_ids, Some(geometry.body_count), machine)?;
    let mut result = job.to_dict()?.as_object().cloned().unwrap_or_default();
    result.insert(
        "assessment".to_string(),
        Value::Object(assess_completion(&job)),
    );
    result.insert(
        "resource_assessment".to_string(),
        Value::Object(validate_resources(&job)),
    );
    // Ordered topology is additive diagnostic evidence. It cannot close legacy
    // requirements or grant output; the new executable route consumes it directly.
    let empty = JsonMap::new();
    let profile = opt_map(payload.get("profile"), &empty);
    if geometry.shape.is_some()
        && !value_is_truthy(profile.get("thread_geometry"))
        && geometry.body_count == 1
    {
        let origin = vec3_from_value(profile.get("axis_origin"), (0.0, 0.0, 0.0));
        let direction = vec3_from_value(profile.get("axis_direction"), (0.0, 0.0, 1.0));
        match extract_section_loops(geometry, origin, direction, None, None).and_then(
            |mut regions| {
                validate_region_reconstruction(&mut regions, geometry)?;
                Ok(regions)
            },
        ) {
            Ok(regions) => {
                result.insert(
                    "material_regions".to_string(),
                    Value::Object(regions.to_dict()),
                );
                let mut recognized = recognize_bores(&regions);
                recognized.extend(recognize_recesses(&regions));
                recognized.extend(recognize_profile_features(&regions));
                result.insert(
                    "recognized_features".to_string(),
                    Value::Array(recognized.into_iter().map(Value::Object).collect()),
                );
            }
            Err(exc) => {
                let mut issue = JsonMap::new();
                issue.insert(
                    "code".to_string(),
                    Value::String("ordered_section_unresolved".to_string()),
                );
                issue.insert(
                    "detail".to_string(),
                    Value::String(exc.message().to_string()),
                );
                let mut mr = JsonMap::new();
                mr.insert(
                    "status".to_string(),
                    Value::String("unresolved".to_string()),
                );
                mr.insert(
                    "issues".to_string(),
                    Value::Array(vec![Value::Object(issue)]),
                );
                result.insert("material_regions".to_string(), Value::Object(mr));
            }
        }
    }
    payload.insert("manufacturing_job".to_string(), Value::Object(result));
    Ok(payload.clone())
}
