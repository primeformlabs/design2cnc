//! Identity-bound common job checkpoints and exact teaching-program artifacts.

use std::fs;
use std::path::Path;

use sc_py::{py_sha256_hex, IndexMap, JsonMap, ScError, ScResult, Value};

use crate::cam_contracts::ManufacturingJob;
use crate::cam_resources::identity;
use crate::job_verifier::verify_operation;
use crate::work_dir::write_json;
use crate::manufacturing_job::implementation_bindings;
use crate::process_graph::validate_graph;
use crate::stock_artifacts::StockArtifacts;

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

// py: lathe_cam/job_checkpoint.py::save_checkpoint @ 36616d2a96d5
pub fn save_checkpoint(
    job: &ManufacturingJob,
    artifacts: &StockArtifacts,
    records: &IndexMap<String, JsonMap<String, Value>>,
) -> ScResult<String> {
    let graph_ok = validate_graph(job)
        .get("ok")
        .and_then(Value::as_bool)
        .unwrap_or(false);
    let all_ops_ok = job.selected_sequence.iter().all(|oid| {
        verify_operation(job, oid, records)
            .get("ok")
            .and_then(Value::as_bool)
            .unwrap_or(false)
    });
    if !graph_ok || !all_ops_ok {
        return Err(ScError::ValueError(
            "only a verified operation prefix can be checkpointed".to_string(),
        ));
    }
    let mut records_obj = JsonMap::new();
    for (k, v) in records {
        records_obj.insert(k.clone(), Value::Object(v.clone()));
    }
    let mut impl_obj = JsonMap::new();
    for (k, v) in implementation_bindings() {
        impl_obj.insert(k, Value::String(v));
    }
    let mut payload = JsonMap::new();
    payload.insert(
        "schema_version".to_string(),
        Value::String("common-job-checkpoint/v1".to_string()),
    );
    payload.insert("job".to_string(), job.to_dict()?);
    payload.insert("records".to_string(), Value::Object(records_obj));
    payload.insert("implementation".to_string(), Value::Object(impl_obj));
    let content_sha = identity(&Value::Object(payload.clone()));
    payload.insert("content_sha256".to_string(), Value::String(content_sha));
    let path = artifacts.directory.join("checkpoint.json");
    write_json(&path, &Value::Object(payload))?;
    Ok(path.to_string_lossy().into_owned())
}

// py: lathe_cam/job_checkpoint.py::load_checkpoint @ 2bd1c96b0e78
pub fn load_checkpoint(
    path: impl AsRef<Path>,
    artifacts: &StockArtifacts,
    source_sha256: &str,
) -> ScResult<(ManufacturingJob, IndexMap<String, JsonMap<String, Value>>)> {
    let text = crate::work_dir::fs_read_to_string(path.as_ref())?;
    let parsed: Value = serde_json::from_str(&text)?;
    let mut payload = parsed
        .as_object()
        .cloned()
        .ok_or_else(|| ScError::ValueError("checkpoint identity changed".to_string()))?;
    let sha = payload.shift_remove("content_sha256");
    let expected_sha = identity(&Value::Object(payload.clone()));
    if payload.get("schema_version").and_then(Value::as_str) != Some("common-job-checkpoint/v1")
        || sha.as_ref().and_then(Value::as_str) != Some(expected_sha.as_str())
    {
        return Err(ScError::ValueError(
            "checkpoint identity changed".to_string(),
        ));
    }
    let mut current_impl = JsonMap::new();
    for (k, v) in implementation_bindings() {
        current_impl.insert(k, Value::String(v));
    }
    if payload.get("implementation") != Some(&Value::Object(current_impl)) {
        return Err(ScError::ValueError(
            "checkpoint verifier/policy changed".to_string(),
        ));
    }
    let job_val = payload
        .get("job")
        .ok_or_else(|| ScError::KeyError("job".to_string()))?;
    let job = ManufacturingJob::from_dict(job_val)?;
    let records_obj = payload
        .get("records")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("records".to_string()))?;
    let mut records: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    for (k, v) in records_obj {
        let m = v
            .as_object()
            .cloned()
            .ok_or_else(|| ScError::TypeError("checkpoint record must be object".to_string()))?;
        records.insert(k.clone(), m);
    }
    let graph_ok = validate_graph(&job)
        .get("ok")
        .and_then(Value::as_bool)
        .unwrap_or(false);
    if job.target.source_sha256 != source_sha256 || !graph_ok {
        return Err(ScError::ValueError(
            "checkpoint target or stock graph differs".to_string(),
        ));
    }
    for stock in &job.stocks {
        artifacts.get(stock)?;
    }
    for oid in &job.selected_sequence {
        if !verify_operation(&job, oid, &records)
            .get("ok")
            .and_then(Value::as_bool)
            .unwrap_or(false)
        {
            return Err(ScError::ValueError(
                "checkpoint execution evidence stale".to_string(),
            ));
        }
    }
    Ok((job, records))
}

// py: lathe_cam/job_checkpoint.py::persist_program @ 0a12f0c7c021
pub fn persist_program(
    program: &JsonMap<String, Value>,
    directory: impl AsRef<Path>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    if !value_is_truthy(program.get("ok")) || !value_is_truthy(program.get("teaching_nc_eligible"))
    {
        return Err(ScError::ValueError(
            "unverified program cannot be exported".to_string(),
        ));
    }
    let stages_val = program
        .get("stages")
        .ok_or_else(|| ScError::KeyError("stages".to_string()))?;
    let whole_ev_val = program
        .get("whole_part_evidence")
        .ok_or_else(|| ScError::KeyError("whole_part_evidence".to_string()))?;
    let mut manifest_input = JsonMap::new();
    manifest_input.insert("stages".to_string(), stages_val.clone());
    manifest_input.insert("whole_part_evidence".to_string(), whole_ev_val.clone());
    let expected_manifest_sha = identity(&Value::Object(manifest_input));
    if program.get("manifest_sha256").and_then(Value::as_str)
        != Some(expected_manifest_sha.as_str())
    {
        return Err(ScError::ValueError(
            "program evidence changed after verification".to_string(),
        ));
    }
    let dir = directory.as_ref();
    crate::work_dir::fs_create_dir_all(dir)?;
    let stages = stages_val
        .as_array()
        .ok_or_else(|| ScError::TypeError("stages must be array".to_string()))?;
    let mut files: Vec<JsonMap<String, Value>> = Vec::with_capacity(stages.len());
    for (index, stage_val) in stages.iter().enumerate() {
        let stage = stage_val
            .as_object()
            .ok_or_else(|| ScError::TypeError("stage must be object".to_string()))?;
        let nc = stage
            .get("nc")
            .and_then(Value::as_str)
            .ok_or_else(|| ScError::KeyError("nc".to_string()))?;
        let data = nc.as_bytes();
        let sha = py_sha256_hex(data);
        let nc_ver = stage
            .get("nc_verification")
            .and_then(Value::as_object)
            .ok_or_else(|| ScError::KeyError("nc_verification".to_string()))?;
        if nc_ver.get("nc_sha256").and_then(Value::as_str) != Some(sha.as_str()) {
            return Err(ScError::ValueError(
                "NC bytes changed after verification".to_string(),
            ));
        }
        let path = dir.join(format!("{:03}-{}.nc", index + 1, &sha[..16]));
        crate::work_dir::fs_write(&path, data)?;
        let written = crate::work_dir::fs_read(&path)?;
        if py_sha256_hex(&written) != sha {
            return Err(ScError::ValueError(
                "NC artifact write mismatch".to_string(),
            ));
        }
        let resolved = fs::canonicalize(&path).unwrap_or(path);
        let mut entry = JsonMap::new();
        entry.insert(
            "stage_id".to_string(),
            stage.get("stage_id").cloned().unwrap_or(Value::Null),
        );
        entry.insert(
            "path".to_string(),
            Value::String(resolved.to_string_lossy().into_owned()),
        );
        entry.insert("sha256".to_string(), Value::String(sha));
        entry.insert(
            "transition".to_string(),
            stage.get("transition").cloned().unwrap_or(Value::Null),
        );
        files.push(entry);
    }
    let mut manifest = JsonMap::new();
    manifest.insert(
        "schema_version".to_string(),
        Value::String("common-teaching-files/v1".to_string()),
    );
    manifest.insert(
        "files".to_string(),
        Value::Array(files.iter().cloned().map(Value::Object).collect()),
    );
    manifest.insert(
        "program_manifest_sha256".to_string(),
        program
            .get("manifest_sha256")
            .cloned()
            .unwrap_or(Value::Null),
    );
    manifest.insert(
        "verified_program".to_string(),
        Value::Object(program.clone()),
    );
    manifest.insert("physical_machine_ready".to_string(), Value::Bool(false));
    write_json(&dir.join("manifest.json"), &Value::Object(manifest))?;
    Ok(files)
}
