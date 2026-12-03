//! Application replay cache with complete stock and verification identity.

use std::env;
use std::fs;
use std::path::PathBuf;

use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{JsonMap, ScError, ScResult, Value};

use crate::completed_replay::load_completed;
use crate::intended_contact::ASSOCIATION_SEMANTICS;
use crate::work_dir::write_json;
use crate::preparation::digest;
use crate::replay_journal::ReplayJournal;
use crate::thread_sweep::{replay, verifier_digest};
use crate::work_dir::area;

// py: lathe_cam/application_replay.py::run @ 0d6917c551fb
#[allow(clippy::too_many_arguments)]
pub fn run(
    ir: &JsonMap<String, Value>,
    incoming: &TopoDS_Shape,
    original: &TopoDS_Shape,
    context: Value,
    fixtures: &[TopoDS_Shape],
    mut progress: Option<&mut dyn FnMut(&str)>,
    step_deg: f64,
) -> ScResult<(JsonMap<String, Value>, TopoDS_Shape)> {
    let root = match env::var("LATHE_REPLAY_DIR") {
        Ok(override_dir) => PathBuf::from(override_dir),
        Err(_) => area("application-replays")?,
    };
    if !root.is_absolute() {
        return Err(ScError::ValueError(
            "LATHE_REPLAY_DIR must be an absolute path".to_string(),
        ));
    }

    let key = digest(&Value::Array(vec![
        context.clone(),
        Value::Object(ir.clone()),
        Value::String(verifier_digest().to_string()),
        Value::String(ASSOCIATION_SEMANTICS.to_string()),
        Value::from(step_deg),
    ]));
    let directory = root.join(key);
    fs::create_dir_all(&directory).map_err(|e| ScError::OsError(e.to_string()))?;
    let journal_path = directory.join("journal");
    let result_path = directory.join("completed.json");
    let stock_path = directory.join("stock.brep");

    if let Some(cb) = progress.as_deref_mut() {
        cb(&format!("Replay journal: {}", journal_path.display()));
    }

    if let Ok(text) = fs::read_to_string(&result_path) {
        if let Ok(completed) = serde_json::from_str::<JsonMap<String, Value>>(&text) {
            let cached = if let Some(cb) = progress.as_deref_mut() {
                let mut fwd = |msg: &str| cb(msg);
                load_completed(
                    ir,
                    incoming,
                    original,
                    &journal_path,
                    context.clone(),
                    &completed,
                    &stock_path,
                    fixtures,
                    true,
                    Some(&mut fwd),
                    step_deg,
                )
            } else {
                load_completed(
                    ir,
                    incoming,
                    original,
                    &journal_path,
                    context.clone(),
                    &completed,
                    &stock_path,
                    fixtures,
                    true,
                    None,
                    step_deg,
                )
            };
            if let Some(cached) = cached {
                return Ok(cached);
            }
        }
    }

    let mut journal = ReplayJournal::__init__(&journal_path, context)?;
    let (result, stock) = replay(
        ir,
        incoming,
        original,
        fixtures,
        step_deg,
        1e-6,
        0.01,
        progress,
        true,
        true,
        None,
        Some(&mut journal),
        true,
        None,
    );
    if result.get("ok").and_then(Value::as_bool) == Some(true) {
        let cp_text = fs::read_to_string(journal_path.join("checkpoint.json"))
            .map_err(|e| ScError::OsError(e.to_string()))?;
        let checkpoint: JsonMap<String, Value> =
            serde_json::from_str(&cp_text).map_err(|e| ScError::ValueError(e.to_string()))?;
        let stock_sha = checkpoint
            .get("stock_sha256")
            .and_then(Value::as_str)
            .ok_or_else(|| ScError::KeyError("stock_sha256".to_string()))?;
        fs::copy(journal_path.join(format!("{stock_sha}.brep")), &stock_path)
            .map_err(|e| ScError::OsError(e.to_string()))?;
        write_json(&result_path, &Value::Object(result.clone()))?;
    }
    Ok((result, stock))
}
