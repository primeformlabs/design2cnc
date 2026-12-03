//! Disposable v1 engine process; the API owns deadlines and terminal state.

use std::path::{Path, PathBuf};

use sc_py::{JsonMap, ScError, ScResult, Value};

use crate::job_store::atomic_json;
use crate::v1_engine::run_v1_job;
use crate::work_dir::use_job_directory;

/// Execute a single v1 worker run against `directory` (containing `job.json` and `part.step`).
pub fn run_worker(directory: &Path) -> i32 {
    let resolved = std::fs::canonicalize(directory).unwrap_or_else(|_| directory.to_path_buf());
    let run = || -> ScResult<()> {
        let raw = std::fs::read_to_string(resolved.join("job.json"))
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let record: JsonMap<String, Value> =
            serde_json::from_str(&raw).map_err(|e| ScError::ValueError(e.to_string()))?;
        let request = record
            .get("request")
            .and_then(|v| v.as_object())
            .cloned()
            .ok_or_else(|| ScError::ValueError("job.json missing request object".to_string()))?;

        // Common CAM artifacts stay under the job directory's tmp folder.
        // Each worker has a private stock chain, including identical plans.
        use_job_directory(&resolved)?;

        let prog_dir = resolved.clone();
        let mut progress = |stage: &str, pct: f64| {
            let payload = serde_json::json!({
                "stage": stage,
                "progress_pct": pct,
            });
            let _ = atomic_json(prog_dir.join("progress.json"), &payload);
        };

        let prov_dir = resolved.clone();
        let mut provisional = |value: &JsonMap<String, Value>| {
            let _ = atomic_json(
                prov_dir.join("provisional.json"),
                &Value::Object(value.clone()),
            );
        };

        // The plan-only process (v1_provisional_worker) may have reported it while the job was queued.
        let planned = resolved.join("provisional.json").exists();
        let step_path = resolved.join("part.step");
        let files_dir = resolved.join("files");
        let result = run_v1_job(
            step_path.to_str().unwrap_or(""),
            &request,
            Some(&mut progress),
            Some(&files_dir),
            None,
            if planned {
                None
            } else {
                Some(&mut provisional)
            },
        );
        atomic_json(resolved.join("result.json"), &Value::Object(result))?;
        Ok(())
    };

    match run() {
        Ok(()) => 0,
        Err(exc) => {
            eprintln!("v1_worker failed: {exc}");
            let err_payload = serde_json::json!({
                "code": "engine_failed",
                "message": exc.message().to_string(),
            });
            let _ = atomic_json(resolved.join("error.json"), &err_payload);
            1
        }
    }
}

// py: lathe_cam/v1_worker.py::main @ 1d68e747a12d
pub fn main() -> i32 {
    let mut args = std::env::args();
    let _program = args.next();
    let Some(arg) = args.next() else {
        eprintln!("v1_worker: missing job directory argument");
        return 1;
    };
    let directory = PathBuf::from(arg);
    if !directory.exists() {
        eprintln!(
            "v1_worker: job directory does not exist: {}",
            directory.display()
        );
        return 1;
    }
    run_worker(&directory)
}
