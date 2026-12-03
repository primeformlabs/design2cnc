//! Disposable plan-only process: the provisional result of a queued job (step-classifier#52).
//!
//! The job service starts it for a job that waits for a full-job place. It plans the part,
//! writes `provisional.json` and stops before the simulation. Its CAM scratch files stay in
//! the job's `"plan"` folder, apart from the full job's files.

use std::path::{Path, PathBuf};

use sc_py::{JsonMap, ScError, ScResult, Value};

use crate::job_store::atomic_json;
use crate::v1_engine::run_v1_provisional;
use crate::work_dir::use_job_directory;

/// Execute a single plan-only provisional run against `directory`.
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

        use_job_directory(resolved.join("plan"))?;
        let step_path = resolved.join("part.step");
        let prov_path = resolved.join("provisional.json");
        run_v1_provisional(step_path.to_str().unwrap_or(""), &request, |value| {
            let _ = atomic_json(&prov_path, &Value::Object(value.clone()));
        });
        Ok(())
    };

    match run() {
        Ok(()) => 0,
        Err(exc) => {
            eprintln!("v1_provisional_worker failed: {exc}");
            1
        }
    }
}

// py: lathe_cam/v1_provisional_worker.py::main @ bec3308d15c0
pub fn main() -> i32 {
    let Some(arg) = std::env::args().nth(1) else {
        eprintln!("v1_provisional_worker: missing job directory argument");
        return 1;
    };
    let directory = PathBuf::from(arg);
    run_worker(&directory)
}
