//! Bounded, deduplicated native OCC work, shared by the UI and API adapters.
//!
//! One worker per immutable request per service process. A timed-out native call is
//! killed and reaped before retry; a superseded request cannot publish its result.

use std::collections::HashMap;
use std::fs::{self, File};
use std::io::ErrorKind;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::{Arc, LazyLock, Mutex};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use sc_py::{py_json_dumps, py_round, JsonMap, ScError, ScResult, Value};
use sha2::{Digest, Sha256};
use uuid::Uuid;

use crate::budgets::job_timeout;
use crate::verification_timeout::enrich_timeout_error;
use crate::work_dir::sync_job_root;

/// Python `Popen.returncode` / `Process.exitcode`: the exit code, or `-signum` when a signal
/// stopped the process (Rust `ExitStatus::code()` is `None` then).
pub fn py_returncode(status: &std::process::ExitStatus) -> i32 {
    if let Some(code) = status.code() {
        return code;
    }
    #[cfg(unix)]
    {
        use std::os::unix::process::ExitStatusExt;
        if let Some(sig) = status.signal() {
            return -sig;
        }
    }
    -1
}

pub static ROOT: LazyLock<PathBuf> =
    LazyLock::new(|| std::env::current_dir().unwrap_or_else(|_| PathBuf::from(".")));

#[derive(Default)]
struct JobsRegistry {
    jobs: HashMap<String, Arc<Mutex<Job>>>,
    scopes: HashMap<String, Arc<Mutex<Job>>>,
}

static _REGISTRY: LazyLock<Mutex<JobsRegistry>> =
    LazyLock::new(|| Mutex::new(JobsRegistry::default()));

fn format_g(value: f64) -> String {
    if value.fract() == 0.0 && value.abs() < 1e15 {
        format!("{}", value as i64)
    } else {
        format!("{value}")
    }
}

fn value_to_py_str(value: &Value) -> String {
    match value {
        Value::Null => "None".to_string(),
        Value::Bool(true) => "True".to_string(),
        Value::Bool(false) => "False".to_string(),
        Value::Number(n) => n.to_string(),
        Value::String(s) => s.clone(),
        other => other.to_string(),
    }
}

fn value_is_truthy(value: Option<&Value>) -> bool {
    match value {
        None | Some(Value::Null) => false,
        Some(Value::Bool(b)) => *b,
        Some(Value::Number(n)) => n.as_f64().is_some_and(|x| x != 0.0),
        Some(Value::String(s)) => !s.is_empty(),
        Some(Value::Array(a)) => !a.is_empty(),
        Some(Value::Object(m)) => !m.is_empty(),
    }
}

pub struct Job {
    pub key: String,
    pub job_id: String,
    pub path: PathBuf,
    pub process: Option<Child>,
    pub returncode: Option<i32>,
    pub started: Instant,
    pub timeout: f64,
    pub terminal: Option<JsonMap<String, Value>>,
    pub stage_timeout: f64,
    pub last_progress: Option<Instant>,
    pub progress_token: Option<(Option<Value>, Option<Value>)>,
    pub operation_timeout: f64,
    pub native_token: Option<String>,
    pub native_started: Option<Instant>,
}

impl Job {
    pub fn new(
        key: String,
        job_id: String,
        path: PathBuf,
        process: Child,
        started: Instant,
        timeout: f64,
    ) -> Self {
        Self {
            key,
            job_id,
            path,
            process: Some(process),
            returncode: None,
            started,
            timeout,
            terminal: None,
            stage_timeout: 120.0,
            last_progress: None,
            progress_token: None,
            operation_timeout: 120.0,
            native_token: None,
            native_started: None,
        }
    }

    fn poll_process(&mut self) -> Option<i32> {
        if let Some(code) = self.returncode {
            return Some(code);
        }
        if let Some(ref mut child) = self.process {
            if let Ok(Some(status)) = child.try_wait() {
                let code = py_returncode(&status);
                self.returncode = Some(code);
                return Some(code);
            }
        }
        None
    }

    fn kill_and_wait(&mut self) {
        if let Some(ref mut child) = self.process {
            if self.returncode.is_none() {
                let _ = child.kill();
            }
            if let Ok(status) = child.wait() {
                self.returncode = Some(py_returncode(&status));
            }
        }
    }
}

// py: lathe_cam/jobs.py::active_job_paths @ ec45119184c4
pub fn active_job_paths() -> Vec<PathBuf> {
    let reg = _REGISTRY.lock().unwrap_or_else(|e| e.into_inner());
    let mut paths = Vec::new();
    for job_arc in reg.jobs.values() {
        let job = job_arc.lock().unwrap_or_else(|e| e.into_inner());
        if job.terminal.is_none() {
            paths.push(job.path.clone());
        }
    }
    paths
}

// py: lathe_cam/jobs.py::write_json @ da2db4cd87c7
pub fn write_json(path: &Path, value: &Value) -> ScResult<()> {
    let temporary = path.with_extension("tmp");
    let text = py_json_dumps(value, false, None, true);
    fs::write(&temporary, text.as_bytes()).map_err(|e| ScError::OsError(e.to_string()))?;
    // Windows readers can briefly hold the destination without delete sharing.
    // Keep publication atomic, but tolerate that short polling race.
    for attempt in 0..50 {
        match fs::rename(&temporary, path) {
            Ok(()) => return Ok(()),
            Err(err) if err.kind() == ErrorKind::PermissionDenied => {
                if attempt == 49 {
                    return Err(ScError::PermissionError(err.to_string()));
                }
                thread::sleep(Duration::from_millis(10));
            }
            Err(err) => return Err(ScError::OsError(err.to_string())),
        }
    }
    Ok(())
}

// py: lathe_cam/jobs.py::failed @ a4a39e80c912
pub fn failed(
    code: &str,
    message: &str,
    stage: Option<&str>,
    extra: Option<&JsonMap<String, Value>>,
) -> JsonMap<String, Value> {
    let mut error = JsonMap::new();
    error.insert("code".to_string(), Value::String(code.to_string()));
    error.insert("message".to_string(), Value::String(message.to_string()));
    error.insert(
        "stage".to_string(),
        stage
            .map(|s| Value::String(s.to_string()))
            .unwrap_or(Value::Null),
    );
    if let Some(ext) = extra {
        for (k, v) in ext {
            if !v.is_null() {
                error.insert(k.clone(), v.clone());
            }
        }
    }
    let mut out = JsonMap::new();
    out.insert(
        "analysis_state".to_string(),
        Value::String("failed".to_string()),
    );
    out.insert(
        "output_class".to_string(),
        Value::String("blocked".to_string()),
    );
    out.insert("analysis_error".to_string(), Value::Object(error));
    out.insert("gcode".to_string(), Value::Null);
    out.insert("physical_machine_ready".to_string(), Value::Bool(false));
    out
}

// py: lathe_cam/jobs.py::_evidence @ 219145d69c7b
pub fn _evidence(job: &Job) -> JsonMap<String, Value> {
    match fs::read_to_string(job.path.join("stage.json"))
        .ok()
        .and_then(|txt| serde_json::from_str::<JsonMap<String, Value>>(&txt).ok())
    {
        Some(map) => map,
        None => JsonMap::new(),
    }
}

// py: lathe_cam/jobs.py::_stage @ e032c51002b7
pub fn _stage(job: &Job) -> String {
    fs::read_to_string(job.path.join("stage.json"))
        .ok()
        .and_then(|txt| serde_json::from_str::<JsonMap<String, Value>>(&txt).ok())
        .and_then(|map| map.get("stage").cloned())
        .and_then(|v| match v {
            Value::String(s) => Some(s),
            _ => None,
        })
        .unwrap_or_else(|| "Starting OCC worker".to_string())
}

// py: lathe_cam/jobs.py::_stop @ 158b31509457
pub fn _stop(job: &mut Job, code: &str, message: &str, extra: Option<&JsonMap<String, Value>>) {
    if job.poll_process().is_none() {
        job.kill_and_wait();
    } else {
        job.kill_and_wait();
    }
    let stage = _stage(job);
    let term = failed(code, message, Some(&stage), extra);
    let _ = write_json(
        &job.path.join("terminal.json"),
        &Value::Object(term.clone()),
    );
    job.terminal = Some(term);
}

// py: lathe_cam/jobs.py::_refresh @ 08f44b695cef
pub fn _refresh(job: &mut Job) {
    if job.terminal.is_some() {
        return;
    }
    let elapsed = job.started.elapsed().as_secs_f64();
    if elapsed > job.timeout {
        let stage = _stage(job);
        let msg = format!(
            "Analysis exceeded {} seconds at \"{stage}\". The worker was stopped; no machining output is verified. Retry explicitly or review the geometry blocker.",
            format_g(job.timeout)
        );
        let budget = job.timeout;
        _timeout_stop(job, "analysis_timeout", &msg, budget, None);
    } else if let Some(rc) = job.poll_process() {
        let parsed = fs::read_to_string(job.path.join("result.json"))
            .map_err(|e| e.to_string())
            .and_then(|txt| {
                serde_json::from_str::<JsonMap<String, Value>>(&txt).map_err(|e| e.to_string())
            })
            .and_then(|map| {
                let state = map
                    .get("analysis_state")
                    .and_then(Value::as_str)
                    .unwrap_or("");
                if matches!(state, "ready" | "partial" | "blocked" | "failed") {
                    Ok(map)
                } else {
                    Err("Worker returned no terminal analysis state".to_string())
                }
            });
        let term = match parsed {
            Ok(map) => map,
            Err(exc) => {
                let stage = _stage(job);
                failed(
                    "worker_failed",
                    &format!("OCC worker exited without a valid result (exit {rc}): {exc}"),
                    Some(&stage),
                    None,
                )
            }
        };
        let _ = write_json(
            &job.path.join("terminal.json"),
            &Value::Object(term.clone()),
        );
        job.terminal = Some(term);
    } else {
        let evidence = _evidence(job);
        let now = Instant::now();
        let native = evidence
            .get("native_call")
            .filter(|v| !v.is_null())
            .map(value_to_py_str);
        if native != job.native_token {
            job.native_token = native.clone();
            job.native_started = if native.as_deref().is_some_and(|s| !s.is_empty()) {
                Some(now)
            } else {
                None
            };
        }
        if let (Some(ref nat), Some(nat_start)) = (&native, job.native_started) {
            if !nat.is_empty()
                && now.duration_since(nat_start).as_secs_f64() > job.operation_timeout
            {
                let mut ctx_parts = Vec::new();
                for k in ["operation", "motion"] {
                    if value_is_truthy(evidence.get(k)) {
                        if let Some(v) = evidence.get(k) {
                            ctx_parts.push(value_to_py_str(v));
                        }
                    }
                }
                let context = ctx_parts.join("; ");
                let stage = _stage(job);
                let ctx_suffix = if context.is_empty() {
                    String::new()
                } else {
                    format!(" ({context})")
                };
                let msg = format!(
                    "Native operation exceeded its fixed {}-second wall-clock budget at \"{stage}\"{ctx_suffix}. Progress messages do not extend this deadline. Only this worker was stopped and reaped; pending cuts are unverified and existing completed checkpoints are preserved.",
                    format_g(job.operation_timeout)
                );
                let budget = job.operation_timeout;
                _timeout_stop(
                    job,
                    "native_operation_timeout",
                    &msg,
                    budget,
                    Some(&evidence),
                );
                return;
            }
        }
        let token = (
            evidence.get("stage").cloned(),
            evidence.get("elapsed_seconds").cloned(),
        );
        if job.last_progress.is_none() {
            job.last_progress = Some(job.started);
        }
        if job.progress_token.as_ref() != Some(&token) {
            job.progress_token = Some(token);
            job.last_progress = Some(now);
        }
        if let Some(lp) = job.last_progress {
            if now.duration_since(lp).as_secs_f64() > job.stage_timeout {
                let mut ctx_parts = Vec::new();
                for k in ["operation", "motion"] {
                    if value_is_truthy(evidence.get(k)) {
                        if let Some(v) = evidence.get(k) {
                            ctx_parts.push(value_to_py_str(v));
                        }
                    }
                }
                let context = ctx_parts.join("; ");
                let stage = _stage(job);
                let ctx_suffix = if context.is_empty() {
                    String::new()
                } else {
                    format!(" ({context})")
                };
                let msg = format!(
                    "No completed native stage or measurable progress for {} seconds at \"{stage}\"{ctx_suffix}. Only this worker was stopped. Pending cuts are unverified; existing completed checkpoints are preserved. Inspect the identified operation before an explicit retry.",
                    format_g(job.stage_timeout)
                );
                let budget = job.stage_timeout;
                _timeout_stop(job, "native_stage_timeout", &msg, budget, Some(&evidence));
            }
        }
    }
}

// py: lathe_cam/jobs.py::_status @ 2c0bcfbd1c34
pub fn _status(job: &mut Job) -> JsonMap<String, Value> {
    _refresh(job);
    let state = job
        .terminal
        .as_ref()
        .and_then(|t| t.get("analysis_state"))
        .and_then(Value::as_str)
        .unwrap_or("running")
        .to_string();
    let mut out = JsonMap::new();
    out.insert("job_id".to_string(), Value::String(job.job_id.clone()));
    out.insert("request_id".to_string(), Value::String(job.key.clone()));
    out.insert("state".to_string(), Value::String(state));
    out.insert("stage".to_string(), Value::String(_stage(job)));
    out.insert(
        "elapsed_seconds".to_string(),
        Value::from(py_round(job.started.elapsed().as_secs_f64(), 3)),
    );
    out.insert("timeout_seconds".to_string(), Value::from(job.timeout));
    out.insert(
        "native_stage_timeout_seconds".to_string(),
        Value::from(job.stage_timeout),
    );
    out.insert(
        "native_operation_timeout_seconds".to_string(),
        Value::from(job.operation_timeout),
    );
    out.insert(
        "log_path".to_string(),
        Value::String(job.path.join("worker.log").to_string_lossy().into_owned()),
    );
    out
}

fn cancel_scope_locked(reg: &mut JobsRegistry, scope: &str, message: &str) {
    if let Some(job_arc) = reg.scopes.remove(scope) {
        let still_referenced = reg
            .scopes
            .values()
            .any(|other| Arc::ptr_eq(other, &job_arc));
        if !still_referenced {
            let mut job = job_arc.lock().unwrap_or_else(|e| e.into_inner());
            if job.terminal.is_none() {
                let full_msg = format!("{message} Previous analysis was cancelled.");
                _stop(&mut job, "analysis_superseded", &full_msg, None);
            }
        }
    }
}

// py: lathe_cam/jobs.py::cancel_scope @ 96b2957b7536
pub fn cancel_scope(scope: &str, message: Option<&str>) {
    let msg = message.unwrap_or("Family, axis, geometry or setup changed.");
    let mut reg = _REGISTRY.lock().unwrap_or_else(|e| e.into_inner());
    cancel_scope_locked(&mut reg, scope, msg);
}

// py: lathe_cam/jobs.py::cancel_prefix @ 6f0fa4f519f8
pub fn cancel_prefix(prefix: &str) {
    let mut reg = _REGISTRY.lock().unwrap_or_else(|e| e.into_inner());
    let matching: Vec<String> = reg
        .scopes
        .keys()
        .filter(|s| s.starts_with(prefix))
        .cloned()
        .collect();
    for scope in matching {
        cancel_scope_locked(&mut reg, &scope, "Family, axis, geometry or setup changed.");
    }
}

// py: lathe_cam/jobs.py::_timeout_stop @ 432524f57607
pub fn _timeout_stop(
    job: &mut Job,
    code: &str,
    message: &str,
    budget: f64,
    evidence: Option<&JsonMap<String, Value>>,
) {
    let ev = match evidence {
        Some(e) => e.clone(),
        None => _evidence(job),
    };
    _stop(job, code, message, None);
    let journal_path_buf = ev
        .get("journal_path")
        .and_then(Value::as_str)
        .map(PathBuf::from);
    let ev_val = Value::Object(ev);
    if let Some(ref mut term) = job.terminal {
        if let Some(Value::Object(ref mut err_map)) = term.get_mut("analysis_error") {
            let _ =
                enrich_timeout_error(err_map, Some(&ev_val), budget, journal_path_buf.as_deref());
        }
        let _ = write_json(
            &job.path.join("terminal.json"),
            &Value::Object(term.clone()),
        );
    }
}

// py: lathe_cam/jobs.py::_watchdog @ 6229c10948d4
pub fn _watchdog(job_arc: Arc<Mutex<Job>>) {
    // Independent of a disconnected HTTP caller or stopped Streamlit script.
    loop {
        {
            let mut job = job_arc.lock().unwrap_or_else(|e| e.into_inner());
            _refresh(&mut job);
            if job.terminal.is_some() {
                return;
            }
        }
        thread::sleep(Duration::from_millis(100));
    }
}

// py: lathe_cam/jobs.py::status @ c6a5909f559d
pub fn status(scope: &str) -> JsonMap<String, Value> {
    let job_arc = {
        let reg = _REGISTRY.lock().unwrap_or_else(|e| e.into_inner());
        reg.scopes.get(scope).cloned()
    };
    match job_arc {
        Some(arc) => {
            let mut job = arc.lock().unwrap_or_else(|e| e.into_inner());
            _status(&mut job)
        }
        None => {
            let mut out = JsonMap::new();
            out.insert("state".to_string(), Value::String("idle".to_string()));
            out.insert(
                "stage".to_string(),
                Value::String("No analysis requested".to_string()),
            );
            out
        }
    }
}

// py: lathe_cam/jobs.py::publish_if_current @ da3186ff2f30
pub fn publish_if_current<F>(scope: &str, result: &JsonMap<String, Value>, writer: F) -> bool
where
    F: FnOnce(),
{
    let reg = _REGISTRY.lock().unwrap_or_else(|e| e.into_inner());
    let Some(job_arc) = reg.scopes.get(scope) else {
        return false;
    };
    let job = job_arc.lock().unwrap_or_else(|e| e.into_inner());
    let res_job_id = result
        .get("analysis_job")
        .and_then(Value::as_object)
        .and_then(|m| m.get("job_id"))
        .and_then(Value::as_str);
    let err_code = result
        .get("analysis_error")
        .and_then(Value::as_object)
        .and_then(|m| m.get("code"))
        .and_then(Value::as_str);
    if res_job_id == Some(job.job_id.as_str()) && err_code != Some("analysis_superseded") {
        writer();
        return true;
    }
    false
}

/// Precomputed SHA-256 implementation revision digest of the absorbed `lathe_cam` sources +
/// `SolidCore 1.0.1` kernel version (eliminating runtime/build dependency on `.py` sources).
pub const LATHE_IMPLEMENTATION_REVISION: &str =
    "90be4fb76b038f64f10520fd5a992e66ec711e90db1661101fbd3234e9489cba";

// py: lathe_cam/jobs.py::implementation_revision @ 8fa48b8baaf8
pub fn implementation_revision() -> String {
    LATHE_IMPLEMENTATION_REVISION.to_string()
}

// py: lathe_cam/jobs.py::run_job @ 84bad0644be6
#[allow(clippy::too_many_arguments)]
pub fn run_job(
    step_path: &Path,
    options: &Value,
    expected_sha: Option<&str>,
    scope: &str,
    retry: bool,
    mut progress: Option<&mut dyn FnMut(&JsonMap<String, Value>)>,
    timeout: Option<f64>,
) -> ScResult<JsonMap<String, Value>> {
    let timeout_val = match timeout {
        Some(t) => Some(Value::from(t)),
        None => std::env::var("LATHE_CAM_TIMEOUT_SECONDS")
            .ok()
            .map(Value::String),
    };
    let timeout_s = job_timeout(timeout_val.as_ref())?;
    let stage_timeout = std::env::var("LATHE_CAM_NATIVE_STAGE_TIMEOUT_SECONDS")
        .ok()
        .and_then(|v| v.parse::<f64>().ok())
        .unwrap_or(120.0)
        .clamp(0.1, 600.0);
    let operation_timeout = std::env::var("LATHE_CAM_NATIVE_OPERATION_TIMEOUT_SECONDS")
        .ok()
        .and_then(|v| v.parse::<f64>().ok())
        .unwrap_or(stage_timeout)
        .clamp(0.1, stage_timeout);

    let resolved_step = fs::canonicalize(step_path).unwrap_or_else(|_| step_path.to_path_buf());
    let mut request = JsonMap::new();
    request.insert(
        "step_path".to_string(),
        Value::String(resolved_step.to_string_lossy().into_owned()),
    );
    request.insert(
        "expected_sha".to_string(),
        expected_sha
            .map(|s| Value::String(s.to_string()))
            .unwrap_or(Value::Null),
    );
    request.insert("options".to_string(), options.clone());

    let revision = implementation_revision();
    let key_input = Value::Array(vec![
        Value::Object(request.clone()),
        Value::String(revision.clone()),
        Value::from(timeout_s),
    ]);
    let key_json = py_json_dumps(&key_input, true, None, true);
    let mut hasher = Sha256::new();
    hasher.update(key_json.as_bytes());
    let key = hex::encode(hasher.finalize());

    let job_arc: Arc<Mutex<Job>> = {
        let mut reg = _REGISTRY.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(previous) = reg.scopes.get(scope).cloned() {
            let prev_key = previous
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .key
                .clone();
            if prev_key != key {
                cancel_scope_locked(&mut reg, scope, "Family, axis, geometry or setup changed.");
            }
        }
        let existing = reg.jobs.get(&key).cloned();
        let need_new = match existing {
            None => true,
            Some(ref arc) => {
                let mut job = arc.lock().unwrap_or_else(|e| e.into_inner());
                _refresh(&mut job);
                retry
                    && job
                        .terminal
                        .as_ref()
                        .and_then(|t| t.get("analysis_state"))
                        .and_then(Value::as_str)
                        == Some("failed")
            }
        };
        let selected = if need_new {
            let job_id = Uuid::new_v4().simple().to_string();
            let path = sync_job_root()?.join(&job_id);
            if let Err(exc) = fs::create_dir_all(&path) {
                return Ok(failed(
                    "job_storage_unavailable",
                    &format!("Cannot prepare job storage at {}: {exc}", path.display()),
                    Some("Preparing job storage"),
                    None,
                ));
            }
            let now_unix = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map(|d| d.as_secs_f64())
                .unwrap_or(0.0);
            let mut req_payload = request.clone();
            req_payload.insert(
                "attempt_timeout_seconds".to_string(),
                Value::from(timeout_s),
            );
            req_payload.insert(
                "native_operation_timeout_seconds".to_string(),
                Value::from(operation_timeout),
            );
            req_payload.insert(
                "attempt_deadline_unix".to_string(),
                Value::from(now_unix + timeout_s),
            );
            if let Err(exc) = write_json(&path.join("request.json"), &Value::Object(req_payload)) {
                return Ok(failed(
                    "job_storage_unavailable",
                    &format!(
                        "Cannot prepare job storage at {}: {}",
                        path.display(),
                        exc.message()
                    ),
                    Some("Preparing job storage"),
                    None,
                ));
            }
            let log_file = match File::create(path.join("worker.log")) {
                Ok(f) => f,
                Err(exc) => {
                    return Ok(failed(
                        "job_storage_unavailable",
                        &format!("Cannot prepare job storage at {}: {exc}", path.display()),
                        Some("Preparing job storage"),
                        None,
                    ));
                }
            };
            let log_err = match log_file.try_clone() {
                Ok(f) => f,
                Err(exc) => {
                    return Ok(failed(
                        "worker_start_failed",
                        &exc.to_string(),
                        Some("Starting OCC worker"),
                        None,
                    ));
                }
            };
            let exe = match std::env::current_exe() {
                Ok(p) => p,
                Err(exc) => {
                    return Ok(failed(
                        "worker_start_failed",
                        &exc.to_string(),
                        Some("Starting OCC worker"),
                        None,
                    ));
                }
            };
            let resolved_dir = fs::canonicalize(&path).unwrap_or_else(|_| path.clone());
            let process = match Command::new(exe)
                .arg("worker")
                .arg("lathe-cam-worker")
                .arg(&resolved_dir)
                .current_dir(&*ROOT)
                .stdout(Stdio::from(log_file))
                .stderr(Stdio::from(log_err))
                .spawn()
            {
                Ok(child) => child,
                Err(exc) => {
                    return Ok(failed(
                        "worker_start_failed",
                        &exc.to_string(),
                        Some("Starting OCC worker"),
                        None,
                    ));
                }
            };
            let mut job = Job::new(
                key.clone(),
                job_id,
                path,
                process,
                Instant::now(),
                timeout_s,
            );
            job.stage_timeout = stage_timeout;
            job.operation_timeout = operation_timeout;
            let arc = Arc::new(Mutex::new(job));
            reg.jobs.insert(key.clone(), Arc::clone(&arc));
            let wd_arc = Arc::clone(&arc);
            thread::spawn(move || _watchdog(wd_arc));
            arc
        } else {
            existing.unwrap()
        };
        reg.scopes.insert(scope.to_string(), Arc::clone(&selected));
        selected
    };

    loop {
        let snapshot = {
            let reg = _REGISTRY.lock().unwrap_or_else(|e| e.into_inner());
            let is_current = reg
                .scopes
                .get(scope)
                .is_some_and(|other| Arc::ptr_eq(other, &job_arc));
            let mut job = job_arc.lock().unwrap_or_else(|e| e.into_inner());
            if !is_current {
                let stage = _stage(&job);
                let mut result = failed(
                    "analysis_superseded",
                    "A newer request replaced this analysis. Its result was discarded.",
                    Some(&stage),
                    None,
                );
                let snap = _status(&mut job);
                result.insert("analysis_job".to_string(), Value::Object(snap));
                return Ok(result);
            }
            let snap = _status(&mut job);
            if let Some(ref term) = job.terminal {
                let mut merged = term.clone();
                merged.insert("analysis_job".to_string(), Value::Object(snap));
                merged.insert(
                    "analysis_revision".to_string(),
                    Value::String(revision.clone()),
                );
                return Ok(merged);
            }
            snap
        };
        if let Some(ref mut cb) = progress {
            cb(&snapshot);
        }
        thread::sleep(Duration::from_millis(100));
    }
}
