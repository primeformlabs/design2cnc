//! `POST /api/v1/lathe-cam/feasibility`: the lathe check by math (`lathe_cam.feasibility`)
//! for D2O route options.

use std::collections::VecDeque;
use std::fs;
use std::io::{BufRead, BufReader, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{mpsc, Arc, Condvar, Mutex, OnceLock};
use std::thread;
use std::time::{Duration, Instant};

use sc_py::{JsonMap, ScError, ScResult, Value};
use sha2::{Digest, Sha256};
use uuid::Uuid;

use crate::job_api::{parse_json_strict, problem, ApiResponse, JobProblem, MAX_STEP_BYTES};

pub const CHECK: &str = "lathe_cam.feasibility:check";
pub const WARM: &str = "lathe_cam.feasibility:warm";
/// Unique framing prefix for `lathe-feasibility-worker` stdout IPC lines so OCCT stdout noise
/// never breaks worker JSON framing.
pub const FEASIBILITY_IPC_PREFIX: &str = "\x1e__SC_IPC__";
pub const WARM_MODULES: [&str; 4] = [
    "OCC.Core.STEPControl",
    "classifier.geometry_loader",
    "lathe_cam.v1_engine",
    "lathe_cam.feasibility",
];
const _OFF: [&str; 4] = ["0", "false", "no", "off"];

pub type FeasibilityCheckFn =
    Arc<dyn Fn(&str, &JsonMap<String, Value>) -> ScResult<JsonMap<String, Value>> + Send + Sync>;

static FEASIBILITY_CHECK_HOOK: OnceLock<FeasibilityCheckFn> = OnceLock::new();

pub fn register_feasibility_check(hook: FeasibilityCheckFn) {
    let _ = FEASIBILITY_CHECK_HOOK.set(hook);
}

#[derive(Debug, Clone)]
pub enum FeasibilityWorkerError {
    TimedOut(String),
    Stopped(String),
    NotSendable(String),
    Failed(String),
}

enum WireMsg {
    Json(Value),
    Eof,
}

struct FeasibilityWorker {
    child: Option<Child>,
    stdin: Option<ChildStdin>,
    rx: Option<mpsc::Receiver<WireMsg>>,
    ready: bool,
}

impl FeasibilityWorker {
    fn new() -> Self {
        Self {
            child: None,
            stdin: None,
            rx: None,
            ready: false,
        }
    }

    fn start(&mut self) -> Result<(), String> {
        let exe = std::env::current_exe().map_err(|e| e.to_string())?;
        let mut child = Command::new(exe)
            .arg("worker")
            .arg("lathe-feasibility-worker")
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::inherit())
            .spawn()
            .map_err(|e| e.to_string())?;
        let stdin = child
            .stdin
            .take()
            .ok_or_else(|| "missing worker stdin".to_string())?;
        let stdout = child
            .stdout
            .take()
            .ok_or_else(|| "missing worker stdout".to_string())?;
        let (tx, rx) = mpsc::channel();
        thread::spawn(move || {
            let reader = BufReader::new(stdout);
            for line_res in reader.lines() {
                match line_res {
                    Ok(line) => {
                        let payload = if let Some(rest) = line.strip_prefix(FEASIBILITY_IPC_PREFIX)
                        {
                            rest.trim()
                        } else if let Some(idx) = line.find(FEASIBILITY_IPC_PREFIX) {
                            line[idx + FEASIBILITY_IPC_PREFIX.len()..].trim()
                        } else {
                            // Ignore unframed stdout noise from native OCCT C++ routines.
                            continue;
                        };
                        if payload.is_empty() {
                            continue;
                        }
                        match serde_json::from_str::<Value>(payload) {
                            Ok(v) => {
                                if tx.send(WireMsg::Json(v)).is_err() {
                                    break;
                                }
                            }
                            Err(e) => {
                                // Diagnostics only: a framed line that is not JSON ends the worker.
                                let head: String = payload.chars().take(160).collect();
                                let tail: String = payload
                                    .chars()
                                    .rev()
                                    .take(160)
                                    .collect::<Vec<_>>()
                                    .into_iter()
                                    .rev()
                                    .collect();
                                eprintln!(
                                    "feasibility worker: framed line is not JSON ({e}; {} bytes): {head} ... {tail}",
                                    payload.len()
                                );
                                let _ = tx.send(WireMsg::Eof);
                                break;
                            }
                        }
                    }
                    Err(_) => {
                        let _ = tx.send(WireMsg::Eof);
                        break;
                    }
                }
            }
            let _ = tx.send(WireMsg::Eof);
        });
        self.child = Some(child);
        self.stdin = Some(stdin);
        self.rx = Some(rx);
        self.ready = false;
        Ok(())
    }

    fn recv(&mut self, deadline: Option<Instant>) -> Result<Value, FeasibilityWorkerError> {
        let Some(ref rx) = self.rx else {
            return Err(FeasibilityWorkerError::Stopped(
                "Feasibility worker not running".to_string(),
            ));
        };
        let ev = match deadline {
            Some(dl) => match rx.recv_timeout(dl.saturating_duration_since(Instant::now())) {
                Ok(m) => m,
                Err(mpsc::RecvTimeoutError::Timeout) => {
                    return Err(FeasibilityWorkerError::TimedOut(
                        "The feasibility check exceeded its deadline.".to_string(),
                    ));
                }
                Err(mpsc::RecvTimeoutError::Disconnected) => WireMsg::Eof,
            },
            None => rx.recv().unwrap_or(WireMsg::Eof),
        };
        match ev {
            WireMsg::Json(v) => Ok(v),
            WireMsg::Eof => Err(FeasibilityWorkerError::Stopped(
                "The feasibility worker process stopped.".to_string(),
            )),
        }
    }

    fn call(
        &mut self,
        target: &str,
        args: &[Value],
        deadline: Option<Instant>,
    ) -> Result<Value, FeasibilityWorkerError> {
        if self.child.is_none() {
            if let Err(e) = self.start() {
                return Err(FeasibilityWorkerError::Stopped(e));
            }
        }
        if !self.ready {
            let _ = self.recv(deadline)?;
            self.ready = true;
        }
        let payload = serde_json::json!({ "name": target, "args": args, "kwargs": {} });
        let line = serde_json::to_string(&payload)
            .map_err(|e| FeasibilityWorkerError::NotSendable(e.to_string()))?;
        if let Some(ref mut stdin) = self.stdin {
            if writeln!(stdin, "{line}").is_err() || stdin.flush().is_err() {
                return Err(FeasibilityWorkerError::Stopped(
                    "Feasibility worker pipe closed".to_string(),
                ));
            }
        }
        let msg = self.recv(deadline)?;
        let kind = msg.get("kind").and_then(Value::as_str).unwrap_or("");
        let val = msg.get("value").cloned().unwrap_or(Value::Null);
        match kind {
            "result" => Ok(val),
            "unpicklable" => Err(FeasibilityWorkerError::NotSendable(
                val.as_str().unwrap_or("unserializable result").to_string(),
            )),
            _ => Err(FeasibilityWorkerError::Failed(
                val.as_str()
                    .map(str::to_string)
                    .unwrap_or_else(|| val.to_string()),
            )),
        }
    }

    fn stop(&mut self) {
        if let Some(ref mut stdin) = self.stdin {
            let _ = writeln!(stdin, "null");
            let _ = stdin.flush();
        }
        if let Some(mut child) = self.child.take() {
            if child.try_wait().ok().flatten().is_none() {
                let _ = child.kill();
            }
            let _ = child.wait();
        }
        self.stdin = None;
        self.rx = None;
        self.ready = false;
    }
}

struct WorkerPool {
    state: Mutex<(bool, VecDeque<FeasibilityWorker>)>,
    cv: Condvar,
}

impl WorkerPool {
    fn new(size: usize) -> Self {
        let mut idle = VecDeque::with_capacity(size);
        for _ in 0..size {
            let mut w = FeasibilityWorker::new();
            let _ = w.start();
            idle.push_back(w);
        }
        Self {
            state: Mutex::new((false, idle)),
            cv: Condvar::new(),
        }
    }

    fn call_until(
        &self,
        deadline: Option<Instant>,
        target: &str,
        args: &[Value],
    ) -> Result<Value, FeasibilityWorkerError> {
        let mut worker = {
            let mut guard = self.state.lock().unwrap_or_else(|e| e.into_inner());
            loop {
                if let Some(w) = guard.1.pop_front() {
                    break w;
                }
                if guard.0 {
                    return Err(FeasibilityWorkerError::Stopped(
                        "Feasibility worker pool closed".to_string(),
                    ));
                }
                guard = self.cv.wait(guard).unwrap_or_else(|e| e.into_inner());
            }
        };
        let res = worker.call(target, args, deadline);
        match res {
            Ok(v) => {
                let mut guard = self.state.lock().unwrap_or_else(|e| e.into_inner());
                if guard.0 {
                    drop(guard);
                    worker.stop();
                } else {
                    guard.1.push_back(worker);
                    self.cv.notify_one();
                }
                Ok(v)
            }
            Err(FeasibilityWorkerError::Stopped(msg)) => {
                // Diagnostics only: the exit status of the stopped worker.
                let status = worker.child.as_mut().map(|c| {
                    for _ in 0..20 {
                        match c.try_wait() {
                            Ok(Some(st)) => return st.to_string(),
                            Ok(None) => thread::sleep(Duration::from_millis(50)),
                            Err(e) => return e.to_string(),
                        }
                    }
                    "still running".to_string()
                });
                eprintln!("feasibility worker stopped ({target}): {msg} status={status:?}");
                worker.stop();
                let mut replacement = FeasibilityWorker::new();
                let _ = replacement.start();
                let mut guard = self.state.lock().unwrap_or_else(|e| e.into_inner());
                if !guard.0 {
                    guard.1.push_back(replacement);
                    self.cv.notify_one();
                } else {
                    drop(guard);
                    replacement.stop();
                }
                Err(FeasibilityWorkerError::Stopped(msg))
            }
            Err(FeasibilityWorkerError::TimedOut(msg)) => {
                worker.stop();
                let mut replacement = FeasibilityWorker::new();
                let _ = replacement.start();
                let mut guard = self.state.lock().unwrap_or_else(|e| e.into_inner());
                if !guard.0 {
                    guard.1.push_back(replacement);
                    self.cv.notify_one();
                } else {
                    drop(guard);
                    replacement.stop();
                }
                Err(FeasibilityWorkerError::TimedOut(msg))
            }
            Err(other) => {
                let mut guard = self.state.lock().unwrap_or_else(|e| e.into_inner());
                if guard.0 {
                    drop(guard);
                    worker.stop();
                } else {
                    guard.1.push_back(worker);
                    self.cv.notify_one();
                }
                Err(other)
            }
        }
    }

    fn close(&self) {
        let workers: Vec<FeasibilityWorker> = {
            let mut guard = self.state.lock().unwrap_or_else(|e| e.into_inner());
            guard.0 = true;
            let drained: Vec<FeasibilityWorker> = guard.1.drain(..).collect();
            self.cv.notify_all();
            drained
        };
        for mut w in workers {
            w.stop();
        }
    }
}

fn processes_enabled_env() -> bool {
    let raw = std::env::var("STEP_CLASSIFIER_CLASSIFY_PROCESSES")
        .unwrap_or_else(|_| "1".to_string())
        .trim()
        .to_ascii_lowercase();
    !_OFF.contains(&raw.as_str())
}

#[derive(Clone)]
pub struct FeasibilityService {
    inner: Arc<FeasibilityServiceInner>,
}

struct FeasibilityServiceInner {
    size: usize,
    max_queued: usize,
    timeout_s: f64,
    workers: Option<Arc<WorkerPool>>,
    pending: AtomicUsize,
}

impl FeasibilityService {
    // py: lathe_cam/feasibility_api.py::FeasibilityService.__init__ @ 08e3c9b271b5
    pub fn __init__(
        size: Option<usize>,
        max_queued: Option<usize>,
        timeout_s: Option<f64>,
        processes: Option<bool>,
    ) -> ScResult<Self> {
        let size_raw: isize = match size {
            Some(v) => v as isize,
            None => std::env::var("LATHE_FEASIBILITY_WORKERS")
                .unwrap_or_else(|_| "2".to_string())
                .trim()
                .parse()
                .unwrap_or(2),
        };
        let max_queued_raw: isize = match max_queued {
            Some(v) => v as isize,
            None => std::env::var("LATHE_FEASIBILITY_MAX_QUEUED")
                .unwrap_or_else(|_| "20".to_string())
                .trim()
                .parse()
                .unwrap_or(20),
        };
        let timeout: f64 = match timeout_s {
            Some(v) => v,
            None => std::env::var("LATHE_FEASIBILITY_TIMEOUT_S")
                .unwrap_or_else(|_| "60".to_string())
                .trim()
                .parse()
                .unwrap_or(60.0),
        };
        if size_raw < 1 || max_queued_raw < 0 || !(timeout.is_finite() && timeout > 0.0) {
            return Err(ScError::ValueError(
                "Feasibility limits require WORKERS >= 1, MAX_QUEUED >= 0 and TIMEOUT_S > 0"
                    .to_string(),
            ));
        }
        let size_u = size_raw as usize;
        let use_processes = processes.unwrap_or_else(processes_enabled_env);
        let workers = if use_processes {
            Some(Arc::new(WorkerPool::new(size_u)))
        } else {
            None
        };
        let svc = Self {
            inner: Arc::new(FeasibilityServiceInner {
                size: size_u,
                max_queued: max_queued_raw as usize,
                timeout_s: timeout,
                workers,
                pending: AtomicUsize::new(0),
            }),
        };
        if svc.inner.workers.is_some() {
            for _ in 0..size_u {
                let s = svc.clone();
                thread::spawn(move || s._warm());
            }
        }
        Ok(svc)
    }

    // py: lathe_cam/feasibility_api.py::FeasibilityService._warm @ ab6ba63e9fad
    pub fn _warm(&self) {
        if let Some(ref pool) = self.inner.workers {
            if let Err(err) = pool.call_until(None, WARM, &[]) {
                eprintln!("The lathe feasibility warm-up failed: {err:?}");
            }
        }
    }

    // py: lathe_cam/feasibility_api.py::FeasibilityService._call @ 15e9b81c7024
    pub fn _call(
        &self,
        step_path: &str,
        request: &JsonMap<String, Value>,
    ) -> Result<JsonMap<String, Value>, FeasibilityWorkerError> {
        let Some(ref pool) = self.inner.workers else {
            let Some(hook) = FEASIBILITY_CHECK_HOOK.get() else {
                return Err(FeasibilityWorkerError::Stopped(
                    "Feasibility check hook is not registered".to_string(),
                ));
            };
            return hook(step_path, request)
                .map_err(|e| FeasibilityWorkerError::Failed(e.to_string()));
        };
        let deadline = Instant::now() + Duration::from_secs_f64(self.inner.timeout_s);
        let args = vec![
            Value::String(step_path.to_string()),
            Value::Object(request.clone()),
        ];
        match pool.call_until(Some(deadline), CHECK, &args)? {
            Value::Object(map) => Ok(map),
            other => Err(FeasibilityWorkerError::NotSendable(format!(
                "Feasibility worker returned non-object: {other}"
            ))),
        }
    }

    // py: lathe_cam/feasibility_api.py::FeasibilityService.run @ 6299b31c2101
    pub fn run(
        &self,
        step_path: &Path,
        request: &JsonMap<String, Value>,
    ) -> Result<JsonMap<String, Value>, JobProblem> {
        let current = self.inner.pending.fetch_add(1, Ordering::SeqCst);
        if current >= self.inner.size + self.inner.max_queued {
            self.inner.pending.fetch_sub(1, Ordering::SeqCst);
            return Err(JobProblem::__init__(
                429,
                "feasibility_busy",
                "Too many lathe feasibility checks are waiting. Try again.",
            ));
        }
        let step_str = step_path.to_string_lossy().into_owned();
        let res = self._call(&step_str, request);
        self.inner.pending.fetch_sub(1, Ordering::SeqCst);
        match res {
            Ok(body) => Ok(body),
            Err(FeasibilityWorkerError::TimedOut(msg)) => {
                Err(JobProblem::__init__(504, "feasibility_timeout", msg))
            }
            Err(FeasibilityWorkerError::Stopped(msg))
            | Err(FeasibilityWorkerError::NotSendable(msg))
            | Err(FeasibilityWorkerError::Failed(msg)) => {
                Err(JobProblem::__init__(503, "lathe_cam_unavailable", msg))
            }
        }
    }

    // py: lathe_cam/feasibility_api.py::FeasibilityService.close @ 9842b4c57e1d
    pub fn close(&self) {
        if let Some(ref pool) = self.inner.workers {
            pool.close();
        }
    }
}

// py: lathe_cam/feasibility_api.py::service @ 260ea32a4151
pub fn service(slot: &mut Option<FeasibilityService>) -> ScResult<FeasibilityService> {
    if let Some(ref current) = slot {
        return Ok(current.clone());
    }
    let created = FeasibilityService::__init__(None, None, None, None)?;
    *slot = Some(created.clone());
    Ok(created)
}

pub struct FeasibilityLifespanGuard {
    pub service: FeasibilityService,
    slot: Arc<Mutex<Option<FeasibilityService>>>,
}

impl FeasibilityLifespanGuard {
    pub fn shutdown(self) {
        drop(self);
    }
}

impl Drop for FeasibilityLifespanGuard {
    fn drop(&mut self) {
        self.service.close();
        let mut guard = self.slot.lock().unwrap_or_else(|e| e.into_inner());
        let same = guard
            .as_ref()
            .is_some_and(|cur| Arc::ptr_eq(&cur.inner, &self.service.inner));
        if same {
            *guard = None;
        }
    }
}

// py: lathe_cam/feasibility_api.py::feasibility_lifespan @ 7f8ca6a78a4f
pub fn feasibility_lifespan(
    slot: Arc<Mutex<Option<FeasibilityService>>>,
) -> ScResult<FeasibilityLifespanGuard> {
    let current = {
        let mut guard = slot.lock().unwrap_or_else(|e| e.into_inner());
        service(&mut guard)?
    };
    Ok(FeasibilityLifespanGuard {
        service: current,
        slot,
    })
}

// py: lathe_cam/feasibility_api.py::_request_value @ 379466bb4194
pub fn _request_value(raw: &str) -> Result<JsonMap<String, Value>, JobProblem> {
    let parsed = parse_json_strict(raw)
        .map_err(|exc| JobProblem::__init__(400, "invalid_request", exc.message().to_string()))?;
    let Some(value) = parsed.as_object().cloned() else {
        return Err(JobProblem::__init__(
            400,
            "invalid_request",
            "schema_version must be lathe-cam-request/v1",
        ));
    };
    if value.get("schema_version").and_then(Value::as_str) != Some("lathe-cam-request/v1") {
        return Err(JobProblem::__init__(
            400,
            "invalid_request",
            "schema_version must be lathe-cam-request/v1",
        ));
    }
    for key in ["part", "options"] {
        if let Some(v) = value.get(key) {
            if !v.is_null() && !v.is_object() {
                return Err(JobProblem::__init__(
                    400,
                    "invalid_request",
                    format!("{key} must be an object"),
                ));
            }
        }
    }
    Ok(value)
}

// py: lathe_cam/feasibility_api.py::feasibility @ e8317646ab86
pub fn feasibility(
    svc: &FeasibilityService,
    filename: Option<&str>,
    file_bytes: Option<&[u8]>,
    raw_request: Option<&str>,
) -> ApiResponse {
    let mut temporary: Option<PathBuf> = None;
    let res: Result<ApiResponse, JobProblem> = (|| {
        let (Some(bytes), Some(raw)) = (file_bytes, raw_request) else {
            return Err(JobProblem::__init__(
                400,
                "invalid_request",
                "Multipart file and request JSON are required",
            ));
        };
        let value = _request_value(raw)?;
        if bytes.len() > MAX_STEP_BYTES {
            return Err(JobProblem::__init__(
                413,
                "invalid_request",
                "STEP file exceeds 100 MB",
            ));
        }
        let suffix = Path::new(filename.unwrap_or(""))
            .extension()
            .and_then(|e| e.to_str())
            .map(|e| format!(".{}", e.to_ascii_lowercase()))
            .unwrap_or_default();
        if !matches!(suffix.as_str(), ".step" | ".stp") {
            return Err(JobProblem::__init__(
                400,
                "step_unreadable",
                "Upload a STEP file (.step or .stp)",
            ));
        }
        if bytes.is_empty() {
            return Err(JobProblem::__init__(
                400,
                "step_unreadable",
                "STEP file is empty",
            ));
        }
        let digest = hex::encode(Sha256::digest(bytes));
        let expected = value
            .get("part")
            .and_then(Value::as_object)
            .and_then(|p| p.get("sha256"))
            .and_then(Value::as_str);
        if let Some(exp) = expected {
            if exp != digest {
                return Err(JobProblem::__init__(
                    400,
                    "invalid_request",
                    "part.sha256 does not match the uploaded STEP",
                ));
            }
        }
        let tmp_path = std::env::temp_dir().join(format!(
            "lathe-feasibility-{}.step",
            Uuid::new_v4().simple()
        ));
        if let Err(exc) = fs::write(&tmp_path, bytes) {
            return Err(JobProblem::__init__(
                503,
                "lathe_cam_unavailable",
                format!("Cannot store the STEP upload: {exc}"),
            ));
        }
        temporary = Some(tmp_path.clone());
        let body = svc.run(&tmp_path, &value)?;
        Ok(ApiResponse::json(Value::Object(body), 200))
    })();
    if let Some(ref tmp) = temporary {
        let _ = fs::remove_file(tmp);
    }
    match res {
        Ok(resp) => resp,
        Err(exc) => problem(&exc),
    }
}
