//! Async v1 job handlers and a bounded, single-process queue supervisor.

use std::collections::HashMap;
use std::fmt;
use std::fs::{self, File};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, LazyLock, Mutex, OnceLock};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use sc_py::{JsonMap, ScError, ScResult, Value};
use sha2::{Digest, Sha256};
use uuid::Uuid;

use crate::budgets::request_timeout;
use crate::feature_tolerances::parse_options;
use crate::groove_fit::general_tolerance;
use crate::job_store::{atomic_json, canonical_json, utc_now, JobStore};
use crate::jobs;
use crate::tool_availability::{catalogue_allowed, not_available_items};
use crate::work_dir;

pub static ROOT: LazyLock<PathBuf> =
    LazyLock::new(|| std::env::current_dir().unwrap_or_else(|_| PathBuf::from(".")));

pub const MAX_STEP_BYTES: usize = 100 * 1024 * 1024;
pub const TERMINAL: [&str; 4] = ["succeeded", "failed", "cancelled", "timeout"];
pub const FEASIBILITY_CAPABILITY: &str = "lathe_feasibility_v1";
pub use crate::DEFAULT_ENGINE_VERSION;

pub type TimeoutFn = Arc<dyn Fn(&JsonMap<String, Value>) -> ScResult<f64> + Send + Sync>;
pub type ProgressCallback<'a> = &'a (dyn Fn(&str, f64) + Send + Sync);
pub type ProvisionalCallback<'a> = &'a (dyn Fn(&Value) + Send + Sync);
pub type RunnerFn = Arc<
    dyn for<'a> Fn(
            &str,
            &JsonMap<String, Value>,
            ProgressCallback<'a>,
            &str,
            Option<ProvisionalCallback<'a>>,
        ) -> ScResult<Value>
        + Send
        + Sync,
>;
pub type PlannerFn = Arc<
    dyn for<'a> Fn(&str, &JsonMap<String, Value>, ProvisionalCallback<'a>) -> ScResult<()>
        + Send
        + Sync,
>;
pub type EngineCapabilitiesProvider = Arc<dyn Fn() -> JsonMap<String, Value> + Send + Sync>;

static ENGINE_CAPABILITIES_HOOK: OnceLock<EngineCapabilitiesProvider> = OnceLock::new();

pub fn register_engine_capabilities(provider: EngineCapabilitiesProvider) {
    let _ = ENGINE_CAPABILITIES_HOOK.set(provider);
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct JobProblem {
    pub status: u16,
    pub code: String,
    pub detail: String,
}

impl JobProblem {
    // py: lathe_cam/job_api.py::JobProblem.__init__ @ 60e148402dd6
    pub fn __init__(status: u16, code: impl Into<String>, detail: impl Into<String>) -> Self {
        Self {
            status,
            code: code.into(),
            detail: detail.into(),
        }
    }
}

impl fmt::Display for JobProblem {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} ({}): {}", self.code, self.status, self.detail)
    }
}

impl std::error::Error for JobProblem {}

#[derive(Debug, Clone, PartialEq)]
pub enum ResponseBody {
    Json(Value),
    Bytes(Vec<u8>),
    Empty,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ApiResponse {
    pub status_code: u16,
    pub media_type: String,
    pub headers: HashMap<String, String>,
    pub body: ResponseBody,
}

impl ApiResponse {
    pub fn json(body: Value, status_code: u16) -> Self {
        Self {
            status_code,
            media_type: "application/json".to_string(),
            headers: HashMap::new(),
            body: ResponseBody::Json(body),
        }
    }

    pub fn bytes(data: Vec<u8>, media_type: impl Into<String>) -> Self {
        Self {
            status_code: 200,
            media_type: media_type.into(),
            headers: HashMap::new(),
            body: ResponseBody::Bytes(data),
        }
    }

    pub fn empty(status_code: u16) -> Self {
        Self {
            status_code,
            media_type: String::new(),
            headers: HashMap::new(),
            body: ResponseBody::Empty,
        }
    }
}

// py: lathe_cam/job_api.py::problem @ 06a66153038e
pub fn problem(exc: &JobProblem) -> ApiResponse {
    let mut body = JsonMap::new();
    body.insert("type".to_string(), Value::String("about:blank".to_string()));
    body.insert("title".to_string(), Value::String(exc.code.clone()));
    body.insert("status".to_string(), Value::from(exc.status));
    body.insert("code".to_string(), Value::String(exc.code.clone()));
    body.insert("detail".to_string(), Value::String(exc.detail.clone()));

    let mut headers = HashMap::new();
    if exc.status == 503 {
        headers.insert("Retry-After".to_string(), "60".to_string());
    } else if exc.status == 429 {
        headers.insert("Retry-After".to_string(), "10".to_string());
    }
    ApiResponse {
        status_code: exc.status,
        media_type: "application/problem+json".to_string(),
        headers,
        body: ResponseBody::Json(Value::Object(body)),
    }
}

// py: lathe_cam/job_api.py::reject_json_constant @ df17256b60d6
pub fn reject_json_constant(value: &str) -> ScResult<Value> {
    Err(ScError::ValueError(format!(
        "Non-finite JSON value: {value}"
    )))
}

pub fn parse_json_strict(raw: &str) -> ScResult<Value> {
    let parsed: Value =
        serde_json::from_str(raw).map_err(|e| ScError::ValueError(e.to_string()))?;
    check_finite_json(&parsed)?;
    Ok(parsed)
}

fn check_finite_json(value: &Value) -> ScResult<()> {
    match value {
        Value::Number(n) => {
            if let Some(f) = n.as_f64() {
                if !f.is_finite() {
                    let _ = reject_json_constant(&f.to_string())?;
                }
            }
            Ok(())
        }
        Value::Array(arr) => {
            for item in arr {
                check_finite_json(item)?;
            }
            Ok(())
        }
        Value::Object(map) => {
            for v in map.values() {
                check_finite_json(v)?;
            }
            Ok(())
        }
        _ => Ok(()),
    }
}

// py: lathe_cam/job_api.py::engine_capabilities @ 04cec96e4f24
pub fn engine_capabilities() -> JsonMap<String, Value> {
    let mut schema_versions = JsonMap::new();
    schema_versions.insert(
        "request".to_string(),
        Value::String("lathe-cam-request/v1".to_string()),
    );
    schema_versions.insert(
        "result".to_string(),
        Value::String("lathe-cam-result/v1".to_string()),
    );

    if let Some(hook) = ENGINE_CAPABILITIES_HOOK.get() {
        let mut raw = hook();
        let mut out = JsonMap::new();
        out.insert(
            "engine_version".to_string(),
            raw.shift_remove("engine_version")
                .unwrap_or_else(|| Value::String(crate::v1_engine::ENGINE_VERSION.to_string())),
        );
        out.insert(
            "schema_versions".to_string(),
            raw.shift_remove("schema_versions")
                .unwrap_or_else(|| Value::Object(schema_versions)),
        );
        for (k, v) in raw {
            out.insert(k, v);
        }
        let features = out
            .entry("features".to_string())
            .or_insert_with(|| Value::Array(Vec::new()));
        if let Value::Array(arr) = features {
            let cap_val = Value::String(FEASIBILITY_CAPABILITY.to_string());
            if !arr.contains(&cap_val) {
                arr.push(cap_val);
            }
        }
        return out;
    }

    let posts = vec![Value::String("syntec_22ta_lathe".to_string())];
    let operations: Vec<Value> = [
        "face",
        "od_rough",
        "od_finish",
        "groove_od",
        "part_off",
        "center_drill",
        "drill",
        "ream",
        "id_rough",
        "id_finish",
        "groove_id",
        "thread_od",
        "thread_id",
    ]
    .iter()
    .map(|s| Value::String((*s).to_string()))
    .collect();
    let thread_standards: Vec<Value> = [
        "ISO metric, single-start, right-hand or left-hand, 60-degree",
        "ISO 2904 trapezoidal (Tr), external, single-start, right-hand or left-hand, 30-degree",
    ]
    .iter()
    .map(|s| Value::String((*s).to_string()))
    .collect();
    let mut features: Vec<Value> = [
        "tool_availability_v1",
        "feature_tolerances_v1",
        "provisional_result_v1",
        "hex_stock_v1",
        "d2o_tool_limits_v1",
        "issue_geometry_v1",
        "view_2d_v1",
        "tailstock_v1",
        "section_profile_v1",
        "fast_quote_check_v1",
        "dynamic_tool_assemblies_v1",
        "sawn_blank_v1",
        "second_setup_v1",
        "plate_blank_v1",
        "trapezoidal_thread_v1",
        "relief_groove_v1",
        "tool_catalogue_v1",
        "centre_hole_standard_v1",
        "left_hand_thread_v1",
        "machine_sockets_v1",
        "d2o_tool_categories_v1",
        "modeled_thread_v1",
        "thread_profile_standard_v1",
        "relief_standard_v1",
        "milling_feature_kinds_v1",
        "hex_section_turning_v1",
        "eccentric_disc_v1",
        "worm_profile_standard_v1",
        "thread_offer_evidence_v1",
        "interrupted_thread_v1",
        "modeled_thread_second_setup_v1",
        "turning_target_volume_v1",
        "modeled_thread_setup2_v1",
        "tap_drill_depth_v1",
        "thread_run_in_speed_v1",
        "metric_thread_runout_groove_v1",
        "tool_corner_radius_gap_v1",
        "view_2d_second_setup_v1",
        "material_hardness_v1",
        "thread_profile_trapezoidal_v1",
        "thread_suggestion_v1",
        "chuck_jaw_clearance_v1",
        "collision_detail_v1",
        "setup_verification_v1",
        "as_made_v1",
        "path_reference_v1",
        "tool_side_v1",
        "machine_layout_v1",
    ]
    .iter()
    .map(|s| Value::String((*s).to_string()))
    .collect();
    features.push(Value::String(FEASIBILITY_CAPABILITY.to_string()));

    let mut out = JsonMap::new();
    out.insert(
        "engine_version".to_string(),
        Value::String(DEFAULT_ENGINE_VERSION.to_string()),
    );
    out.insert(
        "schema_versions".to_string(),
        Value::Object(schema_versions),
    );
    out.insert("posts".to_string(), Value::Array(posts));
    out.insert("operations".to_string(), Value::Array(operations));
    out.insert(
        "thread_standards".to_string(),
        Value::Array(thread_standards),
    );
    out.insert("features".to_string(), Value::Array(features));
    out
}

struct PlanningSemaphore {
    permits: Mutex<usize>,
    cv: Condvar,
}

impl PlanningSemaphore {
    fn new(n: usize) -> Self {
        Self {
            permits: Mutex::new(n),
            cv: Condvar::new(),
        }
    }

    fn acquire(&self) -> PlanningPermit<'_> {
        let mut guard = self.permits.lock().unwrap_or_else(|e| e.into_inner());
        while *guard == 0 {
            guard = self.cv.wait(guard).unwrap_or_else(|e| e.into_inner());
        }
        *guard -= 1;
        PlanningPermit { sem: self }
    }
}

struct PlanningPermit<'a> {
    sem: &'a PlanningSemaphore,
}

impl Drop for PlanningPermit<'_> {
    fn drop(&mut self) {
        let mut guard = self.sem.permits.lock().unwrap_or_else(|e| e.into_inner());
        *guard += 1;
        self.sem.cv.notify_one();
    }
}

#[derive(Default)]
struct JobServiceState {
    jobs: HashMap<String, JsonMap<String, Value>>,
    active_tasks: HashMap<String, JoinHandle<()>>,
    active_planning: HashMap<String, JoinHandle<()>>,
    started: bool,
    closing: bool,
}

pub struct JobServiceOptions {
    pub root: Option<PathBuf>,
    pub runner: Option<RunnerFn>,
    pub max_running: Option<usize>,
    pub max_queued: Option<usize>,
    pub worker_command: Option<Vec<String>>,
    pub engine_version: Option<String>,
    pub planner: Option<PlannerFn>,
    pub planner_command: Option<Vec<String>>,
    pub max_planning: Option<usize>,
    pub planning_timeout_s: Option<f64>,
    pub store_folder: String,
    pub timeout_for: Option<TimeoutFn>,
    pub unavailable_code: String,
}

impl Default for JobServiceOptions {
    fn default() -> Self {
        Self {
            root: None,
            runner: None,
            max_running: None,
            max_queued: None,
            worker_command: None,
            engine_version: None,
            planner: None,
            planner_command: None,
            max_planning: None,
            planning_timeout_s: None,
            store_folder: "lathe_jobs".to_string(),
            timeout_for: None,
            unavailable_code: "lathe_cam_unavailable".to_string(),
        }
    }
}

struct JobServiceInner {
    store: JobStore,
    timeout_for: Option<TimeoutFn>,
    unavailable_code: String,
    runner: Option<RunnerFn>,
    worker_command: Vec<String>,
    planner: Option<PlannerFn>,
    planner_command: Vec<String>,
    max_planning: usize,
    planning_timeout_s: f64,
    planning_slots: PlanningSemaphore,
    max_running: usize,
    max_queued: usize,
    engine_version: String,
    state: Mutex<JobServiceState>,
}

#[derive(Clone)]
pub struct JobService {
    inner: Arc<JobServiceInner>,
}

impl JobService {
    pub fn store(&self) -> &JobStore {
        &self.inner.store
    }

    pub fn unavailable_code(&self) -> &str {
        &self.inner.unavailable_code
    }

    // py: lathe_cam/job_api.py::JobService.__init__ @ 4aa46d27c049
    pub fn __init__(opts: JobServiceOptions) -> ScResult<Self> {
        let root_path = opts.root.unwrap_or_else(|| {
            PathBuf::from(
                std::env::var("STEP_CLASSIFIER_API_DIR")
                    .unwrap_or_else(|_| "data/api_parts".to_string()),
            )
        });
        let store = JobStore::__init__(root_path, Some(&opts.store_folder))?;
        let exe = std::env::current_exe()
            .map(|p| p.to_string_lossy().into_owned())
            .unwrap_or_else(|_| "step-classifier".to_string());
        let worker_command = opts.worker_command.unwrap_or_else(|| {
            vec![
                exe.clone(),
                "worker".to_string(),
                "lathe-v1-worker".to_string(),
            ]
        });
        let planner_command = opts.planner_command.unwrap_or_else(|| {
            vec![
                exe,
                "worker".to_string(),
                "lathe-v1-provisional-worker".to_string(),
            ]
        });
        let max_planning_raw: isize = match opts.max_planning {
            Some(v) => v as isize,
            None => std::env::var("LATHE_CAM_MAX_PLANNING")
                .unwrap_or_else(|_| "2".to_string())
                .trim()
                .parse()
                .unwrap_or(2),
        };
        let planning_timeout_s: f64 = match opts.planning_timeout_s {
            Some(v) => v,
            None => std::env::var("LATHE_CAM_PLANNING_TIMEOUT_S")
                .unwrap_or_else(|_| "60".to_string())
                .trim()
                .parse()
                .unwrap_or(60.0),
        };
        if max_planning_raw < 0 || !(planning_timeout_s > 0.0) {
            return Err(ScError::ValueError(
                "Planning limits require MAX_PLANNING >= 0 and PLANNING_TIMEOUT_S > 0".to_string(),
            ));
        }
        let max_running_raw: isize = match opts.max_running {
            Some(v) => v as isize,
            None => std::env::var("LATHE_CAM_MAX_RUNNING")
                .unwrap_or_else(|_| "2".to_string())
                .trim()
                .parse()
                .unwrap_or(2),
        };
        let max_queued_raw: isize = match opts.max_queued {
            Some(v) => v as isize,
            None => std::env::var("LATHE_CAM_MAX_QUEUED")
                .unwrap_or_else(|_| "20".to_string())
                .trim()
                .parse()
                .unwrap_or(20),
        };
        if max_running_raw < 1 || max_queued_raw < 0 {
            return Err(ScError::ValueError(
                "Job limits require MAX_RUNNING >= 1 and MAX_QUEUED >= 0".to_string(),
            ));
        }
        let engine_version = opts.engine_version.unwrap_or_else(|| {
            engine_capabilities()
                .get("engine_version")
                .and_then(Value::as_str)
                .unwrap_or(DEFAULT_ENGINE_VERSION)
                .to_string()
        });
        let max_planning = max_planning_raw as usize;
        Ok(Self {
            inner: Arc::new(JobServiceInner {
                store,
                timeout_for: opts.timeout_for,
                unavailable_code: opts.unavailable_code,
                runner: opts.runner,
                worker_command,
                planner: opts.planner,
                planner_command,
                max_planning,
                planning_timeout_s,
                planning_slots: PlanningSemaphore::new(max_planning.max(1)),
                max_running: max_running_raw as usize,
                max_queued: max_queued_raw as usize,
                engine_version,
                state: Mutex::new(JobServiceState::default()),
            }),
        })
    }

    // py: lathe_cam/job_api.py::JobService.start @ fb4d24972e2d
    pub fn start(&self) -> ScResult<()> {
        let mut state = self.inner.state.lock().unwrap_or_else(|e| e.into_inner());
        if state.started {
            return Ok(());
        }
        state.closing = false;
        state.jobs.clear();
        for rec_val in self.inner.store.records()? {
            if let Some(mut rec) = rec_val.as_object().cloned() {
                let job_id = rec
                    .get("job_id")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string();
                if job_id.is_empty() {
                    continue;
                }
                let st = rec
                    .get("status")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string();
                if matches!(st.as_str(), "queued" | "running") {
                    let mut err = JsonMap::new();
                    err.insert(
                        "code".to_string(),
                        Value::String("service_restarted".to_string()),
                    );
                    err.insert(
                        "message".to_string(),
                        Value::String("Service restarted before the job completed".to_string()),
                    );
                    self._finish(&mut rec, "failed", Some(Value::Object(err)));
                }
                state.jobs.insert(job_id, rec);
            }
        }
        state.started = true;
        Ok(())
    }

    // py: lathe_cam/job_api.py::JobService._finish @ b977ac4d3dff
    pub fn _finish(&self, record: &mut JsonMap<String, Value>, status: &str, error: Option<Value>) {
        record.insert("status".to_string(), Value::String(status.to_string()));
        record.insert("finished_at".to_string(), Value::String(utc_now()));
        record.insert("error".to_string(), error.unwrap_or(Value::Null));
        if status == "succeeded" {
            record.insert("stage".to_string(), Value::String("completed".to_string()));
            record.insert("progress_pct".to_string(), Value::from(100.0));
        }
        let _ = self.inner.store.save(&Value::Object(record.clone()));
    }

    // py: lathe_cam/job_api.py::JobService._record @ 98ab931057fc
    pub fn _record(&self, job_id: &str) -> Result<JsonMap<String, Value>, JobProblem> {
        self.inner
            .store
            .directory(job_id)
            .map_err(|_| JobProblem::__init__(404, "job_not_found", "Unknown job id"))?;
        let state = self.inner.state.lock().unwrap_or_else(|e| e.into_inner());
        state
            .jobs
            .get(job_id)
            .cloned()
            .ok_or_else(|| JobProblem::__init__(404, "job_not_found", "Unknown job id"))
    }

    // py: lathe_cam/job_api.py::JobService.snapshot @ 812064be650e
    pub fn snapshot(&self, job_id: &str) -> Result<JsonMap<String, Value>, JobProblem> {
        let record = self._record(job_id)?;
        let mut body = JsonMap::new();
        for key in [
            "job_id",
            "status",
            "stage",
            "progress_pct",
            "created_at",
            "finished_at",
            "error",
        ] {
            body.insert(
                key.to_string(),
                record.get(key).cloned().unwrap_or(Value::Null),
            );
        }
        let status = record.get("status").and_then(Value::as_str).unwrap_or("");
        if status == "succeeded" {
            if let Ok(res) = self.inner.store.result(job_id) {
                body.insert("result".to_string(), res);
            }
        } else if matches!(status, "queued" | "running") {
            if let Some(provisional) = self._provisional(job_id) {
                body.insert("provisional_result".to_string(), Value::Object(provisional));
            }
        }
        Ok(body)
    }

    // py: lathe_cam/job_api.py::JobService._provisional @ 7864436c5b8f
    pub fn _provisional(&self, job_id: &str) -> Option<JsonMap<String, Value>> {
        let dir = self.inner.store.directory(job_id).ok()?;
        let text = fs::read_to_string(dir.join("provisional.json")).ok()?;
        let parsed = parse_json_strict(&text).ok()?;
        parsed.as_object().cloned()
    }

    // py: lathe_cam/job_api.py::JobService._dispatch @ 0e278a3f2efc
    fn dispatch_locked(&self, state: &mut JobServiceState) {
        if state.closing {
            return;
        }
        let mut to_start: Vec<String> = Vec::new();
        for (job_id, record) in state.jobs.iter_mut() {
            if state.active_tasks.len() + to_start.len() >= self.inner.max_running {
                break;
            }
            if record.get("status").and_then(Value::as_str) == Some("queued") {
                record.insert("status".to_string(), Value::String("running".to_string()));
                record.insert("started_at".to_string(), Value::String(utc_now()));
                record.insert("stage".to_string(), Value::String("starting".to_string()));
                let _ = self.inner.store.save(&Value::Object(record.clone()));
                to_start.push(job_id.clone());
            }
        }
        for job_id in to_start {
            let svc = self.clone();
            let jid = job_id.clone();
            let handle = thread::spawn(move || svc._execute(&jid));
            state.active_tasks.insert(job_id, handle);
        }
    }

    pub fn _dispatch(&self) {
        let mut state = self.inner.state.lock().unwrap_or_else(|e| e.into_inner());
        self.dispatch_locked(&mut state);
    }

    // py: lathe_cam/job_api.py::JobService.submit @ 573523573b60
    pub fn submit(
        &self,
        upload_path: &Path,
        step_sha256: &str,
        request: &JsonMap<String, Value>,
        idempotency_key: Option<&str>,
    ) -> Result<(u16, JsonMap<String, Value>), JobProblem> {
        let timeout = match &self.inner.timeout_for {
            Some(tf) => tf(request),
            None => request_timeout(Some(request)),
        }
        .map_err(|e| JobProblem::__init__(400, "invalid_request", e.message().to_string()))?;

        let req_canonical = canonical_json(&Value::Object(request.clone()))
            .map_err(|e| JobProblem::__init__(400, "invalid_request", e.to_string()))?;
        let request_hash = hex::encode(Sha256::digest(req_canonical.as_bytes()));
        let cache_input = canonical_json(&Value::Array(vec![
            Value::String(step_sha256.to_string()),
            Value::String(request_hash.clone()),
            Value::String(self.inner.engine_version.clone()),
        ]))
        .map_err(|e| JobProblem::__init__(400, "invalid_request", e.to_string()))?;
        let cache_key = hex::encode(Sha256::digest(cache_input.as_bytes()));

        let mut state = self.inner.state.lock().unwrap_or_else(|e| e.into_inner());
        if state.closing {
            return Err(JobProblem::__init__(
                429,
                "ENGINE_BUSY",
                "Service is shutting down",
            ));
        }
        if let Some(idem) = idempotency_key.filter(|s| !s.is_empty()) {
            for record in state.jobs.values() {
                if let Some(resp) = record
                    .get("idempotency_responses")
                    .and_then(Value::as_object)
                    .and_then(|m| m.get(idem))
                    .and_then(Value::as_object)
                {
                    return Ok((200, resp.clone()));
                }
            }
        }
        let cached_match = state.jobs.values_mut().find(|record| {
            record.get("status").and_then(Value::as_str) == Some("succeeded")
                && record.get("cache_key").and_then(Value::as_str) == Some(cache_key.as_str())
        });
        if let Some(record) = cached_match {
            let mut response = JsonMap::new();
            response.insert(
                "job_id".to_string(),
                record.get("job_id").cloned().unwrap_or(Value::Null),
            );
            response.insert("status".to_string(), Value::String("succeeded".to_string()));
            if let Some(idem) = idempotency_key.filter(|s| !s.is_empty()) {
                let idems = record
                    .entry("idempotency_responses".to_string())
                    .or_insert_with(|| Value::Object(JsonMap::new()));
                if let Value::Object(ref mut map) = idems {
                    map.insert(idem.to_string(), Value::Object(response.clone()));
                }
                if let Err(exc) = self.inner.store.save(&Value::Object(record.clone())) {
                    return Err(JobProblem::__init__(
                        503,
                        self.inner.unavailable_code.clone(),
                        format!(
                            "Cannot save job storage at {}: {}",
                            self.inner.store.root.display(),
                            exc.message()
                        ),
                    ));
                }
            }
            return Ok((200, response));
        }

        let queued = state
            .jobs
            .values()
            .filter(|r| r.get("status").and_then(Value::as_str) == Some("queued"))
            .count();
        if state.active_tasks.len() >= self.inner.max_running && queued >= self.inner.max_queued {
            return Err(JobProblem::__init__(
                429,
                "ENGINE_BUSY",
                "CAM job queue is full",
            ));
        }

        let job_id = Uuid::new_v4().simple().to_string();
        let mut response = JsonMap::new();
        response.insert("job_id".to_string(), Value::String(job_id.clone()));
        response.insert("status".to_string(), Value::String("queued".to_string()));

        let directory = self.inner.store.directory(&job_id).map_err(|e| {
            JobProblem::__init__(503, self.inner.unavailable_code.clone(), e.to_string())
        })?;

        let prep = (|| -> std::io::Result<JsonMap<String, Value>> {
            fs::create_dir(&directory)?;
            fs::create_dir(directory.join("files"))?;
            fs::rename(upload_path, directory.join("part.step"))?;
            let mut idems = JsonMap::new();
            if let Some(idem) = idempotency_key.filter(|s| !s.is_empty()) {
                idems.insert(idem.to_string(), Value::Object(response.clone()));
            }
            let mut record = JsonMap::new();
            record.insert("job_id".to_string(), Value::String(job_id.clone()));
            record.insert("status".to_string(), Value::String("queued".to_string()));
            record.insert("stage".to_string(), Value::String("queued".to_string()));
            record.insert("progress_pct".to_string(), Value::from(0.0));
            record.insert("created_at".to_string(), Value::String(utc_now()));
            record.insert("started_at".to_string(), Value::Null);
            record.insert("finished_at".to_string(), Value::Null);
            record.insert("request".to_string(), Value::Object(request.clone()));
            record.insert("request_sha256".to_string(), Value::String(request_hash));
            record.insert(
                "step_sha256".to_string(),
                Value::String(step_sha256.to_string()),
            );
            record.insert(
                "engine_version".to_string(),
                Value::String(self.inner.engine_version.clone()),
            );
            record.insert("cache_key".to_string(), Value::String(cache_key));
            record.insert("timeout_s".to_string(), Value::from(timeout));
            record.insert(
                "idempotency_key".to_string(),
                idempotency_key
                    .map(|s| Value::String(s.to_string()))
                    .unwrap_or(Value::Null),
            );
            record.insert("error".to_string(), Value::Null);
            record.insert("idempotency_responses".to_string(), Value::Object(idems));
            self.inner
                .store
                .save(&Value::Object(record.clone()))
                .map_err(|e| {
                    std::io::Error::new(std::io::ErrorKind::Other, e.message().to_string())
                })?;
            Ok(record)
        })();

        let record = match prep {
            Ok(rec) => rec,
            Err(exc) => {
                let _ = self.inner.store.delete(&job_id);
                return Err(JobProblem::__init__(
                    503,
                    self.inner.unavailable_code.clone(),
                    format!(
                        "Cannot prepare job storage at {}: {exc}",
                        directory.display()
                    ),
                ));
            }
        };

        state.jobs.insert(job_id.clone(), record);
        self.dispatch_locked(&mut state);
        let still_queued = state
            .jobs
            .get(&job_id)
            .and_then(|r| r.get("status"))
            .and_then(Value::as_str)
            == Some("queued");
        if still_queued
            && self.inner.max_planning > 0
            && (self.inner.runner.is_none() || self.inner.planner.is_some())
        {
            let svc = self.clone();
            let jid = job_id.clone();
            let handle = thread::spawn(move || svc._plan(&jid));
            state.active_planning.insert(job_id, handle);
        }
        Ok((202, response))
    }

    // py: lathe_cam/job_api.py::JobService._progress @ 2653230bc0f0
    pub fn _progress(&self, job_id: &str) {
        let Ok(dir) = self.inner.store.directory(job_id) else {
            return;
        };
        let Ok(text) = fs::read_to_string(dir.join("progress.json")) else {
            return;
        };
        let Ok(val) = serde_json::from_str::<JsonMap<String, Value>>(&text) else {
            return;
        };
        let Some(pct) = val.get("progress_pct").and_then(Value::as_f64) else {
            return;
        };
        if !pct.is_finite() {
            return;
        }
        let stage = match val.get("stage") {
            Some(Value::String(s)) => s.clone(),
            Some(other) => other.to_string(),
            None => return,
        };
        let clamped_pct = pct.clamp(0.0, 100.0);
        let mut state = self.inner.state.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(record) = state.jobs.get_mut(job_id) {
            let cur_stage = record.get("stage").and_then(Value::as_str);
            let cur_pct = record.get("progress_pct").and_then(Value::as_f64);
            if cur_stage != Some(stage.as_str()) || cur_pct != Some(clamped_pct) {
                record.insert("stage".to_string(), Value::String(stage));
                record.insert("progress_pct".to_string(), Value::from(clamped_pct));
                let _ = self.inner.store.save(&Value::Object(record.clone()));
            }
        }
    }

    // py: lathe_cam/job_api.py::JobService._plan @ a0c402420576
    pub fn _plan(&self, job_id: &str) {
        let Ok(directory) = self.inner.store.directory(job_id) else {
            return;
        };
        let _permit = self.inner.planning_slots.acquire();
        let (is_queued, req_map) = {
            let state = self.inner.state.lock().unwrap_or_else(|e| e.into_inner());
            let rec = state.jobs.get(job_id);
            let q = rec.and_then(|r| r.get("status")).and_then(Value::as_str) == Some("queued");
            let req = rec
                .and_then(|r| r.get("request"))
                .and_then(Value::as_object)
                .cloned()
                .unwrap_or_default();
            (q, req)
        };
        if !is_queued || directory.join("provisional.json").exists() {
            let mut state = self.inner.state.lock().unwrap_or_else(|e| e.into_inner());
            state.active_planning.remove(job_id);
            return;
        }

        let mut process: Option<Child> = None;
        let mut planner_handle: Option<JoinHandle<()>> = None;
        let planner_done = Arc::new(AtomicBool::new(false));

        if let Some(ref planner) = self.inner.planner {
            let planner_fn = Arc::clone(planner);
            let step_path = directory.join("part.step").to_string_lossy().into_owned();
            let dir_clone = directory.clone();
            let done_flag = Arc::clone(&planner_done);
            planner_handle = Some(thread::spawn(move || {
                let cb = |val: &Value| {
                    let _ = atomic_json(dir_clone.join("provisional.json"), val);
                };
                let _ = planner_fn(&step_path, &req_map, &cb);
                done_flag.store(true, Ordering::SeqCst);
            }));
        } else if self.inner.runner.is_none() {
            if let Ok(log) = File::create(directory.join("planner.log")) {
                if let Ok(log_err) = log.try_clone() {
                    if let Some((prog, args)) = self.inner.planner_command.split_first() {
                        if let Ok(child) = Command::new(prog)
                            .args(args)
                            .arg(&directory)
                            .current_dir(&*ROOT)
                            .stdout(Stdio::from(log))
                            .stderr(Stdio::from(log_err))
                            .spawn()
                        {
                            process = Some(child);
                        }
                    }
                }
            }
        }

        let started = Instant::now();
        loop {
            let keep_going = {
                let state = self.inner.state.lock().unwrap_or_else(|e| e.into_inner());
                let st = state
                    .jobs
                    .get(job_id)
                    .and_then(|r| r.get("status"))
                    .and_then(Value::as_str)
                    .unwrap_or("");
                matches!(st, "queued" | "running") && !state.closing
            };
            if !keep_going {
                break;
            }
            let completed = if planner_handle.is_some() {
                planner_done.load(Ordering::SeqCst)
            } else if let Some(ref mut child) = process {
                child.try_wait().ok().flatten().is_some()
            } else {
                true
            };
            if completed {
                break;
            }
            if started.elapsed().as_secs_f64() >= self.inner.planning_timeout_s {
                break;
            }
            thread::sleep(Duration::from_millis(50));
        }

        if let Some(mut child) = process {
            if child.try_wait().ok().flatten().is_none() {
                let _ = child.kill();
            }
            let _ = child.wait();
        }
        if let Some(h) = planner_handle {
            let _ = h.join();
        }
        let mut state = self.inner.state.lock().unwrap_or_else(|e| e.into_inner());
        state.active_planning.remove(job_id);
    }

    // py: lathe_cam/job_api.py::JobService._execute @ d1349db6e04e
    pub fn _execute(&self, job_id: &str) {
        let Ok(directory) = self.inner.store.directory(job_id) else {
            return;
        };
        let (is_running, req_map, timeout_s) = {
            let state = self.inner.state.lock().unwrap_or_else(|e| e.into_inner());
            let rec = state.jobs.get(job_id);
            let running =
                rec.and_then(|r| r.get("status")).and_then(Value::as_str) == Some("running");
            let req = rec
                .and_then(|r| r.get("request"))
                .and_then(Value::as_object)
                .cloned()
                .unwrap_or_default();
            let timeout = rec
                .and_then(|r| r.get("timeout_s"))
                .and_then(Value::as_f64)
                .unwrap_or(900.0);
            (running, req, timeout)
        };
        if !is_running {
            let mut state = self.inner.state.lock().unwrap_or_else(|e| e.into_inner());
            state.active_tasks.remove(job_id);
            self.dispatch_locked(&mut state);
            return;
        }

        let started = Instant::now();
        let mut process: Option<Child> = None;
        let runner_result: Arc<Mutex<Option<ScResult<Value>>>> = Arc::new(Mutex::new(None));
        let mut runner_handle: Option<JoinHandle<()>> = None;

        if let Some(ref runner) = self.inner.runner {
            let runner_fn = Arc::clone(runner);
            let step_path = directory.join("part.step").to_string_lossy().into_owned();
            let files_dir = directory.join("files").to_string_lossy().into_owned();
            let dir_clone = directory.clone();
            let res_slot = Arc::clone(&runner_result);
            runner_handle = Some(thread::spawn(move || {
                let progress_cb = |stage: &str, pct: f64| {
                    let mut obj = JsonMap::new();
                    obj.insert("stage".to_string(), Value::String(stage.to_string()));
                    obj.insert("progress_pct".to_string(), Value::from(pct));
                    let _ = atomic_json(dir_clone.join("progress.json"), &Value::Object(obj));
                };
                let prov_cb = |val: &Value| {
                    let _ = atomic_json(dir_clone.join("provisional.json"), val);
                };
                let outcome = runner_fn(
                    &step_path,
                    &req_map,
                    &progress_cb,
                    &files_dir,
                    Some(&prov_cb),
                );
                *res_slot.lock().unwrap_or_else(|e| e.into_inner()) = Some(outcome);
            }));
        } else {
            let spawn_res = File::create(directory.join("worker.log")).and_then(|log| {
                let log_err = log.try_clone()?;
                let (prog, args) = self.inner.worker_command.split_first().ok_or_else(|| {
                    std::io::Error::new(std::io::ErrorKind::NotFound, "empty worker command")
                })?;
                Command::new(prog)
                    .args(args)
                    .arg(&directory)
                    .current_dir(&*ROOT)
                    .stdout(Stdio::from(log))
                    .stderr(Stdio::from(log_err))
                    .spawn()
            });
            match spawn_res {
                Ok(child) => process = Some(child),
                Err(exc) => {
                    let mut state = self.inner.state.lock().unwrap_or_else(|e| e.into_inner());
                    if let Some(record) = state.jobs.get_mut(job_id) {
                        if record.get("status").and_then(Value::as_str) == Some("running") {
                            let mut err = JsonMap::new();
                            err.insert(
                                "code".to_string(),
                                Value::String("engine_failed".to_string()),
                            );
                            err.insert("message".to_string(), Value::String(exc.to_string()));
                            self._finish(record, "failed", Some(Value::Object(err)));
                        }
                    }
                    state.active_tasks.remove(job_id);
                    self.dispatch_locked(&mut state);
                    return;
                }
            }
        }

        loop {
            let still_running = {
                let state = self.inner.state.lock().unwrap_or_else(|e| e.into_inner());
                state
                    .jobs
                    .get(job_id)
                    .and_then(|r| r.get("status"))
                    .and_then(Value::as_str)
                    == Some("running")
            };
            if !still_running {
                break;
            }
            self._progress(job_id);
            if started.elapsed().as_secs_f64() >= timeout_s {
                let mut state = self.inner.state.lock().unwrap_or_else(|e| e.into_inner());
                if let Some(record) = state.jobs.get_mut(job_id) {
                    let mut err = JsonMap::new();
                    err.insert("code".to_string(), Value::String("timeout".to_string()));
                    err.insert(
                        "message".to_string(),
                        Value::String("Job exceeded its wall-clock budget".to_string()),
                    );
                    self._finish(record, "timeout", Some(Value::Object(err)));
                }
                break;
            }

            if runner_handle.is_some() {
                let done_opt = runner_result
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .take();
                if let Some(res) = done_opt {
                    let outcome = res.and_then(|val| {
                        if !val.is_object() {
                            return Err(ScError::ValueError(
                                "Engine returned a non-object result".to_string(),
                            ));
                        }
                        atomic_json(directory.join("result.json"), &val)?;
                        let stored = self.inner.store.result(job_id)?;
                        if !stored.is_object() {
                            return Err(ScError::ValueError(
                                "Engine returned a non-object result".to_string(),
                            ));
                        }
                        Ok(())
                    });
                    let mut state = self.inner.state.lock().unwrap_or_else(|e| e.into_inner());
                    if let Some(record) = state.jobs.get_mut(job_id) {
                        if record.get("status").and_then(Value::as_str) == Some("running") {
                            match outcome {
                                Ok(()) => self._finish(record, "succeeded", None),
                                Err(exc) => {
                                    let mut err = JsonMap::new();
                                    err.insert(
                                        "code".to_string(),
                                        Value::String("engine_failed".to_string()),
                                    );
                                    err.insert(
                                        "message".to_string(),
                                        Value::String(exc.message().to_string()),
                                    );
                                    self._finish(record, "failed", Some(Value::Object(err)));
                                }
                            }
                        }
                    }
                    break;
                }
            } else if let Some(ref mut child) = process {
                if let Ok(Some(exit_status)) = child.try_wait() {
                    let rc = crate::jobs::py_returncode(&exit_status);
                    let mut state = self.inner.state.lock().unwrap_or_else(|e| e.into_inner());
                    if let Some(record) = state.jobs.get_mut(job_id) {
                        if record.get("status").and_then(Value::as_str) == Some("running") {
                            if !exit_status.success() {
                                let err_val = fs::read_to_string(directory.join("error.json"))
                                    .ok()
                                    .and_then(|t| serde_json::from_str::<Value>(&t).ok())
                                    .unwrap_or_else(|| {
                                        let mut m = JsonMap::new();
                                        m.insert(
                                            "code".to_string(),
                                            Value::String("engine_failed".to_string()),
                                        );
                                        m.insert(
                                            "message".to_string(),
                                            Value::String(format!("Worker exited with code {rc}")),
                                        );
                                        Value::Object(m)
                                    });
                                self._finish(record, "failed", Some(err_val));
                            } else {
                                match self.inner.store.result(job_id) {
                                    Ok(v) if v.is_object() => {
                                        self._finish(record, "succeeded", None);
                                    }
                                    Ok(_) => {
                                        let mut m = JsonMap::new();
                                        m.insert(
                                            "code".to_string(),
                                            Value::String("engine_failed".to_string()),
                                        );
                                        m.insert(
                                            "message".to_string(),
                                            Value::String(
                                                "Engine returned a non-object result".to_string(),
                                            ),
                                        );
                                        self._finish(record, "failed", Some(Value::Object(m)));
                                    }
                                    Err(exc) => {
                                        let mut m = JsonMap::new();
                                        m.insert(
                                            "code".to_string(),
                                            Value::String("engine_failed".to_string()),
                                        );
                                        m.insert(
                                            "message".to_string(),
                                            Value::String(exc.message().to_string()),
                                        );
                                        self._finish(record, "failed", Some(Value::Object(m)));
                                    }
                                }
                            }
                        }
                    }
                    break;
                }
            }
            thread::sleep(Duration::from_millis(20));
        }

        if let Some(mut child) = process {
            if child.try_wait().ok().flatten().is_none() {
                let _ = child.kill();
            }
            let _ = child.wait();
        }
        if let Some(h) = runner_handle {
            let _ = h.join();
        }
        let mut state = self.inner.state.lock().unwrap_or_else(|e| e.into_inner());
        state.active_tasks.remove(job_id);
        self.dispatch_locked(&mut state);
    }

    // py: lathe_cam/job_api.py::JobService.cancel @ ed8954e4ab87
    pub fn cancel(&self, job_id: &str) -> Result<JsonMap<String, Value>, JobProblem> {
        let (task_handle, plan_handle) = {
            self.inner
                .store
                .directory(job_id)
                .map_err(|_| JobProblem::__init__(404, "job_not_found", "Unknown job id"))?;
            let mut state = self.inner.state.lock().unwrap_or_else(|e| e.into_inner());
            let record = state
                .jobs
                .get_mut(job_id)
                .ok_or_else(|| JobProblem::__init__(404, "job_not_found", "Unknown job id"))?;
            let st = record.get("status").and_then(Value::as_str).unwrap_or("");
            if !TERMINAL.contains(&st) {
                self._finish(record, "cancelled", None);
            }
            (
                state.active_tasks.remove(job_id),
                state.active_planning.remove(job_id),
            )
        };
        if let Some(h) = task_handle {
            let _ = h.join();
        }
        if let Some(h) = plan_handle {
            let _ = h.join();
        }
        self.snapshot(job_id)
    }

    // py: lathe_cam/job_api.py::JobService.delete @ 5b2ebc52c3bc
    pub fn delete(&self, job_id: &str) -> Result<(), JobProblem> {
        let _ = self.cancel(job_id)?;
        let mut state = self.inner.state.lock().unwrap_or_else(|e| e.into_inner());
        if !state.jobs.contains_key(job_id) {
            return Err(JobProblem::__init__(404, "job_not_found", "Unknown job id"));
        }
        let _ = self.inner.store.delete(job_id);
        state.jobs.remove(job_id);
        Ok(())
    }

    // py: lathe_cam/job_api.py::JobService.close @ acce4671c773
    pub fn close(&self) {
        let (tasks, plans): (Vec<JoinHandle<()>>, Vec<JoinHandle<()>>) = {
            let mut state = self.inner.state.lock().unwrap_or_else(|e| e.into_inner());
            state.closing = true;
            for record in state.jobs.values_mut() {
                let st = record.get("status").and_then(Value::as_str).unwrap_or("");
                if !TERMINAL.contains(&st) {
                    self._finish(record, "cancelled", None);
                }
            }
            (
                state.active_tasks.drain().map(|(_, h)| h).collect(),
                state.active_planning.drain().map(|(_, h)| h).collect(),
            )
        };
        for h in tasks {
            let _ = h.join();
        }
        for h in plans {
            let _ = h.join();
        }
        let mut state = self.inner.state.lock().unwrap_or_else(|e| e.into_inner());
        state.started = false;
    }
}

// py: lathe_cam/job_api.py::_probe_job_store @ 119a0bedf1c4
pub fn _probe_job_store(root: &Path) -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    let probe_res = (|| -> std::io::Result<()> {
        fs::create_dir_all(root)?;
        let tmp_path = root.join(format!(".lathe-probe-{}", Uuid::new_v4().simple()));
        let mut file = File::create(&tmp_path)?;
        file.write_all(b"lathe CAM storage probe\n")?;
        file.flush()?;
        drop(file);
        let _ = fs::remove_file(&tmp_path);
        Ok(())
    })();
    match probe_res {
        Ok(()) => {
            out.insert("ok".to_string(), Value::Bool(true));
            out.insert(
                "path".to_string(),
                Value::String(root.to_string_lossy().into_owned()),
            );
        }
        Err(exc) => {
            out.insert("ok".to_string(), Value::Bool(false));
            out.insert(
                "path".to_string(),
                Value::String(root.to_string_lossy().into_owned()),
            );
            out.insert("error".to_string(), Value::String(exc.to_string()));
        }
    }
    out
}

// py: lathe_cam/job_api.py::probe_storage @ 524836fc512c
pub fn probe_storage(svc: &JobService) -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    out.insert("work_dir".to_string(), Value::Object(work_dir::probe()));
    out.insert(
        "job_store".to_string(),
        Value::Object(_probe_job_store(&svc.store().root)),
    );
    out
}

// py: lathe_cam/job_api.py::_cleanup_work_directories @ fc81b9b39bc4
pub fn _cleanup_work_directories() -> ScResult<usize> {
    let active = jobs::active_job_paths();
    let shared_areas = active.is_empty();
    work_dir::cleanup_old(None, &active, shared_areas)
}

// py: lathe_cam/job_api.py::_hourly_cleanup @ 439e00e01286
pub fn _hourly_cleanup(stop_flag: Arc<AtomicBool>) {
    while !stop_flag.load(Ordering::SeqCst) {
        for _ in 0..3600 {
            if stop_flag.load(Ordering::SeqCst) {
                return;
            }
            thread::sleep(Duration::from_secs(1));
        }
        if !stop_flag.load(Ordering::SeqCst) {
            let _ = _cleanup_work_directories();
        }
    }
}

pub struct JobLifespanGuard {
    pub service: JobService,
    pub storage: JsonMap<String, Value>,
    stop_flag: Arc<AtomicBool>,
    cleanup_handle: Option<JoinHandle<()>>,
}

impl JobLifespanGuard {
    pub fn shutdown(mut self) {
        self.stop_flag.store(true, Ordering::SeqCst);
        if let Some(h) = self.cleanup_handle.take() {
            let _ = h.join();
        }
        self.service.close();
    }
}

// py: lathe_cam/job_api.py::job_lifespan @ b074d6c4c4f2
pub fn job_lifespan(existing: Option<JobService>) -> ScResult<JobLifespanGuard> {
    let svc = match existing {
        Some(s) => s,
        None => JobService::__init__(JobServiceOptions::default())?,
    };
    let storage = probe_storage(&svc);
    for check in storage.values() {
        if let Some(obj) = check.as_object() {
            if !obj.get("ok").and_then(Value::as_bool).unwrap_or(false) {
                let path = obj.get("path").and_then(Value::as_str).unwrap_or("");
                let err = obj.get("error").and_then(Value::as_str).unwrap_or("");
                eprintln!("Lathe CAM storage probe failed at {path}: {err}");
            }
        }
    }
    svc.start()?;
    let _ = _cleanup_work_directories();
    let stop_flag = Arc::new(AtomicBool::new(false));
    let flag_clone = Arc::clone(&stop_flag);
    let cleanup_handle = thread::spawn(move || _hourly_cleanup(flag_clone));
    Ok(JobLifespanGuard {
        service: svc,
        storage,
        stop_flag,
        cleanup_handle: Some(cleanup_handle),
    })
}

// py: lathe_cam/job_api.py::service @ 0f97c03d8bf8
pub fn service(current: &JobService) -> JobService {
    current.clone()
}

// py: lathe_cam/job_api.py::capabilities @ 54cce6ca2850
pub fn capabilities() -> ApiResponse {
    let payload = engine_capabilities();
    ApiResponse::json(Value::Object(payload), 200)
}

// py: lathe_cam/job_api.py::submit_job @ b771e271e727
pub fn submit_job(
    svc: &JobService,
    filename: Option<&str>,
    file_bytes: Option<&[u8]>,
    raw_request: Option<&str>,
    idempotency_key: Option<&str>,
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
        let value = (|| -> ScResult<JsonMap<String, Value>> {
            let parsed = parse_json_strict(raw)?;
            let Some(obj) = parsed.as_object().cloned() else {
                return Err(ScError::ValueError(
                    "schema_version must be lathe-cam-request/v1".to_string(),
                ));
            };
            if obj.get("schema_version").and_then(Value::as_str) != Some("lathe-cam-request/v1") {
                return Err(ScError::ValueError(
                    "schema_version must be lathe-cam-request/v1".to_string(),
                ));
            }
            for key in ["part", "options"] {
                if let Some(v) = obj.get(key) {
                    if !v.is_null() && !v.is_object() {
                        return Err(ScError::ValueError(format!("{key} must be an object")));
                    }
                }
            }
            canonical_json(&Value::Object(obj.clone()))?;
            let empty_opts = Value::Object(JsonMap::new());
            let opts_val = obj
                .get("options")
                .filter(|v| !v.is_null())
                .unwrap_or(&empty_opts);
            general_tolerance(opts_val)?;
            parse_options(Some(opts_val))?;
            not_available_items(&obj)?;
            catalogue_allowed(&obj)?;
            request_timeout(Some(&obj))?;
            Ok(obj)
        })()
        .map_err(|exc| JobProblem::__init__(400, "invalid_request", exc.message().to_string()))?;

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
        let expected_sha = value
            .get("part")
            .and_then(Value::as_object)
            .and_then(|p| p.get("sha256"))
            .and_then(Value::as_str);
        if let Some(exp) = expected_sha {
            if exp != digest {
                return Err(JobProblem::__init__(
                    400,
                    "invalid_request",
                    "part.sha256 does not match the uploaded STEP",
                ));
            }
        }
        let tmp_path = svc
            .store()
            .root
            .join(format!("{}.upload", Uuid::new_v4().simple()));
        if let Err(exc) = fs::write(&tmp_path, bytes) {
            return Err(JobProblem::__init__(
                503,
                "lathe_cam_unavailable",
                format!("Cannot store STEP upload at {}: {exc}", tmp_path.display()),
            ));
        }
        temporary = Some(tmp_path.clone());
        let (status, body) = svc.submit(&tmp_path, &digest, &value, idempotency_key)?;
        Ok(ApiResponse::json(Value::Object(body), status))
    })();

    if let Some(ref tmp) = temporary {
        let _ = fs::remove_file(tmp);
    }
    match res {
        Ok(resp) => resp,
        Err(exc) => problem(&exc),
    }
}

// py: lathe_cam/job_api.py::get_job @ ad7d2d90b660
pub fn get_job(svc: &JobService, job_id: &str) -> ApiResponse {
    match svc.snapshot(job_id) {
        Ok(snap) => ApiResponse::json(Value::Object(snap), 200),
        Err(exc) => problem(&exc),
    }
}

// py: lathe_cam/job_api.py::cancel_job @ a75218426e76
pub fn cancel_job(svc: &JobService, job_id: &str) -> ApiResponse {
    match svc.cancel(job_id) {
        Ok(snap) => ApiResponse::json(Value::Object(snap), 200),
        Err(exc) => problem(&exc),
    }
}

// py: lathe_cam/job_api.py::delete_job @ 1bbe43dc7408
pub fn delete_job(svc: &JobService, job_id: &str) -> ApiResponse {
    match svc.delete(job_id) {
        Ok(()) => ApiResponse::empty(204),
        Err(exc) => problem(&exc),
    }
}

// py: lathe_cam/job_api.py::get_file @ 8e00631bc495
pub fn get_file(svc: &JobService, job_id: &str, name: &str) -> ApiResponse {
    let res: Result<ApiResponse, JobProblem> = (|| {
        let snapshot = svc.snapshot(job_id)?;
        if name.is_empty()
            || matches!(name, "." | "..")
            || name.chars().any(|c| matches!(c, '/' | '\\' | ':' | '\0'))
        {
            return Err(JobProblem::__init__(
                404,
                "file_not_found",
                "Unknown artifact name",
            ));
        }
        let files = snapshot
            .get("result")
            .and_then(Value::as_object)
            .and_then(|r| r.get("files"))
            .and_then(Value::as_array);
        let entry = files.and_then(|arr| {
            arr.iter()
                .filter_map(Value::as_object)
                .find(|e| e.get("name").and_then(Value::as_str) == Some(name))
        });
        let Some(entry) = entry else {
            return Err(JobProblem::__init__(
                404,
                "file_not_found",
                "Artifact is not listed in the result",
            ));
        };
        let directory = svc
            .store()
            .directory(job_id)
            .map_err(|_| JobProblem::__init__(404, "file_not_found", "Artifact is unavailable"))?
            .join("files");
        let path = directory.join(name);
        let dir_is_link = fs::symlink_metadata(&directory)
            .map(|m| m.file_type().is_symlink())
            .unwrap_or(true);
        let path_is_link = fs::symlink_metadata(&path)
            .map(|m| m.file_type().is_symlink())
            .unwrap_or(true);
        let dir_canon = fs::canonicalize(&directory)
            .map_err(|_| JobProblem::__init__(404, "file_not_found", "Artifact is unavailable"))?;
        let path_canon = fs::canonicalize(&path)
            .map_err(|_| JobProblem::__init__(404, "file_not_found", "Artifact is unavailable"))?;
        if dir_is_link || path_is_link || path_canon.parent() != Some(dir_canon.as_path()) {
            return Err(JobProblem::__init__(
                404,
                "file_not_found",
                "Unsafe artifact path",
            ));
        }
        let data = fs::read(&path)
            .map_err(|_| JobProblem::__init__(404, "file_not_found", "Artifact is unavailable"))?;
        let expected_size = entry.get("size_bytes").and_then(Value::as_u64);
        let expected_sha = entry.get("sha256").and_then(Value::as_str);
        let actual_sha = hex::encode(Sha256::digest(&data));
        if expected_size != Some(data.len() as u64) || expected_sha != Some(actual_sha.as_str()) {
            return Err(JobProblem::__init__(
                404,
                "file_not_found",
                "Artifact size or SHA-256 verification failed",
            ));
        }
        let media_type = entry
            .get("media_type")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .unwrap_or("application/octet-stream");
        Ok(ApiResponse::bytes(data, media_type))
    })();
    match res {
        Ok(resp) => resp,
        Err(exc) => problem(&exc),
    }
}
