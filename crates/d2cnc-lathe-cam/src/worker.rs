//! Disposable OCC process: stages and a single atomic terminal response.
//! Ported 1:1 from `lathe_cam/worker.py`.

use std::backtrace::Backtrace;
use std::env;
use std::fs;
use std::io::Write;
use std::path::PathBuf;
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use d2cnc_classifier::geometry_loader::load_step_geometry;
use sc_py::{py_format, JsonMap, PyFormatValue, ScError, ScResult, Value};

use crate::jobs::{failed, write_json};
use crate::pipeline::{run_lathe_pipeline, LathePipelineOptions};

/// Write runtime stacks to stderr until the worker stops the watchdog.
pub struct StackWatchdog {
    interval: f64,
    stopped: Arc<(Mutex<bool>, Condvar)>,
    thread: Option<JoinHandle<()>>,
}

impl StackWatchdog {
    // py: lathe_cam/worker.py::StackWatchdog.__init__ @ 529890b7e595
    pub fn __init__(interval: f64) -> Self {
        let stopped = Arc::new((Mutex::new(false), Condvar::new()));
        let stopped_bg = Arc::clone(&stopped);
        let handle = thread::Builder::new()
            .name("lathe-stack-watchdog".to_string())
            .spawn(move || {
                let runner = Self {
                    interval,
                    stopped: stopped_bg,
                    thread: None,
                };
                runner._run();
            })
            .ok();
        Self {
            interval,
            stopped,
            thread: handle,
        }
    }

    // py: lathe_cam/worker.py::StackWatchdog._run @ 1bfff104f544
    pub fn _run(&self) {
        let wait_dur = Duration::from_secs_f64(self.interval.max(0.001));
        let (lock, cvar) = &*self.stopped;
        let mut guard = match lock.lock() {
            Ok(g) => g,
            Err(poisoned) => poisoned.into_inner(),
        };
        while !*guard {
            let (next_guard, _timeout_res) = match cvar.wait_timeout(guard, wait_dur) {
                Ok(pair) => pair,
                Err(poisoned) => poisoned.into_inner(),
            };
            guard = next_guard;
            if *guard {
                break;
            }
            let interval_g = py_format("g", PyFormatValue::Float(self.interval))
                .unwrap_or_else(|_| format!("{}", self.interval));
            let tid = format!("{:?}", thread::current().id());
            let bt = Backtrace::force_capture();
            let msg = format!(
                "Python stack watchdog ({interval_g}s):\n\nThread {tid} (most recent call last):\n{bt}\n"
            );
            let mut stderr = std::io::stderr().lock();
            let _ = stderr.write_all(msg.as_bytes());
            let _ = stderr.flush();
        }
    }

    // py: lathe_cam/worker.py::StackWatchdog.stop @ 4ed3442fcba9
    pub fn stop(&mut self) {
        let (lock, cvar) = &*self.stopped;
        if let Ok(mut guard) = lock.lock() {
            *guard = true;
            cvar.notify_all();
        }
        if let Some(handle) = self.thread.take() {
            let _ = handle.join();
        }
    }
}

fn error_type_name(err: &ScError) -> &'static str {
    match err {
        ScError::ValueError(_) => "ValueError",
        ScError::TypeError(_) => "TypeError",
        ScError::KeyError(_) => "KeyError",
        ScError::IndexError(_) => "IndexError",
        ScError::AttributeError(_) => "AttributeError",
        ScError::FileNotFoundError(_) => "FileNotFoundError",
        ScError::OsError(_) => "OSError",
        ScError::RuntimeError(_) => "RuntimeError",
        ScError::ZeroDivisionError(_) => "ZeroDivisionError",
        ScError::OverflowError(_) => "OverflowError",
        ScError::JsonDecodeError(_) => "JSONDecodeError",
        ScError::Custom { kind, .. } if kind == "OccError" => "RuntimeError",
        _ => "Exception",
    }
}

// py: lathe_cam/worker.py::main @ 1ab842df3cfd
pub fn main(directory_arg: Option<PathBuf>) -> ScResult<()> {
    let directory = match directory_arg {
        Some(dir) => dir,
        None => {
            let dir_arg = env::args().nth(1).ok_or_else(|| {
                ScError::IndexError("worker directory argument required".to_string())
            })?;
            PathBuf::from(dir_arg)
        }
    };
    let started = Instant::now();
    let mut context: JsonMap<String, Value> = JsonMap::new();
    let mut journal_path: Option<String> = None;

    let mut progress = |stage: &str| {
        if let Some(rest) = stage.strip_prefix("Replay journal: ") {
            journal_path = Some(rest.to_string());
            context.insert("journal_path".to_string(), Value::String(rest.to_string()));
        }
        if let Some(op) = stage.strip_prefix("Operation: ") {
            context.clear();
            context.insert("operation".to_string(), Value::String(op.to_string()));
            if let Some(ref jp) = journal_path {
                context.insert("journal_path".to_string(), Value::String(jp.clone()));
            }
        }
        if stage.contains("helical verification:") {
            context.insert("motion".to_string(), Value::String(stage.to_string()));
        }
        if stage.starts_with("OCC ") && stage.contains(" started") {
            if let Some((prefix, _)) = stage.split_once(" started") {
                context.insert("native_call".to_string(), Value::String(prefix.to_string()));
            }
        } else if stage.starts_with("OCC ")
            && (stage.contains(" completed") || stage.contains(" unresolved"))
        {
            context.shift_remove("native_call");
        }
        let elapsed = started.elapsed().as_secs_f64();
        let mut payload = context.clone();
        payload.insert("stage".to_string(), Value::String(stage.to_string()));
        payload.insert("elapsed_seconds".to_string(), Value::from(elapsed));
        let _ = write_json(&directory.join("stage.json"), &Value::Object(payload));
        let mut stdout = std::io::stdout().lock();
        let _ = writeln!(stdout, "{elapsed:.3}s {stage}");
        let _ = stdout.flush();
    };

    let mut watchdog = StackWatchdog::__init__(15.0);
    let run_res: ScResult<JsonMap<String, Value>> = (|| {
        let req_text = fs::read_to_string(directory.join("request.json"))
            .map_err(|e| ScError::OsError(e.to_string()))?;
        let request: JsonMap<String, Value> =
            serde_json::from_str(&req_text).map_err(|e| ScError::JsonDecodeError(e.to_string()))?;
        if let Some(deadline) = request
            .get("attempt_deadline_unix")
            .filter(|v| !v.is_null())
        {
            let val_str = deadline
                .as_str()
                .map(String::from)
                .unwrap_or_else(|| deadline.to_string());
            env::set_var("LATHE_CAM_ATTEMPT_DEADLINE_UNIX", val_str);
        }
        if let Some(native_timeout) = request
            .get("native_operation_timeout_seconds")
            .filter(|v| !v.is_null())
        {
            let val_str = native_timeout
                .as_str()
                .map(String::from)
                .unwrap_or_else(|| native_timeout.to_string());
            env::set_var("LATHE_CAM_NATIVE_OPERATION_TIMEOUT_SECONDS", val_str);
        }
        progress("Loading STEP B-rep");
        let step_path = request
            .get("step_path")
            .and_then(Value::as_str)
            .ok_or_else(|| ScError::KeyError("step_path".to_string()))?;
        let geometry = load_step_geometry(&PathBuf::from(step_path), None)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        if let Some(expected_sha) = request
            .get("expected_sha")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
        {
            if geometry.source_sha256.as_deref() != Some(expected_sha) {
                return Err(ScError::ValueError(
                    "STEP geometry changed; reclassify and reconfirm before CAM.".to_string(),
                ));
            }
        }
        let options_map = request
            .get("options")
            .and_then(Value::as_object)
            .ok_or_else(|| ScError::KeyError("options".to_string()))?;
        let fam_str = options_map
            .get("family")
            .map(|v| match v {
                Value::Null => "None".to_string(),
                Value::String(s) => s.clone(),
                other => other.to_string(),
            })
            .unwrap_or_else(|| "None".to_string());
        let human_str = options_map
            .get("human_confirmed_family")
            .map(|v| match v {
                Value::Null => "None".to_string(),
                Value::String(s) => s.clone(),
                other => other.to_string(),
            })
            .unwrap_or_else(|| "None".to_string());
        progress(&format!(
            "Family: automatic={fam_str}; human={human_str}; evaluating lathe feasibility"
        ));
        let opts = LathePipelineOptions::from_json_map(options_map)?;
        run_lathe_pipeline(&geometry, &opts, Some(&mut progress))
    })();

    let result = match run_res {
        Ok(res) => res,
        Err(exc) => {
            let mut stderr = std::io::stderr().lock();
            let _ = writeln!(stderr, "{}: {}", error_type_name(&exc), exc.message());
            let stage_path = directory.join("stage.json");
            let stage = if stage_path.exists() {
                fs::read_to_string(&stage_path)
                    .ok()
                    .and_then(|t| serde_json::from_str::<JsonMap<String, Value>>(&t).ok())
                    .and_then(|m| m.get("stage").and_then(Value::as_str).map(String::from))
                    .unwrap_or_else(|| "Starting OCC worker".to_string())
            } else {
                "Starting OCC worker".to_string()
            };
            let res = failed(
                "analysis_failed",
                &format!("{}: {}", error_type_name(&exc), exc.message()),
                Some(&stage),
                None,
            );
            progress(&format!("Failed: {}", exc.message()));
            res
        }
    };
    watchdog.stop();
    write_json(&directory.join("result.json"), &Value::Object(result))
}
