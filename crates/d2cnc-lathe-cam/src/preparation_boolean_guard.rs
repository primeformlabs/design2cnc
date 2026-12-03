//! Contain native OCC failures from ordered cutter replay.
//!
//! An access violation cannot be caught in the process that runs the Boolean.
//! Replay therefore runs in a child. A dead child is an unresolved result, never
//! a successful cut. This is not a Part8 special case and it does not change
//! acceptance limits.

use std::env;
use std::fs;
use std::io::{BufRead, BufReader};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::{SystemTime, UNIX_EPOCH};

use sc_py::{py_json_dumps, JsonMap, Value};

// py: lathe_cam/preparation_boolean_guard.py::jsonable @ ec178a281b7d
pub fn jsonable(value: &Value) -> Value {
    match value {
        Value::Object(map) => {
            let mut out = JsonMap::new();
            for (key, item) in map {
                out.insert(key.clone(), jsonable(item));
            }
            Value::Object(out)
        }
        Value::Array(arr) => Value::Array(arr.iter().map(jsonable).collect()),
        Value::String(_) | Value::Number(_) | Value::Bool(_) | Value::Null => value.clone(),
    }
}

// py: lathe_cam/preparation_boolean_guard.py::trace @ a15e5516fc5f
pub fn trace(phase: &str, api: &str, move_index: Option<i64>, operands: &Value) {
    let Ok(path) = env::var("LATHE_CAM_BOOLEAN_TRACE") else {
        return;
    };
    if path.is_empty() {
        return;
    }
    let mut record = JsonMap::new();
    record.insert("phase".to_string(), Value::from(phase));
    record.insert("api".to_string(), Value::from(api));
    record.insert(
        "move".to_string(),
        move_index.map(Value::from).unwrap_or(Value::Null),
    );
    record.insert(
        "move_number".to_string(),
        move_index
            .map(|m| Value::from(m + 1))
            .unwrap_or(Value::Null),
    );
    record.insert("operands".to_string(), jsonable(operands));
    let target = PathBuf::from(path);
    let temporary = target.with_extension("tmp");
    let text = py_json_dumps(&Value::Object(record), false, None, true);
    if fs::write(&temporary, text.as_bytes()).is_err() {
        return;
    }
    let _ = fs::rename(&temporary, &target);
}

// py: lathe_cam/preparation_boolean_guard.py::access_violation @ a0b19bc36740
pub fn access_violation(code: Option<i64>) -> bool {
    code.is_some_and(|c| ((c as u64) & 0xFFFF_FFFF) == 0xC000_0005)
}

// py: lathe_cam/preparation_boolean_guard.py::unresolved @ d8d5d9576f42
pub fn unresolved(
    code: Option<i64>,
    diagnostic: Option<&JsonMap<String, Value>>,
) -> JsonMap<String, Value> {
    let empty_map = JsonMap::new();
    let diagnostic = diagnostic.unwrap_or(&empty_map);
    let category = if access_violation(code) {
        "native_access_violation"
    } else {
        "replay_process_failed"
    };
    let message = if category == "native_access_violation" {
        "Native Boolean access violation during ordered cutter replay; the cut is unresolved and is not successful".to_string()
    } else {
        let code_str = code
            .map(|c| c.to_string())
            .unwrap_or_else(|| "None".to_string());
        format!("Ordered cutter replay process exited {code_str} without a trusted Boolean result")
    };
    let mut issue = JsonMap::new();
    issue.insert(
        "move".to_string(),
        diagnostic.get("move").cloned().unwrap_or(Value::Null),
    );
    issue.insert("message".to_string(), Value::from(message));
    issue.insert("status".to_string(), Value::from("unresolved"));
    issue.insert("category".to_string(), Value::from(category));
    issue.insert(
        "exit_code".to_string(),
        code.map(Value::from).unwrap_or(Value::Null),
    );
    issue.insert(
        "operation".to_string(),
        diagnostic.get("api").cloned().unwrap_or(Value::Null),
    );
    issue.insert(
        "phase".to_string(),
        diagnostic.get("phase").cloned().unwrap_or(Value::Null),
    );
    issue.insert(
        "operands".to_string(),
        diagnostic.get("operands").cloned().unwrap_or(Value::Null),
    );
    issue.insert(
        "boolean_trace".to_string(),
        Value::Object(diagnostic.clone()),
    );

    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::from(false));
    out.insert("status".to_string(), Value::from("unresolved"));
    out.insert(
        "issues".to_string(),
        Value::Array(vec![Value::Object(issue.clone())]),
    );
    out.insert("history".to_string(), Value::Array(Vec::new()));
    out.insert("target_missing_mm3".to_string(), Value::Null);
    out.insert("target_excess_mm3".to_string(), Value::Null);
    out.insert("initial_volume_mm3".to_string(), Value::Null);
    out.insert("final_volume_mm3".to_string(), Value::Null);
    out.insert("removed_volume_mm3".to_string(), Value::Null);
    out.insert("final_regions".to_string(), Value::Array(Vec::new()));
    out.insert("sagitta_mm".to_string(), Value::from(0.001));
    out.insert(
        "scope".to_string(),
        Value::from(
            "Ordered cutter replay aborted. The native Boolean result is unresolved and is not a successful cut.",
        ),
    );
    out.insert("native_failure".to_string(), Value::Object(issue));
    out
}

// py: lathe_cam/preparation_boolean_guard.py::_read_trace @ ea7b5c6b6839
pub fn _read_trace(path: &Path) -> JsonMap<String, Value> {
    if !path.exists() {
        return JsonMap::new();
    }
    let text = match fs::read_to_string(path) {
        Ok(t) => t,
        Err(exc) => {
            let mut m = JsonMap::new();
            m.insert("trace_parse".to_string(), Value::from("OSError"));
            m.insert("trace_error".to_string(), Value::from(exc.to_string()));
            return m;
        }
    };
    match serde_json::from_str::<Value>(&text) {
        Ok(Value::Object(m)) => m,
        Ok(_) => JsonMap::new(),
        Err(exc) => {
            let mut m = JsonMap::new();
            m.insert("trace_parse".to_string(), Value::from("JSONDecodeError"));
            m.insert("trace_error".to_string(), Value::from(exc.to_string()));
            m
        }
    }
}

fn make_temp_dir(prefix: &str) -> PathBuf {
    let base = env::temp_dir();
    let nanos = sc_py::clock::unix_timestamp_nanos();
    let pid = std::process::id();
    let dir = base.join(format!("{prefix}{pid}-{nanos}"));
    let _ = fs::create_dir_all(&dir);
    dir
}

// py: lathe_cam/preparation_boolean_guard.py::isolate @ 6e45847f41a3
pub fn isolate<F>(
    _replay: F,
    ir: &JsonMap<String, Value>,
    contract: &JsonMap<String, Value>,
    mut progress: Option<&mut dyn FnMut(&str)>,
) -> JsonMap<String, Value>
where
    F: Fn(
        &JsonMap<String, Value>,
        &JsonMap<String, Value>,
        Option<&mut dyn FnMut(&str)>,
    ) -> JsonMap<String, Value>,
{
    #[cfg(target_arch = "wasm32")]
    {
        return _replay(ir, contract, progress);
    }
    #[cfg(not(target_arch = "wasm32"))]
    {
        let directory = make_temp_dir("preparation-replay-");
    let mut payload = JsonMap::new();
    payload.insert("ir".to_string(), Value::Object(ir.clone()));
    payload.insert("contract".to_string(), Value::Object(contract.clone()));
    let input_path = directory.join("input.json");
    let _ = fs::write(
        &input_path,
        py_json_dumps(&Value::Object(payload), false, None, true).as_bytes(),
    );
    let trace_path = directory.join("boolean-trace.json");

    let exe = match env::current_exe() {
        Ok(p) => p,
        Err(_) => return unresolved(None, Some(&_read_trace(&trace_path))),
    };
    let mut cmd = Command::new(exe);
    cmd.arg("worker")
        .arg("preparation-replay")
        .arg("--child")
        .arg(&directory)
        .env("LATHE_CAM_PREPARATION_REPLAY_CHILD", "1")
        .env("LATHE_CAM_BOOLEAN_TRACE", &trace_path)
        .stdout(Stdio::piped())
        .stderr(Stdio::inherit());
    let mut child = match cmd.spawn() {
        Ok(c) => c,
        Err(_) => return unresolved(None, Some(&_read_trace(&trace_path))),
    };
    if let Some(stdout) = child.stdout.take() {
        let reader = BufReader::new(stdout);
        for line in reader.lines().map_while(Result::ok) {
            if let Some(stage) = line.strip_prefix("@@STAGE@@") {
                if let Some(cb) = progress.as_deref_mut() {
                    cb(stage.trim_end_matches(&['\r', '\n'][..]));
                }
            } else {
                println!("{line}");
            }
        }
    }
    let code = child
        .wait()
        .ok()
        .and_then(|status| status.code().map(i64::from));
    let result_path = directory.join("result.json");
    if code == Some(0) && result_path.exists() {
        if let Ok(text) = fs::read_to_string(&result_path) {
            if let Ok(Value::Object(map)) = serde_json::from_str::<Value>(&text) {
                return map;
            }
        }
    }
        unresolved(code, Some(&_read_trace(&trace_path)))
    }
}
