//! Lightweight stage-dump tracing controlled by the `SC_TRACE` environment variable
//! (PLAN.md §6.3).
//!
//! When `SC_TRACE` is unset or empty, [`sc_trace_emit`] performs a single `OnceLock` check
//! and returns immediately without allocating or touching the filesystem. When set to a
//! directory path, each emitted stage writes a sequential canonical JSON file
//! `{seq:04}_{sanitized_stage}.json` with `{"seq", "stage", "value"}` matching
//! `rust/tools/pytrace.py` so `sc-parity trace-diff` can compare Python vs Rust stage by stage.

use serde_json::Value;

#[cfg(not(target_arch = "wasm32"))]
mod imp {
    use std::fs;
    use std::path::PathBuf;
    use std::sync::atomic::{AtomicU64, Ordering};
    use std::sync::OnceLock;

    use serde_json::{Map, Value};

    static TRACE_DIR: OnceLock<Option<PathBuf>> = OnceLock::new();
    static TRACE_SEQ: AtomicU64 = AtomicU64::new(0);

    pub(super) fn trace_dir() -> Option<&'static PathBuf> {
        TRACE_DIR
            .get_or_init(|| {
                std::env::var_os("SC_TRACE").and_then(|raw| {
                    let s = raw.to_string_lossy();
                    let trimmed = s.trim();
                    if trimmed.is_empty() {
                        None
                    } else {
                        Some(PathBuf::from(trimmed))
                    }
                })
            })
            .as_ref()
    }

    /// Sanitize a qualified stage name for deterministic cross-platform filenames,
    /// matching `rust/tools/pytrace.py::sanitize_stage`.
    fn sanitize_stage(stage: &str) -> String {
        let mut out = String::with_capacity(stage.len());
        for ch in stage.chars() {
            if ch.is_ascii_alphanumeric() || matches!(ch, '.' | '_' | '-') {
                out.push(ch);
            } else {
                out.push('_');
            }
        }
        if out.is_empty() {
            "stage".to_string()
        } else {
            out
        }
    }

    #[cold]
    pub(super) fn sc_trace_emit_slow(dir: &PathBuf, stage: &str, value: &Value) {
        let seq = TRACE_SEQ.fetch_add(1, Ordering::Relaxed) + 1;
        let _ = fs::create_dir_all(dir);
        let mut envelope = Map::new();
        envelope.insert("seq".to_string(), Value::from(seq));
        envelope.insert("stage".to_string(), Value::String(stage.to_string()));
        envelope.insert("value".to_string(), value.clone());
        let filename = format!("{seq:04}_{}.json", sanitize_stage(stage));
        let path = dir.join(filename);
        if let Ok(text) = serde_json::to_string_pretty(&Value::Object(envelope)) {
            let _ = fs::write(path, text.as_bytes());
        }
    }
}

/// Returns `true` when `SC_TRACE` is configured to a non-empty output directory.
#[inline]
pub fn sc_trace_enabled() -> bool {
    #[cfg(not(target_arch = "wasm32"))]
    {
        imp::trace_dir().is_some()
    }
    #[cfg(target_arch = "wasm32")]
    {
        false
    }
}

/// Emit a single stage return value as `{seq:04}_{stage}.json` under `$SC_TRACE`.
///
/// Zero-cost no-op when `SC_TRACE` is unset or empty (and always a no-op on `wasm32`).
#[inline]
pub fn sc_trace_emit(stage: &str, value: &Value) {
    #[cfg(not(target_arch = "wasm32"))]
    {
        let Some(dir) = imp::trace_dir() else {
            return;
        };
        imp::sc_trace_emit_slow(dir, stage, value);
    }
    #[cfg(target_arch = "wasm32")]
    {
        let _ = (stage, value);
    }
}
