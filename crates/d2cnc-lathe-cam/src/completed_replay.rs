//! Reuse a completed replay only through the existing journal/preflight checks.

use std::fs;
use std::path::Path;

use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{py_sha256_hex, JsonMap, ScError, ScResult, Value};

use crate::preparation::digest;
use crate::replay_journal::ReplayJournal;
use crate::thread_sweep::{replay, ReplayJournalLike};

fn val_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

// py: lathe_cam/completed_replay.py::verification_evidence @ 5f85d0c101be
pub fn verification_evidence(result: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    for (k, v) in result {
        if !matches!(
            k.as_str(),
            "timings_seconds"
                | "checkpoint_status"
                | "completed_stock_reuse"
                | "journal_path"
                | "preserved_checkpoint"
        ) {
            out.insert(k.clone(), v.clone());
        }
    }
    out
}

pub struct _Capture {
    pub saved: Option<(JsonMap<String, Value>, TopoDS_Shape)>,
}

impl _Capture {
    // py: lathe_cam/completed_replay.py::_Capture.__init__ @ 5f3f39730d2e
    pub fn __init__(saved: Option<(JsonMap<String, Value>, TopoDS_Shape)>) -> Self {
        Self { saved }
    }
}

struct CaptureJournal {
    inner: ReplayJournal,
    captured: Option<_Capture>,
}

impl ReplayJournalLike for CaptureJournal {
    fn path(&self) -> &Path {
        &self.inner.path
    }

    fn message(&self) -> &str {
        &self.inner.message
    }

    fn bind(
        &mut self,
        ir: &JsonMap<String, Value>,
        stock: &TopoDS_Shape,
        original: &TopoDS_Shape,
        fixtures: &[TopoDS_Shape],
        settings: &JsonMap<String, Value>,
    ) -> ScResult<()> {
        self.inner.bind(ir, stock, original, fixtures, settings)
    }

    fn load(&mut self) -> ScResult<Option<(JsonMap<String, Value>, TopoDS_Shape)>> {
        let saved = self.inner.load();
        self.captured = Some(_Capture::__init__(saved));
        Err(ScError::RuntimeError("__capture_journal__".to_string()))
    }

    fn save(
        &mut self,
        cursor: usize,
        phase: &str,
        stock: &TopoDS_Shape,
        result: &JsonMap<String, Value>,
        segment: Option<usize>,
        feed_leg: Option<usize>,
    ) -> ScResult<()> {
        self.inner
            .save(cursor, phase, stock, result, segment, feed_leg)
    }
}

// py: lathe_cam/completed_replay.py::load_completed @ 0984c90db264
#[allow(clippy::too_many_arguments)]
pub fn load_completed(
    ir: &JsonMap<String, Value>,
    incoming: &TopoDS_Shape,
    original: &TopoDS_Shape,
    journal_path: &Path,
    context: Value,
    completed: &JsonMap<String, Value>,
    stock_path: &Path,
    fixtures: &[TopoDS_Shape],
    shared_comparisons: bool,
    progress: Option<&mut dyn FnMut(&str)>,
    step_deg: f64,
) -> Option<(JsonMap<String, Value>, TopoDS_Shape)> {
    let inner = ReplayJournal::__init__(journal_path, context).ok()?;
    let mut journal = CaptureJournal {
        inner,
        captured: None,
    };
    let _ = replay(
        ir,
        incoming,
        original,
        fixtures,
        step_deg,
        1e-6,
        0.01,
        progress,
        false,
        true,
        None,
        Some(&mut journal),
        shared_comparisons,
        None,
    );
    let captured = journal.captured?;
    let (payload, stock) = captured.saved?;

    let text = fs::read_to_string(journal_path.join("checkpoint.json")).ok()?;
    let data: JsonMap<String, Value> = serde_json::from_str(&text).ok()?;
    let stock_bytes = fs::read(stock_path).ok()?;
    let exported = py_sha256_hex(&stock_bytes);
    if data.get("stock_sha256").and_then(Value::as_str) != Some(exported.as_str()) {
        return None;
    }
    let passes = ir.get("passes").and_then(Value::as_array)?;
    if payload.get("phase").and_then(Value::as_str) != Some("complete")
        || payload.get("cursor").and_then(Value::as_u64) != Some(passes.len() as u64)
    {
        return None;
    }
    let payload_result = payload.get("result").and_then(Value::as_object)?;
    if digest(&Value::Object(verification_evidence(completed)))
        != digest(&Value::Object(verification_evidence(payload_result)))
    {
        return None;
    }
    if completed.get("ok").and_then(Value::as_bool) != Some(true)
        || completed
            .get("continuous_sweep_error_bound_verified")
            .and_then(Value::as_bool)
            != Some(true)
    {
        return None;
    }
    let orig_missing = val_f64(completed.get("original_missing_mm3"))?;
    if orig_missing > 1e-6 || !completed.contains_key("target_comparison") {
        return None;
    }
    if completed.get("history") != payload_result.get("history") {
        return None;
    }
    let final_vol = val_f64(completed.get("final_volume_mm3"))?;
    let saved_vol = val_f64(payload.get("stock_volume_mm3"))?;
    if (final_vol - saved_vol).abs() > 1e-6 {
        return None;
    }

    let mut evidence = JsonMap::new();
    evidence.insert(
        "identity".to_string(),
        journal
            .inner
            .identity
            .clone()
            .map(Value::String)
            .unwrap_or(Value::Null),
    );
    evidence.insert("stock_sha256".to_string(), Value::String(exported));
    evidence.insert(
        "complete_return_cursor".to_string(),
        payload.get("cursor").cloned().unwrap_or(Value::Null),
    );
    evidence.insert(
        "scope".to_string(),
        Value::String(
            "Matched source/setup/tool/motion/geometry/thresholds/code and completed comparison; rough stock only"
                .to_string(),
        ),
    );

    let mut result = completed.clone();
    result.insert("completed_stock_reuse".to_string(), Value::Object(evidence));
    Some((result, stock))
}
