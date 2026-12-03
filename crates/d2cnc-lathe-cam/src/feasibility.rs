//! The lathe check by math: every decision of a quote job, without the toolpaths
//! (D2O route options, phase 4).
//!
//! Ported 1:1 from `lathe_cam/feasibility.py`.

use std::any::Any;
use std::cell::RefCell;
use std::collections::{BTreeSet, HashMap};
use std::f64::consts::PI;
use std::fs;
use std::sync::{Arc, LazyLock, Mutex, OnceLock};

use sc_py::MonotonicTimer;

use d2cnc_classifier::models::StepGeometry;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{
    py_ceil, py_json_dumps, py_round, py_sha256_hex, IndexMap, JsonMap, ScError, ScResult, Value,
};

use crate::feature_tolerances::{requested as tolerance_requested, ToleranceState};
use crate::issue_geometry::{attach_empty, GeometryIndex};
use crate::DEFAULT_ENGINE_VERSION;
use crate::machine::load_machine;
use crate::part_grooves::{attach_corner_geometry, translate_result_ids};
use crate::procurable_tools::{catalogue_rows, rows_cache};
use crate::result_v1::{empty_result, result_issue, WARNING_CODES};
use crate::tool_availability::{self as ta, CATALOGUE, NOT_AVAILABLE_TIER, OWNED};
use crate::uploaded_turning::part_01::_quantity as uploaded_quantity;

pub const SCHEMA: &str = "lathe-cam-feasibility/v1";
pub const CAPABILITY: &str = "lathe_feasibility_v1";
pub const RELEASE_CHECKS: [&str; 7] = [
    "toolpaths",
    "stock_replay",
    "gouge",
    "collisions",
    "jaw_stick_out",
    "nc_post",
    "removal_rate_guard",
];
pub const HANDOFF: &str = "milling_handoff_pending";
pub const UNDECIDED_TAILSTOCK: &str = "tailstock_centre_check_needs_toolpaths";
pub const UNDECIDED_NOT_REACHED: &str = "decision_point_not_reached";
pub const STEP_CACHE_SIZE: usize = 8;

pub const _KEEP: [&str; 23] = [
    "result",
    "planned",
    "features",
    "stock",
    "tail",
    "split",
    "second",
    "machine",
    "config",
    "nonturning",
    "inherited_ids",
    "modeled_relief_aliases",
    "work",
    "issue_geometry",
    "tolerance",
    "request",
    "max_tier",
    "material_spec",
    "hex_geometry",
    "knurls",
    "threads",
    "common_request",
    "target_volume",
];

pub const _STEP_ONLY: [&str; 2] = ["canonical", "modeled_threads"];

pub const FORMULA: &str = concat!(
    "t = sum of the operation times + rapid + tool change + tailstock stop. ",
    "Rough (od_rough, id_rough, face, boring): t = V / Q. V = pi * |R_start^2 - r_target^2| * L, the removal volume ",
    "of the operation: L = the axial length of its region (stepped_rough_z_mm, else the z range of its features, ",
    "inside its axial_windows_mm), r_target = the feature radius with the finish allowance, R_start = start_radius_mm ",
    "(else the stock radius; for a bore the drill radius). A face: V = pi * (R_stock^2 - r_bore^2) * face allowance. ",
    "Q = pi * D_mean * ap * f * n (mm3/min), D_mean = R_start + r_target, ap = radial_step_mm. ",
    "Finish: t = L / (f * n), L = the profile length of the covered features. ",
    "Drill: t = (depth + 0.3 * D) / (f * n); each peck adds depth / rapid rate. ",
    "Groove: t = (ceil(width / blade width) * depth + width) / (f * n). Part-off: t = (R_stock - r_bore) / (f * n). ",
    "Thread (G76): t = passes * (L + 2 * P) / (P * n), passes = ceil(0.6134 * P / ap) + 1. Tap: t = 2 * depth / (P * n). ",
    "Rapid: for each operation 2 * hypot(R_home - R_stock, Z_home), for each rough pass L + 2 mm, at the rapid rate. ",
    "Tool change: 6 s for each turret index (v1_engine._tool_change_seconds). ",
    "Tailstock: tailstock_stop_s when the tailstock is used. ",
    "Setup 2: reclamp_s of the chuck, and 6 s when the tool changes between the setups. ",
    "f = feed (mm/rev), n = spindle speed (rev/min), both from the cutting data of the operation; P = pitch (mm); ",
    "lengths in mm; t in s."
);

/// Shared per-STEP engine cache (mirrors Python's `_STEPS` dict values).
pub type StepCache = HashMap<String, Arc<dyn Any + Send + Sync>>;

/// Owned snapshot of `GeometryIndex` data captured at the engine decision point.
#[derive(Clone)]
pub struct CapturedIssueGeometry {
    pub geometry: Arc<StepGeometry>,
    pub faces: IndexMap<String, Vec<i64>>,
    pub final_faces: Option<IndexMap<String, Vec<i64>>>,
    pub feature_id_map: Option<IndexMap<String, String>>,
}

impl CapturedIssueGeometry {
    pub fn as_index(&self) -> GeometryIndex<'_> {
        GeometryIndex {
            geometry: self.geometry.as_ref(),
            faces: self.faces.clone(),
            final_faces: self.final_faces.clone(),
        }
    }
}

/// Captured local values of `v1_engine._run` at the decision point.
#[derive(Clone, Default)]
pub struct DecisionSnapshot {
    pub values: JsonMap<String, Value>,
    pub tolerance_state: Option<ToleranceState>,
    pub issue_geometry: Option<CapturedIssueGeometry>,
    pub setup1_target_shape: Option<TopoDS_Shape>,
    /// The error of `target1.shape` (a SectionTarget that cannot build its 3D geometry): Python raises it when
    /// `_attempt` calls `_run_second_setup`.
    pub setup1_target_error: Option<ScError>,
    pub setup1_section_dict: Option<JsonMap<String, Value>>,
    pub split_state: Option<crate::v1_engine::SplitState>,
    pub work_state: Option<crate::v1_engine::SecondSetupWork>,
}

impl DecisionSnapshot {
    pub fn result_map(&self) -> JsonMap<String, Value> {
        self.values
            .get("result")
            .and_then(Value::as_object)
            .cloned()
            .unwrap_or_default()
    }
}

/// Hooks wired by `v1_engine` once `v1_engine` lands.
#[derive(Clone, Copy)]
pub struct FeasibilityV1EngineHooks {
    pub engine_version: fn() -> &'static str,
    pub block: fn(
        &mut JsonMap<String, Value>,
        &str,
        Option<&str>,
        &[String],
        Option<&str>,
        Option<&Value>,
        Option<&str>,
    ),
    pub cover_features: fn(
        &mut JsonMap<String, Value>,
        &JsonMap<String, Value>,
        &IndexMap<String, JsonMap<String, Value>>,
        &BTreeSet<String>,
        Option<&IndexMap<String, String>>,
        Option<&crate::v1_engine::SecondSetupWork>,
        Option<&crate::v1_engine::SplitState>,
    ),
    pub run_once: fn(
        &str,
        &JsonMap<String, Value>,
        &mut JsonMap<String, Value>,
        Option<i64>,
        Option<&mut StepCache>,
        bool,
        Option<&Value>,
    ) -> ScResult<()>,
    pub run_second_setup: fn(
        &str,
        &JsonMap<String, Value>,
        &mut JsonMap<String, Value>,
        &crate::v1_engine::SplitState,
        Option<&TopoDS_Shape>,
        Option<i64>,
        Option<&mut StepCache>,
        Option<&JsonMap<String, Value>>,
    ) -> ScResult<()>,
    pub hands_off: fn(&JsonMap<String, Value>, &JsonMap<String, Value>) -> bool,
    pub holding_blockers: fn(&JsonMap<String, Value>) -> Vec<JsonMap<String, Value>>,
    pub tool_change_seconds: fn(&JsonMap<String, Value>) -> f64,
    pub tailstock_stop_s: fn(&JsonMap<String, Value>) -> f64,
}

static V1_ENGINE_HOOKS: OnceLock<FeasibilityV1EngineHooks> = OnceLock::new();
static INSTALLED: OnceLock<bool> = OnceLock::new();

pub fn register_v1_engine_hooks(hooks: FeasibilityV1EngineHooks) {
    let _ = V1_ENGINE_HOOKS.set(hooks);
}

fn engine_version_str() -> &'static str {
    V1_ENGINE_HOOKS
        .get()
        .map(|h| (h.engine_version)())
        .unwrap_or(DEFAULT_ENGINE_VERSION)
}

static _STEPS: LazyLock<Mutex<IndexMap<(String, String), Arc<Mutex<StepCache>>>>> =
    LazyLock::new(|| Mutex::new(IndexMap::new()));

thread_local! {
    static _ACTIVE: RefCell<Option<Vec<DecisionSnapshot>>> = const { RefCell::new(None) };
}

fn opt_str(v: Option<&Value>) -> Option<&str> {
    v.and_then(Value::as_str)
}

fn opt_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

fn parse_points_zr(v: Option<&Value>) -> Vec<(f64, f64)> {
    v.and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|p| {
            let arr = p.as_array()?;
            Some((opt_f64(arr.first())?, opt_f64(arr.get(1))?))
        })
        .collect()
}

fn sort_pair(a: f64, b: f64) -> (f64, f64) {
    if a <= b {
        (a, b)
    } else {
        (b, a)
    }
}

fn warning_message<'a>(code: &'a str) -> &'a str {
    WARNING_CODES
        .iter()
        .find(|&&(k, _)| k == code)
        .map(|&(_, msg)| msg)
        .unwrap_or(code)
}

// py: lathe_cam/feasibility.py::_step_cache @ 68510291d3e1
pub fn _step_cache(step_path: &str) -> ScResult<Arc<Mutex<StepCache>>> {
    let step_sha = if let Some(sha) =
        d2cnc_classifier::geometry_loader::bound_solidcore_brep_sha256(step_path)
    {
        sha
    } else {
        let data = fs::read(step_path).map_err(|e| ScError::OsError(e.to_string()))?;
        py_sha256_hex(&data)
    };
    let key = (step_sha, engine_version_str().to_string());
    let mut map = _STEPS.lock().unwrap_or_else(|e| e.into_inner());
    if let Some(existing) = map.shift_remove(&key) {
        map.insert(key, Arc::clone(&existing));
        return Ok(existing);
    }
    let cache = Arc::new(Mutex::new(StepCache::new()));
    map.insert(key, Arc::clone(&cache));
    while map.len() > STEP_CACHE_SIZE {
        map.shift_remove_index(0);
    }
    Ok(cache)
}

// py: lathe_cam/feasibility.py::clear_step_cache @ 4931d00d5846
pub fn clear_step_cache() {
    let mut map = _STEPS.lock().unwrap_or_else(|e| e.into_inner());
    map.clear();
}

// py: lathe_cam/feasibility.py::_capture @ f27840b040c9
pub fn _capture(mut snapshot: DecisionSnapshot) -> bool {
    _ACTIVE.with(|cell| {
        let mut guard = cell.borrow_mut();
        let Some(ref mut holder) = *guard else {
            return false;
        };
        // The snapshot is owned and its old `values` map is dropped here, so the kept values are moved, not
        // cloned (Python keeps references to the same objects).
        let mut filtered = JsonMap::new();
        for key in _KEEP {
            let val = snapshot.values.remove(key).unwrap_or(Value::Null);
            filtered.insert(key.to_string(), val);
        }
        snapshot.values = filtered;
        holder.push(snapshot);
        true
    })
}

/// Returns true when a feasibility check decision capture is active on this thread.
pub fn is_active() -> bool {
    _ACTIVE.with(|cell| cell.borrow().is_some())
}

/// Sentinel type raised via panic/catch_unwind (or checked via `_capture`) to mirror
/// Python's `class _Decided(BaseException)` early stop at the decision point.
#[derive(Debug, Clone, Copy)]
pub struct _Decided;

/// Optional engine-side decision hook callback (`v1_engine.DECIDED` context variable equivalent).
pub type DecisionCallback = fn(DecisionSnapshot) -> bool;

thread_local! {
    static ENGINE_DECIDED_HOOK: RefCell<Option<DecisionCallback>> = const { RefCell::new(None) };
}

/// Read the active decision hook registered on this thread (called by `v1_engine._run`).
pub fn active_decision_hook() -> Option<DecisionCallback> {
    ENGINE_DECIDED_HOOK.with(|cell| *cell.borrow())
}

// py: lathe_cam/feasibility.py::_install @ 28c9c4674f6b
pub fn _install() {
    if INSTALLED.get().copied().unwrap_or(false) {
        return;
    }
    let has_engine_hooks = V1_ENGINE_HOOKS.get().is_some();
    if has_engine_hooks {
        let _ = INSTALLED.set(true);
        return;
    }
    let _ = INSTALLED.set(true);
}

struct ActiveResetGuard {
    prev_active: Option<Vec<DecisionSnapshot>>,
    prev_hook: Option<DecisionCallback>,
}

impl Drop for ActiveResetGuard {
    fn drop(&mut self) {
        let prev_hook = self.prev_hook.take();
        ENGINE_DECIDED_HOOK.with(|cell| {
            *cell.borrow_mut() = prev_hook;
        });
        let prev_active = self.prev_active.take();
        _ACTIVE.with(|cell| {
            *cell.borrow_mut() = prev_active;
        });
    }
}

// py: lathe_cam/feasibility.py::_decide @ 67150e6d650f
pub fn _decide<F>(call: F) -> Vec<DecisionSnapshot>
where
    F: FnOnce(),
{
    _install();
    let prev_active = _ACTIVE.with(|cell| cell.borrow_mut().replace(Vec::new()));
    let prev_hook = ENGINE_DECIDED_HOOK.with(|cell| cell.borrow_mut().replace(_capture));
    let guard = ActiveResetGuard {
        prev_active,
        prev_hook,
    };
    let res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(call));
    if let Err(payload) = res {
        if payload.downcast_ref::<_Decided>().is_none() {
            drop(guard);
            std::panic::resume_unwind(payload);
        }
    }
    let captured = _ACTIVE.with(|cell| cell.borrow_mut().take().unwrap_or_default());
    drop(guard);
    captured
}

// py: lathe_cam/feasibility.py::_finish_run @ 2eb01859098e
pub fn _finish_run(
    result: &mut JsonMap<String, Value>,
    snap: &mut DecisionSnapshot,
    request: &JsonMap<String, Value>,
) {
    let req_val = Value::Object(request.clone());
    if tolerance_requested(Some(&req_val)) {
        if let Some(ref mut state) = snap.tolerance_state {
            state.finalize(result);
        } else {
            result.insert("tolerance_plan".to_string(), Value::Array(Vec::new()));
        }
    }
    if let Some(ref ig) = snap.issue_geometry {
        let index = ig.as_index();
        index.attach(result);
        if let Some(ref mapping) = ig.feature_id_map {
            if !mapping.is_empty() {
                attach_corner_geometry(result, &index, mapping);
            }
        }
    }
    if let Some(ref ig) = snap.issue_geometry {
        if let Some(ref mapping) = ig.feature_id_map {
            if !mapping.is_empty() {
                translate_result_ids(result, mapping);
            }
        }
    }
    attach_empty(result);
}

// py: lathe_cam/feasibility.py::_block @ b641ac6c10ab
pub fn _block(
    result: &mut JsonMap<String, Value>,
    code: &str,
    message: Option<&str>,
    feature_ids: &[String],
    reason: Option<&str>,
    values: Option<&Value>,
    tool_role: Option<&str>,
) {
    if let Some(hooks) = V1_ENGINE_HOOKS.get() {
        (hooks.block)(
            result,
            code,
            message,
            feature_ids,
            reason,
            values,
            tool_role,
        );
        return;
    }
    let fids: Vec<Value> = feature_ids
        .iter()
        .map(|s| Value::String(s.clone()))
        .collect();
    let issue = result_issue(
        code,
        "blocker",
        message.unwrap_or(code),
        &fids,
        reason,
        values,
        tool_role,
    );
    let blockers = result
        .entry("blockers".to_string())
        .or_insert_with(|| Value::Array(Vec::new()));
    if let Some(arr) = blockers.as_array_mut() {
        arr.push(Value::Object(issue));
    }
}

// py: lathe_cam/feasibility.py::_after_decisions @ 2c39aac56e66
pub fn _after_decisions(result: &mut JsonMap<String, Value>, snap: &DecisionSnapshot) {
    let Some(hooks) = V1_ENGINE_HOOKS.get() else {
        return;
    };
    let planned = snap
        .values
        .get("planned")
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();
    let mut by_id: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    if let Some(Value::Array(feats)) = snap.values.get("features") {
        for fval in feats {
            if let Some(f) = fval.as_object() {
                if let Some(fid) = opt_str(f.get("feature_id")) {
                    by_id.insert(fid.to_string(), f.clone());
                }
            }
        }
    }
    let inherited_ids: BTreeSet<String> = snap
        .values
        .get("inherited_ids")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|v| v.as_str().map(ToString::to_string))
        .collect();
    let aliases: Option<IndexMap<String, String>> = snap
        .values
        .get("modeled_relief_aliases")
        .and_then(Value::as_object)
        .map(|m| {
            m.iter()
                .filter_map(|(k, v)| Some((k.clone(), v.as_str()?.to_string())))
                .collect()
        });
    (hooks.cover_features)(
        result,
        &planned,
        &by_id,
        &inherited_ids,
        aliases.as_ref(),
        snap.work_state.as_ref(),
        snap.split_state.as_ref(),
    );
}

#[derive(Clone)]
pub struct _Attempt {
    pub result: JsonMap<String, Value>,
    pub setups: Vec<DecisionSnapshot>,
}

impl _Attempt {
    // py: lathe_cam/feasibility.py::_Attempt.__init__ @ be2543bd2168
    pub fn __init__(result: JsonMap<String, Value>, setups: Vec<DecisionSnapshot>) -> Self {
        Self { result, setups }
    }

    // py: lathe_cam/feasibility.py::_Attempt.decided @ 25c3d12d4374
    pub fn decided(&self) -> bool {
        let split = self
            .setups
            .first()
            .and_then(|s| s.values.get("split"))
            .filter(|v| !v.is_null());
        !self.setups.is_empty() && (split.is_none() || self.setups.len() > 1)
    }
}

// py: lathe_cam/feasibility.py::_attempt @ b4e67756c7b1
#[allow(clippy::too_many_arguments)]
pub fn _attempt(
    step_path: &str,
    request: &JsonMap<String, Value>,
    initial: &JsonMap<String, Value>,
    cache: &mut StepCache,
    max_tier: Option<i64>,
    reverse: bool,
    handoff: Option<&Value>,
) -> ScResult<_Attempt> {
    let mut result = initial.clone();
    let Some(hooks) = V1_ENGINE_HOOKS.get() else {
        return Ok(_Attempt::__init__(result, Vec::new()));
    };
    let mut setups = _decide(|| {
        let _ = (hooks.run_once)(
            step_path,
            request,
            &mut result,
            max_tier,
            Some(cache),
            reverse,
            handoff,
        );
    });
    if setups.is_empty() {
        return Ok(_Attempt::__init__(result, Vec::new()));
    }
    // `first` is moved out of `setups` and back (Python: `first = setups[0]`, the same object), not cloned twice.
    // `_finish_run` and `_after_decisions` do not read `values["result"]`, so the result map is moved out too
    // (`result_map()` gave a copy of it) and its key keeps its position when the final result is inserted.
    let mut first = setups.remove(0);
    result = match first.values.get_mut("result") {
        Some(Value::Object(m)) => std::mem::take(m),
        _ => JsonMap::new(),
    };
    _finish_run(&mut result, &mut first, request);
    _after_decisions(&mut result, &first);
    first
        .values
        .insert("result".to_string(), Value::Object(result.clone()));
    setups.insert(0, first);
    let first = &setups[0];
    // Read now (the value does not change below); `_block` is still applied after the setup-2 blockers.
    let nonturning_fids: Option<Vec<String>> = match first.values.get("nonturning") {
        Some(Value::Array(nonturning)) if !nonturning.is_empty() => Some(
            nonturning
                .iter()
                .filter_map(|f| opt_str(f.as_object()?.get("feature_id")).map(ToString::to_string))
                .collect(),
        ),
        _ => None,
    };
    let mut setup2: Option<DecisionSnapshot> = None;

    let blockers_empty = result
        .get("blockers")
        .and_then(Value::as_array)
        .is_none_or(Vec::is_empty);
    if let Some(ref split_state) = first.split_state {
        if blockers_empty {
            // Python: an exception of `_run_second_setup` leaves `_decide` (only `_Decided` stops there) and the
            // check reports it (`check`: internal_error).
            let mut sub_err: Option<ScError> = None;
            let mut sub = _decide(|| {
                if let Some(exc) = first.setup1_target_error.clone() {
                    // `target1.shape` raises before `_run_second_setup` starts.
                    sub_err = Some(exc);
                } else if let Err(exc) = (hooks.run_second_setup)(
                    step_path,
                    request,
                    &mut result,
                    split_state,
                    first.setup1_target_shape.as_ref(),
                    max_tier,
                    Some(cache),
                    first.setup1_section_dict.as_ref(),
                ) {
                    sub_err = Some(exc);
                }
            });
            if let Some(exc) = sub_err {
                return Err(exc);
            }
            if !sub.is_empty() {
                let mut sub_res = sub[0].result_map();
                _after_decisions(&mut sub_res, &sub[0]);
                let own: Vec<Value> = sub_res
                    .get("blockers")
                    .and_then(Value::as_array)
                    .into_iter()
                    .flatten()
                    .filter(|b| b.as_object().and_then(|m| opt_str(m.get("code"))) != Some(HANDOFF))
                    .cloned()
                    .collect();
                if let Some(arr) = result.get_mut("blockers").and_then(Value::as_array_mut) {
                    arr.extend(own);
                }
                sub[0]
                    .values
                    .insert("result".to_string(), Value::Object(sub_res));
                setup2 = Some(sub.remove(0));
            }
        }
    }
    if let Some(s2) = setup2 {
        setups.push(s2);
    }
    if let Some(fids) = nonturning_fids {
        _block(&mut result, HANDOFF, None, &fids, None, None, None);
    }
    let has_blockers = result
        .get("blockers")
        .and_then(Value::as_array)
        .is_some_and(|a| !a.is_empty());
    result.insert(
        "verdict".to_string(),
        Value::String(if has_blockers { "blocked" } else { "verified" }.to_string()),
    );
    Ok(_Attempt::__init__(result, setups))
}

// py: lathe_cam/feasibility.py::_tiers @ 722b6576b0e7
pub fn _tiers(
    step_path: &str,
    request: &JsonMap<String, Value>,
    initial: &JsonMap<String, Value>,
    cache: &mut StepCache,
    reverse: bool,
    handoff: Option<&Value>,
) -> ScResult<_Attempt> {
    if !ta::requested(request) {
        return _attempt(step_path, request, initial, cache, None, reverse, handoff);
    }
    let tiers_res: ScResult<Vec<i64>> = (|| {
        let mut tiers = vec![OWNED];
        if !ta::not_available_items(request)?.is_empty() {
            tiers.push(NOT_AVAILABLE_TIER);
        }
        if ta::catalogue_allowed(request)? {
            tiers.push(CATALOGUE);
        }
        Ok(tiers)
    })();
    let tiers = match tiers_res {
        Ok(t) => t,
        Err(exc) => {
            let mut result = initial.clone();
            let msg = exc.message().to_string();
            _block(
                &mut result,
                "invalid_request",
                Some(&msg),
                &[],
                None,
                None,
                None,
            );
            return Ok(_Attempt::__init__(result, Vec::new()));
        }
    };
    let mut attempt_opt: Option<_Attempt> = None;
    let mut first_attempt: Option<JsonMap<String, Value>> = None;
    let mut tried: Vec<i64> = Vec::new();
    for tier in tiers {
        if !tried.is_empty()
            && attempt_opt
                .as_ref()
                .is_some_and(|a| !ta::tool_blocked(&a.result))
        {
            break;
        }
        tried.push(tier);
        let cur = _attempt(
            step_path,
            request,
            initial,
            cache,
            Some(tier),
            reverse,
            handoff,
        )?;
        if first_attempt.is_none() {
            first_attempt = Some(ta::attempt(&cur.result));
        }
        attempt_opt = Some(cur);
    }
    let mut attempt =
        attempt_opt.unwrap_or_else(|| _Attempt::__init__(initial.clone(), Vec::new()));
    let tier_used = *tried.last().unwrap_or(&OWNED);
    let needed = ta::tools_needed(&attempt.result, first_attempt.as_ref(), tier_used);
    let mut ta_map = JsonMap::new();
    ta_map.insert("tier_used".to_string(), serde_json::json!(tier_used));
    ta_map.insert("tiers_tried".to_string(), serde_json::json!(tried));
    ta_map.insert(
        "available_attempt".to_string(),
        first_attempt.map(Value::Object).unwrap_or(Value::Null),
    );
    ta_map.insert(
        "tools_needed".to_string(),
        Value::Array(needed.into_iter().map(Value::Object).collect()),
    );
    attempt
        .result
        .insert("tool_availability".to_string(), Value::Object(ta_map));
    Ok(attempt)
}

fn check_finite_json(value: &Value) -> Result<(), String> {
    match value {
        Value::Number(n) => {
            if let Some(f) = n.as_f64() {
                if !f.is_finite() {
                    return Err("Out of range float values are not JSON compliant".to_string());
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

// py: lathe_cam/feasibility.py::_job @ d00cf3ef062d
pub fn _job(step_path: &str, request: &JsonMap<String, Value>) -> ScResult<_Attempt> {
    let mut ids = JsonMap::new();
    ids.insert(
        "engine_version".to_string(),
        Value::String(engine_version_str().to_string()),
    );
    ids.insert("verdict".to_string(), Value::String("blocked".to_string()));
    let mut initial = empty_result(&ids);
    if let Some(dq) = initial
        .get_mut("data_quality")
        .and_then(Value::as_object_mut)
    {
        dq.insert(
            "tool_geometry".to_string(),
            Value::String("provisional".to_string()),
        );
        dq.insert(
            "machine_profile".to_string(),
            Value::String("development".to_string()),
        );
        dq.insert("post".to_string(), Value::String("unproven".to_string()));
    }
    let req_val = Value::Object(request.clone());
    if let Err(msg) = check_finite_json(&req_val) {
        _block(
            &mut initial,
            "invalid_request",
            Some(&msg),
            &[],
            None,
            None,
            None,
        );
        return Ok(_Attempt::__init__(initial, Vec::new()));
    }
    let req_dump = py_json_dumps(&req_val, true, Some((",", ":")), false);
    initial.insert(
        "request_sha256".to_string(),
        Value::String(py_sha256_hex(req_dump.as_bytes())),
    );
    let kept_arc = _step_cache(step_path).ok();
    let mut cache: StepCache = match kept_arc {
        Some(ref arc) => arc.lock().unwrap_or_else(|e| e.into_inner()).clone(),
        None => StepCache::new(),
    };

    let run_planned = |reverse: bool, cache_ref: &mut StepCache| -> ScResult<_Attempt> {
        let mut out = _tiers(step_path, request, &initial, cache_ref, reverse, None)?;
        let handoff = out.result.shift_remove("_handoffs");
        let should_handoff = V1_ENGINE_HOOKS
            .get()
            .is_some_and(|h| (h.hands_off)(&out.result, request));
        if let Some(ref ho) = handoff {
            if !ho.is_null() && should_handoff {
                let mut retry = _tiers(step_path, request, &initial, cache_ref, reverse, Some(ho))?;
                retry.result.shift_remove("_handoffs");
                let has_no_lathe_tool = retry
                    .result
                    .get("uncovered_features")
                    .and_then(Value::as_array)
                    .into_iter()
                    .flatten()
                    .filter_map(Value::as_object)
                    .any(|row| opt_str(row.get("reason")) == Some("no_lathe_tool"));
                if has_no_lathe_tool {
                    out = retry;
                }
            }
        }
        Ok(out)
    };

    let mut out = run_planned(false, &mut cache)?;
    let held = V1_ENGINE_HOOKS
        .get()
        .map(|h| (h.holding_blockers)(&out.result))
        .unwrap_or_default();
    if !held.is_empty() {
        let mut turned = run_planned(true, &mut cache)?;
        let all_handoff = turned
            .result
            .get("blockers")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .all(|b| b.as_object().and_then(|m| opt_str(m.get("code"))) == Some(HANDOFF));
        if all_handoff {
            let fids: Vec<Value> = held
                .iter()
                .flat_map(|b| {
                    b.get("feature_ids")
                        .and_then(Value::as_array)
                        .into_iter()
                        .flatten()
                        .cloned()
                })
                .collect();
            let warn = result_issue(
                "second_setup_order_reversed",
                "warning",
                warning_message("second_setup_order_reversed"),
                &fids,
                None,
                None,
                None,
            );
            if let Some(arr) = turned
                .result
                .get_mut("warnings")
                .and_then(Value::as_array_mut)
            {
                arr.push(Value::Object(warn));
            }
            out = turned;
        } else {
            let other_reason = turned
                .result
                .get("blockers")
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
                .filter_map(Value::as_object)
                .find(|b| opt_str(b.get("code")) != Some(HANDOFF))
                .and_then(|b| b.get("reason"))
                .cloned()
                .unwrap_or(Value::Null);
            let held_codes: BTreeSet<String> = held
                .iter()
                .filter_map(|b| opt_str(b.get("code")).map(ToString::to_string))
                .collect();
            if let Some(arr) = out.result.get_mut("blockers").and_then(Value::as_array_mut) {
                for b in arr.iter_mut() {
                    if let Some(obj) = b.as_object_mut() {
                        if opt_str(obj.get("code")).is_some_and(|c| held_codes.contains(c)) {
                            obj.insert("reverse_order_reason".to_string(), other_reason.clone());
                        }
                    }
                }
            }
        }
    }
    if let Some(ref arc) = kept_arc {
        let mut kept = arc.lock().unwrap_or_else(|e| e.into_inner());
        for (k, v) in cache {
            if _step_only(&k) {
                kept.insert(k, v);
            }
        }
    }
    Ok(out)
}

// py: lathe_cam/feasibility.py::_step_only @ 45e3d859bea1
pub fn _step_only(key: &str) -> bool {
    if key == "geometry" {
        return true;
    }
    _STEP_ONLY
        .iter()
        .any(|prefix| key == *prefix || key.starts_with(&format!("{prefix}:")))
}

// ---------------------------------------------------------------------------------------------------------------
// The time formula
// ---------------------------------------------------------------------------------------------------------------

// py: lathe_cam/feasibility.py::_segments @ 1de476effba4
pub fn _segments(feature: &JsonMap<String, Value>) -> Vec<((f64, f64), (f64, f64))> {
    let mut points = parse_points_zr(feature.get("points_zr"));
    let center = feature
        .get("center_zr_mm")
        .and_then(Value::as_array)
        .and_then(|a| Some((opt_f64(a.first())?, opt_f64(a.get(1))?)));
    let sweep = opt_f64(feature.get("sweep_rad")).filter(|&s| s != 0.0);
    if opt_str(feature.get("profile_kind")) == Some("arc")
        && center.is_some()
        && sweep.is_some()
        && !points.is_empty()
    {
        let (cz, cr) = center.unwrap();
        let sw = sweep.unwrap();
        let first = points[0];
        let start = (first.1 - cr).atan2(first.0 - cz);
        let radius = sc_py::py_hypot(first.0 - cz, first.1 - cr);
        let steps = ((sw.abs() / (PI / 24.0)) as usize).max(4);
        points = (0..=steps)
            .map(|i| {
                let ang = start + sw * (i as f64) / (steps as f64);
                (cz + radius * ang.cos(), cr + radius * ang.sin())
            })
            .collect();
    }
    points.windows(2).map(|w| (w[0], w[1])).collect()
}

// py: lathe_cam/feasibility.py::_length @ 7421468f30cb
pub fn _length(feature: &JsonMap<String, Value>) -> f64 {
    _segments(feature)
        .into_iter()
        .map(|(a, b)| sc_py::py_hypot(b.0 - a.0, b.1 - a.1))
        .sum()
}

// py: lathe_cam/feasibility.py::_quantity @ 1cd162c1c463
pub fn _quantity(config: &JsonMap<String, Value>, tool_id: &str, name: &str) -> Option<f64> {
    let tool = config
        .get("tools")
        .and_then(Value::as_object)
        .and_then(|t| t.get(tool_id))
        .and_then(Value::as_object)?;
    let val = uploaded_quantity(tool, name)?;
    opt_f64(Some(&val))
}

// py: lathe_cam/feasibility.py::_minutes @ 4e140f4acb10
pub fn _minutes(length: f64, cutting: &JsonMap<String, Value>) -> f64 {
    let feed = opt_f64(cutting.get("feed")).unwrap_or(0.0);
    let rpm = opt_f64(cutting.get("rpm")).unwrap_or(0.0);
    let rate = feed * rpm;
    if rate > 0.0 {
        length / rate
    } else {
        0.0
    }
}

// py: lathe_cam/feasibility.py::_overlap @ 9d0b21229506
pub fn _overlap(lo: f64, hi: f64, windows: Option<&[(f64, f64)]>) -> f64 {
    let Some(wins) = windows else {
        return (hi - lo).max(0.0);
    };
    if wins.is_empty() {
        return (hi - lo).max(0.0);
    }
    wins.iter()
        .map(|&(a, b)| (hi.min(b) - lo.max(a)).max(0.0))
        .sum()
}

// py: lathe_cam/feasibility.py::_rough @ 5d8d87d442de
pub fn _rough(
    task: &JsonMap<String, Value>,
    by_id: &IndexMap<String, JsonMap<String, Value>>,
    radius: f64,
    bore_radius: f64,
    face_allowance: f64,
) -> (f64, f64, i64, f64) {
    let empty = JsonMap::new();
    let cutting = task
        .get("cutting")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let ap = opt_f64(cutting.get("radial_step_mm")).unwrap_or(0.0);
    let allowance = opt_f64(cutting.get("finish_allowance_mm")).unwrap_or(0.0);
    if opt_str(task.get("operation_kind")) == Some("face") {
        let passes = if ap > 0.0 {
            py_ceil(face_allowance / ap - 1e-9).unwrap_or(1).max(1)
        } else {
            1
        };
        return (
            PI * (radius * radius - bore_radius * bore_radius) * face_allowance,
            radius + bore_radius,
            passes,
            radius - bore_radius,
        );
    }
    let mut ids: Vec<String> = task
        .get("profile_feature_ids")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|v| v.as_str().map(ToString::to_string))
        .collect();
    if ids.is_empty() {
        if let Some(fid) = opt_str(task.get("feature_id")) {
            ids.push(fid.to_string());
        }
    }
    let mut points: Vec<(f64, f64)> = Vec::new();
    for id in &ids {
        if let Some(f) = by_id.get(id) {
            points.extend(parse_points_zr(f.get("points_zr")));
        }
    }
    if points.is_empty() {
        return (0.0, 2.0 * radius, 0, 0.0);
    }
    let (lo, hi) = if let Some(arr) = task.get("stepped_rough_z_mm").and_then(Value::as_array) {
        let a = opt_f64(arr.first()).unwrap_or(0.0);
        let b = opt_f64(arr.get(1)).unwrap_or(0.0);
        sort_pair(a, b)
    } else {
        let min_z = points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
        let max_z = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
        sort_pair(min_z, max_z)
    };
    let windows: Option<Vec<(f64, f64)>> = task
        .get("axial_windows_mm")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(|w| {
                    let a = w.as_array()?;
                    Some((opt_f64(a.first())?, opt_f64(a.get(1))?))
                })
                .collect()
        });
    let length = _overlap(lo, hi, windows.as_deref());
    let fid = opt_str(task.get("feature_id")).unwrap_or("");
    let is_id = by_id.get(fid).and_then(|f| opt_str(f.get("side"))) == Some("id")
        || opt_str(task.get("strategy")) == Some("boring");
    let (start, target) = if is_id {
        let t = points.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max) - allowance;
        let s = match opt_f64(task.get("start_radius_mm")) {
            Some(sr) if sr < t => sr,
            _ => bore_radius.min(t),
        };
        (s, t)
    } else {
        let t = points.iter().map(|p| p.1).fold(f64::INFINITY, f64::min) + allowance;
        let s = opt_f64(task.get("start_radius_mm"))
            .filter(|&v| v != 0.0)
            .unwrap_or(radius)
            .max(t);
        (s, t)
    };
    let passes = if ap > 0.0 {
        py_ceil((start - target).abs() / ap - 1e-9).unwrap_or(0)
    } else {
        0
    };
    (
        PI * (start * start - target * target).abs() * length,
        start + target,
        passes,
        length,
    )
}

fn default_tool_change_seconds(result: &JsonMap<String, Value>) -> f64 {
    let ops = result
        .get("operations")
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[]);
    let mut prev: Option<&str> = None;
    let mut changes = 0_usize;
    for op in ops {
        let tk = op.as_object().and_then(|o| opt_str(o.get("tool_key")));
        if let Some(cur) = tk {
            if prev.is_some_and(|p| p != cur) {
                changes += 1;
            }
            prev = Some(cur);
        }
    }
    (changes as f64) * 6.0
}

fn default_tailstock_stop_s(tail: &JsonMap<String, Value>) -> f64 {
    opt_f64(tail.get("tailstock_stop_s"))
        .or_else(|| opt_f64(tail.get("stop_s")))
        .unwrap_or(0.0)
}

// py: lathe_cam/feasibility.py::estimate_time @ 363a7d4c69d6
pub fn estimate_time(
    snap: &DecisionSnapshot,
    machine_override: Option<&JsonMap<String, Value>>,
) -> JsonMap<String, Value> {
    let empty = JsonMap::new();
    let result = snap
        .values
        .get("result")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let planned = snap
        .values
        .get("planned")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let features: Vec<JsonMap<String, Value>> = snap
        .values
        .get("features")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|v| v.as_object().cloned())
        .collect();
    let config = snap
        .values
        .get("config")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let machine = machine_override.unwrap_or_else(|| {
        snap.values
            .get("machine")
            .and_then(Value::as_object)
            .unwrap_or(&empty)
    });
    let stock = snap
        .values
        .get("stock")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let mut by_id: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    for f in &features {
        if let Some(fid) = opt_str(f.get("feature_id")) {
            by_id.insert(fid.to_string(), f.clone());
        }
    }
    let stock_row = result
        .get("stock")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let radius = opt_f64(stock.get("radius_mm"))
        .filter(|&r| r != 0.0)
        .unwrap_or_else(|| opt_f64(stock_row.get("diameter_mm")).unwrap_or(0.0) / 2.0);
    let face_allowance = opt_f64(stock_row.get("face_allowance_mm")).unwrap_or(0.0);
    let operations: Vec<&JsonMap<String, Value>> = planned
        .get("operations")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_object)
        .collect();
    let rapid_rate = machine
        .get("playback")
        .and_then(Value::as_object)
        .and_then(|p| opt_f64(p.get("rapid_mm_min")))
        .filter(|&v| v != 0.0)
        .unwrap_or(5000.0);
    let inner: Vec<f64> = features
        .iter()
        .filter(|f| opt_str(f.get("side")) == Some("id"))
        .flat_map(|f| parse_points_zr(f.get("points_zr")))
        .map(|p| p.1)
        .collect();
    let min_inner = inner
        .iter()
        .copied()
        .fold(None, |acc: Option<f64>, r| {
            Some(acc.map_or(r, |m| m.min(r)))
        })
        .unwrap_or(0.0);

    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    let mut volume = 0.0_f64;
    let mut pass_rapid = 0.0_f64;

    let push_row = |rows: &mut Vec<JsonMap<String, Value>>,
                    task: &JsonMap<String, Value>,
                    seconds: f64,
                    basis: &str| {
        let mut r = JsonMap::new();
        r.insert(
            "feature_id".to_string(),
            task.get("feature_id").cloned().unwrap_or(Value::Null),
        );
        r.insert(
            "strategy".to_string(),
            task.get("strategy").cloned().unwrap_or(Value::Null),
        );
        r.insert(
            "kind".to_string(),
            task.get("operation_kind").cloned().unwrap_or(Value::Null),
        );
        r.insert(
            "tool_key".to_string(),
            task.get("tool_id").cloned().unwrap_or(Value::Null),
        );
        r.insert(
            "time_s".to_string(),
            serde_json::json!(py_round(seconds, 3)),
        );
        r.insert("basis".to_string(), Value::String(basis.to_string()));
        rows.push(r);
    };

    let depth_of = |task: &JsonMap<String, Value>| -> f64 {
        let fid = opt_str(task.get("feature_id")).unwrap_or("");
        let Some(feature) = by_id.get(fid) else {
            return 0.0;
        };
        let depths: Vec<f64> = feature
            .get("access")
            .and_then(Value::as_object)
            .into_iter()
            .flat_map(|m| m.values())
            .filter_map(Value::as_object)
            .filter_map(|a| opt_f64(a.get("required_depth_mm")).filter(|&d| d != 0.0))
            .collect();
        if !depths.is_empty() {
            return depths.into_iter().fold(f64::INFINITY, f64::min);
        }
        let pts = parse_points_zr(feature.get("points_zr"));
        if pts.is_empty() {
            return 0.0;
        }
        let max_z = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
        let min_z = pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
        max_z - min_z
    };

    let bore_radius = operations
        .iter()
        .filter(|t| {
            matches!(
                opt_str(t.get("strategy")),
                Some("drilling" | "pilot_drilling")
            ) && !matches!(
                opt_str(t.get("operation_kind")),
                Some("center_drill" | "ream")
            )
        })
        .map(|t| {
            let tid = opt_str(t.get("tool_id")).unwrap_or("");
            _quantity(config, tid, "drill_dia_mm").unwrap_or(0.0) / 2.0
        })
        .fold(None, |acc: Option<f64>, r| {
            Some(acc.map_or(r, |m| m.max(r)))
        })
        .unwrap_or(0.0);

    for task in &operations {
        let cutting = task
            .get("cutting")
            .and_then(Value::as_object)
            .unwrap_or(&empty);
        let strategy = opt_str(task.get("strategy")).unwrap_or("");
        let kind = opt_str(task.get("operation_kind"));
        let fid = opt_str(task.get("feature_id")).unwrap_or("");
        let feature = by_id.get(fid).unwrap_or(&empty);
        let tid = opt_str(task.get("tool_id")).unwrap_or("");

        if strategy == "tapping" {
            let plan = task
                .get("tapping_plan")
                .and_then(Value::as_object)
                .unwrap_or(&empty);
            let pitch = opt_f64(plan.get("pitch_mm"))
                .filter(|&v| v != 0.0)
                .or_else(|| opt_f64(cutting.get("feed")).filter(|&v| v != 0.0))
                .unwrap_or(1.0);
            let rpm = opt_f64(plan.get("rpm"))
                .filter(|&v| v != 0.0)
                .or_else(|| opt_f64(cutting.get("rpm")).filter(|&v| v != 0.0))
                .unwrap_or(1.0);
            let depth = task
                .get("tapping_hole")
                .and_then(Value::as_object)
                .and_then(|h| opt_f64(h.get("thread_depth_mm")))
                .filter(|&v| v != 0.0)
                .unwrap_or_else(|| depth_of(task));
            push_row(&mut rows, task, 60.0 * 2.0 * depth / (pitch * rpm), "tap");
        } else if strategy == "g76" {
            let thread = task
                .get("thread")
                .and_then(Value::as_object)
                .unwrap_or(&empty);
            let pitch = thread
                .get("spec")
                .and_then(Value::as_object)
                .and_then(|s| opt_f64(s.get("pitch_mm")))
                .filter(|&v| v != 0.0)
                .or_else(|| opt_f64(task.get("pitch_mm")).filter(|&v| v != 0.0))
                .or_else(|| opt_f64(cutting.get("feed")).filter(|&v| v != 0.0))
                .unwrap_or(1.0);
            let z_start = opt_f64(thread.get("z_start")).unwrap_or(0.0);
            let z_end = opt_f64(thread.get("z_end")).unwrap_or(0.0);
            let length = (z_start - z_end).abs();
            let ap = opt_f64(cutting.get("radial_step_mm"))
                .filter(|&v| v != 0.0)
                .unwrap_or(0.1);
            let passes: f64 = match task.get("g76_passes") {
                Some(Value::Array(arr)) => arr.len() as f64,
                Some(v) if opt_f64(Some(v)).is_some_and(|n| n != 0.0) => opt_f64(Some(v)).unwrap(),
                _ => (py_ceil(0.6134 * pitch / ap).unwrap_or(1) + 1) as f64,
            };
            let rpm = opt_f64(cutting.get("rpm"))
                .filter(|&v| v != 0.0)
                .unwrap_or(1.0)
                .max(1.0);
            push_row(
                &mut rows,
                task,
                60.0 * passes * (length + 2.0 * pitch) / (pitch * rpm),
                "g76",
            );
        } else if matches!(strategy, "drilling" | "pilot_drilling") {
            let dia = _quantity(config, tid, "drill_dia_mm").unwrap_or(0.0);
            let d_base = depth_of(task);
            let depth = if kind == Some("center_drill") {
                0.5 * dia
            } else {
                d_base + 0.3 * dia
            };
            if !matches!(kind, Some("center_drill" | "ream")) {
                volume += PI * (dia / 2.0).powi(2) * d_base;
            }
            let mut seconds = 60.0 * _minutes(depth, cutting);
            if let Some(peck) = opt_f64(cutting.get("peck_mm")).filter(|&p| p > 0.0) {
                if depth > peck {
                    seconds +=
                        60.0 * (py_ceil(depth / peck).unwrap_or(0) as f64) * depth / rapid_rate;
                }
            }
            push_row(&mut rows, task, seconds, kind.unwrap_or("drill"));
        } else if strategy == "groove" {
            let blade = _quantity(config, tid, "groove_width_mm")
                .filter(|&v| v != 0.0)
                .or_else(|| opt_f64(feature.get("width_mm")).filter(|&v| v != 0.0))
                .unwrap_or(1.0);
            let width = opt_f64(feature.get("width_mm"))
                .filter(|&v| v != 0.0)
                .unwrap_or(blade);
            let depth = opt_f64(feature.get("depth_mm")).unwrap_or(0.0);
            let top = opt_f64(feature.get("entry_diameter_mm")).unwrap_or(0.0) / 2.0;
            let bot = opt_f64(feature.get("radius_mm"))
                .filter(|&v| v != 0.0)
                .unwrap_or(top);
            volume += PI * (top * top - bot * bot).abs() * width;
            let passes = py_ceil(width / blade - 1e-9).unwrap_or(1) as f64;
            push_row(
                &mut rows,
                task,
                60.0 * _minutes(passes * depth + width, cutting),
                "groove",
            );
        } else if strategy == "parting" {
            push_row(
                &mut rows,
                task,
                60.0 * _minutes((radius - min_inner).max(0.0), cutting),
                "part_off",
            );
        } else if matches!(strategy, "profile" | "boring")
            && matches!(kind, Some("od_finish" | "id_finish"))
        {
            let covered: Vec<String> = task
                .get("covered_feature_ids")
                .and_then(Value::as_array)
                .filter(|a| !a.is_empty())
                .map(|a| {
                    a.iter()
                        .filter_map(|v| v.as_str().map(ToString::to_string))
                        .collect()
                })
                .unwrap_or_else(|| vec![fid.to_string()]);
            let total_len: f64 = covered
                .iter()
                .filter_map(|id| by_id.get(id))
                .map(_length)
                .sum();
            push_row(
                &mut rows,
                task,
                60.0 * _minutes(total_len, cutting),
                "finish",
            );
        } else if matches!(strategy, "profile" | "boring") {
            let (removed, mean_d, passes, length) =
                _rough(task, &by_id, radius, bore_radius, face_allowance);
            let q = PI
                * mean_d
                * opt_f64(cutting.get("radial_step_mm")).unwrap_or(0.0)
                * opt_f64(cutting.get("feed")).unwrap_or(0.0)
                * opt_f64(cutting.get("rpm")).unwrap_or(0.0);
            volume += removed;
            pass_rapid += (passes as f64) * (length + 2.0);
            let secs = if q > 0.0 { 60.0 * removed / q } else { 0.0 };
            push_row(
                &mut rows,
                task,
                secs,
                if kind == Some("face") {
                    "rough_face"
                } else {
                    "rough"
                },
            );
        } else {
            push_row(
                &mut rows,
                task,
                60.0 * _minutes(_length(feature), cutting),
                strategy,
            );
        }
    }

    let cutting_s: f64 = rows.iter().filter_map(|r| opt_f64(r.get("time_s"))).sum();
    let home_r = config
        .get("provisional")
        .and_then(Value::as_object)
        .and_then(|p| p.get("exchange_radius_mm"))
        .and_then(Value::as_object)
        .and_then(|m| opt_f64(m.get("value")))
        .unwrap_or(0.0);
    let home_z = config
        .get("provisional")
        .and_then(Value::as_object)
        .and_then(|p| p.get("exchange_length_mm"))
        .and_then(Value::as_object)
        .and_then(|m| opt_f64(m.get("value")))
        .unwrap_or(0.0);
    let rapid_s = 60.0
        * ((operations.len() as f64) * 2.0 * sc_py::py_hypot((home_r - radius).max(0.0), home_z)
            + pass_rapid)
        / rapid_rate;
    let tool_change_s = match V1_ENGINE_HOOKS.get() {
        Some(hooks) => (hooks.tool_change_seconds)(result),
        None => default_tool_change_seconds(result),
    };
    let tail = snap
        .values
        .get("tail")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let tailstock_s = if tail.get("use").and_then(Value::as_bool).unwrap_or(false) {
        match V1_ENGINE_HOOKS.get() {
            Some(hooks) => (hooks.tailstock_stop_s)(tail),
            None => default_tailstock_stop_s(tail),
        }
    } else {
        0.0
    };
    let total = cutting_s + rapid_s + tool_change_s + tailstock_s;
    let mut out = JsonMap::new();
    out.insert("total_s".to_string(), serde_json::json!(py_round(total, 3)));
    out.insert(
        "cutting_s".to_string(),
        serde_json::json!(py_round(cutting_s, 3)),
    );
    out.insert(
        "rapid_s".to_string(),
        serde_json::json!(py_round(rapid_s, 3)),
    );
    out.insert(
        "tool_change_s".to_string(),
        serde_json::json!(py_round(tool_change_s, 3)),
    );
    out.insert(
        "tailstock_s".to_string(),
        serde_json::json!(py_round(tailstock_s, 3)),
    );
    out.insert(
        "removal_volume_mm3".to_string(),
        serde_json::json!(py_round(volume, 3)),
    );
    out.insert(
        "rapid_rate_mm_min".to_string(),
        serde_json::json!(rapid_rate),
    );
    out.insert(
        "operations".to_string(),
        Value::Array(rows.into_iter().map(Value::Object).collect()),
    );
    out
}

// ---------------------------------------------------------------------------------------------------------------
// The output
// ---------------------------------------------------------------------------------------------------------------

// py: lathe_cam/feasibility.py::route_verdict @ 1229f4ccaeeb
pub fn route_verdict(result: &JsonMap<String, Value>) -> Option<String> {
    let verdict = opt_str(result.get("verdict"));
    if matches!(verdict, Some("error" | "not_turnable")) {
        return verdict.map(ToString::to_string);
    }
    let all_handoff = result
        .get("blockers")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .all(|b| b.as_object().and_then(|m| opt_str(m.get("code"))) == Some(HANDOFF));
    if verdict == Some("verified") || all_handoff {
        return if matches!(verdict, Some("verified" | "blocked")) {
            Some("pass".to_string())
        } else {
            verdict.map(ToString::to_string)
        };
    }
    Some("blocked".to_string())
}

// py: lathe_cam/feasibility.py::_faces @ 50b2f7801300
pub fn _faces(attempt: &_Attempt) -> Option<JsonMap<String, Value>> {
    let first = attempt.setups.first()?;
    let ig = first.issue_geometry.as_ref()?;
    let index = ig.as_index();
    let result = &attempt.result;
    let mut milling: BTreeSet<i64> = BTreeSet::new();
    let mut stock: BTreeSet<i64> = BTreeSet::new();
    let mut lathe: BTreeSet<i64> = BTreeSet::new();

    let uncovered_ids: BTreeSet<String> = result
        .get("uncovered_features")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|v| opt_str(v.as_object()?.get("feature_id")).map(ToString::to_string))
        .collect();

    let face_ids_of = |row: &JsonMap<String, Value>| -> Vec<i64> {
        let explicit: Vec<i64> = row
            .get("face_ids")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(Value::as_i64)
            .collect();
        if !explicit.is_empty() {
            explicit
        } else {
            index.faces_of(opt_str(row.get("feature_id")))
        }
    };

    if let Some(Value::Array(uncovered)) = result.get("uncovered_features") {
        for rval in uncovered {
            if let Some(row) = rval.as_object() {
                milling.extend(face_ids_of(row));
            }
        }
    }
    if let Some(Value::Array(features)) = result.get("features") {
        for rval in features {
            if let Some(row) = rval.as_object() {
                let faces = face_ids_of(row);
                if row
                    .get("inherited_from_stock")
                    .and_then(Value::as_bool)
                    .unwrap_or(false)
                {
                    stock.extend(faces);
                } else {
                    let is_uncovered = opt_str(row.get("feature_id"))
                        .is_some_and(|fid| uncovered_ids.contains(fid));
                    if !is_uncovered {
                        lathe.extend(faces);
                    }
                }
            }
        }
    }
    lathe = lathe.difference(&milling).copied().collect();
    let count = index.geometry.face_features.len() as i64;
    let mut linked: BTreeSet<i64> = BTreeSet::new();
    linked.extend(&lathe);
    linked.extend(&milling);
    linked.extend(&stock);
    let stock_only: Vec<i64> = stock.difference(&lathe).copied().collect();
    let unlinked: Vec<i64> = (0..count).filter(|id| !linked.contains(id)).collect();

    let mut out = JsonMap::new();
    out.insert(
        "lathe_face_ids".to_string(),
        serde_json::json!(lathe.into_iter().collect::<Vec<_>>()),
    );
    out.insert(
        "milling_face_ids".to_string(),
        serde_json::json!(milling.into_iter().collect::<Vec<_>>()),
    );
    out.insert("stock_face_ids".to_string(), serde_json::json!(stock_only));
    out.insert("unlinked_face_ids".to_string(), serde_json::json!(unlinked));
    out.insert("face_count".to_string(), serde_json::json!(count));
    Some(out)
}

// py: lathe_cam/feasibility.py::_reclamp_s @ 89126589cdbb
pub fn _reclamp_s(attempt: &_Attempt) -> f64 {
    if attempt.setups.len() < 2 {
        return 0.0;
    }
    let split = attempt.setups[0]
        .values
        .get("split")
        .and_then(Value::as_object);
    let first_ops = attempt.setups[0]
        .values
        .get("result")
        .and_then(Value::as_object)
        .and_then(|r| r.get("operations"))
        .and_then(Value::as_array);
    let second_ops = attempt.setups[1]
        .values
        .get("result")
        .and_then(Value::as_object)
        .and_then(|r| r.get("operations"))
        .and_then(Value::as_array);
    let change = match (
        first_ops.and_then(|a| a.last()).and_then(Value::as_object),
        second_ops
            .and_then(|a| a.first())
            .and_then(Value::as_object),
    ) {
        (Some(f), Some(s)) if f.get("tool_key") != s.get("tool_key") => 6.0,
        _ => 0.0,
    };
    let reclamp = split
        .and_then(|sp| sp.get("limits"))
        .and_then(Value::as_object)
        .and_then(|l| opt_f64(l.get("reclamp_s")))
        .unwrap_or(0.0);
    reclamp + change
}

// py: lathe_cam/feasibility.py::_issues @ 1b9d7e2bba14
pub fn _issues(rows: Option<&[Value]>) -> Vec<Value> {
    const KEYS: [&str; 8] = [
        "code",
        "severity",
        "reason",
        "message",
        "feature_ids",
        "face_ids",
        "values",
        "tool_role",
    ];
    let Some(items) = rows else {
        return Vec::new();
    };
    let mut out = Vec::with_capacity(items.len());
    for item in items {
        if let Some(row) = item.as_object() {
            let mut filtered = JsonMap::new();
            for key in KEYS {
                if let Some(val) = row.get(key) {
                    filtered.insert(key.to_string(), val.clone());
                }
            }
            out.push(Value::Object(filtered));
        }
    }
    out
}

// py: lathe_cam/feasibility.py::warm @ e71557797a17
pub fn warm() -> ScResult<bool> {
    let _ = catalogue_rows()?;
    let _ = load_machine(&crate::machine::default_machine_id())?;
    Ok(true)
}

// py: lathe_cam/feasibility.py::check @ 6e2b71a65015
pub fn check(step_path: &str, request: &Value) -> JsonMap<String, Value> {
    let started = MonotonicTimer::now();
    let mut out = JsonMap::new();
    out.insert(
        "schema_version".to_string(),
        Value::String(SCHEMA.to_string()),
    );
    out.insert(
        "engine_version".to_string(),
        Value::String(engine_version_str().to_string()),
    );
    out.insert(
        "verdict".to_string(),
        Value::String("undecided".to_string()),
    );
    out.insert("blockers".to_string(), Value::Array(Vec::new()));
    out.insert("warnings".to_string(), Value::Array(Vec::new()));
    out.insert("time_estimate".to_string(), Value::Null);
    out.insert("tools".to_string(), Value::Array(Vec::new()));
    out.insert("tools_to_procure".to_string(), Value::Array(Vec::new()));
    out.insert("faces".to_string(), Value::Null);
    out.insert("uncovered_features".to_string(), Value::Array(Vec::new()));
    out.insert("stock".to_string(), Value::Null);
    out.insert("setups".to_string(), serde_json::json!(0));
    out.insert("tailstock".to_string(), Value::Null);
    out.insert("tool_availability".to_string(), Value::Null);
    out.insert(
        "release_checks".to_string(),
        Value::Array(
            RELEASE_CHECKS
                .iter()
                .map(|s| Value::String((*s).to_string()))
                .collect(),
        ),
    );
    out.insert("formula".to_string(), Value::String(FORMULA.to_string()));
    out.insert("compute_s".to_string(), Value::Null);

    let outcome: Result<(), String> = (|| {
        let Some(req_map) = request.as_object() else {
            return Err("ValueError: The request must be an object.".to_string());
        };
        let attempt = {
            let _cache_guard = rows_cache();
            _job(step_path, req_map)
                .map_err(|exc| format!("{}: {}", exc.py_type(), exc.message()))?
        };
        let result = &attempt.result;
        let verdict = route_verdict(result);
        let verdict_val = verdict.clone().map(Value::String).unwrap_or(Value::Null);
        out.insert("verdict".to_string(), verdict_val.clone());
        out.insert("decision_verdict".to_string(), verdict_val);
        out.insert(
            "blockers".to_string(),
            Value::Array(_issues(
                result
                    .get("blockers")
                    .and_then(Value::as_array)
                    .map(Vec::as_slice),
            )),
        );
        out.insert(
            "warnings".to_string(),
            Value::Array(_issues(
                result
                    .get("warnings")
                    .and_then(Value::as_array)
                    .map(Vec::as_slice),
            )),
        );
        out.insert(
            "tools_to_procure".to_string(),
            result
                .get("tools_to_procure")
                .cloned()
                .unwrap_or(Value::Null),
        );
        out.insert(
            "uncovered_features".to_string(),
            result
                .get("uncovered_features")
                .cloned()
                .unwrap_or(Value::Null),
        );
        out.insert(
            "tool_availability".to_string(),
            result
                .get("tool_availability")
                .cloned()
                .unwrap_or(Value::Null),
        );
        out.insert(
            "step_sha256".to_string(),
            result.get("step_sha256").cloned().unwrap_or(Value::Null),
        );
        out.insert(
            "request_sha256".to_string(),
            result.get("request_sha256").cloned().unwrap_or(Value::Null),
        );
        if !attempt.setups.is_empty() {
            out.insert(
                "faces".to_string(),
                _faces(&attempt).map(Value::Object).unwrap_or(Value::Null),
            );
        }
        if verdict.as_deref() == Some("pass") {
            if !attempt.decided() {
                out.insert(
                    "verdict".to_string(),
                    Value::String("undecided".to_string()),
                );
                out.insert(
                    "undecided_reason".to_string(),
                    Value::String(UNDECIDED_NOT_REACHED.to_string()),
                );
            } else {
                let times: Vec<JsonMap<String, Value>> = attempt
                    .setups
                    .iter()
                    .map(|s| estimate_time(s, None))
                    .collect();
                let mut total = JsonMap::new();
                for key in [
                    "total_s",
                    "cutting_s",
                    "rapid_s",
                    "tool_change_s",
                    "tailstock_s",
                    "removal_volume_mm3",
                ] {
                    let sum_val: f64 = times.iter().filter_map(|t| opt_f64(t.get(key))).sum();
                    total.insert(key.to_string(), serde_json::json!(py_round(sum_val, 3)));
                }
                let reclamp = _reclamp_s(&attempt);
                total.insert("reclamp_s".to_string(), serde_json::json!(reclamp));
                let base_total = opt_f64(total.get("total_s")).unwrap_or(0.0);
                total.insert(
                    "total_s".to_string(),
                    serde_json::json!(py_round(base_total + reclamp, 3)),
                );
                total.insert(
                    "per_setup".to_string(),
                    Value::Array(times.into_iter().map(Value::Object).collect()),
                );
                total.insert("basis".to_string(), Value::String("formula".to_string()));
                out.insert("time_estimate".to_string(), Value::Object(total));

                const TOOL_KEYS: [&str; 7] = [
                    "tool_key",
                    "station",
                    "suggested_free_station",
                    "source",
                    "insert_iso",
                    "holder_iso",
                    "nose_radius_mm",
                ];
                let mut tools: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
                for snap in &attempt.setups {
                    if let Some(Value::Array(snap_tools)) = snap
                        .values
                        .get("result")
                        .and_then(Value::as_object)
                        .and_then(|r| r.get("tools"))
                    {
                        for tval in snap_tools {
                            if let Some(tool) = tval.as_object() {
                                let tk = opt_str(tool.get("tool_key")).unwrap_or("").to_string();
                                tools.entry(tk).or_insert_with(|| {
                                    let mut m = JsonMap::new();
                                    for k in TOOL_KEYS {
                                        if let Some(v) = tool.get(k) {
                                            m.insert(k.to_string(), v.clone());
                                        }
                                    }
                                    m
                                });
                            }
                        }
                    }
                }
                out.insert(
                    "tools".to_string(),
                    Value::Array(tools.into_values().map(Value::Object).collect()),
                );
                out.insert(
                    "stock".to_string(),
                    result.get("stock").cloned().unwrap_or(Value::Null),
                );
                out.insert(
                    "setups".to_string(),
                    serde_json::json!(attempt.setups.len()),
                );
                let empty_tail = JsonMap::new();
                let tail = attempt.setups[0]
                    .values
                    .get("tail")
                    .and_then(Value::as_object)
                    .unwrap_or(&empty_tail);
                let tail_use = tail.get("use").and_then(Value::as_bool).unwrap_or(false);
                out.insert(
                    "tailstock".to_string(),
                    serde_json::json!({
                        "use": tail_use,
                        "reason": tail.get("reason").cloned().unwrap_or(Value::Null),
                    }),
                );
                if tail_use {
                    out.insert(
                        "verdict".to_string(),
                        Value::String("undecided".to_string()),
                    );
                    out.insert(
                        "undecided_reason".to_string(),
                        Value::String(UNDECIDED_TAILSTOCK.to_string()),
                    );
                }
            }
        }
        Ok(())
    })();

    if let Err(msg) = outcome {
        out.insert("verdict".to_string(), Value::String("error".to_string()));
        out.insert(
            "blockers".to_string(),
            serde_json::json!([{
                "code": "internal_error",
                "severity": "blocker",
                "message": msg,
                "feature_ids": [],
            }]),
        );
    }
    out.insert(
        "compute_s".to_string(),
        serde_json::json!(py_round(started.elapsed().as_secs_f64(), 3)),
    );
    out
}

/// Zero-copy entry point: run lathe feasibility check directly from a shared
/// `Arc<solidcore_record::brep::Brep>` with zero STEP file writes or re-parsing.
pub fn check_from_solidcore_brep(
    brep: Arc<solidcore_record::brep::Brep>,
    label: &str,
    source_sha256: Option<String>,
    request: &Value,
) -> JsonMap<String, Value> {
    crate::init_runtime_hooks();
    let key = format!("solidcore://lathe-feasibility/{label}");
    d2cnc_classifier::geometry_loader::with_solidcore_brep(&key, brep, source_sha256, || {
        check(&key, request)
    })
}

/// Zero-copy entry point: run lathe feasibility check directly from a shared Layer 2
/// [`d2cnc_mfg_model::MfgPartModel`] with zero STEP file writes or re-parsing.
pub fn check_with_mfg_model(
    model: Arc<d2cnc_mfg_model::MfgPartModel>,
    label: &str,
    source_sha256: Option<String>,
    request: &Value,
) -> JsonMap<String, Value> {
    check_from_solidcore_brep(Arc::clone(model.brep()), label, source_sha256, request)
}
