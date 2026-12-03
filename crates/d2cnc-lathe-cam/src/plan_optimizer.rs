//! Plan optimizer: several verified plans, keep the fastest.
//!
//! The optimizer runs only when `request.options.optimize.enabled` is true (D2O sends it for
//! production runs after the order; quote runs stay one plan). Each candidate is the same
//! request with `options.cutting_selection`: Vc and roughing-feed fractions inside the
//! catalogue range, the insert nose limit, the tool limits and the usable spindle power
//! (`cutting_data.parameters`). Toolpath strategies, tools, replay and verification do not
//! change. Every candidate passes the complete v1 verification; a candidate that does not
//! verify is never selected. Candidate 0 is the unchanged request.
//!
//! Ranking uses the verified baseline: each operation time is scaled by the Vc and feed ratio
//! of the candidate. The estimate only orders the work; the selected time is always the
//! verified time of the selected plan.
//! Ported 1:1 from `lathe_cam/plan_optimizer.py`.

use std::f64::consts::PI;
use std::fs;
use std::path::{Path, PathBuf};

use sc_py::{
    py_json_dumps, py_round, py_sha256_hex, BTreeSet, IndexMap, JsonMap, ScError, ScResult, Value,
};

use crate::budgets::{optimize_timeout_ceiling, OPTIMIZE_MARGIN_S};
use crate::cutting_data::{load_cutting_data, FEED_ROLES, SPEED_ROLES};
use crate::result_v1::{result_issue, WARNING_CODES};

pub const DEFAULT_MAX_CANDIDATES: i64 = 6;
pub const DEFAULT_BUDGET_S: f64 = 1500.0;
pub const MAX_BUDGET_S: f64 = 1800.0;
// A candidate must be at least 2 % faster; within 2 % the lower cutting speed wins (tool life).
pub const MIN_GAIN: f64 = 0.02;
// (vc_fraction, feed_fraction); the baseline is the range midpoint for both.
pub const GRID: [(f64, f64); 8] = [
    (1.0, 1.0),
    (0.75, 1.0),
    (1.0, 0.75),
    (0.75, 0.75),
    (0.5, 1.0),
    (1.0, 0.5),
    (0.5, 0.75),
    (0.75, 0.5),
];
pub const BASELINE_FRACTIONS: (f64, f64) = (0.5, 0.5);

fn value_is_truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().is_some_and(|x| x != 0.0),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    }
}

fn as_num(v: Option<&Value>) -> Option<f64> {
    match v? {
        Value::Number(n) => n.as_f64(),
        _ => None,
    }
}

fn as_strict_int(v: &Value) -> Option<i64> {
    match v {
        Value::Number(n) => n
            .as_i64()
            .or_else(|| n.as_u64().and_then(|u| i64::try_from(u).ok())),
        _ => None,
    }
}

fn lookup_warning_message(code: &str) -> &'static str {
    WARNING_CODES
        .iter()
        .find(|&&(k, _)| k == code)
        .map(|&(_, msg)| msg)
        .unwrap_or("")
}

// py: lathe_cam/plan_optimizer.py::optimize_settings @ 5b7adb04cd64
pub fn optimize_settings(
    request: Option<&JsonMap<String, Value>>,
) -> ScResult<Option<JsonMap<String, Value>>> {
    let value = request
        .and_then(|r| r.get("options"))
        .and_then(Value::as_object)
        .and_then(|o| o.get("optimize"));
    let Some(val) = value else {
        return Ok(None);
    };
    if val.is_null() || val == &Value::Bool(false) {
        return Ok(None);
    }
    let Some(map) = val.as_object() else {
        return Err(ScError::ValueError(
            "options.optimize must be an object.".to_string(),
        ));
    };
    let enabled = map.get("enabled").map(value_is_truthy).unwrap_or(true);
    if !enabled {
        return Ok(None);
    }
    let count = match map.get("max_candidates") {
        None => DEFAULT_MAX_CANDIDATES,
        Some(v) => {
            if v.is_boolean() {
                return Err(ScError::ValueError(
                    "options.optimize.max_candidates must be an integer from 1 to 20.".to_string(),
                ));
            }
            let Some(c) = as_strict_int(v) else {
                return Err(ScError::ValueError(
                    "options.optimize.max_candidates must be an integer from 1 to 20.".to_string(),
                ));
            };
            if !(1..=20).contains(&c) {
                return Err(ScError::ValueError(
                    "options.optimize.max_candidates must be an integer from 1 to 20.".to_string(),
                ));
            }
            c
        }
    };
    let mut budget = match map.get("time_budget_s") {
        None => DEFAULT_BUDGET_S,
        Some(v) => {
            if v.is_boolean() {
                return Err(ScError::ValueError(format!(
                    "options.optimize.time_budget_s must be from 60 to {}.",
                    MAX_BUDGET_S as i64
                )));
            }
            let Some(b) = as_num(Some(v)) else {
                return Err(ScError::ValueError(format!(
                    "options.optimize.time_budget_s must be from 60 to {}.",
                    MAX_BUDGET_S as i64
                )));
            };
            if !b.is_finite() || !(60.0..=MAX_BUDGET_S).contains(&b) {
                return Err(ScError::ValueError(format!(
                    "options.optimize.time_budget_s must be from 60 to {}.",
                    MAX_BUDGET_S as i64
                )));
            }
            b
        }
    };
    // The search must end before the service's wall-clock limit for the job.
    budget = budget.min(optimize_timeout_ceiling()? - OPTIMIZE_MARGIN_S);
    let mut out = JsonMap::new();
    out.insert("max_candidates".to_string(), Value::from(count));
    out.insert("time_budget_s".to_string(), Value::from(budget));
    Ok(Some(out))
}

// py: lathe_cam/plan_optimizer.py::candidate_selection @ 5692009aea87
pub fn candidate_selection(vc_fraction: f64, feed_fraction: f64) -> JsonMap<String, Value> {
    let mut roles: Vec<&str> = SPEED_ROLES.to_vec();
    roles.sort_unstable();
    let mut selection = JsonMap::new();
    for role in roles {
        let mut entry = JsonMap::new();
        entry.insert("vc_fraction".to_string(), Value::from(vc_fraction));
        selection.insert(role.to_string(), Value::Object(entry));
    }
    for &role in FEED_ROLES {
        if let Some(entry) = selection.get_mut(role).and_then(Value::as_object_mut) {
            entry.insert("feed_fraction".to_string(), Value::from(feed_fraction));
        }
    }
    selection
}

// py: lathe_cam/plan_optimizer.py::candidate_request @ 4f254a7e8fa6
pub fn candidate_request(
    request: &JsonMap<String, Value>,
    selection: Option<&JsonMap<String, Value>>,
) -> JsonMap<String, Value> {
    let mut candidate = request.clone();
    if !candidate.contains_key("options") || !candidate["options"].is_object() {
        candidate.insert("options".to_string(), Value::Object(JsonMap::new()));
    }
    if let Some(options) = candidate.get_mut("options").and_then(Value::as_object_mut) {
        options.shift_remove("optimize");
        if let Some(sel) = selection {
            options.insert("cutting_selection".to_string(), Value::Object(sel.clone()));
        }
    }
    candidate
}

// py: lathe_cam/plan_optimizer.py::_feed_bounds @ dbdd28aeffb5
pub fn _feed_bounds(operation: &JsonMap<String, Value>) -> ScResult<Option<(f64, f64)>> {
    let empty = JsonMap::new();
    let data = operation
        .get("cutting_data")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let Some(rng) = data.get("feed_mm_rev").and_then(Value::as_array) else {
        return Ok(None);
    };
    if rng.len() != 2 {
        return Ok(None);
    }
    let (Some(mut lo), Some(mut hi)) = (as_num(rng.first()), as_num(rng.get(1))) else {
        return Ok(None);
    };
    let chip_name = data
        .get("chipbreaker")
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
        .unwrap_or("medium");
    let cd = load_cutting_data()?;
    let chip = cd
        .get("chipbreakers")
        .and_then(Value::as_object)
        .and_then(|c| c.get(chip_name))
        .and_then(Value::as_object);
    if let Some(chip_rng) = chip
        .and_then(|c| c.get("feed_mm_rev"))
        .and_then(Value::as_array)
    {
        if chip_rng.len() >= 2 {
            if let (Some(c_lo), Some(c_hi)) = (as_num(chip_rng.first()), as_num(chip_rng.get(1))) {
                lo = lo.max(c_lo);
                hi = hi.min(c_hi);
            }
        }
    }
    if let Some(nose) = as_num(data.get("nose_radius_mm")) {
        if nose > 0.0 {
            hi = hi.min(0.5 * nose);
        }
    }
    if lo <= hi {
        Ok(Some((lo, hi)))
    } else {
        Ok(None)
    }
}

// py: lathe_cam/plan_optimizer.py::estimate_time @ bdf0fd3283bf
pub fn estimate_time(
    baseline: &JsonMap<String, Value>,
    vc_fraction: f64,
    feed_fraction: f64,
) -> ScResult<Option<f64>> {
    let empty = JsonMap::new();
    let cycle = baseline
        .get("cycle_time")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let Some(total) = as_num(cycle.get("total_s")) else {
        return Ok(None);
    };
    let cutting = as_num(cycle.get("cutting_s"));
    let rapid = as_num(cycle.get("rapid_s"));
    let share = match (cutting, rapid) {
        (Some(c), Some(r)) if c + r > 0.0 => c / (c + r),
        _ => 1.0,
    };
    let diameter = baseline
        .get("stock")
        .and_then(Value::as_object)
        .and_then(|s| as_num(s.get("diameter_mm")));
    let mut saved = 0.0;
    if let Some(ops) = baseline.get("operations").and_then(Value::as_array) {
        for op_val in ops {
            let Some(operation) = op_val.as_object() else {
                continue;
            };
            let kind = operation.get("kind").and_then(Value::as_str).unwrap_or("");
            let seconds = as_num(operation.get("cycle_time_s"));
            let data = operation
                .get("cutting_data")
                .and_then(Value::as_object)
                .unwrap_or(&empty);
            let vc_range = data.get("vc_m_min").and_then(Value::as_array);
            let spindle = operation
                .get("spindle")
                .and_then(Value::as_object)
                .unwrap_or(&empty);
            let vc0 = as_num(spindle.get("vc_m_min"));
            if !SPEED_ROLES.contains(&kind)
                || seconds.is_none()
                || vc0.is_none_or(|v| v <= 0.0)
                || vc_range.is_none_or(|r| r.len() != 2)
            {
                continue;
            }
            let seconds = seconds.unwrap();
            let vc0 = vc0.unwrap();
            let vc_range = vc_range.unwrap();
            let (Some(vr0), Some(vr1)) = (as_num(vc_range.first()), as_num(vc_range.get(1))) else {
                continue;
            };
            let mut vc = vr0 + vc_fraction * (vr1 - vr0);
            let max_rpm = as_num(spindle.get("max_rpm"));
            if let (Some(dia), Some(rpm)) = (diameter, max_rpm) {
                if dia > 0.0 && rpm > 0.0 {
                    vc = vc.min(vc0.max(PI * dia * rpm / 1000.0));
                }
            }
            let mut ratio = vc / vc0;
            let feed0 = as_num(operation.get("feed_mm_rev"));
            let bounds = _feed_bounds(operation)?;
            if FEED_ROLES.contains(&kind) {
                if let (Some((b0, b1)), Some(f0)) = (bounds, feed0) {
                    if f0 > 0.0 {
                        ratio *= (b0 + feed_fraction * (b1 - b0)) / f0;
                    }
                }
            }
            if ratio > 0.0 {
                saved += share * (seconds - seconds / ratio);
            }
        }
    }
    Ok(Some(total - saved))
}

// py: lathe_cam/plan_optimizer.py::_time @ ff368e477510
pub fn _time(result: &JsonMap<String, Value>) -> Option<f64> {
    let value = result
        .get("cycle_time")
        .and_then(Value::as_object)
        .and_then(|c| as_num(c.get("total_s")))?;
    if value.is_finite() {
        Some(value)
    } else {
        None
    }
}

// py: lathe_cam/plan_optimizer.py::_copy_files @ 81f43560c5b8
pub fn _copy_files(
    result: &JsonMap<String, Value>,
    source: Option<&Path>,
    target: Option<&Path>,
) -> ScResult<()> {
    let (Some(source), Some(target)) = (source, target) else {
        return Ok(());
    };
    fs::create_dir_all(target).map_err(|e| ScError::OsError(e.to_string()))?;
    if let Some(files) = result.get("files").and_then(Value::as_array) {
        for entry_val in files {
            let entry = entry_val
                .as_object()
                .ok_or_else(|| ScError::TypeError("file entry must be object".to_string()))?;
            let name = entry
                .get("name")
                .and_then(Value::as_str)
                .ok_or_else(|| ScError::KeyError("name".to_string()))?;
            let expected_sha = entry
                .get("sha256")
                .and_then(Value::as_str)
                .ok_or_else(|| ScError::KeyError("sha256".to_string()))?;
            let data = fs::read(source.join(name)).map_err(|e| ScError::OsError(e.to_string()))?;
            if py_sha256_hex(&data) != expected_sha {
                return Err(ScError::ValueError(format!(
                    "A candidate file changed after its verification: {name}"
                )));
            }
            fs::write(target.join(name), &data).map_err(|e| ScError::OsError(e.to_string()))?;
        }
    }
    Ok(())
}

pub type SingleRunner<'a> = dyn FnMut(
        &str,
        &JsonMap<String, Value>,
        Option<&str>,
        Option<&str>,
        Option<&mut dyn FnMut(&str, f64)>,
    ) -> ScResult<JsonMap<String, Value>>
    + 'a;

// py: lathe_cam/plan_optimizer.py::optimize @ 02d1dd4a58af
#[allow(clippy::too_many_arguments)]
pub fn optimize(
    step_path: &str,
    request: &JsonMap<String, Value>,
    settings: &JsonMap<String, Value>,
    single: &mut SingleRunner<'_>,
    mut progress: Option<&mut dyn FnMut(&str, f64)>,
    output_dir: Option<&Path>,
    request_sha256: Option<&str>,
    clock: &mut dyn FnMut() -> f64,
) -> ScResult<JsonMap<String, Value>> {
    let started = clock();
    let budget = settings
        .get("time_budget_s")
        .and_then(Value::as_f64)
        .ok_or_else(|| ScError::KeyError("time_budget_s".to_string()))?;
    // One private scratch folder for each optimized job: parallel jobs must not share candidate files.
    let scratch: Option<PathBuf> = if let Some(out_dir) = output_dir {
        let parent = out_dir.parent().unwrap_or_else(|| Path::new("."));
        let dir = parent.join(format!("plan_candidates_{}", crate::work_dir::unique_tag()));
        fs::create_dir_all(&dir).map_err(|e| ScError::OsError(e.to_string()))?;
        Some(dir)
    } else {
        None
    };
    let planned_runs = settings
        .get("max_candidates")
        .and_then(Value::as_i64)
        .ok_or_else(|| ScError::KeyError("max_candidates".to_string()))?
        as usize;

    let mut run_candidate = |index: usize,
                             selection: Option<&JsonMap<String, Value>>,
                             progress_cb: &mut Option<&mut dyn FnMut(&str, f64)>,
                             clock_fn: &mut dyn FnMut() -> f64|
     -> ScResult<(JsonMap<String, Value>, Option<PathBuf>, f64)> {
        let directory = scratch.as_ref().map(|s| s.join(format!("c{index}")));
        let dir_str = directory.as_ref().map(|d| d.to_string_lossy().into_owned());
        let began = clock_fn();
        let req = candidate_request(request, selection);
        let mut inner_progress = |stage: &str, pct: f64| {
            if let Some(cb) = progress_cb.as_deref_mut() {
                let total_pct =
                    (((index as f64) + pct / 100.0) * 100.0 / (planned_runs as f64)).min(99.0);
                cb(
                    &format!("plan {}/{}: {}", index + 1, planned_runs, stage),
                    total_pct,
                );
            }
        };
        let res = single(
            step_path,
            &req,
            dir_str.as_deref(),
            request_sha256,
            Some(&mut inner_progress),
        )?;
        let dur = clock_fn() - began;
        Ok((res, directory, dur))
    };

    let (baseline, base_dir, duration) = run_candidate(0, None, &mut progress, clock)?;
    let base_time = _time(&baseline);
    let base_verified = baseline.get("verdict").and_then(Value::as_str) == Some("verified");
    let mut entry0 = JsonMap::new();
    entry0.insert("id".to_string(), Value::from("c0"));
    entry0.insert("overrides".to_string(), Value::Null);
    entry0.insert("vc_fraction".to_string(), Value::from(BASELINE_FRACTIONS.0));
    entry0.insert(
        "feed_fraction".to_string(),
        Value::from(BASELINE_FRACTIONS.1),
    );
    entry0.insert(
        "estimated_time_s".to_string(),
        base_time.map(Value::from).unwrap_or(Value::Null),
    );
    entry0.insert(
        "verified_time_s".to_string(),
        if base_verified {
            base_time.map(Value::from).unwrap_or(Value::Null)
        } else {
            Value::Null
        },
    );
    entry0.insert(
        "verdict".to_string(),
        baseline.get("verdict").cloned().unwrap_or(Value::Null),
    );
    entry0.insert("reason".to_string(), Value::from("baseline"));

    let mut entries: Vec<JsonMap<String, Value>> = vec![entry0];
    let mut runs: IndexMap<String, (JsonMap<String, Value>, Option<PathBuf>)> = IndexMap::new();
    runs.insert("c0".to_string(), (baseline.clone(), base_dir));
    let mut exhausted = false;

    if base_verified && base_time.is_some() {
        let mut ranked: Vec<(f64, f64, f64, f64, f64)> = Vec::new();
        for (vc_fraction, feed_fraction) in GRID {
            if let Some(estimate) = estimate_time(&baseline, vc_fraction, feed_fraction)? {
                ranked.push((
                    py_round(estimate, 6),
                    -vc_fraction,
                    -feed_fraction,
                    vc_fraction,
                    feed_fraction,
                ));
            }
        }
        ranked.sort_by(|a, b| {
            a.0.total_cmp(&b.0)
                .then_with(|| a.1.total_cmp(&b.1))
                .then_with(|| a.2.total_cmp(&b.2))
        });
        let take_count = planned_runs.saturating_sub(1);
        ranked.truncate(take_count);

        let mut longest = duration;
        let mut stopped = false;
        for (idx, (estimate, _, _, vc_fraction, feed_fraction)) in ranked.into_iter().enumerate() {
            let number = idx + 1;
            let selection = candidate_selection(vc_fraction, feed_fraction);
            let entry_id = format!("c{number}");
            let mut entry = JsonMap::new();
            entry.insert("id".to_string(), Value::from(entry_id.clone()));
            entry.insert("overrides".to_string(), Value::Object(selection.clone()));
            entry.insert("vc_fraction".to_string(), Value::from(vc_fraction));
            entry.insert("feed_fraction".to_string(), Value::from(feed_fraction));
            entry.insert("estimated_time_s".to_string(), Value::from(estimate));
            entry.insert("verified_time_s".to_string(), Value::Null);
            entries.push(entry);

            let best = entries
                .iter()
                .filter_map(|e| e.get("verified_time_s").and_then(Value::as_f64))
                .fold(f64::INFINITY, f64::min);

            if stopped {
                let last = entries.last_mut().unwrap();
                last.insert("verdict".to_string(), Value::from("not_verified"));
                last.insert("reason".to_string(), Value::from("no_real_gain_above"));
                continue;
            }
            if estimate >= best * (1.0 - MIN_GAIN) {
                let last = entries.last_mut().unwrap();
                last.insert("verdict".to_string(), Value::from("not_verified"));
                last.insert("reason".to_string(), Value::from("no_expected_gain"));
                continue;
            }
            if clock() - started + longest * 1.1 > budget {
                let prev_none_verified = entries[1..entries.len() - 1]
                    .iter()
                    .all(|e| e.get("verdict").and_then(Value::as_str) != Some("verified"));
                exhausted = exhausted || prev_none_verified;
                let last = entries.last_mut().unwrap();
                last.insert("verdict".to_string(), Value::from("not_verified"));
                last.insert("reason".to_string(), Value::from("time_budget"));
                continue;
            }
            let (result, directory, dur) =
                run_candidate(number, Some(&selection), &mut progress, clock)?;
            longest = longest.max(dur);
            let res_time = _time(&result);
            let is_verified = result.get("verdict").and_then(Value::as_str) == Some("verified")
                && res_time.is_some();
            let reason = if is_verified {
                "verified".to_string()
            } else {
                let mut codes: BTreeSet<String> = BTreeSet::new();
                if let Some(blockers) = result.get("blockers").and_then(Value::as_array) {
                    for b in blockers {
                        if let Some(code) = b
                            .as_object()
                            .and_then(|m| m.get("code"))
                            .and_then(Value::as_str)
                            .filter(|s| !s.is_empty())
                        {
                            codes.insert(code.to_string());
                        }
                    }
                }
                if codes.is_empty() {
                    "not_verified".to_string()
                } else {
                    codes.into_iter().collect::<Vec<_>>().join(",")
                }
            };
            let res_verdict = result.get("verdict").cloned().unwrap_or(Value::Null);
            runs.insert(entry_id, (result, directory));
            let last = entries.last_mut().unwrap();
            last.insert("verdict".to_string(), res_verdict);
            last.insert(
                "verified_time_s".to_string(),
                if is_verified {
                    res_time.map(Value::from).unwrap_or(Value::Null)
                } else {
                    Value::Null
                },
            );
            last.insert("reason".to_string(), Value::from(reason));
            // Candidates are ranked fastest first: when a verified one gives no real gain,
            // the slower-ranked candidates will not give one either.
            if is_verified {
                if let (Some(rt), Some(b0)) = (
                    res_time,
                    entries[0].get("verified_time_s").and_then(Value::as_f64),
                ) {
                    if rt > b0 * (1.0 - MIN_GAIN) {
                        stopped = true;
                    }
                }
            }
        }
    }

    let verified_entries: Vec<&JsonMap<String, Value>> = entries
        .iter()
        .filter(|e| e.get("verified_time_s").and_then(Value::as_f64).is_some())
        .collect();
    let chosen_id: String = if !verified_entries.is_empty() {
        let fastest = verified_entries
            .iter()
            .filter_map(|e| e.get("verified_time_s").and_then(Value::as_f64))
            .fold(f64::INFINITY, f64::min);
        let near: Vec<&JsonMap<String, Value>> = verified_entries
            .into_iter()
            .filter(|e| {
                e.get("verified_time_s").and_then(Value::as_f64).unwrap()
                    <= fastest * (1.0 + MIN_GAIN)
            })
            .collect();
        let mut chosen = near
            .into_iter()
            .min_by(|a, b| {
                let va = a.get("vc_fraction").and_then(Value::as_f64).unwrap_or(0.0);
                let vb = b.get("vc_fraction").and_then(Value::as_f64).unwrap_or(0.0);
                let ta = a
                    .get("verified_time_s")
                    .and_then(Value::as_f64)
                    .unwrap_or(0.0);
                let tb = b
                    .get("verified_time_s")
                    .and_then(Value::as_f64)
                    .unwrap_or(0.0);
                let ia = a.get("id").and_then(Value::as_str).unwrap_or("");
                let ib = b.get("id").and_then(Value::as_str).unwrap_or("");
                va.total_cmp(&vb)
                    .then_with(|| ta.total_cmp(&tb))
                    .then_with(|| ia.cmp(ib))
            })
            .unwrap();
        // The baseline stays selected unless a candidate is clearly faster.
        let c_id = chosen.get("id").and_then(Value::as_str).unwrap_or("c0");
        if c_id != "c0" {
            if let (Some(b0), Some(ct)) = (
                entries[0].get("verified_time_s").and_then(Value::as_f64),
                chosen.get("verified_time_s").and_then(Value::as_f64),
            ) {
                if ct > b0 * (1.0 - MIN_GAIN) {
                    chosen = &entries[0];
                }
            }
        }
        chosen
            .get("id")
            .and_then(Value::as_str)
            .unwrap_or("c0")
            .to_string()
    } else {
        entries[0]
            .get("id")
            .and_then(Value::as_str)
            .unwrap_or("c0")
            .to_string()
    };

    let (chosen_result, chosen_dir) = runs
        .get(&chosen_id)
        .ok_or_else(|| ScError::KeyError(chosen_id.clone()))?;
    let mut result = chosen_result.clone();
    if let Some(out_dir) = output_dir {
        _copy_files(&result, chosen_dir.as_deref(), Some(out_dir))?;
    }
    let baseline_time = entries[0].get("verified_time_s").and_then(Value::as_f64);
    let selected_time = if result.get("verdict").and_then(Value::as_str) == Some("verified") {
        _time(&result)
    } else {
        None
    };
    let saving_s = match (baseline_time, selected_time) {
        (Some(bt), Some(st)) => Some(bt - st),
        _ => None,
    };
    let mut opt_block = JsonMap::new();
    opt_block.insert("enabled".to_string(), Value::Bool(true));
    opt_block.insert(
        "objective".to_string(),
        Value::from("shortest_verified_cycle_time"),
    );
    opt_block.insert(
        "baseline_time_s".to_string(),
        baseline_time.map(Value::from).unwrap_or(Value::Null),
    );
    opt_block.insert(
        "selected_time_s".to_string(),
        selected_time.map(Value::from).unwrap_or(Value::Null),
    );
    opt_block.insert(
        "saving_s".to_string(),
        saving_s.map(Value::from).unwrap_or(Value::Null),
    );
    opt_block.insert("selected_candidate".to_string(), Value::from(chosen_id));
    opt_block.insert(
        "candidates".to_string(),
        Value::Array(entries.into_iter().map(Value::Object).collect()),
    );
    opt_block.insert("budget_s".to_string(), Value::from(budget));
    opt_block.insert(
        "elapsed_s".to_string(),
        Value::from(py_round(clock() - started, 3)),
    );
    result.insert("optimization".to_string(), Value::Object(opt_block));

    if exhausted {
        let warn = result_issue(
            "optimization_budget_exhausted",
            "warning",
            lookup_warning_message("optimization_budget_exhausted"),
            &[],
            None,
            None,
            None,
        );
        if !result.contains_key("warnings") || !result["warnings"].is_array() {
            result.insert("warnings".to_string(), Value::Array(Vec::new()));
        }
        if let Some(warnings) = result.get_mut("warnings").and_then(Value::as_array_mut) {
            warnings.push(Value::Object(warn));
        }
    }
    if let Some(scratch_dir) = scratch {
        let _ = fs::remove_dir_all(scratch_dir);
    }
    if let Some(cb) = progress {
        cb("done", 100.0);
    }
    Ok(result)
}

// py: lathe_cam/plan_optimizer.py::request_digest @ 3faeaca6a684
pub fn request_digest(request: &Value) -> String {
    let serialized = py_json_dumps(request, true, Some((",", ":")), false);
    py_sha256_hex(serialized.as_bytes())
}
