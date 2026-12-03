//! 1:1 Rust port of `backend/app/services/milling_fast_check.py` (408 lines, 11 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! The fast check of the machining review (d2o#2163): (a) the part check of every step, (b) the cutter below the
//! local top too, (c) the magazine and holder check, (d) the material left check behind two size gates. The garbage
//! collector pauses of the Python code have no part in Rust. ``time.monotonic()`` is ``Instant``.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;
use crate::milling_math_program::{idx, is_value_error, key};
use crate::milling_program_check::{self as mpc, CheckArgs, PartMesh, SurfaceCache};
use crate::milling_surface_extraction::CqShape;
use sc_py::py_format;
use sha2::{Digest, Sha256};
use std::collections::HashMap;
use sc_py::MonotonicTimer;

// The reason prefix of a step that the part check refuses (the same text as ``milling_program.PART_CHECK``).
pub const PART_CHECK: &str = "Part check:";
// The reason prefixes of the magazine check (``machining_review_builder.REFUSAL_REASONS`` gives the plain reasons).
pub const NO_HOLDER: &str = "Magazine check: no holder";
pub const NO_POCKET: &str = "Magazine check: no free pocket";
// The reason of a step that is in no risky class: the fast check checks it too.
pub const EVERY_STEP: &str = "every_step";

/// ``part()``: the part solid of the review.
pub type PartFn<'a> = &'a dyn Fn() -> ScResult<CqShape>;
/// ``mesh()``: the mesh of the build (``level_mesh``), when it has one.
pub type MeshFn<'a> = &'a dyn Fn() -> ScResult<PartMesh>;

fn ext_risky_reasons(operation: &Value) -> ScResult<Vec<String>> {
    crate::milling_program::risky_reasons(operation)
}
fn ext_job_conditions(holding: &Value, tools: &[Value]) -> ScResult<Vec<(Value, Value)>> {
    let found = crate::milling_holder_limit::job_conditions(if holding.is_null() { None } else { Some(holding) }, tools, false)?;
    Ok(found.into_iter().map(|(key, condition)| (Value::String(key), condition)).collect())
}
fn ext_holder_purchase(rows: &Value, shank: f64, interface: &str, condition: &Value) -> ScResult<Value> {
    let need = if condition.is_null() { None } else { Some(condition) };
    Ok(Value::Array(crate::milling_holder_limit::holder_purchase(as_list(rows), shank, interface, need)?))
}
fn ext_tool_key(cutter: &Value) -> ScResult<Value> {
    Ok(Value::String(crate::milling_holder_limit::tool_key(cutter)))
}
/// `milling_cutters`: the list as the caller gives it (an `OwnedCutters` keeps its context).
fn ext_face_check(record: &Value, plan: &Value, milling_cutters: Option<crate::milling_hole_methods::CutterList<'_>>) -> ScResult<Value> {
    crate::face_check::face_check(record, plan, milling_cutters, None)
}
fn ext_machining_geometry_for_node(geometry: &Value, node_id: Option<&str>, frame: bool) -> ScResult<Value> {
    crate::machining_source_analysis::machining_geometry_for_node(geometry, node_id, Some(frame))
}
/// ``solid.BoundingBox()`` (cadquery): (xmin, ymin, zmin), (xmax, ymax, zmax).
fn occt_bounding_box(solid: &CqShape) -> ScResult<([f64; 3], [f64; 3])> {
    let [xmin, ymin, zmin, xmax, ymax, zmax] = solid.bounding_box()?;
    Ok(([xmin, ymin, zmin], [xmax, ymax, zmax]))
}

fn seconds_since(started: MonotonicTimer) -> f64 {
    py_round(started.elapsed().as_secs_f64(), 3)
}
fn cut(s: String, n: usize) -> String {
    s.chars().take(n).collect()
}
/// ``str(error)`` of a caught exception.
fn error_text(error: &ScError) -> String {
    error.message().to_string()
}
fn with(base: &JsonMap<String, Value>, extra: Value) -> Value {
    let mut out = base.clone();
    if let Value::Object(m) = extra {
        for (k, v) in m {
            out.insert(k, v);
        }
    }
    Value::Object(out)
}
/// ``{row["assembly_id"]: row for row in (records or {}).get("tools") or []}`` (only a str key meets a str lookup).
fn tool_rows(records: Option<&Value>) -> ScResult<IndexMap<String, Value>> {
    let mut rows = IndexMap::new();
    if let Some(records) = records.filter(|r| truthy(r)) {
        for row in as_list(get(records, "tools")) {
            if let Value::String(id) = key(row, "assembly_id")? {
                rows.insert(id.clone(), row.clone());
            }
        }
    }
    Ok(rows)
}
/// The setups of one step's toolpaths by tool axis (rounded), each toolpath with the step id as its operation.
fn step_setups(item: &Value) -> ScResult<Vec<Value>> {
    let mut setups: Vec<(Vec<i64>, Value)> = vec![];
    for path in as_list(key(item, "toolpaths")?) {
        let axis_value = get(path, "tool_axis");
        let axis: Vec<i64> = if truthy(axis_value) {
            as_list(axis_value).iter().map(|v| py_round0(py_float(v)?)).collect::<ScResult<_>>()?
        } else {
            vec![0, 0, 1]
        };
        let mut entry = path.clone();
        entry["operation"] = key(item, "id")?.clone();
        match setups.iter_mut().find(|(k, _)| *k == axis) {
            Some((_, setup)) => setup["toolpaths"].as_array_mut().unwrap().push(entry),
            None => setups.push((axis.clone(), json!({"axis": axis, "toolpaths": [entry]}))),
        }
    }
    Ok(setups.into_iter().map(|(_, s)| s).collect())
}
/// The checks of ``check_program`` that failed (``stock_vs_step``, ``collisions``).
fn failed_checks(result: &Value) -> ScResult<Vec<Value>> {
    let mut failed = vec![];
    for name in ["stock_vs_step", "collisions"] {
        let check = key(result, name)?;
        if py_eq(get(check, "result"), &json!("fail")) {
            failed.push(check.clone());
        }
    }
    Ok(failed)
}

// py: backend/app/services/milling_fast_check.py::check_reasons @ 56d7c4c4f242
/// Why a step of the price program gets the part check: always (a). The risky class of the step, when it has one
/// (``milling_program.risky_reasons``), stays in the record for the staff; else ``every_step``.
pub fn check_reasons(operation: &Value) -> ScResult<Vec<String>> {
    let reasons = ext_risky_reasons(operation)?;
    Ok(if reasons.is_empty() { vec![EVERY_STEP.to_string()] } else { reasons })
}

// py: backend/app/services/milling_fast_check.py::part_check @ 71f5e72c7627
/// The part check of every ready step with moves (``check_program`` with no stock model, one step at a time, one mesh
/// and one surface for each tool axis). Only the moves whose tool goes below the local top of the part are checked
/// (``below_top_only``); the cutter too (b), the shank and the holder always. A step whose tool meets or cuts into the
/// part fails with the reason (``PART_CHECK``). None: no step to check.
///
/// Missing data never blocks (d2o#2060): a part whose solid cannot be read gets no check and no refusal (result
/// ``not_checked``).
pub fn part_check(plan: &Value, operations: &mut [Value], part: PartFn, records: Option<&Value>, mesh: Option<MeshFn>)
    -> ScResult<Option<Value>> {
    let steps: Vec<usize> = (0..operations.len())
        .filter(|&i| py_eq(get(&operations[i], "status"), &json!("ready")) && truthy(get(&operations[i], "toolpaths")))
        .collect();
    if steps.is_empty() {
        return Ok(None);
    }
    // The garbage collector pause of the Python code has no part in Rust.
    Ok(Some(_part_check(operations, &steps, part, records, mesh)?))
}

// py: backend/app/services/milling_fast_check.py::_part_check @ 817ebf31eb81
pub fn _part_check(operations: &mut [Value], steps: &[usize], part: PartFn, records: Option<&Value>, mesh: Option<MeshFn>)
    -> ScResult<Value> {
    let started = MonotonicTimer::now();
    let mut step_entries: Vec<Value> = vec![];
    for &i in steps {
        let item = &operations[i];
        let risks = get(item, "risks");
        let risks = if truthy(risks) { risks.clone() } else { json!([EVERY_STEP]) };
        step_entries.push(json!({"id": key(item, "id")?, "risks": risks}));
    }
    let mut refused: Vec<Value> = vec![];
    let mut summary = JsonMap::new();
    summary.insert("steps".into(), Value::Null);
    summary.insert("refused".into(), Value::Null);
    summary.insert("cutter".into(), json!(true));
    let not_checked = |summary: &mut JsonMap<String, Value>, step_entries: Vec<Value>, error: ScError| -> Value {
        summary.insert("steps".into(), Value::Array(step_entries));
        summary.insert("refused".into(), json!([]));
        if error.is_custom("MeshGate") {
            // Over the size gate of the review mesh: no check, the release check stays the lock.
            return with(summary, json!({"result": "not_checked", "reason": cut(error_text(&error), 300), "mesh_gate": true,
                                        "seconds": seconds_since(started)}));
        }
        with(summary, json!({"result": "not_checked",
                             "reason": cut(format!("We could not read the part solid: {}", error_text(&error)), 300),
                             "seconds": seconds_since(started)}))
    };
    let solid = match part() {
        Ok(s) => s,
        Err(error) => return Ok(not_checked(&mut summary, step_entries, error)),
    };
    let solid_seconds = seconds_since(started);
    summary.insert("solid_seconds".into(), json!(solid_seconds));
    // The mesh of the build (``level_mesh``) when it has one: the ball end mill paths were made on it.
    let mesh = match mesh {
        Some(m) => m(),
        None => mpc::part_mesh(&solid, mpc::MESH_MM, None),
    };
    let mesh = match mesh {
        Ok(m) => m,
        Err(error) => return Ok(not_checked(&mut summary, step_entries, error)),
    };
    summary.insert("mesh_seconds".into(), json!(py_round(started.elapsed().as_secs_f64() - solid_seconds, 3)));
    let rows = tool_rows(records)?;
    let mut surfaces = SurfaceCache::default();
    for &i in steps {
        let setups = step_setups(&operations[i])?;
        let id = key(&operations[i], "id")?.clone();
        let clock = MonotonicTimer::now();
        let mut args = CheckArgs::new(&rows, None);
        args.complete = false;
        args.mesh = Some(&mesh);
        args.surfaces = Some(&mut surfaces);
        args.below_top_only = true;
        args.cutter_below_top = true;
        let result = match mpc::check_program(&solid, &setups, args) {
            Ok(result) => {
                // ``timing[item["id"]]``: the last summary step of that id.
                if let Some(entry) = step_entries.iter_mut().rev().find(|e| py_eq(get(e, "id"), &id)) {
                    entry["seconds"] = json!(seconds_since(clock));
                }
                result
            }
            Err(error) => {
                // No check for this step: the release check stays (``logger.exception`` in Python).
                operations[i]["part_check"] = json!(cut(format!("not checked: {}", error_text(&error)), 200));
                continue;
            }
        };
        let failed = failed_checks(&result)?;
        if let Some(first) = failed.first() {
            let reason = cut(format!("{PART_CHECK} {}", py_str(key(first, "reason")?)), 300);
            operations[i]["status"] = json!("failed");
            operations[i]["reason"] = json!(reason);
            refused.push(id);
        } else {
            operations[i]["part_check"] = json!("pass");
        }
    }
    let result = if refused.is_empty() { "pass" } else { "fail" };
    summary.insert("steps".into(), Value::Array(step_entries));
    summary.insert("refused".into(), Value::Array(refused));
    Ok(with(&summary, json!({"result": result, "seconds": seconds_since(started)})))
}

/// Cached outcome of `StepChecker::check` for an identical `(step_id, toolpaths)` across `held_program` rounds.
#[derive(Clone)]
pub struct CachedStepCheck {
    pub fault: Option<String>,
    pub part_check: Option<Value>,
}

fn step_toolpaths_hash(entry_key: &str, toolpaths: &Value) -> [u8; 32] {
    let mut hasher = Sha256::new();
    hasher.update(entry_key.as_bytes());
    hasher.update(b"\0");
    if let Ok(bytes) = serde_json::to_vec(toolpaths) {
        hasher.update(&bytes);
    }
    let digest = hasher.finalize();
    let mut out = [0u8; 32];
    out.copy_from_slice(&digest);
    out
}

/// The part check of one step at a time (d2o#2171): the price program checks each step when it builds it, so a step
/// that its planned tool cannot cut without meeting the part tries the next tool (``milling_next_tool``) before it is
/// refused. The same check as ``part_check`` and the same summary.
pub struct StepChecker<'a> {
    pub part: PartFn<'a>,
    pub mesh_source: Option<MeshFn<'a>>,
    pub rows: IndexMap<String, Value>,
    pub surfaces: SurfaceCache,
    pub step_cache: HashMap<[u8; 32], CachedStepCheck>,
    pub entries: IndexMap<String, Value>,
    pub head: Option<JsonMap<String, Value>>,
    pub solid: Option<CqShape>,
    pub mesh: Option<PartMesh>,
    pub seconds: f64,
}

impl<'a> StepChecker<'a> {
    // py: backend/app/services/milling_fast_check.py::StepChecker.__init__ @ d817d20c45c0
    pub fn __init__(part: PartFn<'a>, records: Option<&Value>, mesh: Option<MeshFn<'a>>) -> ScResult<StepChecker<'a>> {
        Ok(StepChecker {
            part,
            mesh_source: mesh,
            rows: tool_rows(records)?,
            surfaces: SurfaceCache::default(),
            step_cache: HashMap::new(),
            entries: IndexMap::new(),
            head: None,
            solid: None,
            mesh: None,
            seconds: 0.0,
        })
    }

    // py: backend/app/services/milling_fast_check.py::StepChecker._load @ b6df38fd7c75
    pub fn _load(&mut self) -> ScResult<bool> {
        if let Some(head) = &self.head {
            return Ok(head.get("result").map_or(true, |r| r.is_null()));
        }
        let started = MonotonicTimer::now();
        let mut head = JsonMap::new();
        let loaded: ScResult<()> = (|| {
            let solid = (self.part)()?;
            self.solid = Some(solid);
            let solid_seconds = seconds_since(started);
            head.insert("solid_seconds".into(), json!(solid_seconds));
            self.mesh = Some(match self.mesh_source {
                Some(m) => m()?,
                None => mpc::part_mesh(self.solid.as_ref().unwrap(), mpc::MESH_MM, None)?,
            });
            head.insert("mesh_seconds".into(), json!(py_round(started.elapsed().as_secs_f64() - solid_seconds, 3)));
            Ok(())
        })();
        if let Err(error) = loaded {
            head = JsonMap::new();
            if error.is_custom("MeshGate") {
                head.insert("result".into(), json!("not_checked"));
                head.insert("reason".into(), json!(cut(error_text(&error), 300)));
                head.insert("mesh_gate".into(), json!(true));
            } else {
                head.insert("result".into(), json!("not_checked"));
                head.insert("reason".into(), json!(cut(format!("We could not read the part solid: {}", error_text(&error)), 300)));
            }
        }
        self.seconds += started.elapsed().as_secs_f64();
        let ok = head.get("result").map_or(true, |r| r.is_null());
        self.head = Some(head);
        Ok(ok)
    }

    // py: backend/app/services/milling_fast_check.py::StepChecker.check @ 46f047b452e2
    /// The reason of the first fault of the step's moves against the part, or None (no fault, or no check).
    pub fn check(&mut self, item: &mut Value, risks: Option<Vec<String>>) -> ScResult<Option<String>> {
        if !truthy(get(item, "toolpaths")) || !self._load()? {
            return Ok(None);
        }
        let id = key(item, "id")?.clone();
        let entry_key = py_str(&id);
        if !self.entries.contains_key(&entry_key) {
            let risks = match risks {
                Some(r) if !r.is_empty() => json!(r),
                _ => json!([EVERY_STEP]),
            };
            self.entries.insert(entry_key.clone(), json!({"id": id, "risks": risks}));
        }
        let cache_key = step_toolpaths_hash(&entry_key, get(item, "toolpaths"));
        if let Some(cached) = self.step_cache.get(&cache_key) {
            let entry = &mut self.entries[&entry_key];
            if !truthy(get(entry, "seconds")) {
                entry["seconds"] = json!(0.0);
            }
            if let Some(status) = &cached.part_check {
                item["part_check"] = status.clone();
            }
            return Ok(cached.fault.clone());
        }
        let setups = step_setups(item)?;
        let clock = MonotonicTimer::now();
        let result = {
            let mut args = CheckArgs::new(&self.rows, None);
            args.complete = false;
            args.mesh = self.mesh.as_ref();
            args.surfaces = Some(&mut self.surfaces);
            args.below_top_only = true;
            args.cutter_below_top = true;
            mpc::check_program(self.solid.as_ref().unwrap(), &setups, args)
        };
        // ``finally``: the time of the check, also after an error.
        let spent = clock.elapsed().as_secs_f64();
        self.seconds += spent;
        let entry = &mut self.entries[&entry_key];
        let before = match get(entry, "seconds") {
            v if truthy(v) => py_float(v)?,
            _ => 0.0,
        };
        entry["seconds"] = json!(py_round(before + spent, 3));
        let result = match result {
            Ok(r) => r,
            Err(error) => {
                // No check for this step: the release check stays (``logger.exception`` in Python).
                let status = json!(cut(format!("not checked: {}", error_text(&error)), 200));
                item["part_check"] = status.clone();
                self.step_cache.insert(cache_key, CachedStepCheck { fault: None, part_check: Some(status) });
                return Ok(None);
            }
        };
        let failed = failed_checks(&result)?;
        if let Some(first) = failed.first() {
            let fault = py_str(key(first, "reason")?);
            self.step_cache.insert(cache_key, CachedStepCheck { fault: Some(fault.clone()), part_check: None });
            return Ok(Some(fault));
        }
        item["part_check"] = json!("pass");
        self.step_cache.insert(cache_key, CachedStepCheck { fault: None, part_check: Some(json!("pass")) });
        Ok(None)
    }

    // py: backend/app/services/milling_fast_check.py::StepChecker.summary @ 98e632cdfaee
    /// The ``part_check`` summary of the program (as ``part_check``): the steps checked, the steps refused.
    pub fn summary(&self, operations: &[Value]) -> ScResult<Option<Value>> {
        let head = match &self.head {
            Some(h) => h,
            None => return Ok(None),
        };
        let ids: IndexSet<String> = operations.iter().map(|item| py_str(get(item, "id"))).collect();
        let mut refused: Vec<Value> = vec![];
        for item in operations {
            let reason = get(item, "reason");
            let reason = if truthy(reason) { py_str(reason) } else { String::new() };
            if py_eq(get(item, "status"), &json!("failed")) && reason.starts_with(PART_CHECK) {
                refused.push(key(item, "id")?.clone());
            }
        }
        let steps: Vec<Value> = self.entries.iter().filter(|(k, _)| ids.contains(*k)).map(|(_, e)| e.clone()).collect();
        let mut out = JsonMap::new();
        out.insert("steps".into(), Value::Array(steps));
        if py_eq(head.get("result").unwrap_or(&Value::Null), &json!("not_checked")) {
            out.insert("refused".into(), json!([]));
            out.insert("cutter".into(), json!(true));
            for (k, v) in head {
                out.insert(k.clone(), v.clone());
            }
            out.insert("seconds".into(), json!(py_round(self.seconds, 3)));
            return Ok(Some(Value::Object(out)));
        }
        let failed = !refused.is_empty();
        out.insert("refused".into(), Value::Array(refused));
        out.insert("cutter".into(), json!(true));
        for (k, v) in head {
            out.insert(k.clone(), v.clone());
        }
        out.insert("result".into(), json!(if failed { "fail" } else { "pass" }));
        out.insert("seconds".into(), json!(py_round(self.seconds, 3)));
        Ok(Some(Value::Object(out)))
    }
}

// The size gates of the material check (d), measured on 100 parts (d2o#2163, 2026-11-20): counts, not a clock limit.
pub const MAX_CUT_SEGMENTS: usize = 40_000;
pub const MAX_LEFT_WORK: f64 = 1.6e9;
pub const MATERIAL_CHECK: &str = "Material check:";

// py: backend/app/services/milling_fast_check.py::material_left @ ad4c1a3ab13d
/// The material left check of the release (``milling_program_check._left_material`` and ``_ball_left``) on the price
/// program (d): the cut footprints of every step against the faces that the program makes (face check rows).
///
/// The same conditions as the release: every step is ready, the program has toolpaths, the tools have their profiles
/// and the part solid is inside the stock box. Two size gates (``MAX_CUT_SEGMENTS``, ``MAX_LEFT_WORK``). A face with
/// material left refuses the step that the face check names for it (``MATERIAL_CHECK``). None: the check does not
/// apply.
pub fn material_left(body: &Value, node_id: Option<&str>, plan: &Value, operations: &mut [Value], part: PartFn, records: Option<&Value>,
                     stock_box: Option<&Value>, milling_cutters: Option<crate::milling_hole_methods::CutterList<'_>>, mesh: Option<MeshFn>) -> ScResult<Option<Value>> {
    if operations.is_empty() || operations.iter().any(|item| !py_eq(get(item, "status"), &json!("ready"))) {
        return Ok(None);
    }
    let mut order: Vec<(i64, usize)> = vec![];
    for (i, item) in operations.iter().enumerate() {
        let rank = get(item, "setup_rank");
        let rank = if truthy(rank) { py_int_of(rank)? } else { 99 };
        order.push((rank, i));
    }
    order.sort_by_key(|(rank, _)| *rank);
    let mut paths: Vec<(usize, Value)> = vec![];
    for (_, i) in &order {
        for path in as_list(get(&operations[*i], "toolpaths")) {
            paths.push((*i, path.clone()));
        }
    }
    if paths.is_empty() {
        return Ok(None);
    }
    // The garbage collector pause of the Python code has no part in Rust.
    Ok(Some(_material_left(body, node_id, plan, operations, &paths, part, records, stock_box, milling_cutters, mesh)?))
}

/// One setup of ``_material_left``: its frame, cuts and ball centres by radius.
struct LeftSetup {
    frame: mpc::Frame,
    cuts: Vec<mpc::Footprint>,
    balls: mpc::BallCentres,
}

// py: backend/app/services/milling_fast_check.py::_material_left @ 40de8f8ef08f
pub fn _material_left(body: &Value, node_id: Option<&str>, plan: &Value, operations: &mut [Value], paths: &[(usize, Value)], part: PartFn,
                      records: Option<&Value>, stock_box: Option<&Value>, milling_cutters: Option<crate::milling_hole_methods::CutterList<'_>>, mesh: Option<MeshFn>)
    -> ScResult<Value> {
    let started = MonotonicTimer::now();
    let unchecked = |reason: String, values: Value| -> Value {
        let mut out = JsonMap::new();
        out.insert("result".into(), json!("not_checked"));
        out.insert("reason".into(), json!(reason));
        if let Value::Object(m) = values {
            out.extend(m);
        }
        out.insert("seconds".into(), json!(seconds_since(started)));
        Value::Object(out)
    };
    let rows = tool_rows(records)?;
    let mut setups: Vec<(Vec<i64>, LeftSetup)> = vec![];
    let mut segments: usize = 0;
    let too_large = "The program is too large for the material check of the review; the release checks it.";
    for (item_index, path) in paths {
        let axis_value = get(path, "tool_axis");
        let axis: Vec<i64> = if truthy(axis_value) {
            as_list(axis_value).iter().map(|v| py_round0(py_float(v)?)).collect::<ScResult<_>>()?
        } else {
            vec![0, 0, 1]
        };
        if !setups.iter().any(|(k, _)| *k == axis) {
            let frame = mpc::setup_frame(&axis.iter().map(|v| *v as f64).collect::<Vec<_>>())?;
            setups.push((axis.clone(), LeftSetup { frame, cuts: vec![], balls: Default::default() }));
        }
        let setup = &mut setups.iter_mut().find(|(k, _)| *k == axis).unwrap().1;
        let tool = {
            let t = get(path, "tool");
            if truthy(t) { t.clone() } else { json!({}) }
        };
        let record_key = {
            let c = get(&tool, "catalog_id");
            if truthy(c) { py_str(c) } else { String::new() }
        };
        let profile = match mpc::tool_profile(&tool, rows.get(&record_key), None) {
            Ok((profile, _)) => profile,
            Err(error) if is_value_error(&error) => {
                return Ok(unchecked(cut(format!("{}: {}", py_str(key(&operations[*item_index], "id")?), error_text(&error)), 300), json!({})));
            }
            Err(error) => return Err(error),
        };
        let cutter_radii: Vec<f64> = profile.iter().filter(|p| p.4 == "cutter").map(|p| p.3).collect();
        if cutter_radii.is_empty() {
            return Err(ScError::value_error("max() arg is an empty sequence"));
        }
        let cutter = cutter_radii.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
        let cone = match profile.iter().find(|p| p.4 == "cutter" && p.2.min(p.3) >= cutter - mpc::EPS) {
            Some(p) => p.0,
            None => {
                if profile[0].2 < profile[0].3 - mpc::EPS { profile[0].1 } else { 0.0 }
            }
        };
        if py_eq(get(&tool, "tool_type"), &json!("tap")) {
            continue; // A tap makes no face (the release check clears no stock with it).
        }
        let ball = py_str(or(get(&tool, "tool_type"), &json!(""))) == "ball_endmill";
        if ball {
            let moves: Vec<Value> = as_list(get(path, "moves")).to_vec();
            let centres = crate::milling_ball_path::path_centres(&moves, &setup.frame, cutter, None)?;
            setup.balls.setdefault(py_round(cutter, 6), Vec::new).push(centres);
        }
        let sweeps = if ball { mpc::ball_sweeps(path, &setup.frame)? } else { mpc::sweeps(path, &setup.frame)? };
        for sweep in sweeps {
            if sweep.kind == "rapid" {
                continue;
            }
            let clear = sweep.h_clear.unwrap_or(sweep.h);
            segments += sweep.coords.len();
            setup.cuts.push((if ball { clear + cone } else { sweep.h }, cutter, sweep.coords));
            if segments > MAX_CUT_SEGMENTS {
                return Ok(unchecked(too_large.to_string(), json!({"segments": segments, "limit": MAX_CUT_SEGMENTS})));
            }
        }
    }
    let loaded: ScResult<(CqShape, PartMesh)> = (|| {
        let solid = part()?;
        let mesh = match mesh {
            Some(m) => m()?,
            None => mpc::part_mesh(&solid, mpc::MESH_MM, None)?,
        };
        Ok((solid, mesh))
    })();
    let (solid, (vertices, triangles, mesh_faces)) = match loaded {
        Ok(v) => v,
        // Over the size gate of the review mesh: the release check stays the lock.
        Err(error) if error.is_custom("MeshGate") => return Ok(unchecked(cut(error_text(&error), 300), json!({"mesh_gate": true}))),
        Err(error) => return Ok(unchecked(cut(format!("We could not read the part solid: {}", error_text(&error)), 300), json!({}))),
    };
    let (low, high) = occt_bounding_box(&solid)?;
    if let Some(stock_box) = stock_box.filter(|b| truthy(b)) {
        let b = |k: &str| -> ScResult<f64> { py_float(key(stock_box, k)?) };
        let inside = low[0] >= b("x_min")? - 0.1
            && high[0] <= b("x_max")? + 0.1
            && low[1] >= b("y_min")? - 0.1
            && high[1] <= b("y_max")? + 0.1
            && low[2] >= b("z_min")? - 0.1
            && high[2] <= b("z_max")? + 0.1;
        if !inside {
            return Ok(unchecked("The part solid is not inside the stock of the milling plan (another frame).".to_string(), json!({})));
        }
    }
    let geometry = {
        let g = get(body, "geometry_data");
        if truthy(g) { g.clone() } else { json!({}) }
    };
    let record = {
        let r = ext_machining_geometry_for_node(&geometry, node_id, true)?;
        if truthy(&r) { r } else { json!({}) }
    };
    let mut face_rows: Vec<Value> = {
        let rows = get(&ext_face_check(&record, plan, milling_cutters)?, "rows").clone();
        as_list(&rows).to_vec()
    };
    if py_eq(get(get(plan, "stock"), "stock_form"), &json!("round_bar")) {
        // After turning only the faces of a planned milling step are the program's faces (as the release check).
        face_rows.retain(|row| truthy(get(row, "operation_id")));
    }
    let centre = {
        let envelope = get(plan, "finished_envelope");
        let c = get(envelope, "center_mm");
        if truthy(c) { c.clone() } else { json!({}) }
    };
    let offset: Vec<f64> = ["x", "y", "z"]
        .iter()
        .map(|a| {
            let v = get(&centre, a);
            if truthy(v) { py_float(v) } else { Ok(0.0) }
        })
        .collect::<ScResult<_>>()?;
    let record_faces: Vec<Value> = as_list(get(&record, "faces")).to_vec();
    let matched = mpc::match_faces(&mesh_faces, &record_faces, &offset)?;
    let mut balls: mpc::BallCentres = Default::default();
    for (_, setup) in &setups {
        for (radius, groups) in &setup.balls.items {
            balls.setdefault(*radius, Vec::new).extend(groups.iter().cloned());
        }
    }
    // The sample points of the 3D surface faces count in the work too: the gate is (all sample points) × the cut
    // segments.
    let surface: IndexSet<String> = face_rows
        .iter()
        .filter(|row| py_eq(get(row, "by"), &json!("surface")) && py_eq(get(row, "status"), &json!("made")))
        .map(|row| py_str(get(row, "id")))
        .collect();
    let mut triangle_count: i64 = 0;
    for (index, face) in mesh_faces.iter().enumerate() {
        if matched.get(&index).map_or(false, |m| surface.contains(m)) {
            triangle_count += py_int_of(key(face, "end")?)? - py_int_of(key(face, "start")?)?;
        }
    }
    let ball_work: i64 = 4 * triangle_count * segments as i64;
    if ball_work as f64 > MAX_LEFT_WORK {
        return Ok(unchecked(too_large.to_string(), json!({"segments": segments, "work": ball_work, "limit": MAX_LEFT_WORK})));
    }
    let frames: Vec<mpc::Frame> = setups.iter().map(|(_, s)| s.frame).collect();
    let footprints: Vec<Vec<mpc::Footprint>> = setups.iter().map(|(_, s)| s.cuts.clone()).collect();
    let mut left = mpc::_left_material(&vertices, &triangles, &mesh_faces, &frames, &footprints, stock_box, &matched, Some(&face_rows),
                                       Some(&balls), Some(MAX_LEFT_WORK - ball_work as f64))?;
    if truthy(get(&left, "skipped")) {
        let work = {
            let w = get(&left, "work");
            if truthy(w) { py_int_of(w)? } else { 0 }
        } + ball_work;
        return Ok(unchecked(too_large.to_string(), json!({"segments": segments, "work": work, "limit": MAX_LEFT_WORK})));
    }
    mpc::_ball_left(Some(&mut left), &vertices, &triangles, &mesh_faces, &matched, Some(&face_rows), &balls)?;
    let points = {
        let p = get(&left, "points");
        if truthy(p) { py_int_of(p)? } else { 0 }
    };
    let mut summary = JsonMap::new();
    summary.insert("segments".into(), json!(segments));
    summary.insert("points".into(), get(&left, "points").clone());
    summary.insert("work".into(), json!(points * segments as i64));
    if truthy(get(&left, "unmatched")) {
        let reason = format!("{} faces of the part record have no face in the part solid.", py_str(key(&left, "unmatched")?));
        return Ok(unchecked(reason, Value::Object(summary)));
    }
    if !truthy(get(&left, "left_points")) {
        let mut out = JsonMap::new();
        out.insert("result".into(), json!("pass"));
        out.extend(summary);
        out.insert("seconds".into(), json!(seconds_since(started)));
        return Ok(Value::Object(out));
    }
    // The step that the face check names for the first face with material left; else the last step of the program.
    let mut by_face: IndexMap<String, Value> = IndexMap::new();
    for row in &face_rows {
        by_face.insert(py_str(key(row, "id")?), get(row, "operation_id").clone());
    }
    let mut ids: IndexMap<String, usize> = IndexMap::new();
    for (i, item) in operations.iter().enumerate() {
        ids.insert(py_str(key(item, "id")?), i);
    }
    let entries = as_list(key(&left, "left")?).to_vec();
    let face = idx(key(&left, "left")?, 0)?.clone();
    let mut step = operations.len() - 1;
    for entry in &entries {
        let named = py_str(by_face.get(&py_str(key(entry, "face")?)).unwrap_or(&Value::Null));
        if let Some(&i) = ids.get(&named) {
            step = i;
            break;
        }
    }
    let reason = format!(
        "{MATERIAL_CHECK} Material stays on face {} ({} points more than {} mm from a cut).",
        py_str(key(&face, "face")?),
        py_str(key(&face, "points")?),
        py_format("g", mpc::LEFT_MM)?
    );
    operations[step]["status"] = json!("failed");
    operations[step]["reason"] = json!(reason);
    let mut out = JsonMap::new();
    out.insert("result".into(), json!("fail"));
    out.insert("reason".into(), json!(reason));
    out.insert("step".into(), key(&operations[step], "id")?.clone());
    out.insert("left".into(), Value::Array(entries.into_iter().take(5).collect()));
    out.extend(summary);
    out.insert("seconds".into(), json!(seconds_since(started)));
    Ok(Value::Object(out))
}

// py: backend/app/services/milling_fast_check.py::_tool_name @ 7814cfab1d5b
pub fn _tool_name(cutter: &Value) -> String {
    let snapshot = {
        let s = get(cutter, "snapshot");
        if truthy(s) { s.clone() } else { json!({}) }
    };
    let name = or(or(or(get(&snapshot, "name"), get(cutter, "name")), get(cutter, "assembly_id")), &Value::Null);
    if truthy(name) { py_str(name) } else { "the tool".to_string() }
}

/// ``int(float(capacity)) if capacity not in (None, "") else None`` with ``except (TypeError, ValueError): None``.
fn pocket_count(capacity: &Value) -> ScResult<Option<i64>> {
    if capacity.is_null() || py_eq(capacity, &json!("")) {
        return Ok(None);
    }
    let number = match py_float(capacity) {
        Ok(n) => n,
        Err(e) if e.is_value_error() || matches!(e, ScError::TypeError(_)) => return Ok(None),
        Err(e) => return Err(e),
    };
    match sc_py::py_int(number) {
        Ok(n) => Ok(Some(n)),
        Err(e) if e.is_value_error() || matches!(e, ScError::TypeError(_)) => Ok(None),
        Err(e) => Err(e),
    }
}

// py: backend/app/services/milling_fast_check.py::magazine_check @ f5fe9bc73745
/// The magazine and holder check of the plan's tools (c), on the price program of the review.
///
/// * holder: the job build rule gives each tool a holder; a tool that gets none buys an ER collet chuck and a collet
///   (``holder_purchase``, d2o#2119). A tool for which no holder that we have or can buy exists refuses its steps
///   (``NO_HOLDER``).
/// * pockets: a part with more tools than the pockets of the mill (``capacity``) refuses the steps of the tools after
///   the last pocket (``NO_POCKET``).
///
/// Changes the refused steps of ``program`` in place (status "failed", the reason) and its status. Missing data never
/// blocks. None: no ready step. ``cutter_context`` is ``cutters.context`` of the Python code (the list attribute).
pub fn magazine_check(program: Option<&mut Value>, cutters: &[Value], cutter_context: Option<&Value>, capacity: &Value)
    -> ScResult<Option<Value>> {
    let started = MonotonicTimer::now();
    let mut empty = json!({});
    let program: &mut Value = match program {
        Some(p) => p,
        None => &mut empty,
    };
    let ready: Vec<usize> = as_list(get(program, "operations"))
        .iter()
        .enumerate()
        .filter(|(_, item)| py_eq(get(item, "status"), &json!("ready")))
        .map(|(i, _)| i)
        .collect();
    if ready.is_empty() {
        return Ok(None);
    }
    let mut order: IndexSet<String> = IndexSet::new();
    for &i in &ready {
        let item = &as_list(get(program, "operations"))[i];
        for assembly in as_list(get(item, "assemblies")) {
            order.insert(py_str(assembly));
        }
    }
    if order.is_empty() {
        return Ok(None);
    }
    let mut by_assembly: IndexMap<String, Value> = IndexMap::new();
    for cutter in cutters {
        if is_dict(cutter) && truthy(get(cutter, "assembly_id")) {
            by_assembly.insert(py_str(get(cutter, "assembly_id")), cutter.clone());
        }
    }
    let mut refused: IndexMap<String, String> = IndexMap::new();
    let mut summary = JsonMap::new();
    summary.insert("tools".into(), json!(order.len()));
    let pockets = pocket_count(capacity)?;
    if let Some(pockets) = pockets.filter(|p| *p != 0 && *p > 0) {
        summary.insert("capacity".into(), json!(pockets));
        if order.len() as i64 > pockets {
            for assembly in order.iter().skip(pockets as usize) {
                refused.insert(
                    assembly.clone(),
                    format!("{NO_POCKET}: the part needs {} tools and the mill has {pockets} pockets.", order.len()),
                );
            }
        }
    }
    let context = match cutter_context {
        Some(c) if truthy(c) => c.clone(),
        _ => json!({}),
    };
    let holding = if is_dict(&context) { get(&context, "holding").clone() } else { Value::Null };
    let rows = if is_dict(&context) {
        let r = get(&context, "holder_rows");
        if truthy(r) { r.clone() } else { json!([]) }
    } else {
        json!([])
    };
    if truthy(&holding) && truthy(&rows) {
        let tools: Vec<Value> = order.iter().filter_map(|a| by_assembly.get(a).cloned()).collect();
        let conditions = ext_job_conditions(&holding, &tools)?;
        summary.insert("conditions".into(), json!(conditions.len()));
        for (condition_key, condition) in &conditions {
            let shank = {
                let s = get(condition, "shank_mm");
                let s = if truthy(s) { s.clone() } else { json!(0) };
                match py_float(&s) {
                    Ok(v) => v,
                    Err(e) if e.is_value_error() || matches!(e, ScError::TypeError(_)) => 0.0,
                    Err(e) => return Err(e),
                }
            };
            if shank <= 0.0 {
                continue; // No recorded shank or no holder rule for the tool: the release decides (missing data).
            }
            let interface = {
                let i = get(condition, "interface");
                if truthy(i) { py_str(i) } else { "BT40".to_string() }
            };
            if truthy(&ext_holder_purchase(&rows, shank, &interface, condition)?) {
                continue; // We buy the holder parts (d2o#2119): the price carries them.
            }
            for (assembly, cutter) in &by_assembly {
                if order.contains(assembly) && py_eq(&ext_tool_key(cutter)?, condition_key) && !refused.contains_key(assembly) {
                    let reason = format!(
                        "{NO_HOLDER}: {}: {} No holder that we have or can buy takes its {} mm shank.",
                        _tool_name(cutter),
                        py_str(get(condition, "reason")),
                        py_format("g", shank)?
                    );
                    refused.insert(assembly.clone(), cut(reason, 300));
                }
            }
        }
    }
    let mut steps: Vec<String> = vec![];
    let operations = program.get_mut("operations").and_then(|o| o.as_array_mut());
    if let Some(operations) = operations {
        for &i in &ready {
            let item = &mut operations[i];
            let reason = as_list(get(item, "assemblies")).iter().map(py_str).find_map(|a| refused.get(&a).cloned());
            if let Some(reason) = reason {
                item["status"] = json!("failed");
                item["reason"] = json!(reason);
                steps.push(py_str(key(item, "id")?));
            }
        }
    }
    if !steps.is_empty() && py_eq(get(program, "status"), &json!("complete")) {
        program["status"] = json!("incomplete");
    }
    let mut out = summary;
    out.insert("result".into(), json!(if steps.is_empty() { "pass" } else { "fail" }));
    out.insert("refused".into(), json!(steps));
    out.insert("seconds".into(), json!(seconds_since(started)));
    Ok(Some(Value::Object(out)))
}
