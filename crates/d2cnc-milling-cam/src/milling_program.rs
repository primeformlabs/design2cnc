//! 1:1 Rust port of `backend/app/services/milling_program.py` (1251 lines, 28 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! w2 notes: the plan (`MachiningGeometryPlan`), its operations and the body are their dict values (`Value`), as the
//! generator of w3 (`milling_math_program::MathematicalProgram`) takes them. The part solid is
//! `milling_surface_extraction::CqShape`. The async functions (`ProgramInputs.load`, `.for_part`, `ensure_program_run`,
//! `supersede_other_runs`, `current_programs`, `load_milling_programs`, `run_program`, `sweep_program_runs`) stay Python.
//! `engine_identity` stays Python (it hashes the Python source files); its only caller, `ProgramInputs.for_part`, is async.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_math_program::{dist3, MathematicalProgram, PartMesh, PartMeshFn, ProgramState, StrSet};
use crate::milling_surface_extraction::CqShape;
use crate::shared::prelude::*;
use std::cell::RefCell;
use std::collections::{HashMap, HashSet};
use std::rc::Rc;

/// Deferred finalization closure run once after `milling_placement::held_program` converges
/// (runs `material_left` for reviews or `program_check` for releases only once instead of per round).
pub type RoundFinalizer = Box<dyn FnOnce(&mut Value) -> ScResult<()>>;

#[derive(Default)]
struct ProgramRoundCache {
    defer_final_checks: bool,
    part_shape: Option<CqShape>,
    part_mesh: Option<(bool, ScResult<PartMesh>)>,
    surfaces: crate::milling_program_check::SurfaceCache,
    step_cache: HashMap<[u8; 32], crate::milling_fast_check::CachedStepCheck>,
    pending_finalizer: Option<RoundFinalizer>,
}

thread_local! {
    static ROUND_CACHE: RefCell<Option<Rc<RefCell<ProgramRoundCache>>>> = RefCell::new(None);
}

/// Run `body` with a shared per-part cache across clamping-force rounds of `held_program`.
/// Reuses `part_shape`, `part_mesh`, `SurfaceCache`, and `StepChecker` per-step results,
/// and (when `defer_final_checks` is true) defers `material_left` / `program_check` to run
/// once on the converged program.
pub fn with_program_round_cache<T>(defer_final_checks: bool, body: impl FnOnce() -> T) -> T {
    struct Restore(Option<Rc<RefCell<ProgramRoundCache>>>);
    impl Drop for Restore {
        fn drop(&mut self) {
            let prev = self.0.take();
            ROUND_CACHE.with(|cell| *cell.borrow_mut() = prev);
        }
    }
    let cache = Rc::new(RefCell::new(ProgramRoundCache {
        defer_final_checks,
        ..Default::default()
    }));
    let prev = ROUND_CACHE.with(|cell| std::mem::replace(&mut *cell.borrow_mut(), Some(cache)));
    let _restore = Restore(prev);
    body()
}

pub fn take_pending_finalizer() -> Option<RoundFinalizer> {
    ROUND_CACHE.with(|cell| {
        cell.borrow()
            .as_ref()
            .and_then(|rc| rc.borrow_mut().pending_finalizer.take())
    })
}

pub const PROGRAM_VERSION: &str = "milling-program-math-v25";
pub const MILLING_PROGRAM_RUNNING: &str =
    "We are making the milling plan of a part. Place the order when it is finished.";
pub const ACTIVE: [&str; 2] = ["queued", "running"];
pub const QUEUED_RESEND_AFTER_MINUTES: i64 = 2;
pub const RUNNING_RESEND_AFTER_MINUTES: i64 = 6;
pub const DRILL_TYPES: [&str; 3] = ["drill", "spot_drill", "reamer"];
pub const END_MILL_TYPES: [&str; 4] = ["end_mill", "flat_endmill", "roughing_endmill", "finish_endmill"];
pub const FED_TYPES: [&str; 14] = [
    "drill", "spot_drill", "reamer", "end_mill", "flat_endmill", "roughing_endmill", "finish_endmill", "chamfer",
    "ball_endmill", "bull_nose", "corner_round", "indexable_end_mill", "face_mill", "high_feed_mill",
];
pub const CUTTER_CATEGORIES: [(&str, &str); 7] = [
    ("drill", "drill_bit"),
    ("spot_drill", "drill_bit"),
    ("reamer", "drill_bit"),
    ("chamfer", "chamfer_mill"),
    ("ball_endmill", "ball_end_mill"),
    ("bull_nose", "corner_radius_end_mill"),
    ("corner_round", "corner_rounding_mill"),
];
pub const TOOL_KEYS: [&str; 4] = ["tool_material", "name", "flutes", "maximum_spindle_speed_rpm"];
pub const SIDE_STEP_TYPES: [&str; 5] =
    ["side_drill", "mill_cross_hole", "side_bore_rough", "side_bore_finish", "semi_cylindrical_groove"];
pub const HOLE_STEP_TYPES: [&str; 11] = [
    "drill", "bore", "ream", "ream_hole", "countersink", "threading", "side_drill", "mill_cross_hole", "side_bore_rough",
    "side_bore_finish", "semi_cylindrical_groove",
];
pub const PART_CHECK: &str = "Part check:";
pub const TIME_CHECK_RATIO: f64 = 5.0;
pub const RESEND_QUEUE_LIMIT: i64 = 8;

// ---- Calls into modules of other owners (placeholders until their stubs have signatures) ----

/// The result of `milling_cutting_data.resolve`.
pub struct ResolvedFeeds {
    pub vc_m_min: f64,
    pub tooth_mm: f64,
    pub teeth: Value,
    pub rpm: f64,
    pub feed_mm_min: f64,
}

fn machine_values(machine: Option<&Value>) -> Value {
    crate::milling_cutting_data::machine_values(machine).clone()
}
fn resolve(tool: &Value, cutting: Option<&Value>, operation: &str, machine: &Value) -> ScResult<Option<ResolvedFeeds>> {
    let args = crate::milling_cutting_data::ResolveArgs {
        operation,
        machine: if machine.is_null() { None } else { Some(machine) },
        ..Default::default()
    };
    let found = crate::milling_cutting_data::resolve(if tool.is_null() { None } else { Some(tool) }, cutting, args)?;
    Ok(found.map(|feeds| ResolvedFeeds {
        vc_m_min: feeds.vc_m_min,
        tooth_mm: feeds.tooth_mm,
        teeth: json!(feeds.teeth),
        rpm: feeds.rpm,
        feed_mm_min: feeds.feed_mm_min,
    }))
}
fn selected_configuration(body: &Value, node_id: Option<&str>) -> ScResult<Value> {
    Ok(crate::hooks::selected_configuration(body, node_id))
}
/// The cutter list as the caller gives it: an `OwnedCutters` goes on with its context; a plain list has none.
fn build_machining_route_plan(body: &Value, node_id: Option<&str>, milling_cutters: crate::milling_hole_methods::CutterList<'_>) -> ScResult<Value> {
    let plain;
    let owned = match milling_cutters {
        crate::milling_hole_methods::CutterList::Owned(cutters) => cutters,
        crate::milling_hole_methods::CutterList::Plain(_) => {
            plain = milling_cutters.owned();
            &plain
        }
    };
    crate::machining_route_plan::build_machining_route_plan(body, node_id, Some(owned), None)
}
fn missing_tool_reason(tool: &Value) -> String {
    crate::milling_plan_match::missing_tool_reason(tool)
}
fn owned_tool(tool: &Value) -> bool {
    crate::milling_plan_match::owned_tool(tool)
}
fn received_items(cutters: &[Value]) -> IndexMap<String, IndexSet<String>> {
    crate::milling_plan_match::received_items(cutters)
}
fn refused_tools_reason(refusals: &[(Option<StrSet>, Option<String>, String)], scope_rows: &[Value]) -> String {
    crate::milling_plan_match::refused_tools_reason(refusals, scope_rows)
}
fn replacement_tools(planned: &[Value], scope_rows: &[Value], tried: &StrSet, received: &IndexMap<String, IndexSet<String>>) -> Vec<(Option<StrSet>, Option<String>)> {
    crate::milling_plan_match::replacement_tools(planned, scope_rows, Some(tried), Some(received))
        .into_iter()
        .map(|(ids, rule)| (Some(ids), Some(rule.to_string())))
        .collect()
}
fn scope_assemblies(planned: &[Value], scope_rows: &[Value]) -> (StrSet, Vec<Value>) {
    crate::milling_plan_match::scope_assemblies(planned, scope_rows)
}
fn tool_to_buy_reason(tool: &Value) -> ScResult<String> {
    crate::milling_plan_match::tool_to_buy_reason(tool, None)
}
fn machining_geometry_for_node(geometry: &Value, node_id: Option<&str>, frame: bool) -> ScResult<Value> {
    crate::machining_source_analysis::machining_geometry_for_node(geometry, node_id, Some(frame))
}
fn specific_cutting_force(group: &str) -> Option<f64> {
    crate::milling_roughing::specific_cutting_force(group)
}
/// The storage read of `machining_target.target_snapshot` (`get_private_artifact`): it stays Python.
pub type StorageRead = Rc<dyn Fn(&str) -> crate::machining_target::SnapshotRead>;

fn target_part_solid(body: &Value, node_id: Option<&str>, plan: &Value, read: &StorageRead) -> ScResult<CqShape> {
    let plan_obj = crate::machining_plan::MachiningGeometryPlan::from_dict(plan)?;
    let empty = json!({});
    let geometry = or(get(body, "geometry_data"), &empty);
    // Multi-part assembly fast path: read the tiny cached single-part STEP export
    // (`lathe-cam-inputs/{step_sha256}/{sha256(node)}.step`) instead of downloading and
    // parsing the entire multi-megabyte assembly STEP file on every child part.
    if crate::step_sorter_parts::is_multi_part(geometry) {
        if let Some(node) = node_id.filter(|n| !n.is_empty()) {
            let (_key, _expected, problem) = crate::machining_target::_registered_key(geometry);
            if problem.is_none() {
                if let Some(part_bytes) = crate::milling_surface_extraction::try_part_step_contents(geometry, node) {
                    if let Ok(shape) =
                        crate::machining_target::part_solid_from_isolated_step(&part_bytes, &plan_obj, body, node_id)
                    {
                        return Ok(shape);
                    }
                }
            }
        }
    }
    let node = node_id.map_or(Value::Null, |node| json!(node));
    let snapshot = crate::machining_target::target_snapshot(body, &node, &**read);
    crate::machining_target::part_solid(&snapshot, &plan_obj, body, node_id)
}
fn part_mesh(solid: &CqShape) -> ScResult<PartMesh> {
    crate::milling_program_check::part_mesh(solid, crate::milling_program_check::MESH_MM, None)
}
fn review_mesh(solid: &CqShape) -> ScResult<PartMesh> {
    crate::milling_program_check::review_mesh(solid, crate::milling_program_check::REVIEW_MESH_LIMIT)
}
fn check_reasons(operation: &Value) -> ScResult<Vec<String>> {
    crate::milling_fast_check::check_reasons(operation)
}
/// `checker.check(item, reasons)`: the fault text or None; it records `item["part_check"]`.
fn checker_check(checker: &RefCell<crate::milling_fast_check::StepChecker>, item: &mut Value, reasons: &Value) -> ScResult<Value> {
    let risks = if reasons.is_null() { None } else { Some(as_list(reasons).iter().map(py_str).collect()) };
    Ok(checker.borrow_mut().check(item, risks)?.map(Value::String).unwrap_or(Value::Null))
}
fn checker_summary(checker: &RefCell<crate::milling_fast_check::StepChecker>, operations: &[Value]) -> ScResult<Value> {
    Ok(checker.borrow().summary(operations)?.unwrap_or(Value::Null))
}
fn fast_part_check(
    plan: &Value,
    operations: &mut [Value],
    part: &dyn Fn() -> ScResult<CqShape>,
    records: &Value,
    mesh: &dyn Fn() -> ScResult<PartMesh>,
) -> ScResult<Value> {
    Ok(crate::milling_fast_check::part_check(plan, operations, part, Some(records), Some(mesh))?.unwrap_or(Value::Null))
}
fn material_left(
    body: &Value,
    node_id: Option<&str>,
    plan: &Value,
    operations: &mut [Value],
    part: &dyn Fn() -> ScResult<CqShape>,
    records: &Value,
    stock_box: Option<&Value>,
    milling_cutters: crate::milling_hole_methods::CutterList<'_>,
    mesh: &dyn Fn() -> ScResult<PartMesh>,
) -> ScResult<Value> {
    Ok(crate::milling_fast_check::material_left(
        body,
        node_id,
        plan,
        operations,
        part,
        Some(records),
        stock_box,
        Some(milling_cutters),
        Some(mesh),
    )?
    .unwrap_or(Value::Null))
}
fn max_program_tries() -> i64 {
    crate::milling_next_tool::MAX_PROGRAM_TRIES
}
fn alternatives(
    choice: &StrSet,
    reason: &str,
    records: &IndexMap<String, Value>,
    cutters_by_id: &IndexMap<String, Value>,
    largest: Option<f64>,
) -> ScResult<Vec<(StrSet, Value)>> {
    Ok(crate::milling_next_tool::alternatives(Some(choice), reason, records, cutters_by_id, largest))
}
fn plan_tool(record: &Value, cutter: Option<&Value>) -> ScResult<Value> {
    crate::milling_next_tool::plan_tool(record, cutter)
}
fn datum_inputs(plan: &Value, config: Option<&Value>) -> ScResult<Value> {
    Ok(crate::milling_datum_plan::datum_inputs(plan, config.unwrap_or(&NONE))?.unwrap_or(Value::Null))
}
fn setups_with_steps(setups: &Value, operations: &[Value]) -> ScResult<Vec<Value>> {
    let setups = if setups.is_null() { None } else { Some(as_list(setups)) };
    let found = crate::milling_setup_plan::setups_with_steps(setups, operations, true, &IndexSet::new());
    Ok(found.into_iter().cloned().collect())
}
fn selected_purchases(cutters: &[Value]) -> ScResult<Value> {
    Ok(Value::Array(crate::milling_catalogue::selected_purchases(cutters)))
}
fn face_check(record: &Value, plan: &Value, milling_cutters: crate::milling_hole_methods::CutterList<'_>) -> ScResult<Value> {
    crate::face_check::face_check(record, plan, Some(milling_cutters), None)
}
/// The keyword arguments of `milling_program_check.check_program` after the solid and the setups.
pub struct CheckProgramArgs {
    pub records: Value,
    pub stock_box: Option<Value>,
    pub round_stock: bool,
    pub turn_axis: Value,
    pub record_faces: Value,
    pub face_rows: Value,
    pub frame_offset: [f64; 3],
    pub complete: bool,
    pub mesh: Option<PartMesh>,
}
fn check_program(solid: &CqShape, setups: Vec<Value>, args: CheckProgramArgs) -> ScResult<Value> {
    let mut records: IndexMap<String, Value> = IndexMap::new();
    if let Some(map) = as_dict(&args.records) {
        for (key, value) in map {
            records.insert(key.clone(), value.clone());
        }
    }
    let mut check = crate::milling_program_check::CheckArgs::new(&records, args.stock_box.as_ref());
    check.round_stock = args.round_stock;
    check.turn_axis = args.turn_axis.as_str();
    check.record_faces = Some(as_list(&args.record_faces));
    check.face_rows = Some(as_list(&args.face_rows));
    check.frame_offset = args.frame_offset;
    check.complete = args.complete;
    check.mesh = args.mesh.as_ref();
    crate::milling_program_check::check_program(solid, &setups, check)
}
/// `[(line.node_id, line.config) for line in assembly_order.order_part_lines(geometry)]`: its chain reads the route
/// options and the request cache, so Python gives it (dropped.toml).
pub type OrderPartLines<'a> = &'a dyn Fn(&Value) -> ScResult<Vec<(Value, Value)>>;
fn relief_facts(geometry: &Value) -> Value {
    crate::hooks::relief_facts(geometry).unwrap_or(Value::Null)
}
fn shaped_ends_message(geometry: &Value, node_id: &str, config: &Value) -> ScResult<Option<String>> {
    Ok(crate::hooks::shaped_ends_message(Some(geometry), node_id, Some(config)))
}
/// `solid.BoundingBox()` (xmin, ymin, zmin, xmax, ymax, zmax).
fn _occt_bounding_box(solid: &CqShape) -> ScResult<[f64; 6]> {
    solid.bounding_box()
}
// ---- Python helpers ----

/// `float(value or 0)`.
fn fnum(value: &Value) -> ScResult<f64> {
    if truthy(value) {
        py_float(value)
    } else {
        Ok(0.0)
    }
}

/// Python `max(a, b)` and `min(a, b)` on floats.
fn py_max2(a: f64, b: f64) -> f64 {
    if b > a {
        b
    } else {
        a
    }
}
fn py_min2(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

/// `x or {}` / `x or []`.
fn or_obj(value: &Value) -> Value {
    if truthy(value) {
        value.clone()
    } else {
        json!({})
    }
}

/// `value or {}` for a read only: the value itself, or an empty dict (no copy).
fn or_empty(value: &Value) -> &Value {
    static EMPTY: std::sync::LazyLock<Value> = std::sync::LazyLock::new(|| json!({}));
    if truthy(value) {
        value
    } else {
        &EMPTY
    }
}
fn or_list(value: &Value) -> Vec<Value> {
    if truthy(value) {
        as_list(value).to_vec()
    } else {
        vec![]
    }
}

/// `d[key]` (KeyError when missing).
fn item<'a>(d: &'a Value, key: &str) -> ScResult<&'a Value> {
    as_dict(d).and_then(|m| m.get(key)).ok_or_else(|| ScError::key_error(format!("'{key}'")))
}

fn insert(target: &mut Value, key: &str, value: Value) {
    if let Some(map) = target.as_object_mut() {
        map.insert(key.into(), value);
    }
}

/// `str(error)[:n]`.
fn cut(text: &str, n: usize) -> String {
    text.chars().take(n).collect()
}

/// `value in values` with Python `==`.
fn contains(values: &[Value], value: &Value) -> bool {
    values.iter().any(|item| py_eq(item, value))
}

/// The parts of `MathematicalProgram.state()` and `.restore()` used here.
fn state_of(generator: &RefCell<MathematicalProgram>) -> ProgramState {
    generator.borrow().state()
}

// py: backend/app/services/milling_program.py::_digest @ 26a074c2027d
/// `default=str` of `json.dumps`: the values here are JSON values already.
pub fn _digest(value: &Value) -> String {
    sc_py::py_sha256_hex(py_json_dumps_canonical(value).as_bytes())
}

// py: backend/app/services/milling_program.py::_arc_length @ b850c763957a
pub fn _arc_length(start: &[f64], end: &[f64], center: &[f64], direction: &Value) -> ScResult<f64> {
    let (sx, sy) = (start[0] - center[0], start[1] - center[1]);
    let (ex, ey) = (end[0] - center[0], end[1] - center[1]);
    let radius = py_hypot(sx, sy);
    if radius <= 1e-9 {
        return Ok(dist3((start[0], start[1], start[2]), (end[0], end[1], end[2])));
    }
    let mut sweep = ey.atan2(ex) - sy.atan2(sx);
    let default = json!("ccw");
    if py_str(or(direction, &default)).to_lowercase() == "cw" {
        sweep = -sweep;
    }
    sweep = sc_py::py_mod_f64(sweep, 2.0 * std::f64::consts::PI)?;
    if sweep <= 1e-9 {
        sweep = 2.0 * std::f64::consts::PI;
    }
    Ok(py_hypot(radius * sweep, end[2] - start[2]))
}

/// The seconds of `toolpath_seconds`.
#[derive(Clone, Copy, Debug, Default)]
pub struct ToolpathSeconds {
    pub cutting_seconds: f64,
    pub finishing_cutting_seconds: f64,
    pub rapid_seconds: f64,
}

/// A list or tuple of numbers (`isinstance(value, (list, tuple))`), as floats.
fn floats(value: &Value) -> ScResult<Vec<f64>> {
    as_list(value).iter().map(py_float).collect()
}

// py: backend/app/services/milling_program.py::toolpath_seconds @ a0d6227edaad
pub fn toolpath_seconds(toolpath: &Value, rapid_mm_min: f64) -> ScResult<ToolpathSeconds> {
    let default_feed = {
        let value = fnum(get(toolpath, "feed_mm_min"))?;
        if value != 0.0 {
            Some(value)
        } else {
            None
        }
    };
    let metadata = or_empty(get(toolpath, "metadata"));
    let pass = get(&metadata, "pass");
    let pass_is_finish = (if truthy(pass) { py_str(pass) } else { String::new() }).to_lowercase() == "finish";
    let (mut cutting, mut finishing, mut rapid) = (0.0, 0.0, 0.0);
    let mut previous: Option<Vec<f64>> = None;
    for item in or_list(get(toolpath, "moves")) {
        let kind_value = get(&item, "type");
        let kind = (if truthy(kind_value) { py_str(kind_value) } else { "feed".to_string() }).to_lowercase();
        let position = get(&item, "position");
        let move_finishing = pass_is_finish || truthy(get(&item, "finishing"));
        if kind == "dwell" {
            let seconds = py_max2(fnum(get(&item, "dwell_seconds"))?, 0.0);
            cutting += seconds;
            if move_finishing {
                finishing += seconds;
            }
        }
        if !(is_list(position) && as_list(position).len() == 3) {
            continue;
        }
        let position = floats(position)?;
        if let Some(prev) = &previous {
            if kind != "dwell" {
                let p = (prev[0], prev[1], prev[2]);
                let q = (position[0], position[1], position[2]);
                if kind == "rapid" || kind == "retract" {
                    rapid += dist3(p, q) / rapid_mm_min * 60.0;
                } else {
                    let center = get(&item, "arc_center");
                    let distance = if kind == "arc" && is_list(center) && as_list(center).len() >= 2 {
                        _arc_length(prev, &position, &floats(center)?, get(&item, "arc_direction"))?
                    } else {
                        dist3(p, q)
                    };
                    let feed = {
                        let value = fnum(get(&item, "feed_mm_min"))?;
                        if value != 0.0 {
                            Some(value)
                        } else {
                            default_feed
                        }
                    };
                    let feed = match feed {
                        Some(feed) if feed != 0.0 => feed,
                        _ => return Err(ScError::value_error("A cutting move has no feed rate.")),
                    };
                    let seconds = distance / feed * 60.0;
                    cutting += seconds;
                    if move_finishing {
                        finishing += seconds;
                    }
                }
            }
        }
        previous = Some(position);
    }
    Ok(ToolpathSeconds { cutting_seconds: cutting, finishing_cutting_seconds: finishing, rapid_seconds: rapid })
}

// py: backend/app/services/milling_program.py::machine_time_values @ 1929388118dc
pub fn machine_time_values(profiles: &[Value]) -> ScResult<(Option<Value>, Option<String>)> {
    let profile = match profiles.iter().find(|item| get(item, "status") == &json!("ready")) {
        Some(profile) => profile,
        None => return Ok((None, Some("No milling machine has a ready tool profile.".into()))),
    };
    let values = or_empty(get(profile, "values"));
    let (rapid, change) = (get(&values, "rapid_rate_mm_min"), get(&values, "tool_change_seconds"));
    if !truthy(rapid) || change.is_null() {
        return Ok((
            None,
            Some(format!(
                "{} has no rapid speed or tool change time in Setup → Machines.",
                py_str(item(profile, "machine_code")?)
            )),
        ));
    }
    let mut out = JsonMap::new();
    out.insert("machine_id".into(), item(profile, "machine_id")?.clone());
    out.insert("machine_code".into(), item(profile, "machine_code")?.clone());
    for key in ["nc_dialect", "rigid_tapping"] {
        if truthy(get(&values, key)) {
            out.insert(key.into(), get(&values, key).clone());
        }
    }
    out.insert("rapid_rate_mm_min".into(), num_f(py_float(rapid)?));
    out.insert("tool_change_seconds".into(), num_f(py_float(change)?));
    out.insert("maximum_spindle_speed_rpm".into(), get(&values, "maximum_spindle_speed_rpm").clone());
    // The spindle power caps the cutting force of the holding check (d2o#2120).
    if truthy(get(&values, "spindle_power_kw")) {
        out.insert("spindle_power_kw".into(), get(&values, "spindle_power_kw").clone());
    }
    if truthy(get(&values, "max_cutting_feed_mm_min")) {
        out.insert("max_cutting_feed_mm_min".into(), get(&values, "max_cutting_feed_mm_min").clone());
    }
    Ok((Some(Value::Object(out)), None))
}

/// `provide(tool_type, diameter, material)` of `feeds_provider`.
pub type FeedsProvider = Box<dyn Fn(&str, f64, &Value) -> ScResult<Option<Value>>>;

// py: backend/app/services/milling_program.py::feeds_provider @ 889f6276419b
pub fn feeds_provider(
    cutting: Option<Value>,
    cutters: Vec<Value>,
    machine: Option<Value>,
    tools: Option<Vec<Value>>,
    wanted: Option<StrSet>,
) -> FeedsProvider {
    let values = machine_values(machine.as_ref());
    Box::new(move |tool_type: &str, diameter: f64, material: &Value| -> ScResult<Option<Value>> {
        if !FED_TYPES.contains(&tool_type) || diameter == 0.0 {
            return Ok(None);
        }
        let tool = match program_tool(tool_type, diameter, Some(&cutters), tools.as_deref(), wanted.as_ref())? {
            Some(tool) => tool,
            None => return Ok(None),
        };
        let operation = if DRILL_TYPES.contains(&tool_type) { "drill" } else { "mill" };
        let found = match resolve(&tool, cutting.as_ref(), operation, &values)? {
            Some(found) => found,
            None => return Ok(None),
        };
        Ok(Some(json!({
            "tool_type": tool_type, "material": material.clone(), "tool_diameter_mm": num_f(diameter),
            "source": "d2o_cutting_data", "surface_speed_m_min": num_f(py_round(found.vc_m_min, 3)),
            "fpt_mm": num_f(py_round(found.tooth_mm, 5)), "num_flutes": found.teeth,
            "rpm": num_f(py_round(found.rpm, 1)), "spindle_rpm": num_f(py_round(found.rpm, 1)),
            "feed_rate_mm_min": num_f(py_round(found.feed_mm_min, 1)),
        })))
    })
}

// py: backend/app/services/milling_program.py::program_tool @ 8cdcab1a0079
pub fn program_tool(
    tool_type: &str,
    diameter: f64,
    cutters: Option<&[Value]>,
    tools: Option<&[Value]>,
    wanted: Option<&StrSet>,
) -> ScResult<Option<Value>> {
    let same = |value: &Value| -> ScResult<bool> { Ok((fnum(value)? - diameter).abs() < 0.01) };
    let wanted = wanted.filter(|w| !w.is_empty());
    let mut rows: Vec<Value> = Vec::new();
    for row in tools.unwrap_or(&[]) {
        if get(row, "tool_type") == &json!(tool_type) && same(get(row, "diameter_mm"))? {
            rows.push(row.clone());
        }
    }
    let key = |row: &Value| {
        let id = get(row, "assembly_id");
        if truthy(id) {
            py_str(id)
        } else {
            String::new()
        }
    };
    rows.sort_by(|a, b| key(a).cmp(&key(b)));
    let row = rows
        .iter()
        .find(|row| wanted.is_some_and(|w| w.contains(&py_str(get(row, "assembly_id")))))
        .or(rows.first())
        .cloned();
    let category = CUTTER_CATEGORIES
        .iter()
        .find(|(kind, _)| *kind == tool_type)
        .map(|(_, category)| category.to_string())
        .unwrap_or_else(|| if END_MILL_TYPES.contains(&tool_type) { "end_mill".into() } else { tool_type.to_string() });
    let mut planning = Vec::new();
    for cutter in cutters.unwrap_or(&[]) {
        if same(get(cutter, "diameter_mm"))? {
            planning.push(cutter.clone());
        }
    }
    let cutter = match &row {
        Some(row) => planning
            .iter()
            .find(|cutter| truthy(get(cutter, "assembly_id")) && py_eq(get(cutter, "assembly_id"), get(row, "assembly_id")))
            .cloned(),
        None => {
            let kinds: Vec<&Value> = planning.iter().filter(|cutter| get(cutter, "category") == &json!(category)).collect();
            kinds
                .iter()
                .find(|cutter| wanted.is_some_and(|w| w.contains(&py_str(get(cutter, "assembly_id")))))
                .or(kinds.first())
                .map(|cutter| (*cutter).clone())
        }
    };
    if row.is_none() && cutter.is_none() {
        return Ok(if DRILL_TYPES.contains(&tool_type) {
            Some(json!({"category": "drill_bit", "diameter_mm": num_f(diameter)}))
        } else {
            None
        });
    }
    let mut record = JsonMap::new();
    if let Some(cutter) = &cutter {
        for key in TOOL_KEYS {
            if !get(cutter, key).is_null() {
                record.insert(key.into(), get(cutter, key).clone());
            }
        }
    }
    if let Some(row) = &row {
        for (key, value) in [("tool_material", get(row, "tool_material")), ("name", get(row, "name")), ("flutes", get(row, "num_flutes"))] {
            if !value.is_null() {
                record.insert(key.into(), value.clone());
            }
        }
    }
    if tool_type == "chamfer" && !truthy(record.get("flutes").unwrap_or(&Value::Null)) {
        // A chamfer mill with no recorded flutes cuts with two (#878).
        record.insert("flutes".into(), json!(2));
    }
    record.insert("category".into(), json!(tool_type));
    record.insert("diameter_mm".into(), num_f(diameter));
    if let Some(row) = &row {
        record.insert("assembly_id".into(), get(row, "assembly_id").clone());
    }
    Ok(Some(Value::Object(record)))
}

// py: backend/app/services/milling_program.py::program_mode_available @ 6b4b7f9a3228
pub fn program_mode_available() -> bool {
    true
}

// py: backend/app/services/milling_program.py::_kept_toolpath @ 3407aece6d97
pub fn _kept_toolpath(native: &Value, toolpath: &Value) -> Value {
    let metadata = or_empty(get(toolpath, "metadata"));
    let tool = or_empty(get(native, "tool"));
    let mut tool_out = JsonMap::new();
    for key in [
        "catalog_id", "tool_type", "diameter_mm", "corner_radius_mm", "flute_length_mm", "num_flutes", "stickout_mm",
        "label", "assembly",
    ] {
        tool_out.insert(key.into(), get(&tool, key).clone());
    }
    for key in [
        "category", "tool_material", "material", "holder_diameter_mm", "shank_diameter_mm", "shank_dia_mm",
        "neck_diameter_mm", "neck_dia_mm", "angle_deg", "tip_angle_deg", "point_angle_deg", "depth_ref",
        "max_step_over_pct", "tip_rad_mm", "tip_radius_mm", "tip_diameter_mm", "radius_mm", "center_cutting",
        "coolant_type", "reach_mm", "cutting_length_mm", "teeth", "single_tooth", "pitch_mm", "comp_mode",
    ] {
        if !get(&tool, key).is_null() {
            tool_out.insert(key.into(), get(&tool, key).clone());
        }
    }
    // Backfill top-level `holder_diameter_mm` from `tool.assembly.holder_diameter_mm` when absent.
    if !tool_out.contains_key("holder_diameter_mm") {
        let asm_hd = get(or_empty(get(&tool, "assembly")), "holder_diameter_mm");
        if !asm_hd.is_null() {
            tool_out.insert("holder_diameter_mm".into(), asm_hd.clone());
        }
    }
    // Normalize `neck_diameter_mm` <-> `neck_dia_mm` aliases so downstream reads either key cleanly.
    if !tool_out.contains_key("neck_diameter_mm") {
        if let Some(v) = tool_out.get("neck_dia_mm").cloned() {
            tool_out.insert("neck_diameter_mm".into(), v);
        }
    } else if !tool_out.contains_key("neck_dia_mm") {
        if let Some(v) = tool_out.get("neck_diameter_mm").cloned() {
            tool_out.insert("neck_dia_mm".into(), v);
        }
    }
    // Normalize `tip_rad_mm` from `tip_diameter_mm / 2` when only tip diameter is present.
    if !tool_out.contains_key("tip_rad_mm") {
        if let Some(td) = tool_out.get("tip_diameter_mm").and_then(Value::as_f64).filter(|&d| d > 0.0) {
            tool_out.insert("tip_rad_mm".into(), num_f(td * 0.5));
        }
    }
    let mut out = JsonMap::new();
    out.insert("operation".into(), get(native, "operation").clone());
    if truthy(get(native, "op_type")) {
        out.insert("op_type".into(), get(native, "op_type").clone());
    }
    out.insert("face_selector".into(), get(native, "face_selector").clone());
    out.insert("coordinate_system".into(), get(&metadata, "coordinate_system").clone());
    out.insert("tool_axis".into(), get(&metadata, "tool_axis").clone());
    // Preserve structured `metadata` (engagement ap_mm/ae_mm, pass, coolant, boundary, islands, open_sides) instead of stripping it.
    let mut meta_out = JsonMap::new();
    for key in [
        "coordinate_system", "tool_axis", "engine", "engagement", "pass", "coolant",
        "boundary", "islands", "open_sides", "z_top_point", "step_over_mm", "edge_break", "side_corners",
    ] {
        if !get(&metadata, key).is_null() {
            meta_out.insert(key.into(), get(&metadata, key).clone());
        }
    }
    if !meta_out.is_empty() {
        out.insert("metadata".into(), Value::Object(meta_out));
    }
    out.insert("tool".into(), Value::Object(tool_out));
    out.insert("spindle_rpm".into(), get(toolpath, "spindle_rpm").clone());
    out.insert("feed_mm_min".into(), get(toolpath, "feed_mm_min").clone());
    if truthy(get(toolpath, "pilot_hole_id")) {
        out.insert("pilot_hole_id".into(), get(toolpath, "pilot_hole_id").clone());
    }
    if !get(toolpath, "through").is_null() {
        out.insert("through".into(), get(toolpath, "through").clone());
    }
    if truthy(get(toolpath, "tapping")) {
        out.insert("tapping".into(), get(toolpath, "tapping").clone());
    }
    if truthy(get(toolpath, "thread_milling")) {
        out.insert("thread_milling".into(), get(toolpath, "thread_milling").clone());
    }
    let coolant = if !get(toolpath, "coolant").is_null() {
        get(toolpath, "coolant").clone()
    } else {
        get(&metadata, "coolant").clone()
    };
    out.insert("coolant".into(), coolant);
    out.insert("moves".into(), Value::Array(or_list(get(toolpath, "moves"))));
    // The engine's own statement about the material and the collisions of this path.
    out.insert("target_comparison".into(), get(&metadata, "operation_target_comparison").clone());
    out.insert("collision_check".into(), get(&metadata, "collision_check").clone());
    out.insert("toolpath_status".into(), get(native, "toolpath_status").clone());
    Value::Object(out)
}

// py: backend/app/services/milling_program.py::_with_faced_depth @ 30b782d3b348
pub fn _with_faced_depth(setups: &mut [Value], plan_operations: &[Value]) -> ScResult<()> {
    for setup in setups.iter_mut() {
        if !get(setup, "faced_mm").is_null() {
            continue;
        }
        let face = get(setup, "face").clone();
        let mut faced: Option<f64> = None;
        for operation in plan_operations {
            let params = or_empty(get(operation, "params"));
            if get(operation, "operation_type") == &json!("face_mill")
                && get(operation, "status") == &json!("ready")
                && py_eq(get(&params, "setup_rank"), get(setup, "rank"))
                && py_eq(get(&params, "face_selector"), &face)
            {
                let depth = fnum(get(&params, "depth"))?;
                faced = Some(match faced {
                    Some(best) if !(depth > best) => best,
                    _ => depth,
                });
            }
        }
        let faced = faced.unwrap_or(0.0);
        if faced > 0.0 {
            insert(setup, "faced_mm", num_f(py_round(faced, 3)));
        }
    }
    Ok(())
}

// py: backend/app/services/milling_program.py::_part_config @ 329b661af2e4
// py-suspect-ok: the call is selected_configuration
pub fn _part_config(body: &Value, node_id: Option<&str>) -> Option<Value> {
    // The release never fails on the config: no tolerance rule.
    selected_configuration(body, node_id).ok()
}

/// The keyword arguments of `build_program`.
pub struct BuildProgramArgs<'a> {
    pub tool_snapshot: &'a Value,
    /// The cutter list as the caller gives it (an `OwnedCutters` keeps its context for the route plan and the face check).
    pub milling_cutters: crate::milling_hole_methods::CutterList<'a>,
    pub machine: &'a Value,
    pub cutting: Option<&'a Value>,
    pub keep_toolpaths: bool,
    pub on_operation: Option<&'a dyn Fn() -> ScResult<()>>,
    /// `{operation id: [tool]}`.
    pub plan_tools: Option<&'a Value>,
    pub part_check: bool,
    pub not_needed: &'a HashSet<String>,
    pub plan: Option<Value>,
    pub replace_tools: bool,
    /// `{operation id: [tool]}`.
    pub holder_tools: Option<&'a Value>,
    /// `{setup rank: N}`.
    pub force_limits: Option<&'a IndexMap<i64, f64>>,
    /// The storage read of the part's registered STEP file (`target_snapshot`; Python gives it).
    pub read: StorageRead,
    /// The two file reads of `milling_surface_extraction.registered_part_shape` (Python gives them). None keeps the
    /// reads that the caller set (`with_step_reads`).
    pub step_reads: Option<crate::milling_surface_extraction::StepReads>,
}

/// One attempt of the tools of a step: (the assembly ids or None, the rule, the change of a next tool).
type Attempt = (Option<StrSet>, Option<String>, Value);

/// The end of the try block of one step.
enum StepEnd {
    /// The step appended its failed record (the Python `continue`).
    Skipped,
    /// The step is built.
    Built {
        native_operations: Vec<Value>,
        replaced: Option<String>,
        swap: Value,
        check_fault: Value,
        inline: Value,
        risks: Vec<String>,
        cutting_s: f64,
        rapid_s: f64,
        untooled_s: f64,
        tools: Vec<Value>,
        kept: Vec<Value>,
        used: IndexMap<(String, bool), Value>,
    },
}

fn str_set(value: &Value) -> StrSet {
    as_list(value).iter().map(py_str).collect()
}

// py: backend/app/services/milling_program.py::build_program @ e42d40037eaa
pub fn build_program(body: &Value, node_id: Option<&str>, mut args: BuildProgramArgs) -> ScResult<Value> {
    if let Some(reads) = args.step_reads.take() {
        return crate::milling_surface_extraction::with_step_reads(Some(reads), move || build_program(body, node_id, args));
    }
    let BuildProgramArgs {
        tool_snapshot,
        milling_cutters,
        machine,
        cutting,
        keep_toolpaths,
        on_operation,
        plan_tools,
        part_check,
        not_needed,
        plan,
        replace_tools,
        holder_tools,
        force_limits,
        read,
        step_reads: _,
    } = args;
    let cutter_list = milling_cutters;
    let milling_cutters: &[Value] = cutter_list.items();
    // The specific cutting force of the part's CNC group: the force of each step for the holding check (d2o#2120).
    let kc = match cutting {
        Some(cutting) if is_dict(cutting) => {
            let group = get(cutting, "_group");
            specific_cutting_force(&if truthy(group) { py_str(group) } else { String::new() })
        }
        _ => None,
    };
    let limits: IndexMap<i64, f64> =
        force_limits.map(|l| l.iter().filter(|(_, v)| **v != 0.0).map(|(k, v)| (*k, *v)).collect()).unwrap_or_default();

    let started = sc_py::MonotonicTimer::now();
    let mut plan = match plan {
        Some(plan) => plan,
        None => build_machining_route_plan(body, node_id, cutter_list)?,
    };
    if get(&plan, "status") != &json!("ready") {
        return Ok(json!({"version": PROGRAM_VERSION, "status": "unavailable", "reason": get(&plan, "message").clone()}));
    }
    let plan_ops = |plan: &Value| as_list(get(plan, "operations")).to_vec();
    if get(get(&plan, "stock"), "stock_form") == &json!("round_bar")
        && !plan_ops(&plan).iter().any(|operation| py_str(get(operation, "operation_type")).starts_with("turn_"))
    {
        return Ok(json!({"version": PROGRAM_VERSION, "status": "unavailable",
                         "reason": "A turned part has its turning plan, not a milling plan."}));
    }
    let skipped: Vec<Value> = plan_ops(&plan)
        .iter()
        .filter(|operation| not_needed.contains(&py_str(get(operation, "id"))))
        .map(|operation| {
            json!({"id": get(operation, "id").clone(), "label": get(operation, "label").clone(),
                   "setup_rank": get(or_empty(get(operation, "params")), "setup_rank").clone()})
        })
        .collect();
    if !skipped.is_empty() {
        // The plan as the release cuts it: the datum plan and the program check get no "Not needed" step.
        let kept: Vec<Value> =
            plan_ops(&plan).into_iter().filter(|operation| !not_needed.contains(&py_str(get(operation, "id")))).collect();
        insert(&mut plan, "operations", Value::Array(kept));
    }
    let plan = Rc::new(plan);
    let geometry = or_empty(get(body, "geometry_data"));
    let part_record = machining_geometry_for_node(geometry, node_id, true)?;
    let part_record = if truthy(&part_record) { part_record } else { json!({}) };
    let null = Value::Null;
    let generator = RefCell::new(MathematicalProgram::__init__(
        &plan,
        part_record,
        tool_snapshot,
        milling_cutters,
        machine,
        cutting.unwrap_or(&null),
    )?);
    let stock_box = if keep_toolpaths || part_check { Some(generator.borrow().stock_box()) } else { None };
    let rapid = py_float(item(machine, "rapid_rate_mm_min")?)?;
    let mut operations: Vec<Value> = Vec::new();
    let mut previous_tool: Option<Value> = None;
    let mut changes: i64 = 0;
    let snapshot = or_empty(tool_snapshot);
    let scope_rows = or_list(get(&snapshot, "tools"));
    let mut cutter_of: IndexMap<String, String> = IndexMap::new();
    for row in &scope_rows {
        if truthy(get(row, "assembly_id")) && truthy(get(row, "cutter_tool_item_id")) {
            cutter_of.insert(py_str(&row["assembly_id"]), py_str(&row["cutter_tool_item_id"]));
        }
    }
    // The owned items of each market row: a tool to buy of the frozen plan that the order bought and received (d2o#2128).
    let received = if replace_tools { received_items(milling_cutters) } else { IndexMap::new() };
    // The price program (d2o#2129): a step whose planned tools are all catalogue tools to buy is cut with the record of
    // that catalogue tool, as the release cuts it with the received tool (``same_row``, d2o#2128).
    let mut bought_steps: IndexMap<String, Value> = IndexMap::new();

    let round_cache = ROUND_CACHE.with(|cell| cell.borrow().clone());
    let defer_final_checks = round_cache.as_ref().is_some_and(|rc| rc.borrow().defer_final_checks);
    let part_shape: Rc<RefCell<Option<CqShape>>> = Rc::new(RefCell::new(
        round_cache.as_ref().and_then(|rc| rc.borrow().part_shape.clone()),
    ));
    let level_part: Rc<dyn Fn() -> ScResult<CqShape>> = {
        let (cache, rc_shared, body, node, plan, read) = (
            part_shape.clone(),
            round_cache.clone(),
            body.clone(),
            node_id.map(String::from),
            plan.clone(),
            read.clone(),
        );
        Rc::new(move || {
            // The part solid in the SubCAD frame, the target of level roughing; read once.
            if cache.borrow().is_none() {
                let solid = target_part_solid(&body, node.as_deref(), &plan, &read)?;
                if let Some(shared) = &rc_shared {
                    shared.borrow_mut().part_shape = Some(solid.clone());
                }
                *cache.borrow_mut() = Some(solid);
            }
            Ok(cache.borrow().clone().unwrap())
        })
    };
    // The review (the price program: ``part_check`` and no kept toolpaths) meshes the part behind the size gate
    // (``milling_program_check.review_mesh``, d2o#2163 hotfix). The release always meshes the part.
    let mesh_gate = part_check && !keep_toolpaths;
    let initial_mesh = round_cache.as_ref().and_then(|rc| {
        let guard = rc.borrow();
        guard
            .part_mesh
            .as_ref()
            .filter(|(g, _)| *g == mesh_gate)
            .map(|(_, m)| m.clone())
    });
    let part_meshes: Rc<RefCell<Option<ScResult<PartMesh>>>> = Rc::new(RefCell::new(initial_mesh));
    let level_mesh: PartMeshFn = {
        let (cache, rc_shared, level_part) = (part_meshes.clone(), round_cache.clone(), level_part.clone());
        Rc::new(move || {
            if cache.borrow().is_none() {
                let made = level_part().and_then(|solid| if mesh_gate { review_mesh(&solid) } else { part_mesh(&solid) });
                if let Some(shared) = &rc_shared {
                    shared.borrow_mut().part_mesh = Some((mesh_gate, made.clone()));
                }
                *cache.borrow_mut() = Some(made);
            }
            cache.borrow().clone().unwrap()
        })
    };
    generator.borrow_mut().part_mesh = Some(level_mesh.clone());
    // The price program of the review checks each step against the part when it builds it, so a refused step tries the
    // next tool (d2o#2171, ``milling_next_tool``). A frozen plan of the release keeps its own order of next tools.
    let checker = if part_check && !replace_tools {
        let mut sc = crate::milling_fast_check::StepChecker::__init__(&*level_part, Some(tool_snapshot), Some(&*level_mesh))?;
        if let Some(shared) = &round_cache {
            let mut guard = shared.borrow_mut();
            std::mem::swap(&mut sc.surfaces, &mut guard.surfaces);
            std::mem::swap(&mut sc.step_cache, &mut guard.step_cache);
        }
        Some(RefCell::new(sc))
    } else {
        None
    };
    let mut cutters_by_id: IndexMap<String, Value> = IndexMap::new();
    for cutter in milling_cutters {
        if is_dict(cutter) && truthy(get(cutter, "assembly_id")) {
            cutters_by_id.insert(py_str(&cutter["assembly_id"]), cutter.clone());
        }
    }
    let max_tries = max_program_tries();
    let mut program_tries: i64 = 0;
    for operation in plan_ops(&plan) {
        let operation_type = py_str(get(&operation, "operation_type"));
        if operation_type == "final_step_geometry" || operation_type.starts_with("turn_") {
            continue;
        }
        if let Some(on_operation) = on_operation {
            on_operation()?;
        }
        let params = or_empty(get(&operation, "params"));
        let mut record = JsonMap::new();
        record.insert("id".into(), get(&operation, "id").clone());
        record.insert("label".into(), get(&operation, "label").clone());
        if truthy(get(&operation, "operation_type")) {
            record.insert("operation_type".into(), get(&operation, "operation_type").clone());
        }
        record.insert("setup_rank".into(), get(&params, "setup_rank").clone());
        if is_dict(get(&operation, "params")) {
            record.insert("params".into(), get(&operation, "params").clone());
        }
        if get(&operation, "status") != &json!("ready") {
            let mut failed = record.clone();
            failed.insert("status".into(), json!("failed"));
            let description = get(&operation, "description");
            failed.insert(
                "reason".into(),
                if truthy(description) { description.clone() } else { json!("The operation is not planned.") },
            );
            operations.push(Value::Object(failed));
            continue;
        }
        generator.borrow_mut().excluded = StrSet::new();
        let op_id = py_str(get(&operation, "id"));
        let planned: Vec<Value> = plan_tools.map(|tools| or_list(get(tools, &op_id))).unwrap_or_default();
        // The plan names the cutter item of an owned tool: any scope assembly of that cutter may cut it.
        let (wanted, missing) = scope_assemblies(&planned, &scope_rows);
        if !replace_tools && !planned.is_empty() && missing.is_empty() && !planned.iter().any(owned_tool) {
            bought_steps.insert(op_id.clone(), planned[0].clone());
        }
        // The tools to try, in order: the planned tools, then (a frozen plan only) the next tools.
        let mut attempts: Vec<(Option<StrSet>, Option<String>)> =
            if !missing.is_empty() { vec![] } else { vec![(if wanted.is_empty() { None } else { Some(wanted.clone()) }, None)] };
        if replace_tools && !planned.is_empty() {
            attempts.extend(replacement_tools(&planned, &scope_rows, &wanted, &received));
        }
        let holder = holder_tools.map(|tools| or_list(get(tools, &op_id))).unwrap_or_default();
        if replace_tools && !holder.is_empty() {
            // The planned tool gets no owned holder in the job (d2o#2119): another tool of the plan that the holders
            // carry cuts the step when the generator accepts it, one at a time, before the planned tool.
            let mut first = Vec::new();
            for tool in &holder {
                let (ids, _) = scope_assemblies(std::slice::from_ref(tool), &scope_rows);
                if !ids.is_empty() {
                    first.push((Some(ids), Some("holder".to_string())));
                }
            }
            first.extend(attempts);
            attempts = first;
        }
        if attempts.is_empty() {
            // The plan's tool, or no program: the engine never picks another tool for a planned step. A frozen plan
            // with no owned tool for the step waits for the tool to buy (d2o#2118).
            let mut failed = record.clone();
            failed.insert("status".into(), json!("failed"));
            if replace_tools {
                failed.insert("reason".into(), json!(tool_to_buy_reason(&missing[0])?));
                failed.insert("buy_tool".into(), missing[0].clone());
                failed.insert("buy_tools".into(), Value::Array(missing.clone()));
            } else {
                failed.insert("reason".into(), json!(missing_tool_reason(&missing[0])));
            }
            operations.push(Value::Object(failed));
            generator.borrow_mut().assume_made(&operation)?;
            continue;
        }
        let rank = record.get("setup_rank").cloned().unwrap_or(Value::Null);
        let limited = is_int(&rank) && limits.contains_key(&rank.as_i64().unwrap_or(i64::MIN));
        let attempt: ScResult<StepEnd> = (|| {
            let mut native_operations: Option<Vec<Value>> = None;
            let mut replaced: Option<String> = None;
            let mut refusal: Option<ScError> = None;
            let mut refusals: Vec<(Option<StrSet>, Option<String>, String)> = Vec::new();
            // The next tools of a refused step (d2o#2171, ``milling_next_tool``): enabled for the price program
            // review, and also on cutter-fit failures during direct planning when `!replace_tools`.
            let retry = checker.is_some();
            let mut queue: Vec<Attempt> = attempts.iter().map(|(choice, rule)| (choice.clone(), rule.clone(), Value::Null)).collect();
            let mut expanded = false;
            let mut kept_fault: Option<(Vec<Value>, ProgramState, Value, Option<String>, Value)> = None;
            let mut swap = Value::Null;
            let mut check_fault = Value::Null;
            let mut inline = Value::Null;
            let expand = |choice: &Option<StrSet>, reason: &str| -> ScResult<Vec<Attempt>> {
                let largest = get(&params, "max_tool_diameter");
                let largest = if is_number_not_bool(largest) && py_float(largest)? > 0.0 { Some(py_float(largest)?) } else { None };
                let program = generator.borrow();
                let mut ref_set = choice.as_ref().unwrap_or(&wanted).clone();
                if ref_set.is_empty() && is_dict(get(&params, "tool")) && truthy(get(get(&params, "tool"), "assembly_id")) {
                    if let Ok(keys) = program.scope_keys(get(&params, "tool")) {
                        ref_set = keys;
                    }
                }
                Ok(alternatives(&ref_set, reason, &program.records, &cutters_by_id, largest)?
                    .into_iter()
                    .map(|(ids, change)| (Some(ids), Some("next_tool".to_string()), change))
                    .collect())
            };
            let mut last_choice: Option<StrSet> = None;
            let mut last_before: Option<ProgramState> = None;
            let mut index = 0;
            while index < queue.len() {
                let (choice, rule, change) = queue[index].clone();
                index += 1;
                if rule.as_deref() == Some("next_tool") {
                    if program_tries >= max_tries {
                        break;
                    }
                    program_tries += 1;
                }
                last_choice = choice.clone();
                // The stock state before the step: a lighter cut builds the step again from it (d2o#2120 follow-up),
                // and a next tool builds it again from it (d2o#2171).
                last_before = if limited || retry { Some(state_of(&generator)) } else { None };
                generator.borrow_mut().excluded = str_set(get(or_empty(&change), "excluded"));
                let built = generator.borrow_mut().generate(&operation, choice.as_ref());
                let built = match built {
                    Ok(built) => built,
                    Err(error) => {
                        let text = error.message().to_string();
                        refusals.push((choice.clone(), rule.clone(), text.clone()));
                        if refusal.is_none() {
                            refusal = Some(error);
                        }
                        let can_expand_fit = !replace_tools
                            && (text.contains("The cutter does not fit")
                                || text.contains("cannot enter the roughing region"));
                        if !expanded && (retry || can_expand_fit) {
                            expanded = true;
                            queue.extend(expand(&choice, &text)?);
                        }
                        continue;
                    }
                };
                if retry && !limited {
                    let toolpaths: Vec<Value> = built
                        .iter()
                        .filter(|native| truthy(get(or_empty(get(native, "toolpath")), "moves")))
                        .map(|native| _kept_toolpath(native, or_empty(get(native, "toolpath"))))
                        .collect();
                    let mut probe = json!({"id": get(&operation, "id").clone(), "toolpaths": toolpaths});
                    let reasons = Value::Array(check_reasons(&operation)?.into_iter().map(Value::String).collect());
                    let fault = checker_check(checker.as_ref().unwrap(), &mut probe, &reasons)?;
                    inline = get(&probe, "part_check").clone();
                    if truthy(&fault) {
                        if kept_fault.is_none() {
                            // The planned tool's paths and fault: the step keeps them when no next tool passes.
                            kept_fault = Some((built.clone(), state_of(&generator), fault.clone(), rule.clone(), change.clone()));
                        }
                        if !expanded {
                            expanded = true;
                            queue.extend(expand(&choice, &py_str(&fault))?);
                        }
                        if let Some(before) = &last_before {
                            generator.borrow_mut().restore(before);
                        }
                        continue;
                    }
                }
                native_operations = Some(built);
                replaced = rule;
                swap = change;
                break;
            }
            if native_operations.is_none() {
                if let Some((built, state, fault, rule, change)) = kept_fault.take() {
                    native_operations = Some(built);
                    check_fault = fault;
                    replaced = rule;
                    swap = change;
                    generator.borrow_mut().restore_owned(state);
                }
            }
            generator.borrow_mut().excluded = str_set(get(or_empty(&swap), "excluded"));
            let mut native_operations = match native_operations {
                Some(found) => found,
                None => {
                    if replace_tools && !planned.is_empty() {
                        // No owned tool passes the check (d2o#2128 follow-up): the reason names each owned or received
                        // tool that the generator refused, with its real reason.
                        let refused = refused_tools_reason(&refusals, &scope_rows);
                        let tried_received = refusals.iter().any(|(_, rule, _)| rule.as_deref() == Some("same_row"));
                        let mut failed = record.clone();
                        failed.insert("status".into(), json!("failed"));
                        if planned.iter().any(owned_tool) && missing.is_empty() || tried_received {
                            let text = match &refusal {
                                Some(error) => error.message().to_string(),
                                None => "None".to_string(),
                            };
                            failed.insert("reason".into(), json!(if refused.is_empty() { cut(&text, 300) } else { refused }));
                        } else {
                            // A catalogue tool of the plan that the order did not receive: it is bought.
                            let reason = tool_to_buy_reason(&planned[0])?;
                            failed.insert("reason".into(), json!(format!("{reason} {refused}").trim()));
                            failed.insert("buy_tool".into(), planned[0].clone());
                            failed.insert("buy_tools".into(), json!([planned[0].clone()]));
                        }
                        operations.push(Value::Object(failed));
                        generator.borrow_mut().assume_made(&operation)?;
                        return Ok(StepEnd::Skipped);
                    }
                    return Err(refusal
                        .take()
                        .unwrap_or_else(|| ScError::type_error("exceptions must derive from BaseException")));
                }
            };
            let risks = if part_check { check_reasons(&operation)? } else { vec![] };
            // A setup that no holding holds at its full force (d2o#2120): the step is cut lighter.
            let mut lighter: Option<Value> = None;
            if limited {
                let full_state = state_of(&generator);
                let before = last_before.take();
                let choice = last_choice.take();
                let build_lighter = |cut: &Value| -> ScResult<(Vec<Value>, ProgramState)> {
                    let mut g = generator.borrow_mut();
                    if let Some(before) = &before {
                        g.restore(before);
                    }
                    g.lighter = cut.clone();
                    let built = g.generate(&operation, choice.as_ref());
                    g.lighter = Value::Null;
                    Ok((built?, g.state()))
                };
                let program_seconds = |paths: &[Value]| -> ScResult<f64> {
                    let mut total = 0.0;
                    for native in paths {
                        let found = toolpath_seconds(or_empty(get(native, "toolpath")), rapid)?;
                        total += found.cutting_seconds + found.rapid_seconds;
                    }
                    Ok(total)
                };
                let limit = limits[&rank.as_i64().unwrap()];
                let (paths, found, token) = crate::milling_holding_force::lighter_paths(
                    &mut native_operations,
                    limit,
                    kc,
                    machine,
                    &build_lighter,
                    &program_seconds,
                )?;
                native_operations = paths;
                lighter = found;
                generator.borrow_mut().restore_owned(token.unwrap_or(full_state));
            }
            let force = crate::milling_holding_force::operation_force(&native_operations, kc, machine)?;
            if let Some(force) = force {
                let mut merged = as_dict(&force).cloned().unwrap_or_default();
                if let Some(lighter) = lighter.as_ref().and_then(as_dict) {
                    for (k, v) in lighter {
                        merged.insert(k.clone(), v.clone());
                    }
                }
                record.insert("force".into(), Value::Object(merged));
            }
            let (mut cutting_s, mut rapid_s, mut untooled_s) = (0.0, 0.0, 0.0);
            let (mut tools, mut kept): (Vec<Value>, Vec<Value>) = (Vec::new(), Vec::new());
            // The cutting seconds of each tool, split by roughing vs finishing (#1178, #2218).
            let mut used: IndexMap<(String, bool), Value> = IndexMap::new();
            for native in &native_operations {
                let toolpath = or_empty(get(native, "toolpath"));
                if truthy(get(&toolpath, "moves")) && !truthy(get(&toolpath, "spindle_rpm")) {
                    // No spindle speed: SubCAD found no cutting data and used its placeholder feed.
                    let tool = or_empty(get(native, "tool"));
                    let id = get(&tool, "catalog_id");
                    let name = if truthy(id) { py_str(id) } else { "the tool".to_string() };
                    return Err(ScError::value_error(format!("No cutting data for {name}.")));
                }
                let seconds = toolpath_seconds(&toolpath, rapid)?;
                if (keep_toolpaths || !risks.is_empty()) && truthy(get(&toolpath, "moves")) {
                    let mut path = _kept_toolpath(native, &toolpath);
                    let param_coolant = get(&params, "coolant");
                    if !param_coolant.is_null()
                        && matches!(get(&path, "coolant"), Value::Null | Value::Bool(true))
                    {
                        insert(&mut path, "coolant", param_coolant.clone());
                    }
                    if get(&path, "through").is_null() {
                        if let Value::Bool(through) = get(&params, "through") {
                            insert(&mut path, "through", json!(*through));
                        }
                    }
                    insert(&mut path, "cutting_seconds", num_f(py_round(seconds.cutting_seconds, 3)));
                    kept.push(path);
                }
                cutting_s += seconds.cutting_seconds;
                rapid_s += seconds.rapid_seconds;
                let tool = or_empty(get(native, "tool"));
                let tool_id = get(&tool, "catalog_id").clone();
                if truthy(&tool_id) {
                    let finishing_s =
                        py_min2(py_max2(seconds.finishing_cutting_seconds, 0.0), seconds.cutting_seconds);
                    let roughing_s = py_max2(seconds.cutting_seconds - finishing_s, 0.0);
                    let mut splits: Vec<(f64, bool)> =
                        [(roughing_s, false), (finishing_s, true)].into_iter().filter(|(part_s, _)| *part_s > 0.0).collect();
                    if splits.is_empty() {
                        splits.push((0.0, false));
                    }
                    let id = py_str(&tool_id);
                    for (part_s, is_finishing) in splits {
                        let entry = used.entry((id.clone(), is_finishing)).or_insert_with(|| {
                            let mut entry = JsonMap::new();
                            entry.insert("assembly_id".into(), json!(id));
                            entry.insert("tool_type".into(), get(&tool, "tool_type").clone());
                            entry.insert("diameter_mm".into(), get(&tool, "diameter_mm").clone());
                            entry.insert("cutting_seconds".into(), json!(0.0));
                            entry.insert("finishing".into(), json!(is_finishing));
                            if let Some(cutter) = cutter_of.get(&id) {
                                entry.insert("cutter_id".into(), json!(cutter));
                            }
                            Value::Object(entry)
                        });
                        let total = get(entry, "cutting_seconds").as_f64().unwrap_or(0.0) + part_s;
                        insert(entry, "cutting_seconds", num_f(total));
                    }
                } else {
                    untooled_s += seconds.cutting_seconds;
                }
                if truthy(&tool_id) {
                    if let Some(previous) = &previous_tool {
                        if !py_eq(&tool_id, previous) {
                            changes += 1;
                        }
                    }
                    previous_tool = Some(tool_id.clone());
                    if !contains(&tools, &tool_id) {
                        tools.push(tool_id.clone());
                    }
                }
            }
            Ok(StepEnd::Built {
                native_operations,
                replaced,
                swap,
                check_fault,
                inline,
                risks,
                cutting_s,
                rapid_s,
                untooled_s,
                tools,
                kept,
                used,
            })
        })();
        let (replaced, swap, check_fault, inline, risks, cutting_s, rapid_s, untooled_s, tools, kept, used) = match attempt {
            Ok(StepEnd::Skipped) => continue,
            Ok(StepEnd::Built { replaced, swap, check_fault, inline, risks, cutting_s, rapid_s, untooled_s, tools, kept, used, .. }) => {
                (replaced, swap, check_fault, inline, risks, cutting_s, rapid_s, untooled_s, tools, kept, used)
            }
            Err(error) => {
                let mut failed = record.clone();
                failed.insert("status".into(), json!("failed"));
                failed.insert("reason".into(), json!(cut(error.message(), 300)));
                operations.push(Value::Object(failed));
                // A facing step with no program still faces the stock: the next steps start from the faced top.
                generator.borrow_mut().assume_made(&operation)?;
                continue;
            }
        };
        if truthy(&inline) && !truthy(&check_fault) {
            record.insert("part_check".into(), inline.clone());
        }
        if truthy(&check_fault) {
            // No tool of the step passes the part check: the planned tool's fault refuses it (d2o#2163, d2o#2171).
            record.insert("status".into(), json!("failed"));
            record.insert("reason".into(), json!(cut(&format!("{PART_CHECK} {}", py_str(&check_fault)), 300)));
        } else if let Some(rule) = replaced.as_ref().filter(|r| !r.is_empty()) {
            // The tool that the job really uses: the setup sheet and the station package name it (d2o#2118).
            let mut replaced_tools = JsonMap::new();
            replaced_tools.insert("rule".into(), json!(rule));
            replaced_tools.insert("planned".into(), Value::Array(planned.iter().map(|t| json!(_tool_name(t))).collect()));
            replaced_tools.insert("used".into(), Value::Array(tools.clone()));
            if truthy(&swap) {
                let to = py_str(item(&swap, "to")?);
                let program = generator.borrow();
                let records = &program.records;
                let new = records.get(&to).cloned().filter(truthy).unwrap_or(json!({}));
                let old = if truthy(get(&swap, "from")) {
                    records.get(&py_str(&swap["from"])).cloned().filter(truthy).unwrap_or(json!({}))
                } else {
                    json!({})
                };
                let mut swapped = JsonMap::new();
                swapped.insert("from".into(), get(&swap, "from").clone());
                swapped.insert("from_cutter".into(), get(&old, "cutter_tool_item_id").clone());
                swapped.insert("to".into(), plan_tool(&new, cutters_by_id.get(&to))?);
                if truthy(get(&swap, "excluded")) {
                    swapped.insert("excluded".into(), Value::Array(as_list(&swap["excluded"]).to_vec()));
                }
                replaced_tools.insert("swap".into(), Value::Object(swapped));
                bought_steps.shift_remove(&op_id);
            }
            record.insert("replaced_tools".into(), Value::Object(replaced_tools));
        }
        let mut out = JsonMap::new();
        out.insert("status".into(), json!("ready"));
        for (k, v) in &record {
            out.insert(k.clone(), v.clone());
        }
        out.insert("cutting_seconds".into(), num_f(py_round(cutting_s, 3)));
        out.insert("rapid_seconds".into(), num_f(py_round(rapid_s, 3)));
        out.insert("assemblies".into(), Value::Array(tools));
        out.insert(
            "tools_used".into(),
            Value::Array(
                used.values()
                    .map(|entry| {
                        let mut entry = entry.clone();
                        let seconds = get(&entry, "cutting_seconds").as_f64().unwrap_or(0.0);
                        insert(&mut entry, "cutting_seconds", num_f(py_round(seconds, 3)));
                        entry
                    })
                    .collect(),
            ),
        );
        out.insert("untooled_cutting_seconds".into(), num_f(py_round(untooled_s, 3)));
        if !risks.is_empty() {
            out.insert("risks".into(), Value::Array(risks.iter().map(|r| json!(r)).collect()));
        }
        if keep_toolpaths || !risks.is_empty() {
            out.insert("toolpaths".into(), Value::Array(kept));
        }
        operations.push(Value::Object(out));
    }
    let (mut checked_steps, mut material) = (Value::Null, Value::Null);
    let mut deferred_material_left = false;
    if part_check {
        match &checker {
            None => {
                checked_steps = fast_part_check(&plan, &mut operations, &*level_part, tool_snapshot, &*level_mesh)?;
            }
            Some(checker) => {
                // The steps that the loop did not check (a setup with a force limit: after its lighter cut).
                for entry in operations.iter_mut() {
                    if get(entry, "status") == &json!("ready")
                        && truthy(get(entry, "toolpaths"))
                        && get(entry, "part_check").is_null()
                    {
                        let risks = get(entry, "risks").clone();
                        let fault = checker_check(checker, entry, &risks)?;
                        if truthy(&fault) {
                            insert(entry, "status", json!("failed"));
                            insert(entry, "reason", json!(cut(&format!("{PART_CHECK} {}", py_str(&fault)), 300)));
                        }
                    }
                }
                checked_steps = checker_summary(checker, &operations)?;
                if let Some(shared) = &round_cache {
                    let mut sc = checker.borrow_mut();
                    let mut guard = shared.borrow_mut();
                    std::mem::swap(&mut sc.surfaces, &mut guard.surfaces);
                    std::mem::swap(&mut sc.step_cache, &mut guard.step_cache);
                }
            }
        }
        // (d) only after (a)+(b): a gouge refuses its step first, and the material check needs every step ready.
        if defer_final_checks && !keep_toolpaths {
            deferred_material_left = true;
        } else {
            material = material_left(
                body,
                node_id,
                &plan,
                &mut operations,
                &*level_part,
                tool_snapshot,
                stock_box.as_ref(),
                cutter_list,
                &*level_mesh,
            )?;
            if !keep_toolpaths {
                for entry in operations.iter_mut() {
                    if truthy(get(entry, "risks")) {
                        entry.as_object_mut().map(|m| m.shift_remove("toolpaths"));
                    }
                }
            }
        }
    }
    for entry in operations.iter_mut() {
        let id = py_str(item(entry, "id")?);
        if let Some(tool) = bought_steps.get(&id) {
            if item(entry, "status")? != &json!("ready") {
                // The bought tool does not cut this step by the generator's check: it stays a tool to buy, with the reason.
                let reason = get(entry, "reason");
                let text = if truthy(reason) { py_str(reason).trim().to_string() } else { String::new() };
                let joined = format!("{} {}", tool_to_buy_reason(tool)?, text);
                insert(entry, "reason", json!(cut(joined.trim(), 600)));
            }
        }
    }
    let ready: Vec<Value> = operations.iter().filter(|entry| get(entry, "status") == &json!("ready")).cloned().collect();
    let all_ops_ready = !ready.is_empty() && ready.len() == operations.len();
    // The release checks the moves against the part and the stock (``milling_program_check``, #878 step 3).
    // Skip expensive full 3D program_check when operations already failed and part_check was not requested.
    let mut deferred_program_check = false;
    let checked = if keep_toolpaths {
        if !all_ops_ready && !part_check {
            Some(json!({
                "stock_vs_step": {"result": "not_checked", "reason": "The milling plan has failed operations."},
                "collisions": {"result": "not_checked", "reason": "The milling plan has failed operations."},
            }))
        } else if defer_final_checks {
            deferred_program_check = true;
            None
        } else {
            Some(program_check(
                body,
                node_id,
                &plan,
                &operations,
                &*level_part,
                tool_snapshot,
                stock_box.as_ref(),
                cutter_list,
                Some(&*level_mesh),
            )?)
        }
    } else {
        None
    };
    let mut cutting_total = 0.0;
    let mut rapid_total = 0.0;
    for entry in &ready {
        cutting_total += py_float(item(entry, "cutting_seconds")?)?;
    }
    for entry in &ready {
        rapid_total += py_float(item(entry, "rapid_seconds")?)?;
    }
    let change_seconds = changes as f64 * py_float(item(machine, "tool_change_seconds")?)?;
    // Only the setups with a cut (the price rule, ``setups_with_steps``).
    let setup_plan = or_obj(get(or_empty(get(&plan, "coverage")), "setup_plan"));
    let mut setups: Vec<Value> = setups_with_steps(get(&setup_plan, "setups"), &operations)?
        .iter()
        .map(|setup| {
            let mut out = JsonMap::new();
            for key in crate::milling_placement::SETUP_KEYS {
                if let Some(value) = as_dict(setup).and_then(|m| m.get(key)) {
                    out.insert(key.into(), value.clone());
                }
            }
            Value::Object(out)
        })
        .collect();
    _with_faced_depth(&mut setups, as_list(get(&plan, "operations")))?;
    let forces = crate::milling_holding_force::setup_forces(&operations)?;
    let mut used_ids: Vec<Value> = Vec::new();
    for entry in &ready {
        for key in as_list(get(entry, "assemblies")) {
            if !contains(&used_ids, key) {
                used_ids.push(key.clone());
            }
        }
    }
    let chosen: Vec<Value> =
        milling_cutters.iter().filter(|cutter| contains(&used_ids, get(cutter, "assembly_id"))).cloned().collect();
    let purchases = selected_purchases(&chosen)?;
    let complete = !ready.is_empty() && ready.len() == operations.len();
    let mut out = JsonMap::new();
    out.insert("version".into(), json!(PROGRAM_VERSION));
    out.insert("status".into(), json!(if complete { "complete" } else { "incomplete" }));
    out.insert("tools_to_procure".into(), purchases);
    if keep_toolpaths {
        // The datum plan of the release (milling_datum_plan, #433): the faces that each setup machines.
        out.insert("stock_box".into(), stock_box.clone().unwrap_or(Value::Null));
        let config = _part_config(body, node_id);
        out.insert("datum_inputs".into(), datum_inputs(&plan, config.as_ref())?);
        out.insert("program_check".into(), checked.clone().unwrap_or(Value::Null));
    }
    // The setups with their cut regions, for the placement (the release and the holding force of the price).
    out.insert("setups".into(), Value::Array(setups));
    if !forces.is_empty() {
        let mut sorted: Vec<(&i64, &Value)> = forces.iter().collect();
        sorted.sort_by_key(|(rank, _)| **rank);
        let mut map = JsonMap::new();
        for (rank, entry) in sorted {
            map.insert(rank.to_string(), entry.clone());
        }
        out.insert("holding_forces".into(), Value::Object(map));
    }
    if !limits.is_empty() {
        let mut sorted: Vec<(&i64, &f64)> = limits.iter().collect();
        sorted.sort_by_key(|(rank, _)| **rank);
        let mut map = JsonMap::new();
        for (rank, value) in sorted {
            map.insert(rank.to_string(), num_f(*value));
        }
        out.insert("force_limits".into(), Value::Object(map));
    }
    if truthy(&checked_steps) {
        out.insert("part_check".into(), checked_steps);
    }
    if truthy(&material) {
        out.insert("material_left".into(), material);
    }
    if !skipped.is_empty() {
        out.insert("not_needed_steps".into(), Value::Array(skipped));
    }
    if let Some(cutting) = cutting.filter(|c| is_dict(c)) {
        if truthy(get(cutting, "_assumed")) {
            out.insert("cutting_assumed".into(), cutting["_assumed"].clone());
        }
    }
    // A mill with no recorded rigid tapping value taps with the assumed value (d2o#2056, d2o#2129).
    if !truthy(get(or_empty(machine), "rigid_tapping")) && ready.iter().any(is_tapping_step) {
        out.insert("assumed".into(), json!(["rigid tapping"]));
    }
    out.insert("machine".into(), machine.clone());
    out.insert("operations".into(), Value::Array(operations));
    // Python `sum(...)` of no ready step is the int 0, and `round(0, 3)` stays the int 0.
    let total = |value: f64| if ready.is_empty() { json!(0) } else { num_f(py_round(value, 3)) };
    out.insert("cutting_seconds".into(), total(cutting_total));
    out.insert("rapid_seconds".into(), total(rapid_total));
    out.insert("tool_changes".into(), num_i(changes));
    out.insert("tool_change_seconds".into(), num_f(py_round(change_seconds, 3)));
    out.insert("total_seconds".into(), num_f(py_round(cutting_total + rapid_total + change_seconds, 3)));
    out.insert("build_seconds".into(), num_f(py_round(started.elapsed().as_secs_f64(), 3)));
    if let Some(shared) = &round_cache {
        if deferred_material_left {
            let body_owned = body.clone();
            let node_owned = node_id.map(str::to_string);
            let plan_owned = plan.clone();
            let level_part_owned = level_part.clone();
            let level_mesh_owned = level_mesh.clone();
            let tool_snapshot_owned = tool_snapshot.clone();
            let stock_box_owned = stock_box.clone();
            let cutters_owned = cutter_list.owned();
            let machine_owned = machine.clone();
            let bought_steps_owned = bought_steps;
            let finalizer: RoundFinalizer = Box::new(move |prog: &mut Value| {
                let mut ops = prog.get("operations").and_then(Value::as_array).cloned().unwrap_or_default();
                let mat = material_left(
                    &body_owned,
                    node_owned.as_deref(),
                    &plan_owned,
                    &mut ops,
                    &*level_part_owned,
                    &tool_snapshot_owned,
                    stock_box_owned.as_ref(),
                    (&cutters_owned).into(),
                    &*level_mesh_owned,
                )?;
                for entry in ops.iter_mut() {
                    if truthy(get(entry, "risks")) {
                        entry.as_object_mut().map(|m| m.shift_remove("toolpaths"));
                    }
                }
                let refused = get(&mat, "result") == &json!("fail");
                if refused {
                    for entry in ops.iter_mut() {
                        let id = py_str(item(entry, "id")?);
                        if let Some(tool) = bought_steps_owned.get(&id) {
                            if item(entry, "status")? != &json!("ready") {
                                let reason = get(entry, "reason");
                                let text = if truthy(reason) { py_str(reason).trim().to_string() } else { String::new() };
                                let prefix = tool_to_buy_reason(tool)?;
                                if !text.starts_with(prefix.as_str()) {
                                    let joined = format!("{prefix} {text}");
                                    insert(entry, "reason", json!(cut(joined.trim(), 600)));
                                }
                            }
                        }
                    }
                    let ready: Vec<Value> = ops.iter().filter(|e| get(e, "status") == &json!("ready")).cloned().collect();
                    let mut cutting_t = 0.0;
                    let mut rapid_t = 0.0;
                    for e in &ready {
                        cutting_t += py_float(item(e, "cutting_seconds")?)?;
                        rapid_t += py_float(item(e, "rapid_seconds")?)?;
                    }
                    let total_f = |v: f64| if ready.is_empty() { json!(0) } else { num_f(py_round(v, 3)) };
                    let complete = !ready.is_empty() && ready.len() == ops.len();
                    let setup_plan = or_obj(get(or_empty(get(&plan_owned, "coverage")), "setup_plan"));
                    let mut setups: Vec<Value> = setups_with_steps(get(&setup_plan, "setups"), &ops)?
                        .iter()
                        .map(|setup| {
                            let mut map = JsonMap::new();
                            for k in crate::milling_placement::SETUP_KEYS {
                                if let Some(v) = as_dict(setup).and_then(|m| m.get(k)) {
                                    map.insert(k.into(), v.clone());
                                }
                            }
                            Value::Object(map)
                        })
                        .collect();
                    _with_faced_depth(&mut setups, as_list(get(&plan_owned, "operations")))?;
                    let forces = crate::milling_holding_force::setup_forces(&ops)?;
                    let mut used_ids: Vec<Value> = Vec::new();
                    for e in &ready {
                        for k in as_list(get(e, "assemblies")) {
                            if !contains(&used_ids, k) {
                                used_ids.push(k.clone());
                            }
                        }
                    }
                    let chosen: Vec<Value> = cutters_owned
                        .items
                        .iter()
                        .filter(|c| contains(&used_ids, get(c, "assembly_id")))
                        .cloned()
                        .collect();
                    let purchases = selected_purchases(&chosen)?;
                    if let Some(map) = prog.as_object_mut() {
                        map.insert("status".into(), json!(if complete { "complete" } else { "incomplete" }));
                        map.insert("tools_to_procure".into(), purchases);
                        map.insert("setups".into(), Value::Array(setups));
                        if forces.is_empty() {
                            map.shift_remove("holding_forces");
                        } else {
                            let mut sorted: Vec<(&i64, &Value)> = forces.iter().collect();
                            sorted.sort_by_key(|(rank, _)| **rank);
                            let mut fmap = JsonMap::new();
                            for (rank, entry) in sorted {
                                fmap.insert(rank.to_string(), entry.clone());
                            }
                            map.insert("holding_forces".into(), Value::Object(fmap));
                        }
                        if !truthy(get(or_empty(&machine_owned), "rigid_tapping")) && ready.iter().any(is_tapping_step) {
                            map.insert("assumed".into(), json!(["rigid tapping"]));
                        } else {
                            map.shift_remove("assumed");
                        }
                        map.insert("cutting_seconds".into(), total_f(cutting_t));
                        map.insert("rapid_seconds".into(), total_f(rapid_t));
                        map.insert("total_seconds".into(), num_f(py_round(cutting_t + rapid_t + change_seconds, 3)));
                    }
                }
                if let Some(map) = prog.as_object_mut() {
                    map.insert("operations".into(), Value::Array(ops));
                    if truthy(&mat) {
                        map.insert("material_left".into(), mat);
                    }
                }
                Ok(())
            });
            shared.borrow_mut().pending_finalizer = Some(finalizer);
        } else if deferred_program_check {
            let body_owned = body.clone();
            let node_owned = node_id.map(str::to_string);
            let plan_owned = plan.clone();
            let level_part_owned = level_part.clone();
            let level_mesh_owned = level_mesh.clone();
            let tool_snapshot_owned = tool_snapshot.clone();
            let stock_box_owned = stock_box.clone();
            let cutters_owned = cutter_list.owned();
            let finalizer: RoundFinalizer = Box::new(move |prog: &mut Value| {
                let ops = prog.get("operations").and_then(Value::as_array).cloned().unwrap_or_default();
                let checked = program_check(
                    &body_owned,
                    node_owned.as_deref(),
                    &plan_owned,
                    &ops,
                    &*level_part_owned,
                    &tool_snapshot_owned,
                    stock_box_owned.as_ref(),
                    (&cutters_owned).into(),
                    Some(&*level_mesh_owned),
                )?;
                if let Some(map) = prog.as_object_mut() {
                    map.insert("program_check".into(), checked);
                }
                Ok(())
            });
            shared.borrow_mut().pending_finalizer = Some(finalizer);
        }
    }
    Ok(Value::Object(out))
}

// py: backend/app/services/milling_program.py::_tool_name @ ad1bcdd9e785
pub fn _tool_name(tool: &Value) -> String {
    let found = or(or(get(tool, "cutter_id"), get(tool, "catalog_id")), get(tool, "label"));
    if truthy(found) {
        py_str(found)
    } else {
        String::new()
    }
}

// py: backend/app/services/milling_program.py::risky_reasons @ 2d3afff9f224
pub fn risky_reasons(operation: &Value) -> ScResult<Vec<String>> {
    let params = or_empty(get(operation, "params"));
    let mut reasons: Vec<String> = Vec::new();
    let selector = {
        let value = get(&params, "face_selector");
        if truthy(value) {
            py_str(value)
        } else {
            ">Z".to_string()
        }
    };
    let kind = py_str(get(operation, "operation_type"));
    if SIDE_STEP_TYPES.contains(&kind.as_str()) || (HOLE_STEP_TYPES.contains(&kind.as_str()) && selector != ">Z" && selector != "<Z")
    {
        reasons.push("side_face".into());
    }
    let label = get(operation, "label");
    let label_text = if truthy(label) { py_str(label) } else { String::new() };
    let mut halves = truthy(get(&params, "two_sided")) || label_text.contains("(half");
    if !halves {
        'keys: for key in ["holes", "features", "bores", "pockets"] {
            let items = get(&params, key);
            if !truthy(items) {
                continue;
            }
            match items {
                Value::Array(list) => {
                    for entry in list {
                        if is_dict(entry) && truthy(get(entry, "two_sided")) {
                            halves = true;
                            break 'keys;
                        }
                    }
                }
                Value::String(_) | Value::Object(_) => {}
                _ => return Err(ScError::type_error("object is not iterable")),
            }
        }
    }
    if halves {
        reasons.push("two_sided_half".into());
    }
    if kind == "level_rough" {
        reasons.push("level_rough".into());
    }
    if kind == "surface_finish" {
        // The ball end mill path of a 3D surface (d2o#2123 follow-up): the ball, its shank and its holder are checked.
        reasons.push("ball_surface".into());
    }
    if kind == "turned_profile"
        && (get(&params, "approach") == &json!("side") || get(&params, "approach") == &json!("side_corner"))
    {
        // A flat or a slot cut from the side after turning (rc12), or a side-corner contour: its cutter is checked against the part too.
        reasons.push("turned_side".into());
    }
    Ok(reasons)
}

// py: backend/app/services/milling_program.py::program_check @ 6e87e99bcfd1
pub fn program_check(
    body: &Value,
    node_id: Option<&str>,
    plan: &Value,
    operations: &[Value],
    part: &dyn Fn() -> ScResult<CqShape>,
    records: &Value,
    stock_box: Option<&Value>,
    milling_cutters: crate::milling_hole_methods::CutterList<'_>,
    mesh: Option<&dyn Fn() -> ScResult<PartMesh>>,
) -> ScResult<Value> {
    let unchecked = |reason: &str| -> Value {
        let mut out = JsonMap::new();
        for name in ["stock_vs_step", "collisions"] {
            out.insert(name.into(), json!({"result": "not_checked", "reason": reason}));
        }
        Value::Object(out)
    };
    let stock = get(plan, "stock");
    let inputs = if get(stock, "stock_form") != &json!("round_bar") { Some(datum_inputs(plan, None)?) } else { None };
    let mut ready: Vec<(i64, &Value)> = Vec::new();
    for operation in operations {
        if item(operation, "status")? == &json!("ready") {
            let rank = get(operation, "setup_rank");
            ready.push((if truthy(rank) { py_int_of(rank)? } else { 99 }, operation));
        }
    }
    ready.sort_by_key(|(rank, _)| *rank);
    let mut setups: IndexMap<Vec<i64>, Value> = IndexMap::new();
    for (_, operation) in &ready {
        for path in or_list(get(operation, "toolpaths")) {
            let axis_value = get(&path, "tool_axis");
            let mut axis = Vec::new();
            if truthy(axis_value) {
                for value in as_list(axis_value) {
                    // Python `round(float(value))`: half to even, and an error for inf or NaN.
                    axis.push(sc_py::py_round0(py_float(value)?)?);
                }
            } else {
                axis = vec![0, 0, 1];
            }
            if !setups.contains_key(&axis) {
                // The material when the setup starts: the stock box less the faces that the earlier setups machined.
                let rank = get(operation, "setup_rank");
                let start = match stock_box {
                    Some(stock_box) if truthy(stock_box) && (is_int(rank) || rank.is_boolean()) => {
                        crate::milling_setup_stock::setup_start_box(inputs.as_ref(), Some(py_int_of(rank)?), Some(stock_box))?
                    }
                    _ => None,
                };
                let mut entry = JsonMap::new();
                entry.insert("axis".into(), json!(axis.clone()));
                entry.insert("toolpaths".into(), json!([]));
                if let Some(start) = start {
                    if truthy(&start) && !stock_box.is_some_and(|b| py_eq(b, &start)) {
                        entry.insert("start_box".into(), start);
                    }
                }
                setups.insert(axis.clone(), Value::Object(entry));
            }
            let mut path = path.clone();
            insert(&mut path, "operation", item(operation, "id")?.clone());
            if let Some(list) = setups.get_mut(&axis).and_then(|s| s.get_mut("toolpaths")).and_then(|t| t.as_array_mut()) {
                list.push(path);
            }
        }
    }
    if setups.is_empty() {
        return Ok(unchecked("The milling plan has no toolpath."));
    }
    let solid = match part() {
        Ok(solid) => solid,
        Err(error) => return Ok(unchecked(&cut(&format!("We could not read the part solid: {}", error.message()), 300))),
    };
    let [xmin, ymin, zmin, xmax, ymax, zmax] = _occt_bounding_box(&solid)?;
    if let Some(b) = stock_box.filter(|b| truthy(b)) {
        let v = |key: &str| -> ScResult<f64> { py_float(item(b, key)?) };
        let inside = xmin >= v("x_min")? - 0.1
            && xmax <= v("x_max")? + 0.1
            && ymin >= v("y_min")? - 0.1
            && ymax <= v("y_max")? + 0.1
            && zmin >= v("z_min")? - 0.1
            && zmax <= v("z_max")? + 0.1;
        if !inside {
            return Ok(unchecked("The part solid is not inside the stock of the milling plan (another frame)."));
        }
    }
    let record = or_obj(&machining_geometry_for_node(or_empty(get(body, "geometry_data")), node_id, true)?);
    let rows = or_list(get(&face_check(&record, plan, milling_cutters)?, "rows"));
    let centre = or_obj(get(or_empty(get(plan, "finished_envelope")), "center_mm"));
    let result: ScResult<Value> = (|| {
        let mut by_id = JsonMap::new();
        for row in or_list(get(or_empty(records), "tools")) {
            by_id.insert(py_str(item(&row, "assembly_id")?), row.clone());
        }
        let mut offset = [0.0; 3];
        for (k, axis) in ["x", "y", "z"].iter().enumerate() {
            offset[k] = fnum(get(&centre, axis))?;
        }
        let mut complete = true;
        for operation in operations {
            if item(operation, "status")? != &json!("ready") {
                complete = false;
                break;
            }
        }
        let mesh = match mesh {
            Some(mesh) => Some(mesh()?),
            None => None,
        };
        check_program(
            &solid,
            setups.values().cloned().collect(),
            CheckProgramArgs {
                records: Value::Object(by_id),
                stock_box: stock_box.cloned(),
                round_stock: get(stock, "stock_form") == &json!("round_bar"),
                turn_axis: get(stock, "axis").clone(),
                record_faces: Value::Array(or_list(get(&record, "faces"))),
                face_rows: Value::Array(rows.clone()),
                frame_offset: offset,
                complete,
                mesh,
            },
        )
    })();
    match result {
        Ok(found) => Ok(found),
        Err(error) => Ok(unchecked(&cut(&format!("The milling plan check stopped: {}", error.message()), 300))),
    }
}

/// `ProgramInputs`: the inputs that all parts of one request share (the database handle stays in Python).
#[derive(Clone, Debug, Default)]
pub struct ProgramInputs {
    pub include_catalogue: bool,
    /// The CNC milling rates of the pricing engine (their cutting data); read from the active book when None.
    pub process_rates: Option<Value>,
    pub _loaded: bool,
    pub _snapshots: IndexMap<String, Value>,
    pub catalog: Option<Value>,
    pub machines: Option<Value>,
    pub machine: Option<Value>,
    pub machine_reason: Option<String>,
    pub cutters: Option<crate::milling_hole_methods::OwnedCutters>,
    pub cutting_groups: Option<Value>,
}

impl ProgramInputs {
    // py: backend/app/services/milling_program.py::ProgramInputs.__init__ @ c23c47b58532
    pub fn __init__(process_rates: Option<Value>, include_catalogue: Option<bool>) -> ProgramInputs {
        ProgramInputs {
            include_catalogue: include_catalogue.unwrap_or(true),
            process_rates,
            _loaded: false,
            _snapshots: IndexMap::new(),
            ..Default::default()
        }
    }
}

// py: backend/app/services/milling_program.py::milled_lines @ c3ee59af7bf9
/// `order_part_lines`: `assembly_order.order_part_lines`, which Python gives.
pub fn milled_lines(body: &Value, order_part_lines: OrderPartLines<'_>) -> ScResult<Vec<String>> {
    // A designer relief plate is timed from its design (#1066), not from a program.
    if !truthy(get(body, "is_enabled")) || truthy(&relief_facts(get(body, "geometry_data"))) {
        return Ok(vec![]);
    }
    let geometry = or_empty(get(body, "geometry_data"));
    // A part milled after turning too (#1337); a Make tube with shaped ends gets no review (d2o#2108).
    let mut found = Vec::new();
    for (node_id, config) in order_part_lines(&geometry)? {
        let node = py_str(&node_id);
        if crate::milling_corners::milled(&config)
            && (if truthy(get(&config, "quantity")) { py_int_of(get(&config, "quantity"))? } else { 0 }) > 0
            && shaped_ends_message(&geometry, &node, &config)?.is_none()
        {
            found.push(node);
        }
    }
    Ok(found)
}

// py: backend/app/services/milling_program.py::_run_view @ 3bf50d581302
/// `row`: the `MillingProgramRun` row as a dict (status, id, result, error).
pub fn _run_view(row: &Value) -> Value {
    json!({"status": get(row, "status").clone(), "run_id": py_str(get(row, "id")),
           "result": get(row, "result").clone(), "error": get(row, "error").clone()})
}

// py: backend/app/services/milling_program.py::pending_programs @ 605671fba54e
pub fn pending_programs(programs: Option<&Value>) -> Vec<String> {
    let mut found: Vec<String> = programs
        .and_then(as_dict)
        .map(|m| {
            m.iter()
                .filter(|(_, run)| {
                    let status = get(or_empty(run), "status").clone();
                    ACTIVE.iter().any(|item| status == json!(item))
                })
                .map(|(key, _)| key.clone())
                .collect()
        })
        .unwrap_or_default();
    found.sort();
    found
}

// py: backend/app/services/milling_program.py::time_check @ cc8cef538178
pub fn time_check(program: Option<&Value>, formula_seconds: &Value, part: Option<&str>) -> ScResult<Option<Value>> {
    let program = program.map(or_obj).unwrap_or(json!({}));
    let (total, formula) = match (fnum(get(&program, "total_seconds")), fnum(formula_seconds)) {
        (Ok(total), Ok(formula)) => (total, formula),
        _ => return Ok(None),
    };
    if total <= 0.0 || formula <= 0.0 {
        return Ok(None);
    }
    let ratio = total / formula;
    if 1.0 / TIME_CHECK_RATIO <= ratio && ratio <= TIME_CHECK_RATIO {
        return Ok(None);
    }
    let mut largest: Option<(f64, Value)> = None;
    for entry in or_list(get(&program, "operations")) {
        if get(&entry, "status") != &json!("ready") {
            continue;
        }
        let seconds = fnum(get(&entry, "cutting_seconds"))? + fnum(get(&entry, "rapid_seconds"))?;
        if largest.as_ref().map_or(true, |(best, _)| seconds > *best) {
            largest = Some((seconds, entry));
        }
    }
    let step = match &largest {
        Some((seconds, entry)) => Some(json!({"id": get(entry, "id").clone(), "label": get(entry, "label").clone(),
                                              "setup_rank": get(entry, "setup_rank").clone(),
                                              "seconds": num_f(py_round(*seconds, 1))})),
        None => None,
    };
    let name = part.filter(|p| !p.is_empty()).unwrap_or("The part");
    let mut line = format!(
        "{name}: the program time {} s is {} x the formula time {} s",
        sc_py::py_format(",.0f", total)?,
        sc_py::py_format(".1f", ratio)?,
        sc_py::py_format(",.0f", formula)?
    );
    match &step {
        Some(step) => {
            let seconds = step["seconds"].as_f64().unwrap_or(0.0);
            line.push_str(&format!(
                "; the largest step is \"{}\" ({} s).",
                py_str(&step["label"]),
                sc_py::py_format(",.0f", seconds)?
            ));
        }
        None => line.push('.'),
    }
    let mut out = JsonMap::new();
    out.insert("part".into(), part.map(|p| json!(p)).unwrap_or(Value::Null));
    out.insert("program_seconds".into(), num_f(py_round(total, 1)));
    out.insert("formula_seconds".into(), num_f(py_round(formula, 1)));
    out.insert("ratio".into(), num_f(py_round(ratio, 2)));
    if let Some(step) = step {
        out.insert("largest_step".into(), step);
    }
    out.insert("line".into(), json!(line));
    Ok(Some(Value::Object(out)))
}

// py: backend/app/services/milling_program.py::priced_program @ d26924953adf
pub fn priced_program(run: Option<&Value>) -> Option<Value> {
    let run = run.map(or_obj).unwrap_or(json!({}));
    let result = or_obj(get(&run, "result"));
    let status = get(&result, "status");
    if get(&run, "status") != &json!("ready") || !(status == &json!("complete") || status == &json!("incomplete")) {
        return None;
    }
    if status == &json!("complete") {
        return Some(result);
    }
    let not_ready = or_list(get(&run, "not_ready"));
    let operations = or_list(get(&result, "operations"));
    let failed: Vec<String> =
        operations.iter().filter(|entry| get(entry, "status") != &json!("ready")).map(|entry| py_str(get(entry, "id"))).collect();
    let ready = operations.iter().any(|entry| get(entry, "status") == &json!("ready"));
    if ready
        && !failed.is_empty()
        && failed.iter().all(|step| contains(&not_ready, &json!(step)))
        && truthy(get(&result, "machine"))
    {
        return Some(result);
    }
    None
}

// py: backend/app/services/milling_program.py::program_evidence @ 1228134971d1
pub fn program_evidence(run: Option<&Value>) -> ScResult<Option<Value>> {
    let run = match run.filter(|r| truthy(r)) {
        Some(run) => run,
        None => return Ok(None),
    };
    let result = match priced_program(Some(run)) {
        Some(result) => result,
        None => {
            let result = or_obj(get(run, "result"));
            // The reason shows on the price line; the error text stays in the run (Admin).
            let operations = or_list(get(&result, "operations"));
            let failed: Vec<&Value> = operations.iter().filter(|entry| get(entry, "status") != &json!("ready")).collect();
            let status = get(run, "status");
            let reason = if ACTIVE.iter().any(|item| status == &json!(item)) {
                "We are still making the milling plan.".to_string()
            } else if !failed.is_empty() {
                format!("The milling plan has no toolpath for {} of {} operations.", failed.len(), operations.len())
            } else {
                "We could not make the milling plan yet.".to_string()
            };
            let failed_operations: Vec<Value> = failed
                .iter()
                .take(10)
                .map(|entry| json!({"label": get(entry, "label").clone(), "reason": get(entry, "reason").clone()}))
                .collect();
            return Ok(Some(json!({"status": status.clone(), "reason": reason, "run_id": get(run, "run_id").clone(),
                                  "failed_operations": failed_operations})));
        }
    };
    // The Threads line prices the tapping (d2o#2056): the milling time leaves out the tapping steps and their tap.
    let operations = as_list(item(&result, "operations")?).to_vec();
    let taps: Vec<Value> = operations
        .iter()
        .filter(|entry| is_tapping_step(entry) && get(entry, "status") == &json!("ready"))
        .cloned()
        .collect();
    let mut tap_cut = 0.0;
    for entry in &taps {
        tap_cut += fnum(get(entry, "cutting_seconds"))?;
    }
    let mut tap_rapid = 0.0;
    for entry in &taps {
        tap_rapid += fnum(get(entry, "rapid_seconds"))?;
    }
    let others: Vec<Value> = operations.iter().filter(|entry| !contains(&taps, entry)).cloned().collect();
    let (tools, untooled) = program_tool_seconds(&others)?;
    // The steps that the review does not make: no time (the part is "Cannot make", or the step is "Not needed").
    let not_made: Vec<Value> =
        operations.iter().filter(|entry| get(entry, "status") != &json!("ready")).map(|entry| json!(py_str(get(entry, "id")))).collect();
    let mut out = JsonMap::new();
    out.insert("status".into(), json!("complete"));
    out.insert("run_id".into(), get(run, "run_id").clone());
    out.insert("machine_code".into(), item(item(&result, "machine")?, "machine_code")?.clone());
    if !not_made.is_empty() {
        out.insert("not_made_steps".into(), Value::Array(not_made));
    }
    out.insert("cutting_seconds".into(), num_f(py_round(py_float(item(&result, "cutting_seconds")?)? - tap_cut, 3)));
    out.insert("rapid_seconds".into(), num_f(py_round(py_float(item(&result, "rapid_seconds")?)? - tap_rapid, 3)));
    out.insert("tool_changes".into(), item(&result, "tool_changes")?.clone());
    out.insert("tool_change_seconds".into(), item(&result, "tool_change_seconds")?.clone());
    out.insert(
        "total_seconds".into(),
        num_f(py_round(py_float(item(&result, "total_seconds")?)? - tap_cut - tap_rapid, 3)),
    );
    out.insert("operation_count".into(), num_i(operations.len() as i64));
    out.insert("tools".into(), Value::Array(tools));
    out.insert("untooled_cutting_seconds".into(), num_f(untooled));
    out.insert("tools_to_procure".into(), Value::Array(or_list(get(&result, "tools_to_procure"))));
    if truthy(get(&result, "assumed")) {
        out.insert("assumed".into(), Value::Array(as_list(&result["assumed"]).to_vec()));
    }
    // The staff time check of the review (d2o#2145): no price effect.
    if truthy(get(&result, "time_check")) {
        out.insert("time_check".into(), result["time_check"].clone());
    }
    Ok(Some(Value::Object(out)))
}

// py: backend/app/services/milling_program.py::program_tapping @ e6ec15af7a80
pub fn program_tapping(run: Option<&Value>) -> ScResult<Option<Vec<Value>>> {
    let result = match priced_program(run) {
        Some(result) => result,
        None => return Ok(None),
    };
    let mut found = Vec::new();
    for entry in or_list(get(&result, "operations")) {
        if !(is_tapping_step(&entry) && get(&entry, "status") == &json!("ready")) {
            continue;
        }
        let mut tools = Vec::new();
        for tool in or_list(get(&entry, "tools_used")) {
            if truthy(get(&tool, "assembly_id")) {
                tools.push(json!({"assembly_id": py_str(&tool["assembly_id"]),
                                  "cutting_seconds": num_f(fnum(get(&tool, "cutting_seconds"))?)}));
            }
        }
        found.push(json!({"id": get(&entry, "id").clone(), "rapid_seconds": num_f(fnum(get(&entry, "rapid_seconds"))?),
                          "tools": tools}));
    }
    Ok(Some(found))
}

// py: backend/app/services/milling_program.py::refused_tapping @ fb63788f61c1
pub fn refused_tapping(run: Option<&Value>) -> bool {
    match priced_program(run) {
        Some(result) if truthy(&result) => or_list(get(&result, "operations"))
            .iter()
            .any(|entry| is_tapping_step(entry) && get(entry, "status") != &json!("ready")),
        _ => false,
    }
}

// py: backend/app/services/milling_program.py::is_tapping_step @ 28e8856a2a6a
pub fn is_tapping_step(operation: &Value) -> bool {
    let id = get(operation, "id");
    let text = if truthy(id) { py_str(id) } else { String::new() };
    text.rsplit("__").next().unwrap_or("").starts_with("op30_threading")
}

// py: backend/app/services/milling_program.py::program_summary @ b3fc35d86eb1
pub fn program_summary(result: Option<&Value>) -> Value {
    let result = result.map(or_obj).unwrap_or(json!({}));
    let keys = [
        "version", "status", "reason", "cutting_seconds", "rapid_seconds", "tool_changes", "tool_change_seconds",
        "total_seconds", "tools_to_procure", "part_check", "material_left", "holding_forces", "force_limits",
        "holding_check", "assumed", "time_check",
    ];
    let step_keys = [
        "id", "label", "status", "reason", "setup_rank", "cutting_seconds", "rapid_seconds", "assemblies", "tools_used",
        "untooled_cutting_seconds", "force", "replaced_tools",
    ];
    let operations: Vec<Value> = or_list(get(&result, "operations"))
        .iter()
        .map(|entry| {
            let mut out = JsonMap::new();
            for key in step_keys {
                if let Some(value) = as_dict(entry).and_then(|m| m.get(key)) {
                    out.insert(key.into(), value.clone());
                }
            }
            Value::Object(out)
        })
        .collect();
    let machine = or_obj(get(&result, "machine"));
    let mut out = JsonMap::new();
    for key in keys {
        if let Some(value) = as_dict(&result).and_then(|m| m.get(key)) {
            out.insert(key.into(), value.clone());
        }
    }
    out.insert("operations".into(), Value::Array(operations));
    out.insert("machine".into(), json!({"machine_code": get(&machine, "machine_code").clone()}));
    Value::Object(out)
}

// py: backend/app/services/milling_program.py::_is_surface_finish_step @ f0f66199b3fe
pub fn _is_surface_finish_step(operation: &Value) -> bool {
    let id = get(operation, "id");
    let text = if truthy(id) { py_str(id) } else { String::new() };
    let base = text.rsplit("__").next().unwrap_or("").to_string();
    let kind = get(operation, "operation_type");
    base.starts_with("op80_surface_finish") || (if truthy(kind) { py_str(kind) } else { String::new() }) == "surface_finish"
}

// py: backend/app/services/milling_program.py::program_tool_seconds @ 51e765301eab
pub fn program_tool_seconds(operations: &[Value]) -> ScResult<(Vec<Value>, f64)> {
    let mut tools: IndexMap<(String, bool), JsonMap<String, Value>> = IndexMap::new();
    let mut untooled = 0.0;
    for operation in operations {
        if get(operation, "status") != &json!("ready") {
            continue;
        }
        let surface_finish = _is_surface_finish_step(operation);
        let used = match get(operation, "tools_used") {
            Value::Null => {
                let assemblies = or_list(get(operation, "assemblies"));
                if assemblies.len() == 1 {
                    vec![json!({"assembly_id": py_str(&assemblies[0]),
                                "cutting_seconds": num_f(fnum(get(operation, "cutting_seconds"))?)})]
                } else {
                    untooled += fnum(get(operation, "cutting_seconds"))?;
                    continue;
                }
            }
            other => {
                untooled += fnum(get(operation, "untooled_cutting_seconds"))?;
                as_list(other).to_vec()
            }
        };
        let has_finishing_flag = used.iter().any(|entry| as_dict(entry).is_some_and(|m| m.contains_key("finishing")));
        for entry in &used {
            let assembly_id = py_str(item(entry, "assembly_id")?);
            let is_finishing = match as_dict(entry).and_then(|m| m.get("finishing")) {
                Some(flag) => truthy(flag),
                None => !has_finishing_flag && surface_finish,
            };
            let slot = tools.entry((assembly_id.clone(), is_finishing)).or_insert_with(|| {
                let mut slot = JsonMap::new();
                slot.insert("assembly_id".into(), json!(assembly_id));
                slot.insert("cutting_seconds".into(), json!(0.0));
                slot.insert("tool_type".into(), get(entry, "tool_type").clone());
                slot.insert("diameter_mm".into(), get(entry, "diameter_mm").clone());
                slot.insert("finishing".into(), json!(is_finishing));
                if truthy(get(entry, "cutter_id")) {
                    slot.insert("cutter_id".into(), json!(py_str(&entry["cutter_id"])));
                }
                slot
            });
            if !truthy(slot.get("cutter_id").unwrap_or(&Value::Null)) && truthy(get(entry, "cutter_id")) {
                slot.insert("cutter_id".into(), json!(py_str(&entry["cutter_id"])));
            }
            if !truthy(slot.get("tool_type").unwrap_or(&Value::Null)) && truthy(get(entry, "tool_type")) {
                slot.insert("tool_type".into(), entry["tool_type"].clone());
            }
            if slot.get("diameter_mm").map_or(true, |v| v.is_null()) && !get(entry, "diameter_mm").is_null() {
                slot.insert("diameter_mm".into(), entry["diameter_mm"].clone());
            }
            let total = slot.get("cutting_seconds").and_then(|v| v.as_f64()).unwrap_or(0.0) + fnum(get(entry, "cutting_seconds"))?;
            slot.insert("cutting_seconds".into(), num_f(total));
        }
    }
    let found = tools
        .into_values()
        .map(|mut slot| {
            let seconds = slot.get("cutting_seconds").and_then(|v| v.as_f64()).unwrap_or(0.0);
            slot.insert("cutting_seconds".into(), num_f(py_round(seconds, 3)));
            Value::Object(slot)
        })
        .collect();
    Ok((found, py_round(untooled, 3)))
}
