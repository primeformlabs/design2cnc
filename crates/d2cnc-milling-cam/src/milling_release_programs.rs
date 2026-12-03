//! 1:1 Rust port of `backend/app/services/milling_release_programs.py` (2187 lines, 50 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! w2 notes: the ORM rows (the production operation, a program artifact, the body) are their column values as a dict
//! (`Value`): an operation `{"id", "readiness", ...}`, an artifact `{"id", "artifact_type", "status", "details",
//! "verification", "checksum", "revision"}`, a body `{"id", "geometry_data", ...}`. The release state (`state`) is the
//! dict of `_inputs`. The async functions stay Python. `post_identity` stays Python (it hashes the Python sources;
//! its only caller, `_inputs`, is async); `send_build` is host I/O (`d2o_db::job_dispatch`). A time is the naive UTC seconds since 1970
//! (`datetime.utcnow()`); `fromisoformat` and `isoformat` are ported for the stored stamps.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_contour_plan::in_set;
use crate::milling_nc_post::{NcSetup, PostArgs};
use crate::milling_program::{build_program, BuildProgramArgs};
use crate::shared::prelude::*;
use std::collections::HashSet;

pub const SYSTEM: &str = "milling-cam";
pub const NC_TYPE: &str = "milling_nc";
pub const SHEET_TYPE: &str = "milling_setup_sheet";
pub const SYSTEM_TYPES: [&str; 2] = [NC_TYPE, SHEET_TYPE];
pub const ACCEPTED: [&str; 4] = ["approved", "proven", "released", "delivered"];
pub const BLOCKER: &str = "milling_program:not_released";
pub const RELEASE_VERSION: &str = "milling-release-v74-ballbudget";
pub const ASSUMED_DIALECT: &str = "fanuc";
pub const ASSUMED_PROGRAM_RANGE: (i64, i64) = (7000, 7999);
pub const DONE: [&str; 3] = ["completed", "cancelled", "canceled"];
pub const CHECKS: [&str; 19] = [
    "plan_match", "program_complete", "toolpath_frame", "tool_magazine", "tool_reach", "spindle_limits",
    "independent_nc_replay", "travel_limits", "workholding_placement", "datum_plan", "holding_clearance", "z_stack",
    "controller_post", "program_number", "stock_vs_step", "collisions", "nc_shift", "datum_holding", "vise_station",
];
pub const REPLAY_KEYS: [&str; 8] = [
    "cutting_seconds", "problems", "tools", "max_spindle_rpm", "tool_cutting_seconds", "shifts", "end_shift", "work_offsets",
];
pub const NOT_MADE: &str = "We did not make the milling plan of this job yet.";
/// `timedelta(seconds=690)`.
pub const BUILD_LIMIT_SECONDS: f64 = 690.0;
/// `timedelta(minutes=30)`.
pub const RECHECK_AFTER_SECONDS: f64 = 1800.0;
pub const REBUILD_CONDITIONS: [&str; 5] = [
    "tool_magazine:changed", "tool_magazine:reserved", "tool_magazine:freed", "machine:changed", "machine_profile:changed",
];
pub const REPLANNED_WORDS: [(&str, &str); 4] = [
    ("missing", "file missing"),
    ("changed", "file changed"),
    ("unreadable", "file cannot be opened"),
    ("no_plan", "no plan in it"),
];
pub const HELD_PREFIX: &str = "tool_magazine:waiting_for_order:";
pub const RESERVED_PREFIX: &str = "tool_magazine:reserved:";
pub const _COMPONENTS: [&str; 3] = ["holder_id", "coupling_id", "stud_id"];
pub const USED_COMPONENTS: [&str; 4] = ["cutter_id", "holder_id", "coupling_id", "stud_id"];
use crate::milling_tapping::ASSUMED_RIGID_TAPPING;

// ---- Calls into modules of other owners (placeholders until their stubs have signatures) ----

fn is_milling_execution_operation(operation: &Value) -> bool {
    crate::production_operation_classification::is_milling_execution_operation(operation)
}
fn body_snapshot(body: &Value) -> ScResult<Value> {
    crate::hooks::body_snapshot(body)
}
/// `(steps to skip (a set, as a sorted list), new refused steps)`.
fn map_not_needed(frozen: &Value, review: Option<&Value>) -> ScResult<(Value, Value)> {
    let frozen = if frozen.is_null() { None } else { Some(frozen) };
    let (steps, new) = crate::milling_partial::map_not_needed(frozen, review.filter(|value| !value.is_null()))?;
    Ok((json!(steps), Value::Array(new)))
}
/// `milling_partial.canonical_review_node(body, node_id)`: it reads the body object caches and the order lines, so
/// Python gives it (dropped.toml).
pub type CanonicalReviewNode<'a> = &'a dyn Fn(&Value, &str) -> ScResult<Value>;
/// `build_math_review(body, node, {"milling_cutters": deepcopy(cutters)})`: the planning cutters with their context.
fn build_math_review(body: &Value, node: &Value, milling_cutters: Option<&crate::milling_hole_methods::OwnedCutters>) -> ScResult<Value> {
    let inputs = crate::machining_math_review::MathReviewInputs { milling_cutters, lathe_handoffs: None };
    crate::machining_math_review::build_math_review(body, node.as_str(), &inputs, None)
}
/// `MachiningGeometryPlan.from_dict(value)`, as its `to_dict` value.
fn plan_from_dict(value: &Value) -> ScResult<Value> {
    Ok(crate::machining_plan::MachiningGeometryPlan::from_dict(value)?.to_dict())
}
fn plan_match(review: &Value, program: &Value, not_needed: &Value) -> ScResult<Value> {
    Ok(crate::milling_plan_match::plan_match(review, program, not_needed))
}
fn plan_tools(review: &Value) -> ScResult<Value> {
    Ok(crate::milling_plan_match::plan_tools(review).unwrap_or(Value::Null))
}
fn step_need(needs: &Value, step: &Value, tool: &Value) -> ScResult<Option<Value>> {
    crate::milling_plan_match::step_need(needs, step, tool)
}
fn step_needs(review: &Value) -> ScResult<Value> {
    Ok(crate::milling_plan_match::step_needs(review))
}
fn tool_to_buy_reason(tool: &Value, need: Option<&Value>) -> ScResult<String> {
    crate::milling_plan_match::tool_to_buy_reason(tool, need)
}
fn plan_steps(review: &Value) -> ScResult<Vec<Value>> {
    Ok(crate::milling_plan_match::plan_steps(review))
}
fn tool_words(tool: &Value) -> ScResult<String> {
    Ok(crate::milling_plan_match::tool_words(tool))
}
fn plan_kind(value: &Value) -> Value {
    Value::String(crate::milling_plan_match::_kind(value))
}
fn plan_size(value: &Value) -> ScResult<Value> {
    Ok(match crate::milling_plan_match::_size(value) {
        Some(size) => num_f(size),
        None => Value::Null,
    })
}
fn selected_purchases(cutters: &[Value]) -> ScResult<Vec<Value>> {
    Ok(crate::milling_catalogue::selected_purchases(cutters))
}
fn catalogue_options(rows: &Value, store: &Value, machines: &Value, materials: &Value) -> ScResult<Vec<Value>> {
    crate::milling_catalogue::catalogue_options(as_list(rows), store, machines, materials)
}
fn iso_group(config: &Value) -> Option<String> {
    crate::tool_wear::iso_group(config, None)
}
fn holder_limit_frozen_plans(steps: &[(String, Value)], values: &Value) -> ScResult<Vec<IndexMap<String, Value>>> {
    let steps: Vec<(String, Vec<Value>)> = steps.iter().map(|(key, tools)| (key.clone(), as_list(tools).to_vec())).collect();
    let found = crate::milling_holder_limit::frozen_holder_plans(&steps, if values.is_null() { None } else { Some(values) })?;
    Ok(found
        .into_iter()
        .map(|choice| choice.into_iter().map(|(key, tools)| (key, Value::Array(tools))).collect())
        .collect())
}
fn holding_values(store: &Value) -> ScResult<Value> {
    Ok(crate::milling_holder_limit::holding_values(store))
}
fn end_mill_fits(cutter: &Value, wall: f64, depth: f64) -> ScResult<bool> {
    Ok(crate::milling_end_mill_rule::fits(cutter, wall, Some(depth), None))
}
fn end_mill_reach(cutter: &Value) -> ScResult<Option<f64>> {
    Ok(crate::milling_end_mill_rule::reach(cutter))
}
fn is_laser_then_milling(config: &Value) -> bool {
    crate::hooks::is_laser_then_milling(config)
}
/// `plan`: the `MachiningGeometryPlan` as its `to_dict` value.
fn laser_blank_setups(plan: &Value) -> ScResult<Value> {
    let plan = crate::machining_plan::MachiningGeometryPlan::from_dict(plan)?;
    Ok(crate::hooks::laser_blank_setups(&plan)?.map_or(Value::Null, Value::Array))
}
/// `milling_cutters`: the list as the caller gives it; an `OwnedCutters` goes on with its context.
fn build_machining_route_plan(body: &Value, node_id: &Value, milling_cutters: Option<crate::milling_hole_methods::CutterList<'_>>) -> ScResult<Value> {
    let plain;
    let owned = match milling_cutters {
        None => None,
        Some(crate::milling_hole_methods::CutterList::Owned(cutters)) => Some(cutters),
        Some(list @ crate::milling_hole_methods::CutterList::Plain(_)) => {
            plain = list.owned();
            Some(&plain)
        }
    };
    crate::machining_route_plan::build_machining_route_plan(body, node_id.as_str(), owned, None)
}
fn setups_with_steps(setups: &Value, operations: &[Value]) -> ScResult<Vec<Value>> {
    let setups = if setups.is_null() { None } else { Some(as_list(setups)) };
    let found = crate::milling_setup_plan::setups_with_steps(setups, operations, true, &IndexSet::new());
    Ok(found.into_iter().cloned().collect())
}
/// The keyword arguments of `milling_magazine_plan.plan_magazine` after `used`, `mounts` and the capacity.
fn plan_magazine(
    used: &[String],
    mounts: &Value,
    capacity: &Value,
    job_tools: &Value,
    elsewhere: &Value,
    names: &Value,
    changer: &Value,
) -> ScResult<Value> {
    let used: Vec<Value> = used.iter().map(|entry| json!(entry)).collect();
    let capacity = if capacity.is_null() { None } else { Some(py_int_of(capacity)?) };
    crate::milling_magazine_plan::plan_magazine(&used, mounts, capacity, job_tools, elsewhere, names, changer.as_str())
}
fn planned_mounts(magazine: &Value) -> ScResult<Value> {
    crate::milling_magazine_plan::planned_mounts(magazine)
}
fn reach_check(depths: &Value, records: &Value, z_travel: Option<f64>, values: &Value) -> ScResult<Value> {
    let mut found: IndexMap<String, f64> = IndexMap::new();
    if let Some(map) = as_dict(depths) {
        for (key, value) in map {
            found.insert(key.clone(), py_float(value)?);
        }
    }
    crate::milling_magazine_plan::reach_check(&found, records, z_travel, values)
}
fn plain_tool_name(name: &Value) -> Option<String> {
    Some(crate::tool_catalog::plain_tool_name(name))
}
/// `split_setup(...)`; a `SplitError` is `ScError::custom("SplitError", text)`.
fn split_setup(setup: &Value, frame_box: &Value, placement: &Value, records: &Value) -> ScResult<Value> {
    crate::milling_clamp_order::split_setup(setup, frame_box, placement, Some(records))
}
fn machine_value(values: &Value, key: &str) -> Value {
    crate::machine_reach::machine_value(values, &[key]).map_or(Value::Null, |mm| json!(mm))
}
fn nc_comment_lines(entry: &Value) -> ScResult<Value> {
    Ok(json!(crate::milling_datum_plan::nc_comment_lines(entry)?))
}
fn plan_datums(setups: &[Value], inputs: &Value, placements: &Value, limit_mm: &Value, stylus_reach_mm: &Value, tool: &Value) -> ScResult<Value> {
    crate::milling_datum_plan::plan_datums(
        setups,
        inputs,
        Some(as_list(placements)),
        (if limit_mm.is_null() { None } else { Some(py_float(limit_mm)?) }),
        (if stylus_reach_mm.is_null() { None } else { Some(py_float(stylus_reach_mm)?) }),
        tool,
    )
}
fn touch_tool(values: &Value) -> ScResult<Value> {
    crate::milling_datum_plan::touch_tool(values)
}
fn assign_offsets(zeros: &[Value]) -> ScResult<Vec<Value>> {
    let zeros: Vec<Option<String>> = zeros.iter().map(|zero| zero.as_str().map(String::from)).collect();
    Ok(crate::milling_datum_plan::assign_offsets(&zeros).into_iter().map(Value::String).collect())
}
fn touch_check(datums: &Value, placements: &Value) -> ScResult<Value> {
    crate::milling_datum_plan::touch_check(datums, Some(as_list(placements)))
}
fn holding_check(datums: &Value, placements: &Value) -> ScResult<Value> {
    crate::milling_datum_plan::holding_check(datums, Some(as_list(placements)))
}
fn station_check(datums: &Value, placements: &Value, station: &Value) -> ScResult<Value> {
    crate::milling_datum_plan::station_check(datums, Some(as_list(placements)), station)
}
fn quote_time_check(quote_time: &Value, program: &Value) -> ScResult<Option<Value>> {
    crate::hooks::quote_time_check(quote_time, program)
}

// ---- Python helpers ----

/// `d[key]` (KeyError when missing).
fn item<'a>(d: &'a Value, key: &str) -> ScResult<&'a Value> {
    as_dict(d).and_then(|m| m.get(key)).ok_or_else(|| ScError::key_error(format!("'{key}'")))
}

/// `values[index]` (IndexError when missing).
fn at(values: &Value, index: usize) -> ScResult<&Value> {
    as_list(values).get(index).ok_or_else(|| ScError::index_error("list index out of range"))
}

fn insert(target: &mut Value, key: &str, value: Value) {
    if let Some(map) = target.as_object_mut() {
        map.insert(key.into(), value);
    }
}

fn or_obj(value: &Value) -> Value {
    if truthy(value) {
        value.clone()
    } else {
        json!({})
    }
}

fn or_list(value: &Value) -> Vec<Value> {
    if truthy(value) {
        as_list(value).to_vec()
    } else {
        vec![]
    }
}

/// `float(value or 0)`.
fn fnum(value: &Value) -> ScResult<f64> {
    if truthy(value) {
        py_float(value)
    } else {
        Ok(0.0)
    }
}

fn contains(values: &[Value], value: &Value) -> bool {
    values.iter().any(|entry| py_eq(entry, value))
}

/// `list(dict.fromkeys(items))` of strings.
fn unique(items: Vec<String>) -> Vec<String> {
    let mut seen: IndexSet<String> = IndexSet::new();
    for entry in items {
        seen.insert(entry);
    }
    seen.into_iter().collect()
}

/// `str(value)[:n]`.
fn cut(text: &str, n: usize) -> String {
    text.chars().take(n).collect()
}

/// `{**a, **b}`.
fn merged(a: &Value, b: &Value) -> Value {
    let mut out = as_dict(a).cloned().unwrap_or_default();
    if let Some(map) = as_dict(b) {
        for (k, v) in map {
            out.insert(k.clone(), v.clone());
        }
    }
    Value::Object(out)
}

/// `{"setup": number, **other}`.
fn with_setup(number: usize, other: &Value) -> Value {
    merged(&json!({"setup": number}), other)
}

/// `d.get(key)` of an optional dict.
fn oget<'a>(d: Option<&'a Value>, key: &str) -> &'a Value {
    d.map(|v| get(v, key)).unwrap_or(&NONE)
}

fn opt(value: &Value) -> Option<&Value> {
    if value.is_null() {
        None
    } else {
        Some(value)
    }
}

/// A `group_setups` setup as its dict (`{"axis", "rank", "first", "toolpaths"}`).
fn setup_value(setup: &NcSetup) -> Value {
    json!({"axis": setup.axis.to_vec(), "rank": setup.rank, "first": setup.first, "toolpaths": setup.toolpaths.clone()})
}

/// The dict of a setup as the `NcSetup` of `post_setup` (it reads the axis and the toolpaths).
fn nc_setup(setup: &Value) -> ScResult<NcSetup> {
    let mut axis = [0i64; 3];
    for (k, value) in as_list(item(setup, "axis")?).iter().take(3).enumerate() {
        axis[k] = py_int_of(value)?;
    }
    let rank = get(setup, "rank");
    let first = get(setup, "first");
    Ok(NcSetup {
        axis,
        rank: if is_int(rank) { py_int_of(rank)? } else { 99 },
        first: if is_int(first) { py_int_of(first)?.max(0) as usize } else { 0 },
        toolpaths: as_list(item(setup, "toolpaths")?).to_vec(),
    })
}

fn axis_of(setup: &Value) -> ScResult<[i64; 3]> {
    Ok(nc_setup(setup)?.axis)
}

/// The naive UTC seconds since 1970 now (`datetime.utcnow()`).
fn utcnow() -> f64 {
    sc_py::clock::unix_timestamp_secs_f64()
}

fn days_from_civil(y: i64, m: i64, d: i64) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = if y >= 0 { y } else { y - 399 } / 400;
    let yoe = y - era * 400;
    let mp = (m + 9) % 12;
    let doy = (153 * mp + 2) / 5 + d - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146097 + doe - 719468
}

fn civil_from_days(z: i64) -> (i64, i64, i64) {
    let z = z + 719468;
    let era = if z >= 0 { z } else { z - 146096 } / 146097;
    let doe = z - era * 146097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    (if m <= 2 { y + 1 } else { y }, m, d)
}

/// `datetime.utcnow().isoformat()` of these seconds.
fn isoformat(seconds: f64) -> String {
    // CPython `datetime.utcfromtimestamp` rounds the microseconds half to even (`f64::round` rounds half away).
    let micros_total = (seconds * 1e6).round_ties_even() as i64;
    let (secs, micros) = (micros_total.div_euclid(1_000_000), micros_total.rem_euclid(1_000_000));
    let (days, rest) = (secs.div_euclid(86400), secs.rem_euclid(86400));
    let (y, m, d) = civil_from_days(days);
    let base = format!("{y:04}-{m:02}-{d:02}T{:02}:{:02}:{:02}", rest / 3600, rest / 60 % 60, rest % 60);
    if micros == 0 {
        base
    } else {
        format!("{base}.{micros:06}")
    }
}

/// `datetime.fromisoformat(value)` as naive seconds; an aware value cannot be compared with `utcnow()`.
fn fromisoformat(value: &Value) -> ScResult<f64> {
    let text = match value {
        Value::String(s) => s.as_str(),
        other => {
            return Err(ScError::type_error(format!("fromisoformat: argument must be str")));
        }
    };
    let invalid = || ScError::value_error(format!("Invalid isoformat string: '{text}'"));
    let bytes = text.as_bytes();
    let digits = |s: &str| -> Option<i64> { if !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit()) { s.parse().ok() } else { None } };
    if text.len() < 10 || bytes[4] != b'-' || bytes[7] != b'-' {
        return Err(invalid());
    }
    let (y, m, d) = (digits(&text[0..4]).ok_or_else(invalid)?, digits(&text[5..7]).ok_or_else(invalid)?, digits(&text[8..10]).ok_or_else(invalid)?);
    if !(1..=12).contains(&m) || d < 1 || d > 31 {
        return Err(invalid());
    }
    let mut seconds = days_from_civil(y, m, d) as f64 * 86400.0;
    let rest = &text[10..];
    if rest.is_empty() {
        return Ok(seconds);
    }
    let rest = &rest[1..];
    let (clock, zone) = match rest.find(|c| c == '+' || c == '-' || c == 'Z') {
        Some(i) => (&rest[..i], Some(&rest[i..])),
        None => (rest, None),
    };
    let (hms, fraction) = match clock.split_once('.') {
        Some((a, b)) => (a, Some(b)),
        None => (clock, None),
    };
    let parts: Vec<&str> = hms.split(':').collect();
    if parts.is_empty() || parts.len() > 3 {
        return Err(invalid());
    }
    let mut values = [0i64; 3];
    for (k, part) in parts.iter().enumerate() {
        if part.len() != 2 {
            return Err(invalid());
        }
        values[k] = digits(part).ok_or_else(invalid)?;
    }
    if values[0] > 23 || values[1] > 59 || values[2] > 59 {
        return Err(invalid());
    }
    seconds += (values[0] * 3600 + values[1] * 60 + values[2]) as f64;
    if let Some(fraction) = fraction {
        if !(fraction.len() == 3 || fraction.len() == 6) {
            return Err(invalid());
        }
        seconds += digits(fraction).ok_or_else(invalid)? as f64 / 10f64.powi(fraction.len() as i32);
    }
    if zone.is_some() {
        return Err(ScError::type_error("can't compare offset-naive and offset-aware datetimes"));
    }
    Ok(seconds)
}

// py: backend/app/services/milling_release_programs.py::is_milling @ 91bf8d1cbc2f
pub fn is_milling(operation: &Value) -> bool {
    is_milling_execution_operation(operation)
}

// py: backend/app/services/milling_release_programs.py::_digest @ 93ad1d4c3393
/// `default=str` of `json.dumps`: the values here are JSON values already.
pub fn _digest(value: &Value) -> String {
    sc_py::py_sha256_hex(py_json_dumps_canonical(value).as_bytes())
}

// py: backend/app/services/milling_release_programs.py::_config_key @ 87b221246d6b
pub fn _config_key(configs: &Value, node_id: Option<&str>) -> String {
    if let Some(node) = node_id.filter(|n| !n.is_empty()) {
        return node.to_string();
    }
    let map = as_dict(configs);
    for key in ["__body__", "0.0"] {
        if map.is_some_and(|m| m.contains_key(key)) {
            return key.to_string();
        }
    }
    map.and_then(|m| m.keys().next().cloned()).unwrap_or_else(|| "__body__".to_string())
}

// py: backend/app/services/milling_release_programs.py::production_body @ a76dcc0a0b35
/// A copy of the part file with the accepted configuration of the order (never the later edits).
pub fn production_body(body: &Value, node_id: Option<&str>, configuration: Option<&Value>) -> ScResult<Value> {
    let mut snapshot = body_snapshot(body)?;
    if let Some(configuration) = configuration.filter(|c| truthy(c)) {
        let mut configs = or_obj(get(get(&snapshot, "geometry_data"), "node_configs"));
        let key = _config_key(&configs, node_id);
        let merged_config = merged(&or_obj(get(&configs, &key)), configuration);
        insert(&mut configs, &key, merged_config);
        if let Some(geometry) = snapshot.get_mut("geometry_data") {
            insert(geometry, "node_configs", configs);
        }
    }
    Ok(snapshot)
}

// py: backend/app/services/milling_release_programs.py::replanned_notes @ 3d9f1e55f8ae
/// One short line for each part whose plan of the quote the release could not read and planned again (d2o#2118).
pub fn replanned_notes(details: Option<&Value>) -> ScResult<Vec<String>> {
    let mut lines = Vec::new();
    for entry in items_if_list(get(&details.map(or_obj).unwrap_or(json!({})), "replanned")).to_vec() {
        if !is_dict(&entry) {
            continue;
        }
        let reason = py_str(get(&entry, "reason"));
        let words = REPLANNED_WORDS.iter().find(|(k, _)| *k == reason).map(|(_, w)| *w).unwrap_or("file cannot be opened");
        let name = if truthy(get(&entry, "name")) { format!("{}: ", py_str(item(&entry, "name")?)) } else { String::new() };
        lines.push(format!("{name}The plan of the quote could not be read ({words}); we planned again."));
    }
    Ok(unique(lines))
}

// py: backend/app/services/milling_release_programs.py::frozen_identity @ 6cfae20e0cf9
/// The frozen review run in the input identity: none for a part without one (its key stays as before).
pub fn frozen_identity(part: &Value) -> ScResult<Vec<Value>> {
    let frozen = get(part, "frozen_review");
    if !truthy(frozen) {
        return Ok(vec![]);
    }
    Ok(vec![json!({"frozen_review": item(frozen, "run_id")?.clone(), "plan_key": get(frozen, "plan_key").clone()})])
}

// py: backend/app/services/milling_release_programs.py::_frozen_entry @ 9aede8638eb3
/// The frozen entry of one part: the quote names the part of a one-part file "__body__", the order line "0.0" or
/// the server's part ID; each name of that part is its review node.
/// `canonical_review_node`: `milling_partial.canonical_review_node`, which Python gives.
pub fn _frozen_entry(
    entries: &[Value],
    body: &Value,
    line_node: Option<&str>,
    node: &str,
    canonical_review_node: CanonicalReviewNode<'_>,
) -> Option<Value> {
    let body_id = match get(body, "id") {
        Value::Null => body.clone(),
        id => id.clone(),
    };
    let names = [node.to_string(), line_node.filter(|n| !n.is_empty()).unwrap_or("__body__").to_string()];
    let same = |value: &Value| -> bool {
        let text = py_str(value);
        if names.contains(&text) {
            return true;
        }
        match (canonical_review_node(body, &text), canonical_review_node(body, node)) {
            (Ok(a), Ok(b)) => py_eq(&a, &b),
            _ => false,
        }
    };
    entries
        .iter()
        .find(|entry| py_str(get(entry, "body_id")) == py_str(&body_id) && same(get(entry, "node_id")))
        .cloned()
}

/// `sorted(steps)` of a set of step ids.
fn sorted_steps(steps: &Value) -> Vec<Value> {
    let mut found: Vec<String> = as_list(steps).iter().map(py_str).collect();
    found.sort();
    found.into_iter().map(Value::String).collect()
}

// py: backend/app/services/milling_release_programs.py::not_needed_identity @ 492009668e31
/// The part's "Not needed" steps in the input identity.
pub fn not_needed_identity(part: &Value) -> ScResult<Vec<Value>> {
    let frozen = get(part, "not_needed_frozen");
    if truthy(frozen) && truthy(get(frozen, "steps")) {
        return Ok(vec![json!({"frozen_run": get(frozen, "run_id").clone(),
                              "steps": sorted_steps(&Value::Array(or_list(get(part, "not_needed"))))})]);
    }
    Ok(if truthy(get(part, "not_needed")) { vec![Value::Array(sorted_steps(item(part, "not_needed")?))] } else { vec![] })
}

// py: backend/app/services/milling_release_programs.py::release_not_needed @ 140452248915
/// The steps that the release does not cut (a set, as a list), and `review_changed` when the review changed after
/// the order and has steps that it does not make and that the quote did not freeze as "Not needed".
pub fn release_not_needed(part: &Value, review: Option<&Value>) -> ScResult<(Value, Option<Value>)> {
    let frozen = get(part, "not_needed_frozen");
    if frozen.is_null() {
        let steps = get(part, "not_needed");
        return Ok((if truthy(steps) { steps.clone() } else { json!([]) }, None));
    }
    let (steps, new) = map_not_needed(frozen, review)?;
    Ok((steps, if truthy(&new) { Some(json!({"run_id": get(frozen, "run_id").clone(), "new_steps": new})) } else { None }))
}

// py: backend/app/services/milling_release_programs.py::review_changed_conditions @ 693f845fd329
/// The release conditions that name each new step that the review does not make after the order.
pub fn review_changed_conditions(program: &Value) -> ScResult<Vec<String>> {
    let changed = or_obj(get(program, "review_changed"));
    let mut lines = Vec::new();
    for step in or_list(get(&changed, "new_steps")).iter().take(3) {
        lines.push(format!(
            "The machining review changed after the order: we cannot make the step \"{}\" ({}), and the order did not accept it as Not needed.",
            py_str(item(step, "label")?),
            py_str(item(step, "id")?)
        ));
    }
    Ok(lines)
}

// py: backend/app/services/milling_release_programs.py::machine_mounts @ ed29c6db241c
/// The confirmed ATC map of one machine, `{assembly_id: {pocket, T, H, D, measured length}}`.
pub fn machine_mounts(catalog: &Value, machine_id: &Value) -> ScResult<Value> {
    let mut out = JsonMap::new();
    for row in as_list(item(catalog, "mounts")?) {
        if !py_eq(item(row, "machine_id")?, machine_id) {
            continue;
        }
        let mut mount = JsonMap::new();
        for key in ["pocket", "tool_number", "length_offset_number", "diameter_offset_number", "measured_length_mm"] {
            mount.insert(key.into(), get(row, key).clone());
        }
        out.insert(py_str(item(row, "assembly_id")?), Value::Object(mount));
    }
    Ok(Value::Object(out))
}

/// `{part index: {step id: [tool]}}` of `frozen_holder_plans`.
pub type HolderPlan = IndexMap<i64, Value>;

// py: backend/app/services/milling_release_programs.py::build_parts @ 64dccbaad657
/// The mathematical NC programs of the parts (synchronous: the worker thread). `read`: the storage read of the
/// registered STEP files (`machining_target.target_snapshot`), which stays Python. `plan_cutters`: the
/// `state["plan_cutters"]` of Python (`planning_milling_cutters`, an `OwnedCutters` with its context); the JSON state
/// keeps only the items, so Python gives the object here. None is a state with no planning cutters.
/// `step_reads`: the two file reads of `milling_surface_extraction.registered_part_shape` (Python gives them).
pub fn build_parts(
    state: &mut Value,
    plan_cutters: Option<&crate::milling_hole_methods::OwnedCutters>,
    read: &crate::milling_program::StorageRead,
    step_reads: Option<crate::milling_surface_extraction::StepReads>,
) -> ScResult<Vec<Value>> {
    if step_reads.is_some() {
        return crate::milling_surface_extraction::with_step_reads(step_reads, || build_parts(state, plan_cutters, read, None));
    }
    let mut reviews: IndexMap<i64, Value> = IndexMap::new();
    for (index, part) in as_list(item(state, "parts")?).iter().enumerate() {
        if truthy(get(part, "frozen_review")) {
            reviews.insert(index as i64, item(item(part, "frozen_review")?, "review")?.clone());
        }
    }
    let plans = frozen_holder_plans(state, &reviews)?;
    if plans.is_empty() {
        return _build_parts(state, &HolderPlan::new(), plan_cutters, read);
    }
    // A frozen plan whose tools do not all get an owned holder (d2o#2119): each choice of tools in order, until every
    // tool of the job has a holder; with none, the first choice and a holder to buy for each tool that has none.
    let mut first: Option<Vec<Value>> = None;
    for holder_plan in &plans {
        let programs = _build_parts(state, holder_plan, plan_cutters, read)?;
        let store = get(state, "store").clone();
        if holder_needs(&programs, opt(&store))?.is_empty() {
            return Ok(programs);
        }
        if first.as_ref().map_or(true, |f| f.is_empty()) {
            first = Some(programs);
        }
    }
    Ok(first.unwrap_or_default())
}

// py: backend/app/services/milling_release_programs.py::_build_parts @ 877811e6bf16
/// `build_parts` with one choice of tools for the steps whose planned tool gets no owned holder. `plan_cutters`: the
/// `state["plan_cutters"]` object (see `build_parts`).
pub fn _build_parts(
    state: &mut Value,
    holder_plan: &HolderPlan,
    plan_cutters: Option<&crate::milling_hole_methods::OwnedCutters>,
    read: &crate::milling_program::StorageRead,
) -> ScResult<Vec<Value>> {
    let mut programs = Vec::new();
    let parts = as_list(item(state, "parts")?).to_vec();
    let mut frozen_reviews: IndexMap<usize, Value> = IndexMap::new();
    for (index, part) in parts.iter().enumerate() {
        if truthy(get(part, "frozen_review")) {
            frozen_reviews.insert(index, item(item(part, "frozen_review")?, "review")?.clone());
        }
    }
    for (index, part) in parts.iter().enumerate() {
        let values = item(part, "values")?.clone();
        let cutters = plan_cutters;
        let frozen = get(part, "frozen_review").clone();
        let mut plan: Option<Value> = None;
        let review = if truthy(&frozen) {
            let review = frozen_reviews[&index].clone();
            plan = Some(plan_from_dict(item(&review, "geometry_plan")?)?);
            review
        } else {
            let attempt = (|| -> ScResult<Value> {
                build_math_review(item(part, "production_body")?, item(part, "node")?, cutters)
            })();
            match attempt {
                Ok(review) => review,
                Err(error) => json!({"status": "failed",
                                     "message": cut(&format!("The machining review failed: {}", error.message()), 300)}),
            }
        };
        // The "Not needed" steps of the order; a review that changed after the order gets the frozen steps mapped.
        let (not_needed, changed) = release_not_needed(part, Some(&review))?;
        let tools_of_review = plan_tools(&review)?;
        let step_tools = if truthy(&tools_of_review) { tools_of_review.clone() } else { json!({}) };
        // `cutters if cutters is not None else values["cutters"]`: the part values hold their cutters as JSON items.
        let values_cutters = get(&values, "cutters");
        let program_cutters: Option<crate::milling_hole_methods::CutterList<'_>> = match cutters {
            Some(owned) => Some(owned.into()),
            None if values_cutters.is_null() => None,
            None => Some(as_list(values_cutters).into()),
        };
        let skip: HashSet<String> = as_list(&not_needed).iter().map(py_str).collect();
        let make = |limits: Option<&IndexMap<i64, f64>>| -> ScResult<Value> {
            let attempt = (|| -> ScResult<Value> {
                let node = item(part, "node")?;
                let node = if node.is_null() { None } else { Some(py_str(node)) };
                let cutting = item(&values, "cutting")?;
                build_program(
                    item(part, "production_body")?,
                    node.as_deref(),
                    BuildProgramArgs {
                        tool_snapshot: item(&values, "snapshot")?,
                        milling_cutters: match cutters {
                            Some(owned) => owned.into(),
                            None => as_list(item(&values, "cutters")?).into(),
                        },
                        machine: item(&values, "machine")?,
                        cutting: opt(cutting),
                        keep_toolpaths: true,
                        on_operation: None,
                        plan_tools: Some(&step_tools),
                        part_check: false,
                        not_needed: &skip,
                        plan: plan.clone(),
                        replace_tools: truthy(&frozen),
                        holder_tools: holder_plan.get(&(index as i64)),
                        force_limits: limits,
                        read: read.clone(),
                        step_reads: None,
                    },
                )
            })();
            let mut built = match attempt {
                Ok(built) => built,
                // The engine failed: the job keeps the hand upload override.
                Err(error) => return Ok(json!({"status": "failed", "reason": cut(error.message(), 300)})),
            };
            _with_laser_blank_setups(part, &mut built, program_cutters, plan.as_ref())?;
            Ok(built)
        };
        // The holding holds the cutting force of each setup (d2o#2120): a setup that no holding holds at its full force
        // is cut lighter, the same rule as the price.
        let setups_of = |program: &Value| -> ScResult<Value> { Ok(Value::Array(placement_setups(program)?)) };
        let placement = get(state, "placement").clone();
        let mut program = crate::milling_placement::held_program(&make, opt(&placement), Some(&setups_of))?;
        let matched = plan_match(&review, &program, &not_needed)?;
        insert(&mut program, "plan_match", matched);
        if truthy(&frozen) {
            insert(&mut program, "frozen_review",
                   json!({"run_id": item(&frozen, "run_id")?.clone(), "plan_key": get(&frozen, "plan_key").clone()}));
        } else if truthy(get(part, "frozen_review_error")) {
            insert(&mut program, "frozen_review_error", part["frozen_review_error"].clone());
        }
        if let Some(changed) = changed {
            insert(&mut program, "review_changed", changed);
        }
        // The catalogue tools of the plan: a tool that D2O does not own is bought (``release_tool_purchases``).
        let mut planning: IndexMap<String, Value> = IndexMap::new();
        let cutter_items: &[Value] = cutters.map_or(&[], |owned| owned.items.as_slice());
        for cutter in cutter_items {
            if is_dict(cutter) && truthy(get(cutter, "catalogue_id")) && truthy(get(cutter, "purchase_tools")) {
                planning.insert(py_str(&cutter["catalogue_id"]), cutter.clone());
            }
        }
        let mut bought: Vec<Value> = Vec::new();
        if let Some(map) = as_dict(&tools_of_review).filter(|_| truthy(&tools_of_review)) {
            for tools in map.values() {
                for tool in as_list(tools) {
                    let catalog = get(tool, "catalog_id");
                    let catalog_text = if truthy(catalog) { py_str(catalog) } else { String::new() };
                    if (get(tool, "source") == &json!("catalogue") || catalog_text.starts_with("CAT-"))
                        && planning.contains_key(&py_str(get(tool, "catalogue_id")))
                    {
                        bought.push(planning[&py_str(get(tool, "catalogue_id"))].clone());
                    }
                }
            }
        }
        // A step of a frozen plan that no owned tool cuts now (the planned owned tool is gone): its market row, else one
        // of the same kind and size, is bought (d2o#2118).
        let needs = if truthy(&frozen) {
            let frozen_needs = get(&frozen, "step_needs");
            if truthy(frozen_needs) { frozen_needs.clone() } else { step_needs(&review)? }
        } else {
            json!({})
        };
        let mut holder_needs_found: Vec<Value> = Vec::new();
        let count = as_list(get(&program, "operations")).len();
        for position in 0..count {
            let operation = program["operations"][position].clone();
            let tools = if truthy(get(&operation, "buy_tools")) {
                as_list(&operation["buy_tools"]).to_vec()
            } else if truthy(get(&operation, "buy_tool")) {
                vec![item(&operation, "buy_tool")?.clone()]
            } else {
                vec![]
            };
            for tool in &tools {
                // A tool to buy that the order bought and received is in the store: the step names the real block, and
                // the release buys that holder and collet, not another tool (d2o#2128).
                let store = get(state, "store").clone();
                if let Some(block) = received_block(tool, opt(&store))?.filter(truthy) {
                    insert(&mut program["operations"][position], "reason", item(&block, "reason")?.clone());
                    if truthy(get(&block, "holder_need")) {
                        holder_needs_found.push(block["holder_need"].clone());
                    }
                    continue;
                }
                let need = step_need(&needs, get(&program["operations"][position], "id"), tool)?;
                let mut options: Vec<Value> = cutter_items.to_vec();
                options.extend(market_options(state)?);
                let cutter = catalogue_like(tool, &options, need.as_ref())?;
                match cutter {
                    None => {
                        if let Some(need) = &need {
                            let reason = tool_to_buy_reason(tool, Some(need))?;
                            insert(&mut program["operations"][position], "reason", json!(reason));
                        }
                        continue;
                    }
                    Some(cutter) => {
                        if !contains(&bought, &cutter) {
                            bought.push(cutter);
                        }
                    }
                }
            }
        }
        if !holder_needs_found.is_empty() {
            if let Some(map) = program.as_object_mut() {
                let entry = map.entry("received_holder_needs").or_insert_with(|| json!([]));
                if let Some(list) = entry.as_array_mut() {
                    list.extend(holder_needs_found);
                }
            }
        }
        // An insert cutter cuts with the inserts of the part material group: they are bought with it.
        let geometry = or_obj(get(item(part, "production_body")?, "geometry_data"));
        let configs = or_obj(get(&geometry, "node_configs"));
        let node = item(part, "node")?;
        let config_key = _config_key(&configs, if node.is_null() { None } else { node.as_str() });
        let config = if truthy(get(part, "configuration")) {
            part["configuration"].clone()
        } else {
            or_obj(get(&configs, &config_key))
        };
        let iso = iso_group(&config);
        let mut inserts: Vec<Value> = Vec::new();
        for cutter in &bought {
            if is_dict(get(cutter, "inserts")) {
                let group = get(&or_obj(get(cutter, "inserts")), iso.as_deref().filter(|s| !s.is_empty()).unwrap_or("")).clone();
                inserts.push(get(&or_obj(&group), "purchase").clone());
            }
        }
        // The soft jaw pockets that the job cuts before the setups that sit in them (d2o#2057).
        let placement = get(state, "placement").clone();
        let pockets = jaw_pockets(&program, opt(&placement))?;
        insert(&mut program, "jaw_pockets", Value::Array(pockets.clone()));
        for pocket in &pockets {
            let tool = item(item(pocket, "plan")?, "tool")?;
            if get(tool, "source") == &json!("catalogue") && planning.contains_key(&py_str(get(tool, "catalogue_id"))) {
                bought.push(planning[&py_str(get(tool, "catalogue_id"))].clone());
            }
        }
        let mut purchases = selected_purchases(&bought)?;
        purchases.extend(inserts.into_iter().filter(|entry| truthy(entry) && truthy(get(entry, "catalogue_id"))));
        insert(&mut program, "plan_purchases", Value::Array(purchases));
        programs.push(program);
    }
    Ok(programs)
}

// py: backend/app/services/milling_release_programs.py::frozen_holder_plans @ 415a67982530
/// The choices of tools that the release tries for the frozen plans of the job whose planned tools do not all get an
/// owned holder while they are in the magazine together (d2o#2119).
pub fn frozen_holder_plans(state: &Value, reviews: &IndexMap<i64, Value>) -> ScResult<Vec<HolderPlan>> {
    let store = or_obj(get(state, "store"));
    let has = |key: &str| as_dict(&store).is_some_and(|m| m.contains_key(key));
    if reviews.is_empty() || (!has("cutters") && !has("grip_assemblies")) {
        return Ok(vec![]);
    }
    let mut sorted: Vec<(&i64, &Value)> = reviews.iter().collect();
    sorted.sort_by_key(|(index, _)| **index);
    let mut steps: Vec<(String, Value)> = Vec::new();
    for (index, review) in sorted {
        if get(review, "status") != &json!("ready") {
            continue;
        }
        for step in plan_steps(review)? {
            if item(&step, "status")? == &json!("ready") && truthy(item(&step, "tools")?) {
                steps.push((format!("{index}:{}", py_str(item(&step, "id")?)), step["tools"].clone()));
            }
        }
    }
    let values = holding_values(&crate::milling_job_tooling::planning_store(&store)?)?;
    let mut result = Vec::new();
    for choice in holder_limit_frozen_plans(&steps, &values)? {
        let mut plan: HolderPlan = IndexMap::new();
        for (key, tools) in choice {
            let (index, step) = key.split_once(':').unwrap_or((key.as_str(), ""));
            let index: i64 = index
                .trim()
                .parse()
                .map_err(|_| ScError::value_error(format!("invalid literal for int() with base 10: '{index}'")))?;
            let entry = plan.entry(index).or_insert_with(|| json!({}));
            insert(entry, step, tools);
        }
        result.push(plan);
    }
    Ok(result)
}

// py: backend/app/services/milling_release_programs.py::placement_setups @ 4208488470c1
/// The setups of a part program for the placement: a setup with a through tap and no holding of its own tries the
/// vise, which the release checks for the support height.
pub fn placement_setups(program: &Value) -> ScResult<Vec<Value>> {
    let mut tap_faces: Vec<Value> = Vec::new();
    for path in _toolpaths(program, false)? {
        if truthy(get(&path, "tapping")) {
            let face = item(&path, "face_selector")?.clone();
            if !contains(&tap_faces, &face) {
                tap_faces.push(face);
            }
        }
    }
    Ok(or_list(get(program, "setups"))
        .into_iter()
        .map(|entry| {
            if contains(&tap_faces, get(&entry, "face")) && get(&entry, "holding") == &json!("not_checked") {
                merged(&entry, &json!({"holding": "vise"}))
            } else {
                entry
            }
        })
        .collect())
}

// py: backend/app/services/milling_release_programs.py::jaw_pockets @ b6e2fa5cc001
/// The soft jaw pockets of a complete part program (d2o#2057).
pub fn jaw_pockets(program: &Value, placement: Option<&Value>) -> ScResult<Vec<Value>> {
    let placement = match placement {
        Some(placement) if get(program, "status") == &json!("complete") => placement,
        _ => return Ok(vec![]),
    };
    let setups = placement_setups(program)?;
    let found = crate::milling_placement::job_placements(
        &setups,
        Some(placement),
        get(program, "holding_forces"),
        get(program, "datum_inputs"),
    )?;
    let mut pockets = Vec::new();
    for entry in as_list(item(&found, "placements")?) {
        if get(entry, "status") == &json!("placed")
            && get(entry, "holding") == &json!("soft_jaws")
            && truthy(get(entry, "jaw_toolpath"))
        {
            pockets.push(json!({"rank": get(entry, "rank").clone(), "tool_axis": get(entry, "tool_axis").clone(),
                                "plan": item(item(entry, "soft_jaws")?, "pocket")?.clone(),
                                "toolpath": item(entry, "jaw_toolpath")?.clone()}));
        }
    }
    Ok(pockets)
}

// py: backend/app/services/milling_release_programs.py::received_block @ 54c0e78d9b47
/// Why the job cannot cut with a tool to buy of a frozen plan that the order bought and received (d2o#2128).
pub fn received_block(tool: &Value, store: Option<&Value>) -> ScResult<Option<Value>> {
    let row = {
        let id = get(tool, "catalogue_id");
        if truthy(id) { py_str(id) } else { String::new() }
    };
    let store_value = store.map(or_obj).unwrap_or(json!({}));
    let found = or_list(get(&store_value, "cutters")).into_iter().find(|entry| {
        let id = get(entry, "catalogue_id");
        !row.is_empty() && (if truthy(id) { py_str(id) } else { String::new() }) == row
    });
    let found = match found {
        Some(found) => found,
        None => return Ok(None),
    };
    let store = store.unwrap_or(&NONE);
    let wanted = [py_str(item(&found, "id")?)];
    let plan = crate::milling_job_tooling::plan_job_tools(store, &wanted, None, None)?;
    let condition = match as_list(item(&plan, "conditions")?).first() {
        Some(condition) => condition.clone(),
        None => return Ok(None),
    };
    let free_plan = crate::milling_job_tooling::plan_job_tools(&_without_reservations(store), &wanted, None, None)?;
    let free = as_list(item(&free_plan, "conditions")?).first().cloned();
    let words = tool_words(tool)?;
    let mut chars = words.chars();
    let first = chars.next().ok_or_else(|| ScError::index_error("string index out of range"))?;
    let name = {
        let name = get(&found, "name");
        if truthy(name) { py_str(name) } else { row.clone() }
    };
    let mut out = JsonMap::new();
    out.insert(
        "reason".into(),
        json!(format!(
            "{}{} is in the store ({name}). {}",
            first.to_uppercase(),
            chars.as_str(),
            py_str(item(&condition, "reason")?)
        )),
    );
    if let Some(free) = free.filter(|f| truthy(f) && truthy(get(f, "shank_mm"))) {
        out.insert("holder_need".into(), free);
    }
    Ok(Some(Value::Object(out)))
}

// py: backend/app/services/milling_release_programs.py::market_options @ 8491aefcbb02
/// The qualified catalogue options of every active market row, for a tool to buy of a frozen plan; read once for
/// each build.
pub fn market_options(state: &mut Value) -> ScResult<Vec<Value>> {
    if !as_dict(state).is_some_and(|m| m.contains_key("_market_options")) {
        let catalogue = or_obj(get(state, "catalogue"));
        let mut options = Vec::new();
        if truthy(get(&catalogue, "rows")) {
            let store = crate::milling_job_tooling::planning_store(item(state, "store")?)?;
            options = catalogue_options(
                item(&catalogue, "rows")?,
                &store,
                item(&catalogue, "machines")?,
                item(&catalogue, "materials")?,
            )?;
        }
        insert(state, "_market_options", Value::Array(options));
    }
    Ok(as_list(&state["_market_options"]).to_vec())
}

// py: backend/app/services/milling_release_programs.py::catalogue_like @ 03875da41c6a
/// The catalogue planning cutter (with its purchase) of a tool to buy of a frozen plan (d2o#2118).
pub fn catalogue_like(tool: &Value, cutters: &[Value], need: Option<&Value>) -> ScResult<Option<Value>> {
    let kind = plan_kind(or(get(tool, "tool_type"), get(tool, "category")));
    let size = plan_size(get(tool, "diameter_mm"))?;
    if truthy(get(tool, "catalogue_id")) {
        let wanted = py_str(&tool["catalogue_id"]);
        if let Some(same) = cutters.iter().find(|cutter| {
            is_dict(cutter) && truthy(get(cutter, "purchase_tools")) && py_str(get(cutter, "catalogue_id")) == wanted
        }) {
            return Ok(Some(same.clone()));
        }
    }
    let need = match need {
        Some(need) => need,
        None => return Ok(None),
    };
    let mut found: Vec<&Value> = Vec::new();
    for cutter in cutters {
        if is_dict(cutter)
            && truthy(get(cutter, "purchase_tools"))
            && get(cutter, "source") == &json!("catalogue")
            && py_eq(&plan_kind(or(get(cutter, "category"), get(cutter, "tool_type"))), &kind)
            && py_eq(&plan_size(get(cutter, "diameter_mm"))?, &size)
            && end_mill_fits(cutter, fnum(get(need, "flute_mm"))?, fnum(get(need, "reach_mm"))?)?
        {
            found.push(cutter);
        }
    }
    let mut best: Option<((f64, String), &Value)> = None;
    for cutter in found {
        let reach = end_mill_reach(cutter)?.filter(|r| *r != 0.0).unwrap_or(0.0);
        let id = get(cutter, "catalogue_id");
        let key = (reach, if truthy(id) { py_str(id) } else { String::new() });
        let better = match &best {
            None => true,
            Some((current, _)) => key.0 < current.0 || (key.0 == current.0 && key.1 < current.1),
        };
        if better {
            best = Some((key, cutter));
        }
    }
    Ok(best.map(|(_, cutter)| cutter.clone()))
}

// py: backend/app/services/milling_release_programs.py::_with_laser_blank_setups @ 355fd03aaa00
/// A plate cut by the laser first (d2o#1600): the setups get the workpiece, the reach and the cut regions of the
/// residual steps on the laser blank, for the placement on the table.
/// `milling_cutters`: the list as the caller gives it (the planning cutters with their context), or None.
pub fn _with_laser_blank_setups(part: &Value, program: &mut Value, milling_cutters: Option<crate::milling_hole_methods::CutterList<'_>>, plan: Option<&Value>) -> ScResult<()> {
    let body = item(part, "production_body")?;
    let configs = or_obj(get(&or_obj(get(body, "geometry_data")), "node_configs"));
    if !truthy(get(program, "setups")) {
        return Ok(());
    }
    let node = item(part, "node")?;
    let key = _config_key(&configs, if node.is_null() { None } else { node.as_str() });
    if !is_laser_then_milling(get(&configs, &key)) {
        return Ok(());
    }
    let attempt = (|| -> ScResult<Value> {
        // The frozen plan of a paid order (d2o#2118), else the plan that the code builds now.
        match plan {
            Some(plan) => laser_blank_setups(plan),
            None => laser_blank_setups(&build_machining_route_plan(body, node, milling_cutters)?),
        }
    })();
    let setups = match attempt {
        Ok(setups) => setups,
        // The program keeps the setups of its plan; the placement check decides.
        Err(_) => return Ok(()),
    };
    // Only the setups with a cut, as the program keeps them (``milling_setup_plan.setups_with_steps``).
    let setups = setups_with_steps(&setups, &or_list(get(program, "operations")))?;
    if !setups.is_empty() {
        insert(program, "setups", Value::Array(setups));
    }
    Ok(())
}

// py: backend/app/services/milling_release_programs.py::_travel @ 48f1c20b7cc5
pub fn _travel(travels: &Value, axis: &str) -> ScResult<Option<f64>> {
    let entry = if is_dict(travels) { get(travels, axis) } else { &NONE };
    if !is_dict(entry) {
        return Ok(None);
    }
    let unit = get(entry, "unit");
    if matches!(unit, Value::Array(_) | Value::Object(_)) {
        return Err(ScError::type_error(format!("unhashable type: '{}'", if unit.is_array() { "list" } else { "dict" })));
    }
    let value = get(entry, "value");
    if (unit.is_null() || unit == &json!("mm")) && is_number(value) && py_float(value)? > 0.0 {
        return Ok(Some(py_float(value)?));
    }
    Ok(None)
}

/// A string key of a dict built from a Python value (`str(value)` for a non-string key).
fn key_of(value: &Value) -> String {
    py_str(value)
}

// py: backend/app/services/milling_release_programs.py::_job_plan @ 8735502c73cb
/// `plan_job_tools` of the program's tools, with the tools of the program by assembly id.
pub fn _job_plan(toolpaths: &[Value], store: &Value) -> ScResult<Value> {
    use crate::milling_job_tooling::{cutter_kind, cutter_options, plan_job_tools, planned_assemblies, JOB_BUILD_KINDS};
    let mut by_assembly = JsonMap::new();
    for entry in as_list(item(store, "assemblies")?) {
        by_assembly.insert(key_of(item(entry, "assembly_id")?), item(entry, "cutter_id")?.clone());
    }
    // The planned tools of other open jobs (#1935): the same tool for this job.
    for entry in planned_assemblies(store)? {
        by_assembly.insert(key_of(item(&entry, "assembly_id")?), item(&entry, "cutter_id")?.clone());
    }
    // Every kind that milling_tooling.job_build_entries builds: a chamfer mill and a machine tap too (d2o#2066).
    for entry in cutter_options(store, None, Some(&JOB_BUILD_KINDS))? {
        by_assembly.insert(key_of(item(&entry, "assembly_id")?), item(&entry, "cutter_id")?.clone());
    }
    // A job tool of a store cutter that cannot be built alone now: the program still names it JOB-<cutter>.
    for cutter in as_list(item(store, "cutters")?) {
        if cutter_kind(cutter).is_some_and(|kind| JOB_BUILD_KINDS.contains(&kind.as_str())) {
            let id = item(cutter, "id")?;
            let short: String = py_str(id).chars().take(8).collect::<String>().to_uppercase();
            by_assembly.entry(format!("JOB-{short}")).or_insert_with(|| id.clone());
        }
    }
    let mut used: Vec<Value> = Vec::new();
    for path in toolpaths {
        let assembly = get(&or_obj(get(path, "tool")), "catalog_id").clone();
        if !contains(&used, &assembly) {
            used.push(assembly);
        }
    }
    let mut cutters: Vec<String> = Vec::new();
    for assembly in &used {
        if let Value::String(text) = assembly {
            if let Some(cutter) = by_assembly.get(text) {
                cutters.push(py_str(cutter));
            }
        }
    }
    // The assemblies that the program cut with: a kept shop tool that the program used stays (its cuts were checked).
    let used_set: HashSet<String> = used.iter().filter(|value| truthy(value)).map(py_str).collect();
    let plan = plan_job_tools(store, &cutters, None, Some(&used_set))?;
    let mut out = as_dict(&plan).cloned().unwrap_or_default();
    out.insert("by_assembly".into(), Value::Object(by_assembly));
    out.insert("used".into(), Value::Array(used));
    Ok(Value::Object(out))
}

// py: backend/app/services/milling_release_programs.py::holder_needs @ 053c979ab4f8
/// The straight shanks that the job tooling plan cannot hold together (no free holder or collet).
pub fn holder_needs(programs: &[Value], store: Option<&Value>) -> ScResult<Vec<Value>> {
    let store = match store.filter(|s| truthy(s)) {
        Some(store) => store,
        None => return Ok(vec![]),
    };
    let mut toolpaths = Vec::new();
    for program in programs {
        if get(program, "status") == &json!("complete") {
            toolpaths.extend(_toolpaths(program, true)?);
        }
    }
    if toolpaths.is_empty() {
        return Ok(vec![]);
    }
    // A shank that only waits for a holder of another job (d2o#2076): the job waits for that job, nothing is bought.
    let mut free: Vec<Value> = Vec::new();
    for entry in as_list(item(&_job_plan(&toolpaths, &_without_reservations(store))?, "conditions")?) {
        free.push(item(entry, "cutter_id")?.clone());
    }
    let mut found = Vec::new();
    for entry in as_list(item(&_job_plan(&toolpaths, store)?, "conditions")?) {
        if truthy(get(entry, "shank_mm")) && contains(&free, item(entry, "cutter_id")?) {
            found.push(entry.clone());
        }
    }
    Ok(found)
}

// py: backend/app/services/milling_release_programs.py::_without_reservations @ 5d3554e323ab
/// The store as if no other job kept, built or held a tool.
pub fn _without_reservations(store: &Value) -> Value {
    merged(store, &json!({"reserved": [], "planned": []}))
}

// py: backend/app/services/milling_release_programs.py::held_by_jobs @ 599c064a2d8f
/// The started jobs of other orders that hold a tool or a component that the job tooling plan needs (d2o#2076), and
/// True when the plan fits once they free them.
pub fn held_by_jobs(toolpaths: &[Value], store: Option<&Value>) -> ScResult<(Vec<Value>, bool)> {
    let store_value = store.map(or_obj).unwrap_or(json!({}));
    let owners = or_obj(get(&store_value, "reserved_by"));
    if !truthy(&owners) || toolpaths.is_empty() {
        return Ok((vec![], false));
    }
    let store = store.unwrap_or(&NONE);
    let free = _job_plan(toolpaths, &_without_reservations(store))?;
    let planned_list = crate::milling_job_tooling::planned_assemblies(store)?;
    let mut planned: IndexMap<String, Value> = IndexMap::new();
    for entry in &planned_list {
        for field in _COMPONENTS {
            if truthy(get(entry, field)) {
                planned.insert(key_of(&entry[field]), item(entry, "assembly_id")?.clone());
            }
        }
    }
    let owner_map = as_dict(&owners).cloned().unwrap_or_default();
    let mut blocking: IndexSet<String> = IndexSet::new();
    for tool in as_list(item(&free, "tools")?) {
        for donor in or_list(get(tool, "from_assemblies")) {
            if let Value::String(text) = &donor {
                if owner_map.contains_key(text) {
                    blocking.insert(text.clone());
                }
            }
        }
        for field in _COMPONENTS {
            if let Value::String(text) = get(tool, field) {
                if let Some(assembly) = planned.get(text) {
                    blocking.insert(py_str(assembly));
                }
            }
        }
    }
    let mut names: IndexMap<String, Value> = IndexMap::new();
    for entry in as_list(item(store, "cutters")?) {
        names.insert(key_of(item(entry, "id")?), get(entry, "name").clone());
    }
    let mut cutters: IndexMap<String, Value> = IndexMap::new();
    let mut every = as_list(item(store, "assemblies")?).to_vec();
    every.extend(planned_list.iter().cloned());
    for entry in &every {
        cutters.insert(key_of(item(entry, "assembly_id")?), item(entry, "cutter_id")?.clone());
    }
    let mut jobs: IndexMap<String, Value> = IndexMap::new();
    let mut sorted: Vec<String> = blocking.into_iter().collect();
    sorted.sort();
    for assembly in sorted {
        for operation_id in or_list(owner_map.get(&assembly).unwrap_or(&NONE)) {
            let key = key_of(&operation_id);
            let order_number = get(&or_obj(get(store, "holding_orders")), &key).clone();
            let job = jobs.entry(key).or_insert_with(|| {
                json!({"operation_id": operation_id.clone(), "assemblies": [], "tools": [], "order_number": order_number})
            });
            if let Some(list) = job.get_mut("assemblies").and_then(|v| v.as_array_mut()) {
                list.push(json!(assembly));
            }
            let name = cutters.get(&assembly).and_then(|cutter| names.get(&key_of(cutter))).cloned().unwrap_or(Value::Null);
            if truthy(&name) {
                if let Some(list) = job.get_mut("tools").and_then(|v| v.as_array_mut()) {
                    if !contains(list, &name) {
                        list.push(name);
                    }
                }
            }
        }
    }
    let fits = !jobs.is_empty() && !truthy(item(&free, "conditions")?);
    Ok((jobs.into_values().collect(), fits))
}

// py: backend/app/services/milling_release_programs.py::_legacy_held @ 073a1a4c01a1
/// A refused plan built before d2o#2076 whose holder or collet was not free: it has no `held_by` record.
pub fn _legacy_held(sheet: &Value) -> bool {
    let details = or_obj(get(sheet, "details"));
    let plan = or_obj(get(&details, "magazine_plan"));
    let conditions = or_list(get(&or_obj(get(&details, "approval")), "conditions"));
    get(sheet, "status") == &json!("blocked")
        && !as_dict(&plan).is_some_and(|m| m.contains_key("held_by"))
        && conditions.iter().any(|entry| {
            let text = py_str(entry);
            text.starts_with("tool_magazine:job_tools:") && text.contains("is free in this job")
        })
}

// py: backend/app/services/milling_release_programs.py::job_tool_plan @ f1eafa345c84
/// The job tooling plan of the program's tools, `{assembly_id: tool}`, and the `tool_magazine:job_tools:...`
/// conditions when they cannot be assembled together (#1088).
pub fn job_tool_plan(toolpaths: &[Value], store: Option<&Value>) -> ScResult<(Value, Vec<String>)> {
    let store = match store.filter(|s| truthy(s)) {
        Some(store) => store,
        None => return Ok((json!({}), vec![])),
    };
    for entry in as_list(item(store, "assemblies")?) {
        item(entry, "assembly_id")?;
        item(entry, "cutter_id")?;
    }
    let plan = _job_plan(toolpaths, store)?;
    let by_assembly = or_obj(item(&plan, "by_assembly")?);
    let used = as_list(item(&plan, "used")?).to_vec();
    let mut names: IndexMap<String, Value> = IndexMap::new();
    for entry in as_list(item(store, "cutters")?) {
        names.insert(key_of(item(entry, "id")?), get(entry, "name").clone());
    }
    let mut by_cutter: IndexMap<String, Value> = IndexMap::new();
    for (assembly, cutter) in as_dict(&by_assembly).cloned().unwrap_or_default() {
        if contains(&used, &json!(assembly)) {
            by_cutter.insert(assembly, cutter);
        }
    }
    let mut tools = JsonMap::new();
    for assembly in &used {
        let cutter = match assembly {
            Value::String(text) => by_cutter.get(text).cloned().unwrap_or(Value::Null),
            _ => Value::Null,
        };
        for tool in as_list(item(&plan, "tools")?) {
            if py_eq(item(tool, "cutter_id")?, &cutter) {
                tools.insert(key_of(assembly), tool.clone());
            }
        }
    }
    let mut conditions = Vec::new();
    for entry in as_list(item(&plan, "conditions")?) {
        let cutter = item(entry, "cutter_id")?;
        let name = names.get(&key_of(cutter)).filter(|n| truthy(n)).cloned().unwrap_or_else(|| cutter.clone());
        conditions.push(format!("tool_magazine:job_tools:{}: {}", py_str(&name), py_str(item(entry, "reason")?)));
    }
    Ok((Value::Object(tools), conditions))
}

// py: backend/app/services/milling_release_programs.py::job_tool_conflicts @ 3d650b2b9ad1
pub fn job_tool_conflicts(toolpaths: &[Value], store: Option<&Value>) -> ScResult<Vec<String>> {
    Ok(job_tool_plan(toolpaths, store)?.1)
}

// py: backend/app/services/milling_release_programs.py::_toolpaths @ 3c648e9829b1
/// The toolpaths of a part program; `jaws`: with the soft jaw pockets (the tools of the job), else the part only.
pub fn _toolpaths(program: &Value, jaws: bool) -> ScResult<Vec<Value>> {
    let mut paths = Vec::new();
    for entry in or_list(get(program, "operations")) {
        for path in or_list(get(&entry, "toolpaths")) {
            paths.push(merged(&path, &json!({"setup_rank": get(&entry, "setup_rank").clone()})));
        }
    }
    if jaws {
        // The job cuts a jaw pocket before the setup that sits in it.
        let mut first = Vec::new();
        for entry in or_list(get(program, "jaw_pockets")) {
            first.push(merged(item(&entry, "toolpath")?, &json!({"setup_rank": get(&entry, "rank").clone(), "jaw_pocket": true})));
        }
        first.extend(paths);
        paths = first;
    }
    Ok(paths)
}

// py: backend/app/services/milling_release_programs.py::job_magazine @ 7f2475d6d9a8
/// The magazine plan of the job (#1089).
pub fn job_magazine(state: &Value, programs: &[Value]) -> ScResult<Value> {
    let mut toolpaths = Vec::new();
    for program in programs {
        if get(program, "status") == &json!("complete") {
            toolpaths.extend(_toolpaths(program, true)?);
        }
    }
    let used: Vec<String> = unique(
        toolpaths
            .iter()
            .map(|path| {
                let id = get(&or_obj(get(path, "tool")), "catalog_id").clone();
                if truthy(&id) { py_str(&id) } else { String::new() }
            })
            .collect(),
    )
    .into_iter()
    .filter(|entry| !entry.is_empty())
    .collect();
    if used.is_empty() {
        return Ok(json!({"tools": [], "unload": [], "conditions": []}));
    }
    let store = get(state, "store");
    let (job_tools, conflicts) = job_tool_plan(&toolpaths, opt(store))?;
    if !conflicts.is_empty() {
        // A tool or a holder that a started job of another order holds (d2o#2076): the job waits for that order.
        let (held, fits) = held_by_jobs(&toolpaths, opt(store))?;
        let conflicts = if fits {
            unique(
                held.iter()
                    .map(|job| {
                        let number = get(job, "order_number");
                        format!("{HELD_PREFIX}{}", if truthy(number) { py_str(number) } else { "another order".into() })
                    })
                    .collect(),
            )
        } else {
            conflicts
        };
        return Ok(json!({"tools": [], "unload": [], "conditions": conflicts, "held_by": held}));
    }
    let mut names = JsonMap::new();
    for part in or_list(get(state, "parts")) {
        for tool in or_list(get(&or_obj(get(&or_obj(get(&part, "values")), "snapshot")), "tools")) {
            let key = key_of(item(&tool, "assembly_id")?);
            if !names.contains_key(&key) {
                let name = plain_tool_name(get(&tool, "name")).filter(|n| !n.is_empty());
                names.insert(key, name.map(Value::String).unwrap_or(Value::Null));
            }
        }
    }
    let values = or_obj(get(state, "values"));
    let mounts = or_obj(get(state, "mounts"));
    let magazine = plan_magazine(
        &used,
        &mounts,
        get(&values, "tool_magazine_capacity"),
        &job_tools,
        get(state, "elsewhere"),
        &Value::Object(names),
        get(&values, "tool_changer"),
    )?;
    let missing = no_source_tools(&magazine, opt(store), opt(get(state, "elsewhere")))?;
    if !missing.is_empty() {
        return Ok(json!({"tools": [], "unload": [], "conditions": missing}));
    }
    Ok(magazine)
}

// py: backend/app/services/milling_release_programs.py::no_source_tools @ 6e259886837d
/// `tool_magazine:no_source:<tool>` for each tool that the plan loads but that no assembly is and no build makes.
pub fn no_source_tools(magazine: &Value, store: Option<&Value>, elsewhere: Option<&Value>) -> ScResult<Vec<String>> {
    let mut known: Vec<Value> = Vec::new();
    for entry in or_list(get(&store.map(or_obj).unwrap_or(json!({})), "assemblies")) {
        known.push(item(&entry, "assembly_id")?.clone());
    }
    if let Some(map) = elsewhere.filter(|e| truthy(e)).and_then(as_dict) {
        known.extend(map.keys().map(|k| json!(k)));
    }
    let mut found = Vec::new();
    for tool in or_list(get(magazine, "tools")) {
        if get(&tool, "action") == &json!("load") && !contains(&known, item(&tool, "assembly_id")?) {
            let name = get(&tool, "name");
            let name = if truthy(name) { py_str(name) } else { py_str(item(&tool, "assembly_id")?) };
            found.push(format!("tool_magazine:no_source:{name}"));
        }
    }
    Ok(found)
}

// py: backend/app/services/milling_release_programs.py::_tool_records @ 8ec973a94464
/// The SubCAD scope record of each assembly of the job, with the measured length of a mounted tool.
pub fn _tool_records(state: &Value) -> ScResult<Value> {
    let mut records = JsonMap::new();
    for part in or_list(get(state, "parts")) {
        for tool in or_list(get(&or_obj(get(&or_obj(get(&part, "values")), "snapshot")), "tools")) {
            let key = key_of(item(&tool, "assembly_id")?);
            records.entry(key).or_insert_with(|| Value::Object(as_dict(&tool).cloned().unwrap_or_default()));
        }
    }
    if let Some(mounts) = as_dict(&or_obj(get(state, "mounts"))) {
        for (assembly, row) in mounts {
            if records.contains_key(assembly) && truthy(get(row, "measured_length_mm")) {
                if let Some(record) = records.get_mut(assembly) {
                    insert(record, "measured_length_mm", row["measured_length_mm"].clone());
                }
            }
        }
    }
    Ok(Value::Object(records))
}

/// `[float(value) for value in values or default]`.
fn floats_or(values: &Value, default: [f64; 2]) -> ScResult<Vec<f64>> {
    if truthy(values) {
        as_list(values).iter().map(py_float).collect()
    } else {
        Ok(default.to_vec())
    }
}

fn index_f(values: &[f64], index: usize) -> ScResult<f64> {
    values.get(index).copied().ok_or_else(|| ScError::index_error("list index out of range"))
}

/// Python `min(values)` / `max(values)` of floats (ValueError when empty).
fn fmin(values: &[f64]) -> ScResult<f64> {
    let mut best: Option<f64> = None;
    for value in values {
        if best.map_or(true, |b| *value < b) {
            best = Some(*value);
        }
    }
    best.ok_or_else(|| ScError::value_error("min() arg is an empty sequence"))
}
fn fmax(values: &[f64]) -> ScResult<f64> {
    let mut best: Option<f64> = None;
    for value in values {
        if best.map_or(true, |b| *value > b) {
            best = Some(*value);
        }
    }
    best.ok_or_else(|| ScError::value_error("max() arg is an empty sequence"))
}

// py: backend/app/services/milling_release_programs.py::jaw_placement @ 81f8c5fd8652
/// The placement of the soft jaw pocket setup (d2o#2057): the two jaw blanks on the vise of the part setup that sits
/// in them, closed on the spacer; the pocket is cut from the top. Table frame, as `milling_placement.table_view`.
pub fn jaw_placement(jaw: &Value, placement: &Value) -> ScResult<Value> {
    let plan = item(jaw, "plan")?;
    let jaw_box = item(plan, "jaw_box_mm")?;
    let centre = floats_or(get(placement, "center_mm"), [0.0, 0.0])?;
    let offset = floats_or(get(plan, "offset_mm"), [0.0, 0.0])?;
    let middle = [
        py_round(index_f(&centre, 0)? + index_f(&offset, 0)?, 1),
        py_round(index_f(&centre, 1)? + index_f(&offset, 1)?, 1),
    ];
    let outline = or_list(get(plan, "outline_mm"));
    let mut xs = Vec::new();
    let mut ys = Vec::new();
    for point in &outline {
        xs.push(py_float(at(point, 0)?)?);
    }
    for point in &outline {
        ys.push(py_float(at(point, 1)?)?);
    }
    if xs.is_empty() {
        xs.push(0.0);
    }
    if ys.is_empty() {
        ys.push(0.0);
    }
    let vise = or_obj(get(&or_obj(get(placement, "view")), "vise"));
    let jaws = or_obj(get(placement, "soft_jaws"));
    let b = |key: &str| -> ScResult<f64> { py_float(item(jaw_box, key)?) };
    let mut view = JsonMap::new();
    view.insert(
        "workpiece_mm".into(),
        json!([num_f(py_round(middle[0] + b("x_min")?, 1)), num_f(py_round(middle[0] + b("x_max")?, 1)),
               num_f(py_round(middle[1] + b("y_min")?, 1)), num_f(py_round(middle[1] + b("y_max")?, 1))]),
    );
    view.insert(
        "cut_regions".into(),
        json!([{"box_mm": [num_f(py_round(middle[0] + fmin(&xs)?, 1)), num_f(py_round(middle[0] + fmax(&xs)?, 1)),
                           num_f(py_round(middle[1] + fmin(&ys)?, 1)), num_f(py_round(middle[1] + fmax(&ys)?, 1))],
                "divisible": true}]),
    );
    view.insert("soft_jaws".into(), jaws.clone());
    if truthy(&vise) {
        view.insert("vise".into(), vise.clone());
    }
    let solids = crate::milling_soft_jaws::jaw_solids(plan, &crate::milling_holding_solids::HARDWARE_DEFAULTS)?;
    view.insert("solids".into(), Value::Array(solids));
    let mut out = JsonMap::new();
    out.insert("status".into(), json!("placed"));
    out.insert("holding".into(), json!("jaw_blanks"));
    out.insert("rank".into(), get(placement, "rank").clone());
    out.insert("face".into(), json!(">Z"));
    out.insert("tool_axis".into(), json!("+Z"));
    out.insert("item_ids".into(), Value::Array(or_list(get(placement, "item_ids"))));
    out.insert("rotation_deg".into(), json!(0));
    out.insert("center_mm".into(), json!([num_f(middle[0]), num_f(middle[1])]));
    out.insert("slot".into(), get(placement, "slot").clone());
    out.insert("clampings".into(), json!([]));
    out.insert("soft_jaws".into(), jaws);
    // The blanks are as high as the vise jaws: their top is the vise top.
    out.insert("stock_top_mm".into(), get(&vise, "height_mm").clone());
    out.insert("view".into(), Value::Object(view));
    Ok(Value::Object(out))
}

/// `round(max(p[i]) - min(p[i]), 3)` for x, y and z of the replayed positions.
fn span_of(replayed: &Value) -> ScResult<Value> {
    let mut positions: Vec<Vec<f64>> = Vec::new();
    for entry in as_list(item(replayed, "positions")?) {
        let position = item(entry, "position")?;
        positions.push(as_list(position).iter().map(py_float).collect::<ScResult<Vec<f64>>>()?);
    }
    let mut out = JsonMap::new();
    for (i, axis) in ["x", "y", "z"].iter().enumerate() {
        let mut values = Vec::new();
        for p in &positions {
            values.push(index_f(p, i)?);
        }
        let high = fmax(&values)?;
        let low = fmin(&values)?;
        out.insert(axis.to_string(), num_f(py_round(high - low, 3)));
    }
    Ok(Value::Object(out))
}

/// `nc["replay"]`, `nc["replay_failures"]` (it pops `expected` and `expected_taps`) and `nc["span_mm"]`.
fn with_replay(nc: &mut Value) -> ScResult<()> {
    let text = py_str(item(nc, "text")?);
    let replayed = crate::milling_nc_post::replay(&text)?;
    let mut kept = JsonMap::new();
    for key in REPLAY_KEYS {
        kept.insert(key.into(), item(&replayed, key)?.clone());
    }
    insert(nc, "replay", Value::Object(kept));
    let map = nc.as_object_mut().ok_or_else(|| ScError::type_error("the NC file is no dict"))?;
    let expected = map.shift_remove("expected").ok_or_else(|| ScError::key_error("'expected'"))?;
    let cutting = py_float(map.get("cutting_seconds").ok_or_else(|| ScError::key_error("'cutting_seconds'"))?)?;
    let taps = map.shift_remove("expected_taps").ok_or_else(|| ScError::key_error("'expected_taps'"))?;
    let failures = crate::milling_nc_post::replay_matches(
        as_list(&expected),
        &replayed,
        cutting,
        if taps.is_null() { None } else { Some(as_list(&taps)) },
    )?;
    insert(nc, "replay_failures", json!(failures));
    let span = span_of(&replayed)?;
    insert(nc, "span_mm", span);
    Ok(())
}

// py: backend/app/services/milling_release_programs.py::_jaw_setup @ 7d1af8f2c48d
/// (the NC file of the soft jaw pocket setup, its holding clearance check) (d2o#2057).
pub fn _jaw_setup(
    jaw: &Value,
    placement: &Value,
    index: usize,
    count: usize,
    number: Option<i64>,
    title: &str,
    dialect: &str,
    mounts: &Value,
    records: &Value,
    retract: f64,
    work_offset: Option<String>,
) -> ScResult<(Value, Value)> {
    use crate::milling_holding_solids::{hardware_top, holding_clearance, lift_rapids};
    let plan = item(jaw, "plan")?;
    let place = jaw_placement(jaw, placement)?;
    let solids = as_list(item(item(&place, "view")?, "solids")?).to_vec();
    let mut frame_box = JsonMap::new();
    for (key, value) in as_dict(item(plan, "jaw_box_mm")?).cloned().unwrap_or_default() {
        frame_box.insert(key, num_f(py_float(&value)?));
    }
    let frame_box = Value::Object(frame_box);
    let setup = json!({"axis": [0, 0, 1], "rank": get(jaw, "rank").clone(), "first": -1,
                       "toolpaths": [item(jaw, "toolpath")?.clone()]});
    let top = hardware_top(&solids)?.filter(|t| *t != 0.0).unwrap_or(0.0);
    let safe = (if 0.0 > top { 0.0 } else { top }) + retract;
    let setup = lift_rapids(&setup, &frame_box, 0, &solids, safe, records)?;
    let clearance = holding_clearance(&setup, &frame_box, 0, &solids, records, Some(safe))?;
    let target = index + 2;
    let gap = fnum(get(plan, "jaw_gap_mm"))?;
    let lines = vec![
        format!("SOFT JAW POCKET FOR SETUP {target}"),
        "X0 Y0 AT THE MIDDLE OF THE TWO JAW BLANKS, Z0 ON THE JAW TOP".to_string(),
        format!("PUT A {} MM SPACER BETWEEN THE JAWS", sc_py::py_format("g", gap)?),
    ];
    let mut nc = crate::milling_nc_post::post_setup(
        &nc_setup(&setup)?,
        &PostArgs {
            index,
            count,
            frame_box: frame_box.clone(),
            mounts: mounts.clone(),
            program_number: number,
            title: format!("{title} S{} JAWS", index + 1),
            dialect: dialect.to_string(),
            rotation_deg: json!(0),
            min_clearance: Some(safe),
            datum_lines: Some(lines),
            work_offset,
            shift: None,
        },
    )?;
    with_replay(&mut nc)?;
    insert(&mut nc, "program_number", number.map(|n| json!(n)).unwrap_or(Value::Null));
    insert(&mut nc, "placement", place.clone());
    insert(&mut nc, "clamp_change", json!(false));
    insert(&mut nc, "datum", Value::Null);
    let paths: Vec<Value> = as_list(item(&setup, "toolpaths")?)
        .iter()
        .map(|path| json!({"operation": "soft_jaw_pocket", "tool": get(&or_obj(get(path, "tool")), "catalog_id").clone()}))
        .collect();
    insert(&mut nc, "toolpaths", Value::Array(paths));
    let tool = or_obj(get(plan, "tool"));
    let jaws = item(&place, "soft_jaws")?.clone();
    let mut tool_out = JsonMap::new();
    for key in ["assembly_id", "name", "diameter_mm", "source"] {
        tool_out.insert(key.into(), get(&tool, key).clone());
    }
    let mut pocket = JsonMap::new();
    pocket.insert("for_setup".into(), json!(target));
    for key in ["outline_mm", "depth_mm", "pocket_size_mm", "clearance_mm", "jaw_gap_mm", "open_ends", "reliefs"] {
        pocket.insert(key.into(), get(plan, key).clone());
    }
    pocket.insert("blank_mm".into(), get(&jaws, "blank_mm").clone());
    pocket.insert("count".into(), get(&jaws, "count").clone());
    pocket.insert("material".into(), get(&jaws, "material").clone());
    pocket.insert("tool".into(), Value::Object(tool_out));
    pocket.insert("seconds".into(), get(plan, "seconds").clone());
    pocket.insert("assumed".into(), Value::Array(or_list(get(plan, "assumed"))));
    insert(&mut nc, "jaw_pocket", Value::Object(pocket));
    Ok((nc, clearance))
}

// py: backend/app/services/milling_release_programs.py::post_part @ 58e274d4fa21
/// The NC files and the release checks of one part. A check that is not `pass` is a condition.
pub fn post_part(program: &Value, title: &str, state: &Value, numbers: Option<&[i64]>) -> ScResult<Value> {
    let mut posted = _post_part(program, title, state, numbers)?;
    let matched = or_obj(get(item(&posted, "checks")?, "plan_match"));
    if get(&matched, "result") != &json!("pass") {
        let mut conditions = vec![format!("plan_match:{}", py_str(get(&matched, "result")))];
        conditions.extend(as_list(item(&posted, "conditions")?).iter().map(py_str));
        insert(&mut posted, "conditions", json!(unique(conditions)));
    }
    if truthy(item(&posted, "conditions")?) {
        let changed = review_changed_conditions(program)?;
        if !changed.is_empty() {
            // A step that the review refuses after the order and that the quote did not freeze as "Not needed".
            let mut conditions = changed;
            conditions.extend(as_list(&posted["conditions"]).iter().map(py_str));
            insert(&mut posted, "conditions", json!(unique(conditions)));
        }
    }
    Ok(posted)
}

/// `{"result": "fail", "reason": text}` of a `PostError` and its check name (`str(exc).split(":")[0]`).
fn post_failure(checks: &mut JsonMap<String, Value>, text: &str) -> Value {
    let name = text.split(':').next().unwrap_or("").to_string();
    checks.insert(name, json!({"result": "fail", "reason": text}));
    json!({"checks": Value::Object(checks.clone()), "setups": [], "conditions": [text]})
}

// py: backend/app/services/milling_release_programs.py::_post_part @ d8e93159ae67
pub fn _post_part(program: &Value, title: &str, state: &Value, numbers: Option<&[i64]>) -> ScResult<Value> {
    use crate::milling_holding_solids::{hardware_top, holding_clearance, lift_rapids};
    use crate::milling_nc_post::{axis_name, group_setups, post_setup, DIALECTS};
    let mut checks: JsonMap<String, Value> = JsonMap::new();
    let matched = get(program, "plan_match");
    checks.insert(
        "plan_match".into(),
        if truthy(matched) {
            matched.clone()
        } else {
            json!({"result": "not_checked", "reason": "The milling plan was made without the machining review."})
        },
    );
    if get(program, "status") != &json!("complete") {
        let failed: Vec<Value> = or_list(get(program, "operations"))
            .iter()
            .filter(|entry| get(entry, "status") != &json!("ready"))
            .map(|entry| json!({"label": get(entry, "label").clone(), "reason": get(entry, "reason").clone()}))
            .take(20)
            .collect();
        let reason = get(program, "reason");
        checks.insert(
            "program_complete".into(),
            json!({"result": "fail",
                   "reason": if truthy(reason) { reason.clone() } else { json!("The milling plan has no toolpath for every operation.") },
                   "failed_operations": failed}),
        );
        return Ok(json!({"checks": Value::Object(checks), "setups": [], "conditions": ["program_complete:fail"]}));
    }
    checks.insert("program_complete".into(), json!({"result": "pass"}));
    let toolpaths = _toolpaths(program, false)?;
    let magazine = match get(state, "magazine") {
        Value::Null => job_magazine(state, std::slice::from_ref(program))?,
        found => found.clone(),
    };
    if truthy(item(&magazine, "conditions")?) {
        let conditions = as_list(&magazine["conditions"]).to_vec();
        checks.insert("tool_magazine".into(),
                      json!({"result": "fail", "reason": conditions[0].clone(), "conflicts": conditions.clone()}));
        return Ok(json!({"checks": Value::Object(checks), "setups": [], "conditions": conditions}));
    }
    let mounts = planned_mounts(&magazine)?;
    // Where the workpiece and its clamps go on the table of the job's mill (#1180, milling_placement).
    let placement_inputs = get(state, "placement");
    let mut placed = crate::milling_placement::job_placements(
        &placement_setups(program)?,
        opt(placement_inputs),
        get(program, "holding_forces"),
        get(program, "datum_inputs"),
    )?;
    if let Some(list) = placed.get_mut("placements").and_then(|v| v.as_array_mut()) {
        for entry in list.iter_mut() {
            if let Some(map) = entry.as_object_mut() {
                map.shift_remove("jaw_toolpath");
            }
        }
    }
    let placements = item(&placed, "placements")?.clone();
    let mut by_axis: IndexMap<String, Value> = IndexMap::new();
    for entry in as_list(&placements) {
        if truthy(get(entry, "tool_axis")) {
            by_axis.insert(key_of(&entry["tool_axis"]), entry.clone());
        }
    }
    // The soft jaw pocket of a setup in soft jaws: its own setup just before it (d2o#2057).
    let mut jaws: IndexMap<String, Value> = IndexMap::new();
    for entry in or_list(get(program, "jaw_pockets")) {
        jaws.insert(key_of(item(&entry, "tool_axis")?), entry.clone());
    }
    let grouped: ScResult<(Vec<Value>, Vec<(&str, Value)>)> = (|| {
        let setups: Vec<Value> = group_setups(&toolpaths)?.iter().map(setup_value).collect();
        if setups.is_empty() {
            return Err(crate::milling_nc_post::post_error("program_complete:no_toolpaths"));
        }
        let mut sequence: Vec<(&str, Value)> = Vec::new();
        for setup in &setups {
            let name = axis_name(axis_of(setup)?)?;
            let placement = by_axis.get(name).cloned().unwrap_or(json!({}));
            if get(&placement, "holding") == &json!("soft_jaws") && jaws.contains_key(name) {
                sequence.push(("jaw", jaws[name].clone()));
            }
            sequence.push(("part", setup.clone()));
        }
        if sequence.len() > 6 {
            return Err(crate::milling_nc_post::post_error("toolpath_frame:more_than_six_setups"));
        }
        Ok((setups, sequence))
    })();
    let (setups, sequence) = match grouped {
        Ok(found) => found,
        Err(error) if error.is_custom("PostError") => return Ok(post_failure(&mut checks, error.message())),
        Err(error) => return Err(error),
    };
    checks.insert("toolpath_frame".into(), json!({"result": "pass"}));
    let mut records = _tool_records(state)?;
    for entry in jaws.values() {
        let tool = item(item(&entry, "plan")?, "tool")?;
        let key = py_str(item(tool, "assembly_id")?);
        if let Some(map) = records.as_object_mut() {
            map.entry(key).or_insert_with(|| Value::Object(as_dict(tool).cloned().unwrap_or_default()));
        }
    }
    let retract = {
        let values = or_obj(get(&or_obj(placement_inputs), "values"));
        let value = get(&values, "retract_clearance_mm");
        if truthy(value) { py_float(value)? } else { 10.0 }
    };
    // How each setup finds its work zero (#433): the surface for X, Y and Z, the value to set and the datum checks.
    let mut datum_setups = Vec::new();
    for setup in &setups {
        let rank = get(setup, "rank");
        datum_setups.push(json!({"rank": if rank != &json!(99) { rank.clone() } else { Value::Null },
                                 "axis": item(setup, "axis")?.clone()}));
    }
    let machine_values = or_obj(get(state, "machine_values"));
    let stylus = machine_value(&machine_values, "stylus_reach_mm");
    let touch = touch_tool(&machine_values)?;
    let mut datums = plan_datums(&datum_setups, get(program, "datum_inputs"), &placements, get(state, "datum_limit"), &stylus, &touch)?;
    let ready = item(&datums, "status")? == &json!("ready");
    // The work offset of each NC file (docs/VISE_STATION.md): a vise zero setup the station offset with its G52 shift,
    // every other setup (a soft jaw pocket setup too) the next offset that is left.
    let entry_count = if ready { as_list(item(&datums, "setups")?).len() } else { setups.len() };
    let mut kinds: Vec<Option<usize>> = Vec::new();
    let mut next_entry = 0usize;
    for (kind, _) in &sequence {
        if *kind == "part" {
            if next_entry >= entry_count {
                return Err(ScError::custom("StopIteration", ""));
            }
            kinds.push(Some(next_entry));
            next_entry += 1;
        } else {
            kinds.push(None);
        }
    }
    let entry_at = |datums: &Value, index: usize| -> Value {
        if ready { as_list(get(datums, "setups")).get(index).cloned().unwrap_or(Value::Null) } else { Value::Null }
    };
    let mut zeros = Vec::new();
    for kind in &kinds {
        let entry = kind.map(|i| entry_at(&datums, i)).unwrap_or(Value::Null);
        zeros.push(if truthy(&entry) && get(&entry, "zero") == &json!("vise") { get(&entry, "work_offset").clone() } else { Value::Null });
    }
    let offsets = assign_offsets(&zeros)?;
    for (kind, offset) in kinds.iter().zip(offsets.iter()) {
        let index = match kind {
            Some(index) if ready => *index,
            _ => continue,
        };
        // The entries are the datum plan's own: the touch check and the sheet read the same offsets.
        let entry = &mut datums["setups"][index];
        let rename = |target: &mut Value| -> ScResult<()> {
            let old_value = get(target, "work_offset");
            let old = if truthy(old_value) { py_str(old_value) } else { String::new() };
            let summary_value = get(target, "summary");
            let summary = if truthy(summary_value) { py_str(summary_value) } else { String::new() };
            let offset_text = match offset {
                Value::String(text) => text.clone(),
                other => {
                    return Err(ScError::type_error(format!(
                        "unsupported operand type(s) for +: '{}' and 'str'",
                        if other.is_null() { "NoneType" } else { "object" }
                    )))
                }
            };
            insert(target, "work_offset", offset.clone());
            let rest: String = summary.chars().skip(old.chars().count()).collect();
            insert(target, "summary", json!(format!("{offset_text}{rest}")));
            Ok(())
        };
        if truthy(entry) {
            rename(entry)?;
        }
        let fallback = entry.get_mut("touch_fallback");
        if let Some(fallback) = fallback {
            if truthy(fallback) {
                rename(fallback)?;
            }
        }
    }
    let datum_entries: Vec<Value> = if ready {
        as_list(&datums["setups"]).to_vec()
    } else {
        vec![Value::Null; setups.len()]
    };
    let mut posted: Vec<Value> = Vec::new();
    let mut failures: Vec<String> = Vec::new();
    let mut clearances: Vec<Value> = Vec::new();
    let mut jaw_checks: Vec<(usize, Value)> = Vec::new();
    let values_of_state = or_obj(item(state, "values")?);
    let dialect = {
        let value = get(&values_of_state, "nc_dialect");
        if truthy(value) { py_str(value) } else { ASSUMED_DIALECT.to_string() }
    };
    let mut part_index: i64 = -1;
    let count = sequence.len();
    let entry_of = |index: i64| -> ScResult<Value> {
        datum_entries.get(index as usize).cloned().ok_or_else(|| ScError::index_error("list index out of range"))
    };
    for (index, (kind, setup)) in sequence.iter().enumerate() {
        let number = numbers.filter(|n| !n.is_empty()).and_then(|n| n.get(index).copied());
        let offset_text = match &offsets.get(index).cloned().unwrap_or(Value::Null) {
            Value::String(text) => Some(text.clone()),
            _ => None,
        };
        if *kind == "jaw" {
            let place = by_axis.get(&key_of(item(setup, "tool_axis")?)).cloned().filter(truthy).unwrap_or(json!({}));
            let made = _jaw_setup(setup, &place, index, count, number, title, &dialect, &mounts, &records, retract, offset_text);
            let (nc, clearance) = match made {
                Ok(found) => found,
                Err(error) if error.is_custom("PostError") => return Ok(post_failure(&mut checks, error.message())),
                Err(error) => return Err(error),
            };
            clearances.push(with_setup(index + 1, &clearance));
            let jaw_check = get(item(setup, "plan")?, "checks");
            jaw_checks.push((index + 1, if truthy(jaw_check) { jaw_check.clone() } else { json!({}) }));
            failures.extend(as_list(item(&nc, "replay_failures")?).iter().map(py_str));
            posted.push(nc);
            continue;
        }
        part_index += 1;
        let mut setup = setup.clone();
        let axis = axis_of(&setup)?;
        let placement = by_axis.get(axis_name(axis)?).cloned();
        let placed_ok = placement.as_ref().is_some_and(|p| get(p, "status") == &json!("placed"));
        let rotation = if placed_ok { py_int_of(item(placement.as_ref().unwrap(), "rotation_deg")?)? } else { 0 };
        let stock_box = item(program, "stock_box")?.clone();
        if placement.as_ref().map_or(0, |p| or_list(get(p, "clampings")).len()) == 2 {
            // Two clampings: the cuts under the first clamps run after the clamp change (M00, #1180).
            match split_setup(&setup, &stock_box, placement.as_ref().unwrap(), &records) {
                Ok(split) => setup = split,
                Err(error) if error.is_custom("SplitError") => {
                    checks.insert("workholding_placement".into(),
                                  json!({"result": "fail", "reason": error.message(), "setup": index + 1}));
                    return Ok(json!({"checks": Value::Object(checks), "setups": [], "placements": placements,
                                     "conditions": [error.message()]}));
                }
                Err(error) => return Err(error),
            }
        }
        // The clamps and the vise as solids: the rapids go over them at the safe plane, and every move of the tool
        // (cutter, shank, holder) is checked against them.
        let solids: Vec<Value> = if placed_ok {
            or_list(get(&or_obj(get(placement.as_ref().unwrap(), "view")), "solids"))
        } else {
            vec![]
        };
        let top = hardware_top(&solids)?;
        let safe = top.map(|t| t + retract);
        if !solids.is_empty() {
            let safe_z = safe.ok_or_else(|| ScError::type_error("unsupported operand type(s) for +: 'NoneType' and 'float'"))?;
            setup = lift_rapids(&setup, &stock_box, rotation, &solids, safe_z, &records)?;
            let clearance = holding_clearance(&setup, &stock_box, rotation, &solids, &records, safe)?;
            clearances.push(with_setup(index + 1, &clearance));
        }
        let datum_entry = entry_of(part_index)?;
        let mut datum_lines = nc_comment_lines(&datum_entry)?;
        let toolpaths_of_setup = as_list(item(&setup, "toolpaths")?).to_vec();
        if toolpaths_of_setup.iter().any(|path| truthy(get(path, "tapping")))
            && placement.as_ref().is_some_and(|p| get(p, "holding") == &json!("vise"))
        {
            let mut lines = or_list(&datum_lines);
            lines.push(json!("KEEP VISE PARALLELS CLEAR OF THREAD HOLE EXITS"));
            datum_lines = Value::Array(lines);
        }
        let shift = if get(&datum_entry, "zero") == &json!("vise") { opt(get(&datum_entry, "shift")).cloned() } else { None };
        let made = post_setup(
            &nc_setup(&setup)?,
            &PostArgs {
                index,
                count,
                frame_box: stock_box.clone(),
                mounts: mounts.clone(),
                program_number: number,
                title: format!("{title} S{}", index + 1),
                dialect: dialect.clone(),
                rotation_deg: json!(rotation),
                min_clearance: safe,
                datum_lines: if datum_lines.is_null() { None } else { Some(as_list(&datum_lines).iter().map(py_str).collect()) },
                work_offset: offset_text.clone(),
                shift,
            },
        );
        let mut nc = match made {
            Ok(nc) => nc,
            Err(error) if error.is_custom("PostError") => return Ok(post_failure(&mut checks, error.message())),
            Err(error) => return Err(error),
        };
        with_replay(&mut nc)?;
        insert(&mut nc, "program_number", number.map(|n| json!(n)).unwrap_or(Value::Null));
        let mut tap_holes: Vec<Value> = Vec::new();
        for path in &toolpaths_of_setup {
            if truthy(get(path, "tapping")) {
                let hole = item(item(path, "tapping")?, "hole_id")?.clone();
                if !contains(&tap_holes, &hole) {
                    tap_holes.push(hole);
                }
            }
        }
        if let Some(place) = placement.as_ref().filter(|p| !tap_holes.is_empty() && truthy(p) && placed_ok) {
            // A tap cannot cut its own pilot hole in a table, vise bed, or sub-plate.
            // The pilot drill point also needs exit clearance.
            let height = py_float(item(item(&nc, "stock_size_mm")?, "z")?)?;
            let mut support_depth: Option<f64> = opt(get(place, "stock_top_mm")).map(py_float).transpose()?;
            let holding = item(place, "holding")?;
            if holding == &json!("vise") {
                support_depth = Some(height + fnum(get(place, "parallels_mm"))?);
            } else if holding == &json!("sub_plate") {
                support_depth = Some(height);
            }
            for path in &toolpaths_of_setup {
                if !truthy(get(path, "tapping")) && !contains(&tap_holes, get(path, "pilot_hole_id")) {
                    continue;
                }
                let zero = py_float(at(item(&nc, "origin_setup_frame")?, 2)?)?;
                let mut lowest: Option<f64> = None;
                for step in as_list(item(path, "moves")?) {
                    if !truthy(get(step, "position")) {
                        continue;
                    }
                    let position = as_list(&step["position"]);
                    let mut dot = 0.0;
                    for (k, v) in axis.iter().enumerate() {
                        if let Some(w) = position.get(k) {
                            dot += *v as f64 * py_float(w)?;
                        }
                    }
                    if lowest.map_or(true, |l| dot < l) {
                        lowest = Some(dot);
                    }
                }
                let depth = zero - lowest.ok_or_else(|| ScError::value_error("min() arg is an empty sequence"))?;
                if depth >= height && support_depth.map_or(true, |s| depth >= s - 0.001) {
                    clearances.push(json!({"setup": index + 1, "result": "fail",
                                           "reason": "The tap or pilot drill needs clearance below the hole at its exit."}));
                    break;
                }
            }
        }
        insert(&mut nc, "placement", placement.clone().unwrap_or(Value::Null));
        insert(&mut nc, "clamp_change", json!(truthy(get(&setup, "clamp_change"))));
        insert(&mut nc, "datum", datum_entry.clone());
        // How far the material face of the setup is below the stock face (Z0): the faces that the earlier setups
        // machined (``setup_start_box``). The reach check counts from that face.
        let rank = get(&setup, "rank");
        let start = crate::milling_setup_stock::setup_start_box(
            opt(get(program, "datum_inputs")),
            if is_int(rank) { Some(py_int_of(rank)?) } else { None },
            Some(&stock_box),
        )?;
        let axis_f: Vec<f64> = axis.iter().map(|v| *v as f64).collect();
        let offset = match start.filter(truthy) {
            Some(start) => crate::milling_setup_stock::box_top(&stock_box, &axis_f)? - crate::milling_setup_stock::box_top(&start, &axis_f)?,
            None => 0.0,
        };
        insert(&mut nc, "material_offset_mm", num_f(py_round(if 0.0 > offset { 0.0 } else { offset }, 4)));
        let mut paths = Vec::new();
        for path in &toolpaths_of_setup {
            if truthy(get(path, "clamp_change")) {
                continue;
            }
            let mut entry = JsonMap::new();
            entry.insert("operation".into(), get(path, "operation").clone());
            entry.insert("tool".into(), get(&or_obj(get(path, "tool")), "catalog_id").clone());
            entry.insert("target_comparison".into(), get(path, "target_comparison").clone());
            entry.insert("collision_check".into(), get(path, "collision_check").clone());
            if truthy(get(path, "clamping")) {
                entry.insert("clamping".into(), path["clamping"].clone());
            }
            paths.push(Value::Object(entry));
        }
        insert(&mut nc, "toolpaths", Value::Array(paths));
        failures.extend(as_list(item(&nc, "replay_failures")?).iter().map(py_str));
        posted.push(nc);
    }
    checks.insert("tool_magazine".into(), json!({"result": "pass"}));
    let mut depths = JsonMap::new();
    for nc in &posted {
        for tool in as_list(item(nc, "tools")?) {
            // The deepest cut below the material face of the setup, the face that the collision check starts from.
            let raw = fnum(get(tool, "depth_mm"))? - fnum(get(nc, "material_offset_mm"))?;
            let depth = if 0.0 > raw { 0.0 } else { raw };
            let key = key_of(item(tool, "assembly_id")?);
            let current = depths.get(&key).map(py_float).transpose()?.unwrap_or(0.0);
            depths.insert(key, num_f(py_round(if depth > current { depth } else { current }, 3)));
        }
    }
    let travels = item(state, "travels")?;
    checks.insert(
        "tool_reach".into(),
        reach_check(&Value::Object(depths), &records, _travel(travels, "z")?, get(state, "values"))?,
    );
    let shown: Vec<String> = failures.iter().take(10).cloned().collect();
    checks.insert("independent_nc_replay".into(),
                  json!({"result": if failures.is_empty() { "pass" } else { "fail" }, "failures": shown}));
    let maximum = fnum(get(&values_of_state, "maximum_spindle_speed_rpm"))?;
    let mut top: Option<(f64, Value)> = None;
    for nc in &posted {
        let value = item(item(nc, "replay")?, "max_spindle_rpm")?.clone();
        let number = py_float(&value)?;
        if top.as_ref().map_or(true, |(best, _)| number > *best) {
            top = Some((number, value));
        }
    }
    let (top_rpm, top_value) = top.ok_or_else(|| ScError::value_error("max() arg is an empty sequence"))?;
    checks.insert(
        "spindle_limits".into(),
        if maximum != 0.0 && top_rpm <= maximum {
            json!({"result": "pass", "maximum_rpm": top_value})
        } else {
            json!({"result": "fail", "maximum_rpm": top_value,
                   "machine_maximum_rpm": if maximum != 0.0 { num_f(maximum) } else { Value::Null }})
        },
    );
    let mut axis_travel: Vec<(&str, Option<f64>)> = Vec::new();
    for axis in ["x", "y", "z"] {
        axis_travel.push((axis, _travel(travels, axis)?));
    }
    if axis_travel.iter().all(|(_, t)| t.is_some_and(|v| v != 0.0)) {
        let mut over = Vec::new();
        for nc in &posted {
            for (axis, travel) in &axis_travel {
                let span = item(item(nc, "span_mm")?, axis)?;
                let travel = travel.unwrap();
                if py_float(span)? > travel {
                    over.push(format!("{axis} {} > {}", py_str(span), py_float_repr(travel)));
                }
            }
        }
        checks.insert("travel_limits".into(),
                      json!({"result": if over.is_empty() { "pass" } else { "fail" }, "method": "program_span", "over": over}));
    } else {
        checks.insert("travel_limits".into(),
                      json!({"result": "not_checked", "reason": "The machine has no recorded X, Y and Z travels."}));
    }
    let recorded = values_of_state.clone();
    let recorded_dialect = get(&recorded, "nc_dialect").clone();
    let known_dialect = matches!(&recorded_dialect, Value::String(text) if DIALECTS.contains(&text.as_str()));
    // The values that the mill does not have are assumed and named (missing data never blocks; d2o#2056 rigid tapping).
    let mut taps = false;
    for setup in &setups {
        if as_list(item(setup, "toolpaths")?).iter().any(|path| truthy(get(path, "tapping"))) {
            taps = true;
            break;
        }
    }
    let (mut assumed, mut said): (Vec<String>, Vec<String>) = (Vec::new(), Vec::new());
    if !known_dialect {
        assumed.push("controller dialect".into());
        let mut name = ASSUMED_DIALECT.to_string();
        name = name[..1].to_uppercase() + &name[1..].to_lowercase();
        said.push(format!("control type {name}"));
    }
    if taps && !truthy(get(&recorded, "rigid_tapping")) {
        assumed.push("rigid tapping".into());
        said.push(if ASSUMED_RIGID_TAPPING == "full_retract_peck" {
            "normal and full-retract peck rigid tapping (G84)".into()
        } else {
            "normal rigid tapping (G84)".into()
        });
    }
    let mut controller = JsonMap::new();
    controller.insert("result".into(), json!("pass"));
    controller.insert("dialect".into(), if known_dialect { recorded_dialect.clone() } else { json!(ASSUMED_DIALECT) });
    if taps {
        let rigid = get(&recorded, "rigid_tapping");
        controller.insert("rigid_tapping".into(), if truthy(rigid) { rigid.clone() } else { json!(ASSUMED_RIGID_TAPPING) });
    }
    if !assumed.is_empty() {
        controller.insert("assumed".into(), json!(assumed));
        controller.insert(
            "reason".into(),
            json!(format!("Assumed (Setup → the mill → Controller has no value): {}.", said.join("; "))),
        );
    }
    // The tap values that the tap or Setup → CNC milling does not record are assumed and named too (d2o#2056).
    let mut tap_assumed: Vec<String> = Vec::new();
    for setup in &setups {
        for path in as_list(item(setup, "toolpaths")?) {
            for word in or_list(get(&or_obj(get(path, "tapping")), "assumed")) {
                let word = py_str(&word);
                if !tap_assumed.contains(&word) {
                    tap_assumed.push(word);
                }
            }
        }
    }
    tap_assumed.sort();
    if !tap_assumed.is_empty() {
        controller.insert("tap_assumed".into(), json!(tap_assumed.clone()));
        let text = format!("Assumed tap values (the tap or Setup → CNC milling has no value): {}.", tap_assumed.join("; "));
        let mut parts = Vec::new();
        let reason = controller.get("reason").cloned().unwrap_or(Value::Null);
        if truthy(&reason) {
            parts.push(py_str(&reason));
        }
        parts.push(text);
        controller.insert("reason".into(), json!(parts.join(" ")));
    }
    checks.insert("controller_post".into(), Value::Object(controller));
    // Assumed cutting data (rc10): named, never a condition (not in CHECKS).
    if truthy(get(program, "cutting_assumed")) {
        checks.insert("cutting_data".into(),
                      json!({"result": "pass", "assumed": ["cutting data"], "reason": program["cutting_assumed"].clone()}));
    }
    let numbers_value: Option<Vec<i64>> = numbers.filter(|n| !n.is_empty()).map(|n| n.to_vec());
    checks.insert(
        "program_number".into(),
        match &numbers_value {
            None => json!({"result": "fail", "reason": "The number range of the machine is smaller than the number of setups."}),
            Some(numbers) if truthy(get(&recorded, "program_number_range")) => json!({"result": "pass", "numbers": numbers}),
            Some(numbers) => json!({"result": "pass", "numbers": numbers, "assumed": ["number range"],
                                    "reason": "Assumed: the machine has no number range; D2O uses its default range."}),
        },
    );
    // The moves against the part and the stock, by geometry (milling_program_check, #878 step 3).
    let found = or_obj(get(program, "program_check"));
    for name in ["stock_vs_step", "collisions"] {
        let own_check = get(&found, name);
        let mut check = if truthy(own_check) {
            own_check.clone()
        } else {
            json!({"result": "not_checked", "reason": "The milling plan has no such check."})
        };
        // The soft jaw pocket setups (d2o#2057): a pocket that fails its check fails the check of the part.
        let mut own = Vec::new();
        for (number, jaw) in &jaw_checks {
            let value = get(jaw, name);
            let missing = json!({"result": "not_checked"});
            own.push(with_setup(*number, if truthy(value) { value } else { &missing }));
        }
        if !own.is_empty() {
            let mut bad = None;
            for entry in &own {
                if item(entry, "result")? != &json!("pass") {
                    bad = Some(entry.clone());
                    break;
                }
            }
            check = match bad {
                None => merged(&check, &json!({"jaw_pockets": own})),
                Some(bad) => json!({"result": "fail",
                                    "reason": format!("Setup {} (soft jaw pocket): {}", py_str(item(&bad, "setup")?), py_str(get(&bad, "reason"))),
                                    "jaw_pockets": own, "part": check}),
            };
        }
        checks.insert(name.into(), check);
    }
    let reach = or_obj(checks.get("tool_reach").unwrap_or(&NONE));
    if get(&reach, "result") == &json!("fail")
        && truthy(get(&reach, "short"))
        && !truthy(get(&reach, "too_long"))
        && get(checks.get("collisions").unwrap_or(&NONE), "result") == &json!("pass")
    {
        // Tool reach is local: the holder may go below the stock face where the part has no material.
        checks.insert(
            "tool_reach".into(),
            json!({"result": "pass", "local": reach["short"].clone(),
                   "reason": "The holder goes below the stock face only where the part has no material (the collision check passed)."}),
        );
    }
    checks.insert("workholding_placement".into(), item(&placed, "check")?.clone());
    // The cutting force of each setup and the margins of its holding (d2o#2120): staff text of the release sheet.
    let forces = crate::milling_placement::holding_force_summary(as_list(&placements))?;
    checks.insert(
        "holding_force".into(),
        if !forces.is_empty() {
            json!({"result": "pass", "setups": forces})
        } else {
            json!({"result": "not_checked", "reason": "No setup has a placement."})
        },
    );
    // Each touch of the datum plan is on a surface that the holding leaves free (d2o#2127).
    let touches = touch_check(&datums, &placements)?;
    checks.insert(
        "datum_plan".into(),
        if item(&datums, "status")? != &json!("ready") {
            json!({"result": "not_checked", "reason": item(&datums, "reason")?.clone()})
        } else {
            merged(&touches, &json!({"limit_mm": item(&datums, "limit_mm")?.clone(),
                                     "limit_source": item(&datums, "limit_source")?.clone()}))
        },
    );
    // The vise zero (docs/VISE_STATION.md): the G52 lines of every NC file, the contacts of each vise zero setup and
    // which setups use the station. A missing or void calibration never blocks: the package keeps the touch datums.
    checks.insert("nc_shift".into(), crate::milling_nc_post::shift_check(&posted, recorded_dialect.as_str())?);
    checks.insert("datum_holding".into(), holding_check(&datums, &placements)?);
    let kit = or_obj(get(&or_obj(placement_inputs), "kit"));
    checks.insert("vise_station".into(), station_check(&datums, &placements, get(&kit, "station"))?);
    let mut failed = Vec::new();
    for entry in &clearances {
        if item(entry, "result")? == &json!("fail") {
            failed.push(entry.clone());
        }
    }
    let straps = or_obj(get(&kit, "straps"));
    let mut assumed_names: Vec<String> = Vec::new();
    for entry in &clearances {
        for name in or_list(get(entry, "assumed")) {
            let name = py_str(&name);
            if !assumed_names.contains(&name) {
                assumed_names.push(name);
            }
        }
    }
    if !clearances.is_empty() {
        for name in or_list(get(&straps, "hardware_assumed")) {
            let name = py_str(&name);
            if !assumed_names.contains(&name) {
                assumed_names.push(name);
            }
        }
    }
    assumed_names.sort();
    checks.insert(
        "holding_clearance".into(),
        if let Some(first) = failed.first() {
            json!({"result": "fail",
                   "reason": format!("Setup {}: {}", py_str(item(first, "setup")?), py_str(item(first, "reason")?)),
                   "setups": clearances.clone()})
        } else if !clearances.is_empty() {
            let mut out = json!({"result": "pass", "setups": clearances.clone()});
            if !assumed_names.is_empty() {
                insert(&mut out, "assumed", json!(assumed_names));
            }
            out
        } else {
            json!({"result": "not_checked", "reason": "No setup has a placement with its clamps or vise on the table."})
        },
    );
    let stack = crate::milling_placement::z_stack(&mut posted, &records, get(state, "machine_values"), _travel(travels, "z")?)?;
    checks.insert("z_stack".into(), stack);
    let mut conditions = Vec::new();
    for name in CHECKS {
        let check = checks.get(name).cloned().unwrap_or(json!({}));
        if get(&check, "result") != &json!("pass") {
            let check = checks.get(name).ok_or_else(|| ScError::key_error(format!("'{name}'")))?;
            conditions.push(format!("{name}:{}", py_str(item(check, "result")?)));
        }
    }
    conditions.extend(failures.iter().take(10).cloned());
    Ok(json!({"checks": Value::Object(checks), "setups": posted, "placements": placements,
              "conditions": unique(conditions)}))
}

// py: backend/app/services/milling_release_programs.py::_current_sheet @ acd77b67db24
pub fn _current_sheet(artifacts: &[Value]) -> Option<Value> {
    artifacts
        .iter()
        .find(|entry| get(entry, "artifact_type") == &json!(SHEET_TYPE) && get(entry, "status") != &json!("superseded"))
        .cloned()
}

// py: backend/app/services/milling_release_programs.py::_state @ 1fb032a6fab9
pub fn _state(operation: &Value) -> Option<Value> {
    let readiness = get(operation, "readiness");
    if is_dict(readiness) {
        opt(get(readiness, "milling_program")).cloned()
    } else {
        None
    }
}

// py: backend/app/services/milling_release_programs.py::live_build @ 07389378be24
/// A worker builds this job now (for `key`, or for any inputs): it started less than the task limit ago. `now`: the
/// naive UTC seconds (`datetime.utcnow()` when None).
pub fn live_build(state: Option<&Value>, key: Option<&str>, now: Option<f64>) -> ScResult<bool> {
    let state = match state.filter(|s| truthy(s)) {
        Some(state) => state,
        None => return Ok(false),
    };
    if get(state, "status") != &json!("building") {
        return Ok(false);
    }
    if let Some(key) = key {
        if !py_eq(get(state, "input_key"), &json!(key)) {
            return Ok(false);
        }
    }
    let started = get(state, "started_at");
    if !truthy(started) {
        return Ok(false);
    }
    let now = now.unwrap_or_else(utcnow);
    Ok(fromisoformat(started)? > now - BUILD_LIMIT_SECONDS)
}

// py: backend/app/services/milling_release_programs.py::_set_state @ f6b5957b5de9
/// `now`: the naive UTC seconds of `checked_at` (`datetime.utcnow()` when None).
pub fn _set_state(operation: &mut Value, state: &Value, now: Option<f64>) {
    let mut readiness = or_obj(get(operation, "readiness"));
    let stamp = isoformat(now.unwrap_or_else(utcnow));
    let entry = merged(state, &json!({"checked_at": stamp, "release_version": RELEASE_VERSION}));
    insert(&mut readiness, "milling_program", entry);
    insert(operation, "readiness", readiness);
}

// py: backend/app/services/milling_release_programs.py::with_quote_time @ 011da803b4b4
/// Add the check `quote_time` of a complete plan to the checks of one part (d2o#2129) and give the warning lines of
/// the part. The check is not in `CHECKS`: it never adds a condition.
pub fn with_quote_time(posted: &mut Value, part: &Value, program: &Value) -> ScResult<Vec<String>> {
    let mut warnings = Vec::new();
    if truthy(get(program, "cutting_assumed")) {
        warnings.push(py_str(&program["cutting_assumed"]));
    }
    let check = if get(program, "status") == &json!("complete") {
        quote_time_check(get(part, "quote_time"), program)?
    } else {
        None
    };
    if let Some(check) = check {
        let checks = posted.get_mut("checks").ok_or_else(|| ScError::key_error("'checks'"))?;
        insert(checks, "quote_time", check.clone());
        if truthy(get(&check, "reason")) {
            warnings.push(py_str(&check["reason"]));
        }
    }
    Ok(warnings)
}

/// `merged(verification, items)` of `_reused_quote_time`.
fn merged_verification(verification: &Value, items: &[Value]) -> ScResult<Value> {
    let mut verification = or_obj(verification);
    let mut lines: Vec<String> = or_list(get(&verification, "warnings"))
        .iter()
        .map(py_str)
        .filter(|line| !line.starts_with("Milling time: quote "))
        .collect();
    for entry in items {
        let check = item(item(entry, "checks")?, "quote_time")?;
        if truthy(get(check, "reason")) {
            lines.push(py_str(&check["reason"]));
        }
    }
    if let Some(map) = verification.as_object_mut() {
        map.shift_remove("warnings");
    }
    if !lines.is_empty() {
        insert(&mut verification, "warnings", json!(unique(lines)));
    }
    Ok(verification)
}

// py: backend/app/services/milling_release_programs.py::_reused_quote_time @ 6bd6ec01d539
/// The kept setup sheet and NC records of a build with the same NC bytes get the check `quote_time` and its warning
/// line of each part (d2o#2129), as a new build writes them.
pub fn _reused_quote_time(sheet: &mut Value, artifacts: &mut [Value], parts: &[Value]) -> ScResult<()> {
    let mut by_body: IndexMap<String, Value> = IndexMap::new();
    for part in parts {
        if is_dict(get(&or_obj(get(part, "checks")), "quote_time")) {
            by_body.insert(key_of(item(part, "body_id")?), part.clone());
        }
    }
    if by_body.is_empty() {
        return Ok(());
    }
    let values: Vec<Value> = by_body.values().cloned().collect();
    let mut verification = merged_verification(get(sheet, "verification"), &values)?;
    let mut sheet_parts = Vec::new();
    for entry in or_list(get(&verification, "parts")) {
        let body = py_str(get(&entry, "body_id"));
        if let Some(part) = by_body.get(&body) {
            let checks = merged(&or_obj(get(&entry, "checks")), &json!({"quote_time": part["checks"]["quote_time"].clone()}));
            sheet_parts.push(merged(&entry, &json!({"checks": checks})));
        } else {
            sheet_parts.push(entry);
        }
    }
    insert(&mut verification, "parts", Value::Array(sheet_parts));
    insert(sheet, "verification", verification);
    let ids: Vec<String> = or_list(get(&or_obj(get(sheet, "details")), "nc_ids")).iter().map(py_str).collect();
    for record in artifacts.iter_mut() {
        let body = py_str(get(&or_obj(get(record, "details")), "body_id"));
        let part = by_body.get(&body).cloned();
        if get(record, "artifact_type") == &json!(NC_TYPE) && ids.contains(&py_str(get(record, "id"))) {
            if let Some(part) = part {
                let base = merged_verification(get(record, "verification"), std::slice::from_ref(&part))?;
                let checks = merged(&or_obj(get(&or_obj(get(record, "verification")), "checks")),
                                    &json!({"quote_time": part["checks"]["quote_time"].clone()}));
                insert(record, "verification", merged(&base, &json!({"checks": checks})));
            }
        }
    }
    Ok(())
}

// py: backend/app/services/milling_release_programs.py::_held_state @ 6d1f7ee6e497
/// The jobs that hold this job's tools, in the job state (d2o#2076).
pub fn _held_state(magazine: &Value) -> ScResult<Value> {
    let mut held = Vec::new();
    for job in or_list(get(magazine, "held_by")) {
        held.push(json!({"operation_id": item(&job, "operation_id")?.clone(), "assemblies": item(&job, "assemblies")?.clone()}));
    }
    Ok(if held.is_empty() { json!({}) } else { json!({"held_by": held}) })
}

// py: backend/app/services/milling_release_programs.py::owned_tool_records @ 2afe2758c0dd
/// The record of each magazine plan tool that the store has now: its owned components and diameter.
pub fn owned_tool_records(store: &Value, tools: &[Value]) -> ScResult<Value> {
    let mut owned: Vec<Value> = Vec::new();
    for key in ["cutters", "holders", "couplings", "studs"] {
        for entry in or_list(get(store, key)) {
            owned.push(item(&entry, "id")?.clone());
        }
    }
    let mut assemblies: IndexMap<String, Value> = IndexMap::new();
    for entry in or_list(get(store, "assemblies")) {
        assemblies.insert(key_of(item(&entry, "assembly_id")?), entry.clone());
    }
    let mut records = JsonMap::new();
    for tool in tools {
        let key = get(tool, "assembly_id");
        let source = match key {
            Value::String(text) => assemblies.get(text).cloned(),
            _ => None,
        }
        .or_else(|| if is_dict(get(tool, "build")) { Some(tool["build"].clone()) } else { None });
        let source = match source {
            Some(source) if truthy(key) => source,
            _ => continue,
        };
        let mut ids = JsonMap::new();
        for field in USED_COMPONENTS {
            if truthy(get(&source, field)) {
                ids.insert(field.into(), source[field].clone());
            }
        }
        if ids.values().any(|value| !contains(&owned, value)) {
            continue;
        }
        let diameter = or(get(&source, "diameter_mm"), get(tool, "diameter_mm")).clone();
        ids.insert("diameter_mm".into(), diameter);
        records.insert(key_of(key), Value::Object(ids));
    }
    Ok(Value::Object(records))
}

// py: backend/app/services/milling_release_programs.py::sheet_used_tools @ 3d5fd53a57dc
/// The tools that a setup sheet uses, as the build recorded them (`used_tools`); an older sheet gives the assembly
/// and diameter of each magazine plan tool.
pub fn sheet_used_tools(sheet: &Value) -> Value {
    let details = or_obj(get(sheet, "details"));
    let used = get(&details, "used_tools");
    if is_dict(used) && truthy(used) {
        return used.clone();
    }
    let mut out = JsonMap::new();
    for tool in or_list(get(&or_obj(get(&details, "magazine_plan")), "tools")) {
        if truthy(get(&tool, "assembly_id")) {
            out.insert(key_of(&tool["assembly_id"]), json!({"diameter_mm": get(&tool, "diameter_mm").clone()}));
        }
    }
    Value::Object(out)
}

/// The parts of an exception that `is_deadlock` reads: its `sqlstate`, `pgcode`, type name, `orig` and `__cause__`.
#[derive(Clone, Debug, Default)]
pub struct ExcView {
    pub sqlstate: Option<String>,
    pub pgcode: Option<String>,
    pub type_name: String,
    pub orig: Option<Box<ExcView>>,
    pub cause: Option<Box<ExcView>>,
}

// py: backend/app/services/milling_release_programs.py::is_deadlock @ 863005b84a70
/// A Postgres deadlock (SQLSTATE 40P01, asyncpg `DeadlockDetectedError`) anywhere in the cause chain.
pub fn is_deadlock(exc: Option<&ExcView>) -> bool {
    let mut current = exc;
    while let Some(exc) = current {
        if exc.sqlstate.as_deref() == Some("40P01")
            || exc.pgcode.as_deref() == Some("40P01")
            || exc.type_name == "DeadlockDetectedError"
        {
            return true;
        }
        current = exc.orig.as_deref().or(exc.cause.as_deref());
    }
    false
}

// `send_build` (a Celery send) is host I/O: the host sends the job `generate_milling_release_program` with
// `d2o_db::job_dispatch` (no broker retry; the sweep sends it again).

// py: backend/app/services/milling_release_programs.py::needs_check @ 1d0779ff3b6f
/// The sweep sends a job with no state, a queued job after 2 minutes, a build with no live worker, a waiting job at
/// each sweep, and a job with a program not checked for RECHECK_AFTER. `now`: naive UTC seconds.
pub fn needs_check(state: Option<&Value>, now: Option<f64>) -> ScResult<bool> {
    let now = now.unwrap_or_else(utcnow);
    let state = match state.filter(|s| truthy(s)) {
        Some(state) => state,
        None => return Ok(true),
    };
    let status = get(state, "status");
    if in_set(status, &["waiting", "unavailable"])? {
        return Ok(true);
    }
    if status == &json!("blocked") && get(state, "release_version") != &json!(RELEASE_VERSION) {
        return Ok(true);
    }
    if status == &json!("building") {
        return Ok(!live_build(Some(state), None, None)?);
    }
    let queued = status == &json!("queued");
    let stamp = if queued { get(state, "queued_at") } else { get(state, "checked_at") };
    let wait = if queued { 120.0 } else { RECHECK_AFTER_SECONDS };
    Ok(!truthy(stamp) || fromisoformat(stamp)? < now - wait)
}

// py: backend/app/services/milling_release_programs.py::_same_program @ 9742954bec2c
/// The current setup sheet when a new build gives the same NC files, the same conditions and the same table
/// placements, else None.
pub fn _same_program(artifacts: &[Value], parts: &[Value], conditions: &[String], placed: Option<&str>) -> ScResult<Option<Value>> {
    let sheet = match _current_sheet(artifacts) {
        Some(sheet) => sheet,
        None => return Ok(None),
    };
    let details = or_obj(get(&sheet, "details"));
    let ids: Vec<String> = or_list(get(&details, "nc_ids")).iter().map(py_str).collect();
    let mut current: Vec<(String, i64, String)> = Vec::new();
    for entry in artifacts {
        if get(entry, "artifact_type") == &json!(NC_TYPE) && ids.contains(&py_str(get(entry, "id"))) {
            let own = or_obj(get(entry, "details"));
            let setup = get(&own, "setup");
            current.push((
                py_str(get(&own, "body_id")),
                if truthy(setup) { py_int_of(setup)? } else { 0 },
                py_str(get(entry, "checksum")),
            ));
        }
    }
    current.sort();
    let mut fresh: Vec<(String, i64, String)> = Vec::new();
    for part in parts {
        for file in as_list(item(part, "files")?) {
            fresh.push((py_str(item(part, "body_id")?), py_int_of(item(file, "setup")?)?, py_str(item(file, "checksum")?)));
        }
    }
    fresh.sort();
    let old: Vec<String> = or_list(get(&or_obj(get(&details, "approval")), "conditions")).iter().map(py_str).collect();
    let same_place = match placed {
        None => true,
        Some(placed) => get(&details, "placement_digest") == &json!(placed),
    };
    Ok(if !current.is_empty() && current == fresh && old == conditions && same_place { Some(sheet) } else { None })
}
