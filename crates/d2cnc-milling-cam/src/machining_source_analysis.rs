//! 1:1 Rust port of `backend/app/services/machining_source_analysis.py` (417 lines, 24 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! Port notes:
//! - A `Body` is a dict `Value` (as in `machining_plan`): `id`, `geometry_data`, `geometry_analysis_revision`, and,
//!   for `stored_analysis_key`, `_analysis_source` (the dict of the stored body of a transient copy) and
//!   `_analysis_clean` (bool: the SQLAlchemy state is persistent and `geometry_analysis` has no change in the
//!   session; Python gives it; a body with no such key has no inspection, as `NoInspectionAvailable`).
//! - `current_part_analysis` with no `body` has no memo key (Python reads `view_owner(geometry)`, a model call that
//!   stays Python). The memo changes only the speed, never a value.
//! - `_analysis_digest` keeps no memo on the object identity (`id(analysis)`); `stored_analysis_value` keeps its
//!   process memo as Python does.
//! - The `NotLoaded` markers of a guarded body view (`AnalysisNotLoaded`) do not exist in a `Value`: Python gives the
//!   loaded records.
//! - "The same object" of Python is `Cow::Borrowed`.
//! - `SourceAnalysisError` (a ValueError subclass) is `ScError::custom("SourceAnalysisError", text)`.
//! - The STEP parser (`StepParser().parse_step_file`), the part split (`step_sorter_parts.part_step_for_node`,
//!   `read_part_shapes`, `export_part_step`), the machining target snapshot and the OCCT shapes stay Python (or
//!   `d2o-occt`): the functions that need them take them as closures (`StepIo`).
//! - `part_analysis_jobs.part_analysis_failed` stays Python (`dropped.toml`): `part_check_flag` takes it as a
//!   closure.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use std::borrow::Cow;
use std::sync::Mutex;

use crate::machining_frame::{current_frame, frame_decision, frame_record, frame_rotation, settled_rotation, Rows};
use crate::part_record_store::{compact_analysis, compact_record, full_analysis, full_record};
use crate::hooks::digest as _digest;
use crate::shared::prelude::*;

pub use crate::brep_feature_extractor::BREP_FEATURE_EXTRACTOR_VERSION;
/// `geometry_payload.BODY_NODE_ALIASES`.
pub const BODY_NODE_ALIASES: &[&str] = &["0.0", "0", "", "__body__"];
/// The features of a part. The body (the file) stores none of them.
pub const PART_FEATURE_FIELDS: &[&str] = &[
    "holes", "threads", "machining_features", "excluded_hole_candidates", "hole_classification",
    "countersinks", "counterbores", "planar_regions", "planar_levels", "planar_steps", "pockets", "slots",
    "profiles", "raised_profiles", "cylindrical_grooves", "sheet_topology", "feature_ledger",
    "faces", "wires", "derived_features",
];
pub const PART_RECORDS: &str = "machining_part_analysis";
pub const PART_CHECK_RUNNING: &str = "part_check_running";
pub const PART_CHECK_FAILED: &str = "part_check_failed";
const _STORED_BYTES: usize = 64 * 1024 * 1024;

/// `ANALYSIS_FIELDS = PART_FEATURE_FIELDS | {"bounding_box"}`.
fn is_analysis_field(key: &str) -> bool {
    key == "bounding_box" || PART_FEATURE_FIELDS.contains(&key)
}

fn source_error(text: &str) -> ScError {
    ScError::custom("SourceAnalysisError", text.to_string())
}

/// The STEP and shape calls that stay Python (or `d2o-occt`). `S` is the part solid.
pub struct StepIo<'a, S> {
    /// `StepParser().parse_step_file(contents, name)`.
    pub parse_step_file: &'a dyn Fn(&[u8], &str) -> ScResult<Value>,
    /// `step_sorter_parts.part_step_for_node(contents, key, stored_ids)`.
    pub part_step_for_node: &'a dyn Fn(&[u8], &str, &Value) -> ScResult<Vec<u8>>,
    /// `step_sorter_parts.read_part_shapes(contents, stored_ids)`: (key, solid) of each part.
    pub read_part_shapes: &'a dyn Fn(&[u8], &Value) -> ScResult<Vec<(String, S)>>,
    /// `step_sorter_parts.export_part_step(shape)`.
    pub export_part_step: &'a dyn Fn(&S) -> ScResult<Vec<u8>>,
    /// `machining_frame.rotated_shape(shape, rows)`.
    pub rotated_shape: &'a dyn Fn(&S, &Rows) -> ScResult<S>,
}

/// `hashlib.sha256(contents).hexdigest()`.
fn sha256_hex(contents: &[u8]) -> String {
    use sha2::{Digest, Sha256};
    hex::encode(Sha256::digest(contents))
}

// py: backend/app/services/machining_source_analysis.py::_as_stored @ 3b9964f641bf
/// The value as PostgreSQL JSONB returns it: no negative zero, lists for tuples (#462, PT-000357).
pub fn _as_stored(value: &Value) -> Value {
    match value {
        Value::Object(map) => Value::Object(map.iter().map(|(key, item)| (key.clone(), _as_stored(item))).collect()),
        Value::Array(items) => Value::Array(items.iter().map(_as_stored).collect()),
        Value::Number(n) if n.is_f64() && n.as_f64() == Some(0.0) => num_f(0.0),
        other => other.clone(),
    }
}

// py: backend/app/services/machining_source_analysis.py::without_file_features @ 7f3eb911cb73
/// The body document without feature fields: what a body may store.
pub fn without_file_features(geometry: &Value) -> Value {
    // py-suspect-ok
    // The kept fields only are copied (a filter before the copy).
    match geometry {
        Value::Object(map) => Value::Object(
            map.iter()
                .filter(|(key, _)| !PART_FEATURE_FIELDS.contains(&key.as_str()))
                .map(|(key, value)| (key.clone(), value.clone()))
                .collect(),
        ),
        _ => Value::Object(Dict::new()),
    }
}

// py: backend/app/services/machining_source_analysis.py::_single_part_key @ 6a951ea795eb
/// The server part tree names the part (#507); older bodies use their one part config.
pub fn _single_part_key(geometry: &Value) -> String {
    let inventory = get(geometry, "step_part_nodes");
    let inventory = if is_dict(inventory) { inventory } else { &NONE };
    let node_ids = as_list(or(get(inventory, "node_ids"), &NONE));
    if node_ids.len() == 1 {
        return py_str(&node_ids[0]);
    }
    match get(geometry, "node_configs") {
        Value::Object(configs) if configs.len() == 1 => configs.keys().next().unwrap().clone(),
        _ => "__body__".to_string(),
    }
}

// py: backend/app/services/machining_source_analysis.py::part_key @ 9216c4fc60ee
/// The record key of a part. The one part of a single-part file answers to every body alias.
pub fn part_key(geometry: &Value, node_id: Option<&str>) -> String {
    if crate::step_sorter_parts::is_multi_part(geometry) {
        return node_id.unwrap_or("").to_string();
    }
    match node_id {
        None => _single_part_key(geometry),
        Some(node) if BODY_NODE_ALIASES.contains(&node) => _single_part_key(geometry),
        Some(node) => node.to_string(),
    }
}

// py: backend/app/services/machining_source_analysis.py::part_keys @ d08497245d22
/// The record keys of every part of the file.
pub fn part_keys(geometry: &Value) -> Vec<String> {
    if !crate::step_sorter_parts::is_multi_part(geometry) {
        return vec![_single_part_key(geometry)];
    }
    let inventory = get(geometry, "step_part_nodes");
    let inventory = if is_dict(inventory) { inventory } else { &NONE };
    let mut keys: Vec<String> = as_list(or(get(inventory, "node_ids"), &NONE)).iter().map(py_str).collect();
    if keys.is_empty() {
        if let Value::Object(configs) = get(geometry, "node_configs") {
            keys = configs.keys().cloned().collect();
        }
    }
    let unique: IndexSet<String> = keys.into_iter().collect();
    unique.into_iter().filter(|key| !BODY_NODE_ALIASES.contains(&key.as_str())).collect()
}

// py: backend/app/services/machining_source_analysis.py::stored_analysis_key @ 480aee8b64b3
/// The memo key of a part record of a stored body whose analysis has no change in this session, else None. A
/// transient copy of a stored body names that body in `_analysis_source`: the key of the stored body applies when
/// the copy holds the stored body's own record (the port compares the records by value, not by identity).
pub fn stored_analysis_key(body: Option<&Value>, key: &str, record: &Value) -> ScResult<Option<Value>> {
    let body = match body {
        Some(body) if !body.is_null() => body,
        _ => return Ok(None),
    };
    let source = get(body, "_analysis_source");
    if is_dict(source) && !py_eq(source, body) {
        let records = get(get(source, "geometry_data"), PART_RECORDS);
        if let Value::Object(records) = records {
            if records.values().any(|value| py_eq(value, record)) {
                return stored_analysis_key(Some(source), key, record);
            }
        }
        return Ok(None);
    }
    let revision = get(body, "geometry_analysis_revision");
    if !is_int(revision) || get(body, "id").is_null() {
        return Ok(None);
    }
    match get(body, "_analysis_clean") {
        Value::Bool(true) => {}
        _ => return Ok(None), // no inspection, not persistent, or a change of the analysis in this session
    }
    if !is_dict(record) || !is_str(get(record, "analysis_sha256")) {
        return Ok(None);
    }
    // Every field of the record but the analysis (a few hundred bytes); the analysis is its analysis_sha256, and
    // the frame analysis its own analysis_sha256 (the same key for the stored record and its whole form).
    let mut fields: Dict = as_dict(record).unwrap().iter().filter(|(name, _)| *name != "analysis").map(|(k, v)| (k.clone(), v.clone())).collect();
    if let Some(Value::Object(frame)) = fields.get("frame") {
        let frame: Dict = frame.iter().filter(|(name, _)| *name != "analysis").map(|(k, v)| (k.clone(), v.clone())).collect();
        fields.insert("frame".into(), Value::Object(frame));
    }
    Ok(Some(json!([py_str(get(body, "id")), revision, key, _digest(&Value::Object(fields))?])))
}

/// The process memo of `stored_analysis_value`: (key, {name: value}) in the order of use.
static STORED: Mutex<Vec<(Value, Dict)>> = Mutex::new(Vec::new());

/// The kept digests of `_analysis_digest` (Python `_DIGESTS_KEPT`).
const _DIGESTS_KEPT: usize = 2;

/// The digests of the last analyses, by a 128-bit hash of the analysis value. Python keeps them by the object
/// identity (`id(analysis)` and `is`); a Rust `Value` has no identity that lives on, so the key is the content. The
/// same content has the same digest, so a hit gives the value that the digest gives (a hash collision has a
/// probability of 2^-128).
static DIGESTS: Mutex<Vec<(u128, String)>> = Mutex::new(Vec::new());

/// A 128-bit hash of a value: its type, its numbers (with their int or float kind), strings and key order.
pub fn value_hash(value: &Value) -> u128 {
    use std::hash::{Hash, Hasher};
    fn feed<H: Hasher>(value: &Value, h: &mut H) {
        match value {
            Value::Null => 0u8.hash(h),
            Value::Bool(b) => {
                1u8.hash(h);
                b.hash(h);
            }
            Value::Number(n) => {
                if let Some(i) = n.as_i64() {
                    2u8.hash(h);
                    i.hash(h);
                } else if let Some(u) = n.as_u64() {
                    3u8.hash(h);
                    u.hash(h);
                } else {
                    4u8.hash(h);
                    n.as_f64().unwrap_or(f64::NAN).to_bits().hash(h);
                }
            }
            Value::String(text) => {
                5u8.hash(h);
                text.hash(h);
            }
            Value::Array(items) => {
                6u8.hash(h);
                items.len().hash(h);
                for item in items {
                    feed(item, h);
                }
            }
            Value::Object(map) => {
                7u8.hash(h);
                map.len().hash(h);
                for (key, item) in map {
                    key.hash(h);
                    feed(item, h);
                }
            }
        }
    }
    let mut low = std::collections::hash_map::DefaultHasher::new();
    let mut high = std::collections::hash_map::DefaultHasher::new();
    0x5eedu16.hash(&mut high);
    feed(value, &mut low);
    feed(value, &mut high);
    ((high.finish() as u128) << 64) | low.finish() as u128
}

// py: backend/app/services/machining_source_analysis.py::stored_analysis_value @ 35f9fb7ff0e2
/// The kept value `name` of a stored analysis (`compute()` once); no key: `compute()` each time.
pub fn stored_analysis_value(
    stored_key: Option<&Value>,
    name: &str,
    compute: &dyn Fn() -> ScResult<Value>,
) -> ScResult<Value> {
    let stored_key = match stored_key {
        Some(key) if !key.is_null() => key,
        _ => return compute(),
    };
    {
        let mut kept = STORED.lock().unwrap();
        if let Some(index) = kept.iter().position(|(key, _)| key == stored_key) {
            if let Some(value) = kept[index].1.get(name).cloned() {
                let entry = kept.remove(index);
                kept.push(entry);
                return Ok(value);
            }
        }
    }
    let value = compute()?;
    let mut kept = STORED.lock().unwrap();
    let index = match kept.iter().position(|(key, _)| key == stored_key) {
        Some(index) => index,
        None => {
            kept.push((stored_key.clone(), Dict::new()));
            kept.len() - 1
        }
    };
    let mut entry = kept.remove(index);
    entry.1.insert(name.to_string(), value.clone());
    kept.push(entry);
    let size = |kept: &Vec<(Value, Dict)>| -> usize {
        kept.iter()
            .flat_map(|(_, entry)| entry.values())
            .map(|item| match item {
                Value::String(text) => text.chars().count(),
                _ => 64,
            })
            .sum()
    };
    while kept.len() > 1 && size(&kept) > _STORED_BYTES {
        kept.remove(0);
    }
    Ok(value)
}

// py: backend/app/services/machining_source_analysis.py::_analysis_digest @ 461efeb16fb3
// py-suspect-ok
/// The digest of the whole analysis (`part_record_store`): the same for its stored and its whole form.
/// `stored_key`: Python default None.
pub fn _analysis_digest(analysis: &Value, stored_key: Option<&Value>) -> ScResult<String> {
    let key = value_hash(analysis);
    {
        let mut kept = DIGESTS.lock().unwrap();
        if let Some(index) = kept.iter().position(|(found, _)| *found == key) {
            let entry = kept.remove(index);
            let digest = entry.1.clone();
            kept.push(entry);
            return Ok(digest);
        }
    }
    let value = stored_analysis_value(stored_key, "analysis_sha256", &|| {
        Ok(Value::String(_digest(&full_analysis(analysis))?))
    })?;
    let digest = py_str(&value);
    let mut kept = DIGESTS.lock().unwrap();
    kept.retain(|(found, _)| *found != key);
    kept.push((key, digest.clone()));
    while kept.len() > _DIGESTS_KEPT {
        kept.remove(0);
    }
    Ok(digest)
}

// py: backend/app/services/machining_source_analysis.py::current_part_analysis @ 7c654bfad3fd
/// The current record of a part, else None. `verify=False` (Python default True): no digest of the analysis, the
/// record of this STEP file and extractor version as it is stored (`edm_handover.outside_profile_handed`).
/// `body`: Python default None (see the module notes). `geometry`: None is `Value::Null`.
pub fn current_part_analysis<'a>(
    geometry: &'a Value,
    node_id: Option<&str>,
    body: Option<&Value>,
    verify: Option<bool>,
) -> ScResult<Option<Cow<'a, Value>>> {
    let verify = verify.unwrap_or(true);
    let mut key = Value::String(part_key(geometry, node_id));
    let records = get(geometry, PART_RECORDS);
    let records_map = as_dict(records);
    let mut record: &Value = records_map.and_then(|map| map.get(key.as_str().unwrap())).unwrap_or(&NONE);
    if record.is_null() && !crate::step_sorter_parts::is_multi_part(geometry) {
        // The one part of a file keeps its record when its part key changes (a later part tree).
        record = records_map
            .and_then(|map| {
                map.iter()
                    .find(|(name, _)| BODY_NODE_ALIASES.contains(&name.as_str()) || Some(name.as_str()) == key.as_str())
                    .map(|(_, value)| value)
            })
            .unwrap_or(&NONE);
        if is_dict(record) {
            key = get(record, "node_id").clone();
        }
    }
    if !is_dict(record)
        || !py_eq(get(record, "node_id"), &key)
        || !py_eq(get(record, "source_sha256"), get(geometry, "step_sha256"))
        || get_str(record, "extractor_version") != Some(BREP_FEATURE_EXTRACTOR_VERSION)
        || !is_dict(get(record, "analysis"))
    {
        return Ok(None);
    }
    if verify {
        let stored_key = stored_analysis_key(body, &py_str(&key), record)?;
        let digest = _analysis_digest(get(record, "analysis"), stored_key.as_ref())?;
        if get_str(record, "analysis_sha256") != Some(digest.as_str()) {
            return Ok(None);
        }
    }
    // The stored record keeps each face list once; its readers get the whole analysis (`part_record_store`).
    Ok(Some(full_record(record)))
}

/// `{**a, **b}` of two dicts, in place: `a` is a new dict that the caller owns, and `b` is moved into it (no copy).
/// A key of `b` that `a` has keeps its place in `a` (Python dict order).
fn merge_into(a: &mut Value, b: Value) {
    if let (Value::Object(out), Value::Object(map)) = (a, b) {
        for (key, value) in map {
            out.insert(key, value);
        }
    }
}

/// `d[key]` of a record that `current_part_analysis` or `current_frame` gives: a borrowed record gives a copy, a new
/// record gives its value with no copy.
fn take_item(d: Cow<'_, Value>, key: &str) -> ScResult<Value> {
    match d {
        Cow::Borrowed(d) => Ok(item(d, key)?.clone()),
        Cow::Owned(mut d) => {
            item(&d, key)?;
            Ok(d.as_object_mut().and_then(|map| map.shift_remove(key)).unwrap_or(Value::Null))
        }
    }
}

/// `d[key]` (KeyError when the key is missing).
fn item<'a>(d: &'a Value, key: &str) -> ScResult<&'a Value> {
    match d {
        Value::Object(map) => map.get(key).ok_or_else(|| ScError::key_error(py_repr(&json!(key)))),
        _ => Err(ScError::type_error(format!("{} object is not subscriptable", py_repr(d)))),
    }
}

// py: backend/app/services/machining_source_analysis.py::machining_geometry_for_node @ f7b0e2c0711f
/// The body document with the part's own features (None: `Value::Null`). Python default: `frame=False`.
/// `frame`: the milling planners read the features of a part turned in its file in its machining frame
/// (`machining_frame`, #683), with `machining_frame` = the rotation rows (file axes to frame), and the volume of the
/// part itself: the body volume of an assembly is the volume of all its parts.
pub fn machining_geometry_for_node(geometry: &Value, node_id: Option<&str>, frame: Option<bool>) -> ScResult<Value> {
    machining_geometry_with_base(geometry, node_id, frame, without_file_features(geometry))
}

/// Add the current part analysis to an owned base. A caller that only reads part features can
/// supply the body fields that it uses, without copying the assembly's configuration.
pub fn machining_geometry_with_base(
    geometry: &Value,
    node_id: Option<&str>,
    frame: Option<bool>,
    mut base: Value,
) -> ScResult<Value> {
    // Each `{**a, **b}` here makes a new dict of a new dict: the port moves the values (no copy of the analysis).
    let record = match current_part_analysis(geometry, node_id, None, None)? {
        Some(record) if truthy(&record) => record,
        _ => return Ok(base),
    };
    if frame.unwrap_or(false) {
        match current_frame(&record)? {
            Some(turned) if truthy(&turned) => {
                let rotation = item(&turned, "rotation").map(Value::clone);
                let analysis = take_item(Cow::Owned(turned), "analysis")?;
                let rotation = rotation?;
                merge_into(&mut base, analysis);
                if let Value::Object(map) = &mut base {
                    map.insert("machining_frame".into(), rotation);
                }
            }
            _ => merge_into(&mut base, take_item(record, "analysis")?),
        }
        merge_into(&mut base, Value::Object(_part_volume(geometry, node_id)));
        return Ok(base);
    }
    merge_into(&mut base, take_item(record, "analysis")?);
    Ok(base)
}

// py: backend/app/services/machining_source_analysis.py::_part_volume @ fe167d30df8a
/// The exact volume of one part of an assembly (server measurement), else no change: a one-part file has its body
/// volume.
pub fn _part_volume(geometry: &Value, node_id: Option<&str>) -> Dict {
    let mut out = Dict::new();
    if !crate::step_sorter_parts::is_multi_part(geometry) {
        return out;
    }
    let volume = crate::cutting_data_model::server_piece_volume(geometry, &part_key(geometry, node_id));
    out.insert("volume".into(), volume.map(num_f).unwrap_or(Value::Null));
    out.insert("volume_is_exact".into(), Value::Bool(volume.is_some()));
    out
}

// py: backend/app/services/machining_source_analysis.py::part_analysis_pending @ ebbf3a6d6399
/// The part has a registered STEP source but no current record yet: its features are not known.
pub fn part_analysis_pending(geometry: &Value, node_id: Option<&str>) -> ScResult<bool> {
    if !truthy(get(geometry, "file_key")) || !truthy(get(geometry, "step_sha256")) {
        return Ok(false);
    }
    Ok(current_part_analysis(geometry, node_id, None, None)?.is_none())
}

// py: backend/app/services/machining_source_analysis.py::part_check_flag @ e7104ef33170
/// The price flag of a part whose features are not measured yet, or could not be measured.
/// `part_analysis_failed`: `part_analysis_jobs.part_analysis_failed(geometry, key)` (stays Python, `dropped.toml`):
/// the finder's error of the part (`str | None`), read for its truth value.
pub fn part_check_flag(
    geometry: &Value,
    node_id: Option<&str>,
    part_analysis_failed: &dyn Fn(&Value, &str) -> ScResult<Value>,
) -> ScResult<Option<Value>> {
    if !part_analysis_pending(geometry, node_id)? {
        return Ok(None);
    }
    if truthy(&part_analysis_failed(geometry, &part_key(geometry, node_id))?) {
        return Ok(Some(json!({"code": PART_CHECK_FAILED,
            "message": "We could not measure the features of this part. We check its machining price."})));
    }
    Ok(Some(json!({"code": PART_CHECK_RUNNING,
        "message": "Measuring the features of this part. The machining price follows that check."})))
}

// py: backend/app/services/machining_source_analysis.py::needs_analysis_refresh @ 57ed71d31d2d
pub fn needs_analysis_refresh(body: &Value, node_id: Option<&str>) -> ScResult<bool> {
    // py-suspect-ok
    part_analysis_pending(or(get(body, "geometry_data"), &NONE), node_id)
}

// py: backend/app/services/machining_source_analysis.py::_parsed_analysis @ 07825b1c3095
pub fn _parsed_analysis(parsed: &Value) -> ScResult<Value> {
    let features = or(get(parsed, "machining_features"), &NONE);
    if get_str(parsed, "parse_source") != Some("pythonocc-core")
        || *get(parsed, "geometry_trusted") != Value::Bool(true)
        || get_str(features, "source") != Some("pythonocc_topology")
        || get_str(or(get(features, "brep_extractor"), &NONE), "version") != Some(BREP_FEATURE_EXTRACTOR_VERSION)
    {
        return Err(source_error(
            "The native STEP analysis is unavailable. We must restore the geometry runtime before recalculating this part.",
        ));
    }
    // _as_stored builds a new dict and list for each container, so the record shares no object with the parser
    // result (d2o#1954). The Python set ANALYSIS_FIELDS has no fixed order: the port keeps the parser key order.
    let fields: Dict = as_dict(parsed)
        .map(|map| map.iter().filter(|(key, _)| is_analysis_field(key)).map(|(k, v)| (k.clone(), v.clone())).collect())
        .unwrap_or_default();
    Ok(_as_stored(&Value::Object(fields)))
}

// py: backend/app/services/machining_source_analysis.py::part_record @ d4ea21db7133
/// A part record from the STEP parser result of the part's own contents. `frame` (Python default None): its
/// machining frame decision (`machining_frame.frame_record`); `analysis` (Python default None): the parser result's
/// analysis, when already taken.
pub fn part_record(
    parsed: &Value,
    step_sha256: &Value,
    key: &str,
    part_step_sha256: &Value,
    frame: Option<&Value>,
    analysis: Option<&Value>,
) -> ScResult<Value> {
    let analysis: Value = match analysis {
        None => _parsed_analysis(parsed)?,
        Some(analysis) => full_analysis(analysis).into_owned(),
    };
    // Stored with each face list once; the digest is of the whole analysis (`part_record_store`).
    let mut out = Dict::new();
    out.insert("source_sha256".into(), step_sha256.clone());
    out.insert("node_id".into(), json!(key));
    out.insert("part_step_sha256".into(), part_step_sha256.clone());
    out.insert("extractor_version".into(), json!(BREP_FEATURE_EXTRACTOR_VERSION));
    out.insert("analysis".into(), compact_analysis(&analysis).into_owned());
    out.insert("analysis_sha256".into(), json!(_digest(&analysis)?));
    if let Some(frame) = frame {
        if truthy(frame) {
            out.insert("frame".into(), frame.clone());
        }
    }
    Ok(Value::Object(out))
}

// py: backend/app/services/machining_source_analysis.py::part_frame @ e8f0791b6ab5
/// The machining frame decision of a part (#683): for a part turned in its file, the features found again on the
/// part turned into its machining frame. `shape`: the part's solid, read when it is needed (Python: the solid or a
/// function that reads it). None: the decision waits for a run with the solid, or the frame could not be analysed.
pub fn part_frame<S>(shape: &dyn Fn() -> ScResult<Option<S>>, analysis: &Value, io: &StepIo<S>) -> ScResult<Option<Value>> {
    let (mut rotation, tilted) = match frame_decision(analysis)? {
        None => return Ok(Some(frame_record(None, None)?)),
        Some(decision) => decision,
    };
    let attempt = || -> ScResult<Option<Value>> {
        let shape = match shape()? {
            Some(shape) => shape,
            None => return Ok(None), // The decision waits for a run with the solid.
        };
        let turned_analysis = |rows: &Rows| -> ScResult<Value> {
            let turned = (io.rotated_shape)(&shape, rows)?;
            let parsed = (io.parse_step_file)(&(io.export_part_step)(&turned)?, "registered-machining-frame.step")?;
            _parsed_analysis(&parsed)
        };
        let mut rotation = rotation.clone();
        let mut turned = turned_analysis(&rotation)?;
        if tilted {
            // A tilted part (d2o#2276): the rows square it; the squared part gets the frame of a part drawn square
            // (lies flat, the radial holes of a turned part clocked), found on its own features.
            if let Some(square) = frame_rotation(&turned)? {
                rotation = settled_rotation(&rotation, Some(&square));
                turned = turned_analysis(&rotation)?;
            }
        }
        Ok(Some(frame_record(Some(&rotation), Some(&turned))?))
    };
    // The part keeps its record along the file axes; the frame never stops it (Python logs a warning).
    Ok(attempt().unwrap_or(None))
}

// py: backend/app/services/machining_source_analysis.py::_one_shape @ f4ab6dce3165
pub fn _one_shape<S>(contents: &[u8], io: &StepIo<S>) -> ScResult<Option<S>> {
    // py-suspect-ok
    let mut shapes = (io.read_part_shapes)(contents, &Value::Null)?;
    Ok(if shapes.len() == 1 { Some(shapes.remove(0).1) } else { None })
}

// py: backend/app/services/machining_source_analysis.py::analyze_part_contents @ 95872d051baa
/// The record of one part. Module level, so that a child process can run it (occ_process). `stored_ids`: Python
/// default None (`Value::Null`).
pub fn analyze_part_contents<S>(
    contents: &[u8],
    step_sha256: &Value,
    key: &str,
    split: bool,
    stored_ids: &Value,
    io: &StepIo<S>,
) -> ScResult<Value> {
    let mut contents = contents.to_vec();
    if split {
        contents = (io.part_step_for_node)(&contents, key, stored_ids)
            .map_err(|_| source_error("The selected STEP part cannot be read. We must review the part source."))?;
    }
    let parsed = (io.parse_step_file)(&contents, "registered-machining-part.step")?;
    let analysis = _parsed_analysis(&parsed)?;
    let frame = part_frame(&|| _one_shape(&contents, io), &analysis, io)?;
    part_record(&parsed, step_sha256, key, &json!(sha256_hex(&contents)), frame.as_ref(), Some(&analysis))
}

// py: backend/app/services/machining_source_analysis.py::analyze_parts_contents @ 5085726933ee
/// The records of several parts of one file, read once; a part that fails gives its error text (its first 500
/// characters). `stored_ids`: Python default None (`Value::Null`).
pub fn analyze_parts_contents<S: Clone>(
    contents: &[u8],
    step_sha256: &Value,
    keys: &[String],
    split: bool,
    stored_ids: &Value,
    io: &StepIo<S>,
) -> ScResult<Vec<(String, Option<Value>, Option<String>)>> {
    let shapes: Vec<(String, S)> = if split { (io.read_part_shapes)(contents, stored_ids)? } else { Vec::new() };
    let mut results = Vec::new();
    for key in keys {
        let one = (|| -> ScResult<Value> {
            let shape = shapes.iter().rev().find(|(name, _)| name == key).map(|(_, shape)| shape);
            if split && shape.is_none() {
                return Err(source_error(&format!("The STEP part {key} is missing.")));
            }
            let part = if split { (io.export_part_step)(shape.unwrap())? } else { contents.to_vec() };
            let parsed = (io.parse_step_file)(&part, "registered-machining-part.step")?;
            let analysis = _parsed_analysis(&parsed)?;
            let frame = if split {
                let solid = shape.unwrap();
                part_frame(&|| Ok(Some(solid.clone())), &analysis, io)?
            } else {
                part_frame(&|| _one_shape(contents, io), &analysis, io)?
            };
            part_record(&parsed, step_sha256, key, &json!(sha256_hex(&part)), frame.as_ref(), Some(&analysis))
        })();
        match one {
            Ok(record) => results.push((key.clone(), Some(record), None)),
            // One part must not stop the others.
            Err(error) => results.push((key.clone(), None, Some(error.message().chars().take(500).collect()))),
        }
    }
    Ok(results)
}

// py: backend/app/services/machining_source_analysis.py::analyze_registered_part @ d7e939b57954
/// `target_snapshot`: `machining_target.target_snapshot(body, node_id, source_storage_root=...)` as (its identity,
/// its contents); it stays Python (file I/O).
pub fn analyze_registered_part<S>(
    body: &Value,
    node_id: Option<&str>,
    target_snapshot: &dyn Fn() -> ScResult<(Value, Vec<u8>)>,
    io: &StepIo<S>,
) -> ScResult<Value> {
    let geometry = or(get(body, "geometry_data"), &NONE);
    let key = part_key(geometry, node_id);
    if crate::step_sorter_parts::is_multi_part(geometry) && key.is_empty() {
        return Err(source_error("Select an assembly part before refreshing its machining analysis."));
    }
    let (identity, contents) = target_snapshot()?;
    if get_str(&identity, "status") != Some("ready") {
        return Err(source_error(&py_str(item(&identity, "reason")?)));
    }
    analyze_part_contents(
        &contents,
        item(geometry, "step_sha256")?,
        &key,
        crate::step_sorter_parts::is_multi_part(geometry),
        &crate::step_sorter_parts::stored_part_ids(geometry).map(|ids| json!(ids)).unwrap_or(Value::Null),
        io,
    )
}

// py: backend/app/services/machining_source_analysis.py::with_part_record @ 230e964d2132
/// The body document with this part record and without file-level features. `made_here` (Python default False):
/// `part_record` made the record in this call from its analysis, so its checksum is not computed again.
pub fn with_part_record(geometry: &Value, record: &Value, made_here: Option<bool>) -> ScResult<Value> {
    let made_here = made_here.unwrap_or(false);
    let mut geometry = without_file_features(geometry);
    let node = get(record, "node_id");
    let node_text = if node.is_null() { None } else { Some(py_str(node)) };
    let analysis = get(record, "analysis");
    let analysis_ok = match analysis {
        Value::Object(map) => map.keys().all(|key| is_analysis_field(key)),
        _ => false,
    };
    if !py_eq(get(record, "source_sha256"), get(&geometry, "step_sha256"))
        || !py_eq(node, &json!(part_key(&geometry, node_text.as_deref())))
        || get_str(record, "extractor_version") != Some(BREP_FEATURE_EXTRACTOR_VERSION)
        || !analysis_ok
        || (!made_here && get_str(record, "analysis_sha256") != Some(_digest(&full_analysis(analysis))?.as_str()))
    {
        return Err(source_error("The STEP source or machining analysis changed. Recalculate the current part."));
    }
    let multi = crate::step_sorter_parts::is_multi_part(&geometry);
    let mut records: Dict = match or(get(&geometry, PART_RECORDS), &NONE) {
        Value::Object(map) => map
            .iter()
            .filter(|(k, value)| {
                is_dict(value)
                    && py_eq(get(value, "source_sha256"), get(&geometry, "step_sha256"))
                    && (!multi || !BODY_NODE_ALIASES.contains(&k.as_str()))
            })
            .map(|(k, v)| (k.clone(), v.clone()))
            .collect(),
        _ => Dict::new(),
    };
    // Stored with each face list once (`part_record_store`); a whole record from a reader is made compact here.
    let stored = compact_record(record).into_owned();
    records.insert(py_str(item(record, "node_id")?), stored);
    if let Value::Object(map) = &mut geometry {
        map.insert(PART_RECORDS.into(), Value::Object(records));
    }
    // The size line of the part: its smallest box, also when the file holds it turned (QA 2026-10-22).
    let single = !crate::step_sorter_parts::is_multi_part(&geometry);
    Ok(crate::part_size::with_part_size(&geometry, &full_record(record), single))
}

// py: backend/app/services/machining_source_analysis.py::apply_analysis_refresh @ 2c60c5d3bf11
/// `body.geometry_data` takes the new document.
pub fn apply_analysis_refresh(body: &mut Value, node_id: Option<&str>, record: &Value) -> ScResult<()> {
    let geometry = or(get(body, "geometry_data"), &NONE).clone();
    if !py_eq(get(record, "node_id"), &json!(part_key(&geometry, node_id))) {
        return Err(source_error("The STEP source or machining analysis changed. Recalculate the current part."));
    }
    let updated = with_part_record(&geometry, record, None)?;
    if let Value::Object(map) = body {
        map.insert("geometry_data".into(), updated);
    }
    Ok(())
}

// py: backend/app/services/machining_source_analysis.py::parsed_upload_geometry @ 9b3b352ac598
/// The body document after an upload parse: the parser's features become the part record of a single-part file;
/// an assembly part gets its record from `part_analysis_jobs`. No file-level features stay on the body.
pub fn parsed_upload_geometry(merged_geometry: &Value, parsed: &Value) -> ScResult<Value> {
    let mut geometry = without_file_features(merged_geometry);
    let multi = crate::step_sorter_parts::is_multi_part(&geometry);
    let records: Dict = match or(get(&geometry, PART_RECORDS), &NONE) {
        Value::Object(map) => map
            .iter()
            .filter(|(k, value)| {
                is_dict(value)
                    && py_eq(get(value, "source_sha256"), get(&geometry, "step_sha256"))
                    && (!multi || !BODY_NODE_ALIASES.contains(&k.as_str()))
            })
            .map(|(k, v)| (k.clone(), v.clone()))
            .collect(),
        _ => Dict::new(),
    };
    if let Value::Object(map) = &mut geometry {
        map.insert(PART_RECORDS.into(), Value::Object(records));
    }
    if crate::step_sorter_parts::is_multi_part(&geometry) || !truthy(get(&geometry, "step_sha256")) {
        return Ok(geometry);
    }
    let record = match part_record(
        parsed,
        item(&geometry, "step_sha256")?,
        &part_key(&geometry, None),
        item(&geometry, "step_sha256")?,
        None,
        None,
    ) {
        Ok(record) => record,
        // The approximate parser (no pythonocc-core) gives no part record.
        Err(error) if error.is_custom("SourceAnalysisError") => return Ok(geometry),
        Err(error) => return Err(error),
    };
    with_part_record(&geometry, &record, Some(true))
}
