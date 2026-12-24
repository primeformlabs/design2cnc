//! 1:1 Rust port of `backend/app/services/machining_route_plan.py` (1170 lines, 33 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! Port notes:
//! - A body is the dict of the Body row (`id`, `geometry_data`, `bounding_box`, `material`, `process_type`), as
//!   `MachiningGeometryPlanBuilder.build` takes it. `_ProcessBody` is that dict with the process of one occurrence.
//! - `logging.warning` is `eprintln!`.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::machining_plan::{
    MachiningGeometryPlan, MachiningGeometryPlanBuilder, MachiningPlanOperation, AFTER_TURNING_KEY, TURNED_AXIS_KEY,
};
use crate::milling_hole_methods::{OwnedCutters, Reach};
use crate::shared::prelude::*;
use crate::turned_features::FBox;

type Op = MachiningPlanOperation;
type Plan = MachiningGeometryPlan;

use crate::hooks::LATHE_MAKES_EVERY_FACE_KEY;

// ---- private helpers --------------------------------------------------------------------------------------------

/// `str(value or "")`.
fn text_or_empty(value: &Value) -> String {
    if truthy(value) {
        py_str(value)
    } else {
        String::new()
    }
}

/// `node_id or "__body__"`.
fn node_key(node_id: Option<&str>) -> &str {
    node_id.filter(|node| !node.is_empty()).unwrap_or("__body__")
}

/// `str.lower()`.
fn lower(text: &str) -> String {
    sc_py::py_lower(text)
}

/// `float(d.get(key, default))` for a dict `d` (a key with a null value is `float(None)`: TypeError).
fn float_or(d: &Value, key: &str, default: f64) -> ScResult<f64> {
    match as_dict(d).and_then(|map| map.get(key)) {
        Some(value) => py_float(value),
        None => Ok(default),
    }
}

/// `float(d[key])`: KeyError for a missing key.
fn float_at(d: &Value, key: &str) -> ScResult<f64> {
    match as_dict(d).and_then(|map| map.get(key)) {
        Some(value) => py_float(value),
        None => Err(ScError::key_error(py_repr(&json!(key)))),
    }
}

/// `d[key]`: KeyError for a missing key.
fn item<'a>(d: &'a Value, key: &str) -> ScResult<&'a Value> {
    as_dict(d).and_then(|map| map.get(key)).ok_or_else(|| ScError::key_error(py_repr(&json!(key))))
}

/// `box[f"{axis}_min"]` of a `turned_features._box` value.
fn box_value(b: &FBox, key: &str) -> f64 {
    match key {
        "x_min" => b[0],
        "x_max" => b[1],
        "y_min" => b[2],
        "y_max" => b[3],
        "z_min" => b[4],
        _ => b[5],
    }
}

/// `{**base, key: value, ...}`: a key of `base` keeps its place.
fn merged(base: &Value, pairs: Vec<(&str, Value)>) -> Value {
    let mut out = as_dict(base).cloned().unwrap_or_default();
    for (key, value) in pairs {
        out.insert(key.to_string(), value);
    }
    Value::Object(out)
}

/// `d[key] = value` on a dict value (a non-dict becomes a dict, as the plan coverage always is one).
fn set_key(d: &mut Value, key: &str, value: Value) {
    if !d.is_object() {
        *d = json!({});
    }
    if let Some(map) = d.as_object_mut() {
        map.insert(key.to_string(), value);
    }
}

/// Python `max(values, default=None)` (the first of equal values).
fn max_of(values: impl IntoIterator<Item = f64>) -> Option<f64> {
    values.into_iter().fold(None, |best, value| Some(best.map_or(value, |b| py_max2(b, value))))
}

/// Python `min(values, default=None)` (the first of equal values).
fn min_of(values: impl IntoIterator<Item = f64>) -> Option<f64> {
    values.into_iter().fold(None, |best, value| Some(best.map_or(value, |b| py_min2(b, value))))
}

/// `laser_profile_route.FACE_NAME.findall(text)`: `(?<![A-Za-z0-9])F\d+(?![0-9])`. Port note: `\d` is read as an
/// ASCII digit (Python also takes other Unicode digits).
fn face_name_findall(text: &str) -> Vec<String> {
    let chars: Vec<char> = text.chars().collect();
    let mut out = Vec::new();
    let mut index = 0;
    while index < chars.len() {
        if chars[index] == 'F'
            && (index == 0 || !chars[index - 1].is_ascii_alphanumeric())
            && index + 1 < chars.len()
            && chars[index + 1].is_ascii_digit()
        {
            let mut end = index + 1;
            while end < chars.len() && chars[end].is_ascii_digit() {
                end += 1;
            }
            out.push(chars[index..end].iter().collect());
            index = end;
            continue;
        }
        index += 1;
    }
    out
}

/// `settings.D2O_FILE_STORAGE_ROOT`: the installed store root if registered, else the environment value,
/// else the Python default (`<repo>/files` on Windows, `/opt/d2o/files` on other systems).
/// Port note: the `.env` file is not read.
fn storage_root() -> String {
    if let Some(root) = crate::hooks::installed_file_storage_root() {
        return root;
    }
    if let Ok(value) = std::env::var("D2O_FILE_STORAGE_ROOT") {
        return value;
    }
    if cfg!(windows) {
        concat!(env!("CARGO_MANIFEST_DIR"), "/../../../files").to_string()
    } else {
        "/opt/d2o/files".to_string()
    }
}

// ---- module functions -------------------------------------------------------------------------------------------

// py: backend/app/services/machining_route_plan.py::_require_loaded @ 513344467468
// py-suspect-ok: a JSON document holds no NotLoaded marker (the caller loads the parser values first).
/// Raise ``AnalysisNotLoaded`` when the document holds a marker of a parser value that was not loaded.
/// Port note: the Rust document is plain JSON, so it has no `NotLoaded` marker and this check always passes.
pub fn _require_loaded(source: &Value) -> ScResult<()> {
    Ok(())
}

// py: backend/app/services/machining_route_plan.py::part_geometry @ abc86ef9909c
/// The file document for the plan of one part: the planners may write into it, the source stays as it is.
/// ``node_configs`` is not copied: the caller sets the part config.
/// Port note: Python shares the part records of the other parts (no deep copy, `part_key`); a Rust clone gives the
/// same values, so the port copies every value except `node_configs`.
pub fn part_geometry(geometry: &Value, node_id: Option<&str>) -> Value {
    let mut view = JsonMap::new();
    if let Some(map) = as_dict(geometry) {
        for (key, value) in map {
            if key == "node_configs" {
                continue;
            }
            view.insert(key.clone(), value.clone());
        }
    }
    Value::Object(view)
}

/// The body of one process of the route: the body dict with the part config of that process.
#[derive(Debug, Clone)]
pub struct _ProcessBody {
    pub body: Value,
}

impl _ProcessBody {
    // py: backend/app/services/machining_route_plan.py::_ProcessBody.__init__ @ d924be2f0743
    /// ``geometry``: the body document to plan from (milling after turning: without the turned features, #1350).
    /// Python default: `geometry=None`.
    pub fn __init__(body: &Value, process: &str, node_id: Option<&str>, geometry: Option<&Value>) -> ScResult<Self> {
        let empty = json!({});
        let source = match geometry {
            Some(geometry) => geometry,
            None => or(get(body, "geometry_data"), &empty),
        };
        _require_loaded(source)?;
        let mut geometry_data = part_geometry(source, node_id);
        let mut cfg = crate::hooks::selected_configuration(body, node_id);
        set_key(&mut cfg, "process", json!(process));
        set_key(&mut cfg, "process_route", json!([{"process": process, "sequence": 1}]));
        let mut configs = JsonMap::new();
        configs.insert(node_key(node_id).to_string(), cfg);
        set_key(&mut geometry_data, "node_configs", Value::Object(configs));
        let mut out = as_dict(body).cloned().unwrap_or_default();
        out.insert("process_type".into(), json!(process));
        out.insert("geometry_data".into(), geometry_data);
        Ok(_ProcessBody { body: Value::Object(out) })
    }

    // py: backend/app/services/machining_route_plan.py::_ProcessBody.__getattr__ @ eb87814487f8
    // py-suspect-ok: the attribute of the wrapped body.
    pub fn __getattr__(&self, name: &str) -> &Value {
        get(&self.body, name)
    }
}

// py: backend/app/services/machining_route_plan.py::_route_items @ 7d6dd59af4d5
/// The enabled route steps in their order (`sequence`, else the place in the list).
/// Port note: the sort key is read as a number (Python compares the values as they are).
pub fn _route_items(cfg: &Value) -> ScResult<Vec<Value>> {
    let mut items: Vec<(f64, Value)> = Vec::new();
    for (index, item) in items_if_list(get(cfg, "process_route")).iter().enumerate() {
        if !is_dict(item) || !truthy(get(item, "process")) || get(item, "enabled") == &Value::Bool(false) {
            continue;
        }
        let sequence = get(item, "sequence");
        let key = if truthy(sequence) { py_float(sequence)? } else { (index + 1) as f64 };
        items.push((key, item.clone()));
    }
    items.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    Ok(items.into_iter().map(|(_, item)| item).collect())
}

pub const SURFACE_OPERATIONS: &[&str] = &["surface_mill", "dome_mill", "loft_mill", "surface_unavailable"];
pub const AXIS_TOLERANCE_MM: f64 = 0.05;

// py: backend/app/services/machining_route_plan.py::_axis_centre @ 3d187610bd29
/// The turning axis line: the one of the turned cylinders (``turned_features.turning_axis``), else the box centre.
pub fn _axis_centre(turning: &Plan, centre: Option<&Value>) -> Value {
    if let Some(centre) = centre {
        if truthy(centre) {
            return centre.clone();
        }
    }
    let value = get(&turning.finished_envelope, "center_mm");
    if truthy(value) {
        value.clone()
    } else {
        json!({})
    }
}

// py: backend/app/services/machining_route_plan.py::on_turning_axis @ ca7f0ca5318e
/// A milling surface (a cone or a sphere) on the turning axis of the first process: the lathe turns it (d2o#1313).
/// ``centre``: the lateral centre of the turning axis (#1350); without it, the centre of the part box.
/// Python default: `centre=None`.
pub fn on_turning_axis(operation: &Op, turning: &Plan, centre: Option<&Value>) -> bool {
    if !SURFACE_OPERATIONS.contains(&operation.operation_type.as_str()) {
        return false;
    }
    let reference = get(&operation.params, "axis_reference");
    let axis = lower(&text_or_empty(get(&turning.coverage, "turn_axis")));
    let centre = _axis_centre(turning, centre);
    if !is_dict(reference) || !["x", "y", "z"].contains(&axis.as_str()) || !is_dict(get(reference, "center")) {
        return false;
    }
    // The `try` of Python: a KeyError, TypeError or ValueError is False.
    let check = || -> ScResult<bool> {
        let middle = get(reference, "center");
        for key in ["x", "y", "z"] {
            if key == axis {
                continue;
            }
            if (float_at(middle, key)? - float_or(&centre, key, 0.0)?).abs() > AXIS_TOLERANCE_MM {
                return Ok(false);
            }
        }
        let direction = get(reference, "axis");
        if direction.is_null() {
            return Ok(true);
        }
        if !is_dict(direction) {
            return Err(ScError::type_error("indices must be integers"));
        }
        let mut vector = Vec::new();
        for key in ["x", "y", "z"] {
            vector.push(float_at(direction, key)?);
        }
        let mut total = 0.0;
        for value in &vector {
            total += value * value;
        }
        let length = total.sqrt();
        Ok(length > 0.0 && float_at(direction, &axis)?.abs() / length >= 1.0 - 1e-6)
    };
    check().unwrap_or(false)
}

pub const POCKET_OPERATIONS: &[&str] = &["profile_pocket_exact", "pocket", "slot"];
pub const PROFILE_UNREACHABLE: &str = "We cannot reach this shape from an end of the part or from its side.";

// py: backend/app/services/machining_route_plan.py::_profile_label @ 6e68f943a3e2
/// The step name of a shape that milling cuts after turning: the hex, the flats or the offset disc.
pub fn _profile_label(profile: &Value, analysis: &Value) -> ScResult<String> {
    let mut faces: IndexMap<String, &Value> = IndexMap::new();
    for face in items_if_list(get(analysis, "faces")) {
        if is_dict(face) {
            faces.insert(py_str(get(face, "id")), face);
        }
    }
    let walls: Vec<&Value> = as_list(get(profile, "faces"))
        .iter()
        .filter_map(|name| name.as_str().and_then(|name| faces.get(name).copied()))
        .collect();
    let axis = py_str(item(profile, "axis")?);
    let mut flats = Vec::new();
    for face in &walls {
        if get_str(face, "type") != Some("plane") {
            continue;
        }
        let value = get(get(face, "normal"), &axis);
        let number = if truthy(value) { py_float(value)? } else { 0.0 };
        if number.abs() < 1e-3 {
            flats.push(*face);
        }
    }
    let discs: Vec<&Value> = walls.iter().copied().filter(|face| get_str(face, "type") == Some("cylinder")).collect();
    if get_str(profile, "kind") == Some("slot") {
        return Ok(format!(
            "Mill the {} mm slot, {} mm long",
            fmt_g(float_at(profile, "width")?),
            fmt_g(float_at(profile, "length")?)
        ));
    }
    if get_str(profile, "approach") == Some("side") {
        return Ok("Mill the flat from the side".into());
    }
    if !discs.is_empty() && flats.is_empty() {
        let value = or(or(get(get(discs[0], "analytic_geometry"), "radius_mm"), get(discs[0], "radius")), &NONE);
        let radius = if truthy(value) { py_float(value)? } else { 0.0 };
        return Ok(if radius != 0.0 {
            format!("Mill the Ø{} mm disc off the turning axis", fmt_g(2.0 * radius))
        } else {
            "Mill the disc off the turning axis".into()
        });
    }
    let centre = item(profile, "centre")?;
    let values: Vec<&Value> = match as_dict(centre) {
        Some(map) => map.values().collect(),
        None => return Err(ScError::AttributeError("object has no attribute 'values'".into())),
    };
    if values.len() != 2 {
        return Err(ScError::value_error(format!("too many values to unpack (expected 2, got {})", values.len())));
    }
    let (first, second) = (py_float(values[0])?, py_float(values[1])?);
    let mut points = Vec::new();
    for point in as_list(get(profile, "section")) {
        let pair = as_list(point);
        if pair.len() != 2 {
            return Err(ScError::value_error("not enough values to unpack (expected 2)"));
        }
        points.push((py_float(&pair[0])? - first, py_float(&pair[1])? - second));
    }
    let across = py_round(2.0 * crate::turned_features::_distance_to_edges(&points), 2);
    if flats.len() == 6 && discs.is_empty() {
        return Ok(format!("Mill the hexagon, {} mm across flats", fmt_g(across)));
    }
    if flats.len() == 2 && discs.is_empty() {
        return Ok(format!("Mill 2 flats, {} mm across", fmt_g(across)));
    }
    Ok(if !flats.is_empty() && discs.is_empty() {
        format!("Mill {} flats", flats.len())
    } else {
        "Mill the outline after turning".into()
    })
}

pub const HANDOFF_REASON: &str = "no_lathe_tool";
pub const CONE_FINISH_STEP_MM: f64 = 0.2;

// py: backend/app/services/machining_route_plan.py::lathe_handoffs @ 85d5fac45dbe
/// The features on the turning axis that the lathe hands to milling because it has no tool for them
/// (step-classifier#281, d2o#1417): the verified lathe run lists them in ``uncovered_features``.
pub fn lathe_handoffs(result: Option<&Value>) -> Vec<Value> {
    let empty = json!({});
    let result = result.filter(|value| truthy(value)).unwrap_or(&empty);
    as_list(get(result, "uncovered_features"))
        .iter()
        .filter(|item| {
            is_dict(item)
                && get_str(item, "route_to") == Some("cnc_milling")
                && get_str(item, "reason") == Some(HANDOFF_REASON)
                && truthy(get(item, "face_ids"))
        })
        .cloned()
        .collect()
}

/// Set the optional fields of a plan step (the dataclass keywords).
fn op_fields(mut operation: Op, status: &str, confidence: &str, feature_ids: Vec<String>, preview_mode: &str,
             geometry_source: &str, coverage_note: Value) -> Op {
    operation.status = status.into();
    operation.confidence = confidence.into();
    operation.feature_ids = feature_ids;
    operation.preview_mode = preview_mode.into();
    operation.geometry_source = geometry_source.into();
    operation.coverage_note = coverage_note;
    operation
}

// py: backend/app/services/machining_route_plan.py::axial_handoff_operations @ 39a0804c26c6
/// The steps of the features on the turning axis that milling makes for the lathe (d2o#1417).
///
/// A face of the engine is the record face "F<n + 1>". The part stands on its other end, and the tool comes along
/// the turning axis from the end where the feature opens: a cone gets a z-level contour, a bore circular milling.
/// ``ranks`` is the setup of each setup face (a new face gets the next setup, in place, as the Python dict).
/// Port note: a key of ``ranks`` is the `str()` of the face selector.
pub fn axial_handoff_operations(handoffs: &[Value], analysis: &Value, axis: &str, centre: &Value,
                                cutters: Option<&OwnedCutters>, ranks: &mut IndexMap<String, i64>)
                                -> ScResult<Vec<Op>> {
    use crate::milling_hole_methods::{hole_method, INTERPOLATION, MISSING};
    use crate::turned_features::{_box, on_axis};
    let mut faces: IndexMap<String, &Value> = IndexMap::new();
    for face in items_if_list(get(analysis, "faces")) {
        if is_dict(face) {
            faces.insert(py_str(get(face, "id")), face);
        }
    }
    let boxes: Vec<FBox> = faces.values().filter_map(|face| _box(face)).collect();
    if boxes.is_empty() {
        return Ok(vec![]);
    }
    let low_key = format!("{axis}_min");
    let high_key = format!("{axis}_max");
    let low = min_of(boxes.iter().map(|b| box_value(b, &low_key))).unwrap_or(0.0);
    let high = max_of(boxes.iter().map(|b| box_value(b, &high_key))).unwrap_or(0.0);
    let keys: Vec<&str> = ["x", "y", "z"].into_iter().filter(|key| *key != axis).collect();
    let mills: Vec<Value> = cutters
        .map(|c| c.items.as_slice())
        .unwrap_or(&[])
        .iter()
        .filter(|cutter| get_str(cutter, "category") == Some("end_mill") && truthy(get(cutter, "diameter_mm")))
        .cloned()
        .collect();
    // A plain Python list of cutters: no context and no not-assembled cutters.
    let mills = OwnedCutters::__init__(mills, None, None);
    let upper = sc_py::py_upper(axis);
    let mut operations = Vec::new();
    for (index, handoff) in handoffs.iter().enumerate() {
        let number = index + 1;
        let mut found: Vec<&Value> = Vec::new();
        for value in as_list(get(handoff, "face_ids")) {
            let name = format!("F{}", py_int_of(value)? + 1);
            if let Some(face) = faces.get(&name) {
                found.push(face);
            }
        }
        let is_boss_recess = get_str(handoff, "kind") == Some("bore_boss_recess");
        let mut on: Vec<&Value> = Vec::new();
        for face in found {
            let middle = or(get(or(get(face, "analytic_geometry"), &NONE), "center"), get(face, "center"));
            if on_axis(&merged(face, vec![("center", middle.clone())]), axis, centre) {
                on.push(face);
            } else if is_boss_recess && get_str(face, "type") == Some("plane") {
                // Keep the coaxial annular floor plane of a `bore_boss_recess` handoff (d2o#2328)
                // so its outward normal determines the open bore approach direction and all floor/boss
                // faces are covered by the milling op.
                let n = or(get(face, "outward_normal"), get(face, "normal"));
                let n_along = crate::face_check::_number(get(n, axis)).unwrap_or(0.0).abs();
                if n_along >= 0.98 {
                    on.push(face);
                }
            }
        }
        let found = on;
        let spans: Vec<Option<FBox>> = found.iter().map(|face| _box(face)).collect();
        if found.is_empty() || spans.iter().any(|span| span.is_none()) {
            continue;
        }
        let spans: Vec<FBox> = spans.into_iter().flatten().collect();
        let start = min_of(spans.iter().map(|b| box_value(b, &low_key))).unwrap_or(0.0);
        let stop = max_of(spans.iter().map(|b| box_value(b, &high_key))).unwrap_or(0.0);
        let selector: Option<String> = if (start - low).abs() <= 0.05 {
            Some(format!("<{upper}"))
        } else if (stop - high).abs() <= 0.05 {
            Some(format!(">{upper}"))
        } else if is_boss_recess {
            // An annular recess around a central boss sits at the bottom of a turned bore rather than
            // flush at the part end face. Determine the open bore end from the annular floor plane's
            // outward normal along `axis`, falling back to matching `bore_depth_mm` against the two ends.
            let mut floor_sel: Option<String> = None;
            for face in &found {
                if get_str(face, "type") == Some("plane") {
                    let n = or(get(face, "outward_normal"), get(face, "normal"));
                    if let Some(comp) = crate::face_check::_number(get(n, axis)) {
                        if comp >= 0.98 {
                            floor_sel = Some(format!(">{upper}"));
                            break;
                        } else if comp <= -0.98 {
                            floor_sel = Some(format!("<{upper}"));
                            break;
                        }
                    }
                }
            }
            floor_sel.or_else(|| {
                let bore_depth = crate::face_check::_number(get(handoff, "bore_depth_mm"))?;
                let d_high = (high - start).abs();
                let d_low = (stop - low).abs();
                if (d_high - bore_depth).abs() <= (d_low - bore_depth).abs() && (d_high - bore_depth).abs() <= 1.0 {
                    Some(format!(">{upper}"))
                } else if (d_low - bore_depth).abs() <= 1.0 {
                    Some(format!("<{upper}"))
                } else {
                    None
                }
            })
        } else {
            None
        };
        let depth = if selector.as_deref().map_or(false, |s| s.starts_with('<')) { stop - low } else { high - start };
        let mut large: Option<f64> = None;
        for b in &spans {
            for key in &keys {
                let middle = float_or(centre, key, 0.0)?;
                let value = py_max2(
                    (box_value(b, &format!("{key}_max")) - middle).abs(),
                    (box_value(b, &format!("{key}_min")) - middle).abs(),
                );
                large = Some(large.map_or(value, |best| py_max2(best, value)));
            }
        }
        // `max()` of an empty sequence: no lateral key is impossible for an axis "x", "y" or "z".
        let large = large.ok_or_else(|| ScError::value_error("max() arg is an empty sequence"))?;
        let cone = found.iter().all(|face| get_str(face, "type") == Some("cone"));
        let small = if cone && truthy(get(handoff, "small_diameter_mm")) {
            float_at(handoff, "small_diameter_mm")? / 2.0
        } else {
            let value = get(handoff, "diameter_mm");
            (if truthy(value) { py_float(value)? } else { 2.0 * large }) / 2.0
        };
        let length = stop - start;
        let rank: Option<i64> = match &selector {
            Some(selector) => {
                let next = ranks.values().copied().max().unwrap_or(0) + 1;
                Some(*ranks.entry(selector.clone()).or_insert(next))
            }
            None => None,
        };
        let face_selector = selector.clone().unwrap_or_else(|| format!(">{upper}"));
        let base = json!({
            "face_selector": face_selector, "setup_rank": rank, "depth": py_round(depth, 4),
            "max_depth": py_round(depth, 4), "length": py_round(length, 4), "axis": axis, "centre": centre,
            "handoff_feature": get(handoff, "feature_id"),
        });
        let mut ids = Vec::new();
        for face in &found {
            ids.push(py_str(item(face, "id")?));
        }
        let sequence = rank.filter(|r| *r != 0).unwrap_or(9) * 100 + 46;
        if cone {
            // The end mill that circular-mills the small end (at most 80 % of it, the owned and purchase rule of the
            // hole methods) also contours the cone above it: its flute reaches the cone and its reach the depth.
            let chosen = if selector.is_some() && small > 0.0 {
                hole_method(2.0 * small, Some(length), &mills, Reach::Num(Some(depth)), true)?
            } else {
                json!({})
            };
            let tool = if get_str(&chosen, "method") == Some(INTERPOLATION) && !get(&chosen, "tool").is_null() {
                Some(get(&chosen, "tool").clone())
            } else {
                None
            };
            let volume = std::f64::consts::PI * length / 3.0 * (large.powf(2.0) + large * small + small.powf(2.0))
                - std::f64::consts::PI * small.powf(2.0) * length;
            let ready = selector.is_some() && tool.is_some();
            let mut extra = vec![
                ("large_diameter", json!(py_round(2.0 * large, 4))),
                ("small_diameter", json!(py_round(2.0 * small, 4))),
                ("volume_mm3", json!(py_round(py_max2(volume, 0.0), 3))),
                ("outline_mm", json!(py_round(std::f64::consts::PI * (large + small), 4))),
                ("finish_step_mm", json!(CONE_FINISH_STEP_MM)),
            ];
            if let Some(tool) = tool.as_ref().filter(|tool| truthy(tool)) {
                extra.push(("tool", tool.clone()));
            }
            let note = if ready {
                Value::Null
            } else if selector.is_some() {
                json!(format!(
                    "No end mill that we have or can buy passes the Ø{} mm end and reaches {} mm.",
                    fmt_g(2.0 * small),
                    fmt_g(length)
                ))
            } else {
                json!("The feature opens at no end of the part.")
            };
            let operation = Op::new(
                format!("op46_axial_cone_{:02}", number),
                sequence,
                "axial_cone",
                format!("Mill the Ø{} to Ø{} mm cone, {} mm deep", fmt_g(2.0 * large), fmt_g(2.0 * small), fmt_g(length)),
                "Contour the cone on the turning axis level by level from the end of the part: the lathe has no tool for it.",
                merged(&base, extra),
            );
            operations.push(op_fields(
                operation,
                if ready { "ready" } else { "unavailable" },
                "exact",
                ids,
                if ready { "formula" } else { "unavailable" },
                "lathe_handoff",
                note,
            ));
            continue;
        }
        if is_boss_recess {
            // Annular recess around a central bore boss handed off by turning (d2o#2328):
            // the milling cutter must fit inside the radial annular gap `(D_outer - D_inner) / 2`,
            // cut the boss wall height (`length`), and reach the full bore floor depth (`depth`).
            let large_d = crate::face_check::_number(get(handoff, "large_diameter_mm"))
                .filter(|v| *v > 0.0)
                .unwrap_or(2.0 * large);
            let small_d = crate::face_check::_number(get(handoff, "small_diameter_mm"))
                .filter(|v| *v > 0.0)
                .unwrap_or(2.0 * small);
            let annular_width = ((large_d - small_d) / 2.0).max(0.0);
            let boss_wall = crate::face_check::_number(get(handoff, "depth_mm"))
                .filter(|v| *v > 0.0)
                .unwrap_or(length)
                .max(length);
            let fitting: Vec<Value> = if selector.is_some() && annular_width > 0.1 {
                mills
                    .items
                    .iter()
                    .filter(|m| crate::milling_end_mill_rule::fits(m, boss_wall, Some(depth), Some(annular_width)))
                    .cloned()
                    .collect()
            } else {
                vec![]
            };
            // Prefer an end mill <= 85% of the annular gap for clean circular/helical pocketing;
            // fall back to full annular width when only an exact-width slot cutter reaches.
            let clearance_fit: Vec<Value> = fitting
                .iter()
                .filter(|m| crate::face_check::_number(get(m, "diameter_mm")).unwrap_or(f64::INFINITY) <= annular_width * 0.85 + 1e-6)
                .cloned()
                .collect();
            let pool = if !clearance_fit.is_empty() { clearance_fit } else { fitting };
            let chosen_tool: Option<Value> = if pool.is_empty() {
                None
            } else {
                match crate::milling_catalogue::best_cutter(&pool, None, py_max2(depth, 0.001), None, true, 1.0, None)? {
                    Some(t) => Some(t),
                    None => {
                        let mut sorted = pool;
                        sorted.sort_by(|a, b| {
                            let ao = get_str(a, "source") == Some("catalogue");
                            let bo = get_str(b, "source") == Some("catalogue");
                            let ad = crate::face_check::_number(get(a, "diameter_mm")).unwrap_or(0.0);
                            let bd = crate::face_check::_number(get(b, "diameter_mm")).unwrap_or(0.0);
                            ao.cmp(&bo).then_with(|| PyFloat(bd).cmp(&PyFloat(ad)))
                        });
                        sorted.into_iter().next()
                    }
                }
            };
            let ready = selector.is_some() && chosen_tool.is_some();
            let r_outer = large_d / 2.0;
            let r_inner = small_d / 2.0;
            let volume = std::f64::consts::PI * (r_outer * r_outer - r_inner * r_inner).max(0.0) * boss_wall;
            let outline = 2.0 * std::f64::consts::PI * (r_outer + r_inner);
            let mut extra = vec![
                ("gap_step", json!(true)),
                ("approach", json!("bore_boss_recess")),
                ("large_diameter_mm", json!(py_round(large_d, 4))),
                ("small_diameter_mm", json!(py_round(small_d, 4))),
                ("annular_width_mm", json!(py_round(annular_width, 4))),
                ("span", json!([py_round(start, 4), py_round(stop, 4)])),
                ("volume_mm3", json!(py_round(py_max2(volume, 1.0), 3))),
                ("outline_mm", json!(py_round(py_max2(outline, 1.0), 4))),
                (
                    "regions",
                    json!([{
                        "box": [
                            py_round(-r_outer, 3),
                            py_round(r_outer, 3),
                            py_round(-r_outer, 3),
                            py_round(r_outer, 3),
                        ],
                        "depth_mm": py_round(depth, 3),
                    }]),
                ),
            ];
            if let Some(tool) = chosen_tool.as_ref().filter(|t| truthy(t)) {
                extra.push(("tool", crate::milling_hole_methods::_tool(tool)));
            }
            let note = if ready {
                Value::Null
            } else if selector.is_some() {
                json!(format!(
                    "No end mill of Ø{} mm or less that we have or can buy reaches {} mm into the bore boss recess.",
                    fmt_g(py_round(annular_width, 2)),
                    fmt_g(py_round(depth, 1)),
                ))
            } else {
                json!("The bore boss recess opens at no end of the part.")
            };
            let operation = Op::new(
                format!("op46_axial_boss_recess_{:02}", number),
                sequence,
                "turned_profile",
                format!(
                    "Mill the Ø{} to Ø{} mm annular recess around the Ø{} mm bore boss",
                    fmt_g(py_round(small_d, 2)),
                    fmt_g(py_round(large_d, 2)),
                    fmt_g(py_round(small_d, 2)),
                ),
                "Pocket the annular recess around the central bore boss from the open bore end: the lathe has no tool for it.",
                merged(&base, extra),
            );
            operations.push(op_fields(
                operation,
                if ready { "ready" } else { "unavailable" },
                "exact",
                ids,
                if ready { "formula" } else { "unavailable" },
                "lathe_handoff",
                note,
            ));
            continue;
        }
        let diameter = 2.0 * small;
        let method = if selector.is_some() {
            hole_method(diameter, Some(length), &mills, Reach::Num(Some(depth)), true)?
        } else {
            json!({"method": MISSING})
        };
        let ready = get_str(&method, "method") == Some(INTERPOLATION);
        let feature = get(handoff, "feature_id");
        let mut hole = JsonMap::new();
        hole.insert(
            "id".into(),
            if truthy(feature) { feature.clone() } else { json!(format!("handoff-{}", number)) },
        );
        hole.insert("diameter".into(), json!(py_round(diameter, 4)));
        hole.insert("depth".into(), json!(py_round(depth, 4)));
        hole.insert("cx".into(), json!(0.0));
        hole.insert("cy".into(), json!(0.0));
        hole.insert("through".into(), json!(false));
        hole.insert("face_selector".into(), get(&base, "face_selector").clone());
        hole.insert("method".into(), get(&method, "method").clone());
        hole.insert("tool".into(), get(&method, "tool").clone());
        if truthy(get(&method, "needed_tool")) {
            hole.insert("needed_tool".into(), get(&method, "needed_tool").clone());
        }
        let note = if ready {
            Value::Null
        } else if truthy(get(&method, "reason")) {
            get(&method, "reason").clone()
        } else {
            json!(format!("No end mill for the Ø{} mm bore that we have or can buy.", fmt_g(diameter)))
        };
        let operation = Op::new(
            format!("op46_axial_bore_{:02}", number),
            sequence,
            "bore",
            format!("Circular-mill the Ø{} mm bore on the turning axis", fmt_g(diameter)),
            "Circular-mill the bore from the end of the part: the lathe has no tool for it.",
            merged(&base, vec![
                ("holes", json!([Value::Object(hole)])),
                ("method", json!(INTERPOLATION)),
                ("tool", get(&method, "tool").clone()),
            ]),
        );
        operations.push(op_fields(
            operation,
            if ready { "ready" } else { "unavailable" },
            "exact",
            ids,
            if ready { "formula" } else { "unavailable" },
            "lathe_handoff",
            note,
        ));
    }
    Ok(operations)
}

// py: backend/app/services/machining_route_plan.py::turned_profile_operations @ eba96766a9e8
/// The steps of the shapes that milling cuts after turning (``turned_features.turned_profiles``, d2o#1350).
/// ``ranks``: the setup of each setup face of the milling plan; a new face gets the next setup (in place).
pub fn turned_profile_operations(profiles: &[Value], analysis: &Value, ranks: &mut IndexMap<String, i64>)
                                 -> ScResult<Vec<Op>> {
    let mut operations = Vec::new();
    for profile in profiles {
        let selector = item(profile, "face_selector")?.clone();
        let key = py_str(&selector);
        if !ranks.contains_key(&key) {
            let next = ranks.values().copied().max().unwrap_or(0) + 1;
            ranks.insert(key.clone(), next);
        }
        let rank = ranks[&key];
        let reachable = str_in(get(profile, "approach"), &["end", "side"]);
        let mut params = JsonMap::new();
        params.insert("face_selector".into(), selector.clone());
        params.insert("setup_rank".into(), json!(rank));
        params.insert("depth".into(), item(profile, "depth")?.clone());
        params.insert("max_depth".into(), item(profile, "depth")?.clone());
        params.insert("length".into(), item(profile, "length")?.clone());
        params.insert("volume_mm3".into(), item(profile, "volume_mm3")?.clone());
        params.insert("outline_mm".into(), item(profile, "outline_mm")?.clone());
        params.insert("turned_radius".into(), item(profile, "turned_radius")?.clone());
        params.insert("approach".into(), get(profile, "approach").clone());
        params.insert("axis".into(), item(profile, "axis")?.clone());
        params.insert("centre".into(), item(profile, "centre")?.clone());
        params.insert("span".into(), item(profile, "span")?.clone());
        params.insert("section".into(), item(profile, "section")?.clone());
        // A cut from the side (d2o#2060): what the release needs to cut it.
        for name in ["kind", "floor_mm", "cut_span", "width_range", "along", "normal", "max_tool_diameter", "round_ends"] {
            if let Some(value) = as_dict(profile).and_then(|map| map.get(name)) {
                params.insert(name.into(), value.clone());
            }
        }
        let operation = Op::new(
            format!("op45_{}", py_str(item(profile, "id")?)),
            rank * 100 + 45,
            "turned_profile",
            _profile_label(profile, analysis)?,
            "Cut the shape of the part across the turning axis from the turned diameter: the side of the end mill cuts each wall to the depth of the shape.",
            Value::Object(params),
        );
        let feature_ids = as_list(get(profile, "faces")).iter().map(py_str).collect();
        operations.push(op_fields(
            operation,
            if reachable { "ready" } else { "unavailable" },
            "exact",
            feature_ids,
            if reachable { "formula" } else { "unavailable" },
            "turned_profile_formula",
            if reachable { Value::Null } else { json!(PROFILE_UNREACHABLE) },
        ));
    }
    Ok(operations)
}

pub const GROOVE_INSIDE_MM: f64 = 0.05;

// py: backend/app/services/machining_route_plan.py::inside_pocket @ 81a15c7a8e88
/// A semi-cylindrical groove inside a pocket of the same face: a round end of a keyway (d2o#1350).
pub fn inside_pocket(operation: &Op, pockets: &[&Op]) -> bool {
    if operation.operation_type != "semi_cylindrical_groove" {
        return false;
    }
    let params = &operation.params;
    let values = || -> ScResult<(f64, f64, f64)> {
        Ok((float_at(params, "cx")?, float_at(params, "cy")?, float_at(params, "diameter")? / 2.0))
    };
    let (cx, cy, radius) = match values() {
        Ok(values) => values,
        Err(_) => return false,
    };
    for pocket in pockets {
        let b = &pocket.params;
        let inside = || -> ScResult<Option<bool>> {
            if !py_eq(get(b, "face_selector"), get(params, "face_selector")) {
                return Ok(None);
            }
            let half_x = float_at(b, "length")? / 2.0 + GROOVE_INSIDE_MM;
            let half_y = float_at(b, "width")? / 2.0 + GROOVE_INSIDE_MM;
            // `A and B or C and D`, with the lazy reads of Python.
            if (cx - float_at(b, "cx")?).abs() + radius <= half_x && (cy - float_at(b, "cy")?).abs() + radius <= half_y {
                return Ok(Some(true));
            }
            if (cx - float_at(b, "cx")?).abs() + radius <= half_y && (cy - float_at(b, "cy")?).abs() + radius <= half_x {
                return Ok(Some(true));
            }
            Ok(Some(false))
        };
        if let Ok(Some(true)) = inside() {
            return true;
        }
    }
    false
}

pub const LEVEL_DEPTH_MARGIN_MM: f64 = 0.001;
pub const MACHINING_PROCESSES: &[&str] = &["cnc_milling", "cnc_turning"];

/// `_FACE_TRANSVERSE`.
fn face_transverse(axis: &str) -> (&'static str, &'static str) {
    match axis {
        "z" => ("x", "y"),
        "x" => ("y", "z"),
        _ => ("x", "z"),
    }
}

// py: backend/app/services/machining_route_plan.py::_has_opposing_slot_wall @ 49638026c7c3
/// A plane on ``level_axis`` facing ``-sign`` beyond ``coord`` across the same axial & transverse span: slot wall.
pub fn _has_opposing_slot_wall(analysis: Option<&Value>, level_axis: &str, sign: i64, coord: f64, turn_axis: &str,
                               other_axis: &str, axial_range: (f64, f64), other_range: (f64, f64)) -> bool {
    let analysis = match analysis {
        Some(analysis) if is_dict(analysis) => analysis,
        _ => return false,
    };
    let expected_side = format!("{}{}", if sign > 0 { "-" } else { "+" }, sc_py::py_upper(level_axis));
    for face in items_if_list(get(analysis, "faces")) {
        if !is_dict(face)
            || get_str(face, "type") != Some("plane")
            || get_str(face, "axis") != Some(level_axis)
            || text_or_empty(get(face, "outward_side")) != expected_side
        {
            continue;
        }
        let b = get(face, "bbox");
        let read = || -> ScResult<Option<(f64, f64, f64, f64)>> {
            let other_coord = float_at(face, "coordinate")?;
            if (other_coord - coord) * sign as f64 <= AXIS_TOLERANCE_MM || !is_dict(b) {
                return Ok(None);
            }
            Ok(Some((
                float_at(b, &format!("{turn_axis}_min"))?,
                float_at(b, &format!("{turn_axis}_max"))?,
                float_at(b, &format!("{other_axis}_min"))?,
                float_at(b, &format!("{other_axis}_max"))?,
            )))
        };
        let (a_lo, a_hi, o_lo, o_hi) = match read() {
            Ok(Some(values)) => values,
            _ => continue,
        };
        if a_lo < axial_range.1 - AXIS_TOLERANCE_MM
            && a_hi > axial_range.0 + AXIS_TOLERANCE_MM
            && o_lo < other_range.1 - AXIS_TOLERANCE_MM
            && o_hi > other_range.0 + AXIS_TOLERANCE_MM
        {
            return true;
        }
    }
    false
}

// py: backend/app/services/machining_route_plan.py::_turned_axial_union_ok @ 7418e10019c6
/// True when one or more coplanar axial plane boxes form a circular turned shoulder/end/bore face around (cu, cv).
pub fn _turned_axial_union_ok(bounds: &[(f64, f64, f64, f64)], cu: f64, cv: f64) -> bool {
    if bounds.is_empty() {
        return false;
    }
    if bounds.len() > 1
        && !bounds.iter().all(|(u0, u1, v0, v1)| {
            *u0 <= cu + AXIS_TOLERANCE_MM
                && *u1 >= cu - AXIS_TOLERANCE_MM
                && *v0 <= cv + AXIS_TOLERANCE_MM
                && *v1 >= cv - AXIS_TOLERANCE_MM
        })
    {
        return false;
    }
    let u_lo = min_of(bounds.iter().map(|b| b.0)).unwrap_or(0.0);
    let u_hi = max_of(bounds.iter().map(|b| b.1)).unwrap_or(0.0);
    let v_lo = min_of(bounds.iter().map(|b| b.2)).unwrap_or(0.0);
    let v_hi = max_of(bounds.iter().map(|b| b.3)).unwrap_or(0.0);
    let extents = [-(u_lo - cu), u_hi - cu, -(v_lo - cv), v_hi - cv];
    let max_r = max_of(extents).unwrap_or(0.0);
    let min_r = min_of(extents).unwrap_or(0.0);
    if max_r <= AXIS_TOLERANCE_MM || min_r <= AXIS_TOLERANCE_MM {
        return false;
    }
    // Full circular shoulder (4/4 at R), single keyway/flat notch (3/4 at R), or shallow double keyway
    // notch (>= 2/4 at R with min extent >= 85% of R).
    let at_radius = extents.iter().filter(|value| (**value - max_r).abs() <= 2.0 * AXIS_TOLERANCE_MM).count();
    at_radius >= 3 || (at_radius >= 2 && min_r >= 0.85 * max_r)
}

// py: backend/app/services/machining_route_plan.py::split_turned_axial_faces @ 651cb417c834
/// Coplanar axial plane faces split across a symmetry plane whose union is a turned circular face (#2242).
pub fn split_turned_axial_faces(analysis: Option<&Value>, axis: Option<&str>, centre: Option<&Value>)
                                -> ScResult<IndexSet<String>> {
    use crate::turned_features::{_box, _cardinal_axis, _vector};
    let axis_name = lower(axis.unwrap_or(""));
    let (analysis, centre) = match (analysis, centre) {
        (Some(analysis), Some(centre)) if is_dict(analysis) && is_dict(centre) => (analysis, centre),
        _ => return Ok(IndexSet::new()),
    };
    if !["x", "y", "z"].contains(&axis_name.as_str()) {
        return Ok(IndexSet::new());
    }
    let (u_key, v_key) = face_transverse(&axis_name);
    let (cu, cv) = match (float_or(centre, u_key, 0.0), float_or(centre, v_key, 0.0)) {
        (Ok(cu), Ok(cv)) => (cu, cv),
        _ => return Ok(IndexSet::new()),
    };
    type Entry = (String, f64, String, (f64, f64, f64, f64));
    let mut groups: Vec<Vec<Entry>> = Vec::new();
    let min_key = format!("{axis_name}_min");
    let max_key = format!("{axis_name}_max");
    for face in items_if_list(get(analysis, "faces")) {
        if !is_dict(face) || get_str(face, "type") != Some("plane") || !truthy(get(face, "id")) {
            continue;
        }
        let mut f_axis = lower(&text_or_empty(get(face, "axis")));
        if !["x", "y", "z"].contains(&f_axis.as_str()) {
            f_axis = _cardinal_axis(_vector(get(face, "outward_normal")).or_else(|| _vector(get(face, "normal"))))
                .unwrap_or_default();
        }
        if f_axis != axis_name {
            continue;
        }
        let b = match _box(face) {
            Some(b) if (box_value(&b, &max_key) - box_value(&b, &min_key)).abs() <= AXIS_TOLERANCE_MM => b,
            _ => continue,
        };
        let coord = if !get(face, "coordinate").is_null() {
            py_float(get(face, "coordinate"))?
        } else {
            0.5 * (box_value(&b, &min_key) + box_value(&b, &max_key))
        };
        let side = text_or_empty(get(face, "outward_side"));
        let entry: Entry = (
            py_str(get(face, "id")),
            coord,
            side.clone(),
            (
                box_value(&b, &format!("{u_key}_min")),
                box_value(&b, &format!("{u_key}_max")),
                box_value(&b, &format!("{v_key}_min")),
                box_value(&b, &format!("{v_key}_max")),
            ),
        );
        match groups.iter_mut().find(|group| group[0].2 == side && (group[0].1 - coord).abs() <= AXIS_TOLERANCE_MM) {
            Some(group) => group.push(entry),
            None => groups.push(vec![entry]),
        }
    }
    let mut found = IndexSet::new();
    for group in &groups {
        let bounds: Vec<(f64, f64, f64, f64)> = group.iter().map(|entry| entry.3).collect();
        if group.len() >= 2 && _turned_axial_union_ok(&bounds, cu, cv) {
            for entry in group {
                found.insert(entry.0.clone());
            }
        }
    }
    Ok(found)
}

/// `(max(float(c[0]) for c in corners) - min(...)) / 2` and the same for `c[1]`.
fn corner_halves(corners: &[Value]) -> ScResult<(f64, f64)> {
    let mut us = Vec::new();
    let mut vs = Vec::new();
    for corner in corners {
        us.push(py_float(index_of(corner, 0)?)?);
    }
    for corner in corners {
        vs.push(py_float(index_of(corner, 1)?)?);
    }
    let half_u = (max_of(us.iter().copied()).unwrap_or(0.0) - min_of(us.iter().copied()).unwrap_or(0.0)) / 2.0;
    let half_v = (max_of(vs.iter().copied()).unwrap_or(0.0) - min_of(vs.iter().copied()).unwrap_or(0.0)) / 2.0;
    Ok((half_u, half_v))
}

/// `c[i]`: IndexError past the end, TypeError for a value that is no list.
fn index_of(value: &Value, index: usize) -> ScResult<&Value> {
    match value {
        Value::Array(items) => items.get(index).ok_or_else(|| ScError::IndexError("list index out of range".into())),
        _ => Err(ScError::type_error("object is not subscriptable")),
    }
}

/// `u, v = corner` for each corner: the two lists.
fn corner_points(corners: &[&Value]) -> ScResult<(Vec<f64>, Vec<f64>)> {
    let mut us = Vec::new();
    let mut vs = Vec::new();
    for corner in corners {
        let pair = as_list(corner);
        if pair.len() != 2 {
            return Err(ScError::value_error("not enough values to unpack (expected 2)"));
        }
        us.push(py_float(&pair[0])?);
        vs.push(py_float(&pair[1])?);
    }
    Ok((us, vs))
}

// py: backend/app/services/machining_route_plan.py::without_turned_levels @ 969c00b83c0b
/// The level roughing of milling after turning, without the turned levels, split circular faces, bore-interior
/// planes, split hole floors, or keyway side walls (d2o#1334, #2218, #2242). None when no level is left.
/// Python defaults: `centre=None`, `excluded=frozenset()`, `turn_axis=None`, `analysis=None`.
/// Port note: a corner value is read with `float()` (Python keeps an int corner as an int in `cx` .. `width`).
pub fn without_turned_levels(operation: &Op, turning: &Plan, centre: Option<&Value>, excluded: &IndexSet<String>,
                             turn_axis: Option<&str>, analysis: Option<&Value>) -> ScResult<Option<Op>> {
    let params = &operation.params;
    let levels = get(params, "levels");
    let axis = match turn_axis.filter(|axis| !axis.is_empty()) {
        Some(axis) => lower(axis),
        None => lower(&text_or_empty(get(&turning.coverage, "turn_axis"))),
    };
    let centre = _axis_centre(turning, centre);
    if operation.operation_type != "level_rough"
        || !is_list(levels)
        || as_list(levels).is_empty()
        || !["x", "y", "z"].contains(&axis.as_str())
    {
        return Ok(Some(operation.clone()));
    }
    let levels = as_list(levels);
    let face_selector = text_or_empty(get(params, "face_selector"));
    let face_sign: i64 = if face_selector.starts_with('>') {
        1
    } else if face_selector.starts_with('<') {
        -1
    } else {
        0
    };
    let mut excluded = excluded.clone();
    let analysis = analysis.filter(|analysis| is_dict(analysis));
    let with_bores = analysis.is_some();
    if let Some(analysis) = analysis {
        for name in crate::turned_features::split_hole_floors(analysis)? {
            excluded.insert(name);
        }
    }

    // Pre-group coplanar axial levels on ``level_axis == axis`` so symmetry-split circular turned faces are evaluated
    // together (#2242).
    let mut split_turned_indices: IndexSet<usize> = IndexSet::new();
    let (u_ax, v_ax) = face_transverse(&axis);
    let grouped = || -> ScResult<IndexSet<usize>> {
        let cu_ax = float_or(&centre, u_ax, 0.0)?;
        let cv_ax = float_or(&centre, v_ax, 0.0)?;
        let mut axial_groups: Vec<Vec<(usize, f64, (f64, f64, f64, f64))>> = Vec::new();
        for (idx, level) in levels.iter().enumerate() {
            if !is_dict(level) || lower(&text_or_empty(get(level, "axis"))) != axis {
                continue;
            }
            let middle = get(level, "center");
            let corners = items_if_list(get(level, "corners"));
            if !is_dict(middle) || corners.len() < 2 {
                continue;
            }
            let (half_u, half_v) = corner_halves(corners)?;
            let (mu, mv, coord) = (float_at(middle, u_ax)?, float_at(middle, v_ax)?, float_at(middle, &axis)?);
            let entry = (idx, coord, (mu - half_u, mu + half_u, mv - half_v, mv + half_v));
            match axial_groups.iter_mut().find(|group| (group[0].1 - coord).abs() <= AXIS_TOLERANCE_MM) {
                Some(group) => group.push(entry),
                None => axial_groups.push(vec![entry]),
            }
        }
        let mut found = IndexSet::new();
        for group in &axial_groups {
            let bounds: Vec<(f64, f64, f64, f64)> = group.iter().map(|entry| entry.2).collect();
            if group.len() >= 2 && _turned_axial_union_ok(&bounds, cu_ax, cv_ax) {
                for entry in group {
                    found.insert(entry.0);
                }
            }
        }
        Ok(found)
    };
    if let Ok(found) = grouped() {
        split_turned_indices = found;
    }

    // Port note: an error of `bore_radius` is read as the caught KeyError, TypeError, ValueError or IndexError.
    let turned = |index: usize, level: &Value| -> bool {
        if split_turned_indices.contains(&index) {
            return true;
        }
        let middle = get(level, "center");
        let level_axis = lower(&text_or_empty(get(level, "axis")));
        let corners = items_if_list(get(level, "corners"));
        if !is_dict(middle) || !["x", "y", "z"].contains(&level_axis.as_str()) || corners.len() < 2 {
            return false;
        }
        let (u_key, v_key) = face_transverse(&level_axis);
        let check = || -> ScResult<bool> {
            let (half_u, half_v) = corner_halves(corners)?;
            if level_axis == axis {
                let (cu, cv) = (float_or(&centre, u_key, 0.0)?, float_or(&centre, v_key, 0.0)?);
                let (mu, mv) = (float_at(middle, u_key)?, float_at(middle, v_key)?);
                return Ok(_turned_axial_union_ok(&[(mu - half_u, mu + half_u, mv - half_v, mv + half_v)], cu, cv));
            }
            if face_sign == 0 {
                return Ok(false);
            }
            let coord = float_at(middle, &level_axis)?;
            let offset = coord - float_or(&centre, &level_axis, 0.0)?;
            let other_key = ["x", "y", "z"].into_iter().find(|key| *key != axis && *key != level_axis).unwrap_or("z");
            let half_other = if other_key == u_key { half_u } else { half_v };
            let half_axial = if other_key == u_key { half_v } else { half_u };
            let other_mid = float_at(middle, other_key)?;
            let (other_lo, other_hi) = (other_mid - half_other, other_mid + half_other);
            let other_centre = float_or(&centre, other_key, 0.0)?;
            let axial_mid = float_at(middle, &axis)?;
            let axial_range = (axial_mid - half_axial, axial_mid + half_axial);
            if let (true, Some(analysis)) = (with_bores, analysis) {
                let bore_r = crate::turned_features::bore_radius(analysis, &axis, &centre, axial_range)?;
                if bore_r > AXIS_TOLERANCE_MM
                    && offset.abs() <= bore_r + AXIS_TOLERANCE_MM
                    && other_lo < other_centre + bore_r + AXIS_TOLERANCE_MM
                    && other_hi > other_centre - bore_r - AXIS_TOLERANCE_MM
                {
                    return Ok(true);
                }
            }
            if face_sign as f64 * offset > AXIS_TOLERANCE_MM {
                return Ok(false);
            }
            // Faces inward toward the turning axis: keyway/slot side wall when it sits on one side of the axis
            // along the third coordinate or faces an opposing slot wall.
            if other_lo >= other_centre - AXIS_TOLERANCE_MM || other_hi <= other_centre + AXIS_TOLERANCE_MM {
                return Ok(true);
            }
            Ok(_has_opposing_slot_wall(analysis, &level_axis, face_sign, coord, &axis, other_key, axial_range,
                                       (other_lo, other_hi)))
        };
        check().unwrap_or(false)
    };

    // ``excluded``: the faces of a bore keyway (EDM, #1350), turned profile/slot walls (#2218), and split hole floors.
    let kept: Vec<Value> = levels
        .iter()
        .enumerate()
        .filter(|(index, level)| is_dict(level) && !turned(*index, level) && !excluded.contains(&py_str(get(level, "id"))))
        .map(|(_, level)| level.clone())
        .collect();
    if kept.is_empty() {
        return Ok(None);
    }
    let mut depths = Vec::new();
    for level in &kept {
        depths.push(float_at(level, "depth")?);
    }
    let depth = max_of(depths).unwrap_or(0.0);
    let corners: Vec<&Value> = kept.iter().flat_map(|level| as_list(get(level, "corners")).iter()).collect();
    let (us, vs) = corner_points(&corners)?;
    let mut changed = as_dict(params).cloned().unwrap_or_default();
    changed.insert("depth".into(), json!(py_round(depth, 4)));
    changed.insert("level_count".into(), json!(kept.len()));
    changed.insert("levels".into(), Value::Array(kept.clone()));
    changed.insert("max_depth".into(), json!(py_round(depth + LEVEL_DEPTH_MARGIN_MM, 4)));
    if !corners.is_empty() {
        let (u_lo, u_hi) = (min_of(us.iter().copied()).unwrap_or(0.0), max_of(us.iter().copied()).unwrap_or(0.0));
        let (v_lo, v_hi) = (min_of(vs.iter().copied()).unwrap_or(0.0), max_of(vs.iter().copied()).unwrap_or(0.0));
        changed.insert("cx".into(), json!((u_lo + u_hi) / 2.0));
        changed.insert("cy".into(), json!((v_lo + v_hi) / 2.0));
        changed.insert("length".into(), json!(py_max2(u_hi - u_lo, 0.1)));
        changed.insert("width".into(), json!(py_max2(v_hi - v_lo, 0.1)));
    }
    let mut out = operation.clone();
    out.params = Value::Object(changed);
    out.feature_ids = kept.iter().filter(|level| !get(level, "id").is_null()).map(|level| py_str(get(level, "id"))).collect();
    Ok(Some(out))
}

pub const TURNED_VISE_NOTE: &str = "The vise holds the turned part on its round side (V-jaws or parallels).";
pub const TURNED_END_VISE_NOTE: &str = "The vise holds the turned part across its diameter, with its end up.";
pub const RAW_STOCK_NOTE: &str = "The first setup holds the raw stock.";

// py: backend/app/services/machining_route_plan.py::_setup_ranks @ d7b6a9b30d9c
/// The setup rank of each setup face of the milling plan (its ``setup_plan``).
pub fn _setup_ranks(milling_plan: Option<&Plan>) -> IndexMap<String, i64> {
    let mut out = IndexMap::new();
    let setup_plan = match milling_plan {
        Some(plan) => get(&plan.coverage, "setup_plan"),
        None => &NONE,
    };
    for setup in items_if_list(get(setup_plan, "setups")) {
        if is_dict(setup) && truthy(get(setup, "face")) && is_int(get(setup, "rank")) {
            if let Some(rank) = get(setup, "rank").as_i64() {
                out.insert(py_str(get(setup, "face")), rank);
            }
        }
    }
    out
}

// py: backend/app/services/machining_route_plan.py::turned_stock @ 244ba0e2d7b6
/// The milling stock of a part milled after turning: the turned part, not a raw block (d2o#2126).
/// Python default: `profiles=None`.
pub fn turned_stock(milling_plan: Option<&Plan>, axis: Option<&str>, profiles: Option<&[Value]>) -> ScResult<Option<Value>> {
    let empty = json!({});
    let finished = match milling_plan {
        Some(plan) if truthy(&plan.finished_envelope) => &plan.finished_envelope,
        _ => &empty,
    };
    let axis = lower(axis.unwrap_or(""));
    let names = ["length", "width", "height"];
    let mut sizes: Vec<f64> = Vec::new();
    for name in names {
        match float_at(finished, name) {
            Ok(value) => sizes.push(value),
            Err(_) => return Ok(None),
        }
    }
    let size_key = |key: &str| match key {
        "x" => "length",
        "y" => "width",
        _ => "height",
    };
    if !["x", "y", "z"].contains(&axis.as_str()) || min_of(sizes.iter().copied()).unwrap_or(0.0) <= 0.0 {
        return Ok(None);
    }
    let across: Vec<&str> = ["x", "y", "z"].into_iter().filter(|key| *key != axis).map(size_key).collect();
    let mut radius: Option<f64> = None;
    for profile in profiles.unwrap_or(&[]) {
        if !is_dict(profile) {
            continue;
        }
        let value = get(profile, "turned_radius");
        let number = if truthy(value) { py_float(value)? } else { 0.0 };
        radius = Some(radius.map_or(number, |best| py_max2(best, number)));
    }
    let radius = radius.unwrap_or(0.0);
    let size = |name: &str| sizes[names.iter().position(|n| *n == name).unwrap_or(0)];
    let mut largest = size(across[0]);
    for name in &across[1..] {
        largest = py_max2(largest, size(name));
    }
    let diameter = py_round(py_max2(largest, 2.0 * radius), 4);
    let mut out = JsonMap::new();
    for name in names {
        out.insert(name.into(), json!(if across.contains(&name) { diameter } else { size(name) }));
    }
    out.insert("source".into(), json!("turned_part"));
    out.insert("turn_axis".into(), json!(axis));
    out.insert("datums".into(), json!({"stock_center_offset_mm": 0.0}));
    Ok(Some(Value::Object(out)))
}

// py: backend/app/services/machining_route_plan.py::_route_setup_plan @ 056fa11ff4ca
/// The setup plan of the milling plan less the setups that no milling step of the route uses (#1694 route 6).
/// A milling step on a face that the setup plan did not select gets its setup (d2o#2126). ``turn_axis``: the turning
/// axis when the lathe turns the part first (the vise holds the turned part). ``stock``: the turned part.
/// Python defaults: `turn_axis=None`, `stock=None`.
pub fn _route_setup_plan(milling_plan: Option<&Plan>, operations: &[Op], turn_axis: Option<&str>,
                         stock: Option<&Value>) -> ScResult<Option<Value>> {
    use crate::milling_placement::TURNED_PART_KEY;
    use crate::milling_setup_plan::{added_setup_holding, setups_with_steps, step_setup_rank, FACES};
    let setup_plan = match milling_plan {
        Some(plan) => get(&plan.coverage, "setup_plan"),
        None => &NONE,
    };
    if !is_dict(setup_plan) {
        return Ok(None);
    }
    let mut planned: Vec<Value> = items_if_list(get(setup_plan, "setups")).iter().filter(|s| is_dict(s)).cloned().collect();
    let mut known: Vec<Value> = planned.iter().map(|setup| get(setup, "rank").clone()).collect();
    let steps: Vec<Value> = operations.iter().map(|operation| operation.to_dict()).collect();
    for (operation, step) in operations.iter().zip(&steps) {
        let kind = operation.operation_type.as_str();
        let face = get(&operation.params, "face_selector");
        let rank = step_setup_rank(step);
        let rank = match rank {
            Some(rank) => rank,
            None => continue,
        };
        let face_name = face.as_str().filter(|name| FACES.contains(name) || crate::milling_setup_frame::is_indexed_face(name));
        if kind.starts_with("turn_") || kind == "final_step_geometry" || known.iter().any(|k| py_eq(k, &json!(rank)))
            || face_name.is_none()
        {
            continue;
        }
        known.push(json!(rank));
        let mut setup = JsonMap::new();
        setup.insert("face".into(), face.clone());
        setup.insert("rank".into(), json!(rank));
        setup.insert("feature_ids".into(), json!(operation.feature_ids));
        if face_name.is_some_and(crate::milling_setup_frame::is_indexed_face) {
            setup.insert("holding".into(), json!("needs_fixture"));
            setup.insert("indexed".into(), json!(true));
        } else if let Some(holding) = as_dict(&added_setup_holding(setup_plan, face_name.unwrap_or(""))) {
            for (key, value) in holding {
                setup.insert(key.clone(), value.clone());
            }
        }
        setup.insert("holding_note".into(), json!(format!("Added for the operation: {}.", operation.label)));
        planned.push(Value::Object(setup));
    }
    let mut setups: Vec<Value> =
        setups_with_steps(Some(&planned), &steps, false, &IndexSet::new()).into_iter().cloned().collect();
    let mut keyed = Vec::new();
    for setup in setups.drain(..) {
        keyed.push((py_float(get(&setup, "rank"))?, setup));
    }
    keyed.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    let mut setups: Vec<Value> = keyed.into_iter().map(|(_, setup)| setup).collect();
    if setups.is_empty() {
        return Ok(None);
    }
    let axis = lower(turn_axis.unwrap_or(""));
    if ["x", "y", "z"].contains(&axis.as_str()) {
        for setup in setups.iter_mut() {
            // The price check gives a fixture, not "Cannot make", to a setup that no vise or clamp holds (d2o#2126).
            set_key(setup, TURNED_PART_KEY, json!(true));
            let face = text_or_empty(get(setup, "face"));
            if crate::milling_setup_frame::is_indexed_face(&face) {
                continue;
            }
            let tool_axis = lower(&face.chars().skip(1).take(1).collect::<String>());
            if tool_axis.is_empty() {
                continue;
            }
            let vise = get_str(setup, "holding") == Some("vise");
            if tool_axis != axis && !vise {
                let jaw = get(setup, "jaw_axis");
                let jaw_axis = if truthy(jaw) {
                    jaw.clone()
                } else {
                    json!(["x", "y", "z"].into_iter().find(|key| *key != axis && *key != tool_axis).unwrap_or("z"))
                };
                set_key(setup, "holding", json!("vise"));
                set_key(setup, "jaw_axis", jaw_axis);
                set_key(setup, "holding_note", json!(TURNED_VISE_NOTE));
            } else if tool_axis == axis && (!vise || get_str(setup, "holding_note") == Some(RAW_STOCK_NOTE)) {
                set_key(setup, "holding", json!("vise"));
                set_key(setup, "jaw_axis", json!(["x", "y", "z"].into_iter().find(|key| *key != axis).unwrap_or("x")));
                set_key(setup, "holding_note", json!(TURNED_END_VISE_NOTE));
            }
        }
    }
    if let Some(stock) = stock.filter(|stock| truthy(stock)) {
        // The reach and the workpiece of each setup on the turned part (machine_reach.milling_setup_reaches).
        let mut tools: Vec<&Value> = Vec::new();
        for operation in operations {
            let mut candidates = vec![get(&operation.params, "tool")];
            for hole in items_if_list(get(&operation.params, "holes")) {
                if is_dict(hole) {
                    candidates.push(get(hole, "tool"));
                }
            }
            tools.extend(candidates.into_iter().filter(|tool| is_dict(tool)));
        }
        let mut diameters = Vec::new();
        for tool in &tools {
            let category = match as_dict(tool).and_then(|map| map.get("category")) {
                Some(value) => value.clone(),
                None => json!("end_mill"),
            };
            if category.as_str() == Some("end_mill") && is_number(get(tool, "diameter_mm")) {
                diameters.push(py_float(get(tool, "diameter_mm"))?);
            }
        }
        let largest = max_of(diameters);
        let density = setups.iter().map(|setup| get(setup, "density_g_cm3")).find(|value| truthy(value)).cloned();
        crate::machine_reach::setup_reaches(&mut setups, operations, stock, false, largest)?;
        for setup in setups.iter_mut() {
            if let Some(density) = density.as_ref() {
                if !truthy(get(setup, "density_g_cm3")) {
                    set_key(setup, "density_g_cm3", density.clone());
                }
            }
        }
    }
    let order: Vec<Value> = setups.iter().map(|setup| get(setup, "face").clone()).collect();
    Ok(Some(merged(setup_plan, vec![("setups", Value::Array(setups)), ("order", Value::Array(order))])))
}

// py: backend/app/services/machining_route_plan.py::build_machining_route_plan @ 12b1a4dc3787
/// One stock chain: the plan dict (`MachiningGeometryPlan.to_dict`). `body` is the body dict (`id`,
/// `geometry_data`). Python defaults: `node_id=None`, `milling_cutters=None`, `lathe_handoffs=None`.
pub fn build_machining_route_plan(
    body: &Value,
    node_id: Option<&str>,
    milling_cutters: Option<&crate::milling_hole_methods::OwnedCutters>,
    lathe_handoffs: Option<&[Value]>,
) -> ScResult<Value> {
    let cfg = crate::hooks::selected_configuration(body, node_id);
    let instances = crate::hooks::process_occurrences(body, &cfg, node_id)?;
    let machining: Vec<&Value> =
        instances.iter().filter(|instance| str_in(get(instance, "process"), MACHINING_PROCESSES)).collect();
    if machining.len() <= 1 {
        let mut plan = MachiningGeometryPlanBuilder.build(body, node_id, milling_cutters, &storage_root())?;
        let signature = crate::hooks::process_input_signature(body, &cfg, node_id)?;
        set_key(&mut plan.coverage, "input_signature", json!(signature));
        let plan = laser_blank_plan(body, node_id, &cfg, plan)?;
        let plan = crate::hooks::apply_gas_cut_blank_plan(body, node_id, &cfg, plan)?;
        let plan = apply_as_supplied_intents(body, node_id, &cfg, plan)?;
        return Ok(edm_handover_plan(body, node_id, &cfg, plan)?.to_dict());
    }
    let plan = _ordered_route_plan(body, node_id, &cfg, &instances, milling_cutters, lathe_handoffs)?;
    let plan = apply_as_supplied_intents(body, node_id, &cfg, plan)?;
    Ok(edm_handover_plan(body, node_id, &cfg, plan)?.to_dict())
}

// Steps that only finish given faces of the part (no material volume of their own): a step for faces that a wire or
// sinker EDM step makes is no milling work.
pub const FACE_STEPS: &[&str] = &["edge_break", "surface_finish"];
pub const EDM_PRUNABLE_STEPS: &[&str] = &[
    "profile_pocket", "profile_pocket_exact", "pocket", "slot", "slot_mill", "semi_cylindrical_groove", "turned_profile",
];

/// The face names in each value, when every value names at least one face.
fn named_faces(values: &[Value]) -> Option<IndexSet<String>> {
    let parsed: Vec<Vec<String>> = values.iter().map(|value| face_name_findall(&py_str(value))).collect();
    if parsed.iter().all(|group| !group.is_empty()) {
        Some(parsed.into_iter().flatten().collect())
    } else {
        None
    }
}

// py: backend/app/services/machining_route_plan.py::_edm_op_faces @ 1893bb7bbad4
pub fn _edm_op_faces(operation: &Op) -> IndexSet<String> {
    let source_ids = get(&operation.params, "source_face_ids");
    if is_list(source_ids) && truthy(source_ids) {
        if let Some(found) = named_faces(as_list(source_ids)) {
            return found;
        }
    }
    if !operation.feature_ids.is_empty() {
        let values: Vec<Value> = operation.feature_ids.iter().map(|name| json!(name)).collect();
        if let Some(found) = named_faces(&values) {
            return found;
        }
    }
    IndexSet::new()
}

// py: backend/app/services/machining_route_plan.py::_face_step @ 7649aa1d6956
// py-suspect-ok: one condition, as in Python.
pub fn _face_step(operation: &Op) -> bool {
    FACE_STEPS.contains(&operation.operation_type.as_str()) || truthy(get(&operation.params, "gap_step"))
}

// py: backend/app/services/machining_route_plan.py::_handed_faces @ 9d7424d373a0
/// The EDM faces that this step must not make: every EDM face for a face step, a shape milled after turning or a
/// step that we cannot make; for another step that removes material only the wire faces.
pub fn _handed_faces(operation: &Op, methods: &IndexMap<String, String>) -> IndexSet<String> {
    if _face_step(operation) || operation.operation_type == "turned_profile" || operation.status != "ready" {
        return methods.keys().cloned().collect();
    }
    methods.iter().filter(|(_, method)| method.as_str() != "sinker_edm").map(|(face, _)| face.clone()).collect()
}

// py: backend/app/services/machining_route_plan.py::_turning_step @ b351a7fb3104
// py-suspect-ok: one condition, as in Python.
pub fn _turning_step(operation: &Op) -> bool {
    operation.operation_type.starts_with("turn_")
}

// py: backend/app/services/machining_route_plan.py::_face_name @ ec5c76987e96
/// ``F{n}``: the name of a face of the part record; None for a feature id (a pocket, a hole group).
/// Port note: `isdigit` is read as ASCII digits.
pub fn _face_name(name: &str) -> Option<String> {
    let chars: Vec<char> = name.chars().collect();
    if chars.len() > 1 && chars[0] == 'F' && chars[1..].iter().all(|c| c.is_ascii_digit()) {
        Some(name.to_string())
    } else {
        None
    }
}

// py: backend/app/services/machining_route_plan.py::_regions @ 09ff2c0ebb45
/// The wall faces of each pocket and slot of the part record, by feature id: the faces that its step makes.
pub fn _regions(part: &Value) -> IndexMap<String, IndexSet<String>> {
    let mut out = IndexMap::new();
    let items = items_if_list(get(part, "pockets")).iter().chain(items_if_list(get(part, "slots")).iter());
    for entry in items {
        if !is_dict(entry) || !truthy(get(entry, "id")) {
            continue;
        }
        let check = get(entry, "boundary_check");
        let mut walls = IndexSet::new();
        for face in as_list(get(check, "wall_face_ids")) {
            let name = py_str(face);
            if !name.is_empty() {
                walls.insert(if name.starts_with('F') { name } else { format!("F{name}") });
            }
        }
        if !walls.is_empty() {
            out.insert(py_str(get(entry, "id")), walls);
        }
    }
    out
}

// py: backend/app/services/machining_route_plan.py::made_faces @ 131f548ba5b3
/// The faces that a milling step makes: its face names, the walls of its pockets and slots, and the faces that the
/// face check gives to it (``face_steps``). Python default: `named=None`.
pub fn made_faces(operation: &Op, regions: &IndexMap<String, IndexSet<String>>, named: Option<&Dict>) -> IndexSet<String> {
    let mut out: IndexSet<String> = IndexSet::new();
    if let Some(named) = named {
        for (face, step) in named {
            if step.as_str() == Some(operation.id.as_str()) {
                out.insert(face.clone());
            }
        }
    }
    let mut own: IndexSet<String> = IndexSet::new();
    for name in &operation.feature_ids {
        match _face_name(name) {
            Some(face) => {
                own.insert(face);
            }
            None => {
                if let Some(walls) = regions.get(name) {
                    own.extend(walls.iter().cloned());
                }
            }
        }
    }
    if EDM_PRUNABLE_STEPS.contains(&operation.operation_type.as_str()) {
        // The source faces of a cavity, slot or groove step (#2242); the face in a feature name only when the step
        // has no walls and no face names.
        let source = get(&operation.params, "source_face_ids");
        if truthy(source) || own.is_empty() {
            own.extend(_edm_op_faces(operation));
        }
    }
    if operation.operation_type == "surface_finish" && own.is_empty() {
        for face in as_list(get(&operation.params, "faces")) {
            if let Some(id) = get_str(face, "id").and_then(_face_name) {
                own.insert(id);
            }
        }
    }
    out.extend(own);
    out
}

// py: backend/app/services/machining_route_plan.py::edm_face_leaks @ 0b90513ff7bc
/// The milling steps (ready or unavailable) that still list a face that an EDM step makes: none after the hand-over.
pub fn edm_face_leaks(plan: &Plan) -> Vec<Value> {
    let coverage = &plan.coverage;
    let mut methods: IndexMap<String, String> = IndexMap::new();
    if let Some(map) = as_dict(get(coverage, "edm_face_methods")) {
        for (face, method) in map {
            methods.insert(face.clone(), py_str(method));
        }
    }
    let extra: Vec<String> = as_list(get(coverage, "edm_faces"))
        .iter()
        .map(py_str)
        .filter(|face| !methods.contains_key(face))
        .collect();
    for face in extra {
        methods.insert(face, "wire_edm".into());
    }
    if methods.is_empty() {
        return vec![];
    }
    let mut out = Vec::new();
    for operation in &plan.operations {
        if _turning_step(operation) || !["ready", "unavailable"].contains(&operation.status.as_str()) {
            continue;
        }
        let handed = _handed_faces(operation, &methods);
        let mut found: Vec<String> = operation
            .feature_ids
            .iter()
            .filter_map(|name| _face_name(name))
            .filter(|name| handed.contains(name))
            .collect::<IndexSet<String>>()
            .into_iter()
            .collect();
        if found.is_empty() {
            continue;
        }
        found.sort();
        out.push(json!({"operation_id": operation.id, "faces": found}));
    }
    out
}

// py: backend/app/services/machining_route_plan.py::_without_faces @ 4e1ec8fdd775
/// The step without the EDM faces in its face list (and its level and face records).
pub fn _without_faces(operation: &Op, faces: &IndexSet<String>) -> ScResult<Op> {
    let mut params = as_dict(&operation.params).cloned().unwrap_or_default();
    if let Some(Value::Array(items)) = params.get("faces") {
        let left: Vec<Value> = items
            .iter()
            .filter(|face| !(is_dict(face) && faces.contains(&py_str(get(face, "id")))))
            .cloned()
            .collect();
        params.insert("faces".into(), Value::Array(left));
    }
    if operation.operation_type == "level_rough" {
        if let Some(Value::Array(items)) = params.get("levels") {
            let levels: Vec<Value> = items
                .iter()
                .filter(|level| !(is_dict(level) && faces.contains(&py_str(get(level, "id")))))
                .cloned()
                .collect();
            params.insert("levels".into(), Value::Array(levels.clone()));
            params.insert("level_count".into(), json!(levels.len()));
            let mut depths = Vec::new();
            for level in &levels {
                if is_dict(level) && is_number(get(level, "depth")) {
                    depths.push(py_float(get(level, "depth"))?);
                }
            }
            if let Some(depth) = max_of(depths) {
                params.insert("depth".into(), json!(py_round(depth, 4)));
                params.insert("max_depth".into(), json!(py_round(depth + LEVEL_DEPTH_MARGIN_MM, 4)));
            }
            // The box of the levels that stay (#2242).
            let corners: Vec<&Value> = levels
                .iter()
                .filter(|level| is_dict(level))
                .flat_map(|level| as_list(get(level, "corners")).iter())
                .collect();
            if !corners.is_empty() {
                let (us, vs) = corner_points(&corners)?;
                let (u_lo, u_hi) = (min_of(us.iter().copied()).unwrap_or(0.0), max_of(us.iter().copied()).unwrap_or(0.0));
                let (v_lo, v_hi) = (min_of(vs.iter().copied()).unwrap_or(0.0), max_of(vs.iter().copied()).unwrap_or(0.0));
                params.insert("cx".into(), json!((u_lo + u_hi) / 2.0));
                params.insert("cy".into(), json!((v_lo + v_hi) / 2.0));
                params.insert("length".into(), json!(py_max2(u_hi - u_lo, 0.1)));
                params.insert("width".into(), json!(py_max2(v_hi - v_lo, 0.1)));
            }
        }
    }
    let left: Vec<String> = operation
        .feature_ids
        .iter()
        .filter(|name| !faces.contains(&_face_name(name).unwrap_or_default()))
        .cloned()
        .collect();
    let mut out = operation.clone();
    out.feature_ids = left;
    out.params = Value::Object(params);
    Ok(out)
}

// py: backend/app/services/machining_route_plan.py::edm_handover_plan @ 333731b5d778
/// The plan without the work that an EDM step of the route makes (d2o#2192, ``edm_handover``). One rule for every
/// milling step type and every route candidate; it runs after the last planner stage that adds steps.
/// A setup with no step left is not planned (nor priced); the setups are ranked again. At the end no ready or
/// unavailable milling step lists an EDM face (``edm_face_leaks``).
pub fn edm_handover_plan(body: &Value, node_id: Option<&str>, cfg: &Value, plan: Plan) -> ScResult<Plan> {
    if plan.status != "ready" {
        return Ok(plan);
    }
    let empty = json!({});
    let geometry = or(get(body, "geometry_data"), &empty);
    let mat_family = get_str(cfg, "material_family")
        .or_else(|| get_str(body, "material_family"))
        .or_else(|| get_str(get(body, "material"), "family"));
    let mat_grade = get_str(cfg, "material_grade")
        .or_else(|| get_str(body, "material_grade"))
        .or_else(|| get_str(get(body, "material"), "grade"))
        .or_else(|| get_str(body, "material"));
    let has_material = mat_family.is_some_and(|s| !s.trim().is_empty())
        || mat_grade.is_some_and(|s| !s.trim().is_empty());
    let conductive = crate::milling_surface_finish::is_sinker_edm_conductive(mat_family, mat_grade);
    if has_material && !conductive {
        // Non-conductive materials (FR-4, PTFE, POM, Nylon, etc.) can NEVER be routed to Wire or Sinker EDM.
        return Ok(plan);
    }
    let sinker_disabled = get(cfg, "sinker_edm_available") == &Value::Bool(false)
        || (is_list(get(cfg, "_available_edm_methods"))
            && !as_list(get(cfg, "_available_edm_methods"))
                .iter()
                .any(|m| m.as_str() == Some("sinker_edm")));
    let mut features = crate::hooks::route_edm_features(geometry, Some(node_key(node_id)), Some(cfg))?;
    if sinker_disabled {
        features.retain(|f| get_str(f, "method") != Some("sinker_edm"));
    }
    let has_classifier_sinker = features.iter().any(|f| get_str(f, "method") == Some("sinker_edm"));
    let mut cached_part: Option<(Value, IndexMap<String, IndexSet<String>>, Dict)> = None;
    if has_classifier_sinker {
        let part = crate::machining_source_analysis::machining_geometry_for_node(geometry, node_id, Some(true))?;
        let part = if truthy(&part) { part } else { json!({}) };
        let regions = _regions(&part);
        let named: Dict = if truthy(get(&part, "faces")) {
            match crate::face_steps::milling_face_steps(&part, &plan.to_dict()) {
                Ok(named) => named,
                Err(error) => {
                    eprintln!("EDM hand-over: the face steps of the plan failed: {error:?}");
                    Dict::new()
                }
            }
        } else {
            Dict::new()
        };
        let mut ready_milling_faces: IndexSet<String> = IndexSet::new();
        let mut unavailable_milling_faces: IndexSet<String> = IndexSet::new();
        for operation in &plan.operations {
            if _turning_step(operation) || operation.operation_type == "final_step_geometry" {
                continue;
            }
            let mut op_faces = made_faces(operation, &regions, Some(&named));
            for fid in &operation.feature_ids {
                for prefix in ["pocket-", "slot-", "step-", "recess-"] {
                    if let Some(rest) = fid.strip_prefix(prefix) {
                        if let Some(face) = _face_name(rest) {
                            op_faces.insert(face);
                        }
                    }
                }
            }
            let is_ready_mill = operation.status == "ready"
                && (operation.operation_type != "surface_finish"
                    || truthy(get(&operation.params, "tool")));
            if is_ready_mill {
                ready_milling_faces.extend(op_faces);
            } else {
                unavailable_milling_faces.extend(op_faces);
            }
        }
        // Do NOT hand off a classifier `sinker_edm` feature when all of its `face_ids` are already
        // covered by ready CNC milling operations (d2o#2318, e.g. PT-013009 op17_structured_slot_01
        // already milling F9/F10/F11). Keep corner/gap finishing (`corner_radius_below_tool`,
        // `narrow_gap`) eligible because roughing pocket ops leave sharp corners/narrow gaps for EDM.
        features.retain(|feat| {
            if get_str(feat, "method") != Some("sinker_edm") {
                return true;
            }
            let rule = get_str(get(feat, "binding_limit"), "rule").unwrap_or("");
            if matches!(rule, "corner_radius_below_tool" | "narrow_gap") {
                return true;
            }
            let fids: Vec<i64> = as_list(get(feat, "face_ids"))
                .iter()
                .filter_map(|face| face.as_i64().filter(|&n| n >= 0))
                .collect();
            if fids.is_empty() {
                return true;
            }
            let all_covered_by_ready_milling = fids.iter().all(|fid| {
                let name = format!("F{}", fid + 1);
                ready_milling_faces.contains(&name) && !unavailable_milling_faces.contains(&name)
            });
            !all_covered_by_ready_milling
        });
        cached_part = Some((part, regions, named));
    }
    let mut methods = crate::hooks::edm_face_methods(&features);
    let mut sinker_handoff_features: Vec<Value> = Vec::new();
    let mut sinker_burn_volume_mm3: f64 = 0.0;
    let mut sinker_counted_faces: IndexSet<i64> = IndexSet::new();
    for feat in &features {
        if get_str(feat, "method") != Some("sinker_edm") {
            continue;
        }
        let mut fids: Vec<i64> = Vec::new();
        for face in as_list(get(feat, "face_ids")) {
            if let Some(fid) = face.as_i64().filter(|&n| n >= 0) {
                fids.push(fid);
            }
        }
        let new_count = fids.iter().filter(|fid| !sinker_counted_faces.contains(*fid)).count();
        let vol = get(feat, "burn_volume_mm3").as_f64().filter(|v| v.is_finite() && *v > 0.0).unwrap_or(0.0);
        if vol > 0.0 {
            if fids.is_empty() {
                sinker_burn_volume_mm3 += vol;
            } else if new_count > 0 {
                sinker_burn_volume_mm3 += vol * (new_count as f64 / fids.len() as f64);
                for fid in &fids {
                    sinker_counted_faces.insert(*fid);
                }
            }
        }
        sinker_handoff_features.push(feat.clone());
    }
    if conductive && !sinker_disabled {
        let op_dicts: Vec<Value> = plan.operations.iter().map(Op::to_dict).collect();
        let fallback_features = crate::milling_surface_finish::sinker_edm_handoff_features_from_ops(
            &op_dicts,
            mat_family,
            mat_grade,
        );
        for feat in fallback_features {
            let mut fids: Vec<i64> = Vec::new();
            let mut added_any = false;
            for face in as_list(get(&feat, "face_ids")) {
                if let Some(fid) = face.as_i64().filter(|&n| n >= 0) {
                    fids.push(fid);
                    let name = format!("F{}", fid + 1);
                    if !methods.contains_key(&name) {
                        methods.insert(name, "sinker_edm".to_string());
                        added_any = true;
                    }
                }
            }
            if added_any {
                let new_count = fids.iter().filter(|fid| !sinker_counted_faces.contains(*fid)).count();
                let vol = get(&feat, "burn_volume_mm3").as_f64().filter(|v| v.is_finite() && *v > 0.0).unwrap_or(0.0);
                if vol > 0.0 && !fids.is_empty() && new_count > 0 {
                    sinker_burn_volume_mm3 += vol * (new_count as f64 / fids.len() as f64);
                    for fid in &fids {
                        sinker_counted_faces.insert(*fid);
                    }
                }
                sinker_handoff_features.push(feat.clone());
                features.push(feat);
            }
        }
    }
    if methods.is_empty() {
        return Ok(plan);
    }
    let (part, regions, cached_named) = match cached_part {
        Some((part, regions, named)) => (part, regions, Some(named)),
        None => {
            let part = crate::machining_source_analysis::machining_geometry_for_node(geometry, node_id, Some(true))?;
            let part = if truthy(&part) { part } else { json!({}) };
            let regions = _regions(&part);
            (part, regions, None)
        }
    };
    // A region with a face of a through wire feature: the wire cuts the whole region, also the faces that the feature
    // does not list (PT-004592: "Mill 120 flats"; PT-002409: the keyway pocket).
    for operation in &plan.operations {
        if _turning_step(operation) || truthy(get(&operation.params, "gap_step")) {
            continue;
        }
        let region: IndexSet<String> = if operation.operation_type == "turned_profile" {
            operation.feature_ids.iter().filter_map(|name| _face_name(name)).collect()
        } else {
            let ids: Vec<&String> = operation.feature_ids.iter().filter(|name| regions.contains_key(*name)).collect();
            if ids.is_empty() || operation.feature_ids.iter().any(|name| _face_name(name).is_some()) {
                continue;
            }
            ids.iter().flat_map(|name| regions[*name].iter().cloned()).collect()
        };
        let region_faces: Vec<String> = region.iter().cloned().collect();
        if let Some(found) = crate::hooks::edm_handed_region(&region_faces, &features) {
            let method = get(&found, "method");
            let method = if truthy(method) { py_str(method) } else { "wire_edm".to_string() };
            let mut names: Vec<&String> = region.iter().collect();
            names.sort();
            for name in names {
                methods.entry(name.clone()).or_insert_with(|| method.clone());
            }
        }
    }
    let faces: IndexSet<String> = methods.keys().cloned().collect();
    // Only Wire EDM cuts a part's outside profile (gears / flat through profiles). Sinker EDM
    // burns internal cavities/fillets/undercuts and must NEVER delete `finish_envelope`!
    let wire_faces: IndexSet<String> = methods
        .iter()
        .filter(|(_, method)| method.as_str() == "wire_edm")
        .map(|(face, _)| face.clone())
        .collect();
    let outside = !wire_faces.is_empty()
        && crate::hooks::edm_is_outside_profile(&wire_faces.iter().cloned().collect(), &part);
    let is_ordered = get_str(&plan.coverage, "source") == Some("ordered_machining_route");
    // The step that makes each face, as the face check names it (the first step of the plan that names the face).
    let named: Dict = match cached_named {
        Some(named) => named,
        None if truthy(get(&part, "faces")) => {
            match crate::face_steps::milling_face_steps(&part, &plan.to_dict()) {
                Ok(named) => named,
                Err(error) => {
                    eprintln!("EDM hand-over: the face steps of the plan failed: {error:?}");
                    Dict::new()
                }
            }
        }
        None => Dict::new(),
    };
    let mut kept: Vec<Op> = Vec::new();
    let mut removed: Vec<String> = Vec::new();
    let mut stripped: Vec<(Op, IndexSet<String>)> = Vec::new();
    for operation in &plan.operations {
        if operation.operation_type.starts_with("turn_") || operation.operation_type == "final_step_geometry" {
            kept.push(operation.clone());
            continue;
        }
        if outside && operation.operation_type == "finish_envelope" {
            removed.push(operation.id.clone());
            continue;
        }
        if _turning_step(operation) {
            kept.push(operation.clone());
            continue;
        }
        let made = made_faces(operation, &regions, Some(&named));
        let handed = _handed_faces(operation, &methods);
        if !made.is_empty() && made.iter().all(|face| handed.contains(face)) {
            removed.push(operation.id.clone());
            continue;
        }
        let mut operation = operation.clone();
        if made.iter().any(|face| handed.contains(face)) {
            let own: IndexSet<String> = made.iter().filter(|face| !handed.contains(*face)).cloned().collect();
            stripped.push((operation.clone(), own));
            operation = _without_faces(&operation, &handed)?;
        }
        kept.push(operation);
    }
    let mut sorted_faces: Vec<String> = faces.iter().cloned().collect();
    sorted_faces.sort();
    let mut sorted_methods: Vec<(&String, &String)> = methods.iter().collect();
    sorted_methods.sort();
    let mut method_map = JsonMap::new();
    for (face, method) in sorted_methods {
        method_map.insert(face.clone(), json!(method));
    }
    let mut pairs = vec![
        ("edm_faces", json!(sorted_faces)),
        // The EDM method that makes each face: the face check names it as the maker (d2o#2192).
        ("edm_face_methods", Value::Object(method_map)),
        ("edm_features", Value::Array(features.iter().map(|f| json!(py_str(get(f, "feature_id")))).collect())),
    ];
    if outside {
        pairs.push(("edm_outside_profile", json!(true)));
    }
    if !sinker_handoff_features.is_empty() {
        pairs.push(("sinker_edm_handoff_features", Value::Array(sinker_handoff_features)));
    }
    if sinker_burn_volume_mm3 > 0.0 {
        pairs.push(("sinker_edm_burn_volume_mm3", json!(py_round(sinker_burn_volume_mm3, 3))));
    }
    let mut coverage = merged(&plan.coverage, pairs);
    if !stripped.is_empty() && !named.is_empty() {
        // A level roughing to an EDM floor also makes the other planes at the same level and the walls on its edges
        // (PT-000238). When the face check no longer makes such a face without the EDM records of the step, the step
        // keeps those records and leaves only the EDM faces out of its face list.
        let originals: IndexMap<String, Op> =
            stripped.iter().map(|(operation, _)| (operation.id.clone(), operation.clone())).collect();
        let whole: Vec<Op> =
            kept.iter().map(|operation| originals.get(&operation.id).cloned().unwrap_or_else(|| operation.clone())).collect();
        let made_of = |operations: &[Op]| -> ScResult<IndexSet<String>> {
            let mut changed = plan.clone();
            changed.operations = operations.to_vec();
            changed.coverage = coverage.clone();
            let result = crate::face_check::face_check(&part, &changed.to_dict(), None::<&[Value]>, None)?;
            let rows = item(&result, "rows")?;
            Ok(as_list(rows)
                .iter()
                .filter(|row| get_str(row, "status") == Some("made"))
                .map(|row| py_str(get(row, "id")))
                .collect())
        };
        let lost: IndexSet<String> = match (made_of(&whole), made_of(&kept)) {
            (Ok(before), Ok(after)) => before.into_iter().filter(|face| !after.contains(face)).collect(),
            (Err(error), _) | (_, Err(error)) => {
                eprintln!("EDM hand-over: the face check of the stripped steps failed: {error:?}");
                IndexSet::new()
            }
        };
        let back: IndexSet<String> = stripped
            .iter()
            .filter(|(_, own)| own.iter().any(|face| lost.contains(face)))
            .map(|(operation, _)| operation.id.clone())
            .collect();
        kept = kept
            .into_iter()
            .map(|operation| {
                if back.contains(&operation.id) {
                    let mut original = originals[&operation.id].clone();
                    original.feature_ids = original
                        .feature_ids
                        .iter()
                        .filter(|name| !faces.contains(&_face_name(name).unwrap_or_default()))
                        .cloned()
                        .collect();
                    original
                } else {
                    operation
                }
            })
            .collect();
    }
    // A step with nothing left to make (no face, no level) is not planned.
    let ids: IndexSet<String> = stripped.iter().map(|(operation, _)| operation.id.clone()).collect();
    let empty_ids: Vec<String> = kept
        .iter()
        .filter(|operation| {
            ids.contains(&operation.id) && operation.feature_ids.is_empty() && !truthy(get(&operation.params, "levels"))
        })
        .map(|operation| operation.id.clone())
        .collect();
    if !empty_ids.is_empty() {
        removed.extend(empty_ids.iter().cloned());
        kept.retain(|operation| !empty_ids.contains(&operation.id));
    }
    // When a side setup was opened only for features that EDM now makes, a companion level_rough
    // on that setup may be completely redundant because earlier setups already finish its faces.
    if !removed.is_empty() && truthy(get(&part, "faces")) {
        let removed_set: IndexSet<&str> = removed.iter().map(String::as_str).collect();
        let mut touched_setups: IndexSet<String> = IndexSet::new();
        for op in &plan.operations {
            if removed_set.contains(op.id.as_str()) {
                if let Some(face) = get_str(&op.params, "face_selector") {
                    touched_setups.insert(face.to_string());
                }
            }
        }
        let mut redundant_levels: Vec<String> = Vec::new();
        for setup_face in &touched_setups {
            let setup_ops: Vec<&Op> = kept
                .iter()
                .filter(|op| {
                    !op.operation_type.starts_with("turn_")
                        && op.operation_type != "final_step_geometry"
                        && get_str(&op.params, "face_selector") == Some(setup_face.as_str())
                })
                .collect();
            if setup_ops.is_empty() || !setup_ops.iter().all(|op| op.operation_type == "level_rough") {
                continue;
            }
            let candidate_ids: IndexSet<String> = setup_ops.iter().map(|op| op.id.clone()).collect();
            let without: Vec<Op> = kept
                .iter()
                .filter(|op| !candidate_ids.contains(&op.id))
                .cloned()
                .collect();
            let made_of = |operations: &[Op]| -> ScResult<IndexSet<String>> {
                let mut changed = plan.clone();
                changed.operations = operations.to_vec();
                changed.coverage = coverage.clone();
                let result = crate::face_check::face_check(&part, &changed.to_dict(), None::<&[Value]>, None)?;
                let rows = item(&result, "rows")?;
                Ok(as_list(rows)
                    .iter()
                    .filter(|row| get_str(row, "status") == Some("made"))
                    .map(|row| py_str(get(row, "id")))
                    .collect())
            };
            if let (Ok(before), Ok(after)) = (made_of(&kept), made_of(&without)) {
                let owns_unmade_non_edm_face = setup_ops.iter().any(|op| {
                    made_faces(op, &regions, Some(&named))
                        .iter()
                        .any(|face| !faces.contains(face) && !after.contains(face))
                });
                if !owns_unmade_non_edm_face && before.iter().all(|face| after.contains(face)) {
                    redundant_levels.extend(candidate_ids);
                }
            }
        }
        if !redundant_levels.is_empty() {
            removed.extend(redundant_levels.iter().cloned());
            kept.retain(|op| !redundant_levels.contains(&op.id));
        }
    }
    if removed.is_empty() {
        let mut out = plan.clone();
        out.operations = kept;
        out.coverage = coverage;
        return Ok(_checked(out));
    }
    let milling = |operation: &&Op| {
        !operation.operation_type.starts_with("turn_") && operation.operation_type != "final_step_geometry"
    };
    let mut setup_plan = or(get(&coverage, "setup_plan"), &empty).clone();
    let setups_in: Vec<Value> = items_if_list(get(&setup_plan, "setups")).iter().filter(|s| is_dict(s)).cloned().collect();
    let used: Vec<Value> =
        kept.iter().filter(milling).map(|operation| get(&operation.params, "face_selector").clone()).collect();
    let mut ordered: Vec<(i64, Value)> = Vec::new();
    for setup in &setups_in {
        let rank = get(setup, "rank");
        ordered.push((if truthy(rank) { py_int_of(rank)? } else { 0 }, setup.clone()));
    }
    ordered.sort_by_key(|pair| pair.0);
    let mut setups: Vec<Value> = ordered
        .into_iter()
        .map(|(_, setup)| setup)
        .filter(|setup| used.iter().any(|face| py_eq(face, get(setup, "face"))))
        .collect();
    let mut ranks: Vec<(Value, i64)> = Vec::new();
    for (index, setup) in setups.iter_mut().enumerate() {
        let rank = (index + 1) as i64;
        set_key(setup, "rank", json!(rank));
        let face = get(setup, "face").clone();
        if !ranks.iter().any(|(known, _)| py_eq(known, &face)) {
            ranks.push((face, rank));
        }
    }
    let rank_of = |face: &Value| ranks.iter().find(|(known, _)| py_eq(known, face)).map(|(_, rank)| *rank);
    kept = kept
        .into_iter()
        .map(|operation| {
            let selector = get(&operation.params, "face_selector");
            let has_rank = as_dict(&operation.params).map_or(false, |map| map.contains_key("setup_rank"));
            match rank_of(selector) {
                Some(rank) if !setups_in.is_empty() && !operation.operation_type.starts_with("turn_") && has_rank => {
                    let mut changed = operation.clone();
                    changed.params = merged(&operation.params, vec![("setup_rank", json!(rank))]);
                    changed
                }
                _ => operation,
            }
        })
        .collect();
    let milling_kept: Vec<Op> = kept.iter().filter(milling).cloned().collect();
    if !setups_in.is_empty() {
        set_key(&mut setup_plan, "setups", Value::Array(setups.clone()));
        if as_dict(&setup_plan).map_or(false, |map| map.contains_key("order")) {
            let order: Vec<Value> = setups.iter().map(|setup| get(setup, "face").clone()).collect();
            set_key(&mut setup_plan, "order", Value::Array(order));
        }
        set_key(&mut coverage, "setup_plan", setup_plan.clone());
    }
    set_key(&mut coverage, "edm_removed_operations", json!(removed));
    if let Some(Value::Array(contexts)) = coverage.get_mut("process_instances") {
        let has_turning = contexts.iter().any(|ctx| is_dict(ctx) && get_str(ctx, "process") == Some("cnc_turning"));
        for ctx in contexts.iter_mut() {
            if !is_dict(ctx) || get_str(ctx, "process") != Some("cnc_milling") {
                continue;
            }
            let left: Vec<Value> = as_list(get(ctx, "operation_ids"))
                .iter()
                .filter(|oid| !oid.as_str().map_or(false, |oid| removed.iter().any(|name| name == oid)))
                .cloned()
                .collect();
            let none_left = left.is_empty();
            set_key(ctx, "operation_ids", Value::Array(left));
            if has_turning && none_left && !truthy(get(ctx, "reasons")) {
                set_key(ctx, LATHE_MAKES_EVERY_FACE_KEY, json!(true));
            }
        }
    }
    if !setups_in.is_empty() && !setups.is_empty() {
        // The reach and the cut regions of each setup without the removed steps (the machine travel and placement
        // checks of the price read them, #1152, #1162). On turned routes, use the turned milling stock (#2242).
        let mut diameters = Vec::new();
        for setup in &setups_in {
            for region in items_if_list(get(setup, "cut_regions")) {
                if is_dict(region) && is_number(get(region, "tool_diameter_mm")) {
                    diameters.push(float_at(region, "tool_diameter_mm")?);
                }
            }
        }
        let diameter = max_of(diameters);
        let reaches_stock = if truthy(get(&coverage, "milling_stock")) {
            get(&coverage, "milling_stock").clone()
        } else if truthy(&plan.stock) {
            plan.stock.clone()
        } else {
            json!({})
        };
        // The setups of the Python list are the dicts in `coverage["setup_plan"]["setups"]`: the reaches go there.
        let mut placed = as_list(get(get(&coverage, "setup_plan"), "setups")).to_vec();
        match crate::machine_reach::setup_reaches(&mut placed, &milling_kept, &reaches_stock, false, diameter) {
            Ok(()) => {}
            Err(error) => eprintln!("Setup reaches after the EDM hand-over failed: {error:?}"),
        }
        if let Some(setup_plan) = coverage.get_mut("setup_plan") {
            set_key(setup_plan, "setups", Value::Array(placed));
        }
    }
    let mut message = plan.message.clone();
    if outside && !is_ordered {
        message = "Milling of the stock block: the wire EDM step cuts the outside profile.".into();
    }
    // Remove stale limitations that came from operations handed off to EDM (e.g. ball end mill
    // reach notes from an op81_surface_finish that Sinker EDM now burns).
    let removed_notes: IndexSet<String> = plan
        .operations
        .iter()
        .filter(|op| removed.iter().any(|id| id == &op.id))
        .filter_map(|op| op.coverage_note.as_str().map(str::to_string))
        .collect();
    let mut out = plan;
    if !removed_notes.is_empty() {
        out.limitations
            .retain(|item| !item.as_str().is_some_and(|s| removed_notes.contains(s)));
    }
    out.operations = kept;
    out.coverage = coverage;
    out.message = message;
    Ok(_checked(out))
}

// py: backend/app/services/machining_route_plan.py::_checked @ 5353d0d373df
/// The check at the end of the hand-over: a milling step that still lists an EDM face is a fault of the rule. The
/// plan records it (``coverage.edm_face_leaks``) and the log names it.
pub fn _checked(mut plan: Plan) -> Plan {
    let leaks = edm_face_leaks(&plan);
    if !leaks.is_empty() {
        eprintln!("EDM hand-over: milling steps list EDM faces: {}", py_repr(&Value::Array(leaks.clone())));
        set_key(&mut plan.coverage, "edm_face_leaks", Value::Array(leaks));
    }
    plan
}

// py: backend/app/services/machining_route_plan.py::laser_blank_plan @ c142347b76cf
/// The milling plan of a part milled after the laser (d2o#1600): only what the laser does not cut, from the laser
/// blank; any other plan as it is.
pub fn laser_blank_plan(body: &Value, node_id: Option<&str>, cfg: &Value, plan: Plan) -> ScResult<Plan> {
    let empty = json!({});
    let geometry = or(get(body, "geometry_data"), &empty);
    let block = match crate::hooks::part_through_profile(geometry, node_key(node_id), Some(cfg)) {
        Some(block) => block,
        None => return Ok(plan),
    };
    let part = crate::machining_source_analysis::machining_geometry_for_node(geometry, node_id, Some(true))?;
    crate::hooks::residual_plan(plan, &block, &part)
}

/// Skip profile/cleanup/facing operations whose target faces are all marked `as_supplied`,
/// prune setups that become empty, and record `coverage.as_supplied_faces`.
pub fn apply_as_supplied_intents(body: &Value, node_id: Option<&str>, cfg: &Value, mut plan: Plan) -> ScResult<Plan> {
    let intents = crate::feature_intents::parse_feature_intents(cfg);
    if !intents.has_as_supplied() || plan.status != "ready" {
        return Ok(plan);
    }
    let empty = json!({});
    let geometry = or(get(body, "geometry_data"), &empty);
    let part = crate::machining_source_analysis::machining_geometry_for_node(geometry, node_id, Some(true))?;
    let source = if truthy(&part) { &part } else { geometry };
    let part_faces = as_list(get(source, "faces"));
    let bbox = if truthy(get(source, "bounding_box")) {
        get(source, "bounding_box")
    } else {
        get(body, "bounding_box")
    };
    let dims = crate::machining_plan::_bbox_dims(bbox).unwrap_or_else(|| json!({}));
    let envelope = crate::feature_intents::as_supplied_envelope(&intents, part_faces, &dims);

    let mut kept: Vec<Op> = Vec::with_capacity(plan.operations.len());
    for mut operation in plan.operations {
        if crate::feature_intents::is_operation_all_as_supplied(&operation, &intents, &envelope) {
            continue;
        }
        if operation.operation_type == "level_rough" {
            let levels = items_if_list(get(&operation.params, "levels"));
            if levels.iter().any(|lvl| {
                is_dict(lvl) && intents.as_supplied_face_names.contains(&py_str(get(lvl, "id")))
            }) {
                let remaining: Vec<Value> = levels
                    .iter()
                    .filter(|lvl| {
                        is_dict(lvl) && !intents.as_supplied_face_names.contains(&py_str(get(lvl, "id")))
                    })
                    .cloned()
                    .collect();
                if remaining.is_empty() {
                    continue;
                }
                operation.feature_ids = remaining
                    .iter()
                    .filter(|lvl| !get(lvl, "id").is_null())
                    .map(|lvl| py_str(get(lvl, "id")))
                    .collect();
                set_key(&mut operation.params, "level_count", json!(remaining.len()));
                set_key(&mut operation.params, "levels", Value::Array(remaining));
            }
        }
        kept.push(operation);
    }

    // Prune setups that no longer have any remaining operations and renumber setup ranks cleanly.
    let used_faces: IndexSet<String> = kept
        .iter()
        .filter_map(|op| get_str(&op.params, "face_selector").filter(|f| !f.is_empty()).map(str::to_string))
        .collect();
    let setup_plan = get(&plan.coverage, "setup_plan").clone();
    if is_dict(&setup_plan) {
        let setups_in = as_list(get(&setup_plan, "setups"));
        let mut new_setups: Vec<Value> = Vec::new();
        let mut new_order: Vec<Value> = Vec::new();
        let mut rank_by_face: IndexMap<String, i64> = IndexMap::new();
        for setup in setups_in {
            if !is_dict(setup) {
                continue;
            }
            let face = get_str(setup, "face").unwrap_or("").to_string();
            if !face.is_empty() && !used_faces.contains(&face) {
                continue;
            }
            let next_rank = (new_setups.len() as i64) + 1;
            let mut updated = setup.clone();
            set_key(&mut updated, "rank", json!(next_rank));
            if !face.is_empty() {
                rank_by_face.entry(face.clone()).or_insert(next_rank);
                new_order.push(json!(face));
            }
            new_setups.push(updated);
        }
        for op in kept.iter_mut() {
            if let Some(face) = get_str(&op.params, "face_selector") {
                if let Some(&rank) = rank_by_face.get(face) {
                    set_key(&mut op.params, "setup_rank", json!(rank));
                }
            }
        }
        let updated_setup_plan = merged(
            &setup_plan,
            vec![
                ("setups", Value::Array(new_setups)),
                ("order", Value::Array(new_order.clone())),
            ],
        );
        set_key(&mut plan.coverage, "setup_plan", updated_setup_plan);
        set_key(&mut plan.coverage, "setup_count", json!(new_order.len()));
    }

    set_key(&mut plan.coverage, "as_supplied_faces", json!(intents.sorted_as_supplied_names()));
    set_key(&mut plan.coverage, "operation_count", json!(kept.len()));
    plan.operations = kept;
    Ok(plan)
}

/// `str(axis_a or axis_b or "")`: the first axis value that is not empty.
fn axis_text(first: Option<&str>, second: &Value) -> String {
    match first.filter(|axis| !axis.is_empty()) {
        Some(axis) => axis.to_string(),
        None => text_or_empty(second),
    }
}

// py: backend/app/services/machining_route_plan.py::_ordered_route_plan @ b0cd6ebd8be5
/// The plan of a route with more than one machining process (turning, then milling): one stock chain.
/// Port note: `id(item)` (the purchase key of a tool with no catalogue id and no tool key) is a unique counter.
pub fn _ordered_route_plan(body: &Value, node_id: Option<&str>, cfg: &Value, instances: &[Value],
                           milling_cutters: Option<&OwnedCutters>, lathe_handoffs: Option<&[Value]>) -> ScResult<Plan> {
    use crate::turned_features::PROFILES;
    let machining_instances: Vec<&Value> =
        instances.iter().filter(|instance| str_in(get(instance, "process"), MACHINING_PROCESSES)).collect();
    let mut processes: Vec<String> = Vec::new();
    for instance in &machining_instances {
        let process = py_str(get(instance, "process"));
        if !processes.contains(&process) {
            processes.push(process);
        }
    }
    let first_process = match machining_instances.first() {
        Some(instance) => py_str(item(instance, "process")?),
        None => return Err(ScError::IndexError("list index out of range".into())),
    };
    let empty = json!({});
    let mut plans: IndexMap<String, Plan> = IndexMap::new();
    let mut axis_centre: Option<Value> = None;
    let mut keyway_faces: IndexSet<String> = IndexSet::new();
    let mut milled_analysis: Value = json!({});
    let mut turned_axis: Option<String> = None;
    for process in &processes {
        let mut geometry: Option<Value> = None;
        if process == "cnc_milling" && first_process == "cnc_turning" && plans.contains_key("cnc_turning") {
            // Milling after turning plans only what the lathe does not make: no hole, thread or groove on the
            // turning axis (#1350). The axis is the one of the turned cylinders, not the centre of the part box.
            let prefer = lower(&text_or_empty(get(&plans["cnc_turning"].coverage, "turn_axis")));
            let prefer = if prefer.is_empty() { None } else { Some(prefer) };
            let (without, found, removed) = crate::turned_features::geometry_without_turned(
                or(get(body, "geometry_data"), &empty),
                node_id,
                prefer.as_deref(),
            )?;
            let milled_record = crate::machining_source_analysis::current_part_analysis(&without, node_id, None, None)?;
            let milled_frame = crate::machining_frame::current_frame(milled_record.as_deref().unwrap_or(&Value::Null))?;
            let mut changed = merged(&without, vec![(AFTER_TURNING_KEY, json!(true))]);
            if let Some((axis, centre)) = &found {
                // The faces of revolution about this axis are turned, also a torus or a sphere that the record names
                // "freeform" (d2o#1707, milling_surface_finish.of_revolution).
                let mut turned_value = JsonMap::new();
                turned_value.insert("axis".into(), json!(axis));
                turned_value.insert("centre".into(), Value::Object(as_dict(centre).cloned().unwrap_or_default()));
                if milled_frame.as_ref().map_or(false, truthy) {
                    turned_value.insert("in_frame".into(), json!(true));
                }
                changed = merged(&changed, vec![(TURNED_AXIS_KEY, Value::Object(turned_value))]);
            }
            geometry = Some(changed);
            axis_centre = found.as_ref().map(|(_, centre)| centre.clone());
            turned_axis = found.as_ref().map(|(axis, _)| axis.clone());
            keyway_faces = removed
                .iter()
                .filter(|name| name.starts_with("faces:"))
                .map(|name| name.splitn(2, ':').nth(1).unwrap_or("").to_string())
                .collect();
            let source = match (&milled_frame, &milled_record) {
                (Some(frame), _) if truthy(frame) => frame.clone(),
                (_, Some(record)) if truthy(record) => record.clone().into_owned(),
                _ => json!({}),
            };
            let analysis = get(&source, "analysis");
            milled_analysis = if truthy(analysis) { analysis.clone() } else { json!({}) };
        }
        let process_body = _ProcessBody::__init__(body, process, node_id, geometry.as_ref())?;
        let plan = MachiningGeometryPlanBuilder.build(&process_body.body, node_id, milling_cutters, &storage_root())?;
        plans.insert(process.clone(), plan);
    }
    let first = plans[&first_process].clone();
    if first.status != "ready" {
        return Ok(first);
    }

    let mut pool: IndexMap<String, Vec<Op>> = IndexMap::new();
    let mut limitations: Vec<Value> = Vec::new();
    for plan in plans.values() {
        for reason in &plan.limitations {
            if !limitations.iter().any(|known| py_eq(known, reason)) {
                limitations.push(reason.clone());
            }
        }
    }
    let turned: Option<&Plan> = if first_process == "cnc_turning" { plans.get("cnc_turning") } else { None };
    for (process, plan) in &plans {
        let expected_route = format!("{process}_route_summary");
        // Preparation of a fresh rectangular billet is not a second process on already turned material. Milling after
        // turning: the outline of the block plan is no step, and a step on the turning axis is the lathe's.
        let mut items: Vec<Op> = plan
            .operations
            .iter()
            .filter(|operation| {
                operation.route_step_id == expected_route
                    && operation.operation_type != "final_step_geometry"
                    && !(process == "cnc_milling"
                        && first_process != *process
                        && (operation.operation_type == "finish_envelope"
                            || operation.operation_type == "face_mill"
                                && !truthy(get(&operation.params, "prepares_surface_datum"))
                            || turned.map_or(false, |turned| on_turning_axis(operation, turned, axis_centre.as_ref()))))
            })
            .cloned()
            .collect();
        if process == "cnc_milling" {
            if let Some(turned) = turned {
                let profiles = as_list(get(&milled_analysis, PROFILES)).to_vec();
                let profile_faces: IndexSet<String> = profiles
                    .iter()
                    .flat_map(|profile| as_list(get(profile, "faces")).iter())
                    .filter_map(|face| face.as_str().map(str::to_string))
                    .collect();
                let mut excluded = keyway_faces.clone();
                excluded.extend(profile_faces.iter().cloned());
                let mut left = Vec::new();
                for entry in &items {
                    if let Some(operation) = without_turned_levels(entry, turned, axis_centre.as_ref(), &excluded,
                                                                   turned_axis.as_deref(), Some(&milled_analysis))? {
                        left.push(operation);
                    }
                }
                items = left;
                let pockets: Vec<Op> =
                    items.iter().filter(|op| POCKET_OPERATIONS.contains(&op.operation_type.as_str())).cloned().collect();
                let pocket_refs: Vec<&Op> = pockets.iter().collect();
                items.retain(|operation| !inside_pocket(operation, &pocket_refs));
                // The setup of each face is the one of the setup plan of the turned part (d2o#2126).
                let mut ranks: IndexMap<String, i64> = IndexMap::new();
                for operation in &items {
                    let rank = get(&operation.params, "setup_rank");
                    if is_int(rank) {
                        if let Some(rank) = rank.as_i64() {
                            ranks.insert(py_str(get(&operation.params, "face_selector")), rank);
                        }
                    }
                }
                for (face, rank) in _setup_ranks(Some(plan)) {
                    ranks.insert(face, rank);
                }
                if !profiles.is_empty() {
                    // A turned profile cuts its walls and its end planes: no level roughing of the same faces (#1356).
                    // A surface step of a face of the profile (the chamfer of an offset disc) is the same cut.
                    items.retain(|operation| {
                        let ids = &operation.feature_ids;
                        !(operation.operation_type == "level_rough"
                            && !ids.is_empty()
                            && ids.iter().all(|name| profile_faces.contains(name)))
                            && !(SURFACE_OPERATIONS.contains(&operation.operation_type.as_str())
                                && !ids.is_empty()
                                && ids.iter().all(|name| {
                                    profile_faces.contains(name.rsplit('-').next().unwrap_or(name.as_str()))
                                }))
                    });
                    items.extend(turned_profile_operations(&profiles, &milled_analysis, &mut ranks)?);
                    items.sort_by_key(|operation| operation.sequence);
                }
                if let (Some(handoffs), Some(axis)) =
                    (lathe_handoffs.filter(|h| !h.is_empty()), turned_axis.as_deref().filter(|a| !a.is_empty()))
                {
                    // The cutters for the part's material, as the plan's own hole methods take them.
                    let material = get(&plans[process].stock, "material");
                    let cutters = match milling_cutters {
                        Some(cutters) => crate::milling_hole_methods::cutters_for_material(Some(cutters), material.as_str()),
                        None => None,
                    };
                    let centre = axis_centre.clone().unwrap_or_else(|| json!({}));
                    items.extend(axial_handoff_operations(handoffs, &milled_analysis, axis, &centre, cutters.as_ref(),
                                                          &mut ranks)?);
                    items.sort_by_key(|operation| operation.sequence);
                }
            }
        }
        pool.insert(process.clone(), items);
    }

    let counts: IndexMap<String, usize> = processes
        .iter()
        .map(|process| {
            (process.clone(), machining_instances.iter().filter(|i| get_str(i, "process") == Some(process.as_str())).count())
        })
        .collect();
    let items = _route_items(cfg)?;
    let mut operations: Vec<Op> = Vec::new();
    let mut claimed: IndexSet<(String, String)> = IndexSet::new();
    let mut contexts: Vec<Value> = Vec::new();
    let mut sequence: i64 = 0;
    for (index, instance) in instances.iter().enumerate() {
        let process = py_str(item(instance, "process")?);
        let route_item = if index < items.len() { items[index].clone() } else { json!({}) };
        let setup_value = |route_item: &Value| match as_dict(route_item).and_then(|map| map.get("setup_context")) {
            Some(value) => value.clone(),
            None => json!({}),
        };
        if !MACHINING_PROCESSES.contains(&process.as_str()) {
            // Non-machining steps (e.g. wire EDM, grinding) keep their route occurrence context for manifest binding
            // without emitting unavailable machining operations into the milling plan (#2218).
            let mut setup_context = setup_value(&route_item);
            if !is_dict(&setup_context) {
                setup_context = json!({});
            }
            contexts.push(merged(instance, vec![
                ("operation_ids", json!([])),
                ("setup_context", setup_context),
                ("available_operations", json!([])),
                ("plan_version", Value::Null),
                ("source_plan_signature", Value::Null),
                ("reasons", json!([])),
                ("verification_status", json!("not_verified")),
            ]));
            continue;
        }
        let candidates = &pool[&process];
        let allocation = get(&route_item, "operation_ids");
        let mut reasons: Vec<String> = Vec::new();
        let mut selected: Vec<Op> = Vec::new();
        if !allocation.is_null() {
            let known: IndexMap<&str, &Op> = candidates.iter().map(|op| (op.id.as_str(), op)).collect();
            let list = as_list(allocation);
            let unique: IndexSet<String> = list.iter().map(py_repr).collect();
            if !is_list(allocation) || list.is_empty() || list.iter().any(|value| !value.is_string()) || list.len() != unique.len() {
                reasons.push("This process occurrence needs a non-empty list of unique operation identities.".into());
            } else {
                for value in list {
                    let operation_id = value.as_str().unwrap_or("");
                    match known.get(operation_id) {
                        None => reasons.push(format!("Operation {operation_id} does not belong to this process plan.")),
                        Some(_) if claimed.contains(&(process.clone(), operation_id.to_string())) => reasons.push(format!(
                            "Operation {operation_id} is already assigned to a preceding process occurrence."
                        )),
                        Some(operation) => selected.push((*operation).clone()),
                    }
                }
            }
        } else if counts.get(&process) == Some(&1) {
            selected = candidates.clone();
        } else if process == "cnc_turning" && counts.get(&process) == Some(&2) {
            // The generated planner explicitly separates rough and finish work. Allocate those stages once.
            // `instance["occurrence"]` is read only for a candidate, as in the Python comprehension.
            let first_occurrence =
                if candidates.is_empty() { false } else { py_eq(item(instance, "occurrence")?, &json!(1)) };
            selected = candidates
                .iter()
                .filter(|operation| {
                    (operation.operation_type == "turn_rough_profile" || operation.id == "op05_turn_front_face")
                        == first_occurrence
                })
                .cloned()
                .collect();
            limitations.push(json!(
                "The repeated Turning allocation uses the generated rough/finish plan. The setup and operation order need verification."
            ));
        } else {
            reasons.push("Repeated process occurrences need separate operation assignments from D2O.".into());
        }
        for operation in &selected {
            if claimed.contains(&(process.clone(), operation.id.clone())) {
                reasons.push(format!("Operation {} is already assigned to a preceding process occurrence.", operation.id));
            }
        }
        // Milling after turning with nothing left to mill: the lathe makes every feature. No step and no blocker
        // (#1350); the route keeps the occurrence, with no step (d2o#2126).
        let lathe_makes_all = selected.is_empty()
            && reasons.is_empty()
            && process == "cnc_milling"
            && turned.is_some()
            && allocation.is_null();
        if selected.is_empty() && reasons.is_empty() && !lathe_makes_all {
            reasons.push("This process occurrence has no generated material-removal operations.".into());
        }
        let process_plan = &plans[&process];
        if process_plan.status != "ready" && !lathe_makes_all {
            reasons.push(process_plan.message.clone());
        }
        let mut setup_context = setup_value(&route_item);
        if !lathe_makes_all {
            reasons.extend(crate::hooks::validate_setup_context(&setup_context));
        }
        if !is_dict(&setup_context) {
            setup_context = json!({});
        }
        let available: Vec<Value> = candidates
            .iter()
            .map(|operation| {
                json!({"id": operation.id, "label": operation.label, "operation_type": operation.operation_type,
                       "feature_ids": operation.feature_ids})
            })
            .collect();
        let mut pairs = vec![
            ("operation_ids", json!([])),
            ("setup_context", setup_context),
            ("available_operations", Value::Array(available)),
            ("plan_version", json!(process_plan.version)),
            ("source_plan_signature", json!(process_plan.signature())),
            ("reasons", json!(reasons)),
            ("verification_status", json!("not_verified")),
        ];
        if lathe_makes_all {
            pairs.push((LATHE_MAKES_EVERY_FACE_KEY, json!(true)));
        }
        let mut context = merged(instance, pairs);
        let instance_id = py_str(item(instance, "id")?);
        let step_id = py_str(item(instance, "step_id")?);
        if !reasons.is_empty() {
            sequence += 1;
            let text = reasons.join(" ");
            let mut operation = Op::new(
                format!("{instance_id}:missing-plan"),
                sequence,
                "unavailable_process_plan",
                "Complete the process operation plan",
                text.clone(),
                json!({}),
            );
            operation.route_step_id = step_id.clone();
            operation.status = "unavailable".into();
            operation.coverage_note = json!(text);
            operation.preview_mode = "unavailable".into();
            operations.push(operation);
        } else {
            let mut assigned_ids = Vec::new();
            for operation in &selected {
                sequence += 1;
                let assigned_id = format!("{instance_id}__{}", operation.id);
                claimed.insert((process.clone(), operation.id.clone()));
                let mut assigned = operation.clone();
                assigned.id = assigned_id.clone();
                assigned.sequence = sequence;
                assigned.route_step_id = step_id.clone();
                assigned.sub_operations = operation
                    .sub_operations
                    .iter()
                    .enumerate()
                    .map(|(child_index, child)| {
                        merged(child, vec![("id", json!(format!("{assigned_id}__sub_{}", child_index + 1)))])
                    })
                    .collect();
                operations.push(assigned);
                assigned_ids.push(json!(assigned_id));
            }
            set_key(&mut context, "operation_ids", Value::Array(assigned_ids));
        }
        contexts.push(context);
    }

    let mut unassigned: Vec<&Op> = Vec::new();
    for (process, candidates) in &pool {
        for operation in candidates {
            if !claimed.contains(&(process.clone(), operation.id.clone())) {
                unassigned.push(operation);
            }
        }
    }
    if !unassigned.is_empty() {
        limitations.push(json!(
            "The route does not assign every generated operation. The process result needs further planning."
        ));
    }
    let mut stock = first.stock.clone();
    if let Some(turning) = plans.get("cnc_turning") {
        let axis = match as_dict(&turning.stock).and_then(|map| map.get("axis")) {
            Some(value) => value.clone(),
            None => json!("X"),
        };
        set_key(&mut stock, "axis", axis);
    }
    // The catalogue tools to buy of the milling plan and of the lathe handoff steps (#1694 route 6).
    let mut purchases: IndexMap<String, Value> = IndexMap::new();
    let milling_plan = plans.get("cnc_milling");
    let turn_axis = plans.get("cnc_turning").map(|plan| get(&plan.coverage, "turn_axis").clone()).unwrap_or(Value::Null);
    let route_axis = axis_text(turned_axis.as_deref(), &turn_axis);
    let milling_stock = match (turned, milling_plan) {
        (Some(_), Some(milling_plan)) => {
            let profiles = as_list(get(&milled_analysis, PROFILES));
            turned_stock(Some(milling_plan), Some(&route_axis), Some(profiles))?
        }
        _ => None,
    };
    let mut step_tools: Vec<Value> = Vec::new();
    for operation in &operations {
        for hole in items_if_list(get(&operation.params, "holes")) {
            if is_dict(hole) {
                step_tools.push(get(hole, "tool").clone());
                step_tools.push(get(hole, "floor_tool").clone());
            }
        }
    }
    for operation in &operations {
        if is_dict(get(&operation.params, "tool")) {
            step_tools.push(get(&operation.params, "tool").clone());
        }
    }
    let mut listed: Vec<Value> = match milling_plan {
        Some(plan) => as_list(get(&plan.coverage, "tools_to_procure")).to_vec(),
        None => vec![],
    };
    listed.extend(crate::milling_catalogue::selected_purchases(&step_tools));
    for (counter, entry) in listed.into_iter().enumerate() {
        if !is_dict(&entry) {
            continue;
        }
        let key_value = or(get(&entry, "catalogue_id"), get(&entry, "tool_key"));
        let key = if truthy(key_value) { py_str(key_value) } else { format!("\u{0}id:{counter}") };
        purchases.entry(key).or_insert(entry);
    }
    let mut turned_faces_set: IndexSet<String> = match milling_plan {
        Some(plan) => as_list(get(&plan.coverage, "turned_faces")).iter().map(py_str).collect(),
        None => IndexSet::new(),
    };
    if turned.is_some() && truthy(&milled_analysis) {
        turned_faces_set.extend(split_turned_axial_faces(Some(&milled_analysis), Some(&route_axis), axis_centre.as_ref())?);
    }
    let mut turned_faces: Vec<String> = turned_faces_set.into_iter().collect();
    turned_faces.sort();
    let mut coverage = JsonMap::new();
    coverage.insert("source".into(), json!("ordered_machining_route"));
    coverage.insert("tools_to_procure".into(), Value::Array(purchases.into_values().collect()));
    // The setups of the milling steps of this route: the release places each setup on the mill table.
    let setup_plan = _route_setup_plan(milling_plan, &operations, Some(&route_axis), milling_stock.as_ref())?;
    if let Some(setup_plan) = setup_plan.filter(|plan| truthy(plan)) {
        coverage.insert("setup_plan".into(), setup_plan);
    }
    // The milling stock of a part milled after turning (the turned part) and the part box in the frame of the milling
    // setups: the price, the placement and the datum plan of the milling setups read them (d2o#2126).
    if let (Some(milling_stock), Some(milling_plan)) = (milling_stock.as_ref().filter(|s| truthy(s)), milling_plan) {
        coverage.insert("milling_stock".into(), milling_stock.clone());
        let finished = &milling_plan.finished_envelope;
        coverage.insert(
            "milling_finished_envelope".into(),
            Value::Object(as_dict(finished).cloned().unwrap_or_default()),
        );
    }
    coverage.insert("input_signature".into(), json!(crate::hooks::process_input_signature(body, cfg, node_id)?));
    coverage.insert("process_instances".into(), Value::Array(contexts));
    coverage.insert(
        "unassigned_operation_ids".into(),
        Value::Array(unassigned.iter().map(|operation| json!(operation.id)).collect()),
    );
    if !turned_faces.is_empty() {
        coverage.insert("turned_faces".into(), json!(turned_faces));
    }
    if let Some(plan) = milling_plan {
        let mt_faces = as_list(get(&plan.coverage, "modeled_thread_faces"));
        if !mt_faces.is_empty() {
            coverage.insert("modeled_thread_faces".into(), Value::Array(mt_faces.to_vec()));
        }
    }
    coverage.insert("final_replay_can_match_step".into(), json!(false));
    coverage.insert("can_complete_final_shape".into(), json!(false));
    let node_value = match node_id {
        Some(node) => json!(node),
        None => Value::Null,
    };
    let mut plan = Plan::new(
        "ready",
        "Ordered machining process plan",
        py_str(get(body, "id")),
        node_value,
        stock,
        first.finished_envelope.clone(),
        operations,
    );
    let mut unique: Vec<Value> = Vec::new();
    for reason in limitations {
        if !unique.iter().any(|known| py_eq(known, &reason)) {
            unique.push(reason);
        }
    }
    plan.limitations = unique;
    plan.coverage = Value::Object(coverage);
    Ok(plan)
}

#[cfg(test)]
mod sinker_edm_handover_tests {
    use super::*;

    fn sample_mould_plan() -> Plan {
        let face_mill = Op::new(
            "op10_face_mill",
            10,
            "face_mill",
            "Face the top",
            "Face top stock",
            json!({"face_selector": ">Z", "setup_rank": 1}),
        );
        let mut cavity_finish = Op::new(
            "op81_surface_finish_01",
            81,
            "surface_finish",
            "Finish the 3D surfaces with a ball end mill",
            "The faces are up to 10.4 mm below the material around them. No ball end mill that we have or can buy reaches them.",
            json!({
                "face_selector": ">Z",
                "setup_rank": 1,
                "limit_kind": "reach",
                "sinker_edm_eligible": true,
                "depth_mm": 10.4,
                "min_concave_radius_mm": 0.5,
                "area_mm2": 420.0,
                "burn_area_mm2": 420.0,
                "burn_volume_mm3": 840.0,
                "faces": [{"id": "F13", "area_mm2": 220.0}, {"id": "F14", "area_mm2": 200.0}]
            }),
        );
        cavity_finish.status = "unavailable".into();
        cavity_finish.feature_ids = vec!["F13".into(), "F14".into()];
        cavity_finish.coverage_note = json!("The faces are up to 10.4 mm below the material around them. No ball end mill that we have or can buy reaches them.");

        let mut undercut_finish = Op::new(
            "op81_surface_finish_02",
            81,
            "surface_finish",
            "Finish the 3D surfaces with a ball end mill",
            "Material covers part of these faces on every side a tool can come from. A 3-axis setup cannot reach it.",
            json!({
                "face_selector": ">Z",
                "setup_rank": 1,
                "limit_kind": "covered",
                "sinker_edm_eligible": true,
                "depth_mm": 9.1,
                "area_mm2": 140.0,
                "burn_area_mm2": 140.0,
                "burn_volume_mm3": 450.0,
                "faces": [{"id": "F31", "area_mm2": 140.0}]
            }),
        );
        undercut_finish.status = "unavailable".into();
        undercut_finish.feature_ids = vec!["F31".into()];
        undercut_finish.coverage_note = json!("Material covers part of these faces on every side a tool can come from. A 3-axis setup cannot reach it.");

        let mut plan = Plan::new(
            "ready",
            "Mould plate milling plan",
            "body-1",
            json!("0.0"),
            json!({"length": 120.0, "width": 120.0, "height": 25.0}),
            json!({"length": 110.0, "width": 110.0, "height": 22.0}),
            vec![face_mill, cavity_finish, undercut_finish],
        );
        plan.coverage = json!({
            "setup_plan": {"setups": [{"rank": 1, "face": ">Z"}], "order": [">Z"]}
        });
        plan
    }

    #[test]
    fn conductive_12316_mould_hands_deep_cavity_and_undercut_to_sinker_edm() {
        let body = json!({"id": "body-1", "geometry_data": {}});
        let cfg = json!({
            "process": "cnc_milling",
            "material_family": "tool_steel",
            "material_grade": "1.2316",
            "_available_edm_methods": ["sinker_edm", "wire_edm"]
        });
        let handed = edm_handover_plan(&body, Some("0.0"), &cfg, sample_mould_plan()).unwrap();
        assert_eq!(handed.operations.len(), 1, "unavailable surface_finish ops should be handed off to sinker_edm");
        assert_eq!(handed.operations[0].id, "op10_face_mill");
        assert_eq!(handed.coverage["edm_face_methods"]["F13"], json!("sinker_edm"));
        assert_eq!(handed.coverage["edm_face_methods"]["F14"], json!("sinker_edm"));
        assert_eq!(handed.coverage["edm_face_methods"]["F31"], json!("sinker_edm"));
        let sinker_feats = handed.coverage["sinker_edm_handoff_features"].as_array().unwrap();
        assert_eq!(sinker_feats.len(), 2);
        assert!(sinker_feats.iter().all(|f| f["method"] == json!("sinker_edm")));
        assert_eq!(handed.coverage["sinker_edm_burn_volume_mm3"], json!(1290.0));
        assert!(handed.limitations.is_empty(), "stale ball-mill limitations of EDM-handed ops must be stripped");
    }

    #[test]
    fn sinker_edm_never_deletes_finish_envelope_outside_profile() {
        let face_mill = Op::new(
            "op10_face_mill",
            10,
            "face_mill",
            "Face top",
            "Face top",
            json!({"face_selector": ">Z", "setup_rank": 1}),
        );
        let env = Op::new(
            "op50_final_envelope",
            50,
            "finish_envelope",
            "Cut the outside profile",
            "Cut outside profile",
            json!({"face_selector": ">Z", "setup_rank": 1}),
        );
        let mut cavity = Op::new(
            "op81_surface_finish_01",
            81,
            "surface_finish",
            "Finish 3D cavity",
            "The faces are up to 9.1 mm below the material around them.",
            json!({
                "face_selector": ">Z",
                "setup_rank": 1,
                "limit_kind": "reach",
                "sinker_edm_eligible": true,
                "depth_mm": 9.1,
                "area_mm2": 1655.9,
                "burn_area_mm2": 1655.9,
                "burn_volume_mm3": 5290.443,
                "faces": [{"id": "F1", "area_mm2": 1655.9}]
            }),
        );
        cavity.status = "unavailable".into();
        cavity.feature_ids = vec!["F1".into()];
        cavity.coverage_note = json!("The faces are up to 9.1 mm below the material around them.");

        let mut plan = Plan::new(
            "ready",
            "Mould plate",
            "body-1",
            json!("0.0"),
            json!({"length": 140.0, "width": 140.0, "height": 22.0}),
            json!({"length": 140.0, "width": 140.0, "height": 22.0}),
            vec![face_mill, env, cavity],
        );
        plan.limitations = vec![json!("The faces are up to 9.1 mm below the material around them.")];
        plan.coverage = json!({
            "setup_plan": {"setups": [{"rank": 1, "face": ">Z"}], "order": [">Z"]}
        });
        let body = json!({
            "id": "body-1",
            "geometry_data": {
                "bounding_box": {"x_min": 0.0, "x_max": 140.0, "y_min": 0.0, "y_max": 140.0, "z_min": 0.0, "z_max": 22.0},
                "faces": [{"id": "F1", "bbox": {"x_min": 0.0, "x_max": 140.0, "y_min": 0.0, "y_max": 140.0, "z_min": 0.0, "z_max": 22.0}}]
            }
        });
        let cfg = json!({
            "process": "cnc_milling",
            "material_family": "tool_steel",
            "material_grade": "1.2316",
            "_available_edm_methods": ["sinker_edm", "wire_edm"]
        });
        let handed = edm_handover_plan(&body, Some("0.0"), &cfg, plan).unwrap();
        assert!(
            handed.operations.iter().any(|op| op.operation_type == "finish_envelope"),
            "sinker_edm must NEVER delete finish_envelope"
        );
        assert!(handed.coverage.get("edm_outside_profile").is_none());
        assert_eq!(handed.coverage["sinker_edm_burn_volume_mm3"], json!(5290.443));
        assert!(handed.limitations.is_empty());
    }

    #[test]
    fn non_conductive_fr4_or_ptfe_stays_blocked_and_never_hands_off_to_sinker_edm() {
        let body = json!({"id": "body-1", "geometry_data": {}});
        for (fam, grade) in [("composite", "FR-4"), ("plastic", "PTFE")] {
            let cfg = json!({
                "process": "cnc_milling",
                "material_family": fam,
                "material_grade": grade,
                "_available_edm_methods": ["sinker_edm", "wire_edm"]
            });
            let result = edm_handover_plan(&body, Some("0.0"), &cfg, sample_mould_plan()).unwrap();
            assert_eq!(
                result.operations.len(),
                3,
                "non-conductive {fam}/{grade} must keep unavailable surface ops blocked"
            );
            assert!(result.coverage.get("sinker_edm_handoff_features").is_none());
            assert!(result.coverage.get("edm_face_methods").is_none());
        }
    }

    #[test]
    fn conductive_mould_stays_blocked_when_no_active_sinker_edm_machine_in_setup() {
        let body = json!({"id": "body-1", "geometry_data": {}});
        let cfg = json!({
            "process": "cnc_milling",
            "material_family": "tool_steel",
            "material_grade": "1.2316",
            "_available_edm_methods": ["wire_edm"]
        });
        let result = edm_handover_plan(&body, Some("0.0"), &cfg, sample_mould_plan()).unwrap();
        assert_eq!(
            result.operations.len(),
            3,
            "without active sinker_edm machine in Setup, milling must stay cleanly blocked"
        );
        assert!(result.coverage.get("sinker_edm_handoff_features").is_none());
    }
}


