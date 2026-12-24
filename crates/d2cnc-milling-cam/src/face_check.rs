//! 1:1 Rust port of `backend/app/services/face_check.py`: the face check of a machined part, each face of the part
//! and the operation that makes it, by formula (#1361 phase 1).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! Port notes:
//! - `plan` is the plan dict (`MachiningGeometryPlan.to_dict`): `operations` (`MachiningPlanOperation.to_dict`),
//!   `stock`, `finished_envelope` and `coverage`.
//! - The planes are references into the face list, so `plane is face` is a pointer test.
//! - `_face_number` reads ASCII digits only (Python `str.isdigit` also reads other Unicode digits).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use sc_py::MonotonicTimer;

use crate::milling_hole_methods::CutterList;
use crate::shared::prelude::*;

pub const SCHEMA: &str = "face-check/v1";
pub const CENTRE_TOLERANCE_MM: f64 = 0.05;
pub const PARALLEL_DOT: f64 = 0.99985;
pub const REVOLUTION_TYPES: &[&str] = &["cylinder", "cone", "torus", "sphere"];
// The last sentence of the reason of a face that no step makes (`_named_step`); `milling_face_gaps` finds such faces
// by it. The reason starts with the face in plain words (d2o#1933 follow-up).
pub const NO_STEP: &str = "No step of our milling plan makes it.";
/// `milling_hole_methods.HOLDER_CLEARANCE_MM` (the stub module has no constant yet).
const HOLDER_CLEARANCE_MM: f64 = 2.0;

/// A normal is across a machine axis (the face is along it) when its part along that axis is this small (about 1
/// degree).
pub fn ACROSS() -> f64 {
    (1.0 - PARALLEL_DOT.powf(2.0)).sqrt()
}

const XYZ: [&str; 3] = ["x", "y", "z"];

fn _xyz(axis: &str) -> usize {
    XYZ.iter().position(|key| *key == axis).unwrap_or(2)
}

/// `d[key]` (KeyError when the dict has no key).
fn _item<'a>(d: &'a Value, key: &str) -> ScResult<&'a Value> {
    as_dict(d).and_then(|map| map.get(key)).ok_or_else(|| ScError::key_error(py_repr(&Value::from(key))))
}

/// `float(dims[key])`.
fn _dim(dims: &Value, key: &str) -> ScResult<f64> {
    py_float(_item(dims, key)?)
}

/// Python `max(iterable)` of floats (ValueError when it is empty).
fn _max(values: impl IntoIterator<Item = f64>) -> ScResult<f64> {
    let mut it = values.into_iter();
    let first = it.next().ok_or_else(|| ScError::value_error("max() arg is an empty sequence"))?;
    Ok(it.fold(first, py_max2))
}

/// The set of the str items of a list (`set(value or [])`; a str id is the only kind that `face_id in set` finds).
fn _str_set(value: &Value) -> IndexSet<String> {
    as_list(value).iter().filter_map(|item| item.as_str().map(str::to_string)).collect()
}

// py: backend/app/services/face_check.py::_number @ 53ec0bf2d114
pub fn _number(value: &Value) -> Option<f64> {
    if value.is_boolean() {
        return None;
    }
    let number = py_float(value).ok()?;
    if number.is_finite() {
        Some(number)
    } else {
        None
    }
}

// py: backend/app/services/face_check.py::_vector @ b11d56b74683
pub fn _vector(value: &Value) -> Option<[f64; 3]> {
    let values: [Option<f64>; 3] = match value {
        Value::Object(_) => [_number(get(value, "x")), _number(get(value, "y")), _number(get(value, "z"))],
        Value::String(text) if XYZ.contains(&text.as_str()) => {
            let mut out = [Some(0.0); 3];
            out[_xyz(text)] = Some(1.0);
            out
        }
        _ => return None,
    };
    if values.iter().any(|item| item.is_none()) {
        return None;
    }
    let values = [values[0].unwrap(), values[1].unwrap(), values[2].unwrap()];
    let size = py_sum_f64(values.iter().map(|item| item * item), 0.0).sqrt();
    if size > 0.0 {
        Some([values[0] / size, values[1] / size, values[2] / size])
    } else {
        None
    }
}

// py: backend/app/services/face_check.py::_cardinal @ bebe79bffa8d
pub fn _cardinal(value: &Value) -> Option<&'static str> {
    let vector = _vector(value)?;
    let index = py_max_by_key(0..3usize, |item| PyFloat(vector[*item].abs())).unwrap();
    if vector[index].abs() >= PARALLEL_DOT {
        Some(XYZ[index])
    } else {
        None
    }
}

// py: backend/app/services/face_check.py::_face_number @ a3ff4f8b3ab3
pub fn _face_number(feature_id: &Value) -> Option<String> {
    let text = py_str(or(feature_id, &json!("")));
    if text.starts_with("countersink-face-") {
        return Some(format!("F{}", text.rsplit('-').next().unwrap_or("")));
    }
    if let Some(rest) = text.strip_prefix("countersink-F") {
        if !rest.is_empty() && rest.chars().all(|c| c.is_ascii_digit()) {
            return Some(format!("F{rest}"));
        }
    }
    if let Some(rest) = text.strip_prefix("countersink:") {
        if !rest.is_empty() && rest.chars().all(|c| c.is_ascii_digit()) {
            if let Ok(idx) = rest.parse::<i64>() {
                return Some(format!("F{}", idx + 1));
            }
        }
    }
    let rest: String = text.chars().skip(1).collect();
    if text.starts_with('F') && !rest.is_empty() && rest.chars().all(|c| c.is_ascii_digit()) {
        Some(text)
    } else {
        None
    }
}

/// Normalize a face-id token (1-based `"F6"`, 0-based integer `5`, numeric string `"5"`,
/// `"countersink:5"`, `"countersink-face-6"`, or `"countersink-F6"`) into a 1-based `"F{n}"` name.
pub fn normalize_face_name(value: &Value) -> Option<String> {
    if let Some(id) = crate::feature_intents::parse_face_id_value(value) {
        return Some(crate::feature_intents::face_id_to_name(id));
    }
    _face_number(value)
}

/// Collect all 1-based B-rep face names (`"F{n}"`) referenced by a countersink item across
/// `face_ids`, `face_id`, and `id` (handling both 1-based `"F6"` and 0-based step_classifier
/// integer `5` / `"countersink:5"` tokens).
pub fn countersink_face_names(item: &Value) -> Vec<String> {
    let mut names: IndexSet<String> = IndexSet::new();
    for value in as_list(get(item, "face_ids")) {
        if let Some(name) = normalize_face_name(value) {
            names.insert(name);
        }
    }
    if let Some(name) = normalize_face_name(get(item, "face_id")) {
        names.insert(name);
    }
    if let Some(name) = _face_number(get(item, "id")) {
        names.insert(name);
    }
    names.into_iter().collect()
}

// py: backend/app/services/face_check.py::_turning_axis @ c83efec696d8
pub fn _turning_axis(plan: &Value) -> Option<&'static str> {
    if !as_list(get(plan, "operations")).iter().any(|operation| {
        get(operation, "operation_type").as_str().map_or(false, |kind| kind.starts_with("turn_"))
            && get_str(operation, "status") == Some("ready")
    }) {
        return None;
    }
    let text = py_str(or(get(get(plan, "stock"), "axis"), &json!("")));
    let axis = sc_py::py_lower(text.trim_start_matches(|c| c == '+' || c == '-'));
    match axis.as_str() {
        "x" => Some("x"),
        "y" => Some("y"),
        "z" => Some("z"),
        _ => None,
    }
}

// py: backend/app/services/face_check.py::_on_axis @ 0296f1d54a17
/// The face is a surface of revolution about the turning axis through `centre`.
pub fn _on_axis(face: &Value, axis: &str, centre: &[f64; 3]) -> bool {
    let kind = get(face, "type");
    if str_in(kind, REVOLUTION_TYPES) {
        if _cardinal(get(face, "axis")) != Some(axis) {
            return false;
        }
        let origin = get(get(face, "analytic_geometry"), "axis_origin_mm");
        let coordinate = |key: &str| -> f64 {
            let value = match origin {
                Value::Array(items) if items.len() == 3 => _number(&items[_xyz(key)]),
                _ => _number(get(get(face, "center"), key)),
            };
            or_num(value, Some(0.0)).unwrap()
        };
        return XYZ
            .iter()
            .filter(|key| **key != axis)
            .all(|key| (coordinate(key) - centre[_xyz(key)]).abs() <= CENTRE_TOLERANCE_MM);
    }
    if kind.as_str() == Some("plane") {
        let normal = or(or(get(face, "outward_normal"), get(face, "normal")), get(face, "axis"));
        if _cardinal(normal) != Some(axis) {
            return false;
        }
        let box_ = get(face, "bbox");
        let mut bounds: Vec<(f64, f64)> = Vec::new();
        for key in XYZ {
            if key == axis {
                continue;
            }
            let (low, high) = (_number(get(box_, &format!("{key}_min"))), _number(get(box_, &format!("{key}_max"))));
            let (Some(low), Some(high)) = (low, high) else { return false };
            bounds.push((low - centre[_xyz(key)], high - centre[_xyz(key)]));
        }
        if bounds.iter().all(|(low, high)| ((low + high) / 2.0).abs() <= CENTRE_TOLERANCE_MM) {
            return true;
        }
        // A turned shoulder that a side slot or flat notches (PT-008592, F29 and F33): the notch moves the box
        // centre, but on every side across the axis but the notched one the face reaches its full turned radius.
        let radius = bounds[1..].iter().fold(py_max2(-bounds[0].0, bounds[0].1), |acc, (low, high)| py_max2(acc, py_max2(-low, *high)));
        return radius > CENTRE_TOLERANCE_MM
            && bounds.iter().all(|(low, high)| {
                *low <= CENTRE_TOLERANCE_MM
                    && *high >= -CENTRE_TOLERANCE_MM
                    && ((-low - radius).abs() <= CENTRE_TOLERANCE_MM || (high - radius).abs() <= CENTRE_TOLERANCE_MM)
            });
    }
    false
}

// py: backend/app/services/face_check.py::_box_centre @ e45815d5ba6a
pub fn _box_centre(part: &Value) -> [f64; 3] {
    let box_ = get(part, "bounding_box");
    let mut out = [0.0f64; 3];
    for (index, key) in XYZ.iter().enumerate() {
        out[index] = (or_num(_number(get(box_, &format!("{key}_min"))), Some(0.0)).unwrap()
            + or_num(_number(get(box_, &format!("{key}_max"))), Some(0.0)).unwrap())
            / 2.0;
    }
    out
}

// py: backend/app/services/face_check.py::_turning_centre @ 1f6eb6859c4d
/// A point of the turning axis: the axis line of the round faces parallel to it with the largest area, else the
/// plan's turned envelope, else the box.
pub fn _turning_centre(plan: &Value, part: &Value, axis: Option<&str>) -> ScResult<[f64; 3]> {
    // The key of a line: round(value / tolerance) as ints (Python keys the line by round(...) * tolerance).
    let mut lines: IndexMap<Vec<i64>, f64> = IndexMap::new();
    let others: Vec<&str> = XYZ.iter().copied().filter(|key| Some(*key) != axis).collect();
    let faces = if axis.is_some() { items_if_list(get(part, "faces")) } else { &[] };
    for face in faces {
        if !is_dict(face) || !str_in(get(face, "type"), REVOLUTION_TYPES) || _cardinal(get(face, "axis")) != axis {
            continue;
        }
        let origin = get(get(face, "analytic_geometry"), "axis_origin_mm");
        let values: Vec<Option<f64>> = others
            .iter()
            .map(|key| match origin {
                Value::Array(items) if items.len() == 3 => _number(&items[_xyz(key)]),
                _ => _number(get(get(face, "center"), key)),
            })
            .collect();
        if values.iter().all(|item| item.is_some()) {
            let mut key = Vec::with_capacity(values.len());
            for value in &values {
                key.push(py_round0(value.unwrap() / CENTRE_TOLERANCE_MM)?);
            }
            let area = or_num(_number(get(face, "area")), Some(0.0)).unwrap();
            let entry = lines.entry(key).or_insert(0.0);
            *entry += area;
        }
    }
    if !lines.is_empty() {
        let best = py_max_by_key(lines.iter(), |item| PyFloat(*item.1)).unwrap().0;
        let mut out = [0.0f64; 3];
        for (key, value) in others.iter().zip(best.iter()) {
            out[_xyz(key)] = *value as f64 * CENTRE_TOLERANCE_MM;
        }
        return Ok(out);
    }
    let centre = get(get(plan, "finished_envelope"), "center_mm");
    if XYZ.iter().all(|key| _number(get(centre, key)).is_some()) {
        let mut out = [0.0f64; 3];
        for (index, key) in XYZ.iter().enumerate() {
            out[index] = py_float(_item(centre, key)?)?;
        }
        return Ok(out);
    }
    Ok(_box_centre(part))
}

/// The body of `_hole_cone` on a list of holes (the face check also asks it for one hole of the part).
fn _hole_cone_in<'a>(face: &Value, holes: &'a [Value], part_faces: &[Value]) -> ScResult<(Option<&'a Value>, Option<&'static str>)> {
    if get_str(face, "material_side") == Some("external") {
        return Ok((None, None));
    }
    let axis = _cardinal(get(face, "axis"));
    let point = get(face, "center");
    let Some(axis) = axis else { return Ok((None, None)) };
    let cone_analytic = get(face, "analytic_geometry");
    let cone_major = _number(get(cone_analytic, "major_diameter_mm"))
        .or_else(|| _number(get(cone_analytic, "major_radius_mm")).map(|r| r * 2.0));
    let cone_minor = _number(get(cone_analytic, "minor_diameter_mm"))
        .or_else(|| _number(get(cone_analytic, "minor_radius_mm")).map(|r| r * 2.0));
    let cone_angle = _number(get(cone_analytic, "included_angle_deg"))
        .or_else(|| _number(get(face, "angle")))
        .filter(|a| *a > 0.0);
    for hole in holes {
        if !is_dict(hole) || _cardinal(get(hole, "axis")) != Some(axis) {
            continue;
        }
        let centre = get(hole, "center");
        if XYZ.iter().filter(|key| **key != axis).any(|key| {
            (or_num(_number(get(point, key)), Some(0.0)).unwrap() - or_num(_number(get(centre, key)), Some(0.0)).unwrap())
                .abs()
                > CENTRE_TOLERANCE_MM
        }) {
            continue;
        }
        let source = get(hole, "source_face_ids");
        let ids: Vec<String> = if truthy(source) {
            as_list(source).iter().filter(|value| truthy(value)).map(py_str).collect()
        } else {
            let face_id = get(hole, "face_id");
            if truthy(face_id) {
                vec![py_str(face_id)]
            } else {
                Vec::new()
            }
        };
        let cylinders: Vec<&Value> =
            part_faces.iter().filter(|item| is_dict(item) && ids.contains(&py_str(get(item, "id")))).collect();
        let mut ranges: Vec<(f64, f64)> = Vec::new();
        for item in &cylinders {
            let values = as_list(get(get(item, "analytic_geometry"), "axial_range_mm"));
            if values.len() == 2 {
                let (a, b) = (py_float(&values[0])?, py_float(&values[1])?);
                ranges.push(if b < a { (b, a) } else { (a, b) });
            }
        }
        if ranges.is_empty() {
            return Ok((Some(hole), Some("entry")));
        }
        let low = ranges[1..].iter().fold(ranges[0].0, |acc, item| py_min2(acc, item.0));
        let high = ranges[1..].iter().fold(ranges[0].1, |acc, item| py_max2(acc, item.1));
        let box_ = get(face, "bbox");
        let (cone_low, cone_high) = (_number(get(box_, &format!("{axis}_min"))), _number(get(box_, &format!("{axis}_max"))));
        let diameter = or_num(_number(get(hole, "diameter")), Some(0.0)).unwrap();
        let width = _max(XYZ.iter().filter(|key| **key != axis).map(|key| {
            or_num(_number(get(box_, &format!("{key}_max"))), Some(0.0)).unwrap()
                - or_num(_number(get(box_, &format!("{key}_min"))), Some(0.0)).unwrap()
        }))?;
        // A drill point tapers inward from this hole's bore diameter at an end of this hole's
        // cylinder (with a drill-point included angle) — never hijack a much smaller coaxial hole's
        // drill point onto an outer counterbore/pocket wall (d2o#2338, PT-014539 F15 vs F7).
        let inside = match (cone_low, cone_high) {
            (Some(cone_low), Some(cone_high)) => {
                low - CENTRE_TOLERANCE_MM <= cone_low && cone_high <= high + CENTRE_TOLERANCE_MM
            }
            _ => false,
        };
        let effective_major = cone_major.unwrap_or(width);
        let major_matches_bore = (effective_major - diameter).abs() <= py_max2(CENTRE_TOLERANCE_MM, 0.35);
        let tapers_inward = cone_minor.map_or(true, |md| md < diameter - 0.1);
        let drill_point_angle = cone_angle.map_or(true, |inc| (105.0..=150.0).contains(&inc));
        let axially_adjacent = match (cone_low, cone_high) {
            (Some(c_lo), Some(c_hi)) => inside || (c_hi - low).abs() <= 0.5 || (c_lo - high).abs() <= 0.5,
            _ => true,
        };
        if major_matches_bore && tapers_inward && drill_point_angle && axially_adjacent {
            return Ok((Some(hole), Some("point")));
        }
        // An entry chamfer/countersink must be an internal cone whose minor diameter matches the
        // hole bore, whose angle lies in the chamfer/countersink band, and which sits at an end
        // of the hole cylinder — not a wide coaxial revolved cavity frustum (d2o#2327).
        if effective_major <= diameter + CENTRE_TOLERANCE_MM {
            continue;
        }
        if let Some(minor_d) = cone_minor {
            if minor_d > diameter + 1.0 || minor_d < diameter - 1.0 {
                continue;
            }
        }
        if let Some(inc_deg) = cone_angle {
            if !(45.0..=150.0).contains(&inc_deg) {
                continue;
            }
        }
        if let (Some(c_lo), Some(c_hi)) = (cone_low, cone_high) {
            if c_hi < low - 0.5 || c_lo > high + 0.5 {
                continue;
            }
        }
        return Ok((Some(hole), Some("entry")));
    }
    Ok((None, None))
}

// py: backend/app/services/face_check.py::_hole_cone @ 6785fc269fdd
/// The hole whose axis carries this cone, and whether the cone is its drill point ("point") or its entry ("entry").
pub fn _hole_cone<'a>(face: &Value, part: &'a Value, hole_faces: &Value) -> ScResult<(Option<&'a Value>, Option<&'static str>)> {
    _hole_cone_in(face, as_list(get(part, "holes")), as_list(get(part, "faces"))) // py-suspect-ok
}

// py: backend/app/services/face_check.py::_countersink_fit @ a8667f1e11ac
/// A chamfer mill that D2O has or can buy fits this hole entry (90 degrees unless the part record gives the angle).
pub fn _countersink_fit(face: &Value, hole: &Value, cutters: Option<&[Value]>) -> ScResult<bool> {
    use crate::milling_catalogue::countersink_cutter;
    let axis = _cardinal(get(face, "axis"));
    let box_ = get(face, "bbox");
    let width = _max(XYZ.iter().filter(|key| Some(**key) != axis).map(|key| {
        or_num(_number(get(box_, &format!("{key}_max"))), Some(0.0)).unwrap()
            - or_num(_number(get(box_, &format!("{key}_min"))), Some(0.0)).unwrap()
    }))?;
    let ca = get(face, "analytic_geometry");
    let major = _number(get(ca, "major_diameter_mm"))
        .or_else(|| _number(get(ca, "major_radius_mm")).map(|r| r * 2.0))
        .unwrap_or(width);
    let angle = _number(get(ca, "included_angle_deg"))
        .or_else(|| _number(get(face, "angle")))
        .filter(|a| *a > 0.0 && *a < 180.0)
        .unwrap_or(90.0);
    let item = json!({
        "diameter": num_f(or_num(_number(get(hole, "diameter")), Some(0.0)).unwrap()),
        "countersink_diameter": num_f(major),
        "countersink_angle": num_f(angle),
    });
    Ok(countersink_cutter(&json!([item]), cutters, None)?.is_some())
}

// py: backend/app/services/face_check.py::_cutters @ efc71838037c
pub fn _cutters<'a>(cutters: Option<&'a [Value]>, category: &str) -> Vec<&'a Value> {
    cutters
        .unwrap_or(&[])
        .iter()
        .filter(|cutter| {
            get_str(cutter, "category") == Some(category)
                && or_num(_number(get(cutter, "diameter_mm")), Some(0.0)).unwrap() > 0.0
        })
        .collect()
}

/// `{**base, key: value, ...}`: the dict with the keys set (an existing key keeps its place).
fn _merged(base: &Value, items: Vec<(&str, Value)>) -> Value {
    let mut map = as_dict(base).cloned().unwrap_or_default();
    for (key, value) in items {
        map.insert(key.to_string(), value);
    }
    Value::Object(map)
}

// py: backend/app/services/face_check.py::_plan_items @ d091842f4c2d
/// The planned holes by feature id and the countersinks by face id, with their tools.
/// Python default: `milling_cutters=None`.
pub fn _plan_items(plan: &Value, milling_cutters: Option<CutterList<'_>>) -> ScResult<(Dict, Dict)> {
    let mut holes = Dict::new();
    let mut countersinks = Dict::new();
    for operation in as_list(get(plan, "operations")) {
        let params = get(operation, "params");
        let kind = get(operation, "operation_type").as_str().unwrap_or("");
        let operation_id = get(operation, "id").clone();
        let ready = get_str(operation, "status") == Some("ready");
        if ["drill", "side_drill", "bore", "mill_cross_hole"].contains(&kind) {
            for item in items_if_list(get(params, "holes")) {
                if !(is_dict(item) && truthy(get(item, "id"))) {
                    continue;
                }
                let mut entry = _merged(item, vec![("operation_id", operation_id.clone()), ("ready", json!(ready))]);
                if kind == "mill_cross_hole"
                    && !truthy(get(&entry, "tool"))
                    && get(&entry, "method").is_null()
                    && milling_cutters.is_some()
                {
                    let (diameter, depth) = (_number(get(&entry, "diameter")), _number(get(&entry, "depth")));
                    if let Some(diameter) = diameter.filter(|d| num_truthy(Some(*d)) && *d > 0.0) {
                        use crate::milling_hole_methods::hole_method;
                        // A plain list of cutters is OwnedCutters with no context (`getattr(cutters, "context", None)`);
                        // an OwnedCutters keeps its context.
                        let owned = milling_cutters.unwrap().owned();
                        let method = hole_method(diameter, depth, &owned, crate::milling_hole_methods::Reach::Num(None), false)?;
                        let items: Vec<(String, Value)> =
                            as_dict(&method).map(|m| m.iter().map(|(k, v)| (k.clone(), v.clone())).collect()).unwrap_or_default();
                        entry = _merged(&entry, items.iter().map(|(k, v)| (k.as_str(), v.clone())).collect());
                    }
                }
                let key = py_str(_item(item, "id")?);
                if let Some(prev) = holes.get(&key) {
                    // Merge two-sided half-depth hole operations (d2o#2320): keep combined
                    // `source_face_ids` and mark ready only when both halves are ready with tools.
                    let prev_ok = truthy(get(prev, "ready"))
                        && get_str(prev, "method") != Some("missing_tool")
                        && truthy(get(prev, "tool"));
                    let new_ok = truthy(get(&entry, "ready"))
                        && get_str(&entry, "method") != Some("missing_tool")
                        && truthy(get(&entry, "tool"));
                    let mut merged_src: Vec<Value> = Vec::new();
                    for src_val in [get(prev, "source_face_ids"), get(&entry, "source_face_ids")] {
                        for fid in as_list(src_val) {
                            if truthy(fid) && !merged_src.iter().any(|existing| py_eq(existing, fid)) {
                                merged_src.push(fid.clone());
                            }
                        }
                    }
                    let mut combined = if !prev_ok { prev.clone() } else if !new_ok { entry } else { prev.clone() };
                    if !merged_src.is_empty() {
                        combined = _merged(&combined, vec![("source_face_ids", Value::Array(merged_src))]);
                    }
                    holes.insert(key, combined);
                } else {
                    holes.insert(key, entry);
                }
            }
        } else if kind == "side_bore_finish" {
            for feature in as_list(get(operation, "feature_ids")) {
                holes.insert(
                    py_str(feature),
                    _merged(params, vec![("operation_id", operation_id.clone()), ("ready", json!(ready))]),
                );
            }
        } else if kind == "countersink" {
            for item in items_if_list(get(params, "countersinks")) {
                if !is_dict(item) {
                    continue;
                }
                // Its own face ("countersink-face-38", "countersink:5"), and the entry cones it makes (d2o#1363).
                let faces = countersink_face_names(item);
                for face in faces {
                    countersinks.insert(
                        face,
                        _merged(
                            item,
                            vec![
                                ("tool", get(params, "tool").clone()),
                                ("operation_id", operation_id.clone()),
                                ("ready", json!(ready)),
                            ],
                        ),
                    );
                }
            }
        }
    }
    Ok((holes, countersinks))
}

// py: backend/app/services/face_check.py::_hole_row @ 2efab98d5742
/// (status, operation id, reason). Python default: `unreachable_reason=None`.
pub fn _hole_row(face: &Value, hole: Option<&Value>, unreachable_reason: Option<&str>) -> ScResult<(&'static str, Value, Value)> {
    let Some(hole) = hole.filter(|h| !h.is_null()) else {
        return Ok((
            "not_made",
            Value::Null,
            json!(unreachable_reason.filter(|r| !r.is_empty()).unwrap_or("No operation is planned for this hole.")),
        ));
    };
    if get_str(hole, "method") == Some("missing_tool") || !truthy(get(hole, "tool")) {
        let diameter = or_num(_number(get(face, "diameter")), _number(get(hole, "diameter")));
        let reason = if truthy(get(hole, "reason")) {
            get(hole, "reason").clone()
        } else if num_truthy(diameter) {
            json!(format!("No drill or end mill for the Ø{} mm hole that we have or can buy.", fmt_g(diameter.unwrap())))
        } else {
            json!("No tool for this hole that we have or can buy.")
        };
        return Ok(("not_made", _item(hole, "operation_id")?.clone(), reason));
    }
    if truthy(get(hole, "floor_face"))
        && (truthy(get(hole, "drill_point")) || truthy(get(hole, "tapped_hole")))
        && truthy(_item(hole, "ready")?)
    {
        // The drill makes the hole; its point stays at the floor (accepted drill_point or tapped blind hole).
        return Ok(("made", _item(hole, "operation_id")?.clone(), Value::Null));
    }
    if truthy(get(hole, "floor_face"))
        && get_str(hole, "method") != Some("circular_interpolation")
        && !truthy(get(hole, "floor_tool"))
    {
        // The drill, then an end mill at the floor (d2o#1706): no end mill of the hole reaches the floor.
        let depth = or_num(_number(get(hole, "cut_mm")), _number(get(hole, "depth")));
        let size = or_num(_number(get(hole, "diameter")), Some(0.0)).unwrap() * 0.8;
        let tail = if num_truthy(depth) {
            format!("reaches the floor {} mm deep.", fmt_g(depth.unwrap()))
        } else {
            "reaches the floor.".to_string()
        };
        return Ok((
            "not_made",
            _item(hole, "operation_id")?.clone(),
            json!(format!(
                "A drill leaves a cone at this flat floor. No end mill of Ø{} mm or less that we have or can buy {}",
                fmt_g(size),
                tail
            )),
        ));
    }
    let ready = truthy(_item(hole, "ready")?);
    Ok((
        if ready { "made" } else { "not_made" },
        _item(hole, "operation_id")?.clone(),
        if ready { Value::Null } else { json!("The hole operation is not planned.") },
    ))
}

// py: backend/app/services/face_check.py::_plane_row @ 3cb18270df08
/// (status, reason).
pub fn _plane_row(face: &Value, planes: &[&Value], dims: &Value, end_mills: &[&Value]) -> ScResult<(&'static str, Value)> {
    use crate::milling_setup_plan::floor_reach;
    let axis = py_str(get(face, "axis"));
    let coordinate = _number(get(face, "coordinate"));
    let side = py_str(or(or(get(face, "outward_side"), get(face, "side")), &json!("")));
    let first: String = side.chars().take(1).collect();
    let Some(coordinate) = coordinate.filter(|_| XYZ.contains(&axis.as_str()) && (first == "+" || first == "-")) else {
        return Ok(("not_made", json!("The face is not square to a machine axis.")));
    };
    if !_square(face) {
        // A plane at an angle (#683): a wall when it is along a machine axis, cut by the side of an end mill along
        // that axis; at an angle to every axis it needs 3D surfacing, no rule yet.
        let normal = _vector(get(face, "normal")).unwrap_or([0.0, 0.0, 0.0]);
        let across = ACROSS();
        let along: Vec<&str> = XYZ.iter().enumerate().filter(|(index, _)| normal[*index].abs() <= across).map(|(_, k)| *k).collect();
        if along.is_empty() {
            return Ok(("not_made", json!("The face is at an angle to every machine axis. We have no rule yet to mill it.")));
        }
        if end_mills.is_empty() {
            return Ok(("not_made", json!("No end mill that we have or can buy.")));
        }
        if _wall_made(face, planes, dims, end_mills, &along)? {
            return Ok(("made", Value::Null));
        }
        return Ok(("not_made", json!("No end mill that we have or can buy reaches this angled wall.")));
    }
    let (low, high) = (_dim(dims, &format!("{axis}_min"))?, _dim(dims, &format!("{axis}_max"))?);
    if py_min2((coordinate - low).abs(), (coordinate - high).abs()) <= CENTRE_TOLERANCE_MM {
        return Ok(("made", Value::Null));
    }
    if end_mills.is_empty() {
        return Ok(("not_made", json!("No end mill that we have or can buy.")));
    }
    let gap = _gap_ahead(face, planes)?;
    let mut end_mills: Vec<&Value> = end_mills.to_vec();
    if let Some(gap) = gap {
        // Only an end mill that fits in the gap in front of the face cuts it (d2o#2161 fault 4, PT-002208). A mill
        // of the gap width fits: it cuts a slot or a keyway at its full width in one pass (`milling_end_mill_rule`).
        end_mills.retain(|mill| or_num(_number(get(mill, "diameter_mm")), Some(0.0)).unwrap() <= gap + CENTRE_TOLERANCE_MM);
        if end_mills.is_empty() {
            return Ok((
                "not_made",
                json!(format!(
                    "The gap in front of this face is {} mm wide. No end mill that we have or can buy fits in it.",
                    fmt_g(py_round(gap, 2))
                )),
            ));
        }
    }
    let depth = if first == "+" { high - coordinate } else { coordinate - low };
    let reach = _max(end_mills.iter().map(|mill| {
        or_num(or_num(_number(get(mill, "reach_mm")), _number(get(mill, "flute_mm"))), Some(0.0)).unwrap()
    }))?;
    let floor_open = floor_reach(face, planes)? != "none";
    if floor_open && depth <= reach + CENTRE_TOLERANCE_MM {
        return Ok(("made", Value::Null));
    }
    let others: Vec<&str> = XYZ.iter().copied().filter(|other| *other != axis).collect();
    if _wall_made(face, planes, dims, &end_mills, &others)? {
        return Ok(("made", Value::Null));
    }
    if let Some(gap) = gap {
        return Ok((
            "not_made",
            json!(format!(
                "The gap in front of this face is {} mm wide. No end mill that fits in it reaches the face.",
                fmt_g(py_round(gap, 2))
            )),
        ));
    }
    if !floor_open {
        return Ok((
            "not_made",
            json!("Material covers this face on every side a tool can come from. A 3-axis setup cannot reach it."),
        ));
    }
    Ok((
        "not_made",
        json!(format!("The face is {} mm deep. No end mill that we have or can buy reaches it.", fmt_g(depth))),
    ))
}

// py: backend/app/services/face_check.py::_gap_ahead @ 52f5c1fc29ee
/// The width of the air in front of a square plane: the distance to the nearest plane that faces it back across the
/// air and covers at least half of its area. None: no such plane (an open side).
pub fn _gap_ahead(face: &Value, planes: &[&Value]) -> ScResult<Option<f64>> {
    use crate::milling_setup_plan::{_floor_samples, _plane_covers, _transverse};
    let axis = py_str(get(face, "axis"));
    let side = py_str(or(or(get(face, "outward_side"), get(face, "side")), &json!("")));
    let coordinate = _number(get(face, "coordinate"));
    let first_char: String = side.chars().take(1).collect();
    let Some(coordinate) = coordinate else { return Ok(None) };
    if !XYZ.contains(&axis.as_str()) || !(first_char == "+" || first_char == "-") {
        return Ok(None);
    }
    let sign = if first_char == "+" { 1.0 } else { -1.0 };
    let box_ = get(face, "bbox");
    let (first, second) = _transverse(&axis)?;
    let limits: Vec<Option<f64>> = [first, second]
        .iter()
        .flat_map(|name| ["min", "max"].map(|end| _number(get(box_, &format!("{name}_{end}")))))
        .collect();
    if limits.iter().any(|item| item.is_none()) {
        return Ok(None);
    }
    let l: Vec<f64> = limits.iter().map(|item| item.unwrap()).collect();
    if (l[1] - l[0]) * (l[3] - l[2]) <= 0.0 {
        return Ok(None);
    }
    let area = (l[1] - l[0]) * (l[3] - l[2]);
    let face_has_loops = !items_if_list(get(face, "loops")).is_empty();
    let face_samples = if face_has_loops {
        _floor_samples(face)?
    } else {
        Vec::new()
    };
    let mut nearest: Option<f64> = None;
    let facing = if sign > 0.0 { "-" } else { "+" };
    for plane in planes {
        let other = py_str(or(or(get(plane, "outward_side"), get(plane, "side")), &json!("")));
        if std::ptr::eq(*plane, face)
            || get(plane, "axis").as_str() != Some(axis.as_str())
            || other.chars().take(1).collect::<String>() != facing
        {
            continue;
        }
        let distance = (or_num(_number(get(plane, "coordinate")), Some(0.0)).unwrap() - coordinate) * sign;
        if distance <= CENTRE_TOLERANCE_MM || nearest.map_or(false, |n| distance >= n) {
            continue;
        }
        let other_box = get(plane, "bbox");
        let bounds: Vec<Option<f64>> = [first, second]
            .iter()
            .flat_map(|name| ["min", "max"].map(|end| _number(get(other_box, &format!("{name}_{end}")))))
            .collect();
        if bounds.iter().any(|item| item.is_none()) {
            continue;
        }
        let b: Vec<f64> = bounds.iter().map(|item| item.unwrap()).collect();
        let overlap = py_max2(0.0, py_min2(l[1], b[1]) - py_max2(l[0], b[0]))
            * py_max2(0.0, py_min2(l[3], b[3]) - py_max2(l[2], b[2]));
        if overlap <= 0.0 {
            continue;
        }
        // When both planes carry polygon loops, test actual point-in-polygon overlap rather than
        // rectangular bounding boxes so an outer annular ring (e.g. a rim groove wall) never
        // falsely overlaps a disjoint inner pocket floor (PT-015181). Fall back to the bbox check
        // whenever `_plane_covers` returns `None` (no polygon vertices on the loop records).
        let covers_half = if !face_samples.is_empty() {
            let mut decided = 0usize;
            let mut covered = 0usize;
            for &(u, v) in &face_samples {
                match _plane_covers(plane, u, v)? {
                    Some(true) => {
                        decided += 1;
                        covered += 1;
                    }
                    Some(false) => {
                        decided += 1;
                    }
                    None => {}
                }
            }
            if decided > 0 {
                covered * 2 >= decided
            } else {
                overlap >= 0.5 * area
            }
        } else {
            overlap >= 0.5 * area
        };
        if covers_half {
            nearest = Some(distance);
        }
    }
    Ok(nearest)
}

// py: backend/app/services/face_check.py::_wall_made @ a5259c0ffcff
/// A wall: the side of an end mill along a tool axis of `axes` across the face, open on that side, the wall within
/// the flutes, its far end within the reach below the local part top round the wall (fork PT-008024 F97).
pub fn _wall_made(face: &Value, planes: &[&Value], dims: &Value, end_mills: &[&Value], axes: &[&str]) -> ScResult<bool> {
    let box_ = get(face, "bbox");
    let reach = _max(end_mills.iter().map(|mill| {
        or_num(or_num(_number(get(mill, "reach_mm")), _number(get(mill, "flute_mm"))), Some(0.0)).unwrap()
    }))?;
    let flute = _max(end_mills.iter().map(|mill| or_num(_number(get(mill, "flute_mm")), Some(0.0)).unwrap()))?;
    for other in axes {
        let (low_, high_) = (_number(get(box_, &format!("{other}_min"))), _number(get(box_, &format!("{other}_max"))));
        let (Some(low_), Some(high_)) = (low_, high_) else { continue };
        let span = high_ - low_;
        if span > 2.0 * flute + CENTRE_TOLERANCE_MM {
            continue;
        }
        let mut open_pos = false;
        let mut open_neg = false;
        for sign in [1i64, -1i64] {
            let edge = if sign > 0 { high_ } else { low_ };
            let wall_depth =
                if sign > 0 { _dim(dims, &format!("{other}_max"))? - edge } else { edge - _dim(dims, &format!("{other}_min"))? };
            if !_wall_open(face, other, sign, edge, planes)? {
                continue;
            }
            if sign > 0 {
                open_pos = true;
            } else {
                open_neg = true;
            }
            if span <= flute + CENTRE_TOLERANCE_MM {
                if wall_depth + span <= reach + CENTRE_TOLERANCE_MM {
                    return Ok(true);
                }
                for mill in end_mills {
                    if _local_wall_fits(face, planes, dims, mill, other, sign, wall_depth + span, span)? {
                        return Ok(true);
                    }
                }
            }
        }
        // Two-sided open extruded wall (e.g. a centered sloped gusset plane accessible from both
        // `+X` and `-X` down to its midplane within owned end-mill reach, matching `side_extruded_steps`).
        if open_pos && open_neg {
            let half_h = span * 0.5;
            let mid = (low_ + high_) * 0.5;
            let depth_pos = _dim(dims, &format!("{other}_max"))? - mid;
            let depth_neg = mid - _dim(dims, &format!("{other}_min"))?;
            let max_half_depth = py_max2(depth_pos, depth_neg);
            if half_h <= flute + CENTRE_TOLERANCE_MM
                && max_half_depth <= reach + CENTRE_TOLERANCE_MM
                && end_mills
                    .iter()
                    .any(|m| crate::milling_end_mill_rule::fits(m, half_h, Some(max_half_depth), None))
            {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

// py: backend/app/services/face_check.py::_local_wall_fits @ 72db5d7178a0
/// The end mill cuts the wall with its side from the setup face of `axis` and `sign`: the wall height within its
/// flutes, and the far end of the wall within its reach below the highest part face that looks toward the setup in
/// the circle round the wall, the cutter and its holder (`local_top_depth`).
pub fn _local_wall_fits(
    face: &Value,
    planes: &[&Value],
    dims: &Value,
    mill: &Value,
    axis: &str,
    sign: i64,
    far: f64,
    height: f64,
) -> ScResult<bool> {
    use crate::milling_end_mill_rule::wall_reach;
    use crate::milling_hole_methods::assumed_holder_diameter;
    use crate::milling_setup_plan::{_transverse, local_top_depth};
    let diameter = or_num(_number(get(mill, "diameter_mm")), Some(0.0)).unwrap();
    let reach = or_num(or_num(_number(get(mill, "reach_mm")), _number(get(mill, "flute_mm"))), Some(0.0)).unwrap();
    if diameter <= 0.0 || reach <= 0.0 {
        return Ok(false);
    }
    let wall = wall_reach(mill);
    if (if wall != 0.0 { wall } else { 0.0 }) + CENTRE_TOLERANCE_MM < height {
        return Ok(false);
    }
    let box_ = get(face, "bbox");
    let (first, second) = _transverse(axis)?;
    let limits: Vec<Option<f64>> = [first, second]
        .iter()
        .flat_map(|name| ["min", "max"].map(|end| _number(get(box_, &format!("{name}_{end}")))))
        .collect();
    if limits.iter().any(|item| item.is_none()) {
        return Ok(false);
    }
    let l: Vec<f64> = limits.iter().map(|item| item.unwrap()).collect();
    let recorded = _number(get(mill, "holder_diameter_mm"));
    let holder_diameter = if num_truthy(recorded) { recorded.unwrap() } else { assumed_holder_diameter(diameter) };
    let holder = py_max2(holder_diameter, diameter) / 2.0;
    // math.hypot: the CPython correctly rounded port, not the C library hypot of f64::hypot.
    let radius = py_hypot(l[1] - l[0], l[3] - l[2]) / 2.0 + diameter + holder + HOLDER_CLEARANCE_MM;
    let mut centre = Dict::new();
    centre.insert(first.to_string(), num_f((l[0] + l[1]) / 2.0));
    centre.insert(second.to_string(), num_f((l[2] + l[3]) / 2.0));
    let face_name = format!("{}{}", if sign > 0 { ">" } else { "<" }, axis.to_uppercase());
    let top = local_top_depth(planes, &face_name, dims, &Value::Object(centre), radius, None)?;
    Ok(top.map_or(false, |top| far - top <= reach + CENTRE_TOLERANCE_MM))
}

// py: backend/app/services/face_check.py::_square @ 56c3c170e816
/// The plane's normal is along its axis. The feature finder gives a plane at an angle the axis nearest to its
/// normal, or "z" (#683).
pub fn _square(face: &Value) -> bool {
    if get(face, "normal").is_null() {
        return true;
    }
    match (_cardinal(get(face, "normal")), get(face, "axis")) {
        (None, Value::Null) => true,
        (Some(axis), Value::String(named)) => axis == named,
        _ => false,
    }
}

// py: backend/app/services/face_check.py::_wall_open @ 0c4a0f6c6ddd
/// No plane beyond the wall along the tool axis `direction` covers the line of the wall (the tool comes in there).
pub fn _wall_open(face: &Value, direction: &str, sign: i64, edge: f64, planes: &[&Value]) -> ScResult<bool> {
    use crate::milling_setup_plan::{_plane_covers, _transverse};
    let box_ = get(face, "bbox");
    let (first, second) = _transverse(direction)?;
    let limits: Vec<Option<f64>> = [first, second]
        .iter()
        .flat_map(|name| ["min", "max"].map(|side| _number(get(box_, &format!("{name}_{side}")))))
        .collect();
    if limits.iter().any(|item| item.is_none()) {
        return Ok(true);
    }
    let l: Vec<f64> = limits.iter().map(|item| item.unwrap()).collect();
    let samples: Vec<(f64, f64)> =
        (1..4).map(|i| (l[0] + (l[1] - l[0]) * i as f64 / 4.0, l[2] + (l[3] - l[2]) * i as f64 / 4.0)).collect();
    let beyond: Vec<&Value> = planes
        .iter()
        .copied()
        .filter(|plane| {
            !std::ptr::eq(*plane, face)
                && get(plane, "axis").as_str() == Some(direction)
                && (or_num(_number(get(plane, "coordinate")), Some(0.0)).unwrap() - edge) * sign as f64 > CENTRE_TOLERANCE_MM
        })
        .collect();
    for (u, v) in samples {
        let mut covered = false;
        for plane in &beyond {
            if _plane_covers(plane, u, v)? == Some(true) {
                covered = true;
                break;
            }
        }
        if !covered {
            return Ok(true);
        }
    }
    Ok(false)
}

// py: backend/app/services/face_check.py::_cylinder_row @ 5d45940ba108
/// (status, reason).
pub fn _cylinder_row(face: &Value, end_mills: &[&Value]) -> (&'static str, Value) {
    _cylinder_row_with_dims(face, &NONE, end_mills)
}

/// Evaluate transverse ball-nose milling for an open internal semi-cylindrical groove
/// (`<= 190°` span, open normal to an unobstructed cardinal face via `groove_open_side`, d2o#2321).
/// Returns `Some(("made" | "not_made", reason))` when the face is open normal to a cardinal face or
/// credited by a ready open-face ball-milled `semi_cylindrical_groove` op and a ball end mill reaches it;
/// returns `None` to fall back to axial evaluation when axial end milling should be checked.
pub fn _open_groove_ball_row(
    face: &Value,
    dims: &Value,
    all_part_faces: &[Value],
    ball_end_mills: &[&Value],
    ready_groove_op: Option<&Value>,
) -> Option<(&'static str, Value)> {
    if get_str(face, "material_side") != Some("internal") {
        return None;
    }
    let radius = or_num(
        _number(get(get(face, "analytic_geometry"), "radius_mm")),
        Some(or_num(_number(get(face, "diameter")), Some(0.0)).unwrap() / 2.0),
    )
    .unwrap();
    if radius <= 0.0 {
        return None;
    }
    let open_approach = crate::milling_setup_plan::groove_open_approach(face, all_part_faces, dims)
        .ok()
        .flatten();
    let op_is_ball = ready_groove_op.map_or(false, |op| {
        let params = get(op, "params");
        get_str(params, "approach") == Some("open_face_ball_mill")
            || get_str(params, "method") == Some("ball_end_mill")
            || get_str(get(params, "tool"), "category") == Some("ball_end_mill")
    });
    let required_reach = match (&open_approach, ready_groove_op) {
        (Some((_, depth)), _) => *depth,
        (None, Some(op)) if op_is_ball => {
            _number(get(get(op, "params"), "depth")).unwrap_or(radius)
        }
        _ => return None,
    };
    // Collect candidate ball-nose cutters: from shop/catalogue `ball_end_mills`, plus the ready
    // op's validated tool when `milling_cutters` was omitted.
    let mut candidates: Vec<&Value> = ball_end_mills.to_vec();
    if candidates.is_empty() {
        if let Some(op) = ready_groove_op {
            let tool = get(get(op, "params"), "tool");
            if is_dict(tool) && _number(get(tool, "diameter_mm")).map_or(false, |d| d > 0.0) {
                candidates.push(tool);
            }
        }
    }
    let fitting_balls: Vec<&Value> = candidates
        .into_iter()
        .filter(|ball| _number(get(ball, "diameter_mm")).map_or(false, |d| d / 2.0 <= radius + 1e-6))
        .collect();
    let any_reaches = fitting_balls.iter().any(|ball| {
        let reach = crate::milling_end_mill_rule::reach(ball);
        let flute = crate::milling_end_mill_rule::flute(ball);
        match (reach, flute) {
            (None, None) => true,
            _ => {
                let best_r = reach.or(flute).unwrap_or(0.0);
                best_r + crate::milling_end_mill_rule::TOLERANCE_MM >= required_reach
            }
        }
    });
    if any_reaches {
        Some(("made", Value::Null))
    } else {
        None
    }
}

/// Evaluate a cardinal cylinder against both cutter radius (`d/2 <= R`) and axial reach along the cylinder axis.
/// An internal fillet whose axial depth exceeds the reach of every available cutter with `d <= 2R` (e.g. an R2 mm
/// fillet 70 mm deep when the longest Ø4 mm end mill reaches 25 mm) is flagged `"not_made"` instead of passing
/// purely because a short Ø1 mm cutter exists.
pub fn _cylinder_row_with_dims(face: &Value, dims: &Value, end_mills: &[&Value]) -> (&'static str, Value) {
    let Some(axis) = _cardinal(get(face, "axis")) else {
        return ("not_made", json!("The round face is not parallel to a machine axis."));
    };
    if get_str(face, "material_side") != Some("internal") {
        return if !end_mills.is_empty() {
            ("made", Value::Null)
        } else {
            ("not_made", json!("No end mill that we have or can buy."))
        };
    }
    let ball_mills: Vec<&Value> = end_mills
        .iter()
        .copied()
        .filter(|cutter| {
            let cat = get_str(cutter, "category");
            cat == Some("ball_end_mill")
                || (cat == Some("end_mill")
                    && get_str(cutter, "end_type").map_or(false, |e| e.eq_ignore_ascii_case("ball")))
        })
        .collect();
    if !ball_mills.is_empty() {
        if let Some(res) = _open_groove_ball_row(face, dims, &[], &ball_mills, None) {
            return res;
        }
    }
    let radius = or_num(
        _number(get(get(face, "analytic_geometry"), "radius_mm")),
        Some(or_num(_number(get(face, "diameter")), Some(0.0)).unwrap() / 2.0),
    )
    .unwrap();
    // `_cutters` keeps only mills with a diameter above zero, so each diameter is a number.
    let smallest = end_mills
        .iter()
        .map(|mill| _number(get(mill, "diameter_mm")).unwrap_or(0.0) / 2.0)
        .fold(None, |acc: Option<f64>, item| Some(acc.map_or(item, |a| py_min2(a, item))));
    let Some(smallest) = smallest else {
        return ("not_made", json!("No end mill that we have or can buy."));
    };
    if radius + 1e-6 < smallest {
        return (
            "not_made",
            json!(format!(
                "The inside radius is {} mm. The smallest end mill that we have or can buy is Ø{} mm.",
                fmt_g(radius),
                fmt_g(2.0 * smallest)
            )),
        );
    }
    // Check axial reach along the cylinder axis when part bbox and face bbox are available.
    let fbox = get(face, "bbox");
    let min_key = format!("{axis}_min");
    let max_key = format!("{axis}_max");
    if let (Some(ax_min), Some(ax_max), Some(dim_min), Some(dim_max)) = (
        _number(get(fbox, &min_key)),
        _number(get(fbox, &max_key)),
        _number(get(dims, &min_key)),
        _number(get(dims, &max_key)),
    ) {
        let cyl_len = (ax_max - ax_min).abs();
        let part_span = (dim_max - dim_min).abs();
        if cyl_len > 0.1 && part_span > 0.1 {
            let depth_pos = (dim_max - ax_min).abs();
            let depth_neg = (ax_max - dim_min).abs();
            let through_both = depth_pos <= cyl_len + 0.5 && depth_neg <= cyl_len + 0.5;
            let required_reach = if through_both {
                cyl_len / 2.0 + 1.0
            } else {
                py_min2(depth_pos, depth_neg)
            };
            let fitting_mills: Vec<&Value> = end_mills
                .iter()
                .copied()
                .filter(|mill| _number(get(mill, "diameter_mm")).map_or(false, |d| d / 2.0 <= radius + 1e-6))
                .collect();
            let any_reaches = fitting_mills.iter().any(|mill| {
                let reach = crate::milling_end_mill_rule::reach(mill);
                let flute = crate::milling_end_mill_rule::flute(mill);
                match (reach, flute) {
                    // Minimal test fixtures with only `diameter_mm` stay unconstrained.
                    (None, None) => true,
                    _ => {
                        let best_r = reach.or(flute).unwrap_or(0.0);
                        best_r + crate::milling_end_mill_rule::TOLERANCE_MM >= required_reach
                    }
                }
            });
            if !any_reaches && !fitting_mills.is_empty() {
                return (
                    "not_made",
                    json!(format!(
                        "The R{} mm inside fillet is {} mm deep along its axis. No Ø{} mm or smaller end mill that we have or can buy reaches it.",
                        fmt_g(py_round(radius, 2)),
                        fmt_g(py_round(required_reach, 1)),
                        fmt_g(py_round(2.0 * radius, 2))
                    )),
                );
            }
        }
    }
    ("made", Value::Null)
}

/// Evaluate a strictly vertical 2D extruded/ruled spline outer-profile wall against real end-mill
/// diameter (`diameter_mm / 2 <= concave_radius_mm`) and flute/wall reach (single-sided or two-sided).
pub fn _extruded_wall_row(
    face: &Value,
    info: &Value,
    dims: &Value,
    end_mills: &[&Value],
) -> ScResult<(&'static str, Value)> {
    if end_mills.is_empty() {
        return Ok(("not_made", json!("No end mill that we have or can buy.")));
    }
    let axis = _cardinal(get(info, "axis")).unwrap_or("z");
    let concave_r = _number(get(info, "concave_radius_mm")).filter(|&r| r > 0.0);
    let fitting_mills: Vec<&Value> = match concave_r {
        Some(r) => end_mills
            .iter()
            .copied()
            .filter(|mill| _number(get(mill, "diameter_mm")).map_or(false, |d| d / 2.0 <= r + 1e-6))
            .collect(),
        None => end_mills.to_vec(),
    };
    if fitting_mills.is_empty() {
        let smallest_d = end_mills
            .iter()
            .filter_map(|mill| _number(get(mill, "diameter_mm")))
            .reduce(py_min2)
            .unwrap_or(0.0);
        let r = concave_r.unwrap_or(0.0);
        return Ok((
            "not_made",
            json!(format!(
                "The concave profile radius is R{} mm. The smallest end mill that we have or can buy is Ø{} mm.",
                fmt_g(py_round(r, 3)),
                fmt_g(smallest_d)
            )),
        ));
    }
    let face_box = get(face, "bbox");
    let low = _number(get(face_box, &format!("{axis}_min"))).or_else(|| _number(get(dims, &format!("{axis}_min"))));
    let high = _number(get(face_box, &format!("{axis}_max"))).or_else(|| _number(get(dims, &format!("{axis}_max"))));
    let height = match (low, high) {
        (Some(lo), Some(hi)) => py_max2(hi - lo, 0.0),
        _ => 0.0,
    };
    if height > 0.0 {
        let half_required = height / 2.0 + crate::machining_plan::PROFILE_OVERLAP_MM;
        let reaches = fitting_mills.iter().any(|mill| {
            let reach = crate::milling_end_mill_rule::wall_reach(mill);
            reach + CENTRE_TOLERANCE_MM >= height || reach + CENTRE_TOLERANCE_MM >= half_required
        });
        if !reaches {
            return Ok((
                "not_made",
                json!(crate::milling_end_mill_rule::reason(
                    py_round(height, 3),
                    None,
                    concave_r.map(|r| 2.0 * r),
                    false,
                )),
            ));
        }
    }
    Ok(("made", Value::Null))
}

// py: backend/app/services/face_check.py::_face_words @ 0e527d32abc5
/// The face in the customer's words: "flat face that faces down", "round face", ...
pub fn _face_words(face: Option<&Value>) -> String {
    let face = face.unwrap_or(&NONE);
    let kind = py_str(or(get(face, "type"), &json!("")));
    if kind == "plane" {
        let side = py_str(or(or(get(face, "outward_side"), get(face, "side")), &json!("")));
        if side == "+Z" || side == "-Z" {
            return format!("flat face that faces {}", if side == "+Z" { "up" } else { "down" });
        }
        return "flat face on a side of the part".to_string();
    }
    if kind == "cylinder" {
        return "round face".to_string();
    }
    "face".to_string()
}

// py: backend/app/services/face_check.py::_named_step @ 338b5b1556d8
/// A milled face that the rule makes: the plan step that makes it, the stock surface, or not made when no step of
/// the plan makes it (a face with no edge data keeps the rule's verdict). (by, operation, status, reason).
/// Python default: `face=None`.
pub fn _named_step(
    face_id: &str,
    by: &str,
    status: &'static str,
    reason: Value,
    steps: &Dict,
    testable: &IndexSet<String>,
    strict: bool,
    stock: &str,
    face: Option<&Value>,
) -> (String, Value, &'static str, Value) {
    if status != "made" {
        return (by.to_string(), Value::Null, status, reason);
    }
    let step = steps.get(face_id).unwrap_or(&NONE);
    if step.as_str() == Some(stock) {
        return ("stock".to_string(), Value::Null, "made", Value::Null);
    }
    if truthy(step) {
        return (by.to_string(), step.clone(), "made", Value::Null);
    }
    if strict && testable.contains(face_id) {
        return (
            by.to_string(),
            Value::Null,
            "not_made",
            json!(format!("We cannot reach this {} with a cutter from any side of the part. {}", _face_words(face), NO_STEP)),
        );
    }
    (by.to_string(), Value::Null, status, reason)
}

// py: backend/app/services/face_check.py::face_check @ d0019170a28c
/// Each face of the part and the operation that makes it. `part`: the part record (`machining_geometry_for_node`);
/// `plan`: the machining route plan of the part (its dict). Python defaults: `milling_cutters=None`,
/// `stock_volume_mm3=None`.
/// `milling_cutters`: a plain list or an `OwnedCutters` (its cost context goes to the hole methods), see `CutterList`.
pub fn face_check<'c, C: Into<CutterList<'c>>>(
    part: &Value,
    plan: &Value,
    milling_cutters: Option<C>,
    stock_volume_mm3: Option<f64>,
) -> ScResult<Value> {
    let cutter_list: Option<CutterList<'c>> = milling_cutters.map(Into::into);
    let milling_cutters: Option<&[Value]> = cutter_list.map(|cutters| cutters.items());
    use crate::face_steps::{face_step_names, STOCK};
    let started = MonotonicTimer::now();
    let faces: Vec<&Value> =
        items_if_list(get(part, "faces")).iter().filter(|face| is_dict(face) && truthy(get(face, "id"))).collect();
    let box_ = get(part, "bounding_box");
    let mut dims_map = Dict::new();
    for key in XYZ {
        for side in ["min", "max"] {
            let name = format!("{key}_{side}");
            dims_map.insert(name.clone(), num_f(or_num(_number(get(box_, &name)), Some(0.0)).unwrap()));
        }
    }
    let dims = Value::Object(dims_map);
    let axis = _turning_axis(plan);
    let centre = _turning_centre(plan, part, axis)?;
    let operations = as_list(get(plan, "operations"));
    let turning_operation = operations
        .iter()
        .find(|operation| get(operation, "operation_type").as_str().map_or(false, |k| k.starts_with("turn_")))
        .map(|operation| get(operation, "id").clone())
        .unwrap_or(Value::Null);
    let planes: Vec<&Value> = faces
        .iter()
        .copied()
        .filter(|face| {
            get_str(face, "type") == Some("plane")
                && str_in(get(face, "axis"), &XYZ)
                && _square(face)
                && _number(get(face, "coordinate")).is_some()
        })
        .collect();
    let end_mills = _cutters(milling_cutters, "end_mill");
    let ball_end_mills: Vec<&Value> = milling_cutters
        .unwrap_or(&[])
        .iter()
        .filter(|cutter| {
            let cat = get_str(cutter, "category");
            let is_ball = cat == Some("ball_end_mill")
                || (cat == Some("end_mill")
                    && get_str(cutter, "end_type").map_or(false, |e| e.eq_ignore_ascii_case("ball")));
            is_ball && or_num(_number(get(cutter, "diameter_mm")), Some(0.0)).unwrap() > 0.0
        })
        .collect();
    let mut ready_groove_faces: IndexMap<String, &Value> = IndexMap::new();
    for operation in operations {
        if get_str(operation, "operation_type") == Some("semi_cylindrical_groove")
            && get_str(operation, "status").unwrap_or("ready") == "ready"
        {
            for fid in as_list(get(get(operation, "params"), "source_face_ids")) {
                if truthy(fid) {
                    ready_groove_faces.entry(py_str(fid)).or_insert(operation);
                }
            }
        }
    }
    let (holes, countersinks) = _plan_items(plan, cutter_list)?;
    let coverage = get(plan, "coverage");
    let mut unreachable_holes: IndexMap<String, String> = IndexMap::new();
    for item in items_if_list(get(get(coverage, "setup_plan"), "unreachable")) {
        if is_dict(item) && truthy(get(item, "id")) && truthy(get(item, "reason")) {
            unreachable_holes.insert(py_str(get(item, "id")), py_str(get(item, "reason")));
        }
    }
    let mut hole_faces: IndexMap<String, Value> = IndexMap::new();
    let mut hole_reasons: IndexMap<String, String> = IndexMap::new();
    let all_part_faces = as_list(get(part, "faces"));
    for hole in items_if_list(get(part, "holes")) {
        if !is_dict(hole) {
            continue;
        }
        let key = py_str(or(or(get(hole, "feature_id"), get(hole, "id")), &json!("")));
        let source = get(hole, "source_face_ids");
        let ids: Vec<Value> = if truthy(source) { as_list(source).to_vec() } else { vec![get(hole, "face_id").clone()] };
        let is_angled_hole = !get(hole, "axis").is_null() && _cardinal(get(hole, "axis")).is_none();
        let mut hole_reason = unreachable_holes.get(&key).cloned();
        let mut any_planned = false;
        for face_id in &ids {
            if !truthy(face_id) {
                continue;
            }
            let fid = py_str(face_id);
            let lookup = if key.is_empty() { fid.as_str() } else { key.as_str() };
            let planned = holes.get(lookup).cloned().unwrap_or(Value::Null);
            if !planned.is_null() {
                any_planned = true;
            }
            hole_faces.insert(fid.clone(), planned.clone());
            if let Some(reason) = unreachable_holes.get(&fid) {
                hole_reason.get_or_insert_with(|| reason.clone());
                hole_reasons.insert(fid.clone(), reason.clone());
            } else if let Some(reason) = unreachable_holes.get(&key) {
                hole_reasons.insert(fid.clone(), reason.clone());
            } else if planned.is_null() && is_angled_hole {
                let reason = "The hole axis is not parallel to a machine axis. A 3-axis setup cannot drill it.".to_string();
                hole_reason.get_or_insert_with(|| reason.clone());
                hole_reasons.insert(fid.clone(), reason);
            }
        }
        // Flat counterbore floors and internal shoulders of an UNPLANNED angled hole belong to
        // that hole (not to 3D surface finishing), so they inherit its hole status and reason.
        // Planned angled holes map their floors below via `holes.values()` with `floor_face: true`.
        if is_angled_hole && !any_planned {
            let floor_reason = hole_reason.unwrap_or_else(|| {
                "The hole axis is not parallel to a machine axis. A 3-axis setup cannot drill it.".to_string()
            });
            for floor_fid in crate::hole_floors::angled_hole_floor_faces(all_part_faces, hole) {
                hole_faces.entry(floor_fid.clone()).or_insert(Value::Null);
                hole_reasons.entry(floor_fid).or_insert_with(|| floor_reason.clone());
            }
        }
    }
    // The flat floor of a blind hole or a counterbore is made by the hole step (d2o#1350, services/hole_floors.py).
    for item in holes.values() {
        for face_id in as_list(get(item, "floor_face_ids")) {
            hole_faces.insert(py_str(face_id), _merged(item, vec![("floor_face", json!(true))]));
        }
    }
    // Also register promoted holes and absorbed coaxial through-hole segments planned directly in
    // `plan["operations"]` even when legacy `part["holes"]` splits them into separate entries
    // (e.g. a >=270° cross-hole-interrupted blind drill promoted from `cylindrical_grooves`, d2o#2303,
    // or a split coaxial through cross-hole like PT-009010 F2+F5, d2o#2307).
    for (key, item) in &holes {
        let src = get(item, "source_face_ids");
        if truthy(src) {
            for fid in as_list(src) {
                if truthy(fid) {
                    let fid_str = py_str(fid);
                    if hole_faces.get(&fid_str).is_none_or(Value::is_null) {
                        hole_faces.insert(fid_str, item.clone());
                    }
                }
            }
        } else if hole_faces.get(key).is_none_or(Value::is_null) {
            hole_faces.insert(key.clone(), item.clone());
        }
    }
    // The walls and end planes of a shape that milling cuts after turning (a hex, flats, an offset disc, #1350).
    let mut profile_faces: IndexMap<String, (Value, Value, Value)> = IndexMap::new();
    for operation in operations {
        if get_str(operation, "operation_type") == Some("turned_profile") {
            for face in as_list(get(operation, "feature_ids")) {
                profile_faces.insert(
                    py_str(face),
                    (
                        get(operation, "id").clone(),
                        get(operation, "status").clone(),
                        get(operation, "coverage_note").clone(),
                    ),
                );
            }
        }
    }
    let mut countersink_faces: IndexSet<String> = countersinks.keys().cloned().collect();
    for item in items_if_list(get(part, "countersinks")) {
        if is_dict(item) {
            for face in countersink_face_names(item) {
                countersink_faces.insert(face);
            }
        }
    }
    // The faces of an outer edge break: the corner-rounding or chamfer mill of its step makes them (d2o#1604).
    let mut edge_faces: IndexMap<String, &Value> = IndexMap::new();
    for operation in operations {
        if get_str(operation, "operation_type") == Some("edge_break") {
            for face in as_list(get(operation, "feature_ids")) {
                edge_faces.insert(py_str(face), operation);
            }
        }
    }
    // The skins and the profile walls of a laser blank: the laser step before milling makes them (d2o#1600).
    let laser_faces = _str_set(get(coverage, "laser_faces"));
    // Customer-marked "Leave as-supplied" faces: intentionally left unmachined on raw stock.
    let as_supplied_faces = _str_set(get(coverage, "as_supplied_faces"));
    // The faces of revolution about the turning axis that the record names "freeform" (d2o#1707).
    let turned_faces = _str_set(get(coverage, "turned_faces"));
    // Strictly vertical 2D extruded/ruled spline outer-profile walls side-milled by finish_envelope.
    let extruded_faces = get(coverage, "extruded_profile_faces");
    // Real analytic kinds of non-planar faces (including small horizontal wall-to-floor torus fillets).
    let surface_kinds = get(coverage, "surface_kinds");
    // The faces of the EDM features that an EDM step of the route cuts after milling or turning (d2o#2192).
    let edm_faces = _str_set(get(coverage, "edm_faces"));
    // The method of each EDM face (wire or sinker EDM); a plan with no methods: wire EDM.
    let edm_methods = get(coverage, "edm_face_methods");
    // CAD-modeled 3D helical screw-thread faces (flanks, crests, roots, termination caps): cut by
    // tapping or thread milling rather than 3D ball surfacing or Sinker EDM (PT-015181).
    let modeled_thread_faces = _str_set(get(coverage, "modeled_thread_faces"));
    // The faces that only a ball end mill makes (d2o#1440): every step that lists a face must be made.
    let mut surface_faces: IndexMap<String, Vec<&Value>> = IndexMap::new();
    for operation in operations {
        if get_str(operation, "operation_type") == Some("surface_finish") {
            for face in as_list(get(operation, "feature_ids")) {
                surface_faces.entry(py_str(face)).or_default().push(operation);
            }
        }
    }
    // The step that makes each plane and round face (face_steps): a milled face with edge data and no step is not
    // made, on a milling plan from a block or plate (not after turning, whose lathe faces the lathe makes).
    let (named_steps, testable) = face_step_names(part, plan)?;
    let strict = axis.is_none() && get(get(plan, "stock"), "stock_form").as_str() != Some("round_bar");
    let mut planned_setup_axes: IndexSet<&'static str> = IndexSet::new();
    for operation in operations {
        if get_str(operation, "status").unwrap_or("ready") != "ready" {
            continue;
        }
        if let Some((setup_axis, _)) = crate::face_steps::_selector(get(get(operation, "params"), "face_selector")) {
            planned_setup_axes.insert(setup_axis);
        }
    }
    let mut effective_holes: Vec<Value> = as_list(get(part, "holes")).to_vec();
    {
        let mut known_hole_fids: IndexSet<String> = IndexSet::new();
        for h in &effective_holes {
            if let Some(fid) = get_str(h, "face_id").filter(|s| !s.is_empty()) {
                known_hole_fids.insert(fid.to_string());
            }
            for s in as_list(get(h, "source_face_ids")) {
                if truthy(s) {
                    known_hole_fids.insert(py_str(s));
                }
            }
        }
        for face in &faces {
            let fid = py_str(get(face, "id"));
            if !hole_faces.contains_key(&fid) || known_hole_fids.contains(&fid) {
                continue;
            }
            if get_str(face, "type") != Some("cylinder") {
                continue;
            }
            let d = _number(get(get(face, "analytic_geometry"), "radius_mm"))
                .map(|r| r * 2.0)
                .or_else(|| _number(get(face, "diameter")));
            if let Some(d) = d.filter(|v| *v > 0.0) {
                effective_holes.push(json!({
                    "id": fid,
                    "face_id": fid,
                    "source_face_ids": [fid],
                    "diameter": num_f(d),
                    "axis": get(face, "axis"),
                    "center": get(face, "center"),
                }));
                known_hole_fids.insert(fid);
            }
        }
    }
    let mut rows: Vec<Value> = Vec::new();
    for face in &faces {
        let face = *face;
        let face_id = py_str(_item(face, "id")?);
        let kind = py_str(or(get(face, "type"), &json!("")));
        let mut by: Value = Value::Null;
        let mut operation: Value = Value::Null;
        let mut reason: Value = Value::Null;
        let mut status: &'static str;
        if as_supplied_faces.contains(&face_id) {
            by = json!("as_supplied");
            status = "made";
        } else if edm_faces.contains(&face_id) {
            let method = get(edm_methods, &face_id);
            by = json!(if truthy(method) { py_str(method) } else { "wire_edm".to_string() });
            status = "made";
        } else if modeled_thread_faces.contains(&face_id) {
            by = json!("thread");
            status = "made";
        } else if axis.is_some() && (turned_faces.contains(&face_id) || _on_axis(face, axis.unwrap(), &centre)) {
            by = json!("turning");
            operation = turning_operation.clone();
            status = "made";
        } else if let Some(step) = edge_faces.get(&face_id) {
            by = json!("edge_break");
            operation = get(step, "id").clone();
            status = if get_str(step, "status") == Some("ready") && truthy(get(get(step, "params"), "tool")) {
                "made"
            } else {
                "not_made"
            };
            reason = if status == "made" {
                Value::Null
            } else if truthy(get(step, "coverage_note")) {
                get(step, "coverage_note").clone()
            } else {
                json!("No mill for this edge that we have or can buy.")
            };
        } else if laser_faces.contains(&face_id) {
            by = json!("laser");
            status = "made";
        } else if let Some((profile_operation, profile_status, profile_note)) = profile_faces.get(&face_id) {
            by = json!("milling");
            operation = profile_operation.clone();
            status = if profile_status.as_str() == Some("ready") { "made" } else { "not_made" };
            reason = if status == "made" {
                Value::Null
            } else if truthy(profile_note) {
                profile_note.clone()
            } else {
                json!("We cannot reach this shape from an end of the part or from its side.")
            };
        } else if let Some(planned) = hole_faces.get(&face_id).filter(|p| {
            !p.is_null()
                || hole_reasons.contains_key(&face_id)
                || (!truthy(named_steps.get(&face_id).unwrap_or(&NONE))
                    && !(countersinks.contains_key(&face_id) && !surface_faces.contains_key(&face_id)))
        }) {
            by = json!("hole");
            let (s, o, r) = _hole_row(face, Some(planned), hole_reasons.get(&face_id).map(String::as_str))?;
            status = s;
            operation = o;
            reason = r;
        } else if countersink_faces.contains(&face_id) && !surface_faces.contains_key(&face_id) {
            // A cone of a surface step is on no hole axis (d2o#1440): an old record that names it a countersink is
            // wrong. Likewise, a blind drill-point cone of a planned hole that legacy extraction tagged as an
            // inferred countersink (d2o#2303, PT-009979 F16) is cut by its hole's drill, not a chamfer mill.
            let missing = json!({"operation_id": null, "ready": false});
            let item = match countersinks.get(&face_id) {
                Some(item) if truthy(item) => item,
                _ => &missing,
            };
            let part_faces = as_list(get(part, "faces"));
            let (point_hole, point_role) = if _item(item, "operation_id")?.is_null() {
                _hole_cone_in(face, &effective_holes, part_faces)?
            } else {
                (None, None)
            };
            if point_role == Some("point") {
                let hole = point_hole.unwrap();
                let hole_fid = if truthy(get(hole, "face_id")) { Some(py_str(get(hole, "face_id"))) } else { None };
                let planned = hole_fid.as_ref().and_then(|fid| hole_faces.get(fid));
                by = json!("hole");
                let face_with_diameter = json!({"diameter": get(hole, "diameter")});
                let (s, o, r) = _hole_row(
                    &face_with_diameter,
                    planned,
                    hole_fid.as_ref().and_then(|fid| hole_reasons.get(fid)).map(String::as_str),
                )?;
                status = s;
                operation = o;
                reason = r;
            } else {
                by = json!("countersink");
                operation = _item(item, "operation_id")?.clone();
                status = if truthy(get(item, "tool")) && truthy(_item(item, "ready")?) { "made" } else { "not_made" };
                if status != "made" {
                    let mut hole: Option<&Value> = None;
                    for entry in &effective_holes {
                        if is_dict(entry) && _hole_cone_in(face, std::slice::from_ref(entry), part_faces)?.0.is_some() {
                            hole = Some(entry);
                            break;
                        }
                    }
                    let planned_later = _item(item, "operation_id")?.is_null()
                        && hole.map_or(false, truthy)
                        && _countersink_fit(face, hole.unwrap(), milling_cutters)?;
                    reason = json!(if planned_later {
                        "The countersink step is not planned yet."
                    } else {
                        "No chamfer mill for this countersink that we have or can buy."
                    });
                }
            }
        } else if kind == "cone" && !surface_faces.contains_key(&face_id) && {
            let found = _hole_cone_in(face, &effective_holes, as_list(get(part, "faces")))?;
            found.0.is_some()
        } {
            // (An outside taper on a hole axis is a surface step's face, d2o#1440.)
            let (hole, role) = _hole_cone_in(face, &effective_holes, as_list(get(part, "faces")))?;
            let hole = hole.unwrap();
            let hole_fid = if truthy(get(hole, "face_id")) { Some(py_str(get(hole, "face_id"))) } else { None };
            let planned = hole_fid.as_ref().and_then(|fid| hole_faces.get(fid));
            if role == Some("point") {
                by = json!("hole");
                // `_hole_row` reads only the diameter of the face: the hole's diameter here.
                let face_with_diameter = json!({"diameter": get(hole, "diameter")});
                let (s, o, r) = _hole_row(
                    &face_with_diameter,
                    planned,
                    hole_fid.as_ref().and_then(|fid| hole_reasons.get(fid)).map(String::as_str),
                )?;
                status = s;
                operation = o;
                reason = r;
            } else {
                by = json!("countersink");
                let fits = _countersink_fit(face, hole, milling_cutters)?;
                status = "not_made";
                reason = json!(if fits {
                    "The chamfer at this hole entry is not planned yet."
                } else {
                    "No chamfer mill for this hole entry that we have or can buy."
                });
            }
        } else if kind == "plane" {
            let (s, r) = _plane_row(face, &planes, &dims, &end_mills)?;
            let (b, o, mut s, mut r) = _named_step(&face_id, "milling", s, r, &named_steps, &testable, strict, STOCK, Some(face));
            // An angled plane cannot be marked "made" solely from theoretical `_wall_made` reach along
            // an axis that has no planned setup and no step claiming it (PT-008673: 32.9° gusset face F28).
            if s == "made" && o.is_null() && b != "stock" && !_square(face) && !planned_setup_axes.is_empty() {
                let normal = _vector(get(face, "normal")).unwrap_or([0.0, 0.0, 0.0]);
                let across = ACROSS();
                let along_planned = XYZ
                    .iter()
                    .enumerate()
                    .any(|(idx, axis_key)| normal[idx].abs() <= across && planned_setup_axes.contains(*axis_key));
                if !along_planned {
                    s = "not_made";
                    r = json!(format!(
                        "We cannot reach this angled plane from any planned setup of this part. {}",
                        NO_STEP
                    ));
                }
            }
            by = json!(b);
            operation = o;
            status = s;
            reason = r;
        } else if kind == "cylinder" {
            let (s, r) = match _open_groove_ball_row(
                face,
                &dims,
                all_part_faces,
                &ball_end_mills,
                ready_groove_faces.get(&face_id).copied(),
            ) {
                Some(res) => res,
                None => _cylinder_row_with_dims(face, &dims, &end_mills),
            };
            let (b, o, s, r) = _named_step(&face_id, "milling", s, r, &named_steps, &testable, strict, STOCK, Some(face));
            by = json!(b);
            operation = o;
            status = s;
            reason = r;
        } else if let Some(info) = as_dict(extruded_faces).and_then(|map| map.get(&face_id)) {
            let (s, r) = _extruded_wall_row(face, info, &dims, &end_mills)?;
            let (b, o, s, r) = _named_step(&face_id, "milling", s, r, &named_steps, &testable, strict, STOCK, Some(face));
            by = json!(b);
            operation = o;
            status = s;
            reason = r;
        } else if let Some(sk) = as_dict(surface_kinds)
            .and_then(|map| map.get(&face_id))
            .filter(|v| get(v, "wall_to_floor_fillet") == &json!(true))
        {
            // Small horizontal wall-to-floor torus fillet (e.g. R0.2 bore floor corner): formed by
            // a flat or corner-radius end mill (corner_radius_mm <= minor_radius_mm), not 3D ball
            // surfacing or Sinker EDM.
            let minor_r = _number(get(sk, "minor_radius_mm")).unwrap_or(0.0);
            let corner_fits = end_mills.is_empty()
                || end_mills.iter().any(|mill| {
                    let cr = _number(get(mill, "corner_radius_mm")).unwrap_or(0.0).max(0.0);
                    cr <= minor_r + 1e-6
                });
            by = json!("milling");
            if corner_fits {
                status = "made";
                reason = Value::Null;
            } else {
                status = "not_made";
                reason = json!(format!(
                    "No end mill corner radius fits the R{} mm wall-to-floor fillet.",
                    sc_py::py_format("g", minor_r).unwrap_or_else(|_| minor_r.to_string())
                ));
            }
        } else {
            status = "not_made";
            reason = json!(format!(
                "We have no rule yet to make this {} face.",
                if kind.is_empty() { "free-form" } else { kind.as_str() }
            ));
        }
        if status != "made" && (by.is_null() || by.as_str() == Some("milling")) {
            if let Some(steps) = surface_faces.get(&face_id) {
                let missing = steps
                    .iter()
                    .find(|step| get_str(step, "status") != Some("ready") || !truthy(get(get(step, "params"), "tool")));
                by = json!("surface");
                operation = get(missing.copied().unwrap_or(steps[0]), "id").clone();
                status = if missing.is_some() { "not_made" } else { "made" };
                reason = match missing {
                    Some(step) if truthy(get(step, "coverage_note")) => get(step, "coverage_note").clone(),
                    Some(_) => json!("No ball end mill for this face that we have or can buy."),
                    None => Value::Null,
                };
            }
        }
        let mut row = Dict::new();
        row.insert("id".into(), json!(face_id));
        row.insert("type".into(), json!(kind));
        row.insert("by".into(), by);
        row.insert("operation_id".into(), operation);
        row.insert("status".into(), json!(status));
        if truthy(&reason) {
            row.insert("reason".into(), reason);
        }
        rows.push(Value::Object(row));
    }
    let not_made: Vec<&Value> = rows.iter().filter(|row| get_str(row, "status") != Some("made")).collect();
    let part_volume = _number(get(part, "volume"));
    let mut reasons: Vec<Value> = Vec::new();
    for row in &not_made {
        let reason = get(row, "reason");
        if truthy(reason) && !reasons.iter().any(|item| py_eq(item, reason)) {
            reasons.push(reason.clone());
        }
    }
    let mut out = Dict::new();
    out.insert("schema_version".into(), json!(SCHEMA));
    out.insert("status".into(), json!(if !rows.is_empty() && not_made.is_empty() { "made" } else { "not_made" }));
    out.insert("faces".into(), json!(rows.len()));
    out.insert("made".into(), json!(rows.len() - not_made.len()));
    let rows_empty = rows.is_empty();
    out.insert("rows".into(), Value::Array(rows.clone()));
    out.insert("turning_axis".into(), json!(axis));
    out.insert("part_volume_mm3".into(), part_volume.map(num_f).unwrap_or(Value::Null));
    if let (Some(stock_volume), Some(part_volume)) = (stock_volume_mm3, part_volume) {
        if stock_volume != 0.0 && part_volume != 0.0 {
            out.insert("removed_volume_mm3".into(), num_f(py_round(py_max2(stock_volume - part_volume, 0.0), 3)));
        }
    }
    out.insert(
        "reasons".into(),
        if rows_empty { json!(["The part record has no faces. Analyse the part again."]) } else { Value::Array(reasons) },
    );
    out.insert("milliseconds".into(), num_f(py_round(started.elapsed().as_secs_f64() * 1000.0, 2)));
    Ok(Value::Object(out))
}

// py: backend/app/services/face_check.py::stock_volume @ 740d979ece02
/// The volume of the plan's stock: a laser blank (its profile prism, d2o#1600), a round bar or a block.
pub fn stock_volume(stock: &Value) -> Option<f64> {
    if get_str(stock, "source") == Some("laser_blank") && num_truthy(_number(get(stock, "volume_mm3"))) {
        return _number(get(stock, "volume_mm3"));
    }
    let length = _number(get(stock, "length"));
    if get_str(stock, "stock_form") == Some("round_bar") {
        let diameter = or_num(_number(get(stock, "diameter")), _number(get(stock, "width")));
        return if num_truthy(diameter) && num_truthy(length) {
            Some(std::f64::consts::PI / 4.0 * diameter.unwrap().powf(2.0) * length.unwrap())
        } else {
            None
        };
    }
    let (width, height) = (_number(get(stock, "width")), or_num(_number(get(stock, "height")), _number(get(stock, "thickness"))));
    if num_truthy(length) && num_truthy(width) && num_truthy(height) {
        Some(length.unwrap() * width.unwrap() * height.unwrap())
    } else {
        None
    }
}

/// Python `a - b` of two JSON numbers (int when both are ints).
fn _subtract(a: &Value, b: &Value) -> ScResult<Value> {
    match (a.as_i64(), b.as_i64()) {
        (Some(x), Some(y)) if is_int(a) && is_int(b) => Ok(json!(x - y)),
        _ => Ok(num_f(py_float(a)? - py_float(b)?)),
    }
}

// py: backend/app/services/face_check.py::apply_face_check @ 1866d95e000c
/// The review verification with the face check in place of the 3D comparison.
pub fn apply_face_check(summary: &Value, report: &Value) -> ScResult<Value> {
    let mut result = as_dict(summary).cloned().unwrap_or_default();
    result.insert("face_check".into(), report.clone());
    result.insert("requires_review".into(), json!(true));
    result.insert("values_confirmed".into(), json!(false));
    result.insert("tolerance_verified".into(), json!(false));
    result.insert("manufacturing_ready".into(), json!(false));
    if str_in(get(summary, "status"), &["failed", "fail", "invalid", "collision", "blocked"]) {
        return Ok(Value::Object(result));
    }
    if get_str(report, "status") == Some("made") {
        result.insert("status".into(), json!("partial"));
        result.insert(
            "message".into(),
            json!(format!(
                "Each of the {} faces of the part has an operation that makes it. Requested tolerances remain unverified.",
                py_str(_item(report, "faces")?)
            )),
        );
    } else {
        let missing = _subtract(_item(report, "faces")?, _item(report, "made")?)?;
        let reasons: Vec<String> = as_list(get(report, "reasons")).iter().map(py_str).collect();
        result.insert("status".into(), json!("failed"));
        result.insert(
            "message".into(),
            json!(format!(
                "We have no operation for {} of the {} faces of the part. {}",
                py_str(&missing),
                py_str(_item(report, "faces")?),
                reasons.join(" ")
            )),
        );
    }
    Ok(Value::Object(result))
}

#[cfg(test)]
mod extruded_wall_face_check_tests {
    use super::*;

    fn cycloid_part(height: f64) -> Value {
        json!({
            "bounding_box": {"x_min": -56.0, "x_max": 56.0, "y_min": -56.0, "y_max": 56.0, "z_min": 0.0, "z_max": height},
            "faces": [
                {"id": "F1", "type": "freeform", "bbox": {"x_min": -56.0, "x_max": 56.0, "y_min": -56.0, "y_max": 56.0, "z_min": 0.0, "z_max": height}},
                {"id": "F2", "type": "plane", "axis": "z", "coordinate": 0.0, "outward_side": "-Z", "normal": {"x": 0.0, "y": 0.0, "z": -1.0}, "bbox": {"x_min": -56.0, "x_max": 56.0, "y_min": -56.0, "y_max": 56.0, "z_min": 0.0, "z_max": 0.0}, "loops": [{"edge_ids": ["E3"]}]},
                {"id": "F3", "type": "plane", "axis": "z", "coordinate": height, "outward_side": "+Z", "normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "bbox": {"x_min": -56.0, "x_max": 56.0, "y_min": -56.0, "y_max": 56.0, "z_min": height, "z_max": height}, "loops": [{"edge_ids": ["E2"]}]},
            ],
            "sheet_topology": {
                "edge_faces": {
                    "E2": ["F1", "F3"],
                    "E3": ["F1", "F2"],
                }
            },
            "profiles": [
                {"id": "profile-F3", "profile": {"segments": [{"type": "curve_tessellated", "edge_id": "E2", "points_3d": [[56.0, 0.0, height], [0.0, 56.0, height]]}]}}
            ]
        })
    }

    fn plan_for(concave_r: f64, envelope_status: &str) -> Value {
        json!({
            "stock": {"length": 120.0, "width": 120.0, "height": 14.0},
            "finished_envelope": {},
            "coverage": {
                "extruded_profile_faces": {
                    "F1": {"axis": "z", "concave_radius_mm": concave_r, "surface_kind": "bspline"}
                }
            },
            "operations": [
                {"id": "op10_top_face", "operation_type": "face_mill", "status": "ready", "feature_ids": [], "params": {"face_selector": ">Z"}},
                {"id": "op12_bottom_face", "operation_type": "face_mill", "status": "ready", "feature_ids": [], "params": {"face_selector": "<Z"}},
                {"id": "op50_final_envelope", "operation_type": "finish_envelope", "status": envelope_status, "feature_ids": ["profile-F3"], "params": {"face_selector": ">Z"}},
            ]
        })
    }

    #[test]
    fn extruded_wall_made_when_cutter_fits_and_envelope_ready() {
        let part = cycloid_part(8.0);
        let plan = plan_for(4.6366, "ready");
        let cutters = vec![
            json!({"id": "em-8", "category": "end_mill", "diameter_mm": 8.0, "flute_mm": 20.0, "reach_mm": 20.0}),
        ];
        let report = face_check(&part, &plan, Some(cutters.as_slice()), None).unwrap();
        assert_eq!(get_str(&report, "status"), Some("made"));
        assert_eq!(report["made"], json!(3));
        let f1 = as_list(&report["rows"]).iter().find(|r| r["id"] == "F1").unwrap();
        assert_eq!(f1["status"], json!("made"));
        assert_eq!(f1["operation_id"], json!("op50_final_envelope"));
    }

    #[test]
    fn extruded_wall_blocked_on_tight_radius_excess_depth_or_unavailable_envelope() {
        let cutters = vec![
            json!({"id": "em-1", "category": "end_mill", "diameter_mm": 1.0, "flute_mm": 4.0, "reach_mm": 4.0}),
            json!({"id": "em-3", "category": "end_mill", "diameter_mm": 3.0, "flute_mm": 12.0, "reach_mm": 12.0}),
        ];

        // 1. Tight concave radius R0.2 mm < smallest Ø1 mm / 2
        let report_tight = face_check(&cycloid_part(8.0), &plan_for(0.2, "ready"), Some(cutters.as_slice()), None).unwrap();
        let f1_tight = as_list(&report_tight["rows"]).iter().find(|r| r["id"] == "F1").unwrap();
        assert_eq!(f1_tight["status"], json!("not_made"));
        assert!(py_str(&f1_tight["reason"]).contains("concave profile radius is R0.2 mm"));

        // 2. Depth 30 mm exceeds Ø3 mm flute 12 mm even two-sided (half = 15.5 mm > 12 mm)
        let report_deep = face_check(&cycloid_part(30.0), &plan_for(1.5, "ready"), Some(cutters.as_slice()), None).unwrap();
        let f1_deep = as_list(&report_deep["rows"]).iter().find(|r| r["id"] == "F1").unwrap();
        assert_eq!(f1_deep["status"], json!("not_made"));
        assert!(py_str(&f1_deep["reason"]).contains("30 mm deep wall"));

        // 3. Ready cutter fits, but finish_envelope is "unavailable" -> NOT claimed
        let report_unavail =
            face_check(&cycloid_part(8.0), &plan_for(1.5, "unavailable"), Some(cutters.as_slice()), None).unwrap();
        let f1_unavail = as_list(&report_unavail["rows"]).iter().find(|r| r["id"] == "F1").unwrap();
        assert_eq!(f1_unavail["status"], json!("not_made"));
        assert!(py_str(&f1_unavail["reason"]).ends_with(NO_STEP));
    }

    #[test]
    fn pt008673_sloped_gusset_plane_not_claimed_by_level_rough_or_missing_setup() {
        // Reproduces PT-008673: 32.9 deg sloped gusset face F28 (normal along X+Z, orthogonal to Y)
        // in a 3-setup plan (>Z, <Z, >X) with NO +-Y setup and NO surface_finish step.
        let part = json!({
            "bounding_box": {
                "x_min": 0.0, "x_max": 140.0,
                "y_min": 0.0, "y_max": 120.0,
                "z_min": 0.0, "z_max": 90.0
            },
            "faces": [
                {
                    "id": "F5", "type": "plane", "axis": "z", "outward_side": "+Z", "coordinate": 15.0,
                    "normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "area": 11526.8,
                    "bbox": {"x_min": 15.0, "x_max": 140.0, "y_min": 0.0, "y_max": 120.0, "z_min": 15.0, "z_max": 15.0}
                },
                {
                    "id": "F28", "type": "plane", "axis": "z", "outward_side": "+Z", "coordinate": 49.0,
                    "normal": {"x": 0.543583, "y": 0.0, "z": 0.839356}, "area": 1876.4,
                    "bbox": {"x_min": 15.0, "x_max": 120.0, "y_min": 52.5, "y_max": 67.5, "z_min": 15.0, "z_max": 83.0}
                }
            ]
        });
        // Even if a stale/synthetic plan puts F28 in op14_level_rough_1.params.levels,
        // face_steps + face_check MUST NOT claim it as made from >Z when no +-Y setup exists.
        let plan = json!({
            "stock": {"length": 144.0, "width": 124.0, "height": 100.0, "stock_form": "block"},
            "coverage": {},
            "operations": [
                {
                    "id": "op14_level_rough_1",
                    "operation_type": "level_rough",
                    "status": "ready",
                    "params": {
                        "face_selector": ">Z",
                        "levels": [{"id": "F5", "axis": "z", "depth": 75.0}, {"id": "F28", "axis": "z", "depth": 41.0}]
                    }
                }
            ]
        });
        let cutters = vec![
            json!({"id": "em-20", "category": "end_mill", "diameter_mm": 20.0, "flute_mm": 80.0, "reach_mm": 80.0}),
        ];
        let report = face_check(&part, &plan, Some(cutters.as_slice()), None).unwrap();
        let f5 = as_list(&report["rows"]).iter().find(|r| r["id"] == "F5").unwrap();
        let f28 = as_list(&report["rows"]).iter().find(|r| r["id"] == "F28").unwrap();
        assert_eq!(f5["status"], json!("made"));
        assert_eq!(f5["operation_id"], json!("op14_level_rough_1"));
        assert_eq!(f28["status"], json!("not_made"));
        assert!(py_str(&f28["reason"]).ends_with(NO_STEP));
        assert_eq!(get_str(&report, "status"), Some("not_made"));
    }

    #[test]
    fn deep_internal_fillet_cylinder_is_not_made_despite_short_small_cutter() {
        // PT-008767 regression: F1 (R2 mm x 66.4 mm vertical fillet, 70 mm from Z=90 and 20 mm from Z=0)
        // must NOT be marked "made" merely because the shop owns a short Ø1 mm (reach 4 mm) or Ø4 mm (reach 25 mm) cutter.
        let part = json!({
            "bounding_box": {"x_min": 0.0, "x_max": 140.0, "y_min": 0.0, "y_max": 120.0, "z_min": 0.0, "z_max": 90.0},
            "faces": [
                {
                    "id": "F1",
                    "type": "cylinder",
                    "material_side": "internal",
                    "diameter": 4.0,
                    "analytic_geometry": {"radius_mm": 2.0},
                    "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
                    "bbox": {"x_min": 15.0, "x_max": 17.0, "y_min": 38.0, "y_max": 40.0, "z_min": 20.0, "z_max": 86.42}
                },
                {
                    "id": "F26",
                    "type": "cylinder",
                    "material_side": "internal",
                    "diameter": 10.0,
                    "analytic_geometry": {"radius_mm": 5.0},
                    "axis": {"x": 0.0, "y": 1.0, "z": 0.0},
                    "bbox": {"x_min": 15.0, "x_max": 20.0, "y_min": 0.0, "y_max": 38.0, "z_min": 15.0, "z_max": 20.0}
                }
            ],
            "sheet_topology": {
                "edge_faces": {
                    "E1": ["F1"],
                    "E2": ["F26"]
                }
            }
        });
        let plan = json!({
            "stock": {"length": 144.0, "width": 124.0, "height": 94.0},
            "finished_envelope": {},
            "operations": [
                {
                    "id": "op56_side_profile_y_neg",
                    "operation_type": "turned_profile",
                    "status": "ready",
                    "feature_ids": ["F26"],
                    "params": {"face_selector": "<Y", "approach": "side_profile", "gap_step": true}
                }
            ]
        });
        let cutters = vec![
            json!({"id": "em-1", "category": "end_mill", "diameter_mm": 1.0, "flute_mm": 4.0, "reach_mm": 4.0}),
            json!({"id": "em-4", "category": "end_mill", "diameter_mm": 4.0, "flute_mm": 12.0, "reach_mm": 25.0}),
            json!({"id": "em-10", "category": "end_mill", "diameter_mm": 10.0, "flute_mm": 25.0, "reach_mm": 47.0}),
        ];
        // Direct _cylinder_row_with_dims check: F1 (R2 x 66.4 mm, 70 mm from Z=90) is NOT made even
        // though the shop owns short Ø1 mm and Ø4 mm cutters; F26 (R5 x 38 mm open) IS made.
        let dims = json!({
            "x_min": 0.0, "x_max": 140.0,
            "y_min": 0.0, "y_max": 120.0,
            "z_min": 0.0, "z_max": 90.0,
        });
        let cutter_refs: Vec<&Value> = cutters.iter().collect();
        let (st_f1, why_f1) = _cylinder_row_with_dims(&part["faces"][0], &dims, &cutter_refs);
        assert_eq!(st_f1, "not_made", "direct cylinder reach check on F1: {why_f1}");
        assert!(py_str(&why_f1).contains("R2 mm inside fillet"));
        let (st_f26, why_f26) = _cylinder_row_with_dims(&part["faces"][1], &dims, &cutter_refs);
        assert_eq!(st_f26, "made", "direct cylinder reach check on F26: {why_f26}");

        // Full face_check: F1 enters testable via sheet_topology.edge_faces and stays not_made;
        // F26 is claimed by ready side-profile step op56_side_profile_y_neg.
        let report = face_check(&part, &plan, Some(cutters.as_slice()), None).unwrap();
        let rows = as_list(&report["rows"]);

        let f1 = rows.iter().find(|r| r["id"] == "F1").expect("F1 row");
        assert_eq!(f1["status"], json!("not_made"), "deep R2 fillet must not be marked made: {f1}");
        assert!(
            py_str(&f1["reason"]).contains("R2 mm inside fillet"),
            "expected fillet depth reason, got: {}",
            py_str(&f1["reason"])
        );

        let f26 = rows.iter().find(|r| r["id"] == "F26").expect("F26 row");
        assert_eq!(f26["status"], json!("made"), "open 38 mm R5 fillet side-profiled by Ø10: {f26}");
    }

    #[test]
    fn planned_countersink_and_raised_housing_side_walls_pass_face_check() {
        // Verifies PT-009091 (countersink F12 with countersink-F12 id) and PT-009190 (raised housing
        // base floor F_base + vertical housing wall F_wall) both pass face_check cleanly.
        let part = json!({
            "bounding_box": {"x_min": -28.0, "x_max": 28.0, "y_min": -18.0, "y_max": 18.0, "z_min": 0.0, "z_max": 26.0},
            "holes": [
                {"feature_id": "H1", "face_id": "F10", "source_face_ids": ["F10"], "diameter": 6.0, "depth": 26.0,
                 "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 0.0, "y": 0.0, "z": 13.0}}
            ],
            "countersinks": [
                {"id": "countersink-F12", "linked_hole_id": "H1", "diameter": 6.0, "major_diameter": 10.0, "angle": 90.0}
            ],
            "faces": [
                {
                    "id": "F10", "type": "cylinder", "material_side": "internal", "diameter": 6.0,
                    "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 0.0, "y": 0.0, "z": 13.0},
                    "analytic_geometry": {"axis_origin_mm": [0.0, 0.0, 13.0], "radius_mm": 3.0, "axial_range_mm": [0.0, 26.0]},
                    "bbox": {"x_min": -3.0, "x_max": 3.0, "y_min": -3.0, "y_max": 3.0, "z_min": 0.0, "z_max": 26.0}
                },
                {
                    "id": "F12", "type": "cone", "material_side": "internal",
                    "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 0.0, "y": 0.0, "z": 25.0},
                    "bbox": {"x_min": -5.0, "x_max": 5.0, "y_min": -5.0, "y_max": 5.0, "z_min": 24.0, "z_max": 26.0}
                },
                {
                    "id": "F_base", "type": "plane", "axis": "z", "coordinate": 8.0, "outward_side": "+Z",
                    "normal": {"x": 0.0, "y": 0.0, "z": 1.0},
                    "bbox": {"x_min": -28.0, "x_max": 28.0, "y_min": -18.0, "y_max": 18.0, "z_min": 8.0, "z_max": 8.0},
                    "loops": [{"edge_ids": ["E_base_wall"]}]
                },
                {
                    "id": "F_wall", "type": "plane", "axis": "y", "coordinate": 15.0, "outward_side": "+Y",
                    "normal": {"x": 0.0, "y": 1.0, "z": 0.0},
                    "bbox": {"x_min": -25.0, "x_max": 25.0, "y_min": 15.0, "y_max": 15.0, "z_min": 8.0, "z_max": 26.0},
                    "loops": [{"edge_ids": ["E_base_wall"]}]
                }
            ]
        });
        let plan = json!({
            "stock": {"length": 60.0, "width": 40.0, "height": 30.0, "stock_form": "block"},
            "coverage": {},
            "operations": [
                {
                    "id": "op15_prismatic_housing_profile", "operation_type": "profile_pocket", "status": "ready",
                    "params": {"face_selector": ">Z", "base_height": 8.0, "relief_depth": 18.0, "pockets": [{"depth": 18.0}]}
                },
                {
                    "id": "op20_drill", "operation_type": "drill", "status": "ready",
                    "params": {"face_selector": ">Z", "holes": [{"id": "H1", "diameter": 6.0, "depth": 26.0, "tool": {"id": "d6", "diameter_mm": 6.0}}]}
                },
                {
                    "id": "op25_countersinks", "operation_type": "countersink", "status": "ready",
                    "params": {
                        "face_selector": ">Z",
                        "tool": {"id": "cm12", "diameter_mm": 12.0, "tip_angle_deg": 90.0},
                        "countersinks": [{"id": "countersink-F12", "hole_id": "H1", "face_ids": ["F12"], "diameter": 6.0, "countersink_diameter": 10.0, "countersink_angle": 90.0}]
                    }
                }
            ]
        });
        let cutters = vec![
            json!({"id": "em-10", "category": "end_mill", "diameter_mm": 10.0, "flute_mm": 25.0, "reach_mm": 35.0}),
            json!({"id": "cm-12", "category": "chamfer_mill", "diameter_mm": 12.0, "tip_diameter_mm": 1.0, "tip_angle_deg": 90.0, "flute_mm": 12.0, "reach_mm": 25.0}),
        ];
        let report = face_check(&part, &plan, Some(cutters.as_slice()), None).unwrap();
        let rows = as_list(&report["rows"]);
        for fid in ["F10", "F12", "F_base", "F_wall"] {
            let row = rows.iter().find(|r| r["id"] == fid).expect(fid);
            assert_eq!(row["status"], json!("made"), "face {fid} must be made, got: {row}");
        }
        assert_eq!(get_str(&report, "status"), Some("made"));
    }

    #[test]
    fn countersink_face_names_and_fit_handle_zero_based_classifier_ids_and_near_90_angles() {
        assert_eq!(_face_number(&json!("countersink:5")).as_deref(), Some("F6"));
        assert_eq!(_face_number(&json!("countersink:0")).as_deref(), Some("F1"));
        assert_eq!(
            countersink_face_names(&json!({"id": "countersink:5", "face_ids": [5]})),
            vec!["F6".to_string()]
        );
        assert_eq!(
            countersink_face_names(&json!({"id": "countersink:0", "face_ids": [0]})),
            vec!["F1".to_string()]
        );

        let cutters = vec![json!({
            "id": "cm-12-90", "category": "chamfer_mill",
            "diameter_mm": 12.0, "tip_diameter_mm": 2.0, "tip_angle_deg": 90.0,
            "flute_mm": 8.0, "reach_mm": 25.0, "source": "owned", "owned": true
        })];
        let hole = json!({"diameter": 4.0});
        let near_90_cone = json!({
            "id": "F6", "type": "cone", "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
            "bbox": {"x_min": -2.29, "x_max": 2.29, "y_min": -2.29, "y_max": 2.29, "z_min": 9.7, "z_max": 10.0},
            "analytic_geometry": {"major_diameter_mm": 4.5806, "minor_diameter_mm": 4.0, "included_angle_deg": 88.122}
        });
        assert!(_countersink_fit(&near_90_cone, &hole, Some(&cutters)).unwrap());

        let non_std_cone = json!({
            "id": "F7", "type": "cone", "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
            "bbox": {"x_min": -3.0, "x_max": 3.0, "y_min": -3.0, "y_max": 3.0, "z_min": 8.0, "z_max": 10.0},
            "analytic_geometry": {"major_diameter_mm": 6.0, "minor_diameter_mm": 4.0, "included_angle_deg": 73.74}
        });
        assert!(!_countersink_fit(&non_std_cone, &hole, Some(&cutters)).unwrap());

        let deep_85_cone = json!({
            "id": "F8", "type": "cone", "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
            "bbox": {"x_min": -4.0, "x_max": 4.0, "y_min": -4.0, "y_max": 4.0, "z_min": 7.8, "z_max": 10.0},
            "analytic_geometry": {"major_diameter_mm": 8.0, "minor_diameter_mm": 4.0, "included_angle_deg": 85.0}
        });
        assert!(!_countersink_fit(&deep_85_cone, &hole, Some(&cutters)).unwrap());
    }

    #[test]
    fn pt015181_gap_ahead_ignores_disjoint_inner_pocket_on_annular_rim_groove() {
        let circle_loop = |r: f64, z: f64| {
            let pts: Vec<Value> = (0..32)
                .map(|i| {
                    let a = 2.0 * std::f64::consts::PI * (i as f64) / 32.0;
                    json!([r * a.cos(), r * a.sin(), z])
                })
                .collect();
            json!({"points_3d": pts})
        };
        // F24: upward-facing annular wall of 2.7 mm external rim groove (R_in=26.5, R_out=29.6, Z=-5.2)
        let f24 = json!({
            "id": "F24", "type": "plane", "axis": "z", "coordinate": -5.2, "outward_side": "+Z",
            "bbox": {"x_min": -29.6, "x_max": 29.6, "y_min": -29.6, "y_max": 29.6, "z_min": -5.2, "z_max": -5.2},
            "loops": [circle_loop(29.6, -5.2), circle_loop(26.5, -5.2)]
        });
        // F22: downward-facing opposing wall of the same 2.7 mm rim groove (R_in=26.5, R_out=29.6, Z=-2.5)
        let f22 = json!({
            "id": "F22", "type": "plane", "axis": "z", "coordinate": -2.5, "outward_side": "-Z",
            "bbox": {"x_min": -29.6, "x_max": 29.6, "y_min": -29.6, "y_max": 29.6, "z_min": -2.5, "z_max": -2.5},
            "loops": [circle_loop(29.6, -2.5), circle_loop(26.5, -2.5)]
        });
        // F28: disjoint inner central pocket floor (R=23.2, Z=-4.5, facing -Z) — bbox overlaps F24
        // by >50%, but zero points overlap in XY.
        let f28 = json!({
            "id": "F28", "type": "plane", "axis": "z", "coordinate": -4.5, "outward_side": "-Z",
            "bbox": {"x_min": -23.2, "x_max": 23.2, "y_min": -23.2, "y_max": 23.2, "z_min": -4.5, "z_max": -4.5},
            "loops": [circle_loop(23.2, -4.5)]
        });
        let planes = [&f24, &f22, &f28];
        let gap_f24 = _gap_ahead(&f24, &planes).unwrap().expect("F24 faces F22 across 2.7 mm groove");
        assert!(
            (gap_f24 - 2.7).abs() < 1e-6,
            "expected true 2.7 mm rim groove gap on F24 (ignoring disjoint inner pocket F28 at 0.7 mm), got {gap_f24}"
        );
        let gap_f22 = _gap_ahead(&f22, &planes).unwrap().expect("F22 faces F24 across 2.7 mm groove");
        assert!((gap_f22 - 2.7).abs() < 1e-6, "expected 2.7 mm gap on F22, got {gap_f22}");
    }
}
