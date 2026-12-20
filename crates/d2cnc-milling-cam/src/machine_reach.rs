//! 1:1 Rust port of `backend/app/services/machine_reach.py` (480 lines, 16 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! Differences from Python:
//! * `milling_setup_reaches` keeps the stub signature (no `ScResult`): a Python exception in it (a profile `cx`
//!   or a point that `float()` refuses) is a panic with the same error text here.
//! * A machine, a setup or an item that is no dict reads as empty (Python stops with `AttributeError`).
//! * `workpiece_outline` takes the first two items of each outline point that is a list; Python `list(point)[:2]`
//!   also takes the first two keys of a dict or the first two characters of a str.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::machining_plan::MachiningPlanOperation;
use crate::shared::prelude::*;

pub const EPSILON_MM: f64 = 1e-6;

/// `float(v)` for the values that Python `float()` accepts, else None.
fn float_or_none(v: &Value) -> Option<f64> {
    py_float(v).ok()
}

// py: backend/app/services/machine_reach.py::_number @ 6f4dacb569b8
pub fn _number(value: &Value) -> Option<f64> {
    let value = if is_dict(value) { get(value, "value") } else { value };
    if matches!(value, Value::Bool(_)) {
        return None;
    }
    let number = float_or_none(value)?;
    if number.is_finite() && number > 0.0 {
        Some(number)
    } else {
        None
    }
}

// py: backend/app/services/machine_reach.py::machine_value @ 1ac6a29c7ce2
/// A machine value in mm or kg: a plain number or {value, unit}. ``values``: Null is None.
pub fn machine_value(values: &Value, path: &[&str]) -> Option<f64> {
    let empty = json!({});
    let mut item: &Value = if truthy(values) { values } else { &empty };
    for key in path {
        item = if is_dict(item) { get(item, key) } else { &NONE };
    }
    _number(item)
}

// py: backend/app/services/machine_reach.py::travels @ 6b8dcd6e66ea
/// The X, Y and Z travel of a machine (mm), or None when one of them is missing.
pub fn travels(values: &Value) -> Option<(f64, f64, f64)> {
    let x = machine_value(values, &["travels", "x"]);
    let y = machine_value(values, &["travels", "y"]);
    let z = machine_value(values, &["travels", "z"]);
    match (x, y, z) {
        (Some(x), Some(y), Some(z)) => Some((x, y, z)),
        _ => None,
    }
}

// py: backend/app/services/machine_reach.py::_fmt @ 8aad9e987883
pub fn _fmt(sizes: &[f64]) -> String {
    // py-suspect-ok
    sizes.iter().map(|size| fmt_g(py_round(*size, 1))).collect::<Vec<_>>().join(" × ")
}

// py: backend/app/services/machine_reach.py::reach_over @ 0671be09c923
/// Why the reach of one setup is more than the travel, else None. ``reach``: x, y (the cut box on the
/// table, either way round) and z (the cut depth). A missing reach value is not checked.
pub fn reach_over(reach: &Value, travel: (f64, f64, f64)) -> Option<String> {
    let x = _number(get(reach, "x")).unwrap_or(0.0);
    let y = _number(get(reach, "y")).unwrap_or(0.0);
    let z = _number(get(reach, "z")).unwrap_or(0.0);
    let (long_cut, short_cut) = (py_max2(x, y), py_min2(x, y));
    let (long_travel, short_travel) = (py_max2(travel.0, travel.1), py_min2(travel.0, travel.1));
    if long_cut > long_travel + EPSILON_MM || short_cut > short_travel + EPSILON_MM {
        return Some(format!(
            "The cut area is {} mm. The machine reaches at most {} mm.",
            _fmt(&[long_cut, short_cut]),
            _fmt(&[long_travel, short_travel])
        ));
    }
    if z > travel.2 + EPSILON_MM {
        return Some(format!(
            "The cut is {} mm deep. The machine reaches at most {} mm.",
            fmt_g(py_round(z, 1)),
            fmt_g(travel.2)
        ));
    }
    None
}

/// `sorted((a, b), reverse=True)`.
fn sorted_desc(a: f64, b: f64) -> [f64; 2] {
    // A stable reverse sort keeps a before b when they are equal; the values are the same either way.
    if b > a {
        [b, a]
    } else {
        [a, b]
    }
}

// py: backend/app/services/machine_reach.py::holding_problem @ aadde8ae0e42
/// Why the machine cannot hold the workpiece, else None. ``workpiece``: length and width on the table
/// and height. The table counts with the largest overhang on each side; only the values that the machine
/// has are checked.
/// ``weight_kg``: Python default None.
pub fn holding_problem(workpiece: &Value, values: &Value, weight_kg: Option<f64>) -> Option<String> {
    let length = _number(get(workpiece, "length")).unwrap_or(0.0);
    let width = _number(get(workpiece, "width")).unwrap_or(0.0);
    let height = _number(get(workpiece, "height")).unwrap_or(0.0);
    let table = (machine_value(values, &["table_size", "length"]), machine_value(values, &["table_size", "width"]));
    let overhang = machine_value(values, &["max_overhang"]);
    if let ((Some(t0), Some(t1)), Some(overhang)) = (table, overhang) {
        let room = sorted_desc(t0 + 2.0 * overhang, t1 + 2.0 * overhang);
        let sides = sorted_desc(length, width);
        if sides[0] > room[0] + EPSILON_MM || sides[1] > room[1] + EPSILON_MM {
            return Some(format!(
                "The workpiece is {} mm. The machine holds at most {} mm with the overhang.",
                _fmt(&sides),
                _fmt(&room)
            ));
        }
    }
    let largest_height = machine_value(values, &["max_workpiece_height"]);
    if let Some(largest_height) = largest_height {
        if height > largest_height + EPSILON_MM {
            return Some(format!(
                "The workpiece is {} mm high. The machine holds at most {} mm.",
                fmt_g(py_round(height, 1)),
                fmt_g(largest_height)
            ));
        }
    }
    let largest_weight = machine_value(values, &["max_workpiece_weight"]);
    if let (Some(largest_weight), Some(weight_kg)) = (largest_weight, weight_kg) {
        if weight_kg != 0.0 && weight_kg > largest_weight + EPSILON_MM {
            return Some(format!(
                "The workpiece weighs {} kg. The machine holds at most {} kg.",
                fmt_g(py_round(weight_kg, 1)),
                fmt_g(largest_weight)
            ));
        }
    }
    None
}

/// `list(dict.fromkeys(items))` for JSON values.
fn unique_values(items: &[Value]) -> Vec<Value> {
    let mut out: Vec<Value> = Vec::new();
    for item in items {
        if !out.iter().any(|seen| py_eq(seen, item)) {
            out.push(item.clone());
        }
    }
    out
}

// py: backend/app/services/machine_reach.py::machine_fit @ 8af9ec47a6ed
/// The machines that make every setup: its reach within the travel and its workpiece held.
///
/// ``machines``: {id, values}; ``setups``: {reach_mm: {x, y, z}, workpiece_mm: {length, width, height}}.
/// ``fits`` lists the machine ids; ``problems`` the first reason of each machine that does not fit;
/// ``profiled`` counts the machines with their travels (the others are profile errors).
/// ``weight_kg``: Python default None.
pub fn machine_fit(machines: &[Value], setups: &[Value], weight_kg: Option<f64>) -> Value {
    let setups: Vec<&Value> = setups.iter().filter(|setup| is_dict(setup)).collect();
    let mut fits: Vec<Value> = Vec::new();
    let mut problems: Vec<Value> = Vec::new();
    let mut profiled: i64 = 0;
    let empty = json!({});
    for machine in machines {
        let values = if truthy(get(machine, "values")) { get(machine, "values") } else { &empty };
        let Some(travel) = travels(values) else { continue };
        profiled += 1;
        let mut problem: Option<String> = None;
        for setup in &setups {
            let reach = get(setup, "reach_mm");
            problem = if is_dict(reach) { reach_over(reach, travel) } else { None };
            let workpiece = get(setup, "workpiece_mm");
            if problem.is_none() && is_dict(workpiece) {
                problem = holding_problem(workpiece, values, weight_kg);
            }
            if problem.is_some() {
                break;
            }
        }
        if let Some(problem) = problem {
            problems.push(Value::String(problem));
        } else {
            fits.push(get(machine, "id").clone());
        }
    }
    json!({
        "machines": machines.len() as i64,
        "profiled": profiled,
        "fits": fits,
        "problems": unique_values(&problems),
    })
}

// --- milling ---------------------------------------------------------------------------------------------

/// No active milling machine reaches the cuts of the part: "Cannot make", no price, never a review (as a part
/// that no laser can cut, #605).
pub const MILLING_CANNOT_REACH: &str = "milling_cannot_reach";

// py: backend/app/services/machine_reach.py::milling_machine_row @ e2f719364e04
/// {id, values} of an active milling machine (a Machine row), else None.
/// ``machine``: the Machine row as a dict (id, status, process_configuration and the fields that
/// `cnc_machine_process` reads).
pub fn milling_machine_row(machine: &Value) -> Option<Value> {
    if crate::machine_process_kind::cnc_machine_process(machine).as_deref() != Some("cnc_milling") || str_in(get(machine, "status"), &["inactive", "retired"]) {
        return None;
    }
    let configuration = get(machine, "process_configuration");
    let values = if is_dict(configuration) && is_dict(get(configuration, "values")) {
        get(configuration, "values").clone()
    } else {
        json!({})
    };
    Some(json!({"id": py_str(get(machine, "id")), "values": values}))
}

/// `{**a, key: value, ...}` (a new key goes at the end, a key that is there keeps its place).
fn with_keys(base: &Value, pairs: Vec<(&str, Value)>) -> Value {
    let mut map = as_dict(base).cloned().unwrap_or_default();
    for (key, value) in pairs {
        map.insert(key.to_string(), value);
    }
    Value::Object(map)
}

/// `f"Setup {rank}: {text}" if rank is not None else text` (``text`` as the f-string gives it).
fn setup_text(rank: &Value, text: &Value) -> Value {
    if rank.is_null() {
        text.clone()
    } else {
        Value::String(format!("Setup {}: {}", py_str(rank), py_str(text)))
    }
}

// py: backend/app/services/machine_reach.py::milling_reach_check @ 256e4bcd7b02
/// (the evidence, the cannot-make blocker or None) of a milled part's setups on the active mills.
///
/// With ``holding_items`` (the owned vises and clamps), a mill with its T-slot data also places each setup on
/// its table (#1162, milling_placement): a mill that cannot place a setup does not fit, and the evidence keeps
/// the placements of the first mill that fits. Not checked: no setup reach (no ready milling plan), no milling
/// machine in the price data, or no mill with its X, Y and Z travel (the Setup page lists them). ``cutters``: the
/// planning cutters, for the soft jaw pocket of a setup in soft jaws (``milling_soft_jaws``, d2o#2057). ``forces``: the
/// cutting force of each setup from the program of the reviewed plan (``holding_forces``, d2o#2120); without it each
/// holding check takes the Setup side force, named as assumed.
/// ``setups``, ``holding_items``, ``cutters``: Python default None (``cutters``: the planning cutters with their cost
/// context). ``rates``, ``forces``, ``datum``: Null is None (Python default None).
pub fn milling_reach_check(machines: &[Value], setups: Option<&[Value]>, holding_items: Option<&[Value]>, rates: &Value,
                           cutters: Option<crate::milling_hole_methods::CutterList<'_>>, forces: &Value,
                           datum: &Value) -> ScResult<(Value, Option<Value>)> {
    let setups: Vec<Value> = setups
        .unwrap_or(&[])
        .iter()
        .filter(|setup| is_dict(setup) && is_dict(get(setup, "reach_mm")))
        .cloned()
        .collect();
    if setups.is_empty() || machines.is_empty() {
        let reason = if setups.is_empty() { "no_setup_reach" } else { "no_milling_machine" };
        return Ok((json!({"status": "not_checked", "reason": reason}), None));
    }
    let mut fit = machine_fit(machines, &setups, None);
    if fit["profiled"].as_i64().unwrap_or(0) == 0 {
        let evidence = with_keys(&json!({"status": "not_checked", "reason": "no_milling_travels"}), fit_pairs(&fit));
        return Ok((evidence, None));
    }
    let mut placed: Option<(Vec<Value>, Value, bool)> = None;
    if let Some(holding_items) = holding_items {
        if truthy(&fit["fits"]) {
            use crate::milling_placement::{assumed_values, place_setups, placement_inputs, release_rule_reason,
                                           turned_fixture_placements, TURNED_FIXTURE};
            let items: Vec<Value> = holding_items.to_vec();
            let mut fits: Vec<Value> = Vec::new();
            let mut problems: Vec<Value> = as_list(&fit["problems"]).to_vec();
            let mut placement_assumed: IndexMap<String, Value> = IndexMap::new();
            // The plain customer text of the first setup that no mill holds (d2o#2120); the staff reasons stay in problems.
            let mut customer: Vec<Value> = Vec::new();
            let fit_ids: Vec<Value> = as_list(&fit["fits"]).to_vec();
            for machine in machines {
                if !fit_ids.iter().any(|id| py_eq(id, get(machine, "id"))) {
                    continue;
                }
                // The placement of the release (d2o#2057): what the release cannot hold is "Cannot make" for this route
                // here, before the order, never after payment. Assumed table, vise or clamp values are used and named
                // (missing data never blocks); they never skip the check.
                // A setup of a turned part that no holding places gets a fixture, never "Cannot make" (d2o#2126).
                // ``datum``: the datum inputs; a setup at the vise station takes the turn with the vise zero (one-zero
                // phase C), as the release places it.
                let values = get(machine, "values");
                let placements = turned_fixture_placements(
                    &setups,
                    place_setups(&setups, values, &items, rates, cutters, forces, datum)?,
                );
                // A holding that the release cannot build yet (soft jaws with no jaw pocket plan) is refused here too.
                let failed = placements.as_deref().unwrap_or(&[]).iter().find_map(|item| {
                    let rule = release_rule_reason(item).filter(|text| !text.is_empty());
                    if py_eq(get(item, "status"), &json!("no_placement")) || rule.is_some() {
                        let reason = match rule {
                            Some(text) => Value::String(text),
                            None => get(item, "reason").clone(),
                        };
                        Some(with_keys(item, vec![("reason", reason)]))
                    } else {
                        None
                    }
                });
                if let Some(failed) = failed {
                    // Staff text (d2o#2057): the assumed values the refusal used; the customer message stays plain.
                    let inputs = placement_inputs(values, &items, rates, cutters)?.unwrap_or(Value::Null);
                    let assumed = assumed_values(&inputs, std::slice::from_ref(&failed));
                    if !assumed.is_empty() {
                        placement_assumed
                            .entry(py_str(get(machine, "id")))
                            .or_insert_with(|| Value::Array(assumed.into_iter().map(Value::String).collect()));
                    }
                    problems.push(setup_text(get(&failed, "rank"), &failed["reason"]));
                    if truthy(get(&failed, "customer_reason")) {
                        customer.push(setup_text(get(&failed, "rank"), &failed["customer_reason"]));
                    }
                    continue;
                }
                fits.push(get(machine, "id").clone());
                // The first mill that places every setup without a fixture to make, else the first mill that fits.
                let fixture = placements
                    .as_deref()
                    .unwrap_or(&[])
                    .iter()
                    .any(|item| py_eq(get(item, "status"), &json!(TURNED_FIXTURE)));
                if let Some(list) = placements.as_ref().filter(|list| !list.is_empty()) {
                    let replace = match &placed {
                        None => true,
                        Some((_, _, placed_fixture)) => *placed_fixture && !fixture,
                    };
                    if replace {
                        placed = Some((list.clone(), get(machine, "id").clone(), fixture));
                    }
                }
            }
            let mut pairs: Vec<(&str, Value)> =
                vec![("fits", Value::Array(fits)), ("problems", Value::Array(unique_values(&problems)))];
            if !placement_assumed.is_empty() {
                pairs.push(("placement_assumed", Value::Object(placement_assumed.into_iter().collect())));
            }
            if !customer.is_empty() {
                pairs.push(("customer_problems", Value::Array(unique_values(&customer))));
            }
            fit = with_keys(&fit, pairs);
        }
    }
    if truthy(&fit["fits"]) {
        let mut evidence = with_keys(&json!({"status": "fits"}), fit_pairs(&fit));
        if let Some((placements, machine_id, _)) = placed {
            evidence = with_keys(&evidence, vec![
                ("placements", Value::Array(placements)),
                ("placement_machine_id", machine_id),
            ]);
        }
        return Ok((evidence, None));
    }
    let customer_problems = get(&fit, "customer_problems");
    let source = if truthy(customer_problems) { customer_problems } else { &fit["problems"] };
    let mut words: Vec<String> = vec!["We cannot make this part on our milling machines.".to_string()];
    for item in as_list(source).iter().take(1) {
        match item.as_str() {
            Some(text) => words.push(text.to_string()),
            None => {
                return Err(ScError::type_error(format!(
                    "sequence item 1: expected str instance, {} found",
                    if item.is_null() { "NoneType" } else { "object" }
                )))
            }
        }
    }
    let message = words.join(" ");
    let evidence = with_keys(&json!({"status": "cannot_reach"}), fit_pairs(&fit));
    Ok((evidence, Some(json!({"reason": MILLING_CANNOT_REACH, "code": MILLING_CANNOT_REACH, "message": message}))))
}

/// The keys of ``fit`` in their order (`**fit`).
fn fit_pairs(fit: &Value) -> Vec<(&str, Value)> {
    as_dict(fit).map(|map| map.iter().map(|(key, value)| (key.as_str(), value.clone())).collect()).unwrap_or_default()
}

// --- milling: the reach of each setup -----------------------------------------------------------------

/// SubCAD keeps the stock frame on every setup face (milling_setup_plan.face_coordinates): the two sizes of the
/// stock on the face and its size along the face direction.
pub const _FACE_SIZES: [(&str, (&str, &str, &str)); 3] = [
    ("z", ("length", "width", "height")),
    ("x", ("width", "height", "length")),
    ("y", ("length", "height", "width")),
];
/// Operations that remove no material when the purchased blank is at the finished size.
pub const _PROFILE_OPERATIONS: [&str; 1] = ["finish_envelope"];

fn face_sizes(axis: &str) -> Option<(&'static str, &'static str, &'static str)> {
    _FACE_SIZES.iter().find(|(key, _)| *key == axis).map(|(_, sizes)| *sizes)
}

fn is_profile_operation(kind: &str) -> bool {
    _PROFILE_OPERATIONS.contains(&kind)
}

/// `isinstance(v, (int, float))` and not a bool.
fn is_real(v: &Value) -> bool {
    matches!(v, Value::Number(_))
}

// py: backend/app/services/machine_reach.py::_item_box @ 3896f748edd0
/// (u0, u1, v0, v1) of one cut on the setup face, from its centre and size; None when unknown.
pub fn _item_box(item: &Value) -> Option<(f64, f64, f64, f64)> {
    let (cx, cy) = (get(item, "cx"), get(item, "cy"));
    if !is_real(cx) || !is_real(cy) {
        return None;
    }
    let (half_u, half_v);
    if let Some(diameter) = _number(get(item, "diameter")) {
        half_u = diameter / 2.0;
        half_v = half_u;
    } else {
        let (Some(length), Some(width)) = (_number(get(item, "length")), _number(get(item, "width"))) else {
            return None;
        };
        if _number(get(item, "angle")).is_some() || _number(get(item, "rotation_deg")).is_some() {
            // A turned pocket: its circle round the centre holds it.
            half_u = py_hypot(length, width) / 2.0;
            half_v = half_u;
        } else {
            half_u = length / 2.0;
            half_v = width / 2.0;
        }
    }
    let (cx, cy) = (cx.as_f64().unwrap_or(0.0), cy.as_f64().unwrap_or(0.0));
    Some((cx - half_u, cx + half_u, cy - half_v, cy + half_v))
}

/// A number as Python keeps it: an int stays an int (`min` of points, `round(int, 3)`), a float is a float.
#[derive(Clone, Copy, Debug)]
pub enum Num {
    Int(i64),
    Float(f64),
}

impl Num {
    fn f(self) -> f64 {
        match self {
            Num::Int(value) => value as f64,
            Num::Float(value) => value,
        }
    }

    /// `round(value, 3)` as a JSON value.
    fn round3(self) -> Value {
        match self {
            Num::Int(value) => Value::from(value),
            Num::Float(value) => num_f(py_round(value, 3)),
        }
    }
}

/// A point coordinate as Python keeps it (an int or a float); `float()` refusals are errors.
fn num_of(v: &Value) -> ScResult<Num> {
    match v {
        Value::Number(number) => Ok(match number.as_i64() {
            Some(value) if !number.is_f64() => Num::Int(value),
            _ => Num::Float(number.as_f64().unwrap_or(0.0)),
        }),
        Value::Bool(flag) => Ok(Num::Int(i64::from(*flag))),
        _ => Ok(Num::Float(py_float(v)?)),
    }
}

/// Python `min(values)` / `max(values)`: the first extreme value.
fn num_extreme(values: &[Num], largest: bool) -> Num {
    let mut best = values[0];
    for value in &values[1..] {
        let better = if largest { value.f() > best.f() } else { value.f() < best.f() };
        if better {
            best = *value;
        }
    }
    best
}

/// A point that is a list or a tuple of at least ``size`` items.
fn is_point(point: &Value, size: usize) -> bool {
    matches!(point, Value::Array(items) if items.len() >= size)
}

// py: backend/app/services/machine_reach.py::_profile_strips @ 49a0383df427
/// The band that the outside profile cuts on a Z face: the stock face outside the part outline. A rectangle gives
/// the four strips between it and the stock edge. A polygon outline (docs/MILLING_WORKHOLDING_PLAN.md, the material
/// that stays) gives the strips outside its box and, for each outline segment, the box where the cutter runs along it
/// (the segment box grown by the cutter diameter): inside the outline the material stays. None: no known outline, or
/// not a Z face.
/// ``cutter``: Python default 0.0.
pub fn _profile_strips(params: &Value, whole: (f64, f64, f64, f64), axis: &str, cutter: f64) -> ScResult<Option<Vec<Vec<Num>>>> {
    let profile = if is_dict(get(params, "profile")) { get(params, "profile") } else { &NONE };
    if axis != "z" || !truthy(profile) {
        return Ok(None);
    }
    let mut segments: Vec<[f64; 4]> = Vec::new();
    let (p0, p1, q0, q1): (Num, Num, Num, Num);
    let kind = get(profile, "type");
    if py_eq(kind, &json!("rect")) {
        let (Some(length), Some(width)) = (_number(get(profile, "length")), _number(get(profile, "width"))) else {
            return Ok(None);
        };
        let cx = py_float(or(get(profile, "cx"), &json!(0.0)))?;
        let cy = py_float(or(get(profile, "cy"), &json!(0.0)))?;
        p0 = Num::Float(cx - length / 2.0);
        p1 = Num::Float(cx + length / 2.0);
        q0 = Num::Float(cy - width / 2.0);
        q1 = Num::Float(cy + width / 2.0);
    } else if py_eq(kind, &json!("polygon")) {
        let points: Vec<&Value> = as_list(get(profile, "points")).iter().filter(|point| is_point(point, 2)).collect();
        if points.len() < 3 {
            return Ok(None);
        }
        let xs: Vec<Num> = points.iter().map(|point| num_of(&point[0])).collect::<ScResult<_>>()?;
        let ys: Vec<Num> = points.iter().map(|point| num_of(&point[1])).collect::<ScResult<_>>()?;
        p0 = num_extreme(&xs, false);
        p1 = num_extreme(&xs, true);
        q0 = num_extreme(&ys, false);
        q1 = num_extreme(&ys, true);
        let mut runs: Vec<Vec<Value>> = items_if_list(get(profile, "segments"))
            .iter()
            .filter(|segment| is_dict(segment))
            .map(|segment| get(segment, "points"))
            .filter(|run| matches!(run, Value::Array(items) if items.len() >= 2))
            .map(|run| as_list(run).to_vec())
            .collect();
        if runs.is_empty() {
            runs = (0..points.len())
                .map(|index| vec![points[index].clone(), points[(index + 1) % points.len()].clone()])
                .collect();
        }
        for run in &runs {
            let xs: Vec<f64> = run.iter().map(|point| py_float(&point[0])).collect::<ScResult<_>>()?;
            let ys: Vec<f64> = run.iter().map(|point| py_float(&point[1])).collect::<ScResult<_>>()?;
            let x0 = xs[1..].iter().fold(xs[0], |a, b| py_min2(a, *b));
            let x1 = xs[1..].iter().fold(xs[0], |a, b| py_max2(a, *b));
            let y0 = ys[1..].iter().fold(ys[0], |a, b| py_min2(a, *b));
            let y1 = ys[1..].iter().fold(ys[0], |a, b| py_max2(a, *b));
            segments.push([x0 - cutter, x1 + cutter, y0 - cutter, y1 + cutter]);
        }
    } else {
        return Ok(None);
    }
    let (u0, u1, v0, v1) = whole;
    let (u0n, u1n, v0n, v1n) = (Num::Float(u0), Num::Float(u1), Num::Float(v0), Num::Float(v1));
    let strips: Vec<Vec<Num>> = vec![
        vec![u0n, u1n, v0n, q0],
        vec![u0n, u1n, q1, v1n],
        vec![u0n, p0, q0, q1],
        vec![p1, u1n, q0, q1],
    ];
    let mut strips: Vec<Vec<Num>> = strips
        .into_iter()
        .filter(|strip| strip[1].f() - strip[0].f() > EPSILON_MM && strip[3].f() - strip[2].f() > EPSILON_MM)
        .collect();
    // The cutter boxes inside the stock face only.
    let clipped: Vec<[f64; 4]> = segments
        .iter()
        .map(|b| [py_max2(b[0], u0), py_min2(b[1], u1), py_max2(b[2], v0), py_min2(b[3], v1)])
        .collect();
    strips.extend(
        clipped
            .into_iter()
            .filter(|b| b[1] - b[0] > EPSILON_MM && b[3] - b[2] > EPSILON_MM)
            .map(|b| b.iter().map(|value| Num::Float(*value)).collect::<Vec<Num>>()),
    );
    Ok(Some(strips))
}

// py: backend/app/services/machine_reach.py::_profile_points @ 5e934ee004ec
/// The part outline of an outside profile on its setup face (round the stock centre), or None.
pub fn _profile_points(params: &Value) -> ScResult<Option<Vec<[f64; 2]>>> {
    let profile = if is_dict(get(params, "profile")) { get(params, "profile") } else { &NONE };
    if !truthy(profile) {
        return Ok(None);
    }
    if py_eq(get(profile, "type"), &json!("rect")) {
        let (Some(length), Some(width)) = (_number(get(profile, "length")), _number(get(profile, "width"))) else {
            return Ok(None);
        };
        let cx = py_float(or(get(profile, "cx"), &json!(0.0)))?;
        let cy = py_float(or(get(profile, "cy"), &json!(0.0)))?;
        let corners: [(f64, f64); 4] = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];
        return Ok(Some(
            corners
                .iter()
                .map(|(du, dv)| [py_round(cx + du * length / 2.0, 3), py_round(cy + dv * width / 2.0, 3)])
                .collect(),
        ));
    }
    let mut points: Vec<[f64; 2]> = Vec::new();
    for point in as_list(get(profile, "points")) {
        if is_point(point, 2) {
            points.push([py_round(py_float(&point[0])?, 3), py_round(py_float(&point[1])?, 3)]);
        }
    }
    Ok(if py_eq(get(profile, "type"), &json!("polygon")) && points.len() >= 3 { Some(points) } else { None })
}

/// The tool values of a planned cutter that the clamp placement reads (the tool stack of milling_holding_solids).
pub const REGION_TOOL_KEYS: [&str; 5] = ["diameter_mm", "flute_mm", "stickout_mm", "holder_diameter_mm", "shank_diameter_mm"];

// py: backend/app/services/machine_reach.py::region_tool @ b7c7c62adccc
/// The sizes of the planned cutter of a cut region (``REGION_TOOL_KEYS``), or None without its diameter.
pub fn region_tool(tool: &Value) -> Option<Value> {
    if !is_dict(tool) || _number(get(tool, "diameter_mm")).is_none() {
        return None;
    }
    let mut out = JsonMap::new();
    for key in REGION_TOOL_KEYS {
        if let Some(value) = _number(get(tool, key)) {
            out.insert(key.to_string(), num_f(py_round(value, 3)));
        }
    }
    Some(Value::Object(out))
}

/// `[round(value, 3) for value in box]` of a float box.
fn round_box(values: &[f64]) -> Value {
    Value::Array(values.iter().map(|value| num_f(py_round(*value, 3))).collect())
}

/// `[round(value, 3) for value in strip]` of a strip.
fn round_strip(values: &[Num]) -> Value {
    Value::Array(values.iter().map(|value| value.round3()).collect())
}

/// The regions of an outside profile cut: one for each strip, else the whole face.
fn strip_regions(strips: &Option<Vec<Vec<Num>>>, whole: &[f64; 4], cut: f64) -> Vec<Value> {
    let rounded: Vec<Value> = match strips {
        Some(list) if !list.is_empty() => list.iter().map(|strip| round_strip(strip)).collect(),
        _ => vec![round_box(whole)],
    };
    rounded
        .into_iter()
        .map(|b| json!({"box": b, "divisible": true, "depth_mm": num_f(py_round(cut, 3)), "perimeter_cut": true}))
        .collect()
}

/// A box coordinate of a region as Python keeps it (an int stays an int).
fn region_num(v: &Value) -> Num {
    match v {
        Value::Number(number) if !number.is_f64() && number.as_i64().is_some() => Num::Int(number.as_i64().unwrap_or(0)),
        _ => Num::Float(v.as_f64().unwrap_or(0.0)),
    }
}

/// `round(b - a, 3)` with Python int arithmetic when both are ints.
fn round_span(low: Num, high: Num) -> Value {
    match (low, high) {
        (Num::Int(low), Num::Int(high)) => Value::from(high - low),
        _ => num_f(py_round(high.f() - low.f(), 3)),
    }
}

// py: backend/app/services/machine_reach.py::milling_setup_reaches @ 77e7a7e9db09
// py-suspect-ok: the body is in setup_reaches (the stub signature has no ScResult).
/// Add ``reach_mm``, ``workpiece_mm`` and ``cut_regions`` to each setup of a milling setup plan (in place).
///
/// The reach is the box of the cuts of the setup's ready operations on the setup face (centre and size
/// of each hole, pocket or slot) and the deepest cut. An operation without a known place (facing, a
/// contour or a surface) takes the whole stock face, so the reach is never too small. A rectangular
/// outside profile cuts the band outside the part outline. With a purchased blank at the finished size,
/// the outside profile removes nothing.
///
/// ``cut_regions`` are the boxes (u0, u1, v0, v1) on the setup face round the workpiece centre, for the
/// placement plan (#1162, milling_placement): a hole, pocket or slot is cut in one go; facing, the outside
/// profile and an operation without a known place are ``divisible`` (the cut can stop while a clamp moves). Each
/// region keeps its cut depth from the setup face (``depth_mm``) for the vise jaw check.
/// ``cutter_diameter``: the largest cutter that can cut a divisible region (the largest owned end mill); each
/// divisible region keeps it as ``tool_diameter_mm`` for the clamp change (#1180).
/// ``blank_at_size``: Python default False. ``cutter_diameter``: Python default None.
pub fn milling_setup_reaches(setups: &mut Vec<Value>, operations: &[crate::machining_plan::MachiningPlanOperation], stock: &Value, blank_at_size: bool, cutter_diameter: Option<f64>) {
    if let Err(error) = setup_reaches(setups, operations, stock, blank_at_size, cutter_diameter) {
        panic!("milling_setup_reaches: {error:?}");
    }
}

/// The body of `milling_setup_reaches` with the Python exceptions as errors.
pub fn setup_reaches(setups: &mut Vec<Value>, operations: &[MachiningPlanOperation], stock: &Value, blank_at_size: bool,
                 cutter_diameter: Option<f64>) -> ScResult<()> {
    let length = _number(get(stock, "length"));
    let width = _number(get(stock, "width"));
    let height = _number(get(stock, "height"));
    let (Some(length), Some(width), Some(height)) = (length, width, height) else { return Ok(()) };
    let size_of = |key: &str| match key {
        "length" => length,
        "width" => width,
        _ => height,
    };
    let empty = json!({});
    let params_of = |operation: &MachiningPlanOperation| -> Value {
        if truthy(&operation.params) { operation.params.clone() } else { json!({}) }
    };
    let mut by_rank: Vec<(Value, Vec<&MachiningPlanOperation>)> = Vec::new();
    for operation in operations {
        let params = params_of(operation);
        let rank = get(&params, "setup_rank");
        let is_int = match rank {
            Value::Bool(_) => true,
            Value::Number(number) => !number.is_f64(),
            _ => false,
        };
        if operation.status == "ready" && is_int {
            if let Some(entry) = by_rank.iter_mut().find(|(key, _)| py_eq(key, rank)) {
                entry.1.push(operation);
            } else {
                by_rank.push((rank.clone(), vec![operation]));
            }
        }
    }
    let cutter = cutter_diameter.unwrap_or(0.0);
    for setup in setups.iter_mut() {
        let face = py_str(or(get(setup, "face"), &json!("")));
        let axis: String = face.chars().skip(1).collect::<String>().to_lowercase();
        let (face_u, face_v, extent) = if let Some((u_key, v_key, depth_key)) = face_sizes(&axis) {
            (size_of(u_key), size_of(v_key), size_of(depth_key))
        } else if let Some((rot_axis, _, _)) = crate::milling_setup_frame::parse_indexed_face(&face) {
            // For a round/square disc rotated around Z, radial workpiece extent stays ~diameter
            // rather than inflating by the corner diagonal of a square bounding box.
            if rot_axis == 'Z' && (length - width).abs() <= 1.0 {
                (length.max(width), height, length.max(width))
            } else if let Some((pu, pv, pw)) = crate::milling_setup_frame::indexed_projected_dims(&face, length, width, height) {
                (pu, pv, pw)
            } else {
                continue;
            }
        } else {
            continue;
        };
        let whole = [-face_u / 2.0, face_u / 2.0, -face_v / 2.0, face_v / 2.0];
        let whole_t = (whole[0], whole[1], whole[2], whole[3]);
        let mut regions: Vec<Value> = Vec::new();
        let mut outlines: Vec<Value> = Vec::new();
        let mut depth = 0.0_f64;
        let rank = get(setup, "rank").clone();
        let ranked: Vec<&MachiningPlanOperation> =
            by_rank.iter().find(|(key, _)| py_eq(key, &rank)).map(|(_, list)| list.clone()).unwrap_or_default();
        // A depth in the plan is from the part face; the setup first faces the stock down to it (op10, op12), so the
        // cut goes that much deeper from the raw stock face (#878: the jaws stayed at the bottom of the outline cut).
        let mut faced: Option<f64> = None;
        for operation in &ranked {
            let params = params_of(operation);
            if operation.operation_type == "face_mill" && py_eq(get(&params, "face_selector"), &json!(face)) {
                let value = _number(get(&params, "depth")).unwrap_or(0.0);
                faced = Some(match faced {
                    None => value,
                    Some(best) => py_max2(best, value),
                });
            }
        }
        let faced = faced.unwrap_or(0.0);
        for operation in &ranked {
            let kind = operation.operation_type.as_str();
            if blank_at_size && is_profile_operation(kind) {
                continue;
            }
            let params = params_of(operation);
            if is_profile_operation(kind) {
                let strips = _profile_strips(&params, whole_t, &axis, cutter)?;
                let cut = py_min2(
                    match _number(get(&params, "depth")) {
                        Some(own) => own + faced,
                        None => extent,
                    },
                    extent,
                );
                regions.extend(strip_regions(&strips, &whole, cut));
                depth = py_max2(depth, cut);
                let outline = if strips.as_ref().is_some_and(|list| !list.is_empty()) { _profile_points(&params)? } else { None };
                if let Some(outline) = outline.filter(|points| !points.is_empty()) {
                    // The part outline that this profile leaves, as deep as it cuts: a later setup in soft jaws
                    // grips that section (milling_soft_jaws.grip_section, d2o#2057).
                    let points: Vec<Value> = outline.iter().map(|point| json!([num_f(point[0]), num_f(point[1])])).collect();
                    outlines.push(json!({"points": points, "depth_mm": num_f(py_round(cut, 3))}));
                }
                continue;
            }
            if (kind == "surface_finish" || kind == "turned_profile") && truthy(get(&params, "regions")) {
                // A 3D surface step of the faces that no other step makes (milling_face_gaps.surface_regions): the
                // box of each face and its depth from the stock face. Without this the step was a cut through the whole
                // workpiece on the whole face, and no vise could hold the setup (d2o#2057: H80-L1 setup 1).
                for region in items_if_list(&params["regions"]) {
                    let own = if is_dict(region) { _number(get(region, "depth_mm")) } else { None };
                    let found = if is_dict(region) { get(region, "box") } else { &NONE };
                    let cut = match own {
                        Some(own) => py_min2(own, extent),
                        None => extent,
                    };
                    let b = match found {
                        Value::Array(items) if items.len() == 4 => {
                            let values: Vec<f64> = items.iter().map(py_float).collect::<ScResult<_>>()?;
                            round_box(&values)
                        }
                        _ => round_box(&whole),
                    };
                    regions.push(json!({"box": b, "divisible": true, "depth_mm": num_f(py_round(cut, 3))}));
                    depth = py_max2(depth, cut);
                }
                continue;
            }
            if kind == "edge_break" {
                // The outer edge break (#1604) runs along the outline at the setup face; ``depth_mm`` is its depth from
                // the part face. Without this the step was a cut through the whole workpiece, and the vise had nothing
                // to grip (order 261116021, the release check workholding_placement).
                let outline = ranked
                    .iter()
                    .find(|op| is_profile_operation(&op.operation_type) && truthy(get(&params_of(op), "profile")))
                    .map(|op| op.params.clone())
                    .filter(|found| truthy(found))
                    .unwrap_or_else(|| json!({}));
                let strips = _profile_strips(&outline, whole_t, &axis, cutter)?;
                let own = _number(get(&params, "depth_mm"));
                let cut = py_min2(
                    match own {
                        Some(own) => own + faced,
                        None => extent,
                    },
                    extent,
                );
                regions.extend(strip_regions(&strips, &whole, cut));
                depth = py_max2(depth, cut);
                continue;
            }
            if kind == "profile_pocket" && truthy(get(&params, "pockets")) {
                // The reliefs round a raised profile (machining_plan housing profile): one region for each relief with
                // its own depth. Without this the step was a cut through the whole workpiece on the whole face, and the
                // vise had nothing to grip (route C UI run, PT-003633).
                for pocket in items_if_list(&params["pockets"]) {
                    let found = if is_dict(pocket) { _item_box(pocket) } else { None };
                    let own = if is_dict(pocket) { _number(get(pocket, "depth")) } else { None };
                    let cut = py_min2(
                        match own {
                            Some(own) => own + faced,
                            None => extent,
                        },
                        extent,
                    );
                    let b = match found {
                        Some((a, b, c, d)) => round_box(&[a, b, c, d]),
                        None => round_box(&whole),
                    };
                    let mut r = json!({"box": b, "divisible": true, "depth_mm": num_f(py_round(cut, 3))});
                    if found.is_some() {
                        r["cavity"] = json!(true);
                    }
                    regions.push(r);
                    depth = py_max2(depth, cut);
                }
                continue;
            }
            // A countersink: the cone round its hole.
            let holes: Vec<Value> = items_if_list(get(&params, "holes")).iter().filter(|item| is_dict(item)).cloned().collect();
            let threads: Vec<Value> = items_if_list(get(&params, "threads")).iter().filter(|item| is_dict(item)).cloned().collect();
            let countersinks: Vec<Value> = items_if_list(get(&params, "countersinks"))
                .iter()
                .filter(|item| is_dict(item))
                .map(|item| {
                    let diameter = or(get(item, "countersink_diameter"), get(item, "diameter")).clone();
                    with_keys(item, vec![("diameter", diameter)])
                })
                .collect();
            let items: Vec<Value> = if !holes.is_empty() {
                holes
            } else if !threads.is_empty() {
                threads
            } else if !countersinks.is_empty() {
                countersinks
            } else {
                vec![params.clone()]
            };
            for item in &items {
                let found = _item_box(item);
                // A cut without its depth goes through the workpiece.
                let own = _number(get(item, "depth"));
                let cut = py_min2(
                    match own {
                        Some(own) => own + if kind == "face_mill" { 0.0 } else { faced },
                        None => extent,
                    },
                    extent,
                );
                let divisible = found.is_none() || kind == "face_mill" || kind == "level_rough";
                let tool_source = if is_dict(get(item, "tool")) { get(item, "tool") } else { get(&params, "tool") };
                let tool = region_tool(tool_source);
                let b = match found {
                    Some((a, b, c, d)) => round_box(&[a, b, c, d]),
                    None => round_box(&whole),
                };
                let mut region = json!({"box": b, "divisible": divisible, "depth_mm": num_f(py_round(cut, 3))});
                if found.is_some() && matches!(
                    kind,
                    "pocket" | "profile_pocket" | "profile_pocket_exact" | "slot" | "slot_mill" | "semi_cylindrical_groove" | "level_rough" | "bore" | "drill"
                ) {
                    region["cavity"] = json!(true);
                }
                // The planned tool of a cut made in one go: the clamps keep clear of its holder only
                // where the holder comes down below them (milling_placement, d2o#2277).
                if let Some(tool) = tool.filter(|tool| truthy(tool)) {
                    if !divisible {
                        region["tool"] = tool;
                    }
                }
                regions.push(region);
                depth = py_max2(depth, cut);
            }
        }
        let Some(map) = setup.as_object_mut() else { continue };
        map.insert(
            "workpiece_mm".into(),
            json!({"length": num_f(py_round(face_u, 3)), "width": num_f(py_round(face_v, 3)), "height": num_f(py_round(extent, 3))}),
        );
        if faced != 0.0 {
            // The facing of this setup: a later setup on the opposite face holds a part that much lower (d2o#2136).
            map.insert("faced_mm".into(), num_f(py_round(faced, 3)));
        }
        let outline = get(stock, "outline_mm");
        if axis == "z" && matches!(outline, Value::Array(items) if items.len() >= 3) {
            // A laser blank is its outline, not its box (d2o#2120): the vise jaws need flat faces of it.
            let points: Vec<Value> =
                as_list(outline).iter().map(|point| Value::Array(as_list(point).iter().take(2).cloned().collect())).collect();
            map.insert("workpiece_outline".into(), Value::Array(points));
        }
        if let Some(diameter) = cutter_diameter.filter(|value| *value != 0.0) {
            for region in regions.iter_mut() {
                if region["divisible"] == Value::Bool(true) {
                    region["tool_diameter_mm"] = num_f(py_round(diameter, 3));
                }
            }
        }
        let boxes: Vec<Vec<Num>> =
            regions.iter().map(|region| as_list(&region["box"]).iter().map(region_num).collect()).collect();
        let no_regions = regions.is_empty();
        map.insert("cut_regions".into(), Value::Array(regions));
        if !outlines.is_empty() {
            map.insert("outlines".into(), Value::Array(outlines));
        }
        if no_regions {
            map.insert("reach_mm".into(), json!({"x": 0.0, "y": 0.0, "z": 0.0}));
            continue;
        }
        let column = |index: usize| -> Vec<Num> { boxes.iter().map(|b| b[index]).collect() };
        let (u0, u1) = (num_extreme(&column(0), false), num_extreme(&column(1), true));
        let (v0, v1) = (num_extreme(&column(2), false), num_extreme(&column(3), true));
        map.insert(
            "reach_mm".into(),
            json!({"x": round_span(u0, u1), "y": round_span(v0, v1), "z": num_f(py_round(py_min2(depth, extent), 3))}),
        );
    }
    Ok(())
}

// --- wire EDM: the box of the wire path ---------------------------------------------------------------

/// `tuple(map(float, point))` of a point with two items.
fn float_pair(point: &Value) -> ScResult<(f64, f64)> {
    Ok((py_float(&point[0])?, py_float(&point[1])?))
}

/// A list or a tuple of exactly two items.
fn is_pair(point: &Value) -> bool {
    matches!(point, Value::Array(items) if items.len() == 2)
}

// py: backend/app/services/machine_reach.py::_arc_points @ 049836331a87
/// The ends of an arc and the points where it crosses an axis direction (its box corners).
pub fn _arc_points(segment: &Value) -> ScResult<Vec<(f64, f64)>> {
    let center = get(segment, "center");
    let radius = _number(get(segment, "radius"));
    let (start, end) = (get(segment, "start"), get(segment, "end"));
    let mut points: Vec<(f64, f64)> = Vec::new();
    for point in [start, end] {
        if is_pair(point) {
            points.push(float_pair(point)?);
        }
    }
    let Some(radius) = radius.filter(|_| is_pair(center) && points.len() == 2) else { return Ok(points) };
    let (cx, cy) = (py_float(&center[0])?, py_float(&center[1])?);
    let first = (points[0].1 - cy).atan2(points[0].0 - cx);
    let last = (points[1].1 - cy).atan2(points[1].0 - cx);
    let ccw = get(segment, "ccw") != &Value::Bool(false);
    let sweep = _number(&num_f(_number(get(segment, "sweep_deg")).unwrap_or(0.0).abs()));
    let two_pi = 2.0 * std::f64::consts::PI;
    // The engine's sweep when it gives one (a full circle has equal ends), else from the ends.
    let span = match sweep {
        Some(sweep) => py_min2(sweep, 360.0) * (std::f64::consts::PI / 180.0),
        None => sc_py::py_mod_f64(if ccw { last - first } else { first - last }, two_pi)?,
    };
    for quarter in 0..4 {
        let angle = quarter as f64 * std::f64::consts::PI / 2.0;
        let offset = if ccw { sc_py::py_mod_f64(angle - first, two_pi)? } else { sc_py::py_mod_f64(first - angle, two_pi)? };
        if offset <= span + 1e-9 {
            points.push((cx + radius * angle.cos(), cy + radius * angle.sin()));
        }
    }
    Ok(points)
}

// py: backend/app/services/machine_reach.py::segments_box @ 10f52730c1f4
/// (x0, y0, x1, y1) of a chain of line and arc segments (wire path, mm), or None when it has no points.
pub fn segments_box(segments: &[Value]) -> ScResult<Option<(f64, f64, f64, f64)>> {
    let mut points: Vec<(f64, f64)> = Vec::new();
    for segment in segments {
        if !is_dict(segment) {
            continue;
        }
        if py_eq(get(segment, "type"), &json!("arc")) {
            points.extend(_arc_points(segment)?);
        } else {
            for point in [get(segment, "start"), get(segment, "end")] {
                if is_pair(point) {
                    points.push(float_pair(point)?);
                }
            }
        }
    }
    if points.is_empty() {
        return Ok(None);
    }
    let xs: Vec<f64> = points.iter().map(|point| point.0).collect();
    let ys: Vec<f64> = points.iter().map(|point| point.1).collect();
    let low = |values: &[f64]| values[1..].iter().fold(values[0], |a, b| py_min2(a, *b));
    let high = |values: &[f64]| values[1..].iter().fold(values[0], |a, b| py_max2(a, *b));
    Ok(Some((low(&xs), low(&ys), high(&xs), high(&ys))))
}
