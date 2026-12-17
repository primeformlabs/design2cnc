//! 1:1 Rust port of `backend/app/services/milling_datum_plan.py` (1471 lines, 47 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! w4 notes: the `plan` of `datum_inputs` is the dict form of `machining_plan.MachiningPlan` (`stock`,
//! `finished_envelope`, `operations` as their `to_dict()`). The contextvar `_TIP_RADIUS` is a thread local
//! (`TipRadius` sets it and puts the old value back on drop, as `_TIP_RADIUS.reset(token)`). The nested functions of
//! `_plan_datums` are the methods of `Ctx`; `_side_reader` is the struct `SideReader`.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_holding_solids::w4::*;
use crate::milling_holding_solids::{nc_frames, nc_rotate, nc_setup_box, nc_setup_origin, nc_turned_frame, py_max2, py_min2, Frame};
use crate::shared::prelude::*;
use std::cell::{Cell, RefCell};

// The datum check limit (mm) until the Admin saves Setup → Processes → CNC milling ``datum_check_limit_mm``.
pub const DEFAULT_LIMIT_MM: f64 = 0.05;
// The probe touches a wall this far into the workpiece below the top face (mm), unless an earlier band decides.
pub const TOUCH_DEPTH_MM: f64 = 5.0;
pub const FACE_AXES: [(&str, [i64; 3]); 6] =
    [(">X", [1, 0, 0]), ("<X", [-1, 0, 0]), (">Y", [0, 1, 0]), ("<Y", [0, -1, 0]), (">Z", [0, 0, 1]), ("<Z", [0, 0, -1])];

fn face_axis_of(face: &str) -> Option<[i64; 3]> {
    FACE_AXES.iter().find(|(k, _)| *k == face).map(|(_, a)| *a)
}

/// ``SELECTORS[axis]``.
fn selector(axis: [i64; 3]) -> ScResult<&'static str> {
    FACE_AXES.iter().find(|(_, a)| *a == axis).map(|(k, _)| *k).ok_or_else(|| ScError::key_error(format!("{axis:?}")))
}

/// ``WALLS[face]``.
fn walls_of(face: &str) -> ScResult<[&'static str; 4]> {
    Ok(match face {
        ">Z" | "<Z" => [">X", "<X", ">Y", "<Y"],
        ">X" | "<X" => [">Y", "<Y", ">Z", "<Z"],
        ">Y" | "<Y" => [">X", "<X", ">Z", "<Z"],
        _ => return Err(ScError::key_error(format!("'{face}'"))),
    })
}

// The setup-frame sides seen from the operator at the table (X along the table, Y from the front edge).
pub const SIDE_NAMES: [((&str, i64), &str); 6] = [
    (("x", -1), "left wall (X-)"),
    (("x", 1), "right wall (X+)"),
    (("y", -1), "front wall (Y-)"),
    (("y", 1), "back wall (Y+)"),
    (("z", 1), "top face"),
    (("z", -1), "bottom face"),
];

fn side_name(axis: &str, sign: i64) -> ScResult<&'static str> {
    SIDE_NAMES.iter().find(|((a, s), _)| *a == axis && *s == sign).map(|(_, n)| *n).ok_or_else(|| ScError::key_error(format!("('{axis}', {sign})")))
}

pub const EDGE_SIDES: [(&str, (&str, i64)); 4] = [("left", ("x", -1)), ("right", ("x", 1)), ("front", ("y", -1)), ("back", ("y", 1))];

fn edge_side(name: &Value) -> Option<(&'static str, i64)> {
    let Value::String(name) = name else { return None };
    EDGE_SIDES.iter().find(|(k, _)| *k == name).map(|(_, v)| *v)
}

fn axis_index(axis: &str) -> ScResult<usize> {
    match axis {
        "x" => Ok(0),
        "y" => Ok(1),
        "z" => Ok(2),
        _ => Err(ScError::key_error(format!("'{axis}'"))),
    }
}

// The touch tool (d2o#2136): Setup → the mill → ``touch_tool`` (kind and tip diameter), else an edge finder with a
// 10 mm tip, named as assumed. A touch keeps the tip and the column above it clear of the holding solids (d2o#2127).
pub const ASSUMED_TOUCH_KIND: &str = "edge_finder";
pub const ASSUMED_TIP_DIAMETER_MM: f64 = 10.0;
pub const TOUCH_TOOL_KINDS: [&str; 3] = ["edge_finder", "probe", "indicator"];
pub const PROBE_RADIUS_MM: f64 = ASSUMED_TIP_DIAMETER_MM / 2.0;

/// ``ASSUMED_TOUCH_TOOL``.
pub fn assumed_touch_tool() -> Value {
    obj(vec![("kind", s(ASSUMED_TOUCH_KIND)), ("tip_diameter_mm", vf(ASSUMED_TIP_DIAMETER_MM))])
}

thread_local! {
    // The tip radius of the plan or check that runs now (``plan_datums``, ``touch_check``): the touch tool of the mill.
    static TIP_RADIUS: Cell<f64> = const { Cell::new(PROBE_RADIUS_MM) };
}

/// ``_TIP_RADIUS.set(value)`` with the reset at drop.
struct TipRadius(f64);

impl TipRadius {
    fn set(value: f64) -> TipRadius {
        TipRadius(TIP_RADIUS.with(|c| c.replace(value)))
    }
}

impl Drop for TipRadius {
    fn drop(&mut self) {
        TIP_RADIUS.with(|c| c.set(self.0));
    }
}

fn s(text: &str) -> Value {
    Value::String(text.to_string())
}

fn empty() -> Value {
    Value::Object(JsonMap::new())
}

fn opt_f(x: Option<f64>) -> Value {
    x.map(vf).unwrap_or(Value::Null)
}

/// A box key such as ``x_max``.
fn bk(axis: &str, end: &str) -> String {
    format!("{axis}_{end}")
}

/// The 6 floats of a solid box (``_solids`` made them floats).
fn sbx(solid: &Value) -> [f64; 6] {
    let b = as_list(get(solid, "box"));
    let mut out = [f64::NAN; 6];
    for (i, v) in b.iter().take(6).enumerate() {
        out[i] = v.as_f64().unwrap_or(f64::NAN);
    }
    out
}

// py: backend/app/services/milling_datum_plan.py::_r @ b0b7600450f0
/// The tip radius of the touch tool of the plan that runs now (mm).
pub fn _r() -> f64 {
    TIP_RADIUS.with(|c| c.get())
}

// py: backend/app/services/milling_datum_plan.py::touch_tool @ 6b3c84ee716f
pub fn touch_tool(values: &Value) -> ScResult<Value> {
    let given = if is_dict(values) { get(values, "touch_tool") } else { &NONE };
    let e = empty();
    let given = if is_dict(given) { given } else { &e };
    let tip = _number(get(given, "tip_diameter_mm"));
    let kind = sc_py::py_strip(&py_str(or(get(given, "kind"), &s(""))), None).to_lowercase();
    if let Some(tip) = tip.filter(|t| *t != 0.0) {
        let kind = if TOUCH_TOOL_KINDS.contains(&kind.as_str()) { kind } else { ASSUMED_TOUCH_KIND.to_string() };
        return Ok(obj(vec![("kind", s(&kind)), ("tip_diameter_mm", vf(tip)), ("source", s("setup"))]));
    }
    Ok(merge(&[&assumed_touch_tool(), &obj(vec![("source", s("assumed"))])]))
}

// The free space between the probe ball and the holding, and between the ball and the parallels (mm).
pub const TOUCH_MARGIN_MM: f64 = 0.5;
// The fixed jaw of a machine vise on the table: the back jaw, unless the vise item says otherwise.
pub const FIXED_JAW_DEFAULT: &str = "back";
pub const EPS: f64 = 1e-6;
// The placement view rounds the table positions to 0.1 mm.
pub const TOUCH_TOLERANCE_MM: f64 = 0.1;
// The deepest touch below the workpiece top that the probe reaches (mm) without the Setup value ``stylus_reach_mm``.
pub const ASSUMED_STYLUS_REACH_MM: f64 = 50.0;
// The step (mm) of the touch positions along a wall that a strap covers (d2o#2127 follow-up).
pub const SLIDE_STEP_MM: f64 = 5.0;
// The strap clamp solids that keep the clamp clearance round them (``milling_holding_solids``).
pub const CLAMP_KINDS: [&str; 4] = ["strap", "nut", "stud", "block"];

// py: backend/app/services/milling_datum_plan.py::_number @ 018e696feb14
pub fn _number(value: &Value) -> Option<f64> {
    match value {
        Value::Number(n) => n.as_f64().filter(|f| f.is_finite()),
        _ => None,
    }
}

// py: backend/app/services/milling_datum_plan.py::_box @ b0aa2743386f
pub fn _box(length: f64, width: f64, height: f64, centre: [f64; 3]) -> Value {
    let half = [length / 2.0, width / 2.0, height / 2.0];
    let mut m = JsonMap::new();
    for (index, axis) in ["x", "y", "z"].iter().enumerate() {
        for side in ["min", "max"] {
            m.insert(bk(axis, side), vf(centre[index] + if side == "max" { half[index] } else { -half[index] }));
        }
    }
    Value::Object(m)
}

fn rounded_box(bx: &Value, digits: i32) -> ScResult<Value> {
    let mut m = JsonMap::new();
    if let Some(d) = as_dict(bx) {
        for (k, v) in d {
            m.insert(k.clone(), vf(py_round(py_float(v)?, digits)));
        }
    }
    Ok(Value::Object(m))
}

// py: backend/app/services/milling_datum_plan.py::datum_inputs @ b602a94e087e
/// ``plan``: the dict form of the machining plan (``stock``, ``finished_envelope``, ``operations``); ``config``: Null is
/// None.
pub fn datum_inputs(plan: &Value, config: &Value) -> ScResult<Option<Value>> {
    let e = empty();
    let stock = or(get(plan, "stock"), &e);
    let finished = or(get(plan, "finished_envelope"), &e);
    let sizes: Vec<Option<f64>> = ["length", "width", "height"].iter().map(|k| _number(get(stock, k))).collect();
    let parts: Vec<Option<f64>> = ["length", "width", "height"].iter().map(|k| _number(get(finished, k))).collect();
    if sizes.iter().chain(parts.iter()).any(|v| v.map(|v| v <= 0.0).unwrap_or(true)) {
        return Ok(None);
    }
    let sizes: Vec<f64> = sizes.into_iter().map(|v| v.unwrap()).collect();
    let parts: Vec<f64> = parts.into_iter().map(|v| v.unwrap()).collect();
    let offset = _number(get(or(get(stock, "datums"), &e), "stock_center_offset_mm")).filter(|v| *v != 0.0).unwrap_or(0.0);
    let centre_v = get(finished, "center_mm");
    let centre = if is_list(centre_v) && as_list(centre_v).len() >= 3 {
        let c = as_list(centre_v);
        [0, 1, 2].map(|i| _number(&c[i]).filter(|v| *v != 0.0).unwrap_or(0.0))
    } else {
        [0.0, 0.0, 0.0]
    };
    let finished_box = _box(parts[0], parts[1], parts[2], centre);
    let mut machined: Vec<Value> = vec![];
    let mut machined_features: Vec<Value> = vec![];
    let face_to_part_pt = |face_s: &str, cx: f64, cy: f64| -> [f64; 3] {
        match face_s {
            ">Z" | "<Z" => [centre[0] + cx, centre[1] + cy, centre[2]],
            ">X" | "<X" => [centre[0], centre[1] + cx, centre[2] + cy],
            _ => [centre[0] + cx, centre[1], centre[2] + cy],
        }
    };
    let face_extent = |face_s: &str| -> f64 {
        match face_s {
            ">Z" | "<Z" => parts[2],
            ">X" | "<X" => parts[0],
            _ => parts[1],
        }
    };
    for operation in as_list(get(plan, "operations")) {
        let params = or(get(operation, "params"), &e);
        let (rank, face) = (get(params, "setup_rank"), get(params, "face_selector"));
        let face_ok = matches!(face, Value::String(f) if face_axis_of(f).is_some());
        if !py_eq(get(operation, "status"), &s("ready")) || !is_int(rank) || !face_ok {
            continue;
        }
        let face_s = py_str(face);
        let axis_vec = face_axis_of(&face_s).unwrap();
        let kind = get(operation, "operation_type");
        let kind_s = py_str(kind);
        if py_eq(kind, &s("face_mill")) {
            machined.push(obj(vec![("rank", rank.clone()), ("face", face.clone()), ("band", Value::Null), ("operation", get(operation, "id").clone())]));
        } else if py_eq(kind, &s("finish_envelope")) && (face_s == ">Z" || face_s == "<Z") {
            let (z_max, z_min) = (ff(&finished_box, "z_max")?, ff(&finished_box, "z_min")?);
            let height = z_max - z_min;
            let depth = py_min2(_number(get(params, "depth")).filter(|v| *v != 0.0).unwrap_or(height), height);
            let band = if face_s == ">Z" { (z_max - depth, z_max) } else { (z_min, z_min + depth) };
            for wall in walls_of(&face_s)? {
                machined.push(obj(vec![
                    ("rank", rank.clone()),
                    ("face", s(wall)),
                    ("band", obj(vec![("axis", s("z")), ("range", vfl(&[py_round(band.0, 4), py_round(band.1, 4)]))])),
                    ("operation", get(operation, "id").clone()),
                ]));
            }
        } else if matches!(kind_s.as_str(), "drill" | "side_drill" | "bore" | "side_bore_rough" | "side_bore_finish") {
            let ext = face_extent(&face_s);
            for (hi, hole) in as_list(get(params, "holes")).iter().enumerate() {
                let (Some(cx), Some(cy), Some(dia)) = (
                    _number(get(hole, "cx")),
                    _number(get(hole, "cy")),
                    _number(get(hole, "diameter")).filter(|&d| d > 0.0),
                ) else {
                    continue;
                };
                let depth = _number(get(hole, "depth")).unwrap_or(ext);
                let is_through = truthy(get(hole, "through")) || depth >= ext - 0.5;
                let threaded = truthy(get(hole, "tapped_hole")) || truthy(get(hole, "threaded"));
                let feat_kind = if kind_s.contains("bore") || py_eq(get(hole, "method"), &s("circular_interpolation")) {
                    "bore"
                } else {
                    "hole"
                };
                let hole_id = if truthy(get(hole, "id")) {
                    py_str(get(hole, "id"))
                } else {
                    format!("{}_h{}", py_str(get(operation, "id")), hi + 1)
                };
                let pt = face_to_part_pt(&face_s, cx, cy);
                machined_features.push(obj(vec![
                    ("rank", rank.clone()),
                    ("face", face.clone()),
                    ("axis", json!(axis_vec.to_vec())),
                    ("kind", s(feat_kind)),
                    ("id", s(&hole_id)),
                    ("operation", get(operation, "id").clone()),
                    ("center_mm", vfl(&[py_round(pt[0], 4), py_round(pt[1], 4), py_round(pt[2], 4)])),
                    ("dia_mm", vf(py_round(dia, 4))),
                    ("depth_mm", vf(py_round(depth, 4))),
                    ("is_through", json!(is_through)),
                    ("threaded", json!(threaded)),
                ]));
            }
        } else if matches!(kind_s.as_str(), "pocket" | "profile_pocket_exact" | "slot") {
            let (Some(length), Some(width)) = (
                _number(get(params, "length")).filter(|&v| v > 0.0),
                _number(get(params, "width")).filter(|&v| v > 0.0),
            ) else {
                continue;
            };
            let cx = _number(get(params, "cx")).unwrap_or(0.0);
            let cy = _number(get(params, "cy")).unwrap_or(0.0);
            let ext = face_extent(&face_s);
            let depth = _number(get(params, "depth")).unwrap_or(0.0);
            let is_through = truthy(get(params, "through")) || (depth > 0.0 && depth >= ext - 0.5);
            let pt = face_to_part_pt(&face_s, cx, cy);
            let feat_id = if let Some(first_fid) = as_list(get(operation, "feature_ids")).first() {
                py_str(first_fid)
            } else {
                py_str(get(operation, "id"))
            };
            machined_features.push(obj(vec![
                ("rank", rank.clone()),
                ("face", face.clone()),
                ("axis", json!(axis_vec.to_vec())),
                ("kind", s(if kind_s == "slot" { "slot" } else { "pocket" })),
                ("id", s(&feat_id)),
                ("operation", get(operation, "id").clone()),
                ("center_mm", vfl(&[py_round(pt[0], 4), py_round(pt[1], 4), py_round(pt[2], 4)])),
                ("length_mm", vf(py_round(length, 4))),
                ("width_mm", vf(py_round(width, 4))),
                ("depth_mm", vf(py_round(depth, 4))),
                ("is_through", json!(is_through)),
            ]));
        }
    }
    let tolerance = if truthy(config) { datum_tolerance_mm(config)? } else { None };
    let mut pairs = vec![
        ("stock_box", rounded_box(&_box(sizes[0], sizes[1], sizes[2], [0.0, 0.0, offset]), 4)?),
        ("finished_box", rounded_box(&finished_box, 4)?),
        ("machined", Value::Array(machined)),
    ];
    if !machined_features.is_empty() {
        pairs.push(("machined_features", Value::Array(machined_features)));
    }
    if let Some(t) = tolerance {
        pairs.push(("datum_tolerance_mm", vf(t)));
    }
    Ok(Some(obj(pairs)))
}

// py: backend/app/services/milling_datum_plan.py::_part_face @ f12f74ce28f2
pub fn _part_face(frame: &Frame, axis: &str, sign: i64) -> ScResult<String> {
    let row = frame[axis_index(axis)?];
    Ok(selector(row.map(|v| sign * v))?.to_string())
}

// py: backend/app/services/milling_datum_plan.py::_state_box @ e72ae1c52880
pub fn _state_box(stock_box: &Value, state: &Value) -> ScResult<Value> {
    let keys: Vec<String> = ["x", "y", "z"].iter().flat_map(|a| ["min", "max"].map(|e| bk(a, e))).collect();
    if !is_dict(state) || !keys.iter().all(|k| matches!(get(state, k), Value::Number(_))) {
        return Ok(stock_box.clone());
    }
    let mut m = JsonMap::new();
    for axis in ["x", "y", "z"] {
        let centre = (ff(stock_box, &bk(axis, "min"))? + ff(stock_box, &bk(axis, "max"))?) / 2.0;
        for end in ["min", "max"] {
            m.insert(bk(axis, end), vf(centre + py_float(get(state, &bk(axis, end)))?));
        }
    }
    Ok(Value::Object(m))
}

// py: backend/app/services/milling_datum_plan.py::_local_box @ f4ce44e3310f
pub fn _local_box(frame: &Frame, bx: &Value, origin: [f64; 3]) -> ScResult<Value> {
    let turned = nc_setup_box(frame, bx)?;
    let mut m = JsonMap::new();
    for (index, axis) in ["x", "y", "z"].iter().enumerate() {
        for side in ["min", "max"] {
            m.insert(bk(axis, side), vf(ff(&turned, &bk(axis, side))? - origin[index]));
        }
    }
    Ok(Value::Object(m))
}

// py: backend/app/services/milling_datum_plan.py::_fmt @ 77dd59c44812
pub fn _fmt(value: f64) -> String {
    if value.abs() > 5e-4 {
        ff_spec("+.3f", value).replace('+', "")
    } else {
        "0.000".to_string()
    }
}

// py: backend/app/services/milling_datum_plan.py::_solids @ 3c85e1c81885
pub fn _solids(placed: Option<&Value>) -> ScResult<Vec<Value>> {
    let e = empty();
    let placed = placed.unwrap_or(&e);
    let view = or(get(placed, "view"), &e);
    let clearance = if py_eq(get(placed, "holding"), &s("clamps")) {
        _number(get(view, "clamp_clearance_mm")).filter(|v| *v != 0.0).unwrap_or(0.0)
    } else {
        0.0
    };
    let mut found = vec![];
    let one = json!(1);
    for solid in items_if_list(get(view, "solids")) {
        let bx = if is_dict(solid) { get(solid, "box") } else { &NONE };
        if is_list(bx) && as_list(bx).len() == 6 && py_int_of(or(get(solid, "clamping"), &one))? == 1 {
            let mut b = floats(bx)?;
            let kind = get(solid, "kind");
            if clearance > 0.0 && matches!(kind, Value::String(k) if CLAMP_KINDS.contains(&k.as_str())) {
                b = vec![b[0] - clearance, b[1] + clearance, b[2] - clearance, b[3] + clearance, b[4], b[5]];
            }
            found.push(merge(&[solid, &obj(vec![("box", vfl(&b))])]));
        }
    }
    Ok(found)
}

// py: backend/app/services/milling_datum_plan.py::_label @ a1970804bdaf
pub fn _label(solid: Option<&Value>) -> String {
    let e = empty();
    let solid = solid.unwrap_or(&e);
    py_str(or(or(get(solid, "label"), get(solid, "kind")), &s("holding")))
}

// py: backend/app/services/milling_datum_plan.py::_top_point @ c463a6f31d8c
pub fn _top_point(xs: (f64, f64), ys: (f64, f64), z: f64, solids: &[Value], prefer: (f64, f64)) -> (Option<Value>, Option<Value>) {
    let d = _r() + TOUCH_MARGIN_MM;
    let (lo_x, hi_x) = if xs.1 - xs.0 > 2.0 * d { (xs.0 + d, xs.1 - d) } else { ((xs.0 + xs.1) / 2.0, (xs.0 + xs.1) / 2.0) };
    let (lo_y, hi_y) = if ys.1 - ys.0 > 2.0 * d { (ys.0 + d, ys.1 - d) } else { ((ys.0 + ys.1) / 2.0, (ys.0 + ys.1) / 2.0) };
    let mut grid = vec![];
    for i in 0..5 {
        for j in 0..5 {
            grid.push((lo_x + i as f64 * (hi_x - lo_x) / 4.0, lo_y + j as f64 * (hi_y - lo_y) / 4.0));
        }
    }
    let first = (py_min2(py_max2(prefer.0, lo_x), hi_x), py_min2(py_max2(prefer.1, lo_y), hi_y));
    let dist = |p: &(f64, f64)| (p.0 - first.0) * (p.0 - first.0) + (p.1 - first.1) * (p.1 - first.1);
    grid.sort_by(|a, b| dist(a).partial_cmp(&dist(b)).unwrap_or(std::cmp::Ordering::Equal));
    let mut blocked: Option<Value> = None;
    for (x, y) in std::iter::once(first).chain(grid) {
        match _above(x, y, z, solids) {
            None => return (Some(vfl(&[py_round(x, 3), py_round(y, 3), py_round(z, 3)])), None),
            Some(solid) => {
                if blocked.is_none() {
                    blocked = Some(solid.clone());
                }
            }
        }
    }
    (None, blocked)
}

// py: backend/app/services/milling_datum_plan.py::_support_problem @ fccc28f08bde
pub fn _support_problem(x: f64, y: f64, z: f64, solids: &[Value]) -> Option<String> {
    if let Some(solid) = _above(x, y, z, solids) {
        return Some(format!("is under the {}", _label(Some(solid))));
    }
    let r = _r();
    let plates: Vec<&Value> = solids.iter().filter(|solid| py_eq(get(solid, "kind"), &s("sub_plate"))).collect();
    if !plates.is_empty()
        && !plates.iter().map(|solid| sbx(solid)).any(|b| b[0] <= x - r + EPS && x + r <= b[1] + EPS && b[2] <= y - r + EPS && y + r <= b[3] + EPS)
    {
        return Some("is not on the sub-plate".into());
    }
    None
}

// py: backend/app/services/milling_datum_plan.py::_plate_problem @ d86ac80fc54b
pub fn _plate_problem(axis: &str, sign: i64, coordinate: f64, across: f64, z: f64, solids: &[Value]) -> ScResult<Option<String>> {
    if let Some(solid) = _blocking(axis, sign, coordinate, across, z, solids) {
        return Ok(Some(format!("is inside or under the {}", _label(Some(solid)))));
    }
    let (r, index) = (_r(), axis_index(axis)?);
    let (low, high) = if axis == "y" { (0, 1) } else { (2, 3) };
    let on_plate = solids.iter().any(|solid| {
        let b = sbx(solid);
        py_eq(get(solid, "kind"), &s("angle_plate"))
            && (if sign < 0 { b[2 * index] >= coordinate - TOUCH_TOLERANCE_MM } else { b[2 * index + 1] <= coordinate + TOUCH_TOLERANCE_MM })
            && b[low] <= across - r + EPS
            && across + r <= b[high] + EPS
            && b[4] + EPS < z
            && z < b[5] + EPS
    });
    Ok(if on_plate { None } else { Some("is not on the face of an angle plate".into()) })
}

// py: backend/app/services/milling_datum_plan.py::_beside @ b61ad5fa9b6d
pub fn _beside(axis: &str, sign: i64, coordinate: f64, across: f64) -> ((f64, f64), (f64, f64)) {
    let r = _r();
    let far = coordinate + sign as f64 * 2.0 * r;
    let along = (py_min2(coordinate, far), py_max2(coordinate, far));
    let other = (across - r, across + r);
    if axis == "x" {
        (along, other)
    } else {
        (other, along)
    }
}

// py: backend/app/services/milling_datum_plan.py::_in_plan @ f402f4f3fe66
pub fn _in_plan(bx: &[f64; 6], xs: (f64, f64), ys: (f64, f64)) -> bool {
    py_min2(xs.1, bx[1]) - py_max2(xs.0, bx[0]) > TOUCH_TOLERANCE_MM && py_min2(ys.1, bx[3]) - py_max2(ys.0, bx[2]) > TOUCH_TOLERANCE_MM
}

// py: backend/app/services/milling_datum_plan.py::_wall_top @ 30fdfdb87d07
pub fn _wall_top(axis: &str, sign: i64, coordinate: f64, across: f64, solids: &[Value]) -> Option<(f64, String)> {
    let (xs, ys) = _beside(axis, sign, coordinate, across);
    let mut best: Option<(f64, String)> = None;
    for solid in solids {
        let b = sbx(solid);
        if !_in_plan(&b, xs, ys) {
            continue;
        }
        let item = (b[5], py_str(or(or(get(solid, "label"), get(solid, "kind")), &s("holding"))));
        best = match best {
            None => Some(item),
            Some(cur) => {
                if item.0 > cur.0 || (item.0 == cur.0 && item.1 > cur.1) {
                    Some(item)
                } else {
                    Some(cur)
                }
            }
        };
    }
    best
}

// py: backend/app/services/milling_datum_plan.py::_blocking @ fc2582473afd
pub fn _blocking<'a>(axis: &str, sign: i64, coordinate: f64, across: f64, z: f64, solids: &'a [Value]) -> Option<&'a Value> {
    let (xs, ys) = _beside(axis, sign, coordinate, across);
    solids.iter().find(|solid| {
        let b = sbx(solid);
        _in_plan(&b, xs, ys) && b[5] - (z - _r()) > TOUCH_TOLERANCE_MM
    })
}

// py: backend/app/services/milling_datum_plan.py::_above @ b4cbdb39ff00
pub fn _above<'a>(x: f64, y: f64, z: f64, solids: &'a [Value]) -> Option<&'a Value> {
    let r = _r();
    solids.iter().find(|solid| {
        let b = sbx(solid);
        _in_plan(&b, (x - r, x + r), (y - r, y + r)) && b[5] - z > TOUCH_TOLERANCE_MM
    })
}

// py: backend/app/services/milling_datum_plan.py::_across @ 24e2302a7bdd
pub fn _across(surface: &Value, axis: &str) -> ScResult<f64> {
    let e = empty();
    let surface = or(surface, &e);
    let at_v = get(surface, "touch_at");
    if is_list(at_v) && as_list(at_v).len() == 2 && py_eq(&as_list(at_v)[0], &s(axis)) {
        return py_float(&as_list(at_v)[1]);
    }
    let window = get(surface, "window");
    if is_list(window) && as_list(window).len() == 3 && py_eq(&as_list(window)[0], &s(axis)) {
        let w = as_list(window);
        return Ok((py_float(&w[1])? + py_float(&w[2])?) / 2.0);
    }
    Ok(0.0)
}

/// A band in the setup frame: (axis, low, high).
pub type Band = (&'static str, f64, f64);

// py: backend/app/services/milling_datum_plan.py::_band_in_setup @ a5603f2104c7
pub fn _band_in_setup(frame: &Frame, origin: [f64; 3], band: &Value, finished: &Value) -> ScResult<Option<Band>> {
    if !truthy(band) {
        return Ok(None);
    }
    let index = axis_index(&py_str(idx(band, "axis")?))?;
    let mut ends: Vec<[f64; 3]> = vec![];
    for value in as_list(idx(band, "range")?) {
        let mut point = [0.0; 3];
        for (i, axis) in ["x", "y", "z"].iter().enumerate() {
            point[i] = (ff(finished, &bk(axis, "min"))? + ff(finished, &bk(axis, "max"))?) / 2.0;
        }
        point[index] = py_float(value)?;
        let local = nc_rotate(frame, point);
        ends.push([local[0] - origin[0], local[1] - origin[1], local[2] - origin[2]]);
    }
    let (e0, e1) = (at_end(&ends, 0)?, at_end(&ends, 1)?);
    for (i, axis) in ["x", "y", "z"].iter().enumerate() {
        if (e0[i] - e1[i]).abs() > 1e-9 || frame[i][index].abs() == 1 {
            return Ok(Some((axis, py_min2(e0[i], e1[i]), py_max2(e0[i], e1[i]))));
        }
    }
    Ok(None)
}

fn at_end(ends: &[[f64; 3]], i: usize) -> ScResult<[f64; 3]> {
    ends.get(i).copied().ok_or_else(|| ScError::index_error("list index out of range"))
}

/// ``machined_before``: part face → ``{setup, band, bands, whole}``.
pub type Machined = IndexMap<String, Value>;

// py: backend/app/services/milling_datum_plan.py::_add_machined @ 538ff268f6a4
pub fn _add_machined(machined_before: &mut Machined, inputs: &Value, rank: &Value, number: i64) -> ScResult<()> {
    for item in as_list(get(inputs, "machined")) {
        if !py_eq(get(item, "rank"), rank) || !truthy(get(item, "face")) {
            continue;
        }
        let face = py_str(idx(item, "face")?);
        let found = machined_before.entry(face).or_insert_with(|| {
            obj(vec![("setup", json!(number)), ("band", get(item, "band").clone()), ("bands", json!([])), ("whole", json!(false))])
        });
        if truthy(get(item, "band")) {
            if let Some(Value::Array(bands)) = found.get_mut("bands") {
                bands.push(item["band"].clone());
            }
        } else {
            set(found, "whole", json!(true));
        }
    }
    Ok(())
}

/// The side reader of one setup (``_side_reader``): ``side`` and ``coverage``.
pub struct SideReader<'a> {
    pub frame: Frame,
    pub origin: [f64; 3],
    pub raw: Value,
    pub done: Value,
    pub machined_before: &'a Machined,
    pub finished_box: &'a Value,
}

// py: backend/app/services/milling_datum_plan.py::_side_reader @ f0aec6dbcca7
// py-suspect-ok: the closures `side` and `coverage` are the methods of SideReader
pub fn _side_reader<'a>(frame: Frame, origin: [f64; 3], raw: Value, done: Value, machined_before: &'a Machined,
                        finished_box: &'a Value) -> SideReader<'a> {
    SideReader { frame, origin, raw, done, machined_before, finished_box }
}

impl<'a> SideReader<'a> {
    /// ``side(axis, sign)``.
    pub fn side(&self, axis_name: &str, sign: i64) -> ScResult<Value> {
        let part_face = _part_face(&self.frame, axis_name, sign)?;
        let earlier = self.machined_before.get(&part_face);
        let key = bk(axis_name, if sign > 0 { "max" } else { "min" });
        let e = empty();
        let earlier_v = earlier.unwrap_or(&e);
        let band = _band_in_setup(&self.frame, self.origin, get(earlier_v, "band"), self.finished_box)?;
        let window = match band {
            Some(b) if b.0 != "z" => json!([b.0, vf(py_round(b.1 + 0.5, 3)), vf(py_round(b.2 - 0.5, 3))]),
            _ => Value::Null,
        };
        let src = if earlier.is_some() { &self.done } else { &self.raw };
        let mut pairs = vec![
            ("side", s(side_name(axis_name, sign)?)),
            ("part_face", s(&part_face)),
            ("state", s(if earlier.is_some() { "machined" } else { "raw" })),
            ("machined_in_setup", get(earlier_v, "setup").clone()),
            ("coordinate_mm", vf(py_round(ff(src, &key)?, 4))),
            ("band", get(earlier_v, "band").clone()),
            ("window", window),
        ];
        if let Some(b) = band {
            pairs.push(("setup_band", json!([b.0, vf(py_round(b.1, 4)), vf(py_round(b.2, 4))])));
        }
        Ok(obj(pairs))
    }

    /// ``side.coverage(axis, sign)``.
    pub fn coverage(&self, axis_name: &str, sign: i64) -> ScResult<(Vec<Band>, bool)> {
        let e = empty();
        let earlier = self.machined_before.get(&_part_face(&self.frame, axis_name, sign)?).unwrap_or(&e);
        let mut bands = vec![];
        for item in as_list(get(earlier, "bands")) {
            if let Some(found) = _band_in_setup(&self.frame, self.origin, item, self.finished_box)? {
                bands.push(found);
            }
        }
        Ok((bands, truthy(get(earlier, "whole"))))
    }
}

// py: backend/app/services/milling_datum_plan.py::_union_covers @ a849332784b0
pub fn _union_covers(bands: &[Band], axis: &str, low: f64, high: f64) -> bool {
    let mut spans: Vec<(f64, f64)> = bands.iter().filter(|b| b.0 == axis).map(|b| (b.1, b.2)).collect();
    spans.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let mut reach = low;
    for (start, end) in spans {
        if start > reach + 0.5 {
            break;
        }
        reach = py_max2(reach, end);
    }
    reach >= high - 0.5
}

// py: backend/app/services/milling_datum_plan.py::plan_datums @ 0afd047d8e5b
/// ``inputs``, ``tool``: Null is None; ``placements``: None is no placements.
pub fn plan_datums(setups: &[Value], inputs: &Value, placements: Option<&[Value]>, limit_mm: Option<f64>, stylus_reach_mm: Option<f64>,
                   tool: &Value) -> ScResult<Value> {
    let tool = if truthy(tool) && _number(get(tool, "tip_diameter_mm")).map(|t| t != 0.0).unwrap_or(false) {
        tool.clone()
    } else {
        merge(&[&assumed_touch_tool(), &obj(vec![("source", s("assumed"))])])
    };
    let plan = {
        let _token = TipRadius::set(py_float(idx(&tool, "tip_diameter_mm")?)? / 2.0);
        _plan_datums(setups, inputs, placements, limit_mm, stylus_reach_mm)?
    };
    let entries: Vec<Value> = as_list(get(&plan, "setups")).iter().map(|entry| merge(&[entry, &obj(vec![("touch_tool", tool.clone())])])).collect();
    Ok(merge(&[&plan, &obj(vec![("touch_tool", tool), ("setups", Value::Array(entries))])]))
}

/// ``EDGE_SIDES_BY_NAME.get(name)``.
fn side_key(name: &Value) -> Option<(&'static str, i64)> {
    let Value::String(name) = name else { return None };
    SIDE_NAMES.iter().find(|(_, n)| *n == name).map(|(k, _)| *k)
}

/// A setup axis tuple of ``setup["axis"]`` that is a key of ``FRAMES``, else None (a dict gives ``tuple(keys)``, no key).
fn frame_axis(value: &Value) -> Option<[i64; 3]> {
    let items = items_if_list(value);
    if items.len() != 3 {
        return None;
    }
    let mut out = [0i64; 3];
    for (i, item) in items.iter().enumerate() {
        let f = match item {
            Value::Number(n) => n.as_f64()?,
            Value::Bool(b) => *b as i64 as f64,
            _ => return None,
        };
        if f.fract() != 0.0 {
            return None;
        }
        out[i] = f as i64;
    }
    nc_frames(out).map(|_| out)
}

/// ``AXIS_NAMES[axis]`` (``milling_nc_post.AXIS_NAMES``; the axis is a key of ``FRAMES``).
fn axis_name(axis: [i64; 3]) -> &'static str {
    crate::milling_nc_post::AXIS_NAMES.iter().find(|(key, _)| *key == axis).map(|(_, name)| *name).unwrap_or("-Y")
}

pub use crate::milling_nc_post::WORK_OFFSETS;

/// ``{key: item}`` of the placements (a later item wins), looked up with ``key in by_x``.
fn lookup<'a>(items: &[&'a Value], key_name: &str, key: &Value) -> Option<Option<&'a Value>> {
    items.iter().rev().find(|item| py_eq(get(item, key_name), key)).map(|item| Some(*item))
}

/// The ``{**a, **b}`` update of a dict in place.
fn update(target: &mut Value, pairs: Vec<(&str, Value)>) {
    for (k, v) in pairs {
        set(target, k, v);
    }
}

fn setdefault(target: &mut Value, key: &str, value: Value) {
    if let Value::Object(m) = target {
        if !m.contains_key(key) {
            m.insert(key.to_string(), value);
        }
    }
}

/// The nested functions of one setup of ``_plan_datums``.
struct Ctx<'a> {
    side: SideReader<'a>,
    frame: Frame,
    origin: [f64; 3],
    finished_box: &'a Value,
    raw: Value,
    done: Value,
    top: Value,
    seat: Value,
    solids: Vec<Value>,
    placed: Value,
    stops: Vec<(&'static str, i64)>,
    blocked: Vec<(&'static str, i64)>,
    in_jaws: bool,
    workpiece_top: f64,
    reach: f64,
    touched: &'a RefCell<IndexMap<String, (usize, f64)>>,
    short_reach: Cell<bool>,
}

fn state_text(wall: &Value) -> String {
    if py_eq(get(wall, "state"), &s("machined")) {
        format!("machined in setup {}", py_str(get(wall, "machined_in_setup")))
    } else {
        "raw".to_string()
    }
}

/// The CPython iteration order of a set of floats built by adding ``first`` one by one, then ``| {extra}``.
fn py_float_set_order(first: &[f64], extra: f64) -> Vec<f64> {
    #[derive(Clone)]
    struct PySet {
        table: Vec<Option<(f64, i64)>>,
        mask: usize,
        fill: usize,
        used: usize,
    }
    fn frexp(v: f64) -> (f64, i32) {
        if v == 0.0 || !v.is_finite() {
            return (v, 0);
        }
        let bits = v.to_bits();
        let exp = ((bits >> 52) & 0x7ff) as i32;
        if exp == 0 {
            let (m, e) = frexp(v * 2f64.powi(54));
            return (m, e - 54);
        }
        (f64::from_bits((bits & !(0x7ffu64 << 52)) | (1022u64 << 52)), exp - 1022)
    }
    fn hash(v: f64) -> i64 {
        const MODULUS: u64 = (1u64 << 61) - 1;
        let (mut m, mut e) = frexp(v);
        let mut sign: i64 = 1;
        if m < 0.0 {
            sign = -1;
            m = -m;
        }
        let mut x: u64 = 0;
        while m != 0.0 {
            x = ((x << 28) & MODULUS) | x >> (61 - 28);
            m *= 268435456.0;
            e -= 28;
            let y = m as u64;
            m -= y as f64;
            x += y;
            if x >= MODULUS {
                x -= MODULUS;
            }
        }
        let e = if e >= 0 { (e % 61) as u32 } else { (61 - 1 - ((-1 - e) % 61)) as u32 };
        x = ((x << e) & MODULUS) | x >> (61 - e);
        let x = (x as i64).wrapping_mul(sign);
        if x == -1 {
            -2
        } else {
            x
        }
    }
    impl PySet {
        fn new() -> PySet {
            PySet { table: vec![None; 8], mask: 7, fill: 0, used: 0 }
        }
        fn insert_clean(table: &mut [Option<(f64, i64)>], mask: usize, key: f64, h: i64) {
            let mut perturb = h as u64;
            let mut i = (h as u64 as usize) & mask;
            loop {
                if table[i].is_none() {
                    table[i] = Some((key, h));
                    return;
                }
                if i + 9 <= mask {
                    for j in 1..=9 {
                        if table[i + j].is_none() {
                            table[i + j] = Some((key, h));
                            return;
                        }
                    }
                }
                perturb >>= 5;
                i = (i.wrapping_mul(5).wrapping_add(1).wrapping_add(perturb as usize)) & mask;
            }
        }
        fn resize(&mut self, minused: usize) {
            let mut newsize = 8usize;
            while newsize <= minused {
                newsize <<= 1;
            }
            let mut table = vec![None; newsize];
            for entry in self.table.iter().flatten() {
                PySet::insert_clean(&mut table, newsize - 1, entry.0, entry.1);
            }
            self.table = table;
            self.mask = newsize - 1;
            self.fill = self.used;
        }
        fn add(&mut self, key: f64, h: i64) {
            let mask = self.mask;
            let mut perturb = h as u64;
            let mut i = (h as u64 as usize) & mask;
            loop {
                let probes = if i + 9 <= mask { 9 } else { 0 };
                for k in 0..=probes {
                    match self.table[i + k] {
                        None => {
                            self.table[i + k] = Some((key, h));
                            self.fill += 1;
                            self.used += 1;
                            if self.fill * 5 >= mask * 3 {
                                let used = self.used;
                                self.resize(if used > 50000 { used * 2 } else { used * 4 });
                            }
                            return;
                        }
                        Some((other, oh)) => {
                            if oh == h && other == key {
                                return;
                            }
                        }
                    }
                }
                perturb >>= 5;
                i = (i.wrapping_mul(5).wrapping_add(1).wrapping_add(perturb as usize)) & mask;
            }
        }
        fn merge(&mut self, other: &PySet) {
            if other.used == 0 {
                return;
            }
            if (self.fill + other.used) * 5 >= self.mask * 3 {
                let n = (self.used + other.used) * 2;
                self.resize(n);
            }
            if self.fill == 0 && self.mask == other.mask && other.fill == other.used {
                self.table = other.table.clone();
                self.fill = other.fill;
                self.used = other.used;
                return;
            }
            if self.fill == 0 {
                self.fill = other.used;
                self.used = other.used;
                let mask = self.mask;
                for entry in other.table.iter().flatten() {
                    PySet::insert_clean(&mut self.table, mask, entry.0, entry.1);
                }
                return;
            }
            for entry in other.table.iter().flatten() {
                self.add(entry.0, entry.1);
            }
        }
    }
    let mut a = PySet::new();
    for v in first {
        a.add(*v, hash(*v));
    }
    let mut b = PySet::new();
    b.add(extra, hash(extra));
    let mut result = PySet::new();
    result.merge(&a);
    result.merge(&b);
    result.table.iter().flatten().map(|e| e.0).collect()
}

impl<'a> Ctx<'a> {
    fn rb(&self, key: &str) -> ScResult<f64> {
        ff(&self.raw, key)
    }

    fn holding_is(&self, name: &str) -> bool {
        py_eq(get(&self.placed, "holding"), &s(name))
    }

    fn held(&self, wall: &Value) -> ScResult<Option<(f64, String)>> {
        let (axis_name, sign) = side_key(get(wall, "side")).unwrap_or(("z", 0));
        if axis_name == "z" {
            return Ok(None);
        }
        let other = if axis_name == "x" { "y" } else { "x" };
        Ok(_wall_top(axis_name, sign, ff(wall, "coordinate_mm")?, _across(wall, other)?, &self.solids))
    }

    fn top_point(&self, face: &Value) -> ScResult<(Option<Value>, Option<Value>)> {
        let bx = if py_eq(idx(face, "state")?, &s("machined")) { &self.done } else { &self.raw };
        let mut xs = (ff(bx, "x_min")?, ff(bx, "x_max")?);
        let mut ys = (ff(bx, "y_min")?, ff(bx, "y_max")?);
        let window = get(face, "window");
        if truthy(window) && py_eq(at(window, 0)?, &s("x")) {
            xs = (py_max2(xs.0, py_float(at(window, 1)?)?), py_min2(xs.1, py_float(at(window, 2)?)?));
        } else if truthy(window) && py_eq(at(window, 0)?, &s("y")) {
            ys = (py_max2(ys.0, py_float(at(window, 1)?)?), py_min2(ys.1, py_float(at(window, 2)?)?));
        }
        Ok(_top_point(xs, ys, ff(face, "coordinate_mm")?, &self.solids, (_across(face, "x")?, _across(face, "y")?)))
    }

    fn support_point(&self, z: f64) -> ScResult<(Option<Value>, Option<String>)> {
        let d = _r() + TOUCH_MARGIN_MM;
        let mut first: Option<String> = None;
        for (x, y) in [(self.rb("x_max")? + d, 0.0), (self.rb("x_min")? - d, 0.0), (0.0, self.rb("y_max")? + d), (0.0, self.rb("y_min")? - d)] {
            match _support_problem(x, y, z, &self.solids) {
                None => return Ok((Some(vfl(&[py_round(x, 3), py_round(y, 3), py_round(z, 3)])), None)),
                Some(problem) => {
                    if first.as_deref().map(|f| f.is_empty()).unwrap_or(true) {
                        first = Some(problem);
                    }
                }
            }
        }
        Ok((None, first))
    }

    fn fixed_jaw_ref(&self) -> ScResult<Option<Value>> {
        let e = empty();
        let vise = or(get(or(get(&self.placed, "view"), &e), "vise"), &e);
        let named = lower(or(get(vise, "fixed_jaw"), &s("")));
        let source = if named == "back" || named == "front" { "vise" } else { "assumed" };
        let fixed = if source == "vise" { named.clone() } else { FIXED_JAW_DEFAULT.to_string() };
        let sign: i64 = if fixed == "back" { 1 } else { -1 };
        let wall = self.side.side("y", sign)?;
        let Some(jaw) = self.solids.iter().find(|solid| {
            let b = sbx(solid);
            py_eq(get(solid, "kind"), &s("jaw")) && if sign > 0 { b[2] >= -EPS } else { b[3] <= EPS }
        }) else {
            return Ok(None);
        };
        let (r, margin) = (_r(), TOUCH_MARGIN_MM);
        let b = sbx(jaw);
        let face = ff(&wall, "coordinate_mm")?;
        let (right, left) = (b[1] - self.rb("x_max")?, self.rb("x_min")? - b[0]);
        let beside = py_max2(right, left) >= 2.0 * (r + margin) - EPS;
        let (jaw_top, high) = (b[5], b[5] - r - margin);
        let raw_z_min = self.rb("z_min")?;
        let mut chosen: Option<(bool, f64, f64)> = None;
        let befores: &[bool] = if beside { &[false, true] } else { &[true] };
        for &before in befores {
            let x_touch = if before {
                (b[0] + b[1]) / 2.0
            } else if right >= left {
                (self.rb("x_max")? + b[1]) / 2.0
            } else {
                (self.rb("x_min")? + b[0]) / 2.0
            };
            let low = (if before { b[4] } else { raw_z_min }) + r + margin;
            if high < low {
                continue;
            }
            let mut preferred = jaw_top - TOUCH_DEPTH_MM;
            if before {
                preferred = py_max2(preferred, py_min2(raw_z_min + r + margin, high));
            }
            let z_touch = py_round(py_min2(py_max2(preferred, low), high), 3);
            if _blocking("y", -sign, face, x_touch, z_touch, &self.solids).is_none() {
                chosen = Some((before, x_touch, z_touch));
                break;
            }
        }
        let Some((before, x_touch, z_touch)) = chosen else { return Ok(None) };
        let parallels = before && z_touch < raw_z_min + r + margin - EPS;
        let state = state_text(&wall);
        let below = py_round(jaw_top - z_touch, 3);
        let where_ = if before {
            format!(
                "Before you put the {}part in the vise, touch the fixed jaw face at X{}, {} mm below the jaw top",
                if parallels { "parallels and the " } else { "" },
                _fmt(x_touch),
                gf(below)
            )
        } else {
            format!("Touch the fixed jaw face beside the part at X{} Z{} ({} mm below the jaw top)", _fmt(x_touch), _fmt(z_touch), gf(below))
        };
        let instruction = format!(
            "The {} ({state}) lies on the fixed jaw of the vise (the {fixed} jaw{}). {where_}. Set Y so that the jaw face is at Y{}.",
            py_str(idx(&wall, "side")?),
            if source == "assumed" { ", assumed: the vise item names no fixed jaw" } else { "" },
            _fmt(face)
        );
        Ok(Some(obj(vec![
            ("method", s("touch_fixed_jaw")),
            ("surface", wall.clone()),
            ("value_mm", vf(face)),
            ("touch_depth_mm", vf(z_touch)),
            ("touch_point", vfl(&[py_round(x_touch, 3), py_round(face, 3), z_touch])),
            ("below_jaw_top_mm", vf(below)),
            ("before_clamping", json!(before)),
            ("fixed_jaw", s(&fixed)),
            ("fixed_jaw_source", s(source)),
            ("instruction", s(&instruction)),
        ])))
    }

    fn pocket_ref(&self, axis_name: &str) -> ScResult<Value> {
        let centre = py_round((self.rb(&bk(axis_name, "min"))? + self.rb(&bk(axis_name, "max"))?) / 2.0, 4);
        let name = axis_name.to_uppercase();
        Ok(obj(vec![
            ("method", s("soft_jaw_pocket")),
            ("surface", self.side.side(axis_name, -1)?),
            ("value_mm", vf(centre)),
            ("instruction", s(&format!(
                "The part sits in the soft jaw pocket that this machine cut just before. Keep {name} of the pocket setup: the part centre is at {name}{}. No touch.",
                _fmt(centre)
            ))),
        ]))
    }

    fn slide_ref(&self, axis_name: &str) -> ScResult<Option<Value>> {
        let other = if axis_name == "x" { "y" } else { "x" };
        let d = _r() + TOUCH_MARGIN_MM;
        let (low, high) = (self.rb(&bk(other, "min"))? + d, self.rb(&bk(other, "max"))? - d);
        if high < low {
            return Ok(None);
        }
        let steps = py_int((high - low) / SLIDE_STEP_MM)? + 1;
        let first: Vec<f64> = (0..steps).map(|step| py_round(low + step as f64 * SLIDE_STEP_MM, 3)).collect();
        let mut positions = py_float_set_order(&first, py_round(high, 3));
        positions.sort_by(|a, b| a.abs().partial_cmp(&b.abs()).unwrap_or(std::cmp::Ordering::Equal));
        for sign in [-1i64, 1] {
            if self.blocked.contains(&(axis_name_static(axis_name), sign)) {
                continue;
            }
            let wall = self.side.side(axis_name, sign)?;
            for &across in &positions {
                if _wall_top(axis_name, sign, ff(&wall, "coordinate_mm")?, across, &self.solids).is_some() {
                    continue;
                }
                let moved = merge(&[&wall, &obj(vec![("touch_at", json!([other, vf(across)]))])]);
                let mut r = self.one_wall(axis_name, &moved, "touch_face")?;
                if !get(&r, "touch_depth_mm").is_null() {
                    let text = py_str(idx(&r, "instruction")?).replacen(
                        ". Set",
                        &format!(" at {}{}, clear of the clamps. Set", other.to_uppercase(), _fmt(across)),
                        1,
                    );
                    set(&mut r, "instruction", s(&text));
                    return Ok(Some(r));
                }
            }
        }
        Ok(None)
    }

    fn before_clamping_ref(&self, axis_name: &str) -> ScResult<Value> {
        let wall = self.side.side(axis_name, -1)?;
        let depth = py_round(
            py_min2(
                py_max2(py_max2(self.workpiece_top - TOUCH_DEPTH_MM, ff(&self.seat, "coordinate_mm")? + 1.0), self.workpiece_top - self.reach),
                self.workpiece_top - 1.0,
            ),
            3,
        );
        let state = state_text(&wall);
        let name = axis_name.to_uppercase();
        let coordinate = ff(&wall, "coordinate_mm")?;
        let text = format!(
            "Before you put the clamps on, touch the {} ({state}) at Z{}. Set {name} so that the wall is at {name}{}.",
            py_str(idx(&wall, "side")?),
            _fmt(depth),
            _fmt(coordinate)
        );
        Ok(obj(vec![
            ("method", s("touch_face")),
            ("surface", wall.clone()),
            ("value_mm", wall["coordinate_mm"].clone()),
            ("touch_depth_mm", vf(depth)),
            ("before_clamping", json!(true)),
            ("instruction", s(&text)),
        ]))
    }

    fn wall_ref(&self, axis_name: &str) -> ScResult<Value> {
        self.short_reach.set(false);
        if self.in_jaws {
            return self.pocket_ref(axis_name);
        }
        if self.holding_is("vise") && axis_name == "y" {
            if let Some(jaw_ref) = self.fixed_jaw_ref()? {
                return Ok(jaw_ref);
            }
        }
        let mut r = self.plain_wall_ref(axis_name)?;
        if py_eq(idx(&r, "method")?, &s("touch_plate")) {
            if self.solids.is_empty() {
                return Ok(r);
            }
            if let Some(found) = self.plate_point(axis_name, idx(&r, "surface")?)? {
                return Ok(merge(&[&r, &found]));
            }
            if let Some(alternative) = self.free_wall(axis_name)? {
                return Ok(alternative);
            }
            let problem = "has no free point on the angle plate face";
            update(&mut r, vec![("touchable", json!(false)), ("blocked_by", s("angle plate")), ("problem", s(problem))]);
            return Ok(r);
        }
        let walls: Vec<Value> = if truthy(get(&r, "surfaces")) { as_list(&r["surfaces"]).to_vec() } else { vec![idx(&r, "surface")?.clone()] };
        let mut covered = vec![];
        for wall in &walls {
            if let Some(found) = self.held(wall)? {
                covered.push(found);
            }
        }
        if get(&r, "touch_depth_mm").is_null() && (!covered.is_empty() || self.short_reach.get()) {
            if let Some(alternative) = self.free_wall(axis_name)? {
                return Ok(alternative);
            }
            if !covered.is_empty() {
                if self.holding_is("clamps") {
                    return match self.slide_ref(axis_name)? {
                        Some(found) => Ok(found),
                        None => self.before_clamping_ref(axis_name),
                    };
                }
                set(&mut r, "touchable", json!(false));
                set(&mut r, "blocked_by", s(&covered[0].1));
            } else {
                if let Some(higher) = self.raw_walls_ref(axis_name)? {
                    return Ok(higher);
                }
                update(&mut r, vec![
                    ("touchable", json!(false)),
                    ("blocked_by", s("probe reach")),
                    ("problem", s(&format!("is deeper than the probe reaches ({} mm below the top)", gf(self.reach)))),
                ]);
            }
        }
        Ok(r)
    }

    fn raw_walls_ref(&self, axis_name: &str) -> ScResult<Option<Value>> {
        let depth = py_round(
            py_min2(
                py_max2(py_max2(self.workpiece_top - TOUCH_DEPTH_MM, ff(&self.seat, "coordinate_mm")? + 1.0), self.workpiece_top - self.reach),
                self.workpiece_top - 1.0,
            ),
            3,
        );
        let mut walls = vec![];
        for sign in [-1i64, 1] {
            let mut wall = merge(&[&self.side.side(axis_name, sign)?, &obj(vec![
                ("state", s("raw")),
                ("band", Value::Null),
                ("window", Value::Null),
                ("machined_in_setup", Value::Null),
            ])]);
            set(&mut wall, "coordinate_mm", vf(py_round(self.rb(&bk(axis_name, if sign > 0 { "max" } else { "min" }))?, 4)));
            if self.blocked.contains(&(axis_name_static(axis_name), sign)) || self.held(&wall)?.is_some() {
                return Ok(None);
            }
            walls.push(wall);
        }
        let middle = py_round((ff(&walls[0], "coordinate_mm")? + ff(&walls[1], "coordinate_mm")?) / 2.0, 4);
        let name = axis_name.to_uppercase();
        let text = format!(
            "The machined band of the walls is deeper than the probe reaches ({} mm). Find the centre between the raw {} and the raw {} at Z{}. Set it as {name}{}.",
            gf(self.reach),
            py_str(idx(&walls[0], "side")?),
            py_str(idx(&walls[1], "side")?),
            _fmt(depth),
            _fmt(middle)
        );
        Ok(Some(obj(vec![
            ("method", s("centre_on_walls")),
            ("surfaces", Value::Array(walls)),
            ("value_mm", vf(middle)),
            ("touch_depth_mm", vf(depth)),
            ("instruction", s(&text)),
        ])))
    }

    fn free_wall(&self, axis_name: &str) -> ScResult<Option<Value>> {
        let angle = &self.blocked;
        for sign in [-1i64, 1] {
            if angle.contains(&(axis_name_static(axis_name), sign)) {
                continue;
            }
            let alternative = self.one_wall(axis_name, &self.side.side(axis_name, sign)?, "touch_face")?;
            if !get(&alternative, "touch_depth_mm").is_null() {
                return Ok(Some(alternative));
            }
        }
        Ok(None)
    }

    fn plate_point(&self, axis_name: &str, wall: &Value) -> ScResult<Option<Value>> {
        let sign = side_key(idx(wall, "side")?).ok_or_else(|| ScError::key_error(py_repr(&wall["side"])))?.1;
        let coordinate = ff(wall, "coordinate_mm")?;
        let other = if axis_name == "y" { "x" } else { "y" };
        let (d, r) = (_r() + TOUCH_MARGIN_MM, _r());
        let (low, high) = if other == "x" { (0, 1) } else { (2, 3) };
        let raw_z_max = self.rb("z_max")?;
        for plate in self.solids.iter().filter(|solid| py_eq(get(solid, "kind"), &s("angle_plate"))) {
            let b = sbx(plate);
            let top_z = b[5] - 1.0;
            let mut candidates: Vec<(&str, f64, f64)> = vec![];
            if top_z >= raw_z_max + d {
                candidates.push((
                    "above",
                    py_min2(py_max2(0.0, b[low] + r), b[high] - r),
                    py_min2(py_max2(b[5] - TOUCH_DEPTH_MM, raw_z_max + d), top_z),
                ));
            }
            for across in [self.rb(&bk(other, "max"))? + d, self.rb(&bk(other, "min"))? - d] {
                if b[low] + r <= across && across <= b[high] - r && b[4] + d <= top_z {
                    candidates.push(("beside", across, py_min2(py_max2(self.workpiece_top - TOUCH_DEPTH_MM, b[4] + d), top_z)));
                }
            }
            for (where_, across, z) in candidates {
                if _plate_problem(axis_name, -sign, coordinate, across, z, &self.solids)?.is_none() {
                    let state = state_text(wall);
                    let point = if axis_name == "x" { [coordinate, across, z] } else { [across, coordinate, z] };
                    let name = axis_name.to_uppercase();
                    let text = format!(
                        "The {} ({state}) lies on the angle plate. Touch the plate face {where_} the part at {}{} Z{}. Set {name} so that the plate face is at {name}{}.",
                        py_str(idx(wall, "side")?),
                        other.to_uppercase(),
                        _fmt(across),
                        _fmt(z),
                        _fmt(coordinate)
                    );
                    return Ok(Some(obj(vec![
                        ("touch_point", vfl(&point.map(|v| py_round(v, 3)))),
                        ("touch_depth_mm", vf(py_round(z, 3))),
                        ("instruction", s(&text)),
                    ])));
                }
            }
        }
        Ok(None)
    }

    fn is_stop(&self, item: &Value) -> bool {
        let key = side_key(get(item, "side"));
        self.stops.iter().any(|st| key == Some(*st))
    }

    fn plain_wall_ref(&self, axis_name: &str) -> ScResult<Value> {
        let a = axis_name_static(axis_name);
        let (low, high) = (self.side.side(axis_name, -1)?, self.side.side(axis_name, 1)?);
        let pairs = [(-1i64, &low), (1, &high)];
        let free: Vec<&Value> = pairs.iter().filter(|(sign, _)| !self.blocked.contains(&(a, *sign))).map(|(_, item)| *item).collect();
        let mut stop_first = free.clone();
        stop_first.sort_by_key(|item| if self.is_stop(item) { 0 } else { 1 });
        let machined: Vec<&Value> = stop_first.iter().copied().filter(|item| py_eq(get(item, "state"), &s("machined"))).collect();
        let against: Vec<&Value> = pairs.iter().filter(|(sign, _)| self.blocked.contains(&(a, *sign))).map(|(_, item)| *item).collect();
        let (chosen, method): (&Value, &str) = if !machined.is_empty() {
            (machined[0], "touch_face")
        } else if !against.is_empty() && py_eq(idx(against[0], "state")?, &s("machined")) {
            (against[0], "touch_plate")
        } else if free.len() == 2 {
            let depth = self.touch(&[&low, &high])?;
            let middle = (ff(&low, "coordinate_mm")? + ff(&high, "coordinate_mm")?) / 2.0;
            let text = format!(
                "Find the centre between the raw {} and the raw {}{}{}. Set it as {}{}.",
                py_str(idx(&low, "side")?),
                py_str(idx(&high, "side")?),
                _depth_text(depth),
                _window_text(&low)?,
                axis_name.to_uppercase(),
                _fmt(middle)
            );
            return Ok(obj(vec![
                ("method", s("centre_on_walls")),
                ("surfaces", Value::Array(vec![low.clone(), high.clone()])),
                ("value_mm", vf(py_round(middle, 4))),
                ("touch_depth_mm", opt_f(depth)),
                ("instruction", s(&text)),
            ]));
        } else if !against.is_empty() {
            (against[0], "touch_plate")
        } else {
            (*free.first().ok_or_else(|| ScError::index_error("list index out of range"))?, "touch_face")
        };
        let chosen = chosen.clone();
        self.one_wall(axis_name, &chosen, method)
    }

    fn one_wall(&self, axis_name: &str, chosen: &Value, method: &str) -> ScResult<Value> {
        let depth = self.touch(&[chosen])?;
        let state = state_text(chosen);
        let stop = if self.is_stop(chosen) { " (against the fixed stops)" } else { "" };
        let name = axis_name.to_uppercase();
        let coordinate = ff(chosen, "coordinate_mm")?;
        let text = if method == "touch_plate" {
            format!(
                "The {} ({state}) lies on the angle plate. Touch the plate face next to the part. Set {name} so that the plate face is at {name}{}.",
                py_str(idx(chosen, "side")?),
                _fmt(coordinate)
            )
        } else {
            format!(
                "Touch the {}{stop} ({state}){}{}. Set {name} so that the wall is at {name}{}.",
                py_str(idx(chosen, "side")?),
                _depth_text(depth),
                _window_text(chosen)?,
                _fmt(coordinate)
            )
        };
        Ok(obj(vec![
            ("method", s(method)),
            ("surface", chosen.clone()),
            ("value_mm", chosen["coordinate_mm"].clone()),
            ("touch_depth_mm", opt_f(depth)),
            ("instruction", s(&text)),
        ]))
    }

    /// ``_touch(*walls)``.
    fn touch(&self, walls: &[&Value]) -> ScResult<Option<f64>> {
        let mut floor = ff(&self.seat, "coordinate_mm")? + 1.0;
        let mut ceiling = self.workpiece_top - 1.0;
        if ceiling <= floor {
            return Ok(None);
        }
        let deepest = self.workpiece_top - self.reach;
        let mut preferred = self.workpiece_top - TOUCH_DEPTH_MM;
        let line = (0..3).find(|i| self.frame[2][*i].abs() == 1).ok_or_else(|| ScError::index_error("list index out of range"))?;
        let f = self.frame[2][line] as f64;
        for wall in walls {
            let part_face = py_str(idx(wall, "part_face")?);
            if let Some(&(l, v)) = self.touched.borrow().get(&part_face) {
                if l == line && v * f - self.origin[2] >= deepest - EPS {
                    preferred = v * f - self.origin[2];
                }
            }
            if let Some(band) = _band_in_setup(&self.frame, self.origin, get(wall, "band"), self.finished_box)? {
                if band.0 == "z" {
                    floor = py_max2(floor, band.1 + 0.5);
                    ceiling = py_min2(ceiling, band.2 - 0.5);
                }
            }
            let holding = if side_key(get(wall, "side")).is_some() { self.held(wall)? } else { None };
            if let Some(holding) = holding {
                floor = py_max2(floor, holding.0 + _r() + TOUCH_MARGIN_MM);
            }
        }
        let jaws: Vec<f64> = self.solids.iter().filter(|solid| py_eq(get(solid, "kind"), &s("jaw"))).map(|solid| sbx(solid)[5]).collect();
        let jaw_top = jaws.iter().copied().fold(None, |acc: Option<f64>, v| match acc {
            None => Some(v),
            Some(a) => Some(if v > a { v } else { a }),
        });
        match jaw_top {
            Some(jt) if ceiling >= jt + _r() + TOUCH_MARGIN_MM => floor = py_max2(floor, jt + _r() + TOUCH_MARGIN_MM),
            Some(_) if preferred < ceiling - TOUCH_DEPTH_MM => preferred = ceiling - TOUCH_DEPTH_MM,
            _ => {}
        }
        if ceiling < floor {
            return Ok(None);
        }
        if ceiling < deepest - EPS {
            self.short_reach.set(true);
            return Ok(None);
        }
        floor = py_max2(floor, deepest);
        let z = py_min2(py_max2(preferred, floor), ceiling);
        for wall in walls {
            let part_face = py_str(idx(wall, "part_face")?);
            self.touched.borrow_mut().entry(part_face).or_insert((line, (z + self.origin[2]) * f));
        }
        Ok(Some(py_round(z, 3)))
    }
}

fn axis_name_static(axis: &str) -> &'static str {
    match axis {
        "x" => "x",
        "y" => "y",
        _ => "z",
    }
}

fn not_planned(reason: &str, limit: f64, limit_source: &str) -> Value {
    obj(vec![
        ("status", s("not_planned")),
        ("reason", s(reason)),
        ("setups", json!([])),
        ("limit_mm", vf(limit)),
        ("limit_source", s(limit_source)),
    ])
}

/// The touch key of ``_touches``: a reference name or the index of a check.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TouchKey {
    Ref(&'static str),
    Check(usize),
}

/// The values of a touch of ``_touches``, by kind.
#[derive(Clone, Debug)]
pub enum TouchValues {
    /// (axis, sign, coordinate, across, depth).
    Wall(&'static str, i64, f64, f64, Option<f64>),
    /// (x, y, z).
    Top(f64, f64, f64),
    /// (x, y, z).
    Support(f64, f64, f64),
    /// (axis, sign of the ball side, coordinate, across, z).
    Plate(&'static str, i64, f64, f64, f64),
    /// (x, y, z, sign of the jaw face normal, before clamping).
    Jaw(f64, f64, f64, i64, bool),
}

fn target_of<'v>(refs_or_entry: &'v mut Value, checks_key: &str, refs_key: &str, key: TouchKey) -> Option<&'v mut Value> {
    match key {
        TouchKey::Ref(name) => refs_or_entry.get_mut(refs_key).and_then(|r| r.get_mut(name)),
        TouchKey::Check(i) => refs_or_entry.get_mut(checks_key).and_then(|c| c.get_mut(i)),
    }
}

fn refuse_touches(holder: &mut Value, solids: &[Value], workpiece: Option<[f64; 2]>) -> ScResult<()> {
    for (_what, values, key) in _touches(holder)? {
        let problem = _touch_problem(&values, solids, workpiece)?;
        let Some(target) = target_of(holder, "checks", "references", key) else { continue };
        if let Some(problem) = problem.filter(|p| !p.is_empty()) {
            if !matches!(get(target, "touchable"), Value::Bool(false)) {
                update(target, vec![("touchable", json!(false)), ("problem", s(&problem))]);
                setdefault(target, "blocked_by", s(&problem));
            }
        }
    }
    Ok(())
}

/// Minimum spacing (mm) between two Op 1 machined holes/bores to lock angular rotation on Op 2+.
pub const MIN_TWO_HOLE_SPACING_MM: f64 = 10.0;

fn _add_machined_features(features_before: &mut Vec<Value>, inputs: &Value, rank: &Value, number: i64) {
    for item in as_list(get(inputs, "machined_features")) {
        if py_eq(get(item, "rank"), rank) {
            features_before.push(merge(&[item, &obj(vec![("machined_in_setup", json!(number))])]));
        }
    }
}

/// Build structured Op 2+ common-feature datum candidates (`two_holes`, `holes`, `pockets`,
/// `machined_walls`, `z_reference`, `needs_rotation_lock`, `recommended_strategy`) in the current
/// setup's exact local datum frame so downstream ClearNC translators can emit full 6-DOF
/// `locate_datum` locking X, Y, Z, and rotation (especially for strap-clamped plates without a
/// fixed vise jaw).
fn _common_features_for_setup(
    holding: &str,
    axis: [i64; 3],
    frame: &Frame,
    origin: [f64; 3],
    workpiece_top: f64,
    side: &SideReader,
    top: &Value,
    seat: &Value,
    support: &str,
    solids: &[Value],
    features_before: &[Value],
) -> ScResult<Value> {
    #[derive(Clone)]
    struct HoleCand {
        id: String,
        kind: String,
        x_mm: f64,
        y_mm: f64,
        dia_mm: f64,
        depth_mm: f64,
        is_through: bool,
        threaded: bool,
        clear_of_clamps: bool,
        machined_in_setup: Value,
        operation: Value,
    }
    impl HoleCand {
        fn to_value(&self) -> Value {
            obj(vec![
                ("id", s(&self.id)),
                ("kind", s(&self.kind)),
                ("x_mm", vf(self.x_mm)),
                ("y_mm", vf(self.y_mm)),
                ("dia_mm", vf(self.dia_mm)),
                ("depth_mm", vf(self.depth_mm)),
                ("is_through", json!(self.is_through)),
                ("threaded", json!(self.threaded)),
                ("clear_of_clamps", json!(self.clear_of_clamps)),
                ("machined_in_setup", self.machined_in_setup.clone()),
                ("operation", self.operation.clone()),
            ])
        }
        fn priority_rank(&self) -> (u8, u8, u8, u8) {
            (
                u8::from(self.clear_of_clamps),
                u8::from(!self.threaded),
                u8::from(self.is_through),
                u8::from(self.kind == "bore"),
            )
        }
    }

    let mut holes: Vec<HoleCand> = vec![];
    let mut pockets: Vec<Value> = vec![];

    for feat in features_before {
        let Some(feat_axis) = frame_axis(get(feat, "axis")) else { continue };
        let dot = feat_axis[0] * axis[0] + feat_axis[1] * axis[1] + feat_axis[2] * axis[2];
        let is_through = truthy(get(feat, "is_through"));
        if dot.abs() != 1 || (!is_through && dot != 1) {
            continue;
        }
        let center_v = as_list(get(feat, "center_mm"));
        if center_v.len() < 3 {
            continue;
        }
        let part_pt = [
            _number(&center_v[0]).unwrap_or(0.0),
            _number(&center_v[1]).unwrap_or(0.0),
            _number(&center_v[2]).unwrap_or(0.0),
        ];
        let turned = nc_rotate(frame, part_pt);
        let lx = py_round(turned[0] - origin[0], 3);
        let ly = py_round(turned[1] - origin[1], 3);
        let clear_of_clamps = _above(lx, ly, workpiece_top, solids).is_none();
        let fkind = py_str(get(feat, "kind"));
        if fkind == "hole" || fkind == "bore" {
            let dia_mm = _number(get(feat, "dia_mm")).unwrap_or(0.0);
            if dia_mm <= 0.0 {
                continue;
            }
            let cand = HoleCand {
                id: py_str(get(feat, "id")),
                kind: fkind,
                x_mm: lx,
                y_mm: ly,
                dia_mm: py_round(dia_mm, 3),
                depth_mm: py_round(_number(get(feat, "depth_mm")).unwrap_or(0.0), 3),
                is_through,
                threaded: truthy(get(feat, "threaded")),
                clear_of_clamps,
                machined_in_setup: get(feat, "machined_in_setup").clone(),
                operation: get(feat, "operation").clone(),
            };
            if let Some(existing) = holes.iter_mut().find(|h| (h.x_mm - cand.x_mm).abs() <= 0.2 && (h.y_mm - cand.y_mm).abs() <= 0.2) {
                if (cand.priority_rank(), cand.dia_mm) > (existing.priority_rank(), existing.dia_mm) {
                    *existing = cand;
                }
            } else {
                holes.push(cand);
            }
        } else if fkind == "pocket" || fkind == "slot" {
            pockets.push(obj(vec![
                ("id", get(feat, "id").clone()),
                ("kind", s(&fkind)),
                ("x_mm", vf(lx)),
                ("y_mm", vf(ly)),
                ("length_mm", get(feat, "length_mm").clone()),
                ("width_mm", get(feat, "width_mm").clone()),
                ("depth_mm", get(feat, "depth_mm").clone()),
                ("is_through", json!(is_through)),
                ("clear_of_clamps", json!(clear_of_clamps)),
                ("machined_in_setup", get(feat, "machined_in_setup").clone()),
                ("operation", get(feat, "operation").clone()),
            ]));
        }
    }

    holes.sort_by(|a, b| {
        b.priority_rank()
            .cmp(&a.priority_rank())
            .then_with(|| b.dia_mm.partial_cmp(&a.dia_mm).unwrap_or(std::cmp::Ordering::Equal))
            .then_with(|| a.x_mm.partial_cmp(&b.x_mm).unwrap_or(std::cmp::Ordering::Equal))
            .then_with(|| a.y_mm.partial_cmp(&b.y_mm).unwrap_or(std::cmp::Ordering::Equal))
            .then_with(|| a.id.cmp(&b.id))
    });

    // Pick the widest-spaced pair of Op 1 machined holes/bores in priority tiers
    // (preferring unclamped, unthreaded, probeable >= 3 mm diameter features first).
    let tiers: [fn(&HoleCand) -> bool; 5] = [
        |h| h.clear_of_clamps && !h.threaded && h.dia_mm >= 3.0 - EPS,
        |h| h.clear_of_clamps && !h.threaded,
        |h| h.clear_of_clamps,
        |h| !h.threaded && h.dia_mm >= 3.0 - EPS,
        |_| true,
    ];
    let mut two_holes = Value::Null;
    for filter in tiers {
        let pool: Vec<&HoleCand> = holes.iter().filter(|h| filter(h)).collect();
        if pool.len() < 2 {
            continue;
        }
        let mut best: Option<(f64, f64, &HoleCand, &HoleCand)> = None;
        for i in 0..pool.len() {
            for j in (i + 1)..pool.len() {
                let (h1, h2) = (pool[i], pool[j]);
                let dist = (h2.x_mm - h1.x_mm).hypot(h2.y_mm - h1.y_mm);
                if dist < MIN_TWO_HOLE_SPACING_MM - EPS {
                    continue;
                }
                let dia_sum = h1.dia_mm + h2.dia_mm;
                let better = match best {
                    None => true,
                    Some((bd, bsum, _, _)) => dist > bd + 1e-4 || ((dist - bd).abs() <= 1e-4 && dia_sum > bsum + 1e-4),
                };
                if better {
                    best = Some((dist, dia_sum, h1, h2));
                }
            }
        }
        if let Some((dist, _, h1, h2)) = best {
            let (a, b) = if (h1.x_mm, h1.y_mm) <= (h2.x_mm, h2.y_mm) { (h1, h2) } else { (h2, h1) };
            let angle_deg = (b.y_mm - a.y_mm).atan2(b.x_mm - a.x_mm).to_degrees();
            two_holes = obj(vec![
                ("a", a.to_value()),
                ("b", b.to_value()),
                ("spacing_mm", vf(py_round(dist, 3))),
                ("angle_deg", vf(py_round(angle_deg, 3))),
            ]);
            break;
        }
    }

    let mut machined_walls: Vec<Value> = vec![];
    for (ax, sign) in [("x", -1i64), ("x", 1), ("y", -1), ("y", 1)] {
        let wall = side.side(ax, sign)?;
        if py_eq(get(&wall, "state"), &s("machined")) {
            machined_walls.push(obj(vec![
                ("axis", s(ax)),
                ("sign", json!(sign)),
                ("side", wall["side"].clone()),
                ("part_face", wall["part_face"].clone()),
                ("coordinate_mm", wall["coordinate_mm"].clone()),
                ("machined_in_setup", wall["machined_in_setup"].clone()),
            ]));
        }
    }

    let z_reference = if py_eq(idx(top, "state")?, &s("machined")) {
        obj(vec![
            ("kind", s("machined_top_face")),
            ("coordinate_mm", top["coordinate_mm"].clone()),
            ("support", s(support)),
            ("machined_in_setup", top["machined_in_setup"].clone()),
        ])
    } else if py_eq(idx(seat, "state")?, &s("machined")) {
        obj(vec![
            ("kind", s("machined_bottom_face")),
            ("coordinate_mm", seat["coordinate_mm"].clone()),
            ("support", s(support)),
            ("machined_in_setup", seat["machined_in_setup"].clone()),
        ])
    } else {
        obj(vec![
            ("kind", s("raw_top_face")),
            ("coordinate_mm", top["coordinate_mm"].clone()),
            ("support", s(support)),
            ("machined_in_setup", Value::Null),
        ])
    };

    let needs_rotation_lock = !matches!(holding, "vise" | "soft_jaws" | "angle_plate");
    let has_machined_x = machined_walls.iter().any(|w| py_eq(get(w, "axis"), &s("x")));
    let has_machined_y = machined_walls.iter().any(|w| py_eq(get(w, "axis"), &s("y")));
    let recommended_strategy = if !two_holes.is_null() && (needs_rotation_lock || (!has_machined_x && !has_machined_y)) {
        "two_holes"
    } else if holding == "vise" && has_machined_y {
        "vise_fixed_jaw"
    } else if !two_holes.is_null() {
        "two_holes"
    } else if !holes.is_empty() && !machined_walls.is_empty() {
        "bore_and_edge"
    } else if !pockets.is_empty() {
        "pocket_and_edge"
    } else if has_machined_x && has_machined_y {
        "machined_walls"
    } else {
        "stock_walls"
    };

    let holes_v: Vec<Value> = holes.iter().map(HoleCand::to_value).collect();
    Ok(obj(vec![
        ("holding", s(if holding.is_empty() { "unknown" } else { holding })),
        ("needs_rotation_lock", json!(needs_rotation_lock)),
        ("recommended_strategy", s(recommended_strategy)),
        ("two_holes", two_holes),
        ("holes", Value::Array(holes_v)),
        ("pockets", Value::Array(pockets)),
        ("machined_walls", Value::Array(machined_walls)),
        ("z_reference", z_reference),
    ]))
}

// py: backend/app/services/milling_datum_plan.py::_plan_datums @ a9d780d428bf
/// ``inputs``: Null is None; ``placements``: None is no placements.
pub fn _plan_datums(setups: &[Value], inputs: &Value, placements: Option<&[Value]>, limit_mm: Option<f64>,
                    stylus_reach_mm: Option<f64>) -> ScResult<Value> {
    let reach = stylus_reach_mm.filter(|v| v.is_finite());
    let reach_source = if reach.map(|r| r != 0.0).unwrap_or(false) { "machine" } else { "assumed" };
    let reach = reach.filter(|r| *r != 0.0).unwrap_or(ASSUMED_STYLUS_REACH_MM);
    let limit = limit_mm.filter(|v| v.is_finite());
    let good = limit.map(|l| l != 0.0 && l > 0.0).unwrap_or(false);
    let limit_source = if good { "setup" } else { "typical" };
    let limit = if good { limit.unwrap() } else { DEFAULT_LIMIT_MM };
    if !truthy(inputs) {
        return Ok(not_planned("The plan has no stock size or no finished size.", limit, limit_source));
    }
    let (stock_box, finished_box) = (idx(inputs, "stock_box")?, idx(inputs, "finished_box")?);
    let items: Vec<&Value> = placements.unwrap_or(&[]).iter().filter(|item| is_dict(item)).collect();
    let mut machined_before: Machined = IndexMap::new();
    let mut features_before: Vec<Value> = vec![];
    let touched: RefCell<IndexMap<String, (usize, f64)>> = RefCell::new(IndexMap::new());
    let mut result: Vec<Value> = vec![];
    let ordered: Vec<&Value> = setups.iter().filter(|setup| is_dict(setup)).collect();
    if ordered.len() > WORK_OFFSETS.len() {
        return Ok(not_planned("More than six setups.", limit, limit_source));
    }
    let e = empty();
    for (index, setup) in ordered.iter().enumerate() {
        let face_v = get(setup, "face");
        let axis = if truthy(get(setup, "axis")) { frame_axis(&setup["axis"]) } else { face_axis_of(&py_str(face_v)) };
        let Some(axis) = axis.filter(|a| nc_frames(*a).is_some()) else {
            return Ok(not_planned(&format!("Setup {} has no cardinal tool axis.", index + 1), limit, limit_source));
        };
        let face = if truthy(face_v) { face_v.clone() } else { s(selector(axis)?) };
        let rank = if truthy(get(setup, "rank")) { setup["rank"].clone() } else { json!(index + 1) };
        let placement: Option<&Value> = match lookup(&items, "rank", get(setup, "rank")) {
            Some(found) => found,
            None => lookup(&items, "tool_axis", &s(axis_name(axis))).flatten(),
        };
        let placed: Option<&Value> = placement.filter(|p| py_eq(get(p, "status"), &s("placed")));
        if placement.is_some() && placed.is_none() && py_eq(get(placement.unwrap(), "status"), &s("no_placement")) {
            return Ok(not_planned(&format!("Setup {} has no place on the table.", index + 1), limit, limit_source));
        }
        let placed_v = placed.cloned().unwrap_or_else(empty);
        let zero = json!(0);
        let rotation = py_int_of(or(get(&placed_v, "rotation_deg"), &zero))?;
        let base = nc_frames(axis).unwrap();
        let frame = nc_turned_frame(&base, rotation)?;
        let origin = nc_setup_origin(&frame, stock_box)?;
        let either = match placed.or(placement) {
            Some(p) if truthy(p) => p,
            _ => &e,
        };
        let raw = _local_box(&frame, &_state_box(stock_box, get(either, "part_state_box"))?, origin)?;
        let done = _local_box(&frame, finished_box, origin)?;
        let side = _side_reader(frame, origin, raw.clone(), done.clone(), &machined_before, finished_box);
        let (top, seat) = (side.side("z", 1)?, side.side("z", -1)?);
        let stops: Vec<(&'static str, i64)> = as_list(get(&placed_v, "edge_clamps"))
            .iter()
            .filter(|body| py_eq(get(body, "kind"), &s("stop")))
            .filter_map(|body| edge_side(get(body, "edge")))
            .collect();
        let blocked: Vec<(&'static str, i64)> =
            if py_eq(get(&placed_v, "holding"), &s("angle_plate")) { edge_side(get(&placed_v, "angle_side")).into_iter().collect() } else { vec![] };
        let holding = py_str(get(&placed_v, "holding"));
        let support = match holding.as_str() {
            "edge_clamps" => "the table",
            "angle_plate" => "the table",
            "sub_plate" => "the sub-plate",
            "vise" => "the parallels",
            "clamps" => {
                if _number(get(&placed_v, "parallels_mm")).map_or(false, |h| h > EPS) {
                    "the parallels"
                } else {
                    "the table"
                }
            }
            "soft_jaws" => "the soft jaw pocket floor",
            _ => "the surface under the part",
        };
        let in_jaws = holding == "soft_jaws";
        let workpiece_top = ff(&top, "coordinate_mm")?;
        let solids = _solids(placed)?;
        let ctx = Ctx {
            side,
            frame,
            origin,
            finished_box,
            raw: raw.clone(),
            done: done.clone(),
            top: top.clone(),
            seat: seat.clone(),
            solids: solids.clone(),
            placed: placed_v.clone(),
            stops,
            blocked,
            in_jaws,
            workpiece_top,
            reach,
            touched: &touched,
            short_reach: Cell::new(false),
        };

        // Z: a machined top, else a machined seat, else the raw top.
        let top_coord = ff(&top, "coordinate_mm")?;
        let seat_coord = ff(&seat, "coordinate_mm")?;
        let mut z_ref = if py_eq(idx(&top, "state")?, &s("machined")) {
            obj(vec![
                ("method", s("touch_face")),
                ("surface", top.clone()),
                ("value_mm", top["coordinate_mm"].clone()),
                ("instruction", s(&format!(
                    "Touch the top face (machined in setup {}){}. Set Z so that the face is at Z{}.",
                    py_str(get(&top, "machined_in_setup")),
                    _window_text(&top)?,
                    _fmt(top_coord)
                ))),
            ])
        } else if py_eq(idx(&seat, "state")?, &s("machined")) && in_jaws {
            obj(vec![
                ("method", s("soft_jaw_pocket")),
                ("surface", seat.clone()),
                ("value_mm", seat["coordinate_mm"].clone()),
                ("support", s(support)),
                ("instruction", s(&format!(
                    "The bottom face (machined in setup {}) sits on the floor of the soft jaw pocket that this machine cut. Keep Z of the pocket setup: the floor is at Z{}. No touch.",
                    py_str(get(&seat, "machined_in_setup")),
                    _fmt(seat_coord)
                ))),
            ])
        } else if py_eq(idx(&seat, "state")?, &s("machined")) {
            obj(vec![
                ("method", s("touch_support")),
                ("surface", seat.clone()),
                ("value_mm", seat["coordinate_mm"].clone()),
                ("support", s(support)),
                ("instruction", s(&format!(
                    "The bottom face (machined in setup {}) sits on {support}. Touch {support} next to the part. Set Z so that it is at Z{}.",
                    py_str(get(&seat, "machined_in_setup")),
                    _fmt(seat_coord)
                ))),
            ])
        } else {
            obj(vec![
                ("method", s("touch_face")),
                ("surface", top.clone()),
                ("value_mm", top["coordinate_mm"].clone()),
                ("instruction", s(&format!("Touch the raw top face. Set Z so that the face is at Z{}.", _fmt(top_coord)))),
            ])
        };
        if !solids.is_empty() && !py_eq(idx(&z_ref, "method")?, &s("soft_jaw_pocket")) {
            if py_eq(idx(&z_ref, "method")?, &s("touch_face")) {
                let (point, cover) = ctx.top_point(&top)?;
                match point {
                    None => {
                        let label = _label(cover.as_ref());
                        update(&mut z_ref, vec![
                            ("touchable", json!(false)),
                            ("blocked_by", s(&label)),
                            ("problem", s(&format!("is under the {label}"))),
                        ]);
                    }
                    Some(point) => {
                        let p = floats(&point)?;
                        set(&mut z_ref, "touch_point", point);
                        let text = py_str(idx(&z_ref, "instruction")?).replacen(". Set Z", &format!(" at X{} Y{}. Set Z", _fmt(p[0]), _fmt(p[1])), 1);
                        set(&mut z_ref, "instruction", s(&text));
                    }
                }
            } else {
                let (point, problem) = ctx.support_point(seat_coord)?;
                match point {
                    None => {
                        let problem = problem.map(|p| s(&p)).unwrap_or(Value::Null);
                        update(&mut z_ref, vec![("touchable", json!(false)), ("blocked_by", problem.clone()), ("problem", problem)]);
                    }
                    Some(point) => {
                        let p = floats(&point)?;
                        set(&mut z_ref, "touch_point", point);
                        let text = py_str(idx(&z_ref, "instruction")?)
                            .replacen(" next to the part.", &format!(" next to the part at X{} Y{}.", _fmt(p[0]), _fmt(p[1])), 1);
                        set(&mut z_ref, "instruction", s(&text));
                    }
                }
            }
        }

        let x_ref = ctx.wall_ref("x")?;
        let y_ref = ctx.wall_ref("y")?;
        let mut refs = obj(vec![("x", x_ref), ("y", y_ref), ("z", z_ref)]);
        let touch = |wall: &Value| ctx.touch(&[wall]);
        let held = |wall: &Value| ctx.held(wall);
        let mut checks = _checks(index as i64 + 1, &refs, &ctx.side, &top, &refs["z"].clone(), &raw, &done, limit, &touch, &held, &solids)?;
        if !solids.is_empty() {
            for check in checks.iter_mut() {
                if py_eq(get(check, "kind"), &s("stock_height")) {
                    let (point, cover) = ctx.top_point(&top)?;
                    match point {
                        None => {
                            let label = _label(cover.as_ref());
                            update(check, vec![("touchable", json!(false)), ("blocked_by", s(&label)), ("problem", s(&format!("is under the {label}")))]);
                        }
                        Some(point) => set(check, "touch_point", point),
                    }
                }
            }
            let mut holder = obj(vec![("references", refs), ("checks", Value::Array(checks))]);
            refuse_touches(&mut holder, &solids, _workpiece(placed, Some(&raw))?)?;
            refs = pop(&mut holder, "references");
            checks = as_list(&pop(&mut holder, "checks")).to_vec();
        }
        let mut machined_names: Vec<String> = machined_before.keys().cloned().collect();
        machined_names.sort();
        let mut entry = obj(vec![
            ("setup", json!(index + 1)),
            ("rank", rank.clone()),
            ("face", face.clone()),
            ("work_offset", s(WORK_OFFSETS[index])),
            ("tool_axis", s(axis_name(axis))),
            ("rotation_deg", json!(rotation)),
            ("zero", s("touch")),
            ("references", refs.clone()),
            ("checks", Value::Array(checks.clone())),
            ("machined_before", vstrs(&machined_names)),
        ]);
        let station = if truthy(get(&placed_v, "vise_station")) { get(&placed_v, "station").clone() } else { Value::Null };
        if truthy(&station) {
            let top_point = |face: &Value| ctx.top_point(face);
            let vise = _vise_zero(index as i64 + 1, &station, &placed_v, &ctx.side, &raw, &done, &top, &seat, &refs, &checks, limit, &touch, &held,
                                  &top_point, &solids, _number(get(inputs, "datum_tolerance_mm")))?;
            if let Some(m) = as_dict(&vise) {
                for (k, v) in m {
                    set(&mut entry, k, v.clone());
                }
            }
            if !solids.is_empty() && py_eq(idx(&entry, "zero")?, &s("vise")) {
                refuse_touches(&mut entry, &solids, _workpiece(placed, Some(&raw))?)?;
            }
        }
        if index >= 1 {
            let common = _common_features_for_setup(
                &holding,
                axis,
                &frame,
                origin,
                workpiece_top,
                &ctx.side,
                &top,
                &seat,
                support,
                &solids,
                &features_before,
            )?;
            set(&mut entry, "common_features", common);
        }
        result.push(entry);
        drop(ctx);
        _add_machined(&mut machined_before, inputs, &rank, index as i64 + 1)?;
        _add_machined_features(&mut features_before, inputs, &rank, index as i64 + 1);
    }
    let mut station_offsets = vec![];
    for entry in &result {
        station_offsets.push(if py_eq(idx(entry, "zero")?, &s("vise")) { Some(py_str(idx(entry, "work_offset")?)) } else { None });
    }
    let offsets = assign_offsets(&station_offsets);
    for (entry, offset) in result.iter_mut().zip(offsets) {
        set(entry, "work_offset", s(&offset));
        let summary = summary_of(&offset, idx(entry, "references")?)?;
        set(entry, "summary", s(&summary));
        if truthy(get(entry, "touch_fallback")) {
            let fallback_summary = summary_of(&offset, idx(&entry["touch_fallback"], "references")?)?;
            if let Some(fallback) = entry.get_mut("touch_fallback") {
                set(fallback, "work_offset", s(&offset));
                set(fallback, "summary", s(&fallback_summary));
            }
        }
    }
    Ok(obj(vec![
        ("status", s("ready")),
        ("setups", Value::Array(result)),
        ("limit_mm", vf(limit)),
        ("limit_source", s(limit_source)),
        ("stylus_reach_mm", vf(reach)),
        ("stylus_reach_source", s(reach_source)),
    ]))
}

/// ``f"{offset}: " + " ".join(f"{name.upper()} {_summary(ref)}" ...)``.
fn summary_of(offset: &str, references: &Value) -> ScResult<String> {
    let mut parts = vec![];
    if let Some(m) = as_dict(references) {
        for (name, r) in m {
            parts.push(format!("{} {}", name.to_uppercase(), _summary(r)?));
        }
    }
    Ok(format!("{offset}: {}", parts.join(" ")))
}

// py: backend/app/services/milling_datum_plan.py::vise_zero_ranks @ 8abcbb7c57e0
/// ``inputs``: Null is None; ``setups``, ``placements``: None is none.
pub fn vise_zero_ranks(setups: Option<&[Value]>, inputs: &Value, placements: Option<&[Value]>, limit_mm: Option<f64>) -> Vec<i64> {
    let (Some(setups), Some(placements)) = (setups, placements) else { return vec![] };
    if setups.is_empty() || !truthy(inputs) || placements.is_empty() {
        return vec![];
    }
    let items: Vec<Value> = setups
        .iter()
        .filter(|item| is_dict(item))
        .map(|item| obj(vec![("rank", get(item, "rank").clone()), ("face", get(item, "face").clone())]))
        .collect();
    let Ok(plan) = plan_datums(&items, inputs, Some(placements), limit_mm, None, &NONE) else { return vec![] };
    if !py_eq(get(&plan, "status"), &s("ready")) {
        return vec![];
    }
    let mut ranks: Vec<i64> = vec![];
    for entry in as_list(get(&plan, "setups")) {
        if py_eq(get(entry, "zero"), &s("vise")) && truthy(get(entry, "rank")) {
            if let Ok(rank) = py_int_of(&entry["rank"]) {
                if !ranks.contains(&rank) {
                    ranks.push(rank);
                }
            }
        }
    }
    ranks
}

// py: backend/app/services/milling_datum_plan.py::assign_offsets @ 4e9093757842
pub fn assign_offsets(station_offsets: &[Option<String>]) -> Vec<String> {
    let taken: Vec<&String> = station_offsets.iter().flatten().filter(|o| !o.is_empty()).collect();
    let mut free: Vec<&str> = WORK_OFFSETS.iter().copied().filter(|o| !taken.iter().any(|t| t.as_str() == *o)).collect();
    let mut result = vec![];
    for offset in station_offsets {
        match offset {
            Some(o) if !o.is_empty() => result.push(o.clone()),
            _ => result.push(if !free.is_empty() { free.remove(0).to_string() } else { WORK_OFFSETS[5].to_string() }),
        }
    }
    result
}

// A raw wall on the jaw or the stop needs at least this stock allowance to clean up (mm).
pub const CLEAN_UP_MM: f64 = 0.3;
// A later setup keeps the touch zero when a feature tolerance of the part is tighter than this (± mm).
pub const VISE_ZERO_TOLERANCE_MM: f64 = 0.05;
// The aspects whose tolerance depends on where the work zero is.
pub const DATUM_ASPECTS: [&str; 5] = ["length", "depth", "position", "symmetry", "profile"];
/// ``feature_tolerance_binding.STALE_PREFIX`` (owner A gives it in `feature_tolerances`).
use crate::feature_tolerances::STALE_PREFIX;

fn answers_of_call(config: &Value) -> ScResult<Value> {
    Ok(Value::Object(crate::feature_tolerances::answers_of(if config.is_null() { None } else { Some(config) })))
}

// py: backend/app/services/milling_datum_plan.py::datum_tolerance_mm @ 35025ac26b06
pub fn datum_tolerance_mm(config: &Value) -> ScResult<Option<f64>> {
    let mut found: Vec<f64> = vec![];
    let answers = answers_of_call(config)?;
    let e = empty();
    if let Some(m) = as_dict(&answers) {
        for (key, entry) in m {
            let aspect_ok = matches!(get(entry, "aspect"), Value::String(a) if DATUM_ASPECTS.contains(&a.as_str()));
            if truthy(get(entry, "stale")) || key.starts_with(STALE_PREFIX) || !aspect_ok {
                continue;
            }
            let spec = if is_dict(get(entry, "spec")) { &entry["spec"] } else { &e };
            let (upper, lower) = (_number(get(spec, "upper")), _number(get(spec, "lower")));
            if py_eq(get(spec, "type"), &s("plus_minus")) && upper.is_some() && lower.is_some() && upper.unwrap() > lower.unwrap() {
                found.push((upper.unwrap() - lower.unwrap()) / 2.0);
            } else if py_eq(get(spec, "type"), &s("geometric")) && _number(get(spec, "value")).filter(|v| *v != 0.0).unwrap_or(0.0) > 0.0 {
                found.push(_number(&spec["value"]).unwrap() / 2.0);
            }
        }
    }
    let mut least: Option<f64> = None;
    for v in found {
        least = Some(match least {
            None => v,
            Some(cur) => py_min2(cur, v),
        });
    }
    Ok(least.map(|v| py_round(v, 4)))
}

// py: backend/app/services/milling_datum_plan.py::_wall_held @ f9c82becaba3
pub fn _wall_held(side: &SideReader, axis_name: &str, sign: i64, seat_z: f64, grip: f64, done: &Value) -> ScResult<bool> {
    let (bands, whole) = side.coverage(axis_name, sign)?;
    if whole {
        return Ok(true);
    }
    let across = if axis_name == "x" { "y" } else { "x" };
    Ok(_union_covers(&bands, "z", seat_z, seat_z + grip)
        || _union_covers(&bands, across, ff(done, &bk(across, "min"))?, ff(done, &bk(across, "max"))?))
}

// py: backend/app/services/milling_datum_plan.py::station_contacts @ 70ffddf3056d
pub fn station_contacts(station: &Value, placed: &Value, side: &SideReader, raw: &Value, done: &Value, number: i64,
                        tolerance_mm: Option<f64>) -> ScResult<(Value, Value, Option<Value>, Vec<String>)> {
    let fixed = py_str(or(get(station, "fixed_jaw_side"), &s("back")));
    let stop_side = py_str(or(get(station, "stop_side"), &s("none")));
    let seat_z = ff(&side.side("z", -1)?, "coordinate_mm")?;
    let zero = json!(0.0);
    let grip = py_float(or(get(placed, "grip_mm"), &zero))?;
    let grip = if grip != 0.0 { grip } else { 5.0 };
    let free_axes: Vec<String> = as_list(get(station, "free_axes")).iter().map(|v| match v {
        Value::String(t) => t.clone(),
        other => py_repr(other),
    }).collect();

    let contact = |axis_name: &str, sign: i64| -> ScResult<(Value, Option<String>)> {
        let wall = side.side(axis_name, sign)?;
        let opposite = side.side(axis_name, -sign)?;
        let key = bk(axis_name, if sign > 0 { "max" } else { "min" });
        let mut machined = py_eq(idx(&wall, "state")?, &s("machined"));
        if machined && axis_name != "z" {
            machined = _wall_held(side, axis_name, sign, seat_z, grip, done)?;
        }
        let face = merge(&[&wall, &obj(vec![
            ("state", s(if machined { "machined" } else { "raw" })),
            ("machined_in_setup", if machined { wall["machined_in_setup"].clone() } else { Value::Null }),
            ("coordinate_mm", vf(py_round(ff(if machined { done } else { raw }, &key)?, 4))),
        ])]);
        if !machined && py_eq(idx(&opposite, "state")?, &s("machined")) && !free_axes.iter().any(|a| a == axis_name) {
            return Ok((face, Some(format!(
                "The {} on the {} is raw and the {} is machined: the touch zero uses the machined face.",
                py_str(idx(&wall, "side")?),
                if axis_name == "z" { "seat" } else { "vise" },
                py_str(idx(&opposite, "side")?)
            ))));
        }
        let allowance = (ff(raw, &key)? - ff(done, &key)?).abs();
        if !machined && CLEAN_UP_MM - 1e-6 > allowance && allowance > 1e-6 {
            return Ok((face, Some(format!(
                "The stock allowance on the {} ({} mm) is less than the clean-up depth ({} mm): the touch zero centres on the raw walls.",
                py_str(idx(&wall, "side")?),
                ff_spec(".2f", allowance),
                gf(CLEAN_UP_MM)
            ))));
        }
        Ok((face, None))
    };

    let (jaw_face, why_y) = contact("y", if fixed == "back" { 1 } else { -1 })?;
    let (seat_face, why_z) = contact("z", -1)?;
    let stop_used = truthy(get(station, "stop_used"));
    let (stop_face, why_x) = if (stop_side == "left" || stop_side == "right") && stop_used {
        let (f, w) = contact("x", if stop_side == "left" { -1 } else { 1 })?;
        (Some(f), w)
    } else {
        (None, None)
    };
    let mut reasons: Vec<String> = [why_y, why_z, why_x].into_iter().flatten().filter(|w| !w.is_empty()).collect();
    if (stop_side == "left" || stop_side == "right") && !stop_used {
        reasons.push(if truthy(get(station, "stop_reason")) {
            py_str(&station["stop_reason"])
        } else {
            "The end face of the part does not reach the work stop.".to_string()
        });
    }
    if number > 1 {
        if let Some(t) = tolerance_mm {
            if t < VISE_ZERO_TOLERANCE_MM - 1e-9 {
                reasons.push(format!(
                    "A feature tolerance of the part is ±{} mm, tighter than ±{} mm: the touch zero holds it.",
                    gf(t),
                    gf(VISE_ZERO_TOLERANCE_MM)
                ));
            }
        }
    }
    Ok((jaw_face, seat_face, stop_face, reasons))
}

// py: backend/app/services/milling_datum_plan.py::station_turn_check @ 1d1f020cc8df
/// ``inputs``: Null is None.
pub fn station_turn_check(inputs: &Value, setup: &Value, earlier_ranks: Vec<Value>, number: i64) -> ScResult<Option<crate::milling_placement::TurnCheck>> {
    let axis = face_axis_of(&py_str(get(setup, "face")));
    let Some(axis) = axis.filter(|a| truthy(inputs) && nc_frames(*a).is_some()) else { return Ok(None) };
    let mut machined_before: Machined = IndexMap::new();
    for (position, rank) in earlier_ranks.iter().enumerate() {
        _add_machined(&mut machined_before, inputs, rank, position as i64 + 1)?;
    }
    let stock_box = idx(inputs, "stock_box")?.clone();
    let finished_box = idx(inputs, "finished_box")?.clone();
    let state = get(setup, "part_state_box").clone();
    let tolerance = _number(get(inputs, "datum_tolerance_mm"));
    let check = move |placed: &Value| -> ScResult<Option<String>> {
        let zero = json!(0);
        let base = nc_frames(axis).unwrap();
        let frame = nc_turned_frame(&base, py_int_of(or(get(placed, "rotation_deg"), &zero))?)?;
        let origin = nc_setup_origin(&frame, &stock_box)?;
        let raw = _local_box(&frame, &_state_box(&stock_box, &state)?, origin)?;
        let done = _local_box(&frame, &finished_box, origin)?;
        let side = _side_reader(frame, origin, raw.clone(), done.clone(), &machined_before, &finished_box);
        let e = empty();
        let (_, _, _, reasons) = station_contacts(or(get(placed, "station"), &e), placed, &side, &raw, &done, number, tolerance)?;
        let text = reasons.join(" ");
        Ok(if text.is_empty() { None } else { Some(text) })
    };
    Ok(Some(Box::new(check)))
}

// py: backend/app/services/milling_datum_plan.py::_shifted @ 0caa798276ae
pub fn _shifted(text: &str, axis: &str, value: f64, offset_value: f64, offset: &str) -> String {
    let old = format!("{}{}", axis.to_uppercase(), _fmt(value));
    let Some(pos) = text.rfind(&old) else { return text.to_string() };
    let (head, tail) = (&text[..pos], &text[pos + old.len()..]);
    format!("{head}{}{} in {offset}{tail}", axis.to_uppercase(), _fmt(offset_value))
}

fn g52_shift_call(contact: &Value, parallels_mm: f64) -> ScResult<Value> {
    Ok(crate::vise_calibration::g52_shift(contact, Some(parallels_mm)))
}

type TouchFn<'f> = &'f dyn Fn(&Value) -> ScResult<Option<f64>>;
type HeldFn<'f> = &'f dyn Fn(&Value) -> ScResult<Option<(f64, String)>>;
type TopPointFn<'f> = &'f dyn Fn(&Value) -> ScResult<(Option<Value>, Option<Value>)>;

fn state_words(face: &Value) -> String {
    state_text(face)
}

// py: backend/app/services/milling_datum_plan.py::_vise_zero @ 374feb5a7d75
pub fn _vise_zero(number: i64, station: &Value, placed: &Value, side: &SideReader, raw: &Value, done: &Value, top: &Value, seat: &Value,
                  refs: &Value, checks: &[Value], limit: f64, touch: TouchFn, held: HeldFn, top_point: TopPointFn, solids: &[Value],
                  tolerance_mm: Option<f64>) -> ScResult<Value> {
    let fixed = py_str(or(get(station, "fixed_jaw_side"), &s("back")));
    let stop_side = py_str(or(get(station, "stop_side"), &s("none")));
    let offset = py_str(or(get(station, "work_offset"), &s("G54")));
    let e = empty();
    let parallels = or(get(station, "parallels"), &e).clone();
    let zero = json!(0.0);
    let lift = if !get(&parallels, "height_mm").is_null() {
        py_float(&parallels["height_mm"])?
    } else {
        py_float(or(get(placed, "parallels_mm"), &zero))?
    };
    let (jaw_face, seat_face, stop_face, reasons) = station_contacts(station, placed, side, raw, done, number, tolerance_mm)?;
    if !reasons.is_empty() {
        return Ok(obj(vec![("zero", s("touch")), ("vise_zero_reason", s(&reasons.join(" ")))]));
    }
    let contact = obj(vec![("x", stop_face.clone().unwrap_or(Value::Null)), ("y", jaw_face.clone()), ("z", seat_face.clone())]);
    let given = g52_shift_call(&contact, lift)?;
    let mut shift = [0.0f64; 3];
    for (i, axis) in ["x", "y", "z"].iter().enumerate() {
        shift[i] = if !get(&given, axis).is_null() { py_float(&given[*axis])? } else { 0.0 };
    }
    let shift_of = |axis: &str| -> ScResult<f64> { Ok(shift[axis_index(axis)?]) };

    let on = if lift <= 1e-6 {
        "the vise bed".to_string()
    } else {
        format!(
            "the {} mm parallels{}",
            gf(lift),
            if truthy(get(&parallels, "tall")) {
                " (tall set, assumed)"
            } else if truthy(get(&parallels, "assumed")) {
                " (typical set, assumed)"
            } else {
                ""
            }
        )
    };
    let mut references = JsonMap::new();
    references.insert("y".into(), obj(vec![
        ("method", s("vise_contact")),
        ("contact", s("fixed_jaw")),
        ("surface", jaw_face.clone()),
        ("value_mm", jaw_face["coordinate_mm"].clone()),
        ("offset_value_mm", vf(0.0)),
        ("fixed_jaw", s(&fixed)),
        ("instruction", s(&format!(
            "Put the {} ({}) on the fixed jaw (the {fixed} jaw). No touch: the vise zero gives Y.",
            py_str(idx(&jaw_face, "side")?),
            state_words(&jaw_face)
        ))),
    ]));
    references.insert("z".into(), obj(vec![
        ("method", s("vise_contact")),
        ("contact", s("parallels")),
        ("surface", seat_face.clone()),
        ("value_mm", seat_face["coordinate_mm"].clone()),
        ("offset_value_mm", vf(py_round(lift, 4))),
        ("parallels_mm", vf(py_round(lift, 4))),
        ("instruction", s(&format!(
            "Put the {} ({}) on {on}. No touch: the vise zero gives Z.",
            py_str(idx(&seat_face, "side")?),
            state_words(&seat_face)
        ))),
    ]));
    if let Some(stop_face) = stop_face.as_ref().filter(|f| truthy(f)) {
        references.insert("x".into(), obj(vec![
            ("method", s("vise_contact")),
            ("contact", s("stop")),
            ("surface", stop_face.clone()),
            ("value_mm", stop_face["coordinate_mm"].clone()),
            ("offset_value_mm", vf(0.0)),
            ("stop_side", s(&stop_side)),
            ("instruction", s(&format!(
                "Push the {} ({}) against the work stop. No touch: the vise zero gives X.",
                py_str(idx(stop_face, "side")?),
                state_words(stop_face)
            ))),
        ]));
    } else {
        let x = idx(refs, "x")?.clone();
        references.insert("x".into(), merge(&[&x, &obj(vec![("offset_value_mm", get(&x, "value_mm").clone()), ("no_stop", json!(true))])]));
    }
    let mut ordered = JsonMap::new();
    for name in ["x", "y", "z"] {
        ordered.insert(name.into(), references[name].clone());
    }
    let references = Value::Object(ordered);
    let found: Vec<Value> = _checks(number, &references, side, top, &references["z"], raw, done, limit, touch, held, solids)?
        .into_iter()
        .filter(|item| py_eq(get(item, "kind"), &s("position")))
        .collect();
    let mut point = if let Some(first) = found.first() {
        first.clone()
    } else {
        let raw_top = py_eq(idx(top, "state")?, &s("raw"));
        let allowance = if raw_top { py_round(ff(raw, "z_max")? - ff(done, "z_max")?, 4) } else { 0.0 };
        let width = if allowance > limit { allowance } else { limit };
        let mut pairs = vec![
            ("kind", s(if raw_top { "stock_height" } else { "position" })),
            ("axis", s("z")),
            ("surface", s("top face")),
            ("expected_mm", top["coordinate_mm"].clone()),
            ("minus_mm", vf(width)),
            ("plus_mm", vf(width)),
        ];
        if py_eq(idx(top, "state")?, &s("machined")) {
            pairs.push(("machined_in_setup", top["machined_in_setup"].clone()));
        }
        pairs.push(("instruction", s(&format!(
            "Touch the {}top face. Enter the Z value. It must be Z{} ± {} mm.",
            if raw_top { "raw " } else { "" },
            _fmt(ff(top, "coordinate_mm")?),
            gf(width)
        ))));
        let mut p = obj(pairs);
        if !solids.is_empty() {
            let (spot, cover) = top_point(top)?;
            match spot {
                None => {
                    let label = _label(cover.as_ref());
                    update(&mut p, vec![("touchable", json!(false)), ("blocked_by", s(&label)), ("problem", s(&format!("is under the {label}")))]);
                }
                Some(spot) => set(&mut p, "touch_point", spot),
            }
        }
        p
    };
    let axis = py_str(idx(&point, "axis")?);
    let expected = ff(&point, "expected_mm")?;
    let offset_expected = py_round(expected + shift_of(&axis)?, 4);
    set(&mut point, "offset_expected_mm", vf(offset_expected));
    let text = _shifted(&py_str(idx(&point, "instruction")?), &axis, expected, offset_expected, &offset);
    set(&mut point, "instruction", s(&text));
    set(&mut point, "check_point", json!(true));
    let mut fallback_refs = JsonMap::new();
    if let Some(m) = as_dict(refs) {
        for (name, r) in m {
            let value = get(r, "value_mm");
            let mut moved = r.clone();
            if let Value::Number(_) = value {
                let v = py_float(value)?;
                let ov = py_round(v + shift_of(name)?, 4);
                set(&mut moved, "offset_value_mm", vf(ov));
                let text = _shifted(&py_str(or(get(r, "instruction"), &s(""))), name, v, ov, &offset);
                set(&mut moved, "instruction", s(&text));
            }
            fallback_refs.insert(name.clone(), moved);
        }
    }
    let mut fallback_checks = vec![];
    for item in checks {
        let mut moved = item.clone();
        if !py_eq(get(item, "kind"), &s("alignment")) && matches!(get(item, "expected_mm"), Value::Number(_)) {
            let item_axis = py_str(idx(item, "axis")?);
            let expected = ff(item, "expected_mm")?;
            let oe = py_round(expected + shift_of(&item_axis)?, 4);
            set(&mut moved, "offset_expected_mm", vf(oe));
            let text = _shifted(&py_str(or(get(item, "instruction"), &s(""))), &item_axis, expected, oe, &offset);
            set(&mut moved, "instruction", s(&text));
        }
        fallback_checks.push(moved);
    }
    let contact_record = obj(vec![
        ("fixed_jaw_face", jaw_face.clone()),
        ("fixed_jaw_side", s(&fixed)),
        ("stop_face", stop_face.clone().unwrap_or(Value::Null)),
        ("stop_side", s(&stop_side)),
        ("seat_face", seat_face.clone()),
        ("parallels_mm", vf(py_round(lift, 4))),
        ("parallels_item", get(&parallels, "item_id").clone()),
        ("parallels_assumed", json!(truthy(get(&parallels, "assumed")))),
    ]);
    Ok(obj(vec![
        ("zero", s("vise")),
        ("work_offset", s(&offset)),
        ("shift", obj(vec![("x", vf(py_round(shift[0], 4))), ("y", vf(py_round(shift[1], 4))), ("z", vf(py_round(shift[2], 4)))])),
        ("contact", contact_record),
        ("references", references),
        ("checks", Value::Array(vec![point.clone()])),
        ("check_point", point),
        ("touch_fallback", obj(vec![("references", Value::Object(fallback_refs)), ("checks", Value::Array(fallback_checks))])),
    ]))
}

// py: backend/app/services/milling_datum_plan.py::_depth_text @ e4e085ce574c
pub fn _depth_text(depth: Option<f64>) -> String {
    match depth {
        Some(d) => format!(" at Z{}", _fmt(d)),
        None => String::new(),
    }
}

// py: backend/app/services/milling_datum_plan.py::_window_text @ 7821cf1186d1
pub fn _window_text(surface: &Value) -> ScResult<String> {
    let window = get(surface, "window");
    if !truthy(window) {
        return Ok(String::new());
    }
    let w = as_list(window);
    if w.len() != 3 {
        return Err(ScError::value_error("expected 3 values to unpack"));
    }
    let axis = py_str(&w[0]).to_uppercase();
    Ok(format!(" between {axis}{} and {axis}{}", _fmt(py_float(&w[1])?), _fmt(py_float(&w[2])?)))
}

// py: backend/app/services/milling_datum_plan.py::_summary @ 7be120585a9a
pub fn _summary(r: &Value) -> ScResult<String> {
    let method = py_str(idx(r, "method")?);
    if method == "centre_on_walls" {
        return Ok(format!("CENTRE OF RAW WALLS AT {}", _fmt(ff(r, "value_mm")?)));
    }
    let surface = idx(r, "surface")?;
    if method == "vise_contact" {
        let lift = _number(get(r, "parallels_mm")).filter(|v| *v != 0.0).unwrap_or(0.0);
        let contact = py_str(get(r, "contact"));
        let where_ = match contact.as_str() {
            "fixed_jaw" => "VISE FIXED JAW".to_string(),
            "stop" => "VISE WORK STOP".to_string(),
            "parallels" => {
                if lift > 0.0 {
                    format!("VISE PARALLELS {} MM", gf(lift))
                } else {
                    "VISE BED".to_string()
                }
            }
            _ => "VISE".to_string(),
        };
        return Ok(format!("{where_} {} NO TOUCH", state_raw_text(surface)?));
    }
    let side = py_str(idx(surface, "side")?);
    let where_ = match method.as_str() {
        "touch_support" => py_str(or(get(r, "support"), &s("SUPPORT"))),
        "touch_plate" => "ANGLE PLATE FACE".to_string(),
        "touch_fixed_jaw" => "FIXED VISE JAW FACE".to_string(),
        "soft_jaw_pocket" => "SOFT JAW POCKET NO TOUCH".to_string(),
        _ => side,
    };
    let where_ = sc_py::py_upper(&where_).replace('(', "").replace(')', "");
    Ok(format!("{where_} {} AT {}", state_raw_text(surface)?, _fmt(ff(r, "value_mm")?)))
}

/// ``f"MACHINED S{surface['machined_in_setup']}" if surface["state"] == "machined" else "RAW"``.
fn state_raw_text(surface: &Value) -> ScResult<String> {
    Ok(if py_eq(idx(surface, "state")?, &s("machined")) {
        format!("MACHINED S{}", py_str(idx(surface, "machined_in_setup")?))
    } else {
        "RAW".to_string()
    })
}

// py: backend/app/services/milling_datum_plan.py::_checks @ 33051a17cfad
pub fn _checks(number: i64, refs: &Value, side: &SideReader, top: &Value, z_ref: &Value, raw: &Value, done: &Value, limit: f64, touch: TouchFn,
               held: HeldFn, solids: &[Value]) -> ScResult<Vec<Value>> {
    let mut checks = vec![];
    let x = idx(refs, "x")?;
    let method = py_str(idx(x, "method")?);
    let wall = if method != "centre_on_walls" { idx(x, "surface")? } else { at(idx(x, "surfaces")?, 0)? };
    if method != "touch_plate" && method != "soft_jaw_pocket" && !truthy(get(x, "before_clamping")) {
        let window = get(wall, "window");
        let bx = if py_eq(get(wall, "state"), &s("machined")) { done } else { raw };
        let (mut low, mut high) = if truthy(window) && py_eq(at(window, 0)?, &s("y")) {
            (py_float(at(window, 1)?)?, py_float(at(window, 2)?)?)
        } else {
            (ff(bx, "y_min")?, ff(bx, "y_max")?)
        };
        let depth = _number(get(x, "touch_depth_mm"));
        for solid in solids {
            let Some(depth) = depth else { continue };
            if !py_eq(get(solid, "kind"), &s("jaw")) {
                continue;
            }
            let jaw = sbx(solid);
            if !(jaw[4] - EPS < depth + _r() && depth - _r() < jaw[5] + EPS) {
                continue;
            }
            if jaw[3] <= 0.0 + EPS {
                low = py_max2(low, jaw[3]);
            } else if jaw[2] >= 0.0 - EPS {
                high = py_min2(high, jaw[2]);
            }
        }
        let free = py_max2(0.0, high - low);
        let mut length = py_min2(free, py_max2(0.0, (free - 2.0 * (_r() + TOUCH_MARGIN_MM)) / 0.8));
        let side_of = side_key(&s(&py_str(get(wall, "side"))));
        if let (Some(depth), Some(side_of)) = (depth, side_of) {
            if side_of.0 == "x" {
                if let Some(coordinate) = _number(get(wall, "coordinate_mm")) {
                    let (centre, step) = (_across(wall, "y")?, 1.0 / 0.8);
                    while length > 0.0
                        && [-1i64, 1].iter().any(|offset| _blocking("x", side_of.1, coordinate, centre + *offset as f64 * 0.4 * length, depth, solids).is_some())
                    {
                        length = py_max2(0.0, length - step);
                    }
                }
            }
        }
        let wall_side = py_str(idx(wall, "side")?);
        checks.push(obj(vec![
            ("kind", s("alignment")),
            ("axis", s("x")),
            ("surface", wall["side"].clone()),
            ("expected_mm", vf(0.0)),
            ("minus_mm", vf(limit)),
            ("plus_mm", vf(limit)),
            ("spacing_mm", vf(py_round(0.8 * length, 1))),
            ("instruction", s(&format!(
                "Touch the {wall_side} at two points {} mm apart along Y{}{}. Enter the second X value minus the first. It must be 0 ± {} mm (the part is square to the table).",
                py_round0(0.8 * length)?,
                _depth_text(_number(get(x, "touch_depth_mm"))),
                _window_text(wall)?,
                gf(limit)
            ))),
        ]));
    }
    let mut used: Vec<String> = vec![];
    if let Some(m) = as_dict(refs) {
        for r in m.values() {
            let items: Vec<&Value> = if r.get("surface").is_some() { vec![&r["surface"]] } else { as_list(idx(r, "surfaces")?).iter().collect() };
            for item in items {
                used.push(py_str(idx(item, "part_face")?));
            }
        }
    }
    for (axis_name, sign) in [("x", 1i64), ("x", -1), ("y", 1), ("y", -1), ("z", 1)] {
        let candidate = side.side(axis_name, sign)?;
        if number > 1 && py_eq(idx(&candidate, "state")?, &s("machined")) && !used.contains(&py_str(idx(&candidate, "part_face")?)) {
            let depth = if axis_name != "z" { touch(&candidate)? } else { None };
            if depth.is_none() && held(&candidate)?.is_some() {
                continue;
            }
            let name = axis_name.to_uppercase();
            let mut pairs = vec![
                ("kind", s("position")),
                ("axis", s(axis_name)),
                ("surface", candidate["side"].clone()),
                ("expected_mm", candidate["coordinate_mm"].clone()),
                ("minus_mm", vf(limit)),
                ("plus_mm", vf(limit)),
                ("machined_in_setup", candidate["machined_in_setup"].clone()),
                ("touch_depth_mm", opt_f(depth)),
            ];
            if truthy(get(&candidate, "window")) {
                pairs.push(("window", candidate["window"].clone()));
            }
            pairs.push(("instruction", s(&format!(
                "Touch the {} (machined in setup {}){}{}. Enter the {name} value. It must be {name}{} ± {} mm.",
                py_str(idx(&candidate, "side")?),
                py_str(idx(&candidate, "machined_in_setup")?),
                _depth_text(depth),
                _window_text(&candidate)?,
                _fmt(ff(&candidate, "coordinate_mm")?),
                gf(limit)
            ))));
            checks.push(obj(pairs));
            break;
        }
    }
    if py_eq(idx(z_ref, "method")?, &s("touch_support")) && py_eq(idx(top, "state")?, &s("raw")) {
        let allowance = py_round(ff(raw, "z_max")? - ff(done, "z_max")?, 4);
        if allowance > 0.0 {
            checks.push(obj(vec![
                ("kind", s("stock_height")),
                ("axis", s("z")),
                ("surface", s("top face")),
                ("expected_mm", top["coordinate_mm"].clone()),
                ("minus_mm", vf(allowance)),
                ("plus_mm", vf(allowance)),
                ("instruction", s(&format!(
                    "Touch the raw top face. Enter the Z value. It must be Z{} ± {} mm (the stock to face). Lower: the stock is too thin; higher: chips or a burr lift the part.",
                    _fmt(ff(top, "coordinate_mm")?),
                    gf(allowance)
                ))),
            ]));
        }
    }
    Ok(checks)
}

// py: backend/app/services/milling_datum_plan.py::nc_comment_lines @ 1189f9dfb899
pub fn nc_comment_lines(entry: &Value) -> ScResult<Vec<String>> {
    if !truthy(entry) {
        return Ok(vec![]);
    }
    let mut lines = vec![];
    let vise = py_eq(get(entry, "zero"), &s("vise"));
    let offset = py_str(idx(entry, "work_offset")?);
    if vise {
        let e = empty();
        let shift = or(get(entry, "shift"), &e);
        let zero = json!(0.0);
        let mut parts = vec![];
        for axis in ["x", "y", "z"] {
            parts.push(format!("{}{}", axis.to_uppercase(), _fmt(py_float(or(get(shift, axis), &zero))?)));
        }
        lines.push(format!("{offset} VISE ZERO PLUS G52 {}", parts.join(" ")));
    }
    for name in ["x", "y", "z"] {
        let r = idx(idx(entry, "references")?, name)?;
        lines.push(format!("{offset} {} {}", name.to_uppercase(), _summary(r)?));
    }
    if vise {
        lines.push("NO CURRENT VISE CALIBRATION USE THE TOUCH DATUMS".into());
        lines.push("CHECK POINT ON THE SETUP SHEET BEFORE CYCLE START".into());
    } else {
        lines.push("ZERO AND CHECKS ON THE SETUP SHEET".into());
        lines.push("DO THE DATUM CHECKS BEFORE CYCLE START".into());
    }
    Ok(lines)
}

fn point_of(item: &Value) -> ScResult<Option<[f64; 3]>> {
    let point = get(item, "touch_point");
    if is_list(point) && as_list(point).len() == 3 {
        let p = as_list(point);
        return Ok(Some([py_float(&p[0])?, py_float(&p[1])?, py_float(&p[2])?]));
    }
    Ok(None)
}

// py: backend/app/services/milling_datum_plan.py::_touches @ 429d633dabee
pub fn _touches(entry: &Value) -> ScResult<Vec<(String, TouchValues, TouchKey)>> {
    let mut found: Vec<(String, TouchValues, TouchKey)> = vec![];
    let e = empty();
    let refs = or(get(entry, "references"), &e);

    let mut wall = |found: &mut Vec<(String, TouchValues, TouchKey)>, what: &str, key: TouchKey, surface: &Value, depth: &Value,
                    across: Option<f64>|
     -> ScResult<()> {
        let surface = or(surface, &e);
        let axis_sign = side_key(&s(&py_str(get(surface, "side"))));
        let Some(axis_sign) = axis_sign else { return Ok(()) };
        if axis_sign.0 == "z" || _number(get(surface, "coordinate_mm")).is_none() {
            return Ok(());
        }
        let other = if axis_sign.0 == "x" { "y" } else { "x" };
        let across = match across {
            Some(a) => a,
            None => _across(surface, other)?,
        };
        found.push((what.to_string(), TouchValues::Wall(axis_sign.0, axis_sign.1, py_float(&surface["coordinate_mm"])?, across, _number(depth)), key));
        Ok(())
    };

    for name in ["x", "y"] {
        let r = or(get(refs, name), &e);
        let what = format!("the {} zero", name.to_uppercase());
        let key = TouchKey::Ref(name);
        let method = get(r, "method");
        if py_eq(method, &s("centre_on_walls")) {
            for surface in as_list(get(r, "surfaces")) {
                wall(&mut found, &what, key, surface, get(r, "touch_depth_mm"), None)?;
            }
        } else if py_eq(method, &s("touch_face")) && !truthy(get(r, "before_clamping")) {
            wall(&mut found, &what, key, get(r, "surface"), get(r, "touch_depth_mm"), None)?;
        } else if py_eq(method, &s("touch_plate")) && point_of(r)?.is_some() {
            let surface = or(get(r, "surface"), &e);
            let (axis, sign) = side_key(&s(&py_str(get(surface, "side")))).unwrap_or((axis_name_static(name), 1));
            let [x, y, z] = point_of(r)?.unwrap();
            let zero = json!(0.0);
            found.push((what, TouchValues::Plate(axis, -sign, py_float(or(get(surface, "coordinate_mm"), &zero))?, if axis == "x" { y } else { x }, z), key));
        } else if py_eq(method, &s("touch_fixed_jaw")) {
            let surface = or(get(r, "surface"), &e);
            let sign = side_key(&s(&py_str(get(surface, "side")))).unwrap_or(("y", 1)).1;
            if let Some([x, y, z]) = point_of(r)? {
                found.push((what, TouchValues::Jaw(x, y, z, -sign, truthy(get(r, "before_clamping"))), key));
            }
        }
    }
    let z = or(get(refs, "z"), &e);
    if py_eq(get(z, "method"), &s("touch_face")) && _number(get(z, "value_mm")).is_some() {
        let surface = or(get(z, "surface"), &e);
        let p = match point_of(z)? {
            Some(p) => p,
            None => [_across(surface, "x")?, _across(surface, "y")?, py_float(&z["value_mm"])?],
        };
        found.push(("the Z zero".into(), TouchValues::Top(p[0], p[1], p[2]), TouchKey::Ref("z")));
    } else if py_eq(get(z, "method"), &s("touch_support")) && point_of(z)?.is_some() {
        let p = point_of(z)?.unwrap();
        found.push(("the Z zero".into(), TouchValues::Support(p[0], p[1], p[2]), TouchKey::Ref("z")));
    }
    let x = or(get(refs, "x"), &e);
    let x_method = get(x, "method");
    let empty_list = json!([{}]);
    for (index, check) in as_list(get(entry, "checks")).iter().enumerate() {
        let kind = get(check, "kind");
        let check_axis = get(check, "axis");
        if py_eq(kind, &s("alignment")) && (py_eq(x_method, &s("touch_face")) || py_eq(x_method, &s("centre_on_walls"))) {
            let surface = if py_eq(x_method, &s("touch_face")) { get(x, "surface") } else { &as_list(or(get(x, "surfaces"), &empty_list))[0] };
            let zero = json!(0.0);
            let (centre, spacing) = (_across(surface, "y")?, py_float(or(get(check, "spacing_mm"), &zero))?);
            for offset in [-spacing / 2.0, spacing / 2.0] {
                wall(&mut found, "the alignment check", TouchKey::Check(index), surface, get(x, "touch_depth_mm"), Some(centre + offset))?;
            }
        } else if py_eq(kind, &s("position")) && (py_eq(check_axis, &s("x")) || py_eq(check_axis, &s("y"))) {
            let surface = obj(vec![
                ("side", get(check, "surface").clone()),
                ("coordinate_mm", get(check, "expected_mm").clone()),
                ("window", get(check, "window").clone()),
            ]);
            wall(&mut found, "the position check", TouchKey::Check(index), &surface, get(check, "touch_depth_mm"), None)?;
        } else if (py_eq(kind, &s("position")) || py_eq(kind, &s("stock_height"))) && py_eq(check_axis, &s("z")) {
            let surface = obj(vec![("window", get(check, "window").clone())]);
            let what = if py_eq(kind, &s("position")) { "the position check" } else { "the stock height check" };
            let zero = json!(0.0);
            let p = match point_of(check)? {
                Some(p) => p,
                None => [_across(&surface, "x")?, _across(&surface, "y")?, py_float(or(get(check, "expected_mm"), &zero))?],
            };
            found.push((what.into(), TouchValues::Top(p[0], p[1], p[2]), TouchKey::Check(index)));
        }
    }
    Ok(found)
}

// py: backend/app/services/milling_datum_plan.py::_workpiece @ d29f229bb240
pub fn _workpiece(placement: Option<&Value>, raw: Option<&Value>) -> ScResult<Option<[f64; 2]>> {
    let e = empty();
    let placement = placement.unwrap_or(&e);
    let view = or(get(placement, "view"), &e);
    let bx = get(view, "workpiece_mm");
    let default_centre = json!([0.0, 0.0]);
    let centre = or(get(placement, "center_mm"), &default_centre);
    if is_list(bx) && as_list(bx).len() == 4 {
        let c0 = py_float(at(centre, 0)?)?;
        return Ok(Some([py_float(&as_list(bx)[0])? - c0, py_float(&as_list(bx)[1])? - c0]));
    }
    match raw {
        Some(raw) if truthy(raw) => Ok(Some([ff(raw, "x_min")?, ff(raw, "x_max")?])),
        _ => Ok(None),
    }
}

fn label_or_kind(solid: &Value) -> String {
    py_str(or(get(solid, "label"), get(solid, "kind")))
}

// py: backend/app/services/milling_datum_plan.py::_touch_problem @ fa79bd03557e
pub fn _touch_problem(values: &TouchValues, solids: &[Value], workpiece: Option<[f64; 2]>) -> ScResult<Option<String>> {
    match *values {
        TouchValues::Wall(axis, sign, coordinate, across, depth) => {
            let Some(depth) = depth else {
                let top = _wall_top(axis, sign, coordinate, across, solids);
                return Ok(top.map(|t| format!("has no touch depth above the {}", t.1)));
            };
            Ok(_blocking(axis, sign, coordinate, across, depth, solids).map(|solid| format!("is inside or under the {}", label_or_kind(solid))))
        }
        TouchValues::Top(x, y, z) => Ok(_above(x, y, z, solids).map(|solid| format!("is under the {}", label_or_kind(solid)))),
        TouchValues::Support(x, y, z) => Ok(_support_problem(x, y, z, solids)),
        TouchValues::Plate(axis, sign, coordinate, across, z) => _plate_problem(axis, sign, coordinate, across, z, solids),
        TouchValues::Jaw(x, y, z, sign, before) => {
            if let Some(solid) = _blocking("y", sign, y, x, z, solids) {
                return Ok(Some(format!("is inside or under the {}", label_or_kind(solid))));
            }
            let r = _r();
            let on_jaw = solids.iter().any(|solid| {
                let b = sbx(solid);
                py_eq(get(solid, "kind"), &s("jaw"))
                    && (if sign < 0 { b[2] >= y - TOUCH_TOLERANCE_MM } else { b[3] <= y + TOUCH_TOLERANCE_MM })
                    && b[0] <= x - r + EPS
                    && x + r <= b[1] + EPS
                    && b[4] + EPS < z
                    && z < b[5] + EPS
            });
            if !on_jaw {
                return Ok(Some("is not on the face of a vise jaw".into()));
            }
            if let Some(w) = workpiece {
                if !before && w[0] - EPS < x + r && x - r < w[1] + EPS {
                    return Ok(Some("is not beside the part (the probe ball meets the part)".into()));
                }
            }
            Ok(None)
        }
    }
}

// py: backend/app/services/milling_datum_plan.py::touch_check @ 55687725fdb3
/// ``datums``: Null is None; ``placements``: None is no placements.
pub fn touch_check(datums: &Value, placements: Option<&[Value]>) -> ScResult<Value> {
    let e = empty();
    let tool = or(get(or(datums, &e), "touch_tool"), &e);
    let tip = _number(get(tool, "tip_diameter_mm")).filter(|v| *v != 0.0).unwrap_or(ASSUMED_TIP_DIAMETER_MM);
    let _token = TipRadius::set(tip / 2.0);
    _touch_check(datums, placements)
}

fn placement_for<'a>(items: &[&'a Value], entry: &Value) -> Option<&'a Value> {
    match lookup(items, "rank", get(entry, "rank")) {
        Some(found) => found,
        None => lookup(items, "tool_axis", get(entry, "tool_axis")).flatten(),
    }
}

// py: backend/app/services/milling_datum_plan.py::_touch_check @ ffc29769afea
pub fn _touch_check(datums: &Value, placements: Option<&[Value]>) -> ScResult<Value> {
    let e = empty();
    if !truthy(datums) || !py_eq(get(datums, "status"), &s("ready")) {
        let reason = if truthy(get(or(datums, &e), "reason")) { datums["reason"].clone() } else { s("No datum plan.") };
        return Ok(obj(vec![("result", s("not_checked")), ("reason", reason)]));
    }
    let items: Vec<&Value> = placements.unwrap_or(&[]).iter().filter(|item| is_dict(item)).collect();
    let mut refused: Vec<Value> = vec![];
    let mut entries: Vec<Value> = vec![];
    for entry in items_if_list(get(datums, "setups")) {
        entries.push(entry.clone());
        if is_dict(get(entry, "touch_fallback")) {
            entries.push(merge(&[entry, &entry["touch_fallback"], &obj(vec![("setup", s(&format!("{} (touch fallback)", py_str(get(entry, "setup")))))])]));
        }
    }
    for entry in &entries {
        let placement = placement_for(&items, entry);
        let refs = or(get(entry, "references"), &e);
        let mut items_of: Vec<(Option<&str>, usize, &Value)> = vec![];
        for name in ["x", "y", "z"] {
            items_of.push((Some(name), 0, or(get(refs, name), &e)));
        }
        for (index, item) in as_list(get(entry, "checks")).iter().enumerate() {
            items_of.push((None, index, item));
        }
        for (name, _index, item) in items_of {
            if matches!(get(item, "touchable"), Value::Bool(false)) {
                let what = match name {
                    Some(n) => format!("the {} zero", n.to_uppercase()),
                    None => format!("the {} check", py_str(or(get(item, "kind"), &s("datum"))).replace('_', " ")),
                };
                let problem = if truthy(get(item, "problem")) {
                    item["problem"].clone()
                } else {
                    s(&format!("is covered by the {}", py_str(or(get(item, "blocked_by"), &s("holding")))))
                };
                refused.push(obj(vec![("setup", get(entry, "setup").clone()), ("touch", s(&what)), ("problem", problem)]));
            }
        }
        let reach = _number(get(datums, "stylus_reach_mm")).filter(|v| *v != 0.0).unwrap_or(ASSUMED_STYLUS_REACH_MM);
        let touches = _touches(entry)?;
        for (what, values, _key) in &touches {
            if let TouchValues::Wall(_, _, _, _, Some(depth)) = values {
                if *depth < -reach - TOUCH_TOLERANCE_MM {
                    let problem = format!("is {} mm below the top, deeper than the touch tool reaches ({} mm)", gf(-depth), gf(reach));
                    refused.push(obj(vec![("setup", get(entry, "setup").clone()), ("touch", s(what)), ("problem", s(&problem))]));
                }
            }
        }
        if !py_eq(get(or(placement.unwrap_or(&NONE), &e), "status"), &s("placed")) {
            continue;
        }
        let solids = _solids(placement)?;
        let workpiece = _workpiece(placement, None)?;
        for (what, values, _key) in &touches {
            let Some(problem) = _touch_problem(values, &solids, workpiece)?.filter(|p| !p.is_empty()) else { continue };
            let known = refused.iter().any(|item| {
                py_eq(get(item, "setup"), get(entry, "setup")) && py_eq(get(item, "touch"), &s(what)) && py_eq(get(item, "problem"), &s(&problem))
            });
            if !known {
                refused.push(obj(vec![("setup", get(entry, "setup").clone()), ("touch", s(what)), ("problem", s(&problem))]));
            }
        }
    }
    if let Some(first) = refused.first() {
        let reason = format!(
            "Setup {}: {} {}. The operator cannot touch it.",
            py_str(idx(first, "setup")?),
            py_str(idx(first, "touch")?),
            py_str(idx(first, "problem")?)
        );
        return Ok(obj(vec![("result", s("fail")), ("touches", Value::Array(refused.clone())), ("reason", s(&reason))]));
    }
    Ok(obj(vec![("result", s("pass"))]))
}

// py: backend/app/services/milling_datum_plan.py::_placement_of @ 564c007c4943
pub fn _placement_of<'a>(entry: &Value, placements: Option<&'a [Value]>) -> Option<&'a Value> {
    let items: Vec<&Value> = placements.unwrap_or(&[]).iter().filter(|item| is_dict(item)).collect();
    placement_for(&items, entry)
}

fn dict_get<'a>(d: &'a Value, key: &str) -> Option<&'a Value> {
    as_dict(d).and_then(|m| m.get(key))
}

// py: backend/app/services/milling_datum_plan.py::holding_check @ 7d5bb9a77557
pub fn holding_check(datums: &Value, placements: Option<&[Value]>) -> ScResult<Value> {
    if !truthy(datums) || !py_eq(get(datums, "status"), &s("ready")) {
        return Ok(json!({"result": "pass", "reason": "No datum plan: the check datum_plan gives the reason."}));
    }
    let e = empty();
    let (mut problems, mut setups): (Vec<String>, Vec<Value>) = (vec![], vec![]);
    for entry in as_list(get(datums, "setups")) {
        let mut pairs = vec![("setup", get(entry, "setup").clone()), ("zero", or(get(entry, "zero"), &s("touch")).clone())];
        if truthy(get(entry, "vise_zero_reason")) {
            pairs.push(("reason", entry["vise_zero_reason"].clone()));
        }
        setups.push(obj(pairs));
        if !py_eq(get(entry, "zero"), &s("vise")) {
            continue;
        }
        let placement = _placement_of(entry, placements).unwrap_or(&e);
        let placement = if truthy(placement) { placement } else { &e };
        let station = or(get(placement, "station"), &e);
        let contact = or(get(entry, "contact"), &e);
        let number = py_str(get(entry, "setup"));
        if !py_eq(get(placement, "status"), &s("placed")) || !truthy(get(placement, "vise_station")) {
            problems.push(format!("Setup {number}: the vise zero needs the setup at the vise station."));
            continue;
        }
        let back = s("back");
        let jaw_side = dict_get(station, "fixed_jaw_side").unwrap_or(&back);
        let jaw_sign: i64 = if py_eq(jaw_side, &s("back")) { 1 } else { -1 };
        if side_key(&s(&py_str(get(or(get(contact, "fixed_jaw_face"), &e), "side")))) != Some(("y", jaw_sign)) {
            problems.push(format!("Setup {number}: the wall on the fixed jaw is not on the {} side.", py_str(get(station, "fixed_jaw_side"))));
        }
        let stop = get(contact, "stop_face");
        if !stop.is_null()
            && side_key(&s(&py_str(get(stop, "side")))) != Some(("x", if py_eq(get(station, "stop_side"), &s("left")) { -1 } else { 1 }))
        {
            problems.push(format!("Setup {number}: the end on the work stop is not on the {} side.", py_str(get(station, "stop_side"))));
        }
        let lift = _number(get(or(get(station, "parallels"), &e), "height_mm"));
        let zero = json!(0.0);
        let contact_lift = py_float(or(get(contact, "parallels_mm"), &zero))?;
        let Some(lift) = lift.filter(|l| (l - contact_lift).abs() <= 1e-3) else {
            problems.push(format!("Setup {number}: the parallels of the vise zero are not the parallels of the placement."));
            continue;
        };
        let want = g52_shift_call(&obj(vec![("x", stop.clone()), ("y", get(contact, "fixed_jaw_face").clone()), ("z", get(contact, "seat_face").clone())]), lift)?;
        let given = or(get(entry, "shift"), &e);
        let mut differs = false;
        for axis in ["x", "y", "z"] {
            if (py_float(or(get(&want, axis), &zero))? - py_float(or(get(given, axis), &zero))?).abs() > 1e-3 {
                differs = true;
                break;
            }
        }
        if differs {
            problems.push(format!("Setup {number}: the G52 shift is not the shift of the contact faces."));
        }
    }
    if !problems.is_empty() {
        return Ok(obj(vec![
            ("result", s("fail")),
            ("reason", s(&problems[0])),
            ("problems", vstrs(&problems)),
            ("setups", Value::Array(setups)),
        ]));
    }
    Ok(obj(vec![("result", s("pass")), ("setups", Value::Array(setups))]))
}

// py: backend/app/services/milling_datum_plan.py::station_check @ a8d0a8290021
/// ``datums``, ``station``: Null is None; ``placements``: None is no placements.
pub fn station_check(datums: &Value, placements: Option<&[Value]>, station: &Value) -> ScResult<Value> {
    if !truthy(station) {
        return Ok(json!({"result": "pass", "mode": "no_station",
            "reason": "The mill has no vise station (Setup → the mill → Vise station): every setup takes the touch zero."}));
    }
    let entries: Vec<Value> =
        if truthy(datums) && py_eq(get(datums, "status"), &s("ready")) { as_list(get(datums, "setups")).to_vec() } else { vec![] };
    let vise: Vec<Value> = entries.iter().filter(|entry| py_eq(get(entry, "zero"), &s("vise"))).map(|entry| get(entry, "setup").clone()).collect();
    let e = empty();
    let mut rows = vec![];
    for entry in &entries {
        let placement = _placement_of(entry, placements).unwrap_or(&e);
        let placement = if truthy(placement) { placement } else { &e };
        let reason = or(get(entry, "vise_zero_reason"), get(placement, "station_reason"));
        let mut pairs = vec![
            ("setup", get(entry, "setup").clone()),
            ("zero", or(get(entry, "zero"), &s("touch")).clone()),
            ("at_station", json!(truthy(get(placement, "vise_station")))),
        ];
        if truthy(reason) {
            pairs.push(("reason", reason.clone()));
        }
        rows.push(obj(pairs));
    }
    let offset = py_str(or(get(station, "work_offset"), &s("G54")));
    let words = if !vise.is_empty() {
        format!(
            "Setup {} use the vise zero ({offset} and a G52 shift). The station uses it only with a current vise calibration whose {offset} read agrees; else the touch datums of the package.",
            vise.iter().map(py_str).collect::<Vec<_>>().join(", ")
        )
    } else {
        "No setup uses the vise zero: every setup takes the touch zero.".to_string()
    };
    let mut pairs = vec![
        ("result", s("pass")),
        ("mode", s(if !vise.is_empty() { "vise" } else { "touch" })),
        ("work_offset", or(get(station, "work_offset"), &s("G54")).clone()),
        ("setups", Value::Array(rows)),
        ("reason", s(&words)),
    ];
    if truthy(get(station, "assumed")) {
        pairs.push(("assumed", Value::Array(as_list(&station["assumed"]).to_vec())));
    }
    Ok(obj(pairs))
}
