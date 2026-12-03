//! 1:1 Rust port of `backend/app/services/milling_holding_solids.py` (413 lines, 13 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;
use std::sync::LazyLock;

/// Python helpers of worker w4 (used by milling_holding_solids, milling_holding_force, milling_placement,
/// milling_datum_plan, milling_magazine_plan and milling_clamp_order). No Python counterpart.
pub mod w4 {
    use crate::shared::prelude::*;

    /// `d[k]`: KeyError when `d` has no key `k`.
    pub fn idx<'a>(d: &'a Value, k: &str) -> ScResult<&'a Value> {
        match d {
            Value::Object(m) => m.get(k).ok_or_else(|| ScError::key_error(format!("'{k}'"))),
            Value::Array(_) => Err(ScError::type_error("list indices must be integers or slices, not str")),
            _ => Err(ScError::type_error(format!("'NoneType' object is not subscriptable"))),
        }
    }

    /// `l[i]` of a list value.
    pub fn at(d: &Value, i: isize) -> ScResult<&Value> {
        match d {
            Value::Array(a) => Ok(sc_py::py_get(a, i)?),
            _ => Err(ScError::type_error("object is not subscriptable")),
        }
    }

    /// `float(d[k])`.
    pub fn ff(d: &Value, k: &str) -> ScResult<f64> {
        py_float(idx(d, k)?)
    }

    /// `float(v or default)`.
    pub fn fo(v: &Value, default: f64) -> ScResult<f64> {
        if truthy(v) {
            py_float(v)
        } else {
            Ok(default)
        }
    }

    /// `float(d.get(k) or default)`.
    pub fn fg(d: &Value, k: &str, default: f64) -> ScResult<f64> {
        fo(get(d, k), default)
    }

    /// `int(v or 0)`.
    pub fn io(v: &Value) -> ScResult<i64> {
        if truthy(v) {
            py_int_of(v)
        } else {
            Ok(0)
        }
    }

    /// `f"{x:g}"`.
    pub fn gf(x: f64) -> String {
        sc_py::py_format("g", x).unwrap_or_default()
    }

    /// `format(x, spec)` of a float.
    pub fn ff_spec(spec: &str, x: f64) -> String {
        sc_py::py_format(spec, x).unwrap_or_default()
    }

    /// `f"{v:g}"` of a value (int or float; a str raises as in Python).
    pub fn gv(v: &Value) -> ScResult<String> {
        fmt_v("g", v)
    }

    /// `format(v, spec)` of a value.
    pub fn fmt_v(spec: &str, v: &Value) -> ScResult<String> {
        match v {
            Value::Number(n) => {
                if let Some(i) = n.as_i64() {
                    sc_py::py_format(spec, i)
                } else {
                    sc_py::py_format(spec, n.as_f64().unwrap_or(0.0))
                }
            }
            Value::Bool(b) => sc_py::py_format(spec, i64::from(*b)),
            Value::String(s) => sc_py::py_format(spec, s.as_str()),
            other => Err(ScError::type_error(format!(
                "unsupported format string passed to {}.__format__",
                match other {
                    Value::Null => "NoneType",
                    Value::Array(_) => "list",
                    _ => "dict",
                }
            ))),
        }
    }

    /// A float value.
    pub fn vf(x: f64) -> Value {
        num_f(x)
    }

    /// A list of floats.
    pub fn vfl(xs: &[f64]) -> Value {
        Value::Array(xs.iter().map(|x| num_f(*x)).collect())
    }

    /// A dict from (key, value) pairs, in order (a later key updates the value in its first place).
    pub fn obj(pairs: Vec<(&str, Value)>) -> Value {
        let mut m = JsonMap::new();
        for (k, v) in pairs {
            m.insert(k.to_string(), v);
        }
        Value::Object(m)
    }

    /// `{**a, **b, ...}` (a non-dict item adds nothing).
    pub fn merge(items: &[&Value]) -> Value {
        let mut m = JsonMap::new();
        for item in items {
            if let Value::Object(o) = item {
                for (k, v) in o {
                    m.insert(k.clone(), v.clone());
                }
            }
        }
        Value::Object(m)
    }

    /// `d[k] = v` on a dict value.
    pub fn set(d: &mut Value, k: &str, v: Value) {
        if let Value::Object(m) = d {
            m.insert(k.to_string(), v);
        }
    }

    /// `d.pop(k, None)` keeping the order of the other keys.
    pub fn pop(d: &mut Value, k: &str) -> Value {
        if let Value::Object(m) = d {
            m.shift_remove(k).unwrap_or(Value::Null)
        } else {
            Value::Null
        }
    }

    /// `list(dict.fromkeys(items))`.
    pub fn fromkeys<T: Clone + PartialEq>(items: impl IntoIterator<Item = T>) -> Vec<T> {
        let mut out: Vec<T> = Vec::new();
        for item in items {
            if !out.contains(&item) {
                out.push(item);
            }
        }
        out
    }

    /// `list(dict.fromkeys(items))` of values (Python equality and hash: equal values once).
    pub fn fromkeys_v(items: impl IntoIterator<Item = Value>) -> Vec<Value> {
        let mut out: Vec<Value> = Vec::new();
        for item in items {
            if !out.iter().any(|o| py_eq(o, &item)) {
                out.push(item);
            }
        }
        out
    }

    /// A list of strings as a value.
    pub fn vstrs(items: &[String]) -> Value {
        Value::Array(items.iter().map(|s| Value::String(s.clone())).collect())
    }

    /// The str items of `v or []` (as `str(item)`).
    pub fn strs(v: &Value) -> Vec<String> {
        as_list(v).iter().map(py_str).collect()
    }

    /// `[float(x) for x in v]`.
    pub fn floats(v: &Value) -> ScResult<Vec<f64>> {
        as_list(v).iter().map(py_float).collect()
    }

    /// `x in (list of values)` with Python equality.
    pub fn contains(items: &[Value], x: &Value) -> bool {
        items.iter().any(|i| py_eq(i, x))
    }

    /// `str(v).lower()`.
    pub fn lower(v: &Value) -> String {
        py_str(v).to_lowercase()
    }

    /// `machine_reach.machine_value(values, *path)`.
    pub fn machine_value(values: &Value, path: &[&str]) -> Option<f64> {
        crate::machine_reach::machine_value(values, path)
    }

    /// `machine_reach._number(value)`.
    pub fn mr_number(value: &Value) -> Option<f64> {
        crate::machine_reach::_number(value)
    }

    /// A Python value as a hashable key text (for dict keys of mixed values: rank, assembly id).
    pub fn key_of(v: &Value) -> String {
        match v {
            Value::Bool(b) => i64::from(*b).to_string(),
            Value::Number(n) => {
                if let Some(i) = n.as_i64() {
                    i.to_string()
                } else {
                    let f = n.as_f64().unwrap_or(0.0);
                    if f.fract() == 0.0 && f.abs() < 9.0e15 {
                        (f as i64).to_string()
                    } else {
                        py_repr(v)
                    }
                }
            }
            Value::String(s) => format!("s:{s}"),
            other => py_repr(other),
        }
    }
}

use w4::*;

pub const EPS: f64 = 1e-6;
/// A tool that only touches a solid (within this distance) is clear of it (mm).
pub const TOUCH_MM: f64 = 0.01;
/// Typical sizes of an M16 step clamp kit for an 18 mm T-slot (mm), until the Admin records them in Inventory.
pub static HARDWARE_DEFAULTS: LazyLock<Value> = LazyLock::new(|| {
    json!({"strap_thickness_mm": 20.0, "nut_height_mm": 22.0, "washer_diameter_mm": 32.0,
           "stud_diameter_mm": 16.0, "stud_projection_mm": 15.0, "jaw_thickness_mm": 25.0})
});
pub const HARDWARE_KEYS: [&str; 6] =
    ["strap_thickness_mm", "nut_height_mm", "washer_diameter_mm", "stud_diameter_mm", "stud_projection_mm", "jaw_thickness_mm"];
pub const HARDWARE_WASHER_MM: f64 = 32.0;
/// Typical BT40 tool assembly sizes (mm): an ER32 collet nut is approximately 50 mm across.
pub static TOOL_DEFAULTS: LazyLock<Value> =
    LazyLock::new(|| json!({"holder_diameter_mm": 50.0, "holder_length_mm": 60.0}));
pub const TOOL_HOLDER_DIAMETER_MM: f64 = 50.0;
pub const TOOL_HOLDER_LENGTH_MM: f64 = 60.0;
/// The free height over the highest hardware top for the rapids (mm, Setup -> Processes -> CNC milling).
pub const RETRACT_CLEARANCE_MM: f64 = 10.0;
/// A ramp or a plunge is checked in pieces of at most this Z change (mm).
pub const Z_PIECE_MM: f64 = 1.0;

// py: backend/app/services/milling_holding_solids.py::_number @ 6f4dacb569b8
pub fn _number(value: &Value) -> Option<f64> {
    let value = if is_dict(value) { get(value, "value") } else { value };
    if matches!(value, Value::Bool(_)) {
        return None;
    }
    let number = py_float(value).ok()?;
    if number.is_finite() && number > 0.0 {
        Some(number)
    } else {
        None
    }
}

fn thread_re() -> &'static regex::Regex {
    static RE: LazyLock<regex::Regex> = LazyLock::new(|| regex::Regex::new(r"(?i)M\s*(\d+(?:\.\d+)?)").unwrap());
    &RE
}

// py: backend/app/services/milling_holding_solids.py::hardware_values @ 62360b9f1738
/// (the hardware values, the assumed names).
pub fn hardware_values(specs: &[Value]) -> ScResult<(Value, Vec<String>)> {
    let mut values: IndexMap<String, f64> = IndexMap::new();
    for spec in specs {
        for key in HARDWARE_KEYS {
            if let Some(number) = _number(get(spec, key)) {
                let old = values.get(key).copied().unwrap_or(0.0);
                values.insert(key.to_string(), if number > old { number } else { old });
            }
        }
        let text = py_str(or(get(spec, "stud_thread"), &Value::String(String::new())));
        if let Some(found) = thread_re().captures(&text) {
            if !values.contains_key("stud_diameter_mm") {
                values.insert("stud_diameter_mm".into(), py_float(&Value::String(found[1].to_string()))?);
            }
        }
    }
    let assumed = HARDWARE_KEYS.iter().any(|key| !values.contains_key(*key) && *key != "jaw_thickness_mm");
    let mut out = HARDWARE_DEFAULTS.clone();
    for (k, v) in &values {
        set(&mut out, k, num_f(*v));
    }
    Ok((out, if assumed { vec!["clamp hardware sizes".into()] } else { vec![] }))
}

// py: backend/app/services/milling_holding_solids.py::heel @ fed02ce5da73
pub fn heel(pad: (f64, f64), stud: (f64, f64)) -> (f64, f64) {
    (2.0 * stud.0 - pad.0, 2.0 * stud.1 - pad.1)
}

// py: backend/app/services/milling_holding_solids.py::clamp_footprint @ 3e1d88c47c4d
/// ``washer``: None is the default washer diameter.
pub fn clamp_footprint(pad: (f64, f64), stud: (f64, f64), width: f64, washer: Option<f64>) -> Vec<[f64; 4]> {
    let washer = washer.unwrap_or(HARDWARE_WASHER_MM);
    let back = heel(pad, stud);
    let half = width / 2.0;
    let strap = [
        py_min2(pad.0, back.0) - half,
        py_max2(pad.0, back.0) + half,
        py_min2(pad.1, back.1) - half,
        py_max2(pad.1, back.1) + half,
    ];
    let w = washer / 2.0;
    vec![strap, [stud.0 - w, stud.0 + w, stud.1 - w, stud.1 + w]]
}

/// Python `max(a, b)` of two floats (the first on a tie).
pub fn py_max2(a: f64, b: f64) -> f64 {
    if b > a {
        b
    } else {
        a
    }
}

/// Python `min(a, b)` of two floats (the first on a tie).
pub fn py_min2(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

fn boxv(values: &[f64]) -> Value {
    vfl(values)
}

// py: backend/app/services/milling_holding_solids.py::holding_solids @ 4ed95484e9ae
pub fn holding_solids(placement: &Value, height: f64, hardware: &Value) -> ScResult<Vec<Value>> {
    if !py_eq(get(placement, "status"), &json!("placed")) {
        return Ok(vec![]);
    }
    let center = idx(placement, "center_mm")?;
    let (cx, cy) = (py_float(at(center, 0)?)?, py_float(at(center, 1)?)?);
    let empty = json!({});
    let view = or(get(placement, "view"), &empty);
    let mut solids: Vec<Value> = vec![];
    let holding = get(placement, "holding");
    if py_eq(holding, &json!("clamps")) {
        let width = fg(view, "strap_width_mm", 0.0)?;
        if width == 0.0 {
            return Ok(vec![]);
        }
        let (t, nut) = (ff(hardware, "strap_thickness_mm")?, ff(hardware, "nut_height_mm")?);
        let (w, s) = (ff(hardware, "washer_diameter_mm")? / 2.0, ff(hardware, "stud_diameter_mm")? / 2.0);
        let stud_top = t + nut + ff(hardware, "stud_projection_mm")?;
        for (i, clamping) in as_list(get(placement, "clampings")).iter().enumerate() {
            let index = (i + 1) as i64;
            for clamp in as_list(clamping) {
                let pad_mm = idx(clamp, "pad_mm")?;
                let stud_mm = idx(clamp, "stud_mm")?;
                let pad = (py_float(at(pad_mm, 0)?)? - cx, py_float(at(pad_mm, 1)?)? - cy);
                let stud = (py_float(at(stud_mm, 0)?)? - cx, py_float(at(stud_mm, 1)?)? - cy);
                let back = heel(pad, stud);
                let strap_v = or(get(clamp, "strap"), &empty);
                let strap_width = fo(get(strap_v, "width_mm"), width)?;
                let strap = clamp_footprint(pad, stud, strap_width, Some(ff(hardware, "washer_diameter_mm")?))[0];
                let length = get(strap_v, "length_mm");
                let length_text = if truthy(length) { format!(" {} mm", gf(py_float(length)?)) } else { String::new() };
                let name = format!(
                    "{} strap{}, T-slot {}",
                    py_str(get(clamp, "edge")),
                    length_text,
                    py_str(get(clamp, "slot"))
                );
                solids.push(obj(vec![
                    ("kind", json!("strap")),
                    ("clamping", json!(index)),
                    ("label", json!(name)),
                    ("box", boxv(&[strap[0], strap[1], strap[2], strap[3], 0.0, t])),
                ]));
                solids.push(obj(vec![
                    ("kind", json!("nut")),
                    ("clamping", json!(index)),
                    ("label", json!(name)),
                    ("box", boxv(&[stud.0 - w, stud.0 + w, stud.1 - w, stud.1 + w, t, t + nut])),
                ]));
                solids.push(obj(vec![
                    ("kind", json!("stud")),
                    ("clamping", json!(index)),
                    ("label", json!(name)),
                    ("box", boxv(&[stud.0 - s, stud.0 + s, stud.1 - s, stud.1 + s, -height, stud_top])),
                ]));
                solids.push(obj(vec![
                    ("kind", json!("block")),
                    ("clamping", json!(index)),
                    ("label", json!(name)),
                    (
                        "box",
                        boxv(&[
                            back.0 - strap_width / 2.0,
                            back.0 + strap_width / 2.0,
                            back.1 - strap_width / 2.0,
                            back.1 + strap_width / 2.0,
                            -height,
                            0.0,
                        ]),
                    ),
                ]));
            }
        }
    } else if py_eq(holding, &json!("edge_clamps")) {
        let top = -height + fg(view, "edge_height_mm", 0.0)?;
        for body in as_list(get(view, "edge_clamps")) {
            let b = floats(idx(body, "box_mm")?)?;
            if b.len() != 4 {
                return Err(ScError::value_error("not enough values to unpack"));
            }
            let is_clamp = py_eq(idx(body, "kind")?, &json!("clamp"));
            let label = format!(
                "{}, {} face, T-slot {}",
                if is_clamp { "edge clamp" } else { "fixed stop" },
                py_str(idx(body, "edge")?),
                py_str(idx(body, "slot")?)
            );
            solids.push(obj(vec![
                ("kind", json!(if is_clamp { "edge_clamp" } else { "stop" })),
                ("clamping", json!(1)),
                ("label", json!(label)),
                ("box", boxv(&[b[0] - cx, b[1] - cx, b[2] - cy, b[3] - cy, -height, top])),
            ]));
        }
    } else if py_eq(holding, &json!("sub_plate")) {
        let plate = or(get(view, "sub_plate"), &empty);
        if truthy(get(plate, "box_mm")) {
            let b = floats(idx(plate, "box_mm")?)?;
            if b.len() != 4 {
                return Err(ScError::value_error("not enough values to unpack"));
            }
            let (spoil, thickness) = (fg(plate, "spoil_mm", 0.0)?, fg(plate, "thickness_mm", 0.0)?);
            solids.push(obj(vec![
                ("kind", json!("sub_plate")),
                ("clamping", json!(1)),
                ("label", json!("sub-plate")),
                ("box", boxv(&[b[0] - cx, b[1] - cx, b[2] - cy, b[3] - cy, -height - thickness, -height - spoil])),
            ]));
        }
    } else if py_eq(holding, &json!("angle_plate")) {
        for plate in as_list(get(view, "angle_plates")) {
            let b = floats(idx(plate, "box_mm")?)?;
            if b.len() != 4 {
                return Err(ScError::value_error("not enough values to unpack"));
            }
            solids.push(obj(vec![
                ("kind", json!("angle_plate")),
                ("clamping", json!(1)),
                ("label", json!(format!("angle plate, T-slot {}", py_str(get(plate, "slot"))))),
                ("box", boxv(&[b[0] - cx, b[1] - cx, b[2] - cy, b[3] - cy, -height, -height + fg(plate, "height_mm", 0.0)?])),
            ]));
        }
        for clamp in as_list(get(view, "angle_clamps")) {
            let b = floats(idx(clamp, "box_mm")?)?;
            let z = floats(idx(clamp, "z_mm")?)?;
            if b.len() != 4 || z.len() != 2 {
                return Err(ScError::value_error("not enough values to unpack"));
            }
            solids.push(obj(vec![
                ("kind", json!("angle_clamp")),
                ("clamping", json!(1)),
                ("label", json!("angle plate clamp")),
                ("box", boxv(&[b[0] - cx, b[1] - cx, b[2] - cy, b[3] - cy, -height + z[0], -height + z[1]])),
            ]));
        }
    } else if py_eq(holding, &json!("soft_jaws")) {
        let jaws = or(or(get(view, "soft_jaws"), get(placement, "soft_jaws")), &empty);
        let plan = or(get(jaws, "pocket"), &empty);
        let outline = as_list(get(plan, "outline_mm"));
        let frame = get(plan, "jaw_box_mm");
        if py_eq(get(plan, "status"), &json!("planned")) && !outline.is_empty() && truthy(frame) {
            let offset_default = json!([0.0, 0.0]);
            let off = floats(or(get(plan, "offset_mm"), &offset_default))?;
            if off.len() != 2 {
                return Err(ScError::value_error("not enough values to unpack"));
            }
            let (ox, oy) = (off[0], off[1]);
            let mut xs = vec![];
            let mut ys = vec![];
            for p in outline {
                xs.push(py_float(at(p, 0)?)?);
                ys.push(py_float(at(p, 1)?)?);
            }
            let minf = |v: &[f64]| v.iter().copied().fold(f64::INFINITY, py_min2);
            let maxf = |v: &[f64]| v.iter().copied().fold(f64::NEG_INFINITY, py_max2);
            let (px0, px1) = (ox + minf(&xs), ox + maxf(&xs));
            let (py0, py1) = (oy + minf(&ys), oy + maxf(&ys));
            let (jx0, jx1) = (ox + ff(frame, "x_min")?, ox + ff(frame, "x_max")?);
            let (jy0, jy1) = (oy + ff(frame, "y_min")?, oy + ff(frame, "y_max")?);
            let depth = or(get(jaws, "pocket_depth_mm"), get(plan, "depth_mm"));
            let top = -height + fo(depth, 0.0)?;
            let bottom = top - (ff(frame, "z_max")? - ff(frame, "z_min")?);
            for b in [[jx0, jx1, jy0, py0], [jx0, jx1, py1, jy1], [jx0, px0, py0, py1], [px1, jx1, py0, py1]] {
                if b[1] - b[0] > EPS && b[3] - b[2] > EPS {
                    solids.push(obj(vec![
                        ("kind", json!("jaw")),
                        ("clamping", json!(1)),
                        ("label", json!("soft jaw")),
                        ("box", boxv(&[b[0], b[1], b[2], b[3], bottom, top])),
                    ]));
                }
            }
        }
    } else if py_eq(holding, &json!("vise")) {
        let vise = or(get(view, "vise"), &empty);
        let wbox = get(view, "workpiece_mm");
        if !truthy(wbox) {
            return Ok(vec![]);
        }
        let (x0, x1) = (py_float(at(wbox, 0)?)? - cx, py_float(at(wbox, 1)?)? - cx);
        let (mut y0, mut y1) = (py_float(at(wbox, 2)?)? - cy, py_float(at(wbox, 3)?)? - cy);
        let grip = get(view, "grip_box_mm");
        if let Value::Array(g) = grip {
            if g.len() == 4 {
                y0 = py_float(&g[2])? - cy;
                y1 = py_float(&g[3])? - cy;
            }
        }
        let jaw = fo(get(vise, "jaw_width_mm"), x1 - x0)?;
        let jaw_height = fo(get(vise, "jaw_height_mm"), py_min2(height, 40.0))?;
        let parallels = fg(placement, "parallels_mm", 0.0)?;
        let bed = -height - parallels;
        let thick = ff(hardware, "jaw_thickness_mm")?;
        let mid = if truthy(get(placement, "vise_center_mm")) {
            py_float(at(idx(placement, "vise_center_mm")?, 0)?)? - cx
        } else {
            (x0 + x1) / 2.0
        };
        for (y_low, y_high) in [(y0 - thick, y0), (y1, y1 + thick)] {
            solids.push(obj(vec![
                ("kind", json!("jaw")),
                ("clamping", json!(1)),
                ("label", json!("vise jaw")),
                ("box", boxv(&[mid - jaw / 2.0, mid + jaw / 2.0, y_low, y_high, bed, bed + jaw_height])),
            ]));
        }
    }
    Ok(solids)
}

// py: backend/app/services/milling_holding_solids.py::hardware_top @ 31eaa48011cb
pub fn hardware_top(solids: &[Value]) -> ScResult<Option<f64>> {
    let mut tops = vec![];
    for solid in solids {
        tops.push(py_float(at(idx(solid, "box")?, 5)?)?);
    }
    Ok(if tops.is_empty() { None } else { Some(tops.iter().copied().fold(tops[0], py_max2)) })
}

/// One part of the tool stack: (z0, z1, radius).
pub type ToolPart = (f64, f64, f64);

// py: backend/app/services/milling_holding_solids.py::tool_stack @ 7f3e73ec2b77
pub fn tool_stack(tool: &Value, record: &Value) -> ScResult<(Vec<ToolPart>, Vec<String>)> {
    let mut assumed: Vec<String> = vec![];
    let diameter = _number(get(tool, "diameter_mm")).or_else(|| _number(get(record, "diameter_mm"))).unwrap_or(0.0);
    let flute0 = _number(get(record, "flute_length_mm")).or_else(|| _number(get(tool, "flute_length_mm")));
    let mut stickout = _number(get(record, "stickout_mm")).unwrap_or(0.0);
    if stickout == 0.0 {
        stickout = py_max2(py_max2(flute0.unwrap_or(0.0) + 10.0, 3.0 * diameter), 20.0);
        assumed.push("tool projection".into());
    }
    let mut flute = py_min2(flute0.unwrap_or(stickout), stickout);
    let holder = match _number(get(record, "holder_diameter_mm")) {
        Some(h) => h,
        None => {
            let h = assumed_holder_diameter_call(diameter)?;
            assumed.push("tool holder diameter".into());
            h
        }
    };
    let length = _number(get(record, "measured_length_mm"));
    let holder_length = match length {
        Some(l) if l > stickout => l - stickout,
        _ => match _number(get(record, "holder_length_mm")) {
            Some(h) => h,
            None => {
                assumed.push("tool holder length".into());
                TOOL_HOLDER_LENGTH_MM
            }
        },
    };
    let shank = _number(get(record, "shank_diameter_mm")).unwrap_or(diameter);
    let mut parts = vec![(0.0, flute, diameter / 2.0)];
    let (neck, neck_length) = (_number(get(record, "neck_diameter_mm")), _number(get(record, "neck_length_mm")));
    if let (Some(neck), Some(neck_length)) = (neck, neck_length) {
        if neck < diameter && flute + EPS < neck_length {
            let neck_end = py_min2(neck_length, stickout);
            parts.push((flute, neck_end, neck / 2.0));
            flute = neck_end;
        }
    }
    if stickout > flute + EPS {
        parts.push((flute, stickout, shank / 2.0));
    }
    parts.push((stickout, stickout + holder_length, holder / 2.0));
    Ok((parts, assumed))
}

fn assumed_holder_diameter_call(diameter: f64) -> ScResult<f64> {
    Ok(crate::milling_hole_methods::assumed_holder_diameter(diameter))
}

// py: backend/app/services/milling_holding_solids.py::_segment_rect_distance @ 06492304dba5
pub fn _segment_rect_distance(a: &[f64], b: &[f64], bx: &[f64]) -> f64 {
    let (mut t0, mut t1) = (0.0f64, 1.0f64);
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let mut meets = true;
    for (p, q) in [(-dx, a[0] - bx[0]), (dx, bx[1] - a[0]), (-dy, a[1] - bx[2]), (dy, bx[3] - a[1])] {
        if p.abs() < EPS {
            if q < 0.0 {
                meets = false;
                break;
            }
            continue;
        }
        let t = q / p;
        if p < 0.0 {
            t0 = py_max2(t0, t);
        } else {
            t1 = py_min2(t1, t);
        }
        if t0 > t1 {
            meets = false;
            break;
        }
    }
    if meets {
        return 0.0;
    }
    let point_rect = |x: f64, y: f64| -> f64 {
        let ex = py_max2(py_max2(bx[0] - x, 0.0), x - bx[1]);
        let ey = py_max2(py_max2(bx[2] - y, 0.0), y - bx[3]);
        py_hypot(ex, ey)
    };
    let point_segment = |x: f64, y: f64| -> f64 {
        let length = dx * dx + dy * dy;
        let t = if length < EPS {
            0.0
        } else {
            py_max2(0.0, py_min2(1.0, ((x - a[0]) * dx + (y - a[1]) * dy) / length))
        };
        py_hypot(a[0] + t * dx - x, a[1] + t * dy - y)
    };
    let mut values = vec![point_rect(a[0], a[1]), point_rect(b[0], b[1])];
    for x in [bx[0], bx[1]] {
        for y in [bx[2], bx[3]] {
            values.push(point_segment(x, y));
        }
    }
    values.iter().copied().fold(values[0], py_min2)
}

fn solid_box(solid: &Value) -> ScResult<Vec<f64>> {
    floats(idx(solid, "box")?)
}

// py: backend/app/services/milling_holding_solids.py::move_hits @ 5fd770633569
/// The first solid (its index in ``solids``) and the tool part index that the tool meets, else None.
pub fn move_hits(a: &[f64], b: &[f64], parts: &[ToolPart], solids: &[Value]) -> ScResult<Option<(usize, usize)>> {
    let pieces = if (b[2] - a[2]).abs() > Z_PIECE_MM {
        std::cmp::max(1, py_ceil((b[2] - a[2]).abs() / Z_PIECE_MM)?)
    } else {
        1
    };
    let reach = parts.iter().map(|p| p.2).fold(parts[0].2, py_max2);
    let xs = (py_min2(a[0], b[0]) - reach, py_max2(a[0], b[0]) + reach);
    let ys = (py_min2(a[1], b[1]) - reach, py_max2(a[1], b[1]) + reach);
    let mut near: Vec<(usize, Vec<f64>)> = vec![];
    for (i, solid) in solids.iter().enumerate() {
        let bx = solid_box(solid)?;
        if bx[0] < xs.1 && bx[1] > xs.0 && bx[2] < ys.1 && bx[3] > ys.0 {
            near.push((i, bx));
        }
    }
    if near.is_empty() {
        return Ok(None);
    }
    for index in 0..pieces {
        let p: Vec<f64> = (0..3).map(|i| a[i] + (b[i] - a[i]) * index as f64 / pieces as f64).collect();
        let q: Vec<f64> = (0..3).map(|i| a[i] + (b[i] - a[i]) * (index + 1) as f64 / pieces as f64).collect();
        let (low, high) = (py_min2(p[2], q[2]), py_max2(p[2], q[2]));
        for (si, bx) in &near {
            for (number, (z0, z1, radius)) in parts.iter().enumerate() {
                if high + z0 >= bx[5] - TOUCH_MM || low + z1 <= bx[4] + TOUCH_MM {
                    continue;
                }
                if _segment_rect_distance(&p, &q, bx) < radius - TOUCH_MM {
                    return Ok(Some((*si, number)));
                }
            }
        }
    }
    Ok(None)
}

pub const PART_NAMES: [&str; 3] = ["cutter", "shank", "holder"];

/// A setup frame (rows: the setup axes in the part frame).
pub type Frame = [[i64; 3]; 3];

/// `milling_nc_post.FRAMES.get(axis)`.
pub fn nc_frames(axis: [i64; 3]) -> Option<Frame> {
    crate::milling_nc_post::FRAMES.iter().find(|(key, _)| *key == axis).map(|(_, frame)| *frame)
}

/// `milling_nc_post.rotate(frame, point)`.
pub fn nc_rotate(frame: &Frame, point: [f64; 3]) -> [f64; 3] {
    crate::milling_nc_post::rotate(frame, point)
}

/// `milling_nc_post.setup_origin(frame, box)`.
pub fn nc_setup_origin(frame: &Frame, bx: &Value) -> ScResult<[f64; 3]> {
    crate::milling_nc_post::setup_origin(frame, bx)
}

/// `milling_nc_post.setup_box(frame, box)`.
pub fn nc_setup_box(frame: &Frame, bx: &Value) -> ScResult<Value> {
    let found = crate::milling_nc_post::setup_box(frame, bx)?;
    let mut out = JsonMap::new();
    for (key, value) in found {
        out.insert(key, vf(value));
    }
    Ok(Value::Object(out))
}

/// `milling_nc_post.turned_frame(frame, rotation)`.
pub fn nc_turned_frame(frame: &Frame, rotation: i64) -> ScResult<Frame> {
    crate::milling_nc_post::turned_frame(*frame, &json!(rotation))
}

/// A Python axis tuple of a value: `tuple(setup["axis"])` for the FRAMES lookup.
pub fn axis_of(v: &Value) -> ScResult<[i64; 3]> {
    // A dict gives no items: Python's FRAMES[tuple(keys)] raises the KeyError below, which a caller can catch.
    let items = items_if_list(v);
    if items.len() != 3 || !items.iter().all(|i| is_int(i) || matches!(i, Value::Number(n) if n.as_f64().map(|f| f.fract() == 0.0).unwrap_or(false))) {
        return Err(ScError::key_error(py_repr(v)));
    }
    Ok([py_int_of(&items[0])?, py_int_of(&items[1])?, py_int_of(&items[2])?])
}

/// The frames of `_local_frame`: ``local`` and ``part``.
pub struct LocalFrame {
    pub frame: Frame,
    pub origin: [f64; 3],
    pub inverse: Frame,
}

impl LocalFrame {
    pub fn local(&self, point: &Value) -> ScResult<[f64; 3]> {
        let p = [py_float(at(point, 0)?)?, py_float(at(point, 1)?)?, py_float(at(point, 2)?)?];
        let turned = nc_rotate(&self.frame, p);
        Ok([turned[0] - self.origin[0], turned[1] - self.origin[1], turned[2] - self.origin[2]])
    }

    pub fn part(&self, point: [f64; 3]) -> [f64; 3] {
        let r = nc_rotate(&self.inverse, [point[0] + self.origin[0], point[1] + self.origin[1], point[2] + self.origin[2]]);
        [py_round(r[0], 6), py_round(r[1], 6), py_round(r[2], 6)]
    }
}

pub fn inverse_of(frame: &Frame) -> Frame {
    let mut inv = [[0i64; 3]; 3];
    for row in 0..3 {
        for col in 0..3 {
            inv[row][col] = frame[col][row];
        }
    }
    inv
}

// py: backend/app/services/milling_holding_solids.py::_local_frame @ 9e0438a02697
pub fn _local_frame(setup: &Value, frame_box: &Value, rotation: i64) -> ScResult<LocalFrame> {
    let axis = axis_of(idx(setup, "axis")?)?;
    let base = nc_frames(axis).ok_or_else(|| ScError::key_error(py_repr(get(setup, "axis"))))?;
    let frame = nc_turned_frame(&base, rotation)?;
    let origin = nc_setup_origin(&frame, frame_box)?;
    let inverse = inverse_of(&frame);
    Ok(LocalFrame { frame, origin, inverse })
}

// py: backend/app/services/milling_holding_solids.py::_stacks @ f1c6c36e8df0
pub fn _stacks(setup: &Value, records: &Value, assumed: &mut Vec<String>) -> ScResult<IndexMap<usize, Vec<ToolPart>>> {
    let mut stacks = IndexMap::new();
    let empty = json!({});
    for (index, path) in as_list(get(setup, "toolpaths")).iter().enumerate() {
        if truthy(get(path, "clamp_change")) {
            continue;
        }
        let tool = or(get(path, "tool"), &empty);
        let key = py_str(or(get(tool, "catalog_id"), &Value::String(String::new())));
        let (parts, missing) = tool_stack(tool, get(records, &key))?;
        stacks.insert(index, parts);
        for item in missing {
            if !assumed.contains(&item) {
                assumed.push(item);
            }
        }
    }
    Ok(stacks)
}

fn is_move_point(mv: &Value) -> bool {
    is_dict(mv) && !py_eq(get(mv, "type"), &json!("dwell")) && truthy(get(mv, "position"))
}

fn clamping_of(path: &Value) -> ScResult<i64> {
    io(or(get(path, "clamping"), &json!(1)))
}

fn own_solids(solids: &[Value], clamping: i64) -> Vec<Value> {
    solids.iter().filter(|s| py_eq(get(s, "clamping"), &json!(clamping))).cloned().collect()
}

// py: backend/app/services/milling_holding_solids.py::lift_rapids @ 4c9785bf4bfa
pub fn lift_rapids(setup: &Value, frame_box: &Value, rotation: i64, solids: &[Value], safe_z: f64, records: &Value) -> ScResult<Value> {
    if solids.is_empty() {
        return Ok(setup.clone());
    }
    let lf = _local_frame(setup, frame_box, rotation)?;
    let stacks = _stacks(setup, records, &mut vec![])?;
    let mut toolpaths = vec![];
    for (index, path) in as_list(get(setup, "toolpaths")).iter().enumerate() {
        if truthy(get(path, "clamp_change")) || !stacks.contains_key(&index) {
            toolpaths.push(path.clone());
            continue;
        }
        let own = own_solids(solids, clamping_of(path)?);
        let mut moves: Vec<Value> = vec![];
        let mut previous: Option<[f64; 3]> = None;
        for mv in items_if_list(get(path, "moves")) {
            if !is_dict(mv) || py_eq(get(mv, "type"), &json!("dwell")) {
                moves.push(mv.clone());
                continue;
            }
            let end = lf.local(idx(mv, "position")?)?;
            if let Some(prev) = previous {
                let kind = py_str(or(get(mv, "type"), &Value::String(String::new()))).to_lowercase();
                if (kind == "rapid" || kind == "retract")
                    && py_max2(prev[2], end[2]) < safe_z - EPS
                    && move_hits(&prev, &end, &stacks[&index], &own)?.is_some()
                {
                    moves.push(json!({"type": "rapid", "position": vfl(&lf.part([prev[0], prev[1], safe_z]))}));
                    moves.push(json!({"type": "rapid", "position": vfl(&lf.part([end[0], end[1], safe_z]))}));
                }
            }
            moves.push(mv.clone());
            previous = Some(end);
        }
        toolpaths.push(merge(&[path, &json!({"moves": moves})]));
    }
    Ok(merge(&[setup, &json!({"toolpaths": toolpaths})]))
}

// py: backend/app/services/milling_holding_solids.py::holding_clearance @ fcfa5be98518
pub fn holding_clearance(setup: &Value, frame_box: &Value, rotation: i64, solids: &[Value], records: &Value,
                         clearance_z: Option<f64>) -> ScResult<Value> {
    let lf = _local_frame(setup, frame_box, rotation)?;
    let mut assumed: Vec<String> = vec![];
    let stacks = _stacks(setup, records, &mut assumed)?;
    let paths = as_list(get(setup, "toolpaths"));
    let mut every_z: Vec<f64> = vec![];
    for path in paths {
        for mv in as_list(get(path, "moves")) {
            if is_move_point(mv) {
                every_z.push(lf.local(idx(mv, "position")?)?[2]);
            }
        }
    }
    if let Some(c) = clearance_z {
        every_z.push(c);
    }
    let plane = if every_z.is_empty() { 0.0 } else { every_z.iter().copied().fold(every_z[0], py_max2) };
    let mut hits: Vec<Value> = vec![];
    let empty = json!({});
    let mut check = |path: &Value, a: [f64; 3], b: [f64; 3], kind: Value, own: &[Value], stack: &[ToolPart],
                     hits: &mut Vec<Value>|
     -> ScResult<bool> {
        let found = move_hits(&a, &b, stack, own)?;
        if let Some((si, number)) = found {
            let solid = &own[si];
            hits.push(obj(vec![
                ("operation", get(path, "operation").clone()),
                ("tool", get(or(get(path, "tool"), &empty), "catalog_id").clone()),
                ("tool_part", json!(PART_NAMES[number.min(PART_NAMES.len() - 1)])),
                ("solid", idx(solid, "kind")?.clone()),
                ("label", idx(solid, "label")?.clone()),
                ("clamping", idx(solid, "clamping")?.clone()),
                ("move", kind),
                ("position", vfl(&[py_round(b[0], 3), py_round(b[1], 3), py_round(b[2], 3)])),
            ]));
        }
        Ok(found.is_some())
    };
    let mut last: Option<[f64; 3]> = None;
    let mut last_tool = Value::Null;
    for (index, path) in paths.iter().enumerate() {
        if truthy(get(path, "clamp_change")) {
            last = None;
            last_tool = Value::Null;
            continue;
        }
        if !stacks.contains_key(&index) {
            continue;
        }
        let own = own_solids(solids, clamping_of(path)?);
        let mut points: Vec<[f64; 3]> = vec![];
        let mut moves: Vec<&Value> = vec![];
        for mv in as_list(get(path, "moves")) {
            if is_move_point(mv) {
                points.push(lf.local(idx(mv, "position")?)?);
                moves.push(mv);
            }
        }
        if points.is_empty() {
            continue;
        }
        let tool = get(or(get(path, "tool"), &empty), "catalog_id").clone();
        let top = [points[0][0], points[0][1], plane];
        let mut way: Vec<([f64; 3], [f64; 3])> = vec![];
        if let Some(l) = last {
            if py_eq(&tool, &last_tool) {
                way.push((l, [l[0], l[1], plane]));
                way.push(([l[0], l[1], plane], top));
            }
        }
        way.push((top, points[0]));
        let mut any_hit = false;
        for (a, b) in way {
            if a != b && check(path, a, b, json!("traverse"), &own, &stacks[&index], &mut hits)? {
                any_hit = true;
                break;
            }
        }
        if !any_hit {
            for i in 0..points.len().saturating_sub(1) {
                let (previous, end, mv) = (points[i], points[i + 1], moves[i + 1]);
                if check(path, previous, end, get(mv, "type").clone(), &own, &stacks[&index], &mut hits)? {
                    break;
                }
            }
        }
        last = Some(*points.last().unwrap());
        last_tool = tool;
    }
    let mut result = obj(vec![("result", json!(if hits.is_empty() { "pass" } else { "fail" }))]);
    if !hits.is_empty() {
        let first = &hits[0];
        let pos = floats(&first["position"])?;
        let reason = format!(
            "The {} of {} meets the {} of the {} (clamping {}) at X {} Y {} Z {}.",
            py_str(&first["tool_part"]),
            py_str(or(&first["tool"], &json!("a tool"))),
            py_str(&first["solid"]),
            py_str(&first["label"]),
            py_str(&first["clamping"]),
            gf(pos[0]),
            gf(pos[1]),
            gf(pos[2])
        );
        set(&mut result, "reason", json!(reason));
        set(&mut result, "hits", Value::Array(hits.iter().take(20).cloned().collect()));
    }
    if !assumed.is_empty() {
        set(&mut result, "assumed", vstrs(&assumed));
    }
    Ok(result)
}
