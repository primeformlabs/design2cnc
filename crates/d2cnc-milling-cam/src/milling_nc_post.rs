//! 1:1 Rust port of `backend/app/services/milling_nc_post.py` (534 lines, 15 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! Port notes (worker w3): the toolpaths, mounts, boxes and results are `Value` dicts as in Python. `PostError` (a
//! ValueError subclass) is `ScError::custom("PostError", text)`. A setup of `group_setups` is the struct `NcSetup`.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_math_program::{dist3, fnum, pmax, pmin};
use crate::shared::prelude::*;

/// A 3 x 3 integer rotation (each row one setup axis).
pub type Frame3 = [[i64; 3]; 3];

// The controls that read the NC text (see the Python module notes).
pub const DIALECTS: &[&str] = &["fanuc", "mitsubishi_m80"];
// Part frame → setup frame. Each row is one setup axis; each matrix is a rotation (determinant +1).
pub const FRAMES: &[([i64; 3], Frame3)] = &[
    ([0, 0, 1], [[1, 0, 0], [0, 1, 0], [0, 0, 1]]),
    ([0, 0, -1], [[1, 0, 0], [0, -1, 0], [0, 0, -1]]),
    ([1, 0, 0], [[0, 0, -1], [0, 1, 0], [1, 0, 0]]),
    ([-1, 0, 0], [[0, 0, 1], [0, 1, 0], [-1, 0, 0]]),
    ([0, 1, 0], [[1, 0, 0], [0, 0, -1], [0, 1, 0]]),
    ([0, -1, 0], [[1, 0, 0], [0, 0, 1], [0, -1, 0]]),
];
pub const AXIS_NAMES: &[([i64; 3], &str)] = &[
    ([0, 0, 1], "+Z"),
    ([0, 0, -1], "-Z"),
    ([1, 0, 0], "+X"),
    ([-1, 0, 0], "-X"),
    ([0, 1, 0], "+Y"),
    ([0, -1, 0], "-Y"),
];
pub const WORK_OFFSETS: &[&str] = &["G54", "G55", "G56", "G57", "G58", "G59"];
pub const CUTTING: &[&str] = &["feed", "plunge", "arc"];
// The stock turned 90° on the table (milling_placement ``rotation_deg``): the setup frame turns about +Z with it.
pub const TURN_90: Frame3 = [[0, -1, 0], [1, 0, 0], [0, 0, 1]];
// The turns of a stock on the table: 0, 90, 180 and 270 degrees about the tool axis.
pub const QUARTER_TURNS: &[i64] = &[0, 90, 180, 270];

/// `PostError(text)`: a toolpath that D2O cannot write as NC. The text is the release condition.
pub fn post_error(text: impl Into<String>) -> ScError {
    ScError::custom("PostError", text)
}

/// `FRAMES[axis]`.
pub fn frame_of(axis: [i64; 3]) -> ScResult<Frame3> {
    FRAMES
        .iter()
        .find(|(a, _)| *a == axis)
        .map(|(_, f)| *f)
        .ok_or_else(|| ScError::key_error(format!("({}, {}, {})", axis[0], axis[1], axis[2])))
}

/// `AXIS_NAMES[axis]`.
pub fn axis_name(axis: [i64; 3]) -> ScResult<&'static str> {
    AXIS_NAMES
        .iter()
        .find(|(a, _)| *a == axis)
        .map(|(_, n)| *n)
        .ok_or_else(|| ScError::key_error(format!("({}, {}, {})", axis[0], axis[1], axis[2])))
}

fn key<'a>(d: &'a Value, k: &str) -> ScResult<&'a Value> {
    match d {
        Value::Object(m) => m.get(k).ok_or_else(|| ScError::key_error(format!("'{k}'"))),
        _ => Err(ScError::type_error("object is not subscriptable")),
    }
}

fn index_of(v: &Value, i: usize) -> ScResult<&Value> {
    match v {
        Value::Array(a) => a.get(i).ok_or_else(|| ScError::index_error("tuple index out of range")),
        _ => Err(ScError::type_error("object is not subscriptable")),
    }
}

/// A Python `float` of a number value with its own value (no string parse).
fn fval(v: &Value) -> ScResult<f64> {
    py_float(v)
}

// py: backend/app/services/milling_nc_post.py::cardinal_axis @ 7a4e32b7e323
pub fn cardinal_axis(value: &Value) -> ScResult<[i64; 3]> {
    let items = match value {
        Value::Array(a) if a.len() == 3 => a,
        _ => return Err(post_error("toolpath_frame:no_tool_axis")),
    };
    let mut axis = [0i64; 3];
    for (i, item) in items.iter().enumerate() {
        axis[i] = py_round0(py_float(item)?)?;
    }
    let known = FRAMES.iter().any(|(a, _)| *a == axis);
    let mut off = false;
    for (item, target) in items.iter().zip(axis.iter()) {
        if (py_float(item)? - *target as f64).abs() > 1e-9 {
            off = true;
            break;
        }
    }
    if !known || off {
        return Err(post_error("toolpath_frame:not_cardinal"));
    }
    Ok(axis)
}

// py: backend/app/services/milling_nc_post.py::rotate @ a424b866f79d
pub fn rotate(frame: &Frame3, point: [f64; 3]) -> [f64; 3] {
    // ``sum`` starts at int 0: 0 + -0.0 is 0.0, as 0.0 + -0.0 here.
    let mut out = [0.0; 3];
    for (r, row) in frame.iter().enumerate() {
        let mut total = 0.0;
        for index in 0..3 {
            total += row[index] as f64 * point[index];
        }
        out[r] = total;
    }
    out
}

/// `rotate(frame, point)` of a point value (`float(point[index])`).
pub fn rotate_value(frame: &Frame3, point: &Value) -> ScResult<[f64; 3]> {
    let mut p = [0.0; 3];
    for i in 0..3 {
        p[i] = fval(index_of(point, i)?)?;
    }
    Ok(rotate(frame, p))
}

// py: backend/app/services/milling_nc_post.py::setup_box @ d62c589d7eb9
/// The raw stock box in the setup frame.
pub fn setup_box(frame: &Frame3, bx: &Value) -> ScResult<IndexMap<String, f64>> {
    let mut corners = vec![];
    for x in ["x_min", "x_max"] {
        for y in ["y_min", "y_max"] {
            for z in ["z_min", "z_max"] {
                corners.push(rotate(frame, [fval(key(bx, x)?)?, fval(key(bx, y)?)?, fval(key(bx, z)?)?]));
            }
        }
    }
    let mut out = IndexMap::new();
    for (index, axis) in ["x", "y", "z"].iter().enumerate() {
        for side in ["min", "max"] {
            let mut best = corners[0][index];
            for c in &corners[1..] {
                let v = c[index];
                if (side == "min" && v < best) || (side == "max" && v > best) {
                    best = v;
                }
            }
            out.insert(format!("{axis}_{side}"), best);
        }
    }
    Ok(out)
}

// py: backend/app/services/milling_nc_post.py::setup_origin @ 69dd9f721aa6
/// The work zero in the setup frame: the raw stock centre in X and Y, the raw stock face in Z.
pub fn setup_origin(frame: &Frame3, bx: &Value) -> ScResult<[f64; 3]> {
    let turned = setup_box(frame, bx)?;
    Ok([(turned["x_min"] + turned["x_max"]) / 2.0, (turned["y_min"] + turned["y_max"]) / 2.0, turned["z_max"]])
}

/// One setup of `group_setups`: `{"axis", "rank", "first", "toolpaths"}`.
#[derive(Clone, Debug)]
pub struct NcSetup {
    pub axis: [i64; 3],
    pub rank: i64,
    pub first: usize,
    pub toolpaths: Vec<Value>,
}

// py: backend/app/services/milling_nc_post.py::group_setups @ b7dbc9840111
/// The setups of a part: the toolpaths of each tool axis, in plan order (first setup rank first).
pub fn group_setups(toolpaths: &[Value]) -> ScResult<Vec<NcSetup>> {
    let mut setups: Vec<NcSetup> = vec![];
    for (index, path) in toolpaths.iter().enumerate() {
        if !matches!(get(path, "coordinate_system"), Value::String(s) if s == "part_mm") {
            return Err(post_error("toolpath_frame:not_part_mm"));
        }
        let axis = cardinal_axis(get(path, "tool_axis"))?;
        // ``isinstance(rank, int)``: a bool is an int in Python.
        let rank = match get(path, "setup_rank") {
            Value::Bool(b) => *b as i64,
            Value::Number(n) if n.is_i64() || n.is_u64() => py_int_of(get(path, "setup_rank"))?,
            _ => 99,
        };
        let pos = match setups.iter().position(|s| s.axis == axis) {
            Some(p) => p,
            None => {
                setups.push(NcSetup { axis, rank, first: index, toolpaths: vec![] });
                setups.len() - 1
            }
        };
        let setup = &mut setups[pos];
        setup.rank = std::cmp::min(setup.rank, rank);
        setup.toolpaths.push(path.clone());
    }
    setups.sort_by(|a, b| (a.rank, a.first).cmp(&(b.rank, b.first)));
    Ok(setups)
}

// py: backend/app/services/milling_nc_post.py::_comment @ 9595a628f875
/// Comment text that every control reads: upper-case ASCII letters, digits and a few signs.
pub fn _comment(text: &str, size: usize) -> String {
    let upper = text.to_uppercase();
    let cleaned: String = upper
        .chars()
        .map(|c| if c.is_ascii_uppercase() || c.is_ascii_digit() || " ._/+-".contains(c) { c } else { ' ' })
        .collect();
    let trimmed: String = cleaned.trim().chars().take(size).collect();
    if trimmed.is_empty() { "D2O".to_string() } else { trimmed }
}

/// `str(text or "")` of a value.
fn text_or_empty(v: &Value) -> String {
    if truthy(v) { py_str(v) } else { String::new() }
}

// py: backend/app/services/milling_nc_post.py::_number @ 3ad6217dfc54
pub fn _number(value: f64) -> ScResult<String> {
    // Always a decimal point: a Fanuc control can read "X10" as 10 µm (least input increment).
    let formatted = sc_py::py_format(".3f", value)?;
    let text = formatted.trim_end_matches('0');
    Ok(if text == "-0." || text == "0." || text.is_empty() { "0.".to_string() } else { text.to_string() })
}

// py: backend/app/services/milling_nc_post.py::_xyz @ e0a9d3c580d0
pub fn _xyz(point: &[f64; 3], previous: Option<&[f64; 3]>) -> ScResult<String> {
    let mut words = vec![];
    for (index, axis) in ["X", "Y", "Z"].iter().enumerate() {
        if previous.map_or(true, |p| (point[index] - p[index]).abs() > 5e-4) {
            words.push(format!("{axis}{}", _number(point[index])?));
        }
    }
    Ok(words.join(" "))
}

// py: backend/app/services/milling_nc_post.py::quarter_turns @ b72b654797a8
/// The number of 90° turns of a placement rotation (0 to 3); another angle is no table turn.
pub fn quarter_turns(rotation_deg: &Value) -> ScResult<i64> {
    let whole = if !truthy(rotation_deg) {
        0
    } else {
        match rotation_deg {
            Value::Bool(b) => *b as i64,
            Value::Number(n) if n.is_i64() || n.is_u64() => py_int_of(rotation_deg)?,
            Value::Number(n) => sc_py::py_int(n.as_f64().unwrap())?,
            Value::String(s) => s
                .trim()
                .parse::<i64>()
                .map_err(|_| ScError::value_error(format!("invalid literal for int() with base 10: '{s}'")))?,
            _ => return Err(ScError::type_error("int() argument must be a string, a bytes-like object or a real number")),
        }
    };
    let value = py_mod(whole, 360)?;
    if py_mod(value, 90)? != 0 {
        return Err(post_error("toolpath_frame:rotation_not_supported"));
    }
    Ok(value / 90)
}

// py: backend/app/services/milling_nc_post.py::turned_frame @ 4f2fcb9fe33c
/// The setup frame of a stock turned on the table by 0, 90, 180 or 270 degrees about the tool axis.
pub fn turned_frame(frame: Frame3, rotation_deg: &Value) -> ScResult<Frame3> {
    let mut frame = frame;
    for _ in 0..quarter_turns(rotation_deg)? {
        let mut next = [[0i64; 3]; 3];
        for row in 0..3 {
            for col in 0..3 {
                next[row][col] = (0..3).map(|k| TURN_90[row][k] * frame[k][col]).sum();
            }
        }
        frame = next;
    }
    Ok(frame)
}

// py: backend/app/services/milling_nc_post.py::shift_cancels @ c8705b70f53f
/// A program that starts and ends with ``G52 X0 Y0 Z0``: every Mitsubishi M80 program and every program with a vise
/// zero shift.
pub fn shift_cancels(dialect: Option<&str>, shift: Option<&Value>) -> bool {
    dialect == Some("mitsubishi_m80") || shift.map_or(false, truthy)
}

/// `float(shift.get(axis) or 0.0)`.
fn shift_value(shift: &Value, axis: &str) -> ScResult<f64> {
    let v = get(shift, axis);
    if truthy(v) { py_float(v) } else { Ok(0.0) }
}

// py: backend/app/services/milling_nc_post.py::shift_line @ ae0e1893c44e
/// The ``G52`` line of a vise zero setup: the part zero in the vise work offset. X is 0 without a work stop.
pub fn shift_line(shift: &Value) -> ScResult<String> {
    let mut words = vec![];
    for axis in ["x", "y", "z"] {
        words.push(format!("{}{}", axis.to_uppercase(), _number(shift_value(shift, axis)?)?));
    }
    Ok(format!("G52 {}", words.join(" ")))
}

/// The keyword arguments of `post_setup`.
#[derive(Clone, Debug)]
pub struct PostArgs {
    pub index: usize,
    pub count: usize,
    pub frame_box: Value,
    pub mounts: Value,
    pub program_number: Option<i64>,
    pub title: String,
    pub dialect: String,
    pub rotation_deg: Value,
    pub min_clearance: Option<f64>,
    pub datum_lines: Option<Vec<String>>,
    pub work_offset: Option<String>,
    pub shift: Option<Value>,
}

impl Default for PostArgs {
    fn default() -> Self {
        PostArgs {
            index: 0,
            count: 1,
            frame_box: json!({}),
            mounts: json!({}),
            program_number: None,
            title: String::new(),
            dialect: "fanuc".to_string(),
            rotation_deg: json!(0),
            min_clearance: None,
            datum_lines: None,
            work_offset: None,
            shift: None,
        }
    }
}

fn move_type(m: &Value) -> Option<&str> {
    match get(m, "type") {
        Value::String(s) => Some(s.as_str()),
        _ => None,
    }
}

fn none_subscript() -> ScError {
    ScError::type_error("'NoneType' object is not subscriptable")
}

// py: backend/app/services/milling_nc_post.py::post_setup @ 11cd6d3864a5
/// The NC text of one setup and the moves it holds (setup frame, work zero subtracted).
pub fn post_setup(setup: &NcSetup, args: &PostArgs) -> ScResult<Value> {
    let axis = setup.axis;
    let frame = turned_frame(frame_of(axis)?, &args.rotation_deg)?;
    let origin = setup_origin(&frame, &args.frame_box)?;
    let offset = match &args.work_offset {
        Some(o) if !o.is_empty() => o.clone(),
        _ => WORK_OFFSETS.get(args.index).ok_or_else(|| ScError::index_error("tuple index out of range"))?.to_string(),
    };
    let dialect = args.dialect.as_str();
    let shift = args.shift.as_ref();
    let cancels = shift_cancels(Some(dialect), shift);
    let flip_arcs = axis == [0, 0, -1];
    let local = |point: &Value| -> ScResult<[f64; 3]> {
        let turned = rotate_value(&frame, point)?;
        Ok([turned[0] - origin[0], turned[1] - origin[1], turned[2] - origin[2]])
    };
    let mut paths: Vec<(&Value, Vec<Value>, Vec<[f64; 3]>)> = vec![];
    for path in &setup.toolpaths {
        let moves: Vec<Value> = items_if_list(get(path, "moves")).iter().filter(|m| is_dict(m)).cloned().collect();
        let mut positions = vec![];
        for m in &moves {
            if move_type(m) != Some("dwell") {
                positions.push(local(key(m, "position")?)?);
            }
        }
        paths.push((path, moves, positions));
    }
    let every: Vec<[f64; 3]> = paths.iter().flat_map(|(_, _, p)| p.iter().copied()).collect();
    if every.is_empty() {
        return Err(post_error("program_complete:no_moves"));
    }
    // Each traverse between two toolpaths goes up to the highest safe plane of the setup first.
    let mut heights: Vec<f64> = every.iter().map(|p| p[2]).collect();
    if let Some(m) = args.min_clearance {
        heights.push(m);
    }
    let mut clearance = heights[0];
    for h in &heights[1..] {
        if *h > clearance {
            clearance = *h;
        }
    }
    let mut lines: Vec<String> = vec!["%".into()];
    if let Some(number) = args.program_number {
        lines.push(format!("O{:04} ({})", number, _comment(&args.title, 40)));
    }
    lines.push(format!(
        "(D2O MILLING PROGRAM - SETUP {} OF {} - TOOL AXIS {})",
        args.index + 1,
        args.count,
        axis_name(axis)?
    ));
    match &args.datum_lines {
        Some(d) if !d.is_empty() => {
            for line in d {
                lines.push(format!("({})", _comment(line, 60)));
            }
        }
        _ => lines.push(format!("({offset} ZERO: X0 Y0 AT THE RAW STOCK CENTRE, Z0 AT THE RAW STOCK FACE)")),
    }
    lines.push("G21 G17 G40 G49 G80 G90".into());
    // No shift of an earlier program or a reset stays: the cancel comes before the offset and the shift.
    if cancels {
        lines.push("G52 X0 Y0 Z0".into());
    }
    lines.push(offset.clone());
    if let Some(s) = shift {
        if truthy(s) {
            lines.push(shift_line(s)?);
        }
    }
    let mut tools: Vec<Value> = vec![];
    let mut depths: IndexMap<String, f64> = IndexMap::new();
    let mut current_tool: Option<String> = None;
    let mut position: Option<[f64; 3]> = None;
    let mut spindle: i64 = 0;
    let mut expected_taps: Vec<Value> = vec![];
    let tool_end = ["M09", "M05", "G91 G28 Z0", "G90"];
    for (path, moves, _) in &paths {
        if truthy(get(path, "clamp_change")) {
            // The clamp change of a setup in two clampings (#1180): the spindle stops, Z goes home, M00 waits.
            if current_tool.is_some() {
                lines.extend(tool_end.iter().map(|s| s.to_string()));
            }
            let message = get(path, "message");
            let text = if truthy(message) { py_str(message) } else { "CLAMP CHANGE".to_string() };
            lines.push(format!("({})", _comment(&text, 60)));
            lines.push("M00".into());
            current_tool = None;
            position = None;
            continue;
        }
        let tool = {
            let t = get(path, "tool");
            if truthy(t) { t.clone() } else { json!({}) }
        };
        let assembly = text_or_empty(get(&tool, "catalog_id"));
        let mount = get(&args.mounts, &assembly);
        if !truthy(mount) || !truthy(get(mount, "tool_number")) || !truthy(get(mount, "length_offset_number")) {
            return Err(post_error(format!(
                "tool_magazine:{}:not_in_magazine",
                if assembly.is_empty() { "unknown" } else { assembly.as_str() }
            )));
        }
        let rpm_value = get(path, "spindle_rpm");
        if !truthy(rpm_value) || py_float(rpm_value)? <= 0.0 {
            return Err(post_error(format!("spindle_limits:{assembly}:no_spindle_speed")));
        }
        let rpm = py_float(rpm_value)?;
        let feed_default: Option<f64> = {
            let f = get(path, "feed_mm_min");
            let x = if truthy(f) { py_float(f)? } else { 0.0 };
            if x != 0.0 { Some(x) } else { None }
        };
        let first_position = || -> ScResult<Option<[f64; 3]>> {
            for m in moves {
                if move_type(m) != Some("dwell") {
                    return Ok(Some(local(key(m, "position")?)?));
                }
            }
            Ok(None)
        };
        if current_tool.as_deref() != Some(assembly.as_str()) {
            if current_tool.is_some() {
                lines.extend(tool_end.iter().map(|s| s.to_string()));
            }
            let number = py_int_value(key(mount, "tool_number")?)?;
            let length = py_int_value(key(mount, "length_offset_number")?)?;
            let label = get(&tool, "label");
            let label_text = if truthy(label) { py_str(label) } else { assembly.clone() };
            lines.push(format!("T{number} M06"));
            lines.push(format!("({})", _comment(&label_text, 60)));
            if tools.iter().all(|item| get(item, "assembly_id") != &json!(assembly)) {
                let mut row = JsonMap::new();
                row.insert("assembly_id".into(), json!(assembly));
                row.insert("pocket".into(), get(mount, "pocket").clone());
                row.insert("tool_number".into(), json!(number));
                row.insert("length_offset_number".into(), json!(length));
                row.insert("diameter_offset_number".into(), get(mount, "diameter_offset_number").clone());
                row.insert("tool_type".into(), get(&tool, "tool_type").clone());
                row.insert("diameter_mm".into(), get(&tool, "diameter_mm").clone());
                // The tap values that D2O assumed (speed, lead, depth...), named on the setup sheet (d2o#2056).
                let tapping = get(path, "tapping");
                let assumed = get(if truthy(tapping) { tapping } else { &NONE }, "assumed");
                if truthy(assumed) {
                    row.insert("assumed".into(), py_list(assumed)?);
                }
                tools.push(Value::Object(row));
            }
            current_tool = Some(assembly.clone());
            let first = first_position()?.ok_or_else(none_subscript)?;
            lines.push(format!("G00 X{} Y{}", _number(first[0])?, _number(first[1])?));
            lines.push(format!("S{} M03", py_round0(rpm)?));
            lines.push(format!("G43 H{length} Z{}", _number(clearance)?));
            if truthy(get(path, "coolant")) {
                lines.push("M08".into());
            }
            position = Some([first[0], first[1], clearance]);
            spindle = py_round0(rpm)?;
        } else {
            let target = first_position()?;
            lines.push(format!("G00 Z{}", _number(clearance)?));
            let target = target.ok_or_else(none_subscript)?;
            lines.push(format!("G00 X{} Y{}", _number(target[0])?, _number(target[1])?));
            position = Some([target[0], target[1], clearance]);
            if py_round0(rpm)? != spindle {
                spindle = py_round0(rpm)?;
                lines.push(format!("S{spindle} M03"));
            }
        }
        if matches!(get(&tool, "tool_type"), Value::String(s) if s == "tap") {
            let cycle = {
                let c = get(path, "tapping");
                if truthy(c) { c.clone() } else { json!({}) }
            };
            let pitch_value = get(&cycle, "pitch_mm").clone();
            let peck_value = get(&cycle, "peck_mm").clone();
            let m80 = dialect == "mitsubishi_m80";
            let invalid = !DIALECTS.contains(&dialect)
                || !truthy(&pitch_value)
                || feed_default.is_none()
                || (spindle as f64 * py_float(&pitch_value)? - feed_default.unwrap()).abs() > 1e-6
                || rpm.fract() != 0.0;
            if invalid {
                return Err(post_error("program_complete:invalid_tap_feed"));
            }
            let pitch = py_float(&pitch_value)?;
            let feed_value = feed_default.unwrap();
            let written = if m80 { pitch } else { feed_value };
            let parsed: f64 = _number(written)?.parse().map_err(|_| ScError::value_error("could not convert string to float"))?;
            if (parsed - written).abs() > 1e-8 {
                return Err(post_error("program_complete:tap_feed_precision"));
            }
            let peck: Option<f64> = if peck_value.is_null() { None } else { Some(py_float(&peck_value)?) };
            let peck_truthy = matches!(peck, Some(p) if p != 0.0);
            expected_taps.push(json!([spindle, fnum(feed_value), if peck_truthy { peck_value.clone() } else { json!(0) }]));
            let mut points = vec![];
            for m in moves {
                points.push(local(key(m, "position")?)?);
            }
            if points.len() < 3 || points.iter().any(|p| py_dist2((p[0], p[1]), (points[0][0], points[0][1])) > 1e-5) {
                return Err(post_error("program_complete:invalid_tap_axis"));
            }
            let r = points[0][2];
            let mut bottom = points[0][2];
            for p in &points[1..] {
                if p[2] < bottom {
                    bottom = p[2];
                }
            }
            let first_type = py_str(key(&moves[0], "type")?);
            let strokes = if peck_truthy { py_ceil((r - bottom) / peck.unwrap() - 1e-8)? } else { 1 };
            if bottom >= r
                || first_type != "rapid"
                || matches!(peck, Some(p) if p <= 0.0)
                || points.len() as i64 != 1 + 2 * strokes
            {
                return Err(post_error("program_complete:invalid_tap_stroke"));
            }
            let mut stroke = 1;
            while stroke < points.len() {
                let goal = if peck_truthy { pmax(bottom, r - ((stroke as i64 + 1) / 2) as f64 * peck.unwrap()) } else { bottom };
                if py_str(key(&moves[stroke], "type")?) != "plunge"
                    || py_str(key(&moves[stroke + 1], "type")?) != "feed"
                    || (points[stroke][2] - goal).abs() > 0.001
                    || (points[stroke + 1][2] - r).abs() > 0.001
                {
                    return Err(post_error("program_complete:invalid_tap_return"));
                }
                stroke += 2;
            }
            lines.push(format!("G00 Z{}", _number(r)?));
            lines.push("G94".into());
            let feed_word = if dialect == "fanuc" {
                lines.push(format!("M29 S{spindle}"));
                format!("F{}", _number(feed_value)?)
            } else {
                format!("F{} ,R1 S{spindle} ,S{spindle}", _number(pitch)?)
            };
            let q = format!(" Q{}", _number(if peck_truthy { peck.unwrap() } else { 0.0 })?);
            lines.push(format!("G99 G84 Z{} R{}{q} {feed_word}", _number(bottom)?, _number(r)?));
            lines.push("G80".into());
            let deepest = pmax(*depths.get(&assembly).unwrap_or(&0.0), -bottom);
            depths.insert(assembly.clone(), deepest);
            position = Some(points[0]);
            continue;
        }
        let mut feed: Option<f64> = None;
        for m in moves {
            let kind_value = get(m, "type");
            let kind = if truthy(kind_value) { py_str(kind_value) } else { "feed".to_string() }.to_lowercase();
            if kind == "dwell" {
                let s = get(m, "dwell_seconds");
                let seconds = if truthy(s) { py_float(s)? } else { 0.0 };
                lines.push(if dialect == "mitsubishi_m80" {
                    format!("G04 X{}", _number(seconds)?)
                } else {
                    format!("G04 P{}", py_round0(seconds * 1000.0)?)
                });
                continue;
            }
            let point = local(key(m, "position")?)?;
            let move_rpm = get(m, "spindle_rpm");
            if truthy(move_rpm) && py_round0(py_float(move_rpm)?)? != spindle {
                spindle = py_round0(py_float(move_rpm)?)?;
                lines.push(format!("S{spindle}"));
            }
            if kind == "rapid" || kind == "retract" {
                let words = _xyz(&point, position.as_ref())?;
                if !words.is_empty() {
                    lines.push(format!("G00 {words}"));
                }
            } else if kind == "arc" {
                let center = get(m, "arc_center");
                let ok = matches!(center, Value::Array(a) if a.len() >= 2);
                let has_3d_center = matches!(center, Value::Array(a) if a.len() >= 3);
                if !ok || (axis[2] == 0 && !has_3d_center) {
                    return Err(post_error("arc:not_in_setup_plane"));
                }
                let c = as_list(center);
                let cz = if has_3d_center { c[2].clone() } else { index_of(key(m, "position")?, 2)?.clone() };
                let centre = local(&json!([c[0].clone(), c[1].clone(), cz]))?;
                let at = position.ok_or_else(none_subscript)?;
                if axis[2] == 0 {
                    let dz_center = (centre[2] - point[2]).abs().min((centre[2] - at[2]).abs());
                    if dz_center > 0.05 {
                        return Err(post_error("arc:not_in_setup_plane"));
                    }
                }
                let direction = get(m, "arc_direction");
                let mut clockwise = (if truthy(direction) { py_str(direction) } else { "ccw".to_string() }).to_lowercase() == "cw";
                if flip_arcs {
                    clockwise = !clockwise;
                }
                let f = get(m, "feed_mm_min");
                let own = if truthy(f) { py_float(f)? } else { 0.0 };
                let rate = if own != 0.0 { Some(own) } else { feed_default };
                let rate = match rate {
                    Some(r) if r != 0.0 => r,
                    _ => return Err(post_error("program_complete:no_feed")),
                };
                let word = if Some(rate) != feed { format!(" F{}", _number(rate)?) } else { String::new() };
                feed = Some(rate);
                lines.push(format!(
                    "{} {} I{} J{}{word}",
                    if clockwise { "G02" } else { "G03" },
                    _xyz(&point, None)?,
                    _number(centre[0] - at[0])?,
                    _number(centre[1] - at[1])?
                ));
            } else {
                let f = get(m, "feed_mm_min");
                let own = if truthy(f) { py_float(f)? } else { 0.0 };
                let rate = if own != 0.0 { Some(own) } else { feed_default };
                let rate = match rate {
                    Some(r) if r != 0.0 => r,
                    _ => return Err(post_error("program_complete:no_feed")),
                };
                let words = _xyz(&point, position.as_ref())?;
                if !words.is_empty() {
                    let tail = if Some(rate) != feed { format!(" F{}", _number(rate)?) } else { String::new() };
                    lines.push(format!("G01 {words}{tail}"));
                    feed = Some(rate);
                }
            }
            if kind != "rapid" && kind != "retract" {
                // The deepest cut of the tool below the stock face (Z0): the reach check (#1089).
                let deepest = pmax(*depths.get(&assembly).unwrap_or(&0.0), -point[2]);
                depths.insert(assembly.clone(), deepest);
            }
            position = Some(point);
        }
    }
    lines.extend(tool_end.iter().map(|s| s.to_string()));
    if cancels {
        lines.push("G52 X0 Y0 Z0".into());
    }
    lines.push("M30".into());
    lines.push("%".into());
    for tool in tools.iter_mut() {
        let id = py_str(get(tool, "assembly_id"));
        let depth = py_round(*depths.get(&id).unwrap_or(&0.0), 3);
        if let Value::Object(m) = tool {
            m.insert("depth_mm".into(), fnum(depth));
        }
    }
    let turned = setup_box(&frame, &args.frame_box)?;
    let mut stock = JsonMap::new();
    for a in ["x", "y", "z"] {
        stock.insert(a.into(), fnum(py_round(turned[&format!("{a}_max")] - turned[&format!("{a}_min")], 3)));
    }
    let mut out = JsonMap::new();
    out.insert("text".into(), json!(lines.join("\n") + "\n"));
    out.insert("tool_axis".into(), json!(axis.to_vec()));
    out.insert("tool_axis_name".into(), json!(axis_name(axis)?));
    out.insert("work_offset".into(), json!(offset));
    if let Some(s) = shift {
        if truthy(s) {
            let mut m = JsonMap::new();
            for a in ["x", "y", "z"] {
                m.insert(a.into(), fnum(py_round(shift_value(s, a)?, 4)));
            }
            out.insert("shift".into(), Value::Object(m));
        }
    }
    out.insert("frame".into(), json!(frame.iter().map(|r| r.to_vec()).collect::<Vec<_>>()));
    out.insert("origin_setup_frame".into(), json!(origin.iter().map(|v| fnum(py_round(*v, 4))).collect::<Vec<_>>()));
    out.insert("stock_size_mm".into(), Value::Object(stock));
    out.insert("tools".into(), Value::Array(tools));
    out.insert("clearance_z".into(), fnum(py_round(clearance, 4)));
    let mut expected = vec![];
    for (_, moves, _) in &paths {
        for m in moves {
            if move_type(m) != Some("dwell") {
                let p = local(key(m, "position")?)?;
                let kind_text = match get(m, "type") {
                    Value::Null => "None".to_string(),
                    v => py_str(v),
                };
                expected.push(json!({
                    "position": p.iter().map(|v| fnum(py_round(*v, 4))).collect::<Vec<_>>(),
                    "cutting": CUTTING.contains(&kind_text.as_str()),
                }));
            }
        }
    }
    out.insert("expected".into(), Value::Array(expected));
    out.insert("expected_taps".into(), Value::Array(expected_taps));
    // The program time counts dwells as cutting; the replay does not time them.
    let mut planned = 0.0;
    for (path, _, _) in &paths {
        let s = get(path, "cutting_seconds");
        planned += if truthy(s) { py_float(s)? } else { 0.0 };
    }
    let mut dwells = 0.0;
    for (_, moves, _) in &paths {
        for m in moves {
            if move_type(m) == Some("dwell") {
                let s = get(m, "dwell_seconds");
                dwells += if truthy(s) { py_float(s)? } else { 0.0 };
            }
        }
    }
    out.insert("cutting_seconds".into(), fnum(py_round(planned - dwells, 3)));
    Ok(Value::Object(out))
}

/// `int(value)` of a mount number (an int, a float truncated, or a numeric string).
fn py_int_value(v: &Value) -> ScResult<i64> {
    match v {
        Value::Bool(b) => Ok(*b as i64),
        Value::Number(n) if n.is_i64() || n.is_u64() => py_int_of(v),
        Value::Number(n) => sc_py::py_int(n.as_f64().unwrap()),
        Value::String(s) => s
            .trim()
            .parse::<i64>()
            .map_err(|_| ScError::value_error(format!("invalid literal for int() with base 10: '{s}'"))),
        _ => Err(ScError::type_error("int() argument must be a string, a bytes-like object or a real number")),
    }
}

/// `list(value)`: a list stays, a string gives its characters.
fn py_list(v: &Value) -> ScResult<Value> {
    match v {
        Value::Array(a) => Ok(Value::Array(a.clone())),
        Value::String(s) => Ok(Value::Array(s.chars().map(|c| json!(c.to_string())).collect())),
        Value::Object(m) => Ok(Value::Array(m.keys().map(|k| json!(k)).collect())),
        _ => Err(ScError::type_error("object is not iterable")),
    }
}

/// `str.splitlines()`.
fn splitlines(text: &str) -> Vec<&str> {
    let mut out = vec![];
    let bytes: Vec<(usize, char)> = text.char_indices().collect();
    let mut start = 0;
    let mut i = 0;
    while i < bytes.len() {
        let (at, c) = bytes[i];
        let breaks = matches!(c, '\n' | '\r' | '\x0b' | '\x0c' | '\x1c' | '\x1d' | '\x1e' | '\u{85}' | '\u{2028}' | '\u{2029}');
        if breaks {
            out.push(&text[start..at]);
            let mut next = at + c.len_utf8();
            if c == '\r' && i + 1 < bytes.len() && bytes[i + 1].1 == '\n' {
                next += 1;
                i += 1;
            }
            start = next;
        }
        i += 1;
    }
    if start < text.len() {
        out.push(&text[start..]);
    }
    out
}

/// `re.sub(r"\([^)]*\)", "", raw)`.
fn strip_comments(raw: &str) -> String {
    let mut out = String::new();
    let chars: Vec<char> = raw.chars().collect();
    let mut i = 0;
    while i < chars.len() {
        if chars[i] == '(' {
            if let Some(end) = chars[i + 1..].iter().position(|c| *c == ')') {
                i += end + 2;
                continue;
            }
        }
        out.push(chars[i]);
        i += 1;
    }
    out
}

/// `_WORD.findall(line)`: `([A-Z])(-?\d+(?:\.\d*)?|-?\.\d+)`.
fn words_of(line: &str) -> Vec<(char, String)> {
    let c: Vec<char> = line.chars().collect();
    let mut out = vec![];
    let mut i = 0;
    while i < c.len() {
        if c[i].is_ascii_uppercase() {
            let mut j = i + 1;
            let neg = j < c.len() && c[j] == '-';
            if neg {
                j += 1;
            }
            let digits_start = j;
            while j < c.len() && c[j].is_ascii_digit() {
                j += 1;
            }
            let mut end = None;
            if j > digits_start {
                // -?\d+(\.\d*)?
                let mut k = j;
                if k < c.len() && c[k] == '.' {
                    k += 1;
                    while k < c.len() && c[k].is_ascii_digit() {
                        k += 1;
                    }
                }
                end = Some(k);
            } else if j < c.len() && c[j] == '.' {
                // -?\.\d+
                let mut k = j + 1;
                while k < c.len() && c[k].is_ascii_digit() {
                    k += 1;
                }
                if k > j + 1 {
                    end = Some(k);
                }
            }
            if let Some(k) = end {
                out.push((c[i], c[i + 1..k].iter().collect()));
                i = k;
                continue;
            }
        }
        i += 1;
    }
    out
}

fn r4(values: &[f64]) -> Value {
    Value::Array(values.iter().map(|v| fnum(py_round(*v, 4))).collect())
}

// py: backend/app/services/milling_nc_post.py::replay @ 44b8022cda5d
/// Read NC text again and give its positions, its cutting time and its problems (no shared code with the writer).
pub fn replay(text: &str) -> ScResult<Value> {
    let mut position = [0.0f64; 3];
    let (mut motion, mut absolute, mut feed, mut spindle_on, mut spindle, mut length): (Option<i64>, bool, Option<f64>, bool, f64, Option<i64>) =
        (None, true, None, false, 0.0, None);
    let (mut positions, mut problems, mut cutting_seconds, mut tools, mut max_spindle): (Vec<Value>, Vec<String>, f64, Vec<i64>, f64) =
        (vec![], vec![], 0.0, vec![], 0.0);
    // The cutting seconds of each tool number (#1653 step 2: the planned minutes of an edge).
    let mut tool_seconds: IndexMap<String, f64> = IndexMap::new();
    let mut rigid_rpm: Option<f64> = None;
    let mut cycle_active = false;
    let mut per_minute = false;
    let mut taps: Vec<Value> = vec![];
    // The G52 shifts (docs/VISE_STATION.md): each line with its shift, the shift at M30 and the work offsets.
    let mut shift = [0.0f64; 3];
    let mut shifts: Vec<Value> = vec![];
    let mut end_shift: Option<Value> = None;
    let mut offsets: Vec<String> = vec![];
    let mut moved = false;
    let tau = 2.0 * std::f64::consts::PI;
    for (n, raw) in splitlines(text).into_iter().enumerate() {
        let number = n + 1;
        let line = strip_comments(raw).trim().to_uppercase();
        if line.is_empty() || line == "%" || line.starts_with('O') {
            continue;
        }
        let mut values: IndexMap<char, Vec<f64>> = IndexMap::new();
        for (letter, value) in words_of(&line.replace(' ', "")) {
            let v: f64 = value.parse().map_err(|_| ScError::value_error(format!("could not convert string to float: '{value}'")))?;
            values.entry(letter).or_default().push(v);
        }
        let vals = |c: char| -> Vec<f64> { values.get(&c).cloned().unwrap_or_default() };
        let mut g_codes = vec![];
        for v in vals('G') {
            g_codes.push(py_round0(v)?);
        }
        for code in &g_codes {
            match *code {
                0 | 1 | 2 | 3 => motion = Some(*code),
                90 => absolute = true,
                91 => absolute = false,
                49 => length = None,
                _ => {}
            }
        }
        for code in &g_codes {
            if (54..=59).contains(code) {
                offsets.push(format!("G{code}"));
            }
        }
        if g_codes.contains(&52) {
            // A G52 line: an axis that the line does not name keeps its shift.
            for (i, letter) in ['X', 'Y', 'Z'].iter().enumerate() {
                if let Some(v) = values.get(letter) {
                    shift[i] = v[0];
                }
            }
            shifts.push(json!({"line": number, "shift": r4(&shift), "before_motion": !moved}));
            continue;
        }
        if g_codes.contains(&43) {
            length = match values.get(&'H') {
                Some(h) => Some(sc_py::py_int(h[0])?),
                None => None,
            };
            if length.is_none() {
                problems.push(format!("line {number}: G43 without H"));
            }
        }
        let mut m_codes = vec![];
        for v in vals('M') {
            m_codes.push(py_round0(v)?);
        }
        if m_codes.contains(&30) {
            end_shift = Some(r4(&shift));
        }
        if let Some(s) = values.get(&'S') {
            spindle = s[0];
            max_spindle = pmax(max_spindle, spindle);
        }
        if m_codes.contains(&3) || m_codes.contains(&4) {
            spindle_on = true;
        }
        if m_codes.contains(&5) || m_codes.contains(&6) {
            spindle_on = false;
        }
        if m_codes.contains(&6) {
            if let Some(t) = values.get(&'T') {
                tools.push(sc_py::py_int(t[0])?);
                length = None;
            }
        }
        if let Some(f) = values.get(&'F') {
            feed = Some(f[0]);
        }
        if g_codes.contains(&94) || g_codes.contains(&95) {
            per_minute = g_codes.contains(&94);
        }
        if g_codes.contains(&80) {
            cycle_active = false;
        }
        if m_codes.contains(&29) && values.get(&'S').map_or(false, |s| !s.is_empty()) {
            rigid_rpm = Some(spindle);
            continue;
        }
        if g_codes.contains(&84) {
            let rs = vals('R');
            let m80 = line.contains(",R1") && rs.len() == 2 && rs[1] == 1.0;
            let r = rs.first().copied();
            let bottom = vals('Z').first().copied();
            let q = vals('Q').first().copied();
            let feed_truthy = matches!(feed, Some(f) if f != 0.0);
            let rate = if m80 && feed_truthy { Some(spindle * feed.unwrap()) } else { feed };
            let bad = cycle_active
                || !absolute
                || !g_codes.contains(&99)
                || !per_minute
                || (!m80 && rs.len() != 1)
                || !matches!(length, Some(l) if l != 0)
                || tools.is_empty()
                || !spindle_on
                || spindle <= 0.0
                || (!m80 && rigid_rpm != Some(spindle))
                || !matches!(rate, Some(x) if x != 0.0)
                || rate.unwrap() <= 0.0
                || (m80 && values.get(&'S').cloned() != Some(vec![spindle, spindle]))
                || r.is_none()
                || bottom.is_none()
                || bottom.unwrap() >= r.unwrap()
                || (position[2] - r.unwrap()).abs() > 0.001
                || matches!(q, Some(q) if q < 0.0 || (q != 0.0 && (r.unwrap() - bottom.unwrap()) / q > 10000.0));
            if bad {
                problems.push(format!("line {number}: invalid synchronized tapping cycle"));
                continue;
            }
            let (r, bottom, rate) = (r.unwrap(), bottom.unwrap(), rate.unwrap());
            let q_truthy = matches!(q, Some(x) if x != 0.0);
            taps.push(json!([fnum(spindle), fnum(rate), if q_truthy { fnum(q.unwrap()) } else { json!(0) }]));
            let count = if q_truthy { py_ceil((r - bottom) / q.unwrap() - 1e-8)? } else { 1 };
            for i in 1..=count {
                let z = if q_truthy { pmax(bottom, r - i as f64 * q.unwrap()) } else { bottom };
                for end in [z, r] {
                    positions.push(json!({"position": [fnum(position[0]), fnum(position[1]), fnum(py_round(end, 4))], "cutting": true}));
                }
                let seconds = 120.0 * (r - z) / rate;
                cutting_seconds += seconds;
                let tool_key = tools.last().unwrap().to_string();
                let before = *tool_seconds.get(&tool_key).unwrap_or(&0.0);
                tool_seconds.insert(tool_key, before + seconds);
            }
            cycle_active = true;
            rigid_rpm = None;
            motion = None;
            continue;
        }
        if rigid_rpm.is_some() {
            problems.push(format!("line {number}: expected G84 after M29"));
            rigid_rpm = None;
        }
        if cycle_active {
            problems.push(format!("line {number}: tapping cycle requires G80"));
        }
        if g_codes.contains(&4) {
            continue;
        }
        if g_codes.contains(&28) {
            continue;
        }
        let axes: Vec<(char, f64)> = ['X', 'Y', 'Z'].iter().filter_map(|c| values.get(c).map(|v| (*c, v[0]))).collect();
        if axes.is_empty() {
            continue;
        }
        if !absolute {
            problems.push(format!("line {number}: an incremental move outside G28"));
            continue;
        }
        let axis_or = |c: char, default: f64| axes.iter().find(|(a, _)| *a == c).map(|(_, v)| *v).unwrap_or(default);
        let target = [axis_or('X', position[0]), axis_or('Y', position[1]), axis_or('Z', position[2])];
        let cutting = matches!(motion, Some(1) | Some(2) | Some(3));
        if cutting {
            if !matches!(feed, Some(f) if f != 0.0) || feed.unwrap() <= 0.0 {
                problems.push(format!("line {number}: a cutting move without a feed"));
            }
            if !spindle_on || spindle <= 0.0 {
                problems.push(format!("line {number}: a cutting move with the spindle off"));
            }
            if length.is_none() {
                problems.push(format!("line {number}: a cutting move without a tool length offset"));
            }
            let distance = if motion == Some(1) {
                dist3((position[0], position[1], position[2]), (target[0], target[1], target[2]))
            } else {
                let i = vals('I').first().copied().unwrap_or(0.0);
                let j = vals('J').first().copied().unwrap_or(0.0);
                let (cx, cy) = (position[0] + i, position[1] + j);
                let radius = py_hypot(position[0] - cx, position[1] - cy);
                let start = (position[1] - cy).atan2(position[0] - cx);
                let end = (target[1] - cy).atan2(target[0] - cx);
                let mut sweep = if motion == Some(2) { start - end } else { end - start };
                sweep = py_mod(sweep, tau)?;
                if sweep <= 1e-9 {
                    sweep = tau;
                }
                py_hypot(radius * sweep, target[2] - position[2])
            };
            if let Some(f) = feed {
                if f != 0.0 {
                    cutting_seconds += distance / f * 60.0;
                    if let Some(t) = tools.last() {
                        let tool_key = t.to_string();
                        let before = *tool_seconds.get(&tool_key).unwrap_or(&0.0);
                        tool_seconds.insert(tool_key, before + distance / f * 60.0);
                    }
                }
            }
        } else if motion.is_none() {
            problems.push(format!("line {number}: a move without a motion mode"));
        }
        positions.push(json!({"position": r4(&target), "cutting": cutting}));
        position = target;
        moved = true;
    }
    if cycle_active || rigid_rpm.is_some() {
        problems.push("Incomplete rigid tapping cycle".into());
    }
    let mut work_offsets: Vec<String> = vec![];
    for o in offsets {
        if !work_offsets.contains(&o) {
            work_offsets.push(o);
        }
    }
    let mut seconds = JsonMap::new();
    for (k, v) in &tool_seconds {
        seconds.insert(k.clone(), fnum(py_round(*v, 3)));
    }
    Ok(json!({
        "positions": positions,
        "cutting_seconds": fnum(py_round(cutting_seconds, 3)),
        "problems": problems,
        "tools": tools,
        "max_spindle_rpm": fnum(max_spindle),
        "tap_cycles": taps,
        "shifts": shifts,
        "end_shift": end_shift.unwrap_or(Value::Null),
        "work_offsets": work_offsets,
        "tool_cutting_seconds": Value::Object(seconds),
    }))
}

fn floats(v: &Value) -> ScResult<Vec<f64>> {
    as_list(v).iter().map(py_float).collect()
}

// py: backend/app/services/milling_nc_post.py::replay_matches @ 35e63799d858
/// The conditions of an NC text whose replay does not give the toolpath moves (an empty list is a pass).
pub fn replay_matches(expected: &[Value], replayed: &Value, cutting_seconds: f64, expected_taps: Option<&[Value]>) -> ScResult<Vec<String>> {
    let mut failures: Vec<String> = as_list(key(replayed, "problems")?)
        .iter()
        .take(5)
        .map(|item| format!("independent_nc_replay:{}", py_str(item)))
        .collect();
    let found = as_list(key(replayed, "positions")?);
    let same = |a: &[f64], b: &[f64]| a.iter().zip(b.iter()).all(|(x, y)| (x - y).abs() <= 2e-3);
    if let Some(expected_taps) = expected_taps {
        let actual = as_list(get(replayed, "tap_cycles"));
        let mut differs = expected_taps.len() != actual.len();
        if !differs {
            for (a, b) in expected_taps.iter().zip(actual.iter()) {
                let (a, b) = (floats(a)?, floats(b)?);
                if a.iter().zip(b.iter()).any(|(x, y)| (x - y).abs() > 1e-7) {
                    differs = true;
                    break;
                }
            }
        }
        if differs {
            failures.push("independent_nc_replay:tap_feed_or_peck_differs".into());
        }
    }
    let mut found_positions = vec![];
    for item in found {
        found_positions.push((floats(key(item, "position")?)?, truthy(key(item, "cutting")?)));
    }
    let (mut cursor, mut previous): (usize, Option<Vec<f64>>) = (0, None);
    for target in expected {
        let position = floats(key(target, "position")?)?;
        if let Some(prev) = &previous {
            if same(prev, &position) {
                // A move to the position where the tool already is has no NC line.
                continue;
            }
        }
        while cursor < found_positions.len() && !same(&found_positions[cursor].0, &position) {
            cursor += 1;
        }
        if cursor >= found_positions.len() {
            failures.push("independent_nc_replay:moves_missing".into());
            break;
        }
        if truthy(key(target, "cutting")?) && !found_positions[cursor].1 {
            failures.push("independent_nc_replay:cutting_move_as_rapid".into());
            break;
        }
        previous = Some(position);
        cursor += 1;
    }
    let replayed_seconds = py_float(key(replayed, "cutting_seconds")?)?;
    if cutting_seconds > 0.0 && (replayed_seconds - cutting_seconds).abs() > pmax(0.5, 0.005 * cutting_seconds) {
        failures.push("independent_nc_replay:cutting_time_differs".into());
    }
    Ok(failures)
}

// py: backend/app/services/milling_nc_post.py::shift_check @ a0143a053654
/// The release check ``nc_shift`` (docs/VISE_STATION.md): the replay of each setup's NC text against its shift.
pub fn shift_check(posted: &[Value], dialect: Option<&str>) -> ScResult<Value> {
    let mut problems: Vec<String> = vec![];
    let mut setups: Vec<Value> = vec![];
    for (i, nc) in posted.iter().enumerate() {
        let number = i + 1;
        let replayed = {
            let r = get(nc, "replay");
            if truthy(r) { r.clone() } else { json!({}) }
        };
        let found: Vec<Value> = as_list(get(&replayed, "shifts")).to_vec();
        let expected = get(nc, "shift");
        let expected_opt = if expected.is_null() { None } else { Some(expected) };
        let mut active: Vec<&Value> = vec![];
        for item in &found {
            if floats(key(item, "shift")?)?.iter().any(|v| v.abs() > 1e-4) {
                active.push(item);
            }
        }
        if shift_cancels(dialect, expected_opt) {
            let first = found.first();
            let starts = match first {
                None => false,
                Some(f) => !(active.first().map_or(false, |a| py_eq(a, f))) && truthy(get(f, "before_motion")),
            };
            if !starts {
                problems.push(format!("Setup {number}: the plan does not start with G52 X0 Y0 Z0 before the first move."));
            }
            let end = get(&replayed, "end_shift");
            if end.is_null() || floats(end)?.iter().any(|v| v.abs() > 1e-4) {
                problems.push(format!("Setup {number}: the plan does not cancel the shift (G52 X0 Y0 Z0) before M30."));
            }
        }
        if truthy(expected) {
            let mut want = vec![];
            for a in ["x", "y", "z"] {
                want.push(shift_value(expected, a)?);
            }
            if !want.iter().any(|v| v.abs() > 1e-4) {
                // A shift of 0 in every axis: the part zero is the vise zero, and the plan needs no active shift.
                if !active.is_empty() {
                    problems.push(format!("Setup {number}: a G52 shift where the vise zero shift is 0."));
                }
            } else if active.len() != 1
                || floats(key(active[0], "shift")?)?.iter().zip(want.iter()).any(|(a, b)| (a - b).abs() > 0.001)
            {
                let mut words = vec![];
                for (a, v) in ["x", "y", "z"].iter().zip(want.iter()) {
                    words.push(format!("{}{}", a.to_uppercase(), _number(*v)?));
                }
                problems.push(format!("Setup {number}: the G52 shift of the plan is not the vise zero shift {}.", words.join(" ")));
            } else if !truthy(get(active[0], "before_motion")) {
                problems.push(format!("Setup {number}: the G52 shift comes after the first move."));
            }
        } else if !active.is_empty() {
            problems.push(format!("Setup {number}: a G52 shift in a setup with no vise zero."));
        }
        let mut row = JsonMap::new();
        row.insert("setup".into(), json!(number));
        row.insert("work_offset".into(), get(nc, "work_offset").clone());
        if truthy(expected) {
            row.insert("shift".into(), expected.clone());
        }
        setups.push(Value::Object(row));
    }
    if !problems.is_empty() {
        return Ok(json!({"result": "fail", "reason": problems[0].clone(), "problems": problems}));
    }
    let shifted = setups.iter().any(|item| truthy(get(item, "shift")));
    let mut out = JsonMap::new();
    out.insert("result".into(), json!("pass"));
    out.insert("setups".into(), Value::Array(setups));
    if !shifted {
        out.insert("reason".into(), json!("No setup uses a vise zero shift."));
    }
    Ok(Value::Object(out))
}
