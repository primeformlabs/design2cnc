//! 1:1 Rust port of `backend/app/services/milling_clamp_order.py` (269 lines, 10 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! w4 notes: ``SplitError`` is ``ScError::custom("SplitError", text)``; the setup is the dict of a
//! ``milling_nc_post.group_setups`` group (``axis``, ``rank``, ``toolpaths``).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_holding_solids::w4::*;
use crate::milling_holding_solids::{axis_of, clamp_footprint, hardware_top, nc_frames, py_max2, py_min2, tool_stack, HARDWARE_DEFAULTS};
use crate::milling_nc_post::{rotate, setup_origin, turned_frame, Frame3, CUTTING};
use crate::shared::prelude::*;

pub const EPS: f64 = 1e-6;
// The largest distance between an arc and the lines that replace it (mm), and the largest angle of one line.
pub const CHORD_TOLERANCE_MM: f64 = 0.01;
pub const MAX_CHORD_DEG: f64 = 5.0;

/// ``SplitError(text)``: a setup that D2O cannot order for its clamp change. The text is the release condition.
pub fn split_error(text: &str) -> ScError {
    ScError::custom("SplitError", text)
}

fn s(text: &str) -> Value {
    Value::String(text.to_string())
}

fn empty() -> Value {
    Value::Object(JsonMap::new())
}

fn point3(v: &Value) -> ScResult<[f64; 3]> {
    Ok([py_float(at(v, 0)?)?, py_float(at(v, 1)?)?, py_float(at(v, 2)?)?])
}

// py: backend/app/services/milling_clamp_order.py::_zones @ 5b61b3994e3e
pub fn _zones(clamping: &[Value], centre: &[f64], width: f64, washer: f64, grow: f64, stud_grow: Option<f64>) -> ScResult<Vec<[f64; 4]>> {
    let mut zones = vec![];
    for clamp in clamping {
        let (pad_v, stud_v) = (idx(clamp, "pad_mm")?, idx(clamp, "stud_mm")?);
        let pad = (py_float(at(pad_v, 0)?)? - centre[0], py_float(at(pad_v, 1)?)? - centre[1]);
        let stud = (py_float(at(stud_v, 0)?)? - centre[0], py_float(at(stud_v, 1)?)? - centre[1]);
        let footprint = clamp_footprint(pad, stud, width, Some(washer));
        let (strap, nut) = (footprint[0], footprint[1]);
        for (bx, size) in [(strap, grow), (nut, stud_grow.unwrap_or(grow))] {
            zones.push([bx[0] - size, bx[1] + size, bx[2] - size, bx[3] + size]);
        }
    }
    Ok(zones)
}

// py: backend/app/services/milling_clamp_order.py::_tool_radius @ 61a2abb3af3d
/// ``records``: None is no tool records.
pub fn _tool_radius(path: &Value, records: Option<&Value>, top: f64, depth: f64) -> ScResult<f64> {
    let e = empty();
    let tool = or(get(path, "tool"), &e);
    let zero = json!(0);
    let radius = py_float(or(get(tool, "diameter_mm"), &zero))? / 2.0;
    let Some(records) = records else { return Ok(radius) };
    let key = py_str(or(get(tool, "catalog_id"), &s("")));
    let (parts, _) = tool_stack(tool, get(records, &key))?;
    let mut best = radius;
    for part in parts {
        if part.0 - depth < top {
            best = py_max2(best, part.2);
        }
    }
    Ok(best)
}

// py: backend/app/services/milling_clamp_order.py::_clip @ 0aac42cb2396
/// The part (t0, t1) of the XY segment start→end inside ``box`` (Liang–Barsky), or None.
pub fn _clip(start: &[f64], end: &[f64], bx: &[f64; 4]) -> Option<(f64, f64)> {
    let (mut t0, mut t1) = (0.0f64, 1.0f64);
    let (dx, dy) = (end[0] - start[0], end[1] - start[1]);
    for (p, q) in [(-dx, start[0] - bx[0]), (dx, bx[1] - start[0]), (-dy, start[1] - bx[2]), (dy, bx[3] - start[1])] {
        if p.abs() < EPS {
            if q < 0.0 {
                return None;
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
            return None;
        }
    }
    if t1 - t0 > EPS {
        Some((t0, t1))
    } else {
        None
    }
}

// py: backend/app/services/milling_clamp_order.py::_inside @ 3c9f1d62d2ee
/// The merged parts of a segment inside any of ``zones``.
pub fn _inside(start: &[f64], end: &[f64], zones: &[[f64; 4]]) -> Vec<(f64, f64)> {
    let mut parts: Vec<(f64, f64)> = zones.iter().filter_map(|bx| _clip(start, end, bx)).collect();
    parts.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let mut merged: Vec<[f64; 2]> = vec![];
    for (t0, t1) in parts {
        if let Some(last) = merged.last_mut() {
            if t0 <= last[1] + EPS {
                last[1] = py_max2(last[1], t1);
                continue;
            }
        }
        merged.push([t0, t1]);
    }
    merged.into_iter().map(|[t0, t1]| (t0, t1)).collect()
}

// py: backend/app/services/milling_clamp_order.py::_lerp @ 7e078860034d
pub fn _lerp(a: &[f64; 3], b: &[f64; 3], t: f64) -> [f64; 3] {
    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t]
}

// py: backend/app/services/milling_clamp_order.py::_arc_lines @ 35970394e7de
/// Feed moves that follow an arc of a Z setup (the part XY plane) within ``CHORD_TOLERANCE_MM``.
pub fn _arc_lines(start: &[f64; 3], mv: &Value) -> ScResult<Vec<Value>> {
    let (end_v, centre_v) = (idx(mv, "position")?, idx(mv, "arc_center")?);
    let end = point3(end_v)?;
    let centre = [py_float(at(centre_v, 0)?)?, py_float(at(centre_v, 1)?)?];
    let radius = py_hypot(start[0] - centre[0], start[1] - centre[1]);
    let first = (start[1] - centre[1]).atan2(start[0] - centre[0]);
    let last = (end[1] - centre[1]).atan2(end[0] - centre[0]);
    let clockwise = lower(or(get(mv, "arc_direction"), &s("ccw"))) == "cw";
    let two_pi = 2.0 * std::f64::consts::PI;
    let mut sweep = sc_py::py_mod_f64(if clockwise { first - last } else { last - first }, two_pi)?;
    if sweep <= 1e-9 {
        sweep = two_pi;
    }
    let mut step = MAX_CHORD_DEG.to_radians();
    if radius > CHORD_TOLERANCE_MM {
        step = py_min2(step, 2.0 * py_max2(-1.0, 1.0 - CHORD_TOLERANCE_MM / radius).acos());
    }
    let count = std::cmp::max(2, py_ceil(sweep / step)?);
    let sign = if clockwise { -1.0 } else { 1.0 };
    let mut lines = vec![];
    for index in 1..=count {
        let angle = first + sign * sweep * index as f64 / count as f64;
        let z = start[2] + (end[2] - start[2]) * index as f64 / count as f64;
        let point = if index == count {
            Value::Array(as_list(end_v).to_vec())
        } else {
            vfl(&[centre[0] + radius * angle.cos(), centre[1] + radius * angle.sin(), z])
        };
        let mut pairs = vec![("type", s("feed")), ("position", point)];
        if truthy(get(mv, "feed_mm_min")) {
            pairs.push(("feed_mm_min", mv["feed_mm_min"].clone()));
        }
        lines.push(obj(pairs));
    }
    Ok(lines)
}

// py: backend/app/services/milling_clamp_order.py::_box_near @ e546f42983a3
pub fn _box_near(points: &[[f64; 3]], zones: &[[f64; 4]]) -> bool {
    let xs: Vec<f64> = points.iter().map(|p| p[0]).collect();
    let ys: Vec<f64> = points.iter().map(|p| p[1]).collect();
    let fmin = |v: &[f64]| v.iter().copied().fold(v[0], py_min2);
    let fmax = |v: &[f64]| v.iter().copied().fold(v[0], py_max2);
    let (x0, x1, y0, y1) = (fmin(&xs), fmax(&xs), fmin(&ys), fmax(&ys));
    zones.iter().any(|bx| x0 <= bx[1] && x1 >= bx[0] && y0 <= bx[3] && y1 >= bx[2])
}

/// One move piece of ``_segments``: (label, move, local start, local end).
pub type Segment = (&'static str, Value, Option<[f64; 3]>, Option<[f64; 3]>);

// py: backend/app/services/milling_clamp_order.py::_segments @ 08014fb0310c
pub fn _segments(path: &Value, local: &dyn Fn([f64; 3]) -> [f64; 3], zones: &[[f64; 4]]) -> ScResult<Vec<Segment>> {
    let mut result: Vec<Segment> = vec![];
    let mut previous: Option<[f64; 3]> = None;
    for raw in items_if_list(get(path, "moves")) {
        if !is_dict(raw) {
            continue;
        }
        let kind = lower(or(get(raw, "type"), &s("feed")));
        if kind == "dwell" {
            result.push(("air", raw.clone(), previous, previous));
            continue;
        }
        let Some(prev) = previous else {
            let p = point3(idx(raw, "position")?)?;
            previous = Some(p);
            result.push(("air", raw.clone(), None, Some(local(p))));
            continue;
        };
        let mut moves = vec![raw.clone()];
        let centre_v = get(raw, "arc_center");
        if kind == "arc" && is_list(centre_v) && as_list(centre_v).len() >= 2 {
            let centre = [py_float(&as_list(centre_v)[0])?, py_float(&as_list(centre_v)[1])?];
            let radius = py_hypot(prev[0] - centre[0], prev[1] - centre[1]);
            let mut ring = vec![];
            for dx in [-1.0, 1.0] {
                for dy in [-1.0, 1.0] {
                    ring.push(local([centre[0] + dx * radius, centre[1] + dy * radius, prev[2]]));
                }
            }
            if _box_near(&ring, zones) {
                moves = _arc_lines(&prev, raw)?;
            }
        }
        let mut prev = prev;
        for mv in moves {
            let end = point3(idx(&mv, "position")?)?;
            let (a, b) = (local(prev), local(end));
            let move_kind = lower(or(get(&mv, "type"), &s("feed")));
            let cutting = CUTTING.contains(&move_kind.as_str()) || py_min2(a[2], b[2]) < -EPS;
            if !cutting {
                result.push(("air", mv.clone(), Some(a), Some(b)));
            } else if py_eq(get(&mv, "type"), &s("arc")) {
                let label = if !_inside(&a, &b, zones).is_empty() { "in" } else { "out" };
                result.push((label, mv.clone(), Some(a), Some(b)));
            } else {
                let cut = _inside(&a, &b, zones);
                let mut cursor = 0.0f64;
                for (t0, t1) in cut.into_iter().chain(std::iter::once((1.0, 1.0))) {
                    if t0 > cursor + EPS {
                        result.push(("out", mv.clone(), Some(_lerp(&a, &b, cursor)), Some(_lerp(&a, &b, t0))));
                    }
                    if t1 > t0 + EPS {
                        result.push(("in", mv.clone(), Some(_lerp(&a, &b, t0)), Some(_lerp(&a, &b, t1))));
                    }
                    cursor = py_max2(cursor, t1);
                }
            }
            prev = end;
            previous = Some(end);
        }
    }
    Ok(result)
}

// py: backend/app/services/milling_clamp_order.py::split_setup @ 94ae2b347889
/// ``records``: None is no tool records.
pub fn split_setup(setup: &Value, frame_box: &Value, placement: &Value, records: Option<&Value>) -> ScResult<Value> {
    let clampings = as_list(get(placement, "clampings"));
    if clampings.len() != 2 {
        return Ok(merge(&[setup]));
    }
    let e = empty();
    let view = or(get(placement, "view"), &e);
    let (pad, clearance) = (get(view, "strap_width_mm"), get(view, "clamp_clearance_mm"));
    if !truthy(pad) || clearance.is_null() {
        return Err(split_error("workholding_placement:no_strap_size"));
    }
    let pad = py_float(pad)?;
    let clearance = py_float(clearance)?;
    let axis = axis_of(idx(setup, "axis")?)?;
    let base: Frame3 = nc_frames(axis).ok_or_else(|| ScError::key_error(py_repr(&setup["axis"])))?;
    let zero = json!(0);
    let frame = turned_frame(base, &json!(py_int_of(or(get(placement, "rotation_deg"), &zero))?))?;
    let origin = setup_origin(&frame, frame_box)?;
    let mut inverse = [[0i64; 3]; 3];
    for row in 0..3 {
        for col in 0..3 {
            inverse[row][col] = frame[col][row];
        }
    }
    let local = |point: [f64; 3]| -> [f64; 3] {
        let turned = rotate(&frame, point);
        [turned[0] - origin[0], turned[1] - origin[1], turned[2] - origin[2]]
    };
    let part = |point: [f64; 3]| -> Vec<f64> {
        rotate(&inverse, [point[0] + origin[0], point[1] + origin[1], point[2] + origin[2]]).iter().map(|v| py_round(*v, 6)).collect()
    };
    let toolpaths = as_list(idx(setup, "toolpaths")?);
    let mut every = vec![];
    for path in toolpaths {
        for mv in items_if_list(get(path, "moves")) {
            if is_dict(mv) && !py_eq(get(mv, "type"), &s("dwell")) {
                every.push(local(point3(idx(mv, "position")?)?));
            }
        }
    }
    let safe = if every.is_empty() { 0.0 } else { every.iter().map(|p| p[2]).fold(every[0][2], py_max2) };
    let hardware = if truthy(get(view, "hardware")) { view["hardware"].clone() } else { HARDWARE_DEFAULTS.clone() };
    let washer = py_float(or(get(&hardware, "washer_diameter_mm"), idx(&HARDWARE_DEFAULTS, "washer_diameter_mm")?))?;
    let solids = as_list(get(view, "solids"));
    let top = hardware_top(solids)?.filter(|t| *t != 0.0).unwrap_or(0.0);
    let mut strap_top = py_float(or(get(&hardware, "strap_thickness_mm"), idx(&HARDWARE_DEFAULTS, "strap_thickness_mm")?))?;
    if solids.iter().any(|solid| py_eq(get(solid, "kind"), &s("strap"))) {
        let mut tops = vec![];
        for solid in as_list(&view["solids"]) {
            if py_eq(get(solid, "kind"), &s("strap")) {
                tops.push(py_float(at(idx(solid, "box")?, 5)?)?);
            }
        }
        strap_top = tops.iter().copied().fold(tops[0], py_max2);
    }
    let centre = floats(idx(placement, "center_mm")?)?;
    let (mut first, mut second): (Vec<Value>, Vec<Value>) = (vec![], vec![]);
    for path in toolpaths {
        let zero_f = json!(0);
        if py_float(or(get(or(get(path, "tool"), &e), "diameter_mm"), &zero_f))? <= 0.0 {
            return Err(split_error("workholding_placement:no_tool_diameter"));
        }
        let mut lows = vec![];
        for mv in items_if_list(get(path, "moves")) {
            if is_dict(mv) && truthy(get(mv, "position")) {
                lows.push(local(point3(&mv["position"])?)[2]);
            }
        }
        let lowest = if lows.is_empty() { 0.0 } else { lows.iter().copied().fold(lows[0], py_min2) };
        let deepest = py_max2(0.0, -lowest);
        let grow = clearance + _tool_radius(path, records, if top != 0.0 { py_min2(strap_top, top) } else { strap_top }, deepest)?;
        let stud_grow = clearance + _tool_radius(path, records, top, deepest)?;
        let zones_one = _zones(as_list(&clampings[0]), &centre, pad, washer, grow, Some(stud_grow))?;
        // A cut that only touches the edge of a second clamp zone is clear of it.
        let zones_two = _zones(as_list(&clampings[1]), &centre, pad, washer, grow - 1e-3, Some(stud_grow - 1e-3))?;
        if truthy(get(path, "tapping")) {
            // All moves of one synchronized cycle share one hole axis and one clamping.
            let c = local(point3(idx(at(idx(path, "moves")?, 0)?, "position")?)?);
            let hole = idx(&path["tapping"], "hole_id")?;
            let pilot_in_second = second.iter().any(|piece| py_eq(get(piece, "pilot_hole_id"), hole));
            let clamping = if pilot_in_second || !_inside(&c, &c, &zones_one).is_empty() { 2 } else { 1 };
            if clamping == 2 && !_inside(&c, &c, &zones_two).is_empty() {
                return Err(split_error("workholding_placement:tap_under_both_clampings"));
            }
            let item = merge(&[path, &obj(vec![("clamping", json!(clamping))])]);
            if clamping == 1 {
                first.push(item);
            } else {
                second.push(item);
            }
            continue;
        }
        let mut plunges = vec![];
        for mv in items_if_list(get(path, "moves")) {
            if is_dict(mv) && py_eq(get(mv, "type"), &s("plunge")) && truthy(get(mv, "feed_mm_min")) {
                plunges.push(py_float(&mv["feed_mm_min"])?);
            }
        }
        let plunge_feed = if !plunges.is_empty() {
            Some(plunges.iter().copied().fold(plunges[0], py_min2))
        } else {
            let half = py_float(or(get(path, "feed_mm_min"), &zero_f))? / 2.0;
            if half != 0.0 {
                Some(half)
            } else {
                None
            }
        };
        let segments = _segments(path, &local, &zones_one)?;
        let reaches_first = segments.iter().any(|seg| seg.0 == "in");
        let reaches_second = segments.iter().any(|(label, _mv, start, end)| {
            *label != "air"
                && match (start, end) {
                    (Some(a), Some(b)) => zones_two.iter().any(|bx| _clip(a, b, bx).is_some()),
                    _ => false,
                }
        });
        if reaches_first && !reaches_second {
            // A cut that reaches a first clamp and keeps clear of every second clamp runs whole in the second clamping.
            second.push(merge(&[path, &obj(vec![("clamping", json!(2))])]));
            continue;
        }
        let mut pieces: Vec<(&str, Vec<Value>)> = vec![];
        for (label, mv, start, end) in &segments {
            if *label == "air" {
                if let (Some(last), Some(end)) = (pieces.last_mut(), end) {
                    let item = if !py_eq(get(mv, "type"), &s("dwell")) {
                        merge(&[mv, &obj(vec![("position", vfl(&part(*end)))])])
                    } else {
                        mv.clone()
                    };
                    last.1.push(item);
                }
                continue;
            }
            let (start, end) = (start.unwrap(), end.unwrap());
            if *label == "in" && zones_two.iter().any(|bx| _clip(&start, &end, bx).is_some()) {
                return Err(split_error("workholding_placement:cut_under_both_clampings"));
            }
            let target = vfl(&part(end));
            let piece = merge(&[mv, &obj(vec![("position", target)])]);
            if pieces.last().map(|p| p.0 != *label).unwrap_or(true) {
                let mut plunge = vec![("type", s("plunge")), ("position", vfl(&part(start)))];
                if let Some(feed) = plunge_feed {
                    plunge.push(("feed_mm_min", vf(feed)));
                }
                let entry = vec![obj(vec![("type", s("rapid")), ("position", vfl(&part([start[0], start[1], safe])))]), obj(plunge)];
                pieces.push((label, entry));
            }
            pieces.last_mut().unwrap().1.push(piece);
        }
        for (label, moves) in pieces {
            let mut item = JsonMap::new();
            if let Some(m) = as_dict(path) {
                for (key, value) in m {
                    if key != "moves" && key != "cutting_seconds" {
                        item.insert(key.clone(), value.clone());
                    }
                }
            }
            item.insert("moves".into(), Value::Array(moves));
            item.insert("clamping".into(), json!(if label == "out" { 1 } else { 2 }));
            let mut item = Value::Object(item);
            let seconds = _cutting_seconds(&item)?;
            set(&mut item, "cutting_seconds", vf(seconds));
            if label == "out" {
                first.push(item);
            } else {
                second.push(item);
            }
        }
    }
    if second.is_empty() {
        return Ok(merge(&[setup, &obj(vec![("toolpaths", Value::Array(first))])]));
    }
    let marker = obj(vec![
        ("clamp_change", json!(true)),
        ("setup_rank", get(setup, "rank").clone()),
        ("message", s("CLAMP CHANGE - MOVE THE CLAMPS TO CLAMPING 2")),
    ]);
    let mut paths = first;
    paths.push(marker);
    paths.extend(second);
    Ok(merge(&[setup, &obj(vec![("toolpaths", Value::Array(paths)), ("clamp_change", json!(true))])]))
}

// py: backend/app/services/milling_clamp_order.py::_cutting_seconds @ 52af513ea34d
pub fn _cutting_seconds(path: &Value) -> ScResult<f64> {
    Ok(py_round(crate::milling_program::toolpath_seconds(path, 1.0)?.cutting_seconds, 6))
}
