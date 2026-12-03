//! Finite turning occupancy applied to carried, potentially asymmetric 3D stock.
//!
//! A full spindle revolution is an explicit strategy assumption. The swept cutter
//! is revolved, not the stock or target, so prior milled cavities remain cavities.
//! Ported 1:1 from `lathe_cam/turning_solid_replay.py`.

use std::collections::BTreeSet;

use sc_occ::ShapeUpgrade::ShapeUpgrade_UnifySameDomain;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{py_sum_f64, IndexMap, JsonMap, PyFloat, ScError, ScResult, Value};

use crate::cam_resources::{finite, finite_f64, MotionEvent, MotionStream, ToolContract};
use crate::material_conservation::conserving_cut;
use crate::material_regions::revolve_section;
use crate::meridian_replay;
use crate::milling_sweep::{boolean, volume};
use crate::region_replay::{self, sweep_polygon, RegionReplayResult};
use crate::teaching_replay::{face, hull};
use crate::tooling::known;
use crate::turning_arcs::{
    circular_nose_radius, positive_radius_section, rounded_insert_geometry, sweep_arc_polygon,
    sweep_cutting_tool,
};
use crate::turning_strategies::cutting_polygon;

pub struct SolidReplayResult {
    pub report: JsonMap<String, Value>,
    pub shape: TopoDS_Shape,
}

fn parse_holder_polygon(v: &Value) -> ScResult<Vec<(f64, f64)>> {
    let arr = v
        .as_array()
        .ok_or_else(|| ScError::TypeError("holder polygon must be array".to_string()))?;
    let mut out = Vec::with_capacity(arr.len());
    for p in arr {
        let pair = p
            .as_array()
            .ok_or_else(|| ScError::TypeError("holder point must be array".to_string()))?;
        if pair.len() < 2 {
            return Err(ScError::ValueError("holder point length < 2".to_string()));
        }
        let z = pair[0]
            .as_f64()
            .ok_or_else(|| ScError::TypeError("holder z must be float".to_string()))?;
        let r = pair[1]
            .as_f64()
            .ok_or_else(|| ScError::TypeError("holder r must be float".to_string()))?;
        out.push((z, r));
    }
    Ok(out)
}

// py: lathe_cam/turning_solid_replay.py::rz_holder_issues @ 79d43060b96b
pub fn rz_holder_issues(
    stream: &MotionStream,
    tools: &IndexMap<String, ToolContract>,
) -> Vec<JsonMap<String, Value>> {
    // The positive-radius RZ backend cannot verify signed holder geometry.
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    let mut seen: BTreeSet<String> = BTreeSet::new();
    for event in &stream.events {
        let Some(ref tid) = event.tool_id else {
            continue;
        };
        if seen.contains(tid) || !tools.contains_key(tid) {
            continue;
        }
        seen.insert(tid.clone());
        let tool = &tools[tid];
        let holder = tool.noncutting.parameters.get("holder_zr_mm");
        if !known(holder) {
            continue;
        }
        let polygon = &holder.unwrap().value;
        let valid = polygon.as_array().is_some_and(|arr| {
            arr.len() >= 3
                && arr.iter().all(|p| {
                    p.as_array()
                        .is_some_and(|pair| pair.len() == 2 && pair.iter().all(finite))
                })
        });
        if !valid {
            let mut item = JsonMap::new();
            item.insert(
                "code".to_string(),
                Value::String("holder_geometry_invalid".to_string()),
            );
            item.insert("tool_id".to_string(), Value::String(tool.tool_id.clone()));
            item.insert(
                "event_id".to_string(),
                Value::String(event.event_id.clone()),
            );
            item.insert(
                "detail".to_string(),
                Value::String("The RZ holder needs a finite polygon.".to_string()),
            );
            issues.push(item);
        } else if polygon
            .as_array()
            .unwrap()
            .iter()
            .any(|p| p.as_array().unwrap()[1].as_f64().unwrap() < 0.0)
        {
            let label = tool
                .assembly_id
                .as_deref()
                .filter(|s| !s.is_empty())
                .unwrap_or(&tool.tool_id);
            let mut item = JsonMap::new();
            item.insert(
                "code".to_string(),
                Value::String("signed_holder_requires_3d_stock".to_string()),
            );
            item.insert("tool_id".to_string(), Value::String(tool.tool_id.clone()));
            item.insert(
                "event_id".to_string(),
                Value::String(event.event_id.clone()),
            );
            item.insert(
                "detail".to_string(),
                Value::String(format!(
                    "Tool {label} has a signed holder. It needs brep_3d stock to check both bore walls."
                )),
            );
            issues.push(item);
        }
    }
    issues
}

// py: lathe_cam/turning_solid_replay.py::replay_axisymmetric @ 5b166919c157
pub fn replay_axisymmetric(
    stream: &MotionStream,
    stock: &TopoDS_Shape,
    tools: &IndexMap<String, ToolContract>,
    protected: Option<&TopoDS_Shape>,
    fixtures: &[&TopoDS_Shape],
    require_holders: bool,
) -> RegionReplayResult {
    // Fail closed for signed holders before source or NC replay in RZ stock.
    let issues = rz_holder_issues(stream, tools);
    if !issues.is_empty() {
        let mut report = JsonMap::new();
        report.insert("ok".to_string(), Value::Bool(false));
        report.insert(
            "status".to_string(),
            Value::String("unsupported".to_string()),
        );
        report.insert("events".to_string(), Value::Array(Vec::new()));
        report.insert(
            "issues".to_string(),
            Value::Array(issues.into_iter().map(Value::Object).collect()),
        );
        return RegionReplayResult {
            report,
            shape: stock.clone(),
        };
    }
    region_replay::replay(stream, stock, tools, protected, fixtures, require_holders)
}

// py: lathe_cam/turning_solid_replay.py::holder_occupancy @ 969d96b06e83
pub fn holder_occupancy(
    polygon: &[(f64, f64)],
    a: (f64, f64),
    b: (f64, f64),
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
    radial: (f64, f64, f64),
) -> ScResult<TopoDS_Shape> {
    // Revolve both halves of a shank section that can cross the axis.
    //
    // Reflect the negative half after clipping. Never discard an opposite-wall
    // contact. Cutter qualification remains separate from holder occupancy.
    let sec = holder_section(polygon, a, b)?;
    revolve_section(&sec, origin, axis, radial)
}

// py: lathe_cam/turning_solid_replay.py::holder_section @ 4700625ccfdb
pub fn holder_section(
    polygon: &[(f64, f64)],
    a: (f64, f64),
    b: (f64, f64),
) -> ScResult<TopoDS_Shape> {
    // The (Z, R >= 0) meridian section that holder_occupancy revolves.
    //
    // A convex outline sweeps as the hull of its start and end positions. A stepped outline (a tap neck under a wide
    // tap holder, step-classifier#221) is not convex: its hull would fill the step and meet the bore wall above the
    // neck. Each triangle of the outline sweeps as its hull; the section is their union.
    let pieces = _convex_pieces(polygon);
    if pieces.len() == 1 {
        return _hull_section(&pieces[0], a, b);
    }
    let mut sections: Vec<TopoDS_Shape> = Vec::with_capacity(pieces.len());
    for piece in &pieces {
        sections.push(_hull_section(piece, a, b)?);
    }
    let mut iter = sections.into_iter();
    let mut merged = iter.next().unwrap();
    for section in iter {
        merged = boolean("fuse", &merged, &section)?;
    }
    let mut united = ShapeUpgrade_UnifySameDomain::new(&merged, true, true, false)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    united
        .Build()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    united
        .Shape()
        .map_err(|e| ScError::custom("OccError", e.to_string()))
}

// py: lathe_cam/turning_solid_replay.py::_convex_pieces @ c7e733b3c901
pub fn _convex_pieces(polygon: &[(f64, f64)]) -> Vec<Vec<(f64, f64)>> {
    // The outline itself when it is convex, else its triangles (ear clipping of the simple outline).
    let mut points: Vec<(f64, f64)> = Vec::new();
    for &p in polygon {
        if points
            .last()
            .is_none_or(|last| (p.0 - last.0).abs() > 1e-12 || (p.1 - last.1).abs() > 1e-12)
        {
            points.push(p);
        }
    }
    if points.len() > 1
        && (points[0].0 - points.last().unwrap().0).abs() <= 1e-12
        && (points[0].1 - points.last().unwrap().1).abs() <= 1e-12
    {
        points.pop();
    }
    let cross = |o: (f64, f64), p: (f64, f64), q: (f64, f64)| -> f64 {
        (p.0 - o.0) * (q.1 - o.1) - (p.1 - o.1) * (q.0 - o.0)
    };
    // Drop collinear vertices; they make no ear and no turn.
    let mut changed = true;
    while changed && points.len() > 3 {
        changed = false;
        let n = points.len();
        for i in 0..n {
            if cross(points[(i + n - 1) % n], points[i], points[(i + 1) % n]).abs() <= 1e-12 {
                points.remove(i);
                changed = true;
                break;
            }
        }
    }
    let n = points.len();
    let turns: Vec<f64> = (0..n)
        .map(|i| cross(points[(i + n - 1) % n], points[i], points[(i + 1) % n]))
        .collect();
    if points.len() <= 3 || turns.iter().all(|&t| t > 0.0) || turns.iter().all(|&t| t < 0.0) {
        return vec![polygon.to_vec()];
    }
    let signed_area2 = py_sum_f64(
        (0..n).map(|i| {
            let p = points[i];
            let q = points[(i + 1) % n];
            p.0 * q.1 - q.0 * p.1
        }),
        0.0,
    );
    let sign = if signed_area2 > 0.0 { 1.0 } else { -1.0 };
    let mut remaining = points;
    let mut triangles: Vec<Vec<(f64, f64)>> = Vec::new();
    while remaining.len() > 3 {
        let len = remaining.len();
        let mut found_ear = false;
        for i in 0..len {
            let o = remaining[(i + len - 1) % len];
            let p = remaining[i];
            let q = remaining[(i + 1) % len];
            if sign * cross(o, p, q) <= 1e-12 {
                continue;
            }
            let has_inside = remaining.iter().any(|&r| {
                r != o
                    && r != p
                    && r != q
                    && sign * cross(o, p, r) >= 0.0
                    && sign * cross(p, q, r) >= 0.0
                    && sign * cross(q, o, r) >= 0.0
            });
            if has_inside {
                continue;
            }
            triangles.push(vec![o, p, q]);
            remaining.remove(i);
            found_ear = true;
            break;
        }
        if !found_ear {
            // Not a simple outline: keep the conservative hull of the whole outline.
            return vec![polygon.to_vec()];
        }
    }
    triangles.push(remaining);
    triangles
}

// py: lathe_cam/turning_solid_replay.py::_hull_section @ 109ee1ff6a8e
pub fn _hull_section(
    polygon: &[(f64, f64)],
    a: (f64, f64),
    b: (f64, f64),
) -> ScResult<TopoDS_Shape> {
    let mut shifted: Vec<(f64, f64)> = Vec::with_capacity(polygon.len() * 2);
    for &p in polygon {
        for q in [a, b] {
            shifted.push((p.0 + q.0, p.1 + q.1));
        }
    }
    let points = hull(&shifted);
    let mut halves: Vec<TopoDS_Shape> = Vec::new();
    let n = points.len();
    for sign in [1.0_f64, -1.0_f64] {
        let mut half: Vec<(f64, f64)> = Vec::new();
        for i in 0..n {
            let start = points[i];
            let end = points[(i + 1) % n];
            if sign * start.1 >= 0.0 {
                half.push((start.0, sign * start.1));
            }
            if start.1 * end.1 < 0.0 {
                let fraction = -start.1 / (end.1 - start.1);
                half.push((start.0 + fraction * (end.0 - start.0), 0.0));
            }
        }
        let max_r = half.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
        if half.len() >= 3 && max_r > 1e-10 {
            halves.push(face(&half)?);
        }
    }
    if halves.is_empty() {
        return Err(ScError::ValueError(
            "signed turning section has no finite occupancy".to_string(),
        ));
    }
    // Unite the meridian faces before the revolution. A union of revolved
    // coincident solids creates artificial contact shells at the axis.
    if halves.len() == 1 {
        Ok(halves.into_iter().next().unwrap())
    } else {
        boolean("fuse", &halves[0], &halves[1])
    }
}

// py: lathe_cam/turning_solid_replay.py::replay @ d6c07912693e
#[allow(clippy::too_many_arguments)]
pub fn replay(
    stream: &MotionStream,
    stock: &TopoDS_Shape,
    tools: &IndexMap<String, ToolContract>,
    protected: Option<&TopoDS_Shape>,
    fixtures: &[&TopoDS_Shape],
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
    radial: (f64, f64, f64),
) -> SolidReplayResult {
    // Solids of revolution: the same checks on the meridian sections (step-classifier#52).
    // None means the 2D path cannot decide; this 3D replay then decides as before.
    if let Some(fast) = meridian_replay::replay(
        stream, stock, tools, protected, fixtures, origin, axis, radial,
    ) {
        return fast;
    }
    let mut current = stock.clone();
    let mut position = stream.initial_position.clone();
    let mut history: Vec<JsonMap<String, Value>> = Vec::new();
    let mut cleared: BTreeSet<(
        Option<String>,
        ((PyFloat, PyFloat), (PyFloat, PyFloat)),
        String,
        Vec<(String, Option<PyFloat>)>,
    )> = BTreeSet::new();

    let occupancy = |polygon: &[(f64, f64)],
                     a: (f64, f64),
                     b: (f64, f64),
                     tool: &ToolContract,
                     event: &MotionEvent|
     -> ScResult<TopoDS_Shape> {
        if matches!(event.kind.as_str(), "arc_cw" | "arc_ccw") {
            let reflect = matches!(tool.role.as_deref(), Some("bore" | "groove_internal"));
            let section = positive_radius_section(&sweep_arc_polygon(polygon, event)?, reflect)?;
            return revolve_section(&section, origin, axis, radial);
        }
        let sec = sweep_polygon(polygon, a, b, Some(tool))?;
        revolve_section(&sec, origin, axis, radial)
    };
    let empty = |shape: &TopoDS_Shape, obstacle: &TopoDS_Shape| -> ScResult<()> {
        let (nominal, error) = volume(&boolean("common", shape, obstacle)?)?;
        if nominal + error > 1e-6 {
            return Err(ScError::ValueError(
                if nominal - error > 1e-6 {
                    "turning collision"
                } else {
                    "turning contact unresolved"
                }
                .to_string(),
            ));
        }
        Ok(())
    };

    let mut phase = "motion contract";
    let mut current_event_id: Option<String> = None;

    let run: ScResult<()> = (|| {
        if stream.current_identity()? != stream.content_sha256 {
            return Err(ScError::ValueError("motion identity changed".to_string()));
        }
        for event in &stream.events {
            current_event_id = Some(event.event_id.clone());
            if event.kind == "dwell" {
                let tool_id = event
                    .tool_id
                    .as_deref()
                    .ok_or_else(|| ScError::KeyError("tool_id".to_string()))?;
                let tool = tools
                    .get(tool_id)
                    .ok_or_else(|| ScError::KeyError(tool_id.to_string()))?;
                if tool.role.as_deref() == Some("form_knurl") {
                    let seconds = event.parameters.get("seconds");
                    if !known(seconds)
                        || !seconds.is_some_and(|s| finite(&s.value))
                        || seconds
                            .and_then(|s| s.value.as_f64())
                            .is_none_or(|v| v <= 0.0)
                    {
                        return Err(ScError::ValueError(
                            "positive knurl dwell required".to_string(),
                        ));
                    }
                    let mut h = JsonMap::new();
                    h.insert(
                        "event_id".to_string(),
                        Value::String(event.event_id.clone()),
                    );
                    h.insert("status".to_string(), Value::String("passed".to_string()));
                    history.push(h);
                    continue;
                }
            }
            let kind_ok = matches!(
                event.kind.as_str(),
                "rapid" | "linear" | "arc_cw" | "arc_ccw"
            );
            if !kind_ok || event.start != position || event.end.is_none() {
                return Err(ScError::ValueError(
                    "full-revolution linear turning motion required".to_string(),
                ));
            }
            let start_pt = event.start.as_ref().unwrap();
            let end_pt = event.end.as_ref().unwrap();
            let start_keys_ok = start_pt.linear_mm.len() == 2
                && start_pt.linear_mm.contains_key("Z")
                && start_pt.linear_mm.contains_key("R");
            let end_keys_ok = end_pt.linear_mm.len() == 2
                && end_pt.linear_mm.contains_key("Z")
                && end_pt.linear_mm.contains_key("R");
            if start_pt.frame_id != end_pt.frame_id
                || event.synchronization.is_some()
                || !start_pt.rotary_deg.is_empty()
                || !end_pt.rotary_deg.is_empty()
                || !start_keys_ok
                || !end_keys_ok
            {
                return Err(ScError::ValueError(
                    "full-revolution linear turning motion required".to_string(),
                ));
            }
            let (Some(az), Some(ar), Some(bz), Some(br)) = (
                start_pt.linear_mm["Z"],
                start_pt.linear_mm["R"],
                end_pt.linear_mm["Z"],
                end_pt.linear_mm["R"],
            ) else {
                return Err(ScError::ValueError(
                    "nonfinite turning position".to_string(),
                ));
            };
            let a = (az, ar);
            let b = (bz, br);
            if ![a.0, a.1, b.0, b.1].iter().all(|&x| finite_f64(x)) {
                return Err(ScError::ValueError(
                    "nonfinite turning position".to_string(),
                ));
            }
            let tool_id = event
                .tool_id
                .as_deref()
                .ok_or_else(|| ScError::KeyError("tool_id".to_string()))?;
            let tool = tools
                .get(tool_id)
                .ok_or_else(|| ScError::KeyError(tool_id.to_string()))?;
            let cutter = if circular_nose_radius(tool)?.is_some()
                || rounded_insert_geometry(tool)?.is_some()
            {
                let section = positive_radius_section(&sweep_cutting_tool(tool, event)?, true)?;
                revolve_section(&section, origin, axis, radial)?
            } else {
                occupancy(&cutting_polygon(tool)?, a, b, tool, event)?
            };
            let holder = tool.noncutting.parameters.get("holder_zr_mm");
            if !known(holder) {
                return Err(ScError::ValueError("turning holder unknown".to_string()));
            }
            let holder_poly = parse_holder_polygon(&holder.unwrap().value)?;
            let housing = if matches!(event.kind.as_str(), "arc_cw" | "arc_ccw") {
                let section =
                    positive_radius_section(&sweep_arc_polygon(&holder_poly, event)?, true)?;
                revolve_section(&section, origin, axis, radial)?
            } else {
                holder_occupancy(&holder_poly, a, b, origin, axis, radial)?
            };
            phase = "holder against stock or fixture";
            empty(&housing, &current)?;
            for obstacle in fixtures {
                empty(&housing, obstacle)?;
            }
            phase = "cutter against fixture";
            for obstacle in fixtures {
                empty(&cutter, obstacle)?;
            }
            if event.kind == "rapid" {
                phase = "rapid cutter against stock";
                empty(&cutter, &current)?;
            } else {
                if event.feed.mode != "per_revolution"
                    || !event.feed.value.is_some_and(|v| finite_f64(v) && v > 0.0)
                    || !event.spindle_rpm.is_some_and(|v| finite_f64(v) && v > 0.0)
                {
                    return Err(ScError::ValueError(
                        "turning cutting data unknown".to_string(),
                    ));
                }
                if let Some(prot) = protected {
                    phase = "cutter against source part";
                    empty(&cutter, prot)?;
                }
                let ka = (PyFloat(a.0), PyFloat(a.1));
                let kb = (PyFloat(b.0), PyFloat(b.1));
                let sorted_pair = if ka <= kb { (ka, kb) } else { (kb, ka) };
                let mut arc_items: Vec<(String, Option<PyFloat>)> = event
                    .arc_center_offset_mm
                    .iter()
                    .map(|(k, v)| (k.clone(), v.map(PyFloat)))
                    .collect();
                arc_items.sort();
                let signature = (
                    event.tool_id.clone(),
                    sorted_pair,
                    event.kind.clone(),
                    arc_items,
                );
                if !cleared.contains(&signature) && tool.role.as_deref() != Some("form_knurl") {
                    phase = "stock cut";
                    current = conserving_cut(&current, &cutter)?;
                    cleared.insert(signature);
                }
            }
            let mut h = JsonMap::new();
            h.insert(
                "event_id".to_string(),
                Value::String(event.event_id.clone()),
            );
            h.insert("status".to_string(), Value::String("passed".to_string()));
            history.push(h);
            position = event.end.clone();
        }
        Ok(())
    })();

    match run {
        Ok(()) => {
            let mut report = JsonMap::new();
            report.insert("ok".to_string(), Value::Bool(true));
            report.insert("status".to_string(), Value::String("passed".to_string()));
            report.insert(
                "events".to_string(),
                Value::Array(history.into_iter().map(Value::Object).collect()),
            );
            report.insert("issues".to_string(), Value::Array(Vec::new()));
            report.insert(
                "scope".to_string(),
                Value::String("finite_full_revolution_cutter_on_actual_3d_stock".to_string()),
            );
            report.insert("physical_machine_ready".to_string(), Value::Bool(false));
            SolidReplayResult {
                report,
                shape: current,
            }
        }
        Err(exc) => {
            let detail = match &exc {
                ScError::ValueError(m)
                | ScError::RuntimeError(m)
                | ScError::KeyError(m)
                | ScError::TypeError(m) => m.clone(),
                ScError::Custom { kind, message } if kind == "OccError" => message.clone(),
                other => other.to_string(),
            };
            let mut issue = JsonMap::new();
            issue.insert(
                "code".to_string(),
                Value::String("solid_turning_replay_blocked".to_string()),
            );
            issue.insert("detail".to_string(), Value::String(detail));
            issue.insert(
                "event_id".to_string(),
                current_event_id.map(Value::String).unwrap_or(Value::Null),
            );
            issue.insert("check".to_string(), Value::String(phase.to_string()));
            let mut report = JsonMap::new();
            report.insert("ok".to_string(), Value::Bool(false));
            report.insert(
                "status".to_string(),
                Value::String("unresolved".to_string()),
            );
            report.insert(
                "events".to_string(),
                Value::Array(history.into_iter().map(Value::Object).collect()),
            );
            report.insert(
                "issues".to_string(),
                Value::Array(vec![Value::Object(issue)]),
            );
            SolidReplayResult {
                report,
                shape: current,
            }
        }
    }
}
