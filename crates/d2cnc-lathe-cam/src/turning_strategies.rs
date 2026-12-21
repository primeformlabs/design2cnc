//! Finite-tool turning paths authored directly in common radius/Z motion.
//!
//! All paths are candidates until chronological cutter/holder replay passes. Inputs
//! are explicit dimensions and cutting data; no catalogue label establishes a body.
//! Ported 1:1 from `lathe_cam/turning_strategies.py`.

use std::f64::consts::PI;

use sc_py::{
    py_ceil, py_format, py_min_by_key, py_mod_f64, py_sort_by_key, py_sum_f64, IndexMap, JsonMap,
    PyFloat, PyFormatValue, ScError, ScResult, Value,
};

use crate::axial_holes::qualified_centre_polygon;
use crate::cam_resources::{
    declared, finite, finite_f64, DeclaredValue, FeedContract, MotionEvent, MotionPoint,
    MotionStream, SourceRecord, ToolContract,
};
use crate::drill_cycles::{peck_schedule, DEEP_HOLE_DIAMETERS, PECK_REENTRY_CLEARANCE_MM};
use crate::teaching_replay::hull;
use crate::tooling::known;
use crate::turning_arcs::{angle_splits, circular_nose_radius, rounded_insert_geometry};

// Radial gap above the pass for a plunge or retract at an inner window limit.
pub const WINDOW_GAP_MM: f64 = 0.5;

pub type TurningMove = (String, (f64, f64), Option<IndexMap<String, Option<f64>>>);

#[derive(Debug, Clone)]
pub struct PlanProfileOptions {
    pub frame_id: String,
    pub stock_axial_mm: Option<f64>,
    pub finish_allowance_mm: f64,
    pub conservative_open_ends: bool,
    pub reverse_traversal: bool,
    pub arc: Option<JsonMap<String, Value>>,
    pub conservative_axial_limits_mm: Option<(f64, f64)>,
    pub finish_only: bool,
    pub axial_finish_allowance_mm: f64,
    pub finish_stock_allowance_mm: Option<f64>,
    pub end_wall_stock_leave_mm: Option<f64>,
    pub axial_windows_mm: Option<Vec<(f64, f64)>>,
    pub semi_finish: bool,
    pub concave_neighbours_zr: Option<(Option<(f64, f64)>, Option<(f64, f64)>)>,
    pub exit_forward: bool,
    pub accepted_concave_nose_radius_mm: Option<f64>,
}

impl Default for PlanProfileOptions {
    fn default() -> Self {
        Self {
            frame_id: "original_spindle".to_string(),
            stock_axial_mm: None,
            finish_allowance_mm: 0.0,
            conservative_open_ends: false,
            reverse_traversal: false,
            arc: None,
            conservative_axial_limits_mm: None,
            finish_only: false,
            axial_finish_allowance_mm: 0.0,
            finish_stock_allowance_mm: None,
            end_wall_stock_leave_mm: None,
            axial_windows_mm: None,
            semi_finish: false,
            concave_neighbours_zr: None,
            exit_forward: false,
            accepted_concave_nose_radius_mm: None,
        }
    }
}

fn dist2(a: (f64, f64), b: (f64, f64)) -> f64 {
    sc_py::py_hypot(a.0 - b.0, a.1 - b.1)
}

fn val_f64_req(m: &JsonMap<String, Value>, key: &str) -> ScResult<f64> {
    m.get(key)
        .and_then(Value::as_f64)
        .ok_or_else(|| ScError::KeyError(key.to_string()))
}

// py: lathe_cam/turning_strategies.py::cutting_polygon @ 4e365844b55a
pub fn cutting_polygon(tool: &ToolContract) -> ScResult<Vec<(f64, f64)>> {
    if let Some(radius) = circular_nose_radius(tool)? {
        // Circumscribed support for conservative linear roughing only. Replay
        // always uses the exact circle declared in the tool contract.
        return Ok(vec![
            (-radius, -radius),
            (radius, -radius),
            (radius, radius),
            (-radius, radius),
        ]);
    }
    let value = tool
        .cutting
        .parameters
        .get("cutting_polygon")
        .or_else(|| tool.cutting.parameters.get("profile_zr_mm"));
    if !matches!(
        tool.cutting.representation.as_str(),
        "polygon_zr" | "rounded_polygon_zr"
    ) || !known(value)
    {
        return Err(ScError::ValueError(
            "explicit finite polygon cutter required".to_string(),
        ));
    }
    let arr = value
        .unwrap()
        .value
        .as_array()
        .ok_or_else(|| ScError::ValueError("invalid finite cutting polygon".to_string()))?;
    let mut points: Vec<(f64, f64)> = Vec::with_capacity(arr.len());
    for pv in arr {
        let Some(pair) = pv.as_array() else {
            return Err(ScError::ValueError(
                "invalid finite cutting polygon".to_string(),
            ));
        };
        if pair.len() != 2 || !pair.iter().all(finite) {
            return Err(ScError::ValueError(
                "invalid finite cutting polygon".to_string(),
            ));
        }
        points.push((pair[0].as_f64().unwrap(), pair[1].as_f64().unwrap()));
    }
    if points.len() < 3 {
        return Err(ScError::ValueError(
            "invalid finite cutting polygon".to_string(),
        ));
    }
    let convex = hull(&points);
    let area = |poly: &[(f64, f64)]| -> f64 {
        let n = poly.len();
        if n == 0 {
            return 0.0;
        }
        let s = py_sum_f64(
            (0..n).map(|i| {
                let a = poly[i];
                let b = poly[(i + 1) % n];
                a.0 * b.1 - a.1 * b.0
            }),
            0.0,
        );
        s.abs() / 2.0
    };
    if area(&points) <= 1e-10 || (area(&points) - area(&convex)).abs() > 1e-9 {
        if !qualified_centre_polygon(tool, &points) {
            return Err(ScError::ValueError(
                "nonconvex cutter requires a qualified sweep".to_string(),
            ));
        }
    }
    Ok(points)
}

// py: lathe_cam/turning_strategies.py::_stream @ 7777fcadff5f
#[allow(clippy::too_many_arguments)]
pub fn _stream(
    points: &[TurningMove],
    operation: &str,
    tool: &ToolContract,
    setup_id: &str,
    frame_id: &str,
    feed: f64,
    rpm: f64,
    initial: (f64, f64),
) -> ScResult<MotionStream> {
    if !finite_f64(feed) || feed <= 0.0 || !finite_f64(rpm) || rpm <= 0.0 {
        return Err(ScError::ValueError(
            "positive explicit cutting feed and RPM required".to_string(),
        ));
    }
    let mut events: Vec<MotionEvent> = Vec::new();
    let make_point = |mut p: (f64, f64)| -> ScResult<MotionPoint> {
        if finite_f64(p.1) && (-1e-9..0.0).contains(&p.1) {
            p = (p.0, 0.0);
        }
        if !finite_f64(p.0) || !finite_f64(p.1) {
            return Err(ScError::ValueError(
                "finite radius coordinates required".to_string(),
            ));
        }
        let mut linear_mm = IndexMap::new();
        linear_mm.insert("Z".to_string(), Some(p.0));
        linear_mm.insert("R".to_string(), Some(p.1));
        Ok(MotionPoint {
            frame_id: frame_id.to_string(),
            linear_mm,
            rotary_deg: IndexMap::new(),
            spindle_phase_deg: None,
        })
    };
    let mut start = make_point(initial)?;
    let first = start.clone();
    let posted = |value: &MotionPoint| -> String {
        // Teaching NC writes diameter and Z to nine decimals. A shorter move is
        // the same posted block, so the interpreter cannot return it.
        let r = value.linear_mm["R"].unwrap_or(0.0);
        let z = value.linear_mm["Z"].unwrap_or(0.0);
        format!("{:.9} {:.9}", 2.0 * r, z)
    };
    let ref_point = tool
        .reference_point
        .value
        .as_str()
        .unwrap_or("unresolved")
        .to_string();
    for (i, (kind, end, arc)) in points.iter().enumerate() {
        let mut target = make_point(*end)?;
        // Offsets can leave a pure radial move with a last-digit Z difference.
        // Keep it radial so an axis crossing is recognised as one.
        let sz = start.linear_mm["Z"].unwrap();
        let tz = target.linear_mm["Z"].unwrap();
        if (tz - sz).abs() <= 1e-9 {
            let mut linear_mm = IndexMap::new();
            linear_mm.insert("Z".to_string(), Some(sz));
            linear_mm.insert("R".to_string(), target.linear_mm["R"]);
            target = MotionPoint {
                frame_id: frame_id.to_string(),
                linear_mm,
                rotary_deg: IndexMap::new(),
                spindle_phase_deg: None,
            };
        }
        if target == start || posted(&target) == posted(&start) {
            continue;
        }
        let sr = start.linear_mm["R"].unwrap();
        let tr = target.linear_mm["R"].unwrap();
        let crossing =
            kind == "linear" && sr * tr < 0.0 && start.linear_mm["Z"] == target.linear_mm["Z"];
        let mut parameters: IndexMap<String, DeclaredValue> = IndexMap::new();
        if crossing {
            parameters.insert(
                "axis_crossing".to_string(),
                declared(
                    Some(Value::Bool(true)),
                    None,
                    Some("bounded_turning_axis_sweep"),
                    None,
                    None,
                ),
            );
        }
        events.push(MotionEvent {
            event_id: format!("{operation}:{i}"),
            kind: kind.clone(),
            operation_id: Some(operation.to_string()),
            tool_id: Some(tool.tool_id.clone()),
            setup_id: Some(setup_id.to_string()),
            start: Some(start),
            end: Some(target.clone()),
            feed: FeedContract {
                mode: "per_revolution".to_string(),
                value: Some(feed),
                unit: Some("mm/rev".to_string()),
            },
            spindle_rpm: Some(rpm),
            synchronization: None,
            reference_point: ref_point.clone(),
            compensation: DeclaredValue::default(),
            arc_center_offset_mm: arc.clone().unwrap_or_default(),
            plane: if arc.is_some() {
                Some("ZR".to_string())
            } else {
                None
            },
            requirement_ids: Vec::new(),
            source_path: String::new(),
            native_kind: None,
            parameters,
        });
        start = target;
    }
    let pts_json: Vec<Value> = points
        .iter()
        .map(|(k, end, arc)| {
            let mut item = vec![
                Value::String(k.clone()),
                Value::Array(vec![Value::from(end.0), Value::from(end.1)]),
            ];
            if let Some(a) = arc {
                let mut m = JsonMap::new();
                for (ak, av) in a {
                    m.insert(ak.clone(), av.map(Value::from).unwrap_or(Value::Null));
                }
                item.push(Value::Object(m));
            }
            Value::Array(item)
        })
        .collect();
    let mut src_map = JsonMap::new();
    src_map.insert(
        "strategy".to_string(),
        Value::String("finite_turning".to_string()),
    );
    src_map.insert("points".to_string(), Value::Array(pts_json));
    src_map.insert("feed".to_string(), Value::from(feed));
    src_map.insert("rpm".to_string(), Value::from(rpm));
    let source = SourceRecord::capture(&Value::Object(src_map), "turning_strategies");
    let mut stream = MotionStream {
        stream_id: format!("{operation}:motion"),
        events,
        source,
        native_convention: "canonical_radius_z".to_string(),
        initial_position: Some(first),
        offset_applications: 0,
        limitations: Vec::new(),
        content_sha256: String::new(),
    };
    stream.seal()?;
    Ok(stream)
}

// py: lathe_cam/turning_strategies.py::_window_entry_radius @ 7c03fce18664
pub fn _window_entry_radius(
    polygon: &[(f64, f64)],
    path: &[(f64, f64)],
    previous: Option<&[(f64, f64)]>,
    stock_radius: f64,
    approach_radius: f64,
) -> f64 {
    // The lowest radius of a rapid down at the inner limit of an OD cleanup window (step-classifier#342).
    //
    // Only the stock outside the window is cut. The part of the insert in front of the tip (in the pass direction)
    // is over the stock of the window, which this pass has not cut yet: the rapid stops 0.1 mm above that stock.
    // The stock there is at most the previous pass of the window (the same Z, along the whole insert) at its cut
    // level, else the declared stock radius. A left-hand insert lies about 9 mm in front of its tip: its rapid at
    // 0.5 mm under the previous pass went through the stock that an earlier insert left there.
    let travel = path.last().unwrap().0 - path[0].0;
    if travel.abs() < 1e-9 {
        return f64::NEG_INFINITY;
    }
    let sign = if travel > 0.0 { 1.0 } else { -1.0 };
    // The polygon part in front of the tip: its vertices there and the points where its edges cross the tip line.
    let mut ahead: Vec<(f64, f64)> = Vec::new();
    let n = polygon.len();
    for i in 0..n {
        let a = polygon[i];
        let b = polygon[(i + 1) % n];
        let da = sign * a.0;
        let db = sign * b.0;
        if da >= 0.0 {
            ahead.push(a);
        }
        if (da > 0.0) != (db > 0.0) && da != db {
            let t = da / (da - db);
            ahead.push((0.0, a.1 + t * (b.1 - a.1)));
        }
    }
    if !ahead.iter().any(|p| sign * p.0 > 1e-9) {
        return f64::NEG_INFINITY;
    }
    let reach = ahead.iter().map(|p| p.0.abs()).fold(0.0_f64, f64::max);
    let level = if let Some(prev) = previous.filter(|_| travel.abs() >= reach - 1e-9) {
        let max_prev = prev.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
        let min_poly = polygon.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
        max_prev + min_poly
    } else {
        stock_radius
    };
    let min_ahead = ahead.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
    approach_radius.min(level - min_ahead + 0.1)
}

// py: lathe_cam/turning_strategies.py::_clip_to_windows @ 42b30180a785
pub fn _clip_to_windows(path: &[(f64, f64)], windows: &[(f64, f64)]) -> Vec<Vec<(f64, f64)>> {
    // Split a polyline into its connected pieces inside the axial (Z) windows.
    let mut sorted_windows = windows.to_vec();
    py_sort_by_key(
        &mut sorted_windows,
        |&(lo, hi)| (PyFloat(lo), PyFloat(hi)),
        false,
    );
    let mut pieces: Vec<Vec<(f64, f64)>> = Vec::new();
    for (lo, hi) in sorted_windows {
        let mut piece: Vec<(f64, f64)> = Vec::new();
        for pair in path.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            let dz = b.0 - a.0;
            let (entry, exit) = if dz.abs() <= 1e-12 {
                if lo <= a.0 && a.0 <= hi {
                    (0.0, 1.0)
                } else {
                    (1.0, 0.0)
                }
            } else {
                let u0 = (lo - a.0) / dz;
                let u1 = (hi - a.0) / dz;
                let (b0, b1) = if u0 <= u1 { (u0, u1) } else { (u1, u0) };
                (0.0_f64.max(b0), 1.0_f64.min(b1))
            };
            if entry > exit {
                if piece.len() >= 2 {
                    pieces.push(piece);
                }
                piece = Vec::new();
                continue;
            }
            let start = (a.0 + entry * dz, a.1 + entry * (b.1 - a.1));
            let end = (a.0 + exit * dz, a.1 + exit * (b.1 - a.1));
            if let Some(&last) = piece.last() {
                if dist2(last, start) > 1e-10 {
                    if piece.len() >= 2 {
                        pieces.push(piece);
                    }
                    piece = Vec::new();
                }
            }
            if piece.is_empty() {
                piece.push(start);
            }
            if dist2(*piece.last().unwrap(), end) > 1e-10 {
                piece.push(end);
            }
            if exit < 1.0 {
                if piece.len() >= 2 {
                    pieces.push(piece);
                }
                piece = Vec::new();
            }
        }
        if piece.len() >= 2 {
            pieces.push(piece);
        }
    }
    pieces
}

fn push_safe_rapid_entry(
    moves: &mut Vec<TurningMove>,
    side: &str,
    initial: (f64, f64),
    target_z: f64,
    clearance_radius: f64,
) {
    let z_diff = (initial.0 - target_z).abs() > 1e-9;
    if side == "od" && z_diff && initial.1 < clearance_radius - 1e-9 {
        // Lift radially to the OD clearance radius first so the Z rapid never dips diagonally into stock.
        moves.push(("rapid".to_string(), (initial.0, clearance_radius), None));
    } else if side == "id" && z_diff && (initial.1 - clearance_radius).abs() > 1e-9 {
        // Align radially outside the bore mouth before rapiding axially into the bore.
        moves.push(("rapid".to_string(), (initial.0, clearance_radius), None));
    }
    moves.push(("rapid".to_string(), (target_z, clearance_radius), None));
}

fn push_safe_rapid_exit(
    moves: &mut Vec<TurningMove>,
    side: &str,
    clearance_radius: f64,
    initial: (f64, f64),
) {
    let last_z = moves.last().map(|(_, p, _)| p.0).unwrap_or(initial.0);
    let z_diff = (initial.0 - last_z).abs() > 1e-9;
    if side == "od" && z_diff && initial.1 < clearance_radius - 1e-9 {
        // Return axially along the OD clearance cylinder before dropping radially to `initial`.
        moves.push(("rapid".to_string(), (initial.0, clearance_radius), None));
    } else if side == "id" && z_diff && (initial.1 - clearance_radius).abs() > 1e-9 {
        // Pull axially out of the bore at bore clearance radius before moving radially to `initial`.
        moves.push(("rapid".to_string(), (initial.0, clearance_radius), None));
    }
    moves.push(("rapid".to_string(), initial, None));
}

// py: lathe_cam/turning_strategies.py::plan_profile @ f61c81cd8a2d
#[allow(clippy::too_many_arguments)]
pub fn plan_profile(
    points: &[(f64, f64)],
    side: &str,
    tool: &ToolContract,
    operation: &str,
    setup_id: &str,
    initial: (f64, f64),
    clearance_radius: f64,
    stock_radius: f64,
    mut radial_step: f64,
    feed: f64,
    rpm: f64,
    opts: &PlanProfileOptions,
) -> ScResult<MotionStream> {
    // Finite-tool contour offsets for a directed meridian profile.
    //
    // OD/ID boundaries step radially from `stock_radius`. A `radial_wall` steps
    // axially from the declared `stock_axial_mm` on the tool side of the face.
    // The boundary is directed with material to its left in (Z,R). Sharp concave
    // corners and re-entrant access are checked by actual replay, never assumed.
    // A `semi_finish` finish-only contour stops at `finish_allowance_mm` above
    // the boundary; a later finish-only pass removes that stock.
    // `concave_neighbours_zr` ([before, after], each a point or None) names the far point of a sloped
    // neighbour segment at a concave corner: that end of the contour stops where the two offset lines
    // meet, so the insert does not cut into the neighbour (a V-notch, step-classifier#186).
    // `exit_forward` (an OD cylinder pass that ends at a rising neighbour): each pass leaves its back end along +Z
    // at its exit radius to its start Z, then radially. The stock over the neighbour behind it is not cut yet (the M6
    // shank of the PT-002307 thumb screw before the Ø7.2 neck, step-classifier#298).
    if let Some(ref arc) = opts.arc {
        if opts.semi_finish {
            return Err(ScError::ValueError(
                "a semi-finish pass applies to straight contours only".to_string(),
            ));
        }
        return plan_arc_profile(
            points,
            arc,
            side,
            tool,
            operation,
            setup_id,
            initial,
            clearance_radius,
            stock_radius,
            radial_step,
            feed,
            rpm,
            opts,
        );
    }
    let polygon = cutting_polygon(tool)?;
    let circular_radius = circular_nose_radius(tool)?;
    let rounded = rounded_insert_geometry(tool)?;
    let support: Vec<(f64, f64)> = match &rounded {
        Some((core, _)) => core.clone(),
        None => polygon.clone(),
    };
    let offset_radius = rounded.as_ref().map(|(_, r)| *r).unwrap_or(0.0);
    let minimum = |normal: (f64, f64)| -> f64 {
        if let Some(cr) = circular_radius {
            return -cr;
        }
        support
            .iter()
            .map(|p| normal.0 * p.0 + normal.1 * p.1)
            .fold(f64::INFINITY, f64::min)
            - offset_radius
    };
    let mut leave = opts.finish_allowance_mm;
    if !matches!(side, "od" | "id" | "radial_wall")
        || points.len() < 2
        || !finite_f64(radial_step)
        || radial_step <= 0.0
    {
        return Err(ScError::ValueError(
            "invalid turning profile or radial increment".to_string(),
        ));
    }
    if !finite_f64(leave) || leave < 0.0 {
        return Err(ScError::ValueError(
            "finish allowance must be finite and nonnegative".to_string(),
        ));
    }
    if !finite_f64(opts.axial_finish_allowance_mm) || opts.axial_finish_allowance_mm < 0.0 {
        return Err(ScError::ValueError(
            "axial finish allowance must be finite and nonnegative".to_string(),
        ));
    }
    if let Some(fsa) = opts.finish_stock_allowance_mm {
        if !finite_f64(fsa) || fsa < 0.0 {
            return Err(ScError::ValueError(
                "incoming finish stock allowance must be finite and nonnegative".to_string(),
            ));
        }
    }
    let limit = tool.limits.get("maximum_doc");
    if known(limit) {
        let lv = limit.unwrap().value.as_f64();
        if !limit.is_some_and(|l| finite(&l.value)) || lv.is_none_or(|v| v <= 0.0) {
            return Err(ScError::ValueError(
                "positive finite tool depth limit required".to_string(),
            ));
        }
        radial_step = radial_step.min(lv.unwrap());
    }
    if points.iter().any(|p| !finite_f64(p.0) || !finite_f64(p.1)) {
        return Err(ScError::ValueError("invalid profile point".to_string()));
    }
    let offset_line = |a: (f64, f64), b: (f64, f64)| -> ScResult<((f64, f64), ((f64, f64), f64))> {
        let dz = b.0 - a.0;
        let dr = b.1 - a.1;
        let length = sc_py::py_hypot(dz, dr);
        if length < 1e-9 {
            return Err(ScError::ValueError("duplicate profile point".to_string()));
        }
        let n = (dr / length, -dz / length);
        let h = -minimum(n);
        Ok((n, (n, n.0 * a.0 + n.1 * a.1 + h)))
    };
    let mut normals: Vec<(f64, f64)> = Vec::with_capacity(points.len() - 1);
    let mut lines: Vec<((f64, f64), f64)> = Vec::with_capacity(points.len() - 1);
    for pair in points.windows(2) {
        let (n, line) = offset_line(pair[0], pair[1])?;
        normals.push(n);
        lines.push(line);
    }
    let (before_nbr, after_nbr) = opts.concave_neighbours_zr.unwrap_or((None, None));
    if (before_nbr.is_some() || after_nbr.is_some())
        && (!matches!(side, "od" | "id") || opts.conservative_open_ends)
    {
        return Err(ScError::ValueError(
            "concave neighbour ends apply to OD or ID contour passes only".to_string(),
        ));
    }
    let ends: [Option<((f64, f64), f64)>; 2] = [
        match before_nbr {
            Some(bp) => Some(offset_line(bp, points[0])?.1),
            None => None,
        },
        match after_nbr {
            Some(ap) => Some(offset_line(*points.last().unwrap(), ap)?.1),
            None => None,
        },
    ];
    let contour = |allowance: f64| -> ScResult<Vec<(f64, f64)>> {
        let mut result: Vec<(f64, f64)> = Vec::with_capacity(points.len());
        let last_idx = points.len() - 1;
        for (i, &p) in points.iter().enumerate() {
            let neighbour = if i == 0 {
                ends[0]
            } else if i == last_idx {
                ends[1]
            } else {
                None
            };
            if (i == 0 || i == last_idx) && neighbour.is_none() {
                let (n, c) = if i == 0 {
                    lines[0]
                } else {
                    *lines.last().unwrap()
                };
                let d = c + allowance - n.0 * p.0 - n.1 * p.1;
                result.push((p.0 + d * n.0, p.1 + d * n.1));
            } else {
                let ((a, mut ca), (b, mut cb)) = match neighbour {
                    None => (lines[i - 1], lines[i]),
                    Some(nb) => {
                        if i == 0 {
                            (nb, lines[0])
                        } else {
                            (*lines.last().unwrap(), nb)
                        }
                    }
                };
                ca += allowance;
                cb += allowance;
                let det = a.0 * b.1 - a.1 * b.0;
                if det.abs() < 1e-10 {
                    if a.0 * b.0 + a.1 * b.1 < 0.0 {
                        return Err(ScError::ValueError(
                            "profile reversal requires separate access".to_string(),
                        ));
                    }
                    let d = ca - a.0 * p.0 - a.1 * p.1;
                    result.push((p.0 + d * a.0, p.1 + d * a.1));
                } else {
                    result.push(((ca * b.1 - cb * a.1) / det, (a.0 * cb - b.0 * ca) / det));
                }
            }
        }
        Ok(result)
    };
    let mut offset = contour(0.0)?;
    let sign: f64;
    let mut depth: f64;
    if side == "radial_wall" {
        if leave > 0.0 {
            return Err(ScError::ValueError(
                "radial wall finish allowance is not a radial stock leave".to_string(),
            ));
        }
        let Some(stock_axial) = opts.stock_axial_mm.filter(|&v| finite_f64(v)) else {
            return Err(ScError::ValueError(
                "directed radial wall requires an explicit axial stock start".to_string(),
            ));
        };
        if normals
            .iter()
            .any(|n| n.1.abs() > 1e-8 || n.0 * normals[0].0 <= 0.0)
        {
            return Err(ScError::ValueError(
                "radial wall profile is not one directed face".to_string(),
            ));
        }
        sign = if normals[0].0 > 0.0 { 1.0 } else { -1.0 };
        let boundary_z = points[0].0;
        if points.iter().any(|p| (p.0 - boundary_z).abs() > 1e-8) {
            return Err(ScError::ValueError(
                "radial wall profile is not one directed face".to_string(),
            ));
        }
        if sign * (stock_axial - boundary_z) < -1e-8 {
            return Err(ScError::ValueError(
                "axial stock start is on the material side of the radial wall".to_string(),
            ));
        }
        // Tool thickness can place the programmed tip beyond the declared stock.
        // One finish pass still covers that stock; do not treat it as the part side.
        let contact = minimum((sign, 0.0));
        let max_d = offset
            .iter()
            .map(|p| sign * (stock_axial - p.0) - contact)
            .fold(f64::NEG_INFINITY, f64::max);
        depth = 0.0_f64.max(max_d);
        // When facing all the way to the centerline (R = 0), an angled insert flank (e.g.
        // CNMG 5-deg lead angle) recedes in +R over the axial depth of cut, leaving an uncut
        // centerline needle pip if the programmed path stops at R = 0. Extend any open R = 0
        // endpoint across centerline by the exact polygon flank recess (bounded by nose_radius_mm,
        // matching `qualify_axis_sweep`) so the full cut band clears R = 0 cleanly (d2o#2338).
        if matches!(
            tool.role.as_deref(),
            Some("face" | "od_rough" | "od_finish" | "od_profile")
        ) {
            if let Some(nr) = tool
                .cutting
                .parameters
                .get("nose_radius_mm")
                .filter(|v| known(Some(v)))
                .and_then(|v| v.value.as_f64())
                .filter(|&v| finite_f64(v) && v > 0.0)
            {
                let cut_depth = if opts.finish_only {
                    opts.finish_stock_allowance_mm.unwrap_or(depth)
                } else {
                    depth
                }
                .min(radial_step)
                .max(0.0);
                let poly_min_z = polygon.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
                let poly_max_z = polygon.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
                let (z_lo, z_hi) = if sign > 0.0 {
                    (poly_min_z, (poly_min_z + cut_depth).min(poly_max_z))
                } else {
                    ((poly_max_z - cut_depth).max(poly_min_z), poly_max_z)
                };
                let poly_r_min_at_z = |z_val: f64| -> Option<f64> {
                    let mut r_min = f64::INFINITY;
                    let n = polygon.len();
                    for k in 0..n {
                        let a = polygon[k];
                        let b = polygon[(k + 1) % n];
                        if (a.0 - z_val).abs() <= 1e-12 {
                            r_min = r_min.min(a.1);
                        }
                        if (b.0 - z_val).abs() <= 1e-12 {
                            r_min = r_min.min(b.1);
                        }
                        if (a.0 < z_val && b.0 > z_val) || (b.0 < z_val && a.0 > z_val) {
                            let t = (z_val - a.0) / (b.0 - a.0);
                            r_min = r_min.min(a.1 + t * (b.1 - a.1));
                        }
                    }
                    if r_min.is_finite() {
                        Some(r_min)
                    } else {
                        None
                    }
                };
                let mut max_pip_r = 0.0_f64;
                for z_sample in [z_lo, z_hi]
                    .into_iter()
                    .chain(polygon.iter().map(|p| p.0).filter(|&z| z >= z_lo && z <= z_hi))
                {
                    if let Some(r_min) = poly_r_min_at_z(z_sample) {
                        max_pip_r = max_pip_r.max(r_min);
                    }
                }
                if max_pip_r > 1e-6 {
                    // Stay strictly within both `qualify_axis_sweep` (`-nose_radius_mm`) and the
                    // machine planning X-axis travel floor (`planning_x_min_mm = -0.2`).
                    let max_overcut = nr.min(crate::turning_axis::MAX_PARTING_OVERTRAVEL_MM - 0.01);
                    let overcut = (max_pip_r + 0.05).min(max_overcut);
                    let last_idx = points.len() - 1;
                    for idx in [0usize, last_idx] {
                        let end_nbr = if idx == 0 { ends[0] } else { ends[1] };
                        if points[idx].1 <= 1e-6 && end_nbr.is_none() {
                            offset[idx].1 = offset[idx].1.min(-overcut);
                        }
                    }
                }
            }
        }
    } else {
        // Cylinders contact along an edge, so their endpoints are already covered.
        // A taper or chamfer can contact on one vertex; extend the open ends along
        // the boundary until that vertex reaches them. Radial shift is unchanged.
        let nose_r = tool
            .cutting
            .parameters
            .get("nose_radius_mm")
            .filter(|v| known(Some(v)))
            .and_then(|v| v.value.as_f64())
            .unwrap_or(0.0);
        let cover = |index: usize, tangent: (f64, f64)| -> (f64, f64) {
            if circular_radius.is_some() {
                return (0.0, 0.0);
            }
            let normal = normals[index];
            let projections: Vec<f64> = support
                .iter()
                .map(|p| normal.0 * p.0 + normal.1 * p.1)
                .collect();
            let lim = projections.iter().copied().fold(f64::INFINITY, f64::min);
            // A nose-centred insert whose discretized nose arc is tangent to `normal`
            // already contacts the segment at the exact foot `-nose_r * normal` (projection 0
            // along `tangent`); do not slide it by polygon-sampling phase jitter.
            if nose_r > 1e-6 && (-lim - nose_r).abs() <= (nose_r * 0.01).max(1e-3) {
                let on_nose = support
                    .iter()
                    .zip(projections.iter())
                    .filter(|(_, &v)| (v - lim).abs() <= 1e-12)
                    .all(|(p, _)| (sc_py::py_hypot(p.0, p.1) - nose_r).abs() <= (nose_r * 0.01).max(1e-3));
                if on_nose {
                    return (0.0, 0.0);
                }
            }
            let along: Vec<f64> = support
                .iter()
                .zip(projections.iter())
                .filter(|(_, &v)| (v - lim).abs() <= 1e-12)
                .map(|(p, _)| p.0 * tangent.0 + p.1 * tangent.1)
                .collect();
            let min_a = along.iter().copied().fold(f64::INFINITY, f64::min);
            let max_a = along.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let back = if min_a > 0.0 {
                min_a
            } else if max_a < 0.0 {
                max_a
            } else {
                0.0
            };
            let forward = if max_a < 0.0 {
                -max_a
            } else if min_a > 0.0 {
                -min_a
            } else {
                0.0
            };
            (back, forward)
        };
        let tangent = |a: (f64, f64), b: (f64, f64)| -> (f64, f64) {
            let dz = b.0 - a.0;
            let dr = b.1 - a.1;
            let length = sc_py::py_hypot(dz, dr);
            (dz / length, dr / length)
        };
        let t0 = tangent(points[0], points[1]);
        let (back, _forward) = cover(0, t0);
        if back != 0.0 && ends[0].is_none() {
            offset[0] = (offset[0].0 - back * t0.0, offset[0].1 - back * t0.1);
        }
        let t1 = tangent(points[points.len() - 2], points[points.len() - 1]);
        let (_back, forward) = cover(normals.len() - 1, t1);
        if forward != 0.0 && ends[1].is_none() {
            let last = offset.last_mut().unwrap();
            *last = (last.0 + forward * t1.0, last.1 + forward * t1.1);
        }
        sign = if side == "od" { 1.0 } else { -1.0 };
        // DOC is measured at the cutting edge, not the programmed reference.
        // A nose-centred insert can cut below (OD) or above (ID) that reference.
        let contact = if side == "od" {
            minimum((0.0, 1.0))
        } else {
            -minimum((0.0, -1.0))
        };
        depth = offset
            .iter()
            .map(|p| sign * (stock_radius - (p.1 + contact)))
            .fold(f64::NEG_INFINITY, f64::max);
        if leave > 0.0 && depth - leave <= 1e-9 {
            return Err(ScError::ValueError(
                "finish allowance leaves no radial stock removal".to_string(),
            ));
        }
    }
    // A positive leave stops the last pass short of the boundary so a later
    // operation can finish. Zero leave keeps the existing full-depth passes.
    if opts.conservative_open_ends {
        if side != "od" || points.windows(2).any(|w| w[0].0 <= w[1].0) {
            return Err(ScError::ValueError(
                "conservative roughing requires a decreasing-Z OD profile".to_string(),
            ));
        }
        // Keep the complete insert between the source segment's axial ends.
        // Endpoint stock is deliberately retained for a separate finishing tool.
        let limits = opts
            .conservative_axial_limits_mm
            .unwrap_or((points.last().unwrap().0, points[0].0));
        if !finite_f64(limits.0) || !finite_f64(limits.1) || limits.0 >= limits.1 {
            return Err(ScError::ValueError(
                "conservative roughing requires finite source axial limits".to_string(),
            ));
        }
        let poly_min_z = polygon.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
        let poly_max_z = polygon
            .iter()
            .map(|p| p.0)
            .fold(f64::NEG_INFINITY, f64::max);
        let zmax = (-minimum((-1.0, 0.0))).max(poly_max_z);
        let zmin = minimum((1.0, 0.0)).min(poly_min_z);
        let lo = limits.0 - zmin;
        let hi = limits.1 - zmax;
        if hi <= lo {
            return Err(ScError::ValueError(
                "nominal insert cannot fit the roughing segment".to_string(),
            ));
        }
        let mut clipped: Vec<(f64, f64)> = Vec::new();
        for pair in offset.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            let dz = b.0 - a.0;
            // Polygon support changes can give the compensated path a short
            // reverse or radial join. Clip that authored segment without
            // discarding it or replacing it with an endpoint chord.
            let (entry, exit) = if dz == 0.0 {
                if !(lo <= a.0 && a.0 <= hi) {
                    continue;
                }
                (0.0, 1.0)
            } else {
                let u0 = (lo - a.0) / dz;
                let u1 = (hi - a.0) / dz;
                let (b0, b1) = if u0 <= u1 { (u0, u1) } else { (u1, u0) };
                (0.0_f64.max(b0), 1.0_f64.min(b1))
            };
            if entry > exit {
                continue;
            }
            for (index, t) in [(0usize, entry), (1usize, exit)] {
                let p = (a.0 + t * dz, a.1 + t * (b.1 - a.1));
                if index == 0 && clipped.last().is_some_and(|&last| dist2(p, last) > 1e-10) {
                    return Err(ScError::ValueError(
                        "clipped roughing profile requires separate access".to_string(),
                    ));
                }
                if clipped.last().is_none_or(|&last| dist2(p, last) > 1e-10) {
                    clipped.push(p);
                }
            }
        }
        if clipped.len() < 2 {
            return Err(ScError::ValueError(
                "nominal insert cannot fit the roughing segment".to_string(),
            ));
        }
        offset = clipped;
    } else if side == "od"
        && opts.finish_only
        && !opts.conservative_open_ends
        && points.len() >= 2
        && points[0].0 > points.last().unwrap().0 + 1e-9
    {
        if let Some((wall_z, _)) = opts.conservative_axial_limits_mm {
            if finite_f64(wall_z) {
                let poly_min_z = polygon.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
                let zmin = minimum((1.0, 0.0)).min(poly_min_z);
                // Keep the full insert polygon strictly in front of the adjacent rising wall `wall_z`.
                let lo = wall_z + 0.002 - zmin;
                let n = offset.len();
                if n >= 2 && offset[n - 1].0 < lo && offset[0].0 > lo + 1e-6 {
                    let prev = offset[n - 2];
                    let last = offset[n - 1];
                    if (prev.0 - last.0).abs() > 1e-9 && prev.0 > lo {
                        let t = (lo - prev.0) / (last.0 - prev.0);
                        offset[n - 1] = (lo, prev.1 + t * (last.1 - prev.1));
                    }
                }
            }
        }
    }
    if let Some(end_wall_leave) = opts.end_wall_stock_leave_mm {
        if side != "od"
            || points.len() != 2
            || points[0].0 <= points[1].0
            || !finite_f64(end_wall_leave)
            || end_wall_leave < 0.0
        {
            return Err(ScError::ValueError(
                "end wall stock leave requires a decreasing-Z OD segment".to_string(),
            ));
        }
        let poly_min_z = polygon.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
        let z = points[1].0 + end_wall_leave - minimum((1.0, 0.0)).min(poly_min_z);
        let (a, b) = (offset[0], offset[1]);
        if z >= a.0 - 1e-9 {
            return Err(ScError::ValueError(
                "standard insert cannot fit the OD segment before the end wall".to_string(),
            ));
        }
        offset[1] = (z, a.1 + (b.1 - a.1) * (z - a.0) / (b.0 - a.0));
    }
    if side == "radial_wall" {
        leave = opts.axial_finish_allowance_mm;
    }
    let mut span = depth - leave;
    let mut extension: Vec<(f64, f64)> = Vec::new();
    if opts.finish_only {
        if leave != 0.0 && !opts.semi_finish {
            return Err(ScError::ValueError(
                "finish-only contour must have zero final allowance".to_string(),
            ));
        }
        // Production passes declare the leave established by preceding roughing.
        // Standalone profiles use the explicit incoming stock dimension instead.
        depth = match opts.finish_stock_allowance_mm {
            None => 0.0_f64.max(depth),
            Some(v) => v,
        };
        // A parallel contour offset can create a larger radial cut on a taper.
        let min_factor = if side != "radial_wall" {
            normals
                .iter()
                .map(|n| n.1.abs())
                .filter(|&v| v > 1e-8)
                .fold(f64::INFINITY, f64::min)
        } else {
            1.0
        };
        radial_step *= if min_factor.is_finite() {
            min_factor
        } else {
            1.0
        };
        let original = contour(0.0)?;
        extension = offset
            .iter()
            .zip(original.iter())
            .map(|(a, b)| (a.0 - b.0, a.1 - b.1))
            .collect();
        span = depth;
        if opts.semi_finish {
            if side == "radial_wall" || !(0.0 < leave && leave < depth) {
                return Err(ScError::ValueError(
                    "a semi-finish pass needs an OD or ID leave below the incoming stock"
                        .to_string(),
                ));
            }
            span = depth - leave;
        }
    }
    let count = py_ceil(0.0_f64.max(span) / radial_step - 1e-10)?.max(1);
    if count > 1000 {
        return Err(ScError::ValueError(
            "turning pass budget exceeded".to_string(),
        ));
    }
    let windows: Option<Vec<(f64, f64)>> = if let Some(ref aw) = opts.axial_windows_mm {
        if side != "od" || opts.finish_only || aw.is_empty() {
            return Err(ScError::ValueError(
                "axial windows apply to OD stock passes only".to_string(),
            ));
        }
        if aw.iter().any(|&(lo, hi)| !(lo < hi)) {
            return Err(ScError::ValueError(
                "axial windows need increasing Z limits".to_string(),
            ));
        }
        Some(aw.clone())
    } else {
        None
    };

    let mut moves: Vec<TurningMove> = Vec::new();
    let min_poly_r = polygon.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
    let force_exit_forward =
        opts.exit_forward || (side == "od" && after_nbr.is_some());
    let mut emit = |path: &[(f64, f64)],
                    inner_start: bool,
                    inner_end: bool,
                    previous: Option<&[(f64, f64)]>| {
        // Each pass enters and exits through a declared clearance radius. The
        // verifier checks these paths against stock *at that point in time*.
        let mut approach_radius = clearance_radius;
        if side == "od" || (side == "radial_wall" && stock_radius > 0.0) {
            // A face pass with a declared stock radius (a core under a cleared front) rapids down to it.
            approach_radius = clearance_radius.min(stock_radius - min_poly_r + 0.1);
        }
        if moves.is_empty() {
            push_safe_rapid_entry(&mut moves, side, initial, path[0].0, clearance_radius);
        } else {
            moves.push(("rapid".to_string(), (path[0].0, clearance_radius), None));
        }
        // At an inner window limit the stock is already cleared below this
        // pass, so the tool rapids to a small gap above the pass radius.
        let mut start_radius = if inner_start {
            approach_radius.min(path[0].1 + WINDOW_GAP_MM)
        } else {
            approach_radius
        };
        let mut end_radius = if inner_end {
            approach_radius.min(path.last().unwrap().1 + WINDOW_GAP_MM)
        } else {
            approach_radius
        };
        if let Some(prev) = previous {
            // The previous OD pass entered and left at the same Z with the same insert, at feed over the full
            // column: the stock above its radius is gone there. The tool rapids to a small gap above that pass and
            // feeds only through the new stock; it leaves at feed to the same gap above the previous pass (a thin
            // insert corner leaves a sliver between two passes), then rapids (step-classifier#211: 80 passes of a
            // 40 mm deep pulley hub fed 20 mm of air each way, 1.75 h of cycle time).
            start_radius = start_radius.min(prev[0].1 + WINDOW_GAP_MM);
            end_radius = end_radius.min(prev.last().unwrap().1 + WINDOW_GAP_MM);
        }
        if inner_start && side == "od" {
            start_radius = start_radius.max(_window_entry_radius(
                &polygon,
                path,
                previous,
                stock_radius,
                approach_radius,
            ));
        }
        if start_radius != clearance_radius {
            moves.push(("rapid".to_string(), (path[0].0, start_radius), None));
        }
        moves.push(("linear".to_string(), path[0], None));
        for &p in &path[1..] {
            moves.push(("linear".to_string(), p, None));
        }
        if force_exit_forward && !inner_end && path[0].0 > path.last().unwrap().0 + 1e-9 {
            // Clear the highest point of this pass before rapiding forward along +Z away from a
            // rising shoulder or uncut neighbour stock behind the pass end.
            let max_pass_r = path
                .iter()
                .map(|p| p.1)
                .fold(f64::NEG_INFINITY, f64::max);
            let exit_r = end_radius
                .max(max_pass_r + WINDOW_GAP_MM)
                .min(clearance_radius);
            let &(end_z, end_r) = path.last().unwrap();
            let rising_shoulder = after_nbr.is_some_and(|ap| ap.1 > end_r + 1e-6)
                || (opts.exit_forward
                    && opts.finish_only
                    && !opts.conservative_open_ends
                    && opts.conservative_axial_limits_mm.is_some());
            if rising_shoulder {
                // Back off slightly in +Z and +R (45-deg pull-off, clamped strictly inside the cut
                // span) before lifting radially so the insert edge never grazes a vertical shoulder.
                let dz = 0.05_f64.min(0.5 * (path[0].0 - end_z));
                let pull_z = end_z + dz;
                let pull_r = (end_r + dz).min(exit_r);
                moves.push(("linear".to_string(), (pull_z, pull_r), None));
                if (exit_r - pull_r).abs() > 1e-9 {
                    moves.push(("linear".to_string(), (pull_z, exit_r), None));
                }
            } else {
                moves.push(("linear".to_string(), (end_z, exit_r), None));
            }
            moves.push(("rapid".to_string(), (path[0].0, exit_r), None));
            if exit_r != clearance_radius {
                moves.push(("rapid".to_string(), (path[0].0, clearance_radius), None));
            }
        } else {
            moves.push((
                "linear".to_string(),
                (path.last().unwrap().0, end_radius),
                None,
            ));
            if end_radius != clearance_radius {
                moves.push((
                    "rapid".to_string(),
                    (path.last().unwrap().0, clearance_radius),
                    None,
                ));
            }
        }
    };
    let same_z = |previous: Option<&[(f64, f64)]>, path: &[(f64, f64)]| -> bool {
        let Some(prev) = previous else {
            return false;
        };
        side == "od"
            && !opts.finish_only
            && prev.len() == path.len()
            && prev
                .iter()
                .zip(path.iter())
                .all(|(a, b)| (a.0 - b.0).abs() <= 1e-9 && a.1 >= b.1 - 1e-9)
    };

    let mut previous: Option<Vec<(f64, f64)>> = None;
    let mut pieces: Vec<Vec<(f64, f64)>> = Vec::new();
    for step in 0..count {
        let mut allowance = leave.max(depth - ((step + 1) as f64) * radial_step);
        // A pass closer than the teaching post's decimal resolution is the same
        // move as the finish pass. Emitting it makes independent NC disagree.
        if 0.0 < allowance && allowance < 1e-8 {
            allowance = leave;
        }
        let mut path: Vec<(f64, f64)> = if opts.finish_only {
            contour(allowance)?
                .into_iter()
                .zip(extension.iter())
                .map(|(p, e)| (p.0 + e.0, p.1 + e.1))
                .collect()
        } else if side == "radial_wall" {
            offset
                .iter()
                .map(|&(z, r)| (z + sign * allowance, r))
                .collect()
        } else {
            offset
                .iter()
                .map(|&(z, r)| (z, r + sign * allowance))
                .collect()
        };
        if opts.reverse_traversal {
            if side != "id" {
                return Err(ScError::ValueError(
                    "reverse traversal requires an internal profile".to_string(),
                ));
            }
            path.reverse();
        }
        let Some(ref wins) = windows else {
            let prev_arg = previous.as_deref().filter(|p| same_z(Some(p), &path));
            emit(&path, false, false, prev_arg);
            previous = Some(path);
            continue;
        };
        // Earlier roughing cleared the stock between the windows down to this
        // leave. Cut each window as its own pass; the plunge and retract at a
        // window's inner limit run through that cleared material. A window pass
        // at the same Z as the pass before it in that window also leaves at feed
        // only to that pass (as above; the wedge cleanup of a stepped band).
        let current = _clip_to_windows(&path, wins);
        for (index, piece) in current.iter().enumerate() {
            let before = if pieces.len() == current.len() {
                Some(pieces[index].as_slice())
            } else {
                None
            };
            let prev_arg = before.filter(|p| same_z(Some(p), piece));
            emit(
                piece,
                dist2(piece[0], path[0]) > 1e-9,
                dist2(*piece.last().unwrap(), *path.last().unwrap()) > 1e-9,
                prev_arg,
            );
        }
        pieces = current;
    }
    push_safe_rapid_exit(&mut moves, side, clearance_radius, initial);
    _stream(
        &moves,
        operation,
        tool,
        setup_id,
        &opts.frame_id,
        feed,
        rpm,
        initial,
    )
}

// py: lathe_cam/turning_strategies.py::plan_arc_profile @ f7debcc1e074
#[allow(clippy::too_many_arguments)]
pub fn plan_arc_profile(
    points: &[(f64, f64)],
    arc: &JsonMap<String, Value>,
    side: &str,
    tool: &ToolContract,
    operation: &str,
    setup_id: &str,
    initial: (f64, f64),
    clearance_radius: f64,
    stock_radius: f64,
    mut radial_step: f64,
    feed: f64,
    rpm: f64,
    opts: &PlanProfileOptions,
) -> ScResult<MotionStream> {
    // Linear roughing with stock leave, followed by exact finite-tool offsets.
    //
    // A polygon contacts the source at a support vertex. A rounded insert adds
    // its exact nose radius to that support. Split at support changes and join
    // along the tangent edge. Replay checks the complete insert footprint.
    let circular_radius = circular_nose_radius(tool)?;
    let polygon = cutting_polygon(tool)?;
    let rounded = rounded_insert_geometry(tool)?;
    let support: Vec<(f64, f64)> = match &rounded {
        Some((core, _)) => core.clone(),
        None => polygon,
    };
    let offset_radius = rounded
        .as_ref()
        .map(|(_, r)| *r)
        .or(circular_radius)
        .unwrap_or(0.0);
    let c_arr = arc
        .get("center_zr_mm")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("center_zr_mm".to_string()))?;
    let radius_val = arc.get("radius_mm");
    let sweep_val = arc.get("sweep_rad");
    if !matches!(side, "od" | "id")
        || points.len() < 2
        || c_arr.len() != 2
        || !c_arr.iter().all(finite)
        || !radius_val.is_some_and(finite)
        || radius_val.and_then(Value::as_f64).is_none_or(|r| r <= 0.0)
        || !sweep_val.is_some_and(finite)
    {
        return Err(ScError::ValueError("invalid exact turning arc".to_string()));
    }
    let mut c = (c_arr[0].as_f64().unwrap(), c_arr[1].as_f64().unwrap());
    let mut radius = radius_val.unwrap().as_f64().unwrap();
    let sweep = sweep_val.unwrap().as_f64().unwrap();
    let mut points_buf: Vec<(f64, f64)> = points.to_vec();
    if !(1e-10 < sweep.abs() && sweep.abs() < 2.0 * PI - 1e-8) {
        return Err(ScError::ValueError("invalid exact turning arc".to_string()));
    }
    if points_buf.iter().any(|&p| (dist2(p, c) - radius).abs() > 1e-6) {
        return Err(ScError::ValueError(
            "profile arc radius mismatch".to_string(),
        ));
    }
    let angles: Vec<f64> = points_buf
        .iter()
        .map(|p| (p.1 - c.1).atan2(p.0 - c.0))
        .collect();
    let mut increments: Vec<f64> = Vec::with_capacity(angles.len() - 1);
    for pair in angles.windows(2) {
        increments.push(py_mod_f64(pair[1] - pair[0] + PI, 2.0 * PI)? - PI);
    }
    let inc_sum = py_sum_f64(increments.iter().copied(), 0.0);
    if (inc_sum - sweep).abs() > 1e-7 || increments.iter().any(|&d| d * sweep <= 0.0) {
        return Err(ScError::ValueError(
            "profile arc direction mismatch".to_string(),
        ));
    }
    let nose = tool.cutting.parameters.get("nose_radius_mm");
    if known(nose) {
        let nv = nose.unwrap().value.as_f64();
        if !nose.is_some_and(|n| finite(&n.value)) || nv.is_none_or(|v| v < 0.0) {
            return Err(ScError::ValueError(
                "insert nose radius is invalid".to_string(),
            ));
        }
        let nose_r = nv.unwrap();
        if sweep < 0.0 && nose_r > radius + 1e-9 {
            let accepted = opts
                .accepted_concave_nose_radius_mm
                .is_some_and(|acc| finite_f64(acc) && acc >= nose_r - 1e-9);
            if accepted {
                // The engine has already accepted the larger standard insert nose radius for
                // this concave fillet (with an `internal_corner_radius` deviation). Shift the
                // arc centre outward along the angle bisector so the larger nose stays tangent
                // to both adjacent boundary tangents without gouging either wall.
                let eff_radius = offset_radius.max(nose_r);
                let theta0 = angles[0];
                let theta1 = theta0 + sweep;
                let n0 = (-theta0.cos(), -theta0.sin());
                let n1 = (-theta1.cos(), -theta1.sin());
                let denom = 1.0 + n0.0 * n1.0 + n0.1 * n1.1;
                if denom <= 1e-6 {
                    let r_fmt = py_format("g", PyFormatValue::Float(radius))?;
                    let n_fmt = py_format("g", PyFormatValue::Float(nose_r))?;
                    return Err(ScError::ValueError(format!(
                        "Concave fillet radius {r_fmt} mm is smaller than insert nose radius {n_fmt} mm."
                    )));
                }
                let dr = eff_radius - radius;
                c = (
                    c.0 + dr * (n0.0 + n1.0) / denom,
                    c.1 + dr * (n0.1 + n1.1) / denom,
                );
                radius = eff_radius;
                points_buf = angles
                    .iter()
                    .map(|&a| (c.0 + radius * a.cos(), c.1 + radius * a.sin()))
                    .collect();
            } else {
                let r_fmt = py_format("g", PyFormatValue::Float(radius))?;
                let n_fmt = py_format("g", PyFormatValue::Float(nose_r))?;
                return Err(ScError::ValueError(format!(
                    "Concave fillet radius {r_fmt} mm is smaller than insert nose radius {n_fmt} mm."
                )));
            }
        }
    }
    let points = points_buf.as_slice();
    if !finite_f64(opts.finish_allowance_mm) || opts.finish_allowance_mm < 0.0 {
        return Err(ScError::ValueError(
            "finish allowance must be finite and nonnegative".to_string(),
        ));
    }
    if !finite_f64(radial_step) || radial_step <= 0.0 {
        return Err(ScError::ValueError(
            "invalid turning profile or radial increment".to_string(),
        ));
    }
    let limit = tool.limits.get("maximum_doc");
    if known(limit) {
        let lv = limit.unwrap().value.as_f64();
        if !limit.is_some_and(|l| finite(&l.value)) || lv.is_none_or(|v| v <= 0.0) {
            return Err(ScError::ValueError(
                "positive finite tool depth limit required".to_string(),
            ));
        }
        radial_step = radial_step.min(lv.unwrap());
    }
    if let Some(fsa) = opts.finish_stock_allowance_mm {
        if !finite_f64(fsa) || fsa < 0.0 {
            return Err(ScError::ValueError(
                "incoming finish stock allowance must be finite and nonnegative".to_string(),
            ));
        }
    }
    if opts.finish_only && opts.finish_allowance_mm != 0.0 {
        return Err(ScError::ValueError(
            "finish-only contour must have zero final allowance".to_string(),
        ));
    }
    // Move the roughing boundary outward in the true normal direction. For
    // convex arcs, circumscribe its chords to retain the full normal allowance.
    let mut leave = if opts.finish_allowance_mm > 0.0 {
        opts.finish_allowance_mm
    } else {
        0.5_f64.min(radius / 4.0)
    };
    let mut matching_nose = false;
    let mut skip_tiny_concave_rough = false;
    if offset_radius != 0.0 && sweep < 0.0 {
        let margin = radius - offset_radius;
        matching_nose = margin <= 1e-9;
        if opts.finish_allowance_mm > 0.0 && leave >= margin {
            return Err(ScError::ValueError(
                "finish allowance makes the concave arc smaller than the insert nose radius"
                    .to_string(),
            ));
        }
        if !matching_nose && opts.finish_allowance_mm == 0.0 {
            if margin <= 0.25 + 1e-9 {
                skip_tiny_concave_rough = true;
            } else {
                leave = leave.min(margin / 2.0);
            }
        }
    }
    let mut rough_radius = radius + if sweep > 0.0 { leave } else { -leave };
    if rough_radius <= 0.0 {
        return Err(ScError::ValueError(
            "finish allowance consumes the concave arc radius".to_string(),
        ));
    }
    let delta = increments.iter().map(|v| v.abs()).fold(0.0_f64, f64::max);
    if sweep > 0.0 {
        rough_radius /= (delta / 2.0).cos();
    }
    let rough_points: Vec<(f64, f64)> = points
        .iter()
        .map(|p| {
            (
                c.0 + (p.0 - c.0) * rough_radius / radius,
                c.1 + (p.1 - c.1) * rough_radius / radius,
            )
        })
        .collect();
    let rough = if matching_nose
        || skip_tiny_concave_rough
        || (opts.finish_only && opts.finish_stock_allowance_mm.is_some())
    {
        // An equal-radius nose finishes this arc at a stationary centre. Any
        // positive normal roughing leave would make its cavity too small.
        // A declared finish-only pass starts from the preceding roughing leave.
        let mut src_map = JsonMap::new();
        src_map.insert("arc".to_string(), Value::Object(arc.clone()));
        src_map.insert("matching_nose".to_string(), Value::Bool(matching_nose));
        src_map.insert("finish_only".to_string(), Value::Bool(opts.finish_only));
        src_map.insert(
            "finish_stock_allowance_mm".to_string(),
            opts.finish_stock_allowance_mm
                .map(Value::from)
                .unwrap_or(Value::Null),
        );
        let mut init_lin = IndexMap::new();
        init_lin.insert("Z".to_string(), Some(initial.0));
        init_lin.insert("R".to_string(), Some(initial.1));
        let mut s = MotionStream {
            stream_id: format!("{operation}:rough"),
            events: Vec::new(),
            source: SourceRecord::capture(&Value::Object(src_map), "turning_strategies"),
            native_convention: "canonical_radius_z".to_string(),
            initial_position: Some(MotionPoint {
                frame_id: opts.frame_id.clone(),
                linear_mm: init_lin,
                rotary_deg: IndexMap::new(),
                spindle_phase_deg: None,
            }),
            offset_applications: 0,
            limitations: Vec::new(),
            content_sha256: String::new(),
        };
        s.seal()?;
        s
    } else {
        let min_z = points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
        let max_z = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
        let rough_opts = PlanProfileOptions {
            frame_id: opts.frame_id.clone(),
            reverse_traversal: opts.reverse_traversal,
            conservative_open_ends: opts.conservative_open_ends,
            conservative_axial_limits_mm: Some((min_z, max_z)),
            exit_forward: opts.exit_forward,
            ..PlanProfileOptions::default()
        };
        plan_profile(
            &rough_points,
            side,
            tool,
            operation,
            setup_id,
            initial,
            clearance_radius,
            stock_radius,
            radial_step,
            feed,
            rpm,
            &rough_opts,
        )?
    };
    if opts.finish_allowance_mm > 0.0 {
        return Ok(rough);
    }
    let start = (points[0].1 - c.1).atan2(points[0].0 - c.0);
    let mut crit_angles: Vec<f64> = Vec::new();
    let sn = support.len();
    for i in 0..sn {
        let a = support[i];
        let b = support[(i + 1) % sn];
        if dist2(a, b) > 1e-9 {
            let angle = (b.1 - a.1).atan2(b.0 - a.0) + PI / 2.0;
            crit_angles.push(angle);
            crit_angles.push(angle + PI);
        }
    }
    let splits = angle_splits(start, sweep, &crit_angles)?;
    let sign = if sweep > 0.0 { 1.0 } else { -1.0 };
    let depth = if opts.finish_only {
        opts.finish_stock_allowance_mm.unwrap_or(0.0)
    } else {
        0.0
    };
    let count = py_ceil(depth / radial_step - 1e-10)?.max(1);
    if count > 1000 {
        return Err(ScError::ValueError(
            "turning pass budget exceeded".to_string(),
        ));
    }
    let mut moves: Vec<TurningMove> = Vec::new();
    for step in 0..count {
        let allowance = 0.0_f64.max(depth - ((step + 1) as f64) * radial_step);
        let mut paths: Vec<((f64, f64), (f64, f64), (f64, f64))> = Vec::new();
        for pair in splits.windows(2) {
            let (lo, hi) = (pair[0], pair[1]);
            let middle = start + sweep * (lo + hi) / 2.0;
            // Outward normal = signed radial vector, with material on the left.
            let n = (sign * middle.cos(), sign * middle.sin());
            let vertex = *py_min_by_key(&support, |p| PyFloat(n.0 * p.0 + n.1 * p.1))
                .expect("non-empty support");
            let center = if circular_radius.is_some() {
                c
            } else {
                (c.0 - vertex.0, c.1 - vertex.1)
            };
            let mut path_radius = radius + sign * (allowance + offset_radius);
            if path_radius < -1e-9 {
                return Err(ScError::ValueError(
                    "finish allowance consumes the concave arc radius".to_string(),
                ));
            }
            path_radius = 0.0_f64.max(path_radius);
            let at = |t: f64| -> (f64, f64) {
                let theta = start + sweep * t;
                (
                    center.0 + path_radius * theta.cos(),
                    center.1 + path_radius * theta.sin(),
                )
            };
            paths.push((at(lo), at(hi), center));
        }
        // Keep a continuous arc when consecutive support intervals use the same
        // cutter vertex. Extra rounded endpoints can perturb its posted centre.
        let mut joined: Vec<((f64, f64), (f64, f64), (f64, f64))> = Vec::new();
        for (a, b, path_center) in paths {
            let first = joined.last().map(|x| x.0).unwrap_or(a);
            let first_angle = (first.1 - path_center.1).atan2(first.0 - path_center.0);
            let last_angle = (b.1 - path_center.1).atan2(b.0 - path_center.0);
            let joined_sweep = py_mod_f64(sign * (last_angle - first_angle), 2.0 * PI)?;
            if let Some(last_entry) = joined.last_mut() {
                if dist2(last_entry.2, path_center) < 1e-10
                    && dist2(last_entry.1, a) < 1e-10
                    && 1e-10 < joined_sweep
                    && joined_sweep <= PI / 2.0 + 1e-9
                {
                    last_entry.1 = b;
                    continue;
                }
            }
            joined.push((a, b, path_center));
        }
        let mut kind = if sweep > 0.0 { "arc_ccw" } else { "arc_cw" };
        let final_paths: Vec<((f64, f64), (f64, f64), (f64, f64))> = if opts.reverse_traversal {
            kind = if kind == "arc_ccw" {
                "arc_cw"
            } else {
                "arc_ccw"
            };
            joined
                .into_iter()
                .rev()
                .map(|(a, b, pc)| (b, a, pc))
                .collect()
        } else {
            joined
        };
        if moves.is_empty() {
            push_safe_rapid_entry(&mut moves, side, initial, final_paths[0].0 .0, clearance_radius);
        } else {
            moves.push((
                "rapid".to_string(),
                (final_paths[0].0 .0, clearance_radius),
                None,
            ));
        }
        moves.push(("linear".to_string(), final_paths[0].0, None));
        let arc_3dec_drift_exceeds = |a: (f64, f64),
                                      b: (f64, f64),
                                      pc: (f64, f64),
                                      is_cw: bool,
                                      max_drift: f64|
         -> bool {
            let seg_r = dist2(a, pc);
            let r_dr =
                sc_py::py_round(2.0 * b.1, 3) / 2.0 - sc_py::py_round(2.0 * a.1, 3) / 2.0;
            let r_dz = sc_py::py_round(b.0, 3) - sc_py::py_round(a.0, 3);
            let r_chord = sc_py::py_hypot(r_dr, r_dz);
            let r_rad = sc_py::py_round(seg_r, 3).abs();
            if r_rad <= 0.0 || r_chord <= 0.0 || r_chord > 2.0 * r_rad + 1e-9 {
                return true;
            }
            let h = (r_rad * r_rad - r_chord * r_chord / 4.0).max(0.0).sqrt();
            let s = if is_cw { -1.0 } else { 1.0 };
            let posted_cz = sc_py::py_round(a.0, 3) + r_dz / 2.0 - s * r_dr / r_chord * h;
            let posted_cr =
                sc_py::py_round(2.0 * a.1, 3) / 2.0 + r_dr / 2.0 + s * r_dz / r_chord * h;
            sc_py::py_hypot(posted_cz - pc.0, posted_cr - pc.1) > max_drift
        };
        let mut last = final_paths[0].0;
        for (a, b, path_center) in final_paths {
            if dist2(a, last) > 1e-9 {
                moves.push(("linear".to_string(), a, None));
            }
            if dist2(a, b) > 1e-9 {
                let seg_r = dist2(a, path_center);
                let is_cw = kind == "arc_cw";
                if sweep < 0.0
                    && seg_r > 1e-9
                    && (seg_r <= 0.055
                        || arc_3dec_drift_exceeds(a, b, path_center, is_cw, 0.0007))
                {
                    // Micro-radius concave arcs (`0 < path_radius <= 0.055 mm` or where 3-decimal
                    // G02/G03 R-word rounding drifts the centre > 0.0007 mm) are linearized with
                    // chord sagitta < 0.0002 mm. Because concave arc chords stay strictly on the
                    // air side of the circular path, this never gouges the part (d2o#2332).
                    let ang_a = (a.1 - path_center.1).atan2(a.0 - path_center.0);
                    let ang_b = (b.1 - path_center.1).atan2(b.0 - path_center.0);
                    let tau = 2.0 * PI;
                    let seg_sweep = if is_cw {
                        -((ang_a - ang_b).rem_euclid(tau))
                    } else {
                        (ang_b - ang_a).rem_euclid(tau)
                    };
                    let target_err = 0.0002_f64;
                    let max_step = 2.0 * (1.0 - (target_err / seg_r).min(0.5)).acos();
                    let n = ((seg_sweep.abs() / max_step).ceil() as usize).clamp(4, 16);
                    for k in 1..n {
                        let theta = ang_a + seg_sweep * (k as f64) / (n as f64);
                        moves.push((
                            "linear".to_string(),
                            (
                                path_center.0 + seg_r * theta.cos(),
                                path_center.1 + seg_r * theta.sin(),
                            ),
                            None,
                        ));
                    }
                    moves.push(("linear".to_string(), b, None));
                } else {
                    let mut offset_map = IndexMap::new();
                    offset_map.insert("Z".to_string(), Some(path_center.0 - a.0));
                    offset_map.insert("R".to_string(), Some(path_center.1 - a.1));
                    moves.push((kind.to_string(), b, Some(offset_map)));
                }
            }
            last = b;
        }
        let rising_od_shoulder = side == "od"
            && sweep < 0.0
            && !opts.reverse_traversal
            && points[0].0 > points[points.len() - 1].0 + 1e-6
            && points[points.len() - 1].1 > points[0].1 + 1e-6;
        if rising_od_shoulder {
            let dz = 0.05_f64.min(0.5 * (points[0].0 - points[points.len() - 1].0));
            let pull_z = last.0 + dz;
            let pull_r = (last.1 + dz).min(clearance_radius);
            moves.push(("linear".to_string(), (pull_z, pull_r), None));
            if (clearance_radius - pull_r).abs() > 1e-9 {
                moves.push(("linear".to_string(), (pull_z, clearance_radius), None));
            }
        } else {
            moves.push(("linear".to_string(), (last.0, clearance_radius), None));
        }
    }
    push_safe_rapid_exit(&mut moves, side, clearance_radius, initial);
    let finish = _stream(
        &moves,
        operation,
        tool,
        setup_id,
        &opts.frame_id,
        feed,
        rpm,
        initial,
    )?;
    let mut events = rough.events;
    for mut e in finish.events {
        e.event_id = format!("{}:finish", e.event_id);
        events.push(e);
    }
    let mut src_map = JsonMap::new();
    src_map.insert("arc".to_string(), Value::Object(arc.clone()));
    src_map.insert("rough".to_string(), Value::String(rough.content_sha256));
    src_map.insert("finish".to_string(), Value::String(finish.content_sha256));
    let mut out = MotionStream {
        stream_id: format!("{operation}:motion"),
        events,
        source: SourceRecord::capture(&Value::Object(src_map), "turning_strategies"),
        native_convention: "canonical_radius_z".to_string(),
        initial_position: rough.initial_position,
        offset_applications: 0,
        limitations: Vec::new(),
        content_sha256: String::new(),
    };
    out.seal()?;
    Ok(out)
}

// py: lathe_cam/turning_strategies.py::plan_groove @ 8f81899ac98c
#[allow(clippy::too_many_arguments)]
pub fn plan_groove(
    feature: &JsonMap<String, Value>,
    tool: &ToolContract,
    operation: &str,
    setup_id: &str,
    initial: (f64, f64),
    clearance_radius: f64,
    radial_step: f64,
    feed: f64,
    rpm: f64,
    frame_id: &str,
    stock_radius: Option<f64>,
) -> ScResult<MotionStream> {
    // Radial plunges of a groove blade. `stock_radius` (OD): the highest stock over the groove; each plunge
    // rapids down to a gap above it and feeds from there (a relief under stepped bands, not under the bar).
    let polygon = cutting_polygon(tool)?;
    let zmin = polygon.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let zmax = polygon
        .iter()
        .map(|p| p.0)
        .fold(f64::NEG_INFINITY, f64::max);
    let width = zmax - zmin;
    let feat_width = val_f64_req(feature, "width_mm")?;
    if width <= 0.0 || width > feat_width + 1e-10 {
        return Err(ScError::ValueError(
            "cutter does not fit groove width".to_string(),
        ));
    }
    let side = feature
        .get("side")
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("side".to_string()))?;
    if !matches!(side, "od" | "id") || radial_step <= 0.0 {
        return Err(ScError::ValueError(
            "invalid groove side or step".to_string(),
        ));
    }
    let sign = if side == "od" { 1.0 } else { -1.0 };
    let contact = if side == "od" {
        polygon.iter().map(|p| p.1).fold(f64::INFINITY, f64::min)
    } else {
        polygon
            .iter()
            .map(|p| p.1)
            .fold(f64::NEG_INFINITY, f64::max)
    };
    let final_r = val_f64_req(feature, "radius_mm")? - contact;
    let mut top = clearance_radius;
    if let Some(sr) = stock_radius {
        if side == "od" {
            if !finite_f64(sr) {
                return Err(ScError::ValueError(
                    "groove stock radius must be finite".to_string(),
                ));
            }
            top = clearance_radius.min(final_r.max(sr - contact + WINDOW_GAP_MM));
        }
    }
    let depth = sign * (top - final_r);
    if sign * (clearance_radius - final_r) <= 0.0 {
        return Err(ScError::ValueError(
            "groove clearance is on the wrong side".to_string(),
        ));
    }
    // A blade with rounded tip corners cuts the floor with its flat only: the next plunge moves by the flat or
    // less, or a cusp stays on the floor between two plunges (step-classifier#261). A sharp blade: flat = width.
    let floor: Vec<f64> = polygon
        .iter()
        .filter(|p| (p.1 - contact).abs() <= 1e-7)
        .map(|p| p.0)
        .collect();
    let flat = if floor.len() > 1 {
        floor.iter().copied().fold(f64::NEG_INFINITY, f64::max)
            - floor.iter().copied().fold(f64::INFINITY, f64::min)
    } else {
        width
    };
    let r_nose = tool
        .cutting
        .parameters
        .get("nose_radius_mm")
        .and_then(|d| d.value.as_f64())
        .filter(|&r| r > 0.0)
        .unwrap_or_else(|| ((width - flat) / 2.0).max(0.0));
    let rf_lo = feature
        .get("root_fillet_z0_mm")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    let rf_hi = feature
        .get("root_fillet_z1_mm")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    let delta_lo = (rf_lo - r_nose).max(0.0);
    let delta_hi = (rf_hi - r_nose).max(0.0);
    let has_fillet_roll = delta_lo > 1e-7 || delta_hi > 1e-7;
    if has_fillet_roll && width + delta_lo + delta_hi > feat_width + 1e-9 {
        return Err(ScError::ValueError(
            "cutter does not fit filleted groove width".to_string(),
        ));
    }
    let z0 = val_f64_req(feature, "z0_mm")?;
    let z1 = z0 + feat_width;
    let inner_width = (feat_width - delta_lo - delta_hi).max(width);
    let n = py_ceil((inner_width - width) / flat.max(1e-3) - 1e-9)?.max(1);
    let z_first = z0 + delta_lo - zmin;
    let stations: Vec<f64> = if (inner_width - width).abs() <= 1e-9 {
        vec![z_first]
    } else {
        (0..=n)
            .map(|i| z_first + (inner_width - width) * (i as f64) / (n as f64))
            .collect()
    };
    let steps = py_ceil(depth / radial_step)?;
    let mut moves: Vec<TurningMove> = Vec::new();
    for z in stations {
        if moves.is_empty() {
            push_safe_rapid_entry(&mut moves, side, initial, z, clearance_radius);
        } else {
            moves.push(("rapid".to_string(), (z, clearance_radius), None));
        }
        if top != clearance_radius {
            moves.push(("rapid".to_string(), (z, top), None));
        }
        for j in 1..=steps {
            moves.push((
                "linear".to_string(),
                (z, top - sign * depth.min((j as f64) * radial_step)),
                None,
            ));
        }
        moves.push(("linear".to_string(), (z, top), None));
        if top != clearance_radius {
            moves.push(("rapid".to_string(), (z, clearance_radius), None));
        }
    }

    // Finish any root fillet larger than the blade nose radius by plunging down the groove wall
    // to the fillet tangent point and rolling along the concentric quarter-circle arc of radius
    // `delta = r_fillet - r_nose` into the cleared groove floor (d2o#2352).
    let emit_fillet_arc = |moves: &mut Vec<TurningMove>,
                           a: (f64, f64),
                           b: (f64, f64),
                           pc: (f64, f64),
                           is_cw: bool| {
        let seg_r = dist2(a, pc);
        let r_dr = sc_py::py_round(2.0 * b.1, 3) / 2.0 - sc_py::py_round(2.0 * a.1, 3) / 2.0;
        let r_dz = sc_py::py_round(b.0, 3) - sc_py::py_round(a.0, 3);
        let r_chord = sc_py::py_hypot(r_dr, r_dz);
        let r_rad = sc_py::py_round(seg_r, 3).abs();
        let drift_exceeds = if r_rad <= 0.0 || r_chord <= 0.0 || r_chord > 2.0 * r_rad + 1e-9 {
            true
        } else {
            let h = (r_rad * r_rad - r_chord * r_chord / 4.0).max(0.0).sqrt();
            let s = if is_cw { -1.0 } else { 1.0 };
            let posted_cz = sc_py::py_round(a.0, 3) + r_dz / 2.0 - s * r_dr / r_chord * h;
            let posted_cr =
                sc_py::py_round(2.0 * a.1, 3) / 2.0 + r_dr / 2.0 + s * r_dz / r_chord * h;
            sc_py::py_hypot(posted_cz - pc.0, posted_cr - pc.1) > 0.0007
        };
        if seg_r <= 0.055 || drift_exceeds {
            let ang_a = (a.1 - pc.1).atan2(a.0 - pc.0);
            let ang_b = (b.1 - pc.1).atan2(b.0 - pc.0);
            let tau = 2.0 * PI;
            let seg_sweep = if is_cw {
                -((ang_a - ang_b).rem_euclid(tau))
            } else {
                (ang_b - ang_a).rem_euclid(tau)
            };
            let target_err = 0.0002_f64;
            let max_step = 2.0 * (1.0 - (target_err / seg_r).min(0.5)).acos();
            let seg_n = ((seg_sweep.abs() / max_step).ceil() as usize).clamp(4, 16);
            for k in 1..seg_n {
                let theta = ang_a + seg_sweep * (k as f64) / (seg_n as f64);
                moves.push((
                    "linear".to_string(),
                    (pc.0 + seg_r * theta.cos(), pc.1 + seg_r * theta.sin()),
                    None,
                ));
            }
            moves.push(("linear".to_string(), b, None));
        } else {
            let mut offset_map = IndexMap::new();
            offset_map.insert("Z".to_string(), Some(pc.0 - a.0));
            offset_map.insert("R".to_string(), Some(pc.1 - a.1));
            moves.push((
                if is_cw { "arc_cw" } else { "arc_ccw" }.to_string(),
                b,
                Some(offset_map),
            ));
        }
    };

    for (is_left, delta) in [(true, delta_lo), (false, delta_hi)] {
        if delta <= 1e-7 {
            continue;
        }
        let z_wall = if is_left { z0 - zmin } else { z1 - zmax };
        let z_floor = if is_left {
            z_wall + delta
        } else {
            z_wall - delta
        };
        let r_tan = final_r + sign * delta;
        let depth_tan = (sign * (top - r_tan)).max(0.0);
        let wall_steps = if depth_tan > 1e-9 {
            py_ceil(depth_tan / radial_step)?
        } else {
            0
        };
        if moves.is_empty() {
            push_safe_rapid_entry(&mut moves, side, initial, z_wall, clearance_radius);
        } else {
            moves.push(("rapid".to_string(), (z_wall, clearance_radius), None));
        }
        if top != clearance_radius {
            moves.push(("rapid".to_string(), (z_wall, top), None));
        }
        for j in 1..=wall_steps {
            moves.push((
                "linear".to_string(),
                (z_wall, top - sign * depth_tan.min((j as f64) * radial_step)),
                None,
            ));
        }
        let arc_start = (z_wall, r_tan);
        let arc_end = (z_floor, final_r);
        let arc_center = (z_floor, r_tan);
        // OD (sign > 0): left fillet sweeps PI -> 3PI/2 (CCW); right fillet sweeps 0 -> -PI/2 (CW).
        // ID (sign < 0): left fillet sweeps PI -> PI/2 (CW); right fillet sweeps 0 -> PI/2 (CCW).
        let is_cw = (sign > 0.0) != is_left;
        emit_fillet_arc(&mut moves, arc_start, arc_end, arc_center, is_cw);
        moves.push(("linear".to_string(), (z_floor, top), None));
        if top != clearance_radius {
            moves.push(("rapid".to_string(), (z_floor, clearance_radius), None));
        }
    }

    push_safe_rapid_exit(&mut moves, side, clearance_radius, initial);
    _stream(
        &moves, operation, tool, setup_id, frame_id, feed, rpm, initial,
    )
}

// py: lathe_cam/turning_strategies.py::plan_face_groove @ 311299f0d1db
#[allow(clippy::too_many_arguments)]
pub fn plan_face_groove(
    feature: &JsonMap<String, Value>,
    tool: &ToolContract,
    operation: &str,
    setup_id: &str,
    initial: (f64, f64),
    clearance_radius: f64,
    radial_step: f64,
    feed: f64,
    rpm: f64,
    frame_id: &str,
    mouth: Option<&JsonMap<String, Value>>,
) -> ScResult<MotionStream> {
    // Axial plunges of a face grooving blade into a pocket that opens to +Z (step-classifier#175).
    //
    // The polygon has the tip at Z 0 and the inner edge at R 0. The first plunge cuts the outer wall (the first-cut
    // diameter of the blade), the next ones move inward to the inner wall. Each plunge pecks `radial_step` along -Z
    // and retracts above the pocket top. `mouth` (`inner`: [face point, wall top], `outer`: [wall top, face
    // point], each or None): the edge chamfers of the pocket mouth. The inner corner of the blade then runs down the
    // inner chamfer, the outer corner down the outer chamfer (step-classifier#301).
    let polygon = cutting_polygon(tool)?;
    let min_z = polygon.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let min_r = polygon.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
    let max_r = polygon
        .iter()
        .map(|p| p.1)
        .fold(f64::NEG_INFINITY, f64::max);
    let width = max_r - min_r;
    let r_in = val_f64_req(feature, "r_in_mm")?;
    let r_out = val_f64_req(feature, "r_out_mm")?;
    if width <= 0.0 || width > r_out - r_in + 1e-9 || radial_step <= 0.0 {
        return Err(ScError::ValueError(
            "face grooving blade does not fit the pocket".to_string(),
        ));
    }
    if min_z < -1e-9 || min_r < -1e-9 {
        return Err(ScError::ValueError(
            "face grooving blade needs its tip at Z 0 and its inner edge at R 0".to_string(),
        ));
    }
    let floor = val_f64_req(feature, "z0_mm")?;
    let top = val_f64_req(feature, "z1_mm")?;
    let mut above = top + 1.0;
    if let Some(m) = mouth {
        for v in m.values() {
            if let Some(arr) = v.as_array() {
                if !arr.is_empty() {
                    let cz_max = arr
                        .iter()
                        .filter_map(|p| {
                            p.as_array().and_then(|a| a.first()).and_then(Value::as_f64)
                        })
                        .fold(f64::NEG_INFINITY, f64::max);
                    if cz_max.is_finite() {
                        above = above.max(cz_max + 0.5);
                    }
                }
            }
        }
    }
    let n = py_ceil((r_out - r_in - width) / (0.8 * width))?.max(1);
    let stations: Vec<f64> = (0..=n)
        .map(|i| r_out - width - (r_out - r_in - width) * (i as f64) / (n as f64))
        .collect();
    let mut moves: Vec<TurningMove> = vec![("rapid".to_string(), (above, clearance_radius), None)];
    let plunge_start = feature
        .get("plunge_start_z_mm")
        .and_then(Value::as_f64)
        .filter(|&z| z.is_finite() && z > floor + 1e-6 && z < above - 1e-6)
        .unwrap_or(above);
    let depth = plunge_start - floor;
    let steps = py_ceil(depth / radial_step)?.max(1);
    for r in stations {
        moves.push(("rapid".to_string(), (above, r), None));
        if plunge_start < above - 1e-6 {
            moves.push(("linear".to_string(), (plunge_start, r), None));
        }
        for j in 1..=steps {
            moves.push((
                "linear".to_string(),
                (plunge_start - depth.min((j as f64) * radial_step), r),
                None,
            ));
        }
        moves.push(("linear".to_string(), (above, r), None));
    }
    if let Some(bw_arr) = feature.get("boss_wall_zr_mm").and_then(Value::as_array) {
        if bw_arr.len() >= 2 {
            let mut bw_pts: Vec<(f64, f64)> = Vec::with_capacity(bw_arr.len());
            for item in bw_arr {
                let a = item.as_array().ok_or_else(|| {
                    ScError::TypeError("boss wall point must be array".to_string())
                })?;
                if a.len() != 2 {
                    return Err(ScError::ValueError(
                        "boss wall point must have [z, r]".to_string(),
                    ));
                }
                bw_pts.push((a[0].as_f64().unwrap_or(0.0), a[1].as_f64().unwrap_or(0.0)));
            }
            let first = bw_pts[0];
            let last = *bw_pts.last().unwrap();
            let mono_ok = bw_pts
                .windows(2)
                .all(|w| w[1].0 <= w[0].0 + 1e-6 && w[1].1 >= w[0].1 - 1e-6);
            let outer_clears = bw_pts.iter().all(|&(_, r)| r + width <= r_out + 1e-6);
            if !mono_ok
                || !outer_clears
                || first.0 >= above
                || (last.0 - floor).abs() > 1e-5
                || (last.1 - r_in).abs() > 1e-5
            {
                return Err(ScError::ValueError(
                    "central boss wall contour cannot be cut cleanly by the face grooving blade"
                        .to_string(),
                ));
            }
            moves.push(("rapid".to_string(), (above, first.1), None));
            for &pt in &bw_pts {
                moves.push(("linear".to_string(), pt, None));
            }
            moves.push(("linear".to_string(), (above, last.1), None));
        }
    }
    for (side, shift) in [("inner", 0.0), ("outer", width)] {
        let Some(chamfer_arr) = mouth
            .and_then(|m| m.get(side))
            .and_then(Value::as_array)
            .filter(|a| a.len() >= 2)
        else {
            continue;
        };
        let parse_pt = |v: &Value| -> ScResult<(f64, f64)> {
            let a = v
                .as_array()
                .ok_or_else(|| ScError::TypeError("chamfer point must be array".to_string()))?;
            Ok((a[0].as_f64().unwrap_or(0.0), a[1].as_f64().unwrap_or(0.0)))
        };
        let p0 = parse_pt(&chamfer_arr[0])?;
        let p1 = parse_pt(&chamfer_arr[1])?;
        let ((za, ra), (zb, rb)) = if side == "inner" { (p0, p1) } else { (p1, p0) };
        // (za, ra): the chamfer end at the face; (zb, rb): the top of the pocket wall. The corner starts above
        // the face end, runs down the chamfer to the wall top and leaves along +Z inside the pocket.
        if !(r_in - 1e-6 <= rb && rb <= r_out + 1e-6 && za > zb && za < above) {
            return Err(ScError::ValueError(
                "face groove mouth chamfer is not at the pocket wall top".to_string(),
            ));
        }
        moves.push(("rapid".to_string(), (above, ra - shift), None));
        moves.push(("linear".to_string(), (za, ra - shift), None));
        moves.push(("linear".to_string(), (zb, rb - shift), None));
        moves.push(("linear".to_string(), (above, rb - shift), None));
    }
    moves.push(("rapid".to_string(), (above, clearance_radius), None));
    moves.push(("rapid".to_string(), initial, None));
    _stream(
        &moves, operation, tool, setup_id, frame_id, feed, rpm, initial,
    )
}

// py: lathe_cam/turning_strategies.py::plan_drilling @ d646ca42ff7a
#[allow(clippy::too_many_arguments)]
pub fn plan_drilling(
    entry_z: f64,
    full_diameter_end_z: f64,
    point_angle_deg: f64,
    diameter_mm: f64,
    tool: &ToolContract,
    operation: &str,
    setup_id: &str,
    initial: (f64, f64),
    peck_mm: f64,
    max_depth_mm: f64,
    feed: f64,
    rpm: f64,
    frame_id: &str,
    direction: Option<i64>,
) -> ScResult<MotionStream> {
    // `direction` (-1 or +1): the feed direction along Z. Without it, the full-diameter end below the
    // entry means -Z. A spot drill wider than its dimple keeps its full diameter above the entry plane.
    if ![
        entry_z,
        full_diameter_end_z,
        point_angle_deg,
        diameter_mm,
        peck_mm,
        max_depth_mm,
    ]
    .iter()
    .all(|&x| finite_f64(x))
    {
        return Err(ScError::ValueError(
            "finite drilling specifications required".to_string(),
        ));
    }
    if !(0.0 < point_angle_deg && point_angle_deg <= 180.0)
        || diameter_mm <= 0.0
        || peck_mm <= 0.0
        || max_depth_mm <= 0.0
    {
        return Err(ScError::ValueError(
            "invalid drill point/depth data".to_string(),
        ));
    }
    let point = diameter_mm / 2.0 / (point_angle_deg / 2.0).to_radians().tan();
    let sign = match direction {
        Some(-1) => -1.0,
        Some(1) => 1.0,
        _ => {
            if full_diameter_end_z > entry_z {
                1.0
            } else {
                -1.0
            }
        }
    };
    let end = full_diameter_end_z + sign * point;
    let depth = (end - entry_z).abs();
    if depth > max_depth_mm + 1e-8 {
        return Err(ScError::ValueError(
            "drill depth exceeds reach; pecking does not extend the tool".to_string(),
        ));
    }
    for field in ["reach_mm", "max_depth_mm"] {
        let limit = tool.limits.get(field);
        if !known(limit)
            || !limit.is_some_and(|l| finite(&l.value))
            || depth > limit.unwrap().value.as_f64().unwrap() + 1e-8
        {
            return Err(ScError::ValueError(
                "drill depth exceeds configured reach; pecking does not extend the tool"
                    .to_string(),
            ));
        }
    }
    let polygon = cutting_polygon(tool)?;
    // The supplied polygon is the actual half-section of the finite drill.
    let max_r = polygon
        .iter()
        .map(|p| p.1)
        .fold(f64::NEG_INFINITY, f64::max);
    let min_r = polygon.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
    if (max_r - diameter_mm / 2.0).abs() > 1e-8 || min_r < 0.0 {
        return Err(ScError::ValueError(
            "drill section disagrees with declared diameter".to_string(),
        ));
    }
    let has_tip = polygon
        .iter()
        .any(|&(z, r)| z.abs() < 1e-8 && r.abs() < 1e-8);
    let has_shoulder = polygon
        .iter()
        .any(|&(z, r)| (z + sign * point).abs() < 1e-7 && (r - diameter_mm / 2.0).abs() < 1e-7);
    if !has_tip || !has_shoulder {
        return Err(ScError::ValueError(
            "drill point geometry disagrees with angle".to_string(),
        ));
    }
    let material = if known(Some(&tool.materials)) {
        tool.materials
            .value
            .as_array()
            .and_then(|arr| arr.first())
            .and_then(Value::as_str)
    } else {
        None
    };
    let schedule = peck_schedule(depth, diameter_mm, material, Some(peck_mm))?;
    let mut moves: Vec<TurningMove> = vec![("rapid".to_string(), (entry_z, 0.0), None)];
    let mut previous = 0.0_f64;
    let deep = depth > DEEP_HOLE_DIAMETERS * diameter_mm;
    for peck in schedule {
        if deep && previous > PECK_REENTRY_CLEARANCE_MM {
            moves.push((
                "rapid".to_string(),
                (entry_z + sign * (previous - PECK_REENTRY_CLEARANCE_MM), 0.0),
                None,
            ));
        }
        let chip_break = peck["chip_break_retract_mm"].as_f64().unwrap_or(0.0);
        if chip_break != 0.0 {
            let inc = peck["increment_mm"].as_f64().unwrap_or(0.0);
            let middle = previous + inc / 2.0;
            moves.push(("linear".to_string(), (entry_z + sign * middle, 0.0), None));
            moves.push((
                "linear".to_string(),
                (entry_z + sign * previous.max(middle - chip_break), 0.0),
                None,
            ));
        }
        let end_depth = peck["end_depth_mm"].as_f64().unwrap_or(0.0);
        moves.push((
            "linear".to_string(),
            (entry_z + sign * end_depth, 0.0),
            None,
        ));
        moves.push((
            if deep { "rapid" } else { "linear" }.to_string(),
            (entry_z, 0.0),
            None,
        ));
        previous = end_depth;
    }
    moves.push(("rapid".to_string(), initial, None));
    _stream(
        &moves, operation, tool, setup_id, frame_id, feed, rpm, initial,
    )
}

// py: lathe_cam/turning_strategies.py::plan_parting @ 3e55f386d3e2
#[allow(clippy::too_many_arguments)]
pub fn plan_parting(
    boundary_z: f64,
    retained_z_sign: i64,
    tool: &ToolContract,
    operation: &str,
    setup_id: &str,
    initial: (f64, f64),
    clearance_radius: f64,
    stock_radius: f64,
    feed: f64,
    rpm: f64,
    frame_id: &str,
    stop_radius: f64,
) -> ScResult<MotionStream> {
    // Plunge a finite blade from outside the actual bar to the spindle axis.
    //
    // With a through bore, `stop_radius` is just inside the bore: the blade stops
    // there and does not cut through the hole to the axis.
    //
    // The retained polygon edge sits on the recovered wall. Width, radial reach,
    // and holder clearance are the declared cutter, not a fixture size.
    let polygon = cutting_polygon(tool)?;
    let min_r = polygon.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
    if !matches!(retained_z_sign, -1 | 1) || !finite_f64(boundary_z) || min_r != 0.0 {
        return Err(ScError::ValueError(
            "parting requires a declared side and a finite cutter with its tip at radius zero"
                .to_string(),
        ));
    }
    if !finite_f64(stock_radius)
        || stock_radius <= 0.0
        || !finite_f64(clearance_radius)
        || clearance_radius <= stock_radius
    {
        return Err(ScError::ValueError(
            "parting clearance must start outside the bar".to_string(),
        ));
    }
    let zs: Vec<f64> = polygon.iter().map(|p| p.0).collect();
    let max_z = zs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let min_z = zs.iter().copied().fold(f64::INFINITY, f64::min);
    let width = max_z - min_z;
    let declared_w = tool.cutting.parameters.get("groove_width_mm");
    if width <= 0.0
        || !known(declared_w)
        || !declared_w.is_some_and(|d| finite(&d.value))
        || (declared_w.unwrap().value.as_f64().unwrap() - width).abs() > 1e-8
    {
        return Err(ScError::ValueError(
            "parting blade width is insufficient or does not match the cutter".to_string(),
        ));
    }
    let declared_val = declared_w.unwrap().value.as_f64().unwrap();
    let tip: Vec<f64> = polygon
        .iter()
        .filter(|p| p.1.abs() <= 1e-9)
        .map(|p| p.0)
        .collect();
    if tip.len() < 2
        || tip.iter().copied().fold(f64::NEG_INFINITY, f64::max)
            - tip.iter().copied().fold(f64::INFINITY, f64::min)
            + 1e-9
            < declared_val
    {
        return Err(ScError::ValueError(
            "parting blade width is insufficient at the cutting edge".to_string(),
        ));
    }
    if !finite_f64(stop_radius) || stop_radius < 0.0 || stop_radius >= stock_radius {
        return Err(ScError::ValueError(
            "parting stop radius must be inside the bar".to_string(),
        ));
    }
    let depth = stock_radius - stop_radius;
    for field in ["max_depth_mm", "reach_mm"] {
        let limit = tool.limits.get(field);
        if !known(limit)
            || !limit.is_some_and(|l| finite(&l.value))
            || limit.unwrap().value.as_f64().unwrap() + 1e-9 < depth
        {
            return Err(ScError::ValueError(
                "parting blade reach does not cover the bar radius".to_string(),
            ));
        }
    }
    let holder = tool.noncutting.parameters.get("holder_zr_mm");
    if !known(holder) {
        return Err(ScError::ValueError(
            "parting holder geometry is unresolved".to_string(),
        ));
    }
    let holder_arr =
        holder.unwrap().value.as_array().ok_or_else(|| {
            ScError::ValueError("parting holder geometry is unresolved".to_string())
        })?;
    let mut holder_points: Vec<(f64, f64)> = Vec::with_capacity(holder_arr.len());
    for pv in holder_arr {
        let Some(pair) = pv.as_array() else {
            return Err(ScError::ValueError(
                "parting holder geometry is unresolved".to_string(),
            ));
        };
        if pair.len() < 2 {
            return Err(ScError::ValueError(
                "parting holder geometry is unresolved".to_string(),
            ));
        }
        let (Some(pz), Some(pr)) = (pair[0].as_f64(), pair[1].as_f64()) else {
            return Err(ScError::ValueError(
                "parting holder geometry is unresolved".to_string(),
            ));
        };
        holder_points.push((pz, pr));
    }
    if holder_points.len() < 3
        || !holder_points
            .iter()
            .all(|p| finite_f64(p.0) && finite_f64(p.1))
    {
        return Err(ScError::ValueError(
            "parting holder geometry is unresolved".to_string(),
        ));
    }
    let min_holder_r = holder_points
        .iter()
        .map(|p| p.1)
        .fold(f64::INFINITY, f64::min);
    if min_holder_r <= depth {
        return Err(ScError::ValueError(
            "parting holder enters the bar at the axis".to_string(),
        ));
    }
    let edge = if retained_z_sign == 1 { max_z } else { min_z };
    let z = boundary_z - edge;
    // To the axis the blade overtravels; at a bore the stop is already inside the hole.
    let overtravel = if stop_radius == 0.0 { 0.1 } else { 0.0 };
    if ["max_depth_mm", "reach_mm"]
        .iter()
        .any(|f| tool.limits[*f].value.as_f64().unwrap() + 1e-9 < depth + overtravel)
    {
        return Err(ScError::ValueError(
            "parting blade reach does not cover the bar radius and overtravel".to_string(),
        ));
    }
    if min_holder_r <= depth + overtravel {
        return Err(ScError::ValueError(
            "parting holder enters the bar during overtravel".to_string(),
        ));
    }
    let end = if stop_radius > 0.0 {
        stop_radius
    } else {
        -overtravel
    };
    let moves: Vec<TurningMove> = vec![
        ("rapid".to_string(), (z, clearance_radius), None),
        ("linear".to_string(), (z, end), None),
        ("linear".to_string(), (z, clearance_radius), None),
        ("rapid".to_string(), initial, None),
    ];
    _stream(
        &moves, operation, tool, setup_id, frame_id, feed, rpm, initial,
    )
}

#[cfg(test)]
mod rising_shoulder_exit_tests {
    use super::*;
    use crate::iso_tooling::nominal_tool_geometry;
    use crate::resource_adapters::adapt_tool;

    fn make_vbmt_r04_tool() -> ToolContract {
        let mut row: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "assembly_id": "od_finish_vbmt",
            "role": "od_finish",
            "holder_sku": "SVUBR-2525M-16",
            "insert_code": "VBMT160404",
            "insert_grade": "carbide",
            "orientation": "right_hand",
            "nose_radius_mm": 0.4,
            "kind": "nose"
        }))
        .unwrap();
        let nom = nominal_tool_geometry(&row);
        row.insert(
            "cutting_polygon".to_string(),
            nom.get("cutting_polygon_zr_mm").cloned().unwrap(),
        );
        row.insert(
            "reference_point".to_string(),
            Value::String("tip".to_string()),
        );
        adapt_tool(&row, "test", "iso_nominal", None, None)
    }

    #[test]
    fn non_conservative_od_finish_clamps_before_rising_shoulder_and_pulls_off_diagonally() {
        // Reproduces PT-010086 op10: taper ending at Z=-54.61 right before a Z=-55.0 rising wall
        // with an R0.40 VBMT insert. No motion point may push the insert's left edge past Z=-55.0,
        // and forward exit must pull off in +Z/+R before lifting radially.
        let tool = make_vbmt_r04_tool();
        let poly = cutting_polygon(&tool).unwrap();
        let poly_min_z = poly.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
        let pts = vec![(0.0, 7.51), (-54.61, 8.88)];
        let opts = PlanProfileOptions {
            finish_only: true,
            conservative_open_ends: false,
            conservative_axial_limits_mm: Some((-55.0, 0.0)),
            exit_forward: true,
            ..PlanProfileOptions::default()
        };
        let stream = plan_profile(
            &pts,
            "od",
            &tool,
            "op10",
            "turning",
            (2.0, 18.0),
            17.0,
            16.0,
            1.0,
            0.1,
            1200.0,
            &opts,
        )
        .unwrap();
        let mut cut_z_min = f64::INFINITY;
        let mut linear_pts: Vec<(f64, f64)> = Vec::new();
        for ev in &stream.events {
            if ev.kind == "linear" {
                if let Some(ref target) = ev.end {
                    let z = target.linear_mm["Z"].unwrap();
                    let r = target.linear_mm["R"].unwrap();
                    cut_z_min = cut_z_min.min(z);
                    linear_pts.push((z, r));
                }
            }
        }
        // Full insert left edge = cut_z_min + poly_min_z must stay strictly > -55.0.
        assert!(
            cut_z_min + poly_min_z > -55.0 + 1e-4,
            "expected insert left edge ({}) strictly > -55.0 wall (cut_z_min={cut_z_min}, poly_min_z={poly_min_z})",
            cut_z_min + poly_min_z
        );
        // After reaching cut_z_min, the very next linear move must back off in +Z AND +R.
        let min_idx = linear_pts
            .iter()
            .position(|&(z, _)| (z - cut_z_min).abs() < 1e-9)
            .unwrap();
        let (z_end, r_end) = linear_pts[min_idx];
        let (z_pull, r_pull) = linear_pts[min_idx + 1];
        assert!(
            z_pull > z_end + 1e-4 && r_pull > r_end + 1e-4,
            "expected diagonal +Z/+R pull-off from ({z_end}, {r_end}), got ({z_pull}, {r_pull})"
        );
    }

    #[test]
    fn pt010098_blade_arc_roughing_no_right_overshoot_and_left_vbmt_finish_no_nose_jitter() {
        // 1. PT-010098 op11: 2.5 mm parting blade roughing concave R0.2 fillet behind Z=-67.0
        // shoulder must keep blade right edge (z_ref + 2.5) strictly <= -67.0 (no +Z overshoot).
        let blade_row: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "assembly_id": "partoff_cat_w2p5_h25",
            "role": "partoff",
            "nose_radius_mm": 0.2,
            "cutting_polygon": [[0.0, 0.0], [2.5, 0.0], [2.5, 0.4], [0.0, 0.4]],
            "reference_point": "left_corner",
            "maximum_doc": 3.0
        }))
        .unwrap();
        let blade = adapt_tool(&blade_row, "test", "iso_nominal", None, None);
        let c = (-67.2_f64, 12.2_f64);
        let r = 0.2_f64;
        let arc_pts = vec![
            (c.0 + r, c.1),
            (
                c.0 + r * (-std::f64::consts::FRAC_PI_4).cos(),
                c.1 + r * (-std::f64::consts::FRAC_PI_4).sin(),
            ),
            (c.0, c.1 - r),
        ];
        let arc_map: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "center_zr_mm": [c.0, c.1],
            "radius_mm": r,
            "sweep_rad": -std::f64::consts::FRAC_PI_2
        }))
        .unwrap();
        let rough_opts = PlanProfileOptions {
            arc: Some(arc_map),
            finish_allowance_mm: 0.1,
            ..PlanProfileOptions::default()
        };
        let blade_stream = plan_profile(
            &arc_pts,
            "od",
            &blade,
            "op11",
            "turning",
            (12.0, 38.5),
            38.5,
            16.0,
            0.38,
            0.08,
            1200.0,
            &rough_opts,
        )
        .unwrap();
        for ev in &blade_stream.events {
            if ev.kind == "linear" {
                for pt in [ev.start.as_ref(), ev.end.as_ref()].into_iter().flatten() {
                    let z = pt.linear_mm["Z"].unwrap();
                    let r_val = pt.linear_mm["R"].unwrap();
                    if r_val < 15.5 {
                        assert!(
                            z + 2.5 <= -67.0 + 1e-6,
                            "blade right edge ({}) must not cross Z=-67.0 shoulder at R={r_val}",
                            z + 2.5
                        );
                    }
                }
            }
        }

        // 2. PT-010098 op21: left-hand VBMT160402 R0.2 finishing Ø24 cylinder between two R0.2
        // fillets must not shift past Z=-90.917157 by 2-deg nose polygon sampling jitter.
        let mut lh_row: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "assembly_id": "od_finish_vbmt_left_r02",
            "role": "od_finish",
            "holder_sku": "SVJBL-2525M-16",
            "insert_code": "VBMT160402",
            "insert_grade": "carbide",
            "orientation": "left_hand",
            "nose_radius_mm": 0.2,
            "kind": "nose",
            "maximum_doc": 0.5
        }))
        .unwrap();
        let nom = nominal_tool_geometry(&lh_row);
        lh_row.insert(
            "cutting_polygon".to_string(),
            nom.get("cutting_polygon_zr_mm").cloned().unwrap(),
        );
        lh_row.insert("reference_point".to_string(), Value::String("nose_centre".to_string()));
        let lh_tool = adapt_tool(&lh_row, "test", "iso_nominal", None, None);
        let cyl_pts = vec![(-67.2, 12.0), (-90.917157, 12.0)];
        let fin_opts = PlanProfileOptions {
            finish_only: true,
            finish_stock_allowance_mm: Some(0.4),
            ..PlanProfileOptions::default()
        };
        let fin_stream = plan_profile(
            &cyl_pts,
            "od",
            &lh_tool,
            "op21",
            "turning",
            (12.0, 38.5),
            38.5,
            32.5,
            0.5,
            0.07,
            2900.0,
            &fin_opts,
        )
        .unwrap();
        for ev in &fin_stream.events {
            if ev.kind == "linear" {
                if let Some(ref end) = ev.end {
                    let z = end.linear_mm["Z"].unwrap();
                    assert!(
                        z >= -90.917157 - 1e-6 && z <= -67.2 + 1e-6,
                        "nose-centred finish pass must stay inside [-90.917157, -67.2], got Z={z}"
                    );
                }
            }
        }
    }

    #[test]
    fn pt012506_r02_id_concave_bore_fillet_accepted_r04_plans_cleanly_without_gouge() {
        // PT-012506 scenario: R0.2 concave ID bore fillet (wall at Z=-10, bore cylinder at R=10,
        // centre=(-9.8, 9.8), r=0.2, sweep=-pi/2) with an R0.4 CCMT060204 boring bar.
        let mut bar_row: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "assembly_id": "bore_ccmt06_d12",
            "role": "bore",
            "holder_sku": "S12M-SCLCR-06",
            "insert_code": "CCMT060204",
            "insert_grade": "carbide",
            "orientation": "right_hand",
            "nose_radius_mm": 0.4,
            "kind": "nose",
            "maximum_doc": 1.5
        }))
        .unwrap();
        let nom = nominal_tool_geometry(&bar_row);
        bar_row.insert(
            "cutting_polygon".to_string(),
            nom.get("cutting_polygon_zr_mm").cloned().unwrap(),
        );
        if let Some(core) = nom.get("rounded_insert_core_zr_mm").cloned() {
            bar_row.insert("rounded_insert_core_zr_mm".to_string(), core);
        }
        bar_row.insert(
            "reference_point".to_string(),
            Value::String("nose_centre".to_string()),
        );
        let bar = adapt_tool(&bar_row, "test", "iso_nominal", None, None);

        let c = (-9.8_f64, 9.8_f64);
        let r = 0.2_f64;
        // Start on wall at (-10.0, 9.8) (angle PI), sweep -PI/2 to (-9.8, 10.0) (angle PI/2).
        let arc_pts = vec![
            (c.0 - r, c.1),
            (
                c.0 + r * (3.0 * std::f64::consts::FRAC_PI_4).cos(),
                c.1 + r * (3.0 * std::f64::consts::FRAC_PI_4).sin(),
            ),
            (c.0, c.1 + r),
        ];
        let arc_map: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "center_zr_mm": [c.0, c.1],
            "radius_mm": r,
            "sweep_rad": -std::f64::consts::FRAC_PI_2
        }))
        .unwrap();

        // 1. Without accepted_concave_nose_radius_mm, strict check still fails closed.
        let strict_opts = PlanProfileOptions {
            arc: Some(arc_map.clone()),
            reverse_traversal: true,
            ..PlanProfileOptions::default()
        };
        let err = plan_profile(
            &arc_pts,
            "id",
            &bar,
            "op20",
            "turning",
            (2.0, 6.0),
            6.0,
            6.0,
            0.5,
            0.1,
            1500.0,
            &strict_opts,
        )
        .unwrap_err();
        assert!(
            err.message()
                .contains("Concave fillet radius 0.2 mm is smaller than insert nose radius 0.4 mm."),
            "expected strict concave fillet error, got: {}",
            err.message()
        );

        // 2. With accepted_concave_nose_radius_mm = Some(0.4), plans cleanly at shifted centre
        //    (-9.6, 9.6) without crossing Z=-10+0.4 or R=10-0.4 (zero gouge).
        let accepted_opts = PlanProfileOptions {
            arc: Some(arc_map),
            reverse_traversal: true,
            accepted_concave_nose_radius_mm: Some(0.4),
            ..PlanProfileOptions::default()
        };
        let stream = plan_profile(
            &arc_pts,
            "id",
            &bar,
            "op20",
            "turning",
            (2.0, 6.0),
            6.0,
            6.0,
            0.5,
            0.1,
            1500.0,
            &accepted_opts,
        )
        .expect("accepted R0.4 nose radius on R0.2 ID bore fillet must plan cleanly");
        let cut_pts: Vec<(f64, f64)> = stream
            .events
            .iter()
            .filter(|e| e.kind == "linear")
            .filter_map(|e| {
                let end = e.end.as_ref()?;
                Some((end.linear_mm["Z"]?, end.linear_mm["R"]?))
            })
            .collect();
        assert!(
            cut_pts
                .iter()
                .any(|&(z, rv)| (z - (-9.6)).abs() < 1e-6 && (rv - 9.6).abs() < 1e-6),
            "expected shifted nose centre (-9.6, 9.6) in finish moves, got: {cut_pts:?}"
        );
        for &(z, rv) in &cut_pts {
            assert!(
                z >= -9.6 - 1e-6 && rv <= 9.6 + 1e-6,
                "nose centre ({z}, {rv}) must not gouge Z=-10 wall or R=10 bore with R0.4 nose"
            );
        }
    }
}
