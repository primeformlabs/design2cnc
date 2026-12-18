//! 2D lathe view for the D2O turning player (view_2d_v1, step-classifier#83, primeformlabs/d2o#725).

use sc_occ::gp::{gp_Dir, gp_Pln, gp_Pnt};
use sc_occ::BRepAdaptor::BRepAdaptor_Curve;
use sc_occ::BRepAlgoAPI::BRepAlgoAPI_Section;
use sc_occ::GCPnts::GCPnts_QuasiUniformDeflection;
use sc_occ::TopAbs::TopAbs_EDGE;
use sc_occ::TopExp::TopExp_Explorer;
use sc_occ::TopoDS::{topods, TopoDS_Shape};
use sc_py::{py_round, py_sha256_hex, IndexMap, JsonMap, Value};

use crate::cam_resources::{MotionStream, ToolContract};
use crate::turning_strategies::cutting_polygon;

pub const CAPABILITY: &str = "view_2d_v1";
pub const SCHEMA: &str = "lathe-cam-view2d/v1";
pub const FILE_NAME: &str = "view_2d.json";
pub const MAX_MOTIONS: usize = 20000;
pub const DEFLECTION_MM: f64 = 0.02;
pub const KINDS: &[(&str, i64)] = &[
    ("rapid", 0),
    ("feed", 1),
    ("arc_cw", 2),
    ("arc_ccw", 3),
    ("dwell", 4),
    ("tool_change", 5),
    ("stop", 6),
];

fn kind_code(kind: &str) -> i64 {
    KINDS
        .iter()
        .find(|&&(k, _)| k == kind)
        .map(|&(_, v)| v)
        .unwrap_or(0)
}

fn val_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

fn r_f64(value: f64, digits: i32) -> Value {
    if value.is_finite() {
        Value::from(py_round(value, digits))
    } else {
        Value::Null
    }
}

fn r_opt(value: Option<f64>, digits: i32) -> Value {
    match value {
        Some(v) if v.is_finite() => Value::from(py_round(v, digits)),
        _ => Value::Null,
    }
}

fn loops_to_value(loops: &[Vec<[f64; 2]>]) -> Value {
    Value::Array(
        loops
            .iter()
            .map(|lp| {
                Value::Array(
                    lp.iter()
                        .map(|&[z, y]| Value::Array(vec![Value::from(z), Value::from(y)]))
                        .collect(),
                )
            })
            .collect(),
    )
}

// py: lathe_cam/view2d.py::_plain @ 4ea6c9d97195
pub fn _plain(value: &Value) -> Value {
    match value {
        Value::Object(map) => {
            let mut out = JsonMap::new();
            for (k, v) in map {
                out.insert(k.clone(), _plain(v));
            }
            Value::Object(out)
        }
        Value::Array(arr) => Value::Array(arr.iter().map(_plain).collect()),
        Value::Bool(b) => Value::Bool(*b),
        Value::Null => Value::Null,
        Value::String(s) => Value::String(s.clone()),
        Value::Number(n) => {
            if let Some(i) = n.as_i64() {
                Value::from(i)
            } else if let Some(u) = n.as_u64() {
                Value::from(u)
            } else if let Some(f) = n.as_f64() {
                if f.is_finite() {
                    Value::from(f)
                } else {
                    Value::Null
                }
            } else {
                Value::Null
            }
        }
    }
}

// py: lathe_cam/view2d.py::_r @ 970f859143cd
pub fn _r(value: Option<&Value>, digits: i32) -> Option<f64> {
    let v = value?;
    let plain = _plain(v);
    if plain.is_boolean() {
        return None;
    }
    let num = val_f64(Some(&plain))?;
    if !num.is_finite() {
        return None;
    }
    Some(py_round(num, digits))
}

// py: lathe_cam/view2d.py::_chain @ 495e87bce0c2
pub fn _chain(polylines: &[Vec<[f64; 2]>], tolerance: f64) -> Vec<Vec<[f64; 2]>> {
    // Join polylines whose end points meet into loops (or open lines when they do not close).
    let near = |a: [f64; 2], b: [f64; 2]| -> bool {
        (a[0] - b[0]).abs() <= tolerance && (a[1] - b[1]).abs() <= tolerance
    };
    let mut remaining: Vec<Vec<[f64; 2]>> = polylines
        .iter()
        .filter(|line| line.len() >= 2)
        .cloned()
        .collect();
    let mut loops: Vec<Vec<[f64; 2]>> = Vec::new();
    while !remaining.is_empty() {
        let mut lp = remaining.remove(0);
        let mut grown = true;
        while grown && !near(lp[0], *lp.last().unwrap()) {
            grown = false;
            let mut matched: Option<(usize, u8)> = None;
            for (k, line) in remaining.iter().enumerate() {
                let last_lp = *lp.last().unwrap();
                let first_lp = lp[0];
                let first_ln = line[0];
                let last_ln = *line.last().unwrap();
                if near(last_lp, first_ln) {
                    matched = Some((k, 0));
                    break;
                } else if near(last_lp, last_ln) {
                    matched = Some((k, 1));
                    break;
                } else if near(first_lp, last_ln) {
                    matched = Some((k, 2));
                    break;
                } else if near(first_lp, first_ln) {
                    matched = Some((k, 3));
                    break;
                }
            }
            if let Some((k, mode)) = matched {
                let line = remaining.remove(k);
                match mode {
                    0 => {
                        lp.extend_from_slice(&line[1..]);
                    }
                    1 => {
                        for pt in line[..line.len() - 1].iter().rev() {
                            lp.push(*pt);
                        }
                    }
                    2 => {
                        let mut next = line[..line.len() - 1].to_vec();
                        next.extend(lp);
                        lp = next;
                    }
                    _ => {
                        let mut next: Vec<[f64; 2]> = line[1..].iter().rev().copied().collect();
                        next.extend(lp);
                        lp = next;
                    }
                }
                grown = true;
            }
        }
        if lp.len() >= 3 {
            loops.push(lp);
        }
    }
    loops
}

// py: lathe_cam/view2d.py::shape_section @ bdb5f76cae7c
pub fn shape_section(shape: &TopoDS_Shape, deflection: f64) -> Vec<Vec<[f64; 2]>> {
    // Fast exact path for registered revolved stock: the X = 0 cross-section is the
    // registered (Z, R) meridian section mirrored across R = 0 (omitting axis segments).
    if let Some(sec) = crate::meridian_replay::stock_section_of(
        Some(shape),
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 1.0),
    ) {
        if let Ok(mut explorer) = TopExp_Explorer::new(&sec, TopAbs_EDGE) {
            let mut lines: Vec<Vec<[f64; 2]>> = Vec::new();
            while explorer.More() {
                let cur = explorer.Current();
                explorer.Next();
                let Ok(cur_shape) = cur else { continue };
                let Ok(edge) = topods::Edge(&cur_shape) else {
                    continue;
                };
                let Ok(curve) = BRepAdaptor_Curve::new(&edge) else {
                    continue;
                };
                let Ok(sampler) = GCPnts_QuasiUniformDeflection::new(&curve, deflection) else {
                    continue;
                };
                if !sampler.IsDone() {
                    continue;
                }
                let mut pos: Vec<[f64; 2]> = Vec::new();
                for i in 1..=sampler.NbPoints() {
                    let Ok(p) = sampler.Value(i) else { continue };
                    let pz = py_round(p.X(), 4);
                    let pr = py_round(p.Y(), 4);
                    let point = [pz, pr];
                    if pos.last().is_none_or(|&prev| prev != point) {
                        pos.push(point);
                    }
                }
                if pos.len() < 2 {
                    continue;
                }
                // Skip axis segments (r == 0 along the entire edge) so upper and lower halves
                // chain across the spindle axis just like a 3D X = 0 section slice.
                if pos.iter().all(|&[_, r]| r.abs() <= 1e-4) {
                    continue;
                }
                let neg: Vec<[f64; 2]> = pos.iter().rev().map(|&[z, r]| [z, -r]).collect();
                lines.push(pos);
                lines.push(neg);
            }
            if !lines.is_empty() {
                return _chain(&lines, 1e-4);
            }
        }
    }
    // The loops of the section of `shape` by the plane X = 0, as lists of [z, y] (signed radius).
    let Ok(x_dir) = gp_Dir::new(1.0, 0.0, 0.0) else {
        return Vec::new();
    };
    let pln = gp_Pln::new(&gp_Pnt::new(0.0, 0.0, 0.0), &x_dir);
    let Ok(mut section) = BRepAlgoAPI_Section::new_plane(shape, &pln, false) else {
        return Vec::new();
    };
    section.Approximation(true);
    if section.Build().is_err() || !section.IsDone() {
        return Vec::new();
    }
    let Ok(sec_shape) = section.Shape() else {
        return Vec::new();
    };
    let mut lines: Vec<Vec<[f64; 2]>> = Vec::new();
    let Ok(mut explorer) = TopExp_Explorer::new(&sec_shape, TopAbs_EDGE) else {
        return Vec::new();
    };
    while explorer.More() {
        let cur = explorer.Current();
        explorer.Next();
        let Ok(cur_shape) = cur else { continue };
        let Ok(edge) = topods::Edge(&cur_shape) else {
            continue;
        };
        let Ok(curve) = BRepAdaptor_Curve::new(&edge) else {
            continue;
        };
        let Ok(sampler) = GCPnts_QuasiUniformDeflection::new(&curve, deflection) else {
            continue;
        };
        if !sampler.IsDone() {
            continue;
        }
        let mut points: Vec<[f64; 2]> = Vec::new();
        for i in 1..=sampler.NbPoints() {
            let Ok(p) = sampler.Value(i) else { continue };
            let pz = py_round(p.Z(), 4);
            let py = py_round(p.Y(), 4);
            let point = [pz, py];
            if points.last().is_none_or(|&prev| prev != point) {
                points.push(point);
            }
        }
        if points.len() >= 2 {
            lines.push(points);
        }
    }
    _chain(&lines, 1e-4)
}

// py: lathe_cam/view2d.py::_polygon @ dadfb8441925
pub fn _polygon(value: Option<&Value>) -> Option<Value> {
    let arr = value?.as_array()?;
    if arr.len() < 3 {
        return None;
    }
    let mut out = Vec::with_capacity(arr.len());
    for p in arr {
        let pair = p.as_array()?;
        if pair.len() < 2 {
            return None;
        }
        let z = _r(pair.first(), 4).map(Value::from).unwrap_or(Value::Null);
        let r = _r(pair.get(1), 4).map(Value::from).unwrap_or(Value::Null);
        out.push(Value::Array(vec![z, r]));
    }
    Some(Value::Array(out))
}

// py: lathe_cam/view2d.py::tool_shapes @ d023bc40ca47
pub fn tool_shapes(tool: &ToolContract) -> JsonMap<String, Value> {
    // The cutter and holder polygons ([z, r] about the reference point) that the replay used.
    let cutter = match cutting_polygon(tool) {
        Ok(pts) => {
            let val = Value::Array(
                pts.into_iter()
                    .map(|(z, r)| Value::Array(vec![Value::from(z), Value::from(r)]))
                    .collect(),
            );
            _polygon(Some(&val)).unwrap_or(Value::Null)
        }
        Err(_) => Value::Null,
    };
    let holder = tool
        .noncutting
        .parameters
        .get("holder_zr_mm")
        .and_then(|d| _polygon(Some(&d.value)))
        .unwrap_or(Value::Null);
    let reference = if tool.reference_point.value.is_null() {
        Value::String("nose_centre".to_string())
    } else if let Some(s) = tool.reference_point.value.as_str() {
        if s.is_empty() {
            Value::String("nose_centre".to_string())
        } else {
            Value::String(s.to_string())
        }
    } else {
        _plain(&tool.reference_point.value)
    };

    let mut out = JsonMap::new();
    out.insert("cutter_zr".to_string(), cutter);
    out.insert("holder_zr".to_string(), holder);
    out.insert("reference".to_string(), reference);
    out.insert(
        "cutter_basis".to_string(),
        Value::String("iso_nominal".to_string()),
    );
    out.insert(
        "holder_basis".to_string(),
        Value::String("provisional_clearance".to_string()),
    );
    out
}

/// Collects the 2D view while the engine replays the posted programs.
pub struct View2D {
    pub motions: Vec<Vec<Value>>,
    pub operations: Vec<JsonMap<String, Value>>,
    pub tools: JsonMap<String, Value>,
    pub t: f64,
    pub last_tool: Option<String>,
    pub omitted: bool,
    pub data: JsonMap<String, Value>,
    pub tool_change_s: f64,
}

impl View2D {
    // py: lathe_cam/view2d.py::View2D.__init__ @ 49c8b00b1b19
    #[allow(clippy::too_many_arguments)]
    pub fn __init__(
        stock0_shape: Option<&TopoDS_Shape>,
        stock: Option<&JsonMap<String, Value>>,
        machine: Option<&JsonMap<String, Value>>,
        home: Option<&JsonMap<String, Value>>,
        rapid_rate: f64,
        tool_change_s: f64,
        stock0_loops: Option<Value>,
    ) -> Self {
        let loops = match stock0_loops {
            Some(l) => l,
            None => match stock0_shape {
                Some(s) => loops_to_value(&shape_section(s, DEFLECTION_MM)),
                None => Value::Array(Vec::new()),
            },
        };
        let z_min = loops
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(Value::as_array)
            .flatten()
            .filter_map(|p| val_f64(p.as_array()?.first()))
            .fold(None::<f64>, |acc, z| Some(acc.map_or(z, |m| m.min(z))));

        fn find<'a>(data: &'a Value, key: &str) -> Option<&'a Value> {
            let map = data.as_object()?;
            if let Some(v) = map.get(key) {
                return Some(v);
            }
            for item in map.values() {
                if let Some(found) = find(item, key) {
                    return Some(found);
                }
            }
            None
        }

        let machine_val = machine
            .map(|m| Value::Object(m.clone()))
            .unwrap_or_else(|| Value::Object(JsonMap::new()));
        let number = |value: Option<&Value>| -> Value {
            let inner = value
                .and_then(Value::as_object)
                .and_then(|m| m.get("value"))
                .or(value);
            _r(inner, 3).map(Value::from).unwrap_or(Value::Null)
        };

        let grip_val = stock.and_then(|s| s.get("grip_mm")).cloned();
        let grip_num = val_f64(grip_val.as_ref());
        let grip_truthy = grip_num.is_some_and(|g| g != 0.0);
        let jaw_face = match (z_min, grip_num) {
            (Some(zm), Some(g)) if grip_truthy => r_f64(zm + g, 4),
            _ => Value::Null,
        };
        let dia = stock
            .and_then(|s| val_f64(s.get("diameter_mm")))
            .unwrap_or(0.0);

        let mut chuck = JsonMap::new();
        chuck.insert(
            "diameter_mm".to_string(),
            number(find(&machine_val, "chuck_size_mm")),
        );
        chuck.insert("jaw_face_z_mm".to_string(), jaw_face);
        chuck.insert(
            "grip_length_mm".to_string(),
            grip_val.unwrap_or(Value::Null),
        );
        chuck.insert("grip_radius_mm".to_string(), r_f64(dia / 2.0, 4));
        chuck.insert("basis".to_string(), Value::String("schematic".to_string()));

        let mut tailstock = JsonMap::new();
        let ts_present = machine
            .and_then(|m| m.get("tailstock"))
            .is_some_and(|v| match v {
                Value::Null => false,
                Value::Bool(b) => *b,
                Value::Object(m) => !m.is_empty(),
                Value::Array(a) => !a.is_empty(),
                Value::String(s) => !s.is_empty(),
                Value::Number(n) => n.as_f64().is_some_and(|f| f != 0.0),
            });
        tailstock.insert("present".to_string(), Value::Bool(ts_present));
        tailstock.insert("used".to_string(), Value::Bool(false));

        let home_zr = match home {
            Some(h) if !h.is_empty() => Value::Array(vec![
                _r(h.get("Z"), 4).map(Value::from).unwrap_or(Value::Null),
                _r(h.get("R"), 4).map(Value::from).unwrap_or(Value::Null),
            ]),
            _ => Value::Null,
        };

        let mut machine_out = JsonMap::new();
        machine_out.insert("home_zr_mm".to_string(), home_zr);
        machine_out.insert("rapid_mm_min".to_string(), Value::from(rapid_rate));
        machine_out.insert(
            "rapid_basis".to_string(),
            Value::String("assumed".to_string()),
        );
        let tc_val = if tool_change_s.fract() == 0.0 && tool_change_s.is_finite() {
            Value::from(tool_change_s as i64)
        } else {
            Value::from(tool_change_s)
        };
        machine_out.insert("tool_change_s".to_string(), tc_val);
        machine_out.insert(
            "travel_r_mm".to_string(),
            Value::Array(vec![
                Value::from(-0.2),
                number(find(&machine_val, "x_travel_mm")),
            ]),
        );
        machine_out.insert(
            "max_turning_diameter_mm".to_string(),
            number(find(&machine_val, "max_turning_dia_mm")),
        );
        machine_out.insert("chuck".to_string(), Value::Object(chuck));
        machine_out.insert("tailstock".to_string(), Value::Object(tailstock));

        let mut frame = JsonMap::new();
        frame.insert(
            "z".to_string(),
            Value::String("part frame, Z0 = front, -Z toward the chuck".to_string()),
        );
        frame.insert(
            "r".to_string(),
            Value::String("signed radius mm (section X = 0)".to_string()),
        );

        let mut data = JsonMap::new();
        data.insert(
            "schema_version".to_string(),
            Value::String(SCHEMA.to_string()),
        );
        data.insert("frame".to_string(), Value::Object(frame));
        data.insert("machine".to_string(), Value::Object(machine_out));
        data.insert("stock0".to_string(), loops);
        data.insert(
            "stock_form".to_string(),
            stock
                .and_then(|s| s.get("form"))
                .cloned()
                .unwrap_or(Value::Null),
        );

        Self {
            motions: Vec::new(),
            operations: Vec::new(),
            tools: JsonMap::new(),
            t: 0.0,
            last_tool: None,
            omitted: false,
            data,
            tool_change_s,
        }
    }

    // py: lathe_cam/view2d.py::View2D._row @ 974f22381da7
    pub fn _row(
        &mut self,
        kind: &str,
        z: Option<f64>,
        r: Option<f64>,
        cz: Option<f64>,
        cr: Option<f64>,
    ) {
        if self.motions.len() >= MAX_MOTIONS {
            self.omitted = true;
            return;
        }
        self.motions.push(vec![
            r_f64(self.t, 3),
            Value::from(kind_code(kind)),
            r_opt(z, 4),
            r_opt(r, 4),
            r_opt(cz, 4),
            r_opt(cr, 4),
        ]);
    }

    // py: lathe_cam/view2d.py::View2D.rapid_path @ 1824efbfa526
    pub fn rapid_path(&mut self, points: &[(f64, f64)], rapid_rate: f64) {
        // Single-axis rapid moves through `points` ((z, r)) from the last motion end (the post home moves).
        let last = self
            .motions
            .iter()
            .rev()
            .find(|row| row.get(2).is_some_and(|v| !v.is_null()));
        let mut z = last.and_then(|row| val_f64(row.get(2)));
        let mut r = last.and_then(|row| val_f64(row.get(3)));
        for &(pz, pr) in points {
            if let (Some(cz), Some(cr)) = (z, r) {
                if (pz - cz).abs() <= 1e-9 && (pr - cr).abs() <= 1e-9 {
                    continue;
                }
            }
            let distance = match (z, r) {
                (Some(cz), Some(cr)) => (pz - cz).abs() + (pr - cr).abs(),
                _ => 0.0,
            };
            self.t += 60.0 * distance / rapid_rate;
            self._row("rapid", Some(pz), Some(pr), None, None);
            z = Some(pz);
            r = Some(pr);
        }
    }

    // py: lathe_cam/view2d.py::View2D.pause @ aa17ef68fccb
    pub fn pause(&mut self, kind: &str, seconds: f64) {
        // A timed stop without motion (an insert change inside the job).
        self.t += seconds;
        self._row(kind, None, None, None, None);
    }

    // py: lathe_cam/view2d.py::View2D.add_operation @ e45f4c077a3d
    #[allow(clippy::too_many_arguments)]
    pub fn add_operation(
        &mut self,
        op_id: &str,
        kind: &str,
        tool_key: &str,
        tool: Option<&ToolContract>,
        stream: &MotionStream,
        event_times: &IndexMap<usize, f64>,
        stop_s: f64,
        stock_shape: Option<&TopoDS_Shape>,
        stock_loops: Option<Value>,
        approach: Option<&[(f64, f64)]>,
        rapid_rate: Option<f64>,
    ) {
        let t0 = self.t;
        if !self.tools.contains_key(tool_key) {
            if let Some(t) = tool {
                self.tools
                    .insert(tool_key.to_string(), Value::Object(tool_shapes(t)));
            }
        }
        if self
            .last_tool
            .as_deref()
            .is_some_and(|prev| prev != tool_key)
        {
            self.t += self.tool_change_s;
            self._row("tool_change", None, None, None, None);
        }
        self.last_tool = Some(tool_key.to_string());
        if stop_s != 0.0 {
            self.t += stop_s;
            self._row("stop", None, None, None, None);
        }
        if let (Some(pts), Some(rate)) = (approach, rapid_rate) {
            if !pts.is_empty() {
                self.rapid_path(pts, rate);
            }
        }
        for (index, event) in stream.events.iter().enumerate() {
            self.t += event_times.get(&index).copied().unwrap_or(0.0);
            if event.kind == "dwell" {
                self._row("dwell", None, None, None, None);
                continue;
            }
            let Some(ref end) = event.end else {
                continue;
            };
            let z = end.linear_mm.get("Z").copied().flatten();
            let r = end.linear_mm.get("R").copied().flatten();
            if matches!(event.kind.as_str(), "arc_cw" | "arc_ccw") {
                if let Some(ref start) = event.start {
                    let cz = start.linear_mm.get("Z").copied().flatten().unwrap_or(0.0)
                        + event
                            .arc_center_offset_mm
                            .get("Z")
                            .copied()
                            .flatten()
                            .unwrap_or(0.0);
                    let cr = start.linear_mm.get("R").copied().flatten().unwrap_or(0.0)
                        + event
                            .arc_center_offset_mm
                            .get("R")
                            .copied()
                            .flatten()
                            .unwrap_or(0.0);
                    self._row(&event.kind, z, r, Some(cz), Some(cr));
                }
            } else if event.start.is_some() {
                let row_kind = if event.kind == "rapid" {
                    "rapid"
                } else {
                    "feed"
                };
                self._row(row_kind, z, r, None, None);
            }
        }
        let section = match stock_loops {
            Some(l) => l,
            None => match stock_shape {
                Some(s) => loops_to_value(&shape_section(s, DEFLECTION_MM)),
                None => Value::Array(Vec::new()),
            },
        };
        let exact = self.data.get("stock_form").and_then(Value::as_str) != Some("hex_bar");
        let mut op = JsonMap::new();
        op.insert("op_id".to_string(), Value::String(op_id.to_string()));
        op.insert("kind".to_string(), Value::String(kind.to_string()));
        op.insert("tool_key".to_string(), Value::String(tool_key.to_string()));
        op.insert("t0_s".to_string(), r_f64(t0, 3));
        op.insert("t1_s".to_string(), r_f64(self.t, 3));
        op.insert("stock_after".to_string(), section);
        op.insert("exact".to_string(), Value::Bool(exact));
        self.operations.push(op);
    }

    // py: lathe_cam/view2d.py::View2D.file @ 5daf4dd07d51
    pub fn file(
        &self,
        engine_version: &str,
        step_sha256: Option<&str>,
        part_shape: Option<&TopoDS_Shape>,
        part_loops: Option<Value>,
    ) -> (JsonMap<String, Value>, Vec<u8>) {
        let mut data = self.data.clone();
        data.insert(
            "engine_version".to_string(),
            Value::String(engine_version.to_string()),
        );
        data.insert(
            "step_sha256".to_string(),
            step_sha256
                .map(|s| Value::String(s.to_string()))
                .unwrap_or(Value::Null),
        );
        let part = match part_loops {
            Some(l) => l,
            None => match part_shape {
                Some(s) => loops_to_value(&shape_section(s, DEFLECTION_MM)),
                None => Value::Array(Vec::new()),
            },
        };
        data.insert("part".to_string(), part);
        data.insert("tools".to_string(), Value::Object(self.tools.clone()));
        data.insert(
            "operations".to_string(),
            Value::Array(self.operations.iter().cloned().map(Value::Object).collect()),
        );
        data.insert("total_s".to_string(), r_f64(self.t, 3));

        if self.omitted {
            data.insert("motions_omitted".to_string(), Value::Bool(true));
        } else {
            let mut k_map = JsonMap::new();
            for &(name, code) in KINDS {
                k_map.insert(code.to_string(), Value::String(name.to_string()));
            }
            let mut motions_obj = JsonMap::new();
            motions_obj.insert(
                "cols".to_string(),
                Value::Array(
                    ["t_s", "k", "z", "r", "cz", "cr"]
                        .iter()
                        .map(|s| Value::String((*s).to_string()))
                        .collect(),
                ),
            );
            motions_obj.insert("k".to_string(), Value::Object(k_map));
            motions_obj.insert(
                "rows".to_string(),
                Value::Array(
                    self.motions
                        .iter()
                        .map(|r| Value::Array(r.clone()))
                        .collect(),
                ),
            );
            data.insert("motions".to_string(), Value::Object(motions_obj));
        }
        view_file(&data)
    }
}

// py: lathe_cam/view2d.py::append_setup @ 61c646417ff3
pub fn append_setup(
    first: &JsonMap<String, Value>,
    second: &JsonMap<String, Value>,
    gap_s: f64,
    first_setup_id: &str,
    second_setup_id: &str,
) -> JsonMap<String, Value> {
    let mut out = first.clone();
    let start = val_f64(first.get("total_s")).unwrap_or(0.0);
    let shift = start + gap_s;
    let mut rows: Vec<Value> = first
        .get("motions")
        .and_then(Value::as_object)
        .and_then(|m| m.get("rows"))
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    let mut omitted = first
        .get("motions_omitted")
        .and_then(Value::as_bool)
        .unwrap_or(false)
        || second
            .get("motions_omitted")
            .and_then(Value::as_bool)
            .unwrap_or(false);
    if !omitted {
        rows.push(Value::Array(vec![
            r_f64(shift, 3),
            Value::from(kind_code("stop")),
            Value::Null,
            Value::Null,
            Value::Null,
            Value::Null,
        ]));
        if let Some(sec_rows) = second
            .get("motions")
            .and_then(Value::as_object)
            .and_then(|m| m.get("rows"))
            .and_then(Value::as_array)
        {
            for row in sec_rows {
                if let Some(arr) = row.as_array() {
                    if !arr.is_empty() {
                        let t0 = val_f64(arr.first()).unwrap_or(0.0);
                        let mut shifted = Vec::with_capacity(arr.len());
                        shifted.push(r_f64(t0 + shift, 3));
                        shifted.extend_from_slice(&arr[1..]);
                        rows.push(Value::Array(shifted));
                    }
                }
            }
        }
        if rows.len() > MAX_MOTIONS {
            omitted = true;
        }
    }
    if omitted {
        out.shift_remove("motions");
        out.insert("motions_omitted".to_string(), Value::Bool(true));
    } else if let Some(mut first_motions) = first.get("motions").and_then(Value::as_object).cloned()
    {
        first_motions.insert("rows".to_string(), Value::Array(rows));
        out.insert("motions".to_string(), Value::Object(first_motions));
    }

    let mut ops: Vec<Value> = Vec::new();
    if let Some(first_ops) = first.get("operations").and_then(Value::as_array) {
        for op in first_ops {
            if let Some(mut m) = op.as_object().cloned() {
                m.insert(
                    "setup_id".to_string(),
                    Value::String(first_setup_id.to_string()),
                );
                ops.push(Value::Object(m));
            }
        }
    }
    if let Some(sec_ops) = second.get("operations").and_then(Value::as_array) {
        for op in sec_ops {
            if let Some(mut m) = op.as_object().cloned() {
                let t0 = val_f64(m.get("t0_s")).unwrap_or(0.0);
                let t1 = val_f64(m.get("t1_s")).unwrap_or(0.0);
                m.insert(
                    "setup_id".to_string(),
                    Value::String(second_setup_id.to_string()),
                );
                m.insert("t0_s".to_string(), r_f64(t0 + shift, 3));
                m.insert("t1_s".to_string(), r_f64(t1 + shift, 3));
                ops.push(Value::Object(m));
            }
        }
    }
    out.insert("operations".to_string(), Value::Array(ops));

    let mut merged_tools = second
        .get("tools")
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();
    if let Some(first_tools) = first.get("tools").and_then(Value::as_object) {
        for (k, v) in first_tools {
            merged_tools.insert(k.clone(), v.clone());
        }
    }
    out.insert("tools".to_string(), Value::Object(merged_tools));

    let total = shift + val_f64(second.get("total_s")).unwrap_or(0.0);
    let mut s1 = JsonMap::new();
    s1.insert(
        "setup_id".to_string(),
        Value::String(first_setup_id.to_string()),
    );
    s1.insert("t0_s".to_string(), Value::from(0.0));
    s1.insert("t1_s".to_string(), r_f64(start, 3));

    let mut s2 = JsonMap::new();
    s2.insert(
        "setup_id".to_string(),
        Value::String(second_setup_id.to_string()),
    );
    s2.insert("t0_s".to_string(), r_f64(shift, 3));
    s2.insert("t1_s".to_string(), r_f64(total, 3));
    s2.insert("reclamp_s".to_string(), r_f64(gap_s, 3));
    s2.insert(
        "frame".to_string(),
        Value::String(
            "setup 2 frame: the part turned around, Z0 = the new front, -Z toward the chuck"
                .to_string(),
        ),
    );
    s2.insert(
        "stock0".to_string(),
        second.get("stock0").cloned().unwrap_or(Value::Null),
    );
    s2.insert(
        "part".to_string(),
        second.get("part").cloned().unwrap_or(Value::Null),
    );

    out.insert(
        "setups".to_string(),
        Value::Array(vec![Value::Object(s1), Value::Object(s2)]),
    );
    out.insert("total_s".to_string(), r_f64(total, 3));
    out
}

// py: lathe_cam/view2d.py::view_file @ d6078ee735cb
pub fn view_file(data: &JsonMap<String, Value>) -> (JsonMap<String, Value>, Vec<u8>) {
    // (file entry, payload) of a view dict.
    let plain = _plain(&Value::Object(data.clone()));
    // json.dumps(..., separators=(",", ":")): Python float repr, ensure_ascii=True.
    let payload = sc_py::py_json_dumps(&plain, false, Some((",", ":")), true).into_bytes();
    let mut entry = JsonMap::new();
    entry.insert("name".to_string(), Value::String(FILE_NAME.to_string()));
    entry.insert("sha256".to_string(), Value::String(py_sha256_hex(&payload)));
    entry.insert("size_bytes".to_string(), Value::from(payload.len() as i64));
    entry.insert(
        "media_type".to_string(),
        Value::String("application/json".to_string()),
    );
    (entry, payload)
}

// py: lathe_cam/view2d.py::check_total @ b90f174acec4
pub fn check_total(
    view_total_s: Option<f64>,
    cycle_total_s: Option<f64>,
    tolerance_s: f64,
) -> bool {
    // The player time equals the cycle time (rounding only).
    let (Some(a), Some(b)) = (view_total_s, cycle_total_s) else {
        return false;
    };
    let rel_tol = 1e-9;
    (a - b).abs() <= tolerance_s.max(rel_tol * a.abs().max(b.abs()))
}
