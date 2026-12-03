//! Conservative cylindrical preparation, certified against the unchanged B-rep.
//!
//! This is a geometric stock-removal stage, not a cutter/holder simulation. It never
//! authorizes IR or NC. Original faces remain unfinished. OCC runs in the bounded
//! CAM worker. No thread specifications or part-specific dimensions are used.

use d2cnc_classifier::models::{FaceFeature, StepGeometry};
use sc_occ::gp::{gp_Ax2, gp_Ax3, gp_Dir, gp_Pnt, gp_Trsf};
use sc_occ::BRepAdaptor::BRepAdaptor_Curve;
use sc_occ::BRepAlgoAPI::BRepAlgoAPI_Cut;
use sc_occ::BRepBndLib::brepbndlib;
use sc_occ::BRepBuilderAPI::BRepBuilderAPI_Transform;
use sc_occ::BRepCheck::BRepCheck_Analyzer;
use sc_occ::BRepGProp::brepgprop;
use sc_occ::BRepPrimAPI::BRepPrimAPI_MakeCylinder;
use sc_occ::BRepTools::breptools;
use sc_occ::Bnd::Bnd_Box;
use sc_occ::GProp::GProp_GProps;
use sc_occ::GeomAbs::{GeomAbs_Circle, GeomAbs_Line};
use sc_occ::TopAbs::{TopAbs_EDGE, TopAbs_FACE};
use sc_occ::TopExp::TopExp_Explorer;
use sc_occ::TopoDS::{topods, TopoDS_Shape};
use sc_py::{
    py_json_dumps, py_sha256_hex, py_sum_f64, IndexMap, JsonMap, ScError, ScResult, Value,
};

pub const EMPTY_MM3: f64 = 1e-6;
pub const ALLOWANCE_MM: f64 = 0.25; // Explicit teaching preparation allowance, not a tolerance.

fn value_to_f64(v: &Value) -> Option<f64> {
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

fn parse_py_float(v: &Value) -> ScResult<f64> {
    if let Some(f) = value_to_f64(v) {
        return Ok(f);
    }
    if let Some(b) = v.as_bool() {
        return Ok(if b { 1.0 } else { 0.0 });
    }
    if let Some(s) = v.as_str() {
        return s
            .trim()
            .parse::<f64>()
            .map_err(|_| ScError::ValueError(format!("could not convert string to float: '{s}'")));
    }
    Err(ScError::TypeError(format!(
        "float() argument must be a string or a real number, not '{v}'"
    )))
}

fn value_truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => {
            if let Some(i) = n.as_i64() {
                i != 0
            } else if let Some(u) = n.as_u64() {
                u != 0
            } else if let Some(f) = n.as_f64() {
                f != 0.0
            } else {
                false
            }
        }
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    }
}

fn extract_vec3(v: &Value) -> ScResult<Vec<f64>> {
    let arr = v
        .as_array()
        .ok_or_else(|| ScError::TypeError("expected sequence of floats".to_string()))?;
    arr.iter().map(parse_py_float).collect()
}

fn axis_map_from_tuple(
    origin: Option<(f64, f64, f64)>,
    direction: Option<(f64, f64, f64)>,
) -> JsonMap<String, Value> {
    let mut m = JsonMap::new();
    m.insert(
        "origin".to_string(),
        match origin {
            Some((x, y, z)) => Value::Array(vec![Value::from(x), Value::from(y), Value::from(z)]),
            None => Value::Null,
        },
    );
    m.insert(
        "direction".to_string(),
        match direction {
            Some((x, y, z)) => Value::Array(vec![Value::from(x), Value::from(y), Value::from(z)]),
            None => Value::Null,
        },
    );
    m
}

// py: lathe_cam/intermediate.py::_volume @ fa67c69990da
pub fn _volume(shape: &TopoDS_Shape) -> ScResult<f64> {
    let mut p = GProp_GProps::new();
    brepgprop::VolumeProperties(shape, &mut p).map_err(|e| ScError::RuntimeError(e.to_string()))?;
    Ok(p.Mass().abs())
}

// py: lathe_cam/intermediate.py::_cut @ d6612a504b93
pub fn _cut(a: &TopoDS_Shape, b: &TopoDS_Shape) -> ScResult<TopoDS_Shape> {
    let mut op = BRepAlgoAPI_Cut::new(a, b).map_err(|e| ScError::RuntimeError(e.to_string()))?;
    op.Build()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    if !op.IsDone() {
        return Err(ScError::ValueError(
            "Stock Boolean failed or returned invalid geometry.".to_string(),
        ));
    }
    let sh = op
        .Shape()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let valid = !sh.IsNull()
        && BRepCheck_Analyzer::new(&sh)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?
            .IsValid();
    if !valid {
        return Err(ScError::ValueError(
            "Stock Boolean failed or returned invalid geometry.".to_string(),
        ));
    }
    Ok(sh)
}

// py: lathe_cam/intermediate.py::_cylinder @ 03da195d922a
pub fn _cylinder(radius: f64, low: f64, high: f64) -> ScResult<TopoDS_Shape> {
    let dir = gp_Dir::new(0.0, 0.0, 1.0).map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let ax2 = gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, low), &dir)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let mut cyl = BRepPrimAPI_MakeCylinder::new(&ax2, radius, high - low)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    cyl.Shape()
        .map_err(|e| ScError::RuntimeError(e.to_string()))
}

// py: lathe_cam/intermediate.py::_frame_shape @ b1a2702fae44
pub fn _frame_shape(
    geometry: &StepGeometry,
    origin: &[f64],
    direction: &[f64],
) -> ScResult<TopoDS_Shape> {
    let shape = geometry
        .shape_ref()
        .ok_or_else(|| ScError::TypeError("geometry.shape is None".to_string()))?;
    if origin.len() < 3 || direction.len() < 3 {
        return Err(ScError::ValueError(
            "origin and direction must have 3 elements".to_string(),
        ));
    }
    let mut tr = gp_Trsf::new();
    let dir = gp_Dir::new(direction[0], direction[1], direction[2])
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let ax3 = gp_Ax3::new_pn(&gp_Pnt::new(origin[0], origin[1], origin[2]), &dir)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    tr.SetTransformationFrom(&ax3)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let mut tf = BRepBuilderAPI_Transform::new(shape, &tr, true)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    tf.Shape().map_err(|e| ScError::RuntimeError(e.to_string()))
}

// py: lathe_cam/intermediate.py::_bounds @ 0a61fbca160f
pub fn _bounds(shape: &TopoDS_Shape) -> ScResult<(f64, f64, f64, f64, f64, f64)> {
    let mut box_ = Bnd_Box::new();
    brepbndlib::AddOptimal_with(shape, &mut box_, false, true)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    box_.Get().map_err(|e| ScError::RuntimeError(e.to_string()))
}

// py: lathe_cam/intermediate.py::_same_axis @ d360497c9f53
pub fn _same_axis(
    axis: &JsonMap<String, Value>,
    origin: &[f64],
    direction: &[f64],
) -> ScResult<bool> {
    let d_val = axis
        .get("direction")
        .ok_or_else(|| ScError::KeyError("direction".to_string()))?;
    let d = extract_vec3(d_val)?;
    let n = py_sum_f64(d.iter().map(|v| v * v), 0.0).sqrt();
    if n == 0.0
        || py_sum_f64(d.iter().zip(direction.iter()).map(|(a, b)| a * b / n), 0.0).abs() < 0.999999
    {
        return Ok(false);
    }
    let o_val = axis
        .get("origin")
        .ok_or_else(|| ScError::KeyError("origin".to_string()))?;
    let o = extract_vec3(o_val)?;
    let delta: Vec<f64> = o.iter().zip(origin.iter()).map(|(a, b)| a - b).collect();
    let along = py_sum_f64(delta.iter().zip(direction.iter()).map(|(a, b)| a * b), 0.0);
    let perp = py_sum_f64(
        delta
            .iter()
            .zip(direction.iter())
            .map(|(a, b)| (a - along * b).powi(2)),
        0.0,
    )
    .sqrt();
    Ok(perp < 1e-5)
}

// py: lathe_cam/intermediate.py::outline_evidence @ d33be9378710
pub fn outline_evidence(
    geometry: &StepGeometry,
    origin: &[f64],
    direction: &[f64],
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let shape = geometry
        .shape_ref()
        .ok_or_else(|| ScError::TypeError("geometry.shape is None".to_string()))?;
    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    let mut exp = TopExp_Explorer::new(shape, TopAbs_FACE)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let mut index: i64 = 0;
    let mut by_id: IndexMap<i64, &FaceFeature> = IndexMap::new();
    for f in &geometry.face_features {
        by_id.insert(f.index, f);
    }
    while exp.More() {
        let cur = exp
            .Current()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let face = topods::Face(&cur).map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let f = *by_id
            .get(&index)
            .ok_or_else(|| ScError::KeyError(index.to_string()))?;
        if f.surface_type == "plane" {
            if let Some(normal) = f.normal {
                let dot = py_sum_f64(
                    [normal.0, normal.1, normal.2]
                        .iter()
                        .zip(direction.iter())
                        .map(|(a, b)| a * b),
                    0.0,
                );
                if dot.abs() > 0.999999 {
                    let wire = breptools::OuterWire(&face)
                        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                    let mut edges = TopExp_Explorer::new(&wire, TopAbs_EDGE)
                        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                    let mut curves: Vec<Value> = Vec::new();
                    let mut circular = true;
                    while edges.More() {
                        let e_cur = edges
                            .Current()
                            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                        let edge = topods::Edge(&e_cur)
                            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                        let c = BRepAdaptor_Curve::new(&edge)
                            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                        let lo = c.FirstParameter();
                        let hi = c.LastParameter();
                        let ctype = c.GetType();
                        let kind = if ctype == GeomAbs_Line {
                            "line"
                        } else if ctype == GeomAbs_Circle {
                            "circle"
                        } else {
                            "curve"
                        };
                        let mut points: Vec<Value> = Vec::with_capacity(33);
                        for i in 0..33 {
                            let p = c
                                .Value(lo + (hi - lo) * (i as f64) / 32.0)
                                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                            points.push(Value::Array(vec![
                                Value::from(p.X()),
                                Value::from(p.Y()),
                                Value::from(p.Z()),
                            ]));
                        }
                        let mut item = JsonMap::new();
                        item.insert("kind".to_string(), Value::from(kind));
                        item.insert("points".to_string(), Value::Array(points));
                        if ctype == GeomAbs_Circle {
                            let circ = c
                                .Circle()
                                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                            let loc = circ.Location();
                            let center = vec![
                                Value::from(loc.X()),
                                Value::from(loc.Y()),
                                Value::from(loc.Z()),
                            ];
                            item.insert("radius_mm".to_string(), Value::from(circ.Radius()));
                            item.insert("center".to_string(), Value::Array(center.clone()));
                            let ax_dir = circ.Axis().Direction();
                            let mut circ_axis = JsonMap::new();
                            circ_axis.insert("origin".to_string(), Value::Array(center));
                            circ_axis.insert(
                                "direction".to_string(),
                                Value::Array(vec![
                                    Value::from(ax_dir.X()),
                                    Value::from(ax_dir.Y()),
                                    Value::from(ax_dir.Z()),
                                ]),
                            );
                            circular &= _same_axis(&circ_axis, origin, direction)?;
                        } else {
                            circular = false;
                        }
                        if ctype == GeomAbs_Line {
                            let p_lo = c
                                .Value(lo)
                                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                            let p_hi = c
                                .Value(hi)
                                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
                            item.insert("length_mm".to_string(), Value::from(p_lo.Distance(&p_hi)));
                        }
                        curves.push(Value::Object(item));
                        edges.Next();
                    }
                    if !curves.is_empty() {
                        let axial_pos = py_sum_f64(
                            [f.center.0, f.center.1, f.center.2]
                                .iter()
                                .zip(origin.iter())
                                .zip(direction.iter())
                                .map(|((a, b), d)| (a - b) * d),
                            0.0,
                        );
                        let mut row = JsonMap::new();
                        row.insert("face_id".to_string(), Value::from(index));
                        row.insert("axial_position_mm".to_string(), Value::from(axial_pos));
                        row.insert(
                            "outline".to_string(),
                            Value::from(if circular { "circular" } else { "noncircular" }),
                        );
                        row.insert("curves".to_string(), Value::Array(curves));
                        row.insert(
                            "required_operation".to_string(),
                            Value::from(if circular {
                                "Turning candidate"
                            } else {
                                "Secondary contour milling; not finished by circular preparation"
                            }),
                        );
                        row.insert("status".to_string(), Value::from("remaining"));
                        rows.push(row);
                    }
                }
            }
        }
        index += 1;
        exp.Next();
    }
    Ok(rows)
}

// py: lathe_cam/intermediate.py::thread_tool_compatibility @ 5e195ee449d4
pub fn thread_tool_compatibility(
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    let regions = config
        .get("regions")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("regions".to_string()))?;
    let empty_assemblies: Vec<Value> = Vec::new();
    let assemblies = machine
        .get("assemblies")
        .and_then(Value::as_array)
        .unwrap_or(&empty_assemblies);
    for region_val in regions {
        let region = region_val
            .as_object()
            .ok_or_else(|| ScError::TypeError("region must be dict".to_string()))?;
        let values = region
            .get("teaching_geometry_values")
            .and_then(Value::as_object)
            .ok_or_else(|| ScError::KeyError("teaching_geometry_values".to_string()))?;
        let side = values
            .get("side")
            .and_then(Value::as_str)
            .ok_or_else(|| ScError::KeyError("side".to_string()))?;
        let role = format!("thread_{side}");
        let region_id = region
            .get("region_id")
            .ok_or_else(|| ScError::KeyError("region_id".to_string()))?;
        for tool_val in assemblies {
            let tool = tool_val
                .as_object()
                .ok_or_else(|| ScError::TypeError("tool must be dict".to_string()))?;
            if tool.get("role").and_then(Value::as_str) != Some(role.as_str()) {
                continue;
            }
            let minimum_val = tool.get("min_bore_mm").cloned().unwrap_or(Value::Null);
            let bore_val = values
                .get("minor_diameter_mm")
                .cloned()
                .unwrap_or(Value::Null);
            let minimum = value_to_f64(&minimum_val);
            let bore = value_to_f64(&bore_val);
            let incompatible = role == "thread_internal"
                && minimum.is_some()
                && bore.is_some()
                && bore.unwrap() < minimum.unwrap();
            let assembly_id = tool
                .get("assembly_id")
                .ok_or_else(|| ScError::KeyError("assembly_id".to_string()))?;
            let mut row = JsonMap::new();
            row.insert("region_id".to_string(), region_id.clone());
            row.insert("assembly_id".to_string(), assembly_id.clone());
            row.insert("measured_minor_diameter_mm".to_string(), bore_val);
            row.insert("minimum_bore_mm".to_string(), minimum_val);
            row.insert(
                "status".to_string(),
                Value::from(if incompatible {
                    "incompatible"
                } else {
                    "unverified"
                }),
            );
            row.insert(
                "reason".to_string(),
                Value::from(if incompatible {
                    "Measured bore is smaller than configured minimum; do not override the tool restriction."
                } else {
                    "Pitch range, insert form, entry envelope, reach, mounting and clearance require verification."
                }),
            );
            row.insert("machining_verified".to_string(), Value::from(false));
            rows.push(row);
        }
    }
    Ok(rows)
}

// py: lathe_cam/intermediate.py::prepare_intermediate @ d42b00bc62b9
pub fn prepare_intermediate(
    geometry: &StepGeometry,
    config: &JsonMap<String, Value>,
    axis: &JsonMap<String, Value>,
    stock_definition: Option<&JsonMap<String, Value>>,
    face_allowance_mm: f64,
    mut progress: Option<&mut dyn FnMut(&str)>,
) -> ScResult<JsonMap<String, Value>> {
    let mut report = |message: &str| {
        if let Some(cb) = progress.as_deref_mut() {
            cb(message);
        }
    };
    let source_sha_val = match &geometry.source_sha256 {
        Some(s) => Value::from(s.clone()),
        None => Value::Null,
    };
    let mut result = JsonMap::new();
    result.insert(
        "schema_version".to_string(),
        Value::from("turning-preparation/v1"),
    );
    result.insert("source_sha256".to_string(), source_sha_val.clone());
    result.insert(
        "target_kind".to_string(),
        Value::from("conservative_cylindrical_preparation"),
    );
    result.insert("status".to_string(), Value::from("blocked"));
    result.insert(
        "scope".to_string(),
        Value::from(
            "Original solid containment and ordered geometric removal only; no cutter/holder or thread simulation.",
        ),
    );
    result.insert("allowance_mm".to_string(), Value::from(ALLOWANCE_MM));
    result.insert("checks".to_string(), Value::Object(JsonMap::new()));
    result.insert("issues".to_string(), Value::Array(Vec::new()));
    result.insert(
        "complete_part_geometry_verified".to_string(),
        Value::from(false),
    );
    result.insert("toolpath_eligible".to_string(), Value::from(false));
    result.insert("teaching_nc_eligible".to_string(), Value::from(false));
    result.insert("remaining_operations".to_string(), Value::Array(Vec::new()));
    result.insert(
        "missing_capabilities".to_string(),
        Value::Array(vec![
            Value::from("preparation_tool_IR_and_cutter_sweep_verification"),
            Value::from("setup_and_retained_grip_verification"),
        ]),
    );
    result.insert(
        "remaining_thread_capabilities".to_string(),
        Value::Array(vec![
            Value::from("spindle_synchronized_thread_IR"),
            Value::from("thread_aware_ordered_material_removal"),
        ]),
    );

    let cfg_sha = config.get("geometry_sha256").and_then(Value::as_str);
    let geom_ready = config
        .get("geometry_configuration_ready")
        .map(value_truthy)
        .unwrap_or(false);
    let target_ok = config
        .get("target_geometry_verification")
        .and_then(Value::as_object)
        .and_then(|m| m.get("ok"))
        .map(value_truthy)
        .unwrap_or(false);
    if cfg_sha != geometry.source_sha256.as_deref() || !geom_ready || !target_ok {
        if let Some(Value::Array(issues)) = result.get_mut("issues") {
            issues.push(Value::from(
                "Verified original-STEP teaching geometry configuration is required.",
            ));
        }
        return Ok(result);
    }

    let selected_val = axis
        .get("evaluated")
        .filter(|v| value_truthy(v))
        .or_else(|| axis.get("selected").filter(|v| value_truthy(v)));
    let Some(selected) = selected_val.and_then(Value::as_object) else {
        if let Some(Value::Array(issues)) = result.get_mut("issues") {
            issues.push(Value::from("No geometric preparation axis available."));
        }
        return Ok(result);
    };

    let origin = extract_vec3(
        selected
            .get("origin")
            .ok_or_else(|| ScError::KeyError("origin".to_string()))?,
    )?;
    let raw_direction = extract_vec3(
        selected
            .get("direction")
            .ok_or_else(|| ScError::KeyError("direction".to_string()))?,
    )?;
    let norm = py_sum_f64(raw_direction.iter().map(|x| x * x), 0.0).sqrt();
    let direction: Vec<f64> = raw_direction.iter().map(|x| x / norm).collect();
    let orientation_confirmed =
        axis.get("status").and_then(Value::as_str) == Some("human_confirmed");
    let mut axis_info = JsonMap::new();
    axis_info.insert(
        "origin".to_string(),
        Value::Array(origin.iter().copied().map(Value::from).collect()),
    );
    axis_info.insert(
        "direction".to_string(),
        Value::Array(direction.iter().copied().map(Value::from).collect()),
    );
    axis_info.insert(
        "orientation_confirmed".to_string(),
        Value::from(orientation_confirmed),
    );
    result.insert("axis".to_string(), Value::Object(axis_info));
    let mut missing_inputs: Vec<Value> = if orientation_confirmed {
        Vec::new()
    } else {
        vec![Value::from("spindle_axis_orientation_confirmation")]
    };
    missing_inputs.push(Value::from(
        "preparation_workholding_and_access_confirmation",
    ));
    result.insert("missing_inputs".to_string(), Value::Array(missing_inputs));

    let run_res: ScResult<()> = (|| {
        report("Building conservative intermediate turning target");
        let outlines = outline_evidence(geometry, &origin, &direction)?;
        result.insert(
            "outlines".to_string(),
            Value::Array(outlines.iter().cloned().map(Value::Object).collect()),
        );
        let regions = config
            .get("regions")
            .and_then(Value::as_array)
            .ok_or_else(|| ScError::KeyError("regions".to_string()))?;
        let mut remaining_ops: Vec<Value> = Vec::new();
        for region_val in regions {
            let region = region_val
                .as_object()
                .ok_or_else(|| ScError::TypeError("region must be dict".to_string()))?;
            let values = region
                .get("teaching_geometry_values")
                .and_then(Value::as_object)
                .ok_or_else(|| ScError::KeyError("teaching_geometry_values".to_string()))?;
            let side = values
                .get("side")
                .and_then(Value::as_str)
                .ok_or_else(|| ScError::KeyError("side".to_string()))?;
            let reg_axis = values
                .get("axis")
                .and_then(Value::as_object)
                .ok_or_else(|| ScError::KeyError("axis".to_string()))?;
            let same = _same_axis(reg_axis, &origin, &direction)?;
            let mut op = JsonMap::new();
            op.insert(
                "region_id".to_string(),
                region
                    .get("region_id")
                    .ok_or_else(|| ScError::KeyError("region_id".to_string()))?
                    .clone(),
            );
            op.insert(
                "face_ids".to_string(),
                region
                    .get("face_ids")
                    .ok_or_else(|| ScError::KeyError("face_ids".to_string()))?
                    .clone(),
            );
            op.insert(
                "operation".to_string(),
                Value::from(format!(
                    "{side}{}",
                    if same {
                        " thread machining"
                    } else {
                        " thread machining in a secondary setup; off spindle axis"
                    }
                )),
            );
            op.insert("axis".to_string(), Value::Object(reg_axis.clone()));
            op.insert("status".to_string(), Value::from("remaining"));
            remaining_ops.push(Value::Object(op));
        }
        for face in &geometry.face_features {
            if face.surface_type == "cylinder" {
                let face_axis = axis_map_from_tuple(face.axis_origin, face.axis_direction);
                if !_same_axis(&face_axis, &origin, &direction)? {
                    let ax_o = face
                        .axis_origin
                        .ok_or_else(|| ScError::TypeError("axis_origin is None".to_string()))?;
                    let ax_d = face
                        .axis_direction
                        .ok_or_else(|| ScError::TypeError("axis_direction is None".to_string()))?;
                    let mut ax_out = JsonMap::new();
                    ax_out.insert(
                        "origin".to_string(),
                        Value::Array(vec![
                            Value::from(ax_o.0),
                            Value::from(ax_o.1),
                            Value::from(ax_o.2),
                        ]),
                    );
                    ax_out.insert(
                        "direction".to_string(),
                        Value::Array(vec![
                            Value::from(ax_d.0),
                            Value::from(ax_d.1),
                            Value::from(ax_d.2),
                        ]),
                    );
                    let mut op = JsonMap::new();
                    op.insert(
                        "face_ids".to_string(),
                        Value::Array(vec![Value::from(face.index)]),
                    );
                    op.insert("status".to_string(), Value::from("remaining"));
                    op.insert(
                        "operation".to_string(),
                        Value::from("Secondary off-axis drilling/machining; review hole intent"),
                    );
                    op.insert("axis".to_string(), Value::Object(ax_out));
                    remaining_ops.push(Value::Object(op));
                }
            }
        }
        for r in &outlines {
            if r.get("outline").and_then(Value::as_str) == Some("noncircular") {
                let mut op = JsonMap::new();
                op.insert(
                    "face_ids".to_string(),
                    Value::Array(vec![r.get("face_id").cloned().unwrap_or(Value::Null)]),
                );
                op.insert(
                    "operation".to_string(),
                    r.get("required_operation").cloned().unwrap_or(Value::Null),
                );
                op.insert("status".to_string(), Value::from("remaining"));
                remaining_ops.push(Value::Object(op));
            }
        }
        let mut finish_op = JsonMap::new();
        finish_op.insert(
            "operation".to_string(),
            Value::from(
                "Finish original surfaces and verify all residual material; preparation is not finished-part coverage",
            ),
        );
        finish_op.insert(
            "face_ids".to_string(),
            Value::Array(
                geometry
                    .face_features
                    .iter()
                    .map(|f| Value::from(f.index))
                    .collect(),
            ),
        );
        finish_op.insert("status".to_string(), Value::from("remaining"));
        remaining_ops.push(Value::Object(finish_op));
        result.insert(
            "remaining_operations".to_string(),
            Value::Array(remaining_ops),
        );

        let original = _frame_shape(geometry, &origin, &direction)?;
        let (xmin, ymin, zmin, xmax, ymax, zmax) = _bounds(&original)?;
        let low = zmin - ALLOWANCE_MM;
        let high = zmax + ALLOWANCE_MM;
        let bound_radius =
            sc_py::py_hypot(xmin.abs().max(xmax.abs()), ymin.abs().max(ymax.abs())) + ALLOWANCE_MM;
        let mut radii: Vec<f64> = Vec::new();
        for f in &geometry.face_features {
            if f.surface_type == "cylinder" {
                if let Some(r) = f.radius {
                    if r != 0.0 {
                        let face_axis = axis_map_from_tuple(f.axis_origin, f.axis_direction);
                        if _same_axis(&face_axis, &origin, &direction)? {
                            radii.push(r);
                        }
                    }
                }
            }
        }
        for region_val in regions {
            let region = region_val
                .as_object()
                .ok_or_else(|| ScError::TypeError("region must be dict".to_string()))?;
            let values = region
                .get("teaching_geometry_values")
                .and_then(Value::as_object)
                .ok_or_else(|| ScError::KeyError("teaching_geometry_values".to_string()))?;
            let reg_axis = values
                .get("axis")
                .and_then(Value::as_object)
                .ok_or_else(|| ScError::KeyError("axis".to_string()))?;
            if _same_axis(reg_axis, &origin, &direction)? {
                let major = values
                    .get("major_diameter_mm")
                    .ok_or_else(|| ScError::KeyError("major_diameter_mm".to_string()))
                    .and_then(parse_py_float)?;
                radii.push(major / 2.0);
            }
        }
        let max_radii = radii.into_iter().reduce(f64::max).unwrap_or(bound_radius);
        let mut radius = bound_radius.min(max_radii + ALLOWANCE_MM);
        let mut outer = _cylinder(radius, low, high)?;
        // Analytic candidates do not certify a flange/freeform envelope. Exact
        // original-minus-envelope failure expands to the conservative B-rep box.
        if _volume(&_cut(&original, &outer)?)? > EMPTY_MM3 {
            radius = bound_radius;
            outer = _cylinder(radius, low, high)?;
        }
        let mut bore_radii: Vec<f64> = Vec::new();
        for region_val in regions {
            let region = region_val
                .as_object()
                .ok_or_else(|| ScError::TypeError("region must be dict".to_string()))?;
            let values = region
                .get("teaching_geometry_values")
                .and_then(Value::as_object)
                .ok_or_else(|| ScError::KeyError("teaching_geometry_values".to_string()))?;
            if values.get("side").and_then(Value::as_str) == Some("internal") {
                let reg_axis = values
                    .get("axis")
                    .and_then(Value::as_object)
                    .ok_or_else(|| ScError::KeyError("axis".to_string()))?;
                if _same_axis(reg_axis, &origin, &direction)? {
                    let minor = values
                        .get("minor_diameter_mm")
                        .ok_or_else(|| ScError::KeyError("minor_diameter_mm".to_string()))
                        .and_then(parse_py_float)?;
                    bore_radii.push(minor / 2.0 - ALLOWANCE_MM);
                }
            }
        }
        let mut bore = 0.0_f64.max(bore_radii.into_iter().reduce(f64::min).unwrap_or(0.0));
        let mut target = if bore != 0.0 {
            _cut(&outer, &_cylinder(bore, low - 1.0, high + 1.0)?)?
        } else {
            outer.clone()
        };
        let mut missing = _volume(&_cut(&original, &target)?)?;
        if missing > EMPTY_MM3 && bore != 0.0 {
            if let Some(Value::Array(issues)) = result.get_mut("issues") {
                issues.push(Value::from(
                    "Through-bore preparation would remove original material; retained a solid core (blind/interrupted/off-axis bore).",
                ));
            }
            bore = 0.0;
            target = outer;
            missing = _volume(&_cut(&original, &target)?)?;
        }
        let mut orig_check = JsonMap::new();
        orig_check.insert("ok".to_string(), Value::from(missing <= EMPTY_MM3));
        orig_check.insert("missing_volume_mm3".to_string(), Value::from(missing));
        orig_check.insert("limit_mm3".to_string(), Value::from(EMPTY_MM3));
        if let Some(Value::Object(checks)) = result.get_mut("checks") {
            checks.insert(
                "original_containment".to_string(),
                Value::Object(orig_check),
            );
        }
        if missing > EMPTY_MM3 {
            return Err(ScError::ValueError(
                "Intermediate target does not contain the original solid.".to_string(),
            ));
        }
        let target_vol = _volume(&target)?;
        let mut target_map = JsonMap::new();
        target_map.insert("outer_radius_mm".to_string(), Value::from(radius));
        target_map.insert("bore_radius_mm".to_string(), Value::from(bore));
        target_map.insert(
            "axial_extent_mm".to_string(),
            Value::Array(vec![Value::from(low), Value::from(high)]),
        );
        target_map.insert("volume_mm3".to_string(), Value::from(target_vol));
        target_map.insert("frame".to_string(), Value::from("selected_axis"));
        target_map.insert(
            "original_faces_finished".to_string(),
            Value::Array(Vec::new()),
        );
        let hash_payload = Value::Array(vec![
            result.get("source_sha256").cloned().unwrap_or(Value::Null),
            result.get("axis").cloned().unwrap_or(Value::Null),
            Value::Object(target_map.clone()),
        ]);
        result.insert("target".to_string(), Value::Object(target_map));
        let dumped = py_json_dumps(&hash_payload, true, None, true);
        result.insert(
            "target_sha256".to_string(),
            Value::from(py_sha256_hex(dumped.as_bytes())),
        );

        let empty_stock = JsonMap::new();
        let stock = stock_definition.unwrap_or(&empty_stock);
        if !face_allowance_mm.is_finite() || face_allowance_mm < 0.0 {
            return Err(ScError::ValueError(
                "Face allowance must be finite and nonnegative.".to_string(),
            ));
        }
        let stock_diameter = match stock.get("diameter_mm") {
            Some(v) if value_truthy(v) => parse_py_float(v)?,
            _ => 2.0 * radius + 2.0,
        };
        let stock_radius = stock_diameter / 2.0;
        let stock_length = match stock.get("length_mm") {
            Some(v) if value_truthy(v) => parse_py_float(v)?,
            _ => high - low + 2.0 * face_allowance_mm,
        };
        if !stock_radius.is_finite()
            || !stock_length.is_finite()
            || stock_radius < radius
            || stock_length < high - low
        {
            return Err(ScError::ValueError(
                "Supplied stock cannot contain the intermediate target; no removal or paths approved.".to_string(),
            ));
        }
        // Geometric blank is centred axially. It has no asserted chuck/grip.
        let stock_low = low - (stock_length - (high - low)) / 2.0;
        let stock_high = stock_low + stock_length;
        let initial = _cylinder(stock_radius, stock_low, stock_high)?;
        let stock_missing = _volume(&_cut(&target, &initial)?)?;
        let mut stock_check = JsonMap::new();
        stock_check.insert("ok".to_string(), Value::from(stock_missing <= EMPTY_MM3));
        stock_check.insert("missing_volume_mm3".to_string(), Value::from(stock_missing));
        if let Some(Value::Object(checks)) = result.get_mut("checks") {
            checks.insert("stock_containment".to_string(), Value::Object(stock_check));
        }
        let mut stock_out = JsonMap::new();
        stock_out.insert("diameter_mm".to_string(), Value::from(stock_radius * 2.0));
        stock_out.insert("length_mm".to_string(), Value::from(stock_length));
        stock_out.insert(
            "axial_extent_mm".to_string(),
            Value::Array(vec![Value::from(stock_low), Value::from(stock_high)]),
        );
        stock_out.insert(
            "face_allowance_each_end_mm".to_string(),
            Value::from((stock_length - (high - low)) / 2.0),
        );
        stock_out.insert(
            "requested_face_allowance_mm".to_string(),
            Value::from(face_allowance_mm),
        );
        stock_out.insert(
            "basis".to_string(),
            Value::from(if !stock.is_empty() {
                "user dimensions"
            } else {
                "teaching proposal; physical stock and grip unconfirmed"
            }),
        );
        result.insert("stock".to_string(), Value::Object(stock_out));

        report("Verifying ordered geometric preparation removal");
        let mut operations: Vec<Value> = Vec::new();
        let mut state = initial;
        // Independently construct removal volumes, rather than using stock-target
        // as the operation or comparing the target to itself.
        let mut cutters: Vec<(&str, TopoDS_Shape)> = Vec::new();
        if stock_high - high > 1e-7 {
            cutters.push((
                "front_face_preparation",
                _cylinder(stock_radius + 1.0, high, stock_high + 1.0)?,
            ));
        }
        if low - stock_low > 1e-7 {
            cutters.push((
                "rear_face_preparation_requires_separate_access",
                _cylinder(stock_radius + 1.0, stock_low - 1.0, low)?,
            ));
        }
        if stock_radius - radius > 1e-7 {
            let outer_cyl = _cylinder(stock_radius + 1.0, low - 1.0, high + 1.0)?;
            let inner_cyl = _cylinder(radius, low - 2.0, high + 2.0)?;
            cutters.push(("outer_cylinder_preparation", _cut(&outer_cyl, &inner_cyl)?));
        }
        if bore != 0.0 {
            cutters.push((
                "axial_bore_preparation",
                _cylinder(bore, low - 1.0, high + 1.0)?,
            ));
        }
        for (name, removal) in cutters {
            let before = _volume(&state)?;
            let after = _cut(&state, &removal)?;
            // Original <= target was checked above. Checking target <= each
            // remaining state proves original preservation transitively without
            // repeating costly threaded B-rep Booleans for every operation.
            let damage = _volume(&_cut(&target, &after)?)?;
            if damage > EMPTY_MM3 {
                return Err(ScError::ValueError(format!(
                    "Preparation removal damages original geometry: {name}"
                )));
            }
            let after_vol = _volume(&after)?;
            let mut op = JsonMap::new();
            op.insert("operation".to_string(), Value::from(name));
            op.insert(
                "removed_volume_mm3".to_string(),
                Value::from(before - after_vol),
            );
            op.insert("target_missing_volume_mm3".to_string(), Value::from(damage));
            op.insert(
                "original_preserved_by_containment".to_string(),
                Value::from(true),
            );
            op.insert("status".to_string(), Value::from("geometry_verified"));
            op.insert("execution_status".to_string(), Value::from("not_evaluated"));
            operations.push(Value::Object(op));
            state = after;
        }
        let miss = _volume(&_cut(&target, &state)?)?;
        let excess = _volume(&_cut(&state, &target)?)?;
        result.insert("operations".to_string(), Value::Array(operations));
        let mut ordered_check = JsonMap::new();
        ordered_check.insert(
            "ok".to_string(),
            Value::from(miss <= EMPTY_MM3 && excess <= EMPTY_MM3),
        );
        ordered_check.insert("missing_volume_mm3".to_string(), Value::from(miss));
        ordered_check.insert("excess_volume_mm3".to_string(), Value::from(excess));
        ordered_check.insert(
            "basis".to_string(),
            Value::from(
                "ordered analytic removal solids; not synchronized threading or cutter sweeps",
            ),
        );
        let has_remaining = result
            .get("remaining_operations")
            .map(value_truthy)
            .unwrap_or(false);
        let rem_mat = _volume(&target)? - _volume(&original)?;
        let mut rem_check = JsonMap::new();
        rem_check.insert("ok".to_string(), Value::from(has_remaining));
        rem_check.insert(
            "original_faces_finished".to_string(),
            Value::Array(Vec::new()),
        );
        rem_check.insert("remaining_material_mm3".to_string(), Value::from(rem_mat));
        let all_ok = if let Some(Value::Object(checks)) = result.get_mut("checks") {
            checks.insert("ordered_removal".to_string(), Value::Object(ordered_check));
            checks.insert("remaining_operations".to_string(), Value::Object(rem_check));
            checks.values().all(|c| {
                c.as_object()
                    .and_then(|m| m.get("ok"))
                    .map(value_truthy)
                    .unwrap_or(false)
            })
        } else {
            false
        };
        result.insert(
            "status".to_string(),
            Value::from(if all_ok {
                "geometry_verified"
            } else {
                "blocked"
            }),
        );
        Ok(())
    })();

    if let Err(exc) = run_res {
        match exc {
            ScError::ValueError(msg) | ScError::RuntimeError(msg) | ScError::TypeError(msg) => {
                if let Some(Value::Array(issues)) = result.get_mut("issues") {
                    issues.push(Value::from(msg));
                }
            }
            other => return Err(other),
        }
    }
    Ok(result)
}
