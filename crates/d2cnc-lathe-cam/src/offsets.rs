use sc_py::{
    py_format, py_json_dumps, py_sha256_hex, JsonMap, PyFormatValue, ScError, ScResult, Value,
};

pub const UNITS: &str = "mm";
pub const REFERENCE: &str = "diameter_X_and_profile_spindle_Z_to_TL460_planning_axes";
pub const PRECEDENCE: &[&str] = &[
    "operator_confirmed_manual",
    "operator_confirmed_atp",
    "saved_valid_setup",
    "calculated_offline",
];

// py: lathe_cam/offsets.py::_valid @ 896f73d75e07
pub fn _valid(candidate: Option<&Value>) -> bool {
    let Some(map) = candidate.and_then(|v| v.as_object()) else {
        return false;
    };
    if map.get("valid") != Some(&Value::Bool(true)) {
        return false;
    }
    if map.get("units").and_then(|v| v.as_str()) != Some(UNITS) {
        return false;
    }
    if map.get("reference_convention").and_then(|v| v.as_str()) != Some(REFERENCE) {
        return false;
    }
    for k in ["work_x_diameter_mm", "work_z_mm"] {
        let ok = match map.get(k) {
            Some(Value::Number(n)) => n.as_f64().map(|f| f.is_finite()).unwrap_or(false),
            _ => false,
        };
        if !ok {
            return false;
        }
    }
    true
}

// py: lathe_cam/offsets.py::resolve_offsets @ 728d27d1b982
pub fn resolve_offsets(
    machine: &JsonMap<String, Value>,
    setup: &JsonMap<String, Value>,
    operations: &[Value],
    candidates: Option<&JsonMap<String, Value>>,
) -> JsonMap<String, Value> {
    let tool_assemblies: Vec<JsonMap<String, Value>> = operations
        .iter()
        .filter_map(|op| {
            let asm = op.as_object()?.get("assembly")?.as_object()?;
            if asm.is_empty() {
                return None;
            }
            let ir_ref = asm
                .get("ir_reference")
                .filter(|v| is_truthy(v))
                .cloned()
                .or_else(|| asm.get("z_program_reference").cloned())
                .unwrap_or(Value::Null);
            let mut t = JsonMap::new();
            t.insert(
                "assembly_id".to_string(),
                asm.get("assembly_id").cloned().unwrap_or(Value::Null),
            );
            t.insert(
                "role".to_string(),
                asm.get("role").cloned().unwrap_or(Value::Null),
            );
            t.insert("ir_reference".to_string(), ir_ref);
            t.insert(
                "nose_radius_mm".to_string(),
                asm.get("nose_radius_mm").cloned().unwrap_or(Value::Null),
            );
            t.insert(
                "blade_width_mm".to_string(),
                asm.get("groove_width_mm").cloned().unwrap_or(Value::Null),
            );
            t.insert(
                "blade_tip_radius_mm".to_string(),
                asm.get("tip_radius_mm").cloned().unwrap_or(Value::Null),
            );
            Some(t)
        })
        .collect();

    let mut dependencies = JsonMap::new();
    dependencies.insert(
        "machine_id".to_string(),
        machine.get("machine_id").cloned().unwrap_or(Value::Null),
    );
    dependencies.insert(
        "machine_envelope_source".to_string(),
        machine
            .get("envelope")
            .and_then(|v| v.as_object())
            .and_then(|e| e.get("source"))
            .cloned()
            .unwrap_or(Value::Null),
    );
    dependencies.insert(
        "stock_raw_rear_z_mm".to_string(),
        setup.get("raw_rear_z_mm").cloned().unwrap_or(Value::Null),
    );
    dependencies.insert(
        "stock_raw_front_z_mm".to_string(),
        setup.get("raw_front_z_mm").cloned().unwrap_or(Value::Null),
    );
    dependencies.insert(
        "planned_workpiece_datum".to_string(),
        Value::String("spindle_axis_X0; profile_Z0 unchanged".to_string()),
    );
    dependencies.insert(
        "tool_assemblies".to_string(),
        Value::Array(tool_assemblies.iter().cloned().map(Value::Object).collect()),
    );

    let missing: Vec<String> = ["raw_rear_z_mm", "raw_front_z_mm"]
        .iter()
        .filter(|&&k| matches!(setup.get(k), None | Some(Value::Null)))
        .map(|k| k.to_string())
        .collect();
    if !missing.is_empty() {
        let mut out = JsonMap::new();
        out.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        out.insert("source".to_string(), Value::Null);
        out.insert("units".to_string(), Value::String(UNITS.to_string()));
        out.insert(
            "reference_convention".to_string(),
            Value::String(REFERENCE.to_string()),
        );
        out.insert(
            "missing_dependencies".to_string(),
            Value::Array(missing.into_iter().map(Value::String).collect()),
        );
        out.insert("dependencies".to_string(), Value::Object(dependencies));
        out.insert("confirmed_physical_machine".to_string(), Value::Bool(false));
        return out;
    }

    let raw_rear_z = setup
        .get("raw_rear_z_mm")
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0);
    let mut calculated = JsonMap::new();
    calculated.insert("valid".to_string(), Value::Bool(true));
    calculated.insert("units".to_string(), Value::String(UNITS.to_string()));
    calculated.insert(
        "reference_convention".to_string(),
        Value::String(REFERENCE.to_string()),
    );
    calculated.insert("work_x_diameter_mm".to_string(), Value::from(0.0));
    calculated.insert("work_z_mm".to_string(), Value::from(-raw_rear_z));
    calculated.insert("confirmed_physical_machine".to_string(), Value::Bool(false));
    calculated.insert(
        "measurement_basis".to_string(),
        Value::String("calculated_from_documented_setup".to_string()),
    );

    let mut pool = candidates.cloned().unwrap_or_default();
    pool.insert("calculated_offline".to_string(), Value::Object(calculated));

    let source = PRECEDENCE
        .iter()
        .copied()
        .find(|&name| _valid(pool.get(name)));
    let Some(source_name) = source else {
        let mut out = JsonMap::new();
        out.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        out.insert("source".to_string(), Value::Null);
        out.insert("units".to_string(), Value::String(UNITS.to_string()));
        out.insert(
            "reference_convention".to_string(),
            Value::String(REFERENCE.to_string()),
        );
        out.insert(
            "missing_dependencies".to_string(),
            Value::Array(vec![Value::String("valid_offset_candidate".to_string())]),
        );
        out.insert("dependencies".to_string(), Value::Object(dependencies));
        out.insert("confirmed_physical_machine".to_string(), Value::Bool(false));
        return out;
    };

    let selected = pool
        .get(source_name)
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    let confirmed = matches!(
        source_name,
        "operator_confirmed_manual" | "operator_confirmed_atp"
    ) && selected
        .get("measurement_confirmed")
        .map(is_truthy)
        .unwrap_or(false);

    let work_x = selected
        .get("work_x_diameter_mm")
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0);
    let work_z = selected
        .get("work_z_mm")
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0);

    let mut resolved = JsonMap::new();
    resolved.insert("status".to_string(), Value::String("resolved".to_string()));
    resolved.insert("source".to_string(), Value::String(source_name.to_string()));
    resolved.insert(
        "indicator".to_string(),
        Value::String(
            if source_name == "calculated_offline" {
                "Calculated offsets"
            } else {
                ""
            }
            .to_string(),
        ),
    );
    resolved.insert("units".to_string(), Value::String(UNITS.to_string()));
    resolved.insert(
        "reference_convention".to_string(),
        Value::String(REFERENCE.to_string()),
    );
    resolved.insert(
        "work_offset_code".to_string(),
        Value::String("G54".to_string()),
    );
    resolved.insert("work_x_diameter_mm".to_string(), Value::from(work_x));
    resolved.insert("work_z_mm".to_string(), Value::from(work_z));
    resolved.insert("dependencies".to_string(), Value::Object(dependencies));
    resolved.insert("missing_dependencies".to_string(), Value::Array(Vec::new()));
    resolved.insert(
        "confirmed_physical_machine".to_string(),
        Value::Bool(confirmed),
    );
    resolved.insert(
        "requires_measurement_before_execution".to_string(),
        Value::Bool(!confirmed),
    );
    resolved.insert(
        "precedence".to_string(),
        Value::Array(
            PRECEDENCE
                .iter()
                .map(|s| Value::String((*s).to_string()))
                .collect(),
        ),
    );
    resolved.insert(
        "application_contract".to_string(),
        Value::String("program_work_coordinates_plus_G54_translation_exactly_once".to_string()),
    );
    resolved.insert(
        "tool_reference_note".to_string(),
        Value::String(
            "Tool nose/blade geometry is consumed by path/replay at its declared reference. No second geometry shift is included in G54. Physical turret gauge lengths are unavailable."
                .to_string(),
        ),
    );
    resolved.insert(
        "physical_dependencies_unavailable".to_string(),
        Value::Array(if !confirmed {
            vec![
                Value::String("machine-coordinate spindle-axis location".to_string()),
                Value::String("machine-coordinate jaw-face location".to_string()),
                Value::String("installed turret gauge-line measurements".to_string()),
            ]
        } else {
            Vec::new()
        }),
    );

    let tool_offsets: Vec<Value> = tool_assemblies
        .iter()
        .map(|tool| {
            let mut dep_map = JsonMap::new();
            for (k, v) in tool {
                if k != "assembly_id" && k != "role" {
                    dep_map.insert(k.clone(), v.clone());
                }
            }
            let mut rec = JsonMap::new();
            rec.insert(
                "assembly_id".to_string(),
                tool.get("assembly_id").cloned().unwrap_or(Value::Null),
            );
            rec.insert(
                "role".to_string(),
                tool.get("role").cloned().unwrap_or(Value::Null),
            );
            rec.insert(
                "source".to_string(),
                Value::String(source_name.to_string()),
            );
            rec.insert("units".to_string(), Value::String(UNITS.to_string()));
            rec.insert(
                "reference_convention".to_string(),
                tool.get("ir_reference").cloned().unwrap_or(Value::Null),
            );
            rec.insert("x_geometry_registration_mm".to_string(), Value::from(0.0));
            rec.insert("z_geometry_registration_mm".to_string(), Value::from(0.0));
            rec.insert("dependencies".to_string(), Value::Object(dep_map));
            rec.insert(
                "note".to_string(),
                Value::String(
                    "Zero registration in the declared IR reference; listed nose/blade geometry is already embedded once in path/replay."
                        .to_string(),
                ),
            );
            Value::Object(rec)
        })
        .collect();
    resolved.insert("tool_offsets".to_string(), Value::Array(tool_offsets));

    let serialized = py_json_dumps(&Value::Object(resolved.clone()), true, None, true);
    let sha = py_sha256_hex(serialized.as_bytes());
    resolved.insert("identity_sha256".to_string(), Value::String(sha));
    resolved
}

// py: lathe_cam/offsets.py::transform_point @ 634478e304b3
pub fn transform_point(
    x_diameter_mm: f64,
    z_mm: f64,
    offsets: &JsonMap<String, Value>,
) -> ScResult<(f64, f64)> {
    if offsets.get("status").and_then(|v| v.as_str()) != Some("resolved") {
        return Err(ScError::ValueError("resolved offsets required".to_string()));
    }
    let work_x = offsets
        .get("work_x_diameter_mm")
        .and_then(|v| v.as_f64())
        .ok_or_else(|| ScError::KeyError("missing work_x_diameter_mm".to_string()))?;
    let work_z = offsets
        .get("work_z_mm")
        .and_then(|v| v.as_f64())
        .ok_or_else(|| ScError::KeyError("missing work_z_mm".to_string()))?;
    Ok(((x_diameter_mm + work_x).abs() / 2.0, z_mm + work_z))
}

// py: lathe_cam/offsets.py::verify_machine_placement @ 94415b8a3636
pub fn verify_machine_placement(
    toolpath_ir: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    offsets: &JsonMap<String, Value>,
) -> ScResult<JsonMap<String, Value>> {
    if offsets.get("status").and_then(|v| v.as_str()) != Some("resolved") {
        let missing_joined = offsets
            .get("missing_dependencies")
            .and_then(|v| v.as_array())
            .map(|arr| {
                arr.iter()
                    .filter_map(|v| v.as_str())
                    .collect::<Vec<_>>()
                    .join(", ")
            })
            .unwrap_or_default();
        let mut issue = JsonMap::new();
        issue.insert(
            "code".to_string(),
            Value::String("offset_dependencies_unresolved".to_string()),
        );
        issue.insert("severity".to_string(), Value::String("error".to_string()));
        issue.insert("explanation".to_string(), Value::String(missing_joined));
        let mut out = JsonMap::new();
        out.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert(
            "issues".to_string(),
            Value::Array(vec![Value::Object(issue)]),
        );
        return Ok(out);
    }

    let empty_moves: Vec<Value> = Vec::new();
    let moves = toolpath_ir
        .get("moves")
        .and_then(|v| v.as_array())
        .map(|a| a.as_slice())
        .unwrap_or(&empty_moves);
    let mut points: Vec<(f64, f64)> = Vec::new();
    for move_val in moves {
        let Some(m) = move_val.as_object() else {
            continue;
        };
        let x_mm = m.get("x_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let z_mm = m.get("z_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        points.push(transform_point(x_mm, z_mm, offsets)?);
        for cfg_name in ["g71", "g70"] {
            if let Some(profile) = m
                .get(cfg_name)
                .and_then(|v| v.as_object())
                .and_then(|c| c.get("profile"))
                .and_then(|v| v.as_array())
            {
                for p_val in profile {
                    if let Some(p) = p_val.as_object() {
                        let px = p.get("x_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
                        let pz = p.get("z_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
                        points.push(transform_point(px, pz, offsets)?);
                    }
                }
            }
        }
    }

    if points.is_empty() {
        let mut issue = JsonMap::new();
        issue.insert(
            "code".to_string(),
            Value::String("offset_path_extents_missing".to_string()),
        );
        issue.insert("severity".to_string(), Value::String("error".to_string()));
        issue.insert(
            "explanation".to_string(),
            Value::String("No toolpath extents are available.".to_string()),
        );
        let mut out = JsonMap::new();
        out.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert(
            "issues".to_string(),
            Value::Array(vec![Value::Object(issue)]),
        );
        return Ok(out);
    }

    let env = machine.get("envelope").and_then(|v| v.as_object());
    let x_max = env
        .and_then(|e| e.get("x_travel_mm"))
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0);
    let z_max = env
        .and_then(|e| e.get("z_travel_mm"))
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0);

    let min_xr = points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let max_xr = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
    let min_zs = points.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
    let max_zs = points.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);

    let mut issues: Vec<Value> = Vec::new();
    if min_xr < -1e-9 || (x_max != 0.0 && max_xr > x_max + 1e-9) {
        let s_min = py_format(".3f", min_xr)?;
        let s_max = py_format(".3f", max_xr)?;
        let s_lim = py_format(".3f", x_max)?;
        let mut iss = JsonMap::new();
        iss.insert(
            "code".to_string(),
            Value::String("offset_x_placement_exceeds_travel".to_string()),
        );
        iss.insert("severity".to_string(), Value::String("error".to_string()));
        iss.insert(
            "explanation".to_string(),
            Value::String(format!(
                "Placed radius extent [{s_min}, {s_max}] exceeds [0, {s_lim}] mm."
            )),
        );
        issues.push(Value::Object(iss));
    }
    if min_zs < -1e-9 || (z_max != 0.0 && max_zs > z_max + 1e-9) {
        let s_min = py_format(".3f", min_zs)?;
        let s_max = py_format(".3f", max_zs)?;
        let s_lim = py_format(".3f", z_max)?;
        let mut iss = JsonMap::new();
        iss.insert(
            "code".to_string(),
            Value::String("offset_z_placement_exceeds_travel".to_string()),
        );
        iss.insert("severity".to_string(), Value::String("error".to_string()));
        iss.insert(
            "explanation".to_string(),
            Value::String(format!(
                "Placed Z extent [{s_min}, {s_max}] exceeds [0, {s_lim}] mm."
            )),
        );
        issues.push(Value::Object(iss));
    }

    let move_xs: Vec<f64> = moves
        .iter()
        .filter_map(|m| m.as_object()?.get("x_mm")?.as_f64())
        .collect();
    let move_zs: Vec<f64> = moves
        .iter()
        .filter_map(|m| m.as_object()?.get("z_mm")?.as_f64())
        .collect();
    let work_x_min = move_xs.iter().copied().fold(f64::INFINITY, f64::min);
    let work_x_max = move_xs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let work_z_min = move_zs.iter().copied().fold(f64::INFINITY, f64::min);
    let work_z_max = move_zs.iter().copied().fold(f64::NEG_INFINITY, f64::max);

    let mut work_extents = JsonMap::new();
    work_extents.insert("x_diameter_min_mm".to_string(), Value::from(work_x_min));
    work_extents.insert("x_diameter_max_mm".to_string(), Value::from(work_x_max));
    work_extents.insert("z_min_mm".to_string(), Value::from(work_z_min));
    work_extents.insert("z_max_mm".to_string(), Value::from(work_z_max));

    let mut machine_extents = JsonMap::new();
    machine_extents.insert("x_radius_min_mm".to_string(), Value::from(min_xr));
    machine_extents.insert("x_radius_max_mm".to_string(), Value::from(max_xr));
    machine_extents.insert("z_min_mm".to_string(), Value::from(min_zs));
    machine_extents.insert("z_max_mm".to_string(), Value::from(max_zs));

    let mut machine_limits = JsonMap::new();
    machine_limits.insert("x_radius_mm".to_string(), Value::from(x_max));
    machine_limits.insert("z_mm".to_string(), Value::from(z_max));

    let ok = issues.is_empty();
    let mut out = JsonMap::new();
    out.insert(
        "status".to_string(),
        Value::String(if ok { "passed" } else { "failed" }.to_string()),
    );
    out.insert("ok".to_string(), Value::Bool(ok));
    out.insert("issues".to_string(), Value::Array(issues));
    out.insert(
        "source".to_string(),
        offsets.get("source").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "offset_identity_sha256".to_string(),
        offsets
            .get("identity_sha256")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert("work_extents".to_string(), Value::Object(work_extents));
    out.insert(
        "machine_extents".to_string(),
        Value::Object(machine_extents),
    );
    out.insert("machine_limits".to_string(), Value::Object(machine_limits));
    out.insert(
        "offset_application_count".to_string(),
        Value::Number(1.into()),
    );
    Ok(out)
}

fn is_truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().map(|f| f != 0.0).unwrap_or(false),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    }
}
