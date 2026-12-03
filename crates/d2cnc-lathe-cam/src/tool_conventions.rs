use sc_py::{py_strip, JsonMap, ScError, ScResult, Value};

// py: lathe_cam/tool_conventions.py::blade_cutting_width @ d70a4c4a5093
pub fn blade_cutting_width(assembly: &JsonMap<String, Value>) -> ScResult<f64> {
    let value = assembly.get("groove_width_mm");
    let Some(val) = value else {
        return Err(ScError::ValueError(
            "Selected blade cutting-edge width is missing".to_string(),
        ));
    };
    if val.is_null() || val.is_boolean() {
        return Err(ScError::ValueError(
            "Selected blade cutting-edge width is missing".to_string(),
        ));
    }
    let width = match val {
        Value::Number(n) => n
            .as_f64()
            .ok_or_else(|| ScError::ValueError("invalid width".to_string()))?,
        Value::String(s) => s.trim().parse::<f64>().map_err(|_| {
            ScError::ValueError(format!("could not convert string to float: '{s}'"))
        })?,
        _ => {
            return Err(ScError::TypeError(
                "float() argument must be a string or a real number".to_string(),
            ))
        }
    };
    if !width.is_finite() || width <= 0.0 {
        return Err(ScError::ValueError(
            "Selected blade cutting-edge width must be finite and positive".to_string(),
        ));
    }
    Ok(width)
}

// py: lathe_cam/tool_conventions.py::blade_edges @ 6d2ed80997bd
pub fn blade_edges(z: f64, width: f64, reference: &str) -> ScResult<(f64, f64)> {
    if reference == "insert_centerline" {
        return Ok((z - width / 2.0, z + width / 2.0));
    }
    if reference == "free_side_edge" {
        return Ok((z - width, z));
    }
    Err(ScError::ValueError(
        "Blade Z reference must be insert centerline or free-side edge".to_string(),
    ))
}

// py: lathe_cam/tool_conventions.py::assembly_tool_convention @ f91f2bf8f0bd
pub fn assembly_tool_convention(
    assembly: Option<&JsonMap<String, Value>>,
    role: &str,
) -> ScResult<JsonMap<String, Value>> {
    let row = assembly.cloned().unwrap_or_default();
    let role_l = if !role.is_empty() {
        role.to_lowercase()
    } else {
        row.get("role")
            .and_then(|v| v.as_str())
            .unwrap_or("")
            .to_lowercase()
    };

    let nose_r = _opt_float(row.get("nose_radius_mm"))?;
    let tip_r = _opt_float(row.get("tip_radius_mm"))?;
    let mut insert_w = _opt_float(row.get("groove_width_mm"))?;

    let declared_ir = opt_truthy_str(&row, "ir_reference")
        .or_else(|| opt_truthy_str(&row, "z_program_reference"));
    let (ir_ref, cutting_ref, posted_ref) = if matches!(role_l.as_str(), "od_profile" | "od_finish")
    {
        (
            declared_ir
                .clone()
                .unwrap_or_else(|| "nose_centre".to_string()),
            opt_truthy_str(&row, "cutting_boundary_reference")
                .unwrap_or_else(|| "nose_radius_envelope".to_string()),
            opt_truthy_str(&row, "posted_offset_reference")
                .unwrap_or_else(|| "turret_wear_offset_nose".to_string()),
        )
    } else if matches!(role_l.as_str(), "od_rough" | "face") {
        (
            declared_ir.clone().unwrap_or_else(|| "contour".to_string()),
            opt_truthy_str(&row, "cutting_boundary_reference")
                .unwrap_or_else(|| "programmed_diameter".to_string()),
            opt_truthy_str(&row, "posted_offset_reference")
                .unwrap_or_else(|| "turret_wear_offset_nose".to_string()),
        )
    } else if matches!(role_l.as_str(), "partoff" | "groove_external") {
        (
            opt_truthy_str(&row, "z_program_reference")
                .or_else(|| opt_truthy_str(&row, "ir_reference"))
                .unwrap_or_else(|| "insert_centerline".to_string()),
            opt_truthy_str(&row, "cutting_boundary_reference")
                .unwrap_or_else(|| "insert_width_edges".to_string()),
            opt_truthy_str(&row, "posted_offset_reference")
                .unwrap_or_else(|| "turret_wear_offset_insert".to_string()),
        )
    } else if matches!(role_l.as_str(), "drill" | "bore") {
        (
            opt_truthy_str(&row, "ir_reference").unwrap_or_else(|| "tool_axis_tip".to_string()),
            opt_truthy_str(&row, "cutting_boundary_reference")
                .unwrap_or_else(|| "drill_diameter".to_string()),
            opt_truthy_str(&row, "posted_offset_reference")
                .unwrap_or_else(|| "turret_wear_offset_tip".to_string()),
        )
    } else {
        (
            opt_truthy_str(&row, "ir_reference").unwrap_or_else(|| "unspecified".to_string()),
            opt_truthy_str(&row, "cutting_boundary_reference")
                .unwrap_or_else(|| "unspecified".to_string()),
            opt_truthy_str(&row, "posted_offset_reference")
                .unwrap_or_else(|| "unspecified".to_string()),
        )
    };

    let mut missing: Vec<String> = Vec::new();
    if declared_ir.is_none() {
        missing.push("ir_reference".to_string());
    }
    let supported_refs = [
        "nose_centre",
        "theoretical_tip",
        "sharp_tip",
        "contour",
        "insert_centerline",
        "free_side_edge",
        "tool_axis_tip",
    ];
    if !supported_refs.contains(&ir_ref.as_str()) {
        missing.push("ir_reference".to_string());
    }
    let geom_assumed = row.get("geometry_assumed").map(is_truthy).unwrap_or(false);
    let ref_assumed = row.get("reference_assumed").map(is_truthy).unwrap_or(false)
        && row.get("reference_basis").and_then(|v| v.as_str())
            != Some("declared_teaching_assumption");
    if geom_assumed || ref_assumed {
        missing.push("confirmed_cutting_geometry".to_string());
    }
    if matches!(role_l.as_str(), "od_profile" | "od_finish")
        && nose_r.map(|r| r <= 0.0).unwrap_or(true)
    {
        missing.push("nose_radius_mm".to_string());
    }
    if matches!(role_l.as_str(), "partoff" | "groove_external") {
        match blade_cutting_width(&row) {
            Ok(w) => insert_w = Some(w),
            Err(_) => missing.push("groove_width_mm".to_string()),
        }
    }
    if ir_ref.is_empty() || ir_ref == "unspecified" {
        missing.push("ir_reference".to_string());
    }
    let code = py_strip(
        row.get("insert_code")
            .and_then(|v| v.as_str())
            .unwrap_or(""),
        None,
    )
    .to_uppercase();
    if matches!(role_l.as_str(), "od_profile" | "od_finish")
        && matches!(code.as_str(), "" | "UNKNOWN" | "NONE")
        && matches!(row.get("nose_radius_mm"), None | Some(Value::Null))
        && !missing.iter().any(|m| m == "nose_radius_mm")
    {
        missing.push("nose_radius_mm".to_string());
    }

    let status = if missing.is_empty() {
        "ok"
    } else {
        "unresolved"
    };

    let mut ir_to_posted = JsonMap::new();
    ir_to_posted.insert(
        "kind".to_string(),
        Value::String("identity_teaching_proposal".to_string()),
    );
    ir_to_posted.insert(
        "note".to_string(),
        Value::String(format!(
            "Teaching dialect posts T-codes with wear offsets assumed coincident with {ir_ref}; shop offset tables are unconfirmed."
        )),
    );
    ir_to_posted.insert("confirmed".to_string(), Value::Bool(false));

    let mut diam_interp = JsonMap::new();
    diam_interp.insert(
        "programmed_x".to_string(),
        Value::String("diameter_mode".to_string()),
    );
    diam_interp.insert(
        "cutting_boundary_from_nose_centre_od".to_string(),
        Value::String(
            "contour_diameter = programmed_diameter - 2 * nose_radius when ir_reference=nose_centre and cutting_boundary_reference=nose_radius_envelope"
                .to_string(),
        ),
    );

    let mut out = JsonMap::new();
    out.insert("status".to_string(), Value::String(status.to_string()));
    out.insert(
        "verification_basis".to_string(),
        row.get("reference_basis")
            .cloned()
            .unwrap_or_else(|| Value::String("declared_assembly_data".to_string())),
    );
    out.insert("machine_setup_confirmed".to_string(), Value::Bool(false));
    out.insert("role".to_string(), Value::String(role_l));
    out.insert(
        "assembly_id".to_string(),
        row.get("assembly_id").cloned().unwrap_or(Value::Null),
    );
    out.insert("ir_reference".to_string(), Value::String(ir_ref));
    out.insert(
        "cutting_boundary_reference".to_string(),
        Value::String(cutting_ref),
    );
    out.insert(
        "posted_offset_reference".to_string(),
        Value::String(posted_ref),
    );
    out.insert(
        "nose_radius_mm".to_string(),
        nose_r.map(Value::from).unwrap_or(Value::Null),
    );
    out.insert(
        "tip_radius_mm".to_string(),
        tip_r.map(Value::from).unwrap_or(Value::Null),
    );
    out.insert(
        "insert_width_mm".to_string(),
        insert_w.map(Value::from).unwrap_or(Value::Null),
    );
    out.insert(
        "orientation".to_string(),
        row.get("orientation").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "insert_code".to_string(),
        row.get("insert_code").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "missing_fields".to_string(),
        Value::Array(missing.into_iter().map(Value::String).collect()),
    );
    out.insert(
        "ir_to_posted_transform".to_string(),
        Value::Object(ir_to_posted),
    );
    out.insert(
        "diameter_interpretation".to_string(),
        Value::Object(diam_interp),
    );
    Ok(out)
}

// py: lathe_cam/tool_conventions.py::reconstruct_od_cutting_diameter_mm @ 1ff53eab40b3
pub fn reconstruct_od_cutting_diameter_mm(
    programmed_x_dia: f64,
    convention: &JsonMap<String, Value>,
) -> JsonMap<String, Value> {
    if convention.get("status").and_then(|v| v.as_str()) != Some("ok") {
        let mut out = JsonMap::new();
        out.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        out.insert(
            "reason".to_string(),
            Value::String("tool_convention_incomplete".to_string()),
        );
        out.insert(
            "missing_fields".to_string(),
            Value::Array(
                convention
                    .get("missing_fields")
                    .and_then(|v| v.as_array())
                    .cloned()
                    .unwrap_or_default(),
            ),
        );
        return out;
    }
    let ir_ref = convention.get("ir_reference").and_then(|v| v.as_str());
    let cut_ref = convention
        .get("cutting_boundary_reference")
        .and_then(|v| v.as_str());
    let nose_r = convention.get("nose_radius_mm").and_then(|v| v.as_f64());

    if ir_ref == Some("nose_centre") && cut_ref == Some("nose_radius_envelope") {
        let Some(nr) = nose_r else {
            let mut out = JsonMap::new();
            out.insert(
                "status".to_string(),
                Value::String("unresolved".to_string()),
            );
            out.insert(
                "reason".to_string(),
                Value::String("nose_radius_missing".to_string()),
            );
            return out;
        };
        let cutting_dia = programmed_x_dia - 2.0 * nr;
        let mut out = JsonMap::new();
        out.insert("status".to_string(), Value::String("ok".to_string()));
        out.insert(
            "programmed_diameter_mm".to_string(),
            Value::from(programmed_x_dia),
        );
        out.insert(
            "cutting_boundary_diameter_mm".to_string(),
            Value::from(cutting_dia),
        );
        out.insert("nose_radius_mm".to_string(), Value::from(nr));
        out.insert(
            "relation".to_string(),
            Value::String("cutting = programmed - 2*Rn".to_string()),
        );
        return out;
    }
    if matches!(ir_ref, Some("theoretical_tip" | "sharp_tip")) {
        let mut out = JsonMap::new();
        out.insert("status".to_string(), Value::String("ok".to_string()));
        out.insert(
            "programmed_diameter_mm".to_string(),
            Value::from(programmed_x_dia),
        );
        out.insert(
            "cutting_boundary_diameter_mm".to_string(),
            Value::from(programmed_x_dia),
        );
        out.insert(
            "relation".to_string(),
            Value::String("tip_reference_identity".to_string()),
        );
        return out;
    }
    let mut out = JsonMap::new();
    out.insert(
        "status".to_string(),
        Value::String("unresolved".to_string()),
    );
    out.insert(
        "reason".to_string(),
        Value::String("unsupported_reference_mapping".to_string()),
    );
    out.insert(
        "ir_reference".to_string(),
        convention
            .get("ir_reference")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert(
        "cutting_boundary_reference".to_string(),
        convention
            .get("cutting_boundary_reference")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out
}

// py: lathe_cam/tool_conventions.py::_opt_float @ c20a70d20716
pub fn _opt_float(value: Option<&Value>) -> ScResult<Option<f64>> {
    let Some(val) = value else {
        return Ok(None);
    };
    match val {
        Value::Null => Ok(None),
        Value::String(s) if s.is_empty() => Ok(None),
        Value::Number(n) => Ok(n.as_f64()),
        Value::Bool(b) => Ok(Some(if *b { 1.0 } else { 0.0 })),
        Value::String(s) => {
            s.trim().parse::<f64>().map(Some).map_err(|_| {
                ScError::ValueError(format!("could not convert string to float: '{s}'"))
            })
        }
        _ => Err(ScError::TypeError(
            "float() argument must be a string or a real number".to_string(),
        )),
    }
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

fn opt_truthy_str(row: &JsonMap<String, Value>, key: &str) -> Option<String> {
    let v = row.get(key)?;
    if !is_truthy(v) {
        return None;
    }
    match v {
        Value::String(s) => Some(s.clone()),
        other => Some(other.to_string()),
    }
}
