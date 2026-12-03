use sc_py::{py_round, py_strip, JsonMap, Value};

pub const THICKNESS_EVIDENCE_COVERAGE_MIN: f64 = 0.70;
pub const THICKNESS_EVIDENCE_VARIATION_MAX: f64 = 0.03;

pub fn classification_guidance(code: &str) -> Option<&'static str> {
    match code {
        "unsupported_body_count" => {
            Some("This STEP contains no solid body. Send one solid part per STEP file.")
        }
        "multiple_parts_not_supported" => Some("Send one part per STEP file."),
        "step_read_error" => Some(
            "OpenCASCADE could not read this STEP file. Verify the export is AP214/AP203 solid geometry, not a corrupt transfer.",
        ),
        "backend_unavailable" => {
            Some("The geometry engine (pythonocc-core) is not available on this server.")
        }
        "geometry_exception" => Some("An unexpected error occurred while reading STEP geometry."),
        "ambiguous" => Some(
            "Process family is ambiguous. The part did not pass the section, sheet-metal, turning, or milling proof thresholds.",
        ),
        "not_sheet_metal" => Some("Press-brake and sheet DXF APIs do not apply to this part."),
        "sheet_analysis_unavailable" => Some(
            "Sheet-metal analysis is missing for this part \u{2014} classification may have failed or the family is not sheet metal.",
        ),
        "blank_id_required" => Some(
            "Multiple bendable blanks are present; blank_id is required for simulation-input.",
        ),
        _ => None,
    }
}

// py: classifier/api_messages.py::guidance_for_error_code @ b4f1ee48ea5e
pub fn guidance_for_error_code(code: Option<&str>, body_count: Option<i64>) -> Option<String> {
    let code = match code {
        Some(c) if !c.is_empty() => c,
        _ => return None,
    };
    if code == "unsupported_body_count" && body_count == Some(0) {
        return Some(
            "This STEP has no solid bodies (surface/mesh shell only). Export a solid sheet-metal model with thickness, not a surface mesh."
                .to_string(),
        );
    }
    classification_guidance(code).map(|s| s.to_string())
}

// py: classifier/api_messages.py::_norm_status @ 9a174654f7ad
pub fn _norm_status(status: Option<&Value>) -> String {
    let raw = match status {
        None | Some(Value::Null) => String::new(),
        Some(Value::String(s)) => s.clone(),
        Some(other) => other.to_string(),
    };
    raw.rsplit('.').next().unwrap_or("").to_lowercase()
}

// py: classifier/api_messages.py::build_capabilities @ 704a1f0663ee
pub fn build_capabilities(classification: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    let status = _norm_status(classification.get("status"));
    let family = classification.get("family").and_then(|v| v.as_str());
    let analysis = classification
        .get("sheet_metal_analysis")
        .and_then(|v| v.as_object());
    let empty_blanks: Vec<Value> = Vec::new();
    let blanks: &[Value] = analysis
        .and_then(|a| a.get("blanks"))
        .and_then(|v| v.as_array())
        .map(|v| v.as_slice())
        .unwrap_or(&empty_blanks);
    let operation_mode = analysis
        .and_then(|a| a.get("operation_mode"))
        .and_then(|v| v.as_str())
        .unwrap_or("indeterminate");
    let classified = status == "classified" && family == Some("sheet_metal");
    let turning_family = status == "classified" && matches!(family, Some("turning" | "turn_mill"));
    let section_family = status == "classified" && family == Some("section");
    let has_bends = blanks.iter().any(|blank| blank_has_bends(blank));
    let bendable_count = blanks.iter().filter(|b| blank_has_bends(b)).count();
    let blank_ids: Vec<Value> = blanks
        .iter()
        .filter_map(|b| {
            let id_val = b.as_object()?.get("id")?;
            if is_truthy(id_val) {
                Some(Value::String(val_to_str(id_val)))
            } else {
                None
            }
        })
        .collect();

    let (dxf_expected, simulation_input, manufacturing) = if !classified {
        ("none", false, false)
    } else if operation_mode == "plate_rolling" {
        ("none", false, true)
    } else if operation_mode == "cut_only" {
        ("production", true, true)
    } else if has_bends {
        let prod_ready = blanks.iter().any(|blank| {
            blank
                .as_object()
                .and_then(|m| m.get("production_dxf_ready"))
                .map(is_truthy)
                .unwrap_or(false)
        });
        (
            if prod_ready { "production" } else { "preview" },
            true,
            true,
        )
    } else {
        (
            if !blanks.is_empty() {
                "production"
            } else {
                "none"
            },
            !blanks.is_empty(),
            true,
        )
    };

    let requires_blank_id = bendable_count > 1;

    let mut messages: Vec<Value> = Vec::new();
    let error = classification
        .get("error_code")
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty())
        .or_else(|| {
            classification
                .get("error")
                .and_then(|v| v.as_object())
                .and_then(|m| m.get("code"))
                .and_then(|v| v.as_str())
                .filter(|s| !s.is_empty())
        });
    if let Some(err_code) = error {
        if let Some(text) = guidance_for_error_code(
            Some(err_code),
            body_count_from_classification(classification),
        ) {
            messages.push(Value::String(text));
        }
    }

    let op_mode_val = if section_family {
        Value::String("section".to_string())
    } else if classified {
        Value::String(operation_mode.to_string())
    } else {
        Value::Null
    };

    let mut out = JsonMap::new();
    out.insert(
        "manufacturing".to_string(),
        Value::Bool(manufacturing || section_family),
    );
    out.insert(
        "simulation_input".to_string(),
        Value::Bool(simulation_input),
    );
    out.insert(
        "operator_instructions".to_string(),
        Value::Bool(simulation_input),
    );
    out.insert("lathe_cam".to_string(), Value::Bool(turning_family));
    out.insert(
        "dxf_expected".to_string(),
        Value::String(dxf_expected.to_string()),
    );
    out.insert("operation_mode".to_string(), op_mode_val);
    out.insert(
        "blank_count".to_string(),
        Value::Number((blanks.len() as i64).into()),
    );
    out.insert("available_blank_ids".to_string(), Value::Array(blank_ids));
    out.insert(
        "requires_blank_id".to_string(),
        Value::Bool(requires_blank_id),
    );
    out.insert("messages".to_string(), Value::Array(messages));
    out
}

// py: classifier/api_messages.py::build_classify_message @ 14d768dc16b8
pub fn build_classify_message(
    classification: &JsonMap<String, Value>,
    capabilities: &JsonMap<String, Value>,
) -> Option<String> {
    let status = _norm_status(classification.get("status"));
    let error_code = classification
        .get("error_code")
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty());
    let error_message = classification
        .get("error_message")
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty());

    if let Some(code) = error_code {
        if let Some(guidance) =
            guidance_for_error_code(Some(code), body_count_from_classification(classification))
        {
            return Some(guidance);
        }
        return Some(
            error_message
                .map(|s| s.to_string())
                .unwrap_or_else(|| code.replace('_', " ")),
        );
    }

    if status == "ambiguous" {
        return classification_guidance("ambiguous").map(|s| s.to_string());
    }

    if status == "unsupported" {
        return error_message
            .map(|s| s.to_string())
            .or_else(|| classification_guidance("unsupported_body_count").map(|s| s.to_string()));
    }

    if let Some(msgs) = capabilities.get("messages").and_then(|v| v.as_array()) {
        if let Some(first) = msgs.first().and_then(|v| v.as_str()) {
            return Some(first.to_string());
        }
    }
    None
}

// py: classifier/api_messages.py::manufacturing_unavailable_detail @ 25f94932cf06
pub fn manufacturing_unavailable_detail(
    classification: &JsonMap<String, Value>,
) -> (String, String) {
    let status = _norm_status(classification.get("status"));
    let family = classification
        .get("family")
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty());
    let error_code = classification
        .get("error_code")
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty());
    let error_message = classification
        .get("error_message")
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty());

    if error_code == Some("unsupported_body_count") {
        let body_count = body_count_from_classification(classification);
        let msg = guidance_for_error_code(Some("unsupported_body_count"), body_count)
            .or_else(|| error_message.map(|s| s.to_string()))
            .unwrap_or_else(|| "No solid body.".to_string());
        return ("unsupported_body_count".to_string(), msg);
    }

    if error_code == Some("multiple_parts_not_supported") {
        return (
            "multiple_parts_not_supported".to_string(),
            classification_guidance("multiple_parts_not_supported")
                .unwrap_or("")
                .to_string(),
        );
    }

    if status == "unsupported" {
        let msg = error_message.map(|s| s.to_string()).unwrap_or_else(|| {
            format!("Classification status is {status}; manufacturing is not available.")
        });
        return ("classification_unsupported".to_string(), msg);
    }

    if status == "error" {
        let msg = error_message
            .map(|s| s.to_string())
            .or_else(|| guidance_for_error_code(error_code, None))
            .unwrap_or_else(|| {
                "Classification failed; manufacturing is not available.".to_string()
            });
        return ("classification_error".to_string(), msg);
    }

    if status == "ambiguous" {
        return (
            "classification_ambiguous".to_string(),
            classification_guidance("ambiguous")
                .unwrap_or("")
                .to_string(),
        );
    }

    if family != Some("sheet_metal") {
        let fam_label = family.unwrap_or("unknown");
        let suffix = classification_guidance("not_sheet_metal").unwrap_or("");
        return (
            "not_sheet_metal".to_string(),
            format!("Part family is {fam_label}, not sheet_metal. {suffix}"),
        );
    }

    (
        "sheet_analysis_unavailable".to_string(),
        classification_guidance("sheet_analysis_unavailable")
            .unwrap_or("")
            .to_string(),
    )
}

// py: classifier/api_messages.py::blank_id_required_detail @ 107b335811d8
pub fn blank_id_required_detail(blanks: &[Value]) -> String {
    let ids: Vec<String> = blanks
        .iter()
        .filter(|b| blank_has_bends(b))
        .filter_map(|b| {
            let id_val = b.as_object()?.get("id")?;
            if is_truthy(id_val) {
                Some(val_to_str(id_val))
            } else {
                None
            }
        })
        .collect();
    let base = classification_guidance("blank_id_required").unwrap_or("");
    if !ids.is_empty() {
        format!("{base} Available blank_id values: {}.", ids.join(", "))
    } else {
        base.to_string()
    }
}

// py: classifier/api_messages.py::body_count_from_classification @ e6baacd5e94d
pub fn body_count_from_classification(classification: &JsonMap<String, Value>) -> Option<i64> {
    if let Some(unfold) = classification
        .get("unfold_test")
        .and_then(|v| v.as_object())
    {
        if let Some(bc) = unfold.get("body_count").and_then(val_to_i64) {
            return Some(bc);
        }
        if let Some(details) = unfold.get("details").and_then(|v| v.as_object()) {
            if let Some(bc) = details.get("body_count").and_then(val_to_i64) {
                return Some(bc);
            }
        }
    }
    let msg = classification
        .get("error_message")
        .and_then(|v| v.as_str())
        .unwrap_or("");
    if let Some((_, tail)) = msg.rsplit_once("found ") {
        if let Ok(parsed) = py_strip(tail, None).parse::<i64>() {
            return Some(parsed);
        }
    }
    let blanks_len = classification
        .get("sheet_metal_analysis")
        .and_then(|v| v.as_object())
        .and_then(|a| a.get("blanks"))
        .and_then(|v| v.as_array())
        .map(|a| a.len())
        .unwrap_or(0);
    if blanks_len > 0 {
        Some(blanks_len as i64)
    } else {
        None
    }
}

// py: classifier/api_messages.py::thickness_evidence @ bdc4a9180fd4
pub fn thickness_evidence(
    classification: &JsonMap<String, Value>,
) -> Option<JsonMap<String, Value>> {
    let unfold = classification
        .get("unfold_test")
        .and_then(|v| v.as_object());
    let status = classification.get("status").and_then(|v| v.as_str());
    let family = classification.get("family").and_then(|v| v.as_str());
    let rolled = status == Some("classified")
        && family == Some("sheet_metal")
        && unfold
            .and_then(|u| u.get("rolled_shell"))
            .map(is_truthy)
            .unwrap_or(false);
    if status != Some("ambiguous") && !rolled {
        return None;
    }
    let candidates = classification
        .get("candidates")
        .and_then(|v| v.as_array())?;
    let first_family = candidates
        .first()
        .and_then(|v| v.as_object())
        .and_then(|m| m.get("family"))
        .and_then(|v| v.as_str());
    if first_family != Some("sheet_metal") {
        return None;
    }
    let unfold = unfold?;
    let value = val_to_f64(unfold.get("dominant_thickness")?)?;
    let coverage = match unfold.get("thickness_coverage") {
        Some(v) if is_truthy(v) => val_to_f64(v)?,
        _ => 0.0,
    };
    let connected = match unfold.get("connected_coverage") {
        Some(v) if is_truthy(v) => val_to_f64(v)?,
        _ => 0.0,
    };
    let variation = match unfold.get("thickness_variation") {
        Some(v) if is_truthy(v) => val_to_f64(v)?,
        _ => 0.0,
    };
    let min_cov = if coverage <= connected {
        coverage
    } else {
        connected
    };
    if !(value > 0.0)
        || min_cov < THICKNESS_EVIDENCE_COVERAGE_MIN
        || variation > THICKNESS_EVIDENCE_VARIATION_MAX
    {
        return None;
    }

    let mut out = JsonMap::new();
    out.insert("value_mm".to_string(), Value::from(py_round(value, 6)));
    out.insert(
        "candidate_family".to_string(),
        Value::String("sheet_metal".to_string()),
    );
    out.insert(
        "method".to_string(),
        unfold.get("method").cloned().unwrap_or(Value::Null),
    );
    out.insert("coverage".to_string(), Value::from(py_round(min_cov, 6)));
    out.insert("variation".to_string(), Value::from(py_round(variation, 6)));
    out.insert("process_decision".to_string(), Value::Bool(false));
    Some(out)
}

fn blank_has_bends(blank: &Value) -> bool {
    blank
        .as_object()
        .and_then(|m| m.get("bends"))
        .map(is_truthy)
        .unwrap_or(false)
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

fn val_to_str(v: &Value) -> String {
    match v {
        Value::String(s) => s.clone(),
        other => other.to_string(),
    }
}

fn val_to_i64(v: &Value) -> Option<i64> {
    match v {
        Value::Number(n) => n.as_i64().or_else(|| n.as_f64().map(|f| f as i64)),
        Value::Bool(b) => Some(if *b { 1 } else { 0 }),
        Value::String(s) => s.trim().parse::<i64>().ok(),
        _ => None,
    }
}

fn val_to_f64(v: &Value) -> Option<f64> {
    match v {
        Value::Number(n) => n.as_f64(),
        Value::Bool(b) => Some(if *b { 1.0 } else { 0.0 }),
        Value::String(s) => s.trim().parse::<f64>().ok(),
        _ => None,
    }
}
