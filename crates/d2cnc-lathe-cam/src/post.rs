//! Post toolpath IR to teaching Fanuc-style NC.

use sc_py::{py_float_repr, py_round0, IndexMap, JsonMap, ScError, ScResult, Value};

use crate::nc_verify::verify_emitted_nc;
use crate::tooling::parse_production_tcode;

/// Assumed G54 park used only as teaching index position — not a verified machine home.
pub const TEACHING_INDEX_X_MM: f64 = 200.0;
pub const TEACHING_INDEX_Z_MM: f64 = 50.0;

fn value_truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().is_some_and(|x| x != 0.0),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    }
}

fn py_fmt_val(v: Option<&Value>) -> String {
    match v {
        None | Some(Value::Null) => "None".to_string(),
        Some(Value::String(s)) => s.clone(),
        Some(Value::Bool(b)) => {
            if *b {
                "True".to_string()
            } else {
                "False".to_string()
            }
        }
        Some(Value::Number(n)) => {
            if let Some(i) = n.as_i64() {
                i.to_string()
            } else if let Some(u) = n.as_u64() {
                u.to_string()
            } else if let Some(f) = n.as_f64() {
                py_float_repr(f)
            } else {
                n.to_string()
            }
        }
        Some(other) => other.to_string(),
    }
}

fn parse_float(v: &Value) -> ScResult<f64> {
    if let Some(f) = v.as_f64() {
        return Ok(f);
    }
    if let Some(i) = v.as_i64() {
        return Ok(i as f64);
    }
    if let Some(u) = v.as_u64() {
        return Ok(u as f64);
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

fn first_truthy_float(candidates: &[Option<&Value>], default: f64) -> ScResult<f64> {
    for c in candidates {
        if let Some(v) = c.filter(|v| value_truthy(v)) {
            return parse_float(v);
        }
    }
    Ok(default)
}

fn parse_int(v: &Value) -> ScResult<i64> {
    if let Some(i) = v.as_i64() {
        return Ok(i);
    }
    if let Some(u) = v.as_u64() {
        return i64::try_from(u).map_err(|_| ScError::ValueError("integer overflow".to_string()));
    }
    if let Some(f) = v.as_f64() {
        return Ok(f as i64);
    }
    if let Some(s) = v.as_str() {
        return s
            .trim()
            .parse::<i64>()
            .map_err(|_| ScError::ValueError(format!("invalid literal for int(): '{s}'")));
    }
    Err(ScError::TypeError(format!(
        "int() argument must be numeric, not '{v}'"
    )))
}

// py: lathe_cam/post.py::post_tl460_gcode @ fecf76b7c5a2
pub fn post_tl460_gcode(
    toolpath_ir: &JsonMap<String, Value>,
    process_plan: &JsonMap<String, Value>,
    verification: &JsonMap<String, Value>,
    program_name: &str,
    dialect: &str,
    detailed_comments: bool,
) -> ScResult<JsonMap<String, Value>> {
    let empty_vec: Vec<Value> = Vec::new();
    let empty_map = JsonMap::new();
    let moves = toolpath_ir
        .get("moves")
        .and_then(Value::as_array)
        .unwrap_or(&empty_vec);
    let allows_preview = match verification.get("allows_teaching_preview") {
        Some(v) => value_truthy(v),
        None => !moves.is_empty(),
    };
    if !allows_preview || moves.is_empty() {
        let message = if moves.is_empty() {
            "No toolpath generated."
        } else {
            "Candidate toolpath generated\u{2014}verification failed; teaching NC withheld."
        };
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::from(false));
        out.insert("output_class".to_string(), Value::from("blocked"));
        out.insert("dialect".to_string(), Value::from(dialect));
        out.insert("gcode".to_string(), Value::Null);
        out.insert("teaching_preview".to_string(), Value::from(false));
        out.insert("validated_machine_ready".to_string(), Value::from(false));
        out.insert("message".to_string(), Value::from(message));
        out.insert(
            "issues".to_string(),
            verification
                .get("issues")
                .filter(|v| value_truthy(v))
                .cloned()
                .unwrap_or_else(|| Value::Array(Vec::new())),
        );
        return Ok(out);
    }

    let stock = process_plan
        .get("stock")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let stock_dia = first_truthy_float(
        &[
            toolpath_ir.get("stock_diameter_mm"),
            stock.get("diameter_mm"),
        ],
        0.0,
    )?;
    let stock_len = first_truthy_float(
        &[toolpath_ir.get("stock_length_mm"), stock.get("length_mm")],
        0.0,
    )?;
    let finished_len = first_truthy_float(
        &[
            toolpath_ir.get("finished_length_mm"),
            stock.get("finished_length_mm"),
            toolpath_ir.get("part_length_mm"),
        ],
        0.0,
    )?;

    let plan_offsets = process_plan
        .get("resolved_offsets")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let offsets = toolpath_ir
        .get("resolved_offsets")
        .and_then(Value::as_object)
        .filter(|m| !m.is_empty())
        .unwrap_or(plan_offsets);
    if offsets.get("status").and_then(Value::as_str) != Some("resolved")
        || offsets.get("identity_sha256") != plan_offsets.get("identity_sha256")
    {
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::from(false));
        out.insert("output_class".to_string(), Value::from("blocked"));
        out.insert("gcode".to_string(), Value::Null);
        out.insert("teaching_preview".to_string(), Value::from(false));
        out.insert("validated_machine_ready".to_string(), Value::from(false));
        out.insert(
            "message".to_string(),
            Value::from("A single matching resolved offset set is required."),
        );
        return Ok(out);
    }

    let metrics = toolpath_ir
        .get("path_metrics")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let mut tip_notes: Vec<Option<String>> = Vec::new();
    if let Some(plan_issues) = process_plan.get("issues").and_then(Value::as_array) {
        for issue_val in plan_issues {
            let Some(issue) = issue_val.as_object() else {
                continue;
            };
            if matches!(
                issue.get("code").and_then(Value::as_str),
                Some("recess_corner_tip_geometry_unresolved" | "undercut_multi_plunge_strategy")
            ) {
                let note = issue
                    .get("message")
                    .filter(|v| value_truthy(v))
                    .or_else(|| issue.get("explanation").filter(|v| value_truthy(v)))
                    .map(|v| py_fmt_val(Some(v)));
                tip_notes.push(note);
            }
        }
    }

    let offset_source = py_fmt_val(Some(
        offsets
            .get("source")
            .ok_or_else(|| ScError::KeyError("source".to_string()))?,
    ));
    let offset_ref =
        py_fmt_val(Some(offsets.get("reference_convention").ok_or_else(
            || ScError::KeyError("reference_convention".to_string()),
        )?));
    let offset_units = py_fmt_val(Some(
        offsets
            .get("units")
            .ok_or_else(|| ScError::KeyError("units".to_string()))?,
    ));
    let work_x = parse_float(
        offsets
            .get("work_x_diameter_mm")
            .ok_or_else(|| ScError::KeyError("work_x_diameter_mm".to_string()))?,
    )?;
    let work_z = parse_float(
        offsets
            .get("work_z_mm")
            .ok_or_else(|| ScError::KeyError("work_z_mm".to_string()))?,
    )?;
    let confirmed_phys = offsets
        .get("confirmed_physical_machine")
        .map(value_truthy)
        .unwrap_or(false);

    let mut lines: Vec<String> = vec![
        "%".to_string(),
        program_name.to_string(),
        "(Generic CNC Lathe / ISO tooling \u{2014} TEACHING PREVIEW, NOT MACHINE-READY)".to_string(),
        "(Controller identity unconfirmed; Fanuc-style teaching dialect only)".to_string(),
        "(X is diameter mode by teaching assumption \u{2014} not established by G21)".to_string(),
        format!("(Material: {})", py_fmt_val(process_plan.get("material_type"))),
        format!("(Stock Dia {stock_dia:.1} x {stock_len:.1} mm)"),
        format!(
            "(Finished length {finished_len:.1} mm \u{2014} confirm chuck grip / stickout)"
        ),
        format!(
            "(Index park X{TEACHING_INDEX_X_MM:.0} Z{TEACHING_INDEX_Z_MM:.0} is teaching-assumed, not machine-verified)"
        ),
        format!("(OFFSET SOURCE {offset_source} / {offset_ref} / {offset_units})"),
        format!("(G54 TABLE VALUE X{work_x:.3} Z{work_z:.3}; applied once by G54)"),
        if !confirmed_phys {
            "(Calculated/saved offsets require measurement confirmation before machine execution)"
                .to_string()
        } else {
            "(Offsets measurement-confirmed)".to_string()
        },
        "(NC uses explicit moves \u{2014} groove canned cycles not verified for this dialect)"
            .to_string(),
    ];

    if !metrics.is_empty() {
        lines.push(format!(
            "(Path estimate: {} moves, cut {} mm, air {} mm, ~{} min)",
            py_fmt_val(metrics.get("move_count")),
            py_fmt_val(metrics.get("cutting_distance_mm")),
            py_fmt_val(metrics.get("air_travel_mm")),
            py_fmt_val(metrics.get("estimated_time_min")),
        ));
    }
    for note in tip_notes.iter().take(2).flatten() {
        if !note.is_empty() {
            lines.push(format!("({})", _comment_text(note, 110)));
        }
    }
    lines.push("G21 G40 G80".to_string());
    lines.push("G99".to_string());
    lines.push("G18".to_string());
    lines.push("G54".to_string());

    let mut current_tool: Option<String> = None;
    let mut current_rpm: Option<i64> = None;
    let mut coolant_on = false;
    let tool_labels = _tool_labels(toolpath_ir, process_plan);

    for move_val in moves {
        let move_map = move_val
            .as_object()
            .ok_or_else(|| ScError::TypeError("move must be dict".to_string()))?;
        let tool_id = move_map
            .get("tool_id")
            .filter(|v| value_truthy(v))
            .and_then(Value::as_str);
        if let Some(tid) = tool_id {
            if current_tool.as_deref() != Some(tid) {
                // Clearance / index move with the CURRENT tool before turret index.
                if detailed_comments {
                    lines.push(
                        "(clearance before tool change \u{2014} teaching park, not verified machine home)"
                            .to_string(),
                    );
                }
                lines.push(format!(
                    "G00 X{} Z{}",
                    _fmt(TEACHING_INDEX_X_MM),
                    _fmt(TEACHING_INDEX_Z_MM)
                ));
                let digits: String = tid.chars().filter(|ch| ch.is_ascii_digit()).collect();
                let mut num = if digits.is_empty() {
                    "01".to_string()
                } else {
                    digits
                };
                if num.len() < 2 {
                    num = format!("{num:0>2}");
                }
                let token = if num.len() >= 4 {
                    num.clone()
                } else {
                    num[..2].to_string()
                };
                let parsed = parse_production_tcode(Some(&Value::String(token)), 8);
                if !parsed.get("ok").map(value_truthy).unwrap_or(false) {
                    return Err(ScError::ValueError(py_fmt_val(parsed.get("issue"))));
                }
                if detailed_comments {
                    let num_int: i64 = num.parse().unwrap_or(1);
                    lines.push(format!(
                        "(proposed turret station {num_int} / offset {num_int} \u{2014} teaching assignment)"
                    ));
                }
                lines.push(format!("T{num}{num}"));
                if let Some(label) = tool_labels.get(tid) {
                    if !label.is_empty() {
                        lines.push(format!("({label})"));
                    }
                }
                if !coolant_on {
                    lines.push("M08".to_string());
                    coolant_on = true;
                }
                current_tool = Some(tid.to_string());
            }
        }

        if let Some(rpm_val) = move_map.get("spindle_rpm").filter(|v| !v.is_null()) {
            let rpm_int = py_round0(parse_float(rpm_val)?)?;
            if current_rpm != Some(rpm_int) {
                current_rpm = Some(rpm_int);
                lines.push(format!("G97 S{rpm_int} M03"));
            }
        }

        let mtype = move_map.get("move_type").and_then(Value::as_str);
        if mtype == Some("g71") {
            lines.extend(_emit_g71(move_map, detailed_comments)?);
            continue;
        }
        if mtype == Some("g70") {
            lines.extend(_emit_g70(move_map)?);
            continue;
        }

        let comment = move_map
            .get("comment")
            .filter(|v| value_truthy(v))
            .map(|v| py_fmt_val(Some(v)));
        let x = _nz(parse_float(
            move_map
                .get("x_mm")
                .ok_or_else(|| ScError::KeyError("x_mm".to_string()))?,
        )?);
        let z = _nz(parse_float(
            move_map
                .get("z_mm")
                .ok_or_else(|| ScError::KeyError("z_mm".to_string()))?,
        )?);
        // Post every verified IR event, including same-position modal changes.
        // Geometry-only deduplication here breaks ordered NC/IR agreement.
        match mtype {
            Some("rapid") => {
                if detailed_comments {
                    if let Some(c) = &comment {
                        lines.push(format!("({c})"));
                    }
                }
                lines.push(format!("G00 X{} Z{}", _fmt(x), _fmt(z)));
            }
            Some("linear") => {
                if detailed_comments
                    && move_map
                        .get("partoff_separation")
                        .map(value_truthy)
                        .unwrap_or(false)
                {
                    let reference =
                        match move_map.get("z_program_reference").and_then(Value::as_str) {
                            Some("insert_centerline") => "cutting-edge centreline",
                            Some("free_side_edge") => "free-side cutting edge",
                            _ => "unresolved",
                        };
                    let width = parse_float(
                        move_map
                            .get("insert_width_mm")
                            .ok_or_else(|| ScError::KeyError("insert_width_mm".to_string()))?,
                    )?;
                    lines.push(format!(
                        "(Parting width {} mm; Z reference: {reference})",
                        _fmt(width)
                    ));
                }
                let feed = move_map.get("feed_mm_rev").filter(|v| !v.is_null());
                let tag = if detailed_comments {
                    comment
                        .as_deref()
                        .map(|c| format!(" ({c})"))
                        .unwrap_or_default()
                } else {
                    String::new()
                };
                if let Some(f_val) = feed {
                    let f = parse_float(f_val)?;
                    lines.push(format!("G01 X{} Z{} F{f:.4}{tag}", _fmt(x), _fmt(z)));
                } else {
                    lines.push(format!("G01 X{} Z{}{tag}", _fmt(x), _fmt(z)));
                }
            }
            Some("arc_cw") => {
                if detailed_comments {
                    if let Some(c) = &comment {
                        lines.push(format!("({c})"));
                    }
                }
                let i = _nz(first_truthy_float(&[move_map.get("i_mm")], 0.0)?);
                let k = _nz(first_truthy_float(&[move_map.get("k_mm")], 0.0)?);
                let feed = first_truthy_float(&[move_map.get("feed_mm_rev")], 0.1)?;
                lines.push(format!(
                    "G02 X{} Z{} I{} K{} F{feed:.4}",
                    _fmt(x),
                    _fmt(z),
                    _fmt(i),
                    _fmt(k)
                ));
            }
            Some("arc_ccw") => {
                if detailed_comments {
                    if let Some(c) = &comment {
                        lines.push(format!("({c})"));
                    }
                }
                let i = _nz(first_truthy_float(&[move_map.get("i_mm")], 0.0)?);
                let k = _nz(first_truthy_float(&[move_map.get("k_mm")], 0.0)?);
                let feed = first_truthy_float(&[move_map.get("feed_mm_rev")], 0.1)?;
                lines.push(format!(
                    "G03 X{} Z{} I{} K{} F{feed:.4}",
                    _fmt(x),
                    _fmt(z),
                    _fmt(i),
                    _fmt(k)
                ));
            }
            _ => {}
        }
    }

    lines.push(format!(
        "G00 X{} Z{}",
        _fmt(TEACHING_INDEX_X_MM),
        _fmt(TEACHING_INDEX_Z_MM)
    ));
    lines.push("M09".to_string());
    lines.push("M05".to_string());
    lines.push("M30".to_string());
    lines.push("%".to_string());

    let line_count = lines.len();
    let gcode = format!("{}\n", lines.join("\n"));
    let gcode_compact = if detailed_comments {
        _compact_gcode_view(&gcode)
    } else {
        gcode.clone()
    };
    let nc_check = verify_emitted_nc(
        Some(&gcode),
        &Value::Object(toolpath_ir.clone()),
        Some(dialect),
    )?;
    // Validated export stays blocked until controller confirmed AND path checks pass.
    let validated = false; // No machine-ready release gate is implemented yet.

    let caveat_codes = [
        "envelope_unverified",
        "verify_stickout_grip",
        "verify_partoff_jaw_clearance",
        "drill_exceeds_rated_depth",
        "excessive_boring_overhang",
        "controller_unconfirmed",
        "chuck_fixture_unverified",
        "recess_corner_tip_geometry_unresolved",
    ];
    let mut caveats: Vec<Value> = Vec::new();
    for src in [verification.get("issues"), process_plan.get("issues")] {
        if let Some(arr) = src.and_then(Value::as_array) {
            for issue in arr {
                if let Some(code) = issue
                    .as_object()
                    .and_then(|m| m.get("code"))
                    .and_then(Value::as_str)
                {
                    if caveat_codes.contains(&code) {
                        caveats.push(issue.clone());
                    }
                }
            }
        }
    }

    let offset_sha = offsets
        .get("identity_sha256")
        .ok_or_else(|| ScError::KeyError("identity_sha256".to_string()))?
        .clone();

    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::from(true));
    out.insert(
        "output_class".to_string(),
        Value::from(if validated {
            "validated_machine_ready"
        } else {
            "teaching_nc_preview"
        }),
    );
    out.insert("dialect".to_string(), Value::from(dialect));
    out.insert("program_name".to_string(), Value::from(program_name));
    out.insert("gcode".to_string(), Value::from(gcode));
    out.insert("gcode_compact".to_string(), Value::from(gcode_compact));
    out.insert(
        "detailed_comments".to_string(),
        Value::from(detailed_comments),
    );
    out.insert("line_count".to_string(), Value::from(line_count as i64));
    out.insert("path_metrics".to_string(), Value::Object(metrics.clone()));
    out.insert("teaching_preview".to_string(), Value::from(!validated));
    out.insert(
        "validated_machine_ready".to_string(),
        Value::from(validated),
    );
    out.insert("nc_verification".to_string(), nc_check);
    out.insert(
        "message".to_string(),
        Value::from(if validated {
            "Validated machine-ready NC."
        } else {
            "Teaching NC preview only \u{2014} not validated for machine use."
        }),
    );
    out.insert(
        "resolved_offsets".to_string(),
        Value::Object(offsets.clone()),
    );
    out.insert("offset_identity_sha256".to_string(), offset_sha);
    out.insert("offset_application_count".to_string(), Value::from(1_i64));
    out.insert("caveats".to_string(), Value::Array(caveats));
    Ok(out)
}

// py: lathe_cam/post.py::_comment_text @ e4aa40bf6726
pub fn _comment_text(text: &str, limit: usize) -> String {
    let replaced = text.replace('(', "[").replace(')', "]");
    let cleaned = replaced.split_whitespace().collect::<Vec<_>>().join(" ");
    let chars: Vec<char> = cleaned.chars().collect();
    if chars.len() <= limit {
        return cleaned;
    }
    let prefix: String = chars.into_iter().take(limit.saturating_sub(3)).collect();
    format!("{prefix}...")
}

// py: lathe_cam/post.py::_compact_gcode_view @ 9600873bd34a
pub fn _compact_gcode_view(gcode: &str) -> String {
    let keep_markers = [
        "TEACHING",
        "NOT MACHINE",
        "Material:",
        "Stock Dia",
        "Finished length",
        "Path estimate",
        "recess",
        "Recess",
        "tip",
        "Tip",
        "rectangular",
        "OFFSET",
        "G54 TABLE",
        "Controller",
        "explicit moves",
        "Index park",
    ];
    let mut out: Vec<String> = Vec::new();
    for line in gcode.lines() {
        let stripped = line.trim();
        if stripped.starts_with('(') && stripped.ends_with(')') {
            if keep_markers.iter().any(|marker| stripped.contains(marker)) {
                out.push(line.to_string());
            }
            continue;
        }
        if let Some((before, _)) = line.split_once('(') {
            let code = before.trim_end();
            if !code.is_empty() {
                out.push(code.to_string());
            }
            continue;
        }
        out.push(line.to_string());
    }
    if out.is_empty() {
        String::new()
    } else {
        format!("{}\n", out.join("\n"))
    }
}

// py: lathe_cam/post.py::_nz @ 73449210599b
pub fn _nz(value: f64) -> f64 {
    if value.abs() < 5e-4 {
        0.0
    } else {
        value
    }
}

// py: lathe_cam/post.py::_fmt @ cc16a7dfac95
pub fn _fmt(value: f64) -> String {
    format!("{:.3}", _nz(value))
}

// py: lathe_cam/post.py::_tool_labels @ e413407bc934
pub fn _tool_labels(
    toolpath_ir: &JsonMap<String, Value>,
    process_plan: &JsonMap<String, Value>,
) -> IndexMap<String, String> {
    let empty_map = JsonMap::new();
    let mut asm_by_id: IndexMap<String, &JsonMap<String, Value>> = IndexMap::new();
    if let Some(ops) = process_plan.get("operations").and_then(Value::as_array) {
        for op_val in ops {
            if let Some(asm) = op_val
                .as_object()
                .and_then(|o| o.get("assembly"))
                .and_then(Value::as_object)
            {
                if let Some(aid) = asm
                    .get("assembly_id")
                    .filter(|v| value_truthy(v))
                    .and_then(Value::as_str)
                {
                    asm_by_id.insert(aid.to_string(), asm);
                }
            }
        }
    }
    let mut labels: IndexMap<String, String> = IndexMap::new();
    if let Some(groups) = toolpath_ir.get("pass_groups").and_then(Value::as_array) {
        for group_val in groups {
            let Some(group) = group_val.as_object() else {
                continue;
            };
            let Some(tool_id) = group
                .get("tool_id")
                .filter(|v| value_truthy(v))
                .and_then(Value::as_str)
            else {
                continue;
            };
            if labels.contains_key(tool_id) {
                continue;
            }
            let asm = group
                .get("assembly_id")
                .and_then(Value::as_str)
                .and_then(|aid| asm_by_id.get(aid).copied())
                .unwrap_or(&empty_map);
            let holder = asm
                .get("holder_sku")
                .filter(|v| value_truthy(v))
                .or_else(|| group.get("assembly_id").filter(|v| value_truthy(v)))
                .map(|v| py_fmt_val(Some(v)))
                .unwrap_or_default();
            let insert = asm
                .get("insert_code")
                .filter(|v| value_truthy(v))
                .map(|v| py_fmt_val(Some(v)))
                .unwrap_or_default();
            let mut extra = String::new();
            if let Some(bar_od) = asm.get("bar_od_mm").filter(|v| value_truthy(v)) {
                if let Ok(v) = parse_float(bar_od) {
                    extra = format!(" bar\u{00d8}{v:.0}");
                }
            } else if let Some(drill_dia) = asm.get("drill_dia_mm").filter(|v| value_truthy(v)) {
                if let Ok(v) = parse_float(drill_dia) {
                    extra = format!(" \u{00d8}{v:.0}");
                }
            }
            let second = if !insert.is_empty() {
                format!("{insert}{extra}")
            } else {
                extra.trim().to_string()
            };
            let parts: Vec<String> = [holder, second]
                .into_iter()
                .filter(|p| !p.is_empty())
                .collect();
            if !parts.is_empty() {
                labels.insert(tool_id.to_string(), parts.join(" / "));
            }
        }
    }
    labels
}

// py: lathe_cam/post.py::_emit_g71 @ c43f13244324
pub fn _emit_g71(
    move_map: &JsonMap<String, Value>,
    detailed_comments: bool,
) -> ScResult<Vec<String>> {
    let empty_map = JsonMap::new();
    let cfg = move_map
        .get("g71")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let empty_vec: Vec<Value> = Vec::new();
    let profile = cfg
        .get("profile")
        .and_then(Value::as_array)
        .unwrap_or(&empty_vec);
    if profile.len() < 2 {
        return Ok(vec!["(G71 skipped \u{2014} profile too short)".to_string()]);
    }
    let doc = first_truthy_float(&[cfg.get("doc_mm")], 2.0)?;
    let retract = first_truthy_float(&[cfg.get("retract_mm")], 1.0)?;
    let u_allow = first_truthy_float(&[cfg.get("u_allow_mm")], 0.5)?;
    let w_allow = first_truthy_float(&[cfg.get("w_allow_mm")], 0.1)?;
    let p = match cfg.get("p").filter(|v| value_truthy(v)) {
        Some(v) => parse_int(v)?,
        None => 10,
    };
    let q = match cfg.get("q").filter(|v| value_truthy(v)) {
        Some(v) => parse_int(v)?,
        None => 20,
    };
    let first = profile[0]
        .as_object()
        .ok_or_else(|| ScError::TypeError("profile point must be dict".to_string()))?;
    let first_x = parse_float(
        first
            .get("x_mm")
            .ok_or_else(|| ScError::KeyError("x_mm".to_string()))?,
    )?;
    let first_z = parse_float(
        first
            .get("z_mm")
            .ok_or_else(|| ScError::KeyError("z_mm".to_string()))?,
    )?;
    let escape_x = first_truthy_float(&[cfg.get("escape_x_mm")], first_x)?;
    let feed = first_truthy_float(&[move_map.get("feed_mm_rev")], 0.25)?;
    let cycle_start = first_truthy_float(
        &[cfg.get("cycle_start_x_mm"), move_map.get("x_mm")],
        escape_x,
    )?;

    let mut lines: Vec<String> = Vec::new();
    if detailed_comments {
        lines.push("(G71 Type II OD stock removal)".to_string());
        lines.push(format!(
            "(cycle start X{} from stock \u{2014} not profile first point)",
            _fmt(cycle_start)
        ));
    }
    lines.push(format!("G71 U{doc:.1} R{retract:.1}"));
    lines.push(format!(
        "G71 P{p} Q{q} U{u_allow:.1} W{w_allow:.1} F{feed:.4}"
    ));
    lines.push(format!("N{p} G00 X{} Z{}", _fmt(first_x), _fmt(first_z)));
    for pt_val in &profile[1..] {
        let pt = pt_val
            .as_object()
            .ok_or_else(|| ScError::TypeError("profile point must be dict".to_string()))?;
        let px = parse_float(
            pt.get("x_mm")
                .ok_or_else(|| ScError::KeyError("x_mm".to_string()))?,
        )?;
        let pz = parse_float(
            pt.get("z_mm")
                .ok_or_else(|| ScError::KeyError("z_mm".to_string()))?,
        )?;
        lines.push(format!("G01 X{} Z{}", _fmt(px), _fmt(pz)));
    }
    lines.push(format!("N{q} X{}", _fmt(escape_x)));
    Ok(lines)
}

// py: lathe_cam/post.py::_emit_g70 @ b6fedd2eabab
pub fn _emit_g70(move_map: &JsonMap<String, Value>) -> ScResult<Vec<String>> {
    let empty_map = JsonMap::new();
    let cfg = move_map
        .get("g70")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    if cfg
        .get("emit_own_blocks")
        .map(value_truthy)
        .unwrap_or(false)
    {
        return Ok(vec![
            "(G70 skipped \u{2014} engine posts explicit finish moves once; live N-blocks before G70 would double-traverse)".to_string(),
        ]);
    }
    let p = match cfg.get("p").filter(|v| value_truthy(v)) {
        Some(v) => parse_int(v)?,
        None => 10,
    };
    let q = match cfg.get("q").filter(|v| value_truthy(v)) {
        Some(v) => parse_int(v)?,
        None => 20,
    };
    let feed = move_map.get("feed_mm_rev").filter(|v| !v.is_null());
    let frame = move_map
        .get("coordinate_frame")
        .filter(|v| value_truthy(v))
        .map(|v| py_fmt_val(Some(v)))
        .unwrap_or_else(|| "contour".to_string());
    let mut lines = vec![format!(
        "(G70 OD finish \u{2014} {frame}; references prior profile blocks)"
    )];
    if let Some(f_val) = feed {
        let f = parse_float(f_val)?;
        lines.push(format!("G70 P{p} Q{q} F{f:.4}"));
    } else {
        lines.push(format!("G70 P{p} Q{q}"));
    }
    Ok(lines)
}
