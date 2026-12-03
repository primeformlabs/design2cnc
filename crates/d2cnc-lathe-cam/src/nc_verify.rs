//! Offline verification of emitted Fanuc teaching NC against toolpath IR.
//! Ported 1:1 from `lathe_cam/nc_verify.py`.

use std::sync::OnceLock;

use regex::Regex;
use sc_py::{
    py_float_repr, py_round0, py_sha256_hex, py_strip, IndexMap, JsonMap, ScError, ScResult, Value,
};

pub const SUPPORTED_G: [i64; 15] = [0, 1, 2, 3, 18, 21, 28, 40, 54, 70, 71, 80, 97, 98, 99];
pub const SUPPORTED_M: [i64; 8] = [0, 1, 3, 4, 5, 8, 9, 30];

pub fn teaching_dialect() -> JsonMap<String, Value> {
    let mut m = JsonMap::new();
    m.insert(
        "name".to_string(),
        Value::String("fanuc_lathe_teaching".to_string()),
    );
    m.insert("units".to_string(), Value::String("G21_mm".to_string()));
    m.insert(
        "diameter_mode".to_string(),
        Value::String("assumed_diameter_X".to_string()),
    );
    m.insert("plane".to_string(), Value::String("G18_ZX".to_string()));
    m.insert(
        "feed_mode".to_string(),
        Value::String("G99_mm_per_rev".to_string()),
    );
    m.insert(
        "tool_offset".to_string(),
        Value::String("Txxxx_station_and_offset".to_string()),
    );
    m.insert(
        "arcs".to_string(),
        Value::String("G02_G03_I_K_in_ZX".to_string()),
    );
    m.insert(
        "compensation".to_string(),
        Value::String("G40_engine_owned".to_string()),
    );
    m.insert(
        "supported_cycles".to_string(),
        Value::Array(vec![
            Value::String("G71_type_II".to_string()),
            Value::String("G70".to_string()),
        ]),
    );
    m.insert("controller_confirmed".to_string(), Value::Bool(false));
    m.insert(
        "execution_model".to_string(),
        Value::String("declared_G71_type_II_semantics_bound_to_expanded_IR_replay".to_string()),
    );
    m
}

fn word_regex() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"([A-Za-z])([+\-]?\d*\.?\d+)").expect("valid word regex"))
}

fn program_num_regex() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"^O[0-9]+$").expect("valid O-word regex"))
}

fn py_val_display(v: Option<&Value>) -> String {
    match v {
        None | Some(Value::Null) => "None".to_string(),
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
        Some(Value::String(s)) => s.clone(),
        Some(other) => other.to_string(),
    }
}

fn val_as_f64(v: &Value) -> ScResult<f64> {
    match v {
        Value::Number(n) => n
            .as_f64()
            .ok_or_else(|| ScError::ValueError("invalid float".to_string())),
        Value::String(s) => s
            .trim()
            .parse::<f64>()
            .map_err(|e| ScError::ValueError(format!("could not convert string to float: {e}"))),
        _ => Err(ScError::TypeError(
            "float() argument must be numeric".to_string(),
        )),
    }
}

fn val_as_i64(v: &Value) -> ScResult<i64> {
    match v {
        Value::Number(n) => {
            if let Some(i) = n.as_i64() {
                Ok(i)
            } else if let Some(f) = n.as_f64() {
                Ok(f as i64)
            } else {
                Err(ScError::ValueError("invalid int".to_string()))
            }
        }
        Value::String(s) => s
            .trim()
            .parse::<i64>()
            .map_err(|e| ScError::ValueError(format!("invalid literal for int(): {e}"))),
        _ => Err(ScError::TypeError(
            "int() argument must be numeric".to_string(),
        )),
    }
}

// py: lathe_cam/nc_verify.py::_strip_comments @ 7d3a8a078fd5
pub fn _strip_comments(line: &str) -> String {
    // Nested parentheses occur in teaching notes. Comments never identify motion.
    let mut depth: i32 = 0;
    let mut out = String::new();
    let before_semi = line.split_once(';').map_or(line, |(head, _)| head);
    for ch in before_semi.chars() {
        if ch == '(' {
            depth += 1;
        } else if ch == ')' {
            depth = (depth - 1).max(0);
        } else if depth == 0 {
            out.push(ch);
        }
    }
    py_strip(&out, None).to_uppercase()
}

// py: lathe_cam/nc_verify.py::_expected_trace @ 73ab4414ba32
pub fn _expected_trace(ir: &Value) -> ScResult<Vec<JsonMap<String, Value>>> {
    let mut trace: Vec<JsonMap<String, Value>> = Vec::new();
    let mut tool: Option<String> = None;
    let mut rpm: Option<i64> = None;
    let mut feed: Option<f64> = None;

    let moves = ir
        .as_object()
        .and_then(|m| m.get("moves"))
        .and_then(Value::as_array);

    if let Some(moves) = moves {
        for move_val in moves {
            let Some(mv) = move_val.as_object() else {
                continue;
            };
            let tid = mv.get("tool_id").and_then(Value::as_str);
            if let Some(tid_s) = tid {
                if !tid_s.is_empty() && tool.as_deref() != Some(tid_s) {
                    let mut park = JsonMap::new();
                    park.insert("type".to_string(), Value::String("rapid".to_string()));
                    park.insert("x_mm".to_string(), Value::from(200.0));
                    park.insert("z_mm".to_string(), Value::from(50.0));
                    park.insert("park".to_string(), Value::Bool(true));
                    trace.push(park);

                    let digits: String = tid_s.chars().filter(|c| c.is_ascii_digit()).collect();
                    let number: i64 = digits
                        .parse()
                        .map_err(|e| ScError::ValueError(format!("invalid tool id digits: {e}")))?;
                    let mut tc = JsonMap::new();
                    tc.insert("type".to_string(), Value::String("tool_change".to_string()));
                    tc.insert("tool".to_string(), Value::from(number * 100 + number));
                    trace.push(tc);
                    tool = Some(tid_s.to_string());
                }
            }
            if let Some(sr) = mv.get("spindle_rpm").filter(|v| !v.is_null()) {
                rpm = Some(py_round0(val_as_f64(sr)?)?);
            }
            if let Some(fr) = mv.get("feed_mm_rev").filter(|v| !v.is_null()) {
                feed = Some(val_as_f64(fr)?);
            }
            let kind = mv.get("move_type").and_then(Value::as_str).unwrap_or("");
            if kind == "g71" {
                let empty = JsonMap::new();
                let cfg = mv.get("g71").and_then(Value::as_object).unwrap_or(&empty);
                let doc = cfg
                    .get("doc_mm")
                    .filter(|v| !v.is_null())
                    .map(val_as_f64)
                    .transpose()?
                    .unwrap_or(2.0);
                let retract = cfg
                    .get("retract_mm")
                    .filter(|v| !v.is_null())
                    .map(val_as_f64)
                    .transpose()?
                    .unwrap_or(1.0);
                let mut setup = JsonMap::new();
                setup.insert("type".to_string(), Value::String("g71_setup".to_string()));
                setup.insert("u".to_string(), Value::from(doc));
                setup.insert("r".to_string(), Value::from(retract));
                trace.push(setup);

                let p_num = cfg
                    .get("p")
                    .filter(|v| !v.is_null())
                    .map(val_as_i64)
                    .transpose()?
                    .unwrap_or(10);
                let q_num = cfg
                    .get("q")
                    .filter(|v| !v.is_null())
                    .map(val_as_i64)
                    .transpose()?
                    .unwrap_or(20);
                let u_allow = cfg
                    .get("u_allow_mm")
                    .filter(|v| !v.is_null())
                    .map(val_as_f64)
                    .transpose()?
                    .unwrap_or(0.5);
                let w_allow = cfg
                    .get("w_allow_mm")
                    .filter(|v| !v.is_null())
                    .map(val_as_f64)
                    .transpose()?
                    .unwrap_or(0.1);
                let mut g71 = JsonMap::new();
                g71.insert("type".to_string(), Value::String("g71".to_string()));
                g71.insert("p".to_string(), Value::from(p_num));
                g71.insert("q".to_string(), Value::from(q_num));
                g71.insert("u".to_string(), Value::from(u_allow));
                g71.insert("w".to_string(), Value::from(w_allow));
                g71.insert(
                    "feed".to_string(),
                    feed.map(Value::from).unwrap_or(Value::Null),
                );
                trace.push(g71);

                let profile = cfg
                    .get("profile")
                    .and_then(Value::as_array)
                    .cloned()
                    .unwrap_or_default();
                for (i, point) in profile.iter().enumerate() {
                    let mut item = JsonMap::new();
                    item.insert(
                        "type".to_string(),
                        Value::String(if i == 0 {
                            "rapid".to_string()
                        } else {
                            "linear".to_string()
                        }),
                    );
                    if let Some(pm) = point.as_object() {
                        for (pk, pv) in pm {
                            item.insert(pk.clone(), pv.clone());
                        }
                    }
                    item.insert("definition".to_string(), Value::Bool(true));
                    trace.push(item);
                }
                if !profile.is_empty() {
                    let first_x = profile[0]
                        .as_object()
                        .and_then(|m| m.get("x_mm"))
                        .map(val_as_f64)
                        .transpose()?
                        .ok_or_else(|| ScError::KeyError("x_mm".to_string()))?;
                    let escape_x = cfg
                        .get("escape_x_mm")
                        .filter(|v| !v.is_null())
                        .map(val_as_f64)
                        .transpose()?
                        .unwrap_or(first_x);
                    let last_z = profile[profile.len() - 1]
                        .as_object()
                        .and_then(|m| m.get("z_mm"))
                        .map(val_as_f64)
                        .transpose()?
                        .ok_or_else(|| ScError::KeyError("z_mm".to_string()))?;
                    let mut esc = JsonMap::new();
                    esc.insert("type".to_string(), Value::String("linear".to_string()));
                    esc.insert("x_mm".to_string(), Value::from(escape_x));
                    esc.insert("z_mm".to_string(), Value::from(last_z));
                    esc.insert("definition".to_string(), Value::Bool(true));
                    trace.push(esc);
                }
                continue;
            }
            if kind == "g70" {
                let mut g70 = JsonMap::new();
                g70.insert("type".to_string(), Value::String("g70".to_string()));
                trace.push(g70);
                continue;
            }
            if !matches!(kind, "rapid" | "linear" | "arc_cw" | "arc_ccw") {
                let mut unsup = JsonMap::new();
                unsup.insert(
                    "type".to_string(),
                    Value::String("unsupported_ir_motion".to_string()),
                );
                trace.push(unsup);
                continue;
            }
            let x_mm = mv
                .get("x_mm")
                .map(val_as_f64)
                .transpose()?
                .ok_or_else(|| ScError::KeyError("x_mm".to_string()))?;
            let z_mm = mv
                .get("z_mm")
                .map(val_as_f64)
                .transpose()?
                .ok_or_else(|| ScError::KeyError("z_mm".to_string()))?;
            let tool_num = match &tool {
                None => Value::Null,
                Some(t) => {
                    let stripped = t.trim_start_matches('T');
                    let num: i64 = stripped
                        .parse()
                        .map_err(|e| ScError::ValueError(format!("invalid tool number: {e}")))?;
                    Value::from(num * 101)
                }
            };
            let mut entry = JsonMap::new();
            entry.insert("type".to_string(), Value::String(kind.to_string()));
            entry.insert("x_mm".to_string(), Value::from(x_mm));
            entry.insert("z_mm".to_string(), Value::from(z_mm));
            entry.insert("tool".to_string(), tool_num);
            entry.insert(
                "rpm".to_string(),
                rpm.map(Value::from).unwrap_or(Value::Null),
            );
            if kind != "rapid" {
                entry.insert(
                    "feed".to_string(),
                    feed.map(Value::from).unwrap_or(Value::Null),
                );
            }
            if matches!(kind, "arc_cw" | "arc_ccw") {
                let i_mm = mv
                    .get("i_mm")
                    .filter(|v| !v.is_null())
                    .map(val_as_f64)
                    .transpose()?
                    .unwrap_or(0.0);
                let k_mm = mv
                    .get("k_mm")
                    .filter(|v| !v.is_null())
                    .map(val_as_f64)
                    .transpose()?
                    .unwrap_or(0.0);
                entry.insert("i_mm".to_string(), Value::from(i_mm));
                entry.insert("k_mm".to_string(), Value::from(k_mm));
            }
            trace.push(entry);
        }
    }

    let mut park_end = JsonMap::new();
    park_end.insert("type".to_string(), Value::String("rapid".to_string()));
    park_end.insert("x_mm".to_string(), Value::from(200.0));
    park_end.insert("z_mm".to_string(), Value::from(50.0));
    park_end.insert("park".to_string(), Value::Bool(true));
    trace.push(park_end);
    Ok(trace)
}

// py: lathe_cam/nc_verify.py::verify_emitted_nc @ 124691aeb925
pub fn verify_emitted_nc(
    gcode: Option<&str>,
    toolpath_ir: &Value,
    dialect: Option<&str>,
) -> ScResult<Value> {
    let dialect = dialect.unwrap_or("fanuc_lathe_teaching");
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    let mut trace: Vec<JsonMap<String, Value>> = Vec::new();
    let mut modal = JsonMap::new();
    modal.insert("motion".to_string(), Value::from(0i64));
    modal.insert("x".to_string(), Value::Null);
    modal.insert("z".to_string(), Value::Null);
    modal.insert("feed".to_string(), Value::Null);
    modal.insert("tool".to_string(), Value::Null);
    modal.insert("rpm".to_string(), Value::Null);
    modal.insert("spindle".to_string(), Value::Null);
    modal.insert("speed_mode".to_string(), Value::Null);
    modal.insert("units".to_string(), Value::Null);
    modal.insert("plane".to_string(), Value::Null);
    modal.insert("comp".to_string(), Value::Null);
    modal.insert("feed_mode".to_string(), Value::Null);
    modal.insert("work_offset".to_string(), Value::Null);
    modal.insert("coolant".to_string(), Value::Bool(false));

    let mut ended = false;
    let mut cycle_q: Option<i64> = None;
    let mut cycles = false;

    let mut issue = |code: &str, message: &str, severity: &str| {
        let mut item = JsonMap::new();
        item.insert("code".to_string(), Value::String(code.to_string()));
        item.insert("severity".to_string(), Value::String(severity.to_string()));
        item.insert("message".to_string(), Value::String(message.to_string()));
        issues.push(item);
    };

    let has_gcode = gcode.is_some_and(|s| !s.is_empty());
    if !has_gcode {
        issue("no_gcode", "No NC to verify.", "error");
    }
    if dialect != "fanuc_lathe_teaching" {
        issue(
            "nc_dialect_unresolved",
            "Requested controller dialect has no execution adapter.",
            "error",
        );
    }

    let wr = word_regex();
    let o_re = program_num_regex();
    for raw in gcode.unwrap_or("").lines() {
        let line = _strip_comments(raw);
        if line.is_empty() || line == "%" {
            continue;
        }
        if ended {
            issue(
                "code_after_program_end",
                "Executable block follows M30.",
                "error",
            );
            continue;
        }
        if o_re.is_match(&line) {
            continue;
        }
        let mut words_list: Vec<(String, f64)> = Vec::new();
        for caps in wr.captures_iter(&line) {
            let letter = caps[1].to_uppercase();
            let val: f64 = caps[2]
                .parse()
                .map_err(|e| ScError::ValueError(format!("invalid NC number: {e}")))?;
            words_list.push((letter, val));
        }
        let residue = py_strip(&wr.replace_all(&line, ""), None).to_string();
        if !residue.is_empty() || words_list.is_empty() {
            issue("unsupported_nc_syntax", &line, "error");
            continue;
        }
        let mut words: IndexMap<String, f64> = IndexMap::new();
        for (k, v) in &words_list {
            words.insert(k.clone(), *v);
        }
        let gs: Vec<f64> = words_list
            .iter()
            .filter_map(|(k, v)| if k == "G" { Some(*v) } else { None })
            .collect();
        let ms: Vec<f64> = words_list
            .iter()
            .filter_map(|(k, v)| if k == "M" { Some(*v) } else { None })
            .collect();
        for (k, _v) in &words_list {
            if !"NGMXYZIKFSTOPQUWR".contains(k.as_str()) {
                issue("unsupported_nc_word", &line, "error");
            }
        }
        if words.contains_key("Y") {
            issue(
                "unsupported_nc_word",
                "Y motion is not implemented.",
                "error",
            );
        }
        if gs
            .iter()
            .any(|&v| v != (v as i64) as f64 || !SUPPORTED_G.contains(&(v as i64)))
        {
            issue("unsupported_g_code", &line, "error");
        }
        if ms
            .iter()
            .any(|&v| v != (v as i64) as f64 || !SUPPORTED_M.contains(&(v as i64)))
        {
            issue("unsupported_m_code", &line, "error");
        }
        for &g in &gs {
            let gi = g as i64;
            if g == gi as f64 {
                match gi {
                    0 | 1 | 2 | 3 => {
                        modal.insert("motion".to_string(), Value::from(gi));
                    }
                    21 => {
                        modal.insert("units".to_string(), Value::String("mm".to_string()));
                    }
                    18 => {
                        modal.insert("plane".to_string(), Value::String("ZX".to_string()));
                    }
                    40 => {
                        modal.insert("comp".to_string(), Value::String("G40".to_string()));
                    }
                    98 | 99 => {
                        modal.insert("feed_mode".to_string(), Value::from(gi));
                    }
                    54 => {
                        modal.insert("work_offset".to_string(), Value::String("G54".to_string()));
                    }
                    97 => {
                        modal.insert("speed_mode".to_string(), Value::String("G97".to_string()));
                    }
                    28 => {
                        issue(
                            "nc_reference_return_unresolved",
                            "G28 machine return is not implemented.",
                            "error",
                        );
                    }
                    _ => {}
                }
            }
        }
        if let Some(&f_val) = words.get("F") {
            modal.insert("feed".to_string(), Value::from(f_val));
        }
        if let Some(&s_val) = words.get("S") {
            modal.insert("rpm".to_string(), Value::from(s_val));
        }
        for &m in &ms {
            let mi = m as i64;
            if m == mi as f64 {
                if matches!(mi, 3 | 4 | 5) {
                    modal.insert("spindle".to_string(), Value::from(mi));
                }
                if matches!(mi, 8 | 9) {
                    modal.insert("coolant".to_string(), Value::Bool(mi == 8));
                }
                if matches!(mi, 0 | 1) {
                    issue(
                        "nc_operator_stop_unresolved",
                        "Operator-stop execution is not implemented.",
                        "error",
                    );
                }
            }
        }
        if let Some(&t_val) = words.get("T") {
            let ti = t_val as i64;
            modal.insert("tool".to_string(), Value::from(ti));
            let mut tc = JsonMap::new();
            tc.insert("type".to_string(), Value::String("tool_change".to_string()));
            tc.insert("tool".to_string(), Value::from(ti));
            trace.push(tc);
        }
        if gs.iter().any(|&v| v == 71.0) {
            cycles = true;
            if let (Some(&p_val), Some(&q_val)) = (words.get("P"), words.get("Q")) {
                let qi = q_val as i64;
                cycle_q = Some(qi);
                let mut g71 = JsonMap::new();
                g71.insert("type".to_string(), Value::String("g71".to_string()));
                g71.insert("p".to_string(), Value::from(p_val as i64));
                g71.insert("q".to_string(), Value::from(qi));
                g71.insert(
                    "u".to_string(),
                    words
                        .get("U")
                        .copied()
                        .map(Value::from)
                        .unwrap_or(Value::Null),
                );
                g71.insert(
                    "w".to_string(),
                    words
                        .get("W")
                        .copied()
                        .map(Value::from)
                        .unwrap_or(Value::Null),
                );
                g71.insert(
                    "feed".to_string(),
                    modal.get("feed").cloned().unwrap_or(Value::Null),
                );
                trace.push(g71);
            } else {
                let mut setup = JsonMap::new();
                setup.insert("type".to_string(), Value::String("g71_setup".to_string()));
                setup.insert(
                    "u".to_string(),
                    words
                        .get("U")
                        .copied()
                        .map(Value::from)
                        .unwrap_or(Value::Null),
                );
                setup.insert(
                    "r".to_string(),
                    words
                        .get("R")
                        .copied()
                        .map(Value::from)
                        .unwrap_or(Value::Null),
                );
                trace.push(setup);
            }
            continue;
        }
        if gs.iter().any(|&v| v == 70.0) {
            cycles = true;
            let mut g70 = JsonMap::new();
            g70.insert("type".to_string(), Value::String("g70".to_string()));
            trace.push(g70);
            continue;
        }
        if words.contains_key("X") || words.contains_key("Z") {
            if let Some(&xv) = words.get("X") {
                modal.insert("x".to_string(), Value::from(xv));
            }
            if let Some(&zv) = words.get("Z") {
                modal.insert("z".to_string(), Value::from(zv));
            }
            let motion_kind = match modal.get("motion").and_then(Value::as_i64).unwrap_or(0) {
                0 => "rapid",
                1 => "linear",
                2 => "arc_cw",
                3 => "arc_ccw",
                _ => "rapid",
            };
            let mut entry = JsonMap::new();
            entry.insert("type".to_string(), Value::String(motion_kind.to_string()));
            entry.insert(
                "x_mm".to_string(),
                modal.get("x").cloned().unwrap_or(Value::Null),
            );
            entry.insert(
                "z_mm".to_string(),
                modal.get("z").cloned().unwrap_or(Value::Null),
            );
            entry.insert(
                "feed".to_string(),
                modal.get("feed").cloned().unwrap_or(Value::Null),
            );
            entry.insert(
                "tool".to_string(),
                modal.get("tool").cloned().unwrap_or(Value::Null),
            );
            entry.insert(
                "rpm".to_string(),
                modal.get("rpm").cloned().unwrap_or(Value::Null),
            );
            entry.insert("state".to_string(), Value::Object(modal.clone()));
            entry.insert(
                "i_mm".to_string(),
                Value::from(words.get("I").copied().unwrap_or(0.0)),
            );
            entry.insert(
                "k_mm".to_string(),
                Value::from(words.get("K").copied().unwrap_or(0.0)),
            );
            if let Some(cq) = cycle_q {
                entry.insert("definition".to_string(), Value::Bool(true));
                if words.get("N").copied() == Some(cq as f64) {
                    cycle_q = None;
                }
            }
            trace.push(entry);
        }
        if ms.iter().any(|&v| v == 30.0) {
            ended = true;
        }
    }

    if !ended {
        issue("program_end_missing", "M30 is required.", "error");
    }
    if modal.get("spindle").and_then(Value::as_i64) != Some(5)
        || modal
            .get("coolant")
            .and_then(Value::as_bool)
            .unwrap_or(false)
    {
        issue(
            "nc_end_state_invalid",
            "Program must stop spindle and coolant before M30.",
            "error",
        );
    }

    let expected = _expected_trace(toolpath_ir)?;
    if trace.len() != expected.len() {
        issue(
            "motion_mismatch_vs_ir",
            &format!(
                "NC event count {} differs from IR/post contract {}.",
                trace.len(),
                expected.len()
            ),
            "error",
        );
    }

    let check_keys = [
        "x_mm", "z_mm", "i_mm", "k_mm", "feed", "rpm", "tool", "p", "q", "u", "w", "r",
    ];
    for (index, (actual, wanted)) in trace.iter().zip(expected.iter()).enumerate() {
        if actual.get("type") != wanted.get("type") {
            issue(
                "motion_mismatch_vs_ir",
                &format!("Event {index}: motion/tool/cycle order differs."),
                "error",
            );
            continue;
        }
        for key in check_keys {
            if !wanted.contains_key(key) {
                continue;
            }
            let a = actual.get(key);
            let b = wanted.get(key);
            // Match the existing post's precision, not a machining tolerance.
            let tol = if key == "feed" {
                0.000051
            } else if matches!(key, "u" | "w" | "r") {
                0.051
            } else {
                0.000501
            };
            let a_num = a.filter(|v| !v.is_null()).and_then(Value::as_f64);
            let b_num = b.filter(|v| !v.is_null()).and_then(Value::as_f64);
            if a_num.is_none() || b_num.is_none() || (a_num.unwrap() - b_num.unwrap()).abs() > tol {
                issue(
                    "motion_mismatch_vs_ir",
                    &format!(
                        "Event {index}: {key} NC={} IR={}.",
                        py_val_display(a),
                        py_val_display(b)
                    ),
                    "error",
                );
            }
        }
        let is_def = wanted
            .get("definition")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        if let Some(state) = actual.get("state").and_then(Value::as_object) {
            if !is_def {
                if state.get("units").and_then(Value::as_str) != Some("mm")
                    || state.get("plane").and_then(Value::as_str) != Some("ZX")
                    || state.get("comp").and_then(Value::as_str) != Some("G40")
                    || state.get("feed_mode").and_then(Value::as_i64) != Some(99)
                    || state.get("work_offset").and_then(Value::as_str) != Some("G54")
                {
                    issue(
                        "nc_modal_mismatch",
                        &format!(
                            "Event {index}: units/plane/feed/compensation/work offset not established."
                        ),
                        "error",
                    );
                }
                let wanted_type = wanted.get("type").and_then(Value::as_str).unwrap_or("");
                let rpm_val = state.get("rpm").and_then(Value::as_f64);
                let feed_val = state.get("feed").and_then(Value::as_f64);
                let coolant_on = state
                    .get("coolant")
                    .and_then(Value::as_bool)
                    .unwrap_or(false);
                if wanted_type != "rapid"
                    && (state.get("spindle").and_then(Value::as_i64) != Some(3)
                        || state.get("speed_mode").and_then(Value::as_str) != Some("G97")
                        || rpm_val.is_none_or(|r| r <= 0.0)
                        || feed_val.is_none_or(|f| f <= 0.0)
                        || !coolant_on)
                {
                    issue(
                        "nc_cutting_state_invalid",
                        &format!("Event {index}: cutting feed/spindle state invalid."),
                        "error",
                    );
                }
            }
        }
    }

    let g71_moves: Vec<&JsonMap<String, Value>> = toolpath_ir
        .as_object()
        .and_then(|m| m.get("moves"))
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(Value::as_object)
                .filter(|m| m.get("move_type").and_then(Value::as_str) == Some("g71"))
                .collect()
        })
        .unwrap_or_default();
    let cycle_replay_resolved = !g71_moves.is_empty()
        && g71_moves.iter().all(|m| {
            m.get("expanded_moves")
                .and_then(Value::as_array)
                .is_some_and(|a| !a.is_empty())
        });
    if cycles && !cycle_replay_resolved {
        issue(
            "nc_cycle_execution_unresolved",
            "G71 has no bound expanded execution trace for the declared teaching dialect.",
            "error",
        );
    }

    let has_hard_errors = issues.iter().any(|i| {
        i.get("severity").and_then(Value::as_str) == Some("error")
            && !i
                .get("code")
                .and_then(Value::as_str)
                .is_some_and(|c| c.ends_with("unresolved"))
    });
    let ok = issues.is_empty();
    let status = if has_hard_errors {
        "failed"
    } else if ok {
        "passed"
    } else {
        "unresolved"
    };

    let mut dialect_map = teaching_dialect();
    dialect_map.insert(
        "requested_dialect".to_string(),
        Value::String(dialect.to_string()),
    );

    let executed_move_count = if cycle_replay_resolved {
        let expanded_sum: usize = g71_moves
            .iter()
            .map(|m| {
                m.get("expanded_moves")
                    .and_then(Value::as_array)
                    .map_or(0, Vec::len)
            })
            .sum();
        Value::from((expanded_sum + trace.len()) as i64)
    } else if cycles {
        Value::Null
    } else {
        Value::from(trace.len() as i64)
    };

    let mut exec_summary = JsonMap::new();
    exec_summary.insert(
        "comparison".to_string(),
        Value::String("ordered_events_without_comments".to_string()),
    );
    exec_summary.insert(
        "cycle_execution".to_string(),
        Value::String(if cycle_replay_resolved {
            "expanded_IR_bound_to_declared_teaching_semantics".to_string()
        } else if cycles {
            "unresolved".to_string()
        } else {
            "not_applicable".to_string()
        }),
    );

    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(ok));
    out.insert("status".to_string(), Value::String(status.to_string()));
    out.insert("validated_machine_ready".to_string(), Value::Bool(false));
    out.insert("teaching_preview_ok".to_string(), Value::Bool(has_gcode));
    out.insert(
        "issues".to_string(),
        Value::Array(issues.into_iter().map(Value::Object).collect()),
    );
    out.insert("dialect".to_string(), Value::Object(dialect_map));
    out.insert("modal_final".to_string(), Value::Object(modal));
    out.insert("executed_move_count".to_string(), executed_move_count);
    out.insert(
        "reconstructed_move_count".to_string(),
        Value::from(trace.len() as i64),
    );
    out.insert(
        "execution_trace_summary".to_string(),
        Value::Object(exec_summary),
    );
    out.insert(
        "nc_sha256".to_string(),
        Value::String(py_sha256_hex(gcode.unwrap_or("").as_bytes())),
    );
    out.insert(
        "scope".to_string(),
        Value::String("nc_ir_ordered_motion_and_modal_agreement".to_string()),
    );
    out.insert(
        "assumptions".to_string(),
        Value::Array(vec![Value::String(
            "Teaching index positions and physical offset mapping remain unconfirmed.".to_string(),
        )]),
    );
    Ok(Value::Object(out))
}
