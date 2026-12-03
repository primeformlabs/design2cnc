//! Strict teaching G32 dialect: Q is start phase in degrees, X tip diameter.
//!
//! No controller compatibility is asserted. The parser reads executable words only.
//! Ported 1:1 from `lathe_cam/thread_nc.py`.

use sc_py::{IndexMap, JsonMap, ScError, ScResult, Value};

use crate::cam_resources::MotionPoint;
use crate::nc_interpreter::{parse_program, NCInitialState};
use crate::nc_thread::{bind_thread_requirements, interpret_thread_passes};
use crate::resource_adapters::adapt_tool;
use crate::tooling::parse_production_tcode;

pub const _USABLE_TOOL_STATES: [&str; 3] = ["assumed", "measured", "verified"];

fn val_to_f64(v: &Value) -> ScResult<f64> {
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
        .ok_or_else(|| ScError::TypeError(format!("expected number, got {v}")))
}

fn val_to_i64(v: &Value) -> ScResult<i64> {
    v.as_i64()
        .or_else(|| v.as_u64().and_then(|u| i64::try_from(u).ok()))
        .ok_or_else(|| ScError::TypeError(format!("expected int, got {v}")))
}

// py: lathe_cam/thread_nc.py::posted_tool_word @ 0b81f9ddc474
pub fn posted_tool_word(tool: Option<&JsonMap<String, Value>>) -> ScResult<(String, i64)> {
    // The T word post emits, and the integer the interpreter reads from that word.
    // The word comes only from a usable station and T-code already on the tool.
    // A missing identity is not replaced with T0101 or any other station.
    let empty = JsonMap::new();
    let record = tool.unwrap_or(&empty);
    let token = record.get("t_code").filter(|v| !v.is_null());
    let station = record.get("turret_station").filter(|v| !v.is_null());
    let (Some(token), Some(station)) = (token, station) else {
        return Err(ScError::ValueError("T-code is not configured".to_string()));
    };
    for key in ["t_code_state", "turret_station_state"] {
        let state = record.get(key).and_then(Value::as_str);
        if !state.is_some_and(|s| _USABLE_TOOL_STATES.contains(&s)) {
            return Err(ScError::ValueError("T-code is not configured".to_string()));
        }
    }
    if station.is_boolean() {
        return Err(ScError::ValueError(
            "T-code does not match station".to_string(),
        ));
    }
    let station_f = station
        .as_f64()
        .or_else(|| station.as_i64().map(|i| i as f64))
        .or_else(|| station.as_u64().map(|u| u as f64))
        .ok_or_else(|| ScError::ValueError("T-code does not match station".to_string()))?;
    if !station_f.is_finite() || station_f.fract() != 0.0 {
        return Err(ScError::ValueError(
            "T-code does not match station".to_string(),
        ));
    }
    let parsed = parse_production_tcode(Some(token), 8);
    if !parsed.get("ok").and_then(Value::as_bool).unwrap_or(false) {
        let issue = parsed
            .get("issue")
            .and_then(Value::as_str)
            .unwrap_or("invalid T-code");
        return Err(ScError::ValueError(issue.to_string()));
    }
    let parsed_station = parsed
        .get("station")
        .and_then(Value::as_i64)
        .ok_or_else(|| ScError::ValueError("T-code does not match station".to_string()))?;
    if (station_f as i64) != parsed_station {
        return Err(ScError::ValueError(
            "T-code does not match station".to_string(),
        ));
    }
    let word = format!("T{parsed_station:02}{parsed_station:02}");
    let code: i64 = word[1..]
        .parse()
        .map_err(|_| ScError::ValueError("invalid T-code".to_string()))?;
    Ok((word, code))
}

// py: lathe_cam/thread_nc.py::post @ 8a65ed78a90a
pub fn post(
    ir: &JsonMap<String, Value>,
    tool: Option<&JsonMap<String, Value>>,
) -> ScResult<String> {
    let tool_ref = match tool {
        Some(t) => Some(t),
        None => ir.get("tool").and_then(Value::as_object),
    };
    let (posted, _code) = posted_tool_word(tool_ref)?;
    let params = ir
        .get("parameters")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("parameters".to_string()))?;
    let handedness = params
        .get("handedness")
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("handedness".to_string()))?;
    let axial_dir = params
        .get("axial_direction")
        .and_then(Value::as_i64)
        .unwrap_or(1);
    let spindle = if (handedness == "right") == (axial_dir == 1) {
        "M4"
    } else {
        "M3"
    };
    let mut lines: Vec<String> = vec![
        "(SYNCHRONIZED ROUGH THREAD TEACHING - NOT MACHINE READY)".to_string(),
        "(ORIGINAL STEP TARGET; REMAINING MATERIAL AND THREAD FINISH UNVERIFIED)".to_string(),
        "(TEACHING DIALECT: Q START PHASE DEGREES; X TIP DIAMETER; ORIGINAL SPINDLE FRAME)"
            .to_string(),
        "G21 G18 G90 G40 G97".to_string(),
        posted,
        format!("S100 {spindle}"),
    ];
    let passes = ir
        .get("passes")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("passes".to_string()))?;
    for p_val in passes {
        let p = p_val
            .as_object()
            .ok_or_else(|| ScError::TypeError("pass must be dict".to_string()))?;
        let pts = p
            .get("points")
            .and_then(Value::as_array)
            .ok_or_else(|| ScError::KeyError("points".to_string()))?;
        if pts.len() != 4 {
            return Err(ScError::ValueError("expected 4 pass points".to_string()));
        }
        let get_pt = |v: &Value| -> ScResult<[f64; 3]> {
            let arr = v
                .as_array()
                .ok_or_else(|| ScError::TypeError("point must be sequence".to_string()))?;
            if arr.len() != 3 {
                return Err(ScError::ValueError("expected 3-element point".to_string()));
            }
            Ok([
                val_to_f64(&arr[0])?,
                val_to_f64(&arr[1])?,
                val_to_f64(&arr[2])?,
            ])
        };
        let a = get_pt(&pts[0])?;
        let b = get_pt(&pts[1])?;
        let c = get_pt(&pts[2])?;
        let d = get_pt(&pts[3])?;
        let lead = val_to_f64(
            p.get("lead_mm")
                .ok_or_else(|| ScError::KeyError("lead_mm".to_string()))?,
        )?;
        lines.push(format!("G0 X{:.9} Z{:.9}", 2.0 * a[1], a[0]));
        if p.get("entry_mode").and_then(Value::as_str) == Some("synchronized") {
            lines.push(format!(
                "G32 X{:.9} Z{:.9} F{:.9} Q{:.9}",
                2.0 * b[1],
                b[0],
                lead,
                a[2].rem_euclid(360.0)
            ));
            lines.push(format!("G32 X{:.9} Z{:.9} F{:.9}", 2.0 * c[1], c[0], lead));
        } else {
            lines.push(format!("G0 X{:.9} Z{:.9}", 2.0 * b[1], b[0]));
            lines.push(format!(
                "G32 X{:.9} Z{:.9} F{:.9} Q{:.9}",
                2.0 * c[1],
                c[0],
                lead,
                b[2].rem_euclid(360.0)
            ));
        }
        lines.push(format!("G32 X{:.9} Z{:.9} F{:.9}", 2.0 * d[1], d[0], lead));
        let ret = get_pt(
            p.get("return_point")
                .ok_or_else(|| ScError::KeyError("return_point".to_string()))?,
        )?;
        lines.push(format!("G0 X{:.9} Z{:.9}", 2.0 * ret[1], ret[0]));
    }
    lines.push("M5".to_string());
    lines.push("M30".to_string());
    Ok(format!("{}\n", lines.join("\n")))
}

// py: lathe_cam/thread_nc.py::reconstruct @ fd9691f0e587
pub fn reconstruct(
    text: &str,
    parameters: &JsonMap<String, Value>,
    tool: &JsonMap<String, Value>,
    initial_state: Option<&NCInitialState>,
) -> ScResult<JsonMap<String, Value>> {
    let program = parse_program(text, None)?;
    let assumed = initial_state.is_none();
    let owned_initial: NCInitialState;
    let init_ref: &NCInitialState = match initial_state {
        Some(st) => st,
        None => {
            // Saved legacy stages declare their first clearance position rather
            // than a complete machine transition. Preserve that scoped behavior,
            // explicitly excluding the approach to that position from its proof.
            let first = program
                .blocks
                .iter()
                .map(|b| &b.words)
                .find(|w| w.contains_key("X") || w.contains_key("Z"));
            let Some(first_words) = first else {
                return Err(ScError::ValueError(
                    "Incomplete synchronized initial clearance declaration".to_string(),
                ));
            };
            let g_ok = first_words
                .get("G")
                .is_some_and(|gs| gs.len() == 1 && gs[0] == 0.0);
            if !g_ok || !first_words.contains_key("X") || !first_words.contains_key("Z") {
                return Err(ScError::ValueError(
                    "Incomplete synchronized initial clearance declaration".to_string(),
                ));
            }
            let (_word, tool_code) = posted_tool_word(Some(tool))?;
            let mut linear_mm: IndexMap<String, Option<f64>> = IndexMap::new();
            linear_mm.insert("Z".to_string(), Some(first_words["Z"][0]));
            linear_mm.insert("R".to_string(), Some(first_words["X"][0] / 2.0));
            let pos = MotionPoint {
                frame_id: "original_spindle".to_string(),
                linear_mm,
                rotary_deg: IndexMap::new(),
                spindle_phase_deg: None,
            };
            let mut tools = IndexMap::new();
            tools.insert(
                tool_code,
                adapt_tool(
                    tool,
                    "thread_nc.installed_tool",
                    "declared_teaching_tool",
                    None,
                    None,
                ),
            );
            let mut frame54 = JsonMap::new();
            frame54.insert("kind".to_string(), Value::String("rz".to_string()));
            frame54.insert("z_sign".to_string(), Value::from(1_i64));
            frame54.insert("origin_z_mm".to_string(), Value::from(0.0));
            frame54.insert("radius_offset_mm".to_string(), Value::from(0.0));
            let mut work_frames = IndexMap::new();
            work_frames.insert(54_i64, frame54);
            owned_initial = NCInitialState {
                dialect: "stepsorter_turning_v2".to_string(),
                position: pos,
                tools,
                setup_id: "thread_setup".to_string(),
                work_frames,
                default_work_offset: 54,
                initial_tool_code: None,
                stock_radius_mm: None,
                tool_axes: IndexMap::new(),
                setup_transitions: IndexMap::new(),
                spindle_rpm: None,
                spindle_direction: 0,
                feed_mode: "per_revolution".to_string(),
                feed_value: None,
                machine_home_position: None,
            };
            &owned_initial
        }
    };
    let parsed = interpret_thread_passes(text, init_ref)?;
    if assumed
        && parsed
            .execution
            .events
            .iter()
            .any(|e| e.synchronization.is_some() && e.spindle_rpm != Some(100.0))
    {
        return Err(ScError::ValueError(
            "NC spindle speed differs from declared legacy teaching setting".to_string(),
        ));
    }
    let mut result = bind_thread_requirements(&parsed, parameters, tool)?;
    result.insert("initial_clearance_only".to_string(), Value::Bool(assumed));
    result.insert(
        "whole_program_transition_verified".to_string(),
        Value::Bool(false),
    );
    Ok(result)
}

// py: lathe_cam/thread_nc.py::agreement @ bfc31ca7a8d1
pub fn agreement(a: &JsonMap<String, Value>, b: &JsonMap<String, Value>) -> bool {
    let (Some(a_passes), Some(b_passes)) = (
        a.get("passes").and_then(Value::as_array),
        b.get("passes").and_then(Value::as_array),
    ) else {
        return false;
    };
    if a_passes.len() != b_passes.len() {
        return false;
    }
    for (x_val, y_val) in a_passes.iter().zip(b_passes.iter()) {
        let (Some(x), Some(y)) = (x_val.as_object(), y_val.as_object()) else {
            return false;
        };
        let (Ok(xs), Ok(ys)) = (
            x.get("start_index")
                .map(val_to_i64)
                .unwrap_or(Err(ScError::KeyError("start_index".to_string()))),
            y.get("start_index")
                .map(val_to_i64)
                .unwrap_or(Err(ScError::KeyError("start_index".to_string()))),
        ) else {
            return false;
        };
        let (Ok(xp), Ok(yp)) = (
            x.get("pass_index")
                .map(val_to_i64)
                .unwrap_or(Err(ScError::KeyError("pass_index".to_string()))),
            y.get("pass_index")
                .map(val_to_i64)
                .unwrap_or(Err(ScError::KeyError("pass_index".to_string()))),
        ) else {
            return false;
        };
        if xs != ys || xp != yp {
            return false;
        }
        let xm = x
            .get("entry_mode")
            .and_then(Value::as_str)
            .unwrap_or("rapid");
        let ym = y
            .get("entry_mode")
            .and_then(Value::as_str)
            .unwrap_or("rapid");
        if xm != ym {
            return false;
        }
        let (Ok(xl), Ok(yl), Ok(xsl), Ok(ysl)) = (
            x.get("lead_mm")
                .map(val_to_f64)
                .unwrap_or(Err(ScError::KeyError("lead_mm".to_string()))),
            y.get("lead_mm")
                .map(val_to_f64)
                .unwrap_or(Err(ScError::KeyError("lead_mm".to_string()))),
            x.get("signed_lead_mm")
                .map(val_to_f64)
                .unwrap_or(Err(ScError::KeyError("signed_lead_mm".to_string()))),
            y.get("signed_lead_mm")
                .map(val_to_f64)
                .unwrap_or(Err(ScError::KeyError("signed_lead_mm".to_string()))),
        ) else {
            return false;
        };
        if (xl - yl).abs() >= 1e-7 || (xsl - ysl).abs() >= 1e-7 {
            return false;
        }
        let (Some(xpts), Some(ypts), Some(xret), Some(yret)) = (
            x.get("points").and_then(Value::as_array),
            y.get("points").and_then(Value::as_array),
            x.get("return_point").and_then(Value::as_array),
            y.get("return_point").and_then(Value::as_array),
        ) else {
            return false;
        };
        if xpts.len() != 4 || ypts.len() != 4 || xret.len() != 3 || yret.len() != 3 {
            return false;
        }
        for (i_val, j_val) in xret.iter().zip(yret.iter()) {
            let (Ok(i), Ok(j)) = (val_to_f64(i_val), val_to_f64(j_val)) else {
                return false;
            };
            if (i - j).abs() >= 1e-5 {
                return false;
            }
        }
        for (p_val, q_val) in xpts.iter().zip(ypts.iter()) {
            let (Some(p), Some(q)) = (p_val.as_array(), q_val.as_array()) else {
                return false;
            };
            if p.len() != 3 || q.len() != 3 {
                return false;
            }
            for (i_val, j_val) in p.iter().zip(q.iter()) {
                let (Ok(i), Ok(j)) = (val_to_f64(i_val), val_to_f64(j_val)) else {
                    return false;
                };
                if (i - j).abs() >= 1e-5 {
                    return false;
                }
            }
        }
    }
    true
}
