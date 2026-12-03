//! Unproven Syntec 22TA diameter-mode, metric, rear-turret lathe post.
//!
//! Arc directions use ordered (Z, radial X): G02 clockwise and G03
//! counterclockwise viewed from +Y toward -Y. Positive programmed X is outward
//! on the rear turret; turret placement does not swap G02/G03. R is a physical
//! radius, positive for <=180 degrees and negative for >180 degrees.

use std::collections::{HashMap, HashSet};
use std::f64::consts::PI;
use std::sync::OnceLock;

use regex::Regex;
use sc_py::{py_round, py_sha256_hex, IndexMap, JsonMap, ScError, ScResult, Value};

use crate::cam_resources::{
    declared, finite, finite_f64, FeedContract, MotionEvent, MotionPoint, MotionStream,
    SourceRecord, ToolContract,
};
use crate::nc_interpreter::{execute_program, parse_program, NCInitialState};
use crate::procurable_tools::tool_rows;
use crate::production_threads::g76_approach;
use crate::thread_cycle::{machine_spindle_max_rpm, plan_g76, G76Options, SpecOrStr, ToolOrRow};
use crate::tool_tip::{shifted, tip_offset};
use crate::turning_axis::qualify_axis_sweep;
use crate::turning_strategies::cutting_polygon;

pub const POST_VERSION: &str = "1.0";
pub const PATH_COMMENT: &str = "PATH = IMAGINARY TIP OF TURNING AND BORING TOOLS (TIP DIRECTION ON THE SETUP SHEET), BLADE CORNER Z0 R0 OF GROOVING TOOLS, DRILL TIP, THREAD TIP. G40: THE PROGRAM HAS THE NOSE RADIUS. SET EACH TOOL OFFSET TO PUT THAT POINT ON THE PATH";
pub const DEFAULT_PROGRAM_NUMBER_RANGE: (i64, i64) = (1000, 8999);

pub type PostError = ScError;

pub fn post_error(msg: impl Into<String>) -> ScError {
    ScError::ValueError(msg.into())
}

pub type PlanTappingFn = fn(
    &JsonMap<String, Value>,
    &JsonMap<String, Value>,
    &ToolContract,
    &JsonMap<String, Value>,
    &JsonMap<String, Value>,
    &Value,
) -> ScResult<JsonMap<String, Value>>;

static PLAN_TAPPING_HOOK: OnceLock<PlanTappingFn> = OnceLock::new();

pub fn register_plan_tapping(func: PlanTappingFn) {
    let _ = PLAN_TAPPING_HOOK.set(func);
}

#[derive(Debug, Clone, Default)]
pub struct PostStage {
    pub fields: JsonMap<String, Value>,
    pub initial: Option<NCInitialState>,
    pub stream: Option<MotionStream>,
}

#[derive(Debug, Clone, Default)]
pub struct PostHeader {
    pub fields: JsonMap<String, Value>,
    pub initial_states: IndexMap<String, NCInitialState>,
}

fn sha64_re() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"^[0-9a-fA-F]{64}$").unwrap())
}

fn op_id_re() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"^op[1-9][0-9]*$").unwrap())
}

fn comment_clean_re() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"[^A-Z0-9 .,:/_+\-]").unwrap())
}

fn strict_i64(v: Option<&Value>) -> Option<i64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_i64()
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

fn py_mod_2pi(x: f64) -> f64 {
    let tau = 2.0 * PI;
    let r = x % tau;
    if r < 0.0 {
        r + tau
    } else {
        r
    }
}

fn nfkd_ascii_upper(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    for ch in input.chars() {
        if ch.is_ascii() {
            out.push(ch.to_ascii_uppercase());
            continue;
        }
        // NFKD compatibility/canonical ASCII base decomposition for common Latin & punctuation.
        let repl: Option<&str> = match ch {
            '\u{00A0}' | '\u{2000}'..='\u{200A}' | '\u{202F}' | '\u{205F}' | '\u{3000}' => {
                Some(" ")
            }
            '\u{00C0}'..='\u{00C5}' | '\u{00E0}'..='\u{00E5}' => Some("A"),
            '\u{00C7}' | '\u{00E7}' => Some("C"),
            '\u{00C8}'..='\u{00CB}' | '\u{00E8}'..='\u{00EB}' => Some("E"),
            '\u{00CC}'..='\u{00CF}' | '\u{00EC}'..='\u{00EF}' => Some("I"),
            '\u{00D1}' | '\u{00F1}' => Some("N"),
            '\u{00D2}'..='\u{00D6}' | '\u{00F2}'..='\u{00F6}' => Some("O"),
            '\u{00D9}'..='\u{00DC}' | '\u{00F9}'..='\u{00FC}' => Some("U"),
            '\u{00DD}' | '\u{00FD}' | '\u{00FF}' => Some("Y"),
            '\u{00B2}' => Some("2"),
            '\u{00B3}' => Some("3"),
            '\u{00B9}' => Some("1"),
            '\u{00BC}' => Some("1/4"),
            '\u{00BD}' => Some("1/2"),
            '\u{00BE}' => Some("3/4"),
            '\u{2122}' => Some("TM"),
            '\u{FB00}' => Some("FF"),
            '\u{FB01}' => Some("FI"),
            '\u{FB02}' => Some("FL"),
            '\u{FB03}' => Some("FFI"),
            '\u{FB04}' => Some("FFL"),
            _ => None,
        };
        if let Some(s) = repl {
            out.push_str(s);
        }
    }
    out
}

fn textwrap_118(text: &str) -> Vec<String> {
    let words: Vec<&str> = text.split_whitespace().collect();
    if words.is_empty() {
        return Vec::new();
    }
    let width = 118usize;
    let mut lines: Vec<String> = Vec::new();
    let mut current = String::new();
    for word in words {
        if current.is_empty() {
            if word.len() <= width {
                current.push_str(word);
            } else {
                let mut rest = word;
                while rest.len() > width {
                    lines.push(rest[..width].to_string());
                    rest = &rest[width..];
                }
                current.push_str(rest);
            }
        } else if current.len() + 1 + word.len() <= width {
            current.push(' ');
            current.push_str(word);
        } else {
            lines.push(std::mem::take(&mut current));
            if word.len() <= width {
                current.push_str(word);
            } else {
                let mut rest = word;
                while rest.len() > width {
                    lines.push(rest[..width].to_string());
                    rest = &rest[width..];
                }
                current.push_str(rest);
            }
        }
    }
    if !current.is_empty() {
        lines.push(current);
    }
    lines
}

// py: lathe_cam/post_syntec.py::validate_program_number_range @ 2e4a726eaa2b
pub fn validate_program_number_range(number_range: &Value) -> ScResult<[i64; 2]> {
    let err = || {
        post_error(
            "machine.program_number_range must be a list of two integers with 1 <= lo <= hi <= 9999. \
             The range must supply a number for every setup program.",
        )
    };
    let Some(arr) = number_range.as_array() else {
        return Err(err());
    };
    if arr.len() != 2 {
        return Err(err());
    }
    let (Some(lo), Some(hi)) = (strict_i64(arr.first()), strict_i64(arr.get(1))) else {
        return Err(err());
    };
    if !(1 <= lo && lo <= hi && hi <= 9999) {
        return Err(err());
    }
    Ok([lo, hi])
}

// py: lathe_cam/post_syntec.py::syntec_file_name @ 0f9446a09652
pub fn syntec_file_name(program_number: i64) -> ScResult<String> {
    if !(1..=9999).contains(&program_number) {
        return Err(post_error(
            "program number must be an integer from 1 to 9999",
        ));
    }
    Ok(format!("O{program_number:04}.NC"))
}

// py: lathe_cam/post_syntec.py::_positive @ fbac9a177642
pub fn _positive(value: Option<&Value>, name: &str) -> ScResult<f64> {
    let Some(v) = value else {
        return Err(post_error(format!("{name} must be finite and positive")));
    };
    if !finite(v) {
        return Err(post_error(format!("{name} must be finite and positive")));
    }
    let Some(num) = val_f64(Some(v)) else {
        return Err(post_error(format!("{name} must be finite and positive")));
    };
    if num <= 0.0 {
        return Err(post_error(format!("{name} must be finite and positive")));
    }
    Ok(num)
}

// py: lathe_cam/post_syntec.py::effective_spindle_max_rpm @ 0a25174d4b52
pub fn effective_spindle_max_rpm(
    machine: &JsonMap<String, Value>,
    spindle: Option<&JsonMap<String, Value>>,
    tool: Option<&ToolContract>,
) -> ScResult<i64> {
    // Return the integer G50 limit shared by the post and replay contract.
    let mut limits = vec![machine_spindle_max_rpm(machine)?];
    if let Some(sp) = spindle {
        if let Some(max_rpm) = sp.get("max_rpm") {
            limits.push(_positive(Some(max_rpm), "spindle clamp")?);
        }
    }
    if let Some(t) = tool {
        if let Some(limit) = t.limits.get("max_rpm") {
            if limit.state != "unknown" {
                limits.push(_positive(Some(&limit.value), "tool max rpm")?);
            }
        }
    }
    let min_val = limits.into_iter().fold(f64::INFINITY, f64::min);
    let maximum = min_val.floor() as i64;
    if maximum < 1 {
        return Err(post_error("spindle clamp below one rpm"));
    }
    Ok(maximum)
}

// py: lathe_cam/post_syntec.py::_number @ 5f3bcf34b8b5
pub fn _number(value: f64) -> String {
    let s = format!("{value:.9}");
    let trimmed = s.trim_end_matches('0').trim_end_matches('.');
    if trimmed.is_empty() || trimmed == "-0" {
        "0".to_string()
    } else {
        trimmed.to_string()
    }
}

// py: lathe_cam/post_syntec.py::_css_rpm @ 3f5d41820a4e
pub fn _css_rpm(vc: f64, diameter: f64, clamp: f64) -> f64 {
    // Requested CSS speed; centreline is bounded by the declared clamp.
    if diameter == 0.0 {
        clamp
    } else {
        clamp.min(1000.0 * vc / (PI * diameter.abs()))
    }
}

// py: lathe_cam/post_syntec.py::_comment @ 3794ad0f6321
pub fn _comment(value: &str) -> Vec<String> {
    let ascii = nfkd_ascii_upper(value);
    let cleaned = comment_clean_re().replace_all(&ascii, " ");
    let collapsed = cleaned.split_whitespace().collect::<Vec<_>>().join(" ");
    textwrap_118(&collapsed)
        .into_iter()
        .map(|s| format!("({s})"))
        .collect()
}

// py: lathe_cam/post_syntec.py::_point @ 39c40ec8fa43
pub fn _point(point: Option<&MotionPoint>, frame_id: &str) -> ScResult<(f64, f64)> {
    let Some(pt) = point else {
        return Err(post_error(
            "finite R/Z point in the declared frame required",
        ));
    };
    if pt.frame_id != frame_id
        || pt.linear_mm.len() != 2
        || !pt.linear_mm.contains_key("R")
        || !pt.linear_mm.contains_key("Z")
        || !pt.rotary_deg.is_empty()
        || pt.spindle_phase_deg.is_some()
    {
        return Err(post_error(
            "finite R/Z point in the declared frame required",
        ));
    }
    let (Some(r), Some(z)) = (
        pt.linear_mm.get("R").copied().flatten(),
        pt.linear_mm.get("Z").copied().flatten(),
    ) else {
        return Err(post_error(
            "finite R/Z point in the declared frame required",
        ));
    };
    if !finite_f64(r) || !finite_f64(z) {
        return Err(post_error(
            "finite R/Z point in the declared frame required",
        ));
    }
    Ok((r, z))
}

// py: lathe_cam/post_syntec.py::_coordinates @ 29c444487776
pub fn _coordinates(point: &MotionPoint, decimals: usize) -> String {
    // Suppress negative zero without hiding any physically negative coordinate.
    let r = point.linear_mm.get("R").copied().flatten().unwrap_or(0.0);
    let z = point.linear_mm.get("Z").copied().flatten().unwrap_or(0.0);
    let x = 2.0 * r;
    let zero = 0.5 * 10.0_f64.powi(-(decimals as i32));
    let xf = if x.abs() < zero { 0.0 } else { x };
    let zf = if z.abs() < zero { 0.0 } else { z };
    format!("X{xf:.decimals$} Z{zf:.decimals$}")
}

// py: lathe_cam/post_syntec.py::_arc_radius @ 85081cbdac4f
pub fn _arc_radius(event: &MotionEvent, decimals: usize) -> ScResult<f64> {
    if event.plane.as_deref() != Some("ZR")
        || event.arc_center_offset_mm.len() != 2
        || !event.arc_center_offset_mm.contains_key("R")
        || !event.arc_center_offset_mm.contains_key("Z")
    {
        return Err(post_error("arc requires a ZR centre offset"));
    }
    let (Some(cr), Some(cz)) = (
        event.arc_center_offset_mm.get("R").copied().flatten(),
        event.arc_center_offset_mm.get("Z").copied().flatten(),
    ) else {
        return Err(post_error("arc centre must be finite"));
    };
    if !finite_f64(cr) || !finite_f64(cz) {
        return Err(post_error("arc centre must be finite"));
    }
    let start_pt = event
        .start
        .as_ref()
        .ok_or_else(|| post_error("arc missing start point"))?;
    let end_pt = event
        .end
        .as_ref()
        .ok_or_else(|| post_error("arc missing end point"))?;
    let sr0 = start_pt.linear_mm["R"].unwrap_or(0.0);
    let sz0 = start_pt.linear_mm["Z"].unwrap_or(0.0);
    let er0 = end_pt.linear_mm["R"].unwrap_or(0.0);
    let ez0 = end_pt.linear_mm["Z"].unwrap_or(0.0);
    let r = sc_py::py_hypot(cr, cz);
    let dr = er0 - sr0;
    let dz = ez0 - sz0;
    if r <= 0.0
        || (r - sc_py::py_hypot(dr - cr, dz - cz)).abs() > 1e-7
        || sc_py::py_hypot(dr, dz) < 1e-9
    {
        return Err(post_error("invalid or full-circle R arc"));
    }
    let a = (-cr).atan2(-cz);
    let b = (dr - cr).atan2(dz - cz);
    let is_cw = event.kind == "arc_cw";
    let sweep = py_mod_2pi(if is_cw { a - b } else { b - a });
    // Refuse an arc which passes across negative X even with positive endpoints.
    let bottom = 3.0 * PI / 2.0;
    let to_bottom = py_mod_2pi(if is_cw { a - bottom } else { bottom - a });
    if to_bottom <= sweep && sr0 + cr - r < -1e-9 {
        return Err(post_error("arc crosses negative X"));
    }
    let signed = if sweep <= PI + 1e-9 { r } else { -r };
    // Three-decimal rounding near a semicircle can make an R arc impossible.
    let dec = decimals as i32;
    let rounded_dr = py_round(2.0 * er0, dec) / 2.0 - py_round(2.0 * sr0, dec) / 2.0;
    let rounded_dz = py_round(ez0, dec) - py_round(sz0, dec);
    let rounded_chord = sc_py::py_hypot(rounded_dr, rounded_dz);
    let rounded_r = py_round(signed, dec).abs();
    if rounded_chord > 2.0 * rounded_r + 1e-9 || rounded_r == 0.0 || rounded_chord == 0.0 {
        return Err(post_error("arc cannot be represented at three decimals"));
    }
    let height = (rounded_r * rounded_r - rounded_chord * rounded_chord / 4.0)
        .max(0.0)
        .sqrt();
    let side = (if is_cw { -1.0 } else { 1.0 }) * (if signed >= 0.0 { 1.0 } else { -1.0 });
    let posted_cz =
        py_round(sz0, dec) + rounded_dz / 2.0 - side * rounded_dr / rounded_chord * height;
    let posted_cr = py_round(2.0 * sr0, dec) / 2.0
        + rounded_dr / 2.0
        + side * rounded_dz / rounded_chord * height;
    if sc_py::py_hypot(posted_cz - sz0 - cz, posted_cr - sr0 - cr) > 0.001 {
        return Err(post_error(
            "rounded arc centre differs by more than 0.001 mm",
        ));
    }
    // Reconstruct the formatted sweep, including its radial extremum. Centre
    // closeness alone cannot establish clearance at the spindle axis.
    let sr = py_round(2.0 * sr0, dec) / 2.0;
    let sz = py_round(sz0, dec);
    let er = py_round(2.0 * er0, dec) / 2.0;
    let ez = py_round(ez0, dec);
    let a2 = (sr - posted_cr).atan2(sz - posted_cz);
    let b2 = (er - posted_cr).atan2(ez - posted_cz);
    let sweep2 = py_mod_2pi(if is_cw { a2 - b2 } else { b2 - a2 });
    let to_bottom2 = py_mod_2pi(if is_cw { a2 - bottom } else { bottom - a2 });
    if sr.min(er) < 0.0 || (to_bottom2 <= sweep2 + 1e-9 && posted_cr - rounded_r < -1e-9) {
        return Err(post_error("rounded arc crosses negative X"));
    }
    Ok(signed)
}

// py: lathe_cam/post_syntec.py::_teaching_axis_crossing @ 3cd08d22af94
pub fn _teaching_axis_crossing(
    event: &MotionEvent,
    tools: &IndexMap<String, ToolContract>,
) -> ScResult<MotionEvent> {
    // Rebuild a lost crossing declaration from executed NC and its cutter.
    if event.kind != "linear" {
        return Ok(event.clone());
    }
    let (Some(start_pt), Some(end_pt)) = (&event.start, &event.end) else {
        return Ok(event.clone());
    };
    let sr = start_pt
        .linear_mm
        .get("R")
        .copied()
        .flatten()
        .unwrap_or(0.0);
    let sz = start_pt
        .linear_mm
        .get("Z")
        .copied()
        .flatten()
        .unwrap_or(0.0);
    let er = end_pt.linear_mm.get("R").copied().flatten().unwrap_or(0.0);
    let ez = end_pt.linear_mm.get("Z").copied().flatten().unwrap_or(0.0);
    if sr * er >= 0.0 || sz != ez {
        return Ok(event.clone());
    }
    let tid = event
        .tool_id
        .as_deref()
        .ok_or_else(|| post_error("event missing tool_id"))?;
    let tool = tools
        .get(tid)
        .ok_or_else(|| post_error(format!("unknown tool {tid}")))?;
    if !matches!(
        tool.role.as_deref(),
        Some("partoff" | "face" | "od_rough" | "od_finish" | "od_profile")
    ) {
        return Ok(event.clone());
    }
    let poly = cutting_polygon(tool)?;
    qualify_axis_sweep(&poly, (sz, sr), (ez, er), tool)?;
    let mut out = event.clone();
    out.parameters.insert(
        "axis_crossing".to_string(),
        declared(
            Some(Value::Bool(true)),
            None,
            Some("bounded_turning_axis_sweep_from_teaching_nc"),
            None,
            None,
        ),
    );
    Ok(out)
}

fn resolve_initial(stage: &PostStage, header: &PostHeader) -> Option<NCInitialState> {
    if let Some(ref init) = stage.initial {
        return Some(init.clone());
    }
    if let Some(v) = stage.fields.get("initial") {
        if let Ok(init) = serde_json::from_value::<NCInitialState>(v.clone()) {
            return Some(init);
        }
    }
    let sid = stage.fields.get("stage_id").and_then(Value::as_str)?;
    if let Some(init) = header.initial_states.get(sid) {
        return Some(init.clone());
    }
    header
        .fields
        .get("initial_states")
        .and_then(Value::as_object)
        .and_then(|m| m.get(sid))
        .and_then(|v| serde_json::from_value::<NCInitialState>(v.clone()).ok())
}

// py: lathe_cam/post_syntec.py::_source @ 56825bcafc76
pub fn _source(stage: &PostStage, header: &PostHeader) -> ScResult<(MotionStream, NCInitialState)> {
    let mut initial = resolve_initial(stage, header).ok_or_else(|| {
        post_error("stage requires an NCInitialState installation/frame contract")
    })?;
    let stream_opt: Option<MotionStream> = stage.stream.clone().or_else(|| {
        stage
            .fields
            .get("stream")
            .and_then(|v| serde_json::from_value::<MotionStream>(v.clone()).ok())
    });
    let stream = if let Some(s) = stream_opt {
        s
    } else {
        let Some(nc) = stage.fields.get("nc").and_then(Value::as_str) else {
            return Err(post_error("stage requires stream or teaching NC"));
        };
        if let Some(proof_val) = stage.fields.get("nc_verification").filter(|v| !v.is_null()) {
            let proof = proof_val
                .as_object()
                .ok_or_else(|| post_error("teaching NC evidence missing or stale"))?;
            let nc_sha = py_sha256_hex(nc.as_bytes());
            if proof.get("ok") != Some(&Value::Bool(true))
                || proof.get("nc_sha256").and_then(Value::as_str) != Some(nc_sha.as_str())
            {
                return Err(post_error("teaching NC evidence missing or stale"));
            }
        }
        if initial.dialect != "stepsorter_turning_v2" {
            return Err(post_error("source NC must use turning teaching dialect"));
        }
        let parsed_prog = parse_program(nc, None)?;
        let parsed = execute_program(&parsed_prog, &initial)?;
        let bad_dir = !(initial.spindle_direction == 0 || initial.spindle_direction == -1)
            || parsed.events.iter().any(|e| {
                e.kind == "spindle_start"
                    && e.parameters.get("direction").and_then(|d| d.value.as_i64()) != Some(-1)
            });
        if bad_dir
            && header
                .fields
                .get("spindle_direction")
                .and_then(Value::as_str)
                != Some("M03")
        {
            return Err(post_error(
                "source spindle direction requires explicit target M03 declaration",
            ));
        }
        // All these states were executed/validated; the controller post rebuilds
        // tool, speed, coolant and termination blocks explicitly below.
        let mut tools: IndexMap<String, ToolContract> = IndexMap::new();
        for t in initial.tools.values() {
            tools.insert(t.tool_id.clone(), t.clone());
        }
        let mut events: Vec<MotionEvent> = Vec::new();
        for e in &parsed.events {
            if matches!(
                e.kind.as_str(),
                "tool_change"
                    | "spindle_start"
                    | "spindle_stop"
                    | "coolant_on"
                    | "coolant_off"
                    | "program_end"
            ) {
                continue;
            }
            events.push(_teaching_axis_crossing(e, &tools)?);
        }
        let mut rebuilt = parsed;
        rebuilt.events = events;
        rebuilt.content_sha256 = String::new();
        rebuilt.seal()?;
        initial.spindle_direction = 0;
        rebuilt
    };
    if stream.current_identity()? != stream.content_sha256 || stream.offset_applications != 0 {
        return Err(post_error(
            "motion identity stale or work registration already applied",
        ));
    }
    if stream.initial_position.as_ref() != Some(&initial.position) {
        return Err(post_error("initial motion position mismatch"));
    }
    Ok((stream, initial))
}

// py: lathe_cam/post_syntec.py::_thread_source @ e9b5a914edfb
pub fn _thread_source(
    stage: &PostStage,
    header: &PostHeader,
    machine: &JsonMap<String, Value>,
) -> ScResult<(MotionStream, NCInitialState, JsonMap<String, Value>)> {
    let initial = resolve_initial(stage, header).ok_or_else(|| {
        post_error("thread stage requires NCInitialState with one installed tool")
    })?;
    if initial.tools.len() != 1 {
        return Err(post_error(
            "thread stage requires NCInitialState with one installed tool",
        ));
    }
    if stage.stream.is_some()
        || stage.fields.contains_key("stream")
        || stage.fields.contains_key("nc")
    {
        return Err(post_error(
            "thread stage cannot also contain explicit motion/NC",
        ));
    }
    let t = initial.tools.values().next().unwrap();
    let request: JsonMap<String, Value> = if let Some(req) = stage
        .fields
        .get("thread")
        .and_then(Value::as_object)
        .cloned()
    {
        req
    } else {
        let cached = stage
            .fields
            .get("thread_cycle")
            .and_then(Value::as_object)
            .ok_or_else(|| post_error("thread stage missing thread or thread_cycle"))?;
        let fb = cached
            .get("first_block")
            .and_then(Value::as_object)
            .ok_or_else(|| post_error("cached thread_cycle missing first_block"))?;
        let p_word = strict_i64(fb.get("P")).ok_or_else(|| post_error("invalid first_block.P"))?;
        let q_word = val_f64(fb.get("Q")).ok_or_else(|| post_error("invalid first_block.Q"))?;
        let r_word = val_f64(fb.get("R")).ok_or_else(|| post_error("invalid first_block.R"))?;
        let mut opts = JsonMap::new();
        opts.insert("chamfer".to_string(), Value::from((p_word / 100) % 100));
        opts.insert("finishing_passes".to_string(), Value::from(p_word / 10000));
        opts.insert("finish_allowance_mm".to_string(), Value::from(r_word));
        opts.insert("min_cut_mm".to_string(), Value::from(q_word / 1000.0));

        let mut req = JsonMap::new();
        let desig = cached
            .get("spec")
            .and_then(Value::as_object)
            .and_then(|s| s.get("designation"))
            .cloned()
            .ok_or_else(|| post_error("cached thread_cycle missing spec.designation"))?;
        req.insert("spec".to_string(), desig);
        req.insert(
            "side".to_string(),
            cached
                .get("side")
                .cloned()
                .ok_or_else(|| post_error("cached thread_cycle missing side"))?,
        );
        req.insert(
            "z_start".to_string(),
            cached
                .get("z_start_mm")
                .cloned()
                .ok_or_else(|| post_error("cached thread_cycle missing z_start_mm"))?,
        );
        req.insert(
            "z_end".to_string(),
            cached
                .get("z_end_mm")
                .cloned()
                .ok_or_else(|| post_error("cached thread_cycle missing z_end_mm"))?,
        );
        req.insert(
            "material".to_string(),
            cached
                .get("material")
                .cloned()
                .ok_or_else(|| post_error("cached thread_cycle missing material"))?,
        );
        req.insert(
            "hand".to_string(),
            cached
                .get("hand")
                .cloned()
                .unwrap_or_else(|| Value::String("right".to_string())),
        );
        req.insert(
            "run_in_mm".to_string(),
            cached.get("run_in_mm").cloned().unwrap_or(Value::Null),
        );
        req.insert("options".to_string(), Value::Object(opts));
        req
    };

    let empty_opts = JsonMap::new();
    let opts_map = request
        .get("options")
        .and_then(Value::as_object)
        .unwrap_or(&empty_opts);
    for k in opts_map.keys() {
        if !matches!(
            k.as_str(),
            "chamfer" | "finishing_passes" | "finish_allowance_mm" | "min_cut_mm"
        ) {
            return Err(post_error("unsupported thread planning option"));
        }
    }
    let mut g76_opts = G76Options::default();
    if let Some(v) = opts_map.get("chamfer") {
        g76_opts.chamfer = strict_i64(Some(v))
            .ok_or_else(|| post_error("G76 chamfer rr must be integer 00–99 in 0.1 lead units"))?;
    }
    if let Some(v) = opts_map.get("finishing_passes") {
        g76_opts.finishing_passes = strict_i64(Some(v))
            .ok_or_else(|| post_error("G76 finishing passes mm must be integer 01–99"))?;
    }
    if let Some(v) = opts_map.get("finish_allowance_mm") {
        g76_opts.finish_allowance_mm =
            val_f64(Some(v)).ok_or_else(|| post_error("invalid finish_allowance_mm"))?;
    }
    if let Some(v) = opts_map.get("min_cut_mm") {
        if !v.is_null() {
            g76_opts.min_cut_mm =
                Some(val_f64(Some(v)).ok_or_else(|| post_error("invalid min_cut_mm"))?);
        }
    }
    if let Some(h) = request.get("hand").and_then(Value::as_str) {
        g76_opts.hand = h.to_string();
    }
    if let Some(v) = request.get("run_in_mm").filter(|v| !v.is_null()) {
        g76_opts.run_in_mm = Some(val_f64(Some(v)).ok_or_else(|| {
            post_error("the thread run-in before the start must be a positive distance")
        })?);
    }

    let spec_str = request
        .get("spec")
        .and_then(Value::as_str)
        .ok_or_else(|| post_error("ThreadSpec or ISO metric designation required"))?;
    let side_str = request
        .get("side")
        .and_then(Value::as_str)
        .ok_or_else(|| post_error("thread side required"))?;
    let z_start =
        val_f64(request.get("z_start")).ok_or_else(|| post_error("finite z_start required"))?;
    let z_end = val_f64(request.get("z_end")).ok_or_else(|| post_error("finite z_end required"))?;
    let material = request
        .get("material")
        .ok_or_else(|| post_error("thread material required"))?;

    let mut plan = plan_g76(
        SpecOrStr::Designation(spec_str),
        side_str,
        z_start,
        z_end,
        ToolOrRow::Contract(t),
        material,
        Some(machine),
        &g76_opts,
    )?;

    let mut events: Vec<MotionEvent> = Vec::new();
    let mut position = initial.position.clone();
    let start_z = position
        .linear_mm
        .get("Z")
        .copied()
        .flatten()
        .unwrap_or(0.0);
    let start_r = position
        .linear_mm
        .get("R")
        .copied()
        .flatten()
        .unwrap_or(0.0);
    let plan_start = plan
        .get("start")
        .and_then(Value::as_object)
        .ok_or_else(|| post_error("plan missing start"))?;
    let axial_approach = request.get("axial_approach") == Some(&Value::Bool(true));
    let approach_pts = g76_approach((start_z, start_r), plan_start, axial_approach)?;
    let pitch = plan
        .get("second_block")
        .and_then(Value::as_object)
        .and_then(|sb| val_f64(sb.get("F")))
        .unwrap_or(0.0);
    let plan_rpm = val_f64(plan.get("rpm")).unwrap_or(0.0);
    let stage_id = stage
        .fields
        .get("stage_id")
        .and_then(Value::as_str)
        .map(str::to_string);
    let ref_pt = t
        .reference_point
        .value
        .as_str()
        .unwrap_or("unresolved")
        .to_string();

    for (index, (z, r)) in approach_pts.into_iter().enumerate() {
        let mut linear = IndexMap::new();
        linear.insert("R".to_string(), Some(r));
        linear.insert("Z".to_string(), Some(z));
        let end = MotionPoint {
            frame_id: initial.position.frame_id.clone(),
            linear_mm: linear,
            rotary_deg: IndexMap::new(),
            spindle_phase_deg: None,
        };
        let ev_id = if index == 0 {
            "g76:position".to_string()
        } else {
            format!("g76:position:{index}")
        };
        events.push(MotionEvent {
            event_id: ev_id,
            kind: "rapid".to_string(),
            operation_id: stage_id.clone(),
            tool_id: Some(t.tool_id.clone()),
            setup_id: Some(initial.setup_id.clone()),
            start: Some(position),
            end: Some(end.clone()),
            feed: FeedContract {
                mode: "per_revolution".to_string(),
                value: Some(pitch),
                unit: Some("mm/rev".to_string()),
            },
            spindle_rpm: Some(plan_rpm),
            synchronization: None,
            reference_point: ref_pt.clone(),
            compensation: declared(None, None, None, None, None),
            arc_center_offset_mm: IndexMap::new(),
            plane: None,
            requirement_ids: Vec::new(),
            source_path: String::new(),
            native_kind: None,
            parameters: IndexMap::new(),
        });
        position = end;
    }

    let mut stream = MotionStream {
        stream_id: "g76:stage".to_string(),
        events,
        source: SourceRecord::capture(&Value::Object(request.clone()), "thread_stage"),
        native_convention: initial.dialect.clone(),
        initial_position: Some(initial.position.clone()),
        offset_applications: 0,
        limitations: Vec::new(),
        content_sha256: String::new(),
    };
    stream.seal()?;
    if request.get("axial_retract") == Some(&Value::Bool(true)) {
        // An internal thread behind a throat (step-classifier#238): out of the bore along Z before the home return.
        plan.insert("axial_retract_z".to_string(), Value::from(start_z));
    }
    Ok((stream, initial, plan))
}

// py: lathe_cam/post_syntec.py::_tapping_source @ 1143db24609b
pub fn _tapping_source(
    stage: &PostStage,
    header: &PostHeader,
    machine: &JsonMap<String, Value>,
) -> ScResult<(MotionStream, NCInitialState, JsonMap<String, Value>)> {
    let initial = resolve_initial(stage, header)
        .ok_or_else(|| post_error("tapping stage requires one installed tap and NCInitialState"))?;
    if initial.tools.len() != 1 {
        return Err(post_error(
            "tapping stage requires one installed tap and NCInitialState",
        ));
    }
    if stage.stream.is_some()
        || stage.fields.contains_key("stream")
        || stage.fields.contains_key("nc")
    {
        return Err(post_error(
            "tapping stage cannot also contain explicit motion/NC",
        ));
    }
    let tool = initial.tools.values().next().unwrap();
    let request = stage
        .fields
        .get("tapping")
        .and_then(Value::as_object)
        .ok_or_else(|| post_error("tapping stage missing tapping request"))?;
    let restored = tool.source.restore()?;
    let holder_id = restored
        .as_object()
        .and_then(|m| m.get("iso_assembly"))
        .and_then(Value::as_object)
        .and_then(|iso| iso.get("holder_id"))
        .and_then(Value::as_str);
    let rows = tool_rows(machine)?;
    let holder = holder_id.and_then(|hid| {
        rows.iter()
            .find(|r| r.get("assembly_id").and_then(Value::as_str) == Some(hid))
    });
    let Some(holder_row) = holder else {
        return Err(post_error(
            "tapping tension-compression holder is unavailable",
        ));
    };
    let plan_fn = PLAN_TAPPING_HOOK
        .get()
        .ok_or_else(|| post_error("tapping planner hook is not registered"))?;
    let thread_req = request
        .get("thread")
        .and_then(Value::as_object)
        .ok_or_else(|| post_error("tapping request missing thread"))?;
    let hole_req = request
        .get("hole")
        .and_then(Value::as_object)
        .ok_or_else(|| post_error("tapping request missing hole"))?;
    let material_req = request
        .get("material")
        .ok_or_else(|| post_error("tapping request missing material"))?;
    let plan = plan_fn(
        thread_req,
        hole_req,
        tool,
        holder_row,
        machine,
        material_req,
    )?;

    let start_z = val_f64(plan.get("start_z_mm"))
        .ok_or_else(|| post_error("tapping plan missing start_z_mm"))?;
    let pitch =
        val_f64(plan.get("pitch_mm")).ok_or_else(|| post_error("tapping plan missing pitch_mm"))?;
    let rpm = val_f64(plan.get("rpm")).ok_or_else(|| post_error("tapping plan missing rpm"))?;
    let mut linear = IndexMap::new();
    linear.insert("R".to_string(), Some(0.0));
    linear.insert("Z".to_string(), Some(start_z));
    let end = MotionPoint {
        frame_id: initial.position.frame_id.clone(),
        linear_mm: linear,
        rotary_deg: IndexMap::new(),
        spindle_phase_deg: None,
    };
    let stage_id = stage
        .fields
        .get("stage_id")
        .and_then(Value::as_str)
        .map(str::to_string);
    let ref_pt = tool
        .reference_point
        .value
        .as_str()
        .unwrap_or("unresolved")
        .to_string();
    let event = MotionEvent {
        event_id: "tap:position".to_string(),
        kind: "rapid".to_string(),
        operation_id: stage_id,
        tool_id: Some(tool.tool_id.clone()),
        setup_id: Some(initial.setup_id.clone()),
        start: Some(initial.position.clone()),
        end: Some(end),
        feed: FeedContract {
            mode: "per_revolution".to_string(),
            value: Some(pitch),
            unit: Some("mm/rev".to_string()),
        },
        spindle_rpm: Some(rpm),
        synchronization: None,
        reference_point: ref_pt,
        compensation: declared(None, None, None, None, None),
        arc_center_offset_mm: IndexMap::new(),
        plane: None,
        requirement_ids: Vec::new(),
        source_path: String::new(),
        native_kind: None,
        parameters: IndexMap::new(),
    };
    let mut stream = MotionStream {
        stream_id: "tap:stage".to_string(),
        events: vec![event],
        source: SourceRecord::capture(&Value::Object(request.clone()), "tapping_stage"),
        native_convention: initial.dialect.clone(),
        initial_position: Some(initial.position.clone()),
        offset_applications: 0,
        limitations: Vec::new(),
        content_sha256: String::new(),
    };
    stream.seal()?;
    Ok((stream, initial, plan))
}

// py: lathe_cam/post_syntec.py::post_syntec_lathe @ a81f97211921
pub fn post_syntec_lathe(
    stages: &[PostStage],
    program_number: i64,
    header: &PostHeader,
    machine: &JsonMap<String, Value>,
    whole_part_evidence: Option<&JsonMap<String, Value>>,
) -> ScResult<String> {
    // Post explicit feed/rapid motion; never infer geometry or installation.
    match _post(stages, program_number, header, machine, whole_part_evidence) {
        Ok(nc) => Ok(nc),
        Err(exc) => Err(post_error(exc.message().to_string())),
    }
}

// py: lathe_cam/post_syntec.py::_post @ f4dc610a06ab
pub fn _post(
    stages: &[PostStage],
    program_number: i64,
    header: &PostHeader,
    machine: &JsonMap<String, Value>,
    whole_part_evidence: Option<&JsonMap<String, Value>>,
) -> ScResult<String> {
    syntec_file_name(program_number)?;
    let default_range = Value::Array(vec![
        Value::from(DEFAULT_PROGRAM_NUMBER_RANGE.0),
        Value::from(DEFAULT_PROGRAM_NUMBER_RANGE.1),
    ]);
    let number_range = validate_program_number_range(
        machine
            .get("program_number_range")
            .unwrap_or(&default_range),
    )?;
    if !(number_range[0] <= program_number && program_number <= number_range[1]) {
        return Err(post_error("program number outside machine range"));
    }
    effective_spindle_max_rpm(machine, None, None)?;
    let stations = strict_i64(
        machine
            .get("turret")
            .and_then(Value::as_object)
            .and_then(|t| t.get("stations")),
    )
    .ok_or_else(|| post_error("machine turret station count required"))?;
    if !(1..=99).contains(&stations) {
        return Err(post_error("machine turret station count required"));
    }
    if stages.is_empty() {
        return Err(post_error("no program stages"));
    }
    if let Some(ev) = whole_part_evidence {
        let last_after = stages
            .last()
            .and_then(|s| s.fields.get("stock_after_sha256"));
        if ev.get("ok") != Some(&Value::Bool(true)) || ev.get("stock_sha256") != last_after {
            return Err(post_error(
                "whole-part teaching evidence missing or mismatched",
            ));
        }
    }
    let part = header
        .fields
        .get("part")
        .ok_or_else(|| post_error("header missing part"))?;
    let part_str = match part {
        Value::String(s) => s.clone(),
        other => other.to_string(),
    };
    let sha = header
        .fields
        .get("request_sha256")
        .and_then(Value::as_str)
        .ok_or_else(|| post_error("request SHA must be 64 hex digits"))?;
    if !sha64_re().is_match(sha) {
        return Err(post_error("request SHA must be 64 hex digits"));
    }

    let mut lines: Vec<String> = vec!["%".to_string(), format!("O{program_number:04}")];
    lines.extend(_comment(&format!("PART {part_str}")));
    if let Some(rev) = header.fields.get("revision").filter(|v| !v.is_null()) {
        let rev_str = match rev {
            Value::String(s) => s.clone(),
            other => other.to_string(),
        };
        lines.extend(_comment(&format!("REV {rev_str}")));
    }
    lines.extend(_comment(&format!("REQ SHA {sha}")));
    lines.extend(_comment(&format!("POST syntec_22ta_lathe v{POST_VERSION}")));
    // path_reference_v1 (d2o#1940): which point of the tool the path moves; the offset must put it on the path.
    lines.extend(_comment(PATH_COMMENT));
    lines.push("(UNPROVEN - PROVE OUT ON MACHINE)".to_string());
    lines.push("G21 G18 G40 G80 G99".to_string());
    lines.push("G54".to_string());

    let decimals_i64 = match header.fields.get("coordinate_decimals") {
        None => 3,
        Some(v) => strict_i64(Some(v))
            .ok_or_else(|| post_error("coordinate_decimals must be from 3 to 9"))?,
    };
    if !(3..=9).contains(&decimals_i64) {
        return Err(post_error("coordinate_decimals must be from 3 to 9"));
    }
    let decimals = decimals_i64 as usize;
    let linear_only = header
        .fields
        .get("linear_only")
        .and_then(Value::as_bool)
        .unwrap_or(false);
    if linear_only {
        lines.push("(LINEAR ONLY - STOCK BACKEND DOES NOT REPLAY G02/G03)".to_string());
    }

    let mut active: Option<i64> = None;
    let mut running = false;
    let mut spindle_setting: Option<(String, f64, i64, String)> = None;
    let mut setup_id: Option<String> = None;
    let mut home: Option<MotionPoint> = None;
    let mut installed: HashMap<String, i64> = HashMap::new();
    let mut used_stations: HashMap<i64, String> = HashMap::new();

    // dynamic_tool_assemblies_v1: a holder that carries two inserts in this program (#135). The program
    // stops (M00) before the tool whose insert is not in the holder; the operator changes the insert.
    let mut sharing: HashMap<i64, JsonMap<String, Value>> = HashMap::new();
    let mut loaded: HashMap<i64, String> = HashMap::new();
    if let Some(ics) = header
        .fields
        .get("insert_change_stations")
        .and_then(Value::as_object)
    {
        for (k, v) in ics {
            let st_num: i64 = k
                .parse()
                .map_err(|_| post_error(format!("invalid insert_change_stations key {k}")))?;
            let obj = v
                .as_object()
                .ok_or_else(|| post_error("insert_change_stations entry must be object"))?;
            let init_ins = obj
                .get("initial")
                .and_then(Value::as_str)
                .ok_or_else(|| post_error("insert_change_stations missing initial"))?;
            sharing.insert(st_num, obj.clone());
            loaded.insert(st_num, init_ins.to_string());
        }
    }

    let mut source_position: Option<MotionPoint> = None;
    let empty_map = JsonMap::new();

    for stage in stages {
        let mut thread_plan: Option<JsonMap<String, Value>> = None;
        let mut tapping_plan: Option<JsonMap<String, Value>> = None;
        let (stream, initial) = if stage.fields.contains_key("tapping") {
            let (s, i, tp) = _tapping_source(stage, header, machine)?;
            tapping_plan = Some(tp);
            (s, i)
        } else if stage.fields.contains_key("thread") || stage.fields.contains_key("thread_cycle") {
            let (s, i, tp) = _thread_source(stage, header, machine)?;
            thread_plan = Some(tp);
            (s, i)
        } else {
            _source(stage, header)?
        };

        let g54_ok = initial.default_work_offset == 54
            && initial.work_frames.get(&54).is_some_and(|wf| {
                wf.len() == 4
                    && wf.get("kind").and_then(Value::as_str) == Some("rz")
                    && val_f64(wf.get("z_sign")) == Some(1.0)
                    && val_f64(wf.get("origin_z_mm")) == Some(0.0)
                    && val_f64(wf.get("radius_offset_mm")) == Some(0.0)
            });
        if !g54_ok {
            return Err(post_error(
                "v1 post requires explicit identity G54 R/Z registration",
            ));
        }
        if initial.spindle_direction != 0 {
            return Err(post_error("Syntec initial spindle must be stopped"));
        }
        if !matches!(initial.feed_mode.as_str(), "unknown" | "per_revolution") {
            return Err(post_error("initial feed mode incompatible"));
        }
        let frame_id = initial.position.frame_id.clone();
        _point(Some(&initial.position), &frame_id)?;
        let (home_r, _) = _point(initial.machine_home_position.as_ref(), &frame_id)?;
        if home_r < 0.0 {
            return Err(post_error("negative home X"));
        }
        let init_home = initial.machine_home_position.clone().unwrap();
        if setup_id.is_some()
            && (setup_id.as_deref() != Some(initial.setup_id.as_str())
                || home.as_ref() != Some(&init_home))
        {
            return Err(post_error("one setup/home per program required"));
        }
        setup_id = Some(initial.setup_id.clone());
        home = Some(init_home.clone());

        if let Some(op_val) = stage.fields.get("operation_id") {
            let Some(op_str) = op_val.as_str() else {
                return Err(post_error("invalid operation ID"));
            };
            if !op_id_re().is_match(op_str) {
                return Err(post_error("invalid operation ID"));
            }
            lines.push(format!("(OPERATION {})", op_str.to_ascii_uppercase()));
        }

        let transition = stage
            .fields
            .get("transition")
            .and_then(Value::as_object)
            .unwrap_or(&empty_map);
        if source_position.is_some()
            && transition.get("manual_stage_boundary") == Some(&Value::Bool(true))
        {
            if transition.get("ok") != Some(&Value::Bool(true))
                || transition.get("stock_sha256") != stage.fields.get("stock_before_sha256")
            {
                return Err(post_error(
                    "manual stage boundary requires verified transition evidence",
                ));
            }
            if running {
                lines.push("M09".to_string());
                lines.push("M05".to_string());
            }
            lines.push("G28 U0.".to_string());
            lines.push("G28 W0.".to_string());
            lines.push("M00".to_string());
            active = None;
            running = false;
        }
        if let Some(ref sp) = source_position {
            if *sp != initial.position {
                if sp.linear_mm.get("R").copied().flatten().unwrap_or(0.0) < 0.0 {
                    return Err(post_error(
                        "generated home-return rapid crosses negative X at stage boundary",
                    ));
                }
                if transition.get("ok") != Some(&Value::Bool(true))
                    || transition.get("stock_sha256") != stage.fields.get("stock_before_sha256")
                {
                    return Err(post_error(
                        "stage motion chain discontinuous; supply an explicit bridge rapid",
                    ));
                }
                active = None; // Re-index/re-enter; never reset physical position silently.
            }
        }
        source_position = Some(initial.position.clone());

        let mut codes: HashMap<String, i64> = HashMap::new();
        let mut by_tool: HashMap<String, &ToolContract> = HashMap::new();
        let mut tips: HashMap<String, Option<(f64, f64)>> = HashMap::new();
        for (&code, tool) in &initial.tools {
            if !(1..=99).contains(&(code / 100)) || !(1..=99).contains(&(code % 100)) {
                return Err(post_error("missing or invalid tool station/offset"));
            }
            if codes.contains_key(&tool.tool_id) {
                return Err(post_error("ambiguous tool installation"));
            }
            codes.insert(tool.tool_id.clone(), code);
            by_tool.insert(tool.tool_id.clone(), tool);
            // step-classifier#365: the program moves the imaginary tip of a turning or boring insert.
            tips.insert(tool.tool_id.clone(), tip_offset(Some(tool)));
        }

        let stage_id_str = stage.fields.get("stage_id").and_then(Value::as_str);
        let mut spindle_opt: Option<JsonMap<String, Value>> = stage
            .fields
            .get("spindle")
            .and_then(Value::as_object)
            .cloned()
            .or_else(|| {
                let sid = stage_id_str?;
                header
                    .fields
                    .get("spindles")
                    .and_then(Value::as_object)
                    .and_then(|m| m.get(sid))
                    .and_then(Value::as_object)
                    .cloned()
            });
        if let Some(ref tp) = thread_plan {
            let mut m = spindle_opt.unwrap_or_default();
            m.insert("mode".to_string(), Value::String("rpm".to_string()));
            m.insert(
                "rpm".to_string(),
                tp.get("rpm").cloned().unwrap_or(Value::Null),
            );
            spindle_opt = Some(m);
        }
        if let Some(ref tp) = tapping_plan {
            let mut m = spindle_opt.unwrap_or_default();
            m.insert("mode".to_string(), Value::String("rpm".to_string()));
            m.insert(
                "rpm".to_string(),
                tp.get("rpm").cloned().unwrap_or(Value::Null),
            );
            m.insert(
                "max_rpm".to_string(),
                tp.get("max_rpm").cloned().unwrap_or(Value::Null),
            );
            spindle_opt = Some(m);
        }
        let Some(spindle) = spindle_opt else {
            return Err(post_error("explicit stage spindle configuration required"));
        };
        let mode = spindle.get("mode").and_then(Value::as_str).unwrap_or("");
        if !matches!(mode, "css" | "rpm") {
            return Err(post_error("unsupported spindle mode"));
        }
        // machine_layout_v1: the spindle code of the stage (M03 without a layout).
        let direction = spindle
            .get("direction")
            .and_then(Value::as_str)
            .unwrap_or("M03");
        if !matches!(direction, "M03" | "M04") {
            return Err(post_error("spindle direction must be M03 or M04"));
        }
        if direction == "M04" && (thread_plan.is_some() || tapping_plan.is_some()) {
            return Err(post_error("a thread or tap stage requires M03"));
        }
        let s = _positive(
            spindle.get(if mode == "css" { "vc_m_min" } else { "rpm" }),
            "spindle speed",
        )?;
        if _number(s).parse::<f64>().unwrap_or(0.0) <= 0.0 {
            return Err(post_error("spindle speed cannot be represented"));
        }
        if stream.events.is_empty() {
            return Err(post_error("empty motion stage"));
        }

        let header_installs = header
            .fields
            .get("installations")
            .and_then(Value::as_object)
            .unwrap_or(&empty_map);

        for event in &stream.events {
            let comp_ok = matches!(
                event.compensation.value,
                Value::Null | Value::Number(_) | Value::String(_)
            ) && (event.compensation.value.is_null()
                || val_f64(Some(&event.compensation.value)) == Some(0.0)
                || event.compensation.value.as_str() == Some("off"));
            if event.kind == "dwell" {
                let seconds = event.parameters.get("seconds");
                let ev_tid = event.tool_id.as_deref().unwrap_or("");
                let dwell_ok = running
                    && codes.contains_key(ev_tid)
                    && installed.get(ev_tid).copied() == active
                    && event.setup_id.as_deref() == setup_id.as_deref()
                    && seconds.is_some()
                    && mode == "rpm"
                    && event.start.is_none()
                    && event.end.is_none()
                    && event.synchronization.is_none()
                    && comp_ok
                    && event.spindle_rpm == Some(s);
                if !dwell_ok {
                    return Err(post_error(
                        "dwell requires the active installed tool and setup",
                    ));
                }
                let secs = _positive(Some(&seconds.unwrap().value), "dwell seconds")?;
                let milliseconds = secs * 1000.0;
                let rounded_ms = py_round(milliseconds, 0);
                if (milliseconds - rounded_ms).abs() > 1e-7 {
                    return Err(post_error("Syntec dwell requires whole milliseconds"));
                }
                lines.push(format!("G04 P{}", rounded_ms as i64));
                continue;
            }
            if !matches!(
                event.kind.as_str(),
                "rapid" | "linear" | "arc_cw" | "arc_ccw"
            ) {
                return Err(post_error(format!(
                    "unknown or unsupported motion kind: {}",
                    event.kind
                )));
            }
            if event.synchronization.is_some() || !comp_ok {
                return Err(post_error("synchronization/compensation unsupported"));
            }
            let Some(ev_tid) = event.tool_id.as_deref() else {
                return Err(post_error("unknown event tool/setup"));
            };
            if event.setup_id.as_deref() != setup_id.as_deref() || !codes.contains_key(ev_tid) {
                return Err(post_error("unknown event tool/setup"));
            }
            let tool = by_tool[ev_tid];
            let clamp = effective_spindle_max_rpm(machine, Some(&spindle), Some(tool))?;
            if mode == "rpm" && s > clamp as f64 {
                return Err(post_error("rpm above clamp"));
            }
            let setting = (mode.to_string(), s, clamp, direction.to_string());
            let role = tool.role.as_deref().unwrap_or("");
            if matches!(role, "thread_external" | "thread_internal") && mode != "rpm" {
                return Err(post_error("threading tool requires G97 rpm"));
            }
            if matches!(
                role,
                "drill" | "centre_drill" | "center_drill" | "axial_drill" | "on_axis"
            ) && mode != "rpm"
            {
                return Err(post_error("drilling/on-axis tool requires G97 rpm"));
            }
            if matches!(
                role,
                "face"
                    | "od_rough"
                    | "od_finish"
                    | "bore"
                    | "groove_od"
                    | "groove_id"
                    | "partoff"
                    | "parting"
            ) && mode != "css"
            {
                return Err(post_error("turning tool requires G96 CSS"));
            }

            let source_code = codes[ev_tid];
            let mut installation: Option<&JsonMap<String, Value>> =
                header_installs.get(ev_tid).and_then(Value::as_object);
            if installation.is_none()
                && (stage.fields.contains_key("station")
                    || stage.fields.contains_key("offset_number"))
            {
                if codes.len() != 1 {
                    return Err(post_error(
                        "multi-tool stage requires per-tool installations",
                    ));
                }
                installation = Some(&stage.fields);
            }
            let code = if let Some(inst) = installation {
                let st = strict_i64(inst.get("station"))
                    .ok_or_else(|| post_error("missing or invalid tool station/offset"))?;
                let off = strict_i64(inst.get("offset_number"))
                    .ok_or_else(|| post_error("missing or invalid tool station/offset"))?;
                if !(1..=stations).contains(&st) || !(1..=99).contains(&off) {
                    return Err(post_error("missing or invalid tool station/offset"));
                }
                st * 100 + off
            } else {
                if source_code / 100 > stations {
                    return Err(post_error("tool station exceeds turret count"));
                }
                source_code
            };
            if let Some(&prev_code) = installed.get(ev_tid) {
                if prev_code != code {
                    return Err(post_error("tool installation changes within program"));
                }
            }
            let station_num = code / 100;
            let share = sharing.get(&station_num);
            if let Some(prev_tid) = used_stations.get(&station_num) {
                if prev_tid != ev_tid {
                    let allowed_share = share.is_some_and(|sh| {
                        let Some(ins) = sh.get("inserts").and_then(Value::as_object) else {
                            return false;
                        };
                        let keys: HashSet<&str> = ins.keys().map(String::as_str).collect();
                        keys.contains(ev_tid) && keys.contains(prev_tid.as_str())
                    });
                    if !allowed_share {
                        return Err(post_error("multiple tools assigned to one turret station"));
                    }
                }
            }
            installed.insert(ev_tid.to_string(), code);
            used_stations.insert(station_num, ev_tid.to_string());

            let (sr, sz) = _point(event.start.as_ref(), &frame_id)?;
            let (er, ez) = _point(event.end.as_ref(), &frame_id)?;
            let ev_start = event.start.as_ref().unwrap();
            let ev_end = event.end.as_ref().unwrap();
            if source_position.as_ref() != Some(ev_start) {
                return Err(post_error("discontinuous source motion"));
            }
            if ev_start != ev_end
                && _coordinates(ev_start, decimals) == _coordinates(ev_end, decimals)
            {
                return Err(post_error("motion collapses at three decimals"));
            }
            if sr < 0.0 || er < 0.0 {
                let crossing = event.parameters.get("axis_crossing");
                if event.kind != "linear"
                    || crossing.is_none_or(|c| c.value != Value::Bool(true))
                    || sz != ez
                    || sr * er >= 0.0
                {
                    return Err(post_error("negative X on a non-crossing move"));
                }
            }
            let ev_rpm = _positive(event.spindle_rpm.map(Value::from).as_ref(), "event rpm")?;
            if ev_rpm > clamp as f64 {
                return Err(post_error("rpm above clamp"));
            }
            if mode == "css" {
                // Check both endpoint speeds. Radial zero-crossings attain the
                // clamp; G50 supplies the continuous bound between endpoints.
                for diameter in [2.0 * sr, 2.0 * er] {
                    let computed = _css_rpm(s, diameter, clamp as f64);
                    _positive(Some(&Value::from(computed)), "computed CSS rpm")?;
                }
            }
            // On-axis axial feeds require G97; CSS at X0 is only for radial facing/parting.
            if mode == "css" && event.kind != "rapid" && sr == 0.0 && er == 0.0 {
                return Err(post_error("on-axis work requires G97 rpm"));
            }

            let tip = tips.get(ev_tid).copied().flatten();
            if active != Some(code) {
                if sr < 0.0 {
                    return Err(post_error("generated re-entry rapid crosses negative X"));
                }
                if running {
                    lines.push("M09".to_string());
                    lines.push("M05".to_string());
                }
                lines.push("G28 U0.".to_string());
                lines.push("G28 W0.".to_string());
                if let Some(sh) = share {
                    if let Some(new_ins) = sh
                        .get("inserts")
                        .and_then(Value::as_object)
                        .and_then(|ins| ins.get(ev_tid))
                        .and_then(Value::as_str)
                    {
                        if loaded.get(&station_num).map(String::as_str) != Some(new_ins) {
                            // A station change (step-classifier#221) changes the whole tool, an insert change the insert.
                            let kind = if sh.get("kind").and_then(Value::as_str) == Some("tool") {
                                "TOOL"
                            } else {
                                "INSERT"
                            };
                            let old_ins =
                                loaded.get(&station_num).map(String::as_str).unwrap_or("");
                            lines.extend(_comment(&format!(
                                "{kind} CHANGE STATION {station_num}: OUT {old_ins} IN {new_ins}"
                            )));
                            lines.push("M00".to_string());
                            loaded.insert(station_num, new_ins.to_string());
                        }
                    }
                }
                lines.push(format!("T{code:04}"));
                lines.push(format!("G50 S{clamp}"));
                lines.push(format!(
                    "G{} S{} {direction}",
                    if mode == "css" { 96 } else { 97 },
                    _number(s)
                ));
                lines.push("M08".to_string());
                // Axial re-entry at home radius, then radial re-entry at start Z.
                let mut re_lin = IndexMap::new();
                re_lin.insert("R".to_string(), Some(home_r));
                re_lin.insert("Z".to_string(), Some(sz));
                let re_entry = MotionPoint {
                    frame_id: frame_id.clone(),
                    linear_mm: re_lin,
                    rotary_deg: IndexMap::new(),
                    spindle_phase_deg: None,
                };
                let p1 = shifted(Some(&re_entry), tip, 1.0).unwrap();
                let p2 = shifted(Some(ev_start), tip, 1.0).unwrap();
                lines.push(format!("G00 {}", _coordinates(&p1, decimals)));
                lines.push(format!("G00 {}", _coordinates(&p2, decimals)));
                active = Some(code);
                running = true;
                spindle_setting = Some(setting);
            } else if spindle_setting.as_ref() != Some(&setting) || !running {
                lines.push(format!("G50 S{clamp}"));
                lines.push(format!(
                    "G{} S{} {direction}",
                    if mode == "css" { 96 } else { 97 },
                    _number(s)
                ));
                spindle_setting = Some(setting);
                running = true;
            }

            if matches!(event.kind.as_str(), "arc_cw" | "arc_ccw") && linear_only {
                return Err(post_error(
                    "production linear-only mode requires pre-sampled linear source motion",
                ));
            }
            let gcode = match event.kind.as_str() {
                "rapid" => "G00",
                "linear" => "G01",
                "arc_cw" => "G02",
                "arc_ccw" => "G03",
                _ => unreachable!(),
            };
            let shifted_end = shifted(Some(ev_end), tip, 1.0).unwrap();
            let mut line = format!("{gcode} {}", _coordinates(&shifted_end, decimals));
            if matches!(event.kind.as_str(), "arc_cw" | "arc_ccw") {
                let rad = _arc_radius(event, decimals)?;
                line.push_str(&format!(" R{rad:.decimals$}"));
            }
            if event.kind != "rapid" {
                if event.feed.mode != "per_revolution"
                    || event.feed.unit.as_deref() != Some("mm/rev")
                {
                    return Err(post_error("G99 mm/rev feed required"));
                }
                let f = _positive(event.feed.value.map(Value::from).as_ref(), "feed")?;
                if _number(f).parse::<f64>().unwrap_or(0.0) <= 0.0 {
                    return Err(post_error("feed cannot be represented"));
                }
                line.push_str(&format!(" F{}", _number(f)));
            }
            lines.push(line);
            source_position = Some(ev_end.clone());
        }

        if let Some(ref tp) = thread_plan {
            let first = tp
                .get("first_block")
                .and_then(Value::as_object)
                .ok_or_else(|| post_error("thread plan missing first_block"))?;
            let second = tp
                .get("second_block")
                .and_then(Value::as_object)
                .ok_or_else(|| post_error("thread plan missing second_block"))?;
            let mut allowance = _number(val_f64(first.get("R")).unwrap_or(0.0));
            if !allowance.contains('.') {
                allowance.push_str(".0");
            }
            let fp = strict_i64(first.get("P")).unwrap_or(0);
            let fq = strict_i64(first.get("Q")).unwrap_or(0);
            let sx = val_f64(second.get("X")).unwrap_or(0.0);
            let sz = val_f64(second.get("Z")).unwrap_or(0.0);
            let sp = strict_i64(second.get("P")).unwrap_or(0);
            let sq = strict_i64(second.get("Q")).unwrap_or(0);
            let sf = val_f64(second.get("F")).unwrap_or(0.0);
            lines.push(format!("G76 P{fp:06} Q{fq} R{allowance}"));
            lines.push(format!(
                "G76 X{sx:.decimals$} Z{sz:.decimals$} R0 P{sp} Q{sq} F{}",
                _number(sf)
            ));
            let cur_pos = source_position.as_ref().unwrap();
            lines.push(format!("G00 {}", _coordinates(cur_pos, decimals)));
            if let Some(retract_z) = val_f64(tp.get("axial_retract_z")) {
                let cur_r = cur_pos.linear_mm.get("R").copied().flatten().unwrap_or(0.0);
                let mut lin = IndexMap::new();
                lin.insert("R".to_string(), Some(cur_r));
                lin.insert("Z".to_string(), Some(retract_z));
                let next_pos = MotionPoint {
                    frame_id: cur_pos.frame_id.clone(),
                    linear_mm: lin,
                    rotary_deg: IndexMap::new(),
                    spindle_phase_deg: None,
                };
                lines.push(format!("G00 {}", _coordinates(&next_pos, decimals)));
                source_position = Some(next_pos);
            }
        }
        if let Some(ref tp) = tapping_plan {
            let overrun = val_f64(tp.get("overrun_allowance_mm")).unwrap_or(0.0);
            let tip_end = val_f64(tp.get("tip_end_z_mm")).unwrap_or(0.0);
            let start_z = val_f64(tp.get("start_z_mm")).unwrap_or(0.0);
            let pitch = val_f64(tp.get("pitch_mm")).unwrap_or(0.0);
            let dwell_s = val_f64(tp.get("dwell_s")).unwrap_or(0.0);
            let dwell_ms = (1000.0 * dwell_s).ceil() as i64;
            lines.extend(_comment(&format!(
                "G32 TAP FLOATING HOLDER OVERRUN {overrun:.6} MM"
            )));
            lines.push(format!("G32 Z{tip_end:.decimals$} F{}", _number(pitch)));
            lines.push("M05".to_string());
            lines.push(format!("G04 P{dwell_ms}"));
            lines.push("M04".to_string());
            lines.push(format!("G32 Z{start_z:.decimals$} F{}", _number(pitch)));
            lines.push("M05".to_string());
            lines.push(format!("G04 P{dwell_ms}"));
            running = false;
        }
    }

    if source_position
        .as_ref()
        .and_then(|p| p.linear_mm.get("R").copied().flatten())
        .unwrap_or(0.0)
        < 0.0
    {
        return Err(post_error("generated home-return rapid crosses negative X"));
    }
    lines.push("M09".to_string());
    lines.push("M05".to_string());
    lines.push("G28 U0.".to_string());
    lines.push("G28 W0.".to_string());
    lines.push("M30".to_string());
    lines.push("%".to_string());

    if lines
        .iter()
        .any(|line| line.len() > 120 || !line.is_ascii() || *line != line.to_ascii_uppercase())
    {
        return Err(post_error("NC line format invalid"));
    }
    Ok(format!("{}\n", lines.join("\n")))
}
