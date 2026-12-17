//! NC-only interpretation. Expected motion and target geometry are not inputs.
//! Ported 1:1 from `lathe_cam/nc_interpreter.py`.

use std::collections::BTreeSet;
use std::f64::consts::PI;
use std::sync::OnceLock;

use regex::Regex;
use sc_py::{IndexMap, JsonMap, ScError, ScResult, Value};
use serde::{Deserialize, Serialize};

use crate::cam_resources::{
    declared, finite_f64, DeclaredValue, FeedContract, MotionEvent, MotionPoint, MotionStream,
    SourceRecord, SpindleSynchronization, ToolContract,
};
use crate::frame_contracts::rigid_matrix_valid;
use crate::nc_dialects::{dialects, expand_g71, expand_g76, TeachingDialect, G76_PROFILE_ANGLES};
use crate::tool_tip::{shifted, tip_offset};

fn syntec_header_regex() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"(?i)\(POST SYNTEC_22TA_LATHE\b").expect("valid header regex"))
}

fn nc_token_regex() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| {
        Regex::new(r"([A-Z])([+-]?(?:\d+(?:\.\d*)?|\.\d+))").expect("valid token regex")
    })
}

fn is_whole_number(v: f64) -> bool {
    v.is_finite() && v.fract() == 0.0
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NcBlock {
    pub line: usize,
    pub words: IndexMap<String, Vec<f64>>,
    pub tokens: IndexMap<String, String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ParsedProgram {
    pub blocks: Vec<NcBlock>,
    pub labels: IndexMap<i64, usize>,
    pub source: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NCInitialState {
    pub dialect: String,
    pub position: MotionPoint,
    pub tools: IndexMap<i64, ToolContract>,
    pub setup_id: String,
    pub work_frames: IndexMap<i64, JsonMap<String, Value>>,
    pub default_work_offset: i64,
    pub initial_tool_code: Option<i64>,
    pub stock_radius_mm: Option<f64>,
    pub tool_axes: IndexMap<String, Vec<f64>>,
    pub setup_transitions: IndexMap<(i64, i64), JsonMap<String, Value>>,
    pub spindle_rpm: Option<f64>,
    pub spindle_direction: i64,
    pub feed_mode: String,
    pub feed_value: Option<f64>,
    // Tool-reference position at machine home, in position.frame_id (R/Z mm).
    // G28 U0 returns R only; G28 W0 returns Z only. Never work-offset zero.
    pub machine_home_position: Option<MotionPoint>,
}

impl NCInitialState {
    pub fn to_contract_value(&self) -> ScResult<Value> {
        let mut obj = JsonMap::new();
        obj.insert("dialect".to_string(), Value::String(self.dialect.clone()));
        obj.insert(
            "position".to_string(),
            serde_json::to_value(&self.position)?,
        );
        let mut tools_map = JsonMap::new();
        for (k, v) in &self.tools {
            tools_map.insert(k.to_string(), serde_json::to_value(v)?);
        }
        obj.insert("tools".to_string(), Value::Object(tools_map));
        obj.insert("setup_id".to_string(), Value::String(self.setup_id.clone()));
        let mut frames_map = JsonMap::new();
        for (k, v) in &self.work_frames {
            frames_map.insert(k.to_string(), Value::Object(v.clone()));
        }
        obj.insert("work_frames".to_string(), Value::Object(frames_map));
        obj.insert(
            "default_work_offset".to_string(),
            Value::from(self.default_work_offset),
        );
        obj.insert(
            "initial_tool_code".to_string(),
            match self.initial_tool_code {
                Some(v) => Value::from(v),
                None => Value::Null,
            },
        );
        obj.insert(
            "stock_radius_mm".to_string(),
            match self.stock_radius_mm {
                Some(v) => Value::from(v),
                None => Value::Null,
            },
        );
        obj.insert(
            "tool_axes".to_string(),
            serde_json::to_value(&self.tool_axes)?,
        );
        let mut transitions_map = JsonMap::new();
        for ((a, b), v) in &self.setup_transitions {
            transitions_map.insert(format!("{a},{b}"), Value::Object(v.clone()));
        }
        obj.insert(
            "setup_transitions".to_string(),
            Value::Object(transitions_map),
        );
        obj.insert(
            "spindle_rpm".to_string(),
            match self.spindle_rpm {
                Some(v) => Value::from(v),
                None => Value::Null,
            },
        );
        obj.insert(
            "spindle_direction".to_string(),
            Value::from(self.spindle_direction),
        );
        obj.insert(
            "feed_mode".to_string(),
            Value::String(self.feed_mode.clone()),
        );
        obj.insert(
            "feed_value".to_string(),
            match self.feed_value {
                Some(v) => Value::from(v),
                None => Value::Null,
            },
        );
        obj.insert(
            "machine_home_position".to_string(),
            match &self.machine_home_position {
                Some(p) => serde_json::to_value(p)?,
                None => Value::Null,
            },
        );
        Ok(Value::Object(obj))
    }
}

// py: lathe_cam/nc_interpreter.py::_strip_comments @ e4f41ab77a5d
pub fn _strip_comments(raw: &str) -> ScResult<String> {
    let mut depth: i32 = 0;
    let mut out = String::with_capacity(raw.len());
    for c in raw.chars() {
        if c == ';' && depth == 0 {
            break;
        }
        if c == '(' {
            depth += 1;
        } else if c == ')' {
            if depth == 0 {
                return Err(ScError::ValueError("unmatched NC comment".to_string()));
            }
            depth -= 1;
        } else if depth == 0 {
            out.push(c);
        }
    }
    if depth != 0 {
        return Err(ScError::ValueError("unterminated NC comment".to_string()));
    }
    Ok(out.trim().to_uppercase())
}

// py: lathe_cam/nc_interpreter.py::parse_program @ 843bfabcaa13
pub fn parse_program(text: &str, dialect: Option<&str>) -> ScResult<ParsedProgram> {
    // Parse syntax; an explicit dialect also validates its code/word allowlist.
    //
    // Syntec post headers select that dialect when the argument is omitted.
    // Execution revalidates against the initial contract, including headerless NC.
    let dialect_name: Option<&str> = if dialect.is_none() && syntec_header_regex().is_match(text) {
        Some("syntec_22ta_lathe")
    } else {
        dialect
    };
    let all_dialects = dialects();
    let contract = dialect_name.and_then(|d| all_dialects.get(d));
    if dialect_name.is_some() && contract.is_none() {
        return Err(ScError::ValueError("NC dialect unknown".to_string()));
    }

    let mut blocks: Vec<NcBlock> = Vec::new();
    let token_re = nc_token_regex();
    for (idx, raw) in text.lines().enumerate() {
        let line_number = idx + 1;
        let code = _strip_comments(raw)?;
        if code.is_empty() || code == "%" {
            continue;
        }
        let compact: String = code.chars().filter(|c| !c.is_whitespace()).collect();
        let mut tokens_vec: Vec<(String, String)> = Vec::new();
        let mut reconstructed = String::with_capacity(compact.len());
        for cap in token_re.captures_iter(&compact) {
            let k = cap[1].to_string();
            let v = cap[2].to_string();
            reconstructed.push_str(&k);
            reconstructed.push_str(&v);
            tokens_vec.push((k, v));
        }
        if reconstructed != compact || tokens_vec.is_empty() {
            return Err(ScError::ValueError(format!(
                "unsupported NC syntax at line {line_number}"
            )));
        }
        let mut words: IndexMap<String, Vec<f64>> = IndexMap::new();
        let mut tokens_map: IndexMap<String, String> = IndexMap::new();
        for (key, value) in tokens_vec {
            let number: f64 = value
                .parse()
                .map_err(|_| ScError::ValueError("nonfinite NC word".to_string()))?;
            if !finite_f64(number) {
                return Err(ScError::ValueError("nonfinite NC word".to_string()));
            }
            if words.contains_key(&key) && !matches!(key.as_str(), "G" | "M") {
                return Err(ScError::ValueError(format!("duplicate NC word {key}")));
            }
            words.entry(key.clone()).or_default().push(number);
            tokens_map.insert(key, value);
        }
        if words
            .keys()
            .any(|k| !k.chars().all(|c| "OGMNXYZABCIJKFRPQUWST".contains(c)))
        {
            return Err(ScError::ValueError("unsupported NC word".to_string()));
        }
        if let Some(o_vals) = words.get("O") {
            if words.len() != 1 || !blocks.is_empty() {
                return Err(ScError::ValueError(
                    "program number must precede execution".to_string(),
                ));
            }
            if let Some(c) = contract {
                if c.name == "syntec_22ta_lathe" {
                    let ov = o_vals[0];
                    if !is_whole_number(ov) || !(1.0..=9999.0).contains(&ov) {
                        return Err(ScError::ValueError(
                            "invalid Syntec program number".to_string(),
                        ));
                    }
                }
            }
            continue;
        }
        if let Some(c) = contract {
            _validate_codes(&words, c)?;
            if c.name == "syntec_22ta_lathe" {
                _validate_syntec_words(&words)?;
            }
        }
        blocks.push(NcBlock {
            line: line_number,
            words,
            tokens: tokens_map,
        });
    }

    let mut labels: IndexMap<i64, usize> = IndexMap::new();
    for (i, b) in blocks.iter().enumerate() {
        if let Some(n_vals) = b.words.get("N") {
            let n = n_vals[0];
            if !is_whole_number(n) || labels.contains_key(&(n as i64)) {
                return Err(ScError::ValueError(
                    "duplicate or invalid block number".to_string(),
                ));
            }
            labels.insert(n as i64, i);
        }
    }
    Ok(ParsedProgram {
        blocks,
        labels,
        source: text.to_string(),
    })
}

// py: lathe_cam/nc_interpreter.py::_validate_codes @ 60ea5bb5ed5f
pub fn _validate_codes(
    words: &IndexMap<String, Vec<f64>>,
    dialect: &TeachingDialect,
) -> ScResult<()> {
    for (key, allowed) in [("G", &dialect.supported_g), ("M", &dialect.supported_m)] {
        if let Some(vals) = words.get(key) {
            if vals
                .iter()
                .any(|&v| !is_whole_number(v) || !allowed.contains(&(v as i64)))
            {
                return Err(ScError::ValueError(format!("unsupported {key} mode")));
            }
        }
    }
    Ok(())
}

// py: lathe_cam/nc_interpreter.py::_validate_syntec_words @ f2a9230f6775
pub fn _validate_syntec_words(w: &IndexMap<String, Vec<f64>>) -> ScResult<()> {
    // Closed v1 grammar: no ignored cycle, incremental, or centre words.
    let empty: Vec<f64> = Vec::new();
    let gs = w.get("G").unwrap_or(&empty);
    if gs.contains(&4.0) {
        let extra = w.keys().any(|k| !matches!(k.as_str(), "N" | "G" | "P"));
        let p_bad = match w.get("P") {
            None => true,
            Some(pv) => pv[0] < 0.0 || !is_whole_number(pv[0]),
        };
        if gs.len() != 1 || gs[0] != 4.0 || extra || p_bad {
            return Err(ScError::ValueError(
                "G04 requires a separate nonnegative integer P milliseconds block".to_string(),
            ));
        }
        return Ok(());
    }
    if gs.contains(&76.0) {
        if gs.len() != 1 || gs[0] != 76.0 {
            return Err(ScError::ValueError(
                "G76 requires a separate cycle block".to_string(),
            ));
        }
        let fields: BTreeSet<&str> = w
            .keys()
            .map(String::as_str)
            .filter(|&k| k != "N" && k != "G")
            .collect();
        let is_first: BTreeSet<&str> = ["P", "Q", "R"].into_iter().collect();
        let is_second: BTreeSet<&str> = ["X", "Z", "R", "P", "Q", "F"].into_iter().collect();
        if fields != is_first && fields != is_second {
            return Err(ScError::ValueError(
                "G76 requires explicit two-block parameters".to_string(),
            ));
        }
        for k in ["P", "Q"] {
            let v = w[k][0];
            if !is_whole_number(v) || v <= 0.0 {
                return Err(ScError::ValueError(
                    "G76 P/Q must be positive packed/integer values".to_string(),
                ));
            }
        }
        if fields == is_first {
            let p = w["P"][0] as i64;
            if !(10000..=999999).contains(&p)
                || !G76_PROFILE_ANGLES.contains(&(p % 100))
                || w["R"][0] < 0.0
            {
                return Err(ScError::ValueError(
                    "invalid G76 mmrraa/finish allowance".to_string(),
                ));
            }
        } else if w["R"][0] != 0.0 || w["F"][0] <= 0.0 || w["X"][0] <= 0.0 {
            return Err(ScError::ValueError(
                "invalid G76 taper/lead/diameter".to_string(),
            ));
        }
        return Ok(());
    }
    if gs.contains(&74.0) {
        if gs.len() != 1 || gs[0] != 74.0 {
            return Err(ScError::ValueError(
                "G74 requires a separate cycle block".to_string(),
            ));
        }
        let fields: BTreeSet<&str> = w
            .keys()
            .map(String::as_str)
            .filter(|&k| k != "N" && k != "G")
            .collect();
        // Syntec 22TA / Fanuc two-line G74 axial peck drilling:
        // Block 1: G74 R<retract_mm>
        // Block 2: G74 [X<dia>] Z<depth_mm> Q<peck_um> [P<step_um>] [R<relief_mm>] F<feed>
        let is_first = fields.len() == 1 && fields.contains("R");
        let is_second = fields.contains("Z")
            && fields.contains("Q")
            && fields.contains("F")
            && fields
                .iter()
                .all(|k| matches!(*k, "X" | "Z" | "P" | "Q" | "R" | "F"));
        if !is_first && !is_second {
            return Err(ScError::ValueError(
                "G74 requires explicit two-block R or Z/Q/F parameters".to_string(),
            ));
        }
        if is_first {
            if w["R"][0] < 0.0 {
                return Err(ScError::ValueError(
                    "G74 retract R must be nonnegative".to_string(),
                ));
            }
        } else {
            let q = w["Q"][0];
            if !is_whole_number(q) || q <= 0.0 {
                return Err(ScError::ValueError(
                    "G74 Q peck increment must be positive integer micrometres".to_string(),
                ));
            }
            if w["F"][0] <= 0.0 {
                return Err(ScError::ValueError(
                    "G74 F feed must be positive".to_string(),
                ));
            }
            if let Some(p) = w.get("P") {
                if !is_whole_number(p[0]) || p[0] <= 0.0 {
                    return Err(ScError::ValueError(
                        "G74 P step must be positive integer micrometres".to_string(),
                    ));
                }
            }
            if let Some(r) = w.get("R") {
                if r[0] < 0.0 {
                    return Err(ScError::ValueError(
                        "G74 R relief must be nonnegative".to_string(),
                    ));
                }
            }
        }
        return Ok(());
    }
    if gs.contains(&84.0) {
        let g84_count = gs.iter().filter(|&&g| g == 84.0).count();
        let g99_count = gs.iter().filter(|&&g| g == 99.0).count();
        if g84_count != 1 || g99_count > 1 || gs.len() != g84_count + g99_count {
            return Err(ScError::ValueError(
                "G84 requires a separate tapping cycle block".to_string(),
            ));
        }
        let fields: BTreeSet<&str> = w
            .keys()
            .map(String::as_str)
            .filter(|&k| k != "N" && k != "G")
            .collect();
        if !fields.contains("Z")
            || !fields.contains("F")
            || !fields
                .iter()
                .all(|k| matches!(*k, "X" | "Z" | "R" | "P" | "F"))
        {
            return Err(ScError::ValueError(
                "G84 requires Z depth and F pitch/feed without unsupported words".to_string(),
            ));
        }
        if w["F"][0] <= 0.0 {
            return Err(ScError::ValueError(
                "G84 F pitch/feed must be positive".to_string(),
            ));
        }
        if let Some(p) = w.get("P") {
            if p[0] < 0.0 || !is_whole_number(p[0]) {
                return Err(ScError::ValueError(
                    "G84 P dwell must be nonnegative integer milliseconds".to_string(),
                ));
            }
        }
        return Ok(());
    }
    let ms = w.get("M").unwrap_or(&empty);
    if ms.contains(&21.0) || ms.contains(&22.0) {
        if ms.contains(&21.0) && ms.contains(&22.0) {
            return Err(ScError::ValueError(
                "conflicting Syntec tailstock M mode".to_string(),
            ));
        }
        if w.keys().any(|k| !matches!(k.as_str(), "N" | "M")) {
            return Err(ScError::ValueError(
                "M21/M22 tailstock quill requires a separate non-motion block".to_string(),
            ));
        }
        return Ok(());
    }
    let modal_groups: &[&[f64]] = &[
        &[0.0, 1.0, 2.0, 3.0, 4.0, 32.0],
        &[18.0],
        &[21.0],
        &[28.0],
        &[40.0],
        &[50.0],
        &[54.0, 55.0],
        &[80.0],
        &[96.0, 97.0],
        &[99.0],
    ];
    if modal_groups
        .iter()
        .any(|group| gs.iter().filter(|g| group.contains(g)).count() > 1)
    {
        return Err(ScError::ValueError(
            "conflicting Syntec modal group".to_string(),
        ));
    }
    if w.keys()
        .any(|k| !k.chars().all(|c| "NGMSTFXZRUWP".contains(c)))
    {
        return Err(ScError::ValueError("unsupported Syntec word".to_string()));
    }
    if w.contains_key("P") {
        return Err(ScError::ValueError(
            "Syntec P requires G04 or G76".to_string(),
        ));
    }
    if gs.contains(&28.0) {
        let extra = w.keys().any(|k| !k.chars().all(|c| "NGUW".contains(c)));
        let uw_count = usize::from(w.contains_key("U")) + usize::from(w.contains_key("W"));
        if gs.len() != 1 || gs[0] != 28.0 || extra || uw_count != 1 {
            return Err(ScError::ValueError(
                "G28 requires a separate U0 or W0 block".to_string(),
            ));
        }
        for k in ["U", "W"] {
            if let Some(vals) = w.get(k) {
                if vals[0] != 0.0 {
                    return Err(ScError::ValueError(
                        "G28 intermediate move unsupported".to_string(),
                    ));
                }
            }
        }
        return Ok(());
    }
    if w.contains_key("U") || w.contains_key("W") {
        return Err(ScError::ValueError(
            "incremental word outside G28".to_string(),
        ));
    }
    if gs.contains(&50.0) {
        let extra = w.keys().any(|k| !k.chars().all(|c| "NGS".contains(c)));
        if gs.len() != 1 || gs[0] != 50.0 || extra || !w.contains_key("S") {
            return Err(ScError::ValueError("G50 requires only S clamp".to_string()));
        }
        return Ok(());
    }
    if let Some(t_vals) = w.get("T") {
        let t = t_vals[0];
        let extra = w.keys().any(|k| !k.chars().all(|c| "NT".contains(c)));
        let ti = t as i64;
        if extra
            || !is_whole_number(t)
            || !(1..=99).contains(&(ti / 100))
            || !(1..=99).contains(&(ti % 100))
        {
            return Err(ScError::ValueError(
                "invalid Syntec station/offset word".to_string(),
            ));
        }
    }
    let has_speed_g = gs.iter().any(|&g| g == 96.0 || g == 97.0);
    if w.contains_key("S") && !has_speed_g {
        return Err(ScError::ValueError(
            "Syntec S requires G96/G97 or G50".to_string(),
        ));
    }
    if has_speed_g
        && (!w.contains_key("S") || w.keys().any(|k| !k.chars().all(|c| "NGSM".contains(c))))
    {
        return Err(ScError::ValueError(
            "Syntec speed block requires S without motion".to_string(),
        ));
    }
    if w.contains_key("R") && !gs.iter().any(|&g| g == 2.0 || g == 3.0) {
        return Err(ScError::ValueError(
            "Syntec R requires explicit arc mode".to_string(),
        ));
    }
    if w.contains_key("R") && !w.contains_key("X") && !w.contains_key("Z") {
        return Err(ScError::ValueError("arc endpoint missing".to_string()));
    }
    if w.contains_key("F") && !w.contains_key("X") && !w.contains_key("Z") {
        return Err(ScError::ValueError("unused feed word".to_string()));
    }
    Ok(())
}

// py: lathe_cam/nc_interpreter.py::_radius_arc @ fd4612f59d96
pub fn _radius_arc(
    start: &IndexMap<String, f64>,
    end: &IndexMap<String, f64>,
    radius: f64,
    clockwise: bool,
) -> ScResult<IndexMap<String, f64>> {
    // R arc in ordered (Z, radius-X): G02 CW viewed from +Y toward -Y.
    //
    // Positive R selects <=180 degrees; negative R selects >180 degrees.
    // Turret location does not invert the programmed positive axes.
    let dz = end["Z"] - start["Z"];
    let dr = (end["X"] - start["X"]) / 2.0;
    let chord = sc_py::py_hypot(dz, dr);
    let r = radius.abs();
    if r <= 0.0 || chord <= 1e-12 || chord > 2.0 * r + 1e-9 {
        return Err(ScError::ValueError("R arc geometry invalid".to_string()));
    }
    let height = (r * r - chord * chord / 4.0).max(0.0).sqrt();
    let side = (if clockwise { -1.0 } else { 1.0 }) * (if radius >= 0.0 { 1.0 } else { -1.0 });
    let mut out = IndexMap::new();
    out.insert("Z".to_string(), dz / 2.0 - side * dr / chord * height);
    out.insert("R".to_string(), dr / 2.0 + side * dz / chord * height);
    Ok(out)
}

fn frame_matrix(frame: &JsonMap<String, Value>) -> Option<Vec<Vec<f64>>> {
    let arr = frame.get("matrix")?.as_array()?;
    let mut mat = Vec::with_capacity(arr.len());
    for row_v in arr {
        let row_arr = row_v.as_array()?;
        let mut row = Vec::with_capacity(row_arr.len());
        for v in row_arr {
            row.push(v.as_f64()?);
        }
        mat.push(row);
    }
    Some(mat)
}

fn frame_z_sign(frame: &JsonMap<String, Value>) -> Option<i64> {
    frame.get("z_sign").and_then(|v| {
        v.as_i64().or_else(|| {
            v.as_f64()
                .filter(|f| *f == 1.0 || *f == -1.0)
                .map(|f| f as i64)
        })
    })
}

// py: lathe_cam/nc_interpreter.py::execute_program @ 26ac1af08ef1
pub fn execute_program(
    program: &ParsedProgram,
    initial: &NCInitialState,
) -> ScResult<MotionStream> {
    let all_dialects = dialects();
    let dialect = all_dialects
        .get(&initial.dialect)
        .ok_or_else(|| ScError::ValueError("NC dialect unknown".to_string()))?;
    let syntec = dialect.name == "syntec_22ta_lathe";
    if !initial
        .work_frames
        .contains_key(&initial.default_work_offset)
    {
        return Err(ScError::ValueError(
            "initial work registration unknown".to_string(),
        ));
    }

    let blocks = &program.blocks;
    let labels = &program.labels;
    let mut events: Vec<MotionEvent> = Vec::new();
    let mut position = initial.position.clone();
    let mut tool_code = initial.initial_tool_code;
    let mut setup = initial.setup_id.clone();
    let mut offset = initial.default_work_offset;
    let mut rpm = initial.spindle_rpm;
    let mut spindle = initial.spindle_direction;
    let mut feed_mode = initial.feed_mode.clone();
    let mut feed = initial.feed_value;
    let mut speed_mode = "rpm".to_string();
    let mut speed_value = rpm;
    let mut rpm_clamp: Option<f64> = None;
    let mut units = false;
    let mut plane: Option<String> = None;
    let mut comp = false;
    let mut speed = false;
    let mut motion: Option<i64> = None;
    let mut ended = false;
    let mut stopped = false;
    let mut locked = false;
    let mut driven = false;
    let mut phase: Option<f64> = None;
    let mut g71: Option<(f64, f64)> = None;
    let mut skip: BTreeSet<usize> = BTreeSet::new();
    let mut last_cycle: Option<(i64, i64)> = None;
    let mut g74_retract: Option<f64> = None;
    let mut g76: Option<IndexMap<String, f64>> = None;
    let mut spindle_stopped_before_start = spindle == 0;

    let one = |words: &IndexMap<String, Vec<f64>>,
               key: &str,
               default: Option<f64>|
     -> Option<f64> { words.get(key).map(|v| v[0]).or(default) };

    let get_tool = |tc: Option<i64>| -> ScResult<&ToolContract> {
        let code =
            tc.ok_or_else(|| ScError::ValueError("NC tool/offset identity unknown".to_string()))?;
        initial
            .tools
            .get(&code)
            .ok_or_else(|| ScError::ValueError("NC tool/offset identity unknown".to_string()))
    };

    let work_position = |offset: i64, position: &MotionPoint| -> ScResult<IndexMap<String, f64>> {
        let frame = initial
            .work_frames
            .get(&offset)
            .ok_or_else(|| ScError::KeyError(offset.to_string()))?;
        if dialect.coordinate_system == "rz" {
            let r = position
                .linear_mm
                .get("R")
                .and_then(|v| *v)
                .ok_or_else(|| ScError::KeyError("R".to_string()))?;
            let z = position
                .linear_mm
                .get("Z")
                .and_then(|v| *v)
                .ok_or_else(|| ScError::KeyError("Z".to_string()))?;
            let rad_off = frame
                .get("radius_offset_mm")
                .and_then(Value::as_f64)
                .ok_or_else(|| ScError::KeyError("radius_offset_mm".to_string()))?;
            let orig_z = frame
                .get("origin_z_mm")
                .and_then(Value::as_f64)
                .ok_or_else(|| ScError::KeyError("origin_z_mm".to_string()))?;
            let z_sign =
                frame_z_sign(frame).ok_or_else(|| ScError::KeyError("z_sign".to_string()))? as f64;
            let mut out = IndexMap::new();
            out.insert("X".to_string(), 2.0 * (r - rad_off));
            out.insert("Z".to_string(), (z - orig_z) * z_sign);
            return Ok(out);
        }
        let matrix = frame_matrix(frame).ok_or_else(|| ScError::KeyError("matrix".to_string()))?;
        let mut p = [0.0; 3];
        for (idx, k) in ["X", "Y", "Z"].iter().enumerate() {
            let val = position
                .linear_mm
                .get(*k)
                .and_then(|v| *v)
                .ok_or_else(|| ScError::KeyError((*k).to_string()))?;
            p[idx] = val - matrix[idx][3];
        }
        let mut out = IndexMap::new();
        for (i, k) in ["X", "Y", "Z"].iter().enumerate() {
            let val: f64 = (0..3).map(|j| matrix[j][i] * p[j]).sum();
            out.insert((*k).to_string(), val);
        }
        Ok(out)
    };

    let transform = |offset: i64, values: &IndexMap<String, f64>| -> ScResult<MotionPoint> {
        let frame = initial
            .work_frames
            .get(&offset)
            .ok_or_else(|| ScError::KeyError(offset.to_string()))?;
        if dialect.coordinate_system == "rz" {
            let z_sign = frame_z_sign(frame);
            if frame.get("kind").and_then(Value::as_str) != Some("rz")
                || !matches!(z_sign, Some(-1) | Some(1))
            {
                return Err(ScError::ValueError(
                    "RZ work registration required".to_string(),
                ));
            }
            let orig_z = frame.get("origin_z_mm").and_then(Value::as_f64);
            let rad_off = frame.get("radius_offset_mm").and_then(Value::as_f64);
            if !orig_z.is_some_and(finite_f64) || !rad_off.is_some_and(finite_f64) {
                return Err(ScError::ValueError("unknown work offset".to_string()));
            }
            let mut linear = IndexMap::new();
            linear.insert("R".to_string(), Some(values["X"] / 2.0 + rad_off.unwrap()));
            linear.insert(
                "Z".to_string(),
                Some(values["Z"] * (z_sign.unwrap() as f64) + orig_z.unwrap()),
            );
            return Ok(MotionPoint {
                frame_id: initial.position.frame_id.clone(),
                linear_mm: linear,
                rotary_deg: IndexMap::new(),
                spindle_phase_deg: None,
            });
        }
        let matrix = frame_matrix(frame);
        if frame.get("kind").and_then(Value::as_str) != Some("rigid_3d")
            || !rigid_matrix_valid(matrix.as_deref())
        {
            return Err(ScError::ValueError(
                "declared Cartesian work registration required".to_string(),
            ));
        }
        let mat = matrix.unwrap();
        let xyz = [values["X"], values["Y"], values["Z"]];
        let mut linear = IndexMap::new();
        for (i, k) in ["X", "Y", "Z"].iter().enumerate() {
            let val: f64 = (0..3).map(|j| mat[i][j] * xyz[j]).sum::<f64>() + mat[i][3];
            linear.insert((*k).to_string(), Some(val));
        }
        Ok(MotionPoint {
            frame_id: initial.position.frame_id.clone(),
            linear_mm: linear,
            rotary_deg: IndexMap::new(),
            spindle_phase_deg: None,
        })
    };

    let current_rpm = |rpm: Option<f64>,
                       speed_mode: &str,
                       speed_value: Option<f64>,
                       rpm_clamp: Option<f64>,
                       offset: i64,
                       position: &MotionPoint|
     -> ScResult<Option<f64>> {
        if !syntec {
            return Ok(rpm);
        }
        if speed_mode == "css" {
            let clamp = rpm_clamp
                .filter(|&v| finite_f64(v) && v > 0.0)
                .ok_or_else(|| ScError::ValueError("CSS requires G50 clamp".to_string()))?;
            let wp = work_position(offset, position)?;
            let x = wp["X"].abs();
            if x == 0.0 {
                return Ok(Some(clamp));
            }
            let sv = speed_value
                .ok_or_else(|| ScError::ValueError("spindle RPM missing".to_string()))?;
            return Ok(Some(clamp.min(1000.0 * sv / (PI * x))));
        }
        if let (Some(sv), Some(clamp)) = (speed_value, rpm_clamp) {
            if finite_f64(sv) && finite_f64(clamp) && sv > clamp {
                return Err(ScError::ValueError(
                    "spindle RPM exceeds G50 clamp".to_string(),
                ));
            }
        }
        Ok(speed_value)
    };

    let push_state = |events: &mut Vec<MotionEvent>,
                      kind: &str,
                      parameters: Option<IndexMap<String, DeclaredValue>>,
                      block_line: usize,
                      tool_code: Option<i64>,
                      setup: &str,
                      feed_mode: &str,
                      feed: Option<f64>,
                      rpm: Option<f64>|
     -> ScResult<()> {
        let tool_id = if tool_code.is_some() {
            Some(get_tool(tool_code)?.tool_id.clone())
        } else {
            None
        };
        let mut params = parameters.unwrap_or_default();
        params.insert(
            "nc_line".to_string(),
            declared(Some(Value::from(block_line as i64)), None, None, None, None),
        );
        events.push(MotionEvent {
            event_id: format!("nc:{}", events.len()),
            kind: kind.to_string(),
            operation_id: None,
            tool_id,
            setup_id: Some(setup.to_string()),
            start: None,
            end: None,
            feed: FeedContract {
                mode: feed_mode.to_string(),
                value: feed,
                unit: Some(
                    if feed_mode == "per_revolution" {
                        "mm/rev"
                    } else {
                        "mm/min"
                    }
                    .to_string(),
                ),
            },
            spindle_rpm: rpm,
            synchronization: None,
            reference_point: "unresolved".to_string(),
            compensation: DeclaredValue::default(),
            arc_center_offset_mm: IndexMap::new(),
            plane: None,
            requirement_ids: Vec::new(),
            source_path: String::new(),
            native_kind: None,
            parameters: params,
        });
        Ok(())
    };

    let emit = |events: &mut Vec<MotionEvent>,
                position: &mut MotionPoint,
                rpm: &mut Option<f64>,
                kind: &str,
                end: MotionPoint,
                sync: Option<SpindleSynchronization>,
                arc: Option<IndexMap<String, f64>>,
                block_line: usize,
                tool_code: Option<i64>,
                setup: &str,
                offset: i64,
                spindle: i64,
                driven: bool,
                feed_mode: &str,
                feed: Option<f64>,
                speed_mode: &str,
                speed_value: Option<f64>,
                rpm_clamp: Option<f64>,
                plane: Option<&str>,
                spindle_stopped_before_start: bool|
     -> ScResult<()> {
        *rpm = current_rpm(*rpm, speed_mode, speed_value, rpm_clamp, offset, position)?;
        let t = if tool_code.is_some() {
            Some(get_tool(tool_code)?)
        } else {
            None
        };
        if t.is_none() && !(syntec && kind == "rapid") {
            return Err(ScError::ValueError(
                "NC tool/offset identity unknown".to_string(),
            ));
        }
        if kind != "rapid"
            && (!feed.is_some_and(|f| finite_f64(f) && f > 0.0)
                || !rpm.is_some_and(|r| finite_f64(r) && r > 0.0)
                || (spindle == 0 && !driven)
                || (sync.is_none() && !matches!(feed_mode, "per_minute" | "per_revolution")))
        {
            return Err(ScError::ValueError(
                "cutting feed/spindle state unresolved".to_string(),
            ));
        }
        let mut parameters: IndexMap<String, DeclaredValue> = IndexMap::new();
        parameters.insert(
            "spindle_direction".to_string(),
            declared(Some(Value::from(spindle)), None, None, None, None),
        );
        parameters.insert(
            "nc_line".to_string(),
            declared(Some(Value::from(block_line as i64)), None, None, None, None),
        );
        if sync.is_some() && syntec {
            parameters.insert(
                "spindle_stopped_before_start".to_string(),
                declared(
                    Some(Value::Bool(spindle_stopped_before_start)),
                    None,
                    None,
                    None,
                    None,
                ),
            );
        }
        if dialect.coordinate_system == "xyz" {
            let tool_ref = t.ok_or_else(|| {
                ScError::ValueError("NC tool/offset identity unknown".to_string())
            })?;
            let axis = initial.tool_axes.get(&tool_ref.tool_id).ok_or_else(|| {
                ScError::ValueError("installed milling tool axis unknown".to_string())
            })?;
            parameters.insert(
                "tool_axis".to_string(),
                declared(
                    Some(Value::Array(
                        axis.iter().copied().map(Value::from).collect(),
                    )),
                    None,
                    None,
                    None,
                    None,
                ),
            );
        }
        if syntec && speed_mode == "css" {
            parameters.insert(
                "spindle_mode".to_string(),
                declared(
                    Some(Value::String("css".to_string())),
                    None,
                    None,
                    None,
                    None,
                ),
            );
            parameters.insert(
                "vc_m_min".to_string(),
                declared(speed_value.map(Value::from), None, None, None, None),
            );
            parameters.insert(
                "max_rpm".to_string(),
                declared(rpm_clamp.map(Value::from), None, None, None, None),
            );
        }
        // step-classifier#365: the program moves the imaginary tip of a turning or boring insert; the events (and
        // the replay) move the nose centre, the programmed point less the tip offset.
        let tip = if syntec { tip_offset(t) } else { None };
        let centre = |pt: &MotionPoint| -> MotionPoint {
            // Machine home and the declared start point are positions of the turret, not of a tool point: they stay,
            // so the motion stays continuous at a tool change and at the start of the program.
            let is_fixed = [
                &initial.machine_home_position,
                &Some(initial.position.clone()),
            ]
            .iter()
            .any(|fixed| {
                fixed
                    .as_ref()
                    .is_some_and(|f| pt.frame_id == f.frame_id && pt.linear_mm == f.linear_mm)
            });
            if tip.is_none() || is_fixed {
                return pt.clone();
            }
            shifted(Some(pt), tip, -1.0).unwrap_or_else(|| pt.clone())
        };
        let arc_map: IndexMap<String, Option<f64>> = arc
            .unwrap_or_default()
            .into_iter()
            .map(|(k, v)| (k, Some(v)))
            .collect();
        let ref_point = match t {
            Some(tool_ref) => match &tool_ref.reference_point.value {
                Value::String(s) => s.clone(),
                Value::Null => "unresolved".to_string(),
                other => other.to_string(),
            },
            None => "unresolved".to_string(),
        };
        let feed_contract = FeedContract {
            mode: if sync.is_some() {
                "synchronized_lead".to_string()
            } else {
                feed_mode.to_string()
            },
            value: feed,
            unit: Some(
                if sync.is_some() || feed_mode == "per_revolution" {
                    "mm/rev"
                } else {
                    "mm/min"
                }
                .to_string(),
            ),
        };
        events.push(MotionEvent {
            event_id: format!("nc:{}", events.len()),
            kind: kind.to_string(),
            operation_id: None,
            tool_id: t.map(|tool_ref| tool_ref.tool_id.clone()),
            setup_id: Some(setup.to_string()),
            start: Some(centre(position)),
            end: Some(centre(&end)),
            feed: feed_contract,
            spindle_rpm: *rpm,
            synchronization: sync,
            reference_point: ref_point,
            compensation: DeclaredValue::default(),
            arc_center_offset_mm: arc_map,
            plane: plane.map(ToString::to_string),
            requirement_ids: Vec::new(),
            source_path: String::new(),
            native_kind: None,
            parameters,
        });
        *position = end;
        if syntec {
            *rpm = current_rpm(*rpm, speed_mode, speed_value, rpm_clamp, offset, position)?;
            if let Some(last) = events.last_mut() {
                last.parameters.insert(
                    "spindle_rpm_end".to_string(),
                    declared(rpm.map(Value::from), None, None, None, None),
                );
            }
        }
        Ok(())
    };

    for (i, block) in blocks.iter().enumerate() {
        if skip.contains(&i) {
            continue;
        }
        let w = &block.words;
        let empty_f: Vec<f64> = Vec::new();
        let gs = w.get("G").unwrap_or(&empty_f);
        let ms = w.get("M").unwrap_or(&empty_f);
        if ended {
            return Err(ScError::ValueError(
                "executable words after program end".to_string(),
            ));
        }
        if g74_retract.is_some() && (gs.len() != 1 || gs[0] != 74.0 || !w.contains_key("Z")) {
            return Err(ScError::ValueError(
                "second G74 block must immediately follow first block".to_string(),
            ));
        }
        if g76.is_some() && (gs.len() != 1 || gs[0] != 76.0 || !w.contains_key("X")) {
            return Err(ScError::ValueError(
                "second G76 block must immediately follow first block".to_string(),
            ));
        }
        if syntec {
            _validate_syntec_words(w)?;
        }
        if gs
            .iter()
            .any(|&g| !is_whole_number(g) || !dialect.supported_g.contains(&(g as i64)))
        {
            return Err(ScError::ValueError("unsupported G mode".to_string()));
        }
        if ms
            .iter()
            .any(|&m| !is_whole_number(m) || !dialect.supported_m.contains(&(m as i64)))
        {
            return Err(ScError::ValueError("unsupported M mode".to_string()));
        }
        let mut g_groups: Vec<&[f64]> = vec![
            &[0.0, 1.0, 2.0, 3.0, 4.0, 32.0, 70.0, 71.0],
            &[17.0, 18.0],
            &[54.0, 55.0, 56.0, 57.0, 58.0, 59.0],
            &[98.0, 99.0],
        ];
        if syntec {
            g_groups.push(&[96.0, 97.0]);
        }
        if g_groups
            .iter()
            .any(|group| gs.iter().filter(|g| group.contains(g)).count() > 1)
        {
            return Err(ScError::ValueError("conflicting modal group".to_string()));
        }
        let m_groups: &[&[f64]] = &[
            &[0.0, 1.0, 30.0],
            &[3.0, 4.0, 5.0],
            &[21.0, 22.0],
            &[133.0, 134.0, 135.0],
            &[154.0, 155.0],
            &[8.0, 9.0],
        ];
        if m_groups
            .iter()
            .any(|group| ms.iter().filter(|m| group.contains(m)).count() > 1)
        {
            return Err(ScError::ValueError("conflicting M state group".to_string()));
        }
        if ms.iter().any(|&m| m == 0.0 || m == 1.0 || m == 30.0)
            && ["X", "Y", "Z", "C"].iter().any(|k| w.contains_key(*k))
        {
            return Err(ScError::ValueError(
                "stop/end block cannot contain motion".to_string(),
            ));
        }
        for &g_f in gs {
            let g = g_f as i64;
            if g == 21 {
                units = true;
            } else if g == 17 || g == 18 {
                plane = Some(if g == 17 { "XY" } else { "ZR" }.to_string());
            } else if g == 40 {
                comp = true;
            } else if g == 97 || (syntec && g == 96) {
                speed = true;
                speed_mode = if g == 96 { "css" } else { "rpm" }.to_string();
            } else if g == 80 {
                motion = None;
                g71 = None;
            } else if g == 98 || g == 99 {
                feed_mode = if g == 98 {
                    "per_minute"
                } else {
                    "per_revolution"
                }
                .to_string();
            } else if (54..=59).contains(&g) {
                let new_off = g;
                if !initial.work_frames.contains_key(&new_off) {
                    return Err(ScError::ValueError("work registration missing".to_string()));
                }
                if new_off != offset {
                    if let Some(transition) = initial.setup_transitions.get(&(offset, new_off)) {
                        let pos_val = serde_json::to_value(&position)?;
                        if !stopped
                            || spindle != 0
                            || driven
                            || transition.get("position") != Some(&pos_val)
                        {
                            return Err(ScError::ValueError(
                                "unsafe or unverified setup transition".to_string(),
                            ));
                        }
                        setup = transition
                            .get("setup_id")
                            .and_then(Value::as_str)
                            .ok_or_else(|| ScError::KeyError("setup_id".to_string()))?
                            .to_string();
                        let mut p = IndexMap::new();
                        p.insert(
                            "work_offset".to_string(),
                            declared(Some(Value::from(new_off)), None, None, None, None),
                        );
                        push_state(
                            &mut events,
                            "setup_change",
                            Some(p),
                            block.line,
                            tool_code,
                            &setup,
                            &feed_mode,
                            feed,
                            rpm,
                        )?;
                    }
                    // Offset selection is a transform, never physical motion.
                    offset = new_off;
                }
            } else if matches!(g, 0 | 1 | 2 | 3 | 32) {
                motion = Some(g);
            }
        }
        if w.contains_key("F") {
            feed = one(w, "F", None);
        }
        if syntec && gs.contains(&50.0) {
            rpm_clamp = one(w, "S", None);
            if !rpm_clamp.is_some_and(|v| finite_f64(v) && v > 0.0) {
                return Err(ScError::ValueError("nonpositive spindle clamp".to_string()));
            }
            continue;
        }
        if syntec && gs.contains(&52.0) {
            // Local coordinate system shift (`G52 Z<shift>` / `G52 Z0`, e.g. multi-part bar-pull `z_shift: auto`).
            if w.keys().any(|k| !matches!(k.as_str(), "N" | "G" | "X" | "Z")) {
                return Err(ScError::ValueError(
                    "G52 local shift allows only X/Z coordinate words".to_string(),
                ));
            }
            continue;
        }
        if w.contains_key("S") {
            rpm = one(w, "S", None);
            speed_value = rpm;
        }
        if w.contains_key("S") && rpm.is_some_and(|v| v <= 0.0) {
            return Err(ScError::ValueError("nonpositive spindle RPM".to_string()));
        }
        if w.contains_key("F") && feed.is_some_and(|v| v <= 0.0) {
            return Err(ScError::ValueError("nonpositive feed".to_string()));
        }
        if syntec {
            rpm = current_rpm(rpm, &speed_mode, speed_value, rpm_clamp, offset, &position)?;
        }
        for &m_f in ms {
            let m = m_f as i64;
            if m == 3 || m == 4 {
                if !rpm.is_some_and(|r| finite_f64(r) && r > 0.0) {
                    return Err(ScError::ValueError("spindle RPM missing".to_string()));
                }
                let direction = if m == 3 { -1 } else { 1 };
                if syntec && spindle != 0 && spindle != direction {
                    return Err(ScError::ValueError(
                        "Syntec spindle reversal requires M05 before M03/M04".to_string(),
                    ));
                }
                spindle_stopped_before_start = spindle == 0;
                spindle = direction;
                let mut p = IndexMap::new();
                p.insert(
                    "direction".to_string(),
                    declared(Some(Value::from(spindle)), None, None, None, None),
                );
                push_state(
                    &mut events,
                    "spindle_start",
                    Some(p),
                    block.line,
                    tool_code,
                    &setup,
                    &feed_mode,
                    feed,
                    rpm,
                )?;
            } else if m == 5 {
                spindle = 0;
                push_state(
                    &mut events,
                    "spindle_stop",
                    None,
                    block.line,
                    tool_code,
                    &setup,
                    &feed_mode,
                    feed,
                    rpm,
                )?;
            } else if m == 8 || m == 9 {
                push_state(
                    &mut events,
                    if m == 8 { "coolant_on" } else { "coolant_off" },
                    None,
                    block.line,
                    tool_code,
                    &setup,
                    &feed_mode,
                    feed,
                    rpm,
                )?;
            } else if m == 0 || m == 1 {
                if spindle != 0 || driven {
                    return Err(ScError::ValueError(
                        "manual transition requires stopped spindles".to_string(),
                    ));
                }
                stopped = true;
                push_state(
                    &mut events,
                    "operator_stop",
                    None,
                    block.line,
                    tool_code,
                    &setup,
                    &feed_mode,
                    feed,
                    rpm,
                )?;
            } else if m == 21 || m == 22 {
                if spindle != 0 || driven {
                    return Err(ScError::ValueError(
                        "tailstock quill transition requires stopped spindles".to_string(),
                    ));
                }
                push_state(
                    &mut events,
                    if m == 21 {
                        "tailstock_engage"
                    } else {
                        "tailstock_retract"
                    },
                    None,
                    block.line,
                    tool_code,
                    &setup,
                    &feed_mode,
                    feed,
                    rpm,
                )?;
            } else if m == 30 {
                if spindle != 0 || driven {
                    return Err(ScError::ValueError(
                        "program ends with spindle running".to_string(),
                    ));
                }
                ended = true;
                push_state(
                    &mut events,
                    "program_end",
                    None,
                    block.line,
                    tool_code,
                    &setup,
                    &feed_mode,
                    feed,
                    rpm,
                )?;
            } else if m == 154 {
                locked = true;
                push_state(
                    &mut events,
                    "spindle_lock",
                    None,
                    block.line,
                    tool_code,
                    &setup,
                    &feed_mode,
                    feed,
                    rpm,
                )?;
            } else if m == 155 {
                if driven {
                    return Err(ScError::ValueError(
                        "unlock while driven tool running".to_string(),
                    ));
                }
                locked = false;
                push_state(
                    &mut events,
                    "spindle_unlock",
                    None,
                    block.line,
                    tool_code,
                    &setup,
                    &feed_mode,
                    feed,
                    rpm,
                )?;
            } else if m == 133 || m == 134 {
                if !locked || !rpm.is_some_and(|r| finite_f64(r) && r > 0.0) {
                    return Err(ScError::ValueError(
                        "driven spindle state invalid".to_string(),
                    ));
                }
                driven = true;
                let mut p = IndexMap::new();
                p.insert(
                    "direction".to_string(),
                    declared(
                        Some(Value::from(if m == 133 { 1_i64 } else { -1_i64 })),
                        None,
                        None,
                        None,
                        None,
                    ),
                );
                push_state(
                    &mut events,
                    "driven_tool_start",
                    Some(p),
                    block.line,
                    tool_code,
                    &setup,
                    &feed_mode,
                    feed,
                    rpm,
                )?;
            } else if m == 135 {
                driven = false;
                push_state(
                    &mut events,
                    "driven_tool_stop",
                    None,
                    block.line,
                    tool_code,
                    &setup,
                    &feed_mode,
                    feed,
                    rpm,
                )?;
            }
        }
        if w.contains_key("T") {
            let code = one(w, "T", None).unwrap();
            if !is_whole_number(code) || !initial.tools.contains_key(&(code as i64)) {
                return Err(ScError::ValueError(
                    "tool/offset not in installation contract".to_string(),
                ));
            }
            if spindle != 0 || driven {
                return Err(ScError::ValueError(
                    "tool change with running spindle".to_string(),
                ));
            }
            if syntec
                && (initial.machine_home_position.is_none()
                    || initial.machine_home_position.as_ref() != Some(&position))
            {
                return Err(ScError::ValueError(
                    "Syntec tool index requires machine home position".to_string(),
                ));
            }
            let tc = code as i64;
            tool_code = Some(tc);
            let mut p = IndexMap::new();
            p.insert(
                "tool_code".to_string(),
                declared(Some(Value::from(tc)), None, None, None, None),
            );
            push_state(
                &mut events,
                "tool_change",
                Some(p),
                block.line,
                tool_code,
                &setup,
                &feed_mode,
                feed,
                rpm,
            )?;
            if syntec {
                if let Some(last) = events.last_mut() {
                    last.parameters.insert(
                        "station".to_string(),
                        declared(Some(Value::from(tc / 100)), None, None, None, None),
                    );
                    last.parameters.insert(
                        "offset_number".to_string(),
                        declared(Some(Value::from(tc % 100)), None, None, None, None),
                    );
                }
            }
        }
        if syntec && gs.contains(&28.0) {
            let home = initial.machine_home_position.as_ref();
            let home_ok = home.is_some_and(|h| {
                h.frame_id == position.frame_id
                    && h.linear_mm.len() == 2
                    && h.linear_mm.contains_key("R")
                    && h.linear_mm.contains_key("Z")
                    && h.linear_mm.values().all(|v| v.is_some_and(finite_f64))
                    && h.rotary_deg.is_empty()
                    && h.spindle_phase_deg.is_none()
            });
            if !home_ok {
                return Err(ScError::ValueError(
                    "machine home/index registration missing or invalid".to_string(),
                ));
            }
            let home = home.unwrap();
            if !units || plane.as_deref() != Some("ZR") || !comp {
                return Err(ScError::ValueError(
                    "G28 coordinate modes unresolved".to_string(),
                ));
            }
            phase = None;
            let axis = if w.contains_key("U") { "R" } else { "Z" };
            let mut target = position.clone();
            target
                .linear_mm
                .insert(axis.to_string(), home.linear_mm[axis]);
            target.spindle_phase_deg = None;
            emit(
                &mut events,
                &mut position,
                &mut rpm,
                "rapid",
                target,
                None,
                None,
                block.line,
                tool_code,
                &setup,
                offset,
                spindle,
                driven,
                &feed_mode,
                feed,
                &speed_mode,
                speed_value,
                rpm_clamp,
                plane.as_deref(),
                spindle_stopped_before_start,
            )?;
            if let Some(last) = events.last_mut() {
                last.parameters.insert(
                    "machine_home_axis".to_string(),
                    declared(
                        Some(Value::String(axis.to_string())),
                        None,
                        None,
                        None,
                        None,
                    ),
                );
            }
            continue;
        }
        if gs.contains(&74.0) {
            if !syntec
                || !units
                || plane.as_deref() != Some("ZR")
                || !comp
                || !speed
                || feed_mode != "per_revolution"
                || spindle == 0
                || driven
                || locked
            {
                return Err(ScError::ValueError(
                    "G74 requires G21/G18/G40/G99 and a running main spindle".to_string(),
                ));
            }
            _validate_syntec_words(w)?;
            if !w.contains_key("Z") {
                if g74_retract.is_some() {
                    return Err(ScError::ValueError("duplicate first G74 block".to_string()));
                }
                g74_retract = Some(one(w, "R", Some(1.0)).unwrap());
                motion = None;
                continue;
            }
            let Some(retract_mm) = g74_retract.take() else {
                return Err(ScError::ValueError(
                    "G74 second block has no explicit first block".to_string(),
                ));
            };
            if block.tokens.get("Q").is_some_and(|t| t.contains('.')) {
                return Err(ScError::ValueError(
                    "G74 Q peck increment requires integer micrometre input".to_string(),
                ));
            }
            let entry = work_position(offset, &position)?;
            let target_x = one(w, "X", Some(entry["X"])).unwrap();
            let target_z = one(w, "Z", None).unwrap();
            let q_mm = one(w, "Q", None).unwrap() / 1000.0;
            let f_val = one(w, "F", None).unwrap();
            feed = Some(f_val);
            let dir = if target_z <= entry["Z"] { -1.0 } else { 1.0 };
            let total = (target_z - entry["Z"]).abs();
            let mut depth = 0.0_f64;
            let mut pecks = 0usize;
            while depth < total - 1e-9 {
                pecks += 1;
                if pecks > 10000 {
                    return Err(ScError::ValueError(
                        "G74 peck count exceeds offline limit".to_string(),
                    ));
                }
                depth = (depth + q_mm).min(total);
                let z_cut = entry["Z"] + dir * depth;
                let mut cut_coords = IndexMap::new();
                cut_coords.insert("X".to_string(), target_x);
                cut_coords.insert("Z".to_string(), z_cut);
                let cut_end = transform(offset, &cut_coords)?;
                emit(
                    &mut events,
                    &mut position,
                    &mut rpm,
                    "linear",
                    cut_end,
                    None,
                    None,
                    block.line,
                    tool_code,
                    &setup,
                    offset,
                    spindle,
                    driven,
                    &feed_mode,
                    feed,
                    &speed_mode,
                    speed_value,
                    rpm_clamp,
                    plane.as_deref(),
                    spindle_stopped_before_start,
                )?;
                if depth < total - 1e-9 && retract_mm > 0.0 {
                    let z_rel = if dir < 0.0 {
                        (z_cut + retract_mm).min(entry["Z"])
                    } else {
                        (z_cut - retract_mm).max(entry["Z"])
                    };
                    let mut rel_coords = IndexMap::new();
                    rel_coords.insert("X".to_string(), target_x);
                    rel_coords.insert("Z".to_string(), z_rel);
                    let rel_end = transform(offset, &rel_coords)?;
                    emit(
                        &mut events,
                        &mut position,
                        &mut rpm,
                        "rapid",
                        rel_end,
                        None,
                        None,
                        block.line,
                        tool_code,
                        &setup,
                        offset,
                        spindle,
                        driven,
                        &feed_mode,
                        feed,
                        &speed_mode,
                        speed_value,
                        rpm_clamp,
                        plane.as_deref(),
                        spindle_stopped_before_start,
                    )?;
                }
            }
            let return_end = transform(offset, &entry)?;
            emit(
                &mut events,
                &mut position,
                &mut rpm,
                "rapid",
                return_end,
                None,
                None,
                block.line,
                tool_code,
                &setup,
                offset,
                spindle,
                driven,
                &feed_mode,
                feed,
                &speed_mode,
                speed_value,
                rpm_clamp,
                plane.as_deref(),
                spindle_stopped_before_start,
            )?;
            motion = None;
            continue;
        }
        if gs.contains(&84.0) {
            if !syntec
                || !units
                || plane.as_deref() != Some("ZR")
                || !comp
                || !speed
                || speed_mode != "rpm"
                || feed_mode != "per_revolution"
                || spindle == 0
                || driven
                || locked
            {
                return Err(ScError::ValueError(
                    "G84 requires G21/G18/G40/G99, G97 and a running main spindle".to_string(),
                ));
            }
            _validate_syntec_words(w)?;
            let entry = work_position(offset, &position)?;
            let target_x = one(w, "X", Some(entry["X"])).unwrap();
            let target_z = one(w, "Z", None).unwrap();
            let f_val = one(w, "F", None).unwrap();
            feed = Some(f_val);
            let mut tap_coords = IndexMap::new();
            tap_coords.insert("X".to_string(), target_x);
            tap_coords.insert("Z".to_string(), target_z);
            let tap_end = transform(offset, &tap_coords)?;
            let tap_sync = Some(SpindleSynchronization {
                spindle_id: "main".to_string(),
                lead_mm: Some(f_val),
                signed_lead_mm: Some(f_val * (spindle as f64)),
                start_index: Some(0),
                pass_index: None,
            });
            emit(
                &mut events,
                &mut position,
                &mut rpm,
                "synchronized",
                tap_end,
                tap_sync.clone(),
                None,
                block.line,
                tool_code,
                &setup,
                offset,
                spindle,
                driven,
                &feed_mode,
                feed,
                &speed_mode,
                speed_value,
                rpm_clamp,
                plane.as_deref(),
                spindle_stopped_before_start,
            )?;
            let ret_z = one(w, "R", Some(entry["Z"])).unwrap();
            let mut ret_coords = IndexMap::new();
            ret_coords.insert("X".to_string(), target_x);
            ret_coords.insert("Z".to_string(), ret_z);
            let ret_end = transform(offset, &ret_coords)?;
            emit(
                &mut events,
                &mut position,
                &mut rpm,
                "synchronized",
                ret_end,
                tap_sync,
                None,
                block.line,
                tool_code,
                &setup,
                offset,
                spindle,
                driven,
                &feed_mode,
                feed,
                &speed_mode,
                speed_value,
                rpm_clamp,
                plane.as_deref(),
                spindle_stopped_before_start,
            )?;
            motion = None;
            continue;
        }
        if gs.contains(&76.0) {
            if !syntec
                || !units
                || plane.as_deref() != Some("ZR")
                || !comp
                || !speed
                || speed_mode != "rpm"
                || feed_mode != "per_revolution"
                || spindle == 0
                || driven
                || locked
            {
                return Err(ScError::ValueError(
                    "G76 requires G21/G18/G40/G99, G97 and a running main spindle".to_string(),
                ));
            }
            let frame = &initial.work_frames[&offset];
            if frame_z_sign(frame) != Some(1) {
                return Err(ScError::ValueError(
                    "G76 reversed frame lacks qualified spindle-phase registration".to_string(),
                ));
            }
            _validate_syntec_words(w)?;
            // Syntec decimal input changes P/Q units. This dialect accepts the
            // requested micrometre integer form only, never decimal millimetres.
            if ["P", "Q"]
                .iter()
                .any(|k| block.tokens.get(*k).is_some_and(|t| t.contains('.')))
            {
                return Err(ScError::ValueError(
                    "G76 radial P/Q require integer micrometre input".to_string(),
                ));
            }
            let mut values: IndexMap<String, f64> = IndexMap::new();
            for k in w.keys() {
                if k != "G" && k != "N" {
                    values.insert(k.clone(), one(w, k, None).unwrap());
                }
            }
            if !w.contains_key("X") {
                if g76.is_some() {
                    return Err(ScError::ValueError("duplicate first G76 block".to_string()));
                }
                if values["R"] != 0.0 && !block.tokens.get("R").is_some_and(|t| t.contains('.')) {
                    return Err(ScError::ValueError(
                        "G76 finish R requires decimal millimetre input".to_string(),
                    ));
                }
                g76 = Some(values);
                motion = None;
                continue;
            }
            let Some(ref first_g76) = g76 else {
                return Err(ScError::ValueError(
                    "G76 second block has no explicit first block".to_string(),
                ));
            };
            let entry = work_position(offset, &position)?;
            let passes = expand_g76(first_g76, &values, &entry)?;
            // The signed lead follows the Z travel, as G32: positive Z with M03 is a left-hand thread (#177).
            let way = if values["Z"] < entry["Z"] { -1.0 } else { 1.0 };
            let f_val = values["F"];
            feed = Some(f_val);
            let signed = f_val * (spindle as f64) * (dialect.g32_m4_phase_sign as f64) * way;

            let xz_map = |m: &JsonMap<String, Value>| -> ScResult<IndexMap<String, f64>> {
                let mut out = IndexMap::new();
                out.insert(
                    "X".to_string(),
                    m.get("X")
                        .and_then(Value::as_f64)
                        .ok_or_else(|| ScError::KeyError("X".to_string()))?,
                );
                out.insert(
                    "Z".to_string(),
                    m.get("Z")
                        .and_then(Value::as_f64)
                        .ok_or_else(|| ScError::KeyError("Z".to_string()))?,
                );
                Ok(out)
            };

            for p in &passes {
                let pass_index = p.get("pass_index").and_then(Value::as_i64);
                let p_start_obj = p["start"].as_object().unwrap();
                let p_cut_end_obj = p["cut_end"].as_object().unwrap();
                let p_end_obj = p["end"].as_object().unwrap();
                let p_start = xz_map(p_start_obj)?;
                let p_cut_end = xz_map(p_cut_end_obj)?;
                let p_end = xz_map(p_end_obj)?;

                let mut meta: IndexMap<String, DeclaredValue> = IndexMap::new();
                meta.insert(
                    "thread_geometry".to_string(),
                    declared(
                        Some(Value::String("revolved_profile_approximation".to_string())),
                        None,
                        None,
                        None,
                        None,
                    ),
                );
                meta.insert(
                    "g76_pass".to_string(),
                    declared(Some(Value::Object(p.clone())), None, None, None, None),
                );
                meta.insert(
                    "thread_form_checked".to_string(),
                    declared(Some(Value::Bool(false)), None, None, None, None),
                );

                let mut cycle_emit =
                    |kind: &str, coords: &IndexMap<String, f64>, segment: &str| -> ScResult<()> {
                        let mut end = transform(offset, coords)?;
                        let mut sync_obj: Option<SpindleSynchronization> = None;
                        if kind == "synchronized" {
                            let dz = end.linear_mm["Z"].unwrap() - position.linear_mm["Z"].unwrap();
                            let next_phase = phase.unwrap_or(0.0) + 360.0 * dz / signed;
                            phase = Some(next_phase);
                            end.spindle_phase_deg = phase;
                            sync_obj = Some(SpindleSynchronization {
                                spindle_id: "main".to_string(),
                                lead_mm: Some(f_val),
                                signed_lead_mm: Some(signed),
                                start_index: Some(0),
                                pass_index,
                            });
                        } else if segment == "infeed" {
                            phase = Some(0.0);
                            end.spindle_phase_deg = phase;
                        } else {
                            phase = None;
                        }
                        let end_z = end.linear_mm["Z"].unwrap();
                        let has_sync = sync_obj.is_some();
                        emit(
                            &mut events,
                            &mut position,
                            &mut rpm,
                            kind,
                            end,
                            sync_obj,
                            None,
                            block.line,
                            tool_code,
                            &setup,
                            offset,
                            spindle,
                            driven,
                            &feed_mode,
                            feed,
                            &speed_mode,
                            speed_value,
                            rpm_clamp,
                            plane.as_deref(),
                            spindle_stopped_before_start,
                        )?;
                        if let Some(last) = events.last_mut() {
                            for (mk, mv) in &meta {
                                last.parameters.insert(mk.clone(), mv.clone());
                            }
                            last.parameters.insert(
                                "segment".to_string(),
                                declared(
                                    Some(Value::String(segment.to_string())),
                                    None,
                                    None,
                                    None,
                                    None,
                                ),
                            );
                            if has_sync {
                                let start_z = last
                                    .start
                                    .as_ref()
                                    .and_then(|s| s.linear_mm.get("Z").and_then(|v| *v))
                                    .unwrap_or(0.0);
                                let dur = 60.0 * (end_z - start_z).abs() / (f_val * rpm.unwrap());
                                last.parameters.insert(
                                    "duration_s".to_string(),
                                    declared(Some(Value::from(dur)), Some("s"), None, None, None),
                                );
                            }
                        }
                        Ok(())
                    };

                let mut pos_coords = IndexMap::new();
                pos_coords.insert("X".to_string(), entry["X"]);
                pos_coords.insert("Z".to_string(), p_start["Z"]);
                cycle_emit("rapid", &pos_coords, "position")?;
                cycle_emit("rapid", &p_start, "infeed")?;
                cycle_emit("synchronized", &p_cut_end, "cut")?;
                if p_end != p_cut_end {
                    cycle_emit("synchronized", &p_end, "chamfer")?;
                }
                let mut ret_coords = IndexMap::new();
                ret_coords.insert("X".to_string(), entry["X"]);
                ret_coords.insert("Z".to_string(), p_end["Z"]);
                cycle_emit("rapid", &ret_coords, "retract")?;
                cycle_emit("rapid", &entry, "return")?;
            }
            g76 = None;
            motion = None;
            continue;
        }
        if w.keys()
            .any(|k| !k.chars().all(|c| "NGMXYZABCIJKFRPQUWST".contains(c)))
        {
            return Err(ScError::ValueError("unsupported words".to_string()));
        }
        if w.contains_key("A") || w.contains_key("B") {
            return Err(ScError::ValueError(
                "rotary interpolation not qualified".to_string(),
            ));
        }
        if w.contains_key("C") {
            if dialect.coordinate_system != "xyz"
                || locked
                || driven
                || spindle != 0
                || ["X", "Y", "Z"].iter().any(|k| w.contains_key(*k))
            {
                return Err(ScError::ValueError(
                    "unsafe/unsupported C indexing".to_string(),
                ));
            }
            let mut p = IndexMap::new();
            p.insert(
                "angle_deg".to_string(),
                declared(
                    one(w, "C", None).map(Value::from),
                    Some("deg"),
                    None,
                    None,
                    None,
                ),
            );
            push_state(
                &mut events,
                "index",
                Some(p),
                block.line,
                tool_code,
                &setup,
                &feed_mode,
                feed,
                rpm,
            )?;
            continue;
        }
        if gs.contains(&71.0) || gs.contains(&70.0) {
            if dialect.coordinate_system != "rz"
                || !units
                || plane.as_deref() != Some("ZR")
                || !comp
                || feed_mode != "per_revolution"
            {
                return Err(ScError::ValueError(
                    "G71/G70 teaching modes unresolved".to_string(),
                ));
            }
            let is_71 = gs.contains(&71.0);
            if is_71 && !w.contains_key("P") {
                let extra = w
                    .keys()
                    .any(|k| !matches!(k.as_str(), "G" | "N" | "U" | "R"));
                if extra || !w.contains_key("U") || !w.contains_key("R") {
                    return Err(ScError::ValueError("invalid first G71 block".to_string()));
                }
                g71 = Some((one(w, "U", None).unwrap(), one(w, "R", None).unwrap()));
                continue;
            }
            let p_val = one(w, "P", None);
            let q_val = one(w, "Q", None);
            let allowed_chars = if is_71 { "GNPQUWF" } else { "GNPQF" };
            if w.keys()
                .any(|k| !k.chars().all(|c| allowed_chars.contains(c)))
            {
                return Err(ScError::ValueError("unused cycle words".to_string()));
            }
            let p_key = p_val.filter(|&v| is_whole_number(v)).map(|v| v as i64);
            let q_key = q_val.filter(|&v| is_whole_number(v)).map(|v| v as i64);
            let (Some(pk), Some(qk)) = (p_key, q_key) else {
                return Err(ScError::ValueError("cycle block range invalid".to_string()));
            };
            let (Some(&p_idx), Some(&q_idx)) = (labels.get(&pk), labels.get(&qk)) else {
                return Err(ScError::ValueError("cycle block range invalid".to_string()));
            };
            if p_idx >= q_idx {
                return Err(ScError::ValueError("cycle block range invalid".to_string()));
            }
            let mut profile: Vec<JsonMap<String, Value>> = Vec::new();
            let mut local = work_position(offset, &position)?;
            let mut local_mode: Option<i64> = None;
            for j in p_idx..=q_idx {
                let cw = &blocks[j].words;
                let cg = cw.get("G").unwrap_or(&empty_f);
                if cw.keys().any(|k| !k.chars().all(|c| "NGXZ".contains(c)))
                    || cg.iter().any(|&g| g != 0.0 && g != 1.0)
                {
                    return Err(ScError::ValueError(
                        "cycle profile contains unsupported words".to_string(),
                    ));
                }
                if !cg.is_empty() {
                    local_mode = Some(cg[0] as i64);
                }
                if !matches!(local_mode, Some(0) | Some(1)) {
                    return Err(ScError::ValueError(
                        "cycle contour mode missing".to_string(),
                    ));
                }
                for k in ["X", "Z"] {
                    if cw.contains_key(k) {
                        local.insert(k.to_string(), one(cw, k, None).unwrap());
                    }
                }
                let mut pt = JsonMap::new();
                pt.insert("x_mm".to_string(), Value::from(local["X"]));
                pt.insert("z_mm".to_string(), Value::from(local["Z"]));
                profile.push(pt);
            }
            if is_71 {
                let (Some((doc_mm, retract_mm)), Some(stock_r)) = (g71, initial.stock_radius_mm)
                else {
                    return Err(ScError::ValueError(
                        "cycle setup or stock radius unknown".to_string(),
                    ));
                };
                if p_idx <= i {
                    return Err(ScError::ValueError(
                        "G71 definition must follow invocation".to_string(),
                    ));
                }
                for j in p_idx..=q_idx {
                    skip.insert(j);
                }
                if profile.len() < 3
                    || profile[profile.len() - 1]["z_mm"] != profile[profile.len() - 2]["z_mm"]
                {
                    return Err(ScError::ValueError("G71 escape block missing".to_string()));
                }
                let start_work = work_position(offset, &position)?;
                let start = (start_work["Z"], start_work["X"] / 2.0);
                let expanded = expand_g71(
                    &profile[..profile.len() - 1],
                    start,
                    stock_r,
                    doc_mm,
                    retract_mm,
                    one(w, "U", Some(0.0)).unwrap(),
                    one(w, "W", Some(0.0)).unwrap(),
                )?;
                for (kind, (z, r)) in expanded {
                    let mut coords = IndexMap::new();
                    coords.insert("X".to_string(), 2.0 * r);
                    coords.insert("Z".to_string(), z);
                    let target = transform(offset, &coords)?;
                    emit(
                        &mut events,
                        &mut position,
                        &mut rpm,
                        &kind,
                        target,
                        None,
                        None,
                        block.line,
                        tool_code,
                        &setup,
                        offset,
                        spindle,
                        driven,
                        &feed_mode,
                        feed,
                        &speed_mode,
                        speed_value,
                        rpm_clamp,
                        plane.as_deref(),
                        spindle_stopped_before_start,
                    )?;
                }
                last_cycle = Some((pk, qk));
            } else {
                if last_cycle != Some((pk, qk)) {
                    return Err(ScError::ValueError(
                        "G70 range has not been declared by G71".to_string(),
                    ));
                }
                let entry = position.clone();
                for (j, point) in profile.iter().enumerate() {
                    let mut coords = IndexMap::new();
                    coords.insert("X".to_string(), point["x_mm"].as_f64().unwrap());
                    coords.insert("Z".to_string(), point["z_mm"].as_f64().unwrap());
                    let target = transform(offset, &coords)?;
                    emit(
                        &mut events,
                        &mut position,
                        &mut rpm,
                        if j == 0 { "rapid" } else { "linear" },
                        target,
                        None,
                        None,
                        block.line,
                        tool_code,
                        &setup,
                        offset,
                        spindle,
                        driven,
                        &feed_mode,
                        feed,
                        &speed_mode,
                        speed_value,
                        rpm_clamp,
                        plane.as_deref(),
                        spindle_stopped_before_start,
                    )?;
                }
                emit(
                    &mut events,
                    &mut position,
                    &mut rpm,
                    "rapid",
                    entry,
                    None,
                    None,
                    block.line,
                    tool_code,
                    &setup,
                    offset,
                    spindle,
                    driven,
                    &feed_mode,
                    feed,
                    &speed_mode,
                    speed_value,
                    rpm_clamp,
                    plane.as_deref(),
                    spindle_stopped_before_start,
                )?;
            }
            continue;
        }
        if gs.contains(&4.0) {
            let p_val = one(w, "P", None);
            if !p_val.is_some_and(|v| finite_f64(v) && v >= 0.0)
                || ["X", "Y", "Z"].iter().any(|k| w.contains_key(*k))
            {
                return Err(ScError::ValueError("invalid dwell".to_string()));
            }
            if syntec && block.tokens.get("P").is_some_and(|t| t.contains('.')) {
                return Err(ScError::ValueError(
                    "Syntec G04 P does not permit a decimal point".to_string(),
                ));
            }
            if syntec
                && tool_code.is_some()
                && get_tool(tool_code)?.role.as_deref() == Some("form_knurl")
                && spindle == 0
            {
                return Err(ScError::ValueError(
                    "form knurl dwell requires a running spindle".to_string(),
                ));
            }
            let secs = p_val.unwrap() / (if syntec { 1000.0 } else { 1.0 });
            let mut p = IndexMap::new();
            p.insert(
                "seconds".to_string(),
                declared(Some(Value::from(secs)), Some("s"), None, None, None),
            );
            push_state(
                &mut events,
                "dwell",
                Some(p),
                block.line,
                tool_code,
                &setup,
                &feed_mode,
                feed,
                rpm,
            )?;
            continue;
        }
        let coordinates: &[&str] = if dialect.coordinate_system == "rz" {
            &["X", "Z"]
        } else {
            &["X", "Y", "Z"]
        };
        if dialect.coordinate_system == "rz" && w.contains_key("Y") {
            return Err(ScError::ValueError("Y axis in turning dialect".to_string()));
        }
        if coordinates.iter().any(|k| w.contains_key(*k)) {
            let expected_plane = if dialect.coordinate_system == "rz" {
                "ZR"
            } else {
                "XY"
            };
            if !units || !comp || !speed || plane.as_deref() != Some(expected_plane) {
                return Err(ScError::ValueError(
                    "NC coordinate modes unresolved".to_string(),
                ));
            }
            let Some(mot) = motion.filter(|m| matches!(m, 0 | 1 | 2 | 3 | 32)) else {
                return Err(ScError::ValueError("motion mode unresolved".to_string()));
            };
            let mut allowed_motion: BTreeSet<&str> = ["N", "G", "M", "S", "T", "F"]
                .into_iter()
                .chain(coordinates.iter().copied())
                .collect();
            if syntec && matches!(mot, 2 | 3) {
                allowed_motion.insert("R");
            } else if matches!(mot, 2 | 3) {
                allowed_motion.insert("I");
                allowed_motion.insert("K");
            } else if mot == 32 {
                allowed_motion.insert("Q");
            }
            let mut extra: Vec<&str> = w
                .keys()
                .map(String::as_str)
                .filter(|k| !allowed_motion.contains(k))
                .collect();
            extra.sort();
            if !extra.is_empty() {
                return Err(ScError::ValueError(format!(
                    "unused executable motion words: {}",
                    extra.join(",")
                )));
            }
            let mut values = work_position(offset, &position)?;
            for &k in coordinates {
                if w.contains_key(k) {
                    values.insert(k.to_string(), one(w, k, None).unwrap());
                }
            }
            let mut end = transform(offset, &values)?;
            let mut sync_obj: Option<SpindleSynchronization> = None;
            let mut arc: Option<IndexMap<String, f64>> = None;
            if mot == 32 {
                if dialect.coordinate_system != "rz"
                    || spindle == 0
                    || !feed.is_some_and(|f| finite_f64(f) && f > 0.0)
                {
                    return Err(ScError::ValueError(
                        "G32 synchronization unresolved".to_string(),
                    ));
                }
                if syntec && (speed_mode != "rpm" || feed_mode != "per_revolution") {
                    return Err(ScError::ValueError(
                        "Syntec G32 requires G97 and G99".to_string(),
                    ));
                }
                if frame_z_sign(&initial.work_frames[&offset]) != Some(1) {
                    return Err(ScError::ValueError(
                        "reversed work frame lacks a qualified spindle-phase registration"
                            .to_string(),
                    ));
                }
                if w.contains_key("Q") {
                    phase = one(w, "Q", None);
                }
                if phase.is_none() && syntec {
                    phase = Some(0.0); // main-spindle index datum at first synchronized entry
                }
                let cur_phase = phase
                    .ok_or_else(|| ScError::ValueError("G32 initial phase missing".to_string()))?;
                let dz = end.linear_mm["Z"].unwrap() - position.linear_mm["Z"].unwrap();
                if dz.abs() < 1e-12 {
                    return Err(ScError::ValueError("G32 zero axial lead".to_string()));
                }
                let f_val = feed.unwrap();
                let signed =
                    f_val.copysign(dz) * (spindle as f64) * (dialect.g32_m4_phase_sign as f64);
                position.spindle_phase_deg = Some(cur_phase);
                let next_phase = cur_phase + 360.0 * dz / signed;
                phase = Some(next_phase);
                end.spindle_phase_deg = phase;
                sync_obj = Some(SpindleSynchronization {
                    spindle_id: "main".to_string(),
                    lead_mm: Some(f_val),
                    signed_lead_mm: Some(signed),
                    start_index: None,
                    pass_index: None,
                });
            } else if mot == 0 {
                phase = None;
            }
            if matches!(mot, 2 | 3) {
                let z_sign = frame_z_sign(&initial.work_frames[&offset]).unwrap_or(1) as f64;
                let a = if syntec {
                    if !w.contains_key("R") {
                        return Err(ScError::ValueError("arc radius unresolved".to_string()));
                    }
                    let mut a = _radius_arc(
                        &work_position(offset, &position)?,
                        &values,
                        one(w, "R", None).unwrap(),
                        mot == 2,
                    )?;
                    let az = a["Z"] * z_sign;
                    a.insert("Z".to_string(), az);
                    a
                } else {
                    if dialect.coordinate_system != "rz"
                        || !w.contains_key("I")
                        || !w.contains_key("K")
                    {
                        return Err(ScError::ValueError("arc centre unresolved".to_string()));
                    }
                    let mut a = IndexMap::new();
                    a.insert("R".to_string(), one(w, "I", None).unwrap());
                    a.insert("Z".to_string(), one(w, "K", None).unwrap() * z_sign);
                    a
                };
                let rs = sc_py::py_hypot(a["R"], a["Z"]);
                let re = sc_py::py_hypot(
                    end.linear_mm["R"].unwrap() - position.linear_mm["R"].unwrap() - a["R"],
                    end.linear_mm["Z"].unwrap() - position.linear_mm["Z"].unwrap() - a["Z"],
                );
                if (rs - re).abs() > 1e-5 || rs <= 0.0 {
                    return Err(ScError::ValueError("arc radius mismatch".to_string()));
                }
                arc = Some(a);
            }
            let mut code = mot;
            if matches!(mot, 2 | 3) && frame_z_sign(&initial.work_frames[&offset]) == Some(-1) {
                code = 5 - mot;
            }
            let kind = match code {
                0 => "rapid",
                1 => "linear",
                2 => "arc_cw",
                3 => "arc_ccw",
                32 => "synchronized",
                _ => unreachable!(),
            };
            emit(
                &mut events,
                &mut position,
                &mut rpm,
                kind,
                end,
                sync_obj,
                arc,
                block.line,
                tool_code,
                &setup,
                offset,
                spindle,
                driven,
                &feed_mode,
                feed,
                &speed_mode,
                speed_value,
                rpm_clamp,
                plane.as_deref(),
                spindle_stopped_before_start,
            )?;
        } else if ["I", "J", "K", "R", "U", "W", "Q", "P"]
            .iter()
            .any(|k| w.contains_key(*k))
        {
            return Err(ScError::ValueError("unused executable NC word".to_string()));
        }
    }

    if g74_retract.is_some() {
        return Err(ScError::ValueError("incomplete G74 cycle".to_string()));
    }
    if g76.is_some() {
        return Err(ScError::ValueError("incomplete G76 cycle".to_string()));
    }
    if !ended {
        return Err(ScError::ValueError(
            "program termination missing".to_string(),
        ));
    }

    let mut src_obj = JsonMap::new();
    src_obj.insert("nc".to_string(), Value::String(program.source.clone()));
    src_obj.insert("initial_contract".to_string(), initial.to_contract_value()?);
    let source = SourceRecord::capture(&Value::Object(src_obj), "nc_interpreter");
    let mut stream = MotionStream {
        stream_id: "nc:execution".to_string(),
        events,
        source,
        native_convention: dialect.name.clone(),
        initial_position: Some(initial.position.clone()),
        offset_applications: 0,
        limitations: Vec::new(),
        content_sha256: String::new(),
    };
    stream.seal()?;
    Ok(stream)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn syntec_22ta_parses_g55_g74_g84_m21_m22_and_preserves_safety_rejects() {
        let valid_program = "\
%
O5001 (SYNTEC 22TA FULL CYCLE SMOKE)
G21 G18 G40 G80 G99
G54
G50 S3000
T0101
G96 S200 M03
M08
G00 X32. Z2.
G01 X-0.8 Z0. F0.2
G00 X60. Z50.
M09
M05
M21 (TAILSTOCK ENGAGE)
T0101
G50 S3000
G96 S200 M03
M08
G00 X24. Z2.
G01 X24. Z-40. F0.22
G00 X60. Z50.
M09
M05
M22 (TAILSTOCK RETRACT)
T0303
G97 S900 M03
M08
G00 X0. Z2.
G74 R1.
G74 Z-30. Q5000 F0.14
G00 X60. Z50.
M09
M05
M00 (OP2 FLIP)
G55
T0404
G97 S400 M03
M08
G00 X0. Z2.
G84 Z-15. F1.25
G80
G00 X60. Z50.
M09
M05
M30
%";
        let parsed = parse_program(valid_program, Some("syntec_22ta_lathe"))
            .expect("valid Syntec 22TA program with G55/G74/G84/M21/M22 should parse");
        assert!(parsed.blocks.len() > 20);

        // Safety regressions that MUST still be rejected:
        for (label, bad_nc) in [
            ("conflicting G54 G55", "%\nO5002\nG21 G18 G54 G55\nM30\n%"),
            ("conflicting M21 M22", "%\nO5002\nG21 G18 G54\nM21 M22\nM30\n%"),
            ("M21 with turret motion", "%\nO5002\nG21 G18 G54\nM21 X20. Z2.\nM30\n%"),
            ("G74 missing Q", "%\nO5002\nG21 G18 G54\nG74 Z-20. F0.15\nM30\n%"),
            ("G74 negative R", "%\nO5002\nG21 G18 G54\nG74 R-1.\nM30\n%"),
            ("G74 non-integer Q", "%\nO5002\nG21 G18 G54\nG74 Z-20. Q4.5 F0.15\nM30\n%"),
            ("G84 missing F", "%\nO5002\nG21 G18 G54\nG84 Z-15.\nM30\n%"),
            ("G84 zero F", "%\nO5002\nG21 G18 G54\nG84 Z-15. F0.\nM30\n%"),
            ("unsupported G71", "%\nO5002\nG21 G18 G54\nG71 U1. R1.\nM30\n%"),
            ("unsupported M133", "%\nO5002\nG21 G18 G54\nM133\nM30\n%"),
        ] {
            let err = parse_program(bad_nc, Some("syntec_22ta_lathe"));
            assert!(err.is_err(), "expected Syntec reject for {label}, got Ok");
        }
    }
}
