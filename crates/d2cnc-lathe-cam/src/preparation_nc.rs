//! Explicit preparation teaching post and strict independent NC reconstruction.
//!
//! No G71, thread cycles, machine offsets, or shop controller approval. G54/G55
//! select the two declared teaching frames; X is nose-centre diameter (G40).

use std::sync::OnceLock;

use regex::Regex;
use sc_py::{py_round, IndexMap, IndexSet, JsonMap, ScError, ScResult, Value};

use crate::tooling::parse_production_tcode;

pub const HEADER: &[&str] = &[
    "(Preparation only - threads unfinished)",
    "(TEACHING ONLY - NOT MACHINE READY)",
    "(G98 MM/MIN; ABSOLUTE X/Z; X NOSE-CENTRE DIAMETER OR DRILL TIP; G54/G55 SETUP FRAMES)",
    "G21 G18 G98 G40 G80 G97",
];

fn comment_re() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"\([^()]*\)").expect("valid comment regex"))
}

fn token_re() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"[A-Z][+-]?(?:\d+(?:\.\d*)?|\.\d+)").expect("valid token regex"))
}

fn ws_re() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"\s+").expect("valid ws regex"))
}

fn value_to_f64(v: &Value) -> ScResult<f64> {
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
        .ok_or_else(|| ScError::TypeError(format!("expected number, got {v}")))
}

fn value_to_i64(v: &Value) -> ScResult<i64> {
    v.as_i64()
        .or_else(|| v.as_u64().and_then(|u| i64::try_from(u).ok()))
        .ok_or_else(|| ScError::TypeError(format!("expected integer, got {v}")))
}

fn extract_pair(v: &Value) -> ScResult<[f64; 2]> {
    let arr = v
        .as_array()
        .ok_or_else(|| ScError::TypeError("expected 2-element sequence".to_string()))?;
    if arr.len() < 2 {
        return Err(ScError::ValueError(
            "expected 2-element sequence".to_string(),
        ));
    }
    Ok([value_to_f64(&arr[0])?, value_to_f64(&arr[1])?])
}

// py: lathe_cam/preparation_nc.py::post @ 4116e521866e
pub fn post(ir: &JsonMap<String, Value>, contract: &JsonMap<String, Value>) -> ScResult<String> {
    let mut lines: Vec<String> = HEADER.iter().map(|&s| s.to_string()).collect();
    let basis = contract
        .get("basis")
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("basis".to_string()))?;
    let source_sha = contract
        .get("source_sha256")
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("source_sha256".to_string()))?;
    let target_sha = contract
        .get("target_sha256")
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("target_sha256".to_string()))?;
    lines.push(format!(
        "(SETUP BASIS: {}; NO PHYSICAL MACHINE APPROVAL)",
        basis.to_uppercase()
    ));
    lines.push(format!("(SOURCE SHA256 {source_sha})"));
    lines.push(format!("(TARGET SHA256 {target_sha})"));

    let setups = contract
        .get("setups")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("setups".to_string()))?;
    let moves = ir
        .get("moves")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("moves".to_string()))?;

    let mut current: Option<i64> = None;
    let mut tool: Option<Value> = None;
    for m_val in moves {
        let m = m_val
            .as_object()
            .ok_or_else(|| ScError::TypeError("move must be dict".to_string()))?;
        let m_setup = value_to_i64(
            m.get("setup")
                .ok_or_else(|| ScError::KeyError("setup".to_string()))?,
        )?;
        if current != Some(m_setup) {
            if current.is_some() {
                lines.push("M5".to_string());
                lines.push("M0".to_string());
            }
            current = Some(m_setup);
            tool = None;
            lines.push(format!("G{}", 54 + m_setup));
        }
        let m_tool = m
            .get("tool")
            .ok_or_else(|| ScError::KeyError("tool".to_string()))?;
        if tool.as_ref() != Some(m_tool) {
            lines.push("M5".to_string());
            tool = Some(m_tool.clone());
            let parsed = parse_production_tcode(Some(m_tool), 8);
            if !parsed.get("ok").and_then(Value::as_bool).unwrap_or(false) {
                let issue = parsed
                    .get("issue")
                    .and_then(Value::as_str)
                    .unwrap_or("invalid T-code");
                return Err(ScError::ValueError(issue.to_string()));
            }
            let station = value_to_i64(
                parsed
                    .get("station")
                    .ok_or_else(|| ScError::KeyError("station".to_string()))?,
            )?;
            lines.push(format!("T{station:02}{station:02}"));
            let rpm = value_to_f64(
                m.get("rpm")
                    .ok_or_else(|| ScError::KeyError("rpm".to_string()))?,
            )?;
            lines.push(format!("S{rpm:.6} M3"));
        }
        let cur_idx = usize::try_from(current.unwrap_or(0))
            .map_err(|_| ScError::IndexError("setup index out of range".to_string()))?;
        let s = setups
            .get(cur_idx)
            .and_then(Value::as_object)
            .ok_or_else(|| ScError::IndexError("setup index out of range".to_string()))?;
        let sign = value_to_f64(
            s.get("sign")
                .ok_or_else(|| ScError::KeyError("sign".to_string()))?,
        )?;
        let origin_z = value_to_f64(
            s.get("origin_z_mm")
                .ok_or_else(|| ScError::KeyError("origin_z_mm".to_string()))?,
        )?;
        let end = extract_pair(
            m.get("end")
                .ok_or_else(|| ScError::KeyError("end".to_string()))?,
        )?;
        let z = sign * (end[0] - origin_z);
        let mode = m
            .get("mode")
            .and_then(Value::as_str)
            .ok_or_else(|| ScError::KeyError("mode".to_string()))?;
        let g_code = if mode == "rapid" { 0 } else { 1 };
        let feed_suffix = if mode == "feed" {
            let feed = value_to_f64(
                m.get("feed_mm_min")
                    .ok_or_else(|| ScError::KeyError("feed_mm_min".to_string()))?,
            )?;
            format!(" F{feed:.6}")
        } else {
            String::new()
        };
        lines.push(format!(
            "G{g_code} X{:.8} Z{z:.8}{feed_suffix}",
            2.0 * end[1]
        ));
    }
    lines.push("M5".to_string());
    lines.push("M30".to_string());
    Ok(format!("{}\n", lines.join("\n")))
}

// py: lathe_cam/preparation_nc.py::reconstruct @ cf32410d2823
pub fn reconstruct(
    text: &str,
    contract: &JsonMap<String, Value>,
    tools: &JsonMap<String, Value>,
) -> ScResult<JsonMap<String, Value>> {
    let setups = contract
        .get("setups")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("setups".to_string()))?;
    let max_rpm = value_to_f64(
        contract
            .get("max_rpm")
            .ok_or_else(|| ScError::KeyError("max_rpm".to_string()))?,
    )?;

    let mut moves: Vec<Value> = Vec::new();
    let mut setup: Option<usize> = None;
    let mut tool: Option<String> = None;
    let mut pos: Option<[f64; 2]> = None;
    let mut rpm: f64 = 0.0;
    let mut spindle = false;
    let mut stopped = true;
    let mut ended = false;
    let mut modes: IndexSet<i64> = IndexSet::new();

    for raw in text.lines() {
        let stripped = comment_re().replace_all(raw, "");
        let line = stripped.trim().to_uppercase();
        if line.is_empty() {
            continue;
        }
        if ended {
            return Err(ScError::ValueError("Executable text after M30".to_string()));
        }
        let tokens: Vec<&str> = token_re().find_iter(&line).map(|m| m.as_str()).collect();
        let joined = tokens.concat();
        let compact = ws_re().replace_all(&line, "");
        if joined != compact.as_ref() {
            return Err(ScError::ValueError("Unrecognized NC text".to_string()));
        }
        let mut words: IndexMap<char, Vec<f64>> = IndexMap::new();
        for token in tokens {
            let letter = token.chars().next().unwrap();
            let val: f64 = token[1..]
                .parse()
                .map_err(|_| ScError::ValueError("Unrecognized NC text".to_string()))?;
            words.entry(letter).or_default().push(val);
        }
        if words.values().flatten().any(|v| !v.is_finite()) {
            return Err(ScError::ValueError("Nonfinite NC".to_string()));
        }
        let empty_g: Vec<f64> = Vec::new();
        let gs = words.get(&'G').unwrap_or(&empty_g);
        let keys_are = |expected: &[char]| -> bool {
            words.len() == expected.len() && expected.iter().all(|k| words.contains_key(k))
        };

        if gs.as_slice() == [21.0, 18.0, 98.0, 40.0, 80.0, 97.0]
            && keys_are(&['G'])
            && setup.is_none()
        {
            modes = [21, 18, 98, 40, 80, 97].into_iter().collect();
        } else if gs.len() == 1 && (gs[0] == 54.0 || gs[0] == 55.0) && keys_are(&['G']) {
            let sid = (gs[0] as usize) - 54;
            let expected_sid = match setup {
                None => 0,
                Some(s) => s + 1,
            };
            if modes.is_empty() || !stopped || spindle || sid != expected_sid {
                return Err(ScError::ValueError(
                    "Invalid setup/mode transition".to_string(),
                ));
            }
            if let Some(prev_s) = setup {
                let prev_park = extract_pair(
                    setups
                        .get(prev_s)
                        .and_then(Value::as_object)
                        .and_then(|m| m.get("park"))
                        .ok_or_else(|| ScError::KeyError("park".to_string()))?,
                )?;
                if pos != Some(prev_park) {
                    return Err(ScError::ValueError("NC regrip away from park".to_string()));
                }
            }
            let cur_park = extract_pair(
                setups
                    .get(sid)
                    .and_then(Value::as_object)
                    .and_then(|m| m.get("park"))
                    .ok_or_else(|| ScError::KeyError("park".to_string()))?,
            )?;
            setup = Some(sid);
            tool = None;
            pos = Some(cur_park);
            stopped = false;
        } else if keys_are(&['M']) && words[&'M'].len() == 1 {
            let m = words[&'M'][0];
            if m == 5.0 {
                spindle = false;
            } else if (m == 0.0 || m == 30.0) && !spindle && setup.is_some() {
                let sid = setup.unwrap();
                let park = extract_pair(
                    setups
                        .get(sid)
                        .and_then(Value::as_object)
                        .and_then(|s| s.get("park"))
                        .ok_or_else(|| ScError::KeyError("park".to_string()))?,
                )?;
                if pos == Some(park) {
                    stopped = true;
                    ended = m == 30.0;
                } else {
                    return Err(ScError::ValueError(
                        "Unsupported or unsafe M code".to_string(),
                    ));
                }
            } else {
                return Err(ScError::ValueError(
                    "Unsupported or unsafe M code".to_string(),
                ));
            }
        } else if keys_are(&['T']) && words[&'T'].len() == 1 && setup.is_some() {
            let t = words[&'T'][0];
            let sid = setup.unwrap();
            let park = extract_pair(
                setups
                    .get(sid)
                    .and_then(Value::as_object)
                    .and_then(|s| s.get("park"))
                    .ok_or_else(|| ScError::KeyError("park".to_string()))?,
            )?;
            if t.fract() != 0.0 || spindle || pos != Some(park) {
                return Err(ScError::ValueError("Unsafe NC tool change".to_string()));
            }
            let t_code = format!("{:04}", t as i64);
            if !tools.contains_key(&t_code) {
                return Err(ScError::ValueError("Unknown NC tool".to_string()));
            }
            tool = Some(t_code);
        } else if keys_are(&['S', 'M'])
            && words[&'S'].len() == 1
            && words[&'M'].as_slice() == [3.0]
            && tool.is_some()
        {
            rpm = words[&'S'][0];
            spindle = true;
            if rpm <= 0.0 || rpm > max_rpm {
                return Err(ScError::ValueError("Invalid spindle speed".to_string()));
            }
        } else if gs.len() == 1 && (gs[0] == 0.0 || gs[0] == 1.0) {
            let feed = gs[0] == 1.0;
            let words_ok = if feed {
                keys_are(&['G', 'X', 'Z', 'F'])
            } else {
                keys_are(&['G', 'X', 'Z'])
            };
            if !words_ok || words.values().any(|v| v.len() != 1) {
                return Err(ScError::ValueError("Unsupported motion words".to_string()));
            }
            let (Some(sid), Some(cur_tool)) = (setup, tool.as_ref()) else {
                return Err(ScError::ValueError(
                    "Missing setup/tool/spindle".to_string(),
                ));
            };
            if !spindle {
                return Err(ScError::ValueError(
                    "Missing setup/tool/spindle".to_string(),
                ));
            }
            let s = setups
                .get(sid)
                .and_then(Value::as_object)
                .ok_or_else(|| ScError::IndexError("setup index out of range".to_string()))?;
            let origin_z = value_to_f64(
                s.get("origin_z_mm")
                    .ok_or_else(|| ScError::KeyError("origin_z_mm".to_string()))?,
            )?;
            let sign = value_to_f64(
                s.get("sign")
                    .ok_or_else(|| ScError::KeyError("sign".to_string()))?,
            )?;
            let end = [
                py_round(origin_z + sign * words[&'Z'][0], 8),
                py_round(words[&'X'][0] / 2.0, 8),
            ];
            let start = pos.unwrap_or([0.0, 0.0]);
            let mut mv = JsonMap::new();
            mv.insert("setup".to_string(), Value::from(sid as i64));
            mv.insert("tool".to_string(), Value::from(cur_tool.clone()));
            mv.insert(
                "start".to_string(),
                Value::Array(vec![Value::from(start[0]), Value::from(start[1])]),
            );
            mv.insert(
                "end".to_string(),
                Value::Array(vec![Value::from(end[0]), Value::from(end[1])]),
            );
            mv.insert(
                "mode".to_string(),
                Value::from(if feed { "feed" } else { "rapid" }),
            );
            mv.insert("rpm".to_string(), Value::from(rpm));
            mv.insert(
                "feed_mm_min".to_string(),
                Value::from(if feed { words[&'F'][0] } else { 0.0 }),
            );
            moves.push(Value::Object(mv));
            pos = Some(end);
        } else {
            return Err(ScError::ValueError(
                "Unsupported preparation NC block".to_string(),
            ));
        }
    }
    if !ended || setup != setups.len().checked_sub(1) {
        return Err(ScError::ValueError("Missing end or setup".to_string()));
    }
    let mut out = JsonMap::new();
    out.insert("moves".to_string(), Value::Array(moves));
    out.insert("tools".to_string(), Value::Object(tools.clone()));
    Ok(out)
}

// py: lathe_cam/preparation_nc.py::agreement @ 1332f4f0d2c5
pub fn agreement(expected: &JsonMap<String, Value>, actual: &JsonMap<String, Value>) -> bool {
    let Some(exp_moves) = expected.get("moves").and_then(Value::as_array) else {
        return false;
    };
    let Some(act_moves) = actual.get("moves").and_then(Value::as_array) else {
        return false;
    };
    if exp_moves.len() != act_moves.len() {
        return false;
    }
    for (a_val, b_val) in exp_moves.iter().zip(act_moves.iter()) {
        let (Some(a), Some(b)) = (a_val.as_object(), b_val.as_object()) else {
            return false;
        };
        for k in ["setup", "tool", "mode"] {
            if a.get(k) != b.get(k) {
                return false;
            }
        }
        for key in ["start", "end"] {
            let (Some(aa), Some(bb)) = (
                a.get(key).and_then(Value::as_array),
                b.get(key).and_then(Value::as_array),
            ) else {
                return false;
            };
            for (x_v, y_v) in aa.iter().zip(bb.iter()) {
                let (Ok(x), Ok(y)) = (value_to_f64(x_v), value_to_f64(y_v)) else {
                    return false;
                };
                if (x - y).abs() > 1e-6 {
                    return false;
                }
            }
        }
        let (Ok(a_rpm), Ok(b_rpm)) = (
            a.get("rpm")
                .map(value_to_f64)
                .unwrap_or(Err(ScError::KeyError("rpm".to_string()))),
            b.get("rpm")
                .map(value_to_f64)
                .unwrap_or(Err(ScError::KeyError("rpm".to_string()))),
        ) else {
            return false;
        };
        if (a_rpm - b_rpm).abs() > 1e-6 {
            return false;
        }
        if a.get("mode").and_then(Value::as_str) == Some("feed") {
            let (Ok(a_f), Ok(b_f)) = (
                a.get("feed_mm_min")
                    .map(value_to_f64)
                    .unwrap_or(Err(ScError::KeyError("feed_mm_min".to_string()))),
                b.get("feed_mm_min")
                    .map(value_to_f64)
                    .unwrap_or(Err(ScError::KeyError("feed_mm_min".to_string()))),
            ) else {
                return false;
            };
            if (a_f - b_f).abs() > 1e-6 {
                return false;
            }
        }
    }
    true
}
