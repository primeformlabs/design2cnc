//! Independent executable reconstruction of local blank teaching moves.
//!
//! X is nose-centre diameter in the original spindle frame. This deliberately
//! restricted dialect is not an installed controller or tool-offset approval.
//! Ported 1:1 from `lathe_cam/thread_blank_nc.py`.

use std::sync::OnceLock;

use regex::Regex;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{JsonMap, ScError, ScResult, Value};

use crate::intermediate::_volume;
use crate::preparation_replay::{body_sweep, cutter};
use crate::teaching_replay::boundaries;
use crate::thread_blank::{contact_region, fixture_solids};
use crate::thread_sweep::{_cut, common_volume, revolved_regions};

fn comment_re() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"\([^()]*\)").expect("valid comment regex"))
}

fn block_re() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| {
        Regex::new(r"^G([01]) X([+-]?[0-9.]+) Z([+-]?[0-9.]+)(?: F([0-9.]+))?$")
            .expect("valid block regex")
    })
}

fn val_f64(v: &Value) -> ScResult<f64> {
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
        .ok_or_else(|| ScError::TypeError(format!("expected number, got {v}")))
}

fn pair_f64(v: &Value) -> ScResult<[f64; 2]> {
    let arr = v
        .as_array()
        .ok_or_else(|| ScError::TypeError("expected 2-element sequence".to_string()))?;
    if arr.len() != 2 {
        return Err(ScError::ValueError(
            "expected 2-element sequence".to_string(),
        ));
    }
    Ok([val_f64(&arr[0])?, val_f64(&arr[1])?])
}

fn parse_poly_pairs(v: &Value) -> ScResult<Vec<(f64, f64)>> {
    let arr = v
        .as_array()
        .ok_or_else(|| ScError::TypeError("expected polygon sequence".to_string()))?;
    let mut out = Vec::with_capacity(arr.len());
    for pt in arr {
        let p = pair_f64(pt)?;
        out.push((p[0], p[1]));
    }
    Ok(out)
}

// py: lathe_cam/thread_blank_nc.py::post @ ab64c3d6052a
pub fn post(blank: &JsonMap<String, Value>) -> ScResult<String> {
    let moves = blank
        .get("history")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("history".to_string()))?;
    if moves.is_empty() {
        return Err(ScError::IndexError("empty history".to_string()));
    }
    let first = moves[0]
        .as_object()
        .ok_or_else(|| ScError::TypeError("move must be dict".to_string()))?;
    let [z0, r0] = pair_f64(
        first
            .get("start")
            .ok_or_else(|| ScError::KeyError("start".to_string()))?,
    )?;
    let mut lines: Vec<String> = vec![
        "(LOCAL BLANK TEACHING; X NOSE CENTRE DIAMETER; NOT MACHINE READY)".to_string(),
        "G21 G18 G90 G40".to_string(),
        format!("G0 X{:.9} Z{:.9}", 2.0 * r0, z0),
    ];
    for mv_val in moves {
        let mv = mv_val
            .as_object()
            .ok_or_else(|| ScError::TypeError("move must be dict".to_string()))?;
        let [z, r] = pair_f64(
            mv.get("end")
                .ok_or_else(|| ScError::KeyError("end".to_string()))?,
        )?;
        let is_feed = mv.get("mode").and_then(Value::as_str) == Some("feed");
        let suffix = if is_feed { " F0.100000000" } else { "" };
        lines.push(format!(
            "G{} X{:.9} Z{:.9}{}",
            if is_feed { 1 } else { 0 },
            2.0 * r,
            z,
            suffix
        ));
    }
    lines.push("M30".to_string());
    Ok(format!("{}\n", lines.join("\n")))
}

// py: lathe_cam/thread_blank_nc.py::reconstruct @ 93d4947e93a5
pub fn reconstruct(nc: &str) -> ScResult<Vec<JsonMap<String, Value>>> {
    let rows: Vec<String> = nc
        .lines()
        .map(|x| comment_re().replace_all(x, "").trim().to_string())
        .filter(|x| !x.is_empty())
        .collect();
    if rows.first().map(String::as_str) != Some("G21 G18 G90 G40")
        || rows.last().map(String::as_str) != Some("M30")
    {
        return Err(ScError::ValueError(
            "Unsupported local blank NC modes or termination".to_string(),
        ));
    }
    let mut moves: Vec<JsonMap<String, Value>> = Vec::new();
    let mut position: Option<[f64; 2]> = None;
    let mut first_start: Option<[f64; 2]> = None;
    let body = if rows.len() >= 2 {
        &rows[1..rows.len() - 1]
    } else {
        &[]
    };
    for line in body {
        let Some(caps) = block_re().captures(line) else {
            return Err(ScError::ValueError(
                "Unsupported local blank NC block".to_string(),
            ));
        };
        let g = &caps[1];
        let x: f64 = caps[2]
            .parse()
            .map_err(|_| ScError::ValueError("Invalid local blank NC coordinate".to_string()))?;
        let z: f64 = caps[3]
            .parse()
            .map_err(|_| ScError::ValueError("Invalid local blank NC coordinate".to_string()))?;
        let f_opt: Option<f64> =
            match caps.get(4) {
                Some(m) => Some(m.as_str().parse().map_err(|_| {
                    ScError::ValueError("Unsupported local blank feed".to_string())
                })?),
                None => None,
            };
        let point = [z, x / 2.0];
        if !point[0].is_finite() || !point[1].is_finite() || point[1] <= 0.0 {
            return Err(ScError::ValueError(
                "Invalid local blank NC coordinate".to_string(),
            ));
        }
        if (g == "1" && f_opt != Some(0.1)) || (g == "0" && f_opt.is_some()) {
            return Err(ScError::ValueError(
                "Unsupported local blank feed".to_string(),
            ));
        }
        if let Some(prev) = position {
            let mut mv = JsonMap::new();
            mv.insert(
                "start".to_string(),
                Value::Array(vec![Value::from(prev[0]), Value::from(prev[1])]),
            );
            mv.insert(
                "end".to_string(),
                Value::Array(vec![Value::from(point[0]), Value::from(point[1])]),
            );
            mv.insert(
                "mode".to_string(),
                Value::String(if g == "1" { "feed" } else { "rapid" }.to_string()),
            );
            moves.push(mv);
            if first_start.is_none() {
                first_start = Some(prev);
            }
        } else if g != "0" {
            return Err(ScError::ValueError(
                "Local blank initial position must be rapid".to_string(),
            ));
        }
        position = Some(point);
    }
    let last_end = position;
    if moves.is_empty() || last_end != first_start {
        return Err(ScError::ValueError(
            "Incomplete local blank return".to_string(),
        ));
    }
    Ok(moves)
}

// py: lathe_cam/thread_blank_nc.py::verify @ ad3e8a155ffa
pub fn verify(
    nc: &str,
    blank: &JsonMap<String, Value>,
    stock: &TopoDS_Shape,
    original: &TopoDS_Shape,
    contract: &JsonMap<String, Value>,
) -> ScResult<(JsonMap<String, Value>, TopoDS_Shape)> {
    let mut result = JsonMap::new();
    result.insert("ok".to_string(), Value::Bool(false));
    result.insert("controller_verified".to_string(), Value::Bool(false));
    result.insert("issues".to_string(), Value::Array(Vec::new()));
    result.insert("history".to_string(), Value::Array(Vec::new()));
    let incoming = stock.clone();
    let mut current_stock = stock.clone();
    let mut hist: Vec<Value> = Vec::new();

    let run: ScResult<()> = (|| {
        let moves = reconstruct(nc)?;
        let expected = blank
            .get("history")
            .and_then(Value::as_array)
            .ok_or_else(|| ScError::KeyError("history".to_string()))?;
        let mut differs = moves.len() != expected.len();
        if !differs {
            for (a, b_val) in moves.iter().zip(expected.iter()) {
                let b = b_val
                    .as_object()
                    .ok_or_else(|| ScError::TypeError("expected move dict".to_string()))?;
                if a.get("mode") != b.get("mode") {
                    differs = true;
                    break;
                }
                for key in ["start", "end"] {
                    let pa = pair_f64(
                        a.get(key)
                            .ok_or_else(|| ScError::KeyError(key.to_string()))?,
                    )?;
                    let pb = pair_f64(
                        b.get(key)
                            .ok_or_else(|| ScError::KeyError(key.to_string()))?,
                    )?;
                    if (pa[0] - pb[0]).abs() > 1e-7 || (pa[1] - pb[1]).abs() > 1e-7 {
                        differs = true;
                        break;
                    }
                }
                if differs {
                    break;
                }
            }
        }
        if differs {
            return Err(ScError::ValueError(
                "Local blank NC motion differs from verified plan".to_string(),
            ));
        }
        let sid = blank
            .get("setup")
            .and_then(Value::as_u64)
            .ok_or_else(|| ScError::KeyError("setup".to_string()))? as usize;
        let setups = contract
            .get("setups")
            .and_then(Value::as_array)
            .ok_or_else(|| ScError::KeyError("setups".to_string()))?;
        let setup = setups
            .get(sid)
            .and_then(Value::as_object)
            .ok_or_else(|| ScError::IndexError(format!("setup {sid}")))?;
        let assembly_id = blank
            .get("assembly_id")
            .ok_or_else(|| ScError::KeyError("assembly_id".to_string()))?;
        let tools_map = contract
            .get("tools")
            .and_then(Value::as_object)
            .ok_or_else(|| ScError::KeyError("tools".to_string()))?;
        let tool = tools_map
            .values()
            .filter_map(Value::as_object)
            .find(|t| t.get("assembly_id") == Some(assembly_id))
            .ok_or_else(|| ScError::ValueError("blank tool not found in contract".to_string()))?;
        let fixtures = fixture_solids(contract, sid)?;
        let grip = setup
            .get("grip")
            .and_then(Value::as_object)
            .ok_or_else(|| ScError::KeyError("grip".to_string()))?;
        let [lo, hi] = pair_f64(
            grip.get("z_mm")
                .ok_or_else(|| ScError::KeyError("z_mm".to_string()))?,
        )?;
        let min_grip = contract
            .get("minimum_grip_mm")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        if hi - lo < min_grip - 1e-7 {
            return Err(ScError::ValueError(
                "NC retained grip span is below the preserved minimum".to_string(),
            ));
        }
        let retained = contact_region(grip)?;
        if _volume(&_cut(&retained, &current_stock)?)? > 1e-4 {
            return Err(ScError::ValueError(
                "NC local regrip lacks retained contact material".to_string(),
            ));
        }
        let [acc_lo, acc_hi] = pair_f64(
            setup
                .get("access_z_mm")
                .ok_or_else(|| ScError::KeyError("access_z_mm".to_string()))?,
        )?;
        let max_radius = val_f64(
            contract
                .get("max_radius_mm")
                .ok_or_else(|| ScError::KeyError("max_radius_mm".to_string()))?,
        )?;
        let sign = val_f64(
            setup
                .get("sign")
                .ok_or_else(|| ScError::KeyError("sign".to_string()))?,
        )?;
        let bodies: Vec<Vec<(f64, f64)>> = tool
            .get("bodies")
            .and_then(Value::as_array)
            .ok_or_else(|| ScError::KeyError("bodies".to_string()))?
            .iter()
            .map(parse_poly_pairs)
            .collect::<ScResult<Vec<_>>>()?;

        for mv in &moves {
            let a = pair_f64(
                mv.get("start")
                    .ok_or_else(|| ScError::KeyError("start".to_string()))?,
            )?;
            let b = pair_f64(
                mv.get("end")
                    .ok_or_else(|| ScError::KeyError("end".to_string()))?,
            )?;
            if ![a, b]
                .iter()
                .all(|p| acc_lo <= p[0] && p[0] <= acc_hi && 0.0 <= p[1] && p[1] <= max_radius)
            {
                return Err(ScError::ValueError(
                    "NC local move exceeds declared travel".to_string(),
                ));
            }
            let removal = revolved_regions(&boundaries(&cutter(
                tool,
                (a[0], a[1]),
                (b[0], b[1]),
                sign,
            )?)?)?;
            let mode = mv.get("mode").and_then(Value::as_str).unwrap_or("");
            if mode == "rapid" && common_volume(&removal, &current_stock)? > 1e-6 {
                return Err(ScError::ValueError(
                    "NC local rapid intersects stock".to_string(),
                ));
            }
            for f in &fixtures {
                if common_volume(&removal, f)? > 1e-6 {
                    return Err(ScError::ValueError(
                        "NC local cutter intersects retained grip clearance".to_string(),
                    ));
                }
            }
            if mode == "feed" && common_volume(&removal, original)? > 1e-6 {
                return Err(ScError::ValueError(
                    "NC local cutter gouges original STEP".to_string(),
                ));
            }
            let after = if mode == "feed" {
                _cut(&current_stock, &removal)?
            } else {
                current_stock.clone()
            };
            for poly in &bodies {
                let body = revolved_regions(&boundaries(&body_sweep(
                    poly,
                    (a[0], a[1]),
                    (b[0], b[1]),
                    sign,
                )?)?)?;
                for f in std::iter::once(&after).chain(fixtures.iter()) {
                    if common_volume(&body, f)? > 1e-6 {
                        return Err(ScError::ValueError("NC local holder collision".to_string()));
                    }
                }
            }
            let volume = _volume(&after)?;
            let index = hist.len();
            let exp_vol = val_f64(
                expected[index]
                    .as_object()
                    .and_then(|m| m.get("stock_volume_mm3"))
                    .ok_or_else(|| ScError::KeyError("stock_volume_mm3".to_string()))?,
            )?;
            if (volume - exp_vol).abs() > 1e-4 {
                return Err(ScError::ValueError(
                    "NC local ordered stock replay differs".to_string(),
                ));
            }
            let mut h = JsonMap::new();
            h.insert("stock_volume_mm3".to_string(), Value::from(volume));
            hist.push(Value::Object(h));
            current_stock = after;
        }
        result.insert("history".to_string(), Value::Array(hist));
        result.insert("ok".to_string(), Value::Bool(true));
        result.insert(
            "final_volume_mm3".to_string(),
            Value::from(_volume(&current_stock)?),
        );
        Ok(())
    })();

    match run {
        Ok(()) => Ok((result, current_stock)),
        Err(exc) => {
            if let Some(arr) = result.get_mut("issues").and_then(Value::as_array_mut) {
                arr.push(Value::String(exc.message().to_string()));
            }
            Ok((result, incoming))
        }
    }
}
