//! Cut blank for short turned discs (capability sawn_blank_v1, step-classifier#137).

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;
use std::sync::OnceLock;

use sc_py::{
    py_format, py_sorted_by_key, JsonMap, PyFloat, PyFormatValue, ScError, ScResult, Value,
};

use crate::iso_tooling::nominal_tool_geometry;
use crate::procurable_tools::tool_rows;
use crate::second_setup::{soft_jaws, GRIP_SAFETY, POCKET_HEIGHT_SHARE, SOFT_JAW_FRICTION};

// Setup 2 of a slice stops this far in front of its jaw face (step-classifier#318): the edge of a 93° insert goes
// 0.4 mm behind its tip. An engineering value, not a machine limit.
pub const JAW_CLEARANCE_MM: f64 = 1.0;
// Over-turn distance behind part_min_mm into sacrificial Setup-2 waste stock when Setup 1 jaws
// leave open air behind the part (d2o#2334). Exceeds the largest standard insert nose radius
// (0.8 mm) so the bar-stub corner fillet sits entirely in waste stock faced off in Setup 2.
pub const BACK_OVERTURN_MM: f64 = 1.5;
// Minimum Side-1 facing clean-up allowance above saw cut accuracy + HAZ (and minimum total Side-1
// allowance when the nominal Side-1 allowance allows it) when shifting a thin part forward inside
// a sawn slice to preserve Setup-1 jaw clearance and OD over-turn (d2o#2334).
pub const MIN_SIDE_1_FACE_MM: f64 = 0.5;
pub const MIN_SIDE_1_TOTAL_MM: f64 = 1.0;
// Extra axial margin past `corner_mm` for Setup-1 OD over-turn into sacrificial Setup-2 waste
// stock so roughing axial leave + insert nose radius stay strictly behind `part_min_mm`.
pub const OVERTURN_MARGIN_MM: f64 = 0.5;

pub const CAPABILITY: &str = "sawn_blank_v1";
pub const BAR_PART_OFF: &str = "bar_part_off";
pub const SAWN_SLICE: &str = "sawn_slice";
pub const SAW: &str = "saw";
pub const GAS_CUTTER: &str = "gas_cutter";
pub const METHODS: &[&str] = &[SAW, GAS_CUTTER];
pub const COMMON_KEYS: &[&str] = &["max_bar_diameter_mm", "kerf_mm", "min_slice_mm"];
pub const SAW_METHOD_KEYS: &[&str] = &["cut_accuracy_mm", "materials", "cut_rate_mm2_min"];
pub const GAS_CUTTER_METHOD_KEYS: &[&str] = &[
    "cut_accuracy_mm",
    "materials",
    "fuel_gas",
    "heat_affected_mm",
    "preheat_s",
    "speed_table",
];
// The fuel gases of the preheat flame (with oxygen) that the engine knows. The preheat time is machine data.
pub const FUEL_GASES: &[&str] = &["lpg"];
pub const ZERO_ALLOWED: &[&str] = &["cut_accuracy_mm", "heat_affected_mm", "preheat_s"];
// The fill overlaps the part by this much, so that the 2D fuse has no coincident edges.
pub const OVERLAP_MM: f64 = 0.01;
pub const TOL: f64 = 1e-6;
// Mirror of uploaded_turning.PARTING_BORE_OVERLAP_MM.
pub const PARTING_BORE_OVERLAP_MM: f64 = 0.5;

/// Hooks wired by `uploaded_turning` (`_candidates`, `_quantity`, `parting_depth`).
#[derive(Clone, Copy)]
pub struct SawnUploadedTurningHooks {
    pub candidates: fn(
        &JsonMap<String, Value>,
        &JsonMap<String, Value>,
        &str,
        &Value,
    ) -> ScResult<Vec<JsonMap<String, Value>>>,
    pub quantity: fn(&JsonMap<String, Value>, &str) -> Option<Value>,
    pub parting_depth: fn(
        &[JsonMap<String, Value>],
        &JsonMap<String, Value>,
    ) -> Option<(JsonMap<String, Value>, f64, f64)>,
}

static UPLOADED_TURNING_HOOKS: OnceLock<SawnUploadedTurningHooks> = OnceLock::new();

pub fn register_sawn_uploaded_turning_hooks(hooks: SawnUploadedTurningHooks) {
    let _ = UPLOADED_TURNING_HOOKS.set(hooks);
}

fn opt_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

fn val_f64(v: Option<&Value>, key: &str) -> ScResult<f64> {
    opt_f64(v).ok_or_else(|| ScError::KeyError(key.to_string()))
}

fn fmt_g(v: f64) -> String {
    py_format("g", PyFormatValue::Float(v)).unwrap_or_else(|_| format!("{v}"))
}

fn parse_speed_table_val(v: Option<&Value>) -> Vec<(f64, f64)> {
    v.and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|row| {
            let a = row.as_array()?;
            Some((opt_f64(a.first())?, opt_f64(a.get(1))?))
        })
        .collect()
}

// py: lathe_cam/sawn_blank.py::_number @ ac4191ad4083
pub fn _number(value: Option<&Value>, path: &str, zero: bool) -> ScResult<Option<f64>> {
    let Some(val) = value else {
        return Ok(None);
    };
    if val.is_null() {
        return Ok(None);
    }
    let Some(num) = opt_f64(Some(val)) else {
        return Err(ScError::ValueError(format!(
            "{path} must be a {} finite number.",
            if zero { "non-negative" } else { "positive" }
        )));
    };
    if !num.is_finite() || num < 0.0 || (num == 0.0 && !zero) {
        return Err(ScError::ValueError(format!(
            "{path} must be a {} finite number.",
            if zero { "non-negative" } else { "positive" }
        )));
    }
    Ok(Some(num))
}

// py: lathe_cam/sawn_blank.py::_speed_table @ 725c81f9b677
pub fn _speed_table(value: Option<&Value>, path: &str) -> ScResult<Option<Vec<(f64, f64)>>> {
    let Some(val) = value else {
        return Ok(None);
    };
    if val.is_null() {
        return Ok(None);
    }
    let Some(arr) = val.as_array() else {
        return Err(ScError::ValueError(format!(
            "{path} must be a list of rows."
        )));
    };
    if arr.is_empty() {
        return Err(ScError::ValueError(format!(
            "{path} must be a list of rows."
        )));
    }
    let mut rows: Vec<(f64, f64)> = Vec::with_capacity(arr.len());
    for (index, row_val) in arr.iter().enumerate() {
        let (t_val, s_val) = if let Some(map) = row_val.as_object() {
            (map.get("thickness_mm"), map.get("speed_mm_min"))
        } else if let Some(pair) = row_val.as_array().filter(|p| p.len() == 2) {
            (pair.first(), pair.get(1))
        } else {
            return Err(ScError::ValueError(format!(
                "{path}[{index}] must have thickness_mm and speed_mm_min."
            )));
        };
        let t = _number(t_val, &format!("{path}[{index}]"), false)?;
        let s = _number(s_val, &format!("{path}[{index}]"), false)?;
        let (Some(t), Some(s)) = (t, s) else {
            return Err(ScError::ValueError(format!(
                "{path}[{index}] must have thickness_mm and speed_mm_min."
            )));
        };
        rows.push((t, s));
    }
    let rows = py_sorted_by_key(rows, |&(t, s)| (PyFloat(t), PyFloat(s)), false);
    if rows.windows(2).any(|w| w[0].0 == w[1].0) {
        return Err(ScError::ValueError(format!(
            "{path} has two rows for one thickness."
        )));
    }
    Ok(Some(rows))
}

// py: lathe_cam/sawn_blank.py::saws @ 12585d3e17c9
pub fn saws(request: &JsonMap<String, Value>) -> ScResult<Option<Vec<JsonMap<String, Value>>>> {
    let Some(machines_val) = request.get("machines").filter(|v| !v.is_null()) else {
        return Ok(None);
    };
    let Some(machines) = machines_val.as_object() else {
        return Err(ScError::ValueError(
            "machines must be an object.".to_string(),
        ));
    };
    let Some(items_val) = machines.get("saws").filter(|v| !v.is_null()) else {
        return Ok(None);
    };
    let Some(items) = items_val.as_array() else {
        return Err(ScError::ValueError(
            "machines.saws must be a list.".to_string(),
        ));
    };

    let mut out = Vec::with_capacity(items.len());
    for (index, item_val) in items.iter().enumerate() {
        let path = format!("machines.saws[{index}]");
        let Some(item) = item_val.as_object() else {
            return Err(ScError::ValueError(format!(
                "{path} must be an object with an id."
            )));
        };
        let Some(id_str) = item
            .get("id")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
        else {
            return Err(ScError::ValueError(format!(
                "{path} must be an object with an id."
            )));
        };
        let legacy = !item.contains_key("method");
        let method = if legacy {
            SAW
        } else {
            match item.get("method").and_then(Value::as_str) {
                Some(m) if METHODS.contains(&m) => m,
                _ => {
                    return Err(ScError::ValueError(format!(
                        "{path}.method must be saw or gas_cutter."
                    )));
                }
            }
        };

        let mut saw = JsonMap::new();
        saw.insert("id".to_string(), Value::String(id_str.to_string()));
        saw.insert("method".to_string(), Value::String(method.to_string()));

        for key in [
            "max_bar_diameter_mm",
            "kerf_mm",
            "min_slice_mm",
            "cut_rate_mm2_min",
            "cut_accuracy_mm",
            "heat_affected_mm",
            "preheat_s",
            "rate_inr_per_hour",
        ] {
            let num = _number(
                item.get(key),
                &format!("{path}.{key}"),
                ZERO_ALLOWED.contains(&key),
            )?;
            saw.insert(key.to_string(), num.map(Value::from).unwrap_or(Value::Null));
        }

        let materials_val = match item.get("materials") {
            None | Some(Value::Null) => Value::Null,
            Some(Value::Array(arr)) => {
                let mut norm = Vec::with_capacity(arr.len());
                for m in arr {
                    let Some(s) = m.as_str().filter(|s| !s.is_empty()) else {
                        return Err(ScError::ValueError(format!(
                            "{path}.materials must be a list of material family keys."
                        )));
                    };
                    norm.push(Value::String(s.trim().to_lowercase()));
                }
                Value::Array(norm)
            }
            Some(_) => {
                return Err(ScError::ValueError(format!(
                    "{path}.materials must be a list of material family keys."
                )));
            }
        };
        saw.insert("materials".to_string(), materials_val);

        let st = _speed_table(item.get("speed_table"), &format!("{path}.speed_table"))?;
        saw.insert(
            "speed_table".to_string(),
            match st {
                None => Value::Null,
                Some(rows) => Value::Array(
                    rows.into_iter()
                        .map(|(t, s)| Value::Array(vec![Value::from(t), Value::from(s)]))
                        .collect(),
                ),
            },
        );

        let fuel_val = match item.get("fuel_gas") {
            None | Some(Value::Null) => Value::Null,
            Some(Value::String(s)) if !s.is_empty() => Value::String(s.clone()),
            Some(_) => {
                return Err(ScError::ValueError(format!(
                    "{path}.fuel_gas must be a fuel gas key."
                )));
            }
        };
        saw.insert("fuel_gas".to_string(), fuel_val);

        if legacy && saw.get("cut_accuracy_mm").is_none_or(Value::is_null) {
            saw.insert("cut_accuracy_mm".to_string(), Value::from(0.0));
        }
        if method == SAW {
            saw.insert("heat_affected_mm".to_string(), Value::from(0.0));
        }
        let method_keys: &[&str] = if legacy {
            &["cut_rate_mm2_min"]
        } else if method == SAW {
            SAW_METHOD_KEYS
        } else {
            GAS_CUTTER_METHOD_KEYS
        };
        let mut missing: Vec<Value> = Vec::new();
        for &key in COMMON_KEYS.iter().chain(method_keys.iter()) {
            if saw.get(key).is_none_or(Value::is_null) {
                missing.push(Value::String(key.to_string()));
            }
        }
        saw.insert("missing".to_string(), Value::Array(missing));
        out.push(saw);
    }
    Ok(Some(out))
}

// py: lathe_cam/sawn_blank.py::section_area @ f79591793d2e
pub fn section_area(stock: &JsonMap<String, Value>) -> ScResult<f64> {
    if let Some(across) = opt_f64(stock.get("across_flats_mm")) {
        return Ok(3.0_f64.sqrt() / 2.0 * across * across);
    }
    let r = val_f64(stock.get("radius_mm"), "radius_mm")?;
    Ok(PI * r * r)
}

// py: lathe_cam/sawn_blank.py::soft_jaw_grip @ d6e51a4636ce
pub fn soft_jaw_grip(
    limits: &JsonMap<String, Value>,
    part_length: f64,
    side_1_mm: f64,
    corner_mm: f64,
) -> Option<f64> {
    let blank = limits.get("soft_jaw_blank").and_then(Value::as_object);
    let height = blank.and_then(|b| opt_f64(b.get("height_mm")))?;
    if limits.get("clamp_force_kn").is_none_or(Value::is_null)
        || limits.get("jaw_count").is_none_or(Value::is_null)
    {
        return None;
    }
    let grip = (POCKET_HEIGHT_SHARE * height)
        .min((part_length + side_1_mm - corner_mm - JAW_CLEARANCE_MM) / 2.0);
    (grip > TOL).then_some(grip)
}

// py: lathe_cam/sawn_blank.py::grip_length @ e6529b956910
pub fn grip_length(
    request: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
) -> ScResult<(Option<f64>, &'static str)> {
    let options = request.get("options").and_then(Value::as_object);
    for (chuck, path) in [
        (
            machine.get("chuck").and_then(Value::as_object),
            "machine.chuck",
        ),
        (
            options
                .and_then(|o| o.get("chuck"))
                .and_then(Value::as_object),
            "options.chuck",
        ),
    ] {
        if let Some(c) = chuck {
            if let Some(val) = c.get("min_grip_length_mm").filter(|v| !v.is_null()) {
                return Ok((
                    _number(Some(val), &format!("{path}.min_grip_length_mm"), false)?,
                    path,
                ));
            }
        }
    }
    let value = machine
        .get("envelope")
        .and_then(Value::as_object)
        .and_then(|e| e.get("min_chuck_grip_length_mm"))
        .filter(|v| !v.is_null());
    let Some(val) = value else {
        return Ok((None, "machine.chuck.min_grip_length_mm"));
    };
    Ok((
        _number(
            Some(val),
            "machine.envelope.min_chuck_grip_length_mm",
            false,
        )?,
        "machine.envelope",
    ))
}

// py: lathe_cam/sawn_blank.py::owned_blade_reach @ 04704d97b26b
#[allow(clippy::too_many_arguments)]
pub fn owned_blade_reach(
    features: &[JsonMap<String, Value>],
    stock: &JsonMap<String, Value>,
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    owned: Option<&BTreeSet<String>>,
    zones: &[JsonMap<String, Value>],
) -> ScResult<Option<JsonMap<String, Value>>> {
    let hooks = UPLOADED_TURNING_HOOKS.get().ok_or_else(|| {
        ScError::RuntimeError("sawn_blank uploaded_turning hooks not registered".to_string())
    })?;
    let Some((_wall, mut depth, mut inner)) = (hooks.parting_depth)(features, stock) else {
        return Ok(None);
    };
    let stock_r = val_f64(stock.get("radius_mm"), "radius_mm")?;
    if !zones.is_empty() {
        inner = zones
            .iter()
            .map(|zone| {
                if zone.get("kind").and_then(Value::as_str) == Some("through") {
                    opt_f64(zone.get("throat_mm")).unwrap_or(0.0)
                } else {
                    0.0
                }
            })
            .fold(f64::INFINITY, f64::min);
        depth = stock_r
            - if inner > 1e-6 {
                0.0_f64.max(inner - PARTING_BORE_OVERLAP_MM)
            } else {
                0.0
            };
    }

    let cands = (hooks.candidates)(config, machine, "partoff", material)?;
    let mut reach = 0.0_f64;
    for tool in &cands {
        if tool.get("role").and_then(Value::as_str) != Some("partoff") {
            continue;
        }
        let gw = (hooks.quantity)(tool, "groove_width_mm");
        if gw
            .as_ref()
            .and_then(|v| opt_f64(Some(v)))
            .is_none_or(|x| x == 0.0)
        {
            continue;
        }
        if let Some(owned_set) = owned {
            let aid = tool
                .get("assembly_id")
                .and_then(Value::as_str)
                .unwrap_or("");
            if !owned_set.contains(aid) {
                continue;
            }
        }
        let r_val = (hooks.quantity)(tool, "reach_mm")
            .and_then(|v| opt_f64(Some(&v)))
            .unwrap_or(0.0);
        if r_val > reach {
            reach = r_val;
        }
    }

    let mut values = JsonMap::new();
    values.insert("bar_diameter_mm".to_string(), Value::from(2.0 * stock_r));
    values.insert("required_depth_mm".to_string(), Value::from(depth));
    values.insert("tool_depth_mm".to_string(), Value::from(reach));
    if inner > 1e-6 {
        values.insert("bore_diameter_mm".to_string(), Value::from(2.0 * inner));
    }

    let mut out = JsonMap::new();
    out.insert("depth_mm".to_string(), Value::from(depth));
    out.insert("reaches".to_string(), Value::Bool(reach + 1e-9 >= depth));
    out.insert("inner_radius_mm".to_string(), Value::from(inner));
    out.insert("values".to_string(), Value::Object(values));
    Ok(Some(out))
}

// py: lathe_cam/sawn_blank.py::gas_speed @ 5b999e699b0e
pub fn gas_speed(table: &[(f64, f64)], thickness: f64) -> Option<f64> {
    if table.is_empty() {
        return None;
    }
    let last = *table.last().unwrap();
    if thickness > last.0 + TOL {
        return None;
    }
    if thickness <= table[0].0 {
        return Some(table[0].1);
    }
    for w in table.windows(2) {
        let ((t0, s0), (t1, s1)) = (w[0], w[1]);
        if thickness <= t1 + TOL {
            return Some(s0 + (s1 - s0) * (thickness - t0) / (t1 - t0));
        }
    }
    Some(last.1)
}

// py: lathe_cam/sawn_blank.py::cut_seconds @ 200a7276c4c9
pub fn cut_seconds(
    saw: &JsonMap<String, Value>,
    stock: &JsonMap<String, Value>,
) -> ScResult<Option<f64>> {
    if saw.get("method").and_then(Value::as_str) == Some(SAW) {
        let rate = val_f64(saw.get("cut_rate_mm2_min"), "cut_rate_mm2_min")?;
        return Ok(Some(60.0 * section_area(stock)? / rate));
    }
    let diameter = 2.0 * val_f64(stock.get("radius_mm"), "radius_mm")?;
    let table = parse_speed_table_val(saw.get("speed_table"));
    let Some(speed) = gas_speed(&table, diameter) else {
        return Ok(None);
    };
    let preheat = val_f64(saw.get("preheat_s"), "preheat_s")?;
    Ok(Some(60.0 * diameter / speed + preheat))
}

// py: lathe_cam/sawn_blank.py::choose_saw @ b4d0836b8df5
pub fn choose_saw(
    items: &[JsonMap<String, Value>],
    stock: &JsonMap<String, Value>,
    family: Option<&str>,
) -> ScResult<Result<(JsonMap<String, Value>, f64), &'static str>> {
    if items.is_empty() {
        return Ok(Err("saw_missing"));
    }
    let pool: Vec<&JsonMap<String, Value>> = items
        .iter()
        .filter(|saw| {
            saw.get("missing")
                .and_then(Value::as_array)
                .is_none_or(Vec::is_empty)
        })
        .collect();
    if pool.is_empty() {
        return Ok(Err("saw_values_missing"));
    }
    let pool: Vec<&JsonMap<String, Value>> = pool
        .into_iter()
        .filter(|saw| {
            saw.get("method").and_then(Value::as_str) != Some(GAS_CUTTER)
                || saw
                    .get("fuel_gas")
                    .and_then(Value::as_str)
                    .is_some_and(|fg| FUEL_GASES.contains(&fg))
        })
        .collect();
    if pool.is_empty() {
        return Ok(Err("saw_fuel_gas_unknown"));
    }
    let fam = family.unwrap_or("").trim().to_lowercase();
    let pool: Vec<&JsonMap<String, Value>> = pool
        .into_iter()
        .filter(|saw| {
            fam.is_empty()
                || saw.get("materials").is_none_or(Value::is_null)
                || saw
                    .get("materials")
                    .and_then(Value::as_array)
                    .is_some_and(|mats| mats.iter().any(|m| m.as_str() == Some(fam.as_str())))
        })
        .collect();
    if pool.is_empty() {
        return Ok(Err("saw_material_not_cut"));
    }
    let diameter = 2.0 * val_f64(stock.get("radius_mm"), "radius_mm")?;
    let pool: Vec<&JsonMap<String, Value>> = pool
        .into_iter()
        .filter(|saw| opt_f64(saw.get("max_bar_diameter_mm")).is_some_and(|m| m + 1e-6 >= diameter))
        .collect();
    if pool.is_empty() {
        return Ok(Err("bar_too_large_for_saw"));
    }
    let mut timed: Vec<(f64, &JsonMap<String, Value>)> = Vec::new();
    for saw in pool {
        if let Some(secs) = cut_seconds(saw, stock)? {
            timed.push((secs, saw));
        }
    }
    if timed.is_empty() {
        return Ok(Err("bar_beyond_speed_table"));
    }
    let mut best = timed[0];
    let key = |(secs, saw): (f64, &JsonMap<String, Value>)| {
        (
            PyFloat(secs),
            PyFloat(opt_f64(saw.get("kerf_mm")).unwrap_or(0.0)),
            saw.get("id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string(),
        )
    };
    for cand in &timed[1..] {
        if key(*cand) < key(best) {
            best = *cand;
        }
    }
    Ok(Ok((best.1.clone(), best.0)))
}

// py: lathe_cam/sawn_blank.py::face_stock @ 13fb9e58ad1d
pub fn face_stock(saw: &JsonMap<String, Value>, face_mm: f64) -> ScResult<f64> {
    let acc = val_f64(saw.get("cut_accuracy_mm"), "cut_accuracy_mm")?;
    let haz = val_f64(saw.get("heat_affected_mm"), "heat_affected_mm")?;
    Ok(acc + haz + face_mm)
}

// py: lathe_cam/sawn_blank.py::corner_margin @ d01b65b94d28
pub fn corner_margin(
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
) -> ScResult<f64> {
    let hooks = UPLOADED_TURNING_HOOKS.get().ok_or_else(|| {
        ScError::RuntimeError("sawn_blank uploaded_turning hooks not registered".to_string())
    })?;
    let rows_list = tool_rows(machine)?;
    let rows: BTreeMap<String, JsonMap<String, Value>> = rows_list
        .into_iter()
        .filter_map(|row| {
            let aid = row.get("assembly_id")?.as_str()?.to_string();
            Some((aid, row))
        })
        .collect();
    let mut max_r = 0.0_f64;
    for role in ["od_rough", "od_finish"] {
        for tool in (hooks.candidates)(config, machine, role, material)? {
            let Some(aid) = tool.get("assembly_id").and_then(Value::as_str) else {
                continue;
            };
            let Some(row) = rows.get(aid) else {
                continue;
            };
            let geom = nominal_tool_geometry(row);
            if let Some(r) = opt_f64(geom.get("nose_radius_mm")).filter(|&v| v != 0.0) {
                if r > max_r {
                    max_r = r;
                }
            }
        }
    }
    Ok(max_r)
}

// py: lathe_cam/sawn_blank.py::slice_plan @ 4ce2043ccdbf
pub fn slice_plan(
    part_z: (f64, f64),
    face_mm: f64,
    grip_mm: f64,
    saw: &JsonMap<String, Value>,
    corner_mm: f64,
) -> ScResult<JsonMap<String, Value>> {
    let length = part_z.1 - part_z.0;
    let mut side_1 = face_stock(saw, face_mm)?;
    let mut side_2 = side_1.max(2.0 * grip_mm + corner_mm + JAW_CLEARANCE_MM - length);
    let min_slice = val_f64(saw.get("min_slice_mm"), "min_slice_mm")?;
    side_2 += 0.0_f64.max(min_slice - (length + side_1 + side_2));
    // When `side_2 >= grip_mm - OVERLAP_MM`, Setup-1 chuck jaws sit behind `part_min_mm`
    // (`band_radius_mm` is `None` in `slice_layout`), so Setup 1 turns the full part OD and must
    // over-turn past `part_min_mm` into sacrificial Setup-2 waste stock while preserving full
    // `JAW_CLEARANCE_MM` in front of the jaws (d2o#2334). First shift excess Side-1 facing stock
    // onto Side 2 (keeping `slice_length` identical); only grow `slice_length` if Side 1 has
    // already reached its safe minimum clean-up allowance.
    if side_2 + TOL >= grip_mm - OVERLAP_MM {
        let required_overturn = if corner_mm > TOL {
            (corner_mm + OVERTURN_MARGIN_MM).min(BACK_OVERTURN_MM)
        } else {
            0.0
        };
        let min_side_2 = grip_mm + JAW_CLEARANCE_MM + required_overturn;
        let deficit = min_side_2 - side_2;
        if deficit > TOL {
            let min_side_1 = face_stock(saw, face_mm.min(MIN_SIDE_1_FACE_MM))?
                .max(MIN_SIDE_1_TOTAL_MM)
                .min(side_1);
            let shift = (side_1 - min_side_1).max(0.0).min(deficit);
            side_1 -= shift;
            side_2 += deficit;
        }
    }
    let slice_length = length + side_1 + side_2;
    let kerf = val_f64(saw.get("kerf_mm"), "kerf_mm")?;

    let mut out = JsonMap::new();
    out.insert("part_length_mm".to_string(), Value::from(length));
    out.insert("face_allowance_side_1_mm".to_string(), Value::from(side_1));
    out.insert("face_allowance_side_2_mm".to_string(), Value::from(side_2));
    out.insert("slice_length_mm".to_string(), Value::from(slice_length));
    out.insert(
        "bar_length_mm".to_string(),
        Value::from(slice_length + kerf),
    );
    Ok(out)
}

/// Returns `true` when Setup-1 chuck jaws gripping `[part_min, jaw_end]` cover a larger back OD
/// flange that steps down toward `+Z` (a smaller external OD appears at a strictly larger `Z`
/// within `[part_min, jaw_end]`). Leaving such a step inside Setup 1's jaw zone forces Setup 2 to
/// cut a back-facing OD shoulder that standard right-hand turning tools cannot reach (PT-015201).
pub fn grip_hides_back_flange_shoulder(
    features: &[JsonMap<String, Value>],
    part_min: f64,
    jaw_end: f64,
) -> bool {
    if jaw_end <= part_min + OVERLAP_MM {
        return false;
    }
    let max_id_r = _radius_band(features, part_min, jaw_end, "id")
        .into_iter()
        .fold(0.0_f64, f64::max);
    let min_ext_r = max_id_r + 2.0 * OVERLAP_MM;

    let mut samples: Vec<(f64, f64)> = Vec::new();
    for (a, b) in _segments(features, &["od"]) {
        let lo = a.0.min(b.0).max(part_min);
        let hi = a.0.max(b.0).min(jaw_end);
        if hi < lo - TOL {
            continue;
        }
        if (b.0 - a.0).abs() < TOL {
            if a.1 > min_ext_r {
                samples.push((lo, a.1));
            }
            if b.1 > min_ext_r {
                samples.push((lo, b.1));
            }
        } else {
            for z in [lo, hi] {
                let r = a.1 + (b.1 - a.1) * (z - a.0) / (b.0 - a.0);
                if r > min_ext_r {
                    samples.push((z, r));
                }
            }
        }
    }
    if samples.len() < 2 {
        return false;
    }
    samples.sort_by(|x, y| x.0.total_cmp(&y.0));

    let mut prev_max_r: Option<f64> = None;
    let mut i = 0;
    while i < samples.len() {
        let z0 = samples[i].0;
        let mut bucket_min = samples[i].1;
        let mut bucket_max = samples[i].1;
        i += 1;
        while i < samples.len() && (samples[i].0 - z0).abs() <= TOL {
            bucket_min = bucket_min.min(samples[i].1);
            bucket_max = bucket_max.max(samples[i].1);
            i += 1;
        }
        if let Some(prev) = prev_max_r {
            if bucket_min < prev - 0.1 {
                return true;
            }
            prev_max_r = Some(prev.max(bucket_max));
        } else {
            prev_max_r = Some(bucket_max);
        }
    }
    false
}

/// Feature-aware wrapper around [`slice_plan`]: when Setup-1 jaws would grip past a back OD
/// flange shoulder (forcing Setup 2 to cut a back-facing OD shoulder), grow `side_2` into
/// sacrificial Setup-2 waste stock so Setup 1 holds behind `part_min` (`band_radius = None`) and
/// turns the flange shoulder cleanly from the front with a standard right-hand OD tool (PT-015201).
pub fn slice_plan_for_features(
    features: &[JsonMap<String, Value>],
    part_z: (f64, f64),
    face_mm: f64,
    grip_mm: f64,
    saw: &JsonMap<String, Value>,
    corner_mm: f64,
) -> ScResult<JsonMap<String, Value>> {
    let mut plan = slice_plan(part_z, face_mm, grip_mm, saw, corner_mm)?;
    let length = part_z.1 - part_z.0;
    let mut side_1 = val_f64(
        plan.get("face_allowance_side_1_mm"),
        "face_allowance_side_1_mm",
    )?;
    let mut side_2 = val_f64(
        plan.get("face_allowance_side_2_mm"),
        "face_allowance_side_2_mm",
    )?;
    let jaw_end = part_z.0 - side_2 + grip_mm;
    if grip_hides_back_flange_shoulder(features, part_z.0, jaw_end) {
        let required_overturn = if corner_mm > TOL {
            (corner_mm + OVERTURN_MARGIN_MM).min(BACK_OVERTURN_MM)
        } else {
            0.0
        };
        let min_side_2 = grip_mm + JAW_CLEARANCE_MM + required_overturn;
        let deficit = min_side_2 - side_2;
        if deficit > TOL {
            let min_side_1 = face_stock(saw, face_mm.min(MIN_SIDE_1_FACE_MM))?
                .max(MIN_SIDE_1_TOTAL_MM)
                .min(side_1);
            let shift = (side_1 - min_side_1).max(0.0).min(deficit);
            side_1 -= shift;
            side_2 += deficit;
            let slice_length = length + side_1 + side_2;
            let kerf = val_f64(saw.get("kerf_mm"), "kerf_mm")?;
            plan.insert("face_allowance_side_1_mm".to_string(), Value::from(side_1));
            plan.insert("face_allowance_side_2_mm".to_string(), Value::from(side_2));
            plan.insert("slice_length_mm".to_string(), Value::from(slice_length));
            plan.insert(
                "bar_length_mm".to_string(),
                Value::from(slice_length + kerf),
            );
        }
    }
    Ok(plan)
}

// py: lathe_cam/sawn_blank.py::unavailable_message @ a88a8cd2f3b1
pub fn unavailable_message(
    reason: &str,
    items: &[JsonMap<String, Value>],
    stock: &JsonMap<String, Value>,
    family: Option<&str>,
) -> ScResult<String> {
    let diameter = 2.0 * val_f64(stock.get("radius_mm"), "radius_mm")?;
    if reason == "saw_missing" {
        return Ok(
            "D2O sent no cut-off machine. A machine must cut a slice from the bar, because no parting tool cuts deep enough."
                .to_string(),
        );
    }
    if reason == "saw_values_missing" {
        let parts: Vec<String> = items
            .iter()
            .filter_map(|saw| {
                let miss = saw.get("missing")?.as_array()?;
                if miss.is_empty() {
                    return None;
                }
                let id = saw.get("id").and_then(Value::as_str).unwrap_or("");
                let method = saw.get("method").and_then(Value::as_str).unwrap_or("");
                let keys: Vec<&str> = miss.iter().filter_map(Value::as_str).collect();
                Some(format!("{id} ({method}): {}", keys.join(", ")))
            })
            .collect();
        return Ok(format!(
            "The cut-off machine data has no value for: {}. Record it in D2O Setup.",
            parts.join("; ")
        ));
    }
    if reason == "saw_fuel_gas_unknown" {
        let parts: Vec<String> = items
            .iter()
            .filter(|saw| saw.get("method").and_then(Value::as_str) == Some(GAS_CUTTER))
            .map(|saw| {
                let id = saw.get("id").and_then(Value::as_str).unwrap_or("");
                let fg = match saw.get("fuel_gas") {
                    Some(Value::String(s)) => s.clone(),
                    Some(Value::Null) | None => "None".to_string(),
                    Some(other) => other.to_string(),
                };
                format!("{id}: {fg}")
            })
            .collect();
        return Ok(format!(
            "The engine knows no gas cutter fuel gas of: {}. Known: {}.",
            parts.join("; "),
            FUEL_GASES.join(", ")
        ));
    }
    if reason == "saw_material_not_cut" {
        return Ok(format!(
            "No cut-off machine cuts the material family {}.",
            family.unwrap_or("None")
        ));
    }
    if reason == "bar_beyond_speed_table" {
        return Ok(format!(
            "The speed table of the gas cutter does not reach the {} mm bar.",
            fmt_g(diameter)
        ));
    }
    let largest = items
        .iter()
        .filter(|saw| {
            saw.get("missing")
                .and_then(Value::as_array)
                .is_none_or(Vec::is_empty)
        })
        .filter_map(|saw| opt_f64(saw.get("max_bar_diameter_mm")))
        .fold(f64::NEG_INFINITY, f64::max);
    Ok(format!(
        "The {} mm bar is larger than the {} mm bar that the largest cut-off machine cuts.",
        fmt_g(diameter),
        fmt_g(largest)
    ))
}

// py: lathe_cam/sawn_blank.py::unavailable_values @ 9113354f6c98
pub fn unavailable_values(
    reason: &str,
    items: &[JsonMap<String, Value>],
    part_off: &JsonMap<String, Value>,
) -> JsonMap<String, Value> {
    let mut values = part_off
        .get("values")
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();
    values.insert("saw_count".to_string(), Value::from(items.len() as i64));
    let complete: Vec<&JsonMap<String, Value>> = items
        .iter()
        .filter(|saw| {
            saw.get("missing")
                .and_then(Value::as_array)
                .is_none_or(Vec::is_empty)
        })
        .collect();
    if reason == "bar_too_large_for_saw" && !complete.is_empty() {
        let max_d = complete
            .iter()
            .filter_map(|saw| opt_f64(saw.get("max_bar_diameter_mm")))
            .fold(f64::NEG_INFINITY, f64::max);
        values.insert("max_saw_bar_diameter_mm".to_string(), Value::from(max_d));
    }
    if reason == "bar_beyond_speed_table" {
        let max_t = complete
            .iter()
            .filter(|saw| saw.get("method").and_then(Value::as_str) == Some(GAS_CUTTER))
            .filter_map(|saw| {
                parse_speed_table_val(saw.get("speed_table"))
                    .last()
                    .map(|r| r.0)
            })
            .fold(f64::NEG_INFINITY, f64::max);
        values.insert("max_table_thickness_mm".to_string(), Value::from(max_t));
    }
    values
}

// py: lathe_cam/sawn_blank.py::_segments @ 0414e48b45c0
pub fn _segments(
    features: &[JsonMap<String, Value>],
    sides: &[&str],
) -> Vec<((f64, f64), (f64, f64))> {
    let mut out = Vec::new();
    for feature in features {
        let Some(side) = feature.get("side").and_then(Value::as_str) else {
            continue;
        };
        if !sides.contains(&side) {
            continue;
        }
        let pts: Vec<(f64, f64)> = feature
            .get("points_zr")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(|p| {
                let a = p.as_array()?;
                Some((opt_f64(a.first())?, opt_f64(a.get(1))?))
            })
            .collect();
        for w in pts.windows(2) {
            out.push((w[0], w[1]));
        }
    }
    out
}

// py: lathe_cam/sawn_blank.py::_radius_band @ 2648cda7e3b4
pub fn _radius_band(features: &[JsonMap<String, Value>], z0: f64, z1: f64, side: &str) -> Vec<f64> {
    let mut radii = Vec::new();
    for (a, b) in _segments(features, &[side]) {
        let lo = a.0.min(b.0).max(z0);
        let hi = a.0.max(b.0).min(z1);
        if hi < lo - TOL {
            continue;
        }
        for z in [lo, hi] {
            if (b.0 - a.0).abs() < TOL {
                radii.push(a.1);
                radii.push(b.1);
            } else {
                radii.push(a.1 + (b.1 - a.1) * (z - a.0) / (b.0 - a.0));
            }
        }
    }
    radii
}

// py: lathe_cam/sawn_blank.py::_between @ 734f4f67bef3
pub fn _between(
    features: &[JsonMap<String, Value>],
    z0: f64,
    z1: f64,
    fill_rings: bool,
) -> ScResult<f64> {
    let inside = _radius_band(features, z0, z1, "id");
    let outside = _radius_band(features, z0, z1, "od");
    let low = inside
        .iter()
        .copied()
        .fold(None::<f64>, |acc, r| Some(acc.map_or(r, |m| m.max(r))))
        .unwrap_or(0.0);
    let high = outside
        .iter()
        .copied()
        .fold(None::<f64>, |acc, r| Some(acc.map_or(r, |m| m.min(r))));
    if let Some(hi) = high {
        if hi > low + 2.0 * OVERLAP_MM {
            return Ok((low + hi) / 2.0);
        }
        // An internal central boss inside a larger bore carries `side == "od"` with radius < `low`.
        // Prefer the solid outer wall between `low` and the smallest external OD outside `low` so
        // the sawn-slice fill never buries an internal bore boss (d2o#2352).
        let ext_high = outside
            .iter()
            .copied()
            .filter(|&r| r > low + 2.0 * OVERLAP_MM)
            .fold(None::<f64>, |acc, r| Some(acc.map_or(r, |m| m.min(r))));
        if let Some(ehi) = ext_high {
            return Ok((low + ehi) / 2.0);
        }
        if fill_rings {
            let low2 = inside
                .iter()
                .copied()
                .filter(|&r| r < hi - 2.0 * OVERLAP_MM)
                .fold(None::<f64>, |acc, r| Some(acc.map_or(r, |m| m.max(r))))
                .unwrap_or(0.0);
            if hi > low2 + 2.0 * OVERLAP_MM {
                return Ok((low2 + hi) / 2.0);
            }
        }
    }
    Err(ScError::ValueError(
        "The part wall in the jaw zone has no radius between its inside and its outside."
            .to_string(),
    ))
}

// py: lathe_cam/sawn_blank.py::slice_layout @ f90215768992
pub fn slice_layout(
    features: &[JsonMap<String, Value>],
    plan: &JsonMap<String, Value>,
    grip_mm: f64,
    bar_radius: f64,
    inner_radius: f64,
) -> ScResult<JsonMap<String, Value>> {
    let mut part_min = f64::INFINITY;
    let mut part_max = f64::NEG_INFINITY;
    for f in features {
        if let Some(pts) = f.get("points_zr").and_then(Value::as_array) {
            for p in pts {
                if let Some(z) = p.as_array().and_then(|a| opt_f64(a.first())) {
                    part_min = part_min.min(z);
                    part_max = part_max.max(z);
                }
            }
        }
    }
    let side_2 = val_f64(
        plan.get("face_allowance_side_2_mm"),
        "face_allowance_side_2_mm",
    )?;
    let slice_min = part_min - side_2;
    let jaw_end = slice_min + grip_mm;
    let band_radius = if jaw_end > part_min + OVERLAP_MM {
        Some(_between(features, part_min, jaw_end, true)?)
    } else {
        None
    };
    let fill_end = jaw_end.max(part_min + OVERLAP_MM);
    let outside = _radius_band(features, part_min, part_min + OVERLAP_MM, "od");
    let back_od_radius = if !outside.is_empty() && band_radius.is_none() {
        let at_min = _radius_band(features, part_min, part_min, "od");
        if !at_min.is_empty() {
            Some(at_min.into_iter().fold(f64::INFINITY, f64::min))
        } else {
            Some(outside.iter().copied().fold(f64::INFINITY, f64::min))
        }
    } else {
        None
    };
    let back_radius = if !outside.is_empty() && band_radius.is_none() {
        outside.into_iter().fold(f64::INFINITY, f64::min) - OVERLAP_MM
    } else {
        bar_radius
    };
    let back_step_z = if let Some(r_od) = back_od_radius {
        let min_step_z = jaw_end + JAW_CLEARANCE_MM;
        let desired = (part_min - BACK_OVERTURN_MM).max(min_step_z);
        if r_od < bar_radius - TOL && desired < part_min - OVERLAP_MM {
            Some(desired)
        } else {
            None
        }
    } else {
        None
    };

    let mut layout = JsonMap::new();
    layout.insert("part_min_mm".to_string(), Value::from(part_min));
    layout.insert("part_max_mm".to_string(), Value::from(part_max));
    layout.insert("length_mm".to_string(), Value::from(part_max - part_min));
    layout.insert("slice_min_mm".to_string(), Value::from(slice_min));
    layout.insert("grip_mm".to_string(), Value::from(grip_mm));
    layout.insert("bar_radius_mm".to_string(), Value::from(bar_radius));
    layout.insert("inner_radius_mm".to_string(), Value::from(inner_radius));
    layout.insert("side_2_mm".to_string(), Value::from(side_2));
    layout.insert("jaw_end_mm".to_string(), Value::from(jaw_end));
    layout.insert(
        "band_radius_mm".to_string(),
        band_radius.map(Value::from).unwrap_or(Value::Null),
    );
    layout.insert("fill_end_mm".to_string(), Value::from(fill_end));
    layout.insert("back_radius_mm".to_string(), Value::from(back_radius));
    layout.insert(
        "back_od_radius_mm".to_string(),
        back_od_radius.map(Value::from).unwrap_or(Value::Null),
    );
    layout.insert(
        "back_step_z_mm".to_string(),
        back_step_z.map(Value::from).unwrap_or(Value::Null),
    );
    Ok(layout)
}

// py: lathe_cam/sawn_blank.py::setup1_holding @ b1a78fec9240
pub fn setup1_holding(
    limits: &JsonMap<String, Value>,
    layout: &JsonMap<String, Value>,
    max_rpm: Option<f64>,
) -> ScResult<(
    Option<JsonMap<String, Value>>,
    Option<&'static str>,
    JsonMap<String, Value>,
)> {
    let blank = limits.get("soft_jaw_blank").and_then(Value::as_object);
    let missing_soft = limits.get("clamp_force_kn").is_none_or(Value::is_null)
        || limits.get("jaw_count").is_none_or(Value::is_null)
        || blank.is_none_or(|b| {
            ["height_mm", "length_mm", "material"]
                .iter()
                .any(|k| b.get(*k).is_none_or(Value::is_null))
        });
    if missing_soft {
        return Ok((None, None, JsonMap::new()));
    }

    let bar_r = val_f64(layout.get("bar_radius_mm"), "bar_radius_mm")?;
    let diameter = 2.0 * bar_r;
    let mut values = JsonMap::new();
    values.insert("grip_diameter_mm".to_string(), Value::from(diameter));
    let soft_ranges = limits
        .get("soft_ranges")
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[]);
    let in_range = soft_ranges.iter().any(|r| {
        let Some(m) = r.as_object() else {
            return false;
        };
        let lo = opt_f64(m.get("min_diameter_mm")).unwrap_or(f64::INFINITY);
        let hi = opt_f64(m.get("max_diameter_mm")).unwrap_or(f64::NEG_INFINITY);
        lo - TOL <= diameter && diameter <= hi + TOL
    });
    if !in_range {
        if !soft_ranges.is_empty() {
            let min_d = soft_ranges
                .iter()
                .filter_map(|r| opt_f64(r.as_object()?.get("min_diameter_mm")))
                .fold(f64::INFINITY, f64::min);
            let max_d = soft_ranges
                .iter()
                .filter_map(|r| opt_f64(r.as_object()?.get("max_diameter_mm")))
                .fold(f64::NEG_INFINITY, f64::max);
            values.insert("min_grip_diameter_mm".to_string(), Value::from(min_d));
            values.insert("max_grip_diameter_mm".to_string(), Value::from(max_d));
        }
        return Ok((None, Some("sawn_slice_grip_diameter_out_of_range"), values));
    }

    let grip_mm = val_f64(layout.get("grip_mm"), "grip_mm")?;
    let inner_r = val_f64(layout.get("inner_radius_mm"), "inner_radius_mm")?;
    let mut surface = JsonMap::new();
    surface.insert("diameter_mm".to_string(), Value::from(diameter));
    surface.insert("available_length_mm".to_string(), Value::from(grip_mm));
    let jaws = soft_jaws(
        &surface,
        Some((inner_r, bar_r)),
        limits,
        Some(grip_mm),
        max_rpm,
    )?
    .ok_or_else(|| ScError::ValueError("soft_jaws returned None".to_string()))?;

    let clamp_kn = val_f64(limits.get("clamp_force_kn"), "clamp_force_kn")?;
    let force = clamp_kn * 1000.0;
    let form = jaws.get("form").and_then(Value::as_str).unwrap_or("");
    let mut capacity = JsonMap::new();
    capacity.insert("clamp_force_kn".to_string(), Value::from(clamp_kn));
    capacity.insert(
        "jaw_count".to_string(),
        limits.get("jaw_count").cloned().unwrap_or(Value::Null),
    );
    capacity.insert("friction".to_string(), Value::from(SOFT_JAW_FRICTION));
    capacity.insert("safety_factor".to_string(), Value::from(GRIP_SAFETY));
    capacity.insert(
        "torque_capacity_nm".to_string(),
        Value::from(sc_py::py_round(
            SOFT_JAW_FRICTION * force * diameter / 2.0 / 1000.0,
            6,
        )),
    );
    capacity.insert(
        "axial_capacity_n".to_string(),
        if form == "stepped" {
            Value::Null
        } else {
            Value::from(sc_py::py_round(SOFT_JAW_FRICTION * force, 6))
        },
    );

    let mut grip = JsonMap::new();
    grip.insert("diameter_mm".to_string(), Value::from(diameter));
    grip.insert(
        "length_mm".to_string(),
        jaws.get("grip_length_mm").cloned().unwrap_or(Value::Null),
    );
    grip.insert("jaw_set".to_string(), Value::String("soft".to_string()));
    grip.insert("surface".to_string(), Value::String("bar".to_string()));
    grip.insert("soft_jaws".to_string(), Value::Object(jaws));
    grip.insert("capacity".to_string(), Value::Object(capacity));
    Ok((Some(grip), None, values))
}

// py: lathe_cam/sawn_blank.py::setup1_fill @ c1c47c89273a
pub fn setup1_fill(layout: &JsonMap<String, Value>) -> ScResult<Vec<(f64, f64)>> {
    let z_s = val_f64(layout.get("slice_min_mm"), "slice_min_mm")?;
    let z_p = val_f64(layout.get("part_min_mm"), "part_min_mm")? + OVERLAP_MM;
    let z_j = val_f64(layout.get("jaw_end_mm"), "jaw_end_mm")?;
    let r_in = val_f64(layout.get("inner_radius_mm"), "inner_radius_mm")?;
    let r_bar = val_f64(layout.get("bar_radius_mm"), "bar_radius_mm")?;
    if let Some(r_band) = opt_f64(layout.get("band_radius_mm")) {
        Ok(vec![
            (z_s, r_in),
            (z_p, r_in),
            (z_p, r_band),
            (z_j, r_band),
            (z_j, r_bar),
            (z_s, r_bar),
        ])
    } else if let (Some(z_step), Some(r_od)) = (
        opt_f64(layout.get("back_step_z_mm")),
        opt_f64(layout.get("back_od_radius_mm")),
    ) {
        let z_0 = val_f64(layout.get("part_min_mm"), "part_min_mm")?;
        let r_b = val_f64(layout.get("back_radius_mm"), "back_radius_mm")?;
        Ok(vec![
            (z_s, r_in),
            (z_p, r_in),
            (z_p, r_b),
            (z_0, r_od),
            (z_step, r_od),
            (z_step, r_bar),
            (z_s, r_bar),
        ])
    } else {
        let z_b = val_f64(layout.get("part_min_mm"), "part_min_mm")?;
        let r_b = val_f64(layout.get("back_radius_mm"), "back_radius_mm")?;
        Ok(vec![
            (z_s, r_in),
            (z_p, r_in),
            (z_p, r_b),
            (z_b, r_b),
            (z_b, r_bar),
            (z_s, r_bar),
        ])
    }
}

// py: lathe_cam/sawn_blank.py::jaw_corner @ 99e7b23d0bb8
pub fn jaw_corner(spec: &JsonMap<String, Value>, layout: &JsonMap<String, Value>) -> bool {
    let Some(corner) = spec.get("points_zr").and_then(Value::as_array) else {
        return false;
    };
    if corner.len() != 3 {
        return false;
    }
    let Some(z1) = corner[1].as_array().and_then(|p| opt_f64(p.first())) else {
        return false;
    };
    if !layout.get("band_radius_mm").is_none_or(Value::is_null) {
        let Some(jaw_end) = opt_f64(layout.get("jaw_end_mm")) else {
            return false;
        };
        return (z1 - jaw_end).abs() <= TOL;
    }
    let Some(back_step_z) = opt_f64(layout.get("back_step_z_mm")) else {
        return false;
    };
    let Some(part_min) = opt_f64(layout.get("part_min_mm")) else {
        return false;
    };
    let Some(radius) = opt_f64(spec.get("radius_mm")) else {
        return false;
    };
    (z1 - back_step_z).abs() <= TOL && part_min - back_step_z >= radius + TOL
}

// py: lathe_cam/sawn_blank.py::jaw_deviation @ 0de069ba5853
pub fn jaw_deviation(row: &JsonMap<String, Value>, layout: &JsonMap<String, Value>) -> bool {
    if row.get("kind").and_then(Value::as_str) != Some("internal_corner_radius") {
        return false;
    }
    let Some(z) = opt_f64(row.get("corner_z_mm")) else {
        return false;
    };
    if !layout.get("band_radius_mm").is_none_or(Value::is_null) {
        let Some(jaw_end) = opt_f64(layout.get("jaw_end_mm")) else {
            return false;
        };
        return (z - jaw_end).abs() <= 1e-4;
    }
    let Some(back_step_z) = opt_f64(layout.get("back_step_z_mm")) else {
        return false;
    };
    let Some(part_min) = opt_f64(layout.get("part_min_mm")) else {
        return false;
    };
    let Some(radius) = opt_f64(row.get("radius_mm")) else {
        return false;
    };
    (z - back_step_z).abs() <= 1e-4 && part_min - back_step_z >= radius + TOL
}

// py: lathe_cam/sawn_blank.py::on_fill @ 32ce68b7d5be
pub fn on_fill(point: (f64, f64), fills: &[Vec<(f64, f64)>]) -> bool {
    let (z, r) = point;
    for fill in fills {
        let n = fill.len();
        for i in 0..n {
            let (z0, r0) = fill[i];
            let (z1, r1) = fill[(i + 1) % n];
            let length = sc_py::py_hypot(z1 - z0, r1 - r0);
            if length <= TOL {
                continue;
            }
            let t =
                (((z - z0) * (z1 - z0) + (r - r0) * (r1 - r0)) / (length * length)).clamp(0.0, 1.0);
            if sc_py::py_hypot(z - (z0 + t * (z1 - z0)), r - (r0 + t * (r1 - r0))) <= 1e-4 {
                return true;
            }
        }
    }
    false
}

// py: lathe_cam/sawn_blank.py::setup2_planning_fill @ 92a4f3c43579
pub fn setup2_planning_fill(
    features: &[JsonMap<String, Value>],
    layout: &JsonMap<String, Value>,
    grip_mm: Option<f64>,
) -> ScResult<Vec<(f64, f64)>> {
    let z1 = val_f64(layout.get("part_max_mm"), "part_max_mm")?;
    let g = match grip_mm {
        Some(v) => v,
        None => val_f64(layout.get("grip_mm"), "grip_mm")?,
    };
    let face = z1 - g;
    let part_min = val_f64(layout.get("part_min_mm"), "part_min_mm")?;
    let z0 = face.min((face - JAW_CLEARANCE_MM).max(part_min));
    let r_band = _between(features, z0, z1, true)?;
    let r_bar = val_f64(layout.get("bar_radius_mm"), "bar_radius_mm")?;
    Ok(vec![(z0, r_band), (z1, r_band), (z1, r_bar), (z0, r_bar)])
}

// py: lathe_cam/sawn_blank.py::stock_surface_ids @ 74f54ae7baa6
pub fn stock_surface_ids(
    features: &[JsonMap<String, Value>],
    layout: &JsonMap<String, Value>,
) -> BTreeSet<String> {
    let mut ids = BTreeSet::new();
    let bar_r = opt_f64(layout.get("bar_radius_mm")).unwrap_or(f64::NAN);
    let slice_min = opt_f64(layout.get("slice_min_mm")).unwrap_or(f64::NAN);
    for feature in features {
        let pts: Vec<(f64, f64)> = feature
            .get("points_zr")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(|p| {
                let a = p.as_array()?;
                Some((opt_f64(a.first())?, opt_f64(a.get(1))?))
            })
            .collect();
        if pts.is_empty() {
            continue;
        }
        let side = feature.get("side").and_then(Value::as_str);
        if side == Some("od") && pts.iter().all(|p| (p.1 - bar_r).abs() <= 1e-4) {
            if let Some(fid) = feature.get("feature_id").and_then(Value::as_str) {
                ids.insert(fid.to_string());
            }
        } else if side == Some("radial_wall") && pts.iter().all(|p| (p.0 - slice_min).abs() <= 1e-4)
        {
            if let Some(fid) = feature.get("feature_id").and_then(Value::as_str) {
                ids.insert(fid.to_string());
            }
        }
    }
    ids
}

// py: lathe_cam/sawn_blank.py::in_setup1_fill @ 80f3e1637c66
pub fn in_setup1_fill(z: f64, r: f64, layout: &JsonMap<String, Value>) -> bool {
    let slice_min = opt_f64(layout.get("slice_min_mm")).unwrap_or(0.0);
    let fill_end = opt_f64(layout.get("fill_end_mm")).unwrap_or(0.0);
    let bar_r = opt_f64(layout.get("bar_radius_mm")).unwrap_or(0.0);
    let part_min = opt_f64(layout.get("part_min_mm")).unwrap_or(0.0);
    let inner_r = opt_f64(layout.get("inner_radius_mm")).unwrap_or(0.0);
    let back_r = opt_f64(layout.get("back_radius_mm")).unwrap_or(0.0);

    if z < slice_min - TOL || z > fill_end + TOL || r > bar_r - TOL {
        return false;
    }
    if z <= part_min - TOL {
        return r >= inner_r - TOL;
    }
    if z <= part_min + OVERLAP_MM + TOL {
        return inner_r - TOL <= r && r <= back_r + TOL;
    }
    opt_f64(layout.get("band_radius_mm")).is_some_and(|br| r >= br - TOL)
}

// py: lathe_cam/sawn_blank.py::setup2_feature @ 0df4ba33875e
pub fn setup2_feature(points: &[(f64, f64)], layout: &JsonMap<String, Value>) -> bool {
    let end = opt_f64(layout.get("fill_end_mm")).unwrap_or(0.0);
    for w in points.windows(2) {
        let (a, b) = (w[0], w[1]);
        if a.0.min(b.0) > end - TOL {
            continue;
        }
        let mid = if (a.0 - b.0).abs() < TOL {
            (a.0, (a.1 + b.1) / 2.0)
        } else {
            let lo = a.0.min(b.0);
            let hi = a.0.max(b.0).min(end);
            let z = (lo + hi) / 2.0;
            (z, a.1 + (b.1 - a.1) * (z - a.0) / (b.0 - a.0))
        };
        if in_setup1_fill(mid.0, mid.1, layout) {
            return true;
        }
    }
    false
}

#[cfg(test)]
mod back_flange_shoulder_tests {
    use super::*;
    use serde_json::json;

    fn od_feat(pts: &[(f64, f64)]) -> JsonMap<String, Value> {
        let arr: Vec<Value> = pts.iter().map(|&(z, r)| json!([z, r])).collect();
        let mut m = JsonMap::new();
        m.insert("side".to_string(), json!("od"));
        m.insert("points_zr".to_string(), Value::Array(arr));
        m
    }

    fn test_saw() -> JsonMap<String, Value> {
        serde_json::from_value(json!({
            "id": "saw-1",
            "method": "saw",
            "kerf_mm": 2.0,
            "min_slice_mm": 10.0,
            "cut_accuracy_mm": 0.5,
            "heat_affected_mm": 0.0
        }))
        .unwrap()
    }

    #[test]
    fn thin_back_flange_steps_down_and_grows_side2_past_jaw_grip() {
        // PT-015201 profile: 1.3 mm thick Ø59.2 back flange at Z=[-7.4,-6.1],
        // stepping down to Ø53.0 neck/body at Z=[-6.1, 0.0].
        let features = vec![
            od_feat(&[(-7.4, 29.6), (-6.1, 29.6)]),
            od_feat(&[(-6.1, 26.5), (0.0, 26.5)]),
        ];
        let saw = test_saw();
        let base = slice_plan((-7.4, 0.0), 2.0, 4.05, &saw, 0.4).unwrap();
        let base_side2 = base["face_allowance_side_2_mm"].as_f64().unwrap();
        assert!(
            grip_hides_back_flange_shoulder(&features, -7.4, -7.4 - base_side2 + 4.05),
            "base sawn slice jaw_end must be flagged as hiding the Ø59.2->Ø53.0 flange shoulder"
        );

        let grown =
            slice_plan_for_features(&features, (-7.4, 0.0), 2.0, 4.05, &saw, 0.4).unwrap();
        let side2 = grown["face_allowance_side_2_mm"].as_f64().unwrap();
        let jaw_end = -7.4 - side2 + 4.05;
        assert!(
            jaw_end < -7.4 - JAW_CLEARANCE_MM + 1e-6,
            "grown side_2={side2} must keep Setup 1 jaw_end={jaw_end} behind part_min (-7.4)"
        );
    }

    #[test]
    fn plain_disc_and_step_up_do_not_grow_slice() {
        let saw = test_saw();

        let plain = vec![od_feat(&[(-7.4, 29.6), (0.0, 29.6)])];
        let base = slice_plan((-7.4, 0.0), 2.0, 4.05, &saw, 0.4).unwrap();
        let plain_plan =
            slice_plan_for_features(&plain, (-7.4, 0.0), 2.0, 4.05, &saw, 0.4).unwrap();
        assert_eq!(plain_plan["slice_length_mm"], base["slice_length_mm"]);
        assert_eq!(
            plain_plan["face_allowance_side_2_mm"],
            base["face_allowance_side_2_mm"]
        );

        // Smaller back OD stepping UP to larger front OD is NOT a back-facing shoulder.
        let step_up = vec![
            od_feat(&[(-7.4, 20.0), (-6.1, 20.0)]),
            od_feat(&[(-6.1, 29.6), (0.0, 29.6)]),
        ];
        let step_up_plan =
            slice_plan_for_features(&step_up, (-7.4, 0.0), 2.0, 4.05, &saw, 0.4).unwrap();
        assert_eq!(step_up_plan["slice_length_mm"], base["slice_length_mm"]);
        assert_eq!(
            step_up_plan["face_allowance_side_2_mm"],
            base["face_allowance_side_2_mm"]
        );
    }
}
