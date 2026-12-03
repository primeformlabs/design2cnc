//! 1:1 Rust port of `backend/app/services/vise_calibration.py` (721 lines, 9 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//! The pydantic model `ViseStationValues` is a struct; `model_validate` does the lax pydantic coercions of its
//! fields (see the `pydantic_*` helpers): any failure is the ValueError (pydantic ValidationError) of Python.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;

pub const FIXED_JAW_DEFAULT: &str = "back";
pub const WORK_OFFSET_CODES: &[&str] = &["G54", "G55", "G56", "G57", "G58", "G59"];
/// Setup → the mill → Vise station values that the placement reads and the station key leaves out.
pub const PLANNING_KEYS: &[&str] = &["min_jaw_contact_percent"];

/// A scale of `_LENGTH_SCALE`: an int (mm, cm, m) or a float (in, inch), as in Python.
#[derive(Clone, Copy)]
enum Scale {
    Int(i64),
    Float(f64),
}

fn length_scale(unit: &str) -> Option<Scale> {
    match unit {
        "mm" => Some(Scale::Int(1)),
        "cm" => Some(Scale::Int(10)),
        "m" => Some(Scale::Int(1000)),
        "in" | "inch" => Some(Scale::Float(25.4)),
        _ => None,
    }
}

/// The error of a pydantic validation (ValidationError is a ValueError).
fn invalid(field: &str) -> ScError {
    ScError::value_error(format!("1 validation error for ViseStationValues\n{field}"))
}

/// Pydantic lax `float | None` (allow_inf_nan=False): None, an int, a float, a bool or a numeric str.
pub fn pydantic_float(value: &Value) -> Result<Option<f64>, ()> {
    let number = match value {
        Value::Null => return Ok(None),
        Value::Bool(b) => {
            if *b {
                1.0
            } else {
                0.0
            }
        }
        Value::Number(n) => n.as_f64().ok_or(())?,
        Value::String(s) => s.trim().parse::<f64>().map_err(|_| ())?,
        _ => return Err(()),
    };
    if number.is_finite() {
        Ok(Some(number))
    } else {
        Err(())
    }
}

/// Pydantic lax `int | None`: None, an int, a float with no fraction, a bool or an integer str.
pub fn pydantic_int(value: &Value) -> Result<Option<i64>, ()> {
    match value {
        Value::Null => Ok(None),
        Value::Bool(b) => Ok(Some(i64::from(*b))),
        Value::Number(n) => {
            if let Some(i) = n.as_i64() {
                return Ok(Some(i));
            }
            let f = n.as_f64().ok_or(())?;
            if f.is_finite() && f.fract() == 0.0 && f.abs() < 9.2e18 {
                Ok(Some(f as i64))
            } else {
                Err(())
            }
        }
        Value::String(s) => s.trim().parse::<i64>().map(Some).map_err(|_| ()),
        _ => Err(()),
    }
}

/// Pydantic `Literal[...] | None`: None or one of the str values (exact).
fn pydantic_literal(value: &Value, allowed: &[&str]) -> Result<Option<String>, ()> {
    match value {
        Value::Null => Ok(None),
        Value::String(s) if allowed.contains(&s.as_str()) => Ok(Some(s.clone())),
        _ => Err(()),
    }
}

/// Pydantic `UUID | None` from a str (the forms of the Rust `uuid` parser that pydantic-core uses: 32 hex digits,
/// the hyphenated form, braced, or `urn:uuid:`), as the lowercase hyphenated `str(UUID)`.
pub fn pydantic_uuid(value: &Value) -> Result<Option<String>, ()> {
    let text = match value {
        Value::Null => return Ok(None),
        Value::String(s) => s.as_str(),
        _ => return Err(()),
    };
    let lower = text.to_ascii_lowercase();
    let body = if let Some(rest) = lower.strip_prefix("urn:uuid:") {
        rest.to_string()
    } else if lower.starts_with('{') && lower.ends_with('}') && lower.len() >= 2 {
        lower[1..lower.len() - 1].to_string()
    } else {
        lower.clone()
    };
    let hex: String = if body.len() == 36 {
        let bytes = body.as_bytes();
        if [8, 13, 18, 23].iter().any(|i| bytes[*i] != b'-') {
            return Err(());
        }
        body.chars().filter(|c| *c != '-').collect()
    } else if body.len() == 32 && (body == lower) {
        body.clone()
    } else {
        return Err(());
    };
    if hex.len() != 32 || !hex.chars().all(|c| c.is_ascii_hexdigit()) {
        return Err(());
    }
    Ok(Some(format!("{}-{}-{}-{}-{}", &hex[0..8], &hex[8..12], &hex[12..16], &hex[16..20], &hex[20..32])))
}

/// Setup → the mill → Vise station (`process_configuration.values.vise_station`). Every value is optional: a
/// missing one is assumed (`station_values`). `extra="ignore"`, `allow_inf_nan=False`.
#[derive(Clone, Debug, Default)]
pub struct ViseStationValues {
    pub vise_item_id: Option<String>,
    /// The T-slot of the vise key, counted from the table front edge (1 = the slot nearest the operator), 1 to 50.
    pub slot: Option<i64>,
    /// The vise centre from the table left edge, along the slot (mm).
    pub x_mm: Option<f64>,
    pub fixed_jaw_side: Option<String>,
    pub stop_side: Option<String>,
    /// The contact height of the work stop above the vise bed (mm), above 0.
    pub stop_height_mm: Option<f64>,
    pub work_offset: Option<String>,
    /// The height of the jaw face that grips, from the jaw top down (mm), above 0.
    pub grip_band_mm: Option<f64>,
    /// The work stop contact face from the vise centre along X (mm), 0 or more.
    pub stop_offset_mm: Option<f64>,
    /// The least share of the fixed jaw width that the part wall touches for the vise zero (%), above 0, up to 100.
    pub min_jaw_contact_percent: Option<f64>,
}

impl ViseStationValues {
    /// `ViseStationValues.model_validate(raw)`: the field coercions, the `Field` limits and the validators.
    pub fn model_validate(raw: &Value) -> ScResult<Self> {
        let map = as_dict(raw).ok_or_else(|| invalid("Input should be a valid dictionary"))?;
        let field = |name: &str| map.get(name).cloned().unwrap_or(Value::Null);
        let plain_float = |name: &str| -> ScResult<Option<f64>> {
            pydantic_float(&Self::_plain(&field(name))).map_err(|_| invalid(name))
        };
        let mut out = Self::default();
        out.vise_item_id = pydantic_uuid(&field("vise_item_id")).map_err(|_| invalid("vise_item_id"))?;
        out.slot = pydantic_int(&Self::_plain(&field("slot"))).map_err(|_| invalid("slot"))?;
        if matches!(out.slot, Some(slot) if !(1..=50).contains(&slot)) {
            return Err(invalid("slot"));
        }
        out.x_mm = Self::_x(plain_float("x_mm")?)?;
        out.fixed_jaw_side = pydantic_literal(&field("fixed_jaw_side"), &["back", "front"]).map_err(|_| invalid("fixed_jaw_side"))?;
        out.stop_side = pydantic_literal(&field("stop_side"), &["left", "right", "none"]).map_err(|_| invalid("stop_side"))?;
        out.stop_height_mm = plain_float("stop_height_mm")?;
        if matches!(out.stop_height_mm, Some(v) if !(v > 0.0)) {
            return Err(invalid("stop_height_mm"));
        }
        out.work_offset = pydantic_literal(&field("work_offset"), WORK_OFFSET_CODES).map_err(|_| invalid("work_offset"))?;
        out.grip_band_mm = plain_float("grip_band_mm")?;
        if matches!(out.grip_band_mm, Some(v) if !(v > 0.0)) {
            return Err(invalid("grip_band_mm"));
        }
        out.stop_offset_mm = plain_float("stop_offset_mm")?;
        if matches!(out.stop_offset_mm, Some(v) if !(v >= 0.0)) {
            return Err(invalid("stop_offset_mm"));
        }
        out.min_jaw_contact_percent = plain_float("min_jaw_contact_percent")?;
        if matches!(out.min_jaw_contact_percent, Some(v) if !(v > 0.0 && v <= 100.0)) {
            return Err(invalid("min_jaw_contact_percent"));
        }
        Ok(out)
    }

    // py: backend/app/services/vise_calibration.py::ViseStationValues._plain @ 5f817eded3df
    /// The `mode="before"` validator of the number fields.
    pub fn _plain(value: &Value) -> Value {
        // py-suspect-ok
        // A Setup number can be stored as {value, unit} (d2o#2139, VM11 t_slots.count); D2O reads both forms.
        _plain_value(value)
    }

    // py: backend/app/services/vise_calibration.py::ViseStationValues._x @ 781d34e41a43
    /// The `x_mm` validator (after the float coercion).
    pub fn _x(value: Option<f64>) -> ScResult<Option<f64>> {
        // py-suspect-ok
        if matches!(value, Some(v) if v < 0.0) {
            return Err(ScError::value_error("The vise centre is a distance from the table left edge: 0 or more."));
        }
        Ok(value)
    }
}

// py: backend/app/services/vise_calibration.py::_digest @ 26a074c2027d
pub fn _digest(value: &Value) -> String {
    // py-suspect-ok
    sc_py::py_sha256_hex(py_json_dumps_canonical(value).as_bytes())
}

// py: backend/app/services/vise_calibration.py::_number @ f67d902e8725
pub fn _number(value: &Value) -> Option<f64> {
    let value = if is_dict(value) { get(value, "value") } else { value };
    if value.is_boolean() {
        return None;
    }
    let number = py_float(value).ok()?;
    if number.is_finite() {
        Some(number)
    } else {
        None
    }
}

// py: backend/app/services/vise_calibration.py::_plain_value @ bd3adf17dfd7
/// A stored Setup value as a plain value: {value, unit} gives its value (the Setup form stores some numbers so).
pub fn _plain_value(value: &Value) -> Value {
    // py-suspect-ok
    match as_dict(value) {
        Some(map) if map.contains_key("value") => map["value"].clone(),
        _ => value.clone(),
    }
}

// py: backend/app/services/vise_calibration.py::_t_slot_key @ c67ba8fe1dc1
/// The T-slot values of the station key, each as a plain value: a stored {value, unit} and the same plain
/// number give the same key, so a Setup save that changes only the form makes no calibration stale (d2o#2139).
pub fn _t_slot_key(t_slots: &Value) -> Value {
    let map = match as_dict(t_slots) {
        Some(map) => map,
        None => return Value::Null,
    };
    let mut found = Dict::new();
    for (key, value) in map {
        let scale = if is_dict(value) {
            let unit = as_dict(value).and_then(|m| m.get("unit")).cloned().unwrap_or_else(|| json!(""));
            length_scale(&sc_py::py_lower(&py_str(&unit)))
        } else {
            None
        };
        let mut value = _plain_value(value);
        if let (Some(scale), Value::Number(n)) = (scale, &value) {
            value = match (scale, n.as_i64()) {
                // int × int stays an int, and round(int, 6) is the int.
                (Scale::Int(s), Some(i)) => Value::from(i * s),
                (Scale::Int(s), None) => num_f(py_round(n.as_f64().unwrap_or(0.0) * s as f64, 6)),
                (Scale::Float(s), _) => num_f(py_round(n.as_f64().unwrap_or(0.0) * s, 6)),
            };
        }
        found.insert(key.clone(), value);
    }
    Value::Object(found)
}

// py: backend/app/services/vise_calibration.py::min_jaw_contact_share @ d18b5c1f128f
/// Setup → the mill → Vise station `min_jaw_contact_percent` as a share (0.15 for 15 %), or None (not recorded,
/// or not more than 0 and up to 100).
pub fn min_jaw_contact_share(values: &Value) -> Option<f64> {
    let raw = get(values, "vise_station");
    let value = if is_dict(raw) { _number(&_plain_value(get(raw, "min_jaw_contact_percent"))) } else { None };
    match value {
        Some(value) if 0.0 < value && value <= 100.0 => Some(value / 100.0),
        _ => None,
    }
}

// py: backend/app/services/vise_calibration.py::station_values @ 025898de4c8f
/// The vise station of a mill from its Setup values (`process_configuration.values`), with the assumed values
/// named in `assumed` and `station_key` (the station values and the T-slot data: another key makes a calibration
/// stale). None: Setup has no vise station for this mill.
pub fn station_values(values: &Value) -> Option<Value> {
    let raw = get(values, "vise_station");
    let map = as_dict(raw)?;
    let filled = |item: &Value| !(item.is_null() || item.as_str() == Some("") || matches!(item, Value::Array(a) if a.is_empty()));
    if !map.values().any(filled) {
        return None;
    }
    // The planning rules are not station values: a bad one never hides the station (`min_jaw_contact_share`).
    let station_raw: Dict =
        map.iter().filter(|(key, _)| !PLANNING_KEYS.contains(&key.as_str())).map(|(k, v)| (k.clone(), v.clone())).collect();
    let parsed = match ViseStationValues::model_validate(&Value::Object(station_raw)) {
        Ok(parsed) => parsed,
        Err(_) => return None,
    };
    let mut assumed: Vec<Value> = vec![];
    let fixed = match parsed.fixed_jaw_side.clone() {
        Some(side) => side,
        None => {
            assumed.push(json!("fixed_jaw_side"));
            FIXED_JAW_DEFAULT.to_string()
        }
    };
    let stop = match parsed.stop_side.clone() {
        Some(side) => side,
        None => {
            assumed.push(json!("stop_side"));
            "none".to_string()
        }
    };
    let offset = match parsed.work_offset.clone() {
        Some(code) => code,
        None => {
            assumed.push(json!("work_offset"));
            "G54".to_string()
        }
    };
    let float = |v: Option<f64>| v.map(num_f).unwrap_or(Value::Null);
    let mut station = json!({
        "vise_item_id": parsed.vise_item_id.clone().map(Value::String).unwrap_or(Value::Null),
        "slot": parsed.slot.map(Value::from).unwrap_or(Value::Null),
        "x_mm": float(parsed.x_mm), "fixed_jaw_side": fixed, "stop_side": stop,
        "stop_height_mm": float(parsed.stop_height_mm), "work_offset": offset, "grip_band_mm": float(parsed.grip_band_mm),
    });
    let key = _digest(&json!({"station": station.clone(), "t_slots": _t_slot_key(get(values, "t_slots"))}));
    let object = station.as_object_mut().unwrap();
    object.insert("station_key".into(), json!(key));
    object.insert("assumed".into(), Value::Array(assumed));
    Some(station)
}

// py: backend/app/services/vise_calibration.py::stop_offset_mm @ d32213f2af33
/// Setup → the mill → Vise station `stop_offset_mm` (the stop face from the vise centre along X), or None.
pub fn stop_offset_mm(values: &Value) -> Option<f64> {
    // py-suspect-ok
    let raw = get(values, "vise_station");
    let value = if is_dict(raw) { _number(&_plain_value(get(raw, "stop_offset_mm"))) } else { None };
    value.filter(|value| *value >= 0.0)
}

/// `tuple(float(height) for height in range(8, 51, 2))`.
pub fn assumed_parallel_heights_mm() -> Vec<f64> {
    (8..51).step_by(2).map(|height| height as f64).collect()
}
/// `tuple(float(height) for height in range(51, 121))`.
pub fn assumed_tall_parallel_heights_mm() -> Vec<f64> {
    (51..121).map(|height| height as f64).collect()
}
pub const PARALLELS_PAIR_TOLERANCE_MM: f64 = 0.005;
pub const VISE_STOP_REPEAT_MM: f64 = 0.01;
pub const ROUND: i32 = 4;

// py: backend/app/services/vise_calibration.py::_r @ e78d8ccbcd16
pub fn _r(value: Option<f64>) -> Option<f64> {
    // py-suspect-ok
    value.map(|value| py_round(value + 0.0, ROUND))
}

// py: backend/app/services/vise_calibration.py::g52_shift @ f17f09c31496
/// The `G52` shift in the vise work offset (G54: X0 the stop face, Y0 the fixed jaw face, Z0 the vise bed) that
/// puts the program zero of the setup on the part: the contact face c of each axis goes to the vise plane, so
/// `G52 X(-c_x) Y(-c_y) Z(P - c_z)` with P the parallels height (0: the part sits on the vise bed). X is None
/// without a stop. `parallels_mm`: Python `float(parallels_mm or 0.0)` (None is 0.0).
pub fn g52_shift(contact: &Value, parallels_mm: Option<f64>) -> Value {
    let coordinate = |axis: &str| -> Option<f64> {
        let item = get(contact, axis);
        if !is_dict(item) {
            None
        } else {
            _number(get(item, "coordinate_mm"))
        }
    };
    let (x, y, z) = (coordinate("x"), coordinate("y"), coordinate("z"));
    let number = |value: Option<f64>| value.map(num_f).unwrap_or(Value::Null);
    json!({
        "x": number(x.and_then(|x| _r(Some(-x)))),
        "y": number(y.and_then(|y| _r(Some(-y)))),
        "z": number(z.and_then(|z| _r(Some(parallels_mm.unwrap_or(0.0) - z)))),
    })
}

// py: backend/app/services/vise_calibration.py::choose_parallels @ 2564e49ea413
/// The parallels under the part: the lowest pair that lifts the seat at least `needed_mm` (the placement's
/// parallels height). `sets`: the parallels items of Inventory (`height_mm`, `item_id`, `pair_tolerance_mm`);
/// without them the typical set (8 to 50 mm in 2 mm steps), assumed, and above it the tall set (51 to 120 mm,
/// `tall`), assumed. 0 or less: the part sits on the vise bed. None: no pair is high enough (the setup keeps the
/// touch datums). `needed_mm`: Python `float(needed_mm or 0.0)` (None is 0.0); `sets`: Python default None.
pub fn choose_parallels(needed_mm: Option<f64>, sets: Option<&[Value]>) -> Option<Value> {
    let need = needed_mm.unwrap_or(0.0);
    if need <= 1e-6 {
        return Some(json!({"height_mm": 0.0, "item_id": Value::Null, "assumed": false, "pair_tolerance_mm": 0.0}));
    }
    let owned: Vec<&Value> =
        sets.unwrap_or(&[]).iter().filter(|item| _number(get(item, "height_mm")).unwrap_or(0.0) > 0.0).collect();
    // (height, item): the height of each choice is its `height_mm` (never None: the owned items have one above 0).
    let choices: Vec<(f64, Value)> = if !owned.is_empty() {
        owned
            .iter()
            .map(|item| {
                let height = _number(get(item, "height_mm")).unwrap();
                let tolerance = _number(get(item, "pair_tolerance_mm")).filter(|v| *v != 0.0).unwrap_or(PARALLELS_PAIR_TOLERANCE_MM);
                (height, json!({"height_mm": num_f(height), "item_id": get(item, "item_id").clone(),
                                "pair_tolerance_mm": num_f(tolerance), "assumed": false}))
            })
            .collect()
    } else {
        assumed_parallel_heights_mm()
            .into_iter()
            .map(|height| {
                (height, json!({"height_mm": num_f(height), "item_id": Value::Null,
                                "pair_tolerance_mm": PARALLELS_PAIR_TOLERANCE_MM, "assumed": true}))
            })
            .collect()
    };
    let fitting: Vec<(f64, Value)> = choices.into_iter().filter(|(height, _)| *height >= need - 1e-6).collect();
    let mut fitting: Vec<Value> = py_sorted_by_key(fitting, |item| PyFloat(item.0), false).into_iter().map(|item| item.1).collect();
    if fitting.is_empty() && owned.is_empty() {
        fitting = assumed_tall_parallel_heights_mm()
            .into_iter()
            .filter(|height| *height >= need - 1e-6)
            .map(|height| {
                json!({"height_mm": num_f(height), "item_id": Value::Null,
                       "pair_tolerance_mm": PARALLELS_PAIR_TOLERANCE_MM, "assumed": true, "tall": true})
            })
            .collect();
    }
    fitting.into_iter().next()
}
