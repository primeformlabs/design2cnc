use sc_py::{BTreeSet, IndexSet, JsonMap, ScError, ScResult, Value};

pub const KEYS: &[&str] = &[
    "headstock_side",
    "turret_position",
    "turning_spindle_direction",
    "insert_faces",
];
pub const DEFAULT_CODE: &str = "M03";
pub const AXIAL_ROLES: &[&str] = &["drill", "center_drill", "pilot_drill", "ream", "tap"];

pub fn allowed_values(key: &str) -> Option<&'static [&'static str]> {
    match key {
        "headstock_side" => Some(&["left", "right"]),
        "turret_position" => Some(&["rear", "front"]),
        "turning_spindle_direction" => Some(&["M03", "M04"]),
        "insert_faces" => Some(&["up", "down"]),
        _ => None,
    }
}

// py: lathe_cam/machine_layout.py::_check @ 85fd11396314
pub fn _check(layout: &Value, name: &str) -> ScResult<()> {
    let Some(map) = layout.as_object() else {
        return Err(ScError::custom(
            "LayoutError",
            format!("{name} must be an object."),
        ));
    };
    let unknown: BTreeSet<&str> = map
        .keys()
        .map(|k| k.as_str())
        .filter(|k| !KEYS.contains(k) && *k != "assumed")
        .collect();
    if !unknown.is_empty() {
        let joined: Vec<&str> = unknown.into_iter().collect();
        return Err(ScError::custom(
            "LayoutError",
            format!("{name} has unknown keys: {}.", joined.join(", ")),
        ));
    }
    for &key in KEYS {
        if let Some(val) = map.get(key) {
            if !val.is_null() {
                let allowed = allowed_values(key).unwrap_or(&[]);
                let ok = val.as_str().map(|s| allowed.contains(&s)).unwrap_or(false);
                if !ok {
                    return Err(ScError::custom(
                        "LayoutError",
                        format!("{name}.{key} must be {}.", allowed.join(" or ")),
                    ));
                }
            }
        }
    }
    if let Some(assumed_val) = map.get("assumed") {
        if !assumed_val.is_null() {
            let Some(arr) = assumed_val.as_array() else {
                return Err(ScError::custom(
                    "LayoutError",
                    format!("{name}.assumed must be a list of layout keys."),
                ));
            };
            let invalid = arr
                .iter()
                .any(|a| !a.as_str().map(|s| KEYS.contains(&s)).unwrap_or(false));
            if invalid {
                return Err(ScError::custom(
                    "LayoutError",
                    format!("{name}.assumed must be a list of layout keys."),
                ));
            }
        }
    }
    Ok(())
}

// py: lathe_cam/machine_layout.py::merge @ 5a82b6af6975
pub fn merge(
    production: Option<&Value>,
    quote: Option<&Value>,
) -> ScResult<Option<JsonMap<String, Value>>> {
    let prod_opt = production.filter(|v| !v.is_null());
    let quote_opt = quote.filter(|v| !v.is_null());
    if prod_opt.is_none() && quote_opt.is_none() {
        return Ok(None);
    }
    if let Some(p) = prod_opt {
        _check(p, "machine.layout")?;
    }
    if let Some(q) = quote_opt {
        _check(q, "options.layout")?;
    }
    let empty = JsonMap::new();
    let prod_map = prod_opt.and_then(|v| v.as_object()).unwrap_or(&empty);
    let quote_map = quote_opt.and_then(|v| v.as_object()).unwrap_or(&empty);

    let prod_assumed: IndexSet<&str> = prod_map
        .get("assumed")
        .and_then(|v| v.as_array())
        .map(|arr| arr.iter().filter_map(|x| x.as_str()).collect())
        .unwrap_or_default();
    let quote_assumed: IndexSet<&str> = quote_map
        .get("assumed")
        .and_then(|v| v.as_array())
        .map(|arr| arr.iter().filter_map(|x| x.as_str()).collect())
        .unwrap_or_default();

    let mut values = JsonMap::new();
    let mut assumed: IndexSet<&str> = IndexSet::new();
    for &key in KEYS {
        if let Some(val) = prod_map.get(key).filter(|v| !v.is_null()) {
            values.insert(key.to_string(), val.clone());
            if prod_assumed.contains(key) {
                assumed.insert(key);
            }
        } else if let Some(val) = quote_map.get(key).filter(|v| !v.is_null()) {
            values.insert(key.to_string(), val.clone());
            if quote_assumed.contains(key) {
                assumed.insert(key);
            }
        }
    }
    let missing: Vec<&str> = KEYS
        .iter()
        .copied()
        .filter(|k| !values.contains_key(*k))
        .collect();
    if !missing.is_empty() {
        return Err(ScError::custom(
            "LayoutError",
            format!(
                "The machine layout has no value for: {}.",
                missing.join(", ")
            ),
        ));
    }
    let mut assumed_sorted: Vec<&str> = assumed.into_iter().collect();
    assumed_sorted.sort_by_key(|k| KEYS.iter().position(|x| x == k).unwrap_or(KEYS.len()));
    let mut out = JsonMap::new();
    out.insert("values".to_string(), Value::Object(values));
    out.insert(
        "assumed".to_string(),
        Value::Array(
            assumed_sorted
                .into_iter()
                .map(|s| Value::String(s.to_string()))
                .collect(),
        ),
    );
    Ok(Some(out))
}

// py: lathe_cam/machine_layout.py::turning_code @ 7fb1d959d15b
pub fn turning_code(headstock: &str, turret: &str, insert: &str) -> &'static str {
    let work_up = (turret == "rear") == (headstock == "left");
    if (insert == "down") == work_up {
        "M03"
    } else {
        "M04"
    }
}

// py: lathe_cam/machine_layout.py::resolve @ 172cdf858e66
pub fn resolve(layout: &JsonMap<String, Value>) -> ScResult<JsonMap<String, Value>> {
    let mut values = layout
        .get("values")
        .and_then(|v| v.as_object())
        .cloned()
        .ok_or_else(|| ScError::KeyError("missing 'values'".to_string()))?;
    let assumed: Vec<String> = layout
        .get("assumed")
        .and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .filter_map(|x| x.as_str().map(|s| s.to_string()))
                .collect()
        })
        .unwrap_or_default();
    let mut derived: Vec<String> = Vec::new();

    let fits = |vals: &JsonMap<String, Value>| -> bool {
        let hs = vals
            .get("headstock_side")
            .and_then(|v| v.as_str())
            .unwrap_or("");
        let tp = vals
            .get("turret_position")
            .and_then(|v| v.as_str())
            .unwrap_or("");
        let ins = vals
            .get("insert_faces")
            .and_then(|v| v.as_str())
            .unwrap_or("");
        let dir = vals
            .get("turning_spindle_direction")
            .and_then(|v| v.as_str())
            .unwrap_or("");
        turning_code(hs, tp, ins) == dir
    };

    if !fits(&values) {
        let priority = [
            "turning_spindle_direction",
            "insert_faces",
            "turret_position",
            "headstock_side",
        ];
        let free: Vec<&str> = priority
            .iter()
            .copied()
            .filter(|k| assumed.iter().any(|a| a == k))
            .collect();
        if free.is_empty() {
            let tp = values
                .get("turret_position")
                .and_then(|v| v.as_str())
                .unwrap_or("");
            let ins = values
                .get("insert_faces")
                .and_then(|v| v.as_str())
                .unwrap_or("");
            let hs = values
                .get("headstock_side")
                .and_then(|v| v.as_str())
                .unwrap_or("");
            let dir = values
                .get("turning_spindle_direction")
                .and_then(|v| v.as_str())
                .unwrap_or("");
            return Err(ScError::custom("LayoutError", format!(
                "The machine layout does not turn the work into the insert rake face: {tp} turret, inserts {ins}, headstock {hs} and {dir}. Correct it in D2O Setup."
            )));
        }
        let key = if free.contains(&"turning_spindle_direction") && free.contains(&"insert_faces") {
            if values
                .get("turning_spindle_direction")
                .and_then(|v| v.as_str())
                != Some(DEFAULT_CODE)
            {
                values.insert(
                    "turning_spindle_direction".to_string(),
                    Value::String(DEFAULT_CODE.to_string()),
                );
                if fits(&values) {
                    let mut out = JsonMap::new();
                    out.insert("values".to_string(), Value::Object(values));
                    out.insert(
                        "assumed".to_string(),
                        Value::Array(assumed.into_iter().map(Value::String).collect()),
                    );
                    out.insert(
                        "derived".to_string(),
                        Value::Array(vec![Value::String("turning_spindle_direction".to_string())]),
                    );
                    return Ok(out);
                }
            }
            "insert_faces"
        } else {
            free[0]
        };

        let cur = values.get(key).and_then(|v| v.as_str()).unwrap_or("");
        let flipped = match (key, cur) {
            ("turning_spindle_direction", "M03") => "M04",
            ("turning_spindle_direction", "M04") => "M03",
            ("insert_faces", "up") => "down",
            ("insert_faces", "down") => "up",
            ("turret_position", "rear") => "front",
            ("turret_position", "front") => "rear",
            ("headstock_side", "left") => "right",
            ("headstock_side", "right") => "left",
            _ => cur,
        };
        values.insert(key.to_string(), Value::String(flipped.to_string()));
        derived.push(key.to_string());
        if !fits(&values) {
            return Err(ScError::AssertionError(
                "resolved layout failed consistency check".to_string(),
            ));
        }
    }

    let mut out = JsonMap::new();
    out.insert("values".to_string(), Value::Object(values));
    out.insert(
        "assumed".to_string(),
        Value::Array(assumed.into_iter().map(Value::String).collect()),
    );
    out.insert(
        "derived".to_string(),
        Value::Array(derived.into_iter().map(Value::String).collect()),
    );
    Ok(out)
}

// py: lathe_cam/machine_layout.py::tool_side @ aef9b73bc624
pub fn tool_side(resolved: &JsonMap<String, Value>) -> &'static str {
    let turret = resolved
        .get("values")
        .and_then(|v| v.as_object())
        .and_then(|m| m.get("turret_position"))
        .and_then(|v| v.as_str());
    if turret == Some("rear") {
        "x_positive"
    } else {
        "x_negative"
    }
}

// py: lathe_cam/machine_layout.py::operation_code @ 4403bbf22aab
pub fn operation_code(role: &str, layout_code: &str) -> String {
    if AXIAL_ROLES.contains(&role) {
        "M03".to_string()
    } else {
        layout_code.to_string()
    }
}
