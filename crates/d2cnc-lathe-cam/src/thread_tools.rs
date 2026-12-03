//! Finite cutter profiles from explicit dimensions, never inventory guesses.
//! Ported 1:1 from `lathe_cam/thread_tools.py`.

use std::f64::consts::PI;

use sc_py::{py_ceil, JsonMap, ScError, ScResult, Value};

pub const DECLARATION_SCHEMA: &str = "thread-tool-declaration/v1";
pub const PROVENANCE: [&str; 4] = [
    "unknown",
    "manufacturer_specification",
    "operator_measurement",
    "assumption",
];
pub const CONFIRMATION: [&str; 2] = ["unconfirmed", "operator_confirmed"];

pub const INSTALLED_FIELDS: [(&str, Option<&str>, &str); 13] = [
    ("tip_flat_mm", Some("mm"), "insert tip flat"),
    ("tip_radius_mm", Some("mm"), "insert tip radius"),
    (
        "profile_kind",
        None,
        "profile definition (flat_tip or round_tip)",
    ),
    ("angle_deg", Some("deg"), "included profile angle"),
    (
        "profile_height_mm",
        Some("mm"),
        "profile height above the tip",
    ),
    (
        "pitch_min_mm",
        Some("mm"),
        "manufacturer-supported minimum pitch",
    ),
    (
        "pitch_max_mm",
        Some("mm"),
        "manufacturer-supported maximum pitch",
    ),
    (
        "tip_to_holder_axial_mm",
        Some("mm"),
        "tip-to-holder axial projection",
    ),
    (
        "tip_to_holder_radial_mm",
        Some("mm"),
        "tip-to-holder radial projection",
    ),
    ("usable_reach_mm", Some("mm"), "usable reach"),
    ("clamped_length_mm", Some("mm"), "clamped length"),
    ("centre_height_mm", Some("mm"), "installed centre height"),
    ("installed_orientation", None, "installed orientation"),
];

pub const DIAGNOSTIC_CONSTRUCTIONS: [&str; 2] = [
    "sampling_shrunk_diagnostic_baseline",
    "declared_development",
];

pub fn physical_inputs() -> Vec<String> {
    let mut items: Vec<String> = INSTALLED_FIELDS
        .iter()
        .map(|(_, _, label)| (*label).to_string())
        .collect();
    items.push("convex holder envelope".to_string());
    items
}

fn val_to_f64(v: &Value) -> ScResult<f64> {
    match v {
        Value::Number(n) => n
            .as_f64()
            .ok_or_else(|| ScError::ValueError("invalid float".to_string())),
        Value::Bool(b) => Ok(if *b { 1.0 } else { 0.0 }),
        Value::String(s) => s
            .trim()
            .parse::<f64>()
            .map_err(|e| ScError::ValueError(format!("could not convert string to float: {e}"))),
        _ => Err(ScError::TypeError(
            "float() argument must be a string or a real number".to_string(),
        )),
    }
}

fn val_to_str(v: &Value) -> String {
    match v {
        Value::String(s) => s.clone(),
        Value::Bool(b) => {
            if *b {
                "True".to_string()
            } else {
                "False".to_string()
            }
        }
        Value::Null => "None".to_string(),
        other => other.to_string(),
    }
}

fn is_null_or_empty_str(v: Option<&Value>) -> bool {
    match v {
        None | Some(Value::Null) => true,
        Some(Value::String(s)) => s.is_empty(),
        _ => false,
    }
}

fn value_is_truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().is_some_and(|x| x != 0.0),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    }
}

// py: lathe_cam/thread_tools.py::resolve_profile @ 9b1977e6db50
pub fn resolve_profile(tool: &Value) -> ScResult<Value> {
    let mut result = tool.clone();
    let Some(map) = result.as_object_mut() else {
        return Ok(result);
    };
    if map.get("profile_kind").and_then(Value::as_str) != Some("round_tip") {
        return Ok(result);
    }
    let radius = map
        .get("tip_radius_mm")
        .ok_or_else(|| ScError::KeyError("tip_radius_mm".to_string()))
        .and_then(val_to_f64)?;
    let height = map
        .get("profile_height_mm")
        .ok_or_else(|| ScError::KeyError("profile_height_mm".to_string()))
        .and_then(val_to_f64)?;
    let error = match map.get("profile_chord_error_mm") {
        Some(v) => val_to_f64(v)?,
        None => 0.001,
    };
    let angle_deg = map
        .get("angle_deg")
        .ok_or_else(|| ScError::KeyError("angle_deg".to_string()))
        .and_then(val_to_f64)?;
    let angle = (angle_deg / 2.0).to_radians();
    if ![radius, height, error, angle].iter().all(|x| x.is_finite())
        || radius <= 0.0
        || !(0.0 < angle && angle < PI / 2.0)
        || !(0.0 < error && error < radius)
    {
        return Err(ScError::ValueError(
            "Invalid measured round-tip dimensions or profile error budget".to_string(),
        ));
    }
    let tangent_r = radius * (1.0 - angle.sin());
    if height <= tangent_r {
        return Err(ScError::ValueError(
            "Round-tip profile height must include both cutting flanks".to_string(),
        ));
    }
    let span = PI - 2.0 * angle;
    let count = 2 * py_ceil(span / (4.0 * (1.0 - error / radius).acos()))?;
    if count > 256 {
        return Err(ScError::ValueError(
            "Round-tip profile error budget exceeds work limit".to_string(),
        ));
    }
    let side = map
        .get("side")
        .ok_or_else(|| ScError::KeyError("side".to_string()))?
        .as_str()
        .unwrap_or("");
    let sign = if side == "external" { 1.0 } else { -1.0 };
    let mut points: Vec<Value> = Vec::with_capacity((count + 3) as usize);
    for i in 0..=count {
        let theta = -PI + angle + span * (i as f64) / (count as f64);
        points.push(Value::Array(vec![
            Value::from(radius * theta.cos()),
            Value::from(sign * (radius + radius * theta.sin())),
        ]));
    }
    let width = radius * angle.cos() + (height - tangent_r) * angle.tan();
    points.push(Value::Array(vec![
        Value::from(width),
        Value::from(sign * height),
    ]));
    points.push(Value::Array(vec![
        Value::from(-width),
        Value::from(sign * height),
    ]));
    map.insert("profile_zr_mm".to_string(), Value::Array(points));
    map.insert(
        "profile_error_mm".to_string(),
        Value::from(radius * (1.0 - (span / (2.0 * (count as f64))).cos())),
    );
    map.insert(
        "profile_source".to_string(),
        Value::String("explicit tip radius, flank angle and profile height".to_string()),
    );
    Ok(result)
}

// py: lathe_cam/thread_tools.py::unknown_quantity @ de6012a8ae5c
pub fn unknown_quantity(unit: Option<&str>) -> JsonMap<String, Value> {
    let mut m = JsonMap::new();
    m.insert("value".to_string(), Value::Null);
    m.insert(
        "unit".to_string(),
        unit.map(|u| Value::String(u.to_string()))
            .unwrap_or(Value::Null),
    );
    m.insert(
        "provenance".to_string(),
        Value::String("unknown".to_string()),
    );
    m.insert(
        "confirmation".to_string(),
        Value::String("unconfirmed".to_string()),
    );
    m.insert("uncertainty".to_string(), Value::Null);
    m.insert("source".to_string(), Value::Null);
    m
}

// py: lathe_cam/thread_tools.py::quantity_from_input @ 9083e839bf70
pub fn quantity_from_input(
    raw: Option<&Value>,
    unit: Option<&str>,
) -> ScResult<JsonMap<String, Value>> {
    // Blank/None stay unknown. Zero is stored only when the operator typed it.
    if is_null_or_empty_str(raw) {
        return Ok(unknown_quantity(unit));
    }
    let raw_val = raw.unwrap();
    if let Some(obj) = raw_val.as_object() {
        let val = obj.get("value");
        let prov_raw = obj
            .get("provenance")
            .and_then(Value::as_str)
            .unwrap_or("unknown");
        if val.is_none_or(Value::is_null) && prov_raw == "unknown" {
            return Ok(unknown_quantity(unit));
        }
        let provenance = if PROVENANCE.contains(&prov_raw) {
            prov_raw
        } else {
            "unknown"
        };
        let conf_raw = obj
            .get("confirmation")
            .and_then(Value::as_str)
            .unwrap_or("unconfirmed");
        let confirmation = if CONFIRMATION.contains(&conf_raw) {
            conf_raw
        } else {
            "unconfirmed"
        };
        if is_null_or_empty_str(val) {
            let eff_unit = unit.or_else(|| obj.get("unit").and_then(Value::as_str));
            return Ok(unknown_quantity(eff_unit));
        }
        if provenance == "unknown" {
            return Err(ScError::ValueError(
                "A numeric tool quantity cannot be stored as provenance unknown".to_string(),
            ));
        }
        if confirmation == "operator_confirmed" && provenance != "operator_measurement" {
            return Err(ScError::ValueError(
                "Only an operator measurement can be operator-confirmed".to_string(),
            ));
        }
        let number = val_to_f64(val.unwrap())?;
        if !number.is_finite() {
            return Err(ScError::ValueError(
                "Tool quantity must be finite or left unknown".to_string(),
            ));
        }
        let unc_raw = obj.get("uncertainty");
        let uncertainty = if !is_null_or_empty_str(unc_raw) {
            let u = val_to_f64(unc_raw.unwrap())?;
            if !u.is_finite() || u < 0.0 {
                return Err(ScError::ValueError(
                    "Tool uncertainty must be a finite non-negative number or unknown".to_string(),
                ));
            }
            Value::from(u)
        } else {
            Value::Null
        };
        let out_unit = obj.get("unit").cloned().unwrap_or_else(|| {
            unit.map(|u| Value::String(u.to_string()))
                .unwrap_or(Value::Null)
        });
        let mut out = JsonMap::new();
        out.insert("value".to_string(), Value::from(number));
        out.insert("unit".to_string(), out_unit);
        out.insert(
            "provenance".to_string(),
            Value::String(provenance.to_string()),
        );
        out.insert(
            "confirmation".to_string(),
            Value::String(confirmation.to_string()),
        );
        out.insert("uncertainty".to_string(), uncertainty);
        out.insert(
            "source".to_string(),
            obj.get("source").cloned().unwrap_or(Value::Null),
        );
        return Ok(out);
    }
    let number = val_to_f64(raw_val)?;
    if !number.is_finite() {
        return Err(ScError::ValueError(
            "Tool quantity must be finite or left unknown".to_string(),
        ));
    }
    let mut out = JsonMap::new();
    out.insert("value".to_string(), Value::from(number));
    out.insert(
        "unit".to_string(),
        unit.map(|u| Value::String(u.to_string()))
            .unwrap_or(Value::Null),
    );
    out.insert(
        "provenance".to_string(),
        Value::String("assumption".to_string()),
    );
    out.insert(
        "confirmation".to_string(),
        Value::String("unconfirmed".to_string()),
    );
    out.insert("uncertainty".to_string(), Value::Null);
    out.insert(
        "source".to_string(),
        Value::String("unlabeled numeric declaration".to_string()),
    );
    Ok(out)
}

// py: lathe_cam/thread_tools.py::empty_installed_declaration @ 91b90e0f5197
pub fn empty_installed_declaration(side: Option<&Value>) -> JsonMap<String, Value> {
    let mut fields = JsonMap::new();
    for (name, unit, _label) in INSTALLED_FIELDS {
        fields.insert(name.to_string(), Value::Object(unknown_quantity(unit)));
    }
    let mut out = JsonMap::new();
    out.insert(
        "schema_version".to_string(),
        Value::String(DECLARATION_SCHEMA.to_string()),
    );
    out.insert("side".to_string(), side.cloned().unwrap_or(Value::Null));
    out.insert("insert_code".to_string(), Value::Null);
    out.insert("holder_sku".to_string(), Value::Null);
    out.insert("assembly_id".to_string(), Value::Null);
    out.insert(
        "basis".to_string(),
        Value::String("declared_inventory_envelope".to_string()),
    );
    out.insert("inventory_approved".to_string(), Value::Bool(false));
    out.insert("physical_evidence".to_string(), Value::Bool(false));
    out.insert(
        "insert_label_establishes_geometry".to_string(),
        Value::Bool(false),
    );
    out.insert("quantities".to_string(), Value::Object(fields));
    out.insert("holder_envelope_zr_mm".to_string(), Value::Null);
    out.insert(
        "scope".to_string(),
        Value::String(
            "Installed insert/holder inputs. Unknown values stay unknown; a catalogue label is not geometry."
                .to_string(),
        ),
    );
    out
}

// py: lathe_cam/thread_tools.py::normalize_installed_declaration @ 585117540325
pub fn normalize_installed_declaration(declaration: &Value) -> ScResult<JsonMap<String, Value>> {
    let Some(decl_map) = declaration.as_object() else {
        return Err(ScError::ValueError(
            "Installed tool declaration must be an object".to_string(),
        ));
    };
    let mut result = empty_installed_declaration(decl_map.get("side"));
    for key in ["insert_code", "holder_sku", "assembly_id", "side"] {
        let val = decl_map.get(key);
        if is_null_or_empty_str(val) {
            result.insert(key.to_string(), Value::Null);
        } else {
            result.insert(key.to_string(), Value::String(val_to_str(val.unwrap())));
        }
    }
    let empty = JsonMap::new();
    let quantities = decl_map
        .get("quantities")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let mut out_quantities = result
        .get("quantities")
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();

    for (name, unit, _label) in INSTALLED_FIELDS {
        let raw = quantities.get(name).or_else(|| decl_map.get(name));
        if matches!(name, "profile_kind" | "installed_orientation") {
            if let Some(obj) = raw.and_then(Value::as_object) {
                let val = obj.get("value");
                if is_null_or_empty_str(val) {
                    out_quantities.insert(name.to_string(), Value::Object(unknown_quantity(unit)));
                    continue;
                }
                let prov_raw = obj
                    .get("provenance")
                    .and_then(Value::as_str)
                    .unwrap_or("assumption");
                let provenance = if !PROVENANCE.contains(&prov_raw) || prov_raw == "unknown" {
                    "assumption"
                } else {
                    prov_raw
                };
                let conf_raw = obj
                    .get("confirmation")
                    .and_then(Value::as_str)
                    .unwrap_or("unconfirmed");
                let confirmation = if CONFIRMATION.contains(&conf_raw) {
                    conf_raw
                } else {
                    "unconfirmed"
                };
                if confirmation == "operator_confirmed" && provenance != "operator_measurement" {
                    return Err(ScError::ValueError(
                        "Only an operator measurement can be operator-confirmed".to_string(),
                    ));
                }
                let mut q = JsonMap::new();
                q.insert("value".to_string(), Value::String(val_to_str(val.unwrap())));
                q.insert(
                    "unit".to_string(),
                    unit.map(|u| Value::String(u.to_string()))
                        .unwrap_or(Value::Null),
                );
                q.insert(
                    "provenance".to_string(),
                    Value::String(provenance.to_string()),
                );
                q.insert(
                    "confirmation".to_string(),
                    Value::String(confirmation.to_string()),
                );
                q.insert("uncertainty".to_string(), Value::Null);
                q.insert(
                    "source".to_string(),
                    obj.get("source").cloned().unwrap_or(Value::Null),
                );
                out_quantities.insert(name.to_string(), Value::Object(q));
            } else if is_null_or_empty_str(raw) {
                out_quantities.insert(name.to_string(), Value::Object(unknown_quantity(unit)));
            } else {
                let prov_key = format!("{name}_provenance");
                let prov_raw = decl_map
                    .get(&prov_key)
                    .and_then(Value::as_str)
                    .unwrap_or("assumption");
                let provenance = if PROVENANCE.contains(&prov_raw) {
                    prov_raw
                } else {
                    "assumption"
                };
                let mut q = JsonMap::new();
                q.insert("value".to_string(), Value::String(val_to_str(raw.unwrap())));
                q.insert(
                    "unit".to_string(),
                    unit.map(|u| Value::String(u.to_string()))
                        .unwrap_or(Value::Null),
                );
                q.insert(
                    "provenance".to_string(),
                    Value::String(provenance.to_string()),
                );
                q.insert(
                    "confirmation".to_string(),
                    Value::String("unconfirmed".to_string()),
                );
                q.insert("uncertainty".to_string(), Value::Null);
                q.insert("source".to_string(), Value::Null);
                out_quantities.insert(name.to_string(), Value::Object(q));
            }
            continue;
        }
        out_quantities.insert(
            name.to_string(),
            Value::Object(quantity_from_input(raw, unit)?),
        );
    }
    result.insert("quantities".to_string(), Value::Object(out_quantities));

    let holder = decl_map
        .get("holder_envelope_zr_mm")
        .or_else(|| decl_map.get("holder_zr_mm"));
    let holder_val = match holder {
        None | Some(Value::Null) => Value::Null,
        Some(Value::String(s)) if s.is_empty() => Value::Null,
        Some(Value::Array(a)) if a.is_empty() => Value::Null,
        Some(other) => other.clone(),
    };
    result.insert("holder_envelope_zr_mm".to_string(), holder_val);
    if let Some(insert_code) = result.get("insert_code").and_then(Value::as_str) {
        if !insert_code.is_empty() {
            let note = format!(
                "{insert_code} is a catalogue designation, not installed tip, height, reach or orientation."
            );
            result.insert(
                "insert_label_establishes_geometry".to_string(),
                Value::Bool(false),
            );
            result.insert("label_note".to_string(), Value::String(note));
        }
    }
    Ok(result)
}

// py: lathe_cam/thread_tools.py::_known @ ac7e94c796a1
pub fn _known(quantity: Option<&JsonMap<String, Value>>) -> bool {
    let Some(q) = quantity else {
        return false;
    };
    !is_null_or_empty_str(q.get("value"))
}

// py: lathe_cam/thread_tools.py::missing_physical_inputs @ 3449a3b72291
pub fn missing_physical_inputs(declaration: &Value) -> ScResult<Vec<String>> {
    let norm = normalize_installed_declaration(declaration)?;
    let empty = JsonMap::new();
    let q = norm
        .get("quantities")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let get_q = |name: &str| q.get(name).and_then(Value::as_object);
    let mut missing = Vec::new();
    let pk = get_q("profile_kind");
    let kind = if _known(pk) {
        pk.and_then(|m| m.get("value")).and_then(Value::as_str)
    } else {
        None
    };
    if kind == Some("round_tip") {
        if !_known(get_q("tip_radius_mm")) {
            missing.push("insert tip radius".to_string());
        }
    } else if kind == Some("flat_tip") {
        if !_known(get_q("tip_flat_mm")) {
            missing.push("insert tip flat".to_string());
        }
    } else {
        if !(_known(get_q("tip_flat_mm")) || _known(get_q("tip_radius_mm"))) {
            missing.push("insert tip flat or tip radius with profile kind".to_string());
        }
        if !_known(pk) {
            missing.push("profile definition (flat_tip or round_tip)".to_string());
        }
    }
    for (name, label) in [
        ("angle_deg", "included profile angle"),
        ("profile_height_mm", "profile height above the tip"),
        ("pitch_min_mm", "manufacturer-supported minimum pitch"),
        ("pitch_max_mm", "manufacturer-supported maximum pitch"),
        ("tip_to_holder_axial_mm", "tip-to-holder axial projection"),
        ("tip_to_holder_radial_mm", "tip-to-holder radial projection"),
        ("usable_reach_mm", "usable reach"),
        ("clamped_length_mm", "clamped length"),
        ("centre_height_mm", "installed centre height"),
        ("installed_orientation", "installed orientation"),
    ] {
        if !_known(get_q(name)) {
            missing.push(label.to_string());
        }
    }
    if !norm
        .get("holder_envelope_zr_mm")
        .is_some_and(value_is_truthy)
    {
        missing.push("convex holder envelope".to_string());
    }
    Ok(missing)
}

// py: lathe_cam/thread_tools.py::physical_readiness @ 2dd65f0e19f4
pub fn physical_readiness(tool: Option<&Value>) -> ScResult<JsonMap<String, Value>> {
    let empty_obj = Value::Object(JsonMap::new());
    let tool_val = tool.filter(|v| value_is_truthy(v)).unwrap_or(&empty_obj);
    let empty_map = JsonMap::new();
    let tool_map = tool_val.as_object().unwrap_or(&empty_map);
    let construction = tool_map.get("construction").cloned().unwrap_or(Value::Null);
    let basis = tool_map.get("basis").cloned().unwrap_or(Value::Null);
    let diagnostic = basis.as_str() == Some("synthetic_geometry_tool")
        || construction
            .as_str()
            .is_some_and(|c| DIAGNOSTIC_CONSTRUCTIONS.contains(&c));
    let declaration = tool_map
        .get("installed_declaration")
        .filter(|v| value_is_truthy(v))
        .unwrap_or(tool_val);
    let missing = if diagnostic {
        physical_inputs()
    } else {
        missing_physical_inputs(declaration)?
    };
    let mut confirmed = false;
    if !diagnostic {
        let norm = normalize_installed_declaration(declaration)?;
        let quantities = norm
            .get("quantities")
            .and_then(Value::as_object)
            .unwrap_or(&empty_map);
        let fallback = unknown_quantity(None);
        confirmed = missing.is_empty()
            && INSTALLED_FIELDS.iter().all(|(name, _, _)| {
                let q = quantities
                    .get(*name)
                    .and_then(Value::as_object)
                    .unwrap_or(&fallback);
                if !_known(Some(q)) {
                    return true;
                }
                q.get("provenance").and_then(Value::as_str) == Some("operator_measurement")
                    && q.get("confirmation").and_then(Value::as_str) == Some("operator_confirmed")
            });
    }
    let polygon = tool_map.get("profile_zr_mm").is_some_and(value_is_truthy)
        && tool_map.get("holder_zr_mm").is_some_and(value_is_truthy);

    let mut out = JsonMap::new();
    out.insert(
        "role".to_string(),
        Value::String(if diagnostic {
            "geometry_only_diagnostic".to_string()
        } else {
            "declared_installed_envelope".to_string()
        }),
    );
    out.insert("physical_evidence".to_string(), Value::Bool(false));
    out.insert(
        "geometry_simulation_allowed".to_string(),
        Value::Bool(polygon),
    );
    out.insert("physical_release_allowed".to_string(), Value::Bool(false));
    out.insert("inventory_approved".to_string(), Value::Bool(false));
    out.insert(
        "insert_label_establishes_geometry".to_string(),
        Value::Bool(false),
    );
    out.insert("construction".to_string(), construction);
    out.insert("basis".to_string(), basis);
    out.insert(
        "missing_physical_inputs".to_string(),
        Value::Array(missing.into_iter().map(Value::String).collect()),
    );
    out.insert(
        "operator_measurements_confirmed".to_string(),
        Value::Bool(confirmed),
    );
    out.insert(
        "scope".to_string(),
        Value::String(if diagnostic {
            "Diagnostic/development cutter; not confirmed installed tooling.".to_string()
        } else {
            "Declared inventory envelope. A catalogue label does not establish installed geometry."
                .to_string()
        }),
    );
    Ok(out)
}

// py: lathe_cam/thread_tools.py::operator_input_checklist @ 72a9740568e2
pub fn operator_input_checklist() -> JsonMap<String, Value> {
    let make_item = |id: &str, need: &str| {
        let mut m = JsonMap::new();
        m.insert("id".to_string(), Value::String(id.to_string()));
        m.insert("need".to_string(), Value::String(need.to_string()));
        Value::Object(m)
    };
    let mut out = JsonMap::new();
    out.insert(
        "catalogue_label_is_not_geometry".to_string(),
        Value::Bool(true),
    );
    out.insert(
        "insert_code_example_not_a_fill".to_string(),
        Value::String("16ER-AG60".to_string()),
    );
    out.insert(
        "holder_sku_example_not_a_fill".to_string(),
        Value::String("SER-2525-M16".to_string()),
    );
    out.insert(
        "manufacturer_specifications".to_string(),
        Value::Array(vec![
            make_item(
                "profile_kind",
                "Insert profile definition: flat tip or radius, with the applicable drawing/ISO identity",
            ),
            make_item(
                "tip_flat_or_radius",
                "Manufacturer tip flat or tip radius from the insert drawing, with units",
            ),
            make_item("angle_deg", "Included profile angle from the insert drawing"),
            make_item(
                "profile_height_mm",
                "Profile height above the tip from the insert drawing",
            ),
            make_item(
                "pitch_range_mm",
                "Manufacturer-supported pitch range for that insert/holder pairing",
            ),
            make_item(
                "tip_to_holder_projection",
                "Catalogue tip-to-holder axial and radial projection / overhang",
            ),
            make_item(
                "usable_reach_and_clamped_length",
                "Catalogue usable reach and clamped length",
            ),
        ]),
    );
    out.insert(
        "operator_measurements".to_string(),
        Value::Array(vec![
            make_item(
                "installed_tip",
                "Installed tip flat or radius as seated in this holder, with uncertainty",
            ),
            make_item(
                "centre_height_mm",
                "Measured spindle centre height of the installed tip",
            ),
            make_item(
                "installed_orientation",
                "Installed orientation of the insert/holder on the turret",
            ),
            make_item(
                "clamped_length_mm",
                "As-clamped stick-out / clamped length on this turret station",
            ),
            make_item(
                "usable_reach_mm",
                "Usable reach after this clamp, shim and turret interference",
            ),
            make_item(
                "tip_to_holder_installed",
                "Installed tip-to-holder axial and radial projection",
            ),
            make_item(
                "holder_envelope_zr_mm",
                "Convex holder envelope in ZR from the cutting tip, including clamp and shim",
            ),
        ]),
    );
    out.insert(
        "reference_views".to_string(),
        Value::Array(vec![
            Value::String(
                "Insert drawing: tip geometry, profile angle, height, and supported pitch range"
                    .to_string(),
            ),
            Value::String(
                "Holder drawing: SER-class projection, reach, clamp length and shank".to_string(),
            ),
            Value::String(
                "Photograph or sketch of the seated insert showing orientation and shim"
                    .to_string(),
            ),
            Value::String(
                "Centre-height check against the spindle axis (clock/height gauge or equivalent)"
                    .to_string(),
            ),
            Value::String(
                "Turret-station photograph showing clamped length and clearance to adjacent stations"
                    .to_string(),
            ),
        ]),
    );
    out.insert(
        "confirmation_rule".to_string(),
        Value::String(
            "Only an operator measurement can be operator-confirmed. Manufacturer figures stay manufacturer_specification. Blank stays unknown."
                .to_string(),
        ),
    );
    out
}

// py: lathe_cam/thread_tools.py::parse_threading_setup @ 3a36e4c91db5
pub fn parse_threading_setup(value: &Value) -> ScResult<Value> {
    let Some(map) = value.as_object() else {
        return Err(ScError::ValueError(
            "Thread tools must be an object keyed by region ID".to_string(),
        ));
    };
    if map.get("invalid_input").is_some_and(value_is_truthy) {
        return Ok(value.clone());
    }
    let schema_version = map
        .get("schema_version")
        .cloned()
        .unwrap_or_else(|| Value::String(DECLARATION_SCHEMA.to_string()));
    let empty = JsonMap::new();
    let by_side_in = map
        .get("by_side")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let mut by_side_out = JsonMap::new();
    for side in ["external", "internal"] {
        let blob = by_side_in.get(side).or_else(|| map.get(side));
        if let Some(blob_val) = blob.filter(|v| value_is_truthy(v)) {
            let mut merged = blob_val.as_object().cloned().ok_or_else(|| {
                ScError::ValueError("Installed tool declaration must be an object".to_string())
            })?;
            merged.insert("side".to_string(), Value::String(side.to_string()));
            let normalized = normalize_installed_declaration(&Value::Object(merged))?;
            by_side_out.insert(side.to_string(), Value::Object(normalized));
        }
    }
    let skip = [
        "schema_version",
        "by_side",
        "external",
        "internal",
        "invalid_input",
    ];
    let mut regions_out = JsonMap::new();
    for (key, blob) in map {
        if skip.contains(&key.as_str()) || !blob.is_object() {
            continue;
        }
        regions_out.insert(key.clone(), blob.clone());
    }
    let mut result = JsonMap::new();
    result.insert("schema_version".to_string(), schema_version);
    result.insert("by_side".to_string(), Value::Object(by_side_out));
    result.insert("regions".to_string(), Value::Object(regions_out));
    Ok(Value::Object(result))
}

// py: lathe_cam/thread_tools.py::lookup_thread_declaration @ 20220568823c
pub fn lookup_thread_declaration(
    declarations: Option<&Value>,
    region_id: &str,
    side: &str,
) -> ScResult<Option<Value>> {
    let Some(decl_val) = declarations else {
        return Ok(None);
    };
    let Some(decl_map) = decl_val.as_object() else {
        return Ok(None);
    };
    if decl_map.get("invalid_input").is_some_and(value_is_truthy) {
        return Ok(None);
    }
    if let Some(blob) = decl_map.get(region_id).and_then(Value::as_object) {
        if blob.get("profile_zr_mm").is_some_and(value_is_truthy) {
            return Ok(Some(Value::Object(blob.clone())));
        }
    }
    let parsed = parse_threading_setup(decl_val)?;
    if let Some(regions) = parsed.get("regions").and_then(Value::as_object) {
        if let Some(found) = regions.get(region_id) {
            return Ok(Some(found.clone()));
        }
    }
    Ok(parsed
        .get("by_side")
        .and_then(Value::as_object)
        .and_then(|bs| bs.get(side))
        .cloned())
}
