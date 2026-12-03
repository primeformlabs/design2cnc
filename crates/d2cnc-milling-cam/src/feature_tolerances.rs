//! 1:1 Rust port of `backend/app/services/feature_tolerances.py` (842 lines, 6 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;

/// `feature_tolerance_binding.STALE_PREFIX` (private copy: not in the scope).
pub const STALE_PREFIX: &str = "stale:";

/// `tolerance_capability.LASER, BENDING, TURNING, MILLING, SURFACE_GRINDING = TOLERANCE_PROCESSES`
/// (`models.tolerance_capability.TOLERANCE_PROCESSES`).
pub const LASER: &str = "laser_cutting";
pub const BENDING: &str = "bending";
pub const TURNING: &str = "cnc_turning";
pub const MILLING: &str = "cnc_milling";
pub const SURFACE_GRINDING: &str = "surface_grinding";

pub const GENERAL_KEY: &str = "feature_tolerance_general";
pub const GENERAL_CLASSES: &[&str] = &["f", "m", "c", "v"];
/// The customer names of the ISO 2768-1 classes: customer text never names the standard (Rajesh, 2026-10-22).
pub const GENERAL_CLASS_NAMES: &[(&str, &str)] = &[("f", "Fine"), ("m", "Standard"), ("c", "Coarse"), ("v", "Very coarse")];
pub const AFTER_COATING_FIELD: &str = "after_coating";
/// `ISO_2768_LINEAR`: (low, high, {class: ± mm or None}) with the classes f, m, c, v.
pub const ISO_2768_LINEAR: &[(f64, f64, [Option<f64>; 4])] = &[
    (0.5, 3.0, [Some(0.05), Some(0.1), Some(0.2), None]),
    (3.0, 6.0, [Some(0.05), Some(0.1), Some(0.3), Some(0.5)]),
    (6.0, 30.0, [Some(0.1), Some(0.2), Some(0.5), Some(1.0)]),
    (30.0, 120.0, [Some(0.15), Some(0.3), Some(0.8), Some(1.5)]),
    (120.0, 400.0, [Some(0.2), Some(0.5), Some(1.2), Some(2.5)]),
    (400.0, 1000.0, [Some(0.3), Some(0.8), Some(2.0), Some(4.0)]),
    (1000.0, 2000.0, [Some(0.5), Some(1.2), Some(3.0), Some(6.0)]),
    (2000.0, 4000.0, [None, Some(2.0), Some(4.0), Some(8.0)]),
];
pub const SHEET_PROCESSES: &[&str] = &["sheet_metal", "laser_cutting", "bending"];
pub const NODE_PROCESS: &[(&str, &str)] = &[
    ("sheet_metal", LASER), ("laser_cutting", LASER), ("laser", LASER), ("bending", BENDING),
    ("cnc_turning", TURNING), ("turning", TURNING), ("turn_mill", TURNING),
    ("cnc_milling", MILLING), ("milling", MILLING),
];

// py: backend/app/services/feature_tolerances.py::general_tolerance_words @ 7ed15ac1f132
/// A general tolerance as the screens and the inspection plans show it (d2o#2127): "Standard ± 0.3 mm", never the
/// standard's name or class letter. `cls`: Python `str(cls or "m")` (None is "m"); `band_mm`: Python default None.
pub fn general_tolerance_words(cls: Option<&str>, band_mm: Option<f64>) -> String {
    // py-suspect-ok
    let key = match cls {
        Some(text) if !text.is_empty() => text,
        _ => "m",
    };
    let name = GENERAL_CLASS_NAMES.iter().find(|(class, _)| *class == key).map(|(_, name)| *name).unwrap_or("Standard");
    match band_mm {
        Some(band) => format!("{name} ± {} mm", fmt_g(band)),
        None => format!("{name} general tolerance"),
    }
}

// py: backend/app/services/feature_tolerances.py::active_answers @ 6d39c55133ac
/// The answers that D2O uses: not stale, and bound to a question of the current block.
pub fn active_answers(config: &Value, block: &Value) -> JsonMap<String, Value> {
    let questions = questions_by_id(block);
    let mut result = JsonMap::new();
    for (key, entry) in answers_of(Some(config)) {
        let question = questions.get(&key);
        if truthy(get(&entry, "stale")) || key.starts_with(STALE_PREFIX) || question.is_none() {
            continue;
        }
        let question = question.unwrap();
        if py_str(or(get(question, "feature_id"), &json!(""))) != py_str(or(get(&entry, "feature_id"), &json!(""))) {
            continue;
        }
        result.insert(key, entry);
    }
    result
}

/// `ANSWERS_KEY`.
pub const ANSWERS_KEY: &str = "feature_tolerances";

// py: backend/app/services/feature_tolerances.py::answers_of @ 8a9f69553bc0
pub fn answers_of(config: Option<&Value>) -> Dict {
    let answers = get(config.unwrap_or(&NONE), ANSWERS_KEY);
    match answers {
        Value::Object(map) => map.iter().filter(|(_, v)| is_dict(v)).map(|(k, v)| (k.clone(), v.clone())).collect(),
        _ => Dict::new(),
    } // py-suspect-ok
}

// py: backend/app/services/feature_tolerances.py::block_for_node @ e5bdfae565b3
/// The tolerance block of the part's classifier record (None: `Value::Null`).
pub fn block_for_node(geometry: &Value, node_id: &str) -> ScResult<Value> {
    // py-suspect-ok
    // `geometry or {}`: a borrow (no copy of the body document).
    let empty = json!({});
    let geometry = if truthy(geometry) { geometry } else { &empty };
    Ok(block_of(crate::step_sorter_parts::step_sorter_for_node(geometry, node_id, None).unwrap_or(&NONE)))
}

// py: backend/app/services/feature_tolerances.py::block_of @ 09448dd6bf14
/// The tolerance block of a classifier record; None (`Value::Null`) when the result has none.
pub fn block_of(record: &Value) -> Value {
    if !is_dict(record) {
        return Value::Null;
    }
    let mut block = get(record, "tolerances");
    if !is_dict(block) {
        block = if is_dict(get(record, "classification")) { get(get(record, "classification"), "tolerances") } else { &NONE };
    }
    if is_dict(block) {
        block.clone()
    } else {
        Value::Null
    }
}

/// `{str(item["id"]): dict(item) for item in (block or {}).get(name) or [] if is a dict and item.get("id")}`.
fn items_by_id(block: &Value, name: &str) -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    for item in items_if_list(get(block, name)) {
        if is_dict(item) && truthy(get(item, "id")) {
            out.insert(py_str(get(item, "id")), item.clone());
        }
    }
    out
}

// py: backend/app/services/feature_tolerances.py::features_by_id @ 0b18824c1b03
pub fn features_by_id(block: &Value) -> JsonMap<String, Value> {
    // py-suspect-ok
    items_by_id(block, "features")
}

// py: backend/app/services/feature_tolerances.py::questions_by_id @ af8c387c13d5
pub fn questions_by_id(block: &Value) -> JsonMap<String, Value> {
    // py-suspect-ok
    items_by_id(block, "questions")
}

// py: backend/app/services/feature_tolerances.py::file_general_class @ 6ecf08cf8880
/// The ISO 2768 class of the classifier block: the file's PMI class, else m. `block`: None is `Value::Null`.
pub fn file_general_class(block: &Value) -> String {
    let general = get(block, "general");
    let general = if is_dict(general) { general } else { &NONE };
    let raw = get(general, "class");
    let value = if truthy(raw) { py_str(raw) } else { "m".to_string() };
    let value = value.trim().to_lowercase();
    if GENERAL_CLASSES.contains(&value.as_str()) {
        value
    } else {
        "m".to_string()
    }
}

// py: backend/app/services/feature_tolerances.py::customer_general_class @ a47a6036e9ae
/// `config`: None is `Value::Null`.
pub fn customer_general_class(config: &Value) -> Option<String> {
    // py-suspect-ok
    let value = get(config, GENERAL_KEY);
    let value = if is_dict(value) { get(value, "class") } else { &NONE };
    value.as_str().filter(|text| GENERAL_CLASSES.contains(text)).map(str::to_string)
}

// py: backend/app/services/feature_tolerances.py::general_class @ aa33aed334bc
/// The ISO 2768 class for unanswered features and general answers: the customer's class (#207), else the file's
/// PMI class, else m. `block` and `config` (Python default None): None is `Value::Null`.
pub fn general_class(block: &Value, config: &Value) -> String {
    // py-suspect-ok
    customer_general_class(config).unwrap_or_else(|| file_general_class(block))
}

// py: backend/app/services/feature_tolerances.py::size_after_coating @ a348e8033dc3
/// `entry`: None is `Value::Null`.
pub fn size_after_coating(entry: &Value) -> bool {
    // py-suspect-ok
    let spec = get(entry, "spec");
    is_dict(spec) && *get(spec, AFTER_COATING_FIELD) == Value::Bool(true)
}

// py: backend/app/services/feature_tolerances.py::node_processes @ 33ef156f2080
/// The tolerance processes of a part: its process and the enabled steps of its route.
pub fn node_processes(config: &Value) -> ScResult<Vec<String>> {
    let mut names: Vec<&Value> = vec![get(config, "process")];
    for item in items_if_list(get(config, "process_route")) {
        if is_dict(item) && *get(item, "enabled") != Value::Bool(false) {
            names.push(get(item, "process"));
        }
    }
    let mut result: Vec<String> = Vec::new();
    for name in names {
        let text = if truthy(name) { py_str(name) } else { String::new() };
        let text = text.trim().to_lowercase();
        if let Some((_, process)) = NODE_PROCESS.iter().find(|(key, _)| *key == text) {
            if !result.iter().any(|item| item == process) {
                result.push(process.to_string());
            }
        }
    }
    let process = get(config, "process");
    let process_text = if truthy(process) { py_str(process) } else { String::new() };
    if SHEET_PROCESSES.contains(&process_text.as_str()) {
        let bend_count = get(config, "bend_count");
        let bends = if truthy(bend_count) { py_int_of(bend_count)? } else { 0 };
        if bends > 0 && get_str(config, "operation_mode") != Some("cut_only") && !result.iter().any(|item| item == BENDING) {
            result.push(BENDING.to_string());
        }
    }
    Ok(result)
}

// py: backend/app/services/feature_tolerances.py::_hole_like @ 834741c4e7bf
pub fn _hole_like(feature_kind: &Value) -> bool {
    // py-suspect-ok
    let text = if truthy(feature_kind) { py_str(feature_kind).to_lowercase() } else { String::new() };
    ["hole", "bore", "recess", "pocket", "cutout", "internal"].iter().any(|word| text.contains(word))
}

/// `ISO_2768_ANGLE_DEG`: ± degrees of the classes f, m, c, v without a leg length (the 10-50 mm band).
pub const ISO_2768_ANGLE_DEG: [f64; 4] = [0.5, 0.5, 1.0, 2.0];
/// `ISO_2768_ANGLE_BY_LEG`: (shorter leg up to and including, ± degrees of f, m, c, v).
pub const ISO_2768_ANGLE_BY_LEG: &[(f64, [f64; 4])] = &[
    (10.0, [1.0, 1.0, 1.5, 3.0]),
    (50.0, [0.5, 0.5, 1.0, 2.0]),
    (120.0, [20.0 / 60.0, 20.0 / 60.0, 0.5, 1.0]),
    (400.0, [10.0 / 60.0, 10.0 / 60.0, 0.25, 0.5]),
    (f64::INFINITY, [5.0 / 60.0, 5.0 / 60.0, 10.0 / 60.0, 20.0 / 60.0]),
];

// py: backend/app/services/feature_tolerances.py::iso_2768_angle_deg @ cf347433e668
/// ISO 2768-1 angular tolerance for the shorter leg; the 10-50 mm band without a leg length. An unknown class is the
/// Python KeyError.
pub fn iso_2768_angle_deg(shorter_leg_mm: Option<f64>, cls: &str) -> ScResult<f64> {
    let index = GENERAL_CLASSES
        .iter()
        .position(|class| *class == cls)
        .ok_or_else(|| ScError::KeyError(py_repr(&json!(cls))))?;
    let leg = match shorter_leg_mm {
        Some(leg) if leg.is_finite() && leg > 0.0 => leg,
        _ => return Ok(ISO_2768_ANGLE_DEG[index]),
    };
    Ok(ISO_2768_ANGLE_BY_LEG.iter().find(|(limit, _)| leg <= *limit).map(|(_, values)| values[index]).unwrap_or(f64::NAN))
}

// py: backend/app/services/feature_tolerances.py::iso_2768_linear_mm @ fc96b2925ace
/// `nominal`: None is None. `cls`: a class letter; another letter gives None (`values.get(cls)`).
pub fn iso_2768_linear_mm(nominal: Option<f64>, cls: &str) -> Option<f64> {
    let nominal = nominal?;
    let size = nominal.abs();
    if size < ISO_2768_LINEAR[0].0 {
        return None;
    }
    let index = GENERAL_CLASSES.iter().position(|class| *class == cls);
    for (_low, high, values) in ISO_2768_LINEAR {
        if size <= *high {
            return index.and_then(|index| values[index]);
        }
    }
    None
}

// py: backend/app/services/feature_tolerances.py::_coating @ 29f843304153
pub fn _coating(config: &Value) -> Option<Value> {
    // py-suspect-ok
    let raw = get(config, "surface_treatment");
    let text = if truthy(raw) { py_str(raw) } else { String::new() };
    if text.to_lowercase().replace(' ', "_") != "powder_coating" {
        return None;
    }
    Some(json!({"kind": "powder_coating", "finish": get(config, "powder_coating_finish_type")}))
}

// py: backend/app/services/feature_tolerances.py::part_size_mm @ c9635e5afaae
/// The part's box sides (mm, largest first): its own measured box, else the box of a one-part body.
/// `geometry`: None is `Value::Null`; `body_bbox`: Python default None.
pub fn part_size_mm(geometry: &Value, node_id: &str, body_bbox: Option<&Value>) -> Option<Vec<f64>> {
    let empty = json!({});
    let geometry = if truthy(geometry) { geometry } else { &empty };
    let mut found = crate::cutting_data_model::server_piece_box(geometry, node_id);
    if found.is_none() && crate::step_sorter_parts::piece_count(geometry) <= 1 {
        let own = get(geometry, "bounding_box");
        found = Some(if truthy(own) { own.clone() } else { body_bbox.cloned().unwrap_or(Value::Null) });
    }
    let found = found?;
    if !is_dict(&found) {
        return None;
    }
    let mut sides: Vec<f64> = Vec::new();
    for key in ["width", "height", "depth"] {
        let value = get(&found, key);
        let number = match value {
            Value::Number(number) => number.as_f64().unwrap_or(f64::NAN),
            _ => return None,
        };
        if !number.is_finite() || number <= 0.0 {
            return None;
        }
        sides.push(py_round(number, 4));
    }
    Some(py_sorted_by_key(sides, |side| PyFloat(*side), true))
}

// --- capability (the grinding tolerance recheck, #828) --------------------------------------------------

pub const REVIEW_KEY: &str = "tolerance_review_needed";
pub const CHECK_KEY: &str = "feature_tolerance_check_key";
/// Keys derived from the answers: removed when the part has no answers.
pub const DERIVED_KEYS: &[&str] = &[ANSWERS_KEY, REVIEW_KEY, CHECK_KEY];
pub const CONSUMER_PROCESS: &[(&str, &str)] =
    &[("lathe_cam", TURNING), ("press_brake", BENDING), ("laser", LASER), ("vmc", MILLING)];
/// The consumers whose plan key a tolerance answer changes (contract section 2).
pub const PRESS_BRAKE_ASPECTS: &[&str] = &["bend_angle", "flange_length"];
pub const REVIEW_STATUSES: &[&str] = &["not_supported", "outsource"];
/// The lathe CAM result of an answer (#87): written by lathe_cam_tolerances.record_quote_result.
pub const LATHE_KEY: &str = "lathe_cam";
pub const LATHE_SOURCE: &str = "lathe_cam";

// py: backend/app/services/feature_tolerances.py::answer_process @ 4e6d721ccca6
/// The process that holds the tolerance: a consumer process of the part, else the first consumer process (a milled
/// cross hole of a turned part), else the part's main process.
pub fn answer_process(aspect: &str, question: &Value, config: &Value) -> ScResult<Option<String>> {
    if PRESS_BRAKE_ASPECTS.contains(&aspect) {
        return Ok(Some(BENDING.to_string()));
    }
    let part = node_processes(config)?;
    let mut wanted: Vec<&str> = Vec::new();
    for item in items_if_list(get(question, "consumers")) {
        if let Some((_, process)) = item.as_str().and_then(|key| CONSUMER_PROCESS.iter().find(|(name, _)| *name == key)) {
            wanted.push(process);
        }
    }
    for process in &wanted {
        if part.iter().any(|item| item == process) {
            return Ok(Some(process.to_string()));
        }
    }
    if let Some(first) = wanted.first() {
        return Ok(Some(first.to_string()));
    }
    Ok(part.iter().find(|process| *process != BENDING).cloned().or_else(|| part.first().cloned()))
}

// py: backend/app/services/feature_tolerances.py::capability_kind @ 170bdc98743d
/// The feature kind of the capability table for one answer; None: the table has no such kind.
pub fn capability_kind(aspect: &str, feature_kind: &Value, process: Option<&str>) -> Option<&'static str> {
    if aspect == "bend_angle" || (aspect == "angle" && process == Some(BENDING)) {
        return Some("bend_angle");
    }
    if aspect == "flange_length" {
        return Some("flange_length");
    }
    if aspect == "diameter" {
        if process == Some(LASER) {
            return Some(if _hole_like(feature_kind) { "hole_diameter" } else { "laser_profile" });
        }
        return Some(if _hole_like(feature_kind) { "hole_diameter" } else { "shaft_diameter" });
    }
    if matches!(aspect, "length" | "depth" | "chamfer") {
        return Some(if process == Some(LASER) { "laser_profile" } else { "length_step" });
    }
    if aspect == "thread_class" {
        return Some(if _hole_like(feature_kind) { "thread_internal" } else { "thread_external" });
    }
    match aspect {
        "flatness" => Some("flatness"),
        "perpendicularity" | "parallelism" => Some("perpendicularity_parallelism"),
        "position" => Some("position"),
        "runout" | "concentricity" => Some("runout_concentricity"),
        "surface_finish" => Some("surface_finish_ra"),
        // The capability table has no own row for these; the nearest form, orientation or location row holds them
        // (step-classifier#51 mapping).
        "straightness" | "circularity" | "cylindricity" => Some("flatness"),
        "angularity" => Some("perpendicularity_parallelism"),
        "symmetry" | "profile" => Some("position"),
        _ => None,
    }
}

/// `spec[key]` (a KeyError for a missing key).
fn spec_item<'v>(spec: &'v Value, key: &str) -> ScResult<&'v Value> {
    as_dict(spec).and_then(|map| map.get(key)).ok_or_else(|| ScError::KeyError(py_repr(&json!(key))))
}

/// `spec[a] - spec[b]` and `(spec[a] + spec[b]) / 2` of two numbers.
fn spec_number(spec: &Value, key: &str) -> ScResult<f64> {
    py_float(spec_item(spec, key)?)
}

// py: backend/app/services/feature_tolerances.py::requirement @ 14fb043e773a
/// The checker input for a spec; (None, reason) when D2O cannot check this combination.
/// `shorter_leg_mm`: Python keyword-only, default None.
pub fn requirement(
    spec: &Value,
    kind: &str,
    nominal: Option<f64>,
    cls: &str,
    shorter_leg_mm: Option<f64>,
) -> ScResult<(Option<Value>, Option<String>)> {
    use crate::tolerance_capability::feature_spec;
    let (label, measure) = feature_spec(kind).ok_or_else(|| ScError::KeyError(py_repr(&json!(kind))))?;
    let kind_of = get(spec, "type").clone();
    let kind_text = kind_of.as_str().unwrap_or("");
    let mut base = JsonMap::new();
    if let (Some(nominal), true) = (nominal, matches!(measure, "size" | "thread")) {
        base.insert("nominal_mm".into(), json!(nominal));
    }
    let with = |pairs: Vec<(&str, Value)>| {
        let mut out = base.clone();
        for (key, value) in pairs {
            out.insert(key.to_string(), value);
        }
        Ok((Some(Value::Object(out)), None))
    };
    match measure {
        "size" => match kind_text {
            "plus_minus" => {
                return with(vec![
                    ("upper_mm", spec_item(spec, "upper")?.clone()),
                    ("lower_mm", spec_item(spec, "lower")?.clone()),
                ])
            }
            "fit" => return with(vec![("fit", spec_item(spec, "fit")?.clone())]),
            "geometric" => return with(vec![("zone_mm", spec_item(spec, "value")?.clone())]),
            "general" => {
                let Some(value) = iso_2768_linear_mm(nominal, cls) else {
                    let name = GENERAL_CLASS_NAMES.iter().find(|(key, _)| *key == cls).map(|(_, name)| *name).unwrap_or(cls);
                    return Ok((
                        None,
                        Some(format!("The {} general tolerance has no value for this size.", name.to_lowercase())),
                    ));
                };
                return with(vec![("plus_minus_mm", json!(value))]);
            }
            _ => {}
        },
        "zone" => match kind_text {
            "geometric" => return Ok((Some(json!({"zone_mm": spec_item(spec, "value")?})), None)),
            "plus_minus" => {
                return Ok((Some(json!({"zone_mm": spec_number(spec, "upper")? - spec_number(spec, "lower")?})), None))
            }
            "general" => {
                return Ok((
                    None,
                    Some("The general tolerance of a form or position needs the feature length; we do not check it.".into()),
                ))
            }
            _ => {}
        },
        "angle" => match kind_text {
            "angle" => {
                let angle = (spec_number(spec, "plus_deg")? + spec_number(spec, "minus_deg")?) / 2.0;
                return Ok((Some(json!({"angle_deg": angle})), None));
            }
            "plus_minus" => {
                let angle = (spec_number(spec, "upper")? - spec_number(spec, "lower")?) / 2.0;
                return Ok((Some(json!({"angle_deg": angle})), None));
            }
            "general" => return Ok((Some(json!({"angle_deg": iso_2768_angle_deg(shorter_leg_mm, cls)?})), None)),
            _ => {}
        },
        "thread" => match kind_text {
            "thread_class" => return with(vec![("thread_class", spec_item(spec, "class")?.clone())]),
            "general" => {
                return with(vec![("thread_class", json!(if kind == "thread_internal" { "6H" } else { "6g" }))])
            }
            _ => {}
        },
        "ra" => match kind_text {
            "ra" => return Ok((Some(json!({"ra_um": spec_item(spec, "ra_um")?})), None)),
            "general" => return Ok((None, Some("No general surface finish is set; we do not check it.".into()))),
            _ => {}
        },
        _ => {}
    }
    Ok((None, Some(format!("A {} tolerance does not apply to a {}.", py_str(&kind_of), label.to_lowercase()))))
}

// py: backend/app/services/feature_tolerances.py::_not_checked @ b91564704889
pub fn _not_checked(reason: &str, process: Option<&str>, kind: Option<&str>) -> Value {
    // py-suspect-ok
    json!({"status": "not_checked", "method": null, "process": process, "feature_kind": kind,
           "reasons": [reason], "inspection": null, "review_required": false, "flags": []})
}

// py: backend/app/services/feature_tolerances.py::_machine @ 32f5f5201d81
pub fn _machine(config: &Value, process: &str, table: &crate::tolerance_capability::ToleranceTable) -> Option<String> {
    let mut ids: Vec<&Value> = if process == LASER { vec![get(config, "laser_machine_id")] } else { Vec::new() };
    ids.push(get(config, "selected_machine_id"));
    ids.push(get(config, "machine_id"));
    for value in ids {
        if !truthy(value) {
            continue;
        }
        if let Some(record) = table.machines.get(&py_str(value).to_lowercase()) {
            if truthy(record) && get_str(record, "process") == Some(process) {
                return Some(py_str(get(record, "id")));
            }
        }
    }
    None
}

// py: backend/app/services/feature_tolerances.py::_thickness_mm @ b14be153e4a3
/// The measured thickness of the part, as the laser check reads it (d2o#2070): the config, else the flat blank.
pub fn _thickness_mm(config: &Value) -> Option<f64> {
    // py-suspect-ok
    crate::hooks::laser_part_thickness(config)
}

// py: backend/app/services/feature_tolerances.py::_thickness @ d457dcfdc56f
pub fn _thickness(config: &Value) -> Option<Value> {
    // py-suspect-ok
    let value = _thickness_mm(config)?;
    if value <= 0.0 {
        return None;
    }
    Some(json!({"thickness_mm": value}))
}

// py: backend/app/services/feature_tolerances.py::_context @ 5b1e626f7570
/// What the checker needs of the part: the thickness, and for a surface grinder (#803) the material, the size and
/// whether the answer is a planar face that a grinder can make.
pub fn _context(config: &Value, aspect: &str, feature_kind: &Value, part_size: Option<&[f64]>) -> ScResult<Value> {
    let mut out = JsonMap::new();
    if let Some(Value::Object(thickness)) = _thickness(config) {
        out.extend(thickness);
    }
    out.insert("material_family".into(), get(config, "material_family").clone());
    out.insert("material_grade".into(), get(config, "material_grade").clone());
    out.insert("part_size_mm".into(), part_size.map(|sides| json!(sides)).unwrap_or(Value::Null));
    out.insert("bent".into(), json!(node_processes(config)?.iter().any(|item| item == BENDING)));
    out.insert("grindable".into(), json!(crate::hooks::grindable_answer(&json!(aspect), feature_kind)));
    Ok(Value::Object(out))
}

// py: backend/app/services/feature_tolerances.py::engine_spec @ 88b3190ad219
/// The spec as the plan engines get it: without the D2O-only `after_coating` field.
pub fn engine_spec(spec: &Value) -> ScResult<Value> {
    // py-suspect-ok
    if !truthy(spec) {
        return Ok(json!({}));
    }
    let map = as_dict(spec).ok_or_else(|| ScError::type_error(format!("{} has no attribute items", py_repr(spec))))?;
    Ok(Value::Object(map.iter().filter(|(key, _)| key.as_str() != AFTER_COATING_FIELD).map(|(k, v)| (k.clone(), v.clone())).collect()))
}

// py: backend/app/services/feature_tolerances.py::lathe_overlay @ 997d65618b0a
/// The capability with the lathe CAM result of the answer (#87). The lathe plan cannot hold the answer
/// (`not_achievable` for this feature and spec, on a turned part): the status becomes `not_supported` with the engine
/// reason, so the tolerance review (#208 item L) picks it up. An `outsource` result stays. Another result gives the
/// table result back.
pub fn lathe_overlay(capability: &Value, entry: &Value, config: &Value) -> ScResult<Value> {
    if !is_dict(capability) {
        return Ok(capability.clone());
    }
    let table = get(capability, "table");
    let base = if get_str(capability, "source") == Some(LATHE_SOURCE) && is_dict(table) { table } else { capability };
    let mut base = base.clone();
    let empty = json!({});
    let lathe = if is_dict(get(entry, LATHE_KEY)) { get(entry, LATHE_KEY) } else { &empty };
    let base_status = get(&base, "status");
    if get_str(lathe, "status") != Some("not_achievable")
        || base_status.as_str().is_some_and(|status| REVIEW_STATUSES.contains(&status))
        || !py_eq(get(lathe, "feature_id"), get(entry, "feature_id"))
        || !py_eq(get(lathe, "spec"), &engine_spec(get(entry, "spec"))?)
        || !node_processes(config)?.iter().any(|item| item == TURNING)
    {
        return Ok(base);
    }
    let note = get(lathe, "note");
    let note = if truthy(note) { py_str(note) } else { "The lathe plan cannot hold this tolerance.".to_string() };
    let lathe_reasons: Vec<Value> = items_if_list(get(lathe, "reasons")).into_iter().cloned().collect();
    let table_copy = base.clone();
    if let Value::Object(map) = &mut base {
        map.insert("status".into(), json!("not_supported"));
        map.insert("reasons".into(), json!([note]));
        map.insert("review_required".into(), json!(true));
        map.insert("source".into(), json!(LATHE_SOURCE));
        map.insert("lathe_reasons".into(), Value::Array(lathe_reasons));
        map.insert("table".into(), table_copy);
    }
    Ok(base)
}

// py: backend/app/services/feature_tolerances.py::answer_capability @ 46e595628595
/// `tolerance_capability.check` for one answer, on the part's process, machine, material and finish, with the lathe
/// CAM result of the answer (`lathe_overlay`). `cls` (default "m") and `part_size` (default None): Python keyword-only.
pub fn answer_capability(
    entry: &Value,
    question: &Value,
    config: &Value,
    table: &crate::tolerance_capability::ToleranceTable,
    cls: &str,
    part_size: Option<&[f64]>,
) -> ScResult<Value> {
    // py-suspect-ok
    lathe_overlay(&_table_capability(entry, question, config, table, cls, part_size)?, entry, config)
}

/// `float(value) if isinstance(value, (int, float)) and not isinstance(value, bool) else None`.
fn plain_number(value: &Value) -> Option<f64> {
    match value {
        Value::Number(number) => number.as_f64(),
        _ => None,
    }
}

// py: backend/app/services/feature_tolerances.py::_table_capability @ aedbd4c44250
pub fn _table_capability(
    entry: &Value,
    question: &Value,
    config: &Value,
    table: &crate::tolerance_capability::ToleranceTable,
    cls: &str,
    part_size: Option<&[f64]>,
) -> ScResult<Value> {
    use crate::tolerance_capability::{check, error_text, is_input_error};
    let aspect = or(get(entry, "aspect"), get(question, "aspect"));
    let aspect = if truthy(aspect) { py_str(aspect) } else { String::new() };
    let Some(process) = answer_process(&aspect, question, config)? else {
        return Ok(_not_checked("The part has no process with a tolerance table (laser, bending, turning, milling).", None, None));
    };
    let Some(kind) = capability_kind(&aspect, get(entry, "feature_kind"), Some(&process)) else {
        return Ok(_not_checked(
            &format!("The tolerance table has no values for a {}.", aspect.replace('_', " ")),
            Some(&process),
            None,
        ));
    };
    let nominal = get(question, "nominal");
    // A bend angle question gives {"angle_deg", "shorter_leg_mm"} (step-classifier#51).
    let leg = if is_dict(nominal) { plain_number(get(nominal, "shorter_leg_mm")) } else { None };
    let nominal = plain_number(nominal);
    let spec = get(entry, "spec");
    let empty = json!({});
    let spec = if truthy(spec) { spec } else { &empty };
    let (tolerance, reason) = requirement(spec, kind, nominal, cls, leg)?;
    let Some(tolerance) = tolerance else {
        let reason = reason.filter(|text| !text.is_empty()).unwrap_or_else(|| "We do not check this tolerance.".into());
        return Ok(_not_checked(&reason, Some(&process), Some(kind)));
    };
    // "Size after coating": D2O machines the feature after coating, so the film does not change it.
    let coating = if size_after_coating(entry) { None } else { _coating(config) };
    let machine = _machine(config, &process, table).map(Value::String).unwrap_or(Value::Null);
    let context = _context(config, &aspect, get(entry, "feature_kind"), part_size)?;
    match check(Some(&process), &machine, kind, &tolerance, &context, &coating.unwrap_or(Value::Null), table) {
        Ok(result) => Ok(result),
        Err(error) if is_input_error(&error) => Ok(_not_checked(&error_text(&error), Some(&process), Some(kind))),
        Err(error) => Err(error),
    }
}

// py: backend/app/services/feature_tolerances.py::check_inputs_key @ 664014aebc5a
/// What the stored capability results depend on: the answers, their questions, the process, machine, material and
/// finish. A change of any of them checks the answers again. `part_size`: Python default None.
pub fn check_inputs_key(config: &Value, block: &Value, part_size: Option<&[f64]>) -> ScResult<String> {
    use sha2::{Digest, Sha256};
    let questions = questions_by_id(block);
    let mut answers = JsonMap::new();
    for (key, entry) in active_answers(config, block) {
        let question = questions.get(&key).cloned().unwrap_or_else(|| json!({}));
        let mut asked = JsonMap::new();
        for name in ["feature_id", "nominal", "consumers"] {
            asked.insert(name.into(), get(&question, name).clone());
        }
        answers.insert(
            key,
            json!({"feature_id": get(&entry, "feature_id"), "feature_kind": get(&entry, "feature_kind"),
                   "aspect": get(&entry, "aspect"), "spec": get(&entry, "spec"), "question": Value::Object(asked)}),
        );
    }
    let thickness = get(config, "thickness");
    let thickness = if truthy(thickness) { thickness.clone() } else { json!(_thickness_mm(config)) };
    let mut inputs = JsonMap::new();
    inputs.insert("answers".into(), Value::Object(answers));
    inputs.insert("general".into(), json!(general_class(block, config)));
    inputs.insert("processes".into(), json!(node_processes(config)?));
    inputs.insert("process".into(), get(config, "process").clone());
    inputs.insert("material_family".into(), get(config, "material_family").clone());
    inputs.insert("material_grade".into(), get(config, "material_grade").clone());
    inputs.insert("thickness".into(), thickness);
    inputs.insert("surface_treatment".into(), get(config, "surface_treatment").clone());
    inputs.insert("powder_coating_finish_type".into(), get(config, "powder_coating_finish_type").clone());
    inputs.insert(
        "machines".into(),
        json!(["laser_machine_id", "selected_machine_id", "machine_id"].iter().map(|name| get(config, name).clone()).collect::<Vec<_>>()),
    );
    // The part size decides if a surface grinder holds the part (#803).
    if let Some(sides) = part_size.filter(|sides| !sides.is_empty()) {
        inputs.insert("part_size_mm".into(), json!(sides));
    }
    let text = sc_py::py_json_dumps_canonical(&Value::Object(inputs));
    Ok(hex::encode(Sha256::digest(text.as_bytes())))
}

// py: backend/app/services/feature_tolerances.py::with_capabilities @ 786e02d53717
/// The config with a fresh `capability` on each used answer and the review mark. `part_size`: Python keyword-only,
/// default None.
pub fn with_capabilities(
    config: &Value,
    block: &Value,
    table: &crate::tolerance_capability::ToleranceTable,
    part_size: Option<&[f64]>,
) -> ScResult<Value> {
    let mut result = as_dict(config).cloned().unwrap_or_default();
    let answers = answers_of(Some(config));
    if answers.is_empty() {
        for key in DERIVED_KEYS {
            result.shift_remove(*key);
        }
        return Ok(Value::Object(result));
    }
    let questions = questions_by_id(block);
    let active = active_answers(config, block);
    let cls = general_class(block, config);
    let mut stored = JsonMap::new();
    for (key, entry) in answers {
        let mut entry = as_dict(&entry).cloned().unwrap_or_default();
        if active.contains_key(&key) {
            let question = questions.get(&key).ok_or_else(|| ScError::KeyError(py_repr(&json!(key))))?;
            let capability =
                answer_capability(&Value::Object(entry.clone()), question, config, table, &cls, part_size)?;
            entry.insert("capability".into(), capability);
        } else {
            entry.shift_remove("capability");
        }
        stored.insert(key, Value::Object(entry));
    }
    let review = review_needed(&stored, &active);
    result.insert(ANSWERS_KEY.into(), Value::Object(stored));
    result.insert(REVIEW_KEY.into(), json!(review));
    let key = check_inputs_key(&Value::Object(result.clone()), block, part_size)?;
    result.insert(CHECK_KEY.into(), json!(key));
    Ok(Value::Object(result))
}

// py: backend/app/services/feature_tolerances.py::review_needed @ 6bdfd45e25cb
/// A used answer that D2O cannot hold (or only by outsourcing) marks the part (#208 adds the review).
pub fn review_needed(answers: &JsonMap<String, Value>, active: &JsonMap<String, Value>) -> bool {
    // py-suspect-ok
    active.keys().any(|key| {
        let status = answers.get(key).map(|entry| get(get(entry, "capability"), "status")).unwrap_or(&NONE);
        status.as_str().is_some_and(|status| REVIEW_STATUSES.contains(&status))
    })
}

#[cfg(test)]
mod capability_tests {
    use super::*;
    use crate::tolerance_capability::ToleranceTable;

    /// The same table, block and config as the Python run that wrote `testdata/feature_tolerances_with_capabilities.json`
    /// (Python 3.11, `feature_tolerances.with_capabilities(config, block, table, part_size=[100.0, 50.0, 12.0])`).
    #[test]
    fn with_capabilities_gives_the_python_result() {
        let mut table = ToleranceTable::default();
        table.rows = vec![
            json!({"id": "r1", "machine_id": null, "process": "cnc_milling", "feature_kind": "flatness", "method": "standard",
                   "value_unit": "zone_mm", "value_number": 0.05, "conditions": {}, "basis": "assumed", "source_note": "VM11", "is_active": true}),
            json!({"id": "r2", "machine_id": null, "process": "cnc_milling", "feature_kind": "flatness", "method": "outsource",
                   "value_unit": "zone_mm", "value_number": 0.005, "operation": "grinding", "conditions": {}, "basis": "assumed",
                   "source_note": "VM11", "is_active": true}),
            json!({"id": "r3", "machine_id": null, "process": "cnc_milling", "feature_kind": "hole_diameter", "method": "ream",
                   "value_unit": "it_grade", "value_number": 7, "conditions": {}, "basis": "assumed", "source_note": "VM11", "is_active": true}),
        ];
        let block = json!({"questions": [
            {"id": "q:face:1:flatness", "feature_id": "face:1", "aspect": "flatness", "consumers": ["vmc"]},
            {"id": "q:hole:2:diameter", "feature_id": "hole:2", "aspect": "diameter", "nominal": 10, "consumers": ["vmc"]},
        ]});
        let config = json!({"process": "cnc_milling", "material_family": "aluminum", "material_grade": "6061", "thickness": 12,
            "surface_treatment": "Powder coating", "powder_coating_finish_type": "texture",
            "feature_tolerances": {
                "q:face:1:flatness": {"question_id": "q:face:1:flatness", "feature_id": "face:1", "aspect": "flatness",
                                      "feature_kind": "planar_face", "spec": {"type": "geometric", "value": 0.01}},
                "q:hole:2:diameter": {"question_id": "q:hole:2:diameter", "feature_id": "hole:2", "aspect": "diameter",
                                      "feature_kind": "hole_through", "spec": {"type": "fit", "fit": "H7"}},
                "q:old": {"feature_id": "x", "aspect": "length", "spec": {"type": "general"}, "capability": {"status": "x"}},
            }});
        let rust = with_capabilities(&config, &block, &table, Some(&[100.0, 50.0, 12.0])).unwrap();
        let python: Value =
            serde_json::from_str(include_str!("../testdata/feature_tolerances_with_capabilities.json")).unwrap();
        assert_eq!(rust[CHECK_KEY], python[CHECK_KEY]);
        assert!(py_eq(&rust, &python), "{}", serde_json::to_string_pretty(&rust).unwrap());
        assert_eq!(rust[REVIEW_KEY], json!(true));
    }
}
