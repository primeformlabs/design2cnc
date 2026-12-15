//! Part 02 of `classifier/pmi.py` (24 functions).

use std::collections::BTreeSet;
use std::path::Path;

use sc_py::{JsonMap, Value};

use super::*;

fn zone_form_lookup(name: &str) -> Option<&'static str> {
    match name {
        "cylindrical or circular" | "within a cylinder" | "within a circle" => Some("diameter"),
        "spherical" => Some("spherical_diameter"),
        _ => None,
    }
}

fn value_is_truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().map(|f| f != 0.0).unwrap_or(false),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    }
}

// py: classifier/pmi.py::_text_dimension_values @ 57505b949b35
pub fn _text_dimension_values(
    step: &StepText,
    representation: i64,
    item: &mut JsonMap<String, Value>,
) {
    let params = step.params(representation, None);
    let values: &[StepVal] = params.get(1).and_then(StepVal::as_list).unwrap_or(&[]);
    let mut lower: Option<f64> = None;
    let mut upper: Option<f64> = None;
    for r in values {
        let Some(measure) = _measure(step, r) else {
            continue;
        };
        let label = measure
            .get("name")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_lowercase();
        let val = measure.get("value").and_then(Value::as_f64).unwrap_or(0.0);
        if label.contains("upper") {
            upper = Some(val);
        } else if label.contains("lower") {
            lower = Some(val);
        } else if item.get("value").map(Value::is_null).unwrap_or(true) {
            item.insert(
                "value".to_string(),
                _rounded(Some(val)).map(Value::from).unwrap_or(Value::Null),
            );
            let kind = measure.get("kind").and_then(Value::as_str).unwrap_or("");
            item.insert(
                "unit".to_string(),
                Value::String(_unit_name(kind).to_string()),
            );
        }
    }
    if let (Some(lo), Some(hi)) = (lower, upper) {
        item.insert(
            "limits".to_string(),
            serde_json::json!({
                "lower": _rounded(Some(lo)),
                "upper": _rounded(Some(hi)),
            }),
        );
        if item.get("value").map(Value::is_null).unwrap_or(true) {
            item.insert(
                "value".to_string(),
                _rounded(Some((lo + hi) / 2.0))
                    .map(Value::from)
                    .unwrap_or(Value::Null),
            );
        }
    }
}

// py: classifier/pmi.py::_text_tolerance_range @ 2d1376c4f225
pub fn _text_tolerance_range(step: &StepText, range_id: i64, item: &mut JsonMap<String, Value>) {
    let types = step.types.get(&range_id).cloned().unwrap_or_default();
    let params = step.params(range_id, None);
    if types.iter().any(|t| t == "TOLERANCE_VALUE") && params.len() >= 2 {
        let lower = _measure(step, &params[0]);
        let upper = _measure(step, &params[1]);
        let upper_val = upper.and_then(|m| m.get("value").and_then(Value::as_f64));
        if let Some(u) = upper_val {
            item.insert(
                "upper_deviation".to_string(),
                _rounded(Some(u)).map(Value::from).unwrap_or(Value::Null),
            );
        }
        if let Some(l) = lower.and_then(|m| m.get("value").and_then(Value::as_f64)) {
            // Preserve signed positive lower bounds (e.g. +0.014 / +0.036 interference bands)
            // while still flipping legacy unsigned symmetric bounds (e.g. TOLERANCE_VALUE(0.05, 0.05)).
            let signed_l = if l > 0.0 && upper_val.is_some_and(|u| l < u - 1e-12) {
                l
            } else {
                -l.abs()
            };
            item.insert(
                "lower_deviation".to_string(),
                _rounded(Some(signed_l))
                    .map(Value::from)
                    .unwrap_or(Value::Null),
            );
        }
    } else if types.iter().any(|t| t == "LIMITS_AND_FITS") && params.len() >= 3 {
        let sv = |v: &StepVal| -> String {
            match v {
                StepVal::Str(s) => s.clone(),
                StepVal::Enum(s) => s.clone(),
                StepVal::Int(i) => i.to_string(),
                StepVal::Float(f) => f.to_string(),
                _ => String::new(),
            }
        };
        let variance = sv(&params[0]);
        let zone = sv(&params[1]);
        let grade = sv(&params[2]);
        let is_hole = zone.trim().to_lowercase() == "hole";
        let g_trim = grade.trim();
        let grade_name = if !g_trim.is_empty() {
            Some(format!("IT{g_trim}"))
        } else {
            None
        };
        let v_upper = variance.trim().to_uppercase();
        let var_opt = if v_upper.is_empty() {
            None
        } else {
            Some(v_upper.as_str())
        };
        item.insert(
            "fit".to_string(),
            Value::Object(_fit(is_hole, var_opt, grade_name.as_deref())),
        );
    }
}

// py: classifier/pmi.py::_text_tolerance @ 1061f09e1349
pub fn _text_tolerance(step: &StepText, entity_id: i64) -> JsonMap<String, Value> {
    let types = step.types.get(&entity_id).cloned().unwrap_or_default();
    let subtype = types.iter().find(|n| gt_type_lookup(n).is_some()).cloned();
    let params = if types.iter().any(|t| t == "GEOMETRIC_TOLERANCE") {
        step.params(entity_id, Some("GEOMETRIC_TOLERANCE"))
    } else {
        step.params(entity_id, None)
    };
    let magnitude = params.get(2).and_then(|p| _measure(step, p));
    let mut item = JsonMap::new();
    item.insert(
        "source".to_string(),
        Value::String("text_fallback".to_string()),
    );
    item.insert("entity".to_string(), Value::String(format!("#{entity_id}")));
    item.insert(
        "type".to_string(),
        subtype
            .as_deref()
            .and_then(gt_type_lookup)
            .map(|s| Value::String(s.to_string()))
            .unwrap_or(Value::Null),
    );
    item.insert(
        "value".to_string(),
        magnitude
            .as_ref()
            .and_then(|m| m.get("value").and_then(Value::as_f64))
            .and_then(|v| _rounded(Some(v)))
            .map(Value::from)
            .unwrap_or(Value::Null),
    );
    item.insert("unit".to_string(), Value::String("mm".to_string()));
    item.insert("zone_shape".to_string(), Value::Null);
    item.insert("material_modifier".to_string(), Value::Null);
    item.insert("zone_modifier".to_string(), Value::Null);
    item.insert("zone_modifier_value".to_string(), Value::Null);
    item.insert("max_value".to_string(), Value::Null);
    item.insert("modifiers".to_string(), Value::Array(Vec::new()));
    item.insert("datums".to_string(), Value::Array(Vec::new()));

    let mut modifiers: Vec<String> = Vec::new();
    let parts = step.parts(entity_id).unwrap_or_default();
    let parts_len = parts.len();
    for (part_name, part_params) in &parts {
        if part_name == "GEOMETRIC_TOLERANCE_WITH_MODIFIERS" {
            if let Some(StepVal::List(list)) = part_params.first() {
                for v in list {
                    if let StepVal::Enum(e) = v {
                        modifiers.push(e.to_lowercase());
                    }
                }
            }
        } else if part_name == "MODIFIED_GEOMETRIC_TOLERANCE" {
            if let Some(StepVal::Enum(e)) = part_params.first() {
                modifiers.push(e.to_lowercase());
            }
        } else if part_name == "GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE" {
            if let Some(p0) = part_params.first() {
                let dts = _text_datum_system(step, p0);
                item.insert(
                    "datums".to_string(),
                    Value::Array(dts.into_iter().map(Value::Object).collect()),
                );
            }
        } else if part_name == "UNEQUALLY_DISPOSED_GEOMETRIC_TOLERANCE" {
            if let Some(p0) = part_params.first() {
                let displacement = _measure(step, p0);
                item.insert(
                    "zone_modifier".to_string(),
                    Value::String("unequally_disposed".to_string()),
                );
                item.insert(
                    "zone_modifier_value".to_string(),
                    displacement
                        .and_then(|m| m.get("value").and_then(Value::as_f64))
                        .and_then(|v| _rounded(Some(v)))
                        .map(Value::from)
                        .unwrap_or(Value::Null),
                );
            }
        } else if part_name == "GEOMETRIC_TOLERANCE_WITH_MAXIMUM_TOLERANCE" {
            if let Some(p0) = part_params.first() {
                let maximum = _measure(step, p0);
                item.insert(
                    "max_value".to_string(),
                    maximum
                        .and_then(|m| m.get("value").and_then(Value::as_f64))
                        .and_then(|v| _rounded(Some(v)))
                        .map(Value::from)
                        .unwrap_or(Value::Null),
                );
            }
        }
    }
    _text_tolerance_zone(step, entity_id, &mut item);
    for modifier in &modifiers {
        if modifier.starts_with("maximum_material") {
            item.insert(
                "material_modifier".to_string(),
                Value::String("M".to_string()),
            );
        } else if modifier.starts_with("least_material") {
            item.insert(
                "material_modifier".to_string(),
                Value::String("L".to_string()),
            );
        }
    }
    let filtered_mods: Vec<String> = modifiers
        .into_iter()
        .filter(|m| !m.starts_with("maximum_material") && !m.starts_with("least_material"))
        .collect();
    item.insert("modifiers".to_string(), serde_json::json!(filtered_mods));
    let datums_empty = item
        .get("datums")
        .and_then(Value::as_array)
        .map(|a| a.is_empty())
        .unwrap_or(true);
    if datums_empty && subtype.is_some() && parts_len == 1 && params.len() > 4 {
        let dts = _text_datum_system(step, &params[4]);
        item.insert(
            "datums".to_string(),
            Value::Array(dts.into_iter().map(Value::Object).collect()),
        );
    }
    let aspects: Vec<i64> = params
        .get(3)
        .and_then(StepVal::as_ref_id)
        .into_iter()
        .collect();
    item.insert(
        "_aspects".to_string(),
        serde_json::json!([aspects, Vec::<i64>::new()]),
    );
    item
}

// py: classifier/pmi.py::_text_tolerance_zone @ c934d915b58e
pub fn _text_tolerance_zone(step: &StepText, entity_id: i64, item: &mut JsonMap<String, Value>) {
    for zone in step.referrers(&["TOLERANCE_ZONE"], 4, entity_id) {
        let params = step.params(zone, Some("TOLERANCE_ZONE"));
        if let Some(form_id) = params.get(5).and_then(StepVal::as_ref_id) {
            let form_params = step.params(form_id, None);
            let name = form_params
                .first()
                .and_then(StepVal::as_str)
                .unwrap_or("")
                .trim()
                .to_lowercase();
            if let Some(zs) = zone_form_lookup(&name) {
                item.insert("zone_shape".to_string(), Value::String(zs.to_string()));
            }
        }
        for projected in step.referrers(&["PROJECTED_ZONE_DEFINITION"], 0, zone) {
            let projected_params = step.params(projected, None);
            let length = projected_params.get(3).and_then(|p| _measure(step, p));
            item.insert(
                "zone_modifier".to_string(),
                Value::String("projected".to_string()),
            );
            item.insert(
                "zone_modifier_value".to_string(),
                length
                    .and_then(|m| m.get("value").and_then(Value::as_f64))
                    .and_then(|v| _rounded(Some(v)))
                    .map(Value::from)
                    .unwrap_or(Value::Null),
            );
        }
    }
}

// py: classifier/pmi.py::_text_datum_system @ 4b47b96f2d0b
pub fn _text_datum_system(step: &StepText, value: &StepVal) -> Vec<JsonMap<String, Value>> {
    let mut datums: Vec<JsonMap<String, Value>> = Vec::new();
    let refs: Vec<&StepVal> = match value {
        StepVal::List(l) => l.iter().collect(),
        other => vec![other],
    };
    for r in refs {
        let Some(entity) = r.as_ref_id() else {
            continue;
        };
        let types = step.types.get(&entity).cloned().unwrap_or_default();
        if types.iter().any(|t| t == "DATUM_SYSTEM") {
            let params = step.params(entity, None);
            if let Some(StepVal::List(comps)) = params.get(4) {
                for (offset, compartment) in comps.iter().enumerate() {
                    let position = (offset + 1) as i64;
                    for (name, modifiers) in _datum_names(step, compartment, None) {
                        let mut m = JsonMap::new();
                        m.insert("name".to_string(), Value::String(name));
                        m.insert("position".to_string(), Value::from(position));
                        m.insert("modifiers".to_string(), serde_json::json!(modifiers));
                        datums.push(m);
                    }
                }
            }
        } else if types.iter().any(|t| t == "DATUM_REFERENCE") {
            let params = step.params(entity, Some("DATUM_REFERENCE"));
            if params.len() >= 2 {
                let pos = match params[0] {
                    StepVal::Int(i) => Some(i),
                    _ => None,
                };
                for (name, modifiers) in _datum_names(step, &params[1], None) {
                    let mut m = JsonMap::new();
                    m.insert("name".to_string(), Value::String(name));
                    m.insert(
                        "position".to_string(),
                        pos.map(Value::from).unwrap_or(Value::Null),
                    );
                    m.insert("modifiers".to_string(), serde_json::json!(modifiers));
                    datums.push(m);
                }
            }
        }
    }
    datums
}

// py: classifier/pmi.py::_datum_names @ 3811156f715c
pub fn _datum_names(
    step: &StepText,
    value: &StepVal,
    inherited: Option<&[String]>,
) -> Vec<(String, Vec<String>)> {
    let mut names: Vec<(String, Vec<String>)> = Vec::new();
    let inh: Vec<String> = inherited.map(|s| s.to_vec()).unwrap_or_default();
    for r in _refs_in(value) {
        let types = step.types.get(&r).cloned().unwrap_or_default();
        let params = step.params(r, None);
        if types.iter().any(|t| t == "DATUM") {
            let dname = params
                .get(4)
                .map(|p| match p {
                    StepVal::Str(s) => s.clone(),
                    StepVal::Enum(s) => s.clone(),
                    StepVal::Int(i) => i.to_string(),
                    _ => String::new(),
                })
                .unwrap_or_default();
            names.push((dname, inh.clone()));
        } else if let Some(first_type) = types.first() {
            if matches!(
                first_type.as_str(),
                "DATUM_REFERENCE_COMPARTMENT" | "DATUM_REFERENCE_ELEMENT"
            ) && params.len() > 4
            {
                let mut modifiers = inh.clone();
                if let Some(p5) = params.get(5) {
                    modifiers.extend(_datum_reference_modifiers(p5));
                }
                names.extend(_datum_names(step, &params[4], Some(&modifiers)));
            }
        }
    }
    names
}

// py: classifier/pmi.py::_datum_reference_modifiers @ 6b29228611c1
pub fn _datum_reference_modifiers(value: &StepVal) -> Vec<String> {
    let mut modifiers: Vec<String> = Vec::new();
    let items: Vec<&StepVal> = match value {
        StepVal::List(l) => l.iter().collect(),
        other => vec![other],
    };
    for item in items {
        match item {
            StepVal::Typed(name, params) if name == "SIMPLE_DATUM_REFERENCE_MODIFIER" => {
                for param in params {
                    if let StepVal::Enum(e) = param {
                        modifiers.push(e.to_lowercase());
                    }
                }
            }
            StepVal::Enum(e) => {
                modifiers.push(e.to_lowercase());
            }
            _ => {}
        }
    }
    modifiers
}

// py: classifier/pmi.py::_text_datum @ 472385be63ad
pub fn _text_datum(step: &StepText, entity_id: i64) -> JsonMap<String, Value> {
    let params = step.params(entity_id, Some("DATUM"));
    let name = params.get(4).and_then(StepVal::as_str).map(str::to_string);
    let mut item = JsonMap::new();
    item.insert(
        "source".to_string(),
        Value::String("text_fallback".to_string()),
    );
    item.insert("entity".to_string(), Value::String(format!("#{entity_id}")));
    item.insert(
        "name".to_string(),
        name.map(Value::String).unwrap_or(Value::Null),
    );
    item.insert("modifiers".to_string(), Value::Array(Vec::new()));
    item.insert(
        "_aspects".to_string(),
        serde_json::json!([[entity_id], Vec::<i64>::new()]),
    );
    item
}

// py: classifier/pmi.py::_text_surface_texture @ 1792704693b2
pub fn _text_surface_texture(step: &StepText, entity_id: i64) -> JsonMap<String, Value> {
    let mut parameters: Vec<JsonMap<String, Value>> = Vec::new();
    let params = step.params(entity_id, None);
    if let Some(StepVal::List(refs)) = params.get(1) {
        let mut seen: BTreeSet<i64> = BTreeSet::new();
        for r in refs {
            _collect_texture_parameters(step, r, &mut parameters, &mut seen);
        }
    }
    let ra = _ra_um(&parameters);
    let mut aspects: Vec<i64> = Vec::new();
    for link in step.referrers(&["PROPERTY_DEFINITION_REPRESENTATION"], 1, entity_id) {
        let link_params = step.params(link, None);
        if let Some(def_id) = link_params.first().and_then(StepVal::as_ref_id) {
            let definition = step.params(def_id, None);
            if let Some(asp) = definition.get(2).and_then(StepVal::as_ref_id) {
                aspects.push(asp);
            }
        }
    }
    let mut item = JsonMap::new();
    item.insert(
        "source".to_string(),
        Value::String("text_fallback".to_string()),
    );
    item.insert("entity".to_string(), Value::String(format!("#{entity_id}")));
    item.insert(
        "parameters".to_string(),
        Value::Array(parameters.into_iter().map(Value::Object).collect()),
    );
    item.insert(
        "ra_um".to_string(),
        ra.map(Value::from).unwrap_or(Value::Null),
    );
    item.insert(
        "_aspects".to_string(),
        serde_json::json!([aspects, Vec::<i64>::new()]),
    );
    item
}

// py: classifier/pmi.py::_collect_texture_parameters @ a6be05c3e96b
pub fn _collect_texture_parameters(
    step: &StepText,
    val: &StepVal,
    out: &mut Vec<JsonMap<String, Value>>,
    seen: &mut BTreeSet<i64>,
) {
    let Some(ref_id) = val.as_ref_id() else {
        return;
    };
    if !seen.insert(ref_id) {
        return;
    }
    let types = step.types.get(&ref_id).cloned().unwrap_or_default();
    if let Some(measure) = _measure(step, val) {
        let mval = measure.get("value").and_then(Value::as_f64).unwrap_or(0.0);
        let kind = measure.get("kind").and_then(Value::as_str).unwrap_or("");
        let mut row = JsonMap::new();
        row.insert(
            "name".to_string(),
            measure.get("name").cloned().unwrap_or(Value::Null),
        );
        row.insert(
            "value".to_string(),
            _rounded(Some(mval)).map(Value::from).unwrap_or(Value::Null),
        );
        row.insert(
            "unit".to_string(),
            Value::String(_unit_name(kind).to_string()),
        );
        if kind == "length" {
            row.insert(
                "value_um".to_string(),
                _rounded(Some(mval * 1000.0))
                    .map(Value::from)
                    .unwrap_or(Value::Null),
            );
        }
        out.push(row);
        return;
    }
    let params = step.params(ref_id, None);
    if types.iter().any(|t| t == "DESCRIPTIVE_REPRESENTATION_ITEM") && params.len() >= 2 {
        let mut row = JsonMap::new();
        row.insert(
            "name".to_string(),
            params[0]
                .as_str()
                .map(|s| Value::String(s.to_string()))
                .unwrap_or(Value::Null),
        );
        row.insert(
            "text".to_string(),
            params[1]
                .as_str()
                .map(|s| Value::String(s.to_string()))
                .unwrap_or(Value::Null),
        );
        out.push(row);
    } else if let Some(StepVal::List(children)) = params.get(1) {
        for child in children {
            _collect_texture_parameters(step, child, out, seen);
        }
    }
}

// py: classifier/pmi.py::_ra_um @ 45a560e94121
pub fn _ra_um(parameters: &[JsonMap<String, Value>]) -> Option<f64> {
    let named_ra = parameters.iter().any(|row| {
        row.get("text")
            .and_then(Value::as_str)
            .map(|s| s.trim().to_lowercase() == "ra")
            .unwrap_or(false)
    });
    for row in parameters {
        let Some(v) = row.get("value_um").and_then(Value::as_f64) else {
            continue;
        };
        let is_ra_name = row
            .get("name")
            .and_then(Value::as_str)
            .map(|s| s.trim().to_lowercase() == "ra")
            .unwrap_or(false);
        if is_ra_name || named_ra {
            return Some(v);
        }
    }
    None
}

// py: classifier/pmi.py::_file_length_factor @ eab837969719
pub fn _file_length_factor(step: &StepText) -> Option<f64> {
    let set: BTreeSet<&str> = ["GLOBAL_UNIT_ASSIGNED_CONTEXT"].into_iter().collect();
    for context in step.ids_of(&set) {
        let params = step.params(context, Some("GLOBAL_UNIT_ASSIGNED_CONTEXT"));
        if let Some(p0) = params.first() {
            for unit_ref in _refs_in(p0) {
                if let Some((kind, factor)) = _unit(step, &StepVal::Ref(unit_ref)) {
                    if kind == "length" {
                        return Some(factor);
                    }
                }
            }
        }
    }
    None
}

// py: classifier/pmi.py::_point_mm @ dd206de3d54f
pub fn _point_mm(step: &StepText, point_id: i64) -> Option<(f64, f64, f64)> {
    let params = step.params(point_id, Some("CARTESIAN_POINT"));
    let coords = params.get(1).and_then(StepVal::as_list)?;
    let factor = _file_length_factor(step)?;
    if coords.len() != 3 {
        return None;
    }
    Some((
        coords[0].as_f64()? * factor,
        coords[1].as_f64()? * factor,
        coords[2].as_f64()? * factor,
    ))
}

// py: classifier/pmi.py::_with_point_lookup @ 1959c5df9186
pub fn _with_point_lookup(step: &StepText, xcaf: &_XcafRead, entity_id: i64) -> (Vec<String>, i64) {
    let (refs, lost) = _entity_ref_lookup(xcaf, entity_id);
    if !refs.is_empty()
        || !step
            .types
            .get(&entity_id)
            .map(|ts| ts.iter().any(|t| t == "CARTESIAN_POINT"))
            .unwrap_or(false)
    {
        return (refs, lost);
    }
    let faces = match _point_mm(step, entity_id) {
        Some(xyz) => xcaf
            .topology
            .faces_at_point(xyz, POINT_ON_FACE_TOLERANCE_MM),
        None => Vec::new(),
    };
    if !faces.is_empty() {
        (faces.into_iter().map(|i| format!("face:{i}")).collect(), 0)
    } else {
        (refs, lost)
    }
}

// py: classifier/pmi.py::_datum_target_point @ 05a383121ceb
pub fn _datum_target_point(step: &StepText, aspect: i64) -> Vec<i64> {
    let mut points: Vec<i64> = Vec::new();
    for definition in step.referrers(&["PROPERTY_DEFINITION"], 2, aspect) {
        for link in step.referrers(&["SHAPE_DEFINITION_REPRESENTATION"], 0, definition) {
            let link_params = step.params(link, None);
            let Some(rep_id) = link_params.get(1).and_then(StepVal::as_ref_id) else {
                continue;
            };
            let rep_params = step.params(rep_id, None);
            if let Some(p1) = rep_params.get(1) {
                for item in _refs_in(p1) {
                    if step
                        .types
                        .get(&item)
                        .map(|ts| ts.iter().any(|t| t == "AXIS2_PLACEMENT_3D"))
                        .unwrap_or(false)
                    {
                        let placement = step.params(item, None);
                        if let Some(pid) = placement.get(1).and_then(StepVal::as_ref_id) {
                            points.push(pid);
                        }
                    }
                }
            }
        }
    }
    points
}

// py: classifier/pmi.py::_map_aspect @ 2a819a46b6ef
pub fn _map_aspect(
    step: &StepText,
    aspect: i64,
    xcaf: Option<&_XcafRead>,
) -> (Vec<String>, i64, i64, i64, i64) {
    let mut seen = BTreeSet::new();
    let geometry_items = _aspect_items(step, aspect, &mut seen);
    if geometry_items.is_empty() {
        return (Vec::new(), 1, 1, 0, 0);
    }
    let mut refs: Vec<String> = Vec::new();
    let mut missing: i64 = 0;
    let mut supplemental: i64 = 0;
    let hits = xcaf.map(|x| x.topology.loose_hits.get()).unwrap_or(0);
    for geometry_item in geometry_items {
        let Some(xc) = xcaf else {
            missing += 1;
            continue;
        };
        let (found, lost) = _with_point_lookup(step, xc, geometry_item);
        refs.extend(found);
        missing += lost;
        if lost > 0
            && !step
                .referrers(&["CONSTRUCTIVE_GEOMETRY_REPRESENTATION"], 1, geometry_item)
                .is_empty()
        {
            supplemental += 1;
        }
    }
    let loose = xcaf
        .map(|x| (x.topology.loose_hits.get().saturating_sub(hits)) as i64)
        .unwrap_or(0);
    (refs, missing, 0, supplemental, loose)
}

// py: classifier/pmi.py::_resolve_text_refs @ 893f67e66eea
pub fn _resolve_text_refs(
    step: &StepText,
    mut item: JsonMap<String, Value>,
    xcaf: Option<&_XcafRead>,
) -> JsonMap<String, Value> {
    let aspects_val = item.shift_remove("_aspects");
    let extract_side = |idx: usize| -> Vec<i64> {
        aspects_val
            .as_ref()
            .and_then(Value::as_array)
            .and_then(|a| a.get(idx))
            .and_then(Value::as_array)
            .map(|a| a.iter().filter_map(Value::as_i64).collect())
            .unwrap_or_default()
    };
    let first_aspects = extract_side(0);
    let second_aspects = extract_side(1);

    let mut refs_by_side: Vec<Vec<String>> = Vec::new();
    let mut missing: i64 = 0;
    let mut no_geometry: i64 = 0;
    let mut supplemental: i64 = 0;
    let mut loose: i64 = 0;
    for aspects in [&first_aspects, &second_aspects] {
        let mut side: Vec<String> = Vec::new();
        for &aspect in aspects {
            let (refs, lost, empty, extra, loose_hits) = _map_aspect(step, aspect, xcaf);
            side.extend(refs);
            missing += lost;
            no_geometry += empty;
            supplemental += extra;
            loose += loose_hits;
        }
        refs_by_side.push(_sorted_refs(&side));
    }
    if !refs_by_side[1].is_empty() {
        item.insert("first_refs".to_string(), serde_json::json!(refs_by_side[0]));
        item.insert(
            "second_refs".to_string(),
            serde_json::json!(refs_by_side[1]),
        );
    }
    item.insert("unmapped_ref_count".to_string(), Value::from(missing));
    let detail = if supplemental > 0 {
        "supplemental_geometry"
    } else if loose > 0 {
        LOOSE_GEOMETRY
    } else if no_geometry > 0 || (first_aspects.is_empty() && second_aspects.is_empty()) {
        "no_target_geometry"
    } else {
        "shape_not_mapped"
    };
    item.insert("_detail".to_string(), Value::String(detail.to_string()));
    let mut combined = refs_by_side[0].clone();
    combined.extend(refs_by_side[1].clone());
    _with_ids(&mut item, &combined);
    item
}

// py: classifier/pmi.py::empty_pmi @ 8a21eb09e555
pub fn empty_pmi(schema: &str, source: &str) -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    out.insert("version".to_string(), Value::from(PMI_VERSION));
    out.insert("schema".to_string(), Value::String(schema.to_string()));
    out.insert("source".to_string(), Value::String(source.to_string()));
    out.insert("dimensions".to_string(), Value::Array(Vec::new()));
    out.insert("geometric_tolerances".to_string(), Value::Array(Vec::new()));
    out.insert("datums".to_string(), Value::Array(Vec::new()));
    out.insert("surface_finish".to_string(), Value::Array(Vec::new()));
    out.insert("unresolved".to_string(), Value::Array(Vec::new()));
    out
}

// py: classifier/pmi.py::read_pmi @ c43034755e92
pub fn read_pmi(path: &Path, data: Option<&[u8]>, semantic: bool) -> JsonMap<String, Value> {
    let owned_data;
    let data: &[u8] = match data {
        Some(d) => d,
        None => {
            owned_data = std::fs::read(path).unwrap_or_default();
            &owned_data
        }
    };
    let schema = detect_schema(data);
    let (semantic_hit, graphic_hit) = has_pmi_tokens(data);
    if !semantic_hit && !graphic_hit {
        return empty_pmi(&schema, "none");
    }

    let step = StepText::__init__(data);
    let mut pmi_types: BTreeSet<&str> = BTreeSet::new();
    pmi_types.extend(_DIMENSION_TYPES.iter().copied());
    pmi_types.extend(_GT_TYPES.iter().map(|&(k, _)| k));
    pmi_types.insert("GEOMETRIC_TOLERANCE");
    pmi_types.extend(_DATUM_TYPES.iter().copied());
    pmi_types.extend(_SURFACE_TEXTURE_TYPES.iter().copied());
    let pmi_ids = if semantic_hit {
        step.ids_of(&pmi_types)
    } else {
        Vec::new()
    };
    let graphic_set: BTreeSet<&str> = _GRAPHIC_TYPES.iter().copied().collect();
    let graphic_ids = if graphic_hit {
        step.ids_of(&graphic_set)
    } else {
        Vec::new()
    };
    if pmi_ids.is_empty() {
        return empty_pmi(
            &schema,
            if !graphic_ids.is_empty() {
                "graphic_only"
            } else {
                "none"
            },
        );
    }

    let mut warnings: Vec<String> = Vec::new();
    let xcaf: Option<_XcafRead> = match _read_xcaf_with_bytes(path, Some(data), true) {
        Ok(x) => Some(x),
        Err(exc) => {
            let msg = format!("xcaf_read_failed: {exc}");
            warnings.push(msg.chars().take(200).collect());
            _read_xcaf_with_bytes(path, Some(data), false).ok()
        }
    };

    let mut dims: Vec<JsonMap<String, Value>> = Vec::new();
    let mut gts: Vec<JsonMap<String, Value>> = Vec::new();
    let mut datums: Vec<JsonMap<String, Value>> = Vec::new();
    let mut sf: Vec<JsonMap<String, Value>> = Vec::new();
    if let Some(ref xc) = xcaf {
        if semantic {
            dims = xc.dimensions.clone();
            gts = xc.geometric_tolerances.clone();
            datums = xc.datums.clone();
            warnings.extend(xc.warnings.iter().cloned());
        }
    }

    let text = _text_pass(&step, false);
    for (category, prefix, text_rows, out_rows) in [
        ("dimensions", "dim", text.dimensions, &mut dims),
        (
            "geometric_tolerances",
            "gt",
            text.geometric_tolerances,
            &mut gts,
        ),
        ("datums", "datum", text.datums, &mut datums),
    ] {
        let mut used: BTreeSet<usize> = BTreeSet::new();
        let mut added: usize = 0;
        for row in text_rows {
            let mut resolved_row = _resolve_text_refs(&step, row, xcaf.as_ref());
            if let Some(match_idx) = _match_semantic(category, &resolved_row, out_rows, &used) {
                used.insert(match_idx);
                _fill_from_text(category, &mut out_rows[match_idx], &resolved_row);
                continue;
            }
            added += 1;
            resolved_row.insert(
                "id".to_string(),
                Value::String(format!("{prefix}:t{added}")),
            );
            out_rows.push(resolved_row);
        }
    }
    for (offset, mut row) in text.surface_finish.into_iter().enumerate() {
        let number = offset + 1;
        row.insert("id".to_string(), Value::String(format!("sf:{number}")));
        sf.push(_resolve_text_refs(&step, row, xcaf.as_ref()));
    }

    let mut unresolved: Vec<JsonMap<String, Value>> = Vec::new();
    for (category, rows) in [
        ("dimensions", &mut dims),
        ("geometric_tolerances", &mut gts),
        ("datums", &mut datums),
        ("surface_finish", &mut sf),
    ] {
        let mut resolved: Vec<JsonMap<String, Value>> = Vec::new();
        for mut row in std::mem::take(rows) {
            let detail = row
                .shift_remove("_detail")
                .and_then(|v| v.as_str().map(str::to_string));
            let has_refs = row
                .get("refs")
                .and_then(Value::as_array)
                .map(|a| !a.is_empty())
                .unwrap_or(false);
            if has_refs {
                resolved.push(row);
            } else {
                let mut u = JsonMap::new();
                u.insert("category".to_string(), Value::String(category.to_string()));
                u.insert(
                    "reason".to_string(),
                    Value::String("no_face_or_edge".to_string()),
                );
                u.insert(
                    "detail".to_string(),
                    Value::String(detail.unwrap_or_else(|| "shape_not_mapped".to_string())),
                );
                for (k, v) in row {
                    u.insert(k, v);
                }
                unresolved.push(u);
            }
        }
        *rows = resolved;
    }
    for warning in warnings {
        let mut u = JsonMap::new();
        u.insert("category".to_string(), Value::String("reader".to_string()));
        u.insert("reason".to_string(), Value::String(warning));
        unresolved.push(u);
    }

    let found_semantic = dims
        .iter()
        .chain(gts.iter())
        .chain(datums.iter())
        .chain(unresolved.iter())
        .any(|row| row.get("source").and_then(Value::as_str) == Some("semantic"));
    let found_text = !dims.is_empty()
        || !gts.is_empty()
        || !datums.is_empty()
        || !sf.is_empty()
        || unresolved
            .iter()
            .any(|row| row.get("source").and_then(Value::as_str) == Some("text_fallback"));
    let source = if found_semantic {
        "semantic"
    } else if found_text {
        "text_fallback"
    } else if !graphic_ids.is_empty() {
        "graphic_only"
    } else {
        "none"
    };

    let mut output = empty_pmi(&schema, source);
    output.insert(
        "dimensions".to_string(),
        Value::Array(dims.into_iter().map(Value::Object).collect()),
    );
    output.insert(
        "geometric_tolerances".to_string(),
        Value::Array(gts.into_iter().map(Value::Object).collect()),
    );
    output.insert(
        "datums".to_string(),
        Value::Array(datums.into_iter().map(Value::Object).collect()),
    );
    output.insert(
        "surface_finish".to_string(),
        Value::Array(sf.into_iter().map(Value::Object).collect()),
    );
    output.insert(
        "unresolved".to_string(),
        Value::Array(unresolved.into_iter().map(Value::Object).collect()),
    );
    output
}

// py: classifier/pmi.py::_close @ 5df07710bb32
pub fn _close(first: Option<&Value>, second: Option<&Value>) -> bool {
    let (Some(a), Some(b)) = (
        first.and_then(Value::as_f64),
        second.and_then(Value::as_f64),
    ) else {
        return false;
    };
    (a - b).abs() <= 1e-6 * a.abs().max(1.0)
}

// py: classifier/pmi.py::_type_unknown @ 4afb8426b09a
pub fn _type_unknown(row: &JsonMap<String, Value>) -> bool {
    match row.get("type") {
        None | Some(Value::Null) => true,
        Some(Value::String(s)) => s.ends_with("_none"),
        Some(other) => other.to_string().ends_with("_none"),
    }
}

// py: classifier/pmi.py::_compatible @ 8d02504b0d59
pub fn _compatible(
    category: &str,
    semantic: &JsonMap<String, Value>,
    text: &JsonMap<String, Value>,
) -> bool {
    if category == "datums" {
        return semantic.get("name") == text.get("name");
    }
    if category == "dimensions" {
        return _type_unknown(semantic) || semantic.get("kind") == text.get("kind");
    }
    let st = semantic.get("type").filter(|v| !v.is_null());
    let tt = text.get("type").filter(|v| !v.is_null());
    st.is_none() || tt.is_none() || st == tt
}

// py: classifier/pmi.py::_match_semantic @ 6bdf4cdb8ef7
pub fn _match_semantic(
    category: &str,
    text: &JsonMap<String, Value>,
    rows: &[JsonMap<String, Value>],
    used: &BTreeSet<usize>,
) -> Option<usize> {
    if category == "datums" {
        let tname = text
            .get("name")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())?;
        return rows
            .iter()
            .position(|row| row.get("name").and_then(Value::as_str) == Some(tname));
    }
    let mut best: Option<usize> = None;
    let mut best_score: i64 = 0;
    let text_refs: BTreeSet<String> = text
        .get("refs")
        .and_then(Value::as_array)
        .map(|a| {
            a.iter()
                .filter_map(|v| v.as_str().map(str::to_string))
                .collect()
        })
        .unwrap_or_default();
    for (idx, row) in rows.iter().enumerate() {
        if used.contains(&idx)
            || row.get("source").and_then(Value::as_str) != Some("semantic")
            || !_compatible(category, row, text)
        {
            continue;
        }
        let row_refs: BTreeSet<String> = row
            .get("refs")
            .and_then(Value::as_array)
            .map(|a| {
                a.iter()
                    .filter_map(|v| v.as_str().map(str::to_string))
                    .collect()
            })
            .unwrap_or_default();
        let same_refs = !text_refs.is_empty() && row_refs == text_refs;
        let overlap = !text_refs.is_disjoint(&row_refs);
        if !text_refs.is_empty() && !row_refs.is_empty() && !overlap {
            continue;
        }
        let row_val_none = row.get("value").map(Value::is_null).unwrap_or(true);
        let text_val_none = text.get("value").map(Value::is_null).unwrap_or(true);
        let same_value =
            _close(row.get("value"), text.get("value")) || (row_val_none && text_val_none);
        if !(overlap || same_value) {
            continue;
        }
        let mut score: i64 = 4 * i64::from(same_refs)
            + 3 * i64::from(overlap && !same_refs)
            + 2 * i64::from(same_value);
        if category == "dimensions" {
            score += i64::from(_close(
                row.get("upper_deviation"),
                text.get("upper_deviation"),
            ));
            score += i64::from(_close(
                row.get("lower_deviation"),
                text.get("lower_deviation"),
            ));
        } else {
            let names_of = |m: &JsonMap<String, Value>| -> Vec<Option<String>> {
                m.get("datums")
                    .and_then(Value::as_array)
                    .map(|a| {
                        a.iter()
                            .map(|d| {
                                d.as_object()
                                    .and_then(|o| o.get("name"))
                                    .and_then(Value::as_str)
                                    .map(str::to_string)
                            })
                            .collect()
                    })
                    .unwrap_or_default()
            };
            score += i64::from(names_of(row) == names_of(text));
        }
        if score > best_score {
            best = Some(idx);
            best_score = score;
        }
    }
    best
}

// py: classifier/pmi.py::_fill_from_text @ 8520fa64662d
pub fn _fill_from_text(
    category: &str,
    row: &mut JsonMap<String, Value>,
    text: &JsonMap<String, Value>,
) {
    let value_fields: &[&str] = match category {
        "dimensions" => &["value", "upper_deviation", "lower_deviation", "limits"],
        "geometric_tolerances" => &["value", "zone_modifier_value", "max_value"],
        _ => &[],
    };
    let empty_fields: &[&str] = match category {
        "dimensions" => &["fit"],
        "geometric_tolerances" => &["datums", "material_modifier", "zone_shape", "zone_modifier"],
        _ => &[],
    };
    let mut filled: Vec<String> = Vec::new();
    if !row.contains_key("entity") {
        row.insert(
            "entity".to_string(),
            text.get("entity").cloned().unwrap_or(Value::Null),
        );
    }
    for &key in value_fields {
        let Some(value) = text.get(key).filter(|v| !v.is_null()) else {
            continue;
        };
        let current = row.get(key);
        let same = if value.is_object() {
            current == Some(value)
        } else {
            _close(current, Some(value))
        };
        if !same {
            row.insert(key.to_string(), value.clone());
            filled.push(key.to_string());
        }
    }
    for &key in empty_fields {
        let row_empty = row.get(key).map(|v| !value_is_truthy(v)).unwrap_or(true);
        if let Some(tv) = text.get(key).filter(|v| value_is_truthy(v)) {
            if row_empty {
                row.insert(key.to_string(), tv.clone());
                filled.push(key.to_string());
            }
        }
    }
    if category == "dimensions" && _type_unknown(row) {
        if let Some(tt) = text.get("type").filter(|v| value_is_truthy(v)) {
            row.insert("type".to_string(), tt.clone());
            row.insert(
                "kind".to_string(),
                text.get("kind").cloned().unwrap_or(Value::Null),
            );
            row.insert(
                "unit".to_string(),
                text.get("unit").cloned().unwrap_or(Value::Null),
            );
            filled.push("type".to_string());
        }
    }
    let row_refs: Vec<String> = row
        .get("refs")
        .and_then(Value::as_array)
        .map(|a| {
            a.iter()
                .filter_map(|v| v.as_str().map(str::to_string))
                .collect()
        })
        .unwrap_or_default();
    let text_refs: Vec<String> = text
        .get("refs")
        .and_then(Value::as_array)
        .map(|a| {
            a.iter()
                .filter_map(|v| v.as_str().map(str::to_string))
                .collect()
        })
        .unwrap_or_default();
    if category == "datums" && !row_refs.is_empty() {
        let rset: BTreeSet<&str> = row_refs.iter().map(String::as_str).collect();
        if text_refs.iter().any(|r| !rset.contains(r.as_str())) {
            let mut merged = row_refs.clone();
            merged.extend(text_refs.clone());
            _with_ids(row, &merged);
            filled.push("refs".to_string());
        }
    }
    let row_refs_now_empty = row
        .get("refs")
        .and_then(Value::as_array)
        .map(|a| a.is_empty())
        .unwrap_or(true);
    if row_refs_now_empty && !text_refs.is_empty() {
        for key in ["first_refs", "second_refs"] {
            if let Some(v) = text.get(key) {
                row.insert(key.to_string(), v.clone());
            }
        }
        row.insert(
            "unmapped_ref_count".to_string(),
            text.get("unmapped_ref_count")
                .cloned()
                .unwrap_or_else(|| Value::from(0)),
        );
        _with_ids(row, &text_refs);
        filled.push("refs".to_string());
    }
    let final_refs_empty = row
        .get("refs")
        .and_then(Value::as_array)
        .map(|a| a.is_empty())
        .unwrap_or(true);
    if final_refs_empty {
        let td = text
            .get("_detail")
            .and_then(Value::as_str)
            .map(str::to_string);
        let rd = row
            .get("_detail")
            .and_then(Value::as_str)
            .map(str::to_string);
        let geom_detail = [td.as_deref(), rd.as_deref()]
            .into_iter()
            .flatten()
            .find(|d| _GEOMETRY_DETAILS.contains(d))
            .map(str::to_string);
        let chosen = geom_detail.or(td).or(rd);
        if let Some(det) = chosen {
            row.insert("_detail".to_string(), Value::String(det));
        }
    }
    if !filled.is_empty() && row.get("source").and_then(Value::as_str) == Some("semantic") {
        let mut all_filled: BTreeSet<String> = row
            .get("filled_from_text")
            .and_then(Value::as_array)
            .map(|a| {
                a.iter()
                    .filter_map(|v| v.as_str().map(str::to_string))
                    .collect()
            })
            .unwrap_or_default();
        all_filled.extend(filled);
        row.insert(
            "filled_from_text".to_string(),
            serde_json::json!(all_filled.into_iter().collect::<Vec<_>>()),
        );
    }
}

#[cfg(test)]
mod ap242_pmi_tests {
    use super::*;
    use sc_occ::BRepAlgoAPI::BRepAlgoAPI_Cut;
    use sc_occ::BRepPrimAPI::BRepPrimAPI_MakeCylinder;
    use sc_occ::gp::{gp_Ax2, gp_Dir, gp_Pnt};
    use sc_occ::STEPControl::{STEPControl_AsIs, STEPControl_Writer};

    #[test]
    fn ap242_step_bytes_pmi_resolves_size_fits_and_edge_gtol_without_xcaf_error() {
        // Build a real 3D housing (Ø180 x 43 mm) with a Ø100 blind bore + Ø4 dowel hole + Ø3 dowel hole,
        // export to STEP, inject AP242 PMI (Ø100 -0.014/-0.036, Ø4 H7, Ø3 H7, plus edge straightness),
        // and verify `read_pmi` resolves ALL tolerances from in-memory bytes onto exact 0-based
        // `face:<idx>` / `edge:<idx>` targets with ZERO `xcaf_read_failed` / `pmi_unresolved` issues.
        let dir_z = gp_Dir::new(0.0, 0.0, 1.0).unwrap();
        let outer = BRepPrimAPI_MakeCylinder::new(
            &gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, 0.0), &dir_z).unwrap(),
            90.0,
            43.0,
        )
        .unwrap()
        .Shape()
        .unwrap();
        let bore_100 = BRepPrimAPI_MakeCylinder::new(
            &gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, 6.0), &dir_z).unwrap(),
            50.0,
            40.0,
        )
        .unwrap()
        .Shape()
        .unwrap();
        let hole_4 = BRepPrimAPI_MakeCylinder::new(
            &gp_Ax2::new(&gp_Pnt::new(65.0, 0.0, -1.0), &dir_z).unwrap(),
            2.0,
            45.0,
        )
        .unwrap()
        .Shape()
        .unwrap();
        let hole_3 = BRepPrimAPI_MakeCylinder::new(
            &gp_Ax2::new(&gp_Pnt::new(-65.0, 0.0, -1.0), &dir_z).unwrap(),
            1.5,
            45.0,
        )
        .unwrap()
        .Shape()
        .unwrap();
        let s1 = BRepAlgoAPI_Cut::new(&outer, &bore_100).unwrap().Shape().unwrap();
        let s2 = BRepAlgoAPI_Cut::new(&s1, &hole_4).unwrap().Shape().unwrap();
        let housing = BRepAlgoAPI_Cut::new(&s2, &hole_3).unwrap().Shape().unwrap();

        let mut writer = STEPControl_Writer::new();
        writer.Transfer(&housing, STEPControl_AsIs).unwrap();
        let base_bytes = writer.write_to_bytes("housing_back.step").unwrap();
        let base_text = String::from_utf8(base_bytes).unwrap();

        // Parse base STEP entities to locate the exact ADVANCED_FACE #ids for R=50, R=2, R=1.5
        // cylinders, the PRODUCT_DEFINITION_SHAPE #id, the SHAPE_REPRESENTATION #id, the length
        // unit #id, and an EDGE_CURVE #id.
        let step_base = StepText::__init__(base_text.as_bytes());
        let mut cyl_radius_by_surf: std::collections::HashMap<i64, f64> =
            std::collections::HashMap::new();
        for (&eid, types) in &step_base.types {
            if types.iter().any(|t| t == "CYLINDRICAL_SURFACE") {
                let p = step_base.params(eid, Some("CYLINDRICAL_SURFACE"));
                if let Some(r) = p.get(2).and_then(StepVal::as_f64) {
                    cyl_radius_by_surf.insert(eid, r);
                }
            }
        }
        let mut face_100: Option<i64> = None;
        let mut face_4: Option<i64> = None;
        let mut face_3: Option<i64> = None;
        let mut pds_id: Option<i64> = None;
        let mut sr_id: Option<i64> = None;
        let mut len_unit_id: Option<i64> = None;
        let mut sample_edge_id: Option<i64> = None;
        let mut max_id: i64 = 0;

        for (&eid, types) in &step_base.types {
            max_id = max_id.max(eid);
            if types.iter().any(|t| t == "ADVANCED_FACE") {
                let p = step_base.params(eid, Some("ADVANCED_FACE"));
                if let Some(surf_id) = p.get(2).and_then(StepVal::as_ref_id) {
                    if let Some(&r) = cyl_radius_by_surf.get(&surf_id) {
                        if (r - 50.0).abs() < 0.05 && face_100.is_none() {
                            face_100 = Some(eid);
                        } else if (r - 2.0).abs() < 0.05 && face_4.is_none() {
                            face_4 = Some(eid);
                        } else if (r - 1.5).abs() < 0.05 && face_3.is_none() {
                            face_3 = Some(eid);
                        }
                    }
                }
            } else if types.iter().any(|t| t == "PRODUCT_DEFINITION_SHAPE") && pds_id.is_none() {
                pds_id = Some(eid);
            } else if types
                .iter()
                .any(|t| t == "ADVANCED_BREP_SHAPE_REPRESENTATION" || t == "SHAPE_REPRESENTATION")
                && sr_id.is_none()
            {
                sr_id = Some(eid);
            } else if types.iter().any(|t| t == "LENGTH_UNIT") && len_unit_id.is_none() {
                len_unit_id = Some(eid);
            } else if types.iter().any(|t| t == "EDGE_CURVE") && sample_edge_id.is_none() {
                sample_edge_id = Some(eid);
            }
        }
        let face_100 = face_100.expect("Ø100 ADVANCED_FACE");
        let face_4 = face_4.expect("Ø4 ADVANCED_FACE");
        let face_3 = face_3.expect("Ø3 ADVANCED_FACE");
        let pds_id = pds_id.expect("PRODUCT_DEFINITION_SHAPE");
        let sr_id = sr_id.expect("SHAPE_REPRESENTATION");
        let len_unit_id = len_unit_id.expect("LENGTH_UNIT");
        let sample_edge_id = sample_edge_id.expect("EDGE_CURVE");

        // Inject authentic AP242 PMI entities right before ENDSEC; of DATA;
        let b = max_id + 100;
        let pmi_block = format!(
            "#{b0}=SHAPE_ASPECT('bore_100','',#{pds},.T.);\n\
             #{b1}=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{b0},#{sr},#{f100});\n\
             #{b2}=DIMENSIONAL_SIZE(#{b0},'diameter');\n\
             #{b3}=(LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(100.0),#{u})MEASURE_REPRESENTATION_ITEM()REPRESENTATION_ITEM('nominal'));\n\
             #{b4}=SHAPE_DIMENSION_REPRESENTATION('',(#{b3}),$);\n\
             #{b5}=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#{b2},#{b4});\n\
             #{b6}=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(-0.036),#{u});\n\
             #{b7}=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(-0.014),#{u});\n\
             #{b8}=TOLERANCE_VALUE(#{b6},#{b7});\n\
             #{b9}=PLUS_MINUS_TOLERANCE(#{b8},#{b2});\n\
             #{b10}=SHAPE_ASPECT('dowel_4','',#{pds},.T.);\n\
             #{b11}=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{b10},#{sr},#{f4});\n\
             #{b12}=DIMENSIONAL_SIZE(#{b10},'diameter');\n\
             #{b13}=(LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(4.0),#{u})MEASURE_REPRESENTATION_ITEM()REPRESENTATION_ITEM('nominal'));\n\
             #{b14}=SHAPE_DIMENSION_REPRESENTATION('',(#{b13}),$);\n\
             #{b15}=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#{b12},#{b14});\n\
             #{b16}=LIMITS_AND_FITS('H','hole','7','');\n\
             #{b17}=PLUS_MINUS_TOLERANCE(#{b16},#{b12});\n\
             #{b18}=SHAPE_ASPECT('dowel_3','',#{pds},.T.);\n\
             #{b19}=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{b18},#{sr},#{f3});\n\
             #{b20}=DIMENSIONAL_SIZE(#{b18},'diameter');\n\
             #{b21}=(LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(3.0),#{u})MEASURE_REPRESENTATION_ITEM()REPRESENTATION_ITEM('nominal'));\n\
             #{b22}=SHAPE_DIMENSION_REPRESENTATION('',(#{b21}),$);\n\
             #{b23}=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#{b20},#{b22});\n\
             #{b24}=LIMITS_AND_FITS('H','hole','7','');\n\
             #{b25}=PLUS_MINUS_TOLERANCE(#{b24},#{b20});\n\
             #{b26}=SHAPE_ASPECT('edge_straight','',#{pds},.T.);\n\
             #{b27}=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{b26},#{sr},#{edge});\n\
             #{b28}=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.02),#{u});\n\
             #{b29}=STRAIGHTNESS_TOLERANCE('','',#{b28},#{b26});\n",
            b0 = b,
            b1 = b + 1,
            b2 = b + 2,
            b3 = b + 3,
            b4 = b + 4,
            b5 = b + 5,
            b6 = b + 6,
            b7 = b + 7,
            b8 = b + 8,
            b9 = b + 9,
            b10 = b + 10,
            b11 = b + 11,
            b12 = b + 12,
            b13 = b + 13,
            b14 = b + 14,
            b15 = b + 15,
            b16 = b + 16,
            b17 = b + 17,
            b18 = b + 18,
            b19 = b + 19,
            b20 = b + 20,
            b21 = b + 21,
            b22 = b + 22,
            b23 = b + 23,
            b24 = b + 24,
            b25 = b + 25,
            b26 = b + 26,
            b27 = b + 27,
            b28 = b + 28,
            b29 = b + 29,
            pds = pds_id,
            sr = sr_id,
            u = len_unit_id,
            f100 = face_100,
            f4 = face_4,
            f3 = face_3,
            edge = sample_edge_id,
        );

        let ap242_text = base_text
            .replace(
                "AUTOMOTIVE_DESIGN",
                "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF",
            )
            .replace("ENDSEC;\nEND-ISO-10303-21;", &format!("{pmi_block}ENDSEC;\nEND-ISO-10303-21;"));
        let ap242_bytes = ap242_text.into_bytes();

        // 1. Read PMI from IN-MEMORY bytes with a virtual non-existent path (exact D2O upload path!).
        let pmi = read_pmi(
            Path::new("virtual_nonexistent_housing_back.step"),
            Some(&ap242_bytes),
            true,
        );
        assert_eq!(pmi.get("schema").and_then(Value::as_str), Some("AP242"));
        let unresolved = pmi
            .get("unresolved")
            .and_then(Value::as_array)
            .expect("unresolved array");
        assert!(
            unresolved.is_empty(),
            "expected ZERO unresolved/xcaf_read_failed PMI items, got: {unresolved:?}"
        );

        let dims = pmi
            .get("dimensions")
            .and_then(Value::as_array)
            .expect("dimensions array");
        assert_eq!(dims.len(), 3, "expected all 3 AP242 size dimensions resolved: {dims:?}");

        // Verify exact 0-based face:<idx> alignment against `load_step_geometry_from_bytes`!
        let geom = crate::geometry_loader::load_step_geometry_from_bytes(
            &ap242_bytes,
            "housing_back.step",
            None,
        )
        .expect("load ap242 geometry");
        let face_by_idx: std::collections::HashMap<i64, &crate::models::FaceFeature> = geom
            .face_features
            .iter()
            .map(|f| (f.index, f))
            .collect();

        let dim_100 = dims
            .iter()
            .find(|d| d.get("value").and_then(Value::as_f64) == Some(100.0))
            .expect("Ø100 dimension");
        assert_eq!(dim_100.get("upper_deviation").and_then(Value::as_f64), Some(-0.014));
        assert_eq!(dim_100.get("lower_deviation").and_then(Value::as_f64), Some(-0.036));
        let fid_100 = dim_100["face_ids"][0].as_i64().expect("Ø100 face_id");
        assert_eq!(face_by_idx[&fid_100].surface_type, "cylinder");
        assert!((face_by_idx[&fid_100].radius.unwrap() - 50.0).abs() < 0.05);

        let dim_4 = dims
            .iter()
            .find(|d| d.get("value").and_then(Value::as_f64) == Some(4.0))
            .expect("Ø4 H7 dimension");
        assert_eq!(dim_4["fit"]["code"].as_str(), Some("H7"));
        let fid_4 = dim_4["face_ids"][0].as_i64().expect("Ø4 face_id");
        assert_eq!(face_by_idx[&fid_4].surface_type, "cylinder");
        assert!((face_by_idx[&fid_4].radius.unwrap() - 2.0).abs() < 0.05);

        let dim_3 = dims
            .iter()
            .find(|d| d.get("value").and_then(Value::as_f64) == Some(3.0))
            .expect("Ø3 H7 dimension");
        assert_eq!(dim_3["fit"]["code"].as_str(), Some("H7"));
        let fid_3 = dim_3["face_ids"][0].as_i64().expect("Ø3 face_id");
        assert_eq!(face_by_idx[&fid_3].surface_type, "cylinder");
        assert!((face_by_idx[&fid_3].radius.unwrap() - 1.5).abs() < 0.05);

        // Verify EDGE_CURVE straightness GD&T resolved to an exact 0-based `edge:<idx>`!
        let gts = pmi
            .get("geometric_tolerances")
            .and_then(Value::as_array)
            .expect("geometric_tolerances array");
        assert_eq!(gts.len(), 1, "expected 1 resolved edge straightness GT: {gts:?}");
        assert_eq!(gts[0].get("type").and_then(Value::as_str), Some("straightness"));
        assert!(
            !gts[0]["edge_ids"].as_array().unwrap().is_empty(),
            "edge straightness must resolve onto exact edge_ids: {:?}",
            gts[0]
        );
    }
}
