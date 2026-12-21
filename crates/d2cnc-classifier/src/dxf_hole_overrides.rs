use std::f64::consts::PI;

use sc_py::{
    py_json_dumps_canonical, py_round, py_sha256_hex, py_strip, py_sum_f64, BTreeSet, IndexMap,
    IndexSet, JsonMap, ScError, ScResult, Value,
};

pub const HOLE_OVERRIDES_VERSION: &str = "dxf-hole-overrides/v1";
pub const CAPABILITY: &str = "dxf_hole_overrides_v1";
pub const ACTIONS: &[&str] = &["pilot", "omit"];
pub const MAX_OVERRIDES: usize = 2000;

pub const CIRCULARITY_TOLERANCE_MM: f64 = 0.02;
pub const CIRCULARITY_TOLERANCE_RATIO: f64 = 0.002;
pub const DIAMETER_TOLERANCE_MM: f64 = 0.05;
pub const DIAMETER_TOLERANCE_RATIO: f64 = 0.01;
pub const PREVIEW_CIRCLE_POINTS: usize = 72;

pub fn max_chord_ratio() -> f64 {
    2.0 * 15.0_f64.to_radians().sin()
}

pub fn not_applied_message(reason: &str) -> &'static str {
    match reason {
        "feature_register_unavailable" => {
            "The part record has no feature register. Classify the part again."
        }
        "flat_pattern_unavailable" => "The blank has no flat pattern.",
        "flat_pattern_hole_map_unavailable" => {
            "The flat pattern has no contour sources. Classify the part again with the current engine."
        }
        "feature_not_found" => "The feature id is not in the feature register.",
        "feature_not_hole" => {
            "The feature is not a hole. Only hole:N features can have an override."
        }
        "hole_not_in_flat_pattern" => {
            "No inner cut contour of the flat pattern belongs to this hole."
        }
        "ambiguous_flat_contour" => {
            "More than one inner cut contour belongs to this hole."
        }
        "contour_clipped" => "The hole contour is cut by a bend zone in the flat pattern.",
        "contour_not_circular" => "The cut contour of this hole is not a circle.",
        "contour_diameter_mismatch" => {
            "The cut contour diameter does not agree with the hole diameter."
        }
        "thickness_unknown" => {
            "The sheet thickness is not known, so the pilot cannot be checked."
        }
        "pilot_below_thickness" => "The pilot diameter is less than the sheet thickness.",
        "pilot_not_smaller_than_hole" => {
            "The pilot diameter is not less than the hole diameter."
        }
        _ => "",
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HoleOverrideRequestError {
    pub code: String,
    pub message: String,
}

impl HoleOverrideRequestError {
    // py: classifier/dxf_hole_overrides.py::HoleOverrideRequestError.__init__ @ dea6deab3a16
    pub fn __init__(message: impl Into<String>) -> Self {
        Self {
            code: "invalid_hole_overrides".to_string(),
            message: message.into(),
        }
    }
}

impl From<HoleOverrideRequestError> for ScError {
    fn from(err: HoleOverrideRequestError) -> Self {
        ScError::custom("HoleOverrideRequestError", err.message)
    }
}

// py: classifier/dxf_hole_overrides.py::parse_hole_overrides @ 46978a33e918
pub fn parse_hole_overrides(value: Option<&Value>) -> ScResult<Vec<JsonMap<String, Value>>> {
    let Some(val) = value else {
        return Ok(Vec::new());
    };
    if val.is_null() {
        return Ok(Vec::new());
    }
    let Some(items) = val.as_array() else {
        return Err(HoleOverrideRequestError::__init__("hole_overrides must be a list").into());
    };
    if items.len() > MAX_OVERRIDES {
        return Err(HoleOverrideRequestError::__init__(format!(
            "hole_overrides has more than {MAX_OVERRIDES} items"
        ))
        .into());
    }

    let mut result: Vec<JsonMap<String, Value>> = Vec::new();
    let mut seen: IndexSet<String> = IndexSet::new();

    for (index, item_val) in items.iter().enumerate() {
        let where_ = format!("hole_overrides[{index}]");
        let Some(item) = item_val.as_object() else {
            return Err(
                HoleOverrideRequestError::__init__(format!("{where_} must be an object")).into(),
            );
        };
        let unknown: BTreeSet<&str> = item
            .keys()
            .map(|k| k.as_str())
            .filter(|k| !matches!(*k, "feature_id" | "action" | "pilot_diameter_mm"))
            .collect();
        if !unknown.is_empty() {
            let joined: Vec<&str> = unknown.into_iter().collect();
            return Err(HoleOverrideRequestError::__init__(format!(
                "{where_} has unknown fields: {}",
                joined.join(", ")
            ))
            .into());
        }
        let feature_id_raw = item.get("feature_id").and_then(|v| v.as_str());
        let Some(fid_raw) = feature_id_raw else {
            return Err(HoleOverrideRequestError::__init__(format!(
                "{where_}.feature_id must be a non-empty string"
            ))
            .into());
        };
        let feature_id = py_strip(fid_raw, None).to_string();
        if feature_id.is_empty() {
            return Err(HoleOverrideRequestError::__init__(format!(
                "{where_}.feature_id must be a non-empty string"
            ))
            .into());
        }
        if seen.contains(&feature_id) {
            return Err(HoleOverrideRequestError::__init__(format!(
                "{where_}.feature_id {feature_id} is repeated"
            ))
            .into());
        }
        seen.insert(feature_id.clone());

        let action = item.get("action").and_then(|v| v.as_str());
        let Some(action_s) = action.filter(|a| ACTIONS.contains(a)) else {
            return Err(HoleOverrideRequestError::__init__(format!(
                "{where_}.action must be one of: {}",
                ACTIONS.join(", ")
            ))
            .into());
        };

        let mut entry = JsonMap::new();
        entry.insert("feature_id".to_string(), Value::String(feature_id));
        entry.insert("action".to_string(), Value::String(action_s.to_string()));

        let pilot = item.get("pilot_diameter_mm");
        if action_s == "pilot" {
            let pilot_num = match pilot {
                Some(Value::Number(n)) => n.as_f64(),
                _ => None,
            };
            match pilot_num {
                Some(p) if p.is_finite() && p > 0.0 => {
                    entry.insert("pilot_diameter_mm".to_string(), Value::from(py_round(p, 6)));
                }
                _ => {
                    return Err(HoleOverrideRequestError::__init__(format!(
                        "{where_}.pilot_diameter_mm must be a positive number for action pilot"
                    ))
                    .into());
                }
            }
        } else if !matches!(pilot, None | Some(Value::Null)) {
            return Err(HoleOverrideRequestError::__init__(format!(
                "{where_}.pilot_diameter_mm is only allowed for action pilot"
            ))
            .into());
        }
        result.push(entry);
    }

    result.sort_by(|a, b| {
        let ka = a.get("feature_id").and_then(|v| v.as_str()).unwrap_or("");
        let kb = b.get("feature_id").and_then(|v| v.as_str()).unwrap_or("");
        ka.cmp(kb)
    });
    Ok(result)
}

// py: classifier/dxf_hole_overrides.py::request_sha256 @ bd81c0b689a2
pub fn request_sha256(overrides: &[JsonMap<String, Value>]) -> String {
    let mut payload = JsonMap::new();
    payload.insert(
        "version".to_string(),
        Value::String(HOLE_OVERRIDES_VERSION.to_string()),
    );
    payload.insert(
        "hole_overrides".to_string(),
        Value::Array(overrides.iter().cloned().map(Value::Object).collect()),
    );
    let text = py_json_dumps_canonical(&Value::Object(payload));
    py_sha256_hex(text.as_bytes())
}

// py: classifier/dxf_hole_overrides.py::plan_hole_overrides @ 6ef046cde5de
pub fn plan_hole_overrides(
    blank: &JsonMap<String, Value>,
    register_features: Option<&[Value]>,
    overrides: &[JsonMap<String, Value>],
) -> Option<JsonMap<String, Value>> {
    if overrides.is_empty() {
        return None;
    }
    let pattern = blank.get("flat_pattern").and_then(|v| v.as_object());
    let contours: Vec<Value> = pattern
        .and_then(|p| p.get("internal_contours"))
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    let sources = pattern
        .and_then(|p| p.get("internal_contour_sources"))
        .and_then(|v| v.as_array());

    let mut features: IndexMap<String, &JsonMap<String, Value>> = IndexMap::new();
    if let Some(reg_feats) = register_features {
        for feat_val in reg_feats {
            if let Some(feat) = feat_val.as_object() {
                if let Some(id_val) = feat.get("id") {
                    if !id_val.is_null() {
                        let id_str = match id_val {
                            Value::String(s) => s.clone(),
                            other => other.to_string(),
                        };
                        features.insert(id_str, feat);
                    }
                }
            }
        }
    }

    let thickness = _number(blank.get("thickness"));
    let mut applied: Vec<Value> = Vec::new();
    let mut not_applied: Vec<Value> = Vec::new();
    let mut contour_actions: JsonMap<String, Value> = JsonMap::new();

    let push_refuse = |not_applied: &mut Vec<Value>,
                       entry: &JsonMap<String, Value>,
                       reason: &str,
                       details: Vec<(&str, Value)>| {
        let mut item = JsonMap::new();
        item.insert(
            "feature_id".to_string(),
            entry.get("feature_id").cloned().unwrap_or(Value::Null),
        );
        item.insert(
            "action".to_string(),
            entry.get("action").cloned().unwrap_or(Value::Null),
        );
        item.insert("reason".to_string(), Value::String(reason.to_string()));
        item.insert(
            "message".to_string(),
            Value::String(not_applied_message(reason).to_string()),
        );
        for (k, v) in details {
            item.insert(k.to_string(), v);
        }
        not_applied.push(Value::Object(item));
    };

    for entry in overrides {
        let feature_id = entry
            .get("feature_id")
            .and_then(|v| v.as_str())
            .unwrap_or("");
        let action = entry.get("action").and_then(|v| v.as_str()).unwrap_or("");

        if register_features.is_none() {
            push_refuse(
                &mut not_applied,
                entry,
                "feature_register_unavailable",
                vec![],
            );
            continue;
        }
        if pattern.is_none() || contours.is_empty() {
            push_refuse(&mut not_applied, entry, "flat_pattern_unavailable", vec![]);
            continue;
        }
        let Some(sources_arr) = sources else {
            push_refuse(
                &mut not_applied,
                entry,
                "flat_pattern_hole_map_unavailable",
                vec![],
            );
            continue;
        };
        if sources_arr.len() != contours.len() {
            push_refuse(
                &mut not_applied,
                entry,
                "flat_pattern_hole_map_unavailable",
                vec![],
            );
            continue;
        }
        let Some(&feature) = features.get(feature_id) else {
            push_refuse(&mut not_applied, entry, "feature_not_found", vec![]);
            continue;
        };
        let kind_str = feature.get("kind").and_then(|v| v.as_str()).unwrap_or("");
        if !feature_id.starts_with("hole:") || !kind_str.starts_with("hole") {
            push_refuse(&mut not_applied, entry, "feature_not_hole", vec![]);
            continue;
        }
        let hole_faces: IndexSet<i64> = feature
            .get("face_ids")
            .and_then(|v| v.as_array())
            .map(|arr| arr.iter().filter_map(val_to_i64).collect())
            .unwrap_or_default();

        let matches: Vec<usize> = sources_arr
            .iter()
            .enumerate()
            .filter_map(|(index, source_val)| {
                let source = source_val.as_object()?;
                let wall_ids = source.get("wall_face_ids")?.as_array()?;
                let overlaps = wall_ids
                    .iter()
                    .filter_map(val_to_i64)
                    .any(|f| hole_faces.contains(&f));
                if overlaps {
                    Some(index)
                } else {
                    None
                }
            })
            .collect();

        if matches.is_empty() {
            push_refuse(&mut not_applied, entry, "hole_not_in_flat_pattern", vec![]);
            continue;
        }
        if matches.len() > 1 {
            let indices_val = Value::Array(
                matches
                    .iter()
                    .map(|&i| Value::Number((i as i64).into()))
                    .collect(),
            );
            push_refuse(
                &mut not_applied,
                entry,
                "ambiguous_flat_contour",
                vec![("contour_indices", indices_val)],
            );
            continue;
        }
        let index = matches[0];
        let source_obj = sources_arr[index].as_object();
        if source_obj
            .and_then(|s| s.get("clipped"))
            .map(is_truthy)
            .unwrap_or(false)
        {
            push_refuse(
                &mut not_applied,
                entry,
                "contour_clipped",
                vec![("contour_index", Value::Number((index as i64).into()))],
            );
            continue;
        }

        let walls: IndexSet<i64> = source_obj
            .and_then(|s| s.get("wall_face_ids"))
            .and_then(|v| v.as_array())
            .map(|arr| arr.iter().filter_map(val_to_i64).collect())
            .unwrap_or_default();
        let circle = _fit_circle(&_points(Some(&contours[index])));
        let walls_subset = walls.iter().all(|w| hole_faces.contains(w));
        let Some((center, radius, deviation)) = circle else {
            push_refuse(
                &mut not_applied,
                entry,
                "contour_not_circular",
                vec![("contour_index", Value::Number((index as i64).into()))],
            );
            continue;
        };
        if !walls_subset {
            push_refuse(
                &mut not_applied,
                entry,
                "contour_not_circular",
                vec![("contour_index", Value::Number((index as i64).into()))],
            );
            continue;
        }
        let diameter = 2.0 * radius;
        let circ_tol = CIRCULARITY_TOLERANCE_MM.max(CIRCULARITY_TOLERANCE_RATIO * diameter);
        if deviation > circ_tol {
            push_refuse(
                &mut not_applied,
                entry,
                "contour_not_circular",
                vec![
                    ("contour_index", Value::Number((index as i64).into())),
                    ("max_deviation_mm", Value::from(py_round(deviation, 6))),
                ],
            );
            continue;
        }
        let nominal = _number(
            feature
                .get("nominal")
                .and_then(|v| v.as_object())
                .and_then(|m| m.get("diameter_mm")),
        );
        if let Some(nom) = nominal {
            let diam_tol = DIAMETER_TOLERANCE_MM.max(DIAMETER_TOLERANCE_RATIO * nom);
            if (nom - diameter).abs() > diam_tol {
                push_refuse(
                    &mut not_applied,
                    entry,
                    "contour_diameter_mismatch",
                    vec![
                        ("contour_index", Value::Number((index as i64).into())),
                        ("contour_diameter_mm", Value::from(py_round(diameter, 6))),
                        ("hole_diameter_mm", Value::from(py_round(nom, 6))),
                    ],
                );
                continue;
            }
        }
        let hole_diameter = py_round(nominal.unwrap_or(diameter), 6);
        let center_mm = vec![py_round(center.0, 6), py_round(center.1, 6)];
        let center_mm_val = Value::Array(center_mm.iter().copied().map(Value::from).collect());

        if action == "pilot" {
            let pilot = entry
                .get("pilot_diameter_mm")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0);
            let Some(thick) = thickness.filter(|&t| t > 0.0) else {
                push_refuse(
                    &mut not_applied,
                    entry,
                    "thickness_unknown",
                    vec![("contour_index", Value::Number((index as i64).into()))],
                );
                continue;
            };
            if pilot < thick - 1e-9 {
                push_refuse(
                    &mut not_applied,
                    entry,
                    "pilot_below_thickness",
                    vec![
                        ("contour_index", Value::Number((index as i64).into())),
                        ("pilot_diameter_mm", Value::from(pilot)),
                        ("thickness_mm", Value::from(py_round(thick, 6))),
                    ],
                );
                continue;
            }
            if pilot >= hole_diameter - 1e-9 {
                push_refuse(
                    &mut not_applied,
                    entry,
                    "pilot_not_smaller_than_hole",
                    vec![
                        ("contour_index", Value::Number((index as i64).into())),
                        ("pilot_diameter_mm", Value::from(pilot)),
                        ("hole_diameter_mm", Value::from(hole_diameter)),
                    ],
                );
                continue;
            }

            let mut act = JsonMap::new();
            act.insert("action".to_string(), Value::String("pilot".to_string()));
            act.insert("center".to_string(), center_mm_val.clone());
            act.insert("diameter_mm".to_string(), Value::from(pilot));
            contour_actions.insert(index.to_string(), Value::Object(act));

            let mut app = JsonMap::new();
            app.insert(
                "feature_id".to_string(),
                Value::String(feature_id.to_string()),
            );
            app.insert("action".to_string(), Value::String("pilot".to_string()));
            app.insert("diameter_mm".to_string(), Value::from(pilot));
            app.insert("hole_diameter_mm".to_string(), Value::from(hole_diameter));
            app.insert("center_mm".to_string(), center_mm_val);
            app.insert(
                "contour_index".to_string(),
                Value::Number((index as i64).into()),
            );
            applied.push(Value::Object(app));
        } else {
            let mut act = JsonMap::new();
            act.insert("action".to_string(), Value::String("omit".to_string()));
            act.insert("center".to_string(), center_mm_val.clone());
            act.insert("diameter_mm".to_string(), Value::Null);
            contour_actions.insert(index.to_string(), Value::Object(act));

            let mut app = JsonMap::new();
            app.insert(
                "feature_id".to_string(),
                Value::String(feature_id.to_string()),
            );
            app.insert("action".to_string(), Value::String("omit".to_string()));
            app.insert("diameter_mm".to_string(), Value::Null);
            app.insert("hole_diameter_mm".to_string(), Value::from(hole_diameter));
            app.insert("center_mm".to_string(), center_mm_val);
            app.insert(
                "contour_index".to_string(),
                Value::Number((index as i64).into()),
            );
            applied.push(Value::Object(app));
        }
    }

    let mut out = JsonMap::new();
    out.insert(
        "version".to_string(),
        Value::String(HOLE_OVERRIDES_VERSION.to_string()),
    );
    out.insert(
        "request_sha256".to_string(),
        Value::String(request_sha256(overrides)),
    );
    out.insert("applied".to_string(), Value::Array(applied));
    out.insert("not_applied".to_string(), Value::Array(not_applied));
    out.insert(
        "contour_actions".to_string(),
        Value::Object(contour_actions),
    );
    Some(out)
}

// py: classifier/dxf_hole_overrides.py::report @ edb5db08c3f9
pub fn report(plan: Option<&JsonMap<String, Value>>) -> Option<JsonMap<String, Value>> {
    let plan = plan?;
    let mut out = JsonMap::new();
    for (key, value) in plan {
        if key != "contour_actions" {
            out.insert(key.clone(), value.clone());
        }
    }
    Some(out)
}

// py: classifier/dxf_hole_overrides.py::blank_with_overrides @ 1967ec552fcf
pub fn blank_with_overrides(
    blank: &JsonMap<String, Value>,
    plan: Option<&JsonMap<String, Value>>,
) -> JsonMap<String, Value> {
    let actions = plan
        .and_then(|p| p.get("contour_actions"))
        .and_then(|v| v.as_object());
    let Some(actions_map) = actions.filter(|m| !m.is_empty()) else {
        return blank.clone();
    };
    let mut result = blank.clone();
    let mut pattern = blank
        .get("flat_pattern")
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    let contours = pattern
        .get("internal_contours")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    let sources = pattern
        .get("internal_contour_sources")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    let curves = pattern
        .get("internal_contour_curves")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();

    let mut kept_contours: Vec<Value> = Vec::new();
    let mut kept_sources: Vec<Value> = Vec::new();
    let mut kept_curves: Vec<Value> = Vec::new();
    for (index, contour) in contours.into_iter().enumerate() {
        let action = actions_map
            .get(&index.to_string())
            .and_then(|v| v.as_object());
        let source = sources.get(index).cloned().unwrap_or(Value::Null);
        let curve = curves.get(index).cloned().unwrap_or(Value::Null);
        match action {
            None => {
                kept_contours.push(contour);
                kept_sources.push(source);
                kept_curves.push(curve);
            }
            Some(act) if act.get("action").and_then(|v| v.as_str()) == Some("pilot") => {
                let center_arr = act
                    .get("center")
                    .and_then(|v| v.as_array())
                    .map(|a| {
                        [
                            a.first().and_then(|x| x.as_f64()).unwrap_or(0.0),
                            a.get(1).and_then(|x| x.as_f64()).unwrap_or(0.0),
                        ]
                    })
                    .unwrap_or([0.0, 0.0]);
                let diam = act
                    .get("diameter_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(0.0);
                let pts = circle_points(center_arr, diam / 2.0, PREVIEW_CIRCLE_POINTS);
                let pts_val = Value::Array(
                    pts.into_iter()
                        .map(|p| Value::Array(vec![Value::from(p[0]), Value::from(p[1])]))
                        .collect(),
                );
                kept_contours.push(pts_val);
                kept_sources.push(source);
                kept_curves.push(crate::contour_curves::contour_curve_to_value(
                    &crate::contour_curves::ContourCurve::Circle {
                        center: center_arr,
                        radius: diam / 2.0,
                    },
                ));
            }
            Some(_) => {}
        }
    }
    pattern.insert("internal_contours".to_string(), Value::Array(kept_contours));
    if pattern.contains_key("internal_contour_sources") {
        pattern.insert(
            "internal_contour_sources".to_string(),
            Value::Array(kept_sources),
        );
    }
    if pattern.contains_key("internal_contour_curves")
        || kept_curves.iter().any(|v| !v.is_null())
    {
        pattern.insert(
            "internal_contour_curves".to_string(),
            Value::Array(kept_curves),
        );
    }
    result.insert("flat_pattern".to_string(), Value::Object(pattern));
    result
}

// py: classifier/dxf_hole_overrides.py::circle_points @ 8a061e935cdd
pub fn circle_points(center: [f64; 2], radius: f64, count: usize) -> Vec<[f64; 2]> {
    let mut pts = Vec::with_capacity(count);
    for step in 0..count {
        let angle = 2.0 * PI * (step as f64) / (count as f64);
        let x = py_round(center[0] + radius * angle.cos(), 6);
        let y = py_round(center[1] + radius * angle.sin(), 6);
        pts.push([x, y]);
    }
    pts
}

// py: classifier/dxf_hole_overrides.py::_fit_circle @ 737ea1deb6a7
pub fn _fit_circle(points: &[(f64, f64)]) -> Option<((f64, f64), f64, f64)> {
    if points.len() < 3 {
        return None;
    }
    let xs: Vec<f64> = points.iter().map(|&(x, _)| x).collect();
    let ys: Vec<f64> = points.iter().map(|&(_, y)| y).collect();
    let n = points.len() as f64;
    let mean_x = py_sum_f64(xs, 0.0) / n;
    let mean_y = py_sum_f64(ys, 0.0) / n;
    let mut suu = 0.0;
    let mut suv = 0.0;
    let mut svv = 0.0;
    let mut suuu = 0.0;
    let mut svvv = 0.0;
    let mut suvv = 0.0;
    let mut svuu = 0.0;
    for &(x, y) in points {
        let u = x - mean_x;
        let v = y - mean_y;
        suu += u * u;
        suv += u * v;
        svv += v * v;
        suuu += u * u * u;
        svvv += v * v * v;
        suvv += u * v * v;
        svuu += v * u * u;
    }
    let determinant = suu * svv - suv * suv;
    if determinant.abs() < 1e-18 {
        return None;
    }
    let rhs_u = 0.5 * (suuu + suvv);
    let rhs_v = 0.5 * (svvv + svuu);
    let center_u = (rhs_u * svv - rhs_v * suv) / determinant;
    let center_v = (suu * rhs_v - suv * rhs_u) / determinant;
    let center = (center_u + mean_x, center_v + mean_y);
    let distances: Vec<f64> = points
        .iter()
        .map(|&(x, y)| sc_py::py_hypot(x - center.0, y - center.1))
        .collect();
    let radius = py_sum_f64(distances.iter().copied(), 0.0) / (distances.len() as f64);
    if !radius.is_finite() || radius <= 0.0 {
        return None;
    }
    let mut deviation = 0.0_f64;
    for &distance in &distances {
        let d = (distance - radius).abs();
        if d > deviation {
            deviation = d;
        }
    }
    let mut longest_chord = 0.0_f64;
    for i in 0..points.len() {
        let first = points[i];
        let second = points[(i + 1) % points.len()];
        let chord = sc_py::py_hypot(second.0 - first.0, second.1 - first.1);
        if chord > longest_chord {
            longest_chord = chord;
        }
    }
    if longest_chord > max_chord_ratio() * radius && radius > deviation {
        deviation = radius;
    }
    Some((center, radius, deviation))
}

// py: classifier/dxf_hole_overrides.py::_points @ 6ea4efc466d1
pub fn _points(values: Option<&Value>) -> Vec<(f64, f64)> {
    let mut result = Vec::new();
    let Some(arr) = values.and_then(|v| v.as_array()) else {
        return result;
    };
    for value in arr {
        if let Some(pair) = value.as_array() {
            if pair.len() >= 2 {
                if let (Some(x), Some(y)) = (val_to_f64(&pair[0]), val_to_f64(&pair[1])) {
                    result.push((x, y));
                }
            }
        } else if let Some(obj) = value.as_object() {
            let x = obj
                .get("x")
                .filter(|v| is_truthy(v))
                .and_then(val_to_f64)
                .unwrap_or(0.0);
            let y = obj
                .get("y")
                .filter(|v| is_truthy(v))
                .and_then(val_to_f64)
                .unwrap_or(0.0);
            result.push((x, y));
        }
    }
    result
}

// py: classifier/dxf_hole_overrides.py::_number @ d4d9fe37d859
pub fn _number(value: Option<&Value>) -> Option<f64> {
    let val = value?;
    let number = val_to_f64(val)?;
    if number.is_finite() {
        Some(number)
    } else {
        None
    }
}

fn is_truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().map(|f| f != 0.0).unwrap_or(false),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    }
}

fn val_to_i64(v: &Value) -> Option<i64> {
    match v {
        Value::Number(n) => n.as_i64().or_else(|| n.as_f64().map(|f| f as i64)),
        Value::Bool(b) => Some(if *b { 1 } else { 0 }),
        Value::String(s) => s.trim().parse::<i64>().ok(),
        _ => None,
    }
}

fn val_to_f64(v: &Value) -> Option<f64> {
    match v {
        Value::Number(n) => n.as_f64(),
        Value::Bool(b) => Some(if *b { 1.0 } else { 0.0 }),
        Value::String(s) => s.trim().parse::<f64>().ok(),
        _ => None,
    }
}
