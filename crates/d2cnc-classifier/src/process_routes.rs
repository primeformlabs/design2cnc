use sc_py::{py_sum_f64, IndexMap, IndexSet, JsonMap, Value};

pub const CAPABILITY: &str = "process_routes_v1";
pub const VERSION: i64 = 1;
pub const ALGORITHM: &str = "ordered_process_steps/v1";

pub const LASER_CUTTING: &str = "laser_cutting";
pub const BENDING: &str = "bending";
pub const CNC_TURNING: &str = "cnc_turning";
pub const CNC_MILLING: &str = "cnc_milling";
pub const CNC_MILLING_5AXIS: &str = "cnc_milling_5axis";
pub const WIRE_EDM: &str = "wire_edm";
pub const SINKER_EDM: &str = "sinker_edm";
pub const EDM_PROCESSES: &[&str] = &[WIRE_EDM, SINKER_EDM];

pub const BAR: &str = "bar";
pub const SHEET: &str = "sheet";
pub const BLOCK: &str = "block";
pub const PREVIOUS: &str = "previous";

pub const MILLING_FALLBACK: &str = "milling_fallback";
pub const FLAT_THROUGH_PROFILE: &str = "flat_through_profile";
pub const LASER_THROUGH_PROFILE: &str = "laser_through_profile";
pub const TURNED_EXTERIOR_TURN_MILL: &str = "turned_exterior_turn_mill";
pub const UNDECIDED: &str = "classifier_undecided";
pub const UNDECIDED_TURNING: &str = "classifier_undecided_spindle_axis";

pub const _FALLBACK_FAMILIES: &[&str] = &["turning", "turn_mill", "milling", "mill_5axis"];
pub const _HOLE_KINDS: &[&str] = &["hole_through", "hole_blind"];
pub const _AXIS_SINE: f64 = 1e-4;
pub const _AXIS_DISTANCE_MM: f64 = 1e-3;

// py: classifier/process_routes.py::_step @ ea118e8c4321
pub fn _step(process: &str, start: &str, features: &[String]) -> JsonMap<String, Value> {
    let mut unique: IndexSet<String> = IndexSet::new();
    for f in features {
        unique.insert(f.clone());
    }
    let feat_vals: Vec<Value> = unique.into_iter().map(Value::String).collect();
    let mut out = JsonMap::new();
    out.insert("process".to_string(), Value::String(process.to_string()));
    out.insert("start".to_string(), Value::String(start.to_string()));
    out.insert("features".to_string(), Value::Array(feat_vals));
    out
}

// py: classifier/process_routes.py::_route @ b886b0e38b2c
pub fn _route(
    steps: Vec<JsonMap<String, Value>>,
    evidence: Option<&str>,
) -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    out.insert(
        "steps".to_string(),
        Value::Array(steps.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "evidence".to_string(),
        match evidence {
            Some(e) => Value::String(e.to_string()),
            None => Value::Null,
        },
    );
    out
}

// py: classifier/process_routes.py::required_edm_features @ 154de962acb3
pub fn required_edm_features(
    edm_features: Option<&JsonMap<String, Value>>,
) -> Vec<JsonMap<String, Value>> {
    let Some(features) = edm_features
        .and_then(|m| m.get("features"))
        .and_then(|v| v.as_array())
    else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for feature_val in features {
        let Some(feature) = feature_val.as_object() else {
            continue;
        };
        let method_ok = feature
            .get("method")
            .and_then(|v| v.as_str())
            .map(|m| EDM_PROCESSES.contains(&m))
            .unwrap_or(false);
        let no_milling_option = matches!(feature.get("milling_option"), None | Some(Value::Null));
        let has_feature_id = feature.get("feature_id").map(is_truthy).unwrap_or(false);
        if method_ok && no_milling_option && has_feature_id {
            out.push(feature.clone());
        }
    }
    out
}

// py: classifier/process_routes.py::_edm_steps @ b5ce6b4e470e
pub fn _edm_steps(
    required: &[JsonMap<String, Value>],
    after_laser: bool,
) -> Vec<JsonMap<String, Value>> {
    let mut steps = Vec::new();
    for &process in EDM_PROCESSES {
        if after_laser && process == WIRE_EDM {
            continue;
        }
        let ids: Vec<String> = required
            .iter()
            .filter(|f| f.get("method").and_then(|v| v.as_str()) == Some(process))
            .filter_map(|f| f.get("feature_id").map(val_to_str))
            .collect();
        if !ids.is_empty() {
            steps.push(_step(process, PREVIOUS, &ids));
        }
    }
    steps
}

// py: classifier/process_routes.py::_family_evidence @ 396bf7a160ac
pub fn _family_evidence(
    classification: &JsonMap<String, Value>,
    family: Option<&str>,
) -> Option<String> {
    let candidates = classification
        .get("candidates")
        .and_then(|v| v.as_array())?;
    for candidate_val in candidates.iter().rev() {
        let Some(candidate) = candidate_val.as_object() else {
            continue;
        };
        if candidate.get("family").and_then(|v| v.as_str()) == family {
            return candidate
                .get("evidence")
                .and_then(|v| v.as_str())
                .map(|s| s.to_string());
        }
    }
    None
}

// py: classifier/process_routes.py::_operations @ 0bd056be4bfe
pub fn _operations(classification: &JsonMap<String, Value>) -> Vec<JsonMap<String, Value>> {
    let Some(ops) = classification
        .get("manufacturing_plan")
        .and_then(|v| v.as_object())
        .and_then(|m| m.get("operations"))
        .and_then(|v| v.as_array())
    else {
        return Vec::new();
    };
    ops.iter().filter_map(|v| v.as_object().cloned()).collect()
}

// py: classifier/process_routes.py::_register @ 5184f35d142c
pub fn _register(
    classification: &JsonMap<String, Value>,
) -> IndexMap<String, JsonMap<String, Value>> {
    let mut out = IndexMap::new();
    let Some(features) = classification
        .get("feature_register")
        .and_then(|v| v.as_object())
        .and_then(|m| m.get("features"))
        .and_then(|v| v.as_array())
    else {
        return out;
    };
    for feature_val in features {
        let Some(feature) = feature_val.as_object() else {
            continue;
        };
        if let Some(id_val) = feature.get("id") {
            if is_truthy(id_val) {
                out.insert(val_to_str(id_val), feature.clone());
            }
        }
    }
    out
}

// py: classifier/process_routes.py::_turning_axis @ eaa6ed4f777c
pub fn _turning_axis(classification: &JsonMap<String, Value>) -> Option<(Vec<f64>, Vec<f64>)> {
    let spin = classification
        .get("spin_test")
        .and_then(|v| v.as_object())?;
    let candidates = [
        spin.get("best_axis").and_then(|v| v.as_object()),
        spin.get("shaft_routing_evidence")
            .and_then(|v| v.as_object())
            .and_then(|m| m.get("axis"))
            .and_then(|v| v.as_object()),
        spin.get("cross_hole_routing_evidence")
            .and_then(|v| v.as_object())
            .and_then(|m| m.get("axis"))
            .and_then(|v| v.as_object()),
    ];
    for axis in candidates.into_iter().flatten() {
        let origin_arr = axis.get("origin").and_then(|v| v.as_array());
        let dir_arr = axis.get("direction").and_then(|v| v.as_array());
        if let (Some(o), Some(d)) = (origin_arr, dir_arr) {
            if !o.is_empty() && !d.is_empty() {
                let origin: Option<Vec<f64>> = o.iter().map(val_to_f64).collect();
                let direction: Option<Vec<f64>> = d.iter().map(val_to_f64).collect();
                if let (Some(orig), Some(dir)) = (origin, direction) {
                    return Some((orig, dir));
                }
            }
        }
    }
    None
}

// py: classifier/process_routes.py::spindle_axis @ aa7f8d424533
pub fn spindle_axis(classification: &JsonMap<String, Value>) -> bool {
    let Some(best) = classification
        .get("spin_test")
        .and_then(|v| v.as_object())
        .and_then(|s| s.get("best_axis"))
        .and_then(|v| v.as_object())
    else {
        return false;
    };
    let has_direction = best.get("direction").map(is_truthy).unwrap_or(false);
    let score_is_number = matches!(best.get("score"), Some(Value::Number(_)));
    has_direction && score_is_number
}

// py: classifier/process_routes.py::_coaxial @ 42cd2e0c7dba
pub fn _coaxial(signature: &JsonMap<String, Value>, axis: Option<&(Vec<f64>, Vec<f64>)>) -> bool {
    let Some((origin, direction)) = axis else {
        return false;
    };
    let Some(hole_arr) = signature.get("axis_direction").and_then(|v| v.as_array()) else {
        return false;
    };
    let Some(point_arr) = signature.get("axis_point").and_then(|v| v.as_array()) else {
        return false;
    };
    if hole_arr.is_empty() || point_arr.is_empty() {
        return false;
    }
    let Some(hole): Option<Vec<f64>> = hole_arr.iter().map(val_to_f64).collect() else {
        return false;
    };
    let Some(point): Option<Vec<f64>> = point_arr.iter().map(val_to_f64).collect() else {
        return false;
    };
    if direction.len() < 3 || hole.len() < 3 || point.len() != origin.len() {
        return false;
    }
    let dir_sq: Vec<f64> = direction.iter().map(|v| v * v).collect();
    let hole_sq: Vec<f64> = hole.iter().map(|v| v * v).collect();
    let length = py_sum_f64(dir_sq.iter().copied(), 0.0).sqrt()
        * py_sum_f64(hole_sq.iter().copied(), 0.0).sqrt();
    if length <= 0.0 {
        return false;
    }
    let cross = [
        direction[1] * hole[2] - direction[2] * hole[1],
        direction[2] * hole[0] - direction[0] * hole[2],
        direction[0] * hole[1] - direction[1] * hole[0],
    ];
    let cross_sq: Vec<f64> = cross.iter().map(|v| v * v).collect();
    if py_sum_f64(cross_sq.iter().copied(), 0.0).sqrt() / length > _AXIS_SINE {
        return false;
    }
    let offset: Vec<f64> = point
        .iter()
        .zip(origin.iter())
        .map(|(p, o)| p - o)
        .collect();
    let unit = py_sum_f64(dir_sq.iter().copied(), 0.0).sqrt();
    let dots: Vec<f64> = offset
        .iter()
        .zip(direction.iter())
        .map(|(a, b)| a * b)
        .collect();
    let along = py_sum_f64(dots.iter().copied(), 0.0) / unit;
    let offset_sq: Vec<f64> = offset.iter().map(|v| v * v).collect();
    let diff = py_sum_f64(offset_sq.iter().copied(), 0.0) - along * along;
    let distance = (if diff > 0.0 { diff } else { 0.0 }).sqrt();
    distance <= _AXIS_DISTANCE_MM
}

// py: classifier/process_routes.py::_turned_hole @ 17e243d4fb86
pub fn _turned_hole(
    feature: Option<&JsonMap<String, Value>>,
    axis: Option<&(Vec<f64>, Vec<f64>)>,
) -> bool {
    let Some(feature) = feature else {
        return false;
    };
    let kind_ok = feature
        .get("kind")
        .and_then(|v| v.as_str())
        .map(|k| _HOLE_KINDS.contains(&k))
        .unwrap_or(false);
    if !kind_ok {
        return false;
    }
    let empty_sig = JsonMap::new();
    let sig = feature
        .get("signature")
        .and_then(|v| v.as_object())
        .unwrap_or(&empty_sig);
    _coaxial(sig, axis)
}

// py: classifier/process_routes.py::_secondary_faces @ 08bbc22e3c75
pub fn _secondary_faces(classification: &JsonMap<String, Value>) -> IndexSet<i64> {
    let mut faces: IndexSet<i64> = IndexSet::new();
    let Some(spin) = classification.get("spin_test").and_then(|v| v.as_object()) else {
        return faces;
    };
    if let Some(non_axisym) = spin
        .get("non_axisymmetric_features")
        .and_then(|v| v.as_array())
    {
        for row in non_axisym {
            if let Some(f) = row
                .as_object()
                .and_then(|m| m.get("face"))
                .and_then(|v| v.as_i64())
            {
                faces.insert(f);
            }
        }
    }
    if let Some(sec_feats) = spin
        .get("coaxial_body_evidence")
        .and_then(|v| v.as_object())
        .and_then(|m| m.get("secondary_features"))
        .and_then(|v| v.as_array())
    {
        for row in sec_feats {
            if let Some(ids) = row
                .as_object()
                .and_then(|m| m.get("face_ids"))
                .and_then(|v| v.as_array())
            {
                for id in ids {
                    if let Some(f) = id.as_i64() {
                        faces.insert(f);
                    }
                }
            }
        }
    }
    if let Some(flat_ids) = spin
        .get("aligned_turned_body")
        .and_then(|v| v.as_object())
        .and_then(|m| m.get("turned_body"))
        .and_then(|v| v.as_object())
        .and_then(|m| m.get("flat_face_ids"))
        .and_then(|v| v.as_array())
    {
        for id in flat_ids {
            if let Some(f) = id.as_i64() {
                faces.insert(f);
            }
        }
    }
    faces
}

// py: classifier/process_routes.py::turn_mill_milling @ 34f34b1c3270
pub fn turn_mill_milling(
    classification: &JsonMap<String, Value>,
    required_edm: &[JsonMap<String, Value>],
) -> (bool, Vec<String>) {
    let register = _register(classification);
    let axis = _turning_axis(classification);
    let mut edm_faces: IndexSet<i64> = IndexSet::new();
    for feature in required_edm {
        // Only wire_edm replaces secondary milling directly after turning (e.g. a through keyway or
        // internal polygon cut on WEDM after turning). Sinker EDM features (such as external gear
        // teeth or blind cavities) are handed off by lathe-cam with `route_to: "cnc_milling"` and
        // require the `cnc_milling` retained-stock handoff step before `sinker_edm`.
        if feature.get("method").and_then(|v| v.as_str()) != Some(WIRE_EDM) {
            continue;
        }
        if let Some(fids) = feature.get("face_ids").and_then(|v| v.as_array()) {
            for f in fids {
                if let Some(id) = f.as_i64() {
                    edm_faces.insert(id);
                }
            }
        }
    }
    let mut candidates: IndexMap<String, Option<IndexSet<i64>>> = IndexMap::new();
    let mut lathe_work: IndexSet<String> = IndexSet::new();
    for operation in _operations(classification) {
        if matches!(
            operation.get("process_family").and_then(|v| v.as_str()),
            Some("turn_mill" | "gear_cutting")
        ) {
            if let Some(fids) = operation.get("feature_ids").and_then(|v| v.as_array()) {
                for fid_val in fids {
                    let feature_id = val_to_str(fid_val);
                    let face_set = register.get(&feature_id).map(|feat| {
                        feat.get("face_ids")
                            .and_then(|v| v.as_array())
                            .map(|arr| arr.iter().filter_map(|x| x.as_i64()).collect())
                            .unwrap_or_default()
                    });
                    candidates.insert(feature_id, face_set);
                }
            }
        }
    }
    if let Some(issues) = classification
        .get("manufacturing_plan")
        .and_then(|v| v.as_object())
        .and_then(|m| m.get("issues"))
        .and_then(|v| v.as_array())
    {
        for issue_val in issues {
            let Some(issue) = issue_val.as_object() else {
                continue;
            };
            let issue_id = issue.get("id").map(val_to_str).unwrap_or_default();
            if issue_id.starts_with("shaft:") {
                let face_set: IndexSet<i64> = issue
                    .get("face_ids")
                    .and_then(|v| v.as_array())
                    .map(|arr| arr.iter().filter_map(|x| x.as_i64()).collect())
                    .unwrap_or_default();
                if issue.get("machine_role").and_then(|v| v.as_str()) == Some("lathe") {
                    lathe_work.insert(issue_id.clone());
                }
                candidates.insert(issue_id, Some(face_set));
            }
        }
    }

    let mut named_faces: IndexSet<i64> = IndexSet::new();
    let mut remaining: Vec<String> = Vec::new();
    let mut edm_made = false;
    for (feature_id, faces_opt) in &candidates {
        if let Some(faces) = faces_opt {
            for &f in faces {
                named_faces.insert(f);
            }
        }
        if lathe_work.contains(feature_id) || _turned_hole(register.get(feature_id), axis.as_ref()) {
            continue;
        }
        if let Some(faces) = faces_opt {
            if !faces.is_empty() && faces.iter().all(|f| edm_faces.contains(f)) {
                edm_made = true;
                continue;
            }
        }
        remaining.push(feature_id.clone());
    }
    let secondary = _secondary_faces(classification);
    let has_unnamed = secondary
        .iter()
        .any(|f| !named_faces.contains(f) && !edm_faces.contains(f));
    (!remaining.is_empty() || has_unnamed || !edm_made, remaining)
}

// py: classifier/process_routes.py::_turning_route @ 99cc010cc94c
pub fn _turning_route(
    classification: &JsonMap<String, Value>,
    family: &str,
    required: &[JsonMap<String, Value>],
    evidence: Option<&str>,
) -> JsonMap<String, Value> {
    let mut steps = vec![_step(CNC_TURNING, BAR, &[])];
    if family == "turn_mill" {
        let (needed, ids) = turn_mill_milling(classification, required);
        if needed {
            steps.push(_step(CNC_MILLING, PREVIOUS, &ids));
        }
    }
    steps.extend(_edm_steps(required, false));
    _route(steps, evidence)
}

// py: classifier/process_routes.py::_milling_route @ 0b9957a3a78c
pub fn _milling_route(
    required: &[JsonMap<String, Value>],
    evidence: Option<&str>,
) -> JsonMap<String, Value> {
    let mut steps = vec![_step(CNC_MILLING, BLOCK, &[])];
    steps.extend(_edm_steps(required, false));
    _route(steps, evidence)
}

// py: classifier/process_routes.py::_bend_ids @ b970a8096a64
pub fn _bend_ids(classification: &JsonMap<String, Value>) -> Vec<String> {
    for operation in _operations(classification) {
        if operation.get("process_family").and_then(|v| v.as_str()) == Some("sheet_metal")
            && operation.get("operation").and_then(|v| v.as_str())
                == Some("Form the detected bends")
        {
            return operation
                .get("feature_ids")
                .and_then(|v| v.as_array())
                .map(|arr| {
                    arr.iter()
                        .filter(|item| is_truthy(item))
                        .map(val_to_str)
                        .collect()
                })
                .unwrap_or_default();
        }
    }
    Vec::new()
}

// py: classifier/process_routes.py::_flat_fallback @ c605bf146f5f
pub fn _flat_fallback(classification: &JsonMap<String, Value>) -> Option<JsonMap<String, Value>> {
    let mut fallback = classification.get("flat_cut_fallback")?.as_object()?;
    if fallback.get("family").and_then(|v| v.as_str()) == Some(WIRE_EDM) {
        fallback = fallback.get("next")?.as_object()?;
    }
    let fam = fallback.get("family").and_then(|v| v.as_str())?;
    if !_FALLBACK_FAMILIES.contains(&fam) {
        return None;
    }
    let status = fallback.get("status");
    let status_ok = match status {
        None | Some(Value::Null) => true,
        Some(Value::String(s)) if s == "classified" => true,
        _ => false,
    };
    if !status_ok {
        return None;
    }
    Some(fallback.clone())
}

/// True when a `family == "milling"` classification carries strict geometric evidence of a turned
/// cylindrical exterior (measured `best_axis` with `spin_match >= 0.55`, NOT a thin flat plate,
/// plus coaxial external steps or an external radial groove around `best_axis`), warranting
/// `turn_mill` (`[cnc_turning, cnc_milling]`) as a secondary candidate route alongside milling.
pub fn _secondary_turn_mill_candidate(classification: &JsonMap<String, Value>) -> bool {
    if !spindle_axis(classification) {
        return false;
    }
    let Some(spin) = classification.get("spin_test").and_then(|v| v.as_object()) else {
        return false;
    };
    let spin_match = spin
        .get("best_match")
        .and_then(val_to_f64)
        .or_else(|| {
            spin.get("best_axis")
                .and_then(|v| v.as_object())
                .and_then(|ba| ba.get("score"))
                .and_then(val_to_f64)
        });
    if !spin_match.is_some_and(|s| {
        s.is_finite() && s >= crate::classifier::SECONDARY_TURN_MILL_MIN_SPIN_MATCH
    }) {
        return false;
    }
    let Some(ev) = spin
        .get("turned_exterior_evidence")
        .and_then(|v| v.as_object())
    else {
        return false;
    };
    let eligible = ev.get("eligible").and_then(|v| v.as_bool()) == Some(true);
    let is_thin_plate = ev.get("is_thin_flat_plate").and_then(|v| v.as_bool()) == Some(true);
    let has_groove =
        ev.get("has_external_radial_groove").and_then(|v| v.as_bool()) == Some(true);
    let has_steps =
        ev.get("has_coaxial_external_steps").and_then(|v| v.as_bool()) == Some(true);
    eligible && !is_thin_plate && (has_groove || has_steps)
}

// py: classifier/process_routes.py::build_process_routes @ c1daf87bd8ac
pub fn build_process_routes(
    classification: &JsonMap<String, Value>,
    edm_features: Option<&JsonMap<String, Value>>,
) -> JsonMap<String, Value> {
    let status = classification.get("status").and_then(|v| v.as_str());
    let family = classification.get("family").and_then(|v| v.as_str());
    let conductive = crate::edm_features::classification_is_conductive(classification)
        && edm_features.is_none_or(crate::edm_features::classification_is_conductive);
    let required = if conductive {
        required_edm_features(edm_features)
    } else {
        Vec::new()
    };
    let mut routes: Vec<JsonMap<String, Value>> = Vec::new();

    if status == Some("ambiguous") || family == Some("ambiguous") {
        routes.push(_milling_route(&required, Some(UNDECIDED)));
        if spindle_axis(classification) {
            let mut steps = vec![_step(CNC_TURNING, BAR, &[])];
            steps.extend(_edm_steps(&required, false));
            routes.push(_route(steps, Some(UNDECIDED_TURNING)));
        }
    } else if status != Some("classified") || matches!(family, None | Some("section")) {
        // No route
    } else if family == Some("sheet_metal")
        && matches!(
            classification.get("flat_cut_fallback"),
            Some(Value::Object(_))
        )
    {
        let mut laser_steps = vec![_step(LASER_CUTTING, SHEET, &[])];
        laser_steps.extend(_edm_steps(&required, true));
        let fam_ev = _family_evidence(classification, family);
        routes.push(_route(laser_steps, fam_ev.as_deref()));

        let fallback = _flat_fallback(classification);
        if let Some(ref fb) = fallback {
            let fb_family = fb.get("family").and_then(|v| v.as_str()).unwrap_or("");
            let fb_ev = fb.get("evidence").and_then(|v| v.as_str());
            if fb_family == "milling" {
                routes.push(_milling_route(&required, fb_ev));
            } else {
                let mut steps = vec![_step(CNC_TURNING, BAR, &[])];
                if fb_family == "turn_mill" {
                    steps.push(_step(CNC_MILLING, PREVIOUS, &[]));
                }
                steps.extend(_edm_steps(&required, false));
                routes.push(_route(steps, fb_ev));
            }
        }
        let fb_is_milling = fallback
            .as_ref()
            .and_then(|fb| fb.get("family"))
            .and_then(|v| v.as_str())
            == Some("milling");
        if !fb_is_milling {
            routes.push(_milling_route(&required, Some(MILLING_FALLBACK)));
        }
        routes.push(_route(
            vec![_step(WIRE_EDM, SHEET, &[])],
            Some(FLAT_THROUGH_PROFILE),
        ));
    } else if family == Some("sheet_metal") {
        let steps = vec![
            _step(LASER_CUTTING, SHEET, &[]),
            _step(BENDING, PREVIOUS, &_bend_ids(classification)),
        ];
        let fam_ev = _family_evidence(classification, family);
        routes.push(_route(steps, fam_ev.as_deref()));
        routes.push(_milling_route(&required, Some(MILLING_FALLBACK)));
    } else if matches!(family, Some("turning" | "turn_mill")) {
        let fam = family.unwrap();
        let fam_ev = _family_evidence(classification, family);
        routes.push(_turning_route(
            classification,
            fam,
            &required,
            fam_ev.as_deref(),
        ));
        routes.push(_milling_route(&required, Some(MILLING_FALLBACK)));
    } else if family == Some("milling") {
        let mut has_through_profile = false;
        if let Some(through) = classification
            .get("through_profile")
            .and_then(|v| v.as_object())
        {
            let has_profile = through.get("profile").map(is_truthy).unwrap_or(false)
                || through.get("flat_pattern").map(is_truthy).unwrap_or(false);
            if has_profile {
                has_through_profile = true;
                let mut steps = vec![_step(LASER_CUTTING, SHEET, &[])];
                let residual: Vec<String> = through
                    .get("residual_features")
                    .and_then(|v| v.as_array())
                    .map(|arr| {
                        arr.iter()
                            .filter_map(|item| {
                                let id_val = item.as_object()?.get("id")?;
                                if is_truthy(id_val) {
                                    Some(val_to_str(id_val))
                                } else {
                                    None
                                }
                            })
                            .collect()
                    })
                    .unwrap_or_default();
                if !residual.is_empty() {
                    steps.push(_step(CNC_MILLING, PREVIOUS, &residual));
                }
                steps.extend(_edm_steps(&required, true));
                routes.push(_route(steps, Some(LASER_THROUGH_PROFILE)));
            }
        }
        let fam_ev = _family_evidence(classification, family);
        routes.push(_milling_route(&required, fam_ev.as_deref()));
        if !has_through_profile && _secondary_turn_mill_candidate(classification) {
            let mut steps = vec![
                _step(CNC_TURNING, BAR, &[]),
                _step(CNC_MILLING, PREVIOUS, &[]),
            ];
            steps.extend(_edm_steps(&required, false));
            routes.push(_route(steps, Some(TURNED_EXTERIOR_TURN_MILL)));
        }
    } else if family == Some("mill_5axis") {
        let fam_ev = _family_evidence(classification, family);
        let mut steps = vec![_step(CNC_MILLING_5AXIS, BLOCK, &[])];
        steps.extend(_edm_steps(&required, false));
        routes.push(_route(steps, fam_ev.as_deref()));
    }

    let mut out = JsonMap::new();
    out.insert("version".to_string(), Value::Number(VERSION.into()));
    out.insert(
        "routes".to_string(),
        Value::Array(routes.into_iter().map(Value::Object).collect()),
    );
    out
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

fn val_to_str(v: &Value) -> String {
    match v {
        Value::String(s) => s.clone(),
        other => other.to_string(),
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

#[cfg(test)]
mod edm_route_tests {
    use super::*;

    fn sinker_edm_block() -> JsonMap<String, Value> {
        serde_json::from_value(serde_json::json!({
            "version": 1,
            "features": [
                {
                    "feature_id": "edm-1",
                    "kind": "deep_mould_cavity",
                    "method": "sinker_edm",
                    "depth_mm": 10.4,
                    "burn_area_mm2": 420.0,
                    "burn_volume_mm3": 840.0,
                    "milling_option": null,
                    "face_ids": [12, 13, 14]
                },
                {
                    "feature_id": "edm-2",
                    "kind": "blind_undercut",
                    "method": "sinker_edm",
                    "depth_mm": 9.1,
                    "burn_area_mm2": 140.0,
                    "burn_volume_mm3": 450.0,
                    "milling_option": null,
                    "face_ids": [30, 31]
                }
            ]
        }))
        .unwrap()
    }

    #[test]
    fn conductive_steel_mould_emits_cnc_milling_to_sinker_edm_route() {
        let cls: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "status": "classified",
            "family": "milling",
            "material_family": "tool_steel",
            "material_grade": "1.2316"
        }))
        .unwrap();
        let edm = sinker_edm_block();
        let result = build_process_routes(&cls, Some(&edm));
        let routes = result["routes"].as_array().unwrap();
        assert_eq!(routes.len(), 1);
        let steps = routes[0]["steps"].as_array().unwrap();
        assert_eq!(steps.len(), 2);
        assert_eq!(steps[0]["process"], Value::String(CNC_MILLING.to_string()));
        assert_eq!(steps[1]["process"], Value::String(SINKER_EDM.to_string()));
        assert_eq!(steps[1]["start"], Value::String(PREVIOUS.to_string()));
        assert_eq!(steps[1]["features"], serde_json::json!(["edm-1", "edm-2"]));
    }

    #[test]
    fn non_conductive_fr4_or_ptfe_never_emits_sinker_edm_route() {
        let edm = sinker_edm_block();
        for (fam, grade) in [
            ("composite", "FR-4"),
            ("plastic", "PTFE"),
            ("pom", "POM"),
            ("nylon", "Nylon"),
        ] {
            let cls: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
                "status": "classified",
                "family": "milling",
                "material_family": fam,
                "material_grade": grade
            }))
            .unwrap();
            let result = build_process_routes(&cls, Some(&edm));
            let routes = result["routes"].as_array().unwrap();
            assert_eq!(routes.len(), 1);
            let steps = routes[0]["steps"].as_array().unwrap();
            assert_eq!(
                steps.len(),
                1,
                "non-conductive ({fam}/{grade}) must stay single cnc_milling step, got: {steps:?}"
            );
            assert_eq!(steps[0]["process"], Value::String(CNC_MILLING.to_string()));
        }
    }

    #[test]
    fn turn_mill_gear_teeth_with_sinker_edm_preserves_cnc_milling_handoff_step() {
        // Reproduces ST-05 mandrels (PT-010085, PT-010097, PT-010109): classifier emits
        // family=turn_mill with gear teeth + edm_features emits sinker_edm external_teeth on the
        // same faces. `cnc_milling` MUST remain in the turn_mill route so D2O runs retained-stock
        // milling handoff instead of leaving `milling_handoff_pending` stuck in review.
        let cls: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "status": "classified",
            "family": "turn_mill",
            "material_family": "tool_steel",
            "material_grade": "D2",
            "manufacturing_plan": {
                "operations": [
                    {
                        "process_family": "gear_cutting",
                        "feature_ids": ["gear_teeth:1"]
                    }
                ]
            },
            "feature_register": {
                "features": [
                    {
                        "id": "gear_teeth:1",
                        "kind": "gear_teeth",
                        "face_ids": [101, 102, 103, 104]
                    }
                ]
            }
        }))
        .unwrap();
        let edm: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "version": 1,
            "features": [
                {
                    "feature_id": "edm-2",
                    "kind": "external_teeth",
                    "method": "sinker_edm",
                    "depth_mm": 4.2,
                    "burn_area_mm2": 320.0,
                    "burn_volume_mm3": 640.0,
                    "milling_option": null,
                    "face_ids": [101, 102, 103, 104]
                }
            ]
        }))
        .unwrap();
        let result = build_process_routes(&cls, Some(&edm));
        let routes = result["routes"].as_array().unwrap();
        let turn_mill = &routes[0];
        let procs: Vec<&str> = turn_mill["steps"]
            .as_array()
            .unwrap()
            .iter()
            .map(|s| s["process"].as_str().unwrap())
            .collect();
        assert_eq!(procs, vec![CNC_TURNING, CNC_MILLING, SINKER_EDM]);
    }

    #[test]
    fn turn_mill_wire_edm_keyway_only_omits_unnecessary_cnc_milling_step() {
        let cls: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "status": "classified",
            "family": "turn_mill",
            "material_family": "steel",
            "material_grade": "4140",
            "manufacturing_plan": {
                "operations": [
                    {
                        "process_family": "turn_mill",
                        "feature_ids": ["keyway:1"]
                    }
                ]
            },
            "feature_register": {
                "features": [
                    {
                        "id": "keyway:1",
                        "kind": "keyway",
                        "face_ids": [201, 202, 203]
                    }
                ]
            }
        }))
        .unwrap();
        let edm: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "version": 1,
            "features": [
                {
                    "feature_id": "edm-1",
                    "kind": "internal_keyway",
                    "method": "wire_edm",
                    "depth_mm": 12.0,
                    "cut_area_mm2": 90.0,
                    "milling_option": null,
                    "face_ids": [201, 202, 203]
                }
            ]
        }))
        .unwrap();
        let result = build_process_routes(&cls, Some(&edm));
        let routes = result["routes"].as_array().unwrap();
        let turn_mill = &routes[0];
        let procs: Vec<&str> = turn_mill["steps"]
            .as_array()
            .unwrap()
            .iter()
            .map(|s| s["process"].as_str().unwrap())
            .collect();
        assert_eq!(procs, vec![CNC_TURNING, WIRE_EDM]);
    }

    #[test]
    #[ignore = "local real-STEP repro test reading c:/Users/Rajesh/dev/d2o/.tmp/repro/prod_diagnostics.json"]
    fn real_st05_mandrels_emit_cnc_milling_in_turn_mill_route() {
        let diag_path =
            std::path::Path::new(r"c:\Users\Rajesh\dev\d2o\.tmp\repro\prod_diagnostics.json");
        if !diag_path.exists() {
            return;
        }
        let raw = std::fs::read_to_string(diag_path).unwrap();
        let raw = raw.strip_prefix('\u{feff}').unwrap_or(&raw);
        let diag: Value = serde_json::from_str(raw).unwrap();
        for pt in ["PT-010085", "PT-010097", "PT-010109"] {
            let sn = &diag[pt]["sorter_node"];
            let mut cls = sn["classification"].as_object().unwrap().clone();
            if let Some(mf) = diag[pt]["node_config"]["material_family"].as_str() {
                cls.insert("material_family".to_string(), Value::String(mf.to_string()));
            }
            if let Some(mg) = diag[pt]["node_config"]["material_grade"].as_str() {
                cls.insert("material_grade".to_string(), Value::String(mg.to_string()));
            }
            let edm = sn["manufacturing"]["edm_features"]
                .as_object()
                .or_else(|| cls.get("edm_features").and_then(Value::as_object));
            let result = build_process_routes(&cls, edm);
            let routes = result["routes"].as_array().unwrap();
            let tm = &routes[0];
            let procs: Vec<&str> = tm["steps"]
                .as_array()
                .unwrap()
                .iter()
                .map(|s| s["process"].as_str().unwrap())
                .collect();
            eprintln!("[{pt}] turn_mill route steps = {procs:?}");
            assert!(
                procs.contains(&CNC_TURNING) && procs.contains(&CNC_MILLING),
                "{pt}: expected cnc_turning + cnc_milling in turn_mill route, got {procs:?}"
            );
        }
    }
}

#[cfg(test)]
mod turned_exterior_route_tests {
    use super::*;

    fn milling_with_turned_exterior(
        spin_match: f64,
        is_thin_flat_plate: bool,
        has_groove: bool,
        has_steps: bool,
    ) -> JsonMap<String, Value> {
        serde_json::from_value(serde_json::json!({
            "status": "classified",
            "family": "milling",
            "candidates": [
                {
                    "family": "milling",
                    "confidence": 0.85,
                    "evidence": "positive_internal_cut_evidence"
                }
            ],
            "spin_test": {
                "best_match": spin_match,
                "best_axis": {
                    "origin": [0.0, 0.0, 0.0],
                    "direction": [0.0, 0.0, 1.0],
                    "score": spin_match
                },
                "turned_exterior_evidence": {
                    "eligible": true,
                    "spin_match": spin_match,
                    "is_thin_flat_plate": is_thin_flat_plate,
                    "has_external_radial_groove": has_groove,
                    "has_coaxial_external_steps": has_steps
                }
            }
        }))
        .unwrap()
    }

    #[test]
    fn milling_with_turned_exterior_evidence_emits_milling_then_turn_mill() {
        let cls = milling_with_turned_exterior(0.72, false, true, true);
        let result = build_process_routes(&cls, None);
        let routes = result["routes"].as_array().unwrap();
        assert_eq!(routes.len(), 2);

        let r0_steps = routes[0]["steps"].as_array().unwrap();
        assert_eq!(r0_steps.len(), 1);
        assert_eq!(r0_steps[0]["process"], Value::String(CNC_MILLING.to_string()));
        assert_eq!(r0_steps[0]["start"], Value::String(BLOCK.to_string()));

        let r1_steps = routes[1]["steps"].as_array().unwrap();
        assert_eq!(r1_steps.len(), 2);
        assert_eq!(r1_steps[0]["process"], Value::String(CNC_TURNING.to_string()));
        assert_eq!(r1_steps[0]["start"], Value::String(BAR.to_string()));
        assert_eq!(r1_steps[1]["process"], Value::String(CNC_MILLING.to_string()));
        assert_eq!(r1_steps[1]["start"], Value::String(PREVIOUS.to_string()));
        assert_eq!(
            routes[1]["evidence"],
            Value::String(TURNED_EXTERIOR_TURN_MILL.to_string())
        );
    }

    #[test]
    fn milling_with_through_profile_plate_never_emits_turn_mill() {
        let mut cls = milling_with_turned_exterior(0.78, false, false, true);
        cls.insert(
            "through_profile".to_string(),
            serde_json::json!({
                "profile": {"outer": [[0.0, 0.0], [100.0, 0.0], [100.0, 80.0]]},
                "residual_features": [{"id": "pocket:1"}]
            }),
        );
        let result = build_process_routes(&cls, None);
        let routes = result["routes"].as_array().unwrap();
        assert_eq!(routes.len(), 2);
        assert_eq!(
            routes[0]["evidence"],
            Value::String(LASER_THROUGH_PROFILE.to_string())
        );
        assert_eq!(
            routes[1]["steps"][0]["process"],
            Value::String(CNC_MILLING.to_string())
        );
    }

    #[test]
    fn milling_guards_reject_low_spin_thin_plate_or_missing_evidence() {
        let cases = [
            milling_with_turned_exterior(0.54, false, true, true),
            milling_with_turned_exterior(0.75, true, true, true),
            milling_with_turned_exterior(0.75, false, false, false),
            serde_json::from_value(serde_json::json!({
                "status": "classified",
                "family": "milling",
                "spin_test": {
                    "best_match": 0.75,
                    "best_axis": {"origin": [0.0, 0.0, 0.0], "direction": [0.0, 0.0, 1.0], "score": 0.75}
                }
            }))
            .unwrap(),
        ];
        for cls in &cases {
            let result = build_process_routes(cls, None);
            let routes = result["routes"].as_array().unwrap();
            assert_eq!(routes.len(), 1, "expected only milling route for {cls:?}");
            assert_eq!(
                routes[0]["steps"][0]["process"],
                Value::String(CNC_MILLING.to_string())
            );
        }
    }
}
