//! Persist only operator intent; rebuild measured/effective values from original STEP.
//! Ported 1:1 from `lathe_cam/thread_configuration.py`.

use std::sync::OnceLock;

use regex::Regex;
use sc_py::{py_format, py_json_dumps, py_sha256_hex, IndexSet, JsonMap, ScError, ScResult, Value};

use crate::thread_stages::region_stages;

pub const VERSION: &str = "thread-evidence/v1";

pub const NUMERIC: &[&str] = &[
    "major_diameter_mm",
    "minor_diameter_mm",
    "lead_mm",
    "starts",
    "pitch_mm",
    "flank_angle_deg",
    "full_form_length_mm",
    "nominal_diameter_mm",
];

pub const FIELDS: &[&str] = &[
    "major_diameter_mm",
    "minor_diameter_mm",
    "lead_mm",
    "starts",
    "pitch_mm",
    "flank_angle_deg",
    "full_form_length_mm",
    "nominal_diameter_mm",
    "axis",
    "side",
    "handedness",
    "axial_extent_mm",
    "flank_profile",
    "modeled_runout",
    "standard",
    "tolerance_class",
];

pub const REQUIRED: &[&str] = &[
    "major_diameter_mm",
    "minor_diameter_mm",
    "lead_mm",
    "starts",
    "pitch_mm",
    "flank_angle_deg",
    "full_form_length_mm",
    "axis",
    "side",
    "handedness",
    "axial_extent_mm",
    "flank_profile",
    "modeled_runout",
    "standard",
    "tolerance_class",
];

fn metric_re() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| {
        Regex::new(r"(?i)\bM\s*(\d+(?:\.\d+)?)(?:\s*[xX*×]\s*(\d+(?:\.\d+)?))?")
            .expect("valid metric thread regex")
    })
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

fn num_f64(v: &Value) -> Option<f64> {
    match v {
        Value::Number(n) => n.as_f64(),
        _ => None,
    }
}

// py: lathe_cam/thread_configuration.py::teaching_target @ 72e8689b6355
pub fn teaching_target(geometry_sha: &str) -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    out.insert("source".to_string(), Value::from("original_step"));
    out.insert("geometry_sha256".to_string(), Value::from(geometry_sha));
    out.insert("purpose".to_string(), Value::from("development_teaching"));
    out.insert(
        "manufacturing_design_confirmed".to_string(),
        Value::Bool(false),
    );
    out
}

// py: lathe_cam/thread_configuration.py::digest @ 67f60dbe39c7
pub fn digest(value: &Value) -> String {
    let serialized = py_json_dumps(value, true, None, true);
    py_sha256_hex(serialized.as_bytes())
}

// py: lathe_cam/thread_configuration.py::same_value @ 82f32e8b6649
pub fn same_value(a: &Value, b: &Value) -> bool {
    if let (Some(fa), Some(fb)) = (num_f64(a), num_f64(b)) {
        // Numerical fitting noise is not a target-design change. This comparison
        // is for configuration diffs only, never a manufacturing tolerance.
        return (fa - fb).abs() <= 1e-5;
    }
    match (a, b) {
        (Value::Object(ma), Value::Object(mb)) => {
            ma.len() == mb.len()
                && ma
                    .iter()
                    .all(|(k, va)| mb.get(k).is_some_and(|vb| py_exact_eq(va, vb)))
        }
        (Value::Array(aa), Value::Array(ab)) => {
            aa.len() == ab.len() && aa.iter().zip(ab.iter()).all(|(x, y)| py_exact_eq(x, y))
        }
        _ => py_exact_eq(a, b),
    }
}

fn py_exact_eq(a: &Value, b: &Value) -> bool {
    match (a, b) {
        (Value::Number(na), Value::Number(nb)) => na.as_f64() == nb.as_f64(),
        (Value::Object(ma), Value::Object(mb)) => {
            ma.len() == mb.len()
                && ma
                    .iter()
                    .all(|(k, va)| mb.get(k).is_some_and(|vb| py_exact_eq(va, vb)))
        }
        (Value::Array(aa), Value::Array(ab)) => {
            aa.len() == ab.len() && aa.iter().zip(ab.iter()).all(|(x, y)| py_exact_eq(x, y))
        }
        _ => a == b,
    }
}

// py: lathe_cam/thread_configuration.py::_vector @ c235ccaabb0e
pub fn _vector(value: Option<&Value>, length: usize) -> bool {
    let Some(arr) = value.and_then(Value::as_array) else {
        return false;
    };
    arr.len() == length
        && arr
            .iter()
            .all(|x| !x.is_boolean() && num_f64(x).is_some_and(f64::is_finite))
}

// py: lathe_cam/thread_configuration.py::validate_review @ 4be2b057f886
pub fn validate_review(
    review: Option<&Value>,
    geometry_sha: &str,
) -> ScResult<Option<JsonMap<String, Value>>> {
    let Some(review_val) = review else {
        return Ok(None);
    };
    if review_val.is_null() {
        return Ok(None);
    }
    let Some(review) = review_val.as_object() else {
        return Err(ScError::ValueError(
            "Thread configuration belongs to different geometry; re-extract the original STEP."
                .to_string(),
        ));
    };
    if geometry_sha.is_empty()
        || review.get("geometry_sha256").and_then(Value::as_str) != Some(geometry_sha)
    {
        return Err(ScError::ValueError(
            "Thread configuration belongs to different geometry; re-extract the original STEP."
                .to_string(),
        ));
    }
    if review.get("evidence_version").and_then(Value::as_str) != Some(VERSION) {
        return Err(ScError::ValueError(
            "Thread evidence version changed; review the newly extracted configuration."
                .to_string(),
        ));
    }
    let Some(regions) = review.get("regions").and_then(Value::as_object) else {
        return Err(ScError::ValueError(
            "Thread configuration regions must be keyed by extracted region ID.".to_string(),
        ));
    };
    let default_target = Value::Object(teaching_target(geometry_sha));
    let target_val = review.get("teaching_target").unwrap_or(&default_target);
    let target_ok = target_val.as_object().is_some_and(|target| {
        matches!(
            target.get("source").and_then(Value::as_str),
            Some("original_step" | "unresolved")
        ) && target.get("geometry_sha256").and_then(Value::as_str) == Some(geometry_sha)
            && target.get("purpose").and_then(Value::as_str) == Some("development_teaching")
            && target.get("manufacturing_design_confirmed") == Some(&Value::Bool(false))
    });
    if !target_ok {
        return Err(ScError::ValueError(
            "Teaching target must reference this original STEP and must not assert manufacturing design approval."
                .to_string(),
        ));
    }
    let default_conflicts = Value::Array(Vec::new());
    let conflicts_val = review
        .get("document_conflicts")
        .unwrap_or(&default_conflicts);
    let Some(conflicts) = conflicts_val.as_array() else {
        return Err(ScError::ValueError(
            "Document conflicts must be a list.".to_string(),
        ));
    };
    for conflict_val in conflicts {
        let valid = conflict_val.as_object().is_some_and(|conflict| {
            let status = conflict.get("status").and_then(Value::as_str);
            let status_ok = matches!(status, Some("unresolved" | "resolved"));
            let fields_ok = ["source", "description"].iter().all(|&k| {
                conflict
                    .get(k)
                    .and_then(Value::as_str)
                    .is_some_and(|s| !s.trim().is_empty())
            });
            let note_val = conflict.get("resolution_note");
            let note_str = match note_val {
                None => Some(""),
                Some(v) => v.as_str(),
            };
            let note_ok = note_str.is_some()
                && (status != Some("resolved") || note_str.is_some_and(|s| !s.trim().is_empty()));
            status_ok && fields_ok && note_ok
        });
        if !valid {
            return Err(ScError::ValueError(
                "A document conflict needs source, description, status, and an explicit note to resolve it."
                    .to_string(),
            ));
        }
    }
    if py_json_dumps(review_val, false, None, true).len() > 150_000 {
        return Err(ScError::ValueError(
            "Thread configuration is too large.".to_string(),
        ));
    }
    let empty_obj = JsonMap::new();
    for (_rid, entry_val) in regions {
        let Some(entry) = entry_val.as_object() else {
            return Err(ScError::ValueError(
                "Each thread region needs an overrides object.".to_string(),
            ));
        };
        let overrides = match entry.get("overrides") {
            None => &empty_obj,
            Some(v) => match v.as_object() {
                Some(m) => m,
                None => {
                    return Err(ScError::ValueError(
                        "Each thread region needs an overrides object.".to_string(),
                    ))
                }
            },
        };
        if let Some(conf) = entry.get("confirmed") {
            if !conf.is_boolean() {
                return Err(ScError::ValueError(
                    "Thread confirmation must be a boolean.".to_string(),
                ));
            }
        }
        let dec = entry
            .get("target_decision")
            .and_then(Value::as_str)
            .unwrap_or(if entry.contains_key("target_decision") {
                ""
            } else {
                "unresolved"
            });
        if !matches!(dec, "unresolved" | "keep_step" | "revise_target") {
            return Err(ScError::ValueError(
                "Select an explicit target-design decision.".to_string(),
            ));
        }
        if let Some(note) = entry.get("decision_note") {
            if !note.is_string() {
                return Err(ScError::ValueError(
                    "Target decision note must be text.".to_string(),
                ));
            }
        }
        for (name, value) in overrides {
            if !FIELDS.contains(&name.as_str()) {
                return Err(ScError::ValueError(format!(
                    "Unknown thread property: {name}"
                )));
            }
            if NUMERIC.contains(&name.as_str()) {
                let num = if value.is_boolean() {
                    None
                } else {
                    num_f64(value)
                };
                let Some(v) = num else {
                    return Err(ScError::ValueError(format!(
                        "{name} must be a positive finite number."
                    )));
                };
                if !v.is_finite() || v <= 0.0 {
                    return Err(ScError::ValueError(format!(
                        "{name} must be a positive finite number."
                    )));
                }
                if name == "starts" && (v as i64) as f64 != v {
                    return Err(ScError::ValueError(
                        "Thread starts must be an integer.".to_string(),
                    ));
                }
            } else if matches!(name.as_str(), "standard" | "tolerance_class") {
                if value.as_str().is_none_or(|s| s.trim().is_empty()) {
                    return Err(ScError::ValueError(format!(
                        "{name} must be nonempty text."
                    )));
                }
            } else if name == "side" {
                if !matches!(value.as_str(), Some("internal" | "external")) {
                    return Err(ScError::ValueError(
                        "Thread side must be internal or external.".to_string(),
                    ));
                }
            } else if name == "handedness" {
                if !matches!(value.as_str(), Some("right" | "left")) {
                    return Err(ScError::ValueError(
                        "Thread hand must be right or left.".to_string(),
                    ));
                }
            } else if name == "axial_extent_mm" {
                if !_vector(Some(value), 2) {
                    return Err(ScError::ValueError(
                        "Axial extent needs increasing finite endpoints.".to_string(),
                    ));
                }
                let arr = value.as_array().unwrap();
                let a = num_f64(&arr[0]).unwrap();
                let b = num_f64(&arr[1]).unwrap();
                if b <= a {
                    return Err(ScError::ValueError(
                        "Axial extent needs increasing finite endpoints.".to_string(),
                    ));
                }
            } else if name == "axis" {
                let axis_ok = value.as_object().is_some_and(|m| {
                    _vector(m.get("origin"), 3)
                        && _vector(m.get("direction"), 3)
                        && m["direction"]
                            .as_array()
                            .unwrap()
                            .iter()
                            .map(|x| {
                                let v = num_f64(x).unwrap();
                                v * v
                            })
                            .sum::<f64>()
                            >= 1e-12
                });
                if !axis_ok {
                    return Err(ScError::ValueError(
                        "Thread axis needs a finite origin and nonzero direction.".to_string(),
                    ));
                }
            } else if matches!(name.as_str(), "flank_profile" | "modeled_runout")
                && !value.is_object()
            {
                return Err(ScError::ValueError(format!(
                    "{name} must be a structured object."
                )));
            }
        }
    }
    Ok(Some(review.clone()))
}

// py: lathe_cam/thread_configuration.py::resolve_configuration @ a854e7c7fd14
pub fn resolve_configuration(
    extracted: &JsonMap<String, Value>,
    review: Option<&Value>,
) -> ScResult<JsonMap<String, Value>> {
    let geom_sha = extracted
        .get("geometry_sha256")
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("geometry_sha256".to_string()))?;
    let validated_review = validate_review(review, geom_sha)?;
    let empty_map = JsonMap::new();
    let saved = validated_review
        .as_ref()
        .and_then(|r| r.get("regions"))
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let extracted_regions = extracted
        .get("regions")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("regions".to_string()))?;
    let known: IndexSet<&str> = extracted_regions
        .iter()
        .filter_map(|r| {
            r.as_object()
                .and_then(|m| m.get("region_id"))
                .and_then(Value::as_str)
        })
        .collect();
    if saved.keys().any(|k| !known.contains(k.as_str())) {
        return Err(ScError::ValueError(
            "Saved thread region is absent from current extraction; review must be rebound."
                .to_string(),
        ));
    }

    let mut results: Vec<JsonMap<String, Value>> = Vec::new();
    let target: JsonMap<String, Value> = validated_review
        .as_ref()
        .and_then(|r| r.get("teaching_target"))
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_else(|| teaching_target(geom_sha));
    let document_conflicts: Vec<JsonMap<String, Value>> = validated_review
        .as_ref()
        .and_then(|r| r.get("document_conflicts"))
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(Value::as_object).cloned().collect())
        .unwrap_or_default();

    for region_val in extracted_regions {
        let region = region_val
            .as_object()
            .ok_or_else(|| ScError::TypeError("region must be object".to_string()))?;
        let region_id = region
            .get("region_id")
            .and_then(Value::as_str)
            .ok_or_else(|| ScError::KeyError("region_id".to_string()))?;
        let intent = saved
            .get(region_id)
            .and_then(Value::as_object)
            .unwrap_or(&empty_map);
        let overrides = intent
            .get("overrides")
            .and_then(Value::as_object)
            .cloned()
            .unwrap_or_default();
        let props = region
            .get("properties")
            .and_then(Value::as_object)
            .ok_or_else(|| ScError::KeyError("properties".to_string()))?;
        let mut measured = JsonMap::new();
        for (k, v) in props {
            let val = v
                .as_object()
                .and_then(|m| m.get("value"))
                .cloned()
                .unwrap_or(Value::Null);
            measured.insert(k.clone(), val);
        }
        let mut effective = measured.clone();
        for (k, v) in &overrides {
            effective.insert(k.clone(), v.clone());
        }

        let mut conflicts: Vec<JsonMap<String, Value>> = Vec::new();
        let mut issues: Vec<String> = Vec::new();
        for (name, value) in &overrides {
            let baseline_opt = measured.get(name).filter(|v| !v.is_null());
            if let Some(baseline_orig) = baseline_opt {
                let (baseline_cmp, compare_val) =
                    if name == "modeled_runout" && baseline_orig.is_object() {
                        // The detector explicitly leaves functional style unknown.
                        let mut b_map = JsonMap::new();
                        let mut c_map = JsonMap::new();
                        let val_obj = value.as_object();
                        for (k, v) in baseline_orig.as_object().unwrap() {
                            if k != "style" {
                                b_map.insert(k.clone(), v.clone());
                                c_map.insert(
                                    k.clone(),
                                    val_obj
                                        .and_then(|m| m.get(k))
                                        .cloned()
                                        .unwrap_or(Value::Null),
                                );
                            }
                        }
                        (Value::Object(b_map), Value::Object(c_map))
                    } else {
                        (baseline_orig.clone(), value.clone())
                    };
                if !same_value(&compare_val, &baseline_cmp) {
                    let mut c = JsonMap::new();
                    c.insert("property".to_string(), Value::from(name.as_str()));
                    c.insert("step_value".to_string(), measured[name].clone());
                    c.insert("override".to_string(), value.clone());
                    c.insert(
                        "reason".to_string(),
                        Value::from("Operator value differs from the original STEP measurement."),
                    );
                    conflicts.push(c);
                }
            }
        }

        // A designation is a proposed specification, not an excuse to replace geometry.
        let standard = match effective.get("standard") {
            Some(Value::String(s)) => s.clone(),
            Some(v) if value_is_truthy(v) => v.to_string(),
            _ => String::new(),
        };
        if let Some(caps) = metric_re().captures(&standard) {
            let mut dimensions: Vec<(&str, f64)> =
                vec![("major_diameter_mm", caps[1].parse::<f64>().unwrap_or(0.0))];
            if let Some(m2) = caps.get(2) {
                dimensions.push(("pitch_mm", m2.as_str().parse::<f64>().unwrap_or(0.0)));
            }
            for (name, val) in dimensions {
                if let Some(meas) = measured.get(name).and_then(num_f64) {
                    if (val - meas).abs() > 0.01 {
                        let val_g = py_format("g", val).unwrap_or_else(|_| format!("{val}"));
                        let mut c = JsonMap::new();
                        c.insert("property".to_string(), Value::from("standard"));
                        c.insert("step_value".to_string(), measured[name].clone());
                        c.insert("override".to_string(), Value::from(standard.clone()));
                        c.insert(
                            "reason".to_string(),
                            Value::from(format!(
                                "Designation implies {name}={val_g}; original STEP differs."
                            )),
                        );
                        conflicts.push(c);
                    }
                }
            }
        }

        if let Some(nom) = overrides
            .get("nominal_diameter_mm")
            .filter(|v| value_is_truthy(v))
            .and_then(num_f64)
        {
            if let Some(maj) = measured.get("major_diameter_mm").and_then(num_f64) {
                if (nom - maj).abs() > 0.01 {
                    let mut c = JsonMap::new();
                    c.insert("property".to_string(), Value::from("nominal_diameter_mm"));
                    c.insert(
                        "step_value".to_string(),
                        measured["major_diameter_mm"].clone(),
                    );
                    c.insert(
                        "override".to_string(),
                        overrides["nominal_diameter_mm"].clone(),
                    );
                    c.insert(
                        "reason".to_string(),
                        Value::from(
                            "Nominal diameter differs from modeled major diameter; choose target design.",
                        ),
                    );
                    conflicts.push(c);
                }
            }
        }

        let decision = intent
            .get("target_decision")
            .and_then(Value::as_str)
            .unwrap_or("unresolved");
        let decision_note = intent
            .get("decision_note")
            .and_then(Value::as_str)
            .unwrap_or("");
        let mut notes: Vec<String> = Vec::new();
        if !conflicts.is_empty() {
            if decision == "keep_step" {
                for conflict in &conflicts {
                    if let Some(prop) = conflict.get("property").and_then(Value::as_str) {
                        effective.insert(
                            prop.to_string(),
                            measured.get(prop).cloned().unwrap_or(Value::Null),
                        );
                    }
                }
                notes.push(
                    "Conflicting edits retained for audit but excluded from effective configuration: original STEP selected."
                        .to_string(),
                );
            } else if decision == "revise_target" && !decision_note.trim().is_empty() {
                issues.push(
                    "Revised target selected. Supply and re-extract revised STEP before final geometry verification; original target remains unchanged."
                        .to_string(),
                );
            } else {
                issues.push(
                    "Resolve conflicts with an explicit target-design decision and a reason for a revised target."
                        .to_string(),
                );
            }
        }

        if let (Some(lead), Some(pitch), Some(starts)) = (
            effective.get("lead_mm").and_then(num_f64),
            effective.get("pitch_mm").and_then(num_f64),
            effective.get("starts").and_then(num_f64),
        ) {
            if (lead - pitch * starts).abs() > 0.005 {
                issues.push("Lead must equal pitch multiplied by starts.".to_string());
            }
        }
        if let (Some(maj), Some(min_)) = (
            effective
                .get("major_diameter_mm")
                .filter(|v| value_is_truthy(v))
                .and_then(num_f64),
            effective
                .get("minor_diameter_mm")
                .filter(|v| value_is_truthy(v))
                .and_then(num_f64),
        ) {
            if min_ >= maj {
                issues.push("Minor diameter must be smaller than major diameter.".to_string());
            }
        }
        if let (Some(ffl), Some(ax)) = (
            effective
                .get("full_form_length_mm")
                .filter(|v| value_is_truthy(v))
                .and_then(num_f64),
            effective
                .get("axial_extent_mm")
                .filter(|v| value_is_truthy(v))
                .and_then(Value::as_array),
        ) {
            if ax.len() >= 2 {
                if let (Some(a0), Some(a1)) = (num_f64(&ax[0]), num_f64(&ax[1])) {
                    if ffl > a1 - a0 + 1e-6 {
                        issues.push("Full-form length exceeds modeled axial extent.".to_string());
                    }
                }
            }
        }

        let mut missing: Vec<String> = REQUIRED
            .iter()
            .filter(|&&k| effective.get(k).is_none_or(Value::is_null))
            .map(|&k| k.to_string())
            .collect();
        missing.sort();
        let runout_style = effective
            .get("modeled_runout")
            .and_then(Value::as_object)
            .and_then(|r| r.get("style"))
            .and_then(Value::as_str);
        if matches!(runout_style, None | Some("" | "unresolved")) {
            missing.push("modeled_runout.style / functional termination requirement".to_string());
        }

        let confirmed = intent
            .get("confirmed")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        let ready = missing.is_empty() && issues.is_empty() && confirmed;
        let status = if ready {
            "ready_for_compatibility_review"
        } else if !conflicts.is_empty() && decision == "unresolved" {
            "needs_target_decision"
        } else if !conflicts.is_empty() && decision == "revise_target" {
            "revised_target_required"
        } else {
            "needs_confirmation"
        };

        let mut entry = region.clone();
        entry.insert("geometry_values".to_string(), Value::Object(measured));
        entry.insert("user_overrides".to_string(), Value::Object(overrides));
        entry.insert("effective_values".to_string(), Value::Object(effective));
        entry.insert(
            "conflicts".to_string(),
            Value::Array(conflicts.into_iter().map(Value::Object).collect()),
        );
        entry.insert(
            "issues".to_string(),
            Value::Array(issues.into_iter().map(Value::String).collect()),
        );
        entry.insert(
            "notes".to_string(),
            Value::Array(notes.into_iter().map(Value::String).collect()),
        );
        entry.insert(
            "missing_inputs".to_string(),
            Value::Array(missing.into_iter().map(Value::String).collect()),
        );
        entry.insert(
            "specifications_confirmed".to_string(),
            Value::Bool(confirmed),
        );
        entry.insert("target_decision".to_string(), Value::from(decision));
        entry.insert("decision_note".to_string(), Value::from(decision_note));
        entry.insert("configuration_ready".to_string(), Value::Bool(ready));
        entry.insert(
            "downstream_verification_allowed".to_string(),
            Value::Bool(ready),
        );
        entry.insert("status".to_string(), Value::from(status));
        results.push(entry);
    }

    for region in &mut results {
        let geom_vals = region
            .get("geometry_values")
            .cloned()
            .unwrap_or(Value::Null);
        region.insert("teaching_geometry_values".to_string(), geom_vals);
        let stages = region_stages(region, &target, &document_conflicts);
        let geom_ready = stages
            .get("teaching_geometry_configuration")
            .and_then(Value::as_object)
            .and_then(|s| s.get("ok"))
            .and_then(Value::as_bool)
            .unwrap_or(false);
        let spec_ok = stages
            .get("manufacturing_specification_review")
            .and_then(Value::as_object)
            .and_then(|s| s.get("ok"))
            .and_then(Value::as_bool)
            .unwrap_or(false);
        let config_ready = region
            .get("configuration_ready")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        let mfg_ready = config_ready && spec_ok;
        region.insert("stage_status".to_string(), Value::Object(stages));
        region.insert(
            "geometry_configuration_ready".to_string(),
            Value::Bool(geom_ready),
        );
        region.insert(
            "manufacturing_configuration_ready".to_string(),
            Value::Bool(mfg_ready),
        );
        // Legacy booleans remain conservative; consumers should use scoped gates.
        region.insert("configuration_ready".to_string(), Value::Bool(mfg_ready));
        region.insert(
            "downstream_verification_allowed".to_string(),
            Value::Bool(mfg_ready),
        );
    }

    let all_geom_ready = !results.is_empty()
        && results.iter().all(|r| {
            r.get("geometry_configuration_ready")
                .and_then(Value::as_bool)
                .unwrap_or(false)
        });
    let all_config_ready = !results.is_empty()
        && results.iter().all(|r| {
            r.get("configuration_ready")
                .and_then(Value::as_bool)
                .unwrap_or(false)
        });
    let review_for_digest = match validated_review {
        Some(m) => Value::Object(m),
        None => Value::Null,
    };
    let mut out = extracted.clone();
    out.insert(
        "regions".to_string(),
        Value::Array(results.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "review_identity".to_string(),
        Value::from(digest(&review_for_digest)),
    );
    out.insert("teaching_target".to_string(), Value::Object(target.clone()));
    out.insert(
        "document_conflicts".to_string(),
        Value::Array(document_conflicts.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "geometry_analysis_allowed".to_string(),
        Value::Bool(target.get("source").and_then(Value::as_str) == Some("original_step")),
    );
    out.insert(
        "geometry_configuration_ready".to_string(),
        Value::Bool(all_geom_ready),
    );
    out.insert(
        "manufacturing_design_confirmed".to_string(),
        Value::Bool(false),
    );
    out.insert(
        "configuration_ready".to_string(),
        Value::Bool(all_config_ready),
    );
    out.insert("physical_machine_ready".to_string(), Value::Bool(false));
    Ok(out)
}
