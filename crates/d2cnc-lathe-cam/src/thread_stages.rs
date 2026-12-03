//! Separate original-geometry checks from manufacturing requirements and output.
//! Ported 1:1 from `lathe_cam/thread_stages.py`.

use std::fs;
use std::path::Path;

use sc_occ::BRepCheck::BRepCheck_Analyzer;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{py_format, py_sha256_hex, BTreeSet, IndexSet, JsonMap, Value};

use crate::verification_timeout::classify_verdict;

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

fn join_str_array(arr: Option<&Vec<Value>>, sep: &str) -> String {
    let Some(items) = arr else {
        return String::new();
    };
    let parts: Vec<&str> = items.iter().filter_map(Value::as_str).collect();
    parts.join(sep)
}

pub struct StepTargetGeometry<'a> {
    pub shape: Option<&'a TopoDS_Shape>,
    pub body_count: i64,
    pub volume: Option<f64>,
    pub source_sha256: Option<&'a str>,
    pub path: &'a Path,
}

// py: lathe_cam/thread_stages.py::stage @ 22d9db43eaba
pub fn stage(
    status: &str,
    missing_inputs: &[String],
    missing_capabilities: &[String],
    issues: &[String],
    scope: &str,
) -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    out.insert("status".to_string(), Value::String(status.to_string()));
    out.insert("ok".to_string(), Value::Bool(status == "passed"));
    out.insert(
        "missing_inputs".to_string(),
        Value::Array(missing_inputs.iter().cloned().map(Value::String).collect()),
    );
    out.insert(
        "missing_capabilities".to_string(),
        Value::Array(
            missing_capabilities
                .iter()
                .cloned()
                .map(Value::String)
                .collect(),
        ),
    );
    out.insert(
        "issues".to_string(),
        Value::Array(issues.iter().cloned().map(Value::String).collect()),
    );
    out.insert("scope".to_string(), Value::String(scope.to_string()));
    out
}

// py: lathe_cam/thread_stages.py::geometry_consistency @ ab67a18c4b52
pub fn geometry_consistency(region: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    let empty = JsonMap::new();
    let p = region
        .get("properties")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let required = [
        "axis",
        "side",
        "major_diameter_mm",
        "minor_diameter_mm",
        "lead_mm",
        "starts",
        "pitch_mm",
        "handedness",
        "axial_extent_mm",
        "flank_profile",
    ];
    let mut missing: Vec<String> = Vec::new();
    for k in required {
        let val = p
            .get(k)
            .and_then(Value::as_object)
            .and_then(|prop| prop.get("value"));
        if val.is_none_or(Value::is_null) {
            missing.push(k.to_string());
        }
    }
    let mut issues: Vec<String> = Vec::new();
    for name in required {
        let prop = p.get(name).and_then(Value::as_object).unwrap_or(&empty);
        if prop.get("value").is_some_and(|v| !v.is_null()) {
            let status = prop.get("status").and_then(Value::as_str);
            let conf = prop.get("confidence").and_then(Value::as_str);
            if status != Some("measured") || matches!(conf, Some("unknown" | "low")) {
                issues.push(format!(
                    "{name}: reliable measured evidence is unavailable."
                ));
            }
        }
    }
    let get_val = |k: &str| {
        p.get(k)
            .and_then(Value::as_object)
            .and_then(|prop| prop.get("value"))
    };
    for name in [
        "major_diameter_mm",
        "minor_diameter_mm",
        "lead_mm",
        "starts",
        "pitch_mm",
    ] {
        if let Some(v) = get_val(name).filter(|v| !v.is_null()) {
            let valid = match v {
                Value::Number(n) => n.as_f64().is_some_and(|f| f.is_finite() && f > 0.0),
                _ => false,
            };
            if !valid {
                issues.push(format!("{name}: measurement must be positive and finite."));
            }
        }
    }
    if missing.is_empty() && issues.is_empty() {
        let minor = get_val("minor_diameter_mm")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        let major = get_val("major_diameter_mm")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        if minor >= major {
            issues.push("Measured minor diameter is not smaller than major diameter.".to_string());
        }
        let starts = get_val("starts").and_then(Value::as_f64).unwrap_or(0.0);
        if (starts as i64) as f64 != starts {
            issues.push("Measured starts is not an integer.".to_string());
        }
        let lead = get_val("lead_mm").and_then(Value::as_f64).unwrap_or(0.0);
        let pitch = get_val("pitch_mm").and_then(Value::as_f64).unwrap_or(0.0);
        if (lead - pitch * starts).abs() > 0.005 {
            issues.push("Measured lead disagrees with pitch multiplied by starts.".to_string());
        }
        if let Some(ext) = get_val("axial_extent_mm").and_then(Value::as_array) {
            if ext.len() >= 2 {
                let z0 = ext[0].as_f64().unwrap_or(0.0);
                let z1 = ext[1].as_f64().unwrap_or(0.0);
                if z1 <= z0 {
                    issues.push("Measured axial extent is not increasing.".to_string());
                }
            }
        }
        let angular_counts = p
            .get("starts")
            .and_then(Value::as_object)
            .and_then(|sp| sp.get("evidence"))
            .and_then(Value::as_object)
            .and_then(|ev| ev.get("angular_counts"))
            .is_some_and(value_is_truthy);
        if !angular_counts {
            issues.push("Independent start-count evidence is missing.".to_string());
        }
    }
    stage(
        if !missing.is_empty() || !issues.is_empty() {
            "unresolved"
        } else {
            "passed"
        },
        &missing,
        &[],
        &issues,
        "Measured thread configuration consistency within sampled extraction scope; not manufacturing conformity or executed-stock verification.",
    )
}

// py: lathe_cam/thread_stages.py::region_stages @ 90ec9a2f6e41
pub fn region_stages(
    region: &JsonMap<String, Value>,
    teaching_target: &JsonMap<String, Value>,
    document_conflicts: &[JsonMap<String, Value>],
) -> JsonMap<String, Value> {
    let measured = geometry_consistency(region);
    let empty = JsonMap::new();
    let values = region
        .get("effective_values")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let mut functional_missing: Vec<String> = Vec::new();
    if values.get("full_form_length_mm").is_none_or(Value::is_null) {
        functional_missing.push("full_form_length_mm".to_string());
    }
    let runout_style = values
        .get("modeled_runout")
        .and_then(Value::as_object)
        .and_then(|r| r.get("style"))
        .and_then(Value::as_str);
    if matches!(runout_style, None | Some("" | "unresolved")) {
        functional_missing.push("functional_runout_requirement".to_string());
    }
    let mut tolerance_missing: Vec<String> = Vec::new();
    for k in ["standard", "tolerance_class"] {
        if values.get(k).is_none_or(Value::is_null) {
            tolerance_missing.push(k.to_string());
        }
    }
    let mut design_missing: Vec<String> = Vec::new();
    if document_conflicts
        .iter()
        .any(|c| c.get("status").and_then(Value::as_str) == Some("unresolved"))
    {
        design_missing.push("drawing_step_conflict_resolution".to_string());
    }
    if region.get("conflicts").is_some_and(value_is_truthy)
        && region.get("target_decision").and_then(Value::as_str) != Some("keep_step")
    {
        design_missing.push("override_target_design_decision_or_revised_geometry".to_string());
    }
    let mut spec_set: BTreeSet<String> = BTreeSet::new();
    for s in functional_missing
        .iter()
        .chain(tolerance_missing.iter())
        .chain(design_missing.iter())
    {
        spec_set.insert(s.clone());
    }
    let mut specification_missing: Vec<String> = spec_set.into_iter().collect();
    if !region
        .get("specifications_confirmed")
        .is_some_and(value_is_truthy)
    {
        specification_missing.push("required_specifications_confirmation".to_string());
    }
    let selected = teaching_target.get("source").and_then(Value::as_str) == Some("original_step");
    let measured_ok = measured.get("ok").and_then(Value::as_bool).unwrap_or(false);
    let measured_missing: Vec<String> = measured
        .get("missing_inputs")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(Value::as_str)
                .map(ToString::to_string)
                .collect()
        })
        .unwrap_or_default();
    let measured_issues: Vec<String> = measured
        .get("issues")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(Value::as_str)
                .map(ToString::to_string)
                .collect()
        })
        .unwrap_or_default();
    let region_issues: Vec<String> = region
        .get("issues")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(Value::as_str)
                .map(ToString::to_string)
                .collect()
        })
        .unwrap_or_default();

    let mut teaching_missing = Vec::new();
    if !selected {
        teaching_missing.push("teaching_geometry_target".to_string());
    }
    teaching_missing.extend(measured_missing);

    let mut removal_missing =
        vec!["verified_thread_blank_tool_envelope_and_entry_access".to_string()];
    if !(selected && measured_ok) {
        removal_missing.push("verified_teaching_geometry_configuration".to_string());
    }

    let mut func_and_design = functional_missing.clone();
    func_and_design.extend(design_missing.iter().cloned());

    let mut tol_and_design = tolerance_missing.clone();
    tol_and_design.extend(design_missing.iter().cloned());

    let mut out = JsonMap::new();
    out.insert(
        "thread_geometry_consistency".to_string(),
        Value::Object(measured),
    );
    out.insert(
        "teaching_geometry_configuration".to_string(),
        Value::Object(stage(
            if selected && measured_ok {
                "passed"
            } else {
                "unresolved"
            },
            &teaching_missing,
            &[],
            &measured_issues,
            "Original STEP geometry only; user overrides and drawing notes do not replace this target.",
        )),
    );
    out.insert(
        "pre_thread_geometry_preparation".to_string(),
        Value::Object(stage(
            "not_evaluated",
            &["verified_preparation_stock_and_declared_tool_access".to_string()],
            &[],
            &[],
            "Functional thread-specific blanks are not verified. Conservative cylindrical preparation is checked separately against original geometry without manufacturing specifications.",
        )),
    );
    out.insert(
        "teaching_thread_removal_simulation".to_string(),
        Value::Object(stage(
            "not_evaluated",
            &removal_missing,
            &[],
            &[],
            "Development/teaching simulation of the original STEP; missing manufacturing designation/tolerance does not block geometry work.",
        )),
    );
    out.insert(
        "functional_thread_planning".to_string(),
        Value::Object(stage(
            if !func_and_design.is_empty() {
                "blocked"
            } else {
                "not_evaluated"
            },
            &func_and_design,
            &[],
            &[],
            "Functional engagement and pullout planning needs approved usable length and functional runout; modeled extent is not substituted.",
        )),
    );
    out.insert(
        "thread_tolerance_verification".to_string(),
        Value::Object(stage(
            if !tol_and_design.is_empty() {
                "blocked"
            } else {
                "not_evaluated"
            },
            &tol_and_design,
            &["thread_standard_tolerance_conformity_verification".to_string()],
            &[],
            "Manufacturing conformity, separate from geometric measurements.",
        )),
    );
    out.insert(
        "manufacturing_specification_review".to_string(),
        Value::Object(stage(
            if !specification_missing.is_empty() || !region_issues.is_empty() {
                "blocked"
            } else {
                "passed"
            },
            &specification_missing,
            &[],
            &region_issues,
            "Required thread specifications only, not manufacturing design approval.",
        )),
    );
    out.insert(
        "machine_ready_output".to_string(),
        Value::Object(stage(
            "blocked",
            &[
                "manufacturing_design_approval".to_string(),
                "verified_controller_and_physical_setup".to_string(),
            ],
            &[],
            &[],
            "Original STEP selection for teaching never confirms a correct manufacturing design.",
        )),
    );
    out
}

// py: lathe_cam/thread_stages.py::execution_summary @ 6021a7e5681d
pub fn execution_summary(row: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    let empty = JsonMap::new();
    let blank = row
        .get("local_preparation")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let replay = row
        .get("replay")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let nc = row
        .get("nc_verification")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let issues = row.get("issues").and_then(Value::as_array);
    let issues_joined = join_str_array(issues, "; ");

    let make = |stage_name: &str, blocker: String, next_action: String| {
        let mut out = JsonMap::new();
        out.insert("stage".to_string(), Value::String(stage_name.to_string()));
        out.insert("blocker".to_string(), Value::String(blocker));
        out.insert("next_action".to_string(), Value::String(next_action));
        out
    };

    if row.get("status").and_then(Value::as_str) == Some("inputs_changed") {
        return make(
            "Reverification required",
            issues_joined,
            "Apply setup & run CAM with the current inputs.".to_string(),
        );
    }
    if row.get("missing_inputs").is_some_and(value_is_truthy) {
        return make(
            "Tool geometry required",
            "Installed cutter and holder measurements are unknown.".to_string(),
            "Select development tooling and Apply setup & run CAM for an explicitly synthetic simulation, or enter measured tooling.".to_string(),
        );
    }
    let finish = row
        .get("finishing")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    if !finish.is_empty()
        && !finish
            .get("replay")
            .and_then(Value::as_object)
            .and_then(|r| r.get("ok"))
            .is_some_and(value_is_truthy)
    {
        let fin_issues = finish
            .get("replay")
            .and_then(Value::as_object)
            .and_then(|r| r.get("issues"))
            .and_then(Value::as_array);
        return make(
            "Intended-contact finishing verification",
            join_str_array(fin_issues, "; "),
            "Review the failed contact proof and remaining surfaces; failed finishing cuts are excluded from transferred stock.".to_string(),
        );
    }

    let stage_name = if !blank.is_empty() && !blank.get("ok").is_some_and(value_is_truthy) {
        if row.get("side").and_then(Value::as_str) == Some("external") {
            "Local OD profiling"
        } else {
            "Local boring"
        }
    } else if !replay.is_empty() && !replay.get("ok").is_some_and(value_is_truthy) {
        let replay_val = Value::Object(replay.clone());
        let verdict = row
            .get("verification_verdict")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .map(ToString::to_string)
            .or_else(|| {
                replay
                    .get("verification_verdict")
                    .and_then(Value::as_str)
                    .filter(|s| !s.is_empty())
                    .map(ToString::to_string)
            })
            .or_else(|| classify_verdict(Some(&replay_val), None));
        match verdict.as_deref() {
            Some("timeout") => "Verification timed out",
            Some("contact_unresolved") => "Contact unresolved",
            Some("collision_established") => "Collision established",
            _ => "Helical removal verification",
        }
    } else if !nc.is_empty() && !nc.get("ok").is_some_and(value_is_truthy) {
        "Independent NC reconstruction"
    } else if let Some(b) = row.get("finish_blocker").and_then(Value::as_object) {
        let meas = b
            .get("measurement_mm3")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        let lim = b.get("limit_mm3").and_then(Value::as_f64).unwrap_or(0.0);
        let meas_s = py_format(".6f", meas).unwrap_or_else(|_| format!("{meas:.6}"));
        let lim_s = py_format("g", lim).unwrap_or_else(|_| format!("{lim}"));
        let remedy = b
            .get("remedy")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        return make(
            "Finished-STEP comparison",
            format!("{meas_s} mm3 excess; limit {lim_s} mm3."),
            remedy,
        );
    } else if row.get("thread_finished").is_some_and(value_is_truthy) {
        return make(
            "Thread region geometry verified",
            String::new(),
            "Review whole-part comparison and separate physical readiness.".to_string(),
        );
    } else {
        "Thread prerequisites"
    };

    let mut remedies: IndexSet<String> = IndexSet::new();
    if let Some(blockers) = row.get("blockers").and_then(Value::as_array) {
        for b in blockers {
            if let Some(rem) = b
                .as_object()
                .and_then(|m| m.get("remedy"))
                .and_then(Value::as_str)
            {
                remedies.insert(rem.to_string());
            }
        }
    }
    let next_action = if remedies.is_empty() {
        "Supply the stated input and rerun simulation.".to_string()
    } else {
        remedies.into_iter().collect::<Vec<_>>().join(" ")
    };
    make(stage_name, issues_joined, next_action)
}

// py: lathe_cam/thread_stages.py::verify_original_step_target @ d4b146668d55
pub fn verify_original_step_target(geometry: &StepTargetGeometry<'_>) -> JsonMap<String, Value> {
    let mut issues: Vec<String> = Vec::new();
    let check_res: Result<(), String> = (|| {
        let shape_valid = match geometry.shape {
            None => false,
            Some(sh) if sh.IsNull() => false,
            Some(sh) => BRepCheck_Analyzer::new(sh)
                .map_err(|e| e.to_string())?
                .IsValid(),
        };
        if !shape_valid {
            issues.push("Original STEP B-rep is missing or invalid.".to_string());
        }
        if geometry.body_count != 1 {
            issues.push("A single solid is required for this target geometry check.".to_string());
        }
        let vol_ok = geometry.volume.is_some_and(|v| v.is_finite() && v > 0.0);
        if !vol_ok {
            issues.push("Original STEP has no positive finite solid volume.".to_string());
        }
        let sha_ok = match geometry.source_sha256.filter(|s| !s.is_empty()) {
            None => false,
            Some(expected) => {
                let bytes = fs::read(geometry.path).map_err(|e| e.to_string())?;
                py_sha256_hex(&bytes) == expected
            }
        };
        if !sha_ok {
            issues.push("STEP bytes differ from the imported geometry identity.".to_string());
        }
        Ok(())
    })();
    if let Err(exc) = check_res {
        issues.push(exc);
    }

    let mut out = stage(
        if !issues.is_empty() { "failed" } else { "passed" },
        &[],
        &[],
        &issues,
        "Original STEP source identity and OCC solid validity only; not machining accuracy, design approval or tolerance compliance.",
    );
    out.insert(
        "geometry_sha256".to_string(),
        geometry
            .source_sha256
            .map(|s| Value::String(s.to_string()))
            .unwrap_or(Value::Null),
    );
    out.insert(
        "checks".to_string(),
        Value::Array(vec![
            Value::String("source_identity".to_string()),
            Value::String("occ_brep_validity".to_string()),
            Value::String("single_positive_volume_solid".to_string()),
        ]),
    );
    out
}
