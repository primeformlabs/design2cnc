//! Lathe process planning, tool selection, and feasibility assessment.
//! Ported 1:1 from `lathe_cam/planning.py`.

use sc_py::{py_float_repr, py_format, IndexSet, JsonMap, ScError, ScResult, Value};

use crate::features::feature_coverage_report;
use crate::feeds::resolve_material;
use crate::machine::{envelope_verified, load_machine};
use crate::models::{
    FeasibilityStatus, FeatureLifecycle, MachiningFeature, PlannedOperation, ToolAssembly,
    TurningProfile,
};
use crate::setup_model::{resolve_setup_inputs, setup_to_stock_dict};
pub use crate::setup_model::{
    DEFAULT_CHUCK_GRIP_MM, DEFAULT_PARTOFF_KERF_MM, FACE_STOCK_ALLOWANCE_MM,
    PARTOFF_JAW_CLEARANCE_MM, STOCK_DIA_ALLOWANCE_MM,
};
use crate::tool_conventions::blade_cutting_width;
use crate::tooling::assess_tool_suitability;

// Re-export allowances used by toolpath / tests
pub const PARTOFF_KERF_MM: f64 = DEFAULT_PARTOFF_KERF_MM;
pub const BORE_BAR_ENTRY_CLEARANCE_MM: f64 = 0.5;
pub const BORE_MAX_LD_RATIO: f64 = 4.0;

pub const _GEOMETRY_BLOCKERS: [&str; 18] = [
    "cutting_polygon",
    "holder_polygon",
    "projection",
    "centre_height",
    "reference_point",
    "measured_evidence",
    "material_suitability",
    "threading_pitch_range",
    "threading_tip_geometry",
    "drill_point_angle",
    "drill_depth_limit",
    "centre_drill_diameter",
    "parting_tip_radius",
    "centre_crossing_allowance",
    "parting_tip_geometry",
    "groove_depth",
    "groove_width",
    "boring_minimum_entry",
];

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

fn py_val_str(v: Option<&Value>) -> String {
    match v {
        None | Some(Value::Null) => "None".to_string(),
        Some(Value::String(s)) => s.clone(),
        Some(Value::Bool(b)) => {
            if *b {
                "True".to_string()
            } else {
                "False".to_string()
            }
        }
        Some(Value::Number(n)) => {
            if let Some(i) = n.as_i64() {
                i.to_string()
            } else if let Some(u) = n.as_u64() {
                u.to_string()
            } else if let Some(f) = n.as_f64() {
                py_float_repr(f)
            } else {
                n.to_string()
            }
        }
        Some(Value::Array(arr)) => {
            let inner: Vec<String> = arr
                .iter()
                .map(|x| match x {
                    Value::String(s) => format!("'{s}'"),
                    other => py_val_str(Some(other)),
                })
                .collect();
            format!("[{}]", inner.join(", "))
        }
        Some(Value::Object(map)) => {
            let inner: Vec<String> = map
                .iter()
                .map(|(k, val)| {
                    let vs = match val {
                        Value::String(s) => format!("'{s}'"),
                        other => py_val_str(Some(other)),
                    };
                    format!("'{k}': {vs}")
                })
                .collect();
            format!("{{{}}}", inner.join(", "))
        }
    }
}

fn to_f64(v: &Value) -> ScResult<f64> {
    match v {
        Value::Number(n) => n
            .as_f64()
            .ok_or_else(|| ScError::ValueError("invalid float".to_string())),
        Value::Bool(b) => Ok(if *b { 1.0 } else { 0.0 }),
        Value::String(s) => s
            .trim()
            .parse::<f64>()
            .map_err(|_| ScError::ValueError(format!("could not convert string to float: '{s}'"))),
        _ => Err(ScError::TypeError(
            "float() argument must be a string or a real number".to_string(),
        )),
    }
}

fn to_i64(v: &Value) -> ScResult<i64> {
    match v {
        Value::Number(n) => {
            if let Some(i) = n.as_i64() {
                Ok(i)
            } else if let Some(u) = n.as_u64() {
                i64::try_from(u).map_err(|_| ScError::ValueError("int overflow".to_string()))
            } else if let Some(f) = n.as_f64() {
                Ok(f as i64)
            } else {
                Err(ScError::ValueError("invalid int".to_string()))
            }
        }
        Value::Bool(b) => Ok(if *b { 1 } else { 0 }),
        Value::String(s) => s
            .trim()
            .parse::<i64>()
            .map_err(|_| ScError::ValueError(format!("invalid literal for int(): '{s}'"))),
        _ => Err(ScError::TypeError(
            "int() argument must be a string or a real number".to_string(),
        )),
    }
}

fn fmt_g(v: f64) -> String {
    py_format("g", v).unwrap_or_else(|_| format!("{v}"))
}

fn fmt_f1(v: f64) -> String {
    py_format(".1f", v).unwrap_or_else(|_| format!("{v:.1}"))
}

fn fmt_f0(v: f64) -> String {
    py_format(".0f", v).unwrap_or_else(|_| format!("{v:.0}"))
}

fn fmt_f3(v: f64) -> String {
    py_format(".3f", v).unwrap_or_else(|_| format!("{v:.3}"))
}

// py: lathe_cam/planning.py::build_process_plan @ 9e579a99f62b
#[allow(clippy::too_many_arguments)]
pub fn build_process_plan(
    profile: &TurningProfile,
    features: &mut [MachiningFeature],
    material_type: Option<&str>,
    machine_id: &str,
    family: &str,
    thread_specs: Option<&[JsonMap<String, Value>]>,
    assume_bar_work: bool,
    material_was_omitted: bool,
    stock_definition: Option<&JsonMap<String, Value>>,
    setup_definition: Option<&JsonMap<String, Value>>,
    tooling_state: Option<&JsonMap<String, Value>>,
) -> ScResult<JsonMap<String, Value>> {
    let machine = load_machine(machine_id)?;
    let mut material_info = resolve_material(if material_was_omitted {
        None
    } else {
        material_type
    })?;
    // If caller passed a value, still resolve (may assume on unknown)
    if !material_was_omitted {
        material_info = resolve_material(material_type)?;
    }
    let material = material_info
        .get("material_key")
        .and_then(Value::as_str)
        .unwrap_or("mild_steel")
        .to_string();
    let mut setup_def = setup_definition.cloned().unwrap_or_default();
    if !setup_def.contains_key("assume_bar_work") {
        setup_def.insert("assume_bar_work".to_string(), Value::Bool(assume_bar_work));
    }
    let bar_work_flag = setup_def
        .get("assume_bar_work")
        .map(value_is_truthy)
        .unwrap_or(true);
    let t_specs = thread_specs.unwrap_or(&[]);
    let ops = _plan_operations(
        profile,
        features,
        &machine,
        &material,
        family,
        t_specs,
        bar_work_flag,
    )?;
    _mark_features_planned(features, &ops);

    let empty = JsonMap::new();
    let envelope = machine
        .get("envelope")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let grip_mm = envelope
        .get("preferred_bar_grip_mm")
        .filter(|v| value_is_truthy(v))
        .or_else(|| {
            envelope
                .get("min_chuck_grip_length_mm")
                .filter(|v| value_is_truthy(v))
        })
        .map(to_f64)
        .transpose()?
        .unwrap_or(DEFAULT_CHUCK_GRIP_MM);

    // Missing geometry may produce a diagnostic setup, never an invented kerf.
    let mut kerf_w = 0.0_f64;
    let mut width_issue: Option<JsonMap<String, Value>> = None;
    for op in &ops {
        if let Some(ref asm) = op.assembly {
            if asm.role == "partoff" {
                match blade_cutting_width(&asm.to_dict()) {
                    Ok(w) => kerf_w = w,
                    Err(exc) => {
                        let mut iss = JsonMap::new();
                        iss.insert(
                            "code".to_string(),
                            Value::from("partoff_cutting_width_unresolved"),
                        );
                        iss.insert("severity".to_string(), Value::from("error"));
                        iss.insert(
                            "message".to_string(),
                            Value::from(exc.message().to_string()),
                        );
                        iss.insert(
                            "required_correction".to_string(),
                            Value::from(
                                "Specify the selected insert's documented cutting-edge width before calculating a parting setup.",
                            ),
                        );
                        width_issue = Some(iss);
                    }
                }
                break;
            }
        }
    }

    let mut resolved =
        resolve_setup_inputs(profile, stock_definition, Some(&setup_def), grip_mm, kerf_w);
    let mut setup = resolved
        .get("setup")
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();
    let kerf_status = if width_issue.is_some() {
        "unresolved"
    } else if kerf_w != 0.0 {
        "selected_insert"
    } else {
        "no_parting_tool"
    };
    if let Some(Value::Array(cands)) = resolved.get_mut("setup_candidates") {
        for cand in cands.iter_mut() {
            if let Some(cand_setup) = cand
                .as_object_mut()
                .and_then(|c| c.get_mut("setup"))
                .and_then(Value::as_object_mut)
            {
                if *cand_setup == setup {
                    cand_setup.insert("kerf_width_status".to_string(), Value::from(kerf_status));
                    break;
                }
            }
        }
    }
    setup.insert("kerf_width_status".to_string(), Value::from(kerf_status));
    let explicit_stock = stock_definition.is_some_and(|sd| {
        !sd.is_empty()
            && (sd.get("diameter_mm").is_some_and(|v| !v.is_null())
                || sd.get("length_mm").is_some_and(|v| !v.is_null()))
    });
    let stock = setup_to_stock_dict(&setup, !explicit_stock);
    let setup_bar_work = setup
        .get("assume_bar_work")
        .map(value_is_truthy)
        .unwrap_or(true);
    let (mut feasibility, mut issues) = _feasibility(
        profile,
        features,
        &ops,
        &machine,
        &material,
        family,
        t_specs,
        setup_bar_work,
        Some(&stock),
    )?;
    if let Some(wi) = width_issue {
        issues.push(wi);
        feasibility = FeasibilityStatus::NOT_DOABLE;
    }
    if let Some(blockers) = resolved.get("blockers").and_then(Value::as_array) {
        for b_val in blockers {
            if let Some(blocker) = b_val.as_object() {
                issues.push(blocker.clone());
                if blocker.get("severity").and_then(Value::as_str) == Some("error") {
                    feasibility = FeasibilityStatus::NOT_DOABLE;
                }
            }
        }
    }

    let coverage = feature_coverage_report(features);
    let stock_len = stock
        .get("length_mm")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    let stock_basis = py_val_str(stock.get("basis"));
    let mut assumptions: Vec<String> = vec![
        "Default operation template: face \u{2192} OD \u{2192} ID \u{2192} grooves/threads \u{2192} part-off (preconditions applied)."
            .to_string(),
        "Tool selection from configured turret assemblies.".to_string(),
        "Threads only when thread_specs metadata is provided.".to_string(),
        if setup.get("assume_bar_work").is_some_and(value_is_truthy) {
            format!(
                "Bar work blank from setup coordinates: {} mm ({stock_basis}). Confirm stickout before running.",
                fmt_f1(stock_len)
            )
        } else {
            "Chuck/fixture workholding assumed (no bar grip allowance).".to_string()
        },
        "Controller dialect is teaching Fanuc-style and is not shop-confirmed.".to_string(),
        "Chuck solid collision remains out of verified scope.".to_string(),
        "Catalogue inventory is available for teaching proposals and is distinct from installed/measured turret tooling."
            .to_string(),
    ];
    let labelled_assumptions = resolved
        .get("input_snapshot")
        .and_then(Value::as_object)
        .and_then(|snap| snap.get("labelled_assumptions"))
        .and_then(Value::as_array);
    if let Some(items) = labelled_assumptions {
        for item_val in items {
            if let Some(item) = item_val.as_object() {
                assumptions.push(format!(
                    "Assumption: {}={}",
                    py_val_str(item.get("field")),
                    py_val_str(item.get("value"))
                ));
            }
        }
    }
    if material_info.get("assumed").is_some_and(value_is_truthy) {
        let reason = material_info
            .get("reason")
            .filter(|v| value_is_truthy(v))
            .and_then(Value::as_str)
            .unwrap_or("Material assumed: mild_steel")
            .to_string();
        assumptions.insert(0, reason);
    }

    let mut declared_ops: Vec<JsonMap<String, Value>> = ops.iter().map(|op| op.to_dict()).collect();
    for op in &mut declared_ops {
        if let Some(asm) = op.get_mut("assembly").and_then(Value::as_object_mut) {
            let role = asm.get("role").and_then(Value::as_str).unwrap_or("");
            let mut reference: Option<Value> = match role {
                "face" | "od_rough" | "bore" => Some(Value::from("contour")),
                "od_profile" | "od_finish" => Some(Value::from("nose_centre")),
                "drill" => Some(Value::from("tool_axis_tip")),
                "groove_external" | "partoff" => Some(Value::from("insert_centerline")),
                _ => None,
            };
            if matches!(role, "partoff" | "groove_external" | "groove_internal") {
                reference = asm
                    .get("z_program_reference")
                    .filter(|v| value_is_truthy(v))
                    .or_else(|| asm.get("ir_reference").filter(|v| value_is_truthy(v)))
                    .cloned();
            }
            if let Some(ref_val) = reference.filter(value_is_truthy) {
                if !asm.get("ir_reference").is_some_and(value_is_truthy) {
                    asm.insert("ir_reference".to_string(), ref_val);
                    asm.insert("reference_assumed".to_string(), Value::Bool(false));
                    asm.insert(
                        "reference_basis".to_string(),
                        Value::from("catalogue_statement"),
                    );
                }
            }
        }
    }

    let mut selected_tools: Vec<Value> = Vec::new();
    for op in &declared_ops {
        let Some(asm) = op
            .get("assembly")
            .filter(|v| value_is_truthy(v))
            .and_then(Value::as_object)
        else {
            continue;
        };
        let mut st = JsonMap::new();
        st.insert(
            "op_id".to_string(),
            op.get("op_id").cloned().unwrap_or(Value::Null),
        );
        st.insert(
            "operation".to_string(),
            op.get("operation").cloned().unwrap_or(Value::Null),
        );
        st.insert(
            "assembly_id".to_string(),
            asm.get("assembly_id").cloned().unwrap_or(Value::Null),
        );
        st.insert(
            "role".to_string(),
            asm.get("role").cloned().unwrap_or(Value::Null),
        );
        st.insert(
            "holder_sku".to_string(),
            asm.get("holder_sku").cloned().unwrap_or(Value::Null),
        );
        st.insert(
            "insert_code".to_string(),
            asm.get("insert_code").cloned().unwrap_or(Value::Null),
        );
        st.insert(
            "source_pages".to_string(),
            asm.get("source_pages")
                .filter(|v| value_is_truthy(v))
                .cloned()
                .unwrap_or_else(|| Value::Array(Vec::new())),
        );
        st.insert(
            "selection_reason".to_string(),
            asm.get("selection_reason").cloned().unwrap_or(Value::Null),
        );
        st.insert(
            "limitations".to_string(),
            asm.get("limitations")
                .filter(|v| value_is_truthy(v))
                .cloned()
                .unwrap_or_else(|| Value::Array(Vec::new())),
        );
        st.insert(
            "missing_specifications".to_string(),
            asm.get("missing_specifications")
                .filter(|v| value_is_truthy(v))
                .cloned()
                .unwrap_or_else(|| Value::Array(Vec::new())),
        );
        st.insert(
            "rejected_candidates".to_string(),
            asm.get("rejected_candidates")
                .filter(|v| value_is_truthy(v))
                .cloned()
                .unwrap_or_else(|| Value::Array(Vec::new())),
        );
        st.insert(
            "inventory_scope".to_string(),
            asm.get("inventory_scope")
                .filter(|v| value_is_truthy(v))
                .cloned()
                .unwrap_or_else(|| Value::from("catalogue_teaching_proposal")),
        );
        st.insert(
            "guide_note".to_string(),
            asm.get("guide_note").cloned().unwrap_or(Value::Null),
        );
        selected_tools.push(Value::Object(st));
    }

    let mut missing_inputs: Vec<Value> = Vec::new();
    if let Some(items) = labelled_assumptions {
        for item_val in items {
            if let Some(item) = item_val.as_object() {
                let mut m = JsonMap::new();
                m.insert(
                    "field".to_string(),
                    item.get("field").cloned().unwrap_or(Value::Null),
                );
                m.insert("status".to_string(), Value::from("assumed"));
                m.insert(
                    "value".to_string(),
                    item.get("value").cloned().unwrap_or(Value::Null),
                );
                missing_inputs.push(Value::Object(m));
            }
        }
    }
    if !tooling_state
        .and_then(|ts| ts.get("installed"))
        .is_some_and(value_is_truthy)
    {
        let mut m = JsonMap::new();
        m.insert("field".to_string(), Value::from("tooling_state.installed"));
        m.insert("status".to_string(), Value::from("missing"));
        m.insert(
            "message".to_string(),
            Value::from(
                "No installed/measured turret tooling provided; using catalogue teaching proposals.",
            ),
        );
        missing_inputs.push(Value::Object(m));
    }

    let mut mat_assump = JsonMap::new();
    mat_assump.insert(
        "assumed".to_string(),
        Value::Bool(
            material_info.get("assumed").is_some_and(value_is_truthy) || material_was_omitted,
        ),
    );
    mat_assump.insert("material_key".to_string(), Value::from(material.as_str()));
    mat_assump.insert(
        "requested".to_string(),
        material_info
            .get("requested")
            .cloned()
            .unwrap_or(Value::Null),
    );
    let mat_reason = material_info
        .get("reason")
        .filter(|v| value_is_truthy(v))
        .cloned()
        .unwrap_or_else(|| {
            if material_was_omitted {
                Value::from("User omitted material; using mild_steel fallback")
            } else {
                Value::Null
            }
        });
    mat_assump.insert("reason".to_string(), mat_reason);

    let default_tooling = {
        let mut m = JsonMap::new();
        m.insert("installed".to_string(), Value::Array(Vec::new()));
        m.insert("scope".to_string(), Value::from("catalogue_only"));
        m
    };
    let ts_out = match tooling_state.filter(|m| !m.is_empty()) {
        Some(m) => m.clone(),
        None => default_tooling,
    };
    let cat_count = machine
        .get("catalogue_assemblies")
        .filter(|v| value_is_truthy(v))
        .or_else(|| machine.get("assemblies").filter(|v| value_is_truthy(v)))
        .and_then(Value::as_array)
        .map(|a| a.len() as i64)
        .unwrap_or(0);

    let mut out = JsonMap::new();
    out.insert(
        "cutting_replay_contract".to_string(),
        Value::from("stepsorter_g71_axial_v1"),
    );
    out.insert(
        "machine_id".to_string(),
        machine.get("machine_id").cloned().unwrap_or(Value::Null),
    );
    out.insert("machine_slug".to_string(), Value::from(machine_id));
    out.insert("material_type".to_string(), Value::from(material));
    out.insert("material_assumption".to_string(), Value::Object(mat_assump));
    out.insert("family".to_string(), Value::from(family));
    out.insert(
        "setup".to_string(),
        stock
            .get("setup")
            .filter(|v| value_is_truthy(v))
            .cloned()
            .unwrap_or_else(|| Value::Object(setup)),
    );
    // Keep exact key order matching Python dict literal: stock before setup.
    out.shift_remove("setup");
    let setup_val = stock
        .get("setup")
        .filter(|v| value_is_truthy(v))
        .cloned()
        .unwrap_or(Value::Null);
    out.insert("stock".to_string(), Value::Object(stock));
    out.insert("setup".to_string(), setup_val);
    out.insert(
        "operations".to_string(),
        Value::Array(declared_ops.into_iter().map(Value::Object).collect()),
    );
    out.insert("feasibility".to_string(), Value::from(feasibility.as_str()));
    out.insert(
        "issues".to_string(),
        Value::Array(issues.into_iter().map(Value::Object).collect()),
    );
    out.insert("feature_coverage".to_string(), Value::Object(coverage));
    out.insert(
        "coverage_status".to_string(),
        Value::from(profile.coverage_status.as_str()),
    );
    out.insert(
        "controller_confirmed".to_string(),
        Value::Bool(
            machine
                .get("controller_confirmed")
                .is_some_and(value_is_truthy),
        ),
    );
    out.insert(
        "envelope_status".to_string(),
        Value::from(if envelope_verified(&machine) {
            FeasibilityStatus::DOABLE.as_str()
        } else {
            FeasibilityStatus::ENVELOPE_UNVERIFIED.as_str()
        }),
    );
    out.insert(
        "assumptions".to_string(),
        Value::Array(assumptions.into_iter().map(Value::String).collect()),
    );
    out.insert(
        "sequence_template".to_string(),
        Value::Array(vec![
            Value::from("face"),
            Value::from("od"),
            Value::from("id"),
            Value::from("grooves_threads"),
            Value::from("partoff"),
        ]),
    );
    out.insert(
        "input_snapshot".to_string(),
        resolved
            .get("input_snapshot")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert(
        "setup_candidates".to_string(),
        resolved
            .get("setup_candidates")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert(
        "orientation_support".to_string(),
        resolved
            .get("orientation_support")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert("selected_tools".to_string(), Value::Array(selected_tools));
    out.insert("missing_inputs".to_string(), Value::Array(missing_inputs));
    out.insert("tooling_state".to_string(), Value::Object(ts_out));
    out.insert(
        "invoice_inventory".to_string(),
        machine
            .get("invoice_items")
            .filter(|v| value_is_truthy(v))
            .cloned()
            .unwrap_or_else(|| Value::Array(Vec::new())),
    );
    out.insert(
        "catalogue_assembly_count".to_string(),
        Value::from(cat_count),
    );
    Ok(out)
}

// py: lathe_cam/planning.py::_mark_features_planned @ a21c6078de0f
pub fn _mark_features_planned(features: &mut [MachiningFeature], ops: &[PlannedOperation]) {
    let planned_ids: IndexSet<&str> = ops
        .iter()
        .flat_map(|op| op.feature_ids.iter().map(String::as_str))
        .collect();
    for feature in features {
        if feature.status == FeatureLifecycle::UNSUPPORTED.as_str()
            || feature.status == FeatureLifecycle::UNRESOLVED.as_str()
        {
            continue;
        }
        if planned_ids.contains(feature.feature_id.as_str()) {
            feature.status = FeatureLifecycle::PLANNED.as_str().to_string();
        }
    }
}

// py: lathe_cam/planning.py::_normalize_material @ e9db2d895c6e
pub fn _normalize_material(material_type: &str) -> ScResult<String> {
    let info = resolve_material(Some(material_type))?;
    Ok(info
        .get("material_key")
        .and_then(Value::as_str)
        .unwrap_or("mild_steel")
        .to_string())
}

// py: lathe_cam/planning.py::_plan_operations @ 973f80d032d0
#[allow(clippy::too_many_arguments)]
pub fn _plan_operations(
    profile: &TurningProfile,
    features: &[MachiningFeature],
    machine: &JsonMap<String, Value>,
    material: &str,
    family: &str,
    thread_specs: &[JsonMap<String, Value>],
    assume_bar_work: bool,
) -> ScResult<Vec<PlannedOperation>> {
    let assemblies: Vec<JsonMap<String, Value>> = machine
        .get("assemblies")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(Value::as_object).cloned().collect())
        .unwrap_or_default();
    let mut ops: Vec<PlannedOperation> = Vec::new();
    let mut seq: usize = 1;
    let mut last_op_id: Option<String> = None;

    #[allow(clippy::too_many_arguments)]
    let add = |ops: &mut Vec<PlannedOperation>,
               seq: &mut usize,
               last_op_id: &mut Option<String>,
               operation: &str,
               role: &str,
               feature_ids: Vec<String>,
               notes: &str,
               prerequisites: Option<Vec<String>>,
               bore_dia_mm: Option<f64>,
               entry_dia_mm: Option<f64>,
               groove_width_mm: Option<f64>,
               groove_depth_mm: Option<f64>|
     -> ScResult<()> {
        let assembly = _select_assembly(
            &assemblies,
            role,
            material,
            bore_dia_mm,
            entry_dia_mm,
            groove_width_mm,
            groove_depth_mm,
        )?;
        let mut prereq = prerequisites.unwrap_or_default();
        if prereq.is_empty() {
            if let Some(ref prev) = *last_op_id {
                prereq.push(prev.clone());
            }
        }
        let blocked = role == "bore" && entry_dia_mm.is_some() && assembly.is_none();
        let status = _operation_status(assembly.as_ref(), blocked);
        let mut op_notes = notes.to_string();
        if blocked {
            if !op_notes.is_empty() {
                op_notes.push_str("; ");
            }
            op_notes.push_str("No boring bar satisfies entry clearance");
        }
        let op_id = format!("OP{}", *seq);
        let op = PlannedOperation {
            op_id: op_id.clone(),
            operation: operation.to_string(),
            feature_ids,
            assembly,
            notes: op_notes,
            status,
            prerequisites: prereq,
            stock_before_id: None,
            stock_after_id: None,
        };
        ops.push(op);
        *last_op_id = Some(op_id);
        *seq += 1;
        Ok(())
    };

    let face_ids: Vec<String> = features
        .iter()
        .filter(|f| f.kind == "face" && !f.feature_id.starts_with("EXCL"))
        .map(|f| f.feature_id.clone())
        .collect();
    add(
        &mut ops,
        &mut seq,
        &mut last_op_id,
        "Facing",
        "face",
        if face_ids.is_empty() {
            vec!["F0".to_string()]
        } else {
            face_ids
        },
        "",
        Some(Vec::new()),
        None,
        None,
        None,
        None,
    )?;

    let od_ids: Vec<String> = features
        .iter()
        .filter(|f| {
            matches!(
                f.kind.as_str(),
                "od_cylinder" | "cone" | "chamfer" | "fillet"
            ) && f.side == "od"
        })
        .map(|f| f.feature_id.clone())
        .collect();
    let undercuts: Vec<&MachiningFeature> =
        features.iter().filter(|f| f.kind == "undercut").collect();
    let has_undercut =
        !undercuts.is_empty() || profile.quality_flags.iter().any(|q| q == "has_undercut");
    let stepped_od = profile.max_od_mm - profile.min_od_mm > 0.4;
    if !od_ids.is_empty() || (profile.max_od_mm > 0.0 && undercuts.is_empty()) {
        let (rough_notes, finish_notes) = if has_undercut {
            (
                "G71 stock removal on OD envelope; recess floors/walls reserved for blade plunges",
                "OD finish on envelope with lips raised over recesses; engine nose-radius compensation (G40)",
            )
        } else if stepped_od {
            (
                "G71 stock removal along stepped OD profile",
                "G70 finish along same OD profile; engine nose-radius compensation (G40)",
            )
        } else {
            ("", "Engine-owned tool-nose compensation under G40")
        };
        let ids_for_od = if od_ids.is_empty() {
            vec!["FOD".to_string()]
        } else {
            od_ids
        };
        add(
            &mut ops,
            &mut seq,
            &mut last_op_id,
            "OD roughing",
            "od_rough",
            ids_for_od.clone(),
            rough_notes,
            None,
            None,
            None,
            None,
            None,
        )?;
        add(
            &mut ops,
            &mut seq,
            &mut last_op_id,
            "OD profiling / finish",
            "od_profile",
            ids_for_od,
            finish_notes,
            None,
            None,
            None,
            None,
            None,
        )?;
    } else if !undercuts.is_empty() && profile.max_od_mm > 0.0 {
        // Recess-only OD change still needs envelope turning before blade work.
        add(
            &mut ops,
            &mut seq,
            &mut last_op_id,
            "OD roughing",
            "od_rough",
            vec!["FOD".to_string()],
            "G71 stock removal on OD envelope; recess reserved for blade plunges",
            None,
            None,
            None,
            None,
            None,
        )?;
        add(
            &mut ops,
            &mut seq,
            &mut last_op_id,
            "OD profiling / finish",
            "od_profile",
            vec!["FOD".to_string()],
            "OD finish on envelope with lips raised over recesses; engine nose-radius compensation (G40)",
            None,
            None,
            None,
            None,
            None,
        )?;
    }

    if profile.has_bore {
        let bore = features.iter().find(|f| f.kind == "bore");
        let bore_dia = profile.max_id_mm;
        let mut entry_dia = bore_dia;
        if bore_dia >= 20.0 {
            if let Some(drill_asm) =
                _select_assembly(&assemblies, "drill", material, None, None, None, None)?
            {
                if let Some(dd) = drill_asm.drill_dia_mm {
                    entry_dia = dd.min(bore_dia);
                }
                let depth = profile.overall_length_mm;
                let max_depth = drill_asm.max_depth_mm;
                let drill_notes = match max_depth {
                    None => "Drill depth limit is not established".to_string(),
                    Some(md) if depth > md + 0.05 => format!(
                        "Depth {} mm exceeds stated drill rating {} mm",
                        fmt_f1(depth),
                        fmt_f0(md)
                    ),
                    _ => "Solid start / open bore".to_string(),
                };
                let status = _operation_status(Some(&drill_asm), false);
                let op_id = format!("OP{seq}");
                ops.push(PlannedOperation {
                    op_id: op_id.clone(),
                    operation: "Drill (U-drill)".to_string(),
                    feature_ids: vec![bore
                        .map(|b| b.feature_id.clone())
                        .unwrap_or_else(|| "FBORE".to_string())],
                    assembly: Some(drill_asm),
                    notes: drill_notes,
                    status,
                    prerequisites: last_op_id.iter().cloned().collect(),
                    stock_before_id: None,
                    stock_after_id: None,
                });
                last_op_id = Some(op_id);
                seq += 1;
            }
        }
        let stock_on_id = (bore_dia - entry_dia).max(0.0);
        let bore_notes = if stock_on_id < 0.25 {
            "Cleanup / spring pass after sized drill".to_string()
        } else {
            format!(
                "Open from \u{00d8}{} drill to \u{00d8}{}",
                fmt_f1(entry_dia),
                fmt_f1(bore_dia)
            )
        };
        add(
            &mut ops,
            &mut seq,
            &mut last_op_id,
            "Boring",
            "bore",
            vec![bore
                .map(|b| b.feature_id.clone())
                .unwrap_or_else(|| "FBORE".to_string())],
            &bore_notes,
            None,
            Some(bore_dia),
            Some(entry_dia),
            None,
            None,
        )?;
    }

    for groove in features.iter().filter(|f| f.kind == "groove") {
        let depth = if let Some(d) = groove.diameter_mm {
            if profile.max_od_mm > 0.0 {
                Some(((profile.max_od_mm - d) / 2.0).max(0.0))
            } else {
                None
            }
        } else {
            None
        };
        add(
            &mut ops,
            &mut seq,
            &mut last_op_id,
            "External grooving",
            "groove_external",
            vec![groove.feature_id.clone()],
            "",
            None,
            None,
            None,
            groove.width_mm,
            depth,
        )?;
    }

    for recess in &undercuts {
        let depth = if let Some(d) = recess.depth_mm {
            Some(d)
        } else if let Some(dia) = recess.diameter_mm {
            if profile.max_od_mm > 0.0 {
                Some(((profile.max_od_mm - dia) / 2.0).max(0.0))
            } else {
                None
            }
        } else {
            None
        };
        let width = recess.width_mm.unwrap_or(0.0);
        let notes = format!(
            "Wide recess {} mm: repeated radial plunges with axial repositioning (bulk removal, then floor/walls); lateral blade cutting only if insert specs allow",
            fmt_g(width)
        );
        add(
            &mut ops,
            &mut seq,
            &mut last_op_id,
            "External recess grooving",
            "groove_external",
            vec![recess.feature_id.clone()],
            &notes,
            None,
            None,
            None,
            if width > 0.0 { Some(width) } else { None },
            depth,
        )?;
    }

    for (idx, thread) in thread_specs.iter().enumerate() {
        let index = idx + 1;
        let role = if thread.get("side").and_then(Value::as_str) == Some("id") {
            "thread_internal"
        } else {
            "thread_external"
        };
        let std_label = match thread.get("standard") {
            Some(v) => py_val_str(Some(v)),
            None => index.to_string(),
        };
        let thread_notes = py_val_str(Some(&Value::Object(thread.clone())));
        add(
            &mut ops,
            &mut seq,
            &mut last_op_id,
            &format!("Threading {std_label}"),
            role,
            vec![format!("THREAD-{index}")],
            &thread_notes,
            None,
            None,
            None,
            None,
            None,
        )?;
    }

    if assume_bar_work {
        add(
            &mut ops,
            &mut seq,
            &mut last_op_id,
            "Part-off",
            "partoff",
            Vec::new(),
            "MGMN blade system only \u{2014} TDC/TTER is not rated for bar separation",
            None,
            None,
            None,
            None,
            None,
        )?;
    }

    if family == "turn_mill" {
        ops.push(PlannedOperation {
            op_id: format!("OP{seq}"),
            operation: "Secondary milling / live tooling (flag only)".to_string(),
            feature_ids: features
                .iter()
                .filter(|f| f.kind == "excluded_geometry")
                .map(|f| f.feature_id.clone())
                .collect(),
            assembly: None,
            notes: "Non-axisymmetric features require turn-mill or secondary mill \u{2014} not expanded in early CAM"
                .to_string(),
            status: "conditional".to_string(),
            prerequisites: last_op_id.into_iter().collect(),
            stock_before_id: None,
            stock_after_id: None,
        });
    }
    Ok(ops)
}

// py: lathe_cam/planning.py::_assembly_suitability @ 3dce3682cc50
pub fn _assembly_suitability(
    row: &JsonMap<String, Value>,
    role: &str,
    material: &str,
    entry_dia_mm: Option<f64>,
    groove_width_mm: Option<f64>,
    groove_depth_mm: Option<f64>,
) -> JsonMap<String, Value> {
    let mut operation = JsonMap::new();
    operation.insert("role".to_string(), Value::from(role));
    operation.insert("material".to_string(), Value::from(material));
    operation.insert(
        "groove_width_mm".to_string(),
        groove_width_mm.map(Value::from).unwrap_or(Value::Null),
    );
    operation.insert(
        "depth_mm".to_string(),
        groove_depth_mm.map(Value::from).unwrap_or(Value::Null),
    );
    if let Some(ed) = entry_dia_mm {
        operation.insert("entry_diameter_mm".to_string(), Value::from(ed));
    }
    assess_tool_suitability(&operation, Some(row), None, None, "cam", None)
}

// py: lathe_cam/planning.py::_select_assembly @ f95aed8799ca
pub fn _select_assembly(
    assemblies: &[JsonMap<String, Value>],
    role: &str,
    material: &str,
    bore_dia_mm: Option<f64>,
    entry_dia_mm: Option<f64>,
    groove_width_mm: Option<f64>,
    groove_depth_mm: Option<f64>,
) -> ScResult<Option<ToolAssembly>> {
    let candidates: Vec<&JsonMap<String, Value>> = assemblies
        .iter()
        .filter(|row| row.get("role").and_then(Value::as_str) == Some(role))
        .collect();
    if candidates.is_empty() {
        return Ok(None);
    }
    let mut rejected: Vec<JsonMap<String, Value>> = Vec::new();
    let mut matches: Vec<&JsonMap<String, Value>> = Vec::new();
    let mut material_incomplete: Vec<&JsonMap<String, Value>> = Vec::new();
    for &row in &candidates {
        let materials_arr: Vec<Value> = row
            .get("materials")
            .and_then(Value::as_array)
            .cloned()
            .unwrap_or_default();
        if materials_arr.is_empty() {
            material_incomplete.push(row);
            let mut r = JsonMap::new();
            r.insert(
                "assembly_id".to_string(),
                row.get("assembly_id").cloned().unwrap_or(Value::Null),
            );
            r.insert(
                "reason".to_string(),
                Value::from("material suitability data incomplete"),
            );
            r.insert("disposition".to_string(), Value::from("data_incomplete"));
            rejected.push(r);
        } else if materials_arr.iter().any(|m| m.as_str() == Some(material)) {
            matches.push(row);
        } else {
            let mut r = JsonMap::new();
            r.insert(
                "assembly_id".to_string(),
                row.get("assembly_id").cloned().unwrap_or(Value::Null),
            );
            r.insert(
                "reason".to_string(),
                Value::from(format!(
                    "material {material} not in {}",
                    py_val_str(Some(&Value::Array(materials_arr)))
                )),
            );
            r.insert("disposition".to_string(), Value::from("incompatible"));
            rejected.push(r);
        }
    }
    let mut pool = if !matches.is_empty() {
        matches
    } else {
        material_incomplete
    };
    if pool.is_empty() {
        return Ok(None);
    }

    if role == "bore" && (entry_dia_mm.is_some() || bore_dia_mm.is_some()) {
        let gate_dia = entry_dia_mm.or(bore_dia_mm).unwrap_or(0.0);
        let mut fit: Vec<&JsonMap<String, Value>> = Vec::new();
        for &row in &pool {
            let bar_od = row
                .get("bar_od_mm")
                .filter(|v| value_is_truthy(v))
                .map(to_f64)
                .transpose()?
                .unwrap_or(0.0);
            if bar_od > 0.0 && bar_od <= gate_dia - BORE_BAR_ENTRY_CLEARANCE_MM {
                fit.push(row);
            }
        }
        for &row in &pool {
            if !fit.iter().any(|&f| std::ptr::eq(f, row)) {
                let mut r = JsonMap::new();
                r.insert(
                    "assembly_id".to_string(),
                    row.get("assembly_id").cloned().unwrap_or(Value::Null),
                );
                r.insert(
                    "reason".to_string(),
                    Value::from(format!(
                        "bar OD {} mm cannot enter \u{00d8}{} with {} mm clearance",
                        py_val_str(row.get("bar_od_mm")),
                        fmt_f3(gate_dia),
                        py_float_repr(BORE_BAR_ENTRY_CLEARANCE_MM)
                    )),
                );
                rejected.push(r);
            }
        }
        if !fit.is_empty() {
            fit.sort_by(|a, b| {
                let va = a.get("bar_od_mm").and_then(Value::as_f64).unwrap_or(0.0);
                let vb = b.get("bar_od_mm").and_then(Value::as_f64).unwrap_or(0.0);
                vb.total_cmp(&va)
            });
            pool = fit;
        } else {
            return Ok(None);
        }
    }

    if role == "groove_external" {
        if let Some(feature_w) = groove_width_mm {
            let known_width: Vec<&JsonMap<String, Value>> = pool
                .iter()
                .copied()
                .filter(|row| row.get("groove_width_mm").is_some_and(|v| !v.is_null()))
                .collect();
            let unknown_width: Vec<&JsonMap<String, Value>> = pool
                .iter()
                .copied()
                .filter(|row| row.get("groove_width_mm").is_none_or(Value::is_null))
                .collect();
            for &row in &unknown_width {
                let mut r = JsonMap::new();
                r.insert(
                    "assembly_id".to_string(),
                    row.get("assembly_id").cloned().unwrap_or(Value::Null),
                );
                r.insert(
                    "reason".to_string(),
                    Value::from("groove width data incomplete"),
                );
                r.insert("disposition".to_string(), Value::from("data_incomplete"));
                rejected.push(r);
            }
            let mut tip_fits: Vec<&JsonMap<String, Value>> = Vec::new();
            for &row in &known_width {
                let tip_w = to_f64(&row["groove_width_mm"])?;
                if tip_w <= feature_w + 1.5 {
                    tip_fits.push(row);
                }
            }
            let mut close: Vec<&JsonMap<String, Value>> = Vec::new();
            for &row in &tip_fits {
                let tip_w = to_f64(&row["groove_width_mm"])?;
                if (tip_w - feature_w).abs() <= 1.5 {
                    close.push(row);
                }
            }
            for &row in &known_width {
                let tip_w = to_f64(&row["groove_width_mm"])?;
                if tip_w > feature_w + 1.5 {
                    let mut r = JsonMap::new();
                    r.insert(
                        "assembly_id".to_string(),
                        row.get("assembly_id").cloned().unwrap_or(Value::Null),
                    );
                    r.insert(
                        "reason".to_string(),
                        Value::from(format!(
                            "groove tip {} mm wider than feature {} mm",
                            py_float_repr(tip_w),
                            py_float_repr(feature_w)
                        )),
                    );
                    r.insert("disposition".to_string(), Value::from("incompatible"));
                    rejected.push(r);
                } else if !close.iter().any(|&c| std::ptr::eq(c, row)) {
                    let mut r = JsonMap::new();
                    r.insert(
                        "assembly_id".to_string(),
                        row.get("assembly_id").cloned().unwrap_or(Value::Null),
                    );
                    r.insert(
                        "reason".to_string(),
                        Value::from(format!(
                            "tip {} mm narrower than feature {} mm \u{2014} eligible only via repeated axial stations",
                            py_float_repr(tip_w),
                            py_float_repr(feature_w)
                        )),
                    );
                    r.insert("disposition".to_string(), Value::from("incompatible"));
                    rejected.push(r);
                }
            }
            if !close.is_empty() {
                pool = close;
            } else if !tip_fits.is_empty() {
                pool = tip_fits;
            } else if !unknown_width.is_empty() {
                pool = unknown_width;
            } else {
                return Ok(None);
            }
        }
        if !pool.is_empty() {
            if let Some(depth) = groove_depth_mm.filter(|&d| d > 0.0) {
                let known_depth: Vec<&JsonMap<String, Value>> = pool
                    .iter()
                    .copied()
                    .filter(|row| row.get("max_groove_depth_mm").is_some_and(|v| !v.is_null()))
                    .collect();
                let unknown_depth: Vec<&JsonMap<String, Value>> = pool
                    .iter()
                    .copied()
                    .filter(|row| row.get("max_groove_depth_mm").is_none_or(Value::is_null))
                    .collect();
                let mut reaches: Vec<&JsonMap<String, Value>> = Vec::new();
                for &row in &known_depth {
                    let md = to_f64(&row["max_groove_depth_mm"])?;
                    if depth <= md + 1e-6 {
                        reaches.push(row);
                    }
                }
                for &row in &known_depth {
                    if !reaches.iter().any(|&r| std::ptr::eq(r, row)) {
                        let mut r = JsonMap::new();
                        r.insert(
                            "assembly_id".to_string(),
                            row.get("assembly_id").cloned().unwrap_or(Value::Null),
                        );
                        r.insert(
                            "reason".to_string(),
                            Value::from(format!(
                                "max depth {} mm cannot reach recess depth {} mm",
                                py_val_str(row.get("max_groove_depth_mm")),
                                fmt_g(depth)
                            )),
                        );
                        r.insert("disposition".to_string(), Value::from("incompatible"));
                        rejected.push(r);
                    }
                }
                for &row in &unknown_depth {
                    let mut r = JsonMap::new();
                    r.insert(
                        "assembly_id".to_string(),
                        row.get("assembly_id").cloned().unwrap_or(Value::Null),
                    );
                    r.insert(
                        "reason".to_string(),
                        Value::from("groove depth data incomplete"),
                    );
                    r.insert("disposition".to_string(), Value::from("data_incomplete"));
                    rejected.push(r);
                }
                if !reaches.is_empty() {
                    pool = reaches;
                } else if !unknown_depth.is_empty() {
                    pool = unknown_depth;
                } else {
                    return Ok(None);
                }
            }
        }
        if pool.is_empty() {
            return Ok(None);
        }
    }

    if role == "partoff" {
        let blade: Vec<&JsonMap<String, Value>> = pool
            .iter()
            .copied()
            .filter(|row| {
                let code_up = row
                    .get("insert_code")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_uppercase();
                code_up.contains("MGMN")
                    || matches!(
                        row.get("capability").and_then(Value::as_str),
                        Some("partoff" | "deep")
                    )
            })
            .collect();
        if !blade.is_empty() {
            pool = blade;
        }
    }

    pool.sort_by(|a, b| {
        let pa = a.get("priority").and_then(Value::as_f64).unwrap_or(0.0);
        let pb = b.get("priority").and_then(Value::as_f64).unwrap_or(0.0);
        pb.total_cmp(&pa)
    });
    let row = pool[0];
    let assembly_id = row
        .get("assembly_id")
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("assembly_id".to_string()))?
        .to_string();
    let row_role = row
        .get("role")
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("role".to_string()))?
        .to_string();
    let holder_id = py_val_str(Some(
        row.get("holder_id")
            .ok_or_else(|| ScError::KeyError("holder_id".to_string()))?,
    ));
    let holder_sku = row
        .get("holder_sku")
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("holder_sku".to_string()))?
        .to_string();
    let insert_id = py_val_str(Some(
        row.get("insert_id")
            .ok_or_else(|| ScError::KeyError("insert_id".to_string()))?,
    ));
    let insert_code = row
        .get("insert_code")
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("insert_code".to_string()))?
        .to_string();
    let mounting = row
        .get("station_hint")
        .filter(|v| value_is_truthy(v))
        .and_then(Value::as_str)
        .unwrap_or("external_25x25")
        .to_string();
    let missing = _missing_specifications(row, role);
    let mut limitations: Vec<String> = row
        .get("limitations")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().map(|v| py_val_str(Some(v))).collect())
        .unwrap_or_default();
    if let Some(gn) = row.get("guide_note").filter(|v| value_is_truthy(v)) {
        limitations.push(py_val_str(Some(gn)));
    }
    for item in &missing {
        limitations.push(format!("missing_specification:{item}"));
    }
    let mut selection_reason = format!(
        "Selected {assembly_id} for role={role}, material={material} by priority={}; catalogue teaching proposal (not installed turret tooling).",
        py_val_str(row.get("priority"))
    );
    if role == "groove_external" {
        if let (Some(gw), Some(rw)) = (
            groove_width_mm,
            row.get("groove_width_mm").filter(|v| !v.is_null()),
        ) {
            let tip_w = to_f64(rw)?;
            if tip_w + 1.5 < gw {
                selection_reason.push_str(&format!(
                    " Tip {} mm fits inside recess {} mm via repeated radial plunges with axial repositioning (not single-width match).",
                    fmt_g(tip_w),
                    fmt_g(gw)
                ));
            }
        }
    }
    let source_pages: Vec<i64> = row
        .get("source_pages")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().map(to_i64).collect::<ScResult<Vec<i64>>>())
        .transpose()?
        .unwrap_or_default();
    let materials: Vec<String> = row
        .get("materials")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().map(|v| py_val_str(Some(v))).collect())
        .unwrap_or_default();

    Ok(Some(ToolAssembly {
        assembly_id,
        role: row_role,
        holder_id,
        holder_sku,
        insert_id,
        insert_code,
        station_hint: mounting.clone(),
        mounting: Some(mounting),
        turret_station: _opt_int(row.get("turret_station"))?,
        socket: row
            .get("socket")
            .and_then(Value::as_str)
            .map(ToString::to_string),
        orientation: row
            .get("orientation")
            .filter(|v| value_is_truthy(v))
            .and_then(Value::as_str)
            .unwrap_or("right_hand")
            .to_string(),
        materials,
        bar_od_mm: _opt_float(row.get("bar_od_mm"))?,
        drill_dia_mm: _opt_float(row.get("drill_dia_mm"))?,
        max_depth_mm: _opt_float(row.get("max_depth_mm"))?,
        min_bore_mm: _opt_float(row.get("min_bore_mm"))?,
        nose_radius_mm: _opt_float(row.get("nose_radius_mm"))?,
        groove_width_mm: _opt_float(row.get("groove_width_mm"))?,
        cutting_width_source: row
            .get("cutting_width_source")
            .and_then(Value::as_object)
            .cloned()
            .unwrap_or_default(),
        z_program_reference: row
            .get("z_program_reference")
            .and_then(Value::as_str)
            .map(ToString::to_string),
        crosses_centerline: row.get("crosses_centerline").and_then(Value::as_bool),
        past_center_x_mm: _opt_float(row.get("past_center_x_mm"))?,
        tip_radius_mm: _opt_float(row.get("tip_radius_mm"))?,
        kerf_free_edge_at_finished_face: row
            .get("kerf_free_edge_at_finished_face")
            .and_then(Value::as_bool),
        ir_reference: row
            .get("ir_reference")
            .and_then(Value::as_str)
            .map(ToString::to_string),
        cutting_boundary_reference: row
            .get("cutting_boundary_reference")
            .and_then(Value::as_str)
            .map(ToString::to_string),
        posted_offset_reference: row
            .get("posted_offset_reference")
            .and_then(Value::as_str)
            .map(ToString::to_string),
        source_pages,
        guide_note: row
            .get("guide_note")
            .and_then(Value::as_str)
            .map(ToString::to_string),
        selection_reason: Some(selection_reason),
        limitations,
        missing_specifications: missing,
        rejected_candidates: rejected.into_iter().take(12).collect(),
        inventory_scope: "catalogue_teaching_proposal".to_string(),
        suitability: Some(_assembly_suitability(
            row,
            role,
            material,
            entry_dia_mm,
            groove_width_mm,
            groove_depth_mm,
        )),
    }))
}

fn is_empty_spec(val: Option<&Value>) -> bool {
    match val {
        None | Some(Value::Null) => true,
        Some(Value::String(s)) => s.is_empty(),
        Some(Value::Array(a)) => a.is_empty(),
        Some(Value::Object(m)) => m.is_empty(),
        _ => false,
    }
}

// py: lathe_cam/planning.py::_missing_specifications @ e291fca50258
pub fn _missing_specifications(row: &JsonMap<String, Value>, role: &str) -> Vec<String> {
    let mut missing: Vec<String> = Vec::new();
    for (key, label) in [
        ("max_doc_mm", "maximum_doc"),
        ("max_feed_mm_rev", "maximum_feed"),
        ("projection_mm", "projection"),
        ("turret_station", "station"),
        ("holder_envelope", "holder_envelope"),
        ("coolant_requirement", "coolant_requirements"),
        ("grade_suitability_confirmed", "exact_grade_suitability"),
        ("manufacturer_cutting_range", "manufacturer_cutting_ranges"),
    ] {
        if is_empty_spec(row.get(key)) {
            missing.push(label.to_string());
        }
    }
    if row.get("centre_height_mm").is_none_or(Value::is_null) {
        missing.push("centre_height".to_string());
    }
    let ir_empty = matches!(row.get("ir_reference"), None | Some(Value::Null))
        || row.get("ir_reference").and_then(Value::as_str) == Some("");
    let ref_empty = matches!(row.get("reference_point"), None | Some(Value::Null))
        || row.get("reference_point").and_then(Value::as_str) == Some("");
    if ir_empty && ref_empty {
        missing.push("reference_point".to_string());
    }
    if !matches!(
        row.get("measurement_status").and_then(Value::as_str),
        Some("measured" | "confirmed")
    ) {
        missing.push("measured_evidence".to_string());
    }
    if !row.get("profile_zr_mm").is_some_and(value_is_truthy)
        && !row.get("cutting_polygon").is_some_and(value_is_truthy)
    {
        missing.push("cutting_polygon".to_string());
    }
    if !row.get("holder_zr_mm").is_some_and(value_is_truthy)
        && !row.get("holder_polygon").is_some_and(value_is_truthy)
    {
        missing.push("holder_polygon".to_string());
    }
    if !row.get("materials").is_some_and(value_is_truthy) {
        missing.push("material_suitability".to_string());
    }
    if matches!(role, "thread_external" | "thread_internal") {
        if !row.get("pitch_range_mm").is_some_and(value_is_truthy) {
            missing.push("threading_pitch_range".to_string());
        }
        if row.get("tip_flat_mm").is_none_or(Value::is_null)
            && row.get("tip_radius_mm").is_none_or(Value::is_null)
        {
            missing.push("threading_tip_geometry".to_string());
        }
    }
    if role == "drill" {
        if row.get("point_angle_deg").is_none_or(Value::is_null)
            && !row.get("flat_tip").is_some_and(value_is_truthy)
        {
            missing.push("drill_point_angle".to_string());
        }
        if row.get("max_depth_mm").is_none_or(Value::is_null) {
            missing.push("drill_depth_limit".to_string());
        }
    }
    if matches!(role, "centre_drill" | "center_drill") {
        if row.get("drill_dia_mm").is_none_or(Value::is_null) {
            missing.push("centre_drill_diameter".to_string());
        }
        if row.get("point_angle_deg").is_none_or(Value::is_null) {
            missing.push("drill_point_angle".to_string());
        }
    }
    if role == "partoff" {
        if row.get("tip_radius_mm").is_none_or(Value::is_null) {
            missing.push("parting_tip_radius".to_string());
        }
        if row.get("past_center_x_mm").is_none_or(Value::is_null) {
            missing.push("centre_crossing_allowance".to_string());
        }
    }
    if matches!(role, "groove_external" | "groove_internal" | "partoff")
        && row.get("tip_geometry_measured") != Some(&Value::Bool(true))
    {
        missing.push("parting_tip_geometry".to_string());
    }
    if matches!(role, "groove_external" | "groove_internal") {
        if row.get("groove_width_mm").is_none_or(Value::is_null) {
            missing.push("groove_width".to_string());
        }
        if row.get("max_groove_depth_mm").is_none_or(Value::is_null) {
            missing.push("groove_depth".to_string());
        }
    }
    if role == "bore" && row.get("min_bore_mm").is_none_or(Value::is_null) {
        missing.push("boring_minimum_entry".to_string());
    }
    missing
}

// py: lathe_cam/planning.py::_operation_status @ 87abc8a5a1e0
pub fn _operation_status(assembly: Option<&ToolAssembly>, blocked: bool) -> String {
    let Some(asm) = assembly else {
        return if blocked {
            "blocked_precondition".to_string()
        } else {
            "no_compatible_tool".to_string()
        };
    };
    if asm
        .missing_specifications
        .iter()
        .any(|g| _GEOMETRY_BLOCKERS.contains(&g.as_str()))
    {
        return "data_incomplete".to_string();
    }
    "planned".to_string()
}

// py: lathe_cam/planning.py::_opt_float @ c20a70d20716
pub fn _opt_float(value: Option<&Value>) -> ScResult<Option<f64>> {
    let Some(val) = value else {
        return Ok(None);
    };
    match val {
        Value::Null => Ok(None),
        Value::String(s) if s.is_empty() => Ok(None),
        other => Ok(Some(to_f64(other)?)),
    }
}

// py: lathe_cam/planning.py::_opt_int @ 286609f2d62e
pub fn _opt_int(value: Option<&Value>) -> ScResult<Option<i64>> {
    let Some(val) = value else {
        return Ok(None);
    };
    match val {
        Value::Null => Ok(None),
        Value::String(s) if s.is_empty() => Ok(None),
        other => Ok(Some(to_i64(other)?)),
    }
}

// py: lathe_cam/planning.py::_feasibility @ 20cd426f25e5
#[allow(clippy::too_many_arguments)]
pub fn _feasibility(
    profile: &TurningProfile,
    features: &[MachiningFeature],
    ops: &[PlannedOperation],
    machine: &JsonMap<String, Value>,
    material: &str,
    family: &str,
    _thread_specs: &[JsonMap<String, Value>],
    assume_bar_work: bool,
    stock: Option<&JsonMap<String, Value>>,
) -> ScResult<(FeasibilityStatus, Vec<JsonMap<String, Value>>)> {
    let mut issues: Vec<JsonMap<String, Value>> = profile.issues.clone();

    // A finite-radius OD insert cannot reproduce a zero-radius concave shoulder.
    // Dedicated groove / multi-plunge recess regions are assessed via their blade sweep.
    let finish = ops.iter().find_map(|op| {
        op.assembly
            .as_ref()
            .filter(|a| matches!(a.role.as_str(), "od_finish" | "od_profile"))
    });
    let groove_feature_ids: IndexSet<&str> = ops
        .iter()
        .filter(|op| {
            op.assembly
                .as_ref()
                .is_some_and(|a| a.role == "groove_external")
                && op.status == "planned"
        })
        .flat_map(|op| op.feature_ids.iter().map(String::as_str))
        .collect();
    if let Some(fin) = finish {
        let nr = fin.nose_radius_mm.unwrap_or(0.0);
        if nr > 0.0 && profile.od_polyline.len() >= 3 {
            for win in profile.od_polyline.windows(3) {
                let (a, b, c) = (&win[0], &win[1], &win[2]);
                let cross = (b.z_mm - a.z_mm) * (c.radius_mm - b.radius_mm)
                    - (b.radius_mm - a.radius_mm) * (c.z_mm - b.z_mm);
                let shoulder = (a.z_mm - b.z_mm).abs() < 1e-7 || (b.z_mm - c.z_mm).abs() < 1e-7;
                let in_blade_feature = features.iter().any(|f| {
                    matches!(f.kind.as_str(), "groove" | "undercut")
                        && (f.kind == "groove"
                            || groove_feature_ids.contains(f.feature_id.as_str()))
                        && f.z0_mm.min(f.z1_mm) - 1e-7 <= b.z_mm
                        && b.z_mm <= f.z0_mm.max(f.z1_mm) + 1e-7
                });
                if shoulder && cross > 1e-7 && !in_blade_feature {
                    let mut iss = JsonMap::new();
                    iss.insert(
                        "code".to_string(),
                        Value::from("sharp_internal_shoulder_unreachable"),
                    );
                    iss.insert("severity".to_string(), Value::from("error"));
                    iss.insert(
                        "message".to_string(),
                        Value::from(format!(
                            "Zero-radius concave OD shoulder at Z={} mm cannot be formed by selected {} nose radius {} mm. No verified sharp-corner strategy is available; residual material blocks NC.",
                            fmt_g(b.z_mm),
                            fin.insert_code,
                            fmt_g(nr)
                        )),
                    );
                    issues.push(iss);
                }
            }
        }
    }

    if profile.coverage_status == "unresolved" {
        let mut iss = JsonMap::new();
        iss.insert("code".to_string(), Value::from("coverage_unresolved"));
        iss.insert("severity".to_string(), Value::from("error"));
        iss.insert(
            "message".to_string(),
            Value::from("Whole-solid coverage is unresolved; complete-part validation blocked."),
        );
        issues.push(iss);
    } else if profile.coverage_status == "incomplete" {
        let mut iss = JsonMap::new();
        iss.insert("code".to_string(), Value::from("coverage_incomplete"));
        iss.insert("severity".to_string(), Value::from("error"));
        iss.insert(
            "message".to_string(),
            Value::from(
                "Unsupported or off-axis manufacturing geometry remains; complete-part success blocked.",
            ),
        );
        issues.push(iss);
    }

    let unsupported: Vec<&MachiningFeature> = features
        .iter()
        .filter(|f| f.status == FeatureLifecycle::UNSUPPORTED.as_str())
        .collect();
    if !unsupported.is_empty() {
        let mut iss = JsonMap::new();
        iss.insert(
            "code".to_string(),
            Value::from("unsupported_features_present"),
        );
        iss.insert("severity".to_string(), Value::from("error"));
        iss.insert(
            "message".to_string(),
            Value::from(format!(
                "{} unsupported feature(s) remain unmanufactured.",
                unsupported.len()
            )),
        );
        iss.insert(
            "feature_ids".to_string(),
            Value::Array(
                unsupported
                    .iter()
                    .take(20)
                    .map(|f| Value::from(f.feature_id.as_str()))
                    .collect(),
            ),
        );
        issues.push(iss);
    }

    let unresolved: Vec<&MachiningFeature> = features
        .iter()
        .filter(|f| f.status == FeatureLifecycle::UNRESOLVED.as_str())
        .collect();
    if !unresolved.is_empty() {
        let mut iss = JsonMap::new();
        iss.insert(
            "code".to_string(),
            Value::from("unresolved_features_present"),
        );
        iss.insert("severity".to_string(), Value::from("error"));
        iss.insert(
            "message".to_string(),
            Value::from(format!(
                "{} unresolved feature(s); cannot certify complete-part.",
                unresolved.len()
            )),
        );
        iss.insert(
            "feature_ids".to_string(),
            Value::Array(
                unresolved
                    .iter()
                    .take(20)
                    .map(|f| Value::from(f.feature_id.as_str()))
                    .collect(),
            ),
        );
        issues.push(iss);
    }

    if profile.confidence < 0.55
        || profile
            .quality_flags
            .iter()
            .any(|q| q == "unknown_segments")
    {
        let mut iss = JsonMap::new();
        iss.insert("code".to_string(), Value::from("profile_low_confidence"));
        iss.insert("severity".to_string(), Value::from("warning"));
        iss.insert(
            "message".to_string(),
            Value::from("Profile extractor confidence is low; treat as conditional."),
        );
        issues.push(iss);
    }

    let empty = JsonMap::new();
    let envelope = machine
        .get("envelope")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    if !envelope_verified(machine) {
        let mut iss = JsonMap::new();
        iss.insert("code".to_string(), Value::from("envelope_unverified"));
        iss.insert("severity".to_string(), Value::from("info"));
        iss.insert(
            "message".to_string(),
            Value::from(
                "Machine envelope numbers are not verified; OD/length checks not authoritative.",
            ),
        );
        iss.insert(
            "feasibility".to_string(),
            Value::from(FeasibilityStatus::ENVELOPE_UNVERIFIED.as_str()),
        );
        issues.push(iss);
    } else {
        let max_dia = envelope
            .get("max_turning_dia_mm")
            .filter(|v| value_is_truthy(v))
            .map(to_f64)
            .transpose()?
            .unwrap_or(0.0);
        let max_len = envelope
            .get("max_turning_length_mm")
            .filter(|v| value_is_truthy(v))
            .map(to_f64)
            .transpose()?
            .unwrap_or(0.0);
        if max_dia != 0.0 && profile.max_od_mm > max_dia {
            let mut iss = JsonMap::new();
            iss.insert("code".to_string(), Value::from("exceeds_max_turning_dia"));
            iss.insert("severity".to_string(), Value::from("error"));
            iss.insert(
                "message".to_string(),
                Value::from(format!(
                    "Part OD {} mm exceeds machine max {} mm.",
                    fmt_f1(profile.max_od_mm),
                    fmt_f1(max_dia)
                )),
            );
            issues.push(iss);
        }
        if max_len != 0.0 && profile.overall_length_mm > max_len {
            let mut iss = JsonMap::new();
            iss.insert(
                "code".to_string(),
                Value::from("exceeds_max_turning_length"),
            );
            iss.insert("severity".to_string(), Value::from("error"));
            iss.insert(
                "message".to_string(),
                Value::from(format!(
                    "Part length {} mm exceeds machine max {} mm.",
                    fmt_f1(profile.overall_length_mm),
                    fmt_f1(max_len)
                )),
            );
            issues.push(iss);
        }
    }

    if !machine
        .get("controller_confirmed")
        .is_some_and(value_is_truthy)
    {
        let mut iss = JsonMap::new();
        iss.insert("code".to_string(), Value::from("controller_unconfirmed"));
        iss.insert("severity".to_string(), Value::from("info"));
        iss.insert(
            "operation".to_string(),
            Value::from("machine_configuration"),
        );
        iss.insert(
            "message".to_string(),
            Value::from(
                "Controller identity unconfirmed; only teaching NC preview is allowed (not machine-ready).",
            ),
        );
        iss.insert(
            "explanation".to_string(),
            Value::from(
                "Controller identity unconfirmed; only teaching NC preview is allowed (not machine-ready).",
            ),
        );
        iss.insert(
            "required_correction".to_string(),
            Value::from("Confirm shop controller family/dialect before validated export."),
        );
        issues.push(iss);
    }

    if envelope
        .get("fixture_collision_scope")
        .and_then(Value::as_str)
        == Some("out_of_verified_scope")
        || envelope
            .get("field_verification")
            .and_then(Value::as_object)
            .and_then(|fv| fv.get("chuck_size_mm"))
            .and_then(Value::as_str)
            == Some("unverified")
    {
        let mut iss = JsonMap::new();
        iss.insert("code".to_string(), Value::from("chuck_fixture_unverified"));
        iss.insert("severity".to_string(), Value::from("info"));
        iss.insert(
            "operation".to_string(),
            Value::from("machine_configuration"),
        );
        iss.insert(
            "message".to_string(),
            Value::from("Chuck/fixture solid collision is out of verified scope."),
        );
        iss.insert(
            "explanation".to_string(),
            Value::from("Chuck/fixture solid collision is out of verified scope."),
        );
        iss.insert(
            "required_correction".to_string(),
            Value::from("Confirm chuck size, grip, and jaw clearance on the machine."),
        );
        issues.push(iss);
    }

    if assume_bar_work
        && ops
            .iter()
            .any(|op| op.assembly.as_ref().is_some_and(|a| a.role == "partoff"))
    {
        let stock_map = stock.unwrap_or(&empty);
        let setup = stock_map
            .get("setup")
            .and_then(Value::as_object)
            .unwrap_or(&empty);
        let grip = setup
            .get("engaged_grip_mm")
            .filter(|v| value_is_truthy(v))
            .or_else(|| {
                stock_map
                    .get("chuck_grip_mm")
                    .filter(|v| value_is_truthy(v))
            })
            .map(to_f64)
            .transpose()?
            .unwrap_or(DEFAULT_CHUCK_GRIP_MM);
        let blank = stock_map
            .get("length_mm")
            .filter(|v| value_is_truthy(v))
            .map(to_f64)
            .transpose()?
            .unwrap_or(profile.overall_length_mm + grip);
        let jaw_z = py_val_str(setup.get("jaw_face_z_mm"));
        let parting_chuck_z = py_val_str(setup.get("parting_chuck_edge_z_mm"));
        let clearance = setup
            .get("blade_to_jaw_clearance_mm")
            .filter(|v| value_is_truthy(v))
            .map(to_f64)
            .transpose()?
            .unwrap_or(PARTOFF_JAW_CLEARANCE_MM);

        let mut iss1 = JsonMap::new();
        iss1.insert("code".to_string(), Value::from("verify_stickout_grip"));
        iss1.insert("severity".to_string(), Value::from("warning"));
        iss1.insert(
            "message".to_string(),
            Value::from(format!(
                "Finished length {} mm; blank from setup {} mm with engaged grip {} mm (raw Z {} \u{2192} {}).",
                fmt_f1(profile.overall_length_mm),
                fmt_f1(blank),
                fmt_f1(grip),
                py_val_str(setup.get("raw_rear_z_mm")),
                py_val_str(setup.get("raw_front_z_mm"))
            )),
        );
        issues.push(iss1);

        let clearance_met = setup
            .get("clearance_requirement_met")
            .map(value_is_truthy)
            .unwrap_or(true);
        let mut iss2 = JsonMap::new();
        iss2.insert(
            "code".to_string(),
            Value::from("verify_partoff_jaw_clearance"),
        );
        iss2.insert(
            "severity".to_string(),
            Value::from(if clearance_met { "warning" } else { "error" }),
        );
        iss2.insert(
            "message".to_string(),
            Value::from(format!(
                "Parting chuck-side edge at Z={parting_chuck_z}; jaw face at Z={jaw_z}; blade-to-jaw clearance {} mm (required \u{2265}{} mm). Finished rear face at Z={} (spindle frame \u{2014} not assumed to be the CAD origin).",
                fmt_f1(clearance),
                fmt_f0(PARTOFF_JAW_CLEARANCE_MM),
                py_val_str(setup.get("finished_rear_z_mm"))
            )),
        );
        issues.push(iss2);

        if !setup.is_empty()
            && !setup
                .get("grip_requirement_met")
                .map(value_is_truthy)
                .unwrap_or(true)
        {
            let mut iss3 = JsonMap::new();
            iss3.insert("code".to_string(), Value::from("insufficient_engaged_grip"));
            iss3.insert("severity".to_string(), Value::from("error"));
            iss3.insert(
                "message".to_string(),
                Value::from(format!(
                    "Engaged grip {} mm is below required {} mm.",
                    fmt_f1(grip),
                    py_val_str(setup.get("required_grip_mm"))
                )),
            );
            issues.push(iss3);
        }
    }

    for op in ops {
        if let Some(ref asm) = op.assembly {
            if asm.role == "drill" {
                let max_depth = asm.max_depth_mm.unwrap_or(0.0);
                let depth = profile.overall_length_mm;
                if max_depth != 0.0 && depth > max_depth + 0.05 {
                    let mut iss = JsonMap::new();
                    iss.insert("code".to_string(), Value::from("drill_exceeds_rated_depth"));
                    iss.insert("severity".to_string(), Value::from("warning"));
                    iss.insert(
                        "message".to_string(),
                        Value::from(format!(
                            "Hole depth {} mm exceeds drill rating ~{} mm.",
                            fmt_f1(depth),
                            fmt_f0(max_depth)
                        )),
                    );
                    iss.insert("op_id".to_string(), Value::from(op.op_id.as_str()));
                    issues.push(iss);
                }
            }
            if asm.role == "bore" {
                let bar_od = asm.bar_od_mm.unwrap_or(0.0);
                if bar_od != 0.0 && profile.overall_length_mm > BORE_MAX_LD_RATIO * bar_od {
                    let mut iss = JsonMap::new();
                    iss.insert("code".to_string(), Value::from("excessive_boring_overhang"));
                    iss.insert("severity".to_string(), Value::from("warning"));
                    iss.insert(
                        "message".to_string(),
                        Value::from(format!(
                            "Bore depth {} mm on bar OD {} mm exceeds {}:1 L/D \u{2014} reach heuristic only.",
                            fmt_f1(profile.overall_length_mm),
                            fmt_f0(bar_od),
                            fmt_f0(BORE_MAX_LD_RATIO)
                        )),
                    );
                    iss.insert("op_id".to_string(), Value::from(op.op_id.as_str()));
                    issues.push(iss);
                }
            }
        }
        if op.status == "data_incomplete" {
            let gaps: Vec<&str> = op
                .assembly
                .as_ref()
                .map(|a| {
                    a.missing_specifications
                        .iter()
                        .filter(|item| _GEOMETRY_BLOCKERS.contains(&item.as_str()))
                        .map(String::as_str)
                        .collect()
                })
                .unwrap_or_default();
            let msg = format!(
                "Tool data incomplete for {}{}.",
                op.operation,
                if gaps.is_empty() {
                    String::new()
                } else {
                    format!(": {}", gaps.join(", "))
                }
            );
            let mut iss = JsonMap::new();
            iss.insert("code".to_string(), Value::from("tool_data_incomplete"));
            iss.insert("severity".to_string(), Value::from("error"));
            iss.insert("message".to_string(), Value::from(msg));
            iss.insert("op_id".to_string(), Value::from(op.op_id.as_str()));
            issues.push(iss);
        } else if matches!(
            op.status.as_str(),
            "no_compatible_tool" | "blocked_precondition"
        ) {
            let mut iss = JsonMap::new();
            iss.insert("code".to_string(), Value::from("no_compatible_tool"));
            iss.insert("severity".to_string(), Value::from("error"));
            iss.insert(
                "message".to_string(),
                Value::from(format!(
                    "No compatible assembly for operation {}.",
                    op.operation
                )),
            );
            iss.insert("op_id".to_string(), Value::from(op.op_id.as_str()));
            issues.push(iss);
        }
    }

    if features.iter().any(|f| f.kind == "undercut")
        || profile.quality_flags.iter().any(|q| q == "has_undercut")
    {
        let undercuts: Vec<&MachiningFeature> =
            features.iter().filter(|f| f.kind == "undercut").collect();
        let undercut_ids: IndexSet<&str> =
            undercuts.iter().map(|u| u.feature_id.as_str()).collect();
        let groove_ops: Vec<&PlannedOperation> = ops
            .iter()
            .filter(|op| {
                op.assembly
                    .as_ref()
                    .is_some_and(|a| a.role == "groove_external")
                    && matches!(op.status.as_str(), "planned" | "data_incomplete")
                    && op
                        .feature_ids
                        .iter()
                        .any(|fid| undercut_ids.contains(fid.as_str()))
            })
            .collect();
        let planned_grooves: Vec<&PlannedOperation> = groove_ops
            .iter()
            .copied()
            .filter(|op| op.status == "planned")
            .collect();
        let groove_rows: Vec<&JsonMap<String, Value>> = machine
            .get("assemblies")
            .and_then(Value::as_array)
            .map(|arr| {
                arr.iter()
                    .filter_map(Value::as_object)
                    .filter(|row| {
                        row.get("role").and_then(Value::as_str) == Some("groove_external")
                    })
                    .collect()
            })
            .unwrap_or_default();

        if !planned_grooves.is_empty() {
            let tip = planned_grooves[0].assembly.as_ref().unwrap();
            let tip_w = tip.groove_width_mm.unwrap_or(0.0);
            let tip_r = tip.tip_radius_mm;
            let tip_r_str = match tip_r {
                Some(r) => py_float_repr(r),
                None => "unspecified".to_string(),
            };
            let mut iss = JsonMap::new();
            iss.insert(
                "code".to_string(),
                Value::from("undercut_multi_plunge_strategy"),
            );
            iss.insert("severity".to_string(), Value::from("info"));
            iss.insert(
                "message".to_string(),
                Value::from(format!(
                    "Wide recess uses repeated radial plunges with {} (tip\u{2248}{} mm) and axial stationing; OD envelope stays on G71/finish. Exact corner certification still depends on declared tip geometry (tip_radius_mm={tip_r_str}).",
                    tip.insert_code,
                    fmt_g(tip_w)
                )),
            );
            issues.push(iss);
            if tip_r.is_none()
                && tip
                    .missing_specifications
                    .iter()
                    .any(|s| s == "parting_tip_geometry")
            {
                let mut iss2 = JsonMap::new();
                iss2.insert(
                    "code".to_string(),
                    Value::from("recess_corner_tip_geometry_unresolved"),
                );
                iss2.insert("severity".to_string(), Value::from("warning"));
                iss2.insert(
                    "message".to_string(),
                    Value::from(
                        "Recess wall/floor corners use the teaching rectangular-blade assumption; measured tip corner radius is not declared. Do not treat corners as certified sharp without tip geometry or drawing clarification.",
                    ),
                );
                issues.push(iss2);
            }
        } else if !groove_ops.is_empty() {
            // pass
        } else {
            let groove_notes: Vec<String> = groove_rows
                .iter()
                .take(4)
                .map(|row| {
                    format!(
                        "{} tip\u{2248}{} mm depth\u{2264}{} mm ({})",
                        py_val_str(row.get("assembly_id")),
                        py_val_str(row.get("groove_width_mm")),
                        py_val_str(row.get("max_groove_depth_mm")),
                        py_val_str(row.get("capability"))
                    )
                })
                .collect();
            let notes_joined = if groove_notes.is_empty() {
                "none".to_string()
            } else {
                groove_notes.join("; ")
            };
            for feature in undercuts {
                let width = feature.width_mm.unwrap_or(0.0);
                let radial_depth = match feature.depth_mm {
                    Some(d) => d,
                    None => (profile.max_od_mm / 2.0 - feature.diameter_mm.unwrap_or(0.0) / 2.0)
                        .max(0.0),
                };
                let mut iss = JsonMap::new();
                iss.insert(
                    "code".to_string(),
                    Value::from("undercut_no_compatible_blade"),
                );
                iss.insert("severity".to_string(), Value::from("error"));
                iss.insert(
                    "message".to_string(),
                    Value::from(format!(
                        "Undercut {} width {} mm \u{00d7} depth {} mm has no catalogue blade that fits and reaches ({notes_joined}).",
                        feature.feature_id,
                        fmt_g(width),
                        fmt_g(radial_depth)
                    )),
                );
                issues.push(iss);
            }
            let mut iss = JsonMap::new();
            iss.insert(
                "code".to_string(),
                Value::from("undercut_no_verified_strategy"),
            );
            iss.insert("severity".to_string(), Value::from("error"));
            iss.insert(
                "message".to_string(),
                Value::from(
                    "Undercut present without a compatible multi-plunge groove strategy or other verified recess approach.",
                ),
            );
            issues.push(iss);
        }
    }

    if ops
        .iter()
        .any(|op| op.assembly.as_ref().is_some_and(|a| a.role == "od_profile"))
    {
        let mut iss = JsonMap::new();
        iss.insert(
            "code".to_string(),
            Value::from("engine_nose_compensation_g40"),
        );
        iss.insert("severity".to_string(), Value::from("info"));
        iss.insert("operation".to_string(), Value::from("OD finish"));
        iss.insert(
            "message".to_string(),
            Value::from(
                "Finish paths use engine-owned tool-nose compensation with posted G40 (no G41/G42).",
            ),
        );
        iss.insert(
            "explanation".to_string(),
            Value::from(
                "Finish paths use engine-owned tool-nose compensation with posted G40 (no G41/G42).",
            ),
        );
        iss.insert("required_correction".to_string(), Value::from(""));
        issues.push(iss);
    }

    if family == "turn_mill" {
        let mut iss = JsonMap::new();
        iss.insert("code".to_string(), Value::from("turn_mill_secondary"));
        iss.insert("severity".to_string(), Value::from("warning"));
        iss.insert(
            "message".to_string(),
            Value::from("Non-axisymmetric features need secondary milling / live tooling."),
        );
        issues.push(iss);
    }

    let mut materials_known: IndexSet<String> = IndexSet::new();
    if let Some(assemblies) = machine.get("assemblies").and_then(Value::as_array) {
        for row_val in assemblies {
            if let Some(mats) = row_val
                .as_object()
                .and_then(|r| r.get("materials"))
                .and_then(Value::as_array)
            {
                for m in mats {
                    if let Some(s) = m.as_str() {
                        materials_known.insert(s.to_string());
                    }
                }
            }
        }
    }
    if !materials_known.contains(material) && !matches!(material, "mild_steel" | "steel") {
        let has_any = machine
            .get("assemblies")
            .and_then(Value::as_array)
            .is_some_and(|arr| {
                arr.iter().any(|row| {
                    row.as_object()
                        .and_then(|r| r.get("materials"))
                        .and_then(Value::as_array)
                        .is_some_and(|mats| mats.iter().any(|m| m.as_str() == Some(material)))
                })
            });
        if !has_any {
            let mut iss = JsonMap::new();
            iss.insert("code".to_string(), Value::from("material_unsupported"));
            iss.insert("severity".to_string(), Value::from("error"));
            iss.insert(
                "message".to_string(),
                Value::from(format!("No insert grade mapped for material {material}.")),
            );
            issues.push(iss);
        }
    }

    // Deduplicate by code+message
    let mut deduped: Vec<JsonMap<String, Value>> = Vec::new();
    let mut seen: IndexSet<String> = IndexSet::new();
    for issue in issues {
        let key = format!(
            "{}|{}",
            py_val_str(issue.get("code")),
            py_val_str(issue.get("message"))
        );
        if seen.contains(&key) {
            continue;
        }
        seen.insert(key);
        deduped.push(issue);
    }
    let issues = deduped;

    let errors: Vec<&JsonMap<String, Value>> = issues
        .iter()
        .filter(|i| i.get("severity").and_then(Value::as_str) == Some("error"))
        .collect();
    let warnings: Vec<&JsonMap<String, Value>> = issues
        .iter()
        .filter(|i| i.get("severity").and_then(Value::as_str) == Some("warning"))
        .collect();
    if errors.iter().any(|i| {
        matches!(
            i.get("code").and_then(Value::as_str),
            Some("coverage_unresolved" | "solid_compare_unresolved")
        )
    }) {
        return Ok((FeasibilityStatus::UNRESOLVED, issues));
    }
    if errors.iter().any(|i| {
        matches!(
            i.get("code").and_then(Value::as_str),
            Some("coverage_incomplete" | "unsupported_features_present")
        )
    }) {
        return Ok((FeasibilityStatus::UNSUPPORTED, issues));
    }
    if !errors.is_empty() {
        return Ok((FeasibilityStatus::NOT_DOABLE, issues));
    }
    if !envelope_verified(machine) {
        if warnings.is_empty() && profile.confidence >= 0.55 {
            return Ok((FeasibilityStatus::ENVELOPE_UNVERIFIED, issues));
        }
        return Ok((FeasibilityStatus::CONDITIONAL, issues));
    }
    if !warnings.is_empty() || profile.confidence < 0.7 {
        return Ok((FeasibilityStatus::CONDITIONAL, issues));
    }
    Ok((FeasibilityStatus::DOABLE, issues))
}
