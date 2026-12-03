//! Scoped two-setup preparation. Never grants finished-part or machine readiness.
//!
//! Setup/envelope evidence is an explicit input, not derived operator confirmation.
//! Synthetic contracts are permitted only as labelled, nonpersistent teaching cases.
//! Ported 1:1 from `lathe_cam/preparation.py`.

use d2cnc_classifier::models::StepGeometry;
use sc_py::{py_ceil, py_json_dumps, py_round, py_sha256_hex, JsonMap, ScError, ScResult, Value};

use crate::feeds::cutting_params;
use crate::intermediate::{_cut, _cylinder, _frame_shape, _volume, EMPTY_MM3};
use crate::preparation_nc::{agreement, post, reconstruct};
use crate::preparation_replay::replay;
use crate::teaching_setup::restriction;
use crate::tooling::assess_tool_suitability;

pub const VERSION: &str = "preparation-execution/v1";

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

fn num_opt(tool: &JsonMap<String, Value>, name: &str) -> Option<f64> {
    let val = tool.get(name)?;
    if val.is_boolean() {
        return None;
    }
    match val {
        Value::Number(n) => n.as_f64(),
        _ => None,
    }
}

fn pair_f64(v: &Value) -> ScResult<(f64, f64)> {
    let arr = v
        .as_array()
        .ok_or_else(|| ScError::TypeError("expected 2-element sequence".to_string()))?;
    if arr.len() != 2 {
        return Err(ScError::ValueError(
            "expected 2-element sequence".to_string(),
        ));
    }
    Ok((to_f64(&arr[0])?, to_f64(&arr[1])?))
}

fn vec3_f64(v: &Value) -> ScResult<Vec<f64>> {
    let arr = v
        .as_array()
        .ok_or_else(|| ScError::TypeError("expected 3-element sequence".to_string()))?;
    arr.iter().map(to_f64).collect()
}

fn py_val_eq(a: &Value, b: &Value) -> bool {
    match (a, b) {
        (Value::Number(na), Value::Number(nb)) => na.as_f64() == nb.as_f64(),
        (Value::Object(ma), Value::Object(mb)) => {
            ma.len() == mb.len()
                && ma
                    .iter()
                    .all(|(k, va)| mb.get(k).is_some_and(|vb| py_val_eq(va, vb)))
        }
        (Value::Array(aa), Value::Array(ab)) => {
            aa.len() == ab.len() && aa.iter().zip(ab.iter()).all(|(x, y)| py_val_eq(x, y))
        }
        _ => a == b,
    }
}

// py: lathe_cam/preparation.py::digest @ 67f60dbe39c7
pub fn digest(value: &Value) -> String {
    let serialized = py_json_dumps(value, true, None, true);
    py_sha256_hex(serialized.as_bytes())
}

// py: lathe_cam/preparation.py::_positive @ 020a52d9ee27
pub fn _positive(value: Option<&Value>, name: &str) -> ScResult<f64> {
    let v = match value {
        Some(val) => to_f64(val)?,
        None => {
            return Err(ScError::TypeError(
                "float() argument must be a string or a real number, not 'NoneType'".to_string(),
            ))
        }
    };
    if !v.is_finite() || v <= 0.0 {
        return Err(ScError::ValueError(format!(
            "{name} must be finite and positive"
        )));
    }
    Ok(v)
}

// py: lathe_cam/preparation.py::_preparation_explanations @ d506b23aa26a
pub fn _preparation_explanations(
    machine: &JsonMap<String, Value>,
    material: &str,
    target: &JsonMap<String, Value>,
    config: Option<&JsonMap<String, Value>>,
) -> Vec<JsonMap<String, Value>> {
    let bore = 2.0
        * target
            .get("bore_radius_mm")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
    let mut duties: Vec<(&str, JsonMap<String, Value>)> = Vec::new();
    {
        let mut op = JsonMap::new();
        op.insert("role".to_string(), Value::from("face"));
        op.insert("material".to_string(), Value::from(material));
        duties.push(("face", op));
    }
    {
        let mut op = JsonMap::new();
        op.insert("role".to_string(), Value::from("od_rough"));
        op.insert("material".to_string(), Value::from(material));
        duties.push(("od_rough", op));
    }
    if bore > 0.0 {
        let mut op_d = JsonMap::new();
        op_d.insert("role".to_string(), Value::from("drill"));
        op_d.insert("material".to_string(), Value::from(material));
        op_d.insert("diameter_mm".to_string(), Value::from(bore));
        op_d.insert("diameter_fit".to_string(), Value::from("pilot"));
        duties.push(("drill", op_d));

        let mut op_b = JsonMap::new();
        op_b.insert("role".to_string(), Value::from("bore"));
        op_b.insert("material".to_string(), Value::from(material));
        op_b.insert("entry_diameter_mm".to_string(), Value::from(bore));
        duties.push(("bore", op_b));
    }

    let assemblies = machine
        .get("assemblies")
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[]);
    let status_rank = |s: Option<&str>| -> i32 {
        match s {
            Some("compatible") => 0,
            Some("insufficient_physical_evidence") => 1,
            Some("compatible_after_configuration") => 2,
            Some("missing_configuration") => 3,
            Some("incompatible") => 4,
            _ => 5,
        }
    };

    let mut explanations: Vec<JsonMap<String, Value>> = Vec::new();
    for (role, operation) in duties {
        let mut ranked: Vec<JsonMap<String, Value>> = Vec::new();
        for row_val in assemblies {
            let Some(row) = row_val.as_object() else {
                continue;
            };
            if row.get("role").and_then(Value::as_str) != Some(role)
                || !matches!(
                    row.get("orientation").and_then(Value::as_str),
                    Some("right_hand" | "axial")
                )
            {
                continue;
            }
            ranked.push(assess_tool_suitability(
                &operation,
                Some(row),
                config,
                Some(machine),
                "cam",
                None,
            ));
        }
        if ranked.is_empty() {
            explanations.push(assess_tool_suitability(
                &operation,
                None,
                config,
                Some(machine),
                "cam",
                None,
            ));
            continue;
        }
        ranked.sort_by_key(|item| status_rank(item.get("status").and_then(Value::as_str)));
        explanations.push(ranked.into_iter().next().unwrap());
    }
    let blocked: Vec<JsonMap<String, Value>> = explanations
        .iter()
        .filter(|item| !item.get("cam_usable").is_some_and(value_is_truthy))
        .cloned()
        .collect();
    if !blocked.is_empty() {
        blocked
    } else {
        explanations
    }
}

// py: lathe_cam/preparation.py::select_tools @ 1a0a0d123e92
pub fn select_tools(
    machine: &JsonMap<String, Value>,
    material: &str,
    target: &JsonMap<String, Value>,
    config: Option<&JsonMap<String, Value>>,
) -> ScResult<JsonMap<String, Value>> {
    let rows: Vec<&JsonMap<String, Value>> = machine
        .get("assemblies")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("assemblies".to_string()))?
        .iter()
        .filter_map(Value::as_object)
        .collect();

    let pick = |role: &str,
                predicate: &dyn Fn(&JsonMap<String, Value>) -> bool,
                operation: Option<JsonMap<String, Value>>|
     -> ScResult<JsonMap<String, Value>> {
        // This first strategy feeds toward local negative Z with a positive-R
        // front-side tool. Other handed/mounting strategies need separate IR.
        let op = operation.unwrap_or_else(|| {
            let mut m = JsonMap::new();
            m.insert("role".to_string(), Value::from(role));
            m.insert("material".to_string(), Value::from(material));
            m
        });
        let mut viable: Vec<(&JsonMap<String, Value>, JsonMap<String, Value>)> = Vec::new();
        for &tool in &rows {
            if tool.get("role").and_then(Value::as_str) != Some(role)
                || !predicate(tool)
                || !matches!(
                    tool.get("orientation").and_then(Value::as_str),
                    Some("right_hand" | "axial")
                )
            {
                continue;
            }
            let materials: Vec<&str> = tool
                .get("materials")
                .and_then(Value::as_array)
                .map(|arr| arr.iter().filter_map(Value::as_str).collect())
                .unwrap_or_default();
            if !materials.is_empty() && !materials.contains(&material) {
                continue;
            }
            let result =
                assess_tool_suitability(&op, Some(tool), config, Some(machine), "cam", None);
            if result.get("status").and_then(Value::as_str) == Some("incompatible") {
                continue;
            }
            viable.push((tool, result));
        }
        if viable.is_empty() {
            return Err(ScError::ValueError(format!(
                "No compatible inventory tool: {role}"
            )));
        }
        viable.sort_by(|(a, _), (b, _)| {
            let mat_a = a
                .get("materials")
                .and_then(Value::as_array)
                .is_some_and(|arr| arr.iter().any(|v| v.as_str() == Some(material)));
            let mat_b = b
                .get("materials")
                .and_then(Value::as_array)
                .is_some_and(|arr| arr.iter().any(|v| v.as_str() == Some(material)));
            let pa = a.get("priority").and_then(Value::as_f64).unwrap_or(0.0);
            let pb = b.get("priority").and_then(Value::as_f64).unwrap_or(0.0);
            let ida = a.get("assembly_id").and_then(Value::as_str).unwrap_or("");
            let idb = b.get("assembly_id").and_then(Value::as_str).unwrap_or("");
            (if mat_a { 0 } else { 1 })
                .cmp(&(if mat_b { 0 } else { 1 }))
                .then_with(|| (-pa).total_cmp(&(-pb)))
                .then_with(|| ida.cmp(idb))
        });
        let (tool, result) = viable.into_iter().next().unwrap();
        let mut chosen = tool.clone();
        chosen.insert("_suitability".to_string(), Value::Object(result));
        Ok(chosen)
    };

    let mut chosen = JsonMap::new();
    chosen.insert(
        "face".to_string(),
        Value::Object(pick("face", &|_| true, None)?),
    );
    chosen.insert(
        "od".to_string(),
        Value::Object(pick("od_rough", &|_| true, None)?),
    );
    let bore = 2.0
        * to_f64(
            target
                .get("bore_radius_mm")
                .ok_or_else(|| ScError::KeyError("bore_radius_mm".to_string()))?,
        )?;
    if bore > 0.0 {
        let drill = pick(
            "drill",
            &|t| {
                let d = num_opt(t, "drill_dia_mm");
                d.unwrap_or(0.0) > 0.0 && d.is_some_and(|v| v < bore)
            },
            None,
        )?;
        let pilot = to_f64(
            drill
                .get("drill_dia_mm")
                .ok_or_else(|| ScError::KeyError("drill_dia_mm".to_string()))?,
        )?;
        chosen.insert("drill".to_string(), Value::Object(drill));
        let mut bore_op = JsonMap::new();
        bore_op.insert("role".to_string(), Value::from("bore"));
        bore_op.insert("material".to_string(), Value::from(material));
        bore_op.insert("entry_diameter_mm".to_string(), Value::from(pilot));
        let bore_tool = pick(
            "bore",
            &|t| {
                let bar = num_opt(t, "bar_od_mm");
                let min_b = num_opt(t, "min_bore_mm");
                bar.unwrap_or(0.0) > 0.0
                    && bar.is_some_and(|v| v < pilot)
                    && (min_b.is_none() || min_b.is_some_and(|v| v <= pilot))
            },
            Some(bore_op),
        )?;
        chosen.insert("bore".to_string(), Value::Object(bore_tool));
    }
    Ok(chosen)
}

// py: lathe_cam/preparation.py::contract_for @ 7cd25a9f756c
pub fn contract_for(
    stage: &JsonMap<String, Value>,
    setup: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &str,
) -> ScResult<JsonMap<String, Value>> {
    let stage_src = stage
        .get("source_sha256")
        .ok_or_else(|| ScError::KeyError("source_sha256".to_string()))?;
    let stage_tgt = stage
        .get("target_sha256")
        .ok_or_else(|| ScError::KeyError("target_sha256".to_string()))?;
    if setup.get("source_sha256") != Some(stage_src)
        || setup.get("target_sha256") != Some(stage_tgt)
    {
        return Err(ScError::ValueError(
            "Preparation setup is stale or belongs to another source/target".to_string(),
        ));
    }
    let stage_axis = stage
        .get("axis")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("axis".to_string()))?;
    let mut expected_axis = JsonMap::new();
    expected_axis.insert(
        "origin".to_string(),
        stage_axis
            .get("origin")
            .cloned()
            .ok_or_else(|| ScError::KeyError("origin".to_string()))?,
    );
    expected_axis.insert(
        "direction".to_string(),
        stage_axis
            .get("direction")
            .cloned()
            .ok_or_else(|| ScError::KeyError("direction".to_string()))?,
    );
    let basis = setup.get("basis").and_then(Value::as_str);
    let axis_matches = setup
        .get("axis")
        .is_some_and(|a| py_val_eq(a, &Value::Object(expected_axis)));
    if !matches!(basis, Some("synthetic" | "operator")) || !axis_matches {
        return Err(ScError::ValueError(
            "Explicit setup basis and matching axis are required".to_string(),
        ));
    }
    let basis = basis.unwrap();
    if basis == "operator" {
        let orient_ok = stage_axis
            .get("orientation_confirmed")
            .is_some_and(value_is_truthy);
        let all_confirmed = [
            "stock_confirmed",
            "workholding_confirmed",
            "access_confirmed",
            "tool_envelopes_confirmed",
        ]
        .iter()
        .all(|&k| setup.get(k) == Some(&Value::Bool(true)));
        if !orient_ok || !all_confirmed {
            return Err(ScError::ValueError(
                "Operator stock, axis, workholding, access and tool-envelope confirmations are required"
                    .to_string(),
            ));
        }
    }
    let minimum = _positive(setup.get("minimum_grip_mm"), "Minimum grip")?;
    let clearance = _positive(setup.get("clearance_mm"), "Clearance")?;
    let target = stage
        .get("target")
        .and_then(Value::as_object)
        .cloned()
        .ok_or_else(|| ScError::KeyError("target".to_string()))?;
    let stock = stage
        .get("stock")
        .and_then(Value::as_object)
        .cloned()
        .ok_or_else(|| ScError::KeyError("stock".to_string()))?;
    if setup.get("stock_sha256").and_then(Value::as_str)
        != Some(digest(&Value::Object(stock.clone())).as_str())
    {
        return Err(ScError::ValueError(
            "Preparation stock changed; setup confirmation is stale".to_string(),
        ));
    }
    let (lo, hi) = pair_f64(
        target
            .get("axial_extent_mm")
            .ok_or_else(|| ScError::KeyError("axial_extent_mm".to_string()))?,
    )?;
    let (slo, shi) = pair_f64(
        stock
            .get("axial_extent_mm")
            .ok_or_else(|| ScError::KeyError("axial_extent_mm".to_string()))?,
    )?;
    let sr = to_f64(
        stock
            .get("diameter_mm")
            .ok_or_else(|| ScError::KeyError("diameter_mm".to_string()))?,
    )? / 2.0;
    let tr = to_f64(
        target
            .get("outer_radius_mm")
            .ok_or_else(|| ScError::KeyError("outer_radius_mm".to_string()))?,
    )?;
    let bore_r = to_f64(
        target
            .get("bore_radius_mm")
            .ok_or_else(|| ScError::KeyError("bore_radius_mm".to_string()))?,
    )?;
    let empty = JsonMap::new();
    let envelopes = setup
        .get("tool_envelopes")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let tool_config = setup.get("tool_configuration").and_then(Value::as_object);
    let inventory = select_tools(machine, material, &target, tool_config)?;
    if setup.get("inventory_sha256").and_then(Value::as_str)
        != Some(digest(&Value::Object(inventory.clone())).as_str())
    {
        return Err(ScError::ValueError(
            "Selected inventory changed; tool-envelope confirmation is stale".to_string(),
        ));
    }

    let mut tools = JsonMap::new();
    let mut roles = JsonMap::new();
    let mut max_reach = 0.0_f64;
    let mut max_r = 0.0_f64;
    for (idx, (role, asm_val)) in inventory.iter().enumerate() {
        let i = idx + 1;
        let assembly = asm_val
            .as_object()
            .ok_or_else(|| ScError::TypeError("assembly must be object".to_string()))?;
        let aid = assembly
            .get("assembly_id")
            .and_then(Value::as_str)
            .ok_or_else(|| ScError::KeyError("assembly_id".to_string()))?;
        let e = envelopes.get(aid).and_then(Value::as_object);
        let Some(e) = e else {
            return Err(ScError::ValueError(format!(
                "Missing complete installed tool envelope: {aid}"
            )));
        };
        if e.get("complete_envelope") != Some(&Value::Bool(true)) {
            return Err(ScError::ValueError(format!(
                "Missing complete installed tool envelope: {aid}"
            )));
        }
        let reach = _positive(e.get("reach_mm"), "Tool reach")?;
        let bodies = e
            .get("noncutting_polygons_zr_mm")
            .and_then(Value::as_array)
            .filter(|b| !b.is_empty());
        let Some(bodies) = bodies else {
            return Err(ScError::ValueError(format!(
                "Noncutting body/holder polygons required: {aid}"
            )));
        };
        let mut parsed_bodies: Vec<Vec<(f64, f64)>> = Vec::with_capacity(bodies.len());
        for p_val in bodies {
            let Some(p) = p_val.as_array() else {
                return Err(ScError::ValueError(format!(
                    "Noncutting body/holder polygons required: {aid}"
                )));
            };
            if p.len() < 3 {
                return Err(ScError::ValueError(format!(
                    "Noncutting body/holder polygons required: {aid}"
                )));
            }
            let mut pts = Vec::with_capacity(p.len());
            for v in p {
                let Some(pair) = v.as_array() else {
                    return Err(ScError::ValueError(
                        "Invalid tool envelope coordinates".to_string(),
                    ));
                };
                if pair.len() != 2 {
                    return Err(ScError::ValueError(
                        "Invalid tool envelope coordinates".to_string(),
                    ));
                }
                let (Ok(z), Ok(r)) = (to_f64(&pair[0]), to_f64(&pair[1])) else {
                    return Err(ScError::ValueError(
                        "Invalid tool envelope coordinates".to_string(),
                    ));
                };
                if !z.is_finite() || !r.is_finite() {
                    return Err(ScError::ValueError(
                        "Invalid tool envelope coordinates".to_string(),
                    ));
                }
                pts.push((z, r));
            }
            parsed_bodies.push(pts);
        }
        let tid = format!("{i:02}{i:02}");
        let mut t = JsonMap::new();
        t.insert("assembly_id".to_string(), Value::from(aid));
        t.insert("inventory".to_string(), Value::Object(assembly.clone()));
        t.insert("role".to_string(), Value::from(role.as_str()));
        t.insert("bodies".to_string(), Value::Array(bodies.clone()));
        t.insert("reach_mm".to_string(), Value::from(reach));
        if role == "drill" {
            let tip = _positive(e.get("drill_tip_length_mm"), "Declared drill tip length")?;
            let r = to_f64(
                assembly
                    .get("drill_dia_mm")
                    .ok_or_else(|| ScError::KeyError("drill_dia_mm".to_string()))?,
            )? / 2.0;
            t.insert("kind".to_string(), Value::from("drill"));
            t.insert(
                "cutting_polygon".to_string(),
                Value::Array(vec![
                    Value::Array(vec![Value::from(0.0), Value::from(0.0)]),
                    Value::Array(vec![Value::from(tip), Value::from(r)]),
                    Value::Array(vec![Value::from(reach), Value::from(r)]),
                    Value::Array(vec![Value::from(reach), Value::from(0.0)]),
                ]),
            );
            t.insert("tip_length_mm".to_string(), Value::from(tip));
            let stated = assembly
                .get("max_depth_mm")
                .filter(|v| !v.is_null())
                .map(to_f64)
                .transpose()?;
            let mut configured_depth: Option<f64> = None;
            if let Some(overlay) = tool_config
                .and_then(|tc| tc.get("tools"))
                .and_then(Value::as_object)
                .and_then(|ts| ts.get(aid))
                .and_then(Value::as_object)
                .and_then(|ta| ta.get("fields"))
                .and_then(Value::as_object)
                .and_then(|f| f.get("max_depth_mm"))
                .and_then(Value::as_object)
            {
                if matches!(
                    overlay.get("state").and_then(Value::as_str),
                    Some("assumed" | "measured" | "verified")
                ) {
                    if let Some(v) = overlay.get("value").filter(|v| !v.is_null()) {
                        configured_depth = Some(to_f64(v)?);
                    }
                }
            }
            let depth_limit = stated.or(configured_depth).unwrap_or(reach);
            if shi - slo + tip + clearance > reach.min(depth_limit) {
                return Err(ScError::ValueError(
                    "Drill depth/reach is insufficient".to_string(),
                ));
            }
            if parsed_bodies
                .iter()
                .any(|p| p.iter().any(|&(z, _)| z < reach))
            {
                return Err(ScError::ValueError(
                    "Drill noncutting body must trail the declared cutting length".to_string(),
                ));
            }
        } else {
            let nose = _positive(assembly.get("nose_radius_mm"), "Inventory nose radius")?;
            t.insert("kind".to_string(), Value::from("nose"));
            t.insert("radius_mm".to_string(), Value::from(nose));
            if parsed_bodies
                .iter()
                .any(|p| p.iter().any(|&(z, _)| z < nose - 1e-8))
            {
                return Err(ScError::ValueError(
                    "Only trailing tool envelopes are supported".to_string(),
                ));
            }
            if matches!(role.as_str(), "face" | "od")
                && parsed_bodies
                    .iter()
                    .any(|p| p.iter().any(|&(_, r)| r < nose - 1e-8))
            {
                return Err(ScError::ValueError(
                    "External holder must trail face and OD cutting directions".to_string(),
                ));
            }
            if role == "bore"
                && (reach < shi - slo + clearance
                    || parsed_bodies
                        .iter()
                        .any(|p| p.iter().any(|&(_, r)| r > -nose)))
            {
                return Err(ScError::ValueError(
                    "Boring reach or trailing bar envelope is incompatible".to_string(),
                ));
            }
        }
        let body_max_z = parsed_bodies
            .iter()
            .flat_map(|p| p.iter().map(|&(z, _)| z))
            .fold(f64::NEG_INFINITY, f64::max);
        let body_max_r = parsed_bodies
            .iter()
            .flat_map(|p| p.iter().map(|&(_, r)| r.abs()))
            .fold(f64::NEG_INFINITY, f64::max);
        max_reach = max_reach.max(reach).max(body_max_z);
        max_r = max_r.max(body_max_r);
        tools.insert(tid.clone(), Value::Object(t));
        roles.insert(role.clone(), Value::from(tid));
    }

    let grips = setup
        .get("grips")
        .filter(|v| value_is_truthy(v))
        .or_else(|| {
            setup
                .get("workholding")
                .and_then(Value::as_object)
                .and_then(|w| w.get("grips"))
        })
        .and_then(Value::as_array);
    let Some(grips) = grips else {
        return Err(ScError::ValueError(
            "Two explicit gripping setups are required".to_string(),
        ));
    };
    if grips.len() != 2 {
        return Err(ScError::ValueError(
            "Two explicit gripping setups are required".to_string(),
        ));
    }
    let mut stages: Vec<JsonMap<String, Value>> = Vec::with_capacity(2);
    for (sid, g_val) in grips.iter().enumerate() {
        let g = g_val
            .as_object()
            .ok_or_else(|| ScError::TypeError("grip must be object".to_string()))?;
        let (a, b) = pair_f64(
            g.get("z_mm")
                .ok_or_else(|| ScError::KeyError("z_mm".to_string()))?,
        )?;
        let inner = to_f64(
            g.get("inner_radius_mm")
                .ok_or_else(|| ScError::KeyError("inner_radius_mm".to_string()))?,
        )?;
        let contact = match g.get("contact_radius_mm").filter(|v| !v.is_null()) {
            Some(v) => to_f64(v)?,
            None => {
                if sid == 0 {
                    sr
                } else {
                    tr
                }
            }
        };
        let outer = to_f64(
            g.get("outer_radius_mm")
                .ok_or_else(|| ScError::KeyError("outer_radius_mm".to_string()))?,
        )?;
        if ![a, b, inner, outer].iter().all(|v| v.is_finite())
            || b - a < minimum
            || !(bore_r < inner && inner < contact && contact < outer)
        {
            return Err(ScError::ValueError(
                "Grip length or radial contact is invalid".to_string(),
            ));
        }
        let on_end = (sid == 0 && slo <= a && a < b && b <= lo + minimum + clearance)
            || (sid == 1 && lo.max(hi - minimum - clearance) <= a && a < b && b <= hi);
        let clear_of_cut = (sid == 0 && slo <= a && a < b && b <= lo - clearance)
            || (sid == 1 && hi + clearance <= a && a < b && b <= shi);
        if !on_end && !clear_of_cut {
            return Err(ScError::ValueError(
                "Grip must be at the accessible rear/front end for this strategy".to_string(),
            ));
        }
        let sign: i64 = if sid == 0 { 1 } else { -1 };
        let sign_f = sign as f64;
        let park = vec![
            Value::from(py_round(
                (if sign == 1 { shi } else { slo }) + sign_f * (max_reach + clearance + 2.0),
                6,
            )),
            Value::from(py_round(sr + max_r + clearance + 2.0, 6)),
        ];
        let access = g.get("access_z_mm").and_then(Value::as_array);
        let access_ok = access.is_some_and(|ax| {
            ax.len() == 2
                && match (to_f64(&ax[0]), to_f64(&ax[1])) {
                    (Ok(x0), Ok(x1)) => x0.is_finite() && x1.is_finite() && x0 < x1,
                    _ => false,
                }
        });
        if !access_ok {
            return Err(ScError::ValueError(
                "Explicit axial access limits required for each setup".to_string(),
            ));
        }
        let access = access.unwrap().clone();
        let obstacles: Vec<Value> = g
            .get("fixture_polygons_zr_mm")
            .and_then(Value::as_array)
            .cloned()
            .unwrap_or_default();
        if basis == "operator"
            && (obstacles.is_empty()
                || g.get("complete_fixture_envelope") != Some(&Value::Bool(true)))
        {
            return Err(ScError::ValueError(
                "Complete chuck/fixture envelopes are required for an operator setup".to_string(),
            ));
        }
        for p_val in &obstacles {
            let Some(p) = p_val.as_array() else {
                return Err(ScError::ValueError("Invalid fixture envelope".to_string()));
            };
            if p.len() < 3 {
                return Err(ScError::ValueError("Invalid fixture envelope".to_string()));
            }
            for v in p {
                let Some(pair) = v.as_array() else {
                    return Err(ScError::ValueError("Invalid fixture envelope".to_string()));
                };
                if pair.len() != 2 {
                    return Err(ScError::ValueError("Invalid fixture envelope".to_string()));
                }
                let (Ok(vz), Ok(vr)) = (to_f64(&pair[0]), to_f64(&pair[1])) else {
                    return Err(ScError::ValueError("Invalid fixture envelope".to_string()));
                };
                if !vz.is_finite() || !vr.is_finite() || vr < 0.0 {
                    return Err(ScError::ValueError("Invalid fixture envelope".to_string()));
                }
            }
        }
        let mut grip_out = JsonMap::new();
        grip_out.insert(
            "z_mm".to_string(),
            Value::Array(vec![Value::from(a), Value::from(b)]),
        );
        grip_out.insert("inner_radius_mm".to_string(), Value::from(inner));
        grip_out.insert("contact_radius_mm".to_string(), Value::from(contact));
        grip_out.insert("outer_radius_mm".to_string(), Value::from(outer));

        let mut st = JsonMap::new();
        st.insert("sign".to_string(), Value::from(sign));
        st.insert("origin_z_mm".to_string(), Value::from(0.0));
        st.insert("park".to_string(), Value::Array(park));
        st.insert("access_z_mm".to_string(), Value::Array(access));
        st.insert(
            "fixture_polygons_zr_mm".to_string(),
            Value::Array(obstacles),
        );
        st.insert("grip".to_string(), Value::Object(grip_out));
        stages.push(st);
    }

    let g0_hi = stages[0]["grip"]["z_mm"][1].as_f64().unwrap();
    let g1_lo = stages[1]["grip"]["z_mm"][0].as_f64().unwrap();
    if g0_hi + 2.0 * clearance >= g1_lo {
        return Err(ScError::ValueError(
            "Insufficient exposed length / overlap between two retained grips".to_string(),
        ));
    }
    let envelope = machine
        .get("envelope")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("envelope".to_string()))?;
    let max_len = to_f64(
        envelope
            .get("max_turning_length_mm")
            .ok_or_else(|| ScError::KeyError("max_turning_length_mm".to_string()))?,
    )?;
    let max_dia = to_f64(
        envelope
            .get("max_turning_dia_mm")
            .ok_or_else(|| ScError::KeyError("max_turning_dia_mm".to_string()))?,
    )?;
    let max_rpm = envelope
        .get("max_spindle_rpm")
        .cloned()
        .ok_or_else(|| ScError::KeyError("max_spindle_rpm".to_string()))?;
    if shi - slo > max_len || sr * 2.0 > max_dia {
        return Err(ScError::ValueError(
            "Preparation stock exceeds machine envelope".to_string(),
        ));
    }

    let mut out = JsonMap::new();
    out.insert("stock".to_string(), Value::Object(stock));
    out.insert("target".to_string(), Value::Object(target));
    out.insert(
        "setups".to_string(),
        Value::Array(stages.into_iter().map(Value::Object).collect()),
    );
    out.insert("tools".to_string(), Value::Object(tools));
    out.insert("roles".to_string(), Value::Object(roles));
    out.insert("clearance_mm".to_string(), Value::from(clearance));
    out.insert("max_radius_mm".to_string(), Value::from(max_dia / 2.0));
    out.insert("max_rpm".to_string(), max_rpm);
    out.insert("basis".to_string(), Value::from(basis));
    out.insert("source_sha256".to_string(), stage_src.clone());
    out.insert("target_sha256".to_string(), stage_tgt.clone());
    out.insert(
        "setup_sha256".to_string(),
        Value::from(digest(&Value::Object(setup.clone()))),
    );
    out.insert("material".to_string(), Value::from(material));
    Ok(out)
}

// py: lathe_cam/preparation.py::plan @ 5cccbbd6dad8
pub fn plan(contract: &JsonMap<String, Value>) -> ScResult<JsonMap<String, Value>> {
    let c = contract;
    let t = c
        .get("target")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("target".to_string()))?;
    let s = c
        .get("stock")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("stock".to_string()))?;
    let (lo, hi) = pair_f64(
        t.get("axial_extent_mm")
            .ok_or_else(|| ScError::KeyError("axial_extent_mm".to_string()))?,
    )?;
    let (slo, shi) = pair_f64(
        s.get("axial_extent_mm")
            .ok_or_else(|| ScError::KeyError("axial_extent_mm".to_string()))?,
    )?;
    let sr = to_f64(
        s.get("diameter_mm")
            .ok_or_else(|| ScError::KeyError("diameter_mm".to_string()))?,
    )? / 2.0;
    let ro = to_f64(
        t.get("outer_radius_mm")
            .ok_or_else(|| ScError::KeyError("outer_radius_mm".to_string()))?,
    )?;
    let ri = to_f64(
        t.get("bore_radius_mm")
            .ok_or_else(|| ScError::KeyError("bore_radius_mm".to_string()))?,
    )?;
    let clear = to_f64(
        c.get("clearance_mm")
            .ok_or_else(|| ScError::KeyError("clearance_mm".to_string()))?,
    )?;
    let max_rpm = to_f64(
        c.get("max_rpm")
            .ok_or_else(|| ScError::KeyError("max_rpm".to_string()))?,
    )?;
    let material = c
        .get("material")
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("material".to_string()))?;
    let roles_map = c
        .get("roles")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("roles".to_string()))?;
    let tools_map = c
        .get("tools")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("tools".to_string()))?;
    let setups = c
        .get("setups")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("setups".to_string()))?;

    let mut moves: Vec<Value> = Vec::new();
    let levels = |start: f64, end: f64, step: f64| -> ScResult<Vec<f64>> {
        let n = py_ceil((end - start).abs() / step)?.max(1);
        if n > 200 {
            return Err(ScError::ValueError(
                "Preparation pass budget exceeded".to_string(),
            ));
        }
        Ok((1..=n)
            .map(|i| start + (end - start) * (i as f64) / (n as f64))
            .collect())
    };

    for (sid, setup_val) in setups.iter().enumerate() {
        let setup = setup_val
            .as_object()
            .ok_or_else(|| ScError::TypeError("setup must be object".to_string()))?;
        let sign = to_f64(
            setup
                .get("sign")
                .ok_or_else(|| ScError::KeyError("sign".to_string()))?,
        )?;
        let (park0, park1) = pair_f64(
            setup
                .get("park")
                .ok_or_else(|| ScError::KeyError("park".to_string()))?,
        )?;
        let park = [park0, park1];
        let mut pos = park;

        let load_op =
            |role: &str| -> ScResult<(String, &JsonMap<String, Value>, JsonMap<String, Value>)> {
                let tid = roles_map
                    .get(role)
                    .and_then(Value::as_str)
                    .ok_or_else(|| ScError::KeyError(role.to_string()))?
                    .to_string();
                let tool = tools_map
                    .get(&tid)
                    .and_then(Value::as_object)
                    .ok_or_else(|| ScError::KeyError(tid.clone()))?;
                let inv = tool
                    .get("inventory")
                    .and_then(Value::as_object)
                    .ok_or_else(|| ScError::KeyError("inventory".to_string()))?;
                let inv_role = inv
                    .get("role")
                    .and_then(Value::as_str)
                    .ok_or_else(|| ScError::KeyError("role".to_string()))?;
                let dia = if role == "drill" {
                    to_f64(
                        inv.get("drill_dia_mm")
                            .ok_or_else(|| ScError::KeyError("drill_dia_mm".to_string()))?,
                    )?
                } else if role == "bore" {
                    2.0 * ri
                } else {
                    2.0 * sr
                };
                let params = cutting_params(material, inv_role, dia, max_rpm)?;
                Ok((tid, tool, params))
            };

        let mut push_move = |tid: &str,
                             params: &JsonMap<String, Value>,
                             pos: &mut [f64; 2],
                             end_in: [f64; 2],
                             mode: &str| {
            let end = [py_round(end_in[0], 8), py_round(end_in[1], 8)];
            if end == *pos {
                return;
            }
            let mut m = JsonMap::new();
            m.insert("setup".to_string(), Value::from(sid as i64));
            m.insert("tool".to_string(), Value::from(tid));
            m.insert("mode".to_string(), Value::from(mode));
            m.insert(
                "start".to_string(),
                Value::Array(vec![Value::from(pos[0]), Value::from(pos[1])]),
            );
            m.insert(
                "end".to_string(),
                Value::Array(vec![Value::from(end[0]), Value::from(end[1])]),
            );
            m.insert(
                "rpm".to_string(),
                params.get("spindle_rpm").cloned().unwrap_or(Value::Null),
            );
            m.insert(
                "feed_mm_min".to_string(),
                if mode == "feed" {
                    params.get("feed_mm_min").cloned().unwrap_or(Value::Null)
                } else {
                    Value::from(0.0)
                },
            );
            moves.push(Value::Object(m));
            *pos = end;
        };

        // Face each end under its own gripping setup. Finite nose passes overlap.
        {
            let (tid, tool, params) = load_op("face")?;
            let n = to_f64(
                tool.get("radius_mm")
                    .ok_or_else(|| ScError::KeyError("radius_mm".to_string()))?,
            )?;
            let doc = to_f64(
                params
                    .get("doc_mm")
                    .ok_or_else(|| ScError::KeyError("doc_mm".to_string()))?,
            )?;
            let front = if sid == 0 { hi } else { lo };
            let raw = if sid == 0 { shi } else { slo };
            for z in levels(raw, front, n.min(doc))? {
                push_move(&tid, &params, &mut pos, [park[0], sr + n + clear], "rapid");
                push_move(
                    &tid,
                    &params,
                    &mut pos,
                    [z + sign * n, sr + n + clear],
                    "rapid",
                );
                push_move(&tid, &params, &mut pos, [z + sign * n, 0.0], "feed");
                push_move(&tid, &params, &mut pos, [park[0], 0.0], "rapid");
                push_move(&tid, &params, &mut pos, park, "rapid");
            }
        }

        // OD from each exposed end, overlapping in the middle; never cut grip.
        {
            let (tid, tool, params) = load_op("od")?;
            let n = to_f64(
                tool.get("radius_mm")
                    .ok_or_else(|| ScError::KeyError("radius_mm".to_string()))?,
            )?;
            let doc = to_f64(
                params
                    .get("doc_mm")
                    .ok_or_else(|| ScError::KeyError("doc_mm".to_string()))?,
            )?;
            let (gz0, gz1) = pair_f64(
                setup
                    .get("grip")
                    .and_then(Value::as_object)
                    .and_then(|g| g.get("z_mm"))
                    .ok_or_else(|| ScError::KeyError("z_mm".to_string()))?,
            )?;
            // Keep a positive numerical margin beyond the declared jaw clearance;
            // a nominal tangent can round into the protected fixture envelope.
            let stop = if sid == 0 {
                gz1 + clear + n + 1e-4
            } else {
                gz0 - clear - n - 1e-4
            };
            let entry = (if sid == 0 { shi } else { slo }) + sign * (n + clear);
            for r in levels(sr, ro, n.min(doc))? {
                push_move(&tid, &params, &mut pos, [entry, park[1]], "rapid");
                push_move(&tid, &params, &mut pos, [entry, r + n], "rapid");
                // The finite nose rounds the axial stopping shoulder. A radial
                // withdrawal crosses that shoulder, so it is a cutting feed, not G0.
                push_move(&tid, &params, &mut pos, [stop, r + n], "feed");
                push_move(&tid, &params, &mut pos, [stop, park[1]], "feed");
                push_move(&tid, &params, &mut pos, park, "rapid");
            }
        }

        if sid == 0 && ri != 0.0 {
            let pilot: f64;
            {
                let (tid, tool, params) = load_op("drill")?;
                let tip = to_f64(
                    tool.get("tip_length_mm")
                        .ok_or_else(|| ScError::KeyError("tip_length_mm".to_string()))?,
                )?;
                pilot = to_f64(
                    tool.get("inventory")
                        .and_then(Value::as_object)
                        .and_then(|i| i.get("drill_dia_mm"))
                        .ok_or_else(|| ScError::KeyError("drill_dia_mm".to_string()))?,
                )? / 2.0;
                push_move(&tid, &params, &mut pos, [park[0], 0.0], "rapid");
                push_move(&tid, &params, &mut pos, [hi + clear, 0.0], "rapid");
                push_move(&tid, &params, &mut pos, [slo - tip - clear, 0.0], "feed");
                push_move(&tid, &params, &mut pos, [park[0], 0.0], "rapid");
                push_move(&tid, &params, &mut pos, park, "rapid");
            }
            {
                let (tid, tool, params) = load_op("bore")?;
                let n = to_f64(
                    tool.get("radius_mm")
                        .ok_or_else(|| ScError::KeyError("radius_mm".to_string()))?,
                )?;
                let doc = to_f64(
                    params
                        .get("doc_mm")
                        .ok_or_else(|| ScError::KeyError("doc_mm".to_string()))?,
                )?;
                for r in levels(pilot, ri, n.min(doc))? {
                    push_move(
                        &tid,
                        &params,
                        &mut pos,
                        [park[0], pilot - n - clear],
                        "rapid",
                    );
                    push_move(
                        &tid,
                        &params,
                        &mut pos,
                        [hi + n + clear, pilot - n - clear],
                        "rapid",
                    );
                    push_move(&tid, &params, &mut pos, [hi + n + clear, r - n], "feed");
                    push_move(&tid, &params, &mut pos, [slo - n - clear, r - n], "feed");
                    push_move(
                        &tid,
                        &params,
                        &mut pos,
                        [slo - n - clear, pilot - n - clear],
                        "rapid",
                    );
                    push_move(
                        &tid,
                        &params,
                        &mut pos,
                        [park[0], pilot - n - clear],
                        "rapid",
                    );
                    push_move(&tid, &params, &mut pos, park, "rapid");
                }
            }
        }
    }

    let mut out = JsonMap::new();
    out.insert(
        "schema_version".to_string(),
        Value::from("preparation-ir/v1"),
    );
    out.insert(
        "coordinate_reference".to_string(),
        Value::from("nose_center_radius_ZR; drill_tip"),
    );
    out.insert("moves".to_string(), Value::Array(moves));
    out.insert("tools".to_string(), Value::Object(tools_map.clone()));
    out.insert(
        "contract_sha256".to_string(),
        Value::from(digest(&Value::Object(c.clone()))),
    );
    Ok(out)
}

// py: lathe_cam/preparation.py::execute_preparation @ 93742170e199
pub fn execute_preparation(
    geometry: &StepGeometry,
    stage: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    setup_input: Option<&JsonMap<String, Value>>,
    material: &str,
    emit_nc: bool,
    mut progress: Option<&mut dyn FnMut(&str)>,
) -> JsonMap<String, Value> {
    let mut result = JsonMap::new();
    result.insert("schema_version".to_string(), Value::from(VERSION));
    result.insert(
        "label".to_string(),
        Value::from("Preparation only \u{2014} threads unfinished"),
    );
    result.insert(
        "strategy".to_string(),
        Value::from("pre_cut_blank_two_grips"),
    );
    result.insert(
        "strategy_label".to_string(),
        Value::from("Pre-cut blank teaching strategy \u{2014} two setups with manual regrip"),
    );
    result.insert("bar_work_strategy_verified".to_string(), Value::Bool(false));
    result.insert("status".to_string(), Value::from("blocked"));
    result.insert("simulation_eligible".to_string(), Value::Bool(false));
    result.insert("teaching_nc_eligible".to_string(), Value::Bool(false));
    result.insert("physical_machine_ready".to_string(), Value::Bool(false));
    result.insert("complete_part_verified".to_string(), Value::Bool(false));
    result.insert("operator_confirmed".to_string(), Value::Bool(false));
    result.insert(
        "missing_implementation".to_string(),
        Value::Array(Vec::new()),
    );
    result.insert("missing_inputs".to_string(), Value::Array(Vec::new()));
    result.insert("issues".to_string(), Value::Array(Vec::new()));
    result.insert(
        "remaining_operations".to_string(),
        stage
            .get("remaining_operations")
            .cloned()
            .unwrap_or_else(|| Value::Array(Vec::new())),
    );

    if stage.get("status").and_then(Value::as_str) != Some("geometry_verified") {
        result["issues"]
            .as_array_mut()
            .unwrap()
            .push(Value::from("Intermediate geometry must pass first"));
        return result;
    }

    let empty = JsonMap::new();
    let stage_target = stage
        .get("target")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let stage_stock = stage
        .get("stock")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let stage_axis = stage
        .get("axis")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let setup_in = setup_input.unwrap_or(&empty);
    let tool_config = setup_in
        .get("tool_configuration")
        .and_then(Value::as_object);

    result.insert(
        "target_sha256".to_string(),
        stage.get("target_sha256").cloned().unwrap_or(Value::Null),
    );
    result.insert(
        "source_sha256".to_string(),
        stage.get("source_sha256").cloned().unwrap_or(Value::Null),
    );
    let mut axis_out = JsonMap::new();
    axis_out.insert(
        "origin".to_string(),
        stage_axis.get("origin").cloned().unwrap_or(Value::Null),
    );
    axis_out.insert(
        "direction".to_string(),
        stage_axis.get("direction").cloned().unwrap_or(Value::Null),
    );
    result.insert("axis".to_string(), Value::Object(axis_out));
    result.insert(
        "stock_sha256".to_string(),
        Value::from(digest(&Value::Object(stage_stock.clone()))),
    );

    match select_tools(machine, material, stage_target, tool_config) {
        Ok(candidates) => {
            let explanations: Vec<Value> = candidates
                .values()
                .map(|v| {
                    v.as_object()
                        .and_then(|m| m.get("_suitability"))
                        .cloned()
                        .unwrap_or(Value::Null)
                })
                .collect();
            let inv_sha = digest(&Value::Object(candidates.clone()));
            result.insert(
                "inventory_candidates".to_string(),
                Value::Object(candidates),
            );
            result.insert("tool_explanations".to_string(), Value::Array(explanations));
            result.insert("inventory_sha256".to_string(), Value::from(inv_sha));
        }
        Err(exc) => {
            result["issues"]
                .as_array_mut()
                .unwrap()
                .push(Value::from(exc.to_string()));
            let expl = _preparation_explanations(machine, material, stage_target, tool_config);
            let all_after = !expl.is_empty()
                && expl.iter().all(|item| {
                    item.get("status").and_then(Value::as_str)
                        == Some("compatible_after_configuration")
                });
            result.insert(
                "tool_explanations".to_string(),
                Value::Array(expl.into_iter().map(Value::Object).collect()),
            );
            if all_after {
                result.insert(
                    "missing_inputs".to_string(),
                    Value::Array(vec![Value::from("tool_configuration")]),
                );
                result.insert("status".to_string(), Value::from("setup_required"));
            } else {
                result.insert(
                    "missing_inputs".to_string(),
                    Value::Array(vec![Value::from("compatible_preparation_inventory_tools")]),
                );
            }
            return result;
        }
    }

    let proposal = setup_in
        .get("preparation")
        .filter(|v| value_is_truthy(v))
        .and_then(Value::as_object);
    let Some(proposal) = proposal else {
        let mut missing = vec![
            Value::from("preparation_stock_and_two_grips"),
            Value::from("installed_tool_envelopes_and_access_limits"),
        ];
        if !stage_axis
            .get("orientation_confirmed")
            .is_some_and(value_is_truthy)
        {
            missing.push(Value::from("spindle_axis_orientation_confirmation"));
        }
        result.insert("missing_inputs".to_string(), Value::Array(missing));
        result.insert("status".to_string(), Value::from("setup_required"));
        let minimum = setup_in
            .get("minimum_grip_mm")
            .filter(|v| value_is_truthy(v))
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        let t_ext = stage_target
            .get("axial_extent_mm")
            .and_then(Value::as_array);
        let s_ext = stage_stock.get("axial_extent_mm").and_then(Value::as_array);
        if let (Some(te), Some(se)) = (t_ext, s_ext) {
            if te.len() >= 2 && se.len() >= 2 {
                let t0 = te[0].as_f64().unwrap_or(0.0);
                let t1 = te[1].as_f64().unwrap_or(0.0);
                let s0 = se[0].as_f64().unwrap_or(0.0);
                let available = t1 - s0;
                let target_length = t1 - t0;
                if minimum > 0.0 && (2.0 * minimum >= available || minimum >= target_length) {
                    result.insert(
                        "strategy_limitations".to_string(),
                        Value::Array(vec![Value::from(
                            "Existing minimum grip leaves insufficient exposed material for this two-setup strategy, even before adding cutter clearance. Different verified workholding or a different preparation strategy is required; synthetic test grips do not replace these settings.",
                        )]),
                    );
                }
            }
        }
        return result;
    };

    result.insert(
        "basis".to_string(),
        proposal.get("basis").cloned().unwrap_or(Value::Null),
    );
    result.insert(
        "assumptions".to_string(),
        proposal
            .get("assumptions")
            .cloned()
            .unwrap_or_else(|| Value::Array(Vec::new())),
    );
    if proposal.get("basis").and_then(Value::as_str) == Some("synthetic") {
        result.insert(
            "missing_inputs".to_string(),
            Value::Array(vec![Value::from(
                "operator_stock_axis_workholding_access_and_installed_tool_confirmation",
            )]),
        );
    }

    let step_res: ScResult<()> = (|| {
        if let Some(inv) = proposal.get("invalid_input").filter(|v| value_is_truthy(v)) {
            let msg = inv
                .as_str()
                .map(ToString::to_string)
                .unwrap_or_else(|| inv.to_string());
            return Err(ScError::ValueError(format!(
                "Invalid preparation contract: {msg}"
            )));
        }
        if geometry.source_sha256.as_deref() != stage.get("source_sha256").and_then(Value::as_str) {
            return Err(ScError::ValueError(
                "STEP differs from the preparation source".to_string(),
            ));
        }
        if let Some(bindings) = proposal.get("input_bindings").and_then(Value::as_object) {
            for (field, value) in bindings {
                let current = setup_in.get(field).unwrap_or(&Value::Null);
                if !py_val_eq(current, value) {
                    return Err(ScError::ValueError(format!(
                        "Teaching proposal is stale: recalculate after changing {field}"
                    )));
                }
            }
        }
        let confirmed_minimum = restriction(setup_in)?;
        let prop_grip = match proposal.get("minimum_grip_mm") {
            Some(v) => to_f64(v)?,
            None => 0.0,
        };
        if let Some(cm) = confirmed_minimum {
            if prop_grip < cm {
                return Err(ScError::ValueError(
                    "Preparation grip cannot reduce a confirmed minimum restriction".to_string(),
                ));
            }
        }
        let existing_min = match setup_in.get("minimum_grip_mm") {
            Some(v) => to_f64(v)?,
            None => 0.0,
        };
        if proposal.get("basis").and_then(Value::as_str) == Some("operator")
            && prop_grip < existing_min
        {
            return Err(ScError::ValueError(
                "Preparation grip cannot reduce the existing operator minimum".to_string(),
            ));
        }
        let c = match contract_for(stage, proposal, machine, material) {
            Ok(c) => c,
            Err(exc) => {
                result["missing_inputs"]
                    .as_array_mut()
                    .unwrap()
                    .push(Value::from(
                        "valid_preparation_setup_and_tool_envelope_contract",
                    ));
                return Err(ScError::ValueError(exc.message().to_string()));
            }
        };
        result.insert(
            "operator_confirmed".to_string(),
            Value::Bool(proposal.get("basis").and_then(Value::as_str) == Some("operator")),
        );
        result.insert("contract".to_string(), Value::Object(c.clone()));

        // Recheck original containment from actual STEP, independently of status flags.
        let origin_v = vec3_f64(
            stage_axis
                .get("origin")
                .ok_or_else(|| ScError::KeyError("origin".to_string()))?,
        )?;
        let dir_v = vec3_f64(
            stage_axis
                .get("direction")
                .ok_or_else(|| ScError::KeyError("direction".to_string()))?,
        )?;
        let original = _frame_shape(geometry, &origin_v, &dir_v)?;
        let ct_target = c
            .get("target")
            .and_then(Value::as_object)
            .ok_or_else(|| ScError::KeyError("target".to_string()))?;
        let (low, high) = pair_f64(
            ct_target
                .get("axial_extent_mm")
                .ok_or_else(|| ScError::KeyError("axial_extent_mm".to_string()))?,
        )?;
        let outer_r = to_f64(
            ct_target
                .get("outer_radius_mm")
                .ok_or_else(|| ScError::KeyError("outer_radius_mm".to_string()))?,
        )?;
        let bore_r = to_f64(
            ct_target
                .get("bore_radius_mm")
                .ok_or_else(|| ScError::KeyError("bore_radius_mm".to_string()))?,
        )?;
        let mut target_shape = _cylinder(outer_r, low, high)?;
        if bore_r != 0.0 {
            let bore_cyl = _cylinder(bore_r, low - 1.0, high + 1.0)?;
            target_shape = _cut(&target_shape, &bore_cyl)?;
        }
        let missing = _volume(&_cut(&original, &target_shape)?)?;
        if missing > EMPTY_MM3 {
            return Err(ScError::ValueError(
                "Preparation target removes original STEP / thread material".to_string(),
            ));
        }
        let mut orig_cont = JsonMap::new();
        orig_cont.insert("ok".to_string(), Value::Bool(true));
        orig_cont.insert("missing_mm3".to_string(), Value::from(missing));
        orig_cont.insert(
            "basis".to_string(),
            Value::from("Original STEP <= target; every ordered cutter state must retain target."),
        );
        result.insert("original_containment".to_string(), Value::Object(orig_cont));

        let mut ir = plan(&c)?;
        ir.insert(
            "verification_status".to_string(),
            Value::from("candidate_only"),
        );
        result.insert("ir".to_string(), Value::Object(ir.clone()));

        let verification = match progress.as_deref_mut() {
            Some(cb) => replay(&ir, &c, Some(&mut |msg: &str| cb(msg)))?,
            None => replay(&ir, &c, None)?,
        };
        result.insert("replay".to_string(), Value::Object(verification.clone()));
        if !verification.get("ok").is_some_and(value_is_truthy) {
            if let Some(v_issues) = verification.get("issues").and_then(Value::as_array) {
                result["issues"]
                    .as_array_mut()
                    .unwrap()
                    .extend(v_issues.iter().cloned());
            }
            return Ok(());
        }
        result.insert("status".to_string(), Value::from("simulation_verified"));
        result.insert("simulation_eligible".to_string(), Value::Bool(true));
        ir.insert(
            "verification_status".to_string(),
            Value::from("verified_preparation_only"),
        );
        result.insert("ir".to_string(), Value::Object(ir.clone()));
        let final_vol = to_f64(
            verification
                .get("final_volume_mm3")
                .ok_or_else(|| ScError::KeyError("final_volume_mm3".to_string()))?,
        )?;
        result.insert(
            "remaining_material_mm3".to_string(),
            Value::from(final_vol - _volume(&original)?),
        );
        result.insert(
            "original_faces_finished".to_string(),
            Value::Array(Vec::new()),
        );
        let mut checks = JsonMap::new();
        for name in [
            "ordered_removal",
            "original_and_thread_material_retained",
            "rapid_and_cutting_access",
            "retained_grip_each_setup",
            "preparation_target_agreement",
        ] {
            let mut ok_m = JsonMap::new();
            ok_m.insert("ok".to_string(), Value::Bool(true));
            checks.insert(name.to_string(), Value::Object(ok_m));
        }
        result.insert("checks".to_string(), Value::Object(checks));

        if emit_nc {
            let nc = post(&ir, &c)?;
            let ir_tools = ir
                .get("tools")
                .and_then(Value::as_object)
                .ok_or_else(|| ScError::KeyError("tools".to_string()))?;
            let reconstructed = reconstruct(&nc, &c, ir_tools)?;
            let nc_replay = match progress.as_deref_mut() {
                Some(cb) => replay(
                    &reconstructed,
                    &c,
                    Some(&mut |msg: &str| cb(&format!("Reconstructed NC: {msg}"))),
                )?,
                None => replay(&reconstructed, &c, None)?,
            };
            let agrees = agreement(&ir, &reconstructed);
            // Both streams must pass the independent stock checker, not merely
            // compare coordinates or a copy of the declared target.
            let nc_hist = nc_replay
                .get("history")
                .and_then(Value::as_array)
                .ok_or_else(|| ScError::KeyError("history".to_string()))?;
            let ver_hist = verification
                .get("history")
                .and_then(Value::as_array)
                .ok_or_else(|| ScError::KeyError("history".to_string()))?;
            let matches = nc_hist.len() == ver_hist.len()
                && nc_hist.iter().zip(ver_hist.iter()).all(|(a, b)| {
                    let av = a
                        .as_object()
                        .and_then(|m| m.get("stock_volume_mm3"))
                        .and_then(Value::as_f64);
                    let bv = b
                        .as_object()
                        .and_then(|m| m.get("stock_volume_mm3"))
                        .and_then(Value::as_f64);
                    match (av, bv) {
                        (Some(x), Some(y)) => (x - y).abs() < 1e-5,
                        _ => false,
                    }
                });
            let nc_replay_ok = nc_replay.get("ok").is_some_and(value_is_truthy);
            let nc_ok = agrees && matches && nc_replay_ok;
            let mut nc_ver = JsonMap::new();
            nc_ver.insert("ok".to_string(), Value::Bool(nc_ok));
            nc_ver.insert("ir_agreement".to_string(), Value::Bool(agrees));
            nc_ver.insert("replay_agreement".to_string(), Value::Bool(matches));
            nc_ver.insert("replay_ok".to_string(), Value::Bool(nc_replay_ok));
            nc_ver.insert(
                "issues".to_string(),
                nc_replay
                    .get("issues")
                    .cloned()
                    .unwrap_or_else(|| Value::Array(Vec::new())),
            );
            nc_ver.insert(
                "dialect".to_string(),
                Value::from("explicit_two_setup_preparation_G98_nose_center"),
            );
            nc_ver.insert("controller_confirmed".to_string(), Value::Bool(false));
            result.insert("nc_verification".to_string(), Value::Object(nc_ver));
            if nc_ok {
                result.insert("status".to_string(), Value::from("teaching_nc_verified"));
                result.insert("teaching_nc_eligible".to_string(), Value::Bool(true));
                let sha = py_sha256_hex(nc.as_bytes());
                result.insert("nc".to_string(), Value::from(nc));
                result.insert("nc_sha256".to_string(), Value::from(sha));
            } else {
                result["issues"]
                    .as_array_mut()
                    .unwrap()
                    .push(Value::from("Independent NC reconstruction / replay failed"));
            }
        }
        Ok(())
    })();

    if let Err(exc) = step_res {
        result["issues"]
            .as_array_mut()
            .unwrap()
            .push(Value::from(exc.to_string()));
    }
    if let Some(ir_val) = result.get("ir").filter(|v| value_is_truthy(v)).cloned() {
        result.insert("ir_sha256".to_string(), Value::from(digest(&ir_val)));
    }
    result
}
