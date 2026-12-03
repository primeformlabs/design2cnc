//! Axisymmetric RZ stock simulation for lathe toolpath verification.
//!
//! Supported scope (explicit):
//! - Revolved interval stock: OD outer radius and optional ID void per Z span.
//! - Cutting roles: face (Z trim), OD path with Z-interpolated diameter (tapers/chamfers),
//!   bore/drill (ID growth), groove_external / partoff (local OD reduction).
//! - Non-cutting phases leave stock unchanged.

use sc_py::{
    py_ceil, py_round, py_sorted_by_key, IndexMap, IndexSet, JsonMap, PyFloat, ScError, ScResult,
    Value,
};

use crate::teaching_replay::replay;
use crate::tool_conventions::blade_cutting_width;

fn value_truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().is_some_and(|x| x != 0.0),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    }
}

fn parse_float(v: &Value) -> ScResult<f64> {
    if let Some(f) = v.as_f64() {
        return Ok(f);
    }
    if let Some(i) = v.as_i64() {
        return Ok(i as f64);
    }
    if let Some(u) = v.as_u64() {
        return Ok(u as f64);
    }
    if let Some(s) = v.as_str() {
        return s
            .trim()
            .parse::<f64>()
            .map_err(|_| ScError::ValueError(format!("could not convert string to float: '{s}'")));
    }
    Err(ScError::TypeError(format!(
        "float() argument must be numeric, not '{v}'"
    )))
}

fn iv_f64(iv: &JsonMap<String, Value>, key: &str) -> f64 {
    iv.get(key).and_then(|v| parse_float(v).ok()).unwrap_or(0.0)
}

fn extract_intervals(stock: &JsonMap<String, Value>) -> Vec<JsonMap<String, Value>> {
    stock
        .get("intervals")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default()
}

fn sorted_pair(a: f64, b: f64) -> (f64, f64) {
    if a <= b {
        (a, b)
    } else {
        (b, a)
    }
}

// py: lathe_cam/stock_model.py::replay_toolpath_stock @ 42b98712c1c2
pub fn replay_toolpath_stock(
    toolpath_ir: &mut JsonMap<String, Value>,
    process_plan: &JsonMap<String, Value>,
) -> JsonMap<String, Value> {
    if process_plan
        .get("cutting_replay_contract")
        .and_then(Value::as_str)
        == Some("stepsorter_g71_axial_v1")
    {
        match replay(toolpath_ir, process_plan) {
            Ok(res) => return res,
            Err(exc) => {
                toolpath_ir.insert("stock_states".to_string(), Value::Object(JsonMap::new()));
                let msg = match exc {
                    ScError::ValueError(m)
                    | ScError::KeyError(m)
                    | ScError::TypeError(m)
                    | ScError::RuntimeError(m)
                    | ScError::OverflowError(m) => m,
                    other => other.to_string(),
                };
                let mut iss = JsonMap::new();
                iss.insert("code".to_string(), Value::from("stock_replay_unresolved"));
                iss.insert("severity".to_string(), Value::from("error"));
                iss.insert("explanation".to_string(), Value::from(msg));
                let mut result = JsonMap::new();
                result.insert("status".to_string(), Value::from("unresolved"));
                result.insert("ok".to_string(), Value::from(false));
                result.insert("issues".to_string(), Value::Array(vec![Value::Object(iss)]));
                toolpath_ir.insert("stock_replay".to_string(), Value::Object(result.clone()));
                return result;
            }
        }
    }

    let empty_map = JsonMap::new();
    let blank = process_plan
        .get("stock")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let required = ["diameter_mm", "z_blank_min_mm", "z_blank_max_mm"];
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    if required
        .iter()
        .any(|k| blank.get(*k).is_none_or(Value::is_null))
    {
        toolpath_ir.insert("stock_states".to_string(), Value::Object(JsonMap::new()));
        let mut iss = JsonMap::new();
        iss.insert("code".to_string(), Value::from("initial_stock_unresolved"));
        iss.insert("severity".to_string(), Value::from("error"));
        iss.insert(
            "explanation".to_string(),
            Value::from("Explicit initial stock dimensions/coordinates missing."),
        );
        let mut result = JsonMap::new();
        result.insert("status".to_string(), Value::from("unresolved"));
        result.insert("ok".to_string(), Value::from(false));
        result.insert("issues".to_string(), Value::Array(vec![Value::Object(iss)]));
        toolpath_ir.insert("stock_replay".to_string(), Value::Object(result.clone()));
        return result;
    }

    let dia = parse_float(&blank["diameter_mm"]).unwrap_or(0.0);
    let z_min = parse_float(&blank["z_blank_min_mm"]).unwrap_or(0.0);
    let z_max = parse_float(&blank["z_blank_max_mm"]).unwrap_or(0.0);
    let mut current = initial_bar_stock("S0", dia, z_min, z_max);
    let mut states = JsonMap::new();
    states.insert("S0".to_string(), Value::Object(current.clone()));

    let mut ops: IndexMap<String, &JsonMap<String, Value>> = IndexMap::new();
    if let Some(plan_ops) = process_plan.get("operations").and_then(Value::as_array) {
        for op_val in plan_ops {
            if let Some(op) = op_val.as_object() {
                if let Some(oid) = op.get("op_id").and_then(Value::as_str) {
                    ops.insert(oid.to_string(), op);
                }
            }
        }
    }

    // Track pass_groups by op_id with indices into a working vec so updates write back cleanly.
    let mut groups_vec: Vec<Value> = toolpath_ir
        .get("pass_groups")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    let mut group_idx_by_op: IndexMap<String, usize> = IndexMap::new();
    for (idx, g_val) in groups_vec.iter_mut().enumerate() {
        if let Some(g) = g_val.as_object_mut() {
            for key in [
                "stock_before_id",
                "stock_after_id",
                "_stock_before_obj",
                "_stock_after_obj",
            ] {
                g.shift_remove(key);
            }
            if let Some(oid) = g.get("op_id").and_then(Value::as_str) {
                group_idx_by_op.insert(oid.to_string(), idx);
            }
        }
    }

    let mut moves_vec: Vec<Value> = toolpath_ir
        .get("moves")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();

    let mut previous: Option<(f64, f64)> = None;
    let mut known = true;
    let mut seen: IndexSet<String> = IndexSet::new();

    for (index, move_val) in moves_vec.iter_mut().enumerate() {
        let Some(mv) = move_val.as_object_mut() else {
            continue;
        };
        let move_id = format!("M{}", index + 1);
        mv.insert("move_id".to_string(), Value::from(move_id.clone()));
        mv.shift_remove("stock_sweep");
        let cur_sid = current
            .get("stock_id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        mv.insert("stock_before_id".to_string(), Value::from(cur_sid.clone()));
        let op_id_val = mv.get("op_id").cloned().unwrap_or(Value::Null);
        let op_id_str = op_id_val.as_str().map(ToString::to_string);
        let group_idx = op_id_str
            .as_deref()
            .and_then(|oid| group_idx_by_op.get(oid).copied());
        let op = op_id_str.as_deref().and_then(|oid| ops.get(oid).copied());

        if let (Some(g_idx), Some(oid)) = (group_idx, op_id_str.as_ref()) {
            if !seen.contains(oid) {
                if let Some(g) = groups_vec[g_idx].as_object_mut() {
                    g.insert("stock_before_id".to_string(), Value::from(cur_sid.clone()));
                }
                seen.insert(oid.clone());
            }
        }

        let push_unresolved =
            |known_flag: &mut bool, issues_vec: &mut Vec<JsonMap<String, Value>>, reason: &str| {
                *known_flag = false;
                let mut iss = JsonMap::new();
                iss.insert("code".to_string(), Value::from("stock_sweep_unresolved"));
                iss.insert("severity".to_string(), Value::from("error"));
                iss.insert("operation".to_string(), op_id_val.clone());
                iss.insert("move_id".to_string(), Value::from(move_id.clone()));
                iss.insert("explanation".to_string(), Value::from(reason));
                issues_vec.push(iss);
            };

        let end_res: Option<(f64, f64)> = (|| {
            let x = parse_float(mv.get("x_mm")?).ok()?;
            let z = parse_float(mv.get("z_mm")?).ok()?;
            if x.is_finite() && z.is_finite() {
                Some((x, z))
            } else {
                None
            }
        })();
        let Some(end) = end_res else {
            push_unresolved(&mut known, &mut issues, "Invalid motion coordinates.");
            previous = None;
            mv.insert(
                "stock_after_id".to_string(),
                current.get("stock_id").cloned().unwrap_or(Value::Null),
            );
            continue;
        };

        let kind = mv
            .get("move_type")
            .and_then(Value::as_str)
            .map(ToString::to_string);
        let has_op = op.is_some_and(|o| !o.is_empty());
        let has_group = group_idx
            .and_then(|i| groups_vec[i].as_object())
            .is_some_and(|g| !g.is_empty());
        if !has_op || !has_group {
            push_unresolved(
                &mut known,
                &mut issues,
                "Motion has no matching operation/pass-group identity.",
            );
        }

        if kind.as_deref() != Some("rapid") {
            let asm = op
                .and_then(|o| o.get("assembly"))
                .and_then(Value::as_object)
                .unwrap_or(&empty_map);
            let role = asm.get("role").and_then(Value::as_str);
            let sid = format!("S{}", index + 1);
            current = clone_stock(&current, &sid);
            if kind.as_deref() != Some("linear") {
                let kind_disp = kind.as_deref().unwrap_or("None");
                push_unresolved(
                    &mut known,
                    &mut issues,
                    &format!("{kind_disp} execution has no implemented cutting sweep."),
                );
            } else if previous.is_none() || asm.is_empty() {
                push_unresolved(
                    &mut known,
                    &mut issues,
                    "Cut start or cutting assembly is missing.",
                );
            } else {
                let (mut x0, z0) = previous.unwrap();
                let (mut x1, z1) = end;
                let mut reference = asm
                    .get("ir_reference")
                    .filter(|v| value_truthy(v))
                    .or_else(|| asm.get("z_program_reference").filter(|v| value_truthy(v)))
                    .and_then(Value::as_str);
                // Generation declares its IR frame independently of physical shop offsets.
                if reference.is_none() {
                    reference = Some(
                        if mv.get("coordinate_frame").and_then(Value::as_str)
                            == Some("compensated_tool_reference")
                        {
                            "nose_centre"
                        } else {
                            "contour"
                        },
                    );
                    known = false;
                    let mut iss = JsonMap::new();
                    iss.insert("code".to_string(), Value::from("tool_reference_assumed"));
                    iss.insert("severity".to_string(), Value::from("error"));
                    iss.insert("operation".to_string(), op_id_val.clone());
                    iss.insert(
                        "explanation".to_string(),
                        Value::from(
                            "Cutting reference is an IR teaching assumption, not declared assembly data.",
                        ),
                    );
                    issues.push(iss);
                }
                let ref_str = reference.unwrap_or("");
                let mut sweep: Option<(&str, f64, f64, f64, f64)> = None;
                match role {
                    Some(r @ ("od_rough" | "od_profile" | "od_finish" | "bore")) => {
                        if (z1 - z0).abs() < 1e-9 || (x1 - x0).abs() > 1e-9 {
                            push_unresolved(
                                &mut known,
                                &mut issues,
                                "Non-axial insert sweep is not implemented.",
                            );
                        } else if ref_str == "nose_centre" && r.starts_with("od") {
                            let radius = asm
                                .get("nose_radius_mm")
                                .filter(|v| !v.is_null())
                                .and_then(|v| parse_float(v).ok());
                            if radius.is_none_or(|rv| rv <= 0.0) {
                                push_unresolved(&mut known, &mut issues, "Nose radius is unknown.");
                            } else {
                                let rv = radius.unwrap();
                                x0 -= 2.0 * rv;
                                x1 -= 2.0 * rv;
                                sweep = Some((r, x0, z0, x1, z1));
                                // Interior axial cylinder is known; rounded endpoints are not.
                                push_unresolved(
                                    &mut known,
                                    &mut issues,
                                    "Axial nose sweep interior reconstructed; nose end caps and holder accessibility remain unresolved.",
                                );
                            }
                        } else if matches!(ref_str, "contour" | "sharp_tip" | "theoretical_tip") {
                            sweep = Some((r, x0, z0, x1, z1));
                        } else {
                            push_unresolved(
                                &mut known,
                                &mut issues,
                                "Unsupported OD/ID cutting-reference mapping.",
                            );
                        }
                    }
                    Some("drill") => {
                        let dia_opt = asm
                            .get("drill_dia_mm")
                            .filter(|v| !v.is_null())
                            .and_then(|v| parse_float(v).ok());
                        if dia_opt.is_none_or(|d| d <= 0.0) || x0 != 0.0 || x1 != 0.0 {
                            push_unresolved(
                                &mut known,
                                &mut issues,
                                "Drill diameter or axial trajectory is invalid.",
                            );
                        } else {
                            let d = dia_opt.unwrap();
                            sweep = Some(("drill", d, z0, d, z1));
                            if !asm.get("flat_tip").map(value_truthy).unwrap_or(false) {
                                push_unresolved(
                                    &mut known,
                                    &mut issues,
                                    "Drill cylinder reconstructed; drill-point geometry is unverified.",
                                );
                            }
                        }
                    }
                    Some("face") => {
                        let ivs = extract_intervals(&current);
                        let before_od = ivs
                            .iter()
                            .map(|iv| 2.0 * iv_f64(iv, "od_radius_mm"))
                            .reduce(f64::max)
                            .unwrap_or(0.0);
                        if (z0 - z1).abs() < 1e-9
                            && x0.max(x1) >= before_od
                            && x0.min(x1) <= 0.0
                            && ref_str == "contour"
                        {
                            sweep = Some(("face", x0, z0, x1, z1));
                        } else {
                            push_unresolved(
                                &mut known,
                                &mut issues,
                                "Full constant-Z face cutting sweep not established.",
                            );
                        }
                    }
                    Some(r @ ("partoff" | "groove_external")) => {
                        let width = blade_cutting_width(asm).ok();
                        if asm.get("tip_radius_mm").map(value_truthy).unwrap_or(false) {
                            push_unresolved(
                                &mut known,
                                &mut issues,
                                "Rectangular blade sweep is diagnostic; rounded blade corners are not implemented.",
                            );
                        }
                        if width.is_none_or(|w| w <= 0.0) || (z0 - z1).abs() > 1e-9 {
                            push_unresolved(
                                &mut known,
                                &mut issues,
                                "Insert width or radial plunge geometry is invalid.",
                            );
                        } else if ref_str == "insert_centerline" {
                            let w = width.unwrap();
                            sweep = Some((r, x1, z1 - w / 2.0, x1, z1 + w / 2.0));
                        } else if ref_str == "free_side_edge" {
                            let w = width.unwrap();
                            sweep = Some((r, x1, z1 - w, x1, z1));
                        } else {
                            push_unresolved(
                                &mut known,
                                &mut issues,
                                "Parting/grooving Z reference is unknown.",
                            );
                        }
                    }
                    other => {
                        let role_disp = other.unwrap_or("None");
                        push_unresolved(
                            &mut known,
                            &mut issues,
                            &format!("No cutting sweep for role {role_disp}."),
                        );
                    }
                }
                if let Some((sw_role, a, za, b, zb)) = sweep {
                    current = apply_cutting_sweep(&current, &sid, "cutting", sw_role, a, za, b, zb);
                    let mut sw_map = JsonMap::new();
                    sw_map.insert("role".to_string(), Value::from(sw_role));
                    sw_map.insert("x0_dia".to_string(), Value::from(a));
                    sw_map.insert("z0".to_string(), Value::from(za));
                    sw_map.insert("x1_dia".to_string(), Value::from(b));
                    sw_map.insert("z1".to_string(), Value::from(zb));
                    mv.insert("stock_sweep".to_string(), Value::Object(sw_map));
                }
            }
            current.insert(
                "verification_status".to_string(),
                Value::from(if known { "known" } else { "unresolved" }),
            );
            states.insert(sid, Value::Object(current.clone()));
        }

        let after_sid = current.get("stock_id").cloned().unwrap_or(Value::Null);
        mv.insert("stock_after_id".to_string(), after_sid.clone());
        if let Some(g_idx) = group_idx {
            if let Some(g) = groups_vec[g_idx].as_object_mut() {
                g.insert("stock_after_id".to_string(), after_sid);
            }
        }
        previous = Some(end);
        if matches!(kind.as_deref(), Some("g71" | "g70")) {
            previous = None; // cycle return position is not independently established
        }
    }

    let final_sid = current.get("stock_id").cloned().unwrap_or(Value::Null);
    for (op_id, &g_idx) in &group_idx_by_op {
        if let Some(g) = groups_vec[g_idx].as_object_mut() {
            if !seen.contains(op_id) {
                g.insert("stock_before_id".to_string(), final_sid.clone());
                g.insert("stock_after_id".to_string(), final_sid.clone());
                let mut iss = JsonMap::new();
                iss.insert("code".to_string(), Value::from("operation_not_executed"));
                iss.insert("severity".to_string(), Value::from("error"));
                iss.insert("operation".to_string(), Value::from(op_id.as_str()));
                iss.insert(
                    "explanation".to_string(),
                    Value::from("Pass group has no actual motion."),
                );
                issues.push(iss);
            }
            let has_op_issue = issues
                .iter()
                .any(|i| i.get("operation").and_then(Value::as_str) == Some(op_id.as_str()));
            g.insert(
                "execution_status".to_string(),
                Value::from(if has_op_issue {
                    "unresolved"
                } else {
                    "replayed_within_scope"
                }),
            );
            // Replay does not prove physical tool/holder accessibility.
            g.insert("machining_complete".to_string(), Value::from(false));
        }
    }

    if toolpath_ir.contains_key("moves") {
        toolpath_ir.insert("moves".to_string(), Value::Array(moves_vec));
    }
    if toolpath_ir.contains_key("pass_groups") {
        toolpath_ir.insert("pass_groups".to_string(), Value::Array(groups_vec));
    }
    toolpath_ir.insert("stock_states".to_string(), Value::Object(states));
    let mut result = JsonMap::new();
    result.insert(
        "status".to_string(),
        Value::from(if issues.is_empty() {
            "passed"
        } else {
            "unresolved"
        }),
    );
    result.insert("ok".to_string(), Value::from(issues.is_empty()));
    result.insert(
        "issues".to_string(),
        Value::Array(issues.into_iter().map(Value::Object).collect()),
    );
    result.insert("final_stock_id".to_string(), final_sid);
    result.insert(
        "scope".to_string(),
        Value::from("ordered_explicit_cutting_sweeps"),
    );
    toolpath_ir.insert("stock_replay".to_string(), Value::Object(result.clone()));
    result
}

// py: lathe_cam/stock_model.py::initial_bar_stock @ 43114a79ac44
pub fn initial_bar_stock(
    stock_id: &str,
    diameter_mm: f64,
    z0_mm: f64,
    z1_mm: f64,
) -> JsonMap<String, Value> {
    let (lo, hi) = sorted_pair(z0_mm, z1_mm);
    let mut iv = JsonMap::new();
    iv.insert("z0_mm".to_string(), Value::from(lo));
    iv.insert("z1_mm".to_string(), Value::from(hi));
    iv.insert("od_radius_mm".to_string(), Value::from(diameter_mm / 2.0));
    iv.insert("id_radius_mm".to_string(), Value::from(0.0));
    let mut out = JsonMap::new();
    out.insert("stock_id".to_string(), Value::from(stock_id));
    out.insert("kind".to_string(), Value::from("revolved_intervals"));
    out.insert(
        "intervals".to_string(),
        Value::Array(vec![Value::Object(iv)]),
    );
    out
}

// py: lathe_cam/stock_model.py::clone_stock @ 19a7a566f25e
pub fn clone_stock(stock: &JsonMap<String, Value>, new_id: &str) -> JsonMap<String, Value> {
    let mut out = stock.clone();
    out.insert("stock_id".to_string(), Value::from(new_id));
    out
}

// py: lathe_cam/stock_model.py::apply_cutting_sweep @ 43182e514dca
#[allow(clippy::too_many_arguments)]
pub fn apply_cutting_sweep(
    stock: &JsonMap<String, Value>,
    new_id: &str,
    phase: &str,
    role: &str,
    x0_dia: f64,
    z0: f64,
    x1_dia: f64,
    z1: f64,
) -> JsonMap<String, Value> {
    let mut out = clone_stock(stock, new_id);
    if phase != "cutting" {
        let mut lu = JsonMap::new();
        lu.insert("phase".to_string(), Value::from(phase));
        lu.insert("removed".to_string(), Value::from(false));
        out.insert("last_update".to_string(), Value::Object(lu));
        return out;
    }

    let mut intervals = extract_intervals(&out);
    if role == "face" {
        let z_face = z0.min(z1);
        for iv in &mut intervals {
            if iv_f64(iv, "z1_mm") > z_face {
                iv.insert("z1_mm".to_string(), Value::from(z_face));
            }
        }
        let kept: Vec<Value> = intervals
            .into_iter()
            .filter(|iv| iv_f64(iv, "z1_mm") - iv_f64(iv, "z0_mm") > 1e-6)
            .map(Value::Object)
            .collect();
        out.insert("intervals".to_string(), Value::Array(kept));
        let mut lu = JsonMap::new();
        lu.insert("phase".to_string(), Value::from("cutting"));
        lu.insert("role".to_string(), Value::from(role));
        lu.insert("removed".to_string(), Value::from(true));
        out.insert("last_update".to_string(), Value::Object(lu));
        return out;
    }

    if matches!(role, "od_rough" | "od_profile" | "od_finish") || role.starts_with("od") {
        let updated = _reduce_od_along_path(&intervals, x0_dia, z0, x1_dia, z1);
        out.insert(
            "intervals".to_string(),
            Value::Array(updated.into_iter().map(Value::Object).collect()),
        );
        let mut lu = JsonMap::new();
        lu.insert("phase".to_string(), Value::from("cutting"));
        lu.insert("role".to_string(), Value::from(role));
        lu.insert("removed".to_string(), Value::from(true));
        out.insert("last_update".to_string(), Value::Object(lu));
        return out;
    }

    if matches!(role, "bore" | "drill") {
        let target_id = x0_dia.max(x1_dia) / 2.0;
        let (z_lo, z_hi) = sorted_pair(z0, z1);
        let mut new_intervals: Vec<JsonMap<String, Value>> = Vec::new();
        for iv in intervals {
            if iv_f64(&iv, "z1_mm") < z_lo - 1e-9 || iv_f64(&iv, "z0_mm") > z_hi + 1e-9 {
                new_intervals.push(iv);
                continue;
            }
            for (mut piece, overlaps) in _split_interval(&iv, z_lo, z_hi) {
                if overlaps {
                    let cur_id = iv_f64(&piece, "id_radius_mm");
                    piece.insert(
                        "id_radius_mm".to_string(),
                        Value::from(cur_id.max(target_id)),
                    );
                }
                new_intervals.push(piece);
            }
        }
        let merged = _merge_intervals(&new_intervals);
        out.insert(
            "intervals".to_string(),
            Value::Array(merged.into_iter().map(Value::Object).collect()),
        );
        let mut lu = JsonMap::new();
        lu.insert("phase".to_string(), Value::from("cutting"));
        lu.insert("role".to_string(), Value::from(role));
        lu.insert("removed".to_string(), Value::from(true));
        out.insert("last_update".to_string(), Value::Object(lu));
        return out;
    }

    if matches!(role, "groove_external" | "partoff") {
        let target_r = (x0_dia.min(x1_dia) / 2.0).max(0.0);
        let (z_lo, z_hi) = sorted_pair(z0, z1);
        let mut new_intervals: Vec<JsonMap<String, Value>> = Vec::new();
        for iv in intervals {
            if iv_f64(&iv, "z1_mm") < z_lo - 1e-9 || iv_f64(&iv, "z0_mm") > z_hi + 1e-9 {
                new_intervals.push(iv);
                continue;
            }
            for (mut piece, overlaps) in _split_interval(&iv, z_lo, z_hi) {
                if overlaps {
                    let cur_od = iv_f64(&piece, "od_radius_mm");
                    piece.insert(
                        "od_radius_mm".to_string(),
                        Value::from(cur_od.min(target_r)),
                    );
                }
                new_intervals.push(piece);
            }
        }
        let merged = _merge_intervals(&new_intervals);
        out.insert(
            "intervals".to_string(),
            Value::Array(merged.into_iter().map(Value::Object).collect()),
        );
        let mut lu = JsonMap::new();
        lu.insert("phase".to_string(), Value::from("cutting"));
        lu.insert("role".to_string(), Value::from(role));
        lu.insert("removed".to_string(), Value::from(true));
        out.insert("last_update".to_string(), Value::Object(lu));
        return out;
    }

    let mut lu = JsonMap::new();
    lu.insert("phase".to_string(), Value::from(phase));
    lu.insert("role".to_string(), Value::from(role));
    lu.insert("removed".to_string(), Value::from(false));
    out.insert("last_update".to_string(), Value::Object(lu));
    out
}

// py: lathe_cam/stock_model.py::_reduce_od_along_path @ 639de6f14ad9
pub fn _reduce_od_along_path(
    intervals: &[JsonMap<String, Value>],
    x0_dia: f64,
    z0: f64,
    x1_dia: f64,
    z1: f64,
) -> Vec<JsonMap<String, Value>> {
    let span = (z1 - z0).abs();
    let dx = (x1_dia - x0_dia).abs();
    if span < 1e-9 {
        // Constant-Z radial motion is a shoulder/face traverse in RZ stock.
        // Applying min(X0,X1) here permanently gouges the larger adjacent diameter
        // because intervals only ever shrink.
        return intervals.to_vec();
    }
    if dx < 1e-6 {
        let target_r = x0_dia.min(x1_dia) / 2.0;
        let (z_lo, z_hi) = sorted_pair(z0, z1);
        // Open the lower-Z end only for a clear step-down into larger remaining stock
        // (sharp shoulder). Avoid opening ordinary body cuts that would leave blank rings.
        let stock_max_r = intervals
            .iter()
            .map(|iv| iv_f64(iv, "od_radius_mm"))
            .reduce(f64::max)
            .unwrap_or(0.0);
        let mut lo = z_lo;
        if stock_max_r > target_r + 0.5 {
            // Sample just inside the lower end for remaining larger stock.
            let probe = z_lo + 0.2_f64.min(0.25 * (z_hi - z_lo));
            let mut probe_r: Option<f64> = None;
            for iv in intervals {
                let a = iv_f64(iv, "z0_mm");
                let b = iv_f64(iv, "z1_mm");
                if a.min(b) - 1e-9 <= probe && probe <= a.max(b) + 1e-9 {
                    probe_r = Some(iv_f64(iv, "od_radius_mm"));
                    break;
                }
            }
            if probe_r.is_some_and(|pr| pr > target_r + 0.2) {
                lo = z_lo + 0.05;
            }
        }
        if z_hi - lo > 1e-9 {
            return _apply_constant_od(intervals, lo, z_hi, target_r);
        }
        return intervals.to_vec();
    }

    // Subdivide tapered segment; each band uses the linear path radius at mid-Z.
    let step = 0.25;
    let n = py_ceil(span / step).unwrap_or(2).max(2);
    let mut current = intervals.to_vec();
    for i in 0..n {
        let t0 = (i as f64) / (n as f64);
        let t1 = ((i + 1) as f64) / (n as f64);
        let za = z0 + (z1 - z0) * t0;
        let zb = z0 + (z1 - z0) * t1;
        let xa = x0_dia + (x1_dia - x0_dia) * t0;
        let xb = x0_dia + (x1_dia - x0_dia) * t1;
        let x_mid = 0.5 * (xa + xb);
        current = _apply_constant_od(&current, za.min(zb), za.max(zb), x_mid / 2.0);
    }
    _merge_intervals(&current)
}

// py: lathe_cam/stock_model.py::_apply_constant_od @ 0d28bdff72ee
pub fn _apply_constant_od(
    intervals: &[JsonMap<String, Value>],
    z_lo: f64,
    z_hi: f64,
    target_r: f64,
) -> Vec<JsonMap<String, Value>> {
    let mut new_intervals: Vec<JsonMap<String, Value>> = Vec::new();
    for iv in intervals {
        if iv_f64(iv, "z1_mm") < z_lo - 1e-9 || iv_f64(iv, "z0_mm") > z_hi + 1e-9 {
            new_intervals.push(iv.clone());
            continue;
        }
        for (mut piece, overlaps) in _split_interval(iv, z_lo, z_hi) {
            if overlaps {
                let cur_od = iv_f64(&piece, "od_radius_mm");
                piece.insert(
                    "od_radius_mm".to_string(),
                    Value::from(cur_od.min(target_r.max(0.0))),
                );
            }
            new_intervals.push(piece);
        }
    }
    new_intervals
}

// py: lathe_cam/stock_model.py::_split_interval @ a70a0683adfe
pub fn _split_interval(
    iv: &JsonMap<String, Value>,
    mut z_lo: f64,
    mut z_hi: f64,
) -> Vec<(JsonMap<String, Value>, bool)> {
    let a = iv_f64(iv, "z0_mm");
    let b = iv_f64(iv, "z1_mm");
    if (z_hi - z_lo).abs() < 1e-9 {
        z_lo -= 0.05;
        z_hi += 0.05;
    }
    let lo = a.max(z_lo.min(z_hi));
    let hi = b.min(z_lo.max(z_hi));
    if hi <= lo {
        return vec![(iv.clone(), false)];
    }
    let mut pieces: Vec<(JsonMap<String, Value>, bool)> = Vec::new();
    if lo > a + 1e-9 {
        let mut left = iv.clone();
        left.insert("z0_mm".to_string(), Value::from(a));
        left.insert("z1_mm".to_string(), Value::from(lo));
        pieces.push((left, false));
    }
    let mut mid = iv.clone();
    mid.insert("z0_mm".to_string(), Value::from(lo));
    mid.insert("z1_mm".to_string(), Value::from(hi));
    pieces.push((mid, true));
    if b > hi + 1e-9 {
        let mut right = iv.clone();
        right.insert("z0_mm".to_string(), Value::from(hi));
        right.insert("z1_mm".to_string(), Value::from(b));
        pieces.push((right, false));
    }
    pieces
}

// py: lathe_cam/stock_model.py::_merge_intervals @ 75ae801fb1a6
pub fn _merge_intervals(intervals: &[JsonMap<String, Value>]) -> Vec<JsonMap<String, Value>> {
    if intervals.is_empty() {
        return Vec::new();
    }
    let ordered = py_sorted_by_key(
        intervals.iter().cloned(),
        |iv| (PyFloat(iv_f64(iv, "z0_mm")), PyFloat(iv_f64(iv, "z1_mm"))),
        false,
    );
    let mut merged: Vec<JsonMap<String, Value>> = vec![ordered[0].clone()];
    for iv in &ordered[1..] {
        let last = merged.last_mut().unwrap();
        let same = (iv_f64(last, "od_radius_mm") - iv_f64(iv, "od_radius_mm")).abs() < 1e-6
            && (iv_f64(last, "id_radius_mm") - iv_f64(iv, "id_radius_mm")).abs() < 1e-6;
        if same && (iv_f64(last, "z1_mm") - iv_f64(iv, "z0_mm")).abs() < 1e-6 {
            last.insert("z1_mm".to_string(), iv["z1_mm"].clone());
        } else {
            merged.push(iv.clone());
        }
    }
    merged
}

// py: lathe_cam/stock_model.py::od_radius_at @ a0efd2610074
pub fn od_radius_at(stock: &JsonMap<String, Value>, z_mm: f64) -> Option<f64> {
    let intervals = stock.get("intervals").and_then(Value::as_array)?;
    for iv_val in intervals {
        let Some(iv) = iv_val.as_object() else {
            continue;
        };
        if iv_f64(iv, "z0_mm") - 1e-9 <= z_mm && z_mm <= iv_f64(iv, "z1_mm") + 1e-9 {
            return Some(iv_f64(iv, "od_radius_mm"));
        }
    }
    None
}

// py: lathe_cam/stock_model.py::gouge_against_finished_od @ f1ec2dbe84bc
pub fn gouge_against_finished_od(
    stock: &JsonMap<String, Value>,
    mut finished_od_radius_fn: impl FnMut(f64) -> Option<f64>,
    tol_mm: f64,
) -> Vec<JsonMap<String, Value>> {
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    let Some(intervals) = stock.get("intervals").and_then(Value::as_array) else {
        return issues;
    };
    for iv_val in intervals {
        let Some(iv) = iv_val.as_object() else {
            continue;
        };
        let z0 = iv_f64(iv, "z0_mm");
        let z1 = iv_f64(iv, "z1_mm");
        let span = (z1 - z0).abs();
        let inset = if span > 1e-6 {
            0.2_f64.min(0.25 * span)
        } else {
            0.0
        };
        let mut samples = vec![0.5 * (z0 + z1)];
        if span > 0.5 {
            samples.push(z0 + inset);
            samples.push(z1 - inset);
        }
        for z in samples {
            let Some(finished_r) = finished_od_radius_fn(z) else {
                continue;
            };
            let stock_r = iv_f64(iv, "od_radius_mm");
            if stock_r + tol_mm < finished_r {
                let mut item = JsonMap::new();
                item.insert("z_mm".to_string(), Value::from(z));
                item.insert("axial_location_mm".to_string(), Value::from(z));
                item.insert("stock_od_radius_mm".to_string(), Value::from(stock_r));
                item.insert("finished_radius_mm".to_string(), Value::from(finished_r));
                item.insert(
                    "gouge_depth_mm".to_string(),
                    Value::from(py_round(finished_r - stock_r, 4)),
                );
                item.insert("interval_z0_mm".to_string(), Value::from(z0));
                item.insert("interval_z1_mm".to_string(), Value::from(z1));
                issues.push(item);
                break;
            }
        }
    }
    issues
}
